//! A project, sliced on the Model it loads into: every object, part, modifier, negative part and
//! painted facet of a plate, as slicer_cli's front end (`src/cli_slice_plate.cpp`, `src/cli_plate_print.cpp`) hands
//! them to `Print::apply` (PrintApply.cpp:1296-2331) and `PrintObject::slice()` (PrintObjectSlice.cpp:1098-1200)
//! slices them.

use std::path::Path;
use std::sync::Arc;

use anyhow::{Context, Result};
use log::info;

use super::cli_filament_map::{apply_filament_map_flag, apply_reported_plate_map, FilamentMapFlag};
use super::cli_load_slice_inputs::{merged_flags, settle_project_settings, PlacedPlate};
use super::project_load::{model_metadata, tower_positions_per_plate, unknown_values, LoadedSettings, ProjectLoad};
use super::project_presets;
use super::project_slice::{rows16, ProjectSliceCores};
use super::*;
use crate::bounding_box::BoundingBoxf3;
use crate::config::{ConfigBase, ConfigOptionPoints, ConfigOptionResolver};
use crate::format::bbs_3mf::PlateData;
use crate::geometry::geometry::{Transform3d, Vec3d};
use crate::model::{Model, ModelObject};
use crate::print::{faithful as pf, SlicedObject};
use crate::print_base::{SlicingLine, SlicingStatus, StepWarning};
use crate::print_object::{zero_gap_contact::zero_gap_supports, PlacedInstance};
use crate::triangle_mesh::indexed_triangle_set;

/// `PlateScope` (src/cli_plate_scope.cpp) and `read_loaded_plate_layout` (src/cli_load_project_archive.cpp:782-912):
/// which objects a plate has and where it stands in the desktop's scene.
pub(super) struct PlateLayout<'a> {
    config: &'a DynamicPrintConfig,
    file_version: &'a crate::semver::Semver,
    count: usize,
    /// The plates as the run moved them to another printer's bed.
    placed: Option<&'a [PlacedPlate]>,
}

impl<'a> PlateLayout<'a> {
    pub(super) fn of(project: &'a ImportedProject) -> Self {
        let config = project.loaded.as_ref().map_or(&project.config, |loaded| &loaded.config);
        PlateLayout { placed: project.placed.as_deref(), ..Self::of_settings(config, &project.file_version, project.plates.len()) }
    }

    /// The project's plates where its file has them.
    pub(super) fn of_file(project: &'a ImportedProject) -> Self {
        PlateLayout { placed: None, ..Self::of(project) }
    }

    /// The grid of `count` plates on the bed of `config`.
    pub(super) fn of_settings(config: &'a DynamicPrintConfig, file_version: &'a crate::semver::Semver, count: usize) -> Self {
        PlateLayout { config, file_version, count, placed: None }
    }

    /// The settings of the file.
    pub(super) fn config(&self) -> &DynamicPrintConfig {
        self.config
    }

    pub(super) fn printable_height(&self) -> f64 {
        self.config.option("printable_height").and_then(|o| o.get_float().ok()).unwrap_or(0.)
    }

    fn printable_area(&self) -> Vec<(f64, f64)> {
        self.config
            .option("printable_area")
            .and_then(|o| o.as_any().downcast_ref::<ConfigOptionPoints>())
            .map(|o| o.values.iter().map(|p| (p.x, p.y)).collect())
            .unwrap_or_default()
    }

    /// cli_plate_plan.cpp `plate_logical_size`: whole millimetres of the printable area, plus the axes tip for files
    /// older than 1.5.9. `None` without an area.
    pub(super) fn logical_size(&self) -> Option<(f64, f64)> {
        let area = self.printable_area();
        if area.len() < 4 {
            return None;
        }
        let mut size = ((area[2].0 - area[0].0) as i32, (area[2].1 - area[0].1) as i32);
        let version = self.file_version;
        if version.maj() + version.min() + version.patch() > 0
            && *version < crate::semver::Semver::with_parts(1, 5, 9, None, None)
        {
            // bed3d_ax3s_default_tip_radius, through reset_size(int, int, ...).
            let with_tip = |v: i32| (v as f64 + (2.5f32 * 0.5f32) as f64) as i32;
            size = (with_tip(size.0), with_tip(size.1));
        }
        Some((size.0 as f64, size.1 as f64))
    }

    /// cli_plate_plan.cpp `plate_grid_origin`: PartPlateList's grid with LOGICAL_PART_PLATE_GAP 1/5.
    pub(super) fn grid_origin(&self, index: usize) -> (f64, f64) {
        if let Some(plate) = self.placed.and_then(|placed| placed.get(index)) {
            return plate.origin;
        }
        let Some(size) = self.logical_size().filter(|size| index > 0 && self.count > 1 && size.0 > 0. && size.1 > 0.) else {
            return (0., 0.);
        };
        // compute_colum_count (PartPlate.hpp:38).
        let value = (self.count as f32).sqrt();
        let rounded = value.round();
        let cols = if value > rounded { rounded as usize + 1 } else { rounded as usize };
        let (row, col) = (index / cols, index % cols);
        let gap = 1. / 5.;
        (col as f64 * size.0 * (1. + gap), -(row as f64) * size.1 * (1. + gap))
    }

    /// cli_plate_plan.cpp `plate_scene_box`: PartPlate::get_build_volume, widened by BuildVolume::SceneEpsilon.
    fn scene_box(&self, index: usize) -> BoundingBoxf3 {
        const SCENE_EPSILON: f64 = crate::libslic3r::EPSILON;
        let origin = self.grid_origin(index);
        let size = self.logical_size().unwrap_or((0., 0.));
        let first = self.printable_area().first().copied().unwrap_or((0., 0.));
        let height = self.printable_height();
        let (x, y, eps) = (origin.0 + first.0, origin.1 + first.1, SCENE_EPSILON);
        BoundingBoxf3::new_from_points(
            crate::geometry::Vec3d::new(x - eps, y - eps, -eps),
            crate::geometry::Vec3d::new(x + size.0 + eps, y + size.1 + eps, height + eps),
        )
    }

    /// The instances of plate `index`, as (object, instance): those its settings file names by their identify id,
    /// and of the others those whose box meets this plate first. A project of one plate has them all on it.
    pub(super) fn members(&self, model: &Model, plates: &[PlateData], index: usize) -> Vec<(usize, usize)> {
        if let Some(plate) = self.placed.and_then(|placed| placed.get(index)) {
            return plate.members.clone();
        }
        if plates.len() <= 1 {
            return self.all_instances(model);
        }
        let plate_of = |(oi, ii): (usize, usize)| -> Option<usize> {
            let object = &model.objects[oi];
            let id = object.instances[ii].loaded_id;
            let named = plates
                .iter()
                .position(|plate| id > 0 && plate.obj_inst_map.values().any(|&(_, identify)| identify > 0 && identify as usize == id));
            named.or_else(|| {
                let bbox = object.instance_convex_hull_bounding_box(ii, false);
                (0..plates.len()).find(|&k| self.scene_box(k).intersects(&bbox))
            })
        };
        self.all_instances(model).into_iter().filter(|&at| plate_of(at) == Some(index)).collect()
    }

    pub(super) fn all_instances(&self, model: &Model) -> Vec<(usize, usize)> {
        model.objects.iter().enumerate().flat_map(|(oi, object)| (0..object.instances.len()).map(move |ii| (oi, ii))).collect()
    }

    /// The Model with plate `index`'s instances only, each moved by minus the plate's origin, and the objects left
    /// without one dropped.
    pub(super) fn scoped(&self, model: &Model, plates: &[PlateData], index: usize) -> Model {
        self.scope(model, Some(self.members(model, plates, index)), self.grid_origin(index))
    }

    /// The Model of a load of plate `index` alone (`RunPlate::all`, src/cli_load_project_archive.cpp:858-863): every
    /// instance is the plate's, each moved by minus the plate's origin.
    pub(super) fn scoped_whole(&self, model: &Model, index: usize) -> Model {
        self.scope(model, None, self.grid_origin(index))
    }

    /// src/cli_plate_scope.cpp:7-39 `PlateScope::PlateScope`: `members` are the plate's instances, `None` for all, and `origin` is
    /// the plate's.
    pub(super) fn scope(&self, model: &Model, members: Option<Vec<(usize, usize)>>, origin: (f64, f64)) -> Model {
        let mut scoped = model.clone();
        for (oi, object) in scoped.objects.iter_mut().enumerate() {
            let mut ii = 0;
            object.instances.retain(|_| {
                ii += 1;
                members.as_ref().is_none_or(|members| members.contains(&(oi, ii - 1)))
            });
            if origin != (0., 0.) {
                for instance in object.instances.iter_mut() {
                    let scene = instance.get_offset();
                    instance.set_offset(&Vec3d::new(scene.x - origin.0, scene.y - origin.1, scene.z));
                }
            }
            object.invalidate_bounding_box();
        }
        scoped.objects.retain(|object| !object.instances.is_empty());
        scoped
    }
}

/// Rows of the linear part, then the translation: the form the live object keeps a trafo in.
fn rows12(t: &Transform3d) -> [f64; 12] {
    let m = rows16(t);
    [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10], m[3], m[7], m[11]]
}

/// SeamPlacer.cpp:645-668 `gather_enforcers_blockers`: the painted seam facets of every part, ENFORCER then BLOCKER,
/// through `trafo_centered() * get_matrix()` (the product in double).
fn seam_facets(object: &ModelObject, trafo_centered: &Transform3d) -> Option<(indexed_triangle_set, indexed_triangle_set)> {
    use crate::triangle_selector::EnforcerBlockerType;
    let mut out: Option<(indexed_triangle_set, indexed_triangle_set)> = None;
    for volume in object.volumes.iter().filter(|volume| volume.is_seam_painted()) {
        let m = rows12(&crate::model::eigen_mul_affine(trafo_centered, &volume.get_matrix(false, false, false, false)));
        let selector = volume.seam_facets.selector_of(volume.mesh());
        let through = |mut its: indexed_triangle_set| {
            for v in its.vertices.iter_mut() {
                let (x, y, z) = (v.x as f64, v.y as f64, v.z as f64);
                v.x = (m[0] * x + m[1] * y + m[2] * z + m[9]) as f32;
                v.y = (m[3] * x + m[4] * y + m[5] * z + m[10]) as f32;
                v.z = (m[6] * x + m[7] * y + m[8] * z + m[11]) as f32;
            }
            its
        };
        let all = out.get_or_insert_with(Default::default);
        crate::triangle_mesh::its_merge(&mut all.0, &through(selector.get_facets(EnforcerBlockerType::ENFORCER)));
        crate::triangle_mesh::its_merge(&mut all.1, &through(selector.get_facets(EnforcerBlockerType::BLOCKER)));
    }
    out
}

/// OrcaSlicer's SeamPlacer.cpp:1098-1168 `gather_enforcers_blockers`, up to the trees; `None` without a painted seam.
fn seam_painting(object: &ModelObject, trafo: &Transform3d) -> Option<crate::print_object::SeamPainting> {
    use crate::triangle_mesh::its_merge;
    use crate::triangle_selector::EnforcerBlockerType;
    let mut out = crate::print_object::SeamPainting::default();
    let mut painted_non_green = indexed_triangle_set::default(); // Used only if the object has green paint.
    // its_transform(its, trafo * mv->get_matrix(), fix_left_handed = true)
    let transform = |mut its: indexed_triangle_set, volume: &crate::model::ModelVolume| {
        let m = rows12(&crate::model::eigen_mul_affine(trafo, &volume.get_matrix(false, false, false, false)));
        for v in its.vertices.iter_mut() {
            let (x, y, z) = (v.x as f64, v.y as f64, v.z as f64);
            v.x = (m[0] * x + m[1] * y + m[2] * z + m[9]) as f32;
            v.y = (m[3] * x + m[4] * y + m[5] * z + m[10]) as f32;
            v.z = (m[6] * x + m[7] * y + m[8] * z + m[11]) as f32;
        }
        if crate::gcode::seam_placer::is_left_handed(&m) {
            its.indices.iter_mut().for_each(|i| i.swap((0, 0), (1, 0)));
        }
        its
    };
    // Collect painting only from model parts (what the gizmo edits) and negative volumes (the only way
    // to paint a hole's wall); painting left on modifiers and helpers after a type change is ignored.
    let volumes: Vec<_> = object.volumes.iter().filter(|volume| volume.is_model_part() || volume.is_negative_volume()).collect();
    if !volumes.iter().any(|volume| volume.is_seam_painted()) {
        return None;
    }
    for volume in volumes.iter().filter(|volume| volume.is_seam_painted()) {
        // One selector serves every paint state; each FacetsAnnotation query would rebuild it from the mesh.
        let selector = volume.seam_facets.selector_of(volume.mesh());
        its_merge(&mut out.enforcers, &transform(selector.get_facets(EnforcerBlockerType::ENFORCER), volume));
        out.enforcers_strict.push(transform(selector.get_facets_strict(EnforcerBlockerType::ENFORCER), volume));
        its_merge(&mut out.blockers, &transform(selector.get_facets(EnforcerBlockerType::BLOCKER), volume));
        out.blockers_strict.push(transform(selector.get_facets_strict(EnforcerBlockerType::BLOCKER), volume));
        its_merge(&mut painted_non_green, &transform(selector.get_facets(EnforcerBlockerType::NONE), volume));
    }
    // Unpainted objects need no extra surface copy or tree; only green paint requires a coverage proof.
    if !out.enforcers.indices.is_empty() {
        out.non_enforcers = painted_non_green;
        for volume in volumes.iter().filter(|volume| !volume.is_seam_painted()) {
            its_merge(&mut out.non_enforcers, &transform(volume.mesh().its.clone(), volume));
        }
        let blockers = out.blockers.clone();
        its_merge(&mut out.non_enforcers, &blockers); // Red paint must also prevent full-green normalization.
    }
    Some(out)
}

/// OrcaSlicer's PrintObjectSlice.cpp 1807-1818 `PrintObject::slice_single_volume_regions()` for each part of the object that
/// places the seam: at the existing slicing heights and in the frame the layers were sliced in, without flattening holes.
fn seam_modifiers(
    print: &pf::Print,
    object: &pf::PrintObject,
    model_object: &ModelObject,
    layers: &[crate::layer::Layer],
) -> Result<Vec<crate::print_object::SeamModifier>> {
    let volumes = model_object.volumes.iter().enumerate().filter(|(_, volume)| volume.is_precise_seam());
    volumes
        .map(|(index, volume)| {
            let params = crate::print_object_slice::MeshSlicingParamsEx { trafo: object.trafo_sliced(print), ..Default::default() };
            let zs = crate::layer::zs_from_layers(layers);
            let slices = crate::print_object_slice::slice_volume(volume, &zs, &params, &|| Ok(())).map_err(|e| anyhow::anyhow!("{}", e.what()))?;
            Ok(crate::print_object::SeamModifier {
                volume: (object.m_model_object, index),
                object_name: model_object.name.clone(),
                name: volume.name.clone(),
                mode: volume.type_(),
                slices: std::sync::Arc::new(slices),
            })
        })
        .collect()
}

/// Diagnostic only (PROJECT_SETTINGS_PROBE=1): a setting of an object or a region that the typed configs have no field for.
fn not_read(scope: &str, key: &str) {
    if crate::probe_enabled("PROJECT_SETTINGS_PROBE") {
        eprintln!("PROJECT_SETTINGS {scope} setting {key} is not read by the live print");
    }
}

/// The live form of a region's config: the print's, with the keys in which the region differs from the print's
/// default region config (PrintObject.cpp:3742-3818 resolves a region over it).
fn live_region_config(native: &DynamicPrintConfig, print: &pf::Print, base: &PrintRegionConfig) -> Result<PrintRegionConfig> {
    let defaults = &print.m_default_region_config;
    let mut live = base.clone();
    for key in native.diff(defaults)? {
        let option = native.option(&key).context("a key of the region config")?;
        match key.as_str() {
            "wall_loops" => live.perimeters = u32::try_from(option.get_int()?)?,
            "sparse_infill_density" => live.fill_density = option.get_float()? / 100.,
            _ => {
                let value = native.opt_serialize(&key)?;
                if !live.set_deserialize(&key, &value) && !region_set_deserialize_dropped(&mut live, &key, &value) {
                    not_read("region", &key);
                }
            }
        }
    }
    live.engine_options = crate::engine_options::EngineOptions::new("PrintRegionConfig", native);
    // Gate REGION_OWN_SETTINGS (`=0`: the settings of a region the typed object config holds are the object's, as before).
    if crate::faithful_gate("REGION_OWN_SETTINGS") {
        let known = ["override_process_overhang_speed", "filament_enable_overhang_speed", "filament_volume_map", "extruder_type", "printer_extruder_variant"];
        let reads = native.has("enable_overhang_speed") && known.iter().all(|key| print.config().has(key));
        // Gate REGION_SPEED_OF_NOZZLE (`=0`: one speed for all the nozzles, a list of a part's own is not read).
        let speeds = reads && crate::faithful_gate("REGION_SPEED_OF_NOZZLE");
        let filaments = crate::gcode::wipe_tower::cfg_ints(print.config(), "filament_map").len() as u32;
        live.applied = Some(crate::region_config::AppliedRegion {
            config: Arc::new(native.clone()),
            enables_overhang_speed: reads.then(|| crate::perimeter_generator::is_enable_overhang_speed(print, native)),
            process_config_idx: if speeds { (0..=filaments).map(|id| print.get_process_config_idx(id)).collect() } else { Vec::new() },
            floating_shell_bridge_speed: if speeds { floating_shell_bridge_speed(print, native) } else { None },
        });
    }
    Ok(live)
}

/// Fill.cpp:356-361 for the region `config`: the filament's bridge speed, None where the region's own is taken.
fn floating_shell_bridge_speed(print: &pf::Print, config: &DynamicPrintConfig) -> Option<f64> {
    use crate::gcode::wipe_tower::{cfg_bools, cfg_floats, get_at};
    if !["filament_enable_overhang_speed", "filament_bridge_speed"].iter().all(|key| print.config().has(key)) {
        return None;
    }
    let filament_id = (config.option("sparse_infill_filament")?.get_int().ok()? - 1) as u32;
    let use_filament_bridge_speed = get_at(&cfg_bools(print.config(), "filament_enable_overhang_speed"), print.get_filament_config_idx(filament_id));
    use_filament_bridge_speed.then(|| get_at(&cfg_floats(print.config(), "filament_bridge_speed"), print.get_process_config_idx(filament_id)))
}

/// The live form of an object's config (PrintObject.cpp:3627-3639 `object_config_from_model_object`).
fn live_object_config(native: &DynamicPrintConfig, defaults: &DynamicPrintConfig, base: &PrintObjectConfig) -> Result<PrintObjectConfig> {
    let mut live = base.clone();
    for key in native.diff(defaults)? {
        if !live.set_deserialize(&key, &native.opt_serialize(&key)?) {
            not_read("object", &key);
        }
    }
    live.engine_options = crate::engine_options::EngineOptions::new("PrintObjectConfig", native);
    Ok(live)
}

/// The slices of the print object `object` with the steps an engine has of its own (`Engine::make_slices_compensated`), which run on
/// the live object `live`: its regions and its painted facets are set here, and its layers are the result.
fn slice_with_steps_of_engine(
    print: &pf::Print, object: &mut pf::PrintObject, live: &mut PrintObject, regions: Vec<Arc<crate::print_region::PrintRegion>>,
    print_config: &PrintConfig,
) -> Result<()> {
    object.slice_to_regions(print).map_err(slice_error)?;
    crate::print_object_slice::warn_of_xy_compensation_with_colours(print, object);
    live.set_print_config(Arc::new(print_config.clone()));
    live.set_shared_regions(Arc::new(crate::print_object::PrintObjectRegions::with_regions(regions)));
    super::project_slice::set_painted_facets(print, object, live);
    live.layers = std::mem::take(&mut object.m_layers);
    let finished = live.finish_model_slices();
    crate::print_object_slice::warn_of_xy_compensation_with_fuzzy_paint(print, object, live.fuzzy_painting_applies);
    finished?;
    object.m_layers = std::mem::take(&mut live.layers);
    crate::print_object_slice::groupingVolumesForBrim(print, object, live.first_layer_replaced_by);
    object.place_layers_on_belt(print);
    Ok(())
}

fn slice_error(error: crate::print_object_slice::PrintObjectSliceError) -> anyhow::Error {
    use crate::print_object_slice::PrintObjectSliceError;
    match error {
        PrintObjectSliceError::Canceled(_) => anyhow::Error::from(crate::Error::Cancelled),
        PrintObjectSliceError::SlicingError(message) => crate::Error::Process(ExportSlicingError { kind: ExportSlicingError::SLICING_ERROR, message }).into(),
        PrintObjectSliceError::RuntimeError(message) => crate::Error::ProcessRuntime(crate::exception::RuntimeError::new(message)).into(),
        PrintObjectSliceError::InvalidArgument(message) => crate::Error::Process(ExportSlicingError { kind: ExportSlicingError::INVALID_ARGUMENT, message }).into(),
    }
}

/// The print objects of the loaded Model, sliced (PrintObjectSlice.cpp:1098-1200 `PrintObject::slice`), with the
/// configs of their regions. A print object of several instances gives one live object per instance, or one for all of them to
/// an engine that finishes the live print itself (`Engine::finishes_applied_print`).
/// What `Print::process()` throws in the slicing of an object comes with the objects, that one and those after it without layers:
/// `Print::validate()` is asked before and may refuse the plate first.
pub(super) fn sliced_objects(
    print: &mut pf::Print, print_config: &PrintConfig, object_config: &PrintObjectConfig, region_config: &PrintRegionConfig, filaments: usize,
    told: &ToldSlicing, loaded: &[Option<crate::print::cached_data::LoadedSlicing>],
) -> Result<(Vec<SlicedObject>, Option<anyhow::Error>)> {
    let mut out = Vec::new();
    let mut thrown: Option<anyhow::Error> = None;
    let status_callback = print.base.base.m_status_callback.clone();
    told.listen(print);
    let shell_layers = |key: &str| print.m_default_region_config.option(key).and_then(|o| o.get_int().ok());
    let default_shell_layers = shell_layers("bottom_shell_layers").zip(shell_layers("top_shell_layers"));
    for k in 0..print.m_objects.len() {
        let mut object = print.m_objects.remove(k);
        let regions: Vec<PrintRegionConfig> = object
            .all_regions()
            .iter()
            .map(|region| live_region_config(region.borrow().config(), print, region_config))
            .collect::<Result<_>>()?;
        let config = live_object_config(object.config(), &print.m_default_object_config, object_config)?;
        let gradient_volume_ids: Vec<_> = object.all_regions().iter().map(|region| region.borrow().gradient_volume_id()).collect();
        let live_region = |(i, config): (usize, &PrintRegionConfig)| {
            let mut region = crate::print::live_print_region(config.clone(), i as i32);
            region.set_gradient_volume_id(gradient_volume_ids[i]);
            Arc::new(region)
        };
        let live_regions: Vec<Arc<crate::print_region::PrintRegion>> = regions.iter().enumerate().map(live_region).collect();
        let mut sliced = PrintObject::new();
        sliced.config = config.clone();
        sliced.num_total_filaments = filaments;
        let loaded = loaded.get(k).and_then(Option::as_ref);
        if let Some(loaded) = loaded {
            told.start_loaded_object();
            object.m_layers.clone_from(&loaded.layers);
            object.firstLayerObjSliceByGroups.clone_from(&loaded.first_layer_groups);
            if !object.m_slicing_params.valid {
                object.m_slicing_params = object.compute_slicing_parameters(print, print.single_diameter_layering_nozzle());
            }
        } else if thrown.is_none() {
            told.start_object();
            let slicing = super::process_catching_exception(|| {
                if crate::engine::engine().make_slices_compensated().is_some() {
                    return slice_with_steps_of_engine(print, &mut object, &mut sliced, live_regions, print_config);
                }
                let mut cores = ProjectSliceCores {
                    regions: Arc::new(crate::print_object::PrintObjectRegions::with_regions(live_regions)),
                    config: config.clone(),
                    error: None,
                };
                let result = object.slice(print, &mut cores);
                match cores.error {
                    Some(error) => Err(error.into()),
                    None => result.map_err(slice_error),
                }
            });
            match slicing {
                Err(error) if is_thrown_by_process(&error) => thrown = Some(error),
                slicing => slicing?,
            }
        }
        if thrown.is_some() {
            object.m_layers.clear();
            if !object.m_slicing_params.valid {
                object.m_slicing_params = object.compute_slicing_parameters(print, print.single_diameter_layering_nozzle());
            }
        }

        let refines = crate::engine::engine().refines_zero_gap_contacts();
        let zero_gap_supports = if refines && thrown.is_none() { zero_gap_supports(&object, print)? } else { None };
        let conformal_modifier_islands = Arc::new(conformal_modifier_islands(&object, print));
        let mut layers = std::mem::take(&mut object.m_layers);
        let mut support_layers = Vec::new();
        if let Some(loaded) = loaded {
            (layers, support_layers) = loaded.live_layers();
        }
        // SLICED_OBJECT_FIRST_LAYER_ID (faithful): Fill.cpp 701, 914 `f->layer_id = this->id() -
        // this->object()->get_layer(0)->id()`: a layer of the live object keeps the id of the object's first layer for
        // it, which is the raft's layer count (PrintObjectSlice.cpp 37-60). `=0`: 0, so the fill of an object on a
        // raft took its angle from the layer's own id.
        if crate::faithful_gate("SLICED_OBJECT_FIRST_LAYER_ID") {
            if let Some(first) = layers.first().map(|layer| layer.id()) {
                for layer in layers.iter_mut() {
                    layer.set_object_first_layer_id(first);
                }
            }
        }
        let model_object = object.model_object(print);
        let trafo_centered = object.trafo_centered();
        let volumes: Vec<(TriangleMesh, [f64; 12], bool)> = model_object
            .volumes
            .iter()
            .filter(|volume| volume.is_model_part() || volume.is_negative_volume())
            .map(|volume| {
                (volume.mesh().to_triangle_mesh(), rows12(&volume.get_matrix(false, false, false, false)), volume.is_negative_volume())
            })
            .collect();
        // A belt printer slices in a turned frame; every other printer in the one of trafo_centered().
        let trafo_sliced = object.trafo_sliced(print);
        let belt_frame = crate::engine::engine().belt(print.config()).map(|_| (rows12(&trafo_sliced), object.m_belt_global_z_offset));
        let seam = seam_facets(model_object, &trafo_sliced);
        let painting = if crate::engine::engine().seam_placer_reads_exact_paint() { seam_painting(model_object, &trafo_sliced) } else { None };
        let seam_modifiers = seam_modifiers(print, &object, model_object, &layers)?;
        let params = object.slicing_parameters();
        let shares_regions = k > 0
            && match (&print.m_objects[k - 1].m_shared_regions, &object.m_shared_regions) {
                (Some(previous), Some(own)) => std::rc::Rc::ptr_eq(previous, own),
                _ => false,
            };
        // One live object for each instance, or one for all of them.
        let one_for_all = !crate::engine::engine().finishes_applied_print();
        for instance in &object.instances()[..if one_for_all { 1 } else { object.instances().len() }] {
            let mut live = PrintObject::new();
            live.print_object_id = Some(k);
            live.loaded_slicing = loaded.is_some();
            live.support_layers.clone_from(&support_layers);
            if one_for_all {
                live.placed_instances = object
                    .instances()
                    .iter()
                    .map(|instance| PlacedInstance { model_instance: instance.model_instance, shift: (instance.shift.x, instance.shift.y) })
                    .collect();
            }
            live.config = config.clone();
            live.model_object_id = object.m_model_object;
            live.label_id = model_object.instances[instance.model_instance].get_labeled_id();
            live.instance_shift = Some((instance.shift.x, instance.shift.y));
            live.paint_frame_offset = Some((object.center_offset().x, object.center_offset().y));
            live.slice_center_offset = (
                object.center_offset().x as f64 * crate::libslic3r::scaling_factor(),
                object.center_offset().y as f64 * crate::libslic3r::scaling_factor(),
            );
            live.occlusion_volumes = Some((volumes.clone(), rows12(&trafo_centered)));
            live.instance_trafo = Some(rows12(&model_object.instances[object.instances()[0].model_instance].get_matrix(false, false, false, false)));
            live.seam_facets = seam.clone();
            live.seam_painting = painting.clone();
            live.seam_modifiers = seam_modifiers.clone();
            live.zero_gap_supports = zero_gap_supports.clone();
            live.conformal_modifier_islands = conformal_modifier_islands.clone();
            live.num_total_filaments = filaments;
            live.engine_plan = sliced.engine_plan.clone();
            live.object_size = Some(object.m_size);
            live.default_shell_layers = default_shell_layers;
            live.mm_painted = object.is_mm_painted(print);
            live.belt_frame = belt_frame;
            live.belt_floor = object.slicing_parameters().belt_floor;
            if params.has_raft() {
                live.raft_lift = Some((params.raft_layers(), params.object_print_z_min));
                live.raft_gap_object = params.gap_raft_object;
            }
            out.push(SlicedObject {
                object: live,
                applied: k,
                regions: regions.clone(),
                gradient_volume_ids: gradient_volume_ids.clone(),
                layers: layers.clone(),
                shares_regions,
                bounding_box: object.bounding_box(),
            });
        }
        print.m_objects.insert(k, object);
    }
    print.base.base.m_status_callback = status_callback;
    Ok((out, thrown))
}

/// What the slicing of each print object told (cli_plate_print.cpp:577-612, the callback of the front end). The port slices the
/// objects before it validates the plate; the live print tells the lines where `Print::process()` slices.
#[derive(Default)]
pub(super) struct ToldSlicing(Arc<std::sync::Mutex<Vec<Vec<SlicingLine>>>>);

impl ToldSlicing {
    fn listen(&self, print: &mut pf::Print) {
        let lines = self.0.clone();
        // An engine with steps of its own after the slices (`Engine::make_slices_compensated`) tells the percentages it gives;
        // the port's shared start of the slicing tells Bambu Studio's.
        let own_steps = crate::engine::engine().make_slices_compensated().is_some();
        print.base.base.set_status_callback(Arc::new(move |line: &SlicingStatus| {
            let told = if line.flags & SlicingStatus::UPDATE_PRINT_OBJECT_STEP_WARNINGS != 0 {
                SlicingLine::Warning(StepWarning {
                    message: line.text.clone(),
                    message_type: line.message_type,
                    warning_level: line.warning_level,
                    step: line.warning_step,
                    object: Some(line.warning_object_id),
                })
            } else {
                match usize::try_from(line.percent) {
                    Ok(percent) if !own_steps => SlicingLine::Status(percent, line.text.clone()),
                    _ => return,
                }
            };
            if let Some(object) = lines.lock().unwrap_or_else(|e| e.into_inner()).last_mut() {
                object.push(told);
            }
        }));
    }

    /// The lines that follow are those of the next print object.
    fn start_object(&self) {
        let engine = crate::engine::engine();
        let first = if engine.make_slices_compensated().is_some() { engine.slicing_status_percents() } else { &[] };
        let lines = first.iter().map(|&percent| SlicingLine::Status(percent, "Slicing mesh".to_owned())).collect();
        self.0.lock().unwrap_or_else(|e| e.into_inner()).push(lines);
    }

    /// The next print object is not sliced and tells nothing.
    fn start_loaded_object(&self) {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).push(Vec::new());
    }

    pub(super) fn take(&self) -> Vec<Vec<SlicingLine>> {
        std::mem::take(&mut *self.0.lock().unwrap_or_else(|e| e.into_inner()))
    }
}

/// PrintObject.cpp 1188-1201 (7aff212): the islands of the conformal modifiers of each printing region, by layer. The C++
/// reads them in `infill()`, where the live object no longer has the parts of the model. Gate CONFORMAL_MODIFIERS (`=0`:
/// none, as before).
fn conformal_modifier_islands(object: &pf::PrintObject, print: &pf::Print) -> Vec<Vec<Vec<crate::geometry::ExPolygon>>> {
    // The setting is Bambu Studio's alone.
    let conformal = |region_id: usize| {
        let region = object.printing_region(region_id);
        let region = region.borrow();
        region.config().has("conformal_infill") && region.config().opt_bool("conformal_infill")
    };
    let regions = object.num_printing_regions();
    let Some(first) = object.layers().first() else { return Vec::new() };
    if !(0..regions).any(conformal) || !crate::faithful_gate("CONFORMAL_MODIFIERS") {
        return Vec::new();
    }
    let lid0 = first.id();
    let nlid = object.layers().iter().map(|layer| layer.id() - lid0 + 1).max().unwrap_or(0);
    (0..regions)
        .map(|region_id| match conformal(region_id) {
            true => crate::print_object::faithful::conformal_modifier_islands(object, print, region_id, nlid, lid0),
            false => Vec::new(),
        })
        .collect()
}

/// The project's own settings as the file states them.
fn embedded_settings(input: &Path) -> Result<Option<String>> {
    let file = fs::File::open(input).with_context(|| format!("Failed to open 3MF file: {input:?}"))?;
    let mut archive = zip::ZipArchive::new(file).with_context(|| format!("Failed to read 3MF ZIP: {input:?}"))?;
    let Ok(mut entry) = archive.by_name("Metadata/project_settings.config") else { return Ok(None) };
    let mut text = String::new();
    entry.read_to_string(&mut text).context("Failed to read the project's settings")?;
    Ok(Some(text))
}

/// The prime tower's place is one entry per plate, read with get_at(m_plate_index) (Print.cpp 2213). Print::apply leaves the
/// engine's own place to a plate the settings have no entry for (PrintApply.cpp 248-259). Gate PRINT_APPLY_PLATE_INDEX (`=0`:
/// such a plate has the first entry of the settings).
pub(super) fn tower_place_of_plate(applied: &pf::Print, full: &DynamicPrintConfig, plate_index: usize, print_config: &mut crate::print_config::PrintConfig) -> Result<()> {
    if plate_index == 0 {
        return Ok(());
    }
    let of_apply = crate::faithful_gate("PRINT_APPLY_PLATE_INDEX");
    for key in ["wipe_tower_x", "wipe_tower_y"] {
        let option = if of_apply { applied.m_config.option(key) } else { full.option(key) };
        let Some(values) = option.and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionFloats>()) else { continue };
        // ConfigOptionVector::get_at: the first entry past the end.
        if let Some(&value) = values.values.get(plate_index).or(values.values.first()) {
            let place = if key == "wipe_tower_x" { &mut print_config.wipe_tower_x } else { &mut print_config.wipe_tower_y };
            *place = value;
        }
        if of_apply {
            // The value itself: its text has six digits, and the place that OrcaSlicer fitted is a `float`.
            print_config.engine_options.set_key_value(key, crate::config::ConfigOption::clone(values));
        }
    }
    Ok(())
}

/// Whether `input` is sliced by [`slice_project`]: a project with its settings that the engine reads, sliced as it is.
pub(super) fn takes(input: &Path, settings_override: Option<&Path>, job: &CliJobSettings<'_>) -> Result<bool> {
    Ok(crate::engine::engine().slices_project_from_model()
        && crate::faithful_gate("PROJECT_MODEL_PATH")
        && (settings_override.is_none() || crate::faithful_gate("PROJECT_PATH_TAKES_SETTINGS_FILE"))
        && job.nozzle.is_none()
        && threemf_settings_are_read(input)?
        && embedded_settings(input)?.is_some())
}

/// The plate a call slices (`plate_id` of src/cli_slice_plate.cpp `slice_one_plate`): 0 for the call without a
/// plate, which loads the whole file, slices the first plate's instances and lays no plate's own settings; N for
/// plate N of `--slice N`, loaded alone.
#[derive(Clone, Copy)]
struct PlateCall {
    plate_id: i32,
    /// `--slice`: the plate's objects are checked against the bed, and the plate's figures are kept for result.json.
    slice_mode: bool,
    /// The run loaded the file once with every plate, and plate `plate_id` is one of several it slices out of that
    /// load (`--slice 0` on several plates: src/cli_slice_run.cpp:170-172 prepares with plate 0, 261 slices each
    /// plate by its number).
    whole_file: bool,
    /// The plate is not the first the run slices out of its one load: what the load reports is reported already.
    later_plate: bool,
    /// `outcome.pre_check`: the plate goes up to its slice only.
    pre_check: bool,
    /// The settings of every plate were checked when the run loaded the file.
    checked: bool,
    /// The plate's place among those the run slices, for its progress; none is said without `--slice`.
    progress: Option<ProgressPlate>,
    /// `outcome.prepare_pass` (src/cli_slice_run.cpp:170-172): the call ends when the run's steps are done.
    prepare_pass: bool,
}

impl PlateCall {
    /// The call without a plate.
    const WHOLE: Self = Self { plate_id: 0, slice_mode: false, whole_file: false, later_plate: false, pre_check: false, checked: false, progress: None, prepare_pass: false };

    /// `std::max(0, plate_id - 1)`: the plate's place in the file's list.
    fn index(self) -> usize {
        (self.plate_id.max(1) - 1) as usize
    }

    /// The plate the file is loaded with: 0 loads every plate.
    fn loaded_plate(self) -> i32 {
        if self.whole_file {
            0
        } else {
            self.plate_id
        }
    }
}

/// The loaded project of a call: its own, or the one the run keeps for its plates.
enum Loaded<'a> {
    Own(Box<ImportedProject>),
    Kept(&'a ImportedProject),
}

impl std::ops::Deref for Loaded<'_> {
    type Target = ImportedProject;
    fn deref(&self) -> &ImportedProject {
        match self {
            Loaded::Own(project) => project,
            Loaded::Kept(project) => project,
        }
    }
}

/// The project once the steps of the run are done (src/cli_slice_plate.cpp:783-808).
pub(super) struct PreparedProject {
    model: Model,
    steps: run_steps::PreparedRun,
}

impl ImportedProject {
    /// The objects the run loaded: the project's, and those of the model files after it.
    pub(super) fn run_model(&self) -> &Model {
        self.with_model_files.get().unwrap_or(&self.model)
    }

    /// The same, for the steps that change it before the run's own.
    pub(super) fn run_model_mut(&mut self) -> &mut Model {
        match self.with_model_files.get_mut() {
            Some(model) => model,
            None => &mut self.model,
        }
    }

    /// The places of the model each `--replace-filament` changed.
    pub(super) fn replaced_places(&self) -> &[i32] {
        self.replaced_places.get().map_or(&[], Vec::as_slice)
    }

    /// src/cli_load_slice_inputs.cpp:197-215: the model files after the project, once in a run.
    fn load_model_files(&self, job: &CliJobSettings<'_>) -> Result<()> {
        let Some(steps) = job.run_steps.filter(|steps| steps.has_model_files_after_project() && self.with_model_files.get().is_none()) else {
            return Ok(());
        };
        // The C++ loads them into the project's own model.
        let mut model = crate::object_id::with_ids_given_back(|| self.model.clone_with_backup_ids());
        steps.load_model_files_after_project(&mut model)?;
        // src/cli_load_slice_inputs.cpp:1390: after the model files are loaded, so that theirs are replaced too.
        self.replaced_places.get_or_init(|| replace_filaments_on(&mut model, job));
        self.with_model_files.get_or_init(|| model);
        Ok(())
    }

    /// The plates of the run where an arrangement over every plate or a positions file made them (`RunPlatePlan::plan`).
    fn plan(&self) -> Option<&cli_plate_plan::ProjectPlan> {
        self.prepared.get().and_then(|prepared| prepared.steps.plan.as_ref())
    }

    /// Where plate `plate_id` stands in the scene of the run (`RunPlate::origin`); 0 is the whole run.
    fn plate_origin(&self, plate_id: i32) -> (f64, f64) {
        let Ok(index) = usize::try_from(plate_id - 1) else { return (0., 0.) };
        self.plan().and_then(|plan| plan.origins.get(index).copied()).unwrap_or_else(|| PlateLayout::of(self).grid_origin(index))
    }
}

impl PlateCall {
    /// The plate as the run's steps see it.
    fn run_plate(self, project: &ImportedProject) -> run_steps::RunPlate {
        let plate_id = self.loaded_plate();
        run_steps::RunPlate {
            slice_mode: self.slice_mode,
            slice_plate: if self.slice_mode { plate_id } else { 0 },
            plate_id,
            plate_count: project.plates.len().max(1) as i32,
            origin: project.plate_origin(plate_id),
            sliced_filament_count: usize::try_from(plate_id - 1).ok().and_then(|k| project.plates.get(k)).map_or(0, |plate| plate.slice_filaments_info.len()),
            ..Default::default()
        }
    }
}

/// The plate of a call: its instances of `model`, the project's or the one the run's steps made of it
/// (src/cli_load_project_archive.cpp:858-888): a plate loaded alone has every instance of the model; with every plate loaded, each
/// has its members.
fn plate_of_call(project: &ImportedProject, model: &Model, call: PlateCall) -> Model {
    let mut plate = threemf_model_for_print(&scene_of_call(project, model, call));
    for instance in plate.objects.iter_mut().flat_map(|object| object.instances.iter_mut()) {
        // src/cli_load_slice_inputs.cpp `finish_loaded_geometry`
        instance.use_loaded_id_for_label = true;
    }
    plate
}

/// The plate of a call with the objects on it that do not print.
fn scene_of_call(project: &ImportedProject, model: &Model, call: PlateCall) -> Model {
    let layout = PlateLayout::of(project);
    let plate_index = call.index();
    let mut scoped = if let Some(members) = project.plan().and_then(|plan| plan.members.get(plate_index)) {
        // src/cli_slice_plate.cpp:320-325
        layout.scope(model, Some(members.clone()), project.plate_origin(plate_index as i32 + 1))
    } else if let Some(plate) = project.assembled.get(plate_index) {
        // The plates of an assemble list are not in the grid yet.
        let first = project.assembled[..plate_index].iter().map(|plate| plate.objects).sum::<usize>();
        let members = (first..first + plate.objects).flat_map(|oi| (0..model.objects[oi].instances.len()).map(move |ii| (oi, ii))).collect();
        layout.scope(model, Some(members), (0., 0.))
    } else if call.loaded_plate() > 0 || project.plates.len() <= 1 {
        // Every instance is on it, those of the model files after the project too (src/cli_load_slice_inputs.cpp:217-219).
        layout.scoped_whole(model, plate_index)
    } else {
        // The members are those of the load.
        layout.scope(model, Some(layout.members(&project.model, &project.plates, plate_index)), layout.grid_origin(plate_index))
    };
    // src/cli_plate_print.cpp:197: the plate whose custom G-code per layer the print reads (Print.cpp 517-518).
    scoped.curr_plate_index = plate_index as i32;
    scoped
}

/// The objects on the plate of which nothing prints, each with its place among the plate's objects: the checks of the plate and
/// result.json take every object of the model (src/cli_plate_arrange.cpp:118-160, src/cli_plate_report.cpp:184-207).
fn objects_left_out(project: &ImportedProject, model: &Model, call: PlateCall) -> Vec<(usize, ModelObject)> {
    let prints = |object: &ModelObject| object.instances.iter().any(|instance| instance.printable);
    if !crate::faithful_gate("PROJECT_UNPRINTABLE_OBJECTS_REPORTED") || !model.objects.iter().any(prints) || model.objects.iter().all(prints) {
        return Vec::new();
    }
    let scene = crate::object_id::with_ids_given_back(|| scene_of_call(project, model, call));
    // A plate without a printable object keeps them all.
    if !scene.objects.iter().any(prints) {
        return Vec::new();
    }
    scene.objects.into_iter().enumerate().filter(|(_, object)| !prints(object)).collect()
}

/// The project as the run loads it: the objects of plate `plate_id` alone, every plate's when it is 0, and what
/// the engine left out of the file's settings said once (src/cli_load_project_archive.cpp:141-144).
///
/// `failed` gets what result.json says of a plate that fails from here on (`PlateOutcome`).
fn load_project(input: &Path, call: PlateCall, job: &CliJobSettings<'_>, failed: &mut FailedPlate) -> Result<ImportedProject> {
    let (plate_id, slice_mode) = (call.loaded_plate(), call.slice_mode);
    info!("Loading 3MF...");
    // Gate PERCENT_LINE_WIDTHS (faithful): `=0` reads "100%" as the engine's loader does.
    let converted = if crate::faithful_gate("PERCENT_LINE_WIDTHS") { super::cli_percent_widths::converted_project(input)? } else { None };
    let input = converted.as_ref().map_or(input, |converted| converted.path.as_path());
    let mut project = load_bbs_plate_and_config(input, plate_id)?;
    if job.skip_modified_gcodes {
        for info in project.model.plates_custom_gcodes.values_mut() {
            info.gcodes.retain(|item| item.gcode_type != crate::custom_g_code::Type::Custom);
        }
    }
    super::cli_run_steps::pipe_before_plates(false);
    failed.unknown_settings = project.substitutions.unrecogized_keys.clone();
    if let Some(load_project_settings) = crate::engine::engine().load_project_settings() {
        let loaded = load_settings_of_engine(input, &mut project, slice_mode, job, load_project_settings).inspect_err(|error| {
            if let Some(refusal) = error.downcast_ref::<ProjectRefusal>() {
                failed.settings_replaced_by_presets.clone_from(&refusal.replaced);
                failed.replaced_values.file.clone_from(&refusal.replaced_file_values);
            }
        })?;
        failed.settings_replaced_by_presets = loaded.replaced.clone();
        failed.replaced_values.file = loaded.replaced_file_values.clone();
        project.loaded = Some(loaded);
        check_plate_number(&project, plate_id, slice_mode)?;
    } else if crate::faithful_gate("PROJECT_UNKNOWN_SETTINGS_EVENT") {
        engine_events::emit_config_substitutions(&project.substitutions, "3mf:project_settings.config");
    }
    if super::other_app_project(input).is_empty() {
        super::cli_run_steps::normative_check(&project.config, slice_mode)?;
    }
    if !job.run_steps.is_some_and(|steps| steps.has_model_files_after_project()) {
        project.replaced_places = replace_filaments_on(&mut project.model, job).into();
    }
    if let Some(steps) = job.project_settings.filter(|_| !project.model.objects.is_empty()) {
        let embedded = embedded_settings(input)?.context("The 3MF has no project settings")?;
        let plate = crate::object_id::with_ids_given_back(|| plate_of_call(&project, &project.model, call));
        let (loaded, _) = project_settings_as_loaded(input, &project, &plate, call, &embedded, job, failed)?;
        project.as_loaded = Some(settle_project_settings(&mut project, loaded, plate_id, slice_mode, job, steps, failed)?);
    }
    project.converted = converted;
    Ok(project)
}

/// src/cli_load_slice_inputs.cpp:1355-1373 `replace_on_model`: the places each `--replace-filament` changed.
fn replace_filaments_on(model: &mut Model, job: &CliJobSettings<'_>) -> Vec<i32> {
    job.replace_filaments.iter().map(|&(from, to)| replace_filament::replace_filament_on_model(model, from, to)).collect()
}

/// src/cli_load_project_archive.cpp:827-840: `--plate` past the plates the file has. `--slice` checked its plate before the load.
fn check_plate_number(project: &ImportedProject, plate_id: i32, slice_mode: bool) -> Result<()> {
    let plate_count = project.plates.len();
    if slice_mode || plate_id <= 0 || plate_count >= plate_id as usize {
        return Ok(());
    }
    emit_slicer_event(&serde_json::json!({"event": "input_error", "tag": "PlateOutOfRange", "requested_plate": plate_id, "plate_count": plate_count,
        "message": format!("--plate {plate_id} but the 3MF has only {plate_count} plate(s)")}));
    Err(run_steps::RunStepRefusal::new(crate::utils::CLI_INVALID_PARAMS, format!("--plate {plate_id} but 3MF only has {plate_count} plate(s)")).into())
}

/// `--arrange 1` places the prime towers itself: a project's saved places are taken as they are.
fn arrange_forced(job: &CliJobSettings<'_>) -> bool {
    job.run_steps.is_some_and(|steps| steps.switches().arrange_forced)
}

/// src/cli_load_project_archive.cpp:128-151 and the engine's own steps on the project's settings after them.
fn load_settings_of_engine(
    input: &Path, project: &mut ImportedProject, slice_mode: bool, job: &CliJobSettings<'_>, load_project_settings: crate::engine::LoadProjectSettings,
) -> Result<LoadedSettings> {
    let input_text = input.to_str().context("The project's path is not UTF-8")?;
    let embedded = embedded_settings(input)?.context("The 3MF has no project settings")?;
    let file_settings: serde_json::Value = serde_json::from_str(embedded.trim_start_matches('\u{feff}')).context("Failed to parse 3MF settings JSON")?;
    // The engine's defaults with the file's settings over them.
    let mut config = DynamicPrintConfig::new();
    config.apply(&DynamicPrintConfig::full_print_config(), true)?;
    config.apply(&project.config, true)?;
    for converted in crate::engine::engine().convert_flow_type_spelling(&mut config, &mut project.substitutions) {
        emit_slicer_event(&serde_json::json!({"event": "config_normalized", "tag": "FlowTypeSpellingConverted", "source": "3mf:project_settings.config",
            "opt_key": converted.key, "old_value": converted.old_value, "new_value": converted.new_value, "message": converted.message}));
    }
    engine_events::emit_config_substitutions(&project.substitutions, "3mf:project_settings.config");
    let metadata = read_zip_member(input, "3D/3dmodel.model").map(|xml| model_metadata(&String::from_utf8_lossy(&xml))).unwrap_or_default();
    let application = metadata.get("Application").map_or("", String::as_str);
    let own_application = crate::engine::engine().project_reader().applications.iter().any(|prefix| application.starts_with(prefix));
    let mut loaded = load_project_settings(ProjectLoad {
        input: input_text,
        file_settings: &file_settings,
        config,
        model: &mut project.model,
        substitutions: &mut project.substitutions,
        file_version: &project.file_version,
        metadata: &metadata,
        own_application,
        as_saved: job.project_settings_as_saved,
        printer_not_in_engine: &|printer_model| job.printer_not_in_engine.and_then(|refusal| refusal(printer_model)),
        slice_mode,
        allow_newer_file: job.allows.newer_file,
    })?;
    if loaded.over_presets && !arrange_forced(job) {
        let one_plate = slice_mode && job.run_steps.is_some_and(|steps| steps.has_model_files_after_project());
        tower_positions_per_plate(&mut loaded.config, if one_plate { 1 } else { project.plates.len().max(1) });
    }
    Ok(loaded)
}

/// src/cli_load_slice_inputs.cpp:137-180 `put_project_towers_inside_plate`: each loaded plate's saved prime tower
/// back inside the plate the settings describe now, as Bambu Studio does when it opens a project: every plate of a
/// call without a plate, the one plate of a call that names it. `plate` holds the instances of the call's plate.
/// Gate PROJECT_TOWERS_OF_EVERY_PLATE (`=0`: the call's plate only, as before).
fn put_project_towers_inside_plate(file: &mut DynamicPrintConfig, project: &ImportedProject, plate: &Model, call: PlateCall) {
    if let Some(model) = project.with_model_files.get().filter(|_| call.slice_mode) {
        // The plates are not planned yet (src/cli_load_project_archive.cpp:877, src/cli_load_slice_inputs.cpp:219-220): the
        // run is one plate, which every instance is on.
        let whole = crate::object_id::with_ids_given_back(|| threemf_model_for_print(model));
        cli_put_tower_inside_plate(file, &whole, 0, 1);
        return;
    }
    let count = project.plates.len().max(1);
    let layout = PlateLayout::of(project);
    for index in 0..count {
        if index == call.index() {
            cli_put_tower_inside_plate(file, plate, index, count);
        } else if call.loaded_plate() == 0 && crate::faithful_gate("PROJECT_TOWERS_OF_EVERY_PLATE") {
            let other = crate::object_id::with_ids_given_back(|| threemf_model_for_print(&layout.scoped(&project.model, &project.plates, index)));
            cli_put_tower_inside_plate(file, &other, index, count);
        }
    }
}

/// The settings of the run as `Print::apply` takes them, and what the run keeps of the steps before it.
struct ProjectSettings {
    value: serde_json::Value,
    config_block: Option<serde_json::Value>,
    print_variant_index: Vec<i32>,
    /// The prime tower's place before it was fitted into the plate.
    fitted_tower: Option<crate::engine::FittedTower>,
    /// `m_ori_full_print_config` (PrintApply.cpp:1453)
    ori_full_print_config: Option<DynamicPrintConfig>,
    machine_rows: MachineRows,
    /// The engine ships no presets for the project and the load did not lay it over presets either: its settings lie
    /// over the command line's own defaults.
    flat: bool,
    /// The settings of the file that the presets replaced on load, and the file's values of them
    /// (src/cli_load_project_archive.cpp:362-371).
    replaced: Vec<String>,
    replaced_file_values: std::collections::BTreeMap<String, Vec<String>>,
    /// The file's lists that index its values per nozzle variant (src/cli_load_project_archive.cpp:391-397).
    file_variant_index: std::collections::BTreeMap<String, Vec<String>>,
    /// The parent the settings file names, where its values came in (src/cli_named_presets.cpp:119-147).
    file_parent: Option<String>,
    /// The settings before the steps that lead to `Print::apply`.
    loaded: DynamicPrintConfig,
    /// The filament maps the exported project states for the plate.
    plate_maps: super::run_exports::PlateMaps,
    /// The keys whose custom G-code named a placeholder of another version, and how often.
    aliased: Option<(Vec<String>, usize)>,
    /// The pattern of a calibration that prints one in place of the plate.
    calibration_model: Option<Model>,
    settings_summary: Option<(f32, i32, f32)>,
}

/// A settings file given with `--config`, as `load_json_config` reads it over the settings of the project
/// (src/cli_load_slice_inputs.cpp:271-331).
struct SettingsOfFile {
    settings: serde_json::Value,
    relative_extrusion: Option<bool>,
    /// The file states a nozzle for each filament.
    nozzle_map: bool,
    /// The name of a machine file.
    machine_name: Option<String>,
    /// The parent the file names, where the run resolved it and laid the file over its values.
    parent: Option<String>,
}

/// src/cli_json_config.cpp:117-160 `load_json_config`: of a list, the entries that are text or numbers make the value, a
/// number as `std::to_string(double)` writes it, and every other entry is left out; a list with nothing left sets
/// nothing. A number or a truth value alone is read as its text. `filament_nozzle_map` has a reading of its own
/// (97-111, 163-190). Gate PROJECT_FILE_VALUE_FORMS (`=0`: such a value of a project's settings file is not read, as
/// before).
fn file_values_as_load_json_config_reads(settings: &mut serde_json::Value) {
    use serde_json::Value;
    let Some(map) = settings.as_object_mut() else { return };
    let mut emptied = Vec::new();
    for (key, value) in map.iter_mut() {
        if key == "filament_nozzle_map" {
            continue;
        }
        match value {
            Value::Array(items) if items.iter().any(|item| !item.is_string()) && !items.iter().any(Value::is_array) => {
                let parts: Vec<Value> = items
                    .iter()
                    .filter_map(|item| match item {
                        Value::String(text) => Some(Value::String(text.clone())),
                        Value::Number(number) => Some(Value::String(format!("{:.6}", number.as_f64()?))),
                        _ => None,
                    })
                    .collect();
                if parts.is_empty() {
                    emptied.push(key.clone());
                } else {
                    *value = Value::Array(parts);
                }
            }
            Value::Number(_) | Value::Bool(_) => {
                if let Some(token) = external_profile_token(value) {
                    *value = Value::String(token);
                }
            }
            _ => {}
        }
    }
    for key in emptied {
        map.remove(&key);
    }
}

/// The settings of `--config` as the front end reads them. `report`: what the reading found goes to stdout.
///
/// Gate PROJECT_FILE_LOAD_JSON_CONFIG (faithful): the reading is [`load_json_config`], and a key the engine does not know is
/// left out. `=0`: only the forms of the values are read as it does, and nothing is reported.
fn settings_of_file(path: &Path, job: &CliJobSettings<'_>, report: bool) -> Result<SettingsOfFile> {
    let mut settings = settings_file::read_json_config(path, report).unwrap_or_else(|| serde_json::Value::Object(Default::default()));
    if crate::faithful_gate("PROJECT_FILE_LOAD_JSON_CONFIG") {
        // The nozzle map has a reading of its own below.
        let nozzle_map = settings.as_object_mut().and_then(|map| map.remove("filament_nozzle_map"));
        let (read, unknown) = settings_file::load_json_config_and_unknown(path, settings, report);
        settings = read;
        if let Some(map) = settings.as_object_mut() {
            unknown.iter().for_each(|key| drop(map.remove(key)));
            map.extend(nozzle_map.map(|value| ("filament_nozzle_map".to_owned(), value)));
        }
    } else if crate::faithful_gate("PROJECT_FILE_VALUE_FORMS") {
        file_values_as_load_json_config_reads(&mut settings);
    }
    let machine_name = (settings.get("type").and_then(|v| v.as_str()) == Some("machine"))
        .then(|| settings.get("name").and_then(|v| v.as_str()).map(str::to_owned))
        .flatten();
    apply_load_from_json_fan_fallbacks(&mut settings);
    let relative_extrusion = settings.get(EXTRUSION_MODE).and_then(|requested| external_extrusion_mode(path, requested));
    let nozzle_map = crate::engine::engine().front_end_maps_filaments_to_nozzles() && read_external_nozzle_map(&mut settings);
    let parent = job.apply_file_parent(Some(path), &mut settings)?;
    Ok(SettingsOfFile { settings, relative_extrusion, nozzle_map, machine_name, parent })
}

fn config_text(config: &DynamicPrintConfig, key: &str) -> String {
    config.option(key).and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionString>()).map(|o| o.value.clone()).unwrap_or_default()
}

/// CLIUtils.cpp:491-497 (7aff212) `is_hex_colour`: "#RRGGBB" or "#RRGGBBAA".
fn is_hex_colour(colour: &str) -> bool {
    let bytes = colour.as_bytes();
    (bytes.len() == 7 || bytes.len() == 9) && bytes[0] == b'#' && bytes[1..].iter().all(u8::is_ascii_hexdigit)
}

/// CLIUtils.cpp:499-507 (7aff212) `find_invalid_filament_colour`
fn find_invalid_filament_colour(colours: &[String], allow_empty: bool) -> Option<usize> {
    colours.iter().position(|colour| if colour.is_empty() { !allow_empty } else { !is_hex_colour(colour) })
}

/// src/cli_load_project_archive.cpp:1275-1326 (the front end for 7aff212, gate PIN_7AFF212_CLI), before the presets are
/// laid under the project: its filament colours must be #RRGGBB or #RRGGBBAA when the file is loaded with every plate
/// (BambuStudio.cpp 2224-2234), and its filament lists must fit together (2541-2550, the length rule of
/// PresetBundle::load_config_file_config, on the values the file itself states).
fn check_project_filaments(file: &DynamicPrintConfig, file_settings: &serde_json::Value, call: PlateCall) -> Result<()> {
    use crate::config::ConfigOptionStrings;
    let colours = file.option("filament_colour").and_then(|o| o.as_any().downcast_ref::<ConfigOptionStrings>());
    if let Some(colours) = colours.filter(|_| call.loaded_plate() == 0) {
        if let Some(index) = find_invalid_filament_colour(&colours.values, false) {
            let why = format!(
                "The project's filament {} has the colour \"{}\"; a filament colour must be #RRGGBB or #RRGGBBAA. Fix it in Bambu Studio, \
                 or slice one plate",
                index + 1,
                colours.values[index]
            );
            return Err(ProjectRefusal::new(crate::utils::CLI_INVALID_VALUES_IN_3MF, &why).into());
        }
    }
    let mut file_lengths = DynamicPrintConfig::new();
    for key in ["extruder_variant_list", "filament_colour", "filament_extruder_variant", "filament_self_index"] {
        let Some(values) = file_settings.get(key).and_then(serde_json::Value::as_array) else { continue };
        let values: Vec<String> = values.iter().map(|v| v.as_str().map_or_else(|| v.to_string(), str::to_owned)).collect();
        if key == "filament_self_index" {
            // Only how many there are counts (std::atoi in the C++).
            let ints = values.iter().map(|v| v.trim().parse().unwrap_or(0)).collect();
            file_lengths.set_key_value(key, Box::new(crate::config::ConfigOptionInts::from_values(ints)));
        } else {
            file_lengths.set_key_value(key, Box::new(ConfigOptionStrings::from_values(values)));
        }
    }
    if !crate::print_config::config_def::filament_variant_lengths_valid(&file_lengths) {
        let why = "The project's filament settings do not fit together: filament_extruder_variant and filament_self_index do not hold \
                   one entry per filament. Open and save the project in Bambu Studio";
        return Err(ProjectRefusal::new(crate::utils::CLI_DATA_FILE_ERROR, why).into());
    }
    Ok(())
}

/// The settings of a run before the plate's own and its flags: a project's own as this engine loads them, and what the presets and
/// the settings files of the command line put over them, or those files alone for the plates of an assemble list.
#[derive(Clone, Default)]
pub(super) struct AsLoaded {
    pub(super) value: serde_json::Value,
    /// The settings lie over the command line's own defaults ([`ProjectSettings::flat`]).
    pub(super) flat: bool,
    pub(super) replaced: Vec<String>,
    pub(super) replaced_file_values: std::collections::BTreeMap<String, Vec<String>>,
    file_variant_index: std::collections::BTreeMap<String, Vec<String>>,
    file_parent: Option<String>,
    /// A settings file states a nozzle for each filament.
    pub(super) nozzle_map_supplied: bool,
    /// The settings file is another printer's.
    pub(super) printer_change: bool,
    /// `project_loaded_like_desktop`
    rebased_on_presets: bool,
    /// The flags that putting the files together changed (`BaseSettings::flags_changed`).
    pub(super) flags_changed: std::collections::BTreeMap<String, Option<String>>,
    /// The project had this many extruders before the run moved it to another printer.
    pub(super) extruders_before_move: Option<usize>,
}

/// The settings of a run of `--load-assemble-list`: those of the presets and the settings files, as a run of model files has them.
fn settings_of_assemble_list(settings_file: Option<&Path>, project: &ImportedProject, job: &CliJobSettings<'_>) -> Result<AsLoaded> {
    let read = super::settings_without_project(settings_file.unwrap_or(Path::new("")), job, true, Some(&project.model), project.replaced_places(), |_| Ok(()))?;
    if let Some(steps) = job.run_steps {
        // src/cli_load_slice_inputs.cpp:464-471
        steps.check_assembled_filaments(crate::g_code::front_end_project_filament_count(&crate::print::full_print_config_from_settings(&read.value)))?;
    }
    Ok(AsLoaded { value: read.value, flat: true, nozzle_map_supplied: read.nozzle_map, file_parent: read.parent, flags_changed: read.flags_changed, ..Default::default() })
}

/// src/cli_load_project_archive.cpp:1160-1360: the project's settings over this engine's presets, before any file or flag of the
/// command line.
fn project_settings_as_loaded(
    input: &Path, project: &ImportedProject, plate: &Model, call: PlateCall, embedded: &str, job: &CliJobSettings<'_>, failed: &mut FailedPlate,
) -> Result<(AsLoaded, DynamicPrintConfig)> {
    let mut value: serde_json::Value = serde_json::from_str(embedded.trim_start_matches('\u{feff}')).context("Failed to parse 3MF settings JSON")?;
    // src/cli_load_project_archive.cpp:1250-1346: over the presets this engine ships, as the desktop app loads a project.
    let mut file = match &project.loaded {
        Some(loaded) => loaded.config.clone(),
        None => crate::print::full_print_config_from_settings(&value),
    };
    let stated = value.clone();
    // Config.cpp 1091-1231 (7aff212): what `load_from_json` makes of a project's settings beyond the values the file states,
    // such as the optional fan's settings and the changed settings it lists for them. Gate PROJECT_AS_READER_LOADED (`=0`:
    // the values of the file alone).
    if project.loaded.is_none() && crate::faithful_gate("PROJECT_AS_READER_LOADED") {
        // The engine's defaults the project's settings were read over are not the file's.
        let defaults = DynamicPrintConfig::full_print_config();
        let mut made = file.diff(&project.config)?;
        made.retain(|key| stated.get(key).is_some() || project.config.option(key).map(|o| o.serialize()) != defaults.option(key).map(|o| o.serialize()));
        if crate::probe_enabled("PROJECT_AS_READER_LOADED_KEYS") {
            eprintln!("read as loaded: {made:?}");
        }
        let mut read = DynamicPrintConfig::new();
        read.apply_only(&project.config, &made, true)?;
        file.apply_only(&project.config, &made, true)?;
        if let (Some(value), serde_json::Value::Object(read)) = (value.as_object_mut(), project_presets::settings_of_config(&read)) {
            value.extend(read);
        }
    }
    if project.loaded.is_none() && crate::faithful_gate("PIN_7AFF212_CLI") {
        check_project_filaments(&file, &value, call)?;
    }
    let (mut replaced, mut replaced_file_values) = (Vec::new(), std::collections::BTreeMap::new());
    let mut file_variant_index = std::collections::BTreeMap::new();
    let mut rebased_on_presets = false;
    if let Some(loaded) = &project.loaded {
        replaced = loaded.replaced.clone();
        replaced_file_values = loaded.replaced_file_values.clone();
        file_variant_index = loaded.file_variant_index.clone();
        rebased_on_presets = loaded.over_presets;
        value = project_presets::settings_of_config(&file);
        value[crate::print::SETTINGS_OF_CONFIG] = true.into();
    } else if !job.project_settings_as_saved {
        let loaded = project_presets::load_desktop_project_presets(input, &file, &stated, &project.presets, project.file_version.clone())?;
        if !call.later_plate {
            emit_slicer_event(&project_presets::desktop_load_event(&loaded, &file)?);
        }
        check_plate_number(project, call.plate_id, call.slice_mode)?;
        if let project_presets::DesktopLoad::Rebased(mut rebased) = loaded {
            replaced = project_presets::settings_replaced_by_presets(&file, &rebased)?;
            replaced_file_values = project_presets::replaced_file_values(&replaced, &file, &stated);
            file_variant_index = project_presets::file_variant_index(&file, &stated);
            project_presets::keep_file_nozzle_map(&mut rebased, &file);
            file = *rebased;
            rebased_on_presets = true;
        }
    }
    check_plate_number(project, call.plate_id, call.slice_mode)?;
    failed.settings_replaced_by_presets = replaced.clone();
    failed.replaced_values = super::ReplacedValues { file: replaced_file_values.clone(), ..Default::default() };
    // src/cli_load_project_archive.cpp:636-747, for the engine without steps of its own. Gate PROJECT_VERSION_CHECK (`=0`: a
    // project of a newer version, or for a printer the engine does not have, is sliced).
    if project.loaded.is_none() && !call.checked && !call.later_plate && crate::faithful_gate("PROJECT_VERSION_CHECK") {
        super::project_load::check_printer(&stated, &file, &|printer_model| job.printer_not_in_engine.and_then(|refusal| refusal(printer_model)))?;
        if !job.allows.newer_file {
            let version = crate::semver::slic3r_version();
            let metadata = read_zip_member(input, "3D/3dmodel.model").map(|xml| model_metadata(&String::from_utf8_lossy(&xml))).unwrap_or_default();
            super::project_load::check_project_version(&project.file_version, &metadata, &[], true, version, version)?;
        }
    }
    let shipped = if project.loaded.is_none() { project_presets::shipped_presets_config(&file)? } else { None };
    // Another program's project says so before (`threemf_is_foreign_project`). Gate PROJECT_FLAT_CONFIG_EVENT (`=0`: not told).
    if shipped.is_none()
        && project.loaded.is_none()
        && !call.later_plate
        && crate::faithful_gate("PROJECT_FLAT_CONFIG_EVENT")
        && !super::threemf_is_foreign_project(input)
    {
        emit_slicer_event(&project_presets::preset_resolution_failed_event());
    }
    // src/cli_load_slice_inputs.cpp:196-215: the files after the project, once its archive is read and checked.
    project.load_model_files(job)?;
    if project.loaded.is_none() && rebased_on_presets {
        // src/cli_load_slice_inputs.cpp:222-224: the saved tower back inside the plate.
        if !arrange_forced(job) {
            put_project_towers_inside_plate(&mut file, project, plate, call);
        }
        value = project_presets::settings_of_config(&file);
    }
    replace_filament::refuse_undefined_filament(job.replace_filaments, &file, "the project has")?;
    // src/cli_load_project_archive.cpp:373 `config = std::move(rebased)`: from there the run's configuration is the one
    // built from the presets, and what `set_default_config` laid under the file's settings
    // (src/cli_load_slice_inputs.cpp:1247) went with the configuration it replaced. A project loaded over the presets
    // whose own preset names the engine does not ship (a filament preset saved in the file, 1017-1049) has neither.
    // Gate PROJECT_REBASE_DROPS_CLI_DEFAULTS (`=0`: such a project keeps the command line's defaults, as before).
    let flat = shipped.is_none() && !(rebased_on_presets && crate::faithful_gate("PROJECT_REBASE_DROPS_CLI_DEFAULTS"));
    if let Some(shipped) = shipped {
        project_presets::add_settings_of_shipped_presets(&mut value, &file, &shipped);
    }
    let loaded = AsLoaded {
        value,
        flat,
        replaced,
        replaced_file_values,
        file_variant_index,
        rebased_on_presets,
        ..Default::default()
    };
    Ok((loaded, file))
}

/// `--config` over the project's settings (src/cli_load_slice_inputs.cpp:272-332), and `--replace-filament` after it.
fn settings_file_over_project(
    settings_file: Option<&Path>, project: &ImportedProject, file: &DynamicPrintConfig, call: PlateCall, job: &CliJobSettings<'_>, loaded: &mut AsLoaded,
) -> Result<()> {
    let value = &mut loaded.value;
    let mut relative = file.option(EXTRUSION_MODE).map(|o| o.get_bool()).transpose()?.unwrap_or(true);
    if let Some(path) = settings_file {
        let mut stated = settings_of_file(path, job, !call.later_plate)?;
        loaded.file_parent = stated.parent.take();
        loaded.printer_change = stated.machine_name.as_deref().is_some_and(|name| !name.is_empty() && name != config_text(file, "printer_settings_id"));
        relative = stated.relative_extrusion.unwrap_or(relative);
        loaded.nozzle_map_supplied = stated.nozzle_map;
        if project.loaded.is_some() {
            // The file's settings as the engine reads them, like the project's.
            let read = crate::print::full_print_config_from_settings(&stated.settings);
            let mut own = DynamicPrintConfig::new();
            let keys: Vec<String> = stated.settings.as_object().map(|map| map.keys().filter(|key| read.has(key)).cloned().collect()).unwrap_or_default();
            own.apply_only(&read, &keys, true)?;
            stated.settings = project_presets::settings_of_config(&own);
        }
        if let (Some(value), serde_json::Value::Object(stated)) = (value.as_object_mut(), stated.settings) {
            value.extend(stated);
        }
    }
    replace_filament::replace_in_settings(job.replace_filaments, project.replaced_places(), value, !call.later_plate)?;
    if value.get(EXTRUSION_MODE).is_some() || !relative {
        value[EXTRUSION_MODE] = u8::from(relative).to_string().into();
    }
    Ok(())
}

/// The steps of the front end on the project's settings, in its order: the flags, the nozzle stats, the plate's
/// filament map (src/cli_plate_settings.cpp), the legacy placeholders, and what Print::apply does first.
fn project_settings(
    input: &Path, settings_file: Option<&Path>, project: &ImportedProject, plate: &mut Model, call: PlateCall, embedded: &str, legacy_gcode: LegacyGcode<'_>, job: &CliJobSettings<'_>,
    verbose: bool, failed: &mut FailedPlate,
) -> Result<Option<ProjectSettings>> {
    let plate_index = call.index();
    let loaded = match &project.as_loaded {
        Some(loaded) => loaded.clone(),
        None => {
            let (mut loaded, file) = project_settings_as_loaded(input, project, plate, call, embedded, job, failed)?;
            settings_file_over_project(settings_file, project, &file, call, job, &mut loaded)?;
            loaded
        }
    };
    failed.settings_replaced_by_presets.clone_from(&loaded.replaced);
    failed.replaced_values = super::ReplacedValues { file: loaded.replaced_file_values.clone(), ..Default::default() };
    let AsLoaded { mut value, flat, replaced, replaced_file_values, file_variant_index, file_parent, nozzle_map_supplied, printer_change, rebased_on_presets, extruders_before_move, .. } = loaded;
    let unknown = if call.slice_mode && !job.allows.substitution && crate::faithful_gate("PROJECT_UNKNOWN_VALUES_REFUSED") { unknown_values(&project.substitutions) } else { Vec::new() };
    // A load of every plate checks the settings of each (src/cli_load_slice_inputs.cpp:690-698).
    let every_plate = call.loaded_plate() == 0 && project.plates.len() > 1 && crate::faithful_gate("PROJECT_SETTINGS_OF_EVERY_PLATE_CHECKED");
    if every_plate && !call.checked {
        let quiet = job.overrides.map(|overrides| SliceOverrides { report_rejections: &|| {}, ..*overrides });
        for plate_id in 1..=project.plates.len() as i32 {
            let mut value = value.clone();
            let _ = cli_plate_scope::apply_plate_own_settings(&mut value, &project.plates, plate_id);
            checked_job_config_of_plate(&mut value, quiet.as_ref(), None, Some((&unknown, plate_id)))?;
        }
    }
    // The settings of a run that loaded several plates have no plate's own.
    let of_run = match job.downward_printers {
        Some(_) if call.loaded_plate() == 0 && project.plates.len() > 1 => Some(checked_job_config_of_plate(&mut value.clone(), job.overrides, None, None)?),
        _ => None,
    };
    let exports = job.exports.filter(|_| !call.later_plate);
    // The exports of a run with steps read what the steps made.
    let mut settings_before_steps = exports.filter(|_| job.run_steps.is_some() && project.prepared.get().is_none()).map(|exports| (exports, value.clone()));
    let mut run_loaded = match exports.filter(|_| job.run_steps.is_none()) {
        Some(exports) => Some((exports, loaded_run(project, &value, printer_change, rebased_on_presets, call, job, flat)?)),
        None => None,
    };
    if call.pre_check {
        // A run of several plates is prepared before the check pass (src/cli_slice_run.cpp:157-191): what the exports say then
        // is not held, and stands behind what the load said.
        if let Some((exports, run)) = run_loaded.take() {
            let mut run = run;
            let config = crate::print::full_print_config_from_settings(&value);
            super::cli_filament_map::filament_map_flag_step(job.overrides, &config, !job.every_plate)?.maps.state_in(&mut run.project)?;
            let (of_load, held) = engine_events::take_held_events().into_iter().partition::<Vec<_>, _>(|record| is_said_by_load(record, project));
            of_load.iter().for_each(|record| engine_events::write_record(record));
            exports.run_loaded(run)?;
            engine_events::hold_events_behind(held);
        }
    }
    // src/cli_plate_settings.cpp:508-517: the named plate's own settings over the project's and the settings files';
    // the flags come over them below (BambuStudio.cpp 6902-6904).
    let plate_settings_event = cli_plate_scope::apply_plate_own_settings(&mut value, &project.plates, call.plate_id);
    switch_filament_switcher_off(&mut value, &job);
    let check = (!every_plate && !call.checked).then_some((&unknown[..], call.plate_id));
    let mut config = checked_job_config_of_plate(&mut value, job.overrides, None, check)?;
    // A run with settings files of its own settled them over the whole project ([`settle_project_settings`]).
    if !printer_change && (project.as_loaded.is_none() || !project.assembled.is_empty()) {
        settle_extruder_nozzle_stats(&mut config, &mut value, project.assembled.is_empty(), job.overrides)?;
    } else if let Some(rack) = super::cli_nozzle_options::CommandLineRack::of(job.overrides.map(|given| given.values), &config) {
        rack.lay(&mut config, &mut value)?;
    }
    apply_installed_nozzle_diameters(&mut config, &mut value)?;
    let maps_to_nozzles = crate::engine::engine().front_end_maps_filaments_to_nozzles();
    let own_plate = project.plates.get(plate_index);
    // src/cli_plate_settings.cpp:256-287: a move to a printer with one extruder, from one with another number of them, clears
    // the plate's own maps.
    let nozzles = config.option("nozzle_diameter").and_then(|opt| opt.as_vector_base()).map_or(0, |nozzles| nozzles.size());
    let cleared = extruders_before_move.filter(|&before| maps_to_nozzles && nozzles == 1 && before != nozzles).zip(own_plate);
    let without_maps = cleared.map(|(_, data)| plate_filament_map::without_maps(data, &mut config));
    let super::cli_filament_map::FilamentMapFlagStep { flag: map_flag, maps: mut plate_maps, .. } =
        apply_filament_map_flag(job.overrides, &mut config, &mut value, !job.every_plate, call.plate_id)?;
    if let Some((_, run)) = &mut run_loaded {
        plate_maps.state_in(&mut run.project)?;
    }
    if let Some((_, settings)) = &mut settings_before_steps {
        plate_maps.state_in_value(settings);
    }
    if let Some(plate) = &without_maps {
        plate_maps.replaces_file_maps = true;
        if plate_maps.mode.is_empty() {
            plate_maps.mode = crate::config::ConfigOptionResolver::option(&plate.config, "filament_map_mode").and_then(|mode| mode.serialize().ok()).unwrap_or_default();
        }
    }
    if maps_to_nozzles {
        let data = without_maps.as_ref().or(own_plate);
        let settled = if map_flag == FilamentMapFlag::Applied {
            plate_filament_map::mirror_filament_map(&mut config);
            true
        } else {
            data.map_or(Ok(false), |data| plate_filament_map::apply_plate_filament_map(data, &mut config, map_flag == FilamentMapFlag::ModeOnly))?
        };
        let count = crate::g_code::front_end_project_filament_count(&config);
        crate::g_code::front_end_align_per_filament_maps(&mut config, count);
        let automatic = map_flag != FilamentMapFlag::NotGiven && !plate_filament_map::is_manual(&config);
        if plate_filament_map::finish_nozzle_mapping(&mut config, nozzle_map_supplied, settled || automatic, verbose)? {
            use crate::config::ConfigBase;
            plate_maps.filament_map = crate::gcode::wipe_tower::cfg_ints(&config, "filament_map");
            plate_maps.mode = config.opt_serialize("filament_map_mode")?;
        }
        plate_filament_map::publish_maps(&config, &mut value)?;
    } else if crate::engine::engine().front_end_filament_map_rules().is_some_and(|rules| rules.plate_map_is_reported) {
        if let Some(data) = own_plate.filter(|_| call.plate_id > 0) {
            apply_reported_plate_map(data, call.plate_id, map_flag, &mut config, &mut value)?;
        }
    }
    if let Some(event) = plate_settings_event {
        emit_slicer_event(&event);
    }
    plate_filament_map::check_plate_extruders(&config, plate, own_plate.map_or(plate_index as i32, |data| data.plate_index))?;
    if let Some(load) = job.downward_printers {
        // src/cli_slice_plate.cpp:767-769. `project_facts` describes the file.
        let mut file = DynamicPrintConfig::full_print_config();
        file.apply(&project.config, true)?;
        let enable_timelapse = job.run_steps.is_some_and(|steps| steps.switches().enable_timelapse);
        super::cli_check_downward::check_downward_printers(input, project, call.loaded_plate(), of_run.as_ref().unwrap_or(&config), &file, enable_timelapse, load)?;
    }
    // src/cli_slice_plate.cpp:584-592: with the settings of the plate applied.
    if let Some((exports, run)) = run_loaded {
        exports.run_loaded(run)?;
    }
    // src/cli_plate_settings.cpp:417, before the steps, which may turn the tower on (a positions file).
    let disables_unused_tower = crate::engine::engine().front_end_disables_unused_prime_tower();
    if disables_unused_tower {
        disable_prime_tower_without_multi_material(&mut value, job.overrides);
    }
    // src/cli_slice_plate.cpp:783-808: the steps of the run on its models, once.
    if let Some(steps) = job.run_steps {
        let prepared = match project.prepared.get() {
            Some(prepared) => prepared,
            None => {
                let mut model = crate::object_id::with_ids_given_back(|| project.run_model().clone_with_backup_ids());
                let flag_given = |key: &str| job.overrides.is_some_and(|o| o.values.contains_key(key));
                let assembled = (!project.assembled.is_empty()).then(|| cli_plate_plan::AssembledRun {
                    plates: &project.assembled,
                    model: &project.model,
                    tower_stated: flag_given("wipe_tower_x") && flag_given("wipe_tower_y"),
                    flag_given: &flag_given,
                });
                let plates = cli_plate_plan::ProjectPlates { layout: PlateLayout::of(project), plates: &project.plates, is_bbl_3mf: project.is_bbl_3mf, file_config: &project.config, moved: project.moved, assembled };
                let steps = run_steps::prepare(steps, exports, &mut model, &mut value, &run_steps::RunPlate { slice_plate: job.slice_plate, ..call.run_plate(project) }, Some(&plates))?;
                project.prepared.get_or_init(|| PreparedProject { model, steps })
            }
        };
        if let Some((exports, before)) = &settings_before_steps {
            // src/cli_slice_plate.cpp:584-592
            exports.run_loaded(loaded_run(project, before, printer_change, rebased_on_presets, call, job, flat)?)?;
        }
        if call.prepare_pass {
            return Ok(None);
        }
        prepared.steps.write_settings(&mut value);
        // src/cli_slice_plate.cpp:793-808: the plate the steps ran for goes on with their settings, and another has its own made again.
        if disables_unused_tower && call.whole_file {
            disable_prime_tower_without_multi_material(&mut value, job.overrides);
        }
        *plate = crate::object_id::with_ids_given_back(|| plate_of_call(project, &prepared.model, call));
    }
    check_gcode_placeholders(&value)?;
    // src/cli_plate_print.cpp:1467 says it, which comes after the plate's objects were checked against the bed.
    let aliased = std::cell::RefCell::new(None);
    let keep = |keys: &[&str], count: usize| {
        aliased.replace(Some((keys.iter().map(|&key| key.to_owned()).collect::<Vec<String>>(), count)));
    };
    match legacy_gcode {
        LegacyGcode::NormalizeAndReport(_) => LegacyGcode::NormalizeAndReport(&keep).apply(&mut value),
        other => other.apply(&mut value),
    };
    // src/cli_plate_print.cpp:1481-1493: the plate goes on as the pattern; its own objects are still to be checked against the bed.
    let mut settings_summary = None;
    let mut calibration_model = None;
    if let Some(steps) = job.run_steps.filter(|_| run_steps::calibration_makes_geometry(job.run_steps)) {
        let model = calibration_model.insert(crate::object_id::with_ids_given_back(|| plate.clone()));
        settings_summary = Some(run_steps::apply_calibration_geometry(steps, job.exports, model, &mut value, project.plate_origin(call.plate_id))?);
    }
    let plate = calibration_model.as_mut().unwrap_or(plate);
    let normalized = normalized_model_config(crate::print::full_print_config_from_settings(&value))?;
    apply_model_scarf_flag(&mut value, &normalized, plate);
    publish_single_nozzle_map(&mut value);
    let map_before_print_apply = clear_single_diameter_map_as_print_apply(&mut value);
    // main.cpp 11941-11970 reads the front end's own config, which Print::apply's normalization does not change.
    {
        let mut front_end = value.clone();
        if let Some(map) = &map_before_print_apply {
            front_end["filament_diameter_map"] = map.clone();
        }
        check_plate_single_nozzle_diameter(Some(&*plate), &front_end)?;
    }
    // src/cli_plate_print.cpp:337-347
    if let Some((printer, trim)) = job.switched_to.zip(crate::engine::engine().front_end_trims_filaments_for_switch()) {
        let before = crate::print::full_print_config_from_settings(&value);
        let mut config = before.clone();
        let run_model = (!call.later_plate).then(|| project.prepared.get().map_or(project.run_model(), |prepared| &prepared.model));
        if trim(&mut config, super::TrimForSwitch { plate: &mut *plate, run_model, printer, plate_id: call.plate_id }).map_err(anyhow::Error::msg)? {
            super::write_changed_settings(&mut value, &before, &config);
        }
    }
    let plate = &*plate;
    let config_block = config_block_settings_before_patch(&value);
    let loaded = crate::print::full_print_config_from_settings(&value);
    let given = |key: &str| job.overrides.is_some_and(|o| o.values.contains_key(key));
    let (print_variant_index, ori_full_print_config, machine_rows, fitted_tower) = settings_before_print_apply(
        &mut value,
        &crate::engine::FrontEndJob {
            model: Some(plate),
            placed_model: Some(plate),
            plate_prints_by_object: project.plates.get(plate_index).and_then(plate_prints_by_object),
            objects: plate.objects.len(),
            model_file: !project.assembled.is_empty(),
            tower_given: given("wipe_tower_x") || given("wipe_tower_y"),
            arranged: job.run_steps.is_some_and(|steps| steps.switches().arrange_given),
            plate_index,
            plate_id: call.plate_id,
            filament_volume_type_given: given("filament_volume_type"),
        },
    )?;
    Ok(Some(ProjectSettings { value, config_block, print_variant_index, ori_full_print_config, machine_rows, flat, replaced, replaced_file_values, file_variant_index, file_parent, loaded, fitted_tower, plate_maps, aliased: aliased.into_inner(), calibration_model, settings_summary }))
}

/// The settings a run hands to its exports, from the merged ones. `over_defaults`: they are laid over the front end's own defaults,
/// which state the two bed temperatures (src/cli_filament_config.cpp:287-290).
pub(super) fn exported_settings(value: &serde_json::Value, over_defaults: bool) -> DynamicPrintConfig {
    let mut settings = crate::print::full_print_config_from_settings(value);
    if crate::engine::engine().front_end_sets_filament_defaults() && over_defaults {
        crate::g_code::front_end_set_default_temps(&mut settings.base);
    }
    if crate::engine::engine().config_before_print_apply().is_none() {
        // src/cli_load_slice_inputs.cpp:1130-1294 `normalize_toolchanger_vectors`, of the Bambu Studio build.
        crate::g_code::front_end_pad_vectors_to_extruder_count(&mut settings.base, value);
        crate::g_code::front_end_clamp_master_extruder_id(&mut settings.base);
    }
    settings
}

/// src/cli_load_slice_inputs.cpp:524-532 `apply_slice_setting_flags`: the filament switcher, and the smart filament assignment that
/// needs it, are off unless a flag states them, whatever the project or its plate saved.
fn switch_filament_switcher_off(value: &mut serde_json::Value, job: &CliJobSettings<'_>) {
    if crate::engine::engine().front_end_filament_switcher_off() {
        for key in ["enable_filament_dynamic_map", "has_filament_switcher"] {
            if !job.overrides.is_some_and(|o| o.values.contains_key(key)) {
                value[key] = "0".into();
            }
        }
    }
}

/// What the exports of the run read: the project as it is loaded, or as the steps of the run made it, and its settings before a
/// plate's own (`run_settings.base`, src/cli_load_slice_inputs.cpp:1395-1477), which have the command line's over them.
#[allow(clippy::too_many_arguments)]
fn loaded_run<'a>(
    project: &'a ImportedProject, value: &serde_json::Value, printer_change: bool, loaded_like_desktop: bool, call: PlateCall, job: &CliJobSettings<'_>, flat: bool,
) -> Result<super::run_exports::LoadedRun<'a>> {
    let quiet = job.overrides.map(|overrides| SliceOverrides { report_rejections: &|| {}, ..*overrides });
    let mut value = value.clone();
    switch_filament_switcher_off(&mut value, job);
    let mut config = checked_job_config_of_plate(&mut value, quiet.as_ref(), None, None)?;
    if !printer_change && (project.as_loaded.is_none() || !project.assembled.is_empty()) {
        settle_extruder_nozzle_stats(&mut config, &mut value, project.assembled.is_empty(), job.overrides)?;
    }
    apply_installed_nozzle_diameters(&mut config, &mut value)?;
    let prepared = project.prepared.get();
    if let Some(prepared) = prepared {
        // src/cli_slice_plate.cpp:291-299, 566-582: the towers of the steps come over every setting of the run.
        prepared.steps.write_project_settings(&mut value);
    }
    let settings = exported_settings(&value, flat);
    let layout = PlateLayout::of(project);
    let count = project.plates.len().max(1);
    let plan = project.plan();
    let members = match plan {
        Some(plan) => plan.members.iter().cloned().map(Some).collect(),
        None => (0..count)
            .map(|index| match call.loaded_plate() {
                0 if count > 1 => Some(layout.members(&project.model, &project.plates, index)),
                0 => None,
                plate => (plate - 1 != index as i32).then(Vec::new),
            })
            .collect(),
    };
    Ok(super::run_exports::LoadedRun {
        model: prepared.map_or(&project.model, |prepared| &prepared.model),
        plates: &project.plates,
        presets: &project.presets,
        project: settings,
        members,
        planned: plan.is_some() && project.assembled.is_empty(),
        origins: plan.map_or_else(|| (0..count).map(|index| layout.grid_origin(index)).collect(), |plan| plan.origins.clone()),
        files: project.files.clone(),
        printer_changed: printer_change,
        loaded_like_desktop,
        objects_arranged: job.run_steps.is_some_and(|steps| steps.objects_arranged()) || plan.is_some_and(|plan| plan.arranged),
        to_be_arranged: false,
    })
}

/// src/cli_plate_print.cpp:312-315: the plate's own print sequence, unless it is that of the project.
pub(super) fn plate_prints_by_object(plate: &PlateData) -> Option<bool> {
    use crate::print_config::PrintSequence;
    let own = plate.config.option("print_sequence")?.get_int().ok()?;
    (own != PrintSequence::ByDefault as i32).then_some(own == PrintSequence::ByObject as i32)
}

/// Slice a project by the call without `--slice`: the plate of `--plate`, or the whole file.
pub(super) fn slice_project(
    input: &Path, settings_file: Option<&Path>, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool,
) -> Result<()> {
    slice_project_plate(input, settings_file, PlateCall { plate_id: job.plate_id, ..PlateCall::WHOLE }, output, legacy_gcode, job, verbose, &mut FailedPlate::default()).map(|_| ())
}

/// The run stopped at a plate of `--slice`: what result.json says of it (src/cli_slice_run.cpp:253-290, 344-353).
#[derive(Debug)]
pub struct SliceModeFailure {
    /// The plate that failed.
    pub plate_id: i32,
    pub error: anyhow::Error,
    /// The plates sliced before it.
    pub sliced: Vec<SliceModePlate>,
    /// The run's time less the slicing, in milliseconds.
    pub prepare_time_ms: i64,
    /// What result.json says of the plate that failed.
    pub failed: FailedPlate,
}

/// src/cli_slice_run.cpp:388-470 `run_slice_mode` for a project: `--slice N` slices plate N and `--slice 0` every
/// plate, each to `<outputdir>/plate_<N>.gcode` (an earlier one removed first, 264-267), and result.json is written
/// once the plates are through (`write_slice_mode_result`, 344-383). The run stops at the first plate that fails.
/// `plate_count` is the file's (`count_3mf_plates`), at least 1.
///
/// A project with model files after it is prepared first, as its plan decides the plates
/// (`prepare_trailing_models_and_check_plate_number`, 107-119); a failure there names no plate (`plate_id` 0).
///
/// The run loads the file once (`prepare_run`, 170-172): plate N alone for `--slice N` and for the one plate of a
/// file with one, every plate for `--slice 0` on several, whose plates are then scoped out of that load by their
/// members, with the objects' ids of that load. Gate CLI_PROJECT_PLATES_ONE_LOAD (`=0`: every plate of `--slice 0`
/// loaded alone, as before). Returns the code of the run.
///
/// `--slice 0` on several plates checks every plate before it slices the first (`precheck_slice_plates`, 204-251): the
/// first refusal ends the run with no G-code written. The records of a plate that passes are dropped, as the plate says them
/// again when it is sliced. Gate CLI_PROJECT_PLATES_PRE_CHECK (`=0`: a later plate's refusal comes after the earlier plates'
/// G-code is written, as before).
#[allow(clippy::too_many_arguments)]
pub fn slice_mode_project_for_cli(
    input: &Path, settings_file: Option<&Path>, outputdir: &Path, slice_plate: i32, plate_count: i32, legacy_gcode: LegacyGcode<'_>,
    job: CliJobSettings<'_>, verbose: bool,
) -> std::result::Result<i32, SliceModeFailure> {
    slice_mode_plates(input, settings_file, outputdir, slice_plate, plate_count, legacy_gcode, job, verbose, None)
}

/// `run_slice_mode` for `--load-assemble-list` (src/cli_slice_run.cpp:416-418): every plate of the list, whose objects `model` has
/// plate by plate. `input` is the list.
///
/// src/cli_load_slice_inputs.cpp:67-97: the run's own copies of the objects, said plate by plate.
#[allow(clippy::too_many_arguments)]
pub fn slice_mode_assemble_list_for_cli(
    input: &Path, model: &Model, plates: Vec<cli_plate_plan::AssembledPlate>, settings_file: Option<&Path>, outputdir: &Path,
    legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool,
) -> std::result::Result<i32, SliceModeFailure> {
    let plate_count = plates.len() as i32;
    let load = |job: &CliJobSettings<'_>| {
        let mut run_model = Model::new();
        let mut objects = model.objects.iter();
        for (index, plate) in plates.iter().enumerate() {
            for object in objects.by_ref().take(plate.objects) {
                run_model.add_object_clone(object);
            }
            emit_slicer_event(&serde_json::json!({"event": "model_loaded", "tag": "AssemblePlateBuilt", "plate_id": index + 1, "objects": plate.objects,
                "message": format!("Plate {} of the assemble list holds {} object(s)", index + 1, plate.objects)}));
        }
        let of_list = |(index, plate): (usize, &cli_plate_plan::AssembledPlate)| PlateData {
            plate_index: index as i32,
            plate_name: plate.name.clone(),
            config: plate.config.clone(),
            ..Default::default()
        };
        // src/cli_load_slice_inputs.cpp:1389-1391
        replace_filament::refuse_undefined_filament(job.replace_filaments, &super::set_default_config()?, "the project has")?;
        let replaced_places = replace_filaments_on(&mut run_model, job).into();
        let mut project = ImportedProject {
            model: run_model,
            config: DynamicPrintConfig::new(),
            plates: plates.iter().enumerate().map(of_list).collect(),
            presets: Vec::new(),
            file_version: Default::default(),
            is_bbl_3mf: false,
            substitutions: crate::config::ConfigSubstitutionContext::new(crate::config::ForwardCompatibilitySubstitutionRule::Enable),
            files: None,
            loaded: None,
            with_model_files: Default::default(),
            assembled: plates.clone(),
            prepared: Default::default(),
            replaced_places,
            as_loaded: None,
            converted: None,
            placed: None,
            moved: Default::default(),
        };
        project.as_loaded = Some(settings_of_assemble_list(settings_file, &project, job)?);
        Ok(project)
    };
    slice_mode_plates(input, settings_file, outputdir, 0, plate_count, legacy_gcode, job, verbose, Some(&load))
}

/// The plates of a slice mode run. `assembled` loads those of an assemble list, which the run has instead of a project file.
#[allow(clippy::too_many_arguments)]
fn slice_mode_plates(
    input: &Path, settings_file: Option<&Path>, outputdir: &Path, slice_plate: i32, plate_count: i32, legacy_gcode: LegacyGcode<'_>,
    job: CliJobSettings<'_>, verbose: bool, assembled: Option<&dyn Fn(&CliJobSettings<'_>) -> Result<ImportedProject>>,
) -> std::result::Result<i32, SliceModeFailure> {
    let load_project = |input: &Path, call: PlateCall, job: &CliJobSettings<'_>, failed: &mut FailedPlate| match assembled {
        Some(load) => load(job),
        None => load_project(input, call, job, failed),
    };
    let run_started = std::time::Instant::now();
    // src/cli_slice_run.cpp:164-167
    let mut plates: Vec<i32> = if slice_plate == 0 { (1..=plate_count.max(1)).collect() } else { vec![slice_plate] };
    let mut sliced: Vec<SliceModePlate> = Vec::new();
    let prepare_time = |sliced: &[SliceModePlate]| {
        let total_ms = run_started.elapsed().as_millis() as i64;
        (total_ms - sliced.iter().map(|plate| plate.sliced_time_ms).sum::<i64>()).max(0)
    };
    let trailing = job.run_steps.is_some_and(|steps| steps.has_model_files_after_project());
    let whole_file = trailing || plates.len() > 1 && crate::faithful_gate("CLI_PROJECT_PLATES_ONE_LOAD");
    let says_progress = crate::faithful_gate("CLI_PROJECT_SLICE_PROGRESS");
    // src/cli_slice_run.cpp:446-449
    let prepare_progress = || {
        if says_progress {
            cli_emit_progress(ProgressPlate::NONE, None, 0, "Prepare slicing");
        }
    };
    if !trailing {
        prepare_progress();
    }
    let gcode_path_of = |plate_id: i32| outputdir.join(format!("plate_{plate_id}.gcode"));
    let call_of = |plates: &[i32], k: usize| {
        let progress = ProgressPlate { plate_id: plates[k], index: k as i32 + 1, count: plates.len() as i32 };
        PlateCall { plate_id: plates[k], slice_mode: true, whole_file, later_plate: whole_file && k > 0, pre_check: false, checked: false, progress: says_progress.then_some(progress), prepare_pass: false }
    };
    let mut failed = FailedPlate::default();
    let mut kept: Option<ImportedProject> = None;
    let mut first_of_load = true;
    // src/cli_slice_run.cpp:170-201 `prepare_run`: the load and the run's steps, before any plate is checked.
    if whole_file && job.run_steps.is_some() {
        let call = PlateCall { plate_id: 0, prepare_pass: true, pre_check: true, progress: None, ..call_of(&plates, 0) };
        let prepared = load_project(input, call_of(&plates, 0), &job, &mut failed).and_then(|project| {
            let project = kept.insert(project);
            slice_loaded_plate(input, settings_file, Loaded::Kept(project), call, &gcode_path_of(1), legacy_gcode, job, verbose, &mut failed)
        });
        // The record of refused settings is said with the failure, and the C++ refuses them before the progress starts.
        failed.progress_behind = trailing && says_progress && prepared.as_ref().is_err_and(|error| error.chain().any(|error| error.is::<ConfigRefusal>()));
        if trailing && !failed.progress_behind {
            prepare_progress();
        }
        if let Err(error) = prepared {
            if trailing {
                // The outcome of a failed preparation has no merge.
                super::record_upward_machines(Vec::new());
            }
            return Err(SliceModeFailure { plate_id: i32::from(!trailing), error, sliced, prepare_time_ms: prepare_time(&[]), failed });
        }
        // src/cli_slice_run.cpp:177-180: the plates the arrangement left.
        if let Some(plan) = kept.as_ref().and_then(ImportedProject::plan).filter(|_| slice_plate == 0) {
            plates = (1..=plan.plate_count() as i32).collect();
        }
        first_of_load = false;
    }
    if whole_file && plates.len() > 1 && crate::faithful_gate("CLI_PROJECT_PLATES_PRE_CHECK") {
        let mut noted = Vec::new();
        for (k, &plate_id) in plates.iter().enumerate() {
            // What the load says, and what it refuses, is not held.
            if kept.is_none() {
                match load_project(input, call_of(&plates, k), &job, &mut failed) {
                    Ok(project) => kept = Some(project),
                    Err(error) => return Err(SliceModeFailure { plate_id, error, sliced, prepare_time_ms: prepare_time(&[]), failed }),
                }
            }
            let project = kept.as_ref().expect("the project was loaded");
            engine_events::hold_events();
            let later = k > 0 || !first_of_load;
            let call = PlateCall { pre_check: true, checked: later, later_plate: later, ..call_of(&plates, k) };
            let result = slice_loaded_plate(input, settings_file, Loaded::Kept(project), call, &gcode_path_of(plate_id), legacy_gcode, job, verbose, &mut failed);
            let held = engine_events::take_held_events();
            let is_noted = |record: &String| record.contains("\"tag\":\"InvalidValuesNoted\"");
            let of_load = |record: &String| k == 0 && first_of_load && is_said_by_load(record, project);
            match result {
                Ok(_) => {
                    held.iter().filter(|record| of_load(record)).for_each(|record| engine_events::write_record(record));
                    noted.extend(held.into_iter().filter(is_noted));
                }
                Err(error) => {
                    held.iter().filter(|record| !is_noted(record)).for_each(|record| engine_events::write_record(record));
                    // The refused plate starts without a G-code, as in the slice pass.
                    let _ = fs::remove_file(gcode_path_of(plate_id));
                    return Err(SliceModeFailure { plate_id, error, sliced, prepare_time_ms: prepare_time(&[]), failed });
                }
            }
        }
        // Every plate passed: its own warnings are announced now, in plate order.
        for record in noted {
            if let Some(event) = record.split_once("]] ").and_then(|(_, event)| serde_json::from_str(event.trim()).ok()) {
                engine_events::announce_noted_warning(&event);
            }
        }
        first_of_load = false;
    }
    for (k, &plate_id) in plates.iter().enumerate() {
        let gcode_path = gcode_path_of(plate_id);
        let _ = fs::remove_file(&gcode_path);
        let plate_started = std::time::Instant::now();
        let mut call = call_of(&plates, k);
        call.later_plate |= !first_of_load;
        call.checked = !first_of_load || (whole_file && k > 0);
        let result = if whole_file {
            let loaded = match kept.take() {
                Some(project) => Ok(project),
                None => load_project(input, call, &job, &mut failed),
            };
            loaded.and_then(|project| {
                let project = kept.insert(project);
                slice_loaded_plate(input, settings_file, Loaded::Kept(project), call, &gcode_path, legacy_gcode, job, verbose, &mut failed)
            })
        } else if let Some(load) = assembled {
            load(&job).and_then(|project| slice_loaded_plate(input, settings_file, Loaded::Own(Box::new(project)), call, &gcode_path, legacy_gcode, job, verbose, &mut failed))
        } else {
            slice_project_plate(input, settings_file, call, &gcode_path, legacy_gcode, job, verbose, &mut failed)
        };
        match result {
            Ok(report) => {
                let mut plate = report.unwrap_or_default();
                plate.plate_id = plate_id;
                plate.sliced_time_ms = plate_started.elapsed().as_millis() as i64;
                plate.gcode_path = gcode_path.to_string_lossy().into_owned();
                sliced.push(plate);
            }
            Err(error) => {
                sliced.extend(failed.over_time.take().map(|plate| *plate));
                let prepare_time_ms = prepare_time(&sliced);
                return Err(SliceModeFailure { plate_id, error, sliced, prepare_time_ms, failed });
            }
        }
    }
    // src/cli_slice_run.cpp:376-380: 100 only once everything is written.
    let last = call_of(&plates, plates.len() - 1).progress.unwrap_or(ProgressPlate::ONE);
    Ok(super::run_exports::finish_slice_mode(job.exports, says_progress.then_some(last), outputdir, slice_plate, &sliced, run_started))
}

/// src/cli_plate_report.cpp:184-207 `record_plate_statistics`, its objects: every object of the plate with an
/// instance the print takes, its id, its triangles and its box on the plate's bed. `scene_boxes` holds each
/// object's box in the project's scene by the object's id; the plate's origin is taken off it, as the report
/// does on the model it reads once the plate's scope has ended.
fn plate_objects(plate: &Model, scene_boxes: &[(usize, BoundingBoxf3)], origin: (f64, f64)) -> Vec<serde_json::Value> {
    use crate::model::ModelInstanceEPrintVolumeState::ModelInstancePvsFullyOutside;
    let mut objects = Vec::new();
    for object in &plate.objects {
        if object.instances.iter().all(|instance| instance.print_volume_state == ModelInstancePvsFullyOutside) {
            continue;
        }
        let id = object.id().id;
        let mut bbox = match scene_boxes.iter().find(|(of, _)| *of == id) {
            Some((_, scene)) => scene.clone(),
            None => cli_plate_arrange::object_world_bbox(object),
        };
        bbox.translate(-origin.0, -origin.1, 0.);
        let size = bbox.size();
        objects.push(serde_json::json!({
            "id": id,
            "name": object.name,
            "triangle_count": object.facets_count(),
            "bbox": {"x": bbox.min.x, "y": bbox.min.y, "z": bbox.min.z, "width": size.x, "depth": size.y, "height": size.z},
        }));
    }
    objects
}

/// src/cli_plate_report.cpp:152-183: on a printer with more than one nozzle the nozzle each filament printed with
/// (`Print::get_filament_maps`, 1 the left one), and on one with a nozzle rack the rack's nozzle of each
/// (`Print::get_filament_nozzle_maps`), with the mode that chose them. `config` is the plate's configuration.
pub(super) fn record_plate_nozzle_maps(config: &DynamicPrintConfig, filament_maps: Vec<i32>, filament_nozzle_maps: Vec<i32>, report: &mut SliceModePlate) {
    use crate::config::ConfigOptionIntsNullable;
    let mode = || config.option("filament_map_mode").and_then(|o| o.serialize().ok());
    if config.option("nozzle_diameter").and_then(|o| o.as_vector_base()).is_some_and(|nozzles| nozzles.size() > 1) {
        report.filament_maps = filament_maps;
        if let Some(mode) = mode() {
            report.filament_map_mode = mode;
        }
        for filament in report.filaments.iter_mut() {
            let id = filament.get("id").and_then(|v| v.as_i64()).unwrap_or(0);
            if id >= 1 && id as usize <= report.filament_maps.len() {
                filament["extruder"] = report.filament_maps[id as usize - 1].into();
            }
        }
    }
    let rack = crate::engine::engine().plate_report_names_rack_nozzles()
        && config
        .option("extruder_max_nozzle_count")
        .and_then(|o| o.as_any().downcast_ref::<ConfigOptionIntsNullable>())
        .is_some_and(|counts| counts.values.iter().any(|&count| count > 1));
    if rack {
        report.filament_nozzle_map = filament_nozzle_maps;
        if let Some(mode) = mode() {
            report.filament_map_mode = mode;
        }
    }
}

/// Slice a plate of a project (src/cli_slice_plate.cpp `slice_one_plate`, src/cli_plate_print.cpp `print_plate`:
/// PlateScope, the height ranges, one `Print::apply`, the checks, process and export). In the slice mode the
/// plate's figures for result.json come back.
#[allow(clippy::too_many_arguments)]
fn slice_project_plate(
    input: &Path, settings_file: Option<&Path>, call: PlateCall, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool,
    failed: &mut FailedPlate,
) -> Result<Option<SliceModePlate>> {
    // The settings are asked for first: a file without them is refused before it is loaded.
    embedded_settings(input)?.context("The 3MF has no project settings")?;
    let project = load_project(input, call, &job, failed)?;
    slice_loaded_plate(input, settings_file, Loaded::Own(Box::new(project)), call, output, legacy_gcode, job, verbose, failed)
}

/// What the command line lays over the run's configuration and no class of the engine holds; the settings block states it
/// all the same. The name of the parent a settings file inherits goes in with the file's own values
/// (src/cli_named_presets.cpp:119-122, 143-147: `own.set("inherits", parent, true)`, `config.apply(own)`), `--infill` sets
/// `fill_density` beside `sparse_infill_density` (src/cli_setting_overrides.cpp:35-37) and `--bed-temp` sets
/// `bed_temperature` (63-69). Gate PROJECT_CLI_DYNAMIC_OPTIONS (`=0`: the settings block leaves the three out).
pub(super) fn state_cli_dynamic_options(ori: &mut DynamicPrintConfig, file_parent: Option<&str>, overrides: Option<&SliceOverrides<'_>>) {
    if !crate::faithful_gate("PROJECT_CLI_DYNAMIC_OPTIONS") {
        return;
    }
    if let Some(parent) = file_parent {
        ori.set_key_value("inherits", Box::new(crate::config::ConfigOptionString::with_value(parent.to_owned())));
    }
    if let Some(density) = overrides.and_then(|o| o.fill_density) {
        ori.set_key_value("fill_density", Box::new(crate::config::ConfigOptionPercent::with_value(f64::from(density))));
    }
    if let Some(temperature) = overrides.and_then(|o| o.values.get("bed_temperature")?.parse::<i32>().ok()) {
        ori.set_key_value("bed_temperature", Box::new(crate::config::ConfigOptionInts::from_values(vec![temperature])));
    }
}

/// [`slice_project_plate`] on the project as the run loaded it.
#[allow(clippy::too_many_arguments)]
fn slice_loaded_plate(
    input: &Path, settings_file: Option<&Path>, project: Loaded<'_>, call: PlateCall, output: &Path, legacy_gcode: LegacyGcode<'_>,
    job: CliJobSettings<'_>, verbose: bool, failed: &mut FailedPlate,
) -> Result<Option<SliceModePlate>> {
    let plate_index = call.index();
    let plate_started = std::time::Instant::now();
    plate_report::told_of_plate().clear();
    // The flags as putting the settings files together left them.
    let merged = project.as_loaded.as_ref().and_then(|loaded| merged_flags(job.overrides, &loaded.flags_changed));
    let merged = merged.as_ref().zip(job.overrides);
    let merged = merged.map(|(values, given)| SliceOverrides { values, fill_density: given.fill_density, report_rejections: given.report_rejections });
    let job = CliJobSettings { overrides: merged.as_ref().or(job.overrides), ..job };
    let input = project.converted.as_ref().map_or(input, |converted| converted.path.as_path());
    let embedded = if project.assembled.is_empty() { embedded_settings(input)?.context("The 3MF has no project settings")? } else { String::new() };
    // src/cli_load_project_archive.cpp:141-144: what the engine left out of the file's settings.
    let unknown_settings = project.substitutions.unrecogized_keys.clone();
    if call.slice_mode && project.model.objects.is_empty() {
        // src/cli_load_slice_inputs.cpp:190-194 `finish_loaded_geometry`: a plate without objects.
        eprintln!("No objects found in model");
        return Err(anyhow::Error::new(PostSliceRefusal::new(crate::utils::CLI_NO_SUITABLE_OBJECTS, String::new())));
    }
    // The C++ slices the run's own model: the copies made here have no ids of their own, and the run's steps have theirs.
    let mut plate = crate::object_id::with_ids_given_back(|| plate_of_call(&project, &project.model, call));
    let steps_to_run = (job.run_steps.is_some() && project.prepared.get().is_none()) || run_steps::calibration_makes_geometry(job.run_steps);
    let ids_of_load = crate::object_id::last_id();
    let settings = project_settings(input, settings_file, &project, &mut plate, call, &embedded, legacy_gcode, &job, verbose, failed)?;
    if !steps_to_run {
        crate::object_id::give_ids_back_to(ids_of_load);
    }
    let Some(settings) = settings else { return Ok(None) };
    // The steps of the run may have put other objects on the plate than the project has there.
    if call.slice_mode && call.whole_file && plate.objects.is_empty() && crate::faithful_gate("CLI_PROJECT_PLATES_PRE_CHECK") {
        // src/cli_slice_plate.cpp:584-590 `check_slice_plate_objects`: a plate with none of the run's instances.
        eprintln!("No objects found in model");
        return Err(anyhow::Error::new(PostSliceRefusal::new(crate::utils::CLI_NO_SUITABLE_OBJECTS, String::new())));
    }
    let origin = project.plate_origin(call.plate_id);
    // src/cli_plate_report.cpp:194-195: the report's boxes are read in the project's scene.
    let run_model = project.prepared.get().map_or(project.run_model(), |prepared| &prepared.model);
    let scene_boxes: Vec<(usize, BoundingBoxf3)> = if call.slice_mode {
        run_model.objects.iter().map(|object| (object.id().id, cli_plate_arrange::object_world_bbox(object))).collect()
    } else {
        Vec::new()
    };
    let left_out = if call.slice_mode { objects_left_out(&project, run_model, call) } else { Vec::new() };
    // src/cli_slice_plate.cpp:594-600: the arrangement's inputs, for the turn advice's replay.
    let switches = job.run_steps.map(|steps| steps.switches()).unwrap_or_default();
    let run_plate = run_steps::RunPlate {
        plate_id: call.plate_id,
        sliced_filament_count: usize::try_from(call.plate_id - 1).ok().and_then(|k| project.plates.get(k)).map_or(0, |p| p.slice_filaments_info.len()),
        ..Default::default()
    };
    let rotate_flag_ok = cli_bed_fit::rotate_flag_eligible(run_model, switches.rotation_given);
    let arrangement = if job.run_steps.is_some() {
        let from_list = !project.assembled.is_empty();
        BedArrangement { from_list, ..run_steps::checks_of(&switches, &run_plate, job.allow_rotations, rotate_flag_ok) }
    } else {
        BedArrangement {
        plate_index: usize::try_from(call.plate_id - 1).unwrap_or(0),
        sliced_filament_count: usize::try_from(call.plate_id - 1).ok().and_then(|k| project.plates.get(k)).map_or(0, |p| p.slice_filaments_info.len()),
        allow_rotations: job.allow_rotations,
        rotate_flag_ok,
        ..Default::default()
        }
    };
    let project_options = project.loaded.as_ref().map(|loaded| loaded.project_options);
    drop(project);
    let mut plate_objects_of_result = Vec::new();
    let mut has_left_out = false;
    let mut tower_misfit = super::PrimeTowerMisfit::default();
    if let Some(steps) = job.run_steps {
        run_steps::plate_object_steps(steps, job.exports, &mut plate, call.plate_id.max(1))?;
    }
    if call.slice_mode {
        // src/cli_slice_plate.cpp:572-622 `check_slice_plate_objects`: the plate's objects against the bed, with the
        // settings the plate has before `Print::apply`, which turns the tower off where no object is left on the bed. An instance
        // wholly outside is left out of the print (ModelInstance::is_printable, PrintApply.cpp 145-155).
        has_left_out = !left_out.is_empty();
        for (place, object) in left_out {
            plate.objects.insert(place, object);
        }
        tower_misfit = cli_plate_arrange::check_objects_inside_bed(&mut plate, &settings.loaded, &arrangement)?;
    }
    super::cli_run_steps::pipe_before_plates(true);
    super::cli_run_steps::check_triangle_limit(&plate, call.plate_id.max(1))?;
    if let (LegacyGcode::NormalizeAndReport(report), Some((keys, count))) = (legacy_gcode, &settings.aliased) {
        report(&keys.iter().map(String::as_str).collect::<Vec<_>>(), *count);
    }
    // src/cli_plate_print.cpp:322-334, with `--slice` and without it.
    if let Some(moved) = settings.fitted_tower.as_ref().and_then(|tower| tower.moved.as_ref()) {
        super::engine_events::emit_event(moved);
    }
    if call.slice_mode {
        plate_objects_of_result = plate_objects(&plate, &scene_boxes, origin);
        if has_left_out {
            plate.objects.retain(|object| object.instances.iter().any(|instance| instance.printable));
        }
        use crate::model::ModelInstanceEPrintVolumeState::ModelInstancePvsFullyOutside;
        // An object's first instance gives its hull and its center their frame, on the plate or not. Gate
        // PROJECT_OUTSIDE_INSTANCES_KEPT (`=0`: the instances outside leave the model, as before).
        if !crate::faithful_gate("PROJECT_OUTSIDE_INSTANCES_KEPT") {
            for object in plate.objects.iter_mut() {
                object.instances.retain(|instance| instance.print_volume_state != ModelInstancePvsFullyOutside);
            }
        }
        plate.objects.retain(|object| object.instances.iter().any(|instance| instance.print_volume_state != ModelInstancePvsFullyOutside));
    }
    if let Some(pattern) = settings.calibration_model {
        plate = pattern;
        if call.slice_mode {
            let scene_boxes: Vec<_> = plate.objects.iter().map(|object| (object.id().id, cli_plate_arrange::object_world_bbox(object))).collect();
            plate_objects_of_result = plate_objects(&plate, &scene_boxes, (0., 0.));
        }
    }
    fill_range_layer_heights(&mut plate, &crate::print::full_print_config_from_settings(&settings.value));

    let (mut print_config, object_config, region_config) = load_bambustudio_settings(&settings.value)?;
    // PrintObject::has_brim (Print.cpp 752-755): an auto_brim keeps its width, Brim.cpp works its own out.
    if settings.value.get("brim_type").and_then(|v| v.as_str()).unwrap_or("auto_brim") == "auto_brim" {
        if let Some(width) = settings.value.get("brim_width").and_then(|v| v.as_str()).and_then(|w| w.parse::<f64>().ok()) {
            print_config.brim_width = width;
        }
    }
    let filaments = print_config.num_filaments();

    info!("Slicing the objects...");
    // The two bed temperatures this command line adds to settings without them (src/cli_filament_config.cpp:281-290),
    // which no option of the engine stands for.
    let with_bed_temperatures = |mut config: DynamicPrintConfig| {
        if settings.flat {
            crate::g_code::front_end_set_default_temps(&mut config.base);
        }
        crate::g_code::front_end_state_plate_bed_temperatures(&mut config.base);
        config
    };
    let full = with_bed_temperatures(settings.machine_rows.full_print_config(&settings.value));
    super::cli_run_steps::check_strict(job.no_check)?;
    // The C++ checks the plate after `Print::apply` (src/cli_plate_print.cpp:643-840): what the plate refuses waits until the
    // settings that the load replaced are those the print used differently.
    let mut refused = None;
    if let Some(check_applied_plate) = crate::engine::engine().check_applied_plate() {
        refused = check_applied_plate(&plate_checks::AppliedPlate { loaded: &settings.loaded, config: &full, model: Some(&plate), plate_id: call.plate_id, allow_mix_temp: job.allows.mix_temp }).err();
    }
    let settles_failed_plate = crate::faithful_gate("REPLACED_SETTINGS_OF_FAILED_PLATE");
    if let Some(refusal) = refused.take_if(|_| !settles_failed_plate) {
        return Err(refusal.into());
    }
    if run_steps::calibration_makes_geometry(job.run_steps) {
        // The `Print` made here has had its ids: the objects it makes follow the pattern's.
        crate::object_id::give_ids_back_to(crate::object_id::last_id() - run_steps::IDS_OF_PRINT);
    }
    // src/cli_plate_print.cpp:1588-1621: what Print::apply throws is reported as the slicing step's.
    let mut applied = super::process_catching_exception(|| {
        anyhow::Ok(crate::support::tree_support_3d::assemble_faithful_print_with_variants(&plate, &full, &settings.print_variant_index))
    })?;
    let ids_of_apply = crate::object_id::last_id();
    // src/cli_plate_print.cpp:1454-1459 `set_print_plate_frame`: the plate's own per-plate values need its index.
    if call.plate_id > 0 {
        applied.base.base.set_plate_index(call.plate_id - 1);
    }
    tower_place_of_plate(&applied, &full, plate_index, &mut print_config)?;
    let plate_maps = settings.plate_maps.clone();
    let ori_full_print_config = settings.ori_full_print_config.clone();
    if let Some(ori) = settings.ori_full_print_config {
        let mut ori = with_bed_temperatures(ori);
        state_cli_dynamic_options(&mut ori, settings.file_parent.as_deref(), job.overrides);
        // What Print::apply settled of the configuration before it kept it (PrintApply.cpp:1305-1453).
        let settled = applied.base.base.m_ori_full_print_config.diff(&full)?;
        ori.apply_only(&applied.base.base.m_ori_full_print_config, &settled, true)?;
        applied.base.base.m_ori_full_print_config = ori;
    }
    // src/cli_plate_print.cpp:451-471: what the load replaced and the print used other than the file's value. The
    // flags count by the settings they write.
    let mut settings_replaced = settings.replaced.clone();
    if !settings_replaced.is_empty() {
        let mut command_line: std::collections::BTreeSet<String> = job.overrides.map(|o| o.values.keys().cloned().collect()).unwrap_or_default();
        if crate::engine::engine().front_end_filament_switcher_off() {
            command_line.extend(["enable_filament_dynamic_map", "has_filament_switcher"].map(str::to_owned));
        }
        if command_line.contains(super::TEMP_FLAG) {
            command_line.insert("nozzle_temperature".to_owned());
        }
        if job.overrides.is_some_and(|o| o.fill_density.is_some()) {
            command_line.insert("sparse_infill_density".to_owned());
        }
        project_presets::keep_replaced_printed_differently(
            &mut settings_replaced,
            &settings.replaced_file_values,
            &settings.file_variant_index,
            applied.base.base.full_print_config(),
            &command_line,
            project_options,
        );
    }
    // src/cli_plate_print.cpp:483-484
    let printed = applied.base.base.full_print_config();
    let used = settings_replaced.iter().map(|key| (key.clone(), printed.opt_serialize(key).unwrap_or_default())).collect();
    let replaced_values = super::ReplacedValues { file: settings.replaced_file_values.clone(), used };
    // A plate that fails from here on names the same settings.
    if settles_failed_plate {
        failed.settings_replaced_by_presets.clone_from(&settings_replaced);
        failed.replaced_values.clone_from(&replaced_values);
    }
    if let Some(refusal) = refused {
        return Err(refusal.into());
    }
    if applied.m_objects.is_empty() {
        // Nothing to check and to process: the export says it (Print.cpp, `Print::export_gcode`).
        if call.pre_check {
            return Ok(None);
        }
        if let Some(plate) = call.progress {
            cli_emit_progress(plate, None, 80, "Generating G-code");
        }
        // GCode.cpp 2812-2814, 2828-2830.
        return Err(anyhow::Error::new(ExportSlicingError {
            kind: "N6Slic3r12SlicingErrorE",
            message: "No object can be printed. Maybe too small".to_owned(),
        }));
    }

    let mut print = Print::new();
    print.plate_index = plate_index as i32;
    print.apply(print_config, region_config.clone());
    // main.cpp 12003-12033: the event comes out of validate before its warnings and its error.
    let clearance_event = clearance_violation_event(Some(&plate), Some(&settings.value), plate.objects.len() > 1);
    print.set_raw_settings(Some(settings.value));
    print.config_block_settings = settings.config_block;
    print.print_variant_index = settings.print_variant_index;
    print.ori_full_print_config = ori_full_print_config;
    print.cli_fill_density = job.overrides.and_then(|o| o.fill_density);
    print.cli_bed_temperature = job.overrides.and_then(|o| o.values.get("bed_temperature")?.parse().ok());
    print.set_live_brim_model(plate.clone());
    print.set_model(plate.clone());
    print.set_extruders_model(plate);
    print.tower_misfit = tower_misfit;
    let exports = job.exports.filter(|exports| call.slice_mode && !call.pre_check && (exports.keeps_plates() || exports.wants_statistics()));
    print.keeps_exported_plate = exports.map(|exports| super::run_exports::KeepPlate { statistics: exports.wants_statistics() });
    print.settings_summary = settings.settings_summary;
    if !call.pre_check {
        super::cli_run_steps::pipe_plate(call.plate_id, call.progress.map_or(1, |plate| plate.count));
    }
    match call.progress.filter(|_| !call.pre_check) {
        // src/cli_plate_print.cpp:577-608 `install_plate_progress`
        Some(plate) => print.set_status_callback(move |percent, message| {
            super::cli_run_steps::pipe(super::cli_run_steps::PipeSay::Step(percent as i32, message));
            cli_emit_progress(plate, None, percent as i32, message);
        }),
        None if !call.pre_check && (super::cli_run_steps::switches().progress || super::cli_run_steps::is_piped()) => {
            print.set_status_callback(super::cli_say_progress_of_output);
        }
        None => print.set_status_callback(|percent, message| info!("Progress: {percent}% - {message}")),
    }
    // cli_plate_print.cpp 573-590: the warning of an object that needs supports, with where.
    print.support_need_callback = Some(plate_report::emit_support_need);
    print.step_warnings.callback = plate_report::says_step_warnings().then_some(plate_report::emit_step_warning);
    applied.set_BBL_Printer(print.is_bbl_printer());
    run_steps::apply_print_calibration(job.run_steps, &mut applied, &mut print);
    if applied.is_sequential_print() {
        // Print.cpp:1441, in Print::validate: the order of the instances, which is kept on them. The checks below make
        // prints of their own.
        crate::g_code::gcode_class::number_instances_by_object(&mut applied);
    }
    let told = ToldSlicing::default();
    let slice_data = super::run_exports::SliceData::of_plate(job.exports.filter(|_| !call.pre_check), call.plate_id, &applied);
    let (sliced, thrown) = super::process_catching_exception(|| {
        sliced_objects(&mut applied, print.config(), &object_config, &region_config, filaments, &told, slice_data.loaded())
    })?;
    let slicing_lines = told.take();
    print.set_sliced_objects(sliced, if thrown.is_none() { slicing_lines.clone() } else { Vec::new() });

    if let Some(event) = clearance_event.as_deref() {
        engine_events::write_record(event);
    }
    let validation = no_check_layer_height_warning(validate_and_emit_warnings(&print), job.no_check);
    if !validation.string.is_empty() && !validation.is_warning {
        return Err(validation_refusal(&print, validation));
    }
    if let Some(no_check) = job.no_check {
        print.no_check = no_check;
    }
    print.timelapse_requested = job.run_steps.is_some_and(|steps| steps.switches().enable_timelapse);
    // The plate's check does not slice; the slice tells its steps up to the exception.
    if call.pre_check {
        crate::object_id::give_ids_back_to(ids_of_apply);
        return Ok(None);
    }
    if let Some(error) = thrown {
        print.tell_failed_slicing(slicing_lines);
        return Err(error);
    }
    info!("Running Print::process() pipeline...");
    slice_data.say_loaded();
    super::process_catching_exception(|| print.process_applied(&mut applied, slice_data.is_loaded())).context("Failed to process print")?;
    super::plate_report::note_support_coverage_not_checked(&mut print, call.plate_id);
    // src/cli_plate_print.cpp:1163-1190: a toolpath conflict stops the plate of the slice mode before any G-code is written.
    let slice_mode_checks = call.slice_mode && crate::faithful_gate("CLI_PROJECT_POST_SLICE_CHECKS");
    if slice_mode_checks {
        let conflict = print.get_conflict_string();
        if !conflict.is_empty() {
            let objects_arranged = job.run_steps.is_some_and(|steps| steps.objects_arranged());
            return Err(anyhow::Error::new(GcodePathConflictRefusal::new(&conflict, objects_arranged, &print.tower_misfit)));
        }
    }
    super::run_exports::draw_gcode_thumbnails(job.exports, &mut print, &applied);
    info!("Exporting G-code...");
    if let Some(parent) = output.parent() {
        fs::create_dir_all(parent).with_context(|| format!("Failed to create output directory {parent:?}"))?;
    }
    if crate::engine::engine().finishes_applied_print() { print.export_applied(&mut applied, output) } else { print.export_gcode(output) }
        .with_context(|| format!("Failed to export G-code to {output:?}"))?;
    crate::g_code::correct_filament_volume_line(output)?;
    cli_emit_filament_map_limited(&print);
    info!("Output written to: {output:?}");
    if !call.slice_mode {
        super::check_strict_output(&print)?;
        slice_data.export(&mut print, &mut applied, verbose)?;
        return Ok(None);
    }
    let mut report = SliceModePlate::default();
    record_plate_statistics(&print, &mut report);
    if crate::engine::engine().plate_report_names_nozzles() {
        let filament_maps = print.export_filament_maps().unwrap_or_else(|| applied.get_filament_maps());
        record_plate_nozzle_maps(&full, filament_maps, applied.get_filament_nozzle_maps(), &mut report);
    }
    report.triangle_count = plate_objects_of_result.iter().map(|o| o["triangle_count"].as_u64().unwrap_or(0) as usize).sum();
    report.objects.clone_from(&plate_objects_of_result);
    report.unknown_settings = unknown_settings;
    report.settings_replaced_by_presets = settings_replaced;
    report.replaced_values = replaced_values;
    let sliced_time_ms = plate_started.elapsed().as_millis() as i64;
    if let Some(refusal) = super::cli_run_steps::slicing_time_refusal(&mut report, call.plate_id, sliced_time_ms) {
        report.plate_id = call.plate_id;
        report.gcode_path = output.to_string_lossy().into_owned();
        failed.sliced(&report);
        failed.over_time = Some(Box::new(report));
        return Err(anyhow::Error::new(refusal));
    }
    if slice_mode_checks {
        // src/cli_plate_print.cpp:1311: the checks after the export end the plate; its G-code stays written.
        if let Some(refusal) = post_slice_checks(&print, &mut report, call.plate_id) {
            failed.sliced(&report);
            return Err(anyhow::Error::new(refusal));
        }
    }
    if let Some(exports) = exports {
        // src/cli_plate_print.cpp 1333-1336: `record_plate_for_export`.
        super::run_exports::hand_over_plate(exports, &print, &applied, &full, call.plate_id, output, plate_maps)
            .inspect_err(|_| failed.sliced(&report))?;
    }
    // The C++ makes no object after `Print::apply`: the next plate's ids follow this one's.
    crate::object_id::give_ids_back_to(ids_of_apply);
    if let Some(plate) = call.progress {
        cli_emit_progress(plate, None, 100, "Slicing finished");
        super::cli_run_steps::pipe(super::cli_run_steps::PipeSay::Step(100, "Slicing finished"));
    }
    if let Err(error) = slice_data.export(&mut print, &mut applied, verbose) {
        report.plate_id = call.plate_id;
        report.gcode_path = output.to_string_lossy().into_owned();
        report.sliced_time_ms = plate_started.elapsed().as_millis() as i64;
        failed.sliced(&report);
        failed.over_time = Some(Box::new(report));
        return Err(error);
    }
    Ok(Some(report))
}

/// A held record of the first plate that the C++ says while it loads: the load over the presets of an engine without steps of
/// its own, and the reading of the settings file.
fn is_said_by_load(record: &str, project: &ImportedProject) -> bool {
    record.contains("\"source\":\"profile:bundle:")
        || ["SystemPresetFileMissing", "PrinterNozzleCountTooSmall", "FilamentReplaced", "ReplaceFilamentNotUsed"].iter().any(|tag| record.contains(tag))
        || project.loaded.is_none() && ["ProjectRebasedOnSystemPresets", "ProjectPresetRebaseSkipped", "FlatThreeMfConfigFallback"].iter().any(|tag| record.contains(tag))
}
