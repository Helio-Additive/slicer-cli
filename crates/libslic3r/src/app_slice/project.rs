//! A project of Bambu Studio, sliced on the Model it loads into: every object, part, modifier, negative part and
//! painted facet of a plate, as slicer_cli's front end (`src/cli_slice_plate.cpp`, `src/cli_plate_print.cpp`) hands
//! them to `Print::apply` (PrintApply.cpp:1296-2331) and `PrintObject::slice()` (PrintObjectSlice.cpp:1098-1200)
//! slices them.

use std::path::Path;
use std::sync::Arc;

use anyhow::{Context, Result};
use log::info;

use super::project_presets;
use super::project_slice::{rows16, ProjectSliceCores};
use super::*;
use crate::bounding_box::BoundingBoxf3;
use crate::config::{ConfigBase, ConfigOptionPoints, ConfigOptionResolver};
use crate::format::bbs_3mf::PlateData;
use crate::geometry::geometry::{Transform3d, Vec3d};
use crate::model::{Model, ModelObject};
use crate::print::{faithful as pf, SlicedObject};
use crate::triangle_mesh::indexed_triangle_set;

/// `PlateScope` (src/cli_plate_scope.cpp) and `read_loaded_plate_layout` (src/cli_load_project_archive.cpp:782-912):
/// which objects a plate has and where it stands in the desktop's scene.
pub(super) struct PlateLayout<'a> {
    config: &'a DynamicPrintConfig,
    file_version: &'a crate::semver::Semver,
    count: usize,
}

impl<'a> PlateLayout<'a> {
    pub(super) fn of(project: &'a ImportedProject) -> Self {
        PlateLayout { config: &project.config, file_version: &project.file_version, count: project.plates.len() }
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
    fn logical_size(&self) -> Option<(f64, f64)> {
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
        let height = self.config.option("printable_height").and_then(|o| o.get_float().ok()).unwrap_or(0.);
        let (x, y, eps) = (origin.0 + first.0, origin.1 + first.1, SCENE_EPSILON);
        BoundingBoxf3::new_from_points(
            crate::geometry::Vec3d::new(x - eps, y - eps, -eps),
            crate::geometry::Vec3d::new(x + size.0 + eps, y + size.1 + eps, height + eps),
        )
    }

    /// The instances of plate `index`, as (object, instance): those its settings file names by their identify id,
    /// and of the others those whose box meets this plate first. A project of one plate has them all on it.
    fn members(&self, model: &Model, plates: &[PlateData], index: usize) -> Vec<(usize, usize)> {
        let all = || model.objects.iter().enumerate().flat_map(|(oi, object)| (0..object.instances.len()).map(move |ii| (oi, ii)));
        if plates.len() <= 1 {
            return all().collect();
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
        all().filter(|&at| plate_of(at) == Some(index)).collect()
    }

    /// The Model with plate `index`'s instances only, each moved by minus the plate's origin, and the objects left
    /// without one dropped.
    pub(super) fn scoped(&self, model: &Model, plates: &[PlateData], index: usize) -> Model {
        let members = self.members(model, plates, index);
        let origin = self.grid_origin(index);
        let mut scoped = model.clone();
        for (oi, object) in scoped.objects.iter_mut().enumerate() {
            let mut ii = 0;
            object.instances.retain(|_| {
                ii += 1;
                members.contains(&(oi, ii - 1))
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

/// Diagnostic only (PROJECT_SETTINGS_PROBE=1): a setting of an object or a region that the typed configs have no field for.
fn not_read(scope: &str, key: &str) {
    if crate::probe_enabled("PROJECT_SETTINGS_PROBE") {
        eprintln!("PROJECT_SETTINGS {scope} setting {key} is not read by the live print");
    }
}

/// The live form of a region's config: the print's, with the keys in which the region differs from the print's
/// default region config (PrintObject.cpp:3742-3818 resolves a region over it).
fn live_region_config(native: &DynamicPrintConfig, defaults: &DynamicPrintConfig, base: &PrintRegionConfig) -> Result<PrintRegionConfig> {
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
    Ok(live)
}

/// The live form of an object's config (PrintObject.cpp:3627-3639 `object_config_from_model_object`).
fn live_object_config(native: &DynamicPrintConfig, defaults: &DynamicPrintConfig, base: &PrintObjectConfig) -> Result<PrintObjectConfig> {
    let mut live = base.clone();
    for key in native.diff(defaults)? {
        if !live.set_deserialize(&key, &native.opt_serialize(&key)?) {
            not_read("object", &key);
        }
    }
    Ok(live)
}

/// The print objects of the loaded Model, sliced (PrintObjectSlice.cpp:1098-1200 `PrintObject::slice`), with the
/// configs of their regions. A print object of several instances gives one live object per instance.
fn sliced_objects(
    print: &mut pf::Print, object_config: &PrintObjectConfig, region_config: &PrintRegionConfig, filaments: usize,
) -> Result<Vec<SlicedObject>> {
    let mut out = Vec::new();
    for k in 0..print.m_objects.len() {
        let mut object = print.m_objects.remove(k);
        let regions: Vec<PrintRegionConfig> = object
            .all_regions()
            .iter()
            .map(|region| live_region_config(region.borrow().config(), &print.m_default_region_config, region_config))
            .collect::<Result<_>>()?;
        let config = live_object_config(object.config(), &print.m_default_object_config, object_config)?;
        let live_regions: Vec<Arc<crate::print_region::PrintRegion>> =
            regions.iter().enumerate().map(|(i, c)| Arc::new(crate::print::live_print_region(c.clone(), i as i32))).collect();
        let mut cores = ProjectSliceCores {
            regions: Arc::new(crate::print_object::PrintObjectRegions::with_regions(live_regions)),
            config: config.clone(),
            error: None,
        };
        let sliced = object.slice(print, &mut cores);
        if let Some(error) = cores.error {
            return Err(error.into());
        }
        sliced.map_err(|error| match error {
            crate::print_object_slice::PrintObjectSliceError::Canceled(_) => anyhow::Error::from(crate::Error::Cancelled),
            crate::print_object_slice::PrintObjectSliceError::SlicingError(text)
            | crate::print_object_slice::PrintObjectSliceError::InvalidArgument(text) => anyhow::anyhow!(text),
        })?;

        let layers = std::mem::take(&mut object.m_layers);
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
        let seam = seam_facets(model_object, &trafo_centered);
        let params = object.slicing_parameters();
        for instance in object.instances() {
            let mut live = PrintObject::new();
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
            live.seam_facets = seam.clone();
            live.num_total_filaments = filaments;
            live.mm_painted = object.is_mm_painted(print);
            if params.has_raft() {
                live.raft_lift = Some((params.raft_layers(), params.object_print_z_min));
                live.raft_gap_object = params.gap_raft_object;
            }
            out.push(SlicedObject {
                object: live,
                applied: k,
                regions: regions.clone(),
                layers: layers.clone(),
                bounding_box: object.bounding_box(),
            });
        }
        print.m_objects.insert(k, object);
    }
    Ok(out)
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

/// Whether `input` is sliced by [`slice_project`]: a project of Bambu Studio with its settings, sliced as it is.
pub(super) fn takes(input: &Path, settings_override: Option<&Path>, job: &CliJobSettings<'_>) -> Result<bool> {
    Ok(crate::engine::engine().slices_project_from_model()
        && crate::faithful_gate("PROJECT_MODEL_PATH")
        && (settings_override.is_none() || crate::faithful_gate("PROJECT_PATH_TAKES_SETTINGS_FILE"))
        && job.nozzle.is_none()
        && threemf_is_from_bambu_studio(input)?
        && embedded_settings(input)?.is_some())
}

/// The settings of the run as `Print::apply` takes them, and what the run keeps of the steps before it.
struct ProjectSettings {
    value: serde_json::Value,
    config_block: Option<serde_json::Value>,
    print_variant_index: Vec<i32>,
    /// `m_ori_full_print_config` (PrintApply.cpp:1453)
    ori_full_print_config: Option<DynamicPrintConfig>,
    /// The engine ships no presets for the project: its settings lie over the command line's own defaults.
    flat: bool,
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
}

fn settings_of_file(path: &Path, job: &CliJobSettings<'_>) -> Result<SettingsOfFile> {
    let text = fs::read_to_string(path).with_context(|| format!("Failed to read settings: {path:?}"))?;
    let mut settings: serde_json::Value = serde_json::from_str(&text).with_context(|| format!("Failed to parse settings JSON: {path:?}"))?;
    let machine_name = (settings.get("type").and_then(|v| v.as_str()) == Some("machine"))
        .then(|| settings.get("name").and_then(|v| v.as_str()).map(str::to_owned))
        .flatten();
    apply_load_from_json_fan_fallbacks(&mut settings);
    let relative_extrusion = settings.get(EXTRUSION_MODE).and_then(|requested| external_extrusion_mode(path, requested));
    let nozzle_map = crate::engine::engine().front_end_maps_filaments_to_nozzles() && read_external_nozzle_map(&mut settings);
    job.apply_file_parent(Some(path), &mut settings)?;
    Ok(SettingsOfFile { settings, relative_extrusion, nozzle_map, machine_name })
}

fn config_text(config: &DynamicPrintConfig, key: &str) -> String {
    config.option(key).and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionString>()).map(|o| o.value.clone()).unwrap_or_default()
}

/// The steps of the front end on the project's settings, in its order: the flags, the nozzle stats, the plate's
/// filament map (src/cli_plate_settings.cpp), the legacy placeholders, and what Print::apply does first.
fn project_settings(
    input: &Path, settings_file: Option<&Path>, project: &mut ImportedProject, plate: &Model, plate_index: usize, embedded: &str, legacy_gcode: LegacyGcode<'_>, job: &CliJobSettings<'_>,
    verbose: bool,
) -> Result<ProjectSettings> {
    let mut value: serde_json::Value = serde_json::from_str(embedded).context("Failed to parse 3MF settings JSON")?;
    // src/cli_load_project_archive.cpp:1250-1346: over the presets this engine ships, as the desktop app loads a project.
    let mut file = crate::print::full_print_config_from_settings(&value);
    if !job.project_settings_as_saved {
        let loaded = project_presets::load_desktop_project_presets(input, &file, &value, &project.presets, project.file_version.clone())?;
        emit_slicer_event(&project_presets::desktop_load_event(&loaded, &file)?);
        if let project_presets::DesktopLoad::Rebased(mut rebased) = loaded {
            project_presets::keep_file_nozzle_map(&mut rebased, &file);
            file = *rebased;
            // src/cli_load_slice_inputs.cpp:222-224: the saved tower back inside the plate.
            cli_put_tower_inside_plate(&mut file, plate, plate_index, project.plates.len().max(1));
            value = project_presets::settings_of_config(&file);
        }
    }
    let shipped = project_presets::shipped_presets_config(&file)?;
    let flat = shipped.is_none();
    if let Some(shipped) = shipped {
        project_presets::add_settings_of_shipped_presets(&mut value, &file, &shipped);
    }
    let mut relative = file.option(EXTRUSION_MODE).map(|o| o.get_bool()).transpose()?.unwrap_or(true);
    let mut supplied_nozzle_map = false;
    let mut printer_change = false;
    if let Some(path) = settings_file {
        let stated = settings_of_file(path, job)?;
        printer_change = stated.machine_name.as_deref().is_some_and(|name| !name.is_empty() && name != config_text(&file, "printer_settings_id"));
        relative = stated.relative_extrusion.unwrap_or(relative);
        supplied_nozzle_map = stated.nozzle_map;
        if let (Some(value), serde_json::Value::Object(stated)) = (value.as_object_mut(), stated.settings) {
            value.extend(stated);
        }
    }
    if value.get(EXTRUSION_MODE).is_some() || !relative {
        value[EXTRUSION_MODE] = u8::from(relative).to_string().into();
    }
    if crate::engine::engine().front_end_filament_switcher_off() {
        for key in ["enable_filament_dynamic_map", "has_filament_switcher"] {
            if !job.overrides.is_some_and(|o| o.values.contains_key(key)) {
                value[key] = "0".into();
            }
        }
    }
    let mut config = checked_job_config(&mut value, job.overrides, None)?;
    if !printer_change {
        settle_extruder_nozzle_stats(&mut config, &mut value, true)?;
    }
    if let Some(data) = project.plates.get(plate_index) {
        let manual = plate_filament_map::apply_plate_filament_map(data, &mut config)?;
        let count = crate::g_code::front_end_project_filament_count(&config);
        crate::g_code::front_end_align_per_filament_maps(&mut config, count);
        plate_filament_map::finish_nozzle_mapping(&mut config, supplied_nozzle_map, manual, verbose)?;
        plate_filament_map::publish_maps(&config, &mut value)?;
        plate_filament_map::check_plate_extruders(&config, plate, data.plate_index)?;
    }
    legacy_gcode.apply(&mut value);
    let normalized = normalized_model_config(crate::print::full_print_config_from_settings(&value))?;
    apply_model_scarf_flag(&mut value, &normalized, plate);
    if crate::engine::engine().front_end_disables_unused_prime_tower() {
        disable_prime_tower_without_multi_material(&mut value);
    }
    publish_single_nozzle_map(&mut value);
    let map_before_print_apply = clear_single_diameter_map_as_print_apply(&mut value);
    // main.cpp 11941-11970 reads the front end's own config, which Print::apply's normalization does not change.
    {
        let mut front_end = value.clone();
        if let Some(map) = &map_before_print_apply {
            front_end["filament_diameter_map"] = map.clone();
        }
        check_plate_single_nozzle_diameter(Some(plate), &front_end)?;
    }
    let config_block = config_block_settings_before_patch(&value);
    let given = |key: &str| job.overrides.is_some_and(|o| o.values.contains_key(key));
    let (print_variant_index, ori_full_print_config) = settings_before_print_apply(
        &mut value,
        &crate::engine::FrontEndJob {
            model: Some(plate),
            objects: plate.objects.len(),
            model_file: false,
            tower_given: given("wipe_tower_x") || given("wipe_tower_y"),
            arranged: false,
            plate_index,
        },
    )?;
    Ok(ProjectSettings { value, config_block, print_variant_index, ori_full_print_config, flat })
}

/// Slice plate `plate_index` of a project (src/cli_plate_print.cpp `print_plate`: PlateScope, the height ranges, one
/// `Print::apply`, the checks, process and export).
pub(super) fn slice_project(
    input: &Path, settings_file: Option<&Path>, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool,
) -> Result<()> {
    let plate_index = 0;
    let embedded = embedded_settings(input)?.context("The 3MF has no project settings")?;
    info!("Loading 3MF...");
    let mut project = load_bbs_model_and_config(input)?;
    let mut plate = threemf_model_for_print(&PlateLayout::of(&project).scoped(&project.model, &project.plates, plate_index));
    for instance in plate.objects.iter_mut().flat_map(|object| object.instances.iter_mut()) {
        // src/cli_load_slice_inputs.cpp `finish_loaded_geometry`
        instance.use_loaded_id_for_label = true;
    }
    let settings = project_settings(input, settings_file, &mut project, &plate, plate_index, &embedded, legacy_gcode, &job, verbose)?;
    drop(project);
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
    let full = with_bed_temperatures(crate::print::full_print_config_from_settings(&settings.value));
    let mut applied =
        crate::support::tree_support_3d::assemble_faithful_print_with_variants(&plate, &full, &settings.print_variant_index);
    if let Some(ori) = settings.ori_full_print_config {
        let mut ori = with_bed_temperatures(ori);
        // What Print::apply settled of the configuration before it kept it (PrintApply.cpp:1305-1453).
        let settled = applied.base.base.m_ori_full_print_config.diff(&full)?;
        ori.apply_only(&applied.base.base.m_ori_full_print_config, &settled, true)?;
        applied.base.base.m_ori_full_print_config = ori;
    }
    if applied.m_objects.is_empty() {
        // GCode.cpp 2812-2814, 2828-2830.
        return Err(anyhow::Error::new(ExportSlicingError {
            kind: "N6Slic3r12SlicingErrorE",
            message: "No object can be printed. Maybe too small".to_owned(),
        }));
    }

    let mut print = Print::new();
    print.apply(print_config, region_config.clone());
    // main.cpp 12003-12033: the event comes out of validate before its warnings and its error.
    let clearance_event = clearance_violation_event(Some(&plate), Some(&settings.value), plate.objects.len() > 1);
    print.raw_settings = Some(settings.value);
    print.config_block_settings = settings.config_block;
    print.print_variant_index = settings.print_variant_index;
    print.cli_fill_density = job.overrides.and_then(|o| o.fill_density);
    print.cli_bed_temperature = job.overrides.and_then(|o| o.values.get("bed_temperature")?.parse().ok());
    print.set_live_brim_model(plate.clone());
    print.set_model(plate.clone());
    print.set_extruders_model(plate);
    print.set_status_callback(|percent, message| info!("Progress: {percent}% - {message}"));
    applied.set_BBL_Printer(print.is_bbl_printer());
    if applied.is_sequential_print() {
        // Print.cpp:1126, in Print::validate: the order of the instances, which is kept on them. The checks below make
        // prints of their own.
        crate::g_code::gcode_class::sort_object_instances_by_model_order(&mut applied, true);
    }
    print.set_sliced_objects(sliced_objects(&mut applied, &object_config, &region_config, filaments)?);

    if let Some(event) = clearance_event.as_deref() {
        use std::io::Write;
        let mut out = std::io::stdout();
        let _ = out.write_all(event.as_bytes());
        let _ = out.flush();
    }
    let validation = no_check_layer_height_warning(validate_and_emit_warnings(&print), job.no_check);
    if !validation.string.is_empty() && !validation.is_warning {
        return Err(validation_refusal(validation));
    }
    if let Some(no_check) = job.no_check {
        print.no_check = no_check;
    }
    info!("Running Print::process() pipeline...");
    print.process_applied(&mut applied).context("Failed to process print")?;
    info!("Exporting G-code...");
    if let Some(parent) = output.parent() {
        fs::create_dir_all(parent).with_context(|| format!("Failed to create output directory {parent:?}"))?;
    }
    print.export_applied(&mut applied, output).with_context(|| format!("Failed to export G-code to {output:?}"))?;
    crate::g_code::correct_filament_volume_line(output)?;
    cli_emit_filament_map_limited(&print);
    info!("Output written to: {output:?}");
    Ok(())
}
