//! What `PrintObject::slice_volumes()` (PrintObjectSlice.cpp:2100-2450) asks of the painted facets and of the
//! interlocking, on a print object of the loaded Model: `multi_material_segmentation_by_painting` and
//! `fuzzy_skin_segmentation_by_painting` (MultiMaterialSegmentation.cpp:2166-2710) over every part of the object, and
//! `InterlockingGenerator` (Interlocking/InterlockingGenerator.cpp:27-130).

use std::sync::Arc;

use crate::config::ConfigOptionResolver;
use crate::geometry::{ExPolygons, Point, Polygons};
use crate::geometry::geometry::Transform3d;
use crate::multi_material_segmentation::{
    multi_material_segmentation_by_painting_tier1, EffectiveColorPenetrationLayers, MmuTopBottomPrintObject, TopBottomRegionCfg,
    TopBottomSource,
};
use crate::print::faithful as pf;
use crate::print_config::PrintObjectConfig;
use crate::print_object_slice::SliceVolumesCores;
use crate::triangle_mesh::indexed_triangle_set;
use crate::triangle_selector::{EnforcerBlockerType, TriangleSelector};

/// Row-major 4x4 of a Transform3d, the form the mesh slicer takes a trafo in.
pub(super) fn rows16(t: &Transform3d) -> [f64; 16] {
    let mut out = [0.; 16];
    for r in 0..3 {
        for c in 0..4 {
            out[r * 4 + c] = t[(r, c)];
        }
    }
    out[15] = 1.;
    out
}

fn flat(its: &indexed_triangle_set) -> Vec<f32> {
    its.vertices.iter().flat_map(|v| [v.x, v.y, v.z]).collect()
}

fn cfg_float(config: &crate::print_config::config_def::DynamicPrintConfig, key: &str) -> f64 {
    config.option(key).and_then(|o| o.get_float().ok()).unwrap_or(0.)
}

fn cfg_int(config: &crate::print_config::config_def::DynamicPrintConfig, key: &str) -> i32 {
    config.option(key).and_then(|o| o.get_int().ok()).unwrap_or(0)
}

/// `slice_mesh_ex`'s input per layer: the surfaces of every region of the layer, in the order of the regions
/// (MultiMaterialSegmentation.cpp:2190-2192), with `float(slice_z)`'s double beside them.
fn layer_slices(object: &pf::PrintObject) -> (Vec<ExPolygons>, Vec<f64>) {
    object
        .layers()
        .iter()
        .map(|layer| {
            let slices: ExPolygons =
                layer.regions().iter().flat_map(|region| region.slices.surfaces.iter().map(|s| s.expolygon.clone())).collect();
            (slices, layer.slice_z)
        })
        .unzip()
}

/// The painted facets of one part, its annotation read once: `get_facets` and `get_facets_strict` of
/// FacetsAnnotation (Model.cpp:4599-4650) make a TriangleSelector for every call.
struct PaintedPart {
    selector: TriangleSelector,
    /// `print_object.trafo_centered() * mv->get_matrix()` (MultiMaterialSegmentation.cpp:1382-1392).
    volume_trafo: Transform3d,
}

/// The print object as `mmu_segmentation_top_and_bottom_layers` (MultiMaterialSegmentation.cpp:1356-1636) reads it.
struct PaintedObject<'a> {
    print: &'a pf::Print,
    object: &'a pf::PrintObject,
    parts: Vec<PaintedPart>,
    regions: Vec<TopBottomRegionCfg>,
    region_configs: Vec<pf::PrintRegionConfig>,
}

impl<'a> PaintedObject<'a> {
    fn new(print: &'a pf::Print, object: &'a pf::PrintObject) -> Self {
        let trafo_centered = object.trafo_centered();
        let parts = object
            .model_object(print)
            .volumes
            .iter()
            .filter(|volume| volume.is_model_part())
            .map(|volume| PaintedPart {
                selector: volume.mmu_segmentation_facets.selector_of(volume.mesh()),
                volume_trafo: crate::geometry::geometry::eigen::transform_mul(&trafo_centered, &volume.get_matrix(false, false, false, false)),
            })
            .collect();
        let region_configs: Vec<pf::PrintRegionConfig> = object.all_regions().iter().map(|r| r.borrow().config().clone()).collect();
        let regions = region_configs
            .iter()
            .map(|config| {
                let wall_filament = cfg_int(config, "wall_filament").max(1) as usize;
                let speeds = crate::gcode::wipe_tower::cfg_floats(config, "gap_infill_speed");
                TopBottomRegionCfg {
                    wall_filament,
                    outer_wall_line_width: cfg_float(config, "outer_wall_line_width"),
                    top_color_penetration_layers: cfg_int(config, "top_color_penetration_layers"),
                    bottom_color_penetration_layers: cfg_int(config, "bottom_color_penetration_layers"),
                    gap_fill_speed: crate::gcode::wipe_tower::get_at(&speeds, print.get_process_config_idx(wall_filament as u32 - 1)),
                }
            })
            .collect();
        PaintedObject { print, object, parts, regions, region_configs }
    }

    /// The painted facets the side segmentation projects (MultiMaterialSegmentation.cpp:2292-2304): each part's, per
    /// filament, through `trafo().cast<float>() * get_matrix().cast<float>()`.
    fn submeshes(&self, num_extruders: usize) -> Vec<(u8, indexed_triangle_set)> {
        let mut out = Vec::new();
        let volumes = self.object.model_object(self.print).volumes.iter().filter(|volume| volume.is_model_part());
        for (part, volume) in self.parts.iter().zip(volumes) {
            let matrix = volume.get_matrix(false, false, false, false);
            for extruder in 1..=num_extruders {
                push_projected(&mut out, extruder as u8, part.selector.get_facets(EnforcerBlockerType(extruder as i8)), self.print, self.object, &matrix);
            }
        }
        out
    }

    fn vertices_for_slicing(&self, volume_idx: usize, painted: &indexed_triangle_set) -> Vec<nalgebra::Vector3<f32>> {
        crate::triangle_mesh_slicer::transform_verts_unified(
            &rows16(&self.parts[volume_idx].volume_trafo),
            crate::libslic3r::scaling_factor(),
            (0., 0., 0.),
            &flat(painted),
        )
        .chunks_exact(3)
        .map(|c| nalgebra::Vector3::new(c[0], c[1], c[2]))
        .collect()
    }
}

fn push_projected(
    out: &mut Vec<(u8, indexed_triangle_set)>, color: u8, mut its: indexed_triangle_set, print: &pf::Print, object: &pf::PrintObject,
    matrix: &Transform3d,
) {
    if its.indices.is_empty() {
        return;
    }
    let moved = if crate::engine::engine().paint_is_projected_in_the_frame_of_the_slices() {
        let trafo = crate::geometry::geometry::eigen::transform_mul(&object.trafo_sliced(print), matrix);
        crate::triangle_mesh_slicer::transform_verts_affine_f32(&rows16(&trafo), &flat(&its))
    } else {
        crate::triangle_mesh_slicer::transform_verts_affine_f32_pair(&rows16(object.trafo()), &rows16(matrix), &flat(&its))
    };
    for (v, to) in its.vertices.iter_mut().zip(moved.chunks_exact(3)) {
        (v.x, v.y, v.z) = (to[0], to[1], to[2]);
    }
    out.push((color, its));
}

impl MmuTopBottomPrintObject for PaintedObject<'_> {
    fn num_extruders(&self) -> usize {
        filament_count(self.print) + 1
    }
    fn multi_diameter_mode(&self) -> bool {
        crate::print_config::config_def::multi_nozzle_diameter_mode_enabled(self.print.full_print_config())
    }
    fn num_printing_regions(&self) -> usize {
        self.regions.len()
    }
    fn printing_region_config(&self, i: usize) -> &TopBottomRegionCfg {
        &self.regions[i]
    }
    fn effective_color_penetration_layers(&self, config: &TopBottomRegionCfg, filament_override: usize) -> EffectiveColorPenetrationLayers {
        let i = self.regions.iter().position(|region| std::ptr::eq(region, config)).expect("a region of the object");
        crate::multi_material_segmentation::effective_color_penetration_layers(self.print, self.object, &self.region_configs[i], filament_override as u32)
    }
    fn layer_region_slices(&self, layer_idx: usize) -> Vec<(&TopBottomRegionCfg, ExPolygons)> {
        let regions = self.object.layers()[layer_idx].regions().iter().filter(|region| !region.slices.surfaces.is_empty());
        regions.map(|region| (&self.regions[region.region_id()], region.slices.surfaces.iter().map(|s| s.expolygon.clone()).collect())).collect()
    }
    fn part_limiting_color_penetration(&self, volume_idx: usize) -> Option<&[ExPolygons]> {
        let mut parts = self.object.model_object(self.print).volumes.iter().filter(|volume| volume.is_model_part());
        let volume = parts.nth(volume_idx)?;
        self.object.limits_color_penetration(self.print, volume).then(|| self.object.find_part_slices(volume.id()).unwrap_or(&[]))
    }
    fn zs_from_layers(&self) -> Vec<f32> {
        self.object.layers().iter().map(|layer| layer.slice_z as f32).collect()
    }
    fn layers_size(&self) -> usize {
        self.object.layer_count()
    }
    fn layer_height(&self, layer_idx: usize) -> f64 {
        self.object.layers()[layer_idx].height
    }
    fn layer_region_configs(&self, layer_idx: usize) -> Vec<&TopBottomRegionCfg> {
        self.object.layers()[layer_idx].regions().iter().map(|region| &self.regions[region.region_id()]).collect()
    }
    fn model_part_volumes(&self) -> usize {
        self.parts.len()
    }
    fn get_facets_strict(&self, volume_idx: usize, extruder_idx: usize) -> indexed_triangle_set {
        self.parts[volume_idx].selector.get_facets_strict(EnforcerBlockerType(extruder_idx as i8))
    }
    fn is_volume_sinking(&self, volume_idx: usize, painted: &indexed_triangle_set) -> bool {
        crate::multi_material_segmentation::is_volume_sinking(painted, &self.parts[volume_idx].volume_trafo)
    }
    fn slice_mesh_slabs(
        &self, volume_idx: usize, painted: &indexed_triangle_set, zs: &[f32], want_top: bool, want_bottom: bool,
    ) -> (Vec<Polygons>, Vec<Polygons>) {
        let trafo = rows16(&self.parts[volume_idx].volume_trafo);
        crate::triangle_mesh_slicer::slice_mesh_slabs_trafo(painted, zs, &trafo, want_top, want_bottom, &|| {})
    }
    fn slice_mesh(&self, volume_idx: usize, painted: &indexed_triangle_set, z: f32) -> Polygons {
        let verts = self.vertices_for_slicing(volume_idx, painted);
        crate::triangle_mesh_slicer::slice_mesh_at_z_transformed(painted, &verts, z)
    }
    fn nozzle_diameter_for_filament(&self, wall_filament: usize) -> f32 {
        pf::nozzle_diameter_for_filament(self.print.config(), wall_filament as u32)
    }
    fn default_line_width_opt(&self) -> f64 {
        cfg_float(self.object.config(), "line_width")
    }
    fn preset_nozzle_diameter(&self) -> f32 {
        crate::print_config::config_def::primary_nozzle_diameter(self.print.full_print_config()) as f32
    }
    fn gap_infill_speed(&self, config: &TopBottomRegionCfg) -> f64 {
        config.gap_fill_speed
    }
}

/// `print_object.print()->config().filament_colour.size()`.
fn filament_count(print: &pf::Print) -> usize {
    crate::gcode::wipe_tower::cfg_strings(print.config(), "filament_colour").len()
}

/// The slices of the object's negative parts, with the default parameters of MeshSlicingParamsEx
/// (MultiMaterialSegmentation.cpp:2226-2241); `None` without one.
fn negative_slices(print: &pf::Print, object: &pf::PrintObject) -> Option<Vec<ExPolygons>> {
    let zs: Vec<f32> = object.layers().iter().map(|layer| layer.slice_z as f32).collect();
    let trafo_centered = object.trafo_centered();
    let mut out: Option<Vec<ExPolygons>> = None;
    for volume in object.model_object(print).volumes.iter().filter(|volume| volume.is_negative_volume()) {
        let mut params = crate::triangle_mesh_slicer::MeshSlicingParamsEx::default();
        params.base.frame_trafo = Some(rows16(&crate::geometry::geometry::eigen::transform_mul(
            &trafo_centered,
            &volume.get_matrix(false, false, false, false),
        )));
        let slices = crate::triangle_mesh_slicer::slice_mesh_ex(&volume.mesh().to_triangle_mesh(), &zs, &params, &|| {});
        let all = out.get_or_insert_with(|| vec![ExPolygons::new(); zs.len()]);
        for (layer, slice) in all.iter_mut().zip(slices) {
            layer.extend(slice);
        }
    }
    out
}

/// What the steps of an engine that segments the live object ([`crate::print_object::PrintObject::finish_model_slices`]) read of the
/// painted facets of `object`: those of every part per filament, projected and strict (MultiMaterialSegmentation.cpp of Snapmaker
/// Orca 1206-1257, 2060-2090), those painted with fuzzy skin, and the regions of the paint in each height range.
pub(super) fn set_painted_facets(print: &pf::Print, object: &pf::PrintObject, live: &mut crate::print_object::PrintObject) {
    let model_object = object.model_object(print);
    live.paint_frame_offset = Some((object.center_offset().x, object.center_offset().y));
    live.mm_painted = crate::gcode::wipe_tower::cfg_floats(print.config(), "filament_diameter").len() > 1 && object.is_mm_painted(print);
    if live.mm_painted {
        let filaments = crate::gcode::wipe_tower::cfg_floats(print.config(), "filament_diameter").len();
        let states = crate::engine::engine().num_total_filaments(filament_count(print), print.config()).max(filaments) + 1;
        let trafo_sliced = object.trafo_sliced(print);
        for volume in model_object.volumes.iter().filter(|volume| volume.is_model_part()) {
            let selector = volume.mmu_segmentation_facets.selector_of(volume.mesh());
            let matrix = volume.get_matrix(false, false, false, false);
            let strict_trafo = rows16(&crate::geometry::geometry::eigen::transform_mul(&trafo_sliced, &matrix));
            for state in 0..states {
                let facets = |strict: bool| {
                    let state = EnforcerBlockerType(state as i8);
                    if strict { selector.get_facets_strict(state) } else { selector.get_facets(state) }
                };
                if state > 0 {
                    push_projected(&mut live.painted_submeshes, state as u8, facets(false), print, object, &matrix);
                }
                let strict = facets(true);
                if !strict.indices.is_empty() {
                    live.painted_submeshes_strict.push((state as u8, strict));
                    live.painted_strict_trafos.push(strict_trafo);
                }
            }
        }
    }
    if model_object.is_fuzzy_skin_painted() {
        let mut painted = Vec::new();
        for volume in model_object.volumes.iter().filter(|volume| volume.is_model_part()) {
            let facets = volume.fuzzy_skin_facets.get_facets(volume.mesh(), EnforcerBlockerType(1));
            push_projected(&mut painted, 1, facets, print, object, &volume.get_matrix(false, false, false, false));
        }
        let mut all = indexed_triangle_set::default();
        painted.iter().for_each(|(_, its)| crate::triangle_mesh::its_merge(&mut all, its));
        live.fuzzy_skin_submesh = Some(all);
    }
    if let Some(shared) = object.m_shared_regions.as_ref().filter(|_| live.mm_painted || live.fuzzy_skin_submesh.is_some()) {
        let id = |region: &Option<pf::PrintRegionPtr>| region.as_ref().map(|region| region.borrow().print_object_region_id() as usize);
        live.painted_layer_ranges = shared
            .borrow()
            .layer_ranges
            .iter()
            .map(|range| crate::print_object::PaintedLayerRange {
                layer_height_range: range.layer_height_range,
                painted_regions: range
                    .painted_regions
                    .iter()
                    .filter_map(|painted| {
                        Some((painted.extruder_id as usize, id(&range.volume_regions[painted.parent as usize].region)?, id(&painted.region)?))
                    })
                    .collect(),
                fuzzy_skin_painted_regions: range
                    .fuzzy_skin_painted_regions
                    .iter()
                    .filter_map(|painted| Some((usize::try_from(painted.parent_print_object_region_id(range)).ok()?, id(&painted.region)?)))
                    .collect(),
            })
            .collect();
    }
}

/// The painting and interlocking of an object of the loaded Model. `regions` and `config` are the live forms of the
/// object's regions and config, which the interlocking reads.
pub(super) struct ProjectSliceCores {
    pub regions: Arc<crate::print_object::PrintObjectRegions>,
    pub config: PrintObjectConfig,
    pub error: Option<crate::Error>,
}

impl ProjectSliceCores {
    /// The interlocking generator over the layers of `object`.
    fn with_live_object(&mut self, object: &mut pf::PrintObject, f: impl FnOnce(&mut crate::print_object::PrintObject) -> crate::Result<()>) {
        let mut live = crate::print_object::PrintObject::new();
        live.config = self.config.clone();
        live.set_shared_regions(self.regions.clone());
        live.layers = std::mem::take(&mut object.m_layers);
        if let Err(error) = f(&mut live) {
            self.error.get_or_insert(error);
        }
        object.m_layers = live.layers;
    }
}

impl SliceVolumesCores for ProjectSliceCores {
    fn multi_material_segmentation_by_painting(&mut self, print: &pf::Print, print_object: &pf::PrintObject) -> Vec<Vec<ExPolygons>> {
        let num_extruders = filament_count(print);
        let painted = PaintedObject::new(print, print_object);
        let (slices, zs) = layer_slices(print_object);
        // MultiMaterialSegmentation.cpp:2456-2461
        let cut = |key: &str| {
            if print_object.has_interlocking_beam() {
                0.
            } else {
                (cfg_float(print_object.config(), key) / crate::libslic3r::scaling_factor()) as f32
            }
        };
        let center: &Point = print_object.center_offset();
        multi_material_segmentation_by_painting_tier1(
            &slices,
            &zs,
            &painted.submeshes(num_extruders),
            num_extruders,
            cut("mmu_segmented_region_max_width"),
            cut("mmu_segmented_region_interlocking_depth"),
            *center,
            Some(TopBottomSource::PrintObject(&painted)),
            negative_slices(print, print_object).as_deref(),
        )
    }

    /// MultiMaterialSegmentation.cpp:2482-2710: the colour segmentation's steps with the one colour of the painted
    /// fuzzy skin, without negative volumes, tops and bottoms, cut at the widest external perimeter.
    fn fuzzy_skin_segmentation_by_painting(&mut self, print: &pf::Print, print_object: &pf::PrintObject) -> Vec<Vec<ExPolygons>> {
        let mut submeshes = Vec::new();
        for volume in print_object.model_object(print).volumes.iter().filter(|volume| volume.is_model_part()) {
            let facets = volume.fuzzy_skin_facets.get_facets(volume.mesh(), EnforcerBlockerType(1));
            push_projected(&mut submeshes, 1, facets, print, print_object, &volume.get_matrix(false, false, false, false));
        }
        // :2681-2686
        let layer_height = cfg_float(print_object.config(), "layer_height");
        let mut max_width = 0f32;
        for region in print_object.all_regions() {
            let role = crate::flow::FlowRole::ExternalPerimeter;
            match crate::print_object_slice::print_region_flow(print, print_object, &region.borrow(), role, layer_height, false) {
                Ok(flow) => max_width = max_width.max(flow.width() as f32),
                Err(error) => {
                    self.error.get_or_insert(crate::Error::Slicing(format!("{error:?}")));
                }
            }
        }
        let (slices, zs) = layer_slices(print_object);
        multi_material_segmentation_by_painting_tier1(
            &slices,
            &zs,
            &submeshes,
            1,
            (max_width as f64 / crate::libslic3r::scaling_factor()) as f32,
            0.,
            *print_object.center_offset(),
            None,
            None,
        )
        .into_iter()
        .map(|mut colors| {
            // The C++ keeps the unpainted rest as the first entry (:2698); apply_fuzzy_skin_segmentation reads the second.
            colors.insert(0, ExPolygons::new());
            colors
        })
        .collect()
    }

    fn generate_interlocking_structure(&mut self, _print: &pf::Print, print_object: &mut pf::PrintObject) {
        self.with_live_object(print_object, crate::interlocking::interlocking_generator::InterlockingGenerator::generate_interlocking_structure);
    }

    fn generate_embedding_wall(&mut self, _print: &pf::Print, print_object: &mut pf::PrintObject) {
        self.with_live_object(print_object, crate::interlocking::interlocking_generator::InterlockingGenerator::generate_embedding_wall);
    }
}
