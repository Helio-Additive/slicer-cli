//! PrintObjectSlice.cpp.

mod conical_overhang;
mod local_z_pass_heights;
pub mod local_z_plan;
mod local_z_sequence;
mod mixed_offsets;
pub mod mm_segmentation;
mod polyholes;

pub use conical_overhang::apply_conical_overhang;
pub use mm_segmentation::apply_mm_segmentation;

use crate::clipper_utils::{closing_ex, diff, diff_ex, intersection_ex, offset_ex, opening, to_polygons, union_ex, union_ex_polygons};
use crate::config_access::ConfigAccess;
use crate::multi_material_segmentation::fuzzy_skin_segmentation_by_painting;
use libslic3r::elephant_foot_compensation::elephant_foot_compensation_expolygons_with_flow;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{ExPolygons, Point, Polygons};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{scaled_epsilon, scaling_factor, EPSILON};
use libslic3r::print_object::PrintObject;
use libslic3r::print_object_slice::shrink_contour_holes as _shrink_contour_holes;
use libslic3r::shortest_path::chain_points;
use libslic3r::surface::{to_expolygons, SurfaceType};
use libslic3r::surface_collection::SurfaceCollection;
use libslic3r::Result;

/// ElephantFootCompensation.hpp `ExPolygons elephant_foot_compensation(const ExPolygons &input, const Flow
/// &external_perimeter_flow, const double compensation)`
pub type ElephantFootCompensation = fn(&ExPolygons, &Flow, f64) -> ExPolygons;

/// PrintObjectSlice.cpp:5378-5522, the end of `void PrintObject::slice_volumes()` ("Slicing volumes - make_slices in
/// parallel"): the XY contour and hole size compensation, the Elephant foot compensation of the first
/// `elefant_foot_compensation_layers` layers, and `Layer::make_slices()`. `mm_painted` is
/// `num_extruders > 1 && this->is_mm_painted()`, `elephant_foot_compensation` the function of that name for expolygons and a
/// flow.
pub fn make_slices_compensated(this: &mut PrintObject, mm_painted: bool, elephant_foot_compensation: ElephantFootCompensation) -> Result<()> {
    let m_config = this.config().engine_options.get().clone();
    // Compensation value, scaled. Only applying the negative scaling here, as the positive scaling has already been applied during slicing.
    let xy_hole_scaled = if mm_painted { 0. } else { (m_config.float("xy_hole_compensation") / scaling_factor()) as f32 };
    let xy_contour_scaled = if mm_painted { 0. } else { (m_config.float("xy_contour_compensation") / scaling_factor()) as f32 };
    let elephant_foot_compensation_scaled = if m_config.int("raft_layers") == 0 {
        // Only enable Elephant foot compensation if printing directly on the print bed.
        (m_config.float("elefant_foot_compensation") / scaling_factor()) as f32
    } else {
        0.
    };
    let elefant_foot_compensation_layers = m_config.int("elefant_foot_compensation_layers");
    // `static const float eps` of the C++: the value of the first object sliced by the process.
    let eps = (m_config.float("slice_closing_radius") / scaling_factor() * 1.5) as f32;

    // The uncompensated slices of each layer in case the Elephant foot compensation is applied.
    let uncompensated: Vec<Option<ExPolygons>> = this.parallel_for_layers(|layer_id, layer| {
        // Apply size compensation and perform clipping of multi-part objects.
        let elfoot = if elephant_foot_compensation_scaled > 0. && (layer_id as i32) < elefant_foot_compensation_layers {
            (elephant_foot_compensation_scaled / elefant_foot_compensation_layers as f32).mul_add(-(layer_id as f32), elephant_foot_compensation_scaled)
        } else {
            0.
        };
        let uncompensated = if layer.regions().len() == 1 {
            compensate_single_region(layer, xy_contour_scaled, xy_hole_scaled, elfoot, elephant_foot_compensation)?
        } else {
            compensate_regions(layer, xy_contour_scaled, xy_hole_scaled, elfoot, eps, elephant_foot_compensation)?
        };
        // Merge all regions' slices to get islands, chain them by a shortest path.
        layer.make_slices();
        Ok(uncompensated)
    })?;

    if elephant_foot_compensation_scaled > 0. {
        // The Elephant foot has been compensated, therefore the elefant_foot_compensation_layers layer's lslices are shrank with the Elephant foot compensation value.
        // Store the uncompensated value there.
        //BBS: sort the lslices_elfoot_uncompensated according to shortest path before saving
        //Otherwise the travel of the layer layer would be mess.
        let n = (elefant_foot_compensation_layers.max(0) as usize).min(uncompensated.len());
        for (layer, expolygons_uncompensated) in this.layers_mut().iter_mut().zip(uncompensated).take(n) {
            let mut expolygons_uncompensated = expolygons_uncompensated.unwrap_or_default();
            let ordering_points: Vec<Point> = expolygons_uncompensated.iter().map(|ex| ex.contour.first_point()).collect();
            let order = chain_points(&ordering_points, None);
            layer.lslices = order.into_iter().map(|i| std::mem::take(&mut expolygons_uncompensated[i])).collect();
        }
    }
    Ok(())
}

/// PrintObjectSlice.cpp:5350-5357: the surface offsets of the regions that print with mixed filaments, then the Local-Z plan of
/// an object that has none from its paint.
pub fn apply_mixed_region_surface_offsets(this: &mut PrintObject) -> Result<()> {
    mixed_offsets::apply_mixed_region_surface_offsets(this)?;
    local_z_plan::plan_whole_object(this);
    Ok(())
}

/// PrintObjectSlice.cpp:872-889, the steps of `void PrintObject::slice()` after the slices are assigned to the regions: the
/// end of `slice_volumes()` (PrintObjectSlice.cpp:5376-5522), then `fix_slicing_errors()`
/// and the polyholes.
pub fn finish_slices(this: &mut PrintObject, mm_painted: bool) -> Result<()> {
    crate::interlocking_generator::generate_interlocking_structure(this)?;
    make_slices_compensated(this, mm_painted, elephant_foot_compensation_expolygons_with_flow)?;
    fix_slicing_errors(this)?;
    // Detect and process holes that should be converted to polyholes
    polyholes::_transform_hole_to_polyholes(this);
    Ok(())
}

/// PrintObjectSlice.cpp:714-833 `std::string fix_slicing_errors(PrintObject* object, LayerPtrs &layers, const
/// std::function<void()> &throw_if_canceled, int &firstLayerReplacedBy)` for the layers of the live print. The text it
/// returns is not shown by the C++ (PrintObjectSlice.cpp:881-886), and the groups of the brim, which need the layer the
/// first one is replaced by, are made by the print beside this one.
fn fix_slicing_errors(this: &mut PrintObject) -> Result<()> {
    // BBS: get largest external perimenter width of all layers
    let mut thresh = 0;
    for layer in this.layers() {
        if let Some(layerm) = layer.regions().first() {
            thresh = thresh.max(layerm.flow(FlowRole::ExternalPerimeter, layer.height)?.scaled_width());
        }
    }
    let thresh = (thresh as f64 * 0.5) as i64; // half of external perimeter width

    // BBS: detect empty layers (layers with very small regions) and mark them as problematic, then these layers will copy the nearest good layer
    // only detect empty layers near bed
    let layers = &mut this.layers;
    let is_buggy = |layer: &Layer| {
        let mut surfaces = layer.regions().iter().flat_map(|layerm| &layerm.slices.surfaces);
        surfaces.all(|surface| offset_ex(&surface.expolygon, -thresh as f32).is_empty())
    };
    let first_good = layers.iter().position(|layer| !is_buggy(layer)).unwrap_or(layers.len());
    for layer in &mut layers[..first_good] {
        layer.slicing_errors = true;
    }

    // BBS: only replace empty layers lower than 1mm
    const THRESH_EMPTY_LAYER_HEIGHT: f64 = 1.;
    for idx_layer in 0..first_good {
        if layers[idx_layer].print_z >= THRESH_EMPTY_LAYER_HEIGHT {
            continue;
        }
        // Find the first valid layer above the current layer. No layer below it is valid, as the detection ends with the
        // first valid one.
        let reached = (idx_layer + 1..layers.len()).find(|&j| !layers[j].slicing_errors || layers[j].print_z >= THRESH_EMPTY_LAYER_HEIGHT);
        let Some(upper) = reached.filter(|&j| !layers[j].slicing_errors) else {
            layers[idx_layer].make_slices();
            continue;
        };
        // Try to repair the layer surfaces by merging all contours and all holes from neighbor layers.
        for region_id in 0..layers[idx_layer].region_count() {
            let expolys = to_expolygons(&layers[upper].regions()[region_id].slices.surfaces);
            if !expolys.is_empty() {
                layers[idx_layer].regions_mut()[region_id].slices.set(&union_ex(&expolys[..]), SurfaceType::Internal);
            }
        }
        // Update layer slices after repairing the single regions.
        layers[idx_layer].make_slices();
    }

    // remove empty layers from bottom
    while layers.first().is_some_and(|front| front.lslices.is_empty() || front.empty()) {
        layers.remove(0);
        for layer in layers.iter_mut() {
            // `layers.front()->lower_layer = nullptr`: the links are indices, which move down with the layers.
            layer.lower_layer_id = layer.lower_layer_id.and_then(|id| id.checked_sub(1));
            layer.upper_layer_id = layer.upper_layer_id.and_then(|id| id.checked_sub(1));
            let id = layer.id() - 1;
            layer.set_id(id);
            for layerm in layer.regions_mut() {
                layerm.set_layer_id(id);
            }
        }
    }
    // BBS: first layer slices are sorted by volume group, if the first layer is empty and replaced by the 2nd layer
    if first_good > 0 && layers.len() > 1 {
        this.first_layer_replaced_by = 1;
    }
    if this.layers.is_empty() {
        // PrintObjectSlice.cpp:908-909
        return Err(libslic3r::Error::Process(libslic3r::app_slice::ExportSlicingError {
            kind: libslic3r::app_slice::ExportSlicingError::SLICING_ERROR,
            message: "No layers were detected. You might want to repair your STL file(s) or check their size or thickness and retry.\n".into(),
        }));
    }
    Ok(())
}

/// PrintObjectSlice.cpp:5409-5443: optimized version for a single region layer, growing or shrinking.
fn compensate_single_region(
    layer: &mut Layer,
    xy_contour_scaled: f32,
    xy_hole_scaled: f32,
    elfoot: f32,
    elephant_foot_compensation: ElephantFootCompensation,
) -> Result<Option<ExPolygons>> {
    let xy_compensation = |mut expolygons: ExPolygons| {
        if xy_contour_scaled > 0. || xy_hole_scaled > 0. {
            expolygons = _shrink_contour_holes(0f32.max(xy_contour_scaled) as f64, 0f32.max(xy_hole_scaled) as f64, &expolygons);
        }
        if xy_contour_scaled < 0. || xy_hole_scaled < 0. {
            expolygons = _shrink_contour_holes(0f32.min(xy_contour_scaled) as f64, 0f32.min(xy_hole_scaled) as f64, &expolygons);
        }
        expolygons
    };
    let height = layer.height;
    let layerm = &mut layer.regions_mut()[0];
    if elfoot > 0. {
        // Apply the elephant foot compensation and store the original layer slices without the Elephant foot compensation applied.
        let expolygons_to_compensate = xy_compensation(to_expolygons(&layerm.slices.surfaces));
        let flow = layerm.flow(FlowRole::ExternalPerimeter, height)?;
        // unscale<double>(elfoot)
        let compensated = elephant_foot_compensation(&expolygons_to_compensate, &flow, elfoot as f64 * scaling_factor());
        layerm.slices.set(&union_ex(&compensated[..]), SurfaceType::Internal);
        return Ok(Some(expolygons_to_compensate));
    }
    // Apply the XY contour and hole size compensation.
    if xy_contour_scaled != 0. || xy_hole_scaled != 0. {
        let expolygons = xy_compensation(to_expolygons(&layerm.slices.surfaces));
        layerm.slices.set(&expolygons, SurfaceType::Internal);
    }
    Ok(None)
}

/// PrintObjectSlice.cpp:5444-5497: a layer of several regions.
fn compensate_regions(
    layer: &mut Layer,
    xy_contour_scaled: f32,
    xy_hole_scaled: f32,
    elfoot: f32,
    eps: f32,
    elephant_foot_compensation: ElephantFootCompensation,
) -> Result<Option<ExPolygons>> {
    let mut uncompensated = None;
    let max_growth = xy_hole_scaled.max(xy_contour_scaled);
    let min_growth = xy_hole_scaled.min(xy_contour_scaled);
    if max_growth > 0. {
        //BBS: merge polygons because region can cut "holes".
        //Then, cut them to give them again later to their region
        let merged = layer.merged_f32(scaled_epsilon() as f32);
        let merged_poly_for_holes_growing =
            _shrink_contour_holes(0f32.max(xy_contour_scaled) as f64, 0f32.max(xy_hole_scaled) as f64, &union_ex(&merged[..]));

        // BBS: clipping regions, priority is given to the first regions.
        let mut processed = Polygons::new();
        let regions = layer.regions_mut();
        let n_regions = regions.len();
        for (region_id, layerm) in regions.iter_mut().enumerate() {
            let slices = to_expolygons(&layerm.slices.surfaces);
            let mut slices = intersection_ex(&offset_ex(&slices[..], max_growth)[..], &merged_poly_for_holes_growing[..]);

            //BBS: Trim by the slices of already processed regions.
            if region_id > 0 {
                slices = diff_ex(&to_polygons(&slices)[..], &processed[..]);
            }
            if region_id + 1 < n_regions {
                // Collect the already processed regions to trim the to be processed regions.
                processed.extend(to_polygons(&slices));
            }
            layerm.slices.set(&slices, SurfaceType::Internal);
        }
    }
    if min_growth < 0. || elfoot > 0. {
        // Apply the negative XY compensation. (the ones that is <0)
        let mut trimming;
        if elfoot > 0. {
            let expolygons_to_compensate = offset_ex(&layer.merged_f32(eps)[..], -eps);
            let flow = layer.regions()[0].flow(FlowRole::ExternalPerimeter, layer.height)?;
            trimming = elephant_foot_compensation(&expolygons_to_compensate, &flow, elfoot as f64 * scaling_factor());
            uncompensated = Some(expolygons_to_compensate);
        } else {
            trimming = layer.merged_f32(scaled_epsilon() as f32);
        }
        if min_growth < 0. {
            trimming = _shrink_contour_holes(0f32.min(xy_contour_scaled) as f64, 0f32.min(xy_hole_scaled) as f64, &trimming);
        }
        //BBS: trim surfaces
        let trimming = to_polygons(&trimming);
        for layerm in layer.regions_mut() {
            // BBS: split trimming result by region
            let contour_exp = to_expolygons(&layerm.slices.surfaces);
            layerm.slices.set(&intersection_ex(&contour_exp[..], &trimming[..]), SurfaceType::Internal);
        }
    }
    Ok(uncompensated)
}

/// PrintObjectSlice.cpp:5145-5249 `template<typename ThrowOnCancel> void apply_fuzzy_skin_segmentation(PrintObject
/// &print_object, ThrowOnCancel throw_on_cancel)`: the slices of each region that are painted with fuzzy skin go to the region
/// that prints it. The XY size compensation stays.
pub fn apply_fuzzy_skin_segmentation(this: &mut PrintObject) -> Result<bool> {
    // Returns fuzzy skin segmentation based on painting in the fuzzy skin painting gizmo.
    let segmentation: Vec<ExPolygons> = fuzzy_skin_segmentation_by_painting(this)?.into_iter().map(|mut states| states.swap_remove(1)).collect();
    split_by_fuzzy_skin(this, &segmentation)?;
    Ok(false)
}

/// The loop of `apply_fuzzy_skin_segmentation()` over the layers. `segmentation` is what is painted of each layer. Returns whether
/// any geometry moved to a region of painted fuzzy skin.
pub fn split_by_fuzzy_skin(this: &mut PrintObject, segmentation: &[ExPolygons]) -> Result<bool> {
    let by_region = {
        let layers = this.layers();
        PrintObject::parallel_for(layers.len(), |layer_id| {
            let layer = &layers[layer_id];
            let painted_regions = if this.painted_layer_ranges.is_empty() {
                &this.fuzzy_skin_painted_regions
            } else {
                &mm_segmentation::layer_range_at(&this.painted_layer_ranges, layer.slice_z).fuzzy_skin_painted_regions
            };
            Ok(split_layer_by_fuzzy_skin(layer, &segmentation[layer_id], painted_regions))
        })?
    };
    let mut any_geometry_moved = false;
    for (layer, by_region) in this.layers_mut().iter_mut().zip(by_region) {
        let Some((by_region, moved)) = by_region else { continue };
        any_geometry_moved |= moved;
        // Re-create Surfaces of LayerRegions.
        for (layerm, expolygons) in layer.regions_mut().iter_mut().zip(by_region) {
            let mut surfaces = SurfaceCollection::new();
            surfaces.append(&expolygons, SurfaceType::Internal);
            layerm.slices = surfaces;
        }
    }
    Ok(any_geometry_moved)
}

/// The body of the loop over the layers: the expolygons of every region and whether any of them moved to a region of painted
/// fuzzy skin, or `None` for a layer without painted fuzzy skin.
/// `painted_regions` is (parent region, region of its painted fuzzy skin), by parent.
fn split_layer_by_fuzzy_skin(layer: &Layer, fuzzy_skin_segmentation: &ExPolygons, painted_regions: &[(usize, usize)]) -> Option<(Vec<ExPolygons>, bool)> {
    if fuzzy_skin_segmentation.is_empty() {
        return None;
    }
    let fuzzy_skin_segmentation_bbox = libslic3r::ex_polygon::get_extents(fuzzy_skin_segmentation);

    // Split LayerRegions by painted fuzzy skin regions.
    let mut any_geometry_moved = false;
    let mut by_region: Vec<(ExPolygons, bool)> = vec![(ExPolygons::new(), false); layer.regions().len()];
    let append = |dst: &mut (ExPolygons, bool), expolygons: ExPolygons| {
        if dst.0.is_empty() {
            dst.0 = expolygons;
        } else {
            dst.0.extend(expolygons);
            dst.1 = true;
        }
    };
    for (parent_region_id, parent_layer_region) in layer.regions().iter().enumerate() {
        let slices = to_expolygons(&parent_layer_region.slices.surfaces);
        if slices.is_empty() {
            continue;
        }
        // Find the first FuzzySkinPaintedRegion, which overrides the parent PrintRegion.
        let Some(&(_, target_region_id)) = painted_regions.iter().find(|(parent, _)| *parent == parent_region_id) else { continue };

        let mut layer_region_remaining = libslic3r::ex_polygon::to_polygons(&slices);
        // Don't trim by self, it is not reliable.
        if libslic3r::ex_polygon::get_extents(&slices).overlap(&fuzzy_skin_segmentation_bbox) && target_region_id != parent_region_id {
            // Steal from this region.
            let stolen = intersection_ex(&slices[..], &fuzzy_skin_segmentation[..]);
            if !stolen.is_empty() {
                any_geometry_moved = true;
                append(&mut by_region[target_region_id], stolen);
            }

            // Trim slices of this LayerRegion by the fuzzy skin region.
            layer_region_remaining = diff(&layer_region_remaining[..], &fuzzy_skin_segmentation[..]);

            // Filter out unprintable polygons. Detailed explanation is inside apply_mm_segmentation.
            if !layer_region_remaining.is_empty() {
                let delta = (5. * EPSILON / scaling_factor()) as f32;
                layer_region_remaining = opening(&union_ex_polygons(&layer_region_remaining)[..], (delta, delta));
            }
        }

        if !layer_region_remaining.is_empty() {
            append(&mut by_region[parent_region_id], union_ex_polygons(&layer_region_remaining));
        }
    }
    Some((
        by_region
            .into_iter()
            .map(|(expolygons, needs_merge)| {
                if needs_merge {
                    // Multiple regions were merged into one.
                    closing_ex(&expolygons[..], (10. * EPSILON / scaling_factor()) as f32)
                } else {
                    expolygons
                }
            })
            .collect(),
        any_geometry_moved,
    ))
}
