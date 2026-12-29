//! OrcaSlicer's PrintObjectSlice.cpp.

use crate::clipper_utils::{closing_ex, diff, intersection_ex, opening, union_ex_polygons};
use crate::elephant_foot_compensation::elephant_foot_compensation;
use crate::interlocking_generator::generate_interlocking_structure;
use crate::multi_material_segmentation::{fuzzy_skin_segmentation_by_painting, multi_material_segmentation_by_painting};
use crate::print_object::transform_hole_to_polyholes;
use libslic3r::app_slice::ExportSlicingError;
use libslic3r::ex_polygon::{get_extents, to_polygons};
use libslic3r::geometry::{BoundingBox, ExPolygons, Polygons};
use libslic3r::layer::Layer;
use libslic3r::print_object::PrintObject;
use libslic3r::surface::{to_expolygons, SurfaceType};
use libslic3r::surface_collection::SurfaceCollection;
use libslic3r::{Error, Result};
use libslic3r_snapmaker::print_object_slice::mm_segmentation::{layer_range_at, scaled_epsilons};
use libslic3r_snapmaker::print_object_slice::{make_slices_compensated, split_by_fuzzy_skin};

/// The steps of `void PrintObject::slice()` (PrintObjectSlice.cpp:892-1067) after the slices are assigned to the regions: the
/// end of `slice_volumes()` (PrintObjectSlice.cpp:1445-1583, Snapmaker Orca's text with OrcaSlicer's Elephant foot
/// compensation), then the polyholes. `painted` is `drop_xy_compensation`: the object is painted with several filaments, or
/// painted fuzzy skin moved some of it. OrcaSlicer does not run `fix_slicing_errors()`.
pub fn finish_slices(this: &mut PrintObject, painted: bool) -> Result<()> {
    generate_interlocking_structure(this)?;
    make_slices_compensated(this, painted, elephant_foot_compensation)?;

    // Detect and process holes that should be converted to polyholes
    transform_hole_to_polyholes(this);

    if this.layers().is_empty() {
        return Err(Error::Process(ExportSlicingError {
            kind: ExportSlicingError::SLICING_ERROR,
            message: "No layers were detected. You might want to repair the model or check its size or thickness and retry.\n".into(),
        }));
    }
    Ok(())
}

/// PrintObjectSlice.cpp:1069-1228 `template<typename ThrowOnCancel> static inline void apply_mm_segmentation(PrintObject
/// &print_object, ThrowOnCancel throw_on_cancel)`: the slices of an object painted with several filaments go to the regions
/// that print them.
pub fn apply_mm_segmentation(this: &mut PrintObject) -> Result<()> {
    // Returns MMU segmentation based on painting in MMU segmentation gizmo
    let segmentation = multi_material_segmentation_by_painting(this)?;
    let by_region = {
        let layers = this.layers();
        PrintObject::parallel_for(layers.len(), |layer_id| {
            let painted_regions = &layer_range_at(&this.painted_layer_ranges, layers[layer_id].slice_z).painted_regions;
            Ok(split_layer_by_filaments(&layers[layer_id], &segmentation[layer_id], painted_regions))
        })?
    };
    for (layer, by_region) in this.layers_mut().iter_mut().zip(by_region) {
        let Some(by_region) = by_region else { continue };
        // Re-create Surfaces of LayerRegions.
        for (layerm, expolygons) in layer.regions_mut().iter_mut().zip(by_region) {
            let mut surfaces = SurfaceCollection::new();
            surfaces.append(&expolygons, SurfaceType::Internal);
            layerm.slices = surfaces;
        }
    }
    Ok(())
}

/// The body of the loop over the layers: the expolygons of every region, or `None` for a layer without any paint.
/// `segmentation` is what is painted with each filament. `painted_regions` is (filament from 1, parent region, region of its
/// paint), by parent and filament.
fn split_layer_by_filaments(layer: &Layer, segmentation: &[ExPolygons], painted_regions: &[(usize, usize, usize)]) -> Option<Vec<ExPolygons>> {
    if segmentation.iter().all(|segmented| segmented.is_empty()) {
        return None;
    }
    let bboxes: Vec<Option<BoundingBox>> = segmentation.iter().map(|segmented| (!segmented.is_empty()).then(|| get_extents(segmented))).collect();

    let mut by_region: Vec<(ExPolygons, bool)> = vec![(ExPolygons::new(), false); layer.regions().len()];
    let append = |dst: &mut (ExPolygons, bool), expolygons: ExPolygons| {
        if dst.0.is_empty() {
            dst.0 = expolygons;
        } else {
            dst.0.extend(expolygons);
            dst.1 = true;
        }
    };

    // Split LayerRegions by by_extruder regions.
    // layer_range.painted_regions are sorted by extruder ID and parent PrintObject region ID.
    let mut it_painted_region_begin = 0;
    for (parent_region_id, parent_layer_region) in layer.regions().iter().enumerate() {
        let slices = to_expolygons(&parent_layer_region.slices.surfaces);
        if slices.is_empty() {
            continue;
        }
        // Find the first PaintedRegion, which overrides the parent PrintRegion.
        let Some(first) = painted_regions[it_painted_region_begin..].iter().position(|&(_, parent, _)| parent == parent_region_id) else {
            continue; // This LayerRegion isn't overrides by any PaintedRegion.
        };
        // Update the beginning PaintedRegion iterator for the next iteration.
        it_painted_region_begin += first;

        let parent_layer_region_bbox = get_extents(&slices);
        let overlaps = |extruder_idx: usize| bboxes[extruder_idx].as_ref().is_some_and(|bbox| parent_layer_region_bbox.overlap(bbox));
        let mut self_extruder_idx = None;
        for (extruder_idx, segmented) in segmentation.iter().enumerate().filter(|&(extruder_idx, _)| overlaps(extruder_idx)) {
            // Find the first target region iterator.
            let target = painted_regions[it_painted_region_begin..].iter().position(|&(extruder_id, _, _)| extruder_id > extruder_idx);
            // Update the beginning PaintedRegion iterator for the next iteration.
            it_painted_region_begin += target.expect("the region of a painted filament");
            let target_region_id = painted_regions[it_painted_region_begin].2;

            // FIXME: Don't trim by self, it is not reliable.
            if target_region_id == parent_region_id {
                self_extruder_idx = Some(extruder_idx);
                continue;
            }

            // Steal from this region.
            let stolen = intersection_ex(&slices[..], &segmented[..]);
            if !stolen.is_empty() {
                append(&mut by_region[target_region_id], stolen);
            }
        }

        // Trim slices of this LayerRegion with all the MM regions.
        let mut mine: Polygons = to_polygons(&slices);
        for (extruder_idx, segmented) in segmentation.iter().enumerate() {
            if Some(extruder_idx) != self_extruder_idx && overlaps(extruder_idx) {
                mine = diff(&mine[..], &segmented[..]);
                if mine.is_empty() {
                    break;
                }
            }
        }

        // Filter out unprintable polygons produced by subtraction multi-material painted regions from layerm.region().
        // ExPolygon returned from multi-material segmentation does not precisely match ExPolygons in layerm.region()
        // (because of preprocessing of the input regions in multi-material segmentation). Therefore, subtraction from
        // layerm.region() could produce a huge number of small unprintable regions for the model's base extruder.
        // This could, on some models, produce bulges with the model's base color (#7109).
        if !mine.is_empty() {
            let delta = scaled_epsilons(5.);
            mine = opening(&union_ex_polygons(&mine)[..], (delta, delta));
        }
        if !mine.is_empty() {
            append(&mut by_region[parent_region_id], union_ex_polygons(&mine));
        }
    }

    Some(
        by_region
            .into_iter()
            .map(|(expolygons, needs_merge)| {
                if needs_merge {
                    // Multiple regions were merged into one.
                    closing_ex(&expolygons[..], scaled_epsilons(10.))
                } else {
                    expolygons
                }
            })
            .collect(),
    )
}

/// PrintObjectSlice.cpp:1230-1342 `template<typename ThrowOnCancel> bool apply_fuzzy_skin_segmentation(PrintObject
/// &print_object, ThrowOnCancel throw_on_cancel)`. Returns whether any geometry moved to a fuzzy skin region, which is what
/// makes an object print painted fuzzy skin.
pub fn apply_fuzzy_skin_segmentation(this: &mut PrintObject) -> Result<bool> {
    // Returns fuzzy skin segmentation based on painting in the fuzzy skin painting gizmo.
    let segmentation = fuzzy_skin_segmentation_by_painting(this)?;
    split_by_fuzzy_skin(this, &segmentation)
}
