//! PrintObject.cpp:2507-3040 `discover_vertical_shells()`: what the caches of all layers give one region of one layer. The
//! caches and the loops over the regions and layers are those of Snapmaker Orca. OrcaSlicer also keeps the accumulated shell
//! of a region for the regions after it that would accumulate the same one; here each region accumulates its own.

use crate::clipper_utils::{
    clip_near, closing, diff, diff_ex_by_piece, expand, intersection_ex, intersection_ex_by_piece, to_polygons, union_ex_polygons, ApplySafetyOffset,
    DEFAULT_MITER_LIMIT,
};
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::cpp::{Intersection, Offset2Ex, ShrinkEx};
use libslic3r::flow::FlowRole;
use libslic3r::geometry::{BoundingBox, Polygon, Polygons};
use libslic3r::layer::Layer;
use libslic3r::surface::SurfaceType;
use libslic3r::Result;
use libslic3r_snapmaker::libslic3r::{scaled_epsilon, SCALING_FACTOR};
use libslic3r_snapmaker::print_object::{accumulate_shell, flow, surfaces_to_expolygons, surfaces_to_polygons, DiscoverVerticalShellsCacheEntry, NewInternalSurfaces};

/// The body of the parallel loop over the layers, PrintObject.cpp:2778-3018: the surfaces of one region of one layer that take
/// the place of its internal ones, none when they stay.
pub fn vertical_shell_of_layer(
    layers: &[Layer],
    cache_top_botom_regions: &[DiscoverVerticalShellsCacheEntry],
    idx_layer: usize,
    region_id: usize,
) -> Result<Option<NewInternalSurfaces>> {
    let layerm = &layers[idx_layer].regions()[region_id];
    let min_perimeter_infill_spacing = flow(&layers[idx_layer], region_id, FlowRole::SolidInfill)?.scaled_spacing() as f32 * 1.05;
    let (mut shell, holes) = accumulate_shell(layers, cache_top_botom_regions, idx_layer, region_id)?;

    // Trim the shells region by the internal & internal void surfaces.
    let polygons_internal = surfaces_to_polygons(layerm.fill_surfaces.filter_by_types(&[
        SurfaceType::Internal,
        SurfaceType::InternalVoid,
        SurfaceType::InternalSolid,
    ]));
    shell = shell.as_slice().intersection(polygons_internal.as_slice(), ApplySafetyOffset::Yes);
    shell.extend(diff(polygons_internal.as_slice(), holes.as_slice()));
    if shell.is_empty() {
        return Ok(None);
    }

    // Append the internal solids, so they will be merged with the new ones.
    shell.extend(surfaces_to_polygons(layerm.fill_surfaces.filter_by_type(SurfaceType::InternalSolid)));

    // These regions will be filled by a rectilinear full infill. Currently this type of infill
    // only fills regions, which fit at least a single line. To avoid gaps in the sparse infill,
    // make sure that this region does not contain parts narrower than the infill spacing width.
    let mut regularized_shell;
    {
        // Open to remove (filter out) regions narrower than a bit less than an infill extrusion line width.
        // Such narrow regions are difficult to fill in with a gap fill algorithm (or Arachne), however they are most likely
        // not needed for print stability / quality.
        let narrow_ensure_vertical_wall_thickness_region_radius = 0.5f32 * 0.65f32 * min_perimeter_infill_spacing;
        // Then close gaps narrower than 1.2 * line width, such gaps are difficult to fill in with sparse infill,
        // thus they will be merged into the solid infill.
        let narrow_sparse_infill_region_radius = 0.5f32 * 1.2f32 * min_perimeter_infill_spacing;
        // Finally expand the infill a bit to remove tiny gaps between solid infill and the other regions.
        let tiny_overlap_radius = 0.2f32 * min_perimeter_infill_spacing;
        regularized_shell = union_ex_polygons(&shell)
            .as_slice()
            .offset2_ex(
                -narrow_ensure_vertical_wall_thickness_region_radius,
                narrow_ensure_vertical_wall_thickness_region_radius + narrow_sparse_infill_region_radius,
                JoinType::jtSquare,
                DEFAULT_MITER_LIMIT,
            )
            .as_slice()
            .shrink_ex(narrow_sparse_infill_region_radius - tiny_overlap_radius, JoinType::jtSquare, DEFAULT_MITER_LIMIT);

        let object_volume = if idx_layer > 0 && idx_layer + 1 < layers.len() {
            to_polygons(&intersection_ex_by_piece(
                &layers[idx_layer - 1].lslices,
                &to_polygons(&layers[idx_layer + 1].lslices),
                ApplySafetyOffset::No,
            ))
        } else {
            Polygons::new()
        };
        let internal_volume = closing(polygons_internal.as_slice(), scaled_epsilon() as f32);

        // The regularization operation may cause scattered tiny drops on the smooth parts of the model, filter them out
        // If the region checks both following conditions, it is removed:
        //   1. the area is very small,
        //      OR the area is quite small and it is fully wrapped in model (not visible)
        //      the in-model condition is there due to small sloping surfaces, e.g. top of the hull of the benchy
        //   2. the area does not fully cover an internal polygon
        //         This is there mainly for a very thin parts, where the solid layers would be missing if the part area is quite small
        // Both tests below compare a small piece against the whole layer. Done literally, that is
        // quadratic in the number of pieces, which is what a layer split up by colour painting has,
        // so each is restricted to the part of the layer near the piece with an identical result:
        // object_volume is clipped to the piece's box, and only the internal polygons whose box meets
        // the expanded piece take part in the count, since the others pass through the difference
        // unchanged and add the same number to both sides of it.
        let internal_bboxes: Vec<BoundingBox> = internal_volume.iter().map(Polygon::bounding_box).collect();
        let area_1_5 = (min_perimeter_infill_spacing * ((1.5 / SCALING_FACTOR) as i64) as f32) as f64;
        let area_8 = (min_perimeter_infill_spacing * ((8.0 / SCALING_FACTOR) as i64) as f32) as f64;
        regularized_shell.retain(|p| {
            let area = p.area();
            let in_model = || {
                let near = clip_near(object_volume.as_slice(), &p.contour.bounding_box().inflated(scaled_epsilon()));
                diff(p.to_polygons().as_slice(), near.as_slice()).is_empty()
            };
            let small = area < area_1_5 || (area < area_8 && in_model());
            if !small {
                return true;
            }
            let expanded = expand(p.to_polygons().as_slice(), min_perimeter_infill_spacing);
            let bbox = libslic3r::geometry::get_extents_polygons(&expanded);
            let nearby: Polygons =
                internal_volume.iter().zip(&internal_bboxes).filter(|(_, b)| b.overlap(&bbox)).map(|(polygon, _)| polygon.clone()).collect();
            diff(nearby.as_slice(), expanded.as_slice()).len() < nearby.len()
        });
    }
    if regularized_shell.is_empty() {
        return Ok(None);
    }

    let internal_solid = intersection_ex(polygons_internal.as_slice(), regularized_shell.as_slice());
    // Trim the internal & internalvoid by the shell.
    let regularized_shell_polygons = to_polygons(&regularized_shell);
    let trimmed = |surface_type| {
        let surfaces = surfaces_to_expolygons(layerm.fill_surfaces.filter_by_type(surface_type));
        diff_ex_by_piece(&surfaces, &regularized_shell_polygons, ApplySafetyOffset::No)
    };
    Ok(Some(NewInternalSurfaces { internal_solid, internal: trimmed(SurfaceType::Internal), internal_void: trimmed(SurfaceType::InternalVoid) }))
}
