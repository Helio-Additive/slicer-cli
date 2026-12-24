//! PrintObjectSlice.cpp:5528-5647 `void PrintObject::apply_conical_overhang()`: `make_overhang_printable`.

use crate::clipper_utils::{diff_ex, diff_ex_safety, intersection_ex, offset_ex, union_ex, xor_ex};
use crate::config_access::ConfigAccess;
use crate::print::{object_config, region_config};
use libslic3r::geometry::{ExPolygon, ExPolygons};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{scaled_epsilon, scaling_factor};
use libslic3r::print_object::PrintObject;
use libslic3r::surface::{to_expolygons, SurfaceType};
use libslic3r::Result;

/// Each layer gets what the layer above it has, smaller by the distance an overhang of the greatest angle reaches.
pub fn apply_conical_overhang(this: &mut PrintObject) -> Result<()> {
    if this.layers().is_empty() {
        return Ok(());
    }
    let config = object_config(this);
    let conical_overhang_angle = config.float("make_overhang_printable_angle");
    if conical_overhang_angle == 90. {
        return Ok(());
    }
    let angle_radians = conical_overhang_angle * std::f64::consts::PI / 180.;
    let max_hole_area = config.float("make_overhang_printable_hole_size"); // in MM^2
    let tan_angle = angle_radians.tan(); // the XY-component of the angle
    let max_dist_from_lower_layer = tan_angle * config.float("layer_height"); // max dist which can be bridged, in MM

    // Pre-scale config
    let scaled_max_dist_from_lower_layer = -((max_dist_from_lower_layer / scaling_factor()) as f32);
    let scaled_max_hole_area = f64::from((max_hole_area / scaling_factor() / scaling_factor()) as f32);

    let layers = this.layers_mut();
    for i in (0..layers.len() - 1).rev() {
        let (lower, upper) = layers.split_at_mut(i + 1);
        add_upper_layer(&mut lower[i], &upper[0], scaled_max_dist_from_lower_layer, scaled_max_hole_area);
    }
    Ok(())
}

/// The body of the loop over the layers.
fn add_upper_layer(layer: &mut Layer, upper_layer: &Layer, scaled_max_dist_from_lower_layer: f32, scaled_max_hole_area: f64) {
    let makes_printable = |layer: &Layer, region_id: usize| region_config(layer.regions()[region_id].region()).boolean("make_overhang_printable");
    let num_printing_regions = layer.regions().len();
    // Skip if entire layer has this disabled
    if upper_layer.empty() || (0..num_printing_regions).all(|region_id| layer.regions()[region_id].slices.is_empty() || !makes_printable(layer, region_id)) {
        return;
    }

    // Merge the upper layer because we want to offset the entire layer uniformly, otherwise
    // the model could break at the region boundary.
    let mut upper_poly = union_ex(&upper_layer.merged_f32(scaled_epsilon() as f32)[..]);
    // Merge layer for the same reason
    let current_poly = union_ex(&layer.merged_f32(scaled_epsilon() as f32)[..]);

    // Avoid closing up of recessed holes in the base of a model.
    // Detects when a hole is completely covered by the layer above and removes the hole from the layer above before
    // adding it in.
    // This should have no effect any time a hole in a layer interacts with any polygon in the layer above
    if scaled_max_hole_area > 0. {
        // Now go through all the holes in the current layer and check if they intersect anything in the layer above
        // If not, then they're the top of a hole and should be cut from the layer above before the union
        for hole in current_poly.iter().flat_map(|layer_polygon| &layer_polygon.holes) {
            if hole.area().abs() >= scaled_max_hole_area {
                continue;
            }
            let hole_poly = ExPolygon::new(hole.clone());
            let hole_with_above = intersection_ex(&upper_poly[..], &hole_poly);
            // The hole had some intersection with the above layer, check if it's a complete overlap
            if !hole_with_above.is_empty() && xor_ex(&hole_with_above[..], &hole_poly).is_empty() {
                // The layer above completely cover it, remove it from the layer above
                upper_poly = diff_ex(&upper_poly[..], &hole_poly);
            }
        }
    }

    // Now offset the upper layer to be added into current layer
    let upper_poly = offset_ex(&upper_poly[..], scaled_max_dist_from_lower_layer);

    for region_id in 0..num_printing_regions {
        // Disable on given region
        if !makes_printable(upper_layer, region_id) {
            continue;
        }
        // Calculate the scaled upper poly that belongs to current region
        let mut p: ExPolygons = union_ex(&intersection_ex(&upper_layer.regions()[region_id].slices.surfaces[..], &upper_poly[..])[..]);
        // Remove all islands that have already been fully covered by current layer
        p.retain(|ex| !diff_ex(ex, &current_poly[..]).is_empty());

        // And now union it with current region
        let mut layer_polygons = to_expolygons(&layer.regions()[region_id].slices.surfaces);
        layer_polygons.extend(p.iter().cloned());
        layer.regions_mut()[region_id].slices.set(&union_ex(&layer_polygons[..]), SurfaceType::Internal);

        // Then remove it from all other regions, to avoid overlapping regions
        for other_region in (0..num_printing_regions).filter(|&other_region| other_region != region_id) {
            let s = to_expolygons(&layer.regions()[other_region].slices.surfaces);
            layer.regions_mut()[other_region].slices.set(&diff_ex_safety(&s[..], &p[..]), SurfaceType::Internal);
        }
    }
}
