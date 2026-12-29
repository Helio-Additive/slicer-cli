//! Fill/FillCrossHatch.cpp. The two patterns are the shared crate's; the first layers start at another height of them, and the
//! lines are joined by `chain_or_connect_infill`.

use crate::clipper_utils::*;
use crate::fill_base::{remove_short, rotate_back, Fill, FillParams};
use crate::libslic3r::scale_;
use libslic3r::fill::fill_base::multiline_fill;
use libslic3r::fill::fill_cross_hatch::{generate_repeat_pattern, generate_transform_pattern};
use libslic3r::geometry::{align_to_grid_point, ExPolygon, Point, Polylines};
use libslic3r::libslic3r::EPSILON;

/// FillCrossHatch.cpp:144-176 `generate_infill_layers`: it makes the real patterns that overlap the bounding box.
/// `repeat_ratio` defines the ratio between the height of repeat pattern and grid.
pub fn generate_infill_layers(mut z_height: f64, repeat_ratio: f64, grid_size: f64, width: f64, height: f64) -> Polylines {
    let trans_layer_size = grid_size * 0.4; // upper.
    let repeat_layer_size = grid_size * repeat_ratio; // lower.
    z_height += repeat_layer_size / 2. + trans_layer_size; // offset to improve first few layer strength and reduce the risk of warpping.
    let period = trans_layer_size + repeat_layer_size;
    let remains = (-(z_height / period).floor()).mul_add(period, z_height);
    let trans_z = remains - repeat_layer_size; // put repeat layer first.

    let phase = (z_height % (period * 2.) - (period - 1.)) as i32; // add epsilon
    let direction = if phase <= 0 { -1 } else { 1 };

    // this is a repeat layer
    if trans_z < 0. {
        return generate_repeat_pattern(direction, grid_size, width, height);
    }
    // this is a transform layer
    let progress = trans_z % trans_layer_size / trans_layer_size;

    // split the progress to forward and backward, with a opposite direction.
    if progress < 0.5 {
        generate_transform_pattern((progress + 0.1) * 2., direction, grid_size, width, height) // increase overlapping.
    } else {
        generate_transform_pattern((1.1 - progress) * 2., -direction, grid_size, width, height)
    }
}

/// FillCrossHatch.cpp:178-231 `FillCrossHatch::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    // rotate angle
    let infill_angle = this.base.angle;
    if infill_angle.abs() as f64 >= EPSILON {
        expolygon.rotate(-infill_angle as f64);
    }

    // get the rotated bounding box
    let mut bb = expolygon.contour.bounding_box();

    // linespace modifier
    let density_adjusted = (params.density / params.multiline as f32) as f64;
    let mut line_spacing = (this.scaled_spacing() / density_adjusted) as i64;

    // reduce density
    if (params.density as f64) < 0.999 {
        line_spacing = (line_spacing as f64 * 1.08) as i64;
    }

    bb.merge_point(align_to_grid_point(bb.min, Point::new(line_spacing * 4, line_spacing * 4)));

    // generate pattern
    //Orca: optimize the cross-hatch infill pattern to improve strength when low infill density is used.
    let mut repeat_ratio = 1.0;
    if (params.density as f64) < 0.3 {
        repeat_ratio = (1.0 - (-5. * params.density).exp() as f64).clamp(0.2, 1.0);
    }

    let size = bb.size();
    let mut polylines = generate_infill_layers(scale_(this.base.z), repeat_ratio, line_spacing as f64, size.x as f64, size.y as f64);

    // shift the pattern to the actual space
    for pl in &mut polylines {
        pl.translate(bb.min);
    }

    // Apply multiline offset if needed
    multiline_fill(&mut polylines, &params.shared(), this.base.spacing as f32);

    let mut polylines = intersection_pl(polylines.as_slice(), expolygon.to_polygons().as_slice());

    // --- remove small remains from gyroid infill
    remove_short(this, &mut polylines);

    if !polylines.is_empty() {
        let infill_start_idx = polylines_out.len(); // only rotate what belongs to us.
        // connect lines
        Fill::chain_or_connect_infill(polylines, &expolygon, polylines_out, this.base.spacing, params);

        // rotate back
        rotate_back(infill_angle, &mut polylines_out[infill_start_idx..]);
    }
}
