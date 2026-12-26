//! Fill/FillCrossHatch.cpp. The pattern of a layer is Snapmaker Orca's; its corners are rounded and the outlines that the
//! clipping cut are joined again.

use crate::clipper_utils::*;
use crate::fill_base::{join_cut_outlines, multiline_fill, remove_short, rotate_back, Fill, FillParams};
use crate::fill_corner_smoothing::smooth_polylines_corners;
use libslic3r::geometry::{align_to_grid_point, ExPolygon, Point, Polylines};
use libslic3r::libslic3r::EPSILON;
use libslic3r::Coord;
use libslic3r_snapmaker::fill_cross_hatch::generate_infill_layers;
use libslic3r_snapmaker::libslic3r::scale_;

/// FillCrossHatch.cpp:186-244 `FillCrossHatch::_fill_surface_single`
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
    let mut line_spacing = (this.scaled_spacing() / density_adjusted) as Coord;

    // reduce density
    if (params.density as f64) < 0.999 {
        line_spacing = (line_spacing as f64 * 1.08) as Coord;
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

    // Orca: round the corners of the transition layers. The repeat layers are straight lines and stay as they are.
    smooth_polylines_corners(&mut polylines, params.corner_smoothing(), 0.);

    // Apply multiline offset if needed
    multiline_fill(&mut polylines, params, this.base.spacing as f32);

    let mut polylines = intersection_pl(polylines.as_slice(), expolygon.to_polygons().as_slice());
    join_cut_outlines(&mut polylines, params);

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
