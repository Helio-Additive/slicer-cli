//! Fill/FillGyroid.cpp. The waves are the shared crate's; the box they are laid in is larger and the lines are joined by
//! `chain_or_connect_infill`.

use crate::clipper_utils::*;
use crate::fill_base::{remove_short, rotate_back, Fill, FillParams};
use crate::libslic3r::scale_;
use libslic3r::fill::fill_base::multiline_fill;
use libslic3r::fill::fill_gyroid::make_gyroid_waves;
use libslic3r::geometry::{align_to_grid_point, ExPolygon, Point, Polylines};
use libslic3r::libslic3r::{PointRound, EPSILON};
use std::f64::consts::PI;

/// FillGyroid.hpp:22: correction applied to regular infill angle to maximize printing speed in default configuration (degrees)
const CORRECTION_ANGLE: f32 = -45.;
/// FillGyroid.hpp:25: density adjustment to have a good %of weight.
const DENSITY_ADJUST: f64 = 2.44;

/// FillGyroid.cpp:151-210 `FillGyroid::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let infill_angle = (this.base.angle as f64 + ((CORRECTION_ANGLE * 2.) as f64 * PI) / 360.) as f32;
    if infill_angle.abs() as f64 >= EPSILON {
        expolygon.rotate(-infill_angle as f64);
    }

    let mut bb = expolygon.contour.bounding_box();
    // Density adjusted to have a good %of weight.
    let density_adjusted = 0f64.max(params.density as f64 * DENSITY_ADJUST / params.multiline as f64);
    // Distance between the gyroid waves in scaled coordinates.
    let distance = (this.scaled_spacing() / density_adjusted) as i64;

    // align bounding box to a multiple of our grid module
    let module = (2. * PI * distance as f64).point_round() as i64;
    bb.merge_point(align_to_grid_point(bb.min, Point::new(module, module)));

    // Expand the bounding box to avoid artifacts at the edges
    let expand = (10. * this.scaled_spacing()) as i64;
    bb.offset(expand as f64);

    // generate pattern
    let size = bb.size();
    let mut polylines = make_gyroid_waves(
        scale_(this.base.z),
        density_adjusted,
        this.base.spacing,
        (size.x / distance) as f64 + 1.,
        (size.y / distance) as f64 + 1.,
    );

    // shift the polyline to the grid origin
    for pl in &mut polylines {
        pl.translate(bb.min);
    }

    // Apply multiline offset if needed
    multiline_fill(&mut polylines, &params.shared(), this.base.spacing as f32);

    let mut polylines = intersection_pl(polylines.as_slice(), &expolygon);
    remove_short(this, &mut polylines);

    if !polylines.is_empty() {
        // connect lines
        let polylines_out_first_idx = polylines_out.len();
        Fill::chain_or_connect_infill(polylines, &expolygon, polylines_out, this.base.spacing, params);
        // new paths must be rotated back
        rotate_back(infill_angle, &mut polylines_out[polylines_out_first_idx..]);
    }
}
