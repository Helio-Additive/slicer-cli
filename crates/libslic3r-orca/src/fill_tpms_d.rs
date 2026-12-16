//! Fill/FillTpmsD.cpp: the infill of the Schwarz D surface. The waves are Snapmaker Orca's; lines that clipping cut are
//! joined again.

use crate::clipper_utils::*;
use crate::fill_base::{connect_infill_expolygon, join_close_ends, multiline_fill, remove_short, rotate_back, Fill, FillParams};
use libslic3r::shortest_path::chain_polylines;
use libslic3r::geometry::{align_to_grid_point, ExPolygon, Point, Polylines};
use libslic3r::libslic3r::{PointRound, EPSILON};
use libslic3r::Coord;
use libslic3r_snapmaker::fill_tpms_d::{make_waves, CORRECTION_ANGLE, DENSITY_ADJUST};
use libslic3r_snapmaker::libslic3r::{scale_, scaled_epsilon};
use std::f64::consts::PI;

/// FillTpmsD.cpp:117-200 `FillTpmsD::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let infill_angle = (this.base.angle as f64 + ((CORRECTION_ANGLE * 2.) as f64 * PI) / 360.) as f32;
    if infill_angle.abs() as f64 >= EPSILON {
        expolygon.rotate(-infill_angle as f64);
    }

    let mut bb = expolygon.contour.bounding_box();
    // Density adjusted to have a good %of weight.
    let density_adjusted = 0f64.max(params.density as f64 * DENSITY_ADJUST / params.multiline as f64);
    // Distance between the gyroid waves in scaled coordinates.
    let distance = (this.scaled_spacing() / density_adjusted) as Coord;

    // align bounding box to a multiple of our grid module
    let module = (2. * PI * distance as f64).point_round() as Coord;
    bb.merge_point(align_to_grid_point(bb.min, Point::new(module, module)));

    // generate pattern
    let size = bb.size();
    let mut polylines = make_waves(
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
    multiline_fill(&mut polylines, params, this.base.spacing as f32);

    let mut polylines = intersection_pl(polylines.as_slice(), &expolygon);
    // Clipping also cuts a closed ring at its first point, anywhere along a line.
    join_close_ends(&mut polylines, scaled_epsilon(), true);
    remove_short(this, &mut polylines);

    if !polylines.is_empty() {
        // connect lines
        let polylines_out_first_idx = polylines_out.len();
        if params.dont_connect() {
            polylines_out.extend(chain_polylines(polylines, None));
        } else {
            connect_infill_expolygon(polylines, &expolygon, polylines_out, this.base.spacing, params);
        }
        // new paths must be rotated back
        rotate_back(infill_angle, &mut polylines_out[polylines_out_first_idx..]);
    }
}
