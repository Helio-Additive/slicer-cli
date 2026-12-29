//! Fill/FillTpmsD.cpp: the infill of the Schwarz D surface. The waves are Snapmaker Orca's; lines that clipping cut are
//! joined again.

use crate::adaptive_infill_field::{fill_adaptive_infill_shells, make_adaptive_tpms, AdaptiveTpms};
use crate::infill_pattern::AdaptiveInfillMode;
use crate::clipper_utils::*;
use crate::fill_base::{connect_infill_expolygon, join_close_ends, multiline_fill, remove_short, rotate_back, Fill, FillParams};
use libslic3r::shortest_path::chain_polylines;
use libslic3r::geometry::{align_to_grid_point, ExPolygon, Point, Polylines};
use libslic3r::libslic3r::{PointRound, EPSILON};
use libslic3r::Coord;
use libslic3r_snapmaker::fill_tpms_d::{make_waves, CORRECTION_ANGLE, DENSITY_ADJUST};
use libslic3r_snapmaker::libslic3r::{scale_, scaled_epsilon};
use std::f64::consts::PI;

/// FillTpmsD.cpp:28-31
fn schwarz_d(x: f32, y: f32, z: f32) -> f32 {
    let ((sin_x, cos_x), (sin_y, cos_y), (sin_z, cos_z)) = (x.sin_cos(), y.sin_cos(), z.sin_cos());
    (sin_x * sin_y).mul_add(sin_z, -(cos_x * cos_y * cos_z))
}

/// FillTpmsD.cpp:141-163: the waves of one density, which cover the box of the island from the grid of the pattern.
fn regular_waves(this: &Fill, params: &FillParams, expolygon: &ExPolygon) -> Polylines {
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
    polylines
}

/// FillTpmsD.cpp:117-200 `FillTpmsD::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    if fill_adaptive_infill_shells(this, params, &expolygon, polylines_out, fill_surface_single) {
        return;
    }

    let infill_angle = (this.base.angle as f64 + ((CORRECTION_ANGLE * 2.) as f64 * PI) / 360.) as f32;
    if infill_angle.abs() as f64 >= EPSILON {
        expolygon.rotate(-infill_angle as f64);
    }

    let mut polylines = match this.adaptive_infill_field.filter(|_| params.adaptive_infill_mode != AdaptiveInfillMode::Disabled) {
        Some(field) => {
            // Radians per mm of the regular pattern at a density.
            let frequency = |density: f32| density as f64 * DENSITY_ADJUST / (params.multiline as f64 * this.base.spacing);
            let mut bbox = expolygon.contour.bounding_box();
            bbox.offset(scale_((params.multiline + 1) as f64 * this.base.spacing));
            let tpms = AdaptiveTpms {
                equation: schwarz_d,
                surface_frequency: frequency(params.density),
                interior_frequency: frequency(params.adaptive_infill_interior_density),
                gradient: params.adaptive_infill_gradient,
            };
            make_adaptive_tpms(&tpms, field, bbox, this.base.z, params.layer_height, this.base.spacing, infill_angle)
        }
        None => regular_waves(this, params, &expolygon),
    };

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
