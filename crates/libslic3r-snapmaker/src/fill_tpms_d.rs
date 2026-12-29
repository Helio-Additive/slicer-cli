//! Fill/FillTpmsD.cpp: the infill of the Schwarz D surface, which Bambu Studio does not have.

use crate::clipper_utils::*;
use crate::fill_base::{remove_short, rotate_back, Fill, FillParams};
use crate::libslic3r::{scale_, unscale_};
use libslic3r::clipper::sin_cos;
use libslic3r::fill::fill_base::{multiline_fill, Fill as SharedFill};
use libslic3r::geometry::{align_to_grid_point, ExPolygon, Point, Polyline, Polylines};
use libslic3r::libslic3r::{PointRound, EPSILON};
use libslic3r::shortest_path::chain_polylines;
use std::f64::consts::PI;

/// FillTpmsD.hpp:26: correction applied to regular infill angle to maximize printing speed in default configuration (degrees)
pub const CORRECTION_ANGLE: f32 = -45.;
/// FillTpmsD.hpp:37: density adjustment to have a good %of weight.
pub const DENSITY_ADJUST: f64 = 2.1;
/// FillTpmsD.hpp:40: gyroid upper resolution tolerance (mm^-2)
const PATTERN_TOLERANCE: f64 = 0.1;

/// FillTpmsD.cpp:17-19
fn scaled_floor(x: f64, scale: f64) -> f64 {
    (x / scale).floor() * scale
}

/// FillTpmsD.cpp:21-96
pub fn make_waves(grid_z: f64, density_adjusted: f64, line_spacing: f64, width: f64, height: f64) -> Polylines {
    let scale_factor = scale_(line_spacing) / density_adjusted;

    // tolerance in scaled units. clamp the maximum tolerance as there's
    // no processing-speed benefit to do so beyond a certain point
    let tolerance = (line_spacing / 2.).min(PATTERN_TOLERANCE) / unscale_(scale_factor);

    //scale factor for 5% : 8 712 388
    // 1z = 10^-6 mm ?
    let z = grid_z / scale_factor;
    let mut result = Polylines::new();

    //sin(x)*sin(y)*sin(z)-cos(x)*cos(y)*cos(z)=0
    //2*sin(x)*sin(y)*sin(z)-2*cos(x)*cos(y)*cos(z)=0
    //(cos(x-y)-cos(x+y))*sin(z)-(cos(x-y)+cos(x+y))*cos(z)=0
    //(sin(z)-cos(z))*cos(x-y)-(sin(z)+cos(z))*cos(x+y)=0
    let (sin_z, cos_z) = sin_cos(z);
    let mut a = sin_z - cos_z;
    let mut b = sin_z + cos_z;
    //a*cos(x-y)-b*cos(x+y)=0
    //u=x-y, v=x+y
    let mut min_u = 0. - height;
    let mut max_u = width - 0.;
    let mut min_v = 0. + 0.;
    let mut max_v = width + height;
    //a*cos(u)-b*cos(v)=0
    //if abs(b)<abs(a), then u=acos(b/a*cos(v)) is a continuous line
    //otherwise we swap u and v
    let swap_uv = a.abs() > b.abs();
    if swap_uv {
        std::mem::swap(&mut a, &mut b);
        std::mem::swap(&mut min_u, &mut min_v);
        std::mem::swap(&mut max_u, &mut max_v);
    }
    let mut wave: Vec<(f64, f64)> = Vec::new();
    {
        //fill one wave
        let v = |u: f64| (a / b * u.cos()).acos();
        let initial_segments = 16;
        for c in 0..=initial_segments {
            let u = min_u + 2. * PI * c as f64 / initial_segments as f64;
            wave.push((u, v(u)));
        }
        {
            //refine
            let mut current = 0;
            while current + 1 < wave.len() {
                let u1 = wave[current].0;
                let u2 = wave[current + 1].0;
                let middle_u = (u1 + u2) / 2.;
                let v1 = wave[current].1;
                let v2 = wave[current + 1].1;
                let middle_v = v((u1 + u2) / 2.);
                if (middle_v - (v1 + v2) / 2.).abs() > tolerance {
                    wave.insert(current + 1, (middle_u, middle_v));
                } else {
                    current += 1;
                }
            }
        }
        let mut c = 1; //we start from 1 because the 0-th one is already duplicated as the last one in a period
        while c < wave.len() && wave[wave.len() - 1].0 < max_u {
            wave.push((wave[c].0 + 2. * PI, wave[c].1));
            c += 1;
        }
    }
    let mut v_shift = scaled_floor(min_v, 2. * PI);
    while v_shift < max_v + 2. * PI {
        for forward_root in [false, true] {
            let mut polyline = Polyline::new();
            for &(u, v) in &wave {
                let v = (if forward_root { v } else { -v }) + v_shift;
                let x = (u + v) / 2.;
                let y = (v - u) / 2. * (if swap_uv { -1. } else { 1. });
                polyline.points.push(Point::new((x * scale_factor).point_round() as i64, (y * scale_factor).point_round() as i64));
            }
            result.push(polyline);
        }
        v_shift += 2. * PI;
    }
    //todo: select the step better
    result
}

/// FillTpmsD.cpp:101-163 `FillTpmsD::_fill_surface_single`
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
    multiline_fill(&mut polylines, &params.shared(), this.base.spacing as f32);

    let mut polylines = intersection_pl(polylines.as_slice(), &expolygon);
    remove_short(this, &mut polylines);

    if !polylines.is_empty() {
        // connect lines
        let polylines_out_first_idx = polylines_out.len();
        if params.dont_connect() {
            polylines_out.extend(chain_polylines(polylines, None));
        } else {
            SharedFill::connect_infill_expolygon(polylines, &expolygon, polylines_out, this.base.spacing, &params.shared());
        }
        // new paths must be rotated back
        rotate_back(infill_angle, &mut polylines_out[polylines_out_first_idx..]);
    }
}
