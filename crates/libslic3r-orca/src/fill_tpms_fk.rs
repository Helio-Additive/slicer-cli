//! Fill/FillTpmsFK.cpp: the infill of the Fischer-Koch S surface, cut out of its field by marching squares.

use crate::adaptive_infill_field::{fill_adaptive_infill_shells, make_adaptive_tpms, AdaptiveTpms};
use crate::infill_pattern::AdaptiveInfillMode;
use crate::clipper_utils::*;
use crate::fill_base::{connect_infill_expolygon, join_close_ends, multiline_fill, remove_short, rotate_back, Fill, FillParams};
use crate::fill_gyroid::{FieldRaster, SCALED_SPARSE_INFILL_RESOLUTION};
use libslic3r::geometry::{ExPolygon, Polylines};
use libslic3r::libslic3r::EPSILON;
use libslic3r_snapmaker::libslic3r::{scale_, scaled_epsilon};
use std::f64::consts::PI;

/// FillTpmsFK.hpp:29: correction applied to regular infill angle to maximize printing speed in default configuration (degrees)
const CORRECTION_ANGLE: f32 = -45.;

/// FillTpmsFK.cpp:25-30. Fischer - Koch S equation:
/// cos(2x)sin(y)cos(z) + cos(2y)sin(z)cos(x) + cos(2z)sin(x)cos(y) = 0
fn fischer_koch(x: f32, y: f32, z: f32) -> f32 {
    // (The compiler makes one call of the sine and the cosine of the same angle.)
    let ((sin_x, cos_x), (sin_y, cos_y), (sin_z, cos_z)) = (x.sin_cos(), y.sin_cos(), z.sin_cos());
    ((2. * z).cos() * sin_x).mul_add(cos_y, ((2. * x).cos() * sin_y).mul_add(cos_z, (2. * y).cos() * sin_z * cos_x))
}

/// FillTpmsFK.cpp:135-209 `FillTpmsFK::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    if fill_adaptive_infill_shells(this, params, &expolygon, polylines_out, fill_surface_single) {
        return;
    }

    let infill_angle = (this.base.angle as f64 + ((CORRECTION_ANGLE * 2.) as f64 * PI) / 360.) as f32;
    if infill_angle.abs() as f64 >= EPSILON {
        expolygon.rotate(-infill_angle as f64);
    }

    let spacing = this.base.spacing;
    // Density (field period) adjusted to have a good %of weight.
    let period = |density: f32| 4.18f32 as f64 * spacing * params.multiline as f64 / 0.9f32.min(density) as f64;

    let mut bbox = expolygon.contour.bounding_box();
    // Enlarge the bounding box by the multi-line width to avoid artifacts at the edges.
    bbox.offset(scale_((params.multiline + 1) as f64 * spacing));
    let z = this.base.z;
    let mut polylines = if let Some(field) = this.adaptive_infill_field.filter(|_| params.adaptive_infill_mode != AdaptiveInfillMode::Disabled) {
        let tpms = AdaptiveTpms {
            equation: fischer_koch,
            surface_frequency: 2. * PI / period(params.density),
            interior_frequency: 2. * PI / period(params.adaptive_infill_interior_density),
            gradient: params.adaptive_infill_gradient,
        };
        make_adaptive_tpms(&tpms, field, bbox, z, params.layer_height, spacing, infill_angle)
    } else {
        let freq = (2. * PI) as f32 / period(params.density) as f32;
        let of = |coordinate: f64| (freq as f64 * coordinate) as f32;
        // Get simplified lines using coarse tolerance of 0.1mm (this is infill).
        FieldRaster { size: bbox.size(), offs: bbox.min, get_scalar: |x: f64, y: f64| fischer_koch(of(x), of(y), of(z)) }
            .polylines(SCALED_SPARSE_INFILL_RESOLUTION)
    };

    // Apply multiline offset if needed
    multiline_fill(&mut polylines, params, spacing as f32);

    // Prune the lines within the expolygon.
    let mut polylines = intersection_pl(polylines.as_slice(), &expolygon);
    // Clipping also cuts a closed ring at its first point, anywhere along a line.
    join_close_ends(&mut polylines, scaled_epsilon(), true);
    remove_short(this, &mut polylines);

    if !polylines.is_empty() {
        // connect lines
        let polylines_out_first_idx = polylines_out.len();

        // chain_infill not situable for this pattern due to internal "islands", this also affect performance a lot.
        connect_infill_expolygon(polylines, &expolygon, polylines_out, spacing, params);

        // new paths must be rotated back
        rotate_back(infill_angle, &mut polylines_out[polylines_out_first_idx..]);
    }
}
