//! Fill/FillGyroid.cpp. The waves are anchored to the grid of the pattern and cover the box of the island; the optimized
//! gyroid is cut out of its field by marching squares.

use crate::adaptive_infill_field::{fill_adaptive_infill_shells, make_adaptive_tpms, AdaptiveTpms};
use crate::infill_pattern::AdaptiveInfillMode;
use crate::clipper_utils::*;
use crate::fill_base::{join_close_ends, multiline_fill, remove_short, rotate_back, Fill, FillParams};
use crate::marching_squares::{self, Coord as RasterCoord, Raster};
use libslic3r::clipper::sin_cos;
use libslic3r::fill::fill_gyroid::make_one_period;
use libslic3r::geometry::{align_to_grid_point, BoundingBox, ExPolygon, Point, Polyline, Polylines};
use libslic3r::libslic3r::{PointRound, EPSILON};
use libslic3r::Coord;
use libslic3r_snapmaker::libslic3r::{scale_, scaled_epsilon, unscale_};
use std::f64::consts::PI;

/// FillGyroid.hpp:22: correction applied to regular infill angle to maximize printing speed in default configuration (degrees)
const CORRECTION_ANGLE: f32 = -45.;
/// FillGyroid.hpp:25: density adjustment to have a good %of weight.
const DENSITY_ADJUST: f64 = 2.44;
/// FillGyroid.hpp:28: gyroid upper resolution tolerance (mm^-2)
const PATTERN_TOLERANCE: f64 = 0.2;
/// libslic3r.h:66 `SCALED_SPARSE_INFILL_RESOLUTION`
pub(crate) const SCALED_SPARSE_INFILL_RESOLUTION: f64 = 0.04 / 0.000001;

/// FillGyroid.cpp:25-28
fn gyroid(x: f32, y: f32, z: f32) -> f32 {
    // (The compiler makes one call of the sine and the cosine of the same angle.)
    let ((sin_x, cos_x), (sin_y, cos_y), (sin_z, cos_z)) = (x.sin_cos(), y.sin_cos(), z.sin_cos());
    sin_z.mul_add(cos_x, sin_x.mul_add(cos_y, sin_y * cos_z))
}

/// The raster over the box of an island that `GyroidField` (FillGyroid.cpp:52-99) and `ScalarField` (FillTpmsFK.cpp:41-95)
/// have in common: a place in it to a point of the plane.
pub(crate) struct FieldRaster<F: Fn(f64, f64) -> f32> {
    pub size: Point,
    pub offs: Point,
    /// the value of the field at a point in millimetres
    pub get_scalar: F,
}

/// `rsize`, the size of a pixel of the raster: `scaled(0.004f)`
const RSIZE: Coord = (0.004f32 / 0.000001f32) as Coord;
/// `gsize`, the size of a cell of the grid in pixels: `std::round(0.40f / 0.004f)`
const GSIZE: i64 = 100;

impl<F: Fn(f64, f64) -> f32> FieldRaster<F> {
    fn to_point(&self, p: RasterCoord) -> Point {
        Point::new(p.c * RSIZE + self.offs.x, p.r * RSIZE + self.offs.y)
    }

    /// FillGyroid.cpp:101-120 `get_gyroid_polylines` and FillTpmsFK.cpp:102-129 `get_polylines` with a threshold of 0
    pub fn polylines(&self, tolerance: f64) -> Polylines {
        let mut polys = Polylines::new();
        for ring in marching_squares::execute(self, 0., GSIZE) {
            let mut pts: Vec<Point> = ring.into_iter().map(|crd| self.to_point(crd)).collect();
            // MarchingSquare's rings are polygons, so add the first point to the end to make it a PolyLine.
            pts.push(pts[0]);
            let mut poly = Polyline::from_points(pts);
            poly.simplify(tolerance);
            polys.push(poly);
        }
        polys
    }
}

impl<F: Fn(f64, f64) -> f32> Raster for FieldRaster<F> {
    fn get(&self, row: i64, col: i64) -> f32 {
        let p = self.to_point(RasterCoord::new(row, col));
        (self.get_scalar)(unscale_(p.x as f64), unscale_(p.y as f64))
    }

    fn rows(&self) -> i64 {
        self.size.y / RSIZE
    }

    fn cols(&self) -> i64 {
        self.size.x / RSIZE
    }
}

/// FillGyroid.cpp:147-178. Repeats one period of a wave from the last sample at or before x_min to the first one at or after
/// x_max.
fn make_wave(one_period: &[[f64; 2]], x_min: f64, x_max: f64, offset: f64, scale_factor: f64, vertical: bool) -> Polyline {
    let period = one_period[one_period.len() - 1][0];
    // The last sample of a period is the first one of the next.
    let n = one_period.len() - 1;
    let mut x0 = (x_min / period).floor() * period;
    let mut i = 0;
    while i + 1 < n && x0 + one_period[i + 1][0] <= x_min {
        i += 1;
    }

    let mut polyline = Polyline::new();
    loop {
        let mut point = [x0 + one_period[i][0], one_period[i][1] + offset];
        let last = point[0] >= x_max;
        if vertical {
            point.swap(0, 1);
        }
        polyline.points.push(Point::new((point[0] * scale_factor) as Coord, (point[1] * scale_factor) as Coord));
        if last {
            break;
        }
        i += 1;
        if i == n {
            i = 0;
            x0 += period;
        }
    }
    polyline
}

/// FillGyroid.cpp:259-265
fn compute_omega_factor(density_adjusted: f64, line_spacing: f64, layer_height: f64) -> f64 {
    let lh_ratio = if line_spacing > 0. { layer_height / line_spacing } else { 0.5 };
    let correction = 1.0 / (1.0 + lh_ratio).sqrt();
    let raw = (1.0 / density_adjusted.max(0.1)).sqrt() * correction;
    raw.clamp(1.0, 2.0)
}

/// FillGyroid.cpp:268-320. Waves covering bbox, with the pattern anchored at origin.
fn make_gyroid_waves(grid_z: f64, density_adjusted: f64, line_spacing: f64, bbox: &BoundingBox, origin: Point) -> Polylines {
    let scale_factor = scale_(line_spacing) / density_adjusted;

    // tolerance in scaled units. clamp the maximum tolerance as there's
    // no processing-speed benefit to do so beyond a certain point
    let tolerance = (line_spacing / 2.).min(PATTERN_TOLERANCE) / unscale_(scale_factor);

    //scale factor for 5% : 8 712 388
    // 1z = 10^-6 mm ?
    let z = grid_z / scale_factor;
    let (z_sin, z_cos) = sin_cos(z);

    let vertical = z_sin.abs() <= z_cos.abs();
    // Range to cover in pattern units, with the waves running along x.
    let range = |p: Point| [(p.x - origin.x) as f64 / scale_factor, (p.y - origin.y) as f64 / scale_factor];
    let mut lo = range(bbox.min);
    let mut hi = range(bbox.max);
    let mut lower_bound = 0.;
    let mut flip = true;
    if vertical {
        flip = false;
        lower_bound = -PI;
        lo.swap(0, 1);
        hi.swap(0, 1);
    }

    // creates one period of the waves, so it doesn't have to be recalculated all the time
    let one_period_odd = make_one_period(2. * PI, scale_factor, z_cos, z_sin, vertical, flip, tolerance);
    flip = !flip; // even polylines are a bit shifted
    let one_period_even = make_one_period(2. * PI, scale_factor, z_cos, z_sin, vertical, flip, tolerance);

    // Every wave spans [offset + f_min, offset + f_max] across.
    let mut f_min = f64::MAX;
    let mut f_max = f64::MIN;
    for point in one_period_odd.iter().chain(&one_period_even) {
        f_min = f_min.min(point[1]);
        f_max = f_max.max(point[1]);
    }

    let mut result = Polylines::new();
    let mut i = ((lo[1] - f_max - lower_bound) / PI).ceil() as i32;
    while (i as f64).mul_add(PI, lower_bound) + f_min <= hi[1] {
        let one_period = if i % 2 == 0 { &one_period_odd } else { &one_period_even };
        let mut wave = make_wave(one_period, lo[0], hi[0], (i as f64).mul_add(PI, lower_bound), scale_factor, vertical);
        wave.translate(origin);
        result.push(wave);
        i += 1;
    }
    result
}

/// FillGyroid.cpp:325-432 `FillGyroid::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, mut expolygon: ExPolygon, polylines_out: &mut Polylines) {
    if fill_adaptive_infill_shells(this, params, &expolygon, polylines_out, fill_surface_single) {
        return;
    }

    let infill_angle = (this.base.angle as f64 + ((CORRECTION_ANGLE * 2.) as f64 * PI) / 360.) as f32;
    if infill_angle.abs() as f64 >= EPSILON {
        expolygon.rotate(-infill_angle as f64);
    }

    let spacing = this.base.spacing;
    let multiline = params.multiline as f64;
    let mut bb = expolygon.contour.bounding_box();
    // Density adjusted to have a good %of weight.
    let density_adjusted = 0f64.max(params.density as f64 * DENSITY_ADJUST / multiline);
    // Distance between the gyroid waves in scaled coordinates.
    let distance = (this.scaled_spacing() / density_adjusted) as Coord;

    // Anchor the pattern to our grid module; the 10-line shift keeps its established phase.
    let shift = (10. * this.scaled_spacing()) as Coord;
    let module = (2. * PI * distance as f64).point_round() as Coord;
    let aligned = align_to_grid_point(bb.min, Point::new(module, module));
    let origin = Point::new(aligned.x - shift, aligned.y - shift);

    // Keep the pattern ends and the multiline copies outside the contour.
    bb.offset(scale_(spacing * multiline));

    // generate pattern
    let mut polylines = if let Some(field) = this.adaptive_infill_field.filter(|_| params.adaptive_infill_mode != AdaptiveInfillMode::Disabled) {
        // Radians per mm of the regular pattern at a density.
        let frequency = |density: f32| density as f64 * DENSITY_ADJUST / (multiline * spacing);
        let tpms = AdaptiveTpms {
            equation: gyroid,
            surface_frequency: frequency(params.density),
            interior_frequency: frequency(params.adaptive_infill_interior_density),
            gradient: params.adaptive_infill_gradient,
        };
        make_adaptive_tpms(&tpms, field, bb, this.base.z, params.layer_height, spacing, infill_angle)
    } else if params.gyroid_optimized {
        // Marching-squares path on the gyroid implicit field. Base period matches
        // the standard parametric path's wavelength: 2*pi * spacing / density_adj.
        // omega >= 1 always, so fz >= baseline -> shorter vertical wavelength ->
        // shorter effective column length -> higher buckling resistance.
        let lh = if params.layer_height > 0. { params.layer_height as f64 } else { spacing };
        let omega = compute_omega_factor(density_adjusted, spacing * multiline, lh) as f32;

        let density_factor = 0.001f32.max((params.density as f64 * DENSITY_ADJUST / multiline) as f32);
        let period = (2.0 * PI) as f32 * spacing as f32 / density_factor;

        // A cell of margin for the rings closed along the raster border, and a fixed sampling grid for every region.
        let cell = (0.40f32 / 0.000001f32) as Coord;
        bb.offset(cell as f64);
        bb.merge_point(align_to_grid_point(bb.min, Point::new(cell, cell)));
        let baseline = (2.0 * PI) as f32 / period.max(1e-3);
        let fz = omega * baseline;
        let z = this.base.z;
        FieldRaster { size: bb.size(), offs: bb.min, get_scalar: |x: f64, y: f64| gyroid(baseline * x as f32, baseline * y as f32, fz * z as f32) }
            .polylines(SCALED_SPARSE_INFILL_RESOLUTION)
    } else {
        make_gyroid_waves(scale_(this.base.z), density_adjusted, spacing, &bb, origin)
    };

    // Apply multiline offset if needed
    multiline_fill(&mut polylines, params, spacing as f32);

    let mut polylines = intersection_pl(polylines.as_slice(), &expolygon);
    // Clipping also cuts a closed ring at its first point, anywhere along a line.
    join_close_ends(&mut polylines, scaled_epsilon(), true);
    remove_short(this, &mut polylines);

    if !polylines.is_empty() {
        // connect lines
        let polylines_out_first_idx = polylines_out.len();
        Fill::chain_or_connect_infill(polylines, &expolygon, polylines_out, spacing, params);
        // new paths must be rotated back
        rotate_back(infill_angle, &mut polylines_out[polylines_out_first_idx..]);
    }
}
