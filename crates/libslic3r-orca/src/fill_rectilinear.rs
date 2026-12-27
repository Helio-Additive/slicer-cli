//! Fill/FillRectilinear.cpp: the lines laid by intersecting vertical lines with the offset contours. The graph between the
//! lines and the order of a monotonic infill are the shared crate's; cutting the lines at the contours is the same text in
//! Snapmaker Orca.

use crate::clipper_utils::*;
use crate::fill_base::{connect_infill_polygons, join_cut_outlines, multiline_fill, set_reverse, Fill, FillParams, InfillResult};
use crate::fill_corner_smoothing::smooth_polylines_corners;
use crate::infill_pattern::InfillPattern;
use crate::pellet_single_path::pellet_single_path_lines;
use libslic3r::extrusion_entity::{extrusion_entities_append_paths, ExtrusionEntityCollection, ExtrusionEntityType};
use libslic3r::fill::fill_base::Fill as SharedFill;
use libslic3r::fill::fill_rectilinear::{
    align_to_grid_base, connect_segment_intersections_by_contours, fill_monotonic_polylines, multi_point_rotate, point_rotate_cos_sin,
    point_rotated, sin_cos_f32, traverse_graph_generate_polylines, ExPolygonWithOffset, FillRectilinearParams, SweepParams,
};
use libslic3r::flow::Flow;
use libslic3r::geometry::geometry::deg2rad;
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Point, Polygons, Polyline, Polylines};
use libslic3r::libslic3r::EPSILON;
use libslic3r::multi_point::{remove_duplicate_points, symmetric_y};
use libslic3r::shortest_path::chain_polylines;
use libslic3r::surface::Surface;
use libslic3r::Result;
pub use libslic3r_snapmaker::fill_rectilinear::{make_fill_lines, remove_overlapped, sample_grid_pattern, sample_grid_pattern_polygons, slice_region_by_vertical_lines};
use libslic3r_snapmaker::libslic3r::{scale_, scaled_epsilon, unscale_};
use std::f64::consts::PI;

type Coord = i64;

/// `boost::math::float_constants::one_div_root_two`, `half_pi` and `degree`
const ONE_DIV_ROOT_TWO: f32 = std::f32::consts::FRAC_1_SQRT_2;
const HALF_PI: f32 = std::f32::consts::FRAC_PI_2;
const DEGREE: f32 = (PI / 180.) as f32;

/// `to_polygons(const ExPolygons &src)`
fn to_polygons(src: &[ExPolygon]) -> Polygons {
    src.iter().flat_map(|expoly| std::iter::once(&expoly.contour).chain(&expoly.holes)).cloned().collect()
}

/// MultiPoint.cpp `void MultiPoint::rotate(double angle, const Point &center)`
pub(crate) fn rotate_around(points: &mut [Point], angle: f64, center: Point) {
    let (s, c) = libslic3r::clipper::sin_cos(angle);
    for pt in points {
        let v = ((pt.x - center.x) as f64, (pt.y - center.y) as f64);
        // `double(center(0)) + c * v[0] - s * v[1]`, both products fused into the sum
        pt.x = (-s).mul_add(v.1, c.mul_add(v.0, center.x as f64)).round() as Coord;
        pt.y = s.mul_add(v.0, c.mul_add(v.1, center.y as f64)).round() as Coord;
    }
}

/// FillRectilinear.cpp:3059-3101 `static std::vector<Vec2d> cubic_upper_level(double tau, double h, double period, double d1)`.
/// Upper level of a cubic band [0, h] over one period, from the crossing at (0, tau) to the one at (period, tau).
fn cubic_upper_level(tau: f64, h: f64, period: f64, d1: f64) -> Vec<(f64, f64)> {
    let s3 = 3f64.sqrt();
    let y_cut = (-0.5f64).mul_add(d1, tau).clamp(0., h - d1) + d1;
    let y_flat = h.min((-2f64).mul_add(d1, h + y_cut));
    let x2 = (h - tau) / s3 + d1;
    let x3 = (h + tau) / s3 - d1;
    // (slope, intercept) of the rising line, its chamfer, the horizontal line, the falling chamfer and line.
    let lines: [(f64, f64); 5] = [(s3, tau), (1. / s3, h - x2 / s3), (0., y_flat), (-1. / s3, h + x3 / s3), (-s3, s3.mul_add(period, tau))];
    let y_at = |x: f64| {
        let mut y = f64::MAX;
        for l in &lines {
            y = y.min(l.0.mul_add(x, l.1));
        }
        y.max(y_cut)
    };

    let mut xs: Vec<f64> = Vec::new();
    for i in 0..lines.len() {
        if lines[i].0 != 0. {
            xs.push((y_cut - lines[i].1) / lines[i].0);
        }
        for j in i + 1..lines.len() {
            xs.push((lines[j].1 - lines[i].1) / (lines[i].0 - lines[j].0));
        }
    }
    xs.retain(|&x| !(x <= 1. || x >= period - 1.));
    xs.extend([0., period]);
    xs.sort_by(f64::total_cmp);
    xs.dedup_by(|b, a| *b - *a < 1.);

    let mut pts: Vec<(f64, f64)> = Vec::new();
    for x in xs {
        let p = (x, y_at(x));
        if pts.len() >= 2 {
            let (a, b) = (pts[pts.len() - 2], pts[pts.len() - 1]);
            if ((b.1 - a.1) / (b.0 - a.0) - (p.1 - b.1) / (p.0 - b.0)).abs() < EPSILON {
                pts.pop();
            }
        }
        pts.push(p);
    }
    pts
}

/// The fourth parameter of `FillRectilinear::fill_surface_trapezoidal`.
#[derive(Clone, Copy, PartialEq, Eq)]
enum TrapezoidalPattern {
    Grid,
    Triangles,
    Stars,
    Cubic,
}

impl Fill<'_> {
    /// `fill_surface(const Surface *surface, const FillParams &params)` of the class, FillRectilinear.cpp:3493-3621
    pub(crate) fn fill_surface_rectilinear(&mut self, surface: &Surface, params: &FillParams) -> InfillResult<Polylines> {
        use InfillPattern as ip;
        let mut polylines_out = Polylines::new();
        let sweep = |angle_base: f32, pattern_shift: f32| SweepParams { angle_base, pattern_shift };
        match self.pattern {
            // FillMonotonic, FillMonotonicLines
            ip::Monotonic | ip::MonotonicLine => {
                let mut params2 = params.clone();
                params2.monotonic = true;
                if self.pattern == ip::MonotonicLine {
                    params2.anchor_length_max = 0.;
                }
                self.fill_surface_by_lines(surface, &params2, 0., 0., &mut polylines_out)?;
            }
            ip::Grid | ip::Triangles | ip::Stars | ip::Cubic if params.multiline > 1 => {
                // Experimental trapezoidal grid
                let pattern_type = match self.pattern {
                    ip::Grid => TrapezoidalPattern::Grid,
                    ip::Triangles => TrapezoidalPattern::Triangles,
                    ip::Stars => TrapezoidalPattern::Stars,
                    _ => TrapezoidalPattern::Cubic,
                };
                self.fill_surface_trapezoidal(surface, params, &mut polylines_out, pattern_type);
            }
            ip::Grid => {
                self.fill_surface_by_multilines(surface, params, &[sweep(0., 0.), sweep((PI / 2.) as f32, 0.)], &mut polylines_out)?;
                self.reverse_on_odd_layers(&mut polylines_out);
            }
            ip::LateralLattice => {
                let dx1 = deg2rad(params.lateral_lattice_angle_1).tan() * self.base.z;
                let dx2 = deg2rad(params.lateral_lattice_angle_2).tan() * self.base.z;
                let sweeps = [sweep((PI / 2.) as f32, dx1 as f32), sweep((PI / 2.) as f32, dx2 as f32)];
                self.fill_surface_by_multilines(surface, params, &sweeps, &mut polylines_out)?;
                self.reverse_on_odd_layers(&mut polylines_out);
            }
            ip::Triangles => {
                let sweeps = [sweep(0., 0.), sweep((PI / 3.) as f32, 0.), sweep((2. * PI / 3.) as f32, 0.)];
                self.fill_surface_by_multilines(surface, params, &sweeps, &mut polylines_out)?;
            }
            ip::Stars => {
                let shift = ((3. / 2.) * self.base.spacing * params.multiline as f64 / params.density as f64) as f32;
                let sweeps = [sweep(0., 0.), sweep((PI / 3.) as f32, 0.), sweep((2. * PI / 3.) as f32, shift)];
                self.fill_surface_by_multilines(surface, params, &sweeps, &mut polylines_out)?;
            }
            ip::Cubic => {
                let dx = 0.5f64.sqrt() * self.base.z;
                let sweeps = [sweep(0., dx as f32), sweep((PI / 3.) as f32, -(dx as f32)), sweep((PI * 2. / 3.) as f32, dx as f32)];
                self.fill_surface_by_multilines(surface, params, &sweeps, &mut polylines_out)?;
            }
            ip::QuarterCubic => self.fill_surface_quarter_cubic(surface, params, &mut polylines_out)?,
            ip::LateralHoneycomb => self.fill_surface_lateral_honeycomb(surface, params, &mut polylines_out)?,
            ip::SupportBase => self.fill_surface_support_base(surface, params, &mut polylines_out)?,
            _ => {
                // Orca Todo: fow now don't use fill_surface_by_multilines for zipzag infill
                if params.full_infill() || params.multiline == 1 || matches!(params.pattern, ip::CrossZag | ip::ZigZag | ip::LockedZag) {
                    self.fill_surface_by_lines(surface, params, 0., 0., &mut polylines_out)?;
                } else {
                    self.fill_surface_by_multilines(surface, params, &[sweep(0., 0.)], &mut polylines_out)?;
                }
            }
        }
        Ok(polylines_out)
    }

    fn reverse_on_odd_layers(&self, polylines_out: &mut Polylines) {
        if self.base.layer_id % 2 == 1 {
            polylines_out.iter_mut().for_each(|polyline| polyline.points.reverse());
        }
    }

    /// FillRectilinear.cpp:2753-2925 `FillRectilinear::fill_surface_by_lines`. Fill by single directional lines, interconnect
    /// the lines along perimeters.
    fn fill_surface_by_lines(
        &mut self,
        surface: &Surface,
        params: &FillParams,
        angle_base: f32,
        pattern_shift: f32,
        polylines_out: &mut Polylines,
    ) -> InfillResult<()> {
        // At the end, only the new polylines will be rotated back.
        let n_polylines_out_initial = polylines_out.len();

        // Shrink the input polygon a bit first to not push the infill lines out of the perimeters.
        const INFILL_OVERLAP_OVER_SPACING: f32 = 0.45;

        // Rotate polygons so that we can work with vertical lines here
        let mut rotate_vector = self._infill_direction(surface);
        if params.locked_zag {
            rotate_vector.0 += (PI / 2.) as f32;
        }
        rotate_vector.0 += angle_base;

        let mut line_spacing = (self.scaled_spacing() / params.density as f64) as Coord;

        // Pellet printers (GingerSlicer): sparse lines as one path. Solid layers stay monotonic.
        if params.connect_polygons && !params.full_infill() {
            let offset = scale_(0.5f64.mul_add(self.base.spacing, self.base.overlap)) as f32;
            let base = ExPolygonWithOffset::new_pin(&surface.expolygon, 0., offset as Coord, 0);
            let mut fill_lines = Polylines::new();
            make_fill_lines(
                &ExPolygonWithOffset::new_rotated(&base, -rotate_vector.0),
                point_rotated(rotate_vector.1, -rotate_vector.0 as f64),
                rotate_vector.0 as f64,
                self.scaled_spacing() as Coord + scaled_epsilon() as Coord,
                line_spacing,
                ((scale_(pattern_shift as f64) as Coord) as f32 - params.horiz_move) as Coord,
                &mut fill_lines,
            )?;
            let single = FillParams { multiline: 1, ..params.clone() };
            pellet_single_path_lines(fill_lines, &surface.expolygon, polylines_out, self.base.spacing, &single, 0.);
            if params.symmetric_infill_y_axis {
                polylines_out[n_polylines_out_initial..].iter_mut().for_each(|pl| symmetric_y(&mut pl.points, params.symmetric_y_axis));
            }
            return Ok(());
        }

        // On the polygons of poly_with_offset, the infill lines will be connected.
        let poly_with_offset = ExPolygonWithOffset::new_pin(
            &surface.expolygon,
            -rotate_vector.0,
            self.overlap_less_spacing(0.5 - INFILL_OVERLAP_OVER_SPACING as f64) as Coord,
            self.overlap_less_spacing(0.5) as Coord,
        );
        if poly_with_offset.n_contours_inner == 0 {
            // Not a single infill line fits.
            //FIXME maybe one shall trigger the gap fill here?
            return Ok(());
        }

        // For infill that needs to be consistent between layers (like Zig Zag),
        // we use bounding box of whole object to match vertical lines between layers.
        let bounding_box_src = poly_with_offset.bounding_box_src_pin();
        let mut bounding_box = bounding_box_src;
        if self.has_consistent_pattern() {
            // Orca: The polygons are rotated about the origin, so follow the box center to where it was rotated.
            let c = self.base.bounding_box.center();
            bounding_box = self.extended_object_bounding_box();
            bounding_box.translate(point_rotated(c, -rotate_vector.0 as f64) - c);
        }

        // define flow spacing according to requested density
        if params.full_infill() && !params.dont_adjust {
            line_spacing = SharedFill::_adjust_solid_spacing(bounding_box_src.max.x - bounding_box_src.min.x, line_spacing);
            self.base.spacing = unscale_(line_spacing as f64);
        } else {
            // extend bounding box so that our pattern will be aligned with other layers
            // Transform the reference point to the rotated coordinate system.
            let mut refpt = point_rotated(rotate_vector.1, -rotate_vector.0 as f64);
            // align_to_grid will not work correctly with positive pattern_shift.
            let pattern_shift_scaled = scale_(pattern_shift as f64) as Coord % line_spacing;
            refpt.x -= if pattern_shift_scaled >= 0 { pattern_shift_scaled } else { line_spacing + pattern_shift_scaled };
            bounding_box.merge_point(align_to_grid_base(bounding_box.min, Point::new(line_spacing, line_spacing), refpt));
        }

        // Intersect a set of euqally spaced vertical lines wiht expolygon.
        // n_vlines = ceil(bbox_width / line_spacing)
        let mut n_vlines = ((bounding_box.max.x - bounding_box.min.x + line_spacing - 1) / line_spacing) as usize;
        let mut x0 = bounding_box.min.x;
        if params.full_infill() {
            x0 += (line_spacing + scaled_epsilon() as Coord) / 2;
        }

        // int gap_line = params.horiz_move / line_spacing; the sums below are taken in float.
        let gap_line = (params.horiz_move / line_spacing as f32) as i32;
        let gap_lines = if gap_line % 2 == 0 { gap_line } else { gap_line - 1 };
        x0 = (x0 as f32 + (params.horiz_move - (gap_lines as i64 * line_spacing) as f32)) as Coord;
        if gap_line % 2 != 0 {
            n_vlines += 1;
        }
        let mut segs = slice_region_by_vertical_lines(&poly_with_offset, n_vlines, x0, line_spacing)?;
        // Connect by horizontal / vertical links, classify the links based on link_max_length as too long.
        let rparams = FillRectilinearParams {
            density: params.density as f64,
            monotonic: params.monotonic,
            dont_connect: params.dont_connect(),
            link_max_length: self.base.link_max_length,
            full_infill: params.full_infill(),
            dont_adjust: params.dont_adjust,
            consistent_pattern: self.has_consistent_pattern(),
        };
        connect_segment_intersections_by_contours(&poly_with_offset, &mut segs, &rparams, self.base.link_max_length);

        //FIXME this is a hack to get the monotonic infill rolling. We likely want a smarter switch, likely based on user decison.
        if params.monotonic {
            fill_monotonic_polylines(&poly_with_offset, &mut segs, polylines_out);
        } else {
            traverse_graph_generate_polylines(&poly_with_offset, &rparams, &mut segs, polylines_out);
        }

        // paths must be rotated back
        for it in &mut polylines_out[n_polylines_out_initial..] {
            // No need to translate, the absolute position is irrelevant.
            multi_point_rotate(&mut it.points, rotate_vector.0 as f64);
            //FIXME rather simplify the paths to avoid very short edges?
            remove_duplicate_points(&mut it.points);

            //get origin direction infill
            if params.symmetric_infill_y_axis {
                symmetric_y(&mut it.points, params.symmetric_y_axis);
            }
        }
        Ok(())
    }

    /// FillRectilinear.cpp:3004-3057 `FillRectilinear::fill_surface_by_multilines`. Fill by multiple sweeps of differing
    /// directions.
    fn fill_surface_by_multilines(
        &mut self,
        surface: &Surface,
        params: &FillParams,
        sweep_params: &[SweepParams],
        polylines_out: &mut Polylines,
    ) -> InfillResult<()> {
        let mut params = params.clone();
        params.density = (params.density as f64 / sweep_params.len() as f64) as f32;

        //increase offset to crop infill lines when using multiline infill
        let aoffset1 = scale_((0.5 * params.multiline as f64).mul_add(self.base.spacing, self.base.overlap)) as f32;
        let poly_with_offset_base = ExPolygonWithOffset::new_pin(&surface.expolygon, 0., aoffset1 as Coord, 0);
        if poly_with_offset_base.n_contours == 0 {
            // Not a single infill line fits.
            return Ok(());
        }

        let mut fill_lines = Polylines::new();
        let line_width = self.scaled_spacing() as Coord;
        let line_spacing = (self.scaled_spacing() * params.multiline as f64 / params.density as f64) as Coord;
        let rotate_vector = self._infill_direction(surface);
        for sweep in sweep_params {
            // Rotate polygons so that we can work with vertical lines here
            let angle = rotate_vector.0 + sweep.angle_base;

            make_fill_lines(
                &ExPolygonWithOffset::new_rotated(&poly_with_offset_base, -angle),
                point_rotated(rotate_vector.1, -angle as f64),
                angle as f64,
                line_width + scaled_epsilon() as Coord,
                line_spacing,
                scale_(sweep.pattern_shift as f64) as Coord,
                &mut fill_lines,
            )?;
        }

        if params.connect_polygons {
            pellet_single_path_lines(fill_lines, &surface.expolygon, polylines_out, self.base.spacing, &params, 0.);
            return Ok(());
        }

        // Apply multiline offset if needed
        multiline_fill(&mut fill_lines, &params, self.base.spacing as f32);

        // Contract surface polygon by half line width to avoid excesive overlap with perimeter
        let contracted = offset_ex(&surface.expolygon, -(scale_(0.5 * self.base.spacing) as f32));

        // if contraction results in empty ExPolygons, use original surface
        let intersection_surface = if contracted.is_empty() { vec![surface.expolygon.clone()] } else { contracted };

        // Intersect polylines with perimeter
        fill_lines = intersection_pl(fill_lines.as_slice(), intersection_surface.as_slice());

        if matches!(params.pattern, InfillPattern::LateralLattice | InfillPattern::LateralHoneycomb) && params.multiline > 1 {
            remove_overlapped(&mut fill_lines, line_width);
        }

        // After remove_overlapped(), which would not recognize a line joined with its duplicate.
        join_cut_outlines(&mut fill_lines, &params);

        if !fill_lines.is_empty() {
            if params.dont_connect() {
                if fill_lines.len() > 1 {
                    fill_lines = chain_polylines(fill_lines, None);
                }
                polylines_out.extend(fill_lines);
            } else {
                let bbox = surface.expolygon.contour.bounding_box();
                connect_infill_polygons(fill_lines, &to_polygons(&intersection_surface), &bbox, polylines_out, self.base.spacing, &params);
            }
        }
        Ok(())
    }

    /// FillRectilinear.cpp:3103-3491 `bool FillRectilinear::fill_surface_trapezoidal(const Surface* surface, FillParams params,
    /// Polylines& polylines_out, int Pattern_type)`
    fn fill_surface_trapezoidal(&mut self, surface: &Surface, params: &FillParams, polylines_out: &mut Polylines, pattern_type: TrapezoidalPattern) {
        let mut polylines = Polylines::new();

        // Common parameters
        let d1 = self.scaled_spacing() as Coord * params.multiline as Coord; // Infill total wall thickness
        let density = params.density as f64;

        // Pattern-specific parameters
        let rotate_vector = self._infill_direction(surface);
        let (period, base_angle) = if pattern_type == TrapezoidalPattern::Grid {
            // Grid pattern parameters
            (((2. * d1 as f64 / density) * 2f64.sqrt()) as Coord, rotate_vector.0 as f64 + PI / 4.) // 45
        } else {
            // Triangular-family pattern parameters (triangles / stars)
            (((2. * d1 as f64 / density) * 3f64.sqrt()) as Coord, rotate_vector.0 as f64 + PI / 2.) // 90
        };

        // Obtain the expolygon and rotate to align with pattern base angle
        let mut expolygon = surface.expolygon.clone();
        if base_angle.abs() >= EPSILON {
            rotate_around(&mut expolygon.contour.points, -base_angle, rotate_vector.1);
            expolygon.holes.iter_mut().for_each(|hole| rotate_around(&mut hole.points, -base_angle, rotate_vector.1));
        }

        let infill_layer_id = if surface.thickness_layers > 0 { self.base.layer_id / surface.thickness_layers } else { self.base.layer_id };
        // The triangular family turns by 120 degrees every layer, about the origin of the frame it is built in.
        let layer_mod = infill_layer_id % 3;
        let angle = layer_mod as f64 * 2. * PI / 3.;

        // Only build the rows over the surface, seen in the frame they are built in.
        let mut local = expolygon.contour.clone();
        if pattern_type != TrapezoidalPattern::Grid {
            local.translate(Point::new(-rotate_vector.1.x, -rotate_vector.1.y));
            if layer_mod != 0 {
                multi_point_rotate(&mut local.points, -angle);
            }
        }
        let mut cover = local.bounding_box();
        cover.offset(period as f64);

        let floor_div = |a: Coord, b: Coord| (a as f64 / b as f64).floor() as Coord;
        let ceil_div = |a: Coord, b: Coord| (a as f64 / b as f64).ceil() as Coord;
        let translated_y = |points: &[Point], y: Coord| Polyline::from_points(points.iter().map(|p| Point::new(p.x, p.y + y)).collect());

        match pattern_type {
            TrapezoidalPattern::Grid => {
                // Generate a non-crossing trapezoidal pattern to avoid overextrusion at intersections when `multiline > 1`.
                //
                //         P2--P3
                //        /      \
                //  P0_P1/        \P4_
                //
                // P0xP1x=P4xP0x=d1/2
                // P2xP3x=d1
                // P1yP2y=P2yP3y=d2

                let d2 = (0.5 * period as f64 - d1 as f64) as Coord;

                //  Align bounding box to the grid, phased through the box center so separated infills align
                //  each part on itself (grid_center is the origin for a standalone object / feature off).
                //  Captured before the merge, which grows bb and would otherwise shift its center.
                let mut bb = self.extended_object_bounding_box();
                let grid_center = bb.center();
                bb.merge_point(align_to_grid_base(bb.min, Point::new(period, period), grid_center));
                let (xmin, ymin) = (bb.min.x, bb.min.y);

                let transpose = |p: Point| Point::new(grid_center.x + p.y - grid_center.y, grid_center.y + p.x - grid_center.x);
                if infill_layer_id % 2 == 1 {
                    cover = BoundingBox::from_points_minmax(transpose(cover.min), transpose(cover.max));
                }
                let row_spacing = period / 2;
                let first_x = xmin + (floor_div(cover.min.x - xmin, period) - 1) * period;
                let last_x = xmin + (ceil_div(cover.max.x - xmin, period) + 1) * period;
                let first_row = floor_div(cover.min.y - ymin, row_spacing) - 1;
                let last_row = ceil_div(cover.max.y - ymin, row_spacing) + 1;

                // Create the two base row patterns once
                let mut base_row_normal: Vec<Point> = Vec::new();

                // Build rows on the same global period grid, limited to the surface cover.
                let mut x = first_x;
                while x < last_x {
                    // Normal row
                    base_row_normal.push(Point::new(x, d1 / 2)); // P0
                    base_row_normal.push(Point::new(x + d1 / 2, d1 / 2)); // P1
                    base_row_normal.push(Point::new(x + d1 / 2 + d2, d1 / 2 + d2)); // P2
                    base_row_normal.push(Point::new(x + d1 / 2 + d2 + d1, d1 / 2 + d2)); // P3
                    base_row_normal.push(Point::new(x + period - d1 / 2, d1 / 2)); // P4
                    x += period;
                }

                // Flipped row (mirrored vertically)
                let base_row_flipped: Vec<Point> = base_row_normal.iter().map(|p| Point::new(p.x, period / 2 - p.y)).collect();

                let mut flip_vertical = first_row % 2 != 0;

                // Copy and translate only rows intersecting the surface cover.
                for row in first_row..=last_row {
                    let y = ymin + row * row_spacing;
                    polylines.push(translated_y(if flip_vertical { &base_row_flipped } else { &base_row_normal }, y));
                    flip_vertical = !flip_vertical;
                }

                // transpose points for odd infill layers (taking infill combination into account).
                // Orca: mirror across the diagonal through grid_center (not the origin), so the swapped
                // layers stay aligned with the center-phased grid. For a standalone object / feature off,
                // grid_center is the origin and this is a plain x/y swap.
                if infill_layer_id % 2 == 1 {
                    for p in polylines.iter_mut().flat_map(|pl| &mut pl.points) {
                        *p = transpose(*p);
                    }
                }
            }

            TrapezoidalPattern::Triangles => {
                // Generate a non-crossing trapezoidal pattern with a base line below.
                //
                //      P1-P2
                //     /     \
                //  P0/       \P3_P4
                //  ----------------
                //
                // P1xP2x=P3xP4x=d2
                // P0yP1y=P2yP3y=h-2d1

                // Triangular pattern density adjustment:
                let d2_tri = (2. / 3f64.sqrt() * d1 as f64) as Coord;
                let h = (0.5 * 3f64.sqrt() * period as f64) as Coord; // height of triangle

                // Keep the existing origin-anchored lattice, but generate only nearby tiles.
                let x_min_aligned = (floor_div(cover.min.x, period) - 1) * period;
                let x_max_aligned = (ceil_div(cover.max.x, period) + 1) * period;
                let first_row = floor_div(cover.min.y, h) - 1;
                let last_row = ceil_div(cover.max.y, h) + 1;

                // Create the two base row templates once
                // Build base line template (from x_min_aligned to x_max_aligned)
                let base_line_template = [Point::new(x_min_aligned, 0), Point::new(x_max_aligned, 0)];

                // Build complete trapezoid rows once
                // Normal row (no shift)
                let mut trapezoid_row_normal: Vec<Point> = Vec::new();
                let mut x = x_min_aligned;
                while x < x_max_aligned {
                    trapezoid_row_normal.push(Point::new(x + d2_tri / 2, d1)); // P0
                    trapezoid_row_normal.push(Point::new(x + period / 2 - d2_tri / 2, h - d1)); // P1
                    trapezoid_row_normal.push(Point::new(x + period / 2 + d2_tri / 2, h - d1)); // P2
                    trapezoid_row_normal.push(Point::new(x + period - d2_tri / 2, d1)); // P3
                    trapezoid_row_normal.push(Point::new(x + period, d1)); // P4
                    x += period;
                }

                // Shifted row (mirrored vertically)
                let trapezoid_row_shifted: Vec<Point> = trapezoid_row_normal.iter().map(|p| Point::new(p.x, h - p.y)).collect();

                // Generate pattern by copying and translating templates vertically
                let mut shift_row = first_row % 2 != 0;
                for row in first_row..=last_row {
                    let y = row * h;
                    // Base line - copy and translate
                    polylines.push(translated_y(&base_line_template, y));

                    // Trapezoid line - copy and translate the appropriate template
                    let trapezoid_line = if shift_row { &trapezoid_row_shifted } else { &trapezoid_row_normal };
                    if !trapezoid_line.is_empty() {
                        polylines.push(translated_y(trapezoid_line, y));
                    }

                    shift_row = !shift_row;
                }
            }

            TrapezoidalPattern::Stars => {
                // Tri-hexagon / FillStars
                // Pattern parameters
                let hex_height = (0.5 * 3f64.sqrt() * period as f64) as Coord;
                let tri_height = hex_height / 2;
                let d1_half = d1 / 2;
                let chamfer_height = (3f64.sqrt() * d1_half as f64) as Coord;
                let d1_half_base = (d1_half as f64 / 3f64.sqrt()) as Coord;
                let half_period = period / 2;
                let quarter_period = period / 4;
                let row_y_offset = tri_height - (2 * tri_height) / 3;

                // Keep the lattice anchored at the origin while generating only tiles around this surface.
                let first_tile = floor_div(cover.min.x, period) - 1;
                let last_tile = ceil_div(cover.max.x, period) + 1;
                let first_row = floor_div(cover.min.y - row_y_offset, hex_height) - 1;
                let last_row = ceil_div(cover.max.y - row_y_offset, hex_height) + 1;

                let mut star_row_normal: Vec<Point> = Vec::new();
                for tile in first_tile..last_tile {
                    let x = tile * period - half_period;
                    star_row_normal.push(Point::new(x, hex_height)); // P0
                    star_row_normal.push(Point::new(x + quarter_period - d1, hex_height)); // P1
                    star_row_normal.push(Point::new(x + quarter_period + d1_half, hex_height - chamfer_height)); // P2
                    star_row_normal.push(Point::new(x + half_period - d1_half_base, tri_height + d1_half)); // P3
                    star_row_normal.push(Point::new(x + half_period + d1_half_base, tri_height + d1_half)); // P4
                    star_row_normal.push(Point::new(x + (period * 3) / 4 - d1_half, hex_height - chamfer_height)); // P5
                    star_row_normal.push(Point::new(x + (period * 3) / 4 + d1, hex_height)); // P6
                }

                let star_row_mirrored: Vec<Point> = star_row_normal.iter().map(|p| Point::new(p.x, hex_height - p.y)).collect();

                let global_x_shift = half_period;
                for row in first_row..=last_row {
                    let y = row * hex_height + row_y_offset;
                    let x_shift = if row % 2 == 0 { 0 } else { half_period };
                    for template in [&star_row_normal, &star_row_mirrored] {
                        if !template.is_empty() {
                            polylines.push(Polyline::from_points(template.iter().map(|p| Point::new(p.x + x_shift + global_x_shift, p.y + y)).collect()));
                        }
                    }
                }
            }

            TrapezoidalPattern::Cubic => {
                // Same z shifted lines as the single-line cubic; the slanted ones cross tau above the horizontal ones.
                let pos_mod = |a: f64, m: f64| {
                    let r = a % m;
                    if r < 0. {
                        r + m
                    } else {
                        r
                    }
                };
                let h = 0.5 * 3f64.sqrt() * period as f64;
                let shift = scale_(0.5f64.sqrt() * self.base.z);
                let tau = pos_mod(-3. * shift, h);
                let y0 = pos_mod(-2. * shift, 2. * h);

                let mut levels = [cubic_upper_level(h - tau, h, period as f64, d1 as f64), cubic_upper_level(tau, h, period as f64, d1 as f64)];
                for p in &mut levels[0] {
                    p.1 = h - p.1;
                }

                let n_min = ((cover.min.y as f64 - y0) / h).floor() as i64 - 1;
                let n_max = ((cover.max.y as f64 - y0) / h).ceil() as i64 + 1;
                for n in n_min..=n_max {
                    let x_off = if n & 1 != 0 { 0.5 * period as f64 } else { 0. };
                    let base = (n as f64).mul_add(h, y0) - tau;
                    let j_min = ((cover.min.x as f64 - x_off) / period as f64).floor() as i64 - 1;
                    let j_max = ((cover.max.x as f64 - x_off) / period as f64).ceil() as i64;
                    for level in &levels {
                        let mut row: Vec<Point> = Vec::with_capacity((j_max - j_min + 1) as usize * level.len());
                        for j in j_min..=j_max {
                            for p in &level[if j == j_min { 0 } else { 1 }..] {
                                row.push(Point::new((x_off + (j * period) as f64 + p.0).round() as Coord, (base + p.1).round() as Coord));
                            }
                        }
                        polylines.push(Polyline::from_points(row));
                    }
                }
            }
        }

        // Orca: cases 1 to 3 anchor the pattern at the origin, so on their own they phase to the global
        // origin and every part shares one grid. Shift the pattern onto the box center
        // this->bounding_box carries, so separated infills align each part on itself. The center is the
        // origin for a standalone object (or when the feature is off), making the shift a no-op there.
        if pattern_type != TrapezoidalPattern::Grid {
            for pl in &mut polylines {
                if layer_mod != 0 {
                    rotate_around(&mut pl.points, angle, Point::new(0, 0));
                }
                pl.translate(rotate_vector.1);
            }
        }

        // Orca: round the corners of the trapezoids. The straight base lines of the triangular family
        // have no corner to round.
        smooth_polylines_corners(&mut polylines, params.corner_smoothing(), 0.);

        // Only the centerlines within d1 / 2 of the surface have outlines reaching it.
        polylines = intersection_pl(polylines.as_slice(), offset(&expolygon, (d1 / 2) as f32).as_slice());

        if params.connect_polygons {
            let first = polylines_out.len();
            pellet_single_path_lines(polylines, &expolygon, polylines_out, self.base.spacing, params, scale_(0.8 * self.base.spacing));
            if base_angle.abs() >= EPSILON {
                polylines_out[first..].iter_mut().for_each(|pl| rotate_around(&mut pl.points, base_angle, rotate_vector.1));
            }
            return;
        }

        // Apply multiline fill
        multiline_fill(&mut polylines, params, self.base.spacing as f32);

        // Start each outline on the cap at the first end of its path, outside the surface, so clipping splits it only there.
        let row_dir = if pattern_type != TrapezoidalPattern::Grid {
            let (sin_angle, cos_angle) = libslic3r::clipper::sin_cos(angle);
            (cos_angle, sin_angle)
        } else if infill_layer_id % 2 != 0 {
            (0., 1.)
        } else {
            (1., 0.)
        };
        for pl in &mut polylines {
            if pl.points.len() > 3 && pl.points.first() == pl.points.last() {
                pl.points.pop();
                let dot = |p: &Point| row_dir.0 * p.x as f64 + row_dir.1 * p.y as f64;
                let mut min_element = 0;
                for i in 1..pl.points.len() {
                    if dot(&pl.points[i]) < dot(&pl.points[min_element]) {
                        min_element = i;
                    }
                }
                pl.points.rotate_left(min_element);
                pl.points.push(pl.points[0]);
            }
        }

        // Contract surface polygon by half line width to avoid excesive overlap with perimeter
        let contracted = offset_ex(&expolygon, -(scale_(0.5 * self.base.spacing) as f32));

        // if contraction results in empty polygon, use original surface
        let intersection_surface = if contracted.is_empty() { vec![expolygon] } else { contracted };

        // Intersect polylines with offset expolygon
        polylines = intersection_pl(polylines.as_slice(), intersection_surface.as_slice());

        // Remove very short segments that may cause connection issues
        let minlength = scale_(0.8 * self.base.spacing);
        if minlength > 0. {
            polylines.retain(|pl| !(pl.length() < minlength));
        }

        // Connect infill lines using offset expolygon
        let infill_start_idx = polylines_out.len();
        if !polylines.is_empty() {
            if params.dont_connect() {
                if polylines.len() > 1 {
                    polylines = chain_polylines(polylines, None);
                }
                polylines_out.extend(polylines);
            } else {
                let mut bbox = BoundingBox::new();
                intersection_surface.iter().for_each(|expoly| bbox.merge(&expoly.contour.bounding_box()));
                connect_infill_polygons(polylines, &to_polygons(&intersection_surface), &bbox, polylines_out, self.base.spacing, params);
            }

            // Rotate back the infill lines to original orientation
            if base_angle.abs() >= EPSILON {
                for pl in &mut polylines_out[infill_start_idx..] {
                    rotate_around(&mut pl.points, base_angle, rotate_vector.1);
                }
            }
        }
    }

    /// FillRectilinear.cpp:3623-3653 `FillQuarterCubic::fill_surface`
    fn fill_surface_quarter_cubic(&mut self, surface: &Surface, params: &FillParams, polylines_out: &mut Polylines) -> InfillResult<()> {
        let line_width = self.scaled_spacing() as Coord * params.multiline as Coord;
        let period = (self.scaled_spacing() * params.multiline as f64 / params.density as f64) as Coord * 4;
        let half_tetrahedral_fill = |pattern_z_shift: f64| -> f32 {
            let shift = (ONE_DIV_ROOT_TWO as f64 * (pattern_z_shift * period as f64).mul_add(2., scale_(self.base.z))) as Coord % period;
            let shift = shift.min(period - shift); // symmetry due to the fact that we are applying the shift in both directions
            let shift = shift.min(period / 2 - line_width / 2); // don't put lines too close to each other
            let shift = shift.max(line_width / 2); // don't put lines too close to each other
            unscale_(shift as f64) as f32
        };
        let dx1 = half_tetrahedral_fill(0.);
        let dx2 = half_tetrahedral_fill(0.5);
        let sweeps = [(0., dx1), (0., -dx1), ((PI / 2.) as f32, dx2), ((PI / 2.) as f32, -dx2)]
            .map(|(angle_base, pattern_shift)| SweepParams { angle_base, pattern_shift });
        self.fill_surface_by_multilines(surface, params, &sweeps, polylines_out)
    }

    /// FillRectilinear.cpp:3655-3713 `FillLateralHoneycomb::fill_surface`. The lateral honeycomb is generated based on a base
    /// pattern of an inverted Y with its junction at height zero.
    fn fill_surface_lateral_honeycomb(&mut self, surface: &Surface, params: &FillParams, polylines_out: &mut Polylines) -> InfillResult<()> {
        // lets begin calculating some base properties of the honeycomb pattern
        let half_horizontal_period: f32 =
            0.5f32 * (1. * (2. / 3f32) + 2. * (1. / 3f32)) * self.base.spacing as f32 * params.multiline as f32 / params.density;
        let vertical_period: f32 = 3. * half_horizontal_period / (DEGREE * params.infill_overhang_angle).tan();

        // we want to align the base pattern with its knot on height 0
        // therefore the double line part is 1/3 below and the single line is 2/3 above 0
        let vertical_thirds_float: f32 = 3. * self.base.z as f32 / vertical_period;
        let vertical_thirds_int = vertical_thirds_float as i32; // converstion to int does implicit floor wich is desired here
        let single_line = (vertical_thirds_int + 1) % 3 != 0;

        // the base pattern needs to be horizontally shifted by half every odd pattern layer
        let odd_layer = ((vertical_thirds_int + 1) / 3) % 2 != 0;
        let horizontal_offset = if odd_layer { half_horizontal_period } else { 0. };

        let mut multiline_params = params.clone();
        if single_line {
            multiline_params.density = (multiline_params.density as f64 * (1. / (1. * (2. / 3.) + 2. * (1. / 3.)))) as f32;
            let sweeps = [SweepParams { angle_base: HALF_PI, pattern_shift: horizontal_offset }];
            self.fill_surface_by_multilines(surface, &multiline_params, &sweeps, polylines_out)?;
        } else {
            multiline_params.density = (multiline_params.density as f64 * (2. / (1. * (2. / 3.) + 2. * (1. / 3.)))) as f32;
            let horizontal_position = (1. - (vertical_thirds_float - vertical_thirds_int as f32)) * half_horizontal_period;
            let sweeps = [-horizontal_position + horizontal_offset, horizontal_position + horizontal_offset]
                .map(|pattern_shift| SweepParams { angle_base: HALF_PI, pattern_shift });
            self.fill_surface_by_multilines(surface, &multiline_params, &sweeps, polylines_out)?;
        }
        self.reverse_on_odd_layers(polylines_out);
        Ok(())
    }

    /// FillRectilinear.cpp:3715-3737 `FillSupportBase::fill_surface`
    fn fill_surface_support_base(&mut self, surface: &Surface, params: &FillParams, polylines_out: &mut Polylines) -> InfillResult<()> {
        let rotate_vector = self._infill_direction(surface);
        let poly_with_offset = ExPolygonWithOffset::new_pin(&surface.expolygon, -rotate_vector.0, self.overlap_less_spacing(0.5) as Coord, 0);
        if poly_with_offset.n_contours > 0 {
            let mut fill_lines = Polylines::new();
            let line_spacing = (self.scaled_spacing() / params.density as f64) as Coord;
            // Create infill lines, keep them vertical.
            make_fill_lines(&poly_with_offset, point_rotated(rotate_vector.1, -rotate_vector.0 as f64), 0., 0, line_spacing, 0, &mut fill_lines)?;
            // Both the poly_with_offset and polylines_out are rotated, so the infill lines are strictly vertical.
            SharedFill::connect_base_support_polygons(
                fill_lines,
                &poly_with_offset.polygons_outer,
                &poly_with_offset.bounding_box_outer(),
                polylines_out,
                self.base.spacing,
                &params.shared(),
            );
            // Rotate back by rotate_vector.first: cos() and sin() of a float, widened.
            let (sin_a, cos_a) = sin_cos_f32(rotate_vector.0);
            for pt in polylines_out.iter_mut().flat_map(|pl| &mut pl.points) {
                point_rotate_cos_sin(pt, cos_a as f64, sin_a as f64);
            }
        }
        Ok(())
    }

    /// FillRectilinear.cpp:3971-4039 `FillLockedZag::fill_surface_locked_zag`
    fn fill_surface_locked_zag(&mut self, surface: &Surface, params: &FillParams, multi_width_polyline: &mut Vec<(Polylines, Flow)>) -> InfillResult<()> {
        // merge different part exps
        // diff skin flow
        let mut skin_lines = Polylines::new();
        let mut skeloton_lines = Polylines::new();
        let offset_threshold = params.skin_infill_depth as f64;
        let overlap_threshold = params.infill_lock_depth as f64;
        let mut cross_surface = surface.clone();
        let mut zig_surface = surface.clone();
        // inner exps
        // inner union exps
        let zig_expas = offset_ex([surface.expolygon.clone()].as_slice(), -offset_threshold as f32);
        let cross_expas = diff_ex(&surface.expolygon, zig_expas.as_slice());

        let mut zig_params = params.clone();
        zig_params.horiz_move = 0.;
        // generate skeleton for diff density
        let generate_for_different_flow = |flow_params: &[(Flow, ExPolygons)], polylines: &Polylines, out: &mut Vec<(Polylines, Flow)>| {
            for (flow, expolygons) in flow_params {
                let region_exp = union_safety_offset_ex(expolygons.as_slice());
                out.push((intersection_pl(polylines.as_slice(), region_exp.as_slice()), *flow));
            }
        };

        let lock_param = self.lock_param.clone();
        for (density, expolygons) in &lock_param.skeleton_density_params {
            let region_exp = union_safety_offset_ex(expolygons.as_slice());
            let exps = intersection_ex(region_exp.as_slice(), zig_expas.as_slice());
            zig_params.density = *density;
            let exps = intersection_ex(offset_ex(exps.as_slice(), overlap_threshold as f32).as_slice(), &surface.expolygon);
            for exp in exps {
                zig_surface.expolygon = exp;
                skeloton_lines.extend(self.fill_surface(&zig_surface, &zig_params)?);
            }
        }

        // set skeleton flow
        generate_for_different_flow(&lock_param.skeleton_flow_params, &skeloton_lines, multi_width_polyline);

        // skin exps
        let mut cross_params = params.clone();
        cross_params.locked_zag = false;
        for (density, expolygons) in &lock_param.skin_density_params {
            let region_exp = union_safety_offset_ex(expolygons.as_slice());
            let exps = intersection_ex(region_exp.as_slice(), cross_expas.as_slice());
            cross_params.density = *density;
            for exp in exps {
                cross_surface.expolygon = exp;
                skin_lines.extend(self.fill_surface(&cross_surface, &cross_params)?);
            }
        }

        generate_for_different_flow(&lock_param.skin_flow_params, &skin_lines, multi_width_polyline);
        Ok(())
    }

    /// FillRectilinear.cpp:4041-4084 `FillLockedZag::fill_surface_extrusion`
    pub(crate) fn fill_surface_extrusion_locked_zag(&mut self, surface: &Surface, params: &FillParams, out: &mut Vec<ExtrusionEntityType>) -> Result<()> {
        let mut multi_width_polyline: Vec<(Polylines, Flow)> = Vec::new();
        // catch (InfillFailedException&) {}: what was laid before stays.
        let _ = self.fill_surface_locked_zag(surface, params, &mut multi_width_polyline);

        if !multi_width_polyline.is_empty() {
            // Save into layer.
            let mut eec = ExtrusionEntityCollection::new();
            // Only concentric fills are not sorted.
            eec.no_sort = self.no_sort();
            for (polylines, flow) in multi_width_polyline {
                // calculate actual flow from spacing (which might have been adjusted by the infill
                // pattern generator)
                let (flow_mm3_per_mm, flow_width) = self.actual_flow(&flow, params)?;
                extrusion_entities_append_paths(&mut eec.entities, polylines, params.extrusion_role, flow_mm3_per_mm, flow_width as f32, flow.height() as f32);
            }
            if !params.can_reverse {
                eec.entities.iter_mut().for_each(set_reverse);
            }
            out.push(ExtrusionEntityType::Collection(Box::new(eec)));
        }
        Ok(())
    }
}
