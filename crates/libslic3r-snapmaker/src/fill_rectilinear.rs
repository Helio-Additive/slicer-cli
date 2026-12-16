//! Fill/FillRectilinear.cpp: the lines laid by intersecting vertical lines with the offset contours. The graph between the
//! lines and the order of a monotonic infill are the shared crate's; what is here reads other parameters, throws where
//! Bambu Studio clears a line, or exists only in OrcaSlicer and Snapmaker Orca.

use crate::clipper_utils::*;
use crate::fill_base::{set_reverse, Fill, FillParams, InfillFailedException, InfillResult};
use crate::infill_pattern::InfillPattern;
use crate::libslic3r::{scale_, scaled_epsilon, std_sort, unscale_, SCALING_FACTOR};
use libslic3r::extrusion_entity::{extrusion_entities_append_paths, ExtrusionEntityCollection, ExtrusionEntityType};
use libslic3r::fill::fill_base::Fill as SharedFill;
use libslic3r::fill::fill_rectilinear::{
    align_to_grid_base, connect_segment_intersections_by_contours, fill_monotonic_polylines, multi_point_rotate, point_rotate_cos_sin,
    point_rotated, sin_cos_f32, traverse_graph_generate_polylines, ExPolygonWithOffset, FillRectilinearParams, SegmentIntersection,
    SegmentIntersectionType, SegmentedIntersectionLine, SweepParams,
};
use libslic3r::flow::Flow;
use libslic3r::geometry::geometry::deg2rad;
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Point, Points, Polygon, Polyline, Polylines};
use libslic3r::multi_point::{remove_duplicate_points, symmetric_y};
use libslic3r::shortest_path::chain_polylines;
use libslic3r::surface::Surface;
use libslic3r::Result;
use std::f64::consts::PI;

type Coord = i64;

/// `boost::math::float_constants::one_div_root_two`, `half_pi` and `degree`
const ONE_DIV_ROOT_TWO: f32 = std::f32::consts::FRAC_1_SQRT_2;
const HALF_PI: f32 = std::f32::consts::FRAC_PI_2;
const DEGREE: f32 = (PI / 180.) as f32;

/// FillRectilinear.cpp:759-948 `slice_region_by_vertical_lines`
pub fn slice_region_by_vertical_lines(
    poly_with_offset: &ExPolygonWithOffset,
    n_vlines: usize,
    x0: Coord,
    line_spacing: Coord,
) -> InfillResult<Vec<SegmentedIntersectionLine>> {
    // Allocate storage for the segments.
    let mut segs: Vec<SegmentedIntersectionLine> =
        (0..n_vlines).map(|i| SegmentedIntersectionLine { idx: i, pos: x0 + i as Coord * line_spacing, intersections: Vec::new() }).collect();
    // For each contour
    for i_contour in 0..poly_with_offset.n_contours {
        let contour = &poly_with_offset.contour(i_contour).points;
        if contour.len() < 2 {
            continue;
        }
        // For each segment
        for i_segment in 0..contour.len() {
            let i_prev = prev_idx_modulo(i_segment, contour);
            let (p1, p2) = (contour[i_prev], contour[i_segment]);
            // Which of the equally spaced vertical lines is intersected by this segment?
            let (l, r) = if p1.x > p2.x { (p2.x, p1.x) } else { (p1.x, p2.x) };
            // il, ir are the left / right indices of vertical lines intersecting a segment
            let mut il = (l - x0) / line_spacing;
            while il * line_spacing + x0 < l {
                il += 1;
            }
            il = il.max(0);
            let mut ir = (r - x0 + line_spacing) / line_spacing;
            while ir * line_spacing + x0 > r {
                ir -= 1;
            }
            ir = ir.min(segs.len() as Coord - 1);
            // (Where il > ir, no vertical line intersects this segment.)
            for i in il..=ir {
                let this_x = segs[i as usize].pos;
                let mut is = SegmentIntersection { i_contour, i_segment, prev_idx: i_prev, ..Default::default() };
                // Calculate the intersection position in y axis. x is known.
                if p1.x == this_x {
                    if p2.x == this_x {
                        // Ignore strictly vertical segments.
                        continue;
                    }
                    let p0 = contour[prev_idx_modulo(i_prev, contour)];
                    if (p0.x - p1.x) * (p2.x - p1.x) > 0 {
                        // Ignore points of a contour touching the infill line from one side.
                        continue;
                    }
                    is.pos_p = p1.y;
                    is.pos_q = 1;
                } else if p2.x == this_x {
                    let p3 = contour[if i_segment + 1 == contour.len() { 0 } else { i_segment + 1 }];
                    if (p3.x - p2.x) * (p1.x - p2.x) > 0 {
                        // Ignore points of a contour touching the infill line from one side.
                        continue;
                    }
                    is.pos_p = p2.y;
                    is.pos_q = 1;
                } else {
                    // First calculate the intersection parameter 't' as a rational number with non negative denominator.
                    if p2.x > p1.x {
                        is.pos_p = this_x - p1.x;
                        is.pos_q = (p2.x - p1.x) as u32;
                    } else {
                        is.pos_p = p1.x - this_x;
                        is.pos_q = (p1.x - p2.x) as u32;
                    }
                    // Make an intersection point from the 't'.
                    is.pos_p *= p2.y - p1.y;
                    is.pos_p += p1.y * is.pos_q as i64;
                }
                segs[i as usize].intersections.push(is);
            }
        }
    }

    // Sort the intersections along their segments, specify the intersection types.
    for sil in &mut segs {
        // Sort the intersection points using exact rational arithmetic.
        std_sort(&mut sil.intersections, |a, b| a.pos_less_than(b));
        // Assign the intersection types, remove duplicate or overlapping intersection points.
        // When a loop vertex touches a vertical line, intersection point is generated for both segments.
        // If such two segments are oriented equally, then one of them is removed.
        // Otherwise the vertex is tangential to the vertical line and both segments are removed.
        // The same rule applies, if the loop is pinched into a single point and this point touches the vertical line:
        // The loop has a zero vertical size at the vertical line, therefore the intersection point is removed.
        let mut j = 0;
        for i in 0..sil.intersections.len() {
            // What is the orientation of the segment at the intersection point?
            let is = &mut sil.intersections[i];
            let contour = &poly_with_offset.contour(is.i_contour).points;
            let low = contour[is.i_segment].x - contour[is.prev_idx].x > 0;
            is.itype = match (poly_with_offset.is_contour_outer(is.i_contour), low) {
                (true, true) => SegmentIntersectionType::OuterLow,
                (true, false) => SegmentIntersectionType::OuterHigh,
                (false, true) => SegmentIntersectionType::InnerLow,
                (false, false) => SegmentIntersectionType::InnerHigh,
            };
            let mut take_next = true;
            if j > 0 {
                let (is, is2) = (&sil.intersections[i], &sil.intersections[j - 1]);
                if is.i_contour == is2.i_contour && is.pos_q == 1 && is2.pos_q == 1 {
                    // Two successive intersection points on a vertical line with the same contour, both points are end points of their respective contour segments.
                    if is.pos_p == is2.pos_p {
                        // Two successive segments meet exactly at the vertical line.
                        // Two successive segments of the same direction (both to the right or both to the left)
                        // meet exactly at the vertical line.
                        // Remove the second intersection point.
                        take_next = false;
                    } else if is.itype == is2.itype {
                        // Two non successive segments of the same direction (both to the right or both to the left)
                        // meet exactly at the vertical line. That means there is a Z shaped path, where the center segment
                        // of the Z shaped path is aligned with this vertical line.
                        // Remove one of the intersection points while maximizing the vertical segment length.
                        if !low {
                            // Remove the first intersection point, keep the second intersection point.
                            sil.intersections[j - 1] = sil.intersections[i].clone();
                        }
                        take_next = false;
                    }
                }
            }
            if take_next {
                // Vertical line intersects a contour segment at a general position (not at one of its end points).
                if j < i {
                    sil.intersections[j] = sil.intersections[i].clone();
                }
                j += 1;
            }
        }
        // Shrink the list of intersections, if any of the intersection was removed during the classification.
        sil.intersections.truncate(j);
    }

    // Verify the segments. If something is wrong, give up.
    let assert_throw = |condition: bool| if condition { Ok(()) } else { Err(InfillFailedException) };
    for sil in &segs {
        use SegmentIntersectionType::*;
        let intersections = &sil.intersections;
        // The intersection points have to be even.
        assert_throw(intersections.len() & 1 == 0)?;
        let mut i = 0;
        while i < intersections.len() {
            // An intersection segment crossing the bigger contour may cross the inner offsetted contour even number of times.
            assert_throw(intersections[i].itype == OuterLow)?;
            let mut j = i + 1;
            assert_throw(j < intersections.len())?;
            assert_throw(intersections[j].itype == InnerLow || intersections[j].itype == OuterHigh)?;
            while j < intersections.len() && intersections[j].is_inner() {
                j += 1;
            }
            assert_throw(j < intersections.len())?;
            assert_throw(j & 1 == 1)?;
            assert_throw(intersections[j].itype == OuterHigh)?;
            assert_throw(i + 1 == j || intersections[j - 1].itype == InnerHigh)?;
            i = j + 1;
        }
    }

    Ok(segs)
}

fn prev_idx_modulo(idx: usize, contour: &Points) -> usize {
    (if idx == 0 { contour.len() } else { idx }) - 1
}

/// FillRectilinear.cpp:2750-2786. Snapmaker: dual-side anchored grid for external bridges >= 100% (bridge_edge_anchor):
/// end centres pinned delta inside the inner contour, spacing floor-fitted, never written back.
fn bridge_edge_anchor_grid(poly_with_offset: &ExPolygonWithOffset, flow_width: Coord, line_spacing: &mut Coord, bounding_box: &mut BoundingBox) {
    let bounding_box_inner = poly_with_offset.bounding_box_inner();
    // Rebase the grid range onto the admission region (incoming bbox is wider).
    *bounding_box = bounding_box_inner;
    let width_inner = bounding_box_inner.max.x - bounding_box_inner.min.x;
    // Admission safety margin for the end centres (0.02mm).
    let delta = scale_(0.02) as Coord;
    let usable = width_inner - 2 * delta;
    if usable < *line_spacing {
        // Narrower than one spacing: a single centred line (two would coincide).
        let half = (*line_spacing + scaled_epsilon() as Coord) / 2;
        let middle = (bounding_box_inner.min.x + bounding_box_inner.max.x) / 2;
        bounding_box.min.x = middle - half;
        bounding_box.max.x = bounding_box.min.x + *line_spacing - 1;
    } else {
        // Floor-fit the interval count, mirroring _adjust_solid_spacing.
        let mut n = usable / *line_spacing; // >= 1, exact division below restores both edges
        *line_spacing = usable / n;
        // Cap at the flow width: not written back, so wider gaps would leak air.
        if *line_spacing > flow_width {
            n = (usable + flow_width - 1) / flow_width; // ceil
            *line_spacing = usable / n;
        }
        // x0 = bb.min + half below, so this lands the first centre on inner_min+delta.
        let half = (*line_spacing + scaled_epsilon() as Coord) / 2;
        bounding_box.min.x += delta - half;
        bounding_box.max.x -= delta - half;
    }
}

/// FillRectilinear.cpp:2963-3000 `make_fill_lines`
pub fn make_fill_lines(
    poly_with_offset: &ExPolygonWithOffset,
    mut refpt: Point,
    angle: f64,
    x_margin: Coord,
    line_spacing: Coord,
    pattern_shift: Coord,
    fill_lines: &mut Polylines,
) -> InfillResult<()> {
    let mut bounding_box = poly_with_offset.bounding_box_src_pin();
    // Don't produce infill lines, which fully overlap with the infill perimeter.
    let x_min = bounding_box.min.x + x_margin;
    let x_max = bounding_box.max.x - x_margin;
    // extend bounding box so that our pattern will be aligned with other layers
    // align_to_grid will not work correctly with positive pattern_shift.
    let pattern_shift_scaled = pattern_shift % line_spacing;
    refpt.x -= if pattern_shift_scaled >= 0 { pattern_shift_scaled } else { line_spacing + pattern_shift_scaled };
    bounding_box.merge_point(align_to_grid_base(bounding_box.min, Point::new(line_spacing, line_spacing), refpt));

    // Intersect a set of euqally spaced vertical lines wiht expolygon.
    // n_vlines = ceil(bbox_width / line_spacing)
    let n_vlines = ((bounding_box.max.x - bounding_box.min.x + line_spacing - 1) / line_spacing) as usize;
    let (sin_a, cos_a) = libslic3r::clipper::sin_cos(angle);
    for vline in &slice_region_by_vertical_lines(poly_with_offset, n_vlines, bounding_box.min.x, line_spacing)? {
        if vline.pos >= x_min {
            if vline.pos > x_max {
                break;
            }
            let mut it = vline.intersections.iter().peekable();
            while let Some(it_low) = it.next() {
                if it_low.itype != SegmentIntersectionType::OuterLow {
                    continue;
                }
                if let Some(it_high) = it.next_if(|high| high.itype == SegmentIntersectionType::OuterHigh) {
                    let mut a = Point::new(vline.pos, it_low.pos());
                    let mut b = Point::new(vline.pos, it_high.pos());
                    if angle != 0. {
                        point_rotate_cos_sin(&mut a, cos_a, sin_a);
                        point_rotate_cos_sin(&mut b, cos_a, sin_a);
                    }
                    fill_lines.push(Polyline::from_points(vec![a, b]));
                }
            }
        }
    }
    Ok(())
}

/// FillRectilinear.cpp:3002-3037. Remove lines that are too close to each other.
pub fn remove_overlapped(polylines: &mut Polylines, line_width: Coord) {
    let tolerance = (0.75 * line_width as f64) as Coord;
    let midpoint = |line: &Polyline| {
        let (p1, p2) = (line.points[0], line.points[line.points.len() - 1]);
        Point::new((p1.x + p2.x) / 2, (p1.y + p2.y) / 2)
    };
    let mut cleaned: Polylines = Vec::with_capacity(polylines.len());
    for line in std::mem::take(polylines) {
        let mp1 = midpoint(&line);
        let overlapped = cleaned.iter().any(|existing| {
            let mp2 = midpoint(existing);
            // Early skip: if they're far apart on one axis, skip
            if (mp1.y - mp2.y).abs() > tolerance && (mp1.x - mp2.x).abs() > tolerance {
                return false;
            }
            mp1.distance_to(&mp2) < tolerance as f64
        });
        if !overlapped {
            cleaned.push(line);
        }
    }
    *polylines = cleaned;
}

impl Fill<'_> {
    /// `fill_surface(const Surface *surface, const FillParams &params)` of the class, FillRectilinear.cpp:3086-3296 and
    /// 3342-3354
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

    /// FillRectilinear.cpp:2788-2961 `FillRectilinear::fill_surface_by_lines`. Fill by single directional lines, interconnect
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
        let mut bounding_box = if self.has_consistent_pattern() { self.extended_object_bounding_box() } else { bounding_box_src };

        // define flow spacing according to requested density
        if params.bridge_edge_anchor {
            bridge_edge_anchor_grid(&poly_with_offset, scale_(params.flow.width()) as Coord, &mut line_spacing, &mut bounding_box);
        } else if params.full_infill() && !params.dont_adjust {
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

    /// FillRectilinear.cpp:3039-3084 `FillRectilinear::fill_surface_by_multilines`. Fill by multiple sweeps of differing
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
        let n_multilines = params.multiline;

        let poly_with_offset_base = ExPolygonWithOffset::new_pin(&surface.expolygon, 0., self.overlap_less_spacing(0.5) as Coord, 0);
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
            //Fill Multiline
            for i in 0..n_multilines {
                let group_offset = i as Coord * line_spacing;
                let internal_offset = ((i as f32 - (n_multilines - 1) as f32 / 2.) * line_width as f32) as Coord;
                let total_offset = group_offset + internal_offset;
                let pattern_shift = scale_((total_offset as f64).mul_add(SCALING_FACTOR, sweep.pattern_shift as f64)) as Coord;

                make_fill_lines(
                    &ExPolygonWithOffset::new_rotated(&poly_with_offset_base, -angle),
                    point_rotated(rotate_vector.1, -angle as f64),
                    angle as f64,
                    line_width + scaled_epsilon() as Coord,
                    line_spacing,
                    pattern_shift,
                    &mut fill_lines,
                )?;
            }
        }

        if matches!(params.pattern, InfillPattern::LateralLattice | InfillPattern::LateralHoneycomb) && params.multiline > 1 {
            remove_overlapped(&mut fill_lines, line_width);
        }

        if !fill_lines.is_empty() {
            if params.dont_connect() {
                if fill_lines.len() > 1 {
                    fill_lines = chain_polylines(fill_lines, None);
                }
                polylines_out.extend(fill_lines);
            } else {
                let bbox = BoundingBox::from_points(&surface.expolygon.contour.points);
                SharedFill::connect_infill_polygons(
                    fill_lines,
                    &poly_with_offset_base.polygons_outer,
                    &bbox,
                    polylines_out,
                    self.base.spacing,
                    &params.shared(),
                );
            }
        }
        Ok(())
    }

    /// FillRectilinear.cpp:3186-3216 `FillQuarterCubic::fill_surface`
    fn fill_surface_quarter_cubic(&mut self, surface: &Surface, params: &FillParams, polylines_out: &mut Polylines) -> InfillResult<()> {
        let line_width = self.scaled_spacing() as Coord;
        let period = (self.scaled_spacing() / params.density as f64) as Coord * 4;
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

    /// FillRectilinear.cpp:3218-3278 `FillLateralHoneycomb::fill_surface`. The lateral honeycomb is generated based on a base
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

    /// FillRectilinear.cpp:3280-3302 `FillSupportBase::fill_surface`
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

    /// FillRectilinear.cpp:3534-3602 `FillLockedZag::fill_surface_locked_zag`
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

    /// FillRectilinear.cpp:3604-3647 `FillLockedZag::fill_surface_extrusion`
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

/// FillRectilinear.cpp:3307-3328 `sample_grid_pattern`. Lightning infill assumes that the distance between any two sampled
/// points is always at least equal to the value of spacing. To meet this assumption, we need to use BoundingBox for whole
/// layers instead of bounding box just around processing ExPolygon. Using just BoundingBox around processing ExPolygon could
/// produce two points closer than spacing (in cases where two ExPolygon are closer than spacing).
pub fn sample_grid_pattern(expolygon: &ExPolygon, spacing: Coord, global_bounding_box: &BoundingBox) -> InfillResult<Points> {
    let poly_with_offset = ExPolygonWithOffset::new_pin(expolygon, 0., 0, 0);
    let segs = slice_region_by_vertical_lines(
        &poly_with_offset,
        ((global_bounding_box.max.x - global_bounding_box.min.x + spacing - 1) / spacing) as usize,
        global_bounding_box.min.x,
        spacing,
    )?;

    let mut out = Points::new();
    for sil in &segs {
        for pair in sil.intersections.chunks_exact(2) {
            let (a, b) = (pair[0].pos(), pair[1].pos());
            let mut y = a - (a % spacing) - spacing;
            while y < b {
                if y > a {
                    out.push(Point::new(sil.pos, y));
                }
                y += spacing;
            }
        }
    }
    Ok(out)
}

/// FillRectilinear.cpp:3337-3340 `sample_grid_pattern(const Polygons &, coord_t, const BoundingBox &)`
pub fn sample_grid_pattern_polygons(polygons: &[Polygon], spacing: Coord, global_bounding_box: &BoundingBox) -> InfillResult<Points> {
    let mut out = Points::new();
    for expoly in &union_ex_polygons(polygons) {
        out.extend(sample_grid_pattern(expoly, spacing, global_bounding_box)?);
    }
    Ok(out)
}
