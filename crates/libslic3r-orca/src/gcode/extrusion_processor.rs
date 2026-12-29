//! OrcaSlicer's `GCode/ExtrusionProcessor.hpp`: the speed of the parts of a wall that hang over the layer below.

use libslic3r_snapmaker::aabb_tree_lines::{Linef, LinesDistancer};
use libslic3r_snapmaker::gcode::extrusion_processor::CurledExtrusions;
use libslic3r::extrusion_entity::ExtrusionPath;
use libslic3r::geometry::{ExPolygon, Point, Polyline, Vec2d};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::scaling_factor;
use libslic3r::libslic3r::EPSILON;
use std::collections::HashMap;

/// ExtrusionProcessor.hpp:30-35. FIDELITY-NOTE: the C++ also keeps the curvature of the line at the point, which
/// `estimate_extrusion_quality` does not read.
#[derive(Clone, Copy, Debug)]
struct ExtendedPoint {
    position: Position,
    distance: f32,
}

/// The position of an `ExtendedPoint<3>`. The height is that of a path that follows the surface over its layer, 0 for others; the
/// outline of the layer below lies at height 0 (`to_unscaled_linesf3`).
#[derive(Clone, Copy, Debug)]
struct Position {
    xy: Vec2d,
    z: f64,
}

pub(crate) fn unscaled(p: &Point) -> Vec2d {
    Vec2d::new(p.x as f64 * scaling_factor(), p.y as f64 * scaling_factor())
}

/// Point.hpp `scaled<coord_t>(v)`: the quotient is truncated.
fn scaled(p: Vec2d) -> Point {
    Point::new((p.x / scaling_factor()) as i64, (p.y / scaling_factor()) as i64)
}

fn distance(a: Position, b: Position) -> f64 {
    let d = [a.xy.x - b.xy.x, a.xy.y - b.xy.y, a.z - b.z];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// `a + t * (b - a)`
fn point_between(a: Position, b: Position, t: f64) -> Position {
    let xy = Vec2d::new(a.xy.x + t * (b.xy.x - a.xy.x), a.xy.y + t * (b.xy.y - a.xy.y));
    Position { xy, z: a.z + t * (b.z - a.z) }
}

/// AABBTreeLines.hpp `distance_from_lines<true>` of a point over lines at height 0
fn distance_from_lines(lines: &LinesDistancer, position: Position) -> f64 {
    if position.z == 0.0 {
        return lines.distance_from_lines::<true>(position.xy);
    }
    lines.squared_distance_from_lines(position.xy).map_or(f64::INFINITY, |squared| {
        (squared + position.z * position.z).sqrt() * lines.outside(position.xy) as f64
    })
}

/// AABBTreeLines.hpp `intersections_with_line<true>` of a line with lines at height 0. The box of a line that is above or below
/// them from end to end touches no box of the tree.
fn intersections_with_line(lines: &LinesDistancer, a: Position, b: Position) -> Vec<Position> {
    if a.z.min(b.z) > 0.0 || a.z.max(b.z) < 0.0 {
        return Vec::new();
    }
    let mut intersections = lines.intersections_with_line_at(&Linef { a: a.xy, b: b.xy });
    let position = |&(xy, t): &(Vec2d, f64)| Position { xy, z: a.z + t * (b.z - a.z) };
    let squared_distance = |p: &(Vec2d, f64)| {
        let p = position(p);
        let d = [p.xy.x - a.xy.x, p.xy.y - a.xy.y, p.z - a.z];
        d[0] * d[0] + d[1] * d[1] + d[2] * d[2]
    };
    intersections.sort_by(|left, right| squared_distance(left).total_cmp(&squared_distance(right)));
    intersections.iter().map(position).collect()
}

/// The speeds and the fan of the points that `estimate_points_properties` adds.
struct OverhangResponse<'f> {
    /// Speed an overhang distance prints at.
    distance_to_speed: &'f dyn Fn(f32) -> f32,
    /// Overlap (1 - distance / flow_width) at or below which the overhang fan switches on; negative when the fan does not
    /// depend on overlap.
    fan_overlap_threshold: f32,
    width_inv: f32,
}

impl OverhangResponse<'_> {
    /// Whether an overhang distance turns the overhang fan on. The overlap test of `_extrude_piece`.
    fn fan_on(&self, distance: f32) -> bool {
        self.fan_overlap_threshold >= 0.0 && (-distance).mul_add(self.width_inv, 1.0) <= self.fan_overlap_threshold
    }

    /// Whether two overhang distances are interchangeable ie have the same speed (beyond a 1mm/sec threshold that gcode.cpp
    /// filters out on) and the same fan state.
    fn same_speed_and_fan(&self, a: f32, b: f32) -> bool {
        ((self.distance_to_speed)(a) - (self.distance_to_speed)(b)).abs() <= 1.0 && self.fan_on(a) == self.fan_on(b)
    }

    /// Whether the first overhang distance prints slower than the second, beyond the 1mm/sec gcode.cpp tolerance, or turns the
    /// overhang fan on where the second does not.
    fn slower_or_cooled(&self, a: f32, b: f32) -> bool {
        (self.distance_to_speed)(a) < (self.distance_to_speed)(b) - 1.0 || (self.fan_on(a) && !self.fan_on(b))
    }
}

/// ExtrusionProcessor.hpp:54-436 `estimate_points_properties<true, true, true, true, false>`, without a maximal line length.
///
/// The C++ takes the distances of the input points from `PrecomputedOverhangLayer` when it has them. They are the distances
/// computed here, measured ahead by several threads.
fn estimate_points_properties(
    polyline: &Polyline,
    unscaled_prev_layer: &LinesDistancer,
    flow_width: f32,
    min_distance: f32,
    response: &OverhangResponse<'_>,
) -> Vec<ExtendedPoint> {
    // ORCA:
    // minimum spacing threshold for any newly generated points
    // Setting the minimum spacing to be 25% of the flow width ensures the points are spaced far enough apart
    // to avoid micro stutters while the movement of the print head is still fine-grained enough to maintain
    // print quality.
    let min_spacing = flow_width as f64 * 0.25;

    if polyline.points.is_empty() {
        return Vec::new();
    }
    let boundary_offset = (0.5 * flow_width as f64) as f32;
    let extended_point = |position: Position| ExtendedPoint {
        position,
        distance: (distance_from_lines(unscaled_prev_layer, position) + boundary_offset as f64) as f32,
    };
    let input_position = |idx: usize| Position { xy: unscaled(&polyline.points[idx]), z: polyline.height(idx) as f64 * scaling_factor() };

    let mut points: Vec<ExtendedPoint> = Vec::with_capacity(polyline.points.len() * 3 / 2);
    points.push(extended_point(input_position(0)));
    for idx in 1..polyline.points.len() {
        let next_point = extended_point(input_position(idx));

        // Intersection handling
        let prev_point = points[points.len() - 1];
        let over = |point: &ExtendedPoint| point.distance as f64 > boundary_offset as f64 + EPSILON;
        if over(&prev_point) != over(&next_point) {
            for position in intersections_with_line(unscaled_prev_layer, prev_point.position, next_point.position) {
                // ORCA: Filter out points that are introduced at intersections if their distance from the previous or next point is not meaningful
                if distance(position, prev_point.position) > min_spacing && distance(next_point.position, position) > min_spacing {
                    points.push(ExtendedPoint { position, distance: boundary_offset });
                }
            }
        }
        points.push(next_point);
    }

    // ORCA: Interior sampling
    // The passes below infer the support under a span from its endpoints alone, so a part that is supported
    // differently from both ends is invisible to them. Probe the interior, keep the samples the endpoint interpolation fails to
    // predict, and bisect either side of each one, so a span that is only partly unsupported gets points where its support actually
    // changes instead of one reading being spread across all of it.
    // Skipped where there is nothing to find: min_distance <= 0 when no overhang can slow this path down, and
    // fan_overlap_threshold < 0 when no overhang switches the fan on.
    if min_distance > 0.0 || response.fan_overlap_threshold >= 0.0 {
        points = sample_interior(points, min_spacing, &extended_point, response);
    }

    // Segmentation handling
    let mut new_points: Vec<ExtendedPoint> = Vec::with_capacity(points.len() * 2);
    new_points.push(points[0]);
    for pair in points.windows(2) {
        let (curr, next) = (pair[0], pair[1]);
        let near_boundary = |point: &ExtendedPoint| point.distance > -boundary_offset && point.distance < boundary_offset + 2.0;

        if near_boundary(&curr) || near_boundary(&next) {
            let line_len = distance(next.position, curr.position);

            // ORCA: A line prints as slow as its slower end and is cooled if either end is, so an overhang at one
            // end would otherwise slow down or cool the whole line. Split the line so that only the part beside
            // that end prints that way, if the line is reasonably long (2mm or more) and at least one end prints
            // slower or cooled compared with a supported point (overhang distance 0).
            if line_len >= 2.0 && (response.slower_or_cooled(curr.distance, 0.0) || response.slower_or_cooled(next.distance, 0.0)) {
                // Each end's piece is that end's overhang distance plus 1.5 line widths (3 * boundary_offset) long:
                // a0 ends the piece beside curr, a1 starts the piece beside next.
                // `distance + 3 * boundary_offset` is one fused operation
                let reach = |point: &ExtendedPoint| 3.0_f32.mul_add(boundary_offset, point.distance) as f64 / line_len;
                let a0 = reach(&curr).clamp(0.0, 1.0);
                let a1 = (1.0 - reach(&next)).clamp(0.0, 1.0);
                let t0 = a0.min(a1);
                let t1 = a0.max(a1);

                // Up to two cut points, in order along the line. Each takes its own overhang distance, so every
                // piece prints by the overhang distances at its own two ends. t0 >= 1 or t1 <= 0 falls on the
                // line's own end, so there is no cut. A cut closer than min_spacing to either end of the line is
                // not meaningful and is filtered out (#6714).
                let cut = [(t0, t0 < 1.0), (t1, t1 > 0.0)].map(|(t, split)| {
                    let point = if split { Some(extended_point(point_between(curr.position, next.position, t))) } else { None };
                    point.filter(|p| distance(p.position, curr.position) > min_spacing && distance(next.position, p.position) > min_spacing)
                });
                // Only keep a cut that changes the G-code: one that prints differently from at least one of the
                // points either side of it, which are the line's ends or the other cut where that is kept. A cut
                // that prints like both would only split a move into two identical ones.
                let [first, second] = cut;
                let first = first.filter(|p| {
                    !response.same_speed_and_fan(p.distance, curr.distance)
                        || !response.same_speed_and_fan(p.distance, second.map_or(next.distance, |second| second.distance))
                });
                let second = second.filter(|p| {
                    !response.same_speed_and_fan(p.distance, first.map_or(curr.distance, |first| first.distance))
                        || !response.same_speed_and_fan(p.distance, next.distance)
                });
                // Two cuts closer together than min_spacing would leave a micro segment between them, so only the
                // first is kept.
                let second = second.filter(|p| first.is_none_or(|first| distance(p.position, first.position) > min_spacing));
                new_points.extend(first);
                new_points.extend(second);
            }
        }
        new_points.push(next);
    }
    new_points
}

/// ExtrusionProcessor.hpp:163-271: the points inside the lines where the support changes.
fn sample_interior(
    points: Vec<ExtendedPoint>,
    min_spacing: f64,
    extended_point: &dyn Fn(Position) -> ExtendedPoint,
    response: &OverhangResponse<'_>,
) -> Vec<ExtendedPoint> {
    // Probe at least this densely before treating matching samples as evidence that a span is uniform. The
    // segmentation pass below only splits lines of 2mm or more, and every pass here drops points closer
    // together than min_spacing, so finer discovery would not produce a more precise transition.
    let max_probe_spacing = 2.0_f64.max(4.0 * min_spacing);
    // A backstop for that length test, which on a non-finite length would never be met.
    const MAX_BISECTION_DEPTH: i32 = 10;

    let mut sampled_points = vec![points[0]];
    // Samples of one segment, keyed by position along it
    let mut interior: Vec<(f64, ExtendedPoint)> = Vec::new();
    // Parts of a segment still to bisect: their positions along the segment and bisections left.
    let mut pending: Vec<(f64, f64, i32)> = Vec::new();

    for pair in points.windows(2) {
        let (curr, next) = (pair[0], pair[1]);
        let line_len = distance(next.position, curr.position);

        interior.clear();
        if line_len >= max_probe_spacing {
            pending.push((0.0, 1.0, MAX_BISECTION_DEPTH));
        }
        while let Some((t0, t1, depth)) = pending.pop() {
            if depth <= 0 || (t1 - t0) * line_len < max_probe_spacing {
                continue;
            }
            let t = 0.5 * (t0 + t1);
            interior.push((t, extended_point(point_between(curr.position, next.position, t))));
            pending.push((t0, t, depth - 1));
            pending.push((t, t1, depth - 1));
        }
        interior.sort_by(|a, b| a.0.total_cmp(&b.0));

        // Coarse probing keeps every sample it took until this pass can see which ones bracket a speed or
        // fan transition. Matching samples cannot be discarded during discovery: one may be the last
        // supported point before a narrow unsupported pocket found by a later probe.
        let mut kept = 0;
        for i in 0..interior.len() {
            let sample = interior[i].1.distance;
            let at_start = kept == 0; // Nothing kept yet, so the segment's own start precedes it
            let at_end = i + 1 == interior.len(); // And nothing follows the last sample but the segment's end
            let before = if at_start { curr.distance } else { interior[kept - 1].1.distance };
            let after = if at_end { next.distance } else { interior[i + 1].1.distance };
            // A sample is worth a point in the path only where it prints differently, in speed or fan state,
            // from the points either side of it. Differing from one of the segment's own ends is not enough on
            // its own where the sample is not the slower or cooled of the two: the segmentation pass
            // already confines the slowdown and cooling at an end.
            let worth_before = !response.same_speed_and_fan(sample, before) && (!at_start || response.slower_or_cooled(sample, before));
            let worth_after = !response.same_speed_and_fan(sample, after) && (!at_end || response.slower_or_cooled(sample, after));
            if worth_before || worth_after {
                interior[kept] = interior[i];
                kept += 1;
            }
        }
        interior.truncate(kept);

        // Only a sub-span of max_probe_spacing or more is ever bisected, so these sit at least
        // 2 * min_spacing apart, and need none of the filtering the passes either side of this one do.
        sampled_points.extend(interior.iter().map(|(_, point)| *point));
        sampled_points.push(next);
    }
    sampled_points
}

/// ExtrusionProcessor.hpp:486-491
#[derive(Clone, Copy, Debug)]
pub struct ProcessedPoint {
    pub p: Point,
    /// The height of `p` over its layer, not 0 only on a path that follows the surface.
    pub z: i64,
    pub speed: f32,
    pub overlap: f32,
}

/// ExtrusionProcessor.hpp:493-538. Objects are known by their place in `Print::objects()`.
#[derive(Default)]
pub struct ExtrusionQualityEstimator {
    prev_layer_boundaries: HashMap<usize, LinesDistancer>,
    prev_curled_extrusions: HashMap<usize, CurledExtrusions>,
    current_object: usize,
}

/// ExPolygon.hpp:185-203 `to_unscaled_linesf`
pub(crate) fn to_unscaled_linesf(src: &[ExPolygon]) -> Vec<Linef> {
    let mut lines = Vec::new();
    for expoly in src {
        for polygon in std::iter::once(&expoly.contour).chain(&expoly.holes) {
            let points = &polygon.points;
            for (i, point) in points.iter().enumerate() {
                let next = &points[if i + 1 == points.len() { 0 } else { i + 1 }];
                lines.push(Linef { a: unscaled(point), b: unscaled(next) });
            }
        }
    }
    lines
}

impl ExtrusionQualityEstimator {
    pub fn set_current_object(&mut self, object_idx: usize) {
        self.current_object = object_idx;
    }

    /// ExtrusionProcessor.hpp:519-538. Measures the layer against the layer below it.
    pub fn prepare_for_new_layer(&mut self, object_idx: usize, lower_layer: Option<&Layer>) {
        let boundaries = lower_layer.map(|prev| LinesDistancer::new(to_unscaled_linesf(&prev.lslices)));
        self.prev_layer_boundaries.insert(object_idx, boundaries.unwrap_or_default());
        let curled = lower_layer.map(|prev| CurledExtrusions::new(&prev.curled_lines));
        self.prev_curled_extrusions.insert(object_idx, curled.unwrap_or_default());
    }

    /// ExtrusionProcessor.hpp:540-712. `speeds` are percents of `ext_perimeter_speed`.
    #[allow(clippy::too_many_arguments)]
    pub fn estimate_extrusion_quality(
        &self,
        path: &ExtrusionPath,
        overlaps: &[f64],
        speeds: &[f64],
        ext_perimeter_speed: f32,
        original_speed: f32,
        slowdown_for_curled_edges: bool,
        fan_overlap_threshold: f32,
    ) -> Vec<ProcessedPoint> {
        let path_width = path.width as f32;
        let mut speed_sections: Vec<(f32, f32)> = overlaps
            .iter()
            .zip(speeds)
            .map(|(&overlap, &speed)| {
                let distance = path_width as f64 * (1.0 - (overlap / 100.0));
                let speed = ext_perimeter_speed as f64 * speed / 100.0;
                (distance as f32, speed as f32)
            })
            .collect();
        speed_sections.sort_by(|a, b| if a.0 == b.0 { b.1.total_cmp(&a.1) } else { a.0.total_cmp(&b.0) });

        let mut last_section = (f32::INFINITY, 0.0_f32);
        for section in &mut speed_sections {
            if section.0 == last_section.0 {
                section.1 = last_section.1;
            } else {
                last_section = *section;
            }
        }

        // Orca: Find the smallest overhang distance where speed adjustments begin
        // If no overhang distance slows this path down, -1 turns interior sampling off unless the overhang fan can switch.
        let mut smallest_distance_with_lower_speed = f32::INFINITY;
        for section in &speed_sections {
            if section.1 <= original_speed && section.0 < smallest_distance_with_lower_speed {
                smallest_distance_with_lower_speed = section.0;
            }
        }
        if smallest_distance_with_lower_speed == f32::INFINITY {
            smallest_distance_with_lower_speed = -1.0;
        }

        let calculate_speed = |distance: f32| -> f32 {
            let (front, back) = (speed_sections[0], speed_sections[speed_sections.len() - 1]);
            let final_speed = if distance <= front.0 {
                original_speed
            } else if distance >= back.0 {
                back.1
            } else {
                let mut section_idx = 0;
                while distance > speed_sections[section_idx + 1].0 {
                    section_idx += 1;
                }
                let (from, to) = (speed_sections[section_idx], speed_sections[section_idx + 1]);
                let t = ((distance - from.0) / (to.0 - from.0)).clamp(0.0, 1.0);
                // one expression of the C++, fused
                (1.0 - t).mul_add(from.1, t * to.1)
            };
            final_speed.round()
        };

        // ORCA: The speed sections are built from ext_perimeter_speed, which can be above the speed this path prints at
        // (original_speed, e.g. held down by resonance avoidance). Every segment is capped at original_speed below, so
        // overhang distances whose speeds differ only above it print the same and must not count as a speed change when
        // the path is split.
        let effective_speed = |distance: f32| calculate_speed(distance).min(original_speed);

        let width_inv = 1.0 / path_width;
        let no_boundary = LinesDistancer::default();
        let extended_points = estimate_points_properties(
            &path.polyline,
            self.prev_layer_boundaries.get(&self.current_object).unwrap_or(&no_boundary),
            path_width,
            smallest_distance_with_lower_speed,
            &OverhangResponse { distance_to_speed: &effective_speed, fan_overlap_threshold, width_inv },
        );

        let mut processed_points = Vec::with_capacity(extended_points.len());
        for (i, curr) in extended_points.iter().enumerate() {
            let next = extended_points.get(i + 1).unwrap_or(curr);

            let artificial_distance_to_curled_lines = match self.prev_curled_extrusions.get(&self.current_object) {
                Some(curled) if slowdown_for_curled_edges => curled.artificial_distance(curr.position.xy, next.position.xy, distance(next.position, curr.position), path),
                _ => 0.0,
            };

            let mut extrusion_speed = calculate_speed(curr.distance).min(calculate_speed(next.distance));
            // ORCA: Clamp resulting speed to lowest of calculated speed based on the overhang values and the current speed
            // Fixes bug where resulting overhang speed is higher than the current speed due to (for example) volumetric flow limits.
            extrusion_speed = extrusion_speed.min(original_speed);

            if slowdown_for_curled_edges {
                // adjust extrusion speed based on what is smallest - the calculated overhang speed or the artificial curled speed
                extrusion_speed = calculate_speed(artificial_distance_to_curled_lines).min(extrusion_speed);
            }

            let overlap_of = |point: &ExtendedPoint| (-(point.distance + artificial_distance_to_curled_lines)).mul_add(width_inv, 1.0);
            let overlap = overlap_of(curr).min(overlap_of(next));

            processed_points.push(ProcessedPoint { p: scaled(curr.position.xy), z: (curr.position.z / scaling_factor()) as i64, speed: extrusion_speed, overlap });
        }
        processed_points
    }
}
