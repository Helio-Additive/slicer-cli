//! Snapmaker Orca's `GCode/ExtrusionProcessor.hpp`: the speed of the parts of a wall that hang over the layer below.

use crate::aabb_tree_lines::{distance_to, Linef, Linef32, LinesDistancer, LinesDistancer32, Vec2f};
use libslic3r::aabb_tree_lines::LinesDistancer as CurledLinesDistancer;
use libslic3r::clipper_utils::cpp::IntersectionLn;
use libslic3r::extrusion_entity::ExtrusionPath;
use libslic3r::geometry::{ExPolygon, Line, Point, Polygon, Vec2d};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::scaling_factor;
use libslic3r::libslic3r::EPSILON;
use std::collections::HashMap;

/// ExtrusionProcessor.hpp:30-35
#[derive(Clone, Copy, Debug)]
pub(crate) struct ExtendedPoint {
    pub position: Vec2d,
    pub distance: f32,
    pub curvature: f32,
}

/// The lines `estimate_points_properties` measures the distance to: `unscaled_prev_layer`, with its template parameter
/// `SIGNED_DISTANCE`.
pub(crate) trait PrevLayerLines {
    fn distance(&self, position: Vec2d) -> f64;
    fn sorted_intersections(&self, from: Vec2d, to: Vec2d) -> Vec<Vec2d>;
}

/// `AABBTreeLines::LinesDistancer<Linef>` with `SIGNED_DISTANCE`
impl PrevLayerLines for LinesDistancer {
    fn distance(&self, position: Vec2d) -> f64 {
        self.distance_from_lines::<true>(position)
    }
    fn sorted_intersections(&self, from: Vec2d, to: Vec2d) -> Vec<Vec2d> {
        self.sorted_intersections_with_line(&Linef { a: from, b: to })
    }
}

pub(crate) fn to_vec2f(p: Vec2d) -> Vec2f {
    [p.x as f32, p.y as f32]
}

/// `AABBTreeLines::LinesDistancer<ExtrusionLine>` (SupportSpotsGenerator.cpp) without `SIGNED_DISTANCE`
impl PrevLayerLines for LinesDistancer32 {
    fn distance(&self, position: Vec2d) -> f64 {
        self.distance_from_lines_extra(to_vec2f(position)).0 as f64
    }
    fn sorted_intersections(&self, from: Vec2d, to: Vec2d) -> Vec<Vec2d> {
        let line = Linef32 { a: to_vec2f(from), b: to_vec2f(to) };
        self.sorted_intersections_with_line(&line).into_iter().map(|p| Vec2d::new(p[0] as f64, p[1] as f64)).collect()
    }
}

pub(crate) fn unscaled(p: &Point) -> Vec2d {
    Vec2d::new(p.x as f64 * scaling_factor(), p.y as f64 * scaling_factor())
}

/// Point.hpp `scaled<coord_t>(v)`: the quotient is truncated.
fn scaled(p: Vec2d) -> Point {
    Point::new((p.x / scaling_factor()) as i64, (p.y / scaling_factor()) as i64)
}

fn distance(a: Vec2d, b: Vec2d) -> f64 {
    let d = Vec2d::new(a.x - b.x, a.y - b.y);
    (d.x * d.x + d.y * d.y).sqrt()
}

/// `a + t * (b - a)`
fn point_between(a: Vec2d, b: Vec2d, t: f64) -> Vec2d {
    Vec2d::new(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y))
}

/// ExtrusionProcessor.hpp:37-274 `estimate_points_properties<true, true, PREV_LAYER_BOUNDARY_OFFSET, ...>`. The C++ also
/// estimates the curvature at each point here; that is [`estimate_curvatures`], called where the curvature is read.
/// `max_line_length` and `min_distance` are -1 where the C++ leaves them out.
pub(crate) fn estimate_points_properties<const PREV_LAYER_BOUNDARY_OFFSET: bool>(
    input_points: &[Point],
    unscaled_prev_layer: &impl PrevLayerLines,
    flow_width: f32,
    max_line_length: f32,
    min_distance: f32,
) -> Vec<ExtendedPoint> {
    let min_spacing = flow_width as f64 * 0.25;

    if input_points.is_empty() {
        return Vec::new();
    }
    let boundary_offset = if PREV_LAYER_BOUNDARY_OFFSET { (0.5 * flow_width as f64) as f32 } else { 0.0 };
    let extended_point = |position: Vec2d, distance: f64| ExtendedPoint { position, distance: (distance + boundary_offset as f64) as f32, curvature: 0.0 };

    let mut points: Vec<ExtendedPoint> = Vec::with_capacity(input_points.len() * 3 / 2);
    let start = unscaled(&input_points[0]);
    points.push(extended_point(start, unscaled_prev_layer.distance(start)));
    for input_point in &input_points[1..] {
        let next = unscaled(input_point);
        let next_point = extended_point(next, unscaled_prev_layer.distance(next));

        let prev_point = points[points.len() - 1];
        let over = |point: &ExtendedPoint| point.distance as f64 > boundary_offset as f64 + EPSILON;
        if over(&prev_point) != over(&next_point) {
            for position in unscaled_prev_layer.sorted_intersections(prev_point.position, next_point.position) {
                if distance(position, prev_point.position) > min_spacing && distance(next_point.position, position) > min_spacing {
                    points.push(ExtendedPoint { position, distance: boundary_offset, curvature: 0.0 });
                }
            }
        }
        points.push(next_point);
    }

    if PREV_LAYER_BOUNDARY_OFFSET {
        let mut new_points: Vec<ExtendedPoint> = Vec::with_capacity(points.len() * 2);
        new_points.push(points[0]);
        for pair in points.windows(2) {
            let (curr, next) = (pair[0], pair[1]);
            let near_boundary = |point: &ExtendedPoint| point.distance > -boundary_offset && point.distance < boundary_offset + 2.0;

            if near_boundary(&curr) || near_boundary(&next) {
                let line_len = distance(next.position, curr.position);

                if (min_distance > 0.0 && (curr.distance.abs() > min_distance || next.distance.abs() > min_distance) && line_len >= 2.0)
                    || (min_distance <= 0.0 && line_len > 4.0)
                {
                    let reach = |point: &ExtendedPoint| 3.0_f32.mul_add(boundary_offset, point.distance) as f64 / line_len;
                    let a0 = reach(&curr).clamp(0.0, 1.0);
                    let a1 = (1.0 - reach(&next)).clamp(0.0, 1.0);
                    let t0 = a0.min(a1);
                    let t1 = a0.max(a1);

                    for (t, split) in [(t0, t0 < 1.0), (t1, t1 > 0.0)] {
                        if !split {
                            continue;
                        }
                        let position = point_between(curr.position, next.position, t);
                        let p_dist = unscaled_prev_layer.distance(position);
                        if (p_dist.abs() > min_distance as f64 || min_distance <= 0.0)
                            && distance(position, curr.position) > min_spacing
                            && distance(next.position, position) > min_spacing
                        {
                            new_points.push(extended_point(position, p_dist));
                        }
                    }
                }
            }
            new_points.push(next);
        }
        points = new_points;
    }

    if max_line_length > 0.0 {
        let mut new_points: Vec<ExtendedPoint> = Vec::with_capacity(points.len() * 2);
        for pair in points.windows(2) {
            let (curr, next) = (pair[0], pair[1]);
            new_points.push(curr);
            let d = Vec2d::new(next.position.x - curr.position.x, next.position.y - curr.position.y);
            let len = d.x * d.x + d.y * d.y;
            let t = ((max_line_length * max_line_length) as f64 / len).sqrt();
            let new_point_count = (1.0 / t) as usize;
            for j in 1..new_point_count + 1 {
                let (from, to) = ((-(j as f64)).mul_add(t, 1.0), j as f64 * t);
                let position = Vec2d::new(curr.position.x * from + next.position.x * to, curr.position.y * from + next.position.y * to);
                let p_dist = unscaled_prev_layer.distance(position);
                if distance(position, curr.position) > min_spacing && distance(next.position, position) > min_spacing {
                    new_points.push(extended_point(position, p_dist));
                }
            }
        }
        new_points.push(points[points.len() - 1]);
        points = new_points;
    }
    points
}

/// ExtrusionProcessor.hpp:45-74, 202-271, the end of `estimate_points_properties`: the curvature of the line at each of
/// its points, the largest of three windows. `looped` is whether the first point given to the function is also the last.
pub(crate) fn estimate_curvatures(points: &mut [ExtendedPoint], looped: bool) {
    let count = points.len();
    let get_prev_index = |idx: usize| match idx {
        0 if looped => count - 1,
        0 => 0,
        _ => idx - 1,
    };
    let get_next_index = |idx: usize| match idx + 1 {
        next if next < count => next,
        _ if looped => 0,
        _ => idx,
    };

    let mut accumulated_distance = 0.0_f32;
    let distances_for_curvature: Vec<f32> = (0..count)
        .map(|point_idx| {
            let distance = distance(points[get_prev_index(point_idx)].position, points[point_idx].position) as f32;
            accumulated_distance += distance;
            distance
        })
        .collect();
    if accumulated_distance as f64 <= EPSILON {
        return;
    }

    // `points[from].position + length * (points[to].position - points[from].position).normalized()`
    let towards = |points: &[ExtendedPoint], from: usize, to: usize, length: f64| {
        let (a, b) = (points[from].position, points[to].position);
        let d = Vec2d::new(b.x - a.x, b.y - a.y);
        let z = d.x * d.x + d.y * d.y;
        let n = if z > 0.0 { Vec2d::new(d.x / z.sqrt(), d.y / z.sqrt()) } else { d };
        Vec2d::new(a.x + length * n.x, a.y + length * n.y)
    };

    for window_size in [3.0_f32, 9.0, 16.0] {
        let half_window = window_size as f64 * 0.5;
        for point_idx in 0..count {
            let current = points[point_idx].position;

            let mut back_position = current;
            let mut back_point_index = point_idx;
            let mut dist_backwards = 0.0_f32;
            while (dist_backwards as f64) < half_window && back_point_index != get_prev_index(back_point_index) {
                let prev = get_prev_index(back_point_index);
                let line_dist = distances_for_curvature[prev];
                if (dist_backwards + line_dist) as f64 > half_window {
                    back_position = towards(points, back_point_index, prev, half_window - dist_backwards as f64);
                    dist_backwards = (dist_backwards as f64 + (half_window - dist_backwards as f64 + EPSILON)) as f32;
                } else {
                    dist_backwards += line_dist;
                    back_point_index = prev;
                }
            }

            let mut front_position = current;
            let mut front_point_index = point_idx;
            let mut dist_forwards = 0.0_f32;
            while (dist_forwards as f64) < half_window && front_point_index != get_next_index(front_point_index) {
                let next = get_next_index(front_point_index);
                let line_dist = distances_for_curvature[front_point_index];
                if (dist_forwards + line_dist) as f64 > half_window {
                    front_position = towards(points, front_point_index, next, half_window - dist_forwards as f64);
                    dist_forwards = (dist_forwards as f64 + (half_window - dist_forwards as f64 + EPSILON)) as f32;
                } else {
                    dist_forwards += line_dist;
                    front_point_index = next;
                }
            }

            let v1 = Vec2d::new(current.x - back_position.x, current.y - back_position.y);
            let v2 = Vec2d::new(front_position.x - current.x, front_position.y - current.y);
            let angle = v1.x.mul_add(v2.y, -(v1.y * v2.x)).atan2(v1.x * v2.x + v1.y * v2.y);
            let new_curvature = (angle / window_size as f64) as f32;
            if points[point_idx].curvature.abs() < new_curvature.abs() {
                points[point_idx].curvature = new_curvature;
            }
        }
    }
}

/// ExtrusionProcessor.hpp:276-281
#[derive(Clone, Copy, Debug)]
pub struct ProcessedPoint {
    pub p: Point,
    pub speed: f32,
    pub overlap: f32,
}

/// `AABBTreeLines::LinesDistancer<CurledLine>`
pub struct CurledExtrusions {
    lines: CurledLinesDistancer,
    curled_heights: Vec<f32>,
}

impl Default for CurledExtrusions {
    fn default() -> Self {
        CurledExtrusions::new(&[])
    }
}

impl CurledExtrusions {
    pub fn new(curled_lines: &[(Line, f32)]) -> Self {
        CurledExtrusions {
            lines: CurledLinesDistancer::new(curled_lines.iter().map(|(line, _)| *line).collect()),
            curled_heights: curled_lines.iter().map(|(_, height)| *height).collect(),
        }
    }

    /// ExtrusionProcessor.cpp:68-117: what the curled lines around the middle of a piece of `path` add to its distance.
    /// `len` is the length of the line from `curr` to `next`, which in OrcaSlicer may rise.
    pub fn artificial_distance(&self, curr: Vec2d, next: Vec2d, len: f64, path: &ExtrusionPath) -> f32 {
        let path_width = path.width as f32;
        let dist_limit = 10.0 * path_width as f64;
        let middle = scaled(Vec2d::new(0.5 * (curr.x + next.x), 0.5 * (curr.y + next.y)));
        let mut line_indices = self.lines.all_lines_in_radius(middle, dist_limit / scaling_factor());
        if line_indices.is_empty() {
            return 0.0;
        }
        if len > 2.0 {
            // For long lines, there is a problem with the additional slowdown. If by accident, there is small curled line near the
            // middle of this long line, the whole segment gets unnecessarily slower, and large slowdown is then applied
            let dir = Vec2d::new((next.x - curr.x) / len, (next.y - curr.y) / len);
            let right = Vec2d::new(-dir.y, dir.x);
            let corner = |p: Vec2d, side: f64| scaled(Vec2d::new(p.x + side * (right.x * dist_limit), p.y + side * (right.y * dist_limit)));
            let box_of_influence = Polygon::from_points(vec![corner(curr, 1.0), corner(next, 1.0), corner(next, -1.0), corner(curr, -1.0)]);

            let mut projected_lengths_sum = 0.0;
            for &idx in &line_indices {
                let inside = self.lines.get_line(idx).intersection_ln(std::slice::from_ref(&box_of_influence));
                let Some(last) = inside.last() else { continue };
                let d = unscaled(&Point::new(last.b.x - last.a.x, last.b.y - last.a.y));
                projected_lengths_sum += (dir.x * d.x + dir.y * d.y).abs();
            }
            if projected_lengths_sum < 0.4 * len {
                line_indices.clear();
            }
        }

        let mut artificial_distance_to_curled_lines = 0.0_f32;
        for idx in line_indices {
            let distance_from_curled = (distance_to(self.lines.get_line(idx), middle) * scaling_factor()) as f32;
            let near = 1.0 - (distance_from_curled as f64 / dist_limit);
            // max_curled_height_factor from SupportSpotGenerator
            let curled = self.curled_heights[idx] / (path.height as f32 * 10.0);
            let dist = (path_width as f64 * near * near * curled as f64) as f32;
            artificial_distance_to_curled_lines = artificial_distance_to_curled_lines.max(dist);
        }
        artificial_distance_to_curled_lines
    }
}

/// ExtrusionProcessor.hpp:283-319. Objects are known by their place in `Print::objects()`.
#[derive(Default)]
pub struct ExtrusionQualityEstimator {
    prev_layer_boundaries: HashMap<usize, LinesDistancer>,
    next_layer_boundaries: HashMap<usize, LinesDistancer>,
    prev_curled_extrusions: HashMap<usize, CurledExtrusions>,
    next_curled_extrusions: HashMap<usize, CurledExtrusions>,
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

    pub fn prepare_for_new_layer(&mut self, object_idx: usize, layer: &Layer) {
        let next = LinesDistancer::new(to_unscaled_linesf(&layer.lslices));
        let prev = self.next_layer_boundaries.insert(object_idx, next).unwrap_or_default();
        self.prev_layer_boundaries.insert(object_idx, prev);
        let next = CurledExtrusions::new(&layer.curled_lines);
        let prev = self.next_curled_extrusions.insert(object_idx, next).unwrap_or_default();
        self.prev_curled_extrusions.insert(object_idx, prev);
    }

    /// ExtrusionProcessor.hpp:314-318 and ExtrusionProcessor.cpp:7-162. `speeds` are percents of `ext_perimeter_speed`.
    pub fn estimate_extrusion_quality(
        &self,
        path: &ExtrusionPath,
        overlaps: &[f64],
        speeds: &[f64],
        ext_perimeter_speed: f32,
        original_speed: f32,
        slowdown_for_curled_edges: bool,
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
        // If a meaningful (i.e. needing slowdown) overhang distance was not found, then we shouldn't split the lines
        let mut smallest_distance_with_lower_speed = f32::INFINITY;
        for section in &speed_sections {
            if section.1 <= original_speed && section.0 < smallest_distance_with_lower_speed {
                smallest_distance_with_lower_speed = section.0;
            }
        }
        if smallest_distance_with_lower_speed == f32::INFINITY {
            smallest_distance_with_lower_speed = -1.0;
        }

        let no_boundary = LinesDistancer::default();
        // Orca: Pass to the point properties estimator the smallest ovehang distance that triggers a slowdown (smallest_distance_with_lower_speed)
        let extended_points = estimate_points_properties::<true>(
            &path.polyline.points,
            self.prev_layer_boundaries.get(&self.current_object).unwrap_or(&no_boundary),
            path_width,
            if crate::pin_e8f1aa0!("OVERHANG_SPEED") && smallest_distance_with_lower_speed >= 0.0 { 2.0 } else { -1.0 },
            smallest_distance_with_lower_speed,
        );
        let width_inv = 1.0 / path_width;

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

        let mut processed_points = Vec::with_capacity(extended_points.len());
        for (i, curr) in extended_points.iter().enumerate() {
            let next = extended_points.get(i + 1).unwrap_or(curr);

            let artificial_distance_to_curled_lines = match self.prev_curled_extrusions.get(&self.current_object) {
                Some(curled) if slowdown_for_curled_edges => curled.artificial_distance(curr.position, next.position, distance(next.position, curr.position), path),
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

            processed_points.push(ProcessedPoint { p: scaled(curr.position), speed: extrusion_speed, overlap });
        }
        processed_points
    }
}
