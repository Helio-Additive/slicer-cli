//! OrcaSlicer's `GCode/ExtrusionProcessor.hpp`: the speed of the parts of a wall that hang over the layer below.

use libslic3r_snapmaker::aabb_tree_lines::{Linef, LinesDistancer};
use libslic3r::extrusion_entity::ExtrusionPath;
use libslic3r::geometry::{ExPolygon, Point, Vec2d};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::scaling_factor;
use libslic3r::libslic3r::EPSILON;
use std::collections::HashMap;

/// ExtrusionProcessor.hpp:30-35. FIDELITY-NOTE: the C++ also keeps the curvature of the line at the point, which
/// `estimate_extrusion_quality` does not read.
#[derive(Clone, Copy, Debug)]
struct ExtendedPoint {
    position: Vec2d,
    distance: f32,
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

/// ExtrusionProcessor.hpp:37-274 `estimate_points_properties<true, true, true, true>`, without a maximal line length.
fn estimate_points_properties(input_points: &[Point], unscaled_prev_layer: &LinesDistancer, flow_width: f32, min_distance: f32) -> Vec<ExtendedPoint> {
    // ORCA:
    // minimum spacing threshold for any newly generated points
    // Setting the minimum spacing to be 25% of the flow width ensures the points are spaced far enough apart
    // to avoid micro stutters while the movement of the print head is still fine-grained enough to maintain
    // print quality.
    let min_spacing = flow_width as f64 * 0.25;

    if input_points.is_empty() {
        return Vec::new();
    }
    let boundary_offset = (0.5 * flow_width as f64) as f32;
    let distance_from_lines = |position: Vec2d| unscaled_prev_layer.distance_from_lines::<true>(position);
    let extended_point = |position: Vec2d| ExtendedPoint { position, distance: (distance_from_lines(position) + boundary_offset as f64) as f32 };

    let mut points: Vec<ExtendedPoint> = Vec::with_capacity(input_points.len() * 3 / 2);
    points.push(extended_point(unscaled(&input_points[0])));
    for input_point in &input_points[1..] {
        let next_point = extended_point(unscaled(input_point));

        // Intersection handling
        let prev_point = points[points.len() - 1];
        let over = |point: &ExtendedPoint| point.distance as f64 > boundary_offset as f64 + EPSILON;
        if over(&prev_point) != over(&next_point) {
            for position in unscaled_prev_layer.sorted_intersections_with_line(&Linef { a: prev_point.position, b: next_point.position }) {
                // ORCA: Filter out points that are introduced at intersections if their distance from the previous or next point is not meaningful
                if distance(position, prev_point.position) > min_spacing && distance(next_point.position, position) > min_spacing {
                    points.push(ExtendedPoint { position, distance: boundary_offset });
                }
            }
        }
        points.push(next_point);
    }

    // Segmentation handling
    let mut new_points: Vec<ExtendedPoint> = Vec::with_capacity(points.len() * 2);
    new_points.push(points[0]);
    for pair in points.windows(2) {
        let (curr, next) = (pair[0], pair[1]);
        let near_boundary = |point: &ExtendedPoint| point.distance > -boundary_offset && point.distance < boundary_offset + 2.0;

        if near_boundary(&curr) || near_boundary(&next) {
            let line_len = distance(next.position, curr.position);

            // ORCA: Segment path to smaller lines by adding additional points only if the path has an overhang that
            // will trigger a slowdown and the path is also reasonably large, i.e. 2mm in length or more
            // If there is no overhang in the start/end point, dont segment it.
            // Ignore this check if the control of segmentation for overhangs is disabled (min_distance=-1)
            if (min_distance > 0.0 && (curr.distance.abs() > min_distance || next.distance.abs() > min_distance) && line_len >= 2.0)
                || (min_distance <= 0.0 && line_len > 4.0)
            {
                // `distance + 3 * boundary_offset` is one fused operation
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
                    let p_dist = distance_from_lines(position);
                    // ORCA: only create a new point in the path if the new point overhang distance will be used to generate a speed change
                    // or if this option is disabled (min_distance<=0)
                    // ORCA: also filter out points that are introduced to the start or the end of the path when their distance from
                    // that point is not meaningful
                    if (p_dist.abs() > min_distance as f64 || min_distance <= 0.0)
                        && distance(position, curr.position) > min_spacing
                        && distance(next.position, position) > min_spacing
                    {
                        new_points.push(ExtendedPoint { position, distance: (p_dist + boundary_offset as f64) as f32 });
                    }
                }
            }
        }
        new_points.push(next);
    }
    new_points
}

/// ExtrusionProcessor.hpp:276-281
#[derive(Clone, Copy, Debug)]
pub struct ProcessedPoint {
    pub p: Point,
    pub speed: f32,
    pub overlap: f32,
}

/// ExtrusionProcessor.hpp:283-461. Objects are known by their place in `Print::objects()`.
#[derive(Default)]
pub struct ExtrusionQualityEstimator {
    prev_layer_boundaries: HashMap<usize, LinesDistancer>,
    next_layer_boundaries: HashMap<usize, LinesDistancer>,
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
    }

    /// ExtrusionProcessor.hpp:314-460. `speeds` are percents of `ext_perimeter_speed`.
    ///
    /// FIDELITY-NOTE: the shared layer has no curled lines (`Layer::curled_lines`), so `slowdown_for_curled_edges` adds
    /// no distance; the export refuses a print that asks for it.
    pub fn estimate_extrusion_quality(
        &self,
        path: &ExtrusionPath,
        overlaps: &[f64],
        speeds: &[f64],
        ext_perimeter_speed: f32,
        original_speed: f32,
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
        let extended_points = estimate_points_properties(
            &path.polyline.points,
            self.prev_layer_boundaries.get(&self.current_object).unwrap_or(&no_boundary),
            path_width,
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
            let mut extrusion_speed = calculate_speed(curr.distance).min(calculate_speed(next.distance));
            // ORCA: Clamp resulting speed to lowest of calculated speed based on the overhang values and the current speed
            // Fixes bug where resulting overhang speed is higher than the current speed due to (for example) volumetric flow limits.
            extrusion_speed = extrusion_speed.min(original_speed);

            let overlap_of = |point: &ExtendedPoint| (-point.distance).mul_add(width_inv, 1.0);
            let overlap = overlap_of(curr).min(overlap_of(next));

            processed_points.push(ProcessedPoint { p: scaled(curr.position), speed: extrusion_speed, overlap });
        }
        processed_points
    }
}
