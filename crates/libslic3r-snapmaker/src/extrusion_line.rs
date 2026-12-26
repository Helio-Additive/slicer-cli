//! Snapmaker Orca's `Arachne/utils/ExtrusionLine.cpp`, the part that differs from Bambu Studio's: `simplify()`
//! also considers the start point of a closed wall, and drops points without giving the neighbours new widths.

use libslic3r::arachne::utils::extrusion_junction::ExtrusionJunction;
use libslic3r::arachne::utils::extrusion_line::ExtrusionLine;
use libslic3r::arachne::wall_tool_paths::SimplifyTolerances;
use libslic3r::{Coord, Line, Point};

use crate::libslic3r::SCALING_FACTOR;

/// `cross2` of two `Vec2d` (Point.hpp:56). The product pair is one expression, so the first one is fused.
fn cross2(v1: (f64, f64), v2: (f64, f64)) -> f64 {
    v1.0.mul_add(v2.1, -(v1.1 * v2.0))
}

/// `Line::intersection_infinite()`, Line.cpp:22-41, with the range check of a 64-bit `coord_t`.
pub fn intersection_infinite(this: &Line, other: &Line) -> Option<Point> {
    let vec = |p: Point| (p.x as f64, p.y as f64);
    let a1 = vec(this.a);
    let v12 = vec(other.a - this.a);
    let v1 = vec(this.b - this.a);
    let v2 = vec(other.b - other.a);
    let denom = cross2(v1, v2);
    if denom.abs() < libslic3r::libslic3r::EPSILON {
        return None;
    }
    let t1 = cross2(v12, v2) / denom;
    let result = (a1.0 + t1 * v1.0, a1.1 + t1 * v1.1);
    let (max, lowest) = (i64::MAX as f64, i64::MIN as f64);
    if result.0 > max || result.0 < lowest || result.1 > max || result.1 < lowest {
        // The intersection has a coordinate that a Point cannot hold: the lines are parallel or nearly so.
        return None;
    }
    Some(Point::new(result.0 as i64, result.1 as i64))
}

/// The `dist_greater` of ExtrusionLine.cpp:152-160.
fn dist_greater(p1: Point, p2: Point, threshold: i64) -> bool {
    let (x, y) = ((p1.x - p2.x).unsigned_abs(), (p1.y - p2.y).unsigned_abs());
    let threshold = threshold as u64;
    if x > threshold || y > threshold {
        // If this condition is true, the distance is definitely greater than the threshold. The squared norm is
        // not needed at all, which avoids a possible overflow.
        return true;
    }
    x.wrapping_mul(x).wrapping_add(y.wrapping_mul(y)) > threshold
}

fn squared_norm(v: Point) -> i64 {
    v.x * v.x + v.y * v.y
}

/// `v.cast<int64_t>().norm()`: the root is taken in double and truncated.
fn norm(v: Point) -> i64 {
    (squared_norm(v) as f64).sqrt() as i64
}

/// `ExtrusionLine::simplify()`, ExtrusionLine.cpp:43-211.
pub fn simplify(
    this: &mut ExtrusionLine,
    smallest_line_segment_squared: Coord,
    allowed_error_distance_squared: Coord,
    maximum_extrusion_area_deviation: Coord,
) {
    let tolerances = SimplifyTolerances {
        smallest_length_squared: (0.025 / SCALING_FACTOR) as i64,
        colinear_height_squared: (0.001 / SCALING_FACTOR) as i64,
        colinear_distance: 0.001 / SCALING_FACTOR,
        intersection_distance_in_double: false,
    };
    simplify_with(this, smallest_line_segment_squared, allowed_error_distance_squared, maximum_extrusion_area_deviation, &tolerances)
}

/// The text of `ExtrusionLine::simplify()` with the three limits OrcaSlicer has changed as arguments.
/// `intersection_distance_in_double` is not read.
pub fn simplify_with(
    this: &mut ExtrusionLine,
    smallest_line_segment_squared: Coord,
    allowed_error_distance_squared: Coord,
    maximum_extrusion_area_deviation: Coord,
    tolerances: &SimplifyTolerances,
) {
    let is_closed = this.is_closed;
    let junctions = &this.junctions;
    let size = junctions.len();
    let min_path_size = if is_closed { 3 } else { 2 };
    if size <= min_path_size {
        return;
    }

    // An open line keeps its first and last junction. A closed one starts and ends in the same point, which is
    // considered last.
    let mut new_junctions: Vec<ExtrusionJunction> = vec![junctions[0]];
    let mut previous = junctions[0];
    // For closed ExtrusionLines the first and last junctions are the same, so use the one before the last.
    let mut previous_previous = if is_closed { junctions[size - 2] } else { junctions[0] };

    // Twice the Shoelace formula for the area of the polygon per line segment.
    let shoelace = |a: Point, b: Point| a.x * b.y - a.y * b.x;
    let initial = junctions[1];
    let mut accumulated_area_removed = shoelace(previous.p, initial.p);

    // For a closed polygon the last point is processed, which is the same as the first point.
    for point_idx in 1..size - usize::from(!is_closed) {
        // For the last point of a closed polygon, use the first point of the new polygon in case it was modified.
        let is_last = point_idx + 1 == size;
        let current = if is_last { new_junctions[0] } else { junctions[point_idx] };

        // Don't simplify closed polygons below 3 junctions.
        if is_closed && new_junctions.len() + (size - point_idx) <= 3 {
            new_junctions.push(current);
            continue;
        }

        // Spill over in case of overflow, unless the [next] vertex will then be equal to [previous].
        let spill_over = is_closed && point_idx + 2 >= size && point_idx + 2 - size < new_junctions.len();
        let next = if spill_over { new_junctions[point_idx + 2 - size] } else { junctions[point_idx + 1] };

        let removed_area_next = shoelace(current.p, next.p);
        // Area between the origin and the short-cutting segment
        let negative_area_closing = shoelace(next.p, previous.p);
        accumulated_area_removed += removed_area_next;

        let length2 = squared_norm(current.p - previous.p);
        if length2 < tolerances.smallest_length_squared {
            // Segments this short are always removed. The width in this case doesn't matter that much.
            continue;
        }

        let area_removed_so_far = accumulated_area_removed + negative_area_closing; // Close the shortcut area polygon
        let base_length_2 = squared_norm(next.p - previous.p);
        if base_length_2 == 0 {
            // Two line segments form a line back and forth with no area.
            continue; // Remove the junction (vertex).
        }
        // The squared height of the triangle formed by the previous, current and next vertices: h^2 = L^2 / b^2,
        // where L is twice the area.
        let height_2 = (area_removed_so_far as f64 * area_removed_so_far as f64 / base_length_2 as f64) as i64;
        let extrusion_area_error = calculate_extrusion_area_deviation_error(&previous, &current, &next);
        if height_2 <= tolerances.colinear_height_squared // Almost exactly colinear (barring rounding errors).
            // Make sure that height_2 is not small because of cancellation of positive and negative areas
            && Line::distance_to_infinite(current.p, previous.p, next.p) <= tolerances.colinear_distance
            // We shouldn't remove middle junctions of colinear segments if the area changed for the C-P segment is
            // exceeding the maximum allowed
            && extrusion_area_error <= maximum_extrusion_area_deviation
        {
            continue; // Remove the current junction (vertex).
        }

        if length2 < smallest_line_segment_squared && height_2 <= allowed_error_distance_squared {
            // Removing the junction (vertex) doesn't introduce too much error.
            let next_length2 = squared_norm(current.p - next.p);
            if next_length2 > 4 * smallest_line_segment_squared {
                // The next line is long. Removing the junction could leave a noticeable artifact, so it moves to the
                // intersection of its two neighbour lines, and the previous point goes.
                let intersection_point = intersection_infinite(
                    &Line::new(previous_previous.p, previous.p),
                    &Line::new(current.p, next.p),
                );
                match intersection_point {
                    Some(intersection_point)
                        if !(Line::distance_to_infinite_squared(intersection_point, previous.p, current.p)
                            > allowed_error_distance_squared as f64)
                            && !dist_greater(intersection_point, previous.p, smallest_line_segment_squared)
                            && !dist_greater(intersection_point, current.p, smallest_line_segment_squared) =>
                    {
                        // New point seems like a valid one.
                        let new_to_add =
                            ExtrusionJunction::new(intersection_point, current.w, current.perimeter_index);
                        // If there was a previous point added, remove it.
                        if !new_junctions.is_empty() {
                            new_junctions.pop();
                            previous = previous_previous;
                        }

                        // The junction (vertex) is replaced by the new one.
                        accumulated_area_removed = removed_area_next;
                        previous_previous = previous;
                        previous = new_to_add;
                        new_junctions.push(new_to_add);
                        continue;
                    }
                    // There is no better spot for it, so it stays.
                    _ => {}
                }
            } else {
                continue; // Remove the junction (vertex).
            }
        }
        // The junction (vertex) isn't removed.
        accumulated_area_removed = removed_area_next;
        previous_previous = previous;
        previous = current;
        new_junctions.push(current);
    }

    if is_closed {
        // The first and last points should be the same for a closed polygon. The last point was processed above, so
        // copy it into the first point.
        let last = new_junctions[new_junctions.len() - 1].p;
        new_junctions[0].p = last;
    } else {
        // Ending junction (vertex) should always exist in the simplified path
        new_junctions.push(junctions[size - 1]);
    }

    this.junctions = new_junctions;
}

/// `ExtrusionLine::calculateExtrusionAreaDeviationError()`, ExtrusionLine.cpp:213-250: how much the extruded area
/// of A-B and B-C changes when B is removed.
fn calculate_extrusion_area_deviation_error(a: &ExtrusionJunction, b: &ExtrusionJunction, c: &ExtrusionJunction) -> i64 {
    let ab_length = norm(b.p - a.p);
    let bc_length = norm(c.p - b.p);
    let width_diff = (b.w - a.w).abs().max((c.w - b.w).abs());
    if width_diff > 1 {
        // Adjust the width only if there is a difference, or else the rounding errors may produce the wrong
        // weighted average value.
        let ab_weight = (a.w + b.w) / 2;
        let bc_weight = (b.w + c.w) / 2;
        let weighted_average_width = (ab_length * ab_weight + bc_length * bc_weight) / (ab_length + bc_length);
        let ac_length = norm(c.p - a.p);
        ((ab_weight * ab_length + bc_weight * bc_length) - (weighted_average_width * ac_length)).abs()
    } else if ab_length > bc_length {
        // If the width difference is very small, then select the width of the segment that is longer
        width_diff * bc_length
    } else {
        width_diff * ab_length
    }
}
