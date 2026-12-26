//! OrcaSlicer's `GCode/WipePathHelpers.cpp`.
//!
//! FIDELITY-NOTE: partial. `offset_wipe_path_toward_support` (WipePathHelpers.cpp:692-918) and what it builds on, the option
//! `wipe_inward`, are not ported: `GCode::extrude_perimeters` refuses a print that asks for them.

use libslic3r::extrusion_entity::ExtrusionPath;
use libslic3r::geometry::{Line, Point};
use libslic3r::libslic3r::scaled_epsilon;
use std::f64::consts::PI;

/// WipePathHelpers.cpp:62-93: the point `target` along the paths, from their start or from their end.
fn sample_path_at_distance(paths: &[ExtrusionPath], forward: bool, target: f64) -> Point {
    let (Some(first), Some(last)) = (paths.first(), paths.last()) else {
        return Point::new(0, 0);
    };

    let mut remaining = target;
    let mut result = if forward { first.first_point() } else { last.last_point() };
    let mut path_indices: Vec<usize> = (0..paths.len()).collect();
    if !forward {
        path_indices.reverse();
    }
    for path_idx in path_indices {
        if remaining <= 0.0 {
            break;
        }
        let points = &paths[path_idx].polyline.points;
        for i in 1..points.len() {
            if remaining <= 0.0 {
                break;
            }
            let (cur, next) = if forward { (points[i - 1], points[i]) } else { (points[points.len() - i], points[points.len() - i - 1]) };
            let segment_length = Line { a: cur, b: next }.length();
            if segment_length < scaled_epsilon() {
                continue;
            }
            if remaining <= segment_length {
                let ratio = remaining / segment_length;
                // one expression of the C++, fused
                let along = |from: i64, to: i64| ratio.mul_add((to - from) as f64, from as f64) as i64;
                return Point::new(along(cur.x, next.x), along(cur.y, next.y));
            }
            remaining -= segment_length;
            result = next;
        }
    }
    result
}

/// WipePathHelpers.cpp:920-960: where the nozzle goes after a loop, inwards from its seam.
pub fn wipe_on_loops_destination(paths: &[ExtrusionPath], nozzle_diam_scaled: f64, is_ccw: bool, is_hole: bool) -> Option<Point> {
    if paths.is_empty() || nozzle_diam_scaled <= 0.0 {
        return None;
    }

    // Orca: clamp sample distance to L/4 so forward/backward samples cannot meet.
    let mut total_length = 0.0;
    for path in paths {
        total_length += path.length();
    }
    let sample_distance = nozzle_diam_scaled.min(total_length * 0.25);

    let mut a = sample_path_at_distance(paths, true, sample_distance);
    let mut b = sample_path_at_distance(paths, false, sample_distance);

    let seam_start = paths[0].first_point();

    // Orca: skip the inward move for degenerate geometry.
    if a == b || a == seam_start || b == seam_start {
        return None;
    }

    let reverse_turn = is_hole == is_ccw;
    if reverse_turn {
        std::mem::swap(&mut a, &mut b);
    }

    let mut angle = seam_start.ccw_angle(&a, &b) / 3.0;

    // Orca: reject degenerate angles near 0 or 2π.
    const ANGLE_EPSILON: f64 = 0.01;
    if angle < ANGLE_EPSILON || angle > 2.0 * PI / 3.0 - ANGLE_EPSILON {
        return None;
    }

    if reverse_turn {
        angle *= -1.0;
    }

    let pt = sample_path_at_distance(paths, true, (0.2 * nozzle_diam_scaled).min(sample_distance));
    Some(pt.rotate_around(angle, seam_start))
}
