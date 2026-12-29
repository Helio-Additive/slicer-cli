//! OrcaSlicer's `ExtrusionEntity.cpp`: the scarf joint of a loop, where it differs from Snapmaker Orca's.

use libslic3r::extrusion_entity::{ExtrusionLoop, ExtrusionLoopRole, ExtrusionLoopSloped, ExtrusionPath};
use libslic3r::geometry::Polyline;
use libslic3r::libslic3r::{lerp, scaled_epsilon, scaling_factor};
use libslic3r_snapmaker::extrusion_entity::add_slope;

/// ExtrusionEntity.cpp:445. An eighth of a common line width: the path moves by less than that where a vertex is dropped.
fn seam_path_tolerance() -> f64 {
    0.05 / scaling_factor()
}

/// ExtrusionEntity.cpp:439-486. The seam is inserted into the loop unless a vertex lies within the G-code resolution of it, so a
/// loop can begin and end with a segment of a few micrometres. A plain loop stops there anyway; a scarf extrudes through both
/// ends, and the planner nearly halts on a block that short. Drop the vertex next to the seam point instead, so the loop still
/// starts and ends at the seam. A trimmed path loses its arc fitting; its geometry is unchanged, it just prints as line segments.
fn trim_seam_ends(paths: &mut Vec<ExtrusionPath>, tolerance: f64) {
    let shorter = |polyline: &Polyline, idx: usize| polyline.segment_length3(idx) < tolerance;

    while !paths.is_empty() {
        let count = paths.len();
        let polyline = &mut paths[0].polyline;
        if polyline.len() < 2 || !shorter(polyline, 0) {
            break;
        }
        if polyline.len() > 2 {
            polyline.remove_point(1);
        } else if count > 1 {
            let seam = (polyline.points[0], polyline.height(0));
            paths.remove(0);
            paths[0].polyline.set_point3(0, seam);
        } else {
            break;
        }
        paths[0].polyline.fitting_result.clear();
    }

    while !paths.is_empty() {
        let last = paths.len() - 1;
        let polyline = &mut paths[last].polyline;
        let size = polyline.len();
        if size < 2 || !shorter(polyline, size - 2) {
            break;
        }
        if size > 2 {
            polyline.remove_point(size - 2);
        } else if last > 0 {
            let seam = (polyline.points[size - 1], polyline.height(size - 1));
            paths.pop();
            let previous = &mut paths[last - 1].polyline;
            previous.set_point3(previous.len() - 1, seam);
        } else {
            break;
        }
        paths.last_mut().expect("a path is left").polyline.fitting_result.clear();
    }
}

/// ExtrusionEntity.cpp:488-526. Split `polyline` where the scarf ramp ends. A remainder shorter than half a slope step before
/// the next vertex would be a flat stub that makes the motion planner slow down at the end of the ramp. Where that vertex lies
/// within `seam_path_tolerance` of the straight line from the exact ramp end to the vertex after it, the flat path skips it: the
/// ramp keeps its exact length, so it ends at the same place on every layer however the loop's vertices fall there. At a corner,
/// or when the vertex ends the path, the ramp is extended to the vertex instead.
fn split_at_slope_end(polyline: &Polyline, length: f64, slope_max_segment_length: f64, slope: &mut Polyline, flat: &mut Polyline) {
    let snap_distance = (0.5 * slope_max_segment_length).min(1.0 / scaling_factor());
    let mut acc_length = 0.0;
    for (line_idx, line) in polyline.lines().into_iter().enumerate() {
        let line_length = polyline.segment_length3(line_idx);
        let end_length = acc_length + line_length;
        if end_length >= length {
            if end_length - length < snap_distance {
                let after = line_idx + 2;
                if length >= scaled_epsilon() && after < polyline.size() {
                    // Distance of the skipped vertex from the chord, in 3D so that a Z contour is kept too.
                    let ratio = (length - acc_length) / line_length;
                    let (z_a, z_b) = (polyline.height(line_idx), polyline.height(line_idx + 1));
                    let a = [lerp_coord(line.a.x, line.b.x, ratio), lerp_coord(line.a.y, line.b.y, ratio), lerp_coord(z_a, z_b, ratio)];
                    let b = [polyline.points[after].x as f64, polyline.points[after].y as f64, polyline.height(after) as f64];
                    let p = [line.b.x as f64, line.b.y as f64, z_b as f64];
                    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                    let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
                    let dot = |v: [f64; 3], w: [f64; 3]| v[0] * w[0] + v[1] * w[1] + v[2] * w[2];
                    let t = if dot(ab, ab) > 0.0 { (dot(ap, ab) / dot(ab, ab)).clamp(0.0, 1.0) } else { 0.0 };
                    let off = [ap[0] - t * ab[0], ap[1] - t * ab[1], ap[2] - t * ab[2]];
                    if dot(off, off).sqrt() <= seam_path_tolerance() {
                        let mut rest = Polyline::new();
                        polyline.split_at_length(length, slope, &mut rest);
                        polyline.split_at_index(after, &mut rest, flat);
                        if slope.has_heights() {
                            flat.append_before3(slope.last_point(), slope.height(slope.len() - 1));
                        } else {
                            flat.append_before(slope.last_point());
                        }
                        return;
                    }
                }
                polyline.split_at_index(line_idx + 1, slope, flat);
                return;
            }
            break;
        }
        acc_length = end_length;
    }
    polyline.split_at_length(length, slope, flat);
}

/// Point.hpp `lerp(const Point3 &a, const Point3 &b, double t)`, one coordinate of it: `((1. - t) * a + t * b)` cast to coord_t.
fn lerp_coord(a: i64, b: i64, t: f64) -> f64 {
    ((1.0 - t) * a as f64 + t * b as f64) as i64 as f64
}

/// ExtrusionEntity.cpp:528-619, the constructor of `ExtrusionLoopSloped`.
pub fn extrusion_loop_sloped(
    original_paths: &mut Vec<ExtrusionPath>,
    seam_gap: f64,
    mut slope_min_length: f64,
    slope_max_segment_length: f64,
    start_slope_ratio: f64,
    role: ExtrusionLoopRole,
) -> ExtrusionLoopSloped {
    let mut this = ExtrusionLoopSloped { base: ExtrusionLoop::new(Vec::new(), role), starts: Vec::new(), ends: Vec::new(), target_speed: 0.0 };

    trim_seam_ends(original_paths, seam_path_tolerance());
    // The caller measured the loop before the trim; a scarf that covers the whole loop must still end at 1.
    let mut trimmed_length = 0.0;
    for path in original_paths.iter() {
        trimmed_length = path.length().mul_add(scaling_factor(), trimmed_length); // the C++ compiles the sum fused
    }
    slope_min_length = slope_min_length.min(trimmed_length);

    let mut remaining_length = slope_min_length;

    let mut path_idx = 0;
    let mut start_ratio = start_slope_ratio;
    while path_idx < original_paths.len() && remaining_length > 0.0 {
        let path = &original_paths[path_idx];
        let path_len = path.length() * scaling_factor();
        if path_len > remaining_length {
            // Split current path into slope and non-slope part
            let mut slope_path = Polyline::new();
            let mut flat_path = Polyline::new();
            split_at_slope_end(&path.polyline, remaining_length / scaling_factor(), slope_max_segment_length, &mut slope_path, &mut flat_path);

            add_slope(&mut this, path, &slope_path, start_ratio, 1.0, slope_max_segment_length, seam_gap);
            start_ratio = 1.0;

            if flat_path.size() > 1 {
                this.base.paths.push(ExtrusionPath::from_polyline_and(flat_path, path));
            }
            remaining_length = 0.0;
        } else {
            remaining_length -= path_len;
            let end_ratio = lerp(&1.0, &start_slope_ratio, remaining_length / slope_min_length);
            add_slope(&mut this, path, &path.polyline, start_ratio, end_ratio, slope_max_segment_length, seam_gap);
            start_ratio = end_ratio;
        }
        path_idx += 1;
    }

    // Put remaining flat paths
    this.base.paths.extend_from_slice(&original_paths[path_idx..]);
    this
}
