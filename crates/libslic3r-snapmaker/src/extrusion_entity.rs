//! What Snapmaker Orca's `ExtrusionEntity.cpp` does differently from the shared `libslic3r::extrusion_entity`.

use libslic3r::extrusion_entity::{ClosestPathPoint, ExtrusionLoop, ExtrusionLoopRole, ExtrusionLoopSloped, ExtrusionPath, ExtrusionPathSloped, Slope};
use libslic3r::geometry::{Line, Point, Polyline};
use libslic3r::libslic3r::{lerp, scaling_factor};

/// ExtrusionEntity.cpp:434-525 `ExtrusionLoopSloped::ExtrusionLoopSloped(ExtrusionPaths&, double, double, double, double,
/// ExtrusionLoopRole)`. Bambu Studio's rounds a rest of the slope below `EPSILON` to zero.
pub fn extrusion_loop_sloped(
    original_paths: &[ExtrusionPath],
    seam_gap: f64,
    slope_min_length: f64,
    slope_max_segment_length: f64,
    start_slope_ratio: f64,
    role: ExtrusionLoopRole,
) -> ExtrusionLoopSloped {
    let mut this = ExtrusionLoopSloped { base: ExtrusionLoop::new(Vec::new(), role), starts: Vec::new(), ends: Vec::new(), target_speed: 0.0 };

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
            path.polyline.split_at_length(remaining_length / scaling_factor(), &mut slope_path, &mut flat_path);

            add_slope(&mut this, path, &slope_path, start_ratio, 1.0, slope_max_segment_length, seam_gap);
            start_ratio = 1.0;

            this.base.paths.push(ExtrusionPath::from_polyline_and(flat_path, path));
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

/// ExtrusionEntity.cpp:443-488, the function `add_slop` of the constructor.
pub fn add_slope(
    this: &mut ExtrusionLoopSloped,
    path: &ExtrusionPath,
    poly: &Polyline,
    ratio_begin: f64,
    mut ratio_end: f64,
    slope_max_segment_length: f64,
    seam_gap: f64,
) {
    if poly.empty() {
        return;
    }

    // Ensure `slope_max_segment_length`
    let mut detailed_poly = Polyline::new();
    if poly.has_heights() {
        // OrcaSlicer's paths that follow the surface
        detailed_poly.append_point3(poly.first_point(), poly.height(0));
        for idx in 1..poly.len() {
            let (a, b) = ((poly.points[idx - 1], poly.height(idx - 1)), (poly.points[idx], poly.height(idx)));
            handle_line3(slope_max_segment_length, &mut detailed_poly, a, b);
        }
    } else {
        detailed_poly.append_point(poly.first_point());
        for line in poly.lines() {
            handle_line(slope_max_segment_length, &mut detailed_poly, &line);
        }
    }

    let slope = |z_ratio: f64, e_ratio: f64| Slope { z_ratio, e_ratio, speed_record: 0.0 };
    this.starts.push(ExtrusionPathSloped::new(detailed_poly.clone(), path, slope(ratio_begin, ratio_begin), slope(ratio_end, ratio_end)));

    // `is_approx(ratio_end, 1.)`
    if (ratio_end - 1.0).abs() < libslic3r::libslic3r::EPSILON && seam_gap > 0.0 {
        // Remove the segments that has no extrusion
        let seg_length = detailed_poly.length();
        if seg_length > seam_gap {
            // Split the segment and remove the last `seam_gap` bit
            let orig = detailed_poly;
            detailed_poly = Polyline::new();
            let mut tmp = Polyline::new();
            orig.split_at_length(seg_length - seam_gap, &mut detailed_poly, &mut tmp);

            ratio_end = lerp(&ratio_begin, &ratio_end, (seg_length - seam_gap) / seg_length);
        } else {
            // Remove the entire segment
            detailed_poly.clear();
        }
    }
    if !detailed_poly.empty() {
        this.ends.push(ExtrusionPathSloped::new(detailed_poly, path, slope(1.0, 1.0 - ratio_begin), slope(1.0, 1.0 - ratio_end)));
    }
}

/// Recursively split the line into half until no longer than `slope_max_segment_length`
fn handle_line(slope_max_segment_length: f64, detailed_poly: &mut Polyline, line: &Line) {
    if line.length() <= slope_max_segment_length {
        detailed_poly.append_point(line.b);
    } else {
        // Then process left half
        handle_line(slope_max_segment_length, detailed_poly, &Line { a: line.a, b: line.midpoint() });
        // Then process right half
        handle_line(slope_max_segment_length, detailed_poly, &Line { a: line.midpoint(), b: line.b });
    }
}

/// `handle_line` of a line in three dimensions, OrcaSlicer's `Line3`
fn handle_line3(slope_max_segment_length: f64, detailed_poly: &mut Polyline, a: (Point, i64), b: (Point, i64)) {
    let (x, y, z) = ((a.0.x - b.0.x) as f64, (a.0.y - b.0.y) as f64, (a.1 - b.1) as f64);
    if (x * x + y * y + z * z).sqrt() <= slope_max_segment_length {
        detailed_poly.append_point3(b.0, b.1);
    } else {
        let midpoint = (Point::new((a.0.x + b.0.x) / 2, (a.0.y + b.0.y) / 2), (a.1 + b.1) / 2);
        handle_line3(slope_max_segment_length, detailed_poly, a, midpoint);
        handle_line3(slope_max_segment_length, detailed_poly, midpoint, b);
    }
}

/// Point.cpp:104-127 `Point Point::projection_onto(const Line &line) const`. The shared one has the 32 bit coordinates of
/// Bambu Studio, and a corner that turns back on itself makes `SeamPlacer::place_seam` ask for a point far outside of them.
fn projection_onto(this: &Point, line: &Line) -> Point {
    let (a, b) = (line.a, line.b);
    if a == b {
        return a;
    }
    let diff = |a: i64, b: i64| a.wrapping_sub(b) as f64;
    let (lx, ly) = (diff(b.x, a.x), diff(b.y, a.y));
    let (bx, by) = (diff(b.x, this.x), diff(b.y, this.y));
    let theta = bx.mul_add(lx, by * ly) / (lx * lx + ly * ly);
    if (0.0..=1.0).contains(&theta) {
        let affine = |a: i64, b: i64| (theta * a as f64 + (1.0 - theta) * b as f64) as i64;
        return Point::new(affine(a.x, b.x), affine(a.y, b.y));
    }
    // Else pick closest endpoint.
    if squared_distance(&a, this) < squared_distance(&b, this) {
        a
    } else {
        b
    }
}

/// `(a - b).cast<double>().squaredNorm()`
fn squared_distance(a: &Point, b: &Point) -> f64 {
    let (dx, dy) = (a.x.wrapping_sub(b.x) as f64, a.y.wrapping_sub(b.y) as f64);
    dx * dx + dy * dy
}

/// ExtrusionEntity.cpp:213-240 `ExtrusionLoop::get_closest_path_and_point(const Point &point, bool prefer_non_overhang)`
/// without the preference, with `foot_pt` (Polyline.cpp:593-613) of each path.
pub fn get_closest_path_and_point(this: &ExtrusionLoop, point: &Point) -> ClosestPathPoint {
    let mut out = ClosestPathPoint { path_idx: 0, segment_idx: 0, foot_pt: Point::new(0, 0) };
    let mut min2 = f64::MAX;
    for (path_idx, path) in this.paths.iter().enumerate() {
        for (segment_idx, segment) in path.polyline.points().windows(2).enumerate() {
            let foot_pt = projection_onto(point, &Line::new(segment[0], segment[1]));
            let d2 = squared_distance(&foot_pt, point);
            if d2 < min2 {
                min2 = d2;
                out = ClosestPathPoint { path_idx, segment_idx, foot_pt };
            }
        }
    }
    out
}
