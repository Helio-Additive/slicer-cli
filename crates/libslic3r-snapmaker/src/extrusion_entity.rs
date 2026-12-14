//! What Snapmaker Orca's `ExtrusionEntity.cpp` does differently from the shared `libslic3r::extrusion_entity`.

use libslic3r::extrusion_entity::{ExtrusionLoop, ExtrusionLoopRole, ExtrusionLoopSloped, ExtrusionPath, ExtrusionPathSloped, Slope};
use libslic3r::geometry::{Line, Polyline};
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
fn add_slope(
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
    detailed_poly.append_point(poly.first_point());
    for line in poly.lines() {
        handle_line(slope_max_segment_length, &mut detailed_poly, &line);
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
