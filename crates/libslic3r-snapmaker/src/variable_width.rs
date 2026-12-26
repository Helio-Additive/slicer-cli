//! VariableWidth.cpp. `thick_polyline_to_multi_path` is the shared function: Bambu Studio's takes an overhang degree
//! beside the same body, and Snapmaker Orca's paths have none.

use crate::libslic3r::{scale_, scaled_epsilon};
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole};
use libslic3r::flow::Flow;
use libslic3r::geometry::{BoundingBox, Point, ThickLine, ThickPolyline, ThickPolylines};
use libslic3r::variable_width::{spacing_to_width_scaled, ExtrusionPaths};

/// `(a - b).cast<double>().squaredNorm()`
fn squared_norm(a: Point, b: Point) -> f64 {
    let dx = (a.x - b.x) as f64;
    let dy = (a.y - b.y) as f64;
    dx * dx + dy * dy
}

/// MultiPoint.hpp `length(const Points &pts)`
fn length(pts: &[Point]) -> f64 {
    let mut total = 0.;
    for w in pts.windows(2) {
        total += squared_norm(w[1], w[0]).sqrt();
    }
    total
}

/// MultiPoint.hpp:150-155 `area(const Points &polygon)`: twice the area, with the sign of the orientation.
fn area(polygon: &[Point]) -> f64 {
    let mut area = 0.;
    let mut j = polygon.len().wrapping_sub(1);
    for i in 0..polygon.len() {
        area = ((polygon[i].x + polygon[j].x) as f64).mul_add((polygon[i].y - polygon[j].y) as f64, area);
        j = i;
    }
    area
}

/// VariableWidth.cpp:7-13 `static Points closed_loop_points(const ThickPolyline& thick_polyline)`
fn closed_loop_points(thick_polyline: &ThickPolyline) -> Vec<Point> {
    let mut points = thick_polyline.points.clone();
    if points.len() > 1 && points.first() == points.last() {
        points.pop();
    }
    points
}

/// VariableWidth.cpp:15-39 `static bool points_match_cyclic(const Points& lhs, const Points& rhs, const coord_t
/// point_tolerance, const bool reversed)`
fn points_match_cyclic(lhs: &[Point], rhs: &[Point], point_tolerance: i64, reversed: bool) -> bool {
    if lhs.len() != rhs.len() || lhs.is_empty() {
        return false;
    }

    let tolerance_sq = point_tolerance as f64 * point_tolerance as f64;
    for start in 0..rhs.len() {
        if squared_norm(lhs[0], rhs[start]) > tolerance_sq {
            continue;
        }

        let matches = (0..lhs.len()).all(|i| {
            let rhs_idx = if reversed { (start + rhs.len() - i) % rhs.len() } else { (start + i) % rhs.len() };
            squared_norm(lhs[i], rhs[rhs_idx]) <= tolerance_sq
        });

        if matches {
            return true;
        }
    }

    false
}

/// VariableWidth.cpp:41-73 `static bool are_near_duplicate_closed_gap_fill_loops(const ThickPolyline& lhs, const
/// ThickPolyline& rhs)`
fn are_near_duplicate_closed_gap_fill_loops(lhs: &ThickPolyline, rhs: &ThickPolyline) -> bool {
    if !lhs.is_closed() || !rhs.is_closed() {
        return false;
    }

    let lhs_points = closed_loop_points(lhs);
    let rhs_points = closed_loop_points(rhs);
    if lhs_points.len() < 3 || lhs_points.len() != rhs_points.len() {
        return false;
    }

    let bbox_tolerance = scale_(0.05) as i64;
    let point_tolerance = scale_(0.05) as i64;
    let length_tolerance = scale_(0.20);

    let lhs_bbox = BoundingBox::from_points(&lhs_points);
    let rhs_bbox = BoundingBox::from_points(&rhs_points);

    if (lhs_bbox.min.x - rhs_bbox.min.x).abs() > bbox_tolerance
        || (lhs_bbox.min.y - rhs_bbox.min.y).abs() > bbox_tolerance
        || (lhs_bbox.max.x - rhs_bbox.max.x).abs() > bbox_tolerance
        || (lhs_bbox.max.y - rhs_bbox.max.y).abs() > bbox_tolerance
    {
        return false;
    }

    if (length(&lhs_points) - length(&rhs_points)).abs() > length_tolerance {
        return false;
    }

    let area_tolerance = scale_(0.05) * length(&lhs_points).max(length(&rhs_points));
    if (area(&lhs_points).abs() - area(&rhs_points).abs()).abs() > area_tolerance {
        return false;
    }

    points_match_cyclic(&lhs_points, &rhs_points, point_tolerance, false) || points_match_cyclic(&lhs_points, &rhs_points, point_tolerance, true)
}

/// `path.mm3_per_mm = new_flow.mm3_per_mm(); path.width = new_flow.width(); path.height = new_flow.height();` with
/// `new_flow = flow.with_width(unscale<float>(w) + flow.height() * float(1. - 0.25 * PI))`.
fn set_flow_of_width(path: &mut ExtrusionPath, flow: &Flow, w: f64) {
    let new_flow = flow.with_width(spacing_to_width_scaled(w, flow.height())).expect("Flow::with_width()");
    set_flow(path, &new_flow);
}

fn set_flow(path: &mut ExtrusionPath, flow: &Flow) {
    path.mm3_per_mm = flow.mm3_per_mm().expect("Flow::mm3_per_mm()");
    path.width = flow.width();
    path.height = flow.height();
}

/// VariableWidth.cpp:75-115 `static ExtrusionPaths closed_gap_fill_loop_to_extrusion_paths(const ThickPolyline&
/// thick_polyline, ExtrusionRole role, const Flow& flow)`
fn closed_gap_fill_loop_to_extrusion_paths(thick_polyline: &ThickPolyline, role: ExtrusionRole, flow: &Flow) -> ExtrusionPaths {
    let mut paths = ExtrusionPaths::new();
    if !thick_polyline.is_closed() {
        return paths;
    }

    let lines = thick_polyline.thicklines();
    if lines.is_empty() {
        return paths;
    }

    let mut total_length = 0.0;
    let mut weighted_width_sum = 0.0;
    for line in &lines {
        let line_len = line.length();
        if line_len < scaled_epsilon() {
            continue;
        }

        total_length += line_len;
        weighted_width_sum = (line_len * 0.5).mul_add(line.a_width + line.b_width, weighted_width_sum);
    }

    if total_length <= scaled_epsilon() {
        return paths;
    }

    let mut path = ExtrusionPath::new(role);
    path.polyline.points = thick_polyline.points.clone();
    if !path.polyline.is_valid() {
        return paths;
    }

    let average_width = weighted_width_sum / total_length;
    if role == ExtrusionRole::OverhangPerimeter && flow.is_bridge() {
        set_flow(&mut path, flow);
    } else {
        set_flow_of_width(&mut path, flow, average_width);
    }
    paths.push(path);
    paths
}

/// `Polyline::append(const Point &point)` (Polyline.hpp:61-67): a point equal to the last one is not appended.
fn append(path: &mut ExtrusionPath, point: Point) {
    if path.polyline.points.last() != Some(&point) {
        path.polyline.points.push(point);
    }
}

/// VariableWidth.cpp:212-330 `static ExtrusionPaths thick_polyline_to_extrusion_paths_2(const ThickPolyline&
/// thick_polyline, ExtrusionRole role, const Flow& flow, const float tolerance)`: BBS: new function to filter width to
/// avoid too fragmented segments. The last path takes the width at the start of every segment (`a_width`) alone.
pub fn thick_polyline_to_extrusion_paths_2(thick_polyline: &ThickPolyline, role: ExtrusionRole, flow: &Flow, tolerance: f32) -> ExtrusionPaths {
    let tolerance = tolerance as f64;
    let mut paths = ExtrusionPaths::new();
    let mut lines: Vec<ThickLine> = thick_polyline.thicklines();

    let mut start_index = 0usize;
    let mut max_width = 0.;
    let mut min_width = 0.;

    let mut i = 0usize;
    while i < lines.len() {
        let line = lines[i].clone();

        if i == 0 {
            max_width = line.a_width;
            min_width = line.a_width;
        }

        let line_len = line.length();
        if line_len < scaled_epsilon() {
            i += 1;
            continue;
        }

        let mut thickness_delta = f64::max((max_width - line.b_width).abs(), (min_width - line.b_width).abs());
        //BBS: has large difference in width
        if thickness_delta > tolerance {
            //BBS: 1 generate path from start_index to i(not included)
            if start_index != i {
                let mut path = ExtrusionPath::new(role);
                let mut length = lines[start_index].length();
                let mut sum = lines[start_index].length() * 0.5 * (lines[start_index].a_width + lines[start_index].b_width);
                append(&mut path, lines[start_index].a);
                for idx in start_index + 1..i {
                    length += lines[idx].length();
                    sum = (lines[idx].length() * 0.5).mul_add(lines[idx].a_width + lines[idx].b_width, sum);
                    append(&mut path, lines[idx].a);
                }
                append(&mut path, lines[i].a);
                if length > scaled_epsilon() {
                    set_flow_of_width(&mut path, flow, sum / length);
                    paths.push(path);
                }
            }

            start_index = i;
            max_width = line.a_width;
            min_width = line.a_width;

            //BBS: 2 handle the i-th segment
            thickness_delta = (line.a_width - line.b_width).abs();
            if thickness_delta > tolerance {
                let segments = (thickness_delta / tolerance).ceil() as u32 as usize;
                let seg_len = line_len / segments as f64;
                let mut pp: Vec<Point> = Vec::with_capacity(segments + 1);
                let mut width: Vec<f64> = Vec::with_capacity(segments * 2);
                pp.push(line.a);
                width.push(line.a_width);
                let direction = ((line.b.x - line.a.x) as f64, (line.b.y - line.a.y) as f64);
                let norm = (direction.0 * direction.0 + direction.1 * direction.1).sqrt();
                for j in 1..segments {
                    let along = j as f64 * seg_len;
                    pp.push(Point::new((line.a.x as f64 + direction.0 / norm * along) as i64, (line.a.y as f64 + direction.1 / norm * along) as i64));

                    let w = line.a_width + along * (line.b_width - line.a_width) / line_len;
                    width.push(w);
                    width.push(w);
                }
                pp.push(line.b);
                width.push(line.b_width);

                // delete this line and insert new ones
                lines.splice(i..i + 1, (0..segments).map(|j| ThickLine::new(pp[j], pp[j + 1], width[2 * j], width[2 * j + 1])));
                // `--i; continue;`: the first inserted line is looked at next.
                continue;
            }
        } else {
            //BBS: just update the max and min width and continue
            max_width = f64::max(max_width, f64::max(line.a_width, line.b_width));
            min_width = f64::min(min_width, f64::min(line.a_width, line.b_width));
        }
        i += 1;
    }
    //BBS: handle the remaining segment
    let final_size = lines.len();
    if start_index < final_size {
        let mut path = ExtrusionPath::new(role);
        let mut length = lines[start_index].length();
        let mut sum = lines[start_index].length() * lines[start_index].a_width;
        append(&mut path, lines[start_index].a);
        for line in &lines[start_index + 1..final_size] {
            length += line.length();
            sum = line.length().mul_add(line.a_width, sum);
            append(&mut path, line.a);
        }
        append(&mut path, lines[final_size - 1].b);
        if length > scaled_epsilon() {
            set_flow_of_width(&mut path, flow, sum / length);
            paths.push(path);
        }
    }

    paths
}

/// VariableWidth.cpp:332-380 `void variable_width(const ThickPolylines& polylines, ExtrusionRole role, const Flow& flow,
/// std::vector<ExtrusionEntity*>& out)`
pub fn variable_width(polylines: &ThickPolylines, role: ExtrusionRole, flow: &Flow, out: &mut Vec<ExtrusionEntityType>) {
    // This value determines granularity of adaptive width, as G-code does not allow
    // variable extrusion within a single move; this value shall only affect the amount
    // of segments, and any pruning shall be performed before we apply this tolerance.
    let tolerance = scale_(0.05) as f32;
    let mut source_polylines: Vec<&ThickPolyline> = Vec::with_capacity(polylines.len());

    for polyline in polylines {
        let is_duplicate = role == ExtrusionRole::GapFill
            && polylines.len() > 1
            && source_polylines.iter().any(|kept| are_near_duplicate_closed_gap_fill_loops(polyline, kept));
        if !is_duplicate {
            source_polylines.push(polyline);
        }
    }

    for p in source_polylines {
        let mut paths = ExtrusionPaths::new();
        if role == ExtrusionRole::GapFill && p.is_closed() {
            paths = closed_gap_fill_loop_to_extrusion_paths(p, role, flow);
        }
        if paths.is_empty() {
            paths = thick_polyline_to_extrusion_paths_2(p, role, flow, tolerance);
        }
        // Append paths to collection.
        if !paths.is_empty() {
            if paths[0].first_point() == paths[paths.len() - 1].last_point() {
                out.push(ExtrusionEntityType::Loop(ExtrusionLoop::new(paths, ExtrusionLoopRole::DEFAULT)));
            } else {
                out.extend(paths.into_iter().map(ExtrusionEntityType::Path));
            }
        }
    }
}
