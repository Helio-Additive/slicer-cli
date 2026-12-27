//! OrcaSlicer's `GCode/WipePathHelpers.cpp`.
//!
//! The products of the vectors are Eigen's, which clang does not fuse with the sum around them.

use crate::extruder::{cpp_max, cpp_min};
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionPath, ExtrusionRole};
use libslic3r::geometry::line_alg::distance_to_squared;
use libslic3r::geometry::{Line, Point, Polyline, Vec2d};
use libslic3r::libslic3r::{scaled_epsilon, EPSILON};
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

/// WipePathHelpers.hpp:19-25: the printed prefix of one region's perimeter sequence. Append each entity only after its
/// extrusion; later walls and other regions cannot support an inward wipe. When the adjacent inner wall is printed after
/// the external wall, all inner walls are collected in advance as targets: they identify the inward side and the local wall
/// count, while only printed walls support the path.
#[derive(Default)]
pub struct WipeInwardSupport {
    pub printed_lines: Vec<Line>,
    pub inner_lines: Vec<Line>,
    pub inner_lines_complete: bool,
}

impl WipeInwardSupport {
    /// WipePathHelpers.cpp:22-39, with `entity.as_polyline().lines()` given by the caller.
    pub fn append(&mut self, entity: &ExtrusionEntityType, lines: Vec<Line>) {
        let is_internal_perimeter = |path: &ExtrusionPath| path.role == ExtrusionRole::Perimeter;
        // A loop's role is its first path's role. An overhanging start must not
        // hide the ordinary inner-wall segments elsewhere in the same loop.
        let is_inner = match entity {
            ExtrusionEntityType::Loop(extrusion_loop) => extrusion_loop.paths.iter().any(is_internal_perimeter),
            ExtrusionEntityType::MultiPath(multipath) => multipath.paths.iter().any(is_internal_perimeter),
            ExtrusionEntityType::Path(path) => is_internal_perimeter(path),
            ExtrusionEntityType::Collection(_) => false,
        };
        if is_inner && !self.inner_lines_complete {
            self.inner_lines.extend_from_slice(&lines);
        }
        self.printed_lines.extend(lines);
    }
}

/// WipePathHelpers.cpp:41-44: miter limit ratio. Matches DefaultMiterLimit from ClipperUtils.hpp. When the miter join extends
/// more than miter_limit * offset_dist from the original vertex, the miter is replaced by a bevel join.
const MITER_LIMIT: f64 = 3.0;

/// WipePathHelpers.cpp:46-49: threshold for detecting near-reversal (backtracking spike).
const REVERSAL_DOT_THRESHOLD: f64 = -0.99;

/// WipePathHelpers.cpp:51-53: candidates pointing more than 60 degrees away from the selected inner wall are too tangent to
/// distinguish the material side reliably at a cusp.
const MIN_SUPPORT_ALIGNMENT: f64 = 0.5;

/// `point.cast<double>()`
fn cast(point: Point) -> Vec2d {
    Vec2d::new(point.x as f64, point.y as f64)
}

/// `vector.cast<coord_t>()`, which truncates
fn truncated(vector: Vec2d) -> Point {
    Point::new(vector.x as i64, vector.y as i64)
}

/// WipePathHelpers.cpp:55-60: keep a scaled-coordinate rounding floor while allowing the tolerance to follow the relevant
/// offset or path length.
fn wipe_tolerance(distance: f64, relative_tolerance: f64) -> f64 {
    cpp_max(4.0 * scaled_epsilon(), relative_tolerance * distance)
}

/// The default argument of `wipe_tolerance`
const RELATIVE_TOLERANCE: f64 = 0.1;

/// `miter_limit * max_distance + 4. * SCALED_EPSILON`, one expression of the C++, fused
fn corner_reach(max_distance: f64) -> f64 {
    MITER_LIMIT.mul_add(max_distance, 4.0 * scaled_epsilon())
}

/// WipePathHelpers.cpp:95-113: consecutive duplicates carry no path length and can be removed safely. A reversal, however, is
/// real travelled distance: removing its vertex would replace a long backtracking wipe with a short, unrelated shortcut.
fn prepare_source(points: &mut Vec<Point>) -> bool {
    points.dedup();

    if points.len() < 2 {
        return false;
    }

    points.windows(3).all(|window| {
        let v_prev = cast(window[1] - window[0]);
        let v_next = cast(window[2] - window[1]);
        let dot = v_prev.dot(&v_next) / (v_prev.length() * v_next.length());
        !(dot < REVERSAL_DOT_THRESHOLD)
    })
}

/// WipePathHelpers.cpp:115-188: the offset points and the index of the join at `original[1]`.
fn build_offset_polyline(original: &[Point], dir: i32, offset_dist: f64) -> Option<(Vec<Point>, usize)> {
    // Orca: collapse all consecutive duplicates first, then reject any
    // backtracking in the cleaned path instead of replacing travelled distance
    // with a shortcut.
    let mut source = original.to_vec();
    if original.len() < 2 || !prepare_source(&mut source) {
        return None;
    }

    let n = source.len();
    let signed_offset = dir as f64 * offset_dist;

    // Orca: compute the perpendicular offset for segment i->i+1 as an infinite Line.
    let offset_segment = |a: Point, b: Point| -> Line {
        let v = cast(b - a);
        let len = v.length();
        let mut perp = Vec2d::new(0.0, 0.0);
        if len > scaled_epsilon() {
            perp = Vec2d::new(-v.y, v.x) * (signed_offset / len);
        }
        Line { a: truncated(cast(a) + perp), b: truncated(cast(b) + perp) }
    };

    let mut result = Vec::with_capacity(n);
    let mut first_join_index = 0;

    // Orca: the first point is perpendicular to the first segment.
    let mut l_prev = offset_segment(source[0], source[1]);
    result.push(l_prev.a);

    // Orca: use the analytic intersection of adjacent offset segments for a
    // miter join. Intersecting the already rounded Line endpoints amplifies
    // coordinate quantization when the source segments are nearly parallel.
    for i in 1..n - 1 {
        let l_next = offset_segment(source[i], source[i + 1]);
        let previous = cast(source[i] - source[i - 1]).normalize();
        let next = cast(source[i + 1] - source[i]).normalize();
        let denominator = 1.0 + previous.dot(&next);

        let mut join = None;
        if !(denominator <= EPSILON) {
            let previous_normal = Vec2d::new(-previous.y, previous.x);
            let next_normal = Vec2d::new(-next.y, next.x);
            let miter = (previous_normal + next_normal) * (signed_offset / denominator);
            if !(miter.length() > MITER_LIMIT * offset_dist) {
                join = Some(truncated(cast(source[i]) + miter));
            }
        }

        if let Some(pt) = join {
            result.push(pt);
        } else {
            // bevel
            result.push(l_prev.b);
            if l_next.a != l_prev.b {
                result.push(l_next.a);
            }
        }
        if i == 1 {
            first_join_index = result.len() - 1;
        }
        l_prev = l_next;
    }

    // Orca: the last point is perpendicular to the last segment.
    result.push(l_prev.b);

    Some((result, first_join_index))
}

/// WipePathHelpers.cpp:190-194: the side of the printed path on which the material lies. +1 is left and -1 is right, matching
/// the offset-builder convention.
pub fn wipe_offset_direction(is_ccw: bool, is_hole: bool) -> i32 {
    let loop_inside = if is_ccw { 1 } else { -1 };
    if is_hole {
        -loop_inside
    } else {
        loop_inside
    }
}

/// WipePathHelpers.cpp:196-207
fn starts_by_backtracking(points: &[Point], actual_start: Point) -> bool {
    if points.len() < 3 {
        return false;
    }
    // Orca: points[0] is only a storage sentinel; use the nozzle position for
    // the executable connector, particularly after a wipe_on_loops pre-move.
    let connector = cast(points[1] - actual_start);
    let outgoing = cast(points[2] - points[1]);
    // An inward connector may be perpendicular to the outgoing offset edge.
    // Rounded joins must not turn that right angle into a false backtrack.
    connector.dot(&outgoing) < -4.0 * scaled_epsilon() * outgoing.length()
}

/// WipePathHelpers.cpp:209-225: sample the outgoing perimeter without copying or clipping its full loop.
fn sample_polyline_at_distance(polyline: &Polyline, mut target: f64) -> Point {
    let mut result = polyline.first_point();
    for &point in &polyline.points[1..] {
        if !(target > 0.0) {
            break;
        }
        let segment = cast(point - result);
        let length = segment.length();
        if length <= scaled_epsilon() {
            continue;
        }
        if target <= length {
            return truncated(cast(result) + segment * (target / length));
        }
        target -= length;
        result = point;
    }
    result
}

/// WipePathHelpers.cpp:227-254: convert an executable path into the stored representation of `Wipe::wipe()`. The first point is
/// a dummy replaced by the actual nozzle position, while the remaining points are clipped to the configured wipe distance.
fn store_wipe_path(seam_start: Point, actual_points: Vec<Point>, max_wipe_length: f64) -> Option<Polyline> {
    if actual_points.len() < 2 || max_wipe_length <= scaled_epsilon() {
        return None;
    }

    let mut actual_path = Polyline::from_points(actual_points);
    let actual_length = actual_path.length();
    if actual_length <= scaled_epsilon() {
        return None;
    }
    if actual_length - max_wipe_length > scaled_epsilon() {
        actual_path.clip_end(actual_length - max_wipe_length);
    }
    if actual_path.points.len() < 2 || actual_path.points.windows(2).any(|pair| pair[0] == pair[1]) {
        return None;
    }

    let mut stored_path = actual_path;
    stored_path.points[0] = seam_start;
    stored_path.reset_to_linear_move();
    Some(stored_path)
}

/// WipePathHelpers.cpp:256-364: offset a stored wipe path. The seam-gap or closing edge determines the join with the first
/// outgoing perimeter edge, but its offset is not part of the executable wipe. Only the prefix needed by `Wipe::wipe()` is
/// offset. None if that path cannot be constructed without degenerate segments. This only constructs a candidate;
/// `offset_wipe_path_toward_support` validates its support, material side and connector before accepting it.
fn offset_wipe_path(
    original: &Polyline,
    seam_start: Point,
    seam_end: Point,
    wipe_start: Point,
    dir: i32,
    offset_dist: f64,
    max_wipe_length: f64,
) -> Option<Polyline> {
    if original.points.is_empty() || original.first_point() != seam_start || max_wipe_length <= scaled_epsilon() {
        return None;
    }

    let original_length = original.length();
    if original_length <= scaled_epsilon() {
        return None;
    }

    let mut source_length = cpp_min(original_length, max_wipe_length);
    loop {
        let mut source = original.clone();
        let clip_distance = original_length - source_length;
        if clip_distance > scaled_epsilon() {
            source.clip_end(clip_distance);
        }

        let mut wrapped_source = Vec::with_capacity(source.points.len() + 1);
        if seam_start == seam_end {
            // Orca: the stored loop is open at seam_start even when the seam gap is
            // zero. Prepend the closing edge so build_offset_polyline() creates
            // the proper join between that edge and the first outgoing edge,
            // instead of leaving the first offset point on the closing wall.
            // None: the entire path is a single point.
            wrapped_source.push(*original.points.iter().rev().find(|&&point| point != seam_start)?);
        } else {
            // Orca: use the unextruded seam-gap edge to determine the incoming
            // direction at the seam. Its offset is construction geometry only;
            // wiping along it would create a Z-shaped detour before the outgoing
            // perimeter offset.
            wrapped_source.push(seam_end);
        }
        wrapped_source.extend_from_slice(&source.points);

        let (offset_points, first_join_index) = build_offset_polyline(&wrapped_source, dir, offset_dist)?;
        if first_join_index == 0 || first_join_index >= offset_points.len() {
            return None;
        }
        // Orca: discard the offset of the prepended edge and, for a bevel, its
        // incoming endpoint. The executable wipe starts at the seam join and
        // then follows only the already printed outgoing perimeter.
        let mut actual_points = vec![wipe_start];
        actual_points.extend_from_slice(&offset_points[first_join_index..]);

        // A loop pre-move may advance past an otherwise valid offset join.
        // Enter at the nozzle's projection instead of returning to the join.
        // Do not repair a join that already backtracks across the seam gap;
        // the caller must still validate wall crossings, material side and support.
        if seam_start != seam_end
            && wipe_start != seam_start
            && wipe_start != seam_end
            && starts_by_backtracking(&actual_points, wipe_start)
            && !starts_by_backtracking(&actual_points, seam_end)
        {
            let mut entry = 1;
            while entry + 1 < actual_points.len() {
                let edge = cast(actual_points[entry + 1] - actual_points[entry]);
                let projection = cast(wipe_start - actual_points[entry]).dot(&edge);
                if projection <= 0.0 {
                    break;
                }
                if projection < edge.length_squared() {
                    actual_points[entry] = truncated(cast(actual_points[entry]) + edge * (projection / edge.length_squared()));
                    break;
                }
                entry += 1;
            }
            actual_points.drain(1..entry);
        }

        if seam_start != seam_end && wipe_start == seam_end && starts_by_backtracking(&actual_points, wipe_start) {
            // Orca: a wide seam gap or a sharp cusp may put the first miter
            // behind its outgoing edge. Reject this offset candidate so the
            // caller can try the opposite side or the translated fallback.
            return None;
        }

        let actual_length = Polyline::from_points(actual_points.clone()).length();
        let source_exhausted = original_length - source_length <= scaled_epsilon();
        if actual_length + scaled_epsilon() < max_wipe_length && !source_exhausted {
            // Orca: offset joins may shorten the path at every corner. Grow the
            // source until the executable offset path, not a heuristic source
            // margin, reaches the configured wipe distance.
            let deficit = max_wipe_length - actual_length;
            let next_length = cpp_min(original_length, source_length + cpp_max(deficit, 2.0 * scaled_epsilon()));
            if next_length - source_length <= scaled_epsilon() {
                return None;
            }
            source_length = next_length;
            continue;
        }

        // Orca: unlike an extruded offset, a wipe may safely cross or retrace the
        // just-printed perimeter. The caller validates the complete executable
        // path against current and earlier printed perimeter geometry.
        return store_wipe_path(seam_start, actual_points, max_wipe_length);
    }
}

/// WipePathHelpers.cpp:366-400
fn translated_wipe_path(
    original: &Polyline,
    seam_start: Point,
    seam_end: Point,
    wipe_start: Point,
    translation: Vec2d,
    max_wipe_length: f64,
) -> Option<Polyline> {
    if translation.length() <= scaled_epsilon() || max_wipe_length <= scaled_epsilon() {
        return None;
    }

    let mut actual_points = Vec::with_capacity(original.points.len() + 2);
    actual_points.push(wipe_start);

    let append_translated = |actual_points: &mut Vec<Point>, point: Point| {
        let translated = truncated(cast(point) + translation);
        if actual_points.last() != Some(&translated) {
            actual_points.push(translated);
        }
    };

    // Orca: translate the seam join directly. Translating seam_end and then
    // following the unextruded gap back to seam_start makes the wipe double
    // back whenever a gap ends near a sharp corner.
    append_translated(&mut actual_points, seam_start);
    for &point in &original.points {
        append_translated(&mut actual_points, point);
    }

    if seam_start != seam_end && wipe_start == seam_end && starts_by_backtracking(&actual_points, wipe_start) {
        // Orca: at a wide gap next to a cusp, the translated seam join may
        // lie behind the outgoing edge. Prefer a shorter local inward move
        // at the actual extrusion end over a longer lightning-shaped wipe.
        actual_points.truncate(1);
        append_translated(&mut actual_points, seam_end);
    }

    store_wipe_path(seam_start, actual_points, max_wipe_length)
}

/// WipePathHelpers.cpp:402-426: a segment whose endpoints lie within one line's distance capsule is fully supported, since that
/// capsule is convex. Subdivide only when support changes between lines; fixed-distance sampling can miss an unsupported gap.
fn segment_is_supported(start: Point, end: Point, distancer: &LinesDistancer, max_distance: f64) -> bool {
    let midpoint = truncated((cast(start) + cast(end)) * 0.5);
    let (distance, line_index, _nearest) = distancer.distance_from_lines_extra::<false>(midpoint);
    if distance > max_distance {
        return false;
    }

    let line = distancer.get_line(line_index);
    if line.distance_to(&start) <= max_distance && line.distance_to(&end) <= max_distance {
        return true;
    }
    if distancer.distance_from_lines::<false>(start) > max_distance || distancer.distance_from_lines::<false>(end) > max_distance {
        return false;
    }

    // Conservatively reject an unresolved transition at coordinate precision.
    if cast(end - start).length() <= scaled_epsilon() {
        return false;
    }
    segment_is_supported(start, midpoint, distancer, max_distance) && segment_is_supported(midpoint, end, distancer, max_distance)
}

/// WipePathHelpers.cpp:428-462: score a candidate's first destination by distance to the target inner walls. None if no target
/// wall is near wipe_start or any executable segment lacks support. `target_distancer` contains eligible earlier walls;
/// `all_support_distancer` includes the current wall and all earlier walls. The stored first point is a dummy: the first
/// segment starts at wipe_start.
fn wipe_path_support_score(
    polyline: &Polyline,
    wipe_start: Point,
    target_distancer: &LinesDistancer,
    all_support_distancer: &LinesDistancer,
    max_distance: f64,
) -> Option<f64> {
    if polyline.points.len() < 2 || target_distancer.get_lines().is_empty() || max_distance <= 0.0 {
        return None;
    }

    // Orca: require a local neighbour, not merely an earlier perimeter elsewhere in
    // the region. At a convex corner, an inner wall's miter is farther from the
    // external seam than its normal wall spacing, so allow the same bounded miter
    // reach as the offset construction without accepting a remote island.
    if target_distancer.distance_from_lines::<false>(wipe_start) > corner_reach(max_distance) {
        return None;
    }

    let mut previous = wipe_start;
    for &point in &polyline.points[1..] {
        // Orca: a tightly curved inward path may cross back over the current wall.
        // This is safe for a non-extruding wipe as long as the complete path
        // remains over current or earlier printed perimeter geometry.
        // Allow the same coordinate-rounding tolerance at every point, including
        // the actual start substituted for the stored sentinel.
        if !segment_is_supported(previous, point, all_support_distancer, max_distance + 4.0 * scaled_epsilon()) {
            return None;
        }
        previous = point;
    }

    // Orca: decide direction at the seam. Scoring the complete path may select
    // the wrong initial side when two contours converge and the later prefix
    // happens to run closer to unrelated support.
    Some(target_distancer.distance_from_lines::<false>(polyline.points[1]))
}

/// WipePathHelpers.cpp:464-493
fn initial_connector_is_clear(
    polyline: &Polyline,
    wipe_start: Point,
    seam_start: Point,
    current_perimeter_distancer: &LinesDistancer,
    contact_tolerance: f64,
) -> bool {
    if polyline.points.len() < 2 || polyline.points[1] == wipe_start {
        return false;
    }

    // Orca: without a seam gap, the connector necessarily starts at the wall
    // and a self-touching cusp may share that same endpoint on several edges.
    if seam_start == wipe_start {
        return true;
    }

    let from_start = |point: Point| cast(point - wipe_start).length();
    let connector = Line { a: wipe_start, b: polyline.points[1] };
    let intersections = current_perimeter_distancer.intersections_with_line::<false>(&connector);
    if intersections.iter().any(|&(point, _)| from_start(point) > contact_tolerance) {
        return false;
    }

    let mut closest = Point::new(0, 0);
    // Orca: integer offset joins may miss the exact seam-start coordinate by
    // a few microns. Treat a close pass through that point as retracing the
    // external wall, but keep the unavoidable contact at the actual start.
    let distance_squared = distance_to_squared(&connector, &seam_start, &mut closest);
    !(distance_squared <= contact_tolerance * contact_tolerance && from_start(closest) > contact_tolerance)
}

/// WipePathHelpers.cpp:495-565
fn support_offset_at_start(
    source: &Polyline,
    local_origin: Point,
    disambiguate_branch: bool,
    support_distancer: &LinesDistancer,
    max_support_distance: f64,
) -> Option<Vec2d> {
    if source.points.len() < 2 {
        return None;
    }

    // Orca: a nonzero gap may put the seam beside the wrong branch of a cusp.
    // Sample farther along the path to identify its actual neighbouring wall.
    let support_query =
        if disambiguate_branch { sample_polyline_at_distance(source, 2.0 * max_support_distance) } else { source.first_point() };
    let (_, nearest_index, nearest) = support_distancer.distance_from_lines_extra::<false>(support_query);
    let nearest_line = support_distancer.get_line(nearest_index);
    let mut sampled_offset = nearest - cast(support_query);

    if disambiguate_branch {
        // Orca: an endpoint projection also contains distance along the support
        // segment. Remove that tangent component before comparing wall sides.
        let support_edge = cast(nearest_line.b - nearest_line.a);
        if support_edge.length() > scaled_epsilon() {
            let support_tangent = support_edge.normalize();
            let normal_offset = sampled_offset - support_tangent * sampled_offset.dot(&support_tangent);
            // At a shared endpoint the selected edge may erase the entire
            // direction to the inner wall. Keep the endpoint vector in that case.
            if normal_offset.length() > scaled_epsilon() {
                sampled_offset = normal_offset;
            }
        }
    }
    if sampled_offset.length() <= scaled_epsilon() {
        return None;
    }

    if !disambiguate_branch {
        return Some(sampled_offset);
    }

    // Orca: find the local point on the same material-side branch. Using the
    // sampled point itself would add the distance already travelled along the
    // perimeter and turn a normal transition into a long diagonal move.
    let sampled_direction = sampled_offset.normalize();
    // Use the same corner reach as support validation. A displacement measured
    // at the sample is not an available offset at the actual wall endpoint.
    let max_local_distance = corner_reach(max_support_distance);
    let mut local_support = Point::new(0, 0);
    distance_to_squared(nearest_line, &local_origin, &mut local_support);
    let branch_offset = cast(local_support - local_origin);
    let branch_distance = branch_offset.length();
    let mut local_offset = None;
    // The sampled branch may end before the seam. Its local endpoint remains
    // usable even when the direction there differs from the sampled normal.
    if branch_distance > scaled_epsilon() && branch_distance <= max_local_distance {
        local_offset = Some(branch_offset);
    }
    let mut best_local_score = f64::INFINITY;
    for line_index in support_distancer.all_lines_in_radius(local_origin, max_local_distance) {
        let distance_squared = distance_to_squared(support_distancer.get_line(line_index), &local_origin, &mut local_support);
        let candidate_offset = cast(local_support) - cast(local_origin);
        let candidate_distance = distance_squared.sqrt();
        if candidate_distance <= scaled_epsilon() {
            continue;
        }
        let alignment = candidate_offset.normalize().dot(&sampled_direction);
        if alignment < MIN_SUPPORT_ALIGNMENT {
            continue;
        }
        let score = candidate_distance / alignment;
        if score < best_local_score {
            best_local_score = score;
            local_offset = Some(candidate_offset);
        }
    }
    local_offset
}

/// WipePathHelpers.cpp:567-578
fn executable_path_length(stored_path: &Polyline, wipe_start: Point) -> f64 {
    if stored_path.points.len() < 2 {
        return 0.0;
    }

    // Orca: points[0] is the storage sentinel, so measure the first segment
    // from the actual nozzle position and the remaining stored segments normally.
    let mut length = cast(stored_path.points[1] - wipe_start).length();
    for pair in stored_path.points[1..].windows(2) {
        length += cast(pair[1] - pair[0]).length();
    }
    length
}

/// WipePathHelpers.cpp:580-612
fn material_side_support_lines(path: &Polyline, seam: Point, preferred_dir: i32, support_lines: &[Line]) -> Vec<Line> {
    let points = &path.points;
    if points.len() < 4 || path.first_point() != path.last_point() {
        return Vec::new();
    }

    // Orca: the bisector of the incoming and outgoing material-side normals is
    // a local side test that remains valid for globally self-touching Arachne
    // contours. Ignore repeated seam points when obtaining both tangents.
    let outgoing_point = points[1..].iter().find(|&&point| point != seam);
    let incoming_point = points[..points.len() - 1].iter().rev().find(|&&point| point != seam);
    let (Some(&outgoing_point), Some(&incoming_point)) = (outgoing_point, incoming_point) else {
        return Vec::new();
    };

    let outgoing = cast(outgoing_point - seam).normalize();
    let incoming = cast(seam - incoming_point).normalize();
    let material_direction = (Vec2d::new(-outgoing.y, outgoing.x) + Vec2d::new(-incoming.y, incoming.x)) * preferred_dir as f64;
    if material_direction.length() <= EPSILON {
        return Vec::new();
    }

    let faces_material = |line: &&Line| {
        let mut closest = Point::new(0, 0);
        distance_to_squared(*line, &seam, &mut closest);
        cast(closest - seam).dot(&material_direction) > scaled_epsilon()
    };
    support_lines.iter().filter(faces_material).cloned().collect()
}

/// WipePathHelpers.cpp:614-690: validate the initial inward direction and the local material side along the executable path,
/// using the inner wall to orient the open current wall's normals. Clearance is optional for clipped corners and short direct
/// fallbacks; the material-side check is mandatory. The straight connector is checked by its initial direction and separately
/// by support and intersection validation. `path_start` is the construction origin; points[0] is only a storage sentinel.
fn wipe_path_stays_on_material_side(
    path: &Polyline,
    path_start: Point,
    support_direction: Vec2d,
    target_perimeter_distancer: &LinesDistancer,
    current_perimeter_distancer: &LinesDistancer,
    effective_offset: f64,
    require_clearance: bool,
) -> bool {
    if path.points.len() < 2
        || support_direction.length() <= EPSILON
        || target_perimeter_distancer.get_lines().is_empty()
        || current_perimeter_distancer.get_lines().is_empty()
        || effective_offset <= scaled_epsilon()
    {
        return false;
    }

    let initial_offset = cast(path.points[1] - path_start);
    if initial_offset.length() <= scaled_epsilon()
        || initial_offset.normalize().dot(&support_direction.normalize()) < MIN_SUPPORT_ALIGNMENT
    {
        return false;
    }
    // Orca: after the connector has left the extrusion endpoint, an inward
    // offset must retain most of its requested clearance from the current
    // external wall. Otherwise a tight turn may send an initially correct path
    // back onto that wall, or make the opposite-side candidate look supported.
    let clearance_tolerance = wipe_tolerance(effective_offset, 0.25);
    let minimum_clearance = effective_offset - clearance_tolerance;
    let lines = current_perimeter_distancer.get_lines();
    let left_normal = |line: &Line| -> Vec2d {
        let edge = cast(line.b - line.a);
        if edge.length() <= scaled_epsilon() {
            return Vec2d::new(0.0, 0.0);
        }
        Vec2d::new(-edge.y, edge.x).normalize()
    };
    let on_material_side = |point: Point, check_clearance: bool| -> bool {
        let (distance, line_index, nearest) = current_perimeter_distancer.distance_from_lines_extra::<false>(point);
        if line_index >= lines.len() {
            return false;
        }
        let line = &lines[line_index];
        let mut normal = left_normal(line);
        // At a shared vertex use both incident edges, so the result does not
        // depend on which equally close edge the AABB query happens to return.
        let previous = &lines[(line_index + lines.len() - 1) % lines.len()];
        let next = &lines[(line_index + 1) % lines.len()];
        if (nearest - cast(line.a)).length() <= scaled_epsilon() && previous.b == line.a {
            normal = normal + left_normal(previous);
        }
        if (nearest - cast(line.b)).length() <= scaled_epsilon() && next.a == line.b {
            normal = normal + left_normal(next);
        }
        if normal.length() <= EPSILON {
            return false;
        }

        // An open or self-touching wall has no reliable polygon-wide sign.
        // Orient its local normal toward the neighbouring printed inner wall,
        // then test the candidate on that side at every sample.
        let normal = normal.normalize();
        let (_, _, support_point) = target_perimeter_distancer.distance_from_lines_extra::<false>(truncated(nearest));
        let support_side = (support_point - nearest).dot(&normal);
        if support_side.abs() <= 4.0 * scaled_epsilon() {
            return false;
        }
        let side = (cast(point) - nearest).dot(&normal) * if support_side > 0.0 { 1.0 } else { -1.0 };
        side >= -4.0 * scaled_epsilon() && (!check_clearance || distance + 4.0 * scaled_epsilon() >= minimum_clearance)
    };

    let mut previous = path.points[1];
    if !on_material_side(previous, require_clearance) {
        return false;
    }
    for &next in &path.points[2..] {
        let segment = cast(next - previous);
        let samples = ((segment.length() / effective_offset).ceil() as usize).max(1);
        for sample in 1..=samples {
            let point = truncated(cast(previous) + segment * (sample as f64 / samples as f64));
            if !on_material_side(point, require_clearance) {
                return false;
            }
        }
        previous = next;
    }
    true
}

/// WipePathHelpers.cpp:763-769 `struct Candidate`
struct Candidate {
    path: Polyline,
    // Orca: support score chooses the material-side path; length is used
    // only to replace a corner-truncated path with the reverse fallback.
    support_score: f64,
    path_length: f64,
}

/// The walls a candidate is checked against, and the lambda `validate_candidate` of `offset_wipe_path_toward_support`.
struct CandidateCheck {
    seam_start: Point,
    seam_end: Point,
    wipe_start: Point,
    support_distancer: LinesDistancer,
    all_support_distancer: LinesDistancer,
    current_perimeter_distancer: LinesDistancer,
    max_support_distance: f64,
}

impl CandidateCheck {
    /// WipePathHelpers.cpp:771-799: check direction from the actual nozzle position, while retaining the construction's wall
    /// endpoint for connector intersection checks.
    fn validate(
        &self,
        path: Polyline,
        path_start: Point,
        path_contact_tolerance: f64,
        candidate_support_direction: Vec2d,
        candidate_offset: f64,
        require_clearance: bool,
    ) -> Option<Candidate> {
        let has_gap = self.seam_start != self.seam_end;
        // Orca: backtracking indicates a wrong join only across a nonzero gap.
        // A closed zero-gap offset may initially turn back at its miter while
        // still remaining on the supported material side of the perimeter.
        if has_gap && starts_by_backtracking(&path.points, self.wipe_start) {
            return None;
        }
        // At a clipped corner another branch of the current wall may be closer
        // than the requested offset. Preserve the zero-gap clearance rule, but
        // check direction and local material side independently for every gap.
        let material_side = wipe_path_stays_on_material_side(
            &path,
            self.wipe_start,
            candidate_support_direction,
            &self.support_distancer,
            &self.current_perimeter_distancer,
            candidate_offset,
            require_clearance && !has_gap,
        );
        if !material_side
            || !initial_connector_is_clear(&path, self.wipe_start, path_start, &self.current_perimeter_distancer, path_contact_tolerance)
        {
            return None;
        }
        let support_score =
            wipe_path_support_score(&path, self.wipe_start, &self.support_distancer, &self.all_support_distancer, self.max_support_distance)?;
        let path_length = executable_path_length(&path, self.wipe_start);
        Some(Candidate { path, support_score, path_length })
    }
}

/// WipePathHelpers.cpp:692-918: the stored wipe path, moved inwards from the wall just printed.
///
/// Orca: identify the adjacent inner perimeter from the outgoing wall, excluding support on the air side of a closed zero-gap
/// loop. Clamp the requested offset to the distance from the seam end to that support, then select the safest supported offset
/// or translated path. If a wide seam gap at a corner truncates every forward candidate, the incoming printed wall may be
/// followed backwards instead. All earlier printed perimeters still participate in the complete-path safety check. None when no
/// candidate is supported. `preferred_dir` is +1 or -1.
#[allow(clippy::too_many_arguments)]
pub fn offset_wipe_path_toward_support(
    polyline: &Polyline,
    seam_start: Point,
    seam_end: Point,
    wipe_start: Point,
    preferred_dir: i32,
    offset_dist: f64,
    max_wipe_length: f64,
    target_perimeter_lines: &[Line],
    printed_perimeter_lines: &[Line],
    current_perimeter_lines: &[Line],
    max_support_distance: f64,
) -> Option<Polyline> {
    if polyline.points.len() < 2
        || target_perimeter_lines.is_empty()
        || current_perimeter_lines.is_empty()
        || offset_dist <= scaled_epsilon()
        || max_wipe_length <= scaled_epsilon()
        || max_support_distance <= scaled_epsilon()
    {
        return None;
    }

    // Orca: the executable path stays within the wipe length of its start, and
    // support and side queries reach at most twice the corner reach beyond it.
    // Keep only the printed walls in that area, so an island with many holes
    // does not build trees of its whole printed prefix for every external loop.
    let seam_points = [seam_start, seam_end, wipe_start];
    // `max_wipe_length + 2. * miter_limit * max_support_distance`, one expression of the C++, fused;
    // `BoundingBox::offset` makes a Point of it, which rounds
    let reach = (2.0 * MITER_LIMIT).mul_add(max_support_distance, max_wipe_length).round() as i64;
    let min_x = seam_points.iter().map(|p| p.x).fold(i64::MAX, i64::min) - reach;
    let min_y = seam_points.iter().map(|p| p.y).fold(i64::MAX, i64::min) - reach;
    let max_x = seam_points.iter().map(|p| p.x).fold(i64::MIN, i64::max) + reach;
    let max_y = seam_points.iter().map(|p| p.y).fold(i64::MIN, i64::max) + reach;
    let near_seam = |line: &&Line| {
        line.a.x.max(line.b.x) >= min_x && line.a.x.min(line.b.x) <= max_x && line.a.y.max(line.b.y) >= min_y && line.a.y.min(line.b.y) <= max_y
    };
    let lines_near_seam = |lines: &[Line]| -> Vec<Line> { lines.iter().filter(near_seam).cloned().collect() };

    let has_gap = seam_start != seam_end;
    let mut candidate_support_lines = lines_near_seam(target_perimeter_lines);
    if candidate_support_lines.is_empty() {
        return None;
    }
    if !has_gap {
        // Orca: another contour may have a geometrically closer inner wall on
        // this loop's air side. Restrict zero-gap support using the local seam
        // normals before choosing the nearest wall.
        candidate_support_lines = material_side_support_lines(polyline, seam_start, preferred_dir, &candidate_support_lines);
        if candidate_support_lines.is_empty() {
            return None;
        }
    }

    let support_distancer = LinesDistancer::new(candidate_support_lines);
    let toward_support = support_offset_at_start(polyline, seam_end, has_gap, &support_distancer, max_support_distance)?;
    let local_support_distance = toward_support.length();
    let effective_offset = cpp_min(offset_dist, local_support_distance);
    if effective_offset <= scaled_epsilon() {
        return None;
    }
    let support_direction = toward_support / local_support_distance;

    // Orca: every candidate is validated against the same generated geometry.
    // Build these AABB trees once per loop instead of rebuilding them for each
    // preferred, alternate, translated, direct, or reversed candidate.
    let mut all_support_lines = lines_near_seam(printed_perimeter_lines);
    all_support_lines.extend_from_slice(current_perimeter_lines);
    let check = CandidateCheck {
        seam_start,
        seam_end,
        wipe_start,
        support_distancer,
        all_support_distancer: LinesDistancer::new(all_support_lines),
        current_perimeter_distancer: LinesDistancer::new(current_perimeter_lines.to_vec()),
        max_support_distance,
    };

    // Orca: allow only the contact needed to leave the extrusion endpoint. A
    // connector that meets the current wall again is a seam-gap retrace, even
    // if the rest of the non-extruding wipe remains over printed material.
    let contact_tolerance = wipe_tolerance(effective_offset, RELATIVE_TOLERANCE);

    let offset_candidate = |dir: i32| -> Option<Candidate> {
        let path = offset_wipe_path(polyline, seam_start, seam_end, wipe_start, dir, effective_offset, max_wipe_length)?;
        check.validate(path, seam_start, contact_tolerance, support_direction, effective_offset, true)
    };

    // Orca: forward and reverse fallbacks share the same clamping, translation,
    // connector tolerance, and complete-path validation.
    let translated_candidate = |source: &Polyline, source_start: Point, source_end: Point, candidate_support_offset: Vec2d| -> Option<Candidate> {
        let support_distance = candidate_support_offset.length();
        let candidate_offset = cpp_min(offset_dist, support_distance);
        if candidate_offset <= scaled_epsilon() {
            return None;
        }

        let candidate_translation = candidate_support_offset * (candidate_offset / support_distance);
        let path = translated_wipe_path(source, source_start, source_end, wipe_start, candidate_translation, max_wipe_length)?;
        let candidate_tolerance = wipe_tolerance(candidate_offset, RELATIVE_TOLERANCE);
        check.validate(path, source_start, candidate_tolerance, candidate_support_offset / support_distance, candidate_offset, true)
    };

    // Orca: if every full-length construction folds back onto the external
    // wall, retain a short direct inward move instead of accepting an outward
    // candidate or falling back to the standard wipe along the outer wall.
    let direct_candidate = |origin: Point, candidate_support_offset: Vec2d| -> Option<Candidate> {
        let support_distance = candidate_support_offset.length();
        let candidate_offset = cpp_min(offset_dist, support_distance);
        if candidate_offset <= scaled_epsilon() {
            return None;
        }
        let direction = candidate_support_offset / support_distance;
        let destination = truncated(cast(origin) + direction * candidate_offset);
        if destination == wipe_start {
            return None;
        }

        let path = store_wipe_path(seam_start, vec![wipe_start, destination], max_wipe_length)?;
        let candidate_tolerance = wipe_tolerance(candidate_offset, RELATIVE_TOLERANCE);
        // Check the executed direction from the nozzle after any loop pre-move,
        // but retain the wall origin for the connector's intersection checks.
        check.validate(path, origin, candidate_tolerance, direction, candidate_offset, false)
    };

    let length_margin = wipe_tolerance(max_wipe_length, RELATIVE_TOLERANCE);
    let mut reversed: Option<Candidate> = None;
    if has_gap && polyline.last_point() == seam_end {
        // Orca: when a large gap straddles a sharp corner, connecting the
        // extrusion end to the forward offset may either reverse or leave only
        // a short local move. The already printed incoming wall is equally safe:
        // follow it backwards and determine its own material-side support.
        let reversed_source = polyline.reversed();
        if let Some(reversed_support_offset) =
            support_offset_at_start(&reversed_source, seam_end, true, &check.support_distancer, max_support_distance)
        {
            reversed = translated_candidate(&reversed_source, seam_end, seam_end, reversed_support_offset);
            // A translated reverse path can backtrack or leave the material on
            // a curved wall. Offset the incoming wall itself when translation
            // cannot supply a complete wipe, retaining all candidate checks.
            let is_complete = |candidate: &Candidate| !(candidate.path_length + length_margin < max_wipe_length);
            if !reversed.as_ref().is_some_and(is_complete) {
                let reverse_offset = cpp_min(offset_dist, reversed_support_offset.length());
                let path = if reverse_offset > scaled_epsilon() {
                    offset_wipe_path(&reversed_source, seam_end, seam_start, wipe_start, -preferred_dir, reverse_offset, max_wipe_length)
                } else {
                    None
                };
                if let Some(mut path) = path {
                    path.points[0] = seam_start;
                    let reverse_tolerance = wipe_tolerance(reverse_offset, RELATIVE_TOLERANCE);
                    let candidate = check.validate(path, seam_end, reverse_tolerance, reversed_support_offset.normalize(), reverse_offset, true);
                    if let Some(candidate) = candidate {
                        let replaces = |reversed: &Candidate| {
                            candidate.path_length > reversed.path_length + length_margin
                                && candidate.support_score <= reversed.support_score + reverse_tolerance
                        };
                        if reversed.as_ref().map_or(true, replaces) {
                            reversed = Some(candidate);
                        }
                    }
                }
            }
        }
    }

    // Orca: conventional offsets at a narrow cusp may form a bevel across the
    // cusp. Candidates pointing away from the actual inner wall are rejected
    // during validation; among the remaining paths, prefer the one whose first
    // point is materially closer to that wall.
    let direction_change_margin = wipe_tolerance(effective_offset, RELATIVE_TOLERANCE);
    let mut selected = offset_candidate(preferred_dir);
    if let Some(translated) = translated_candidate(polyline, seam_start, seam_end, toward_support) {
        if selected.as_ref().map_or(true, |selected| translated.support_score + direction_change_margin < selected.support_score) {
            selected = Some(translated);
        }
    }
    // Prefer a direct inward move when the normal offset cannot be used.
    // An alternate offset is eligible only after the same material-side checks.
    let selected = selected.or_else(|| direct_candidate(seam_end, toward_support)).or_else(|| offset_candidate(-preferred_dir));

    // Orca: prefer a complete reverse wipe over a forward fallback that had to
    // stop at the corner. Equal-length paths keep the normal forward behavior.
    let selected = match (selected, reversed) {
        (Some(selected), Some(reversed)) => {
            let reversed_is_better = reversed.path_length > selected.path_length + length_margin
                && reversed.support_score <= selected.support_score + direction_change_margin;
            Some(if reversed_is_better { reversed } else { selected })
        }
        (selected, reversed) => selected.or(reversed),
    };
    selected.map(|selected| selected.path)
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
    Some(pt.rotate_around_fast_round_up(angle, seam_start))
}
