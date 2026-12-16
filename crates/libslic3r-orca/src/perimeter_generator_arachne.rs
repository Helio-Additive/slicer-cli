//! PerimeterGenerator.cpp: the Arachne walls. Arachne itself (Arachne/*) is shared. The order of the extrusions of an
//! island (2896-2990) and the scan of the inner-outer-inner order (3024-3082) are Snapmaker Orca's text.

use crate::clipper_utils::*;
use crate::clipper_z_utils::{clip_zpaths, zpoint, ZFillCallback, ZPath, ZPaths, ZPoint};
use crate::fuzzy_skin::{apply_fuzzy_skin_extrusion, group_region_by_fuzzify};
use crate::perimeter_generator::{over_top_length, reorient_perimeters, PerimeterGenerator};
use crate::wall_tool_paths::make_paths_params;
use libslic3r::arachne::utils::extrusion_junction::ExtrusionJunction;
use libslic3r::arachne::utils::extrusion_line::{extrusion_paths_append_line, extrusion_paths_append_zpaths, ExtrusionLine, VariableWidthLines};
use libslic3r::arachne::wall_tool_paths::WallToolPaths;
use libslic3r::clipper2::clipper2_z::ClipType;
use libslic3r::clipper_utils::clip_clipper_polygon_with_subject_bbox;
use libslic3r::clipper::EndType;
use libslic3r::clipper_utils::cpp::{OffsetPolyline, DEFAULT_LINE_JOIN_TYPE, DEFAULT_LINE_MITER_LIMIT};
use libslic3r::extrusion_entity::{
    ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionMultiPath, ExtrusionPath, ExtrusionRole,
};
use libslic3r::geometry::{get_extents, BoundingBox, ExPolygon, ExPolygons, Point, Polygons, Polyline, Polylines};
use libslic3r::perimeter_generator::{pgcu::simplify_p, LibcxxUnorderedPointMap};
use libslic3r::surface::Surface;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::*;
use libslic3r_snapmaker::perimeter_generator::{
    bbox_offset_scaled_epsilon, clip_to_bbox, detect_steep_overhang, percent_abs_value, union_ex_2, wall_sequence, Entity,
};
use libslic3r_snapmaker::perimeter_generator_arachne::{
    bring_contours_to_front, order_extrusions, sandwich_order_islands, PerimeterGeneratorArachneExtrusion, UnorderedSetOfInt,
};
use std::rc::Rc;

/// `(a - b).cast<double>().squaredNorm()` of two points of three coordinates: OrcaSlicer's Eigen (5.0.1) sums from the
/// left and fuses nothing.
fn squared_norm_of_difference(a: &ZPoint, b: &ZPoint) -> f64 {
    let (dx, dy, dz) = ((a.x - b.x) as f64, (a.y - b.y) as f64, (a.z - b.z) as f64);
    (dx * dx + dy * dy) + dz * dz
}

/// `(a - b).cast<double>().squaredNorm()` of two `Point`.
fn squared_norm_of_difference_2d(a: &Point, b: &Point) -> f64 {
    let (dx, dy) = ((a.x - b.x) as f64, (a.y - b.y) as f64);
    dx * dx + dy * dy
}

/// PerimeterGenerator.cpp:321-390 `static ClipperZUtils::ZPaths clip_extrusion(const ClipperZUtils::ZPath& subject, const
/// ClipperZUtils::ZPaths& clip, ClipType clipType)`: the open `subject`, whose Z is the width of the extrusion, against
/// the closed paths of `clip`.
fn clip_extrusion(subject: &ZPath, clip: &ZPaths, clip_type: ClipType) -> ZPaths {
    let zfill: ZFillCallback = Rc::new(|e1bot: &ZPoint, e1top: &ZPoint, e2bot: &ZPoint, e2top: &ZPoint, pt: &mut ZPoint| {
        let (start, end) = if e1bot.z <= 0 && e1top.z <= 0 { (e2bot, e2top) } else { (e1bot, e1top) };

        // Interpolate extrusion line width.
        let length_sqr = squared_norm_of_difference(end, start);
        let dist_sqr = squared_norm_of_difference(pt, start);
        let t = (dist_sqr / length_sqr).sqrt();

        pt.z = start.z + ((end.z - start.z) as f64 * t) as i64;
    });

    let mut clipped_paths = clip_zpaths(clip_type, &vec![subject.clone()], true, clip, Some(zfill), false);

    // Clipped path could contain vertices from the clip with a Z coordinate equal to zero.
    // For those vertices, we must assign value based on the subject.
    // This happens only in sporadic cases.
    for c_pt in clipped_paths.iter_mut().flatten().filter(|c_pt| c_pt.z == 0) {
        // Now we must find the corresponding line on with this point is located and compute line width (Z coordinate).
        if subject.len() <= 2 {
            continue;
        }

        let pt = Point::new(c_pt.x, c_pt.y);
        let mut projected_pt_min = Point::new(0, 0);
        let mut it_min = 0usize;
        let mut dist_sqr_min = f64::MAX;
        let mut prev = Point::new(subject[0].x, subject[0].y);
        for (it, p) in subject.iter().enumerate().skip(1) {
            let curr = Point::new(p.x, p.y);
            let projected_pt = pt.project_onto_segment(prev, curr);
            let dist_sqr = squared_norm_of_difference_2d(&projected_pt, &pt);
            if dist_sqr < dist_sqr_min {
                dist_sqr_min = dist_sqr;
                projected_pt_min = projected_pt;
                it_min = it - 1;
            }
            prev = curr;
        }

        let (a, b) = (&subject[it_min], &subject[it_min + 1]);
        let pt_a = Point::new(a.x, a.y);
        let pt_b = Point::new(b.x, b.y);
        let line_len = squared_norm_of_difference_2d(&pt_b, &pt_a).sqrt();
        let dist = squared_norm_of_difference_2d(&projected_pt_min, &pt_a).sqrt();
        c_pt.z = (dist / line_len).mul_add((b.z - a.z) as f64, a.z as f64) as i64;
    }

    clipped_paths
}

/// PerimeterGenerator.cpp:392-398 `static double clipper_z_path_length(const ClipperZUtils::ZPath &path)`
fn clipper_z_path_length(path: &[ZPoint]) -> f64 {
    let mut len = 0.;
    for w in path.windows(2) {
        let (dx, dy) = (w[1].x as f64 - w[0].x as f64, w[1].y as f64 - w[0].y as f64);
        len += (dx * dx + dy * dy).sqrt();
    }
    len
}

/// The paths as `extrusion_paths_append` (ExtrusionLine.cpp:295-301), which is shared, takes them.
fn append_zpaths(paths: &mut Vec<ExtrusionPath>, zpaths: &ZPaths, role: ExtrusionRole, flow: &libslic3r::flow::Flow) {
    let zpaths = zpaths.iter().map(|path| path.iter().map(|p| (p.x, p.y, p.z)).collect()).collect();
    extrusion_paths_append_zpaths(paths, &zpaths, role, flow, 0.);
}

fn to_subject(line: &ExtrusionLine) -> ZPath {
    line.junctions.iter().map(|j| zpoint(j.p.x, j.p.y, j.w)).collect()
}

/// The lambda `centerline_of` of `clip_inner_walls_over_top`.
fn centerline_of(el: &ExtrusionLine) -> Polyline {
    Polyline::from_points(el.junctions.iter().map(|j| j.p).collect())
}

/// `offset(polyline, delta)` and `offset(polylines, delta)`
fn offset_lines<S: OffsetPolyline + ?Sized>(lines: &S, delta: f32) -> Polygons {
    lines.offset(delta, DEFAULT_LINE_JOIN_TYPE, DEFAULT_LINE_MITER_LIMIT, EndType::etOpenButt)
}

/// PerimeterGenerator.cpp:661-752 `static void clip_inner_walls_over_top(std::vector<Arachne::VariableWidthLines>
/// &inner_perimeters, const ExPolygons &top_region, coord_t perimeter_width, Polygons &kept_over_top)`.
/// ORCA: only_one_wall_top for Arachne - cut out of the already generated inner walls the parts running over the top
/// surface, so geometry that continues upward keeps its walls. A wall too short over the top to be worth slitting open
/// is left whole, its footprint reported in kept_over_top for the caller to withhold from the top fill.
fn clip_inner_walls_over_top(inner_perimeters: &mut [VariableWidthLines], top_region: &ExPolygons, perimeter_width: i64, kept_over_top: &mut Polygons) {
    let top_region_bbox = get_extents(top_region).inflated(scaled_epsilon());
    let covered_by = |el: &ExtrusionLine| {
        let width = el.junctions.iter().fold(0i64, |width, j| i64::max(width, j.w));
        offset_lines(&centerline_of(el), width as f32 / 2.)
    };
    // Pull the cut back by half a wall width: the clip severs the centerline, but the bead's rounded end
    // extends half a width past its endpoint and would otherwise overlap the top fill.
    let top_paths_z: ZPaths = to_polygons(&offset_ex(top_region.as_slice(), perimeter_width as f32 / 2.))
        .iter()
        .map(|poly| poly.points.iter().map(|pt| zpoint(pt.x, pt.y, 0)).collect())
        .collect();
    for inner_perimeter in inner_perimeters {
        let mut kept = VariableWidthLines::with_capacity(inner_perimeter.len());
        for el in std::mem::take(inner_perimeter) {
            if el.junctions.is_empty() {
                continue;
            }
            let over = over_top_length(&centerline_of(&el), top_region, &top_region_bbox);
            if over <= 0. {
                kept.push(el);
                continue;
            }
            let subject = to_subject(&el);
            if over >= clipper_z_path_length(&subject) - scaled_epsilon() {
                continue; // the clip below would return nothing anyway
            }
            let mut pieces = clip_extrusion(&subject, &top_paths_z, ClipType::Difference);

            // Clipper treats the subject as an open polyline, so it also cuts a closed loop at its (arbitrary)
            // start vertex and may reverse pieces. Stitch pieces sharing an endpoint back together.
            let same_pt = |p: &ZPoint, q: &ZPoint| (p.x - q.x).abs() as f64 <= scaled_epsilon() && (p.y - q.y).abs() as f64 <= scaled_epsilon();
            let mut i = 0;
            while i < pieces.len() {
                let mut j = i + 1;
                while j < pieces.len() {
                    let (front, back) = pieces.split_at_mut(j);
                    let (a, b) = (&mut front[i], &mut back[0]);
                    if same_pt(&a[0], &b[0]) || same_pt(&a[0], &b[b.len() - 1]) {
                        a.reverse();
                    }
                    if same_pt(&a[a.len() - 1], &b[b.len() - 1]) {
                        b.reverse();
                    }
                    if same_pt(&a[a.len() - 1], &b[0]) {
                        a.extend_from_slice(&b[1..]);
                        pieces.remove(j);
                        j = i + 1; // the merged path has new endpoints, restart the scan
                    } else {
                        j += 1;
                    }
                }
                i += 1;
            }

            // If the clip removed next to nothing, keep the loop untouched instead of slitting it open. The
            // half-width pull-back above already costs about one width per crossing, hence two widths.
            let mut kept_length = 0.;
            for path in &pieces {
                kept_length += clipper_z_path_length(path);
            }
            if clipper_z_path_length(&subject) - kept_length < 2. * perimeter_width as f64 {
                kept_over_top.extend(covered_by(&el));
                kept.push(el);
                continue;
            }

            for path in &pieces {
                let mut clipped = ExtrusionLine::new(el.inset_idx, el.is_odd);
                clipped.junctions = path.iter().map(|pt| ExtrusionJunction::new(Point::new(pt.x, pt.y), pt.z, el.inset_idx)).collect();
                // Discard tiny leftovers that would print as zits.
                if clipped.junctions.len() >= 2 && clipped.get_length() >= perimeter_width {
                    kept.push(clipped);
                }
            }
        }
        *inner_perimeter = kept;
    }
}

/// PerimeterGenerator.cpp:755-763 `static coord_t widest_bead(const std::vector<Arachne::VariableWidthLines> &walls)`.
/// ORCA: only_one_wall_top - widest bead of the given walls.
fn widest_bead(walls: &[VariableWidthLines]) -> i64 {
    walls.iter().flatten().flat_map(|el| &el.junctions).fold(0, |widest, j| i64::max(widest, j.w))
}

/// PerimeterGenerator.cpp:767-790 `static double length_off_reference(const std::vector<Arachne::VariableWidthLines>
/// &walls, const Arachne::VariableWidthLines &reference, const ExPolygons &excluded, coord_t tolerance)`.
/// ORCA: only_one_wall_top - length of the walls running further than tolerance from the reference walls, outside the
/// excluded area.
fn length_off_reference(walls: &[VariableWidthLines], reference: &VariableWidthLines, excluded: &ExPolygons, tolerance: i64) -> f64 {
    let centerlines = |lines: &VariableWidthLines| -> Polylines { lines.iter().filter(|el| el.junctions.len() >= 2).map(centerline_of).collect() };
    let wall_centerlines: Polylines = walls.iter().flat_map(centerlines).collect();
    let reference_centerlines = centerlines(reference);

    let mut off_reference = diff_pl(wall_centerlines.as_slice(), offset_lines(reference_centerlines.as_slice(), tolerance as f32).as_slice());
    if !excluded.is_empty() {
        off_reference = diff_pl(off_reference.as_slice(), excluded.as_slice());
    }
    libslic3r::geometry::total_length_polylines(&off_reference)
}

/// PerimeterGenerator.cpp:793-805 `static Polygons walls_footprint(const Arachne::VariableWidthLines &walls)`.
/// ORCA: only_one_wall_top - area covered by the given walls at their local widths.
fn walls_footprint(walls: &VariableWidthLines) -> Polygons {
    let mut footprint = Polygons::new();
    for w in walls.iter().flat_map(|el| el.junctions.windows(2)) {
        let width = i64::max(w[0].w, w[1].w);
        if width > 0 {
            footprint.extend(offset_lines(&Polyline::from_points(vec![w[0].p, w[1].p]), width as f32 / 2.));
        }
    }
    union_(footprint.as_slice())
}

/// PerimeterGenerator.cpp:2340-2370 `static bool arachne_lines_touch(const Arachne::ExtrusionLine &a, const
/// Arachne::ExtrusionLine &b, double min_threshold)`.
/// Whether two Arachne lines touch: somewhere the gap between their centrelines is no more than the
/// touching distance there. Each junction of one line is measured against the segments of the other,
/// both ways, and the search stops at the first spot that touches.
/// Arachne varies line width to fill the region (e.g. the odd centre line of a narrow wall is wider
/// than nominal), so the touching distance is half the combined width at the closest points, not the
/// nominal spacing. Widths are taken locally so a line widened in one place (a wedge tip, a wall
/// transition) does not count as touching where it passes close to other perimeters. min_threshold keeps
/// the nominal spacing threshold as the lower bound.
fn arachne_lines_touch(a: &ExtrusionLine, b: &ExtrusionLine, min_threshold: f64) -> bool {
    let one_way = |from: &ExtrusionLine, to: &ExtrusionLine| {
        from.junctions.iter().any(|j| {
            let p = (j.p.x as f64, j.p.y as f64);
            to.junctions.windows(2).any(|w| {
                let (j0, j1) = (&w[0], &w[1]);
                let s0 = (j0.p.x as f64, j0.p.y as f64);
                let seg = (j1.p.x as f64 - s0.0, j1.p.y as f64 - s0.1);
                let l2 = seg.0 * seg.0 + seg.1 * seg.1;
                let t = if l2 > 0. { (((p.0 - s0.0) * seg.0 + (p.1 - s0.1) * seg.1) / l2).clamp(0., 1.) } else { 0. };
                let width = t.mul_add((j1.w - j0.w) as f64, j0.w as f64); // width of `to` at the closest point
                let touch_distance = f64::max(min_threshold, 0.5 * (j.w as f64 + width));
                let d = (s0.0 + t * seg.0 - p.0, s0.1 + t * seg.1 - p.1);
                (d.0 * d.0 + d.1 * d.1).sqrt() <= touch_distance
            })
        })
    };
    one_way(a, b) || one_way(b, a)
}

/// PerimeterGenerator.cpp:2372-2466 `static void renumber_inner_walls_by_depth(const Arachne::VariableWidthLines
/// &outer_walls, std::vector<Arachne::VariableWidthLines> &inner_walls, coord_t outer_touch, coord_t inner_touch)`.
/// ORCA: only_one_wall_top without top surface expansion generates the inner walls between the outer walls and the top
/// surface, numbered from both edges, so a wall along the top surface can be inset 1 with other walls between it and the
/// outer wall. Wall order follows these numbers: Inner/Outer and Outer/Inner order touching walls by inset,
/// Inner/Outer/Inner prints inset 2+ before the outer wall and inset 1 after it. Walls chained from the outer walls
/// (inset 1 touching one, inset k touching inset k - 1) keep their inset; any other wall takes one more than the deepest
/// wall it touches, if any.
/// outer_touch / inner_touch: the touching distance to an outer / an inner wall.
fn renumber_inner_walls_by_depth(outer_walls: &VariableWidthLines, inner_walls: &mut Vec<VariableWidthLines>, outer_touch: i64, inner_touch: i64) {
    let mut lines: Vec<ExtrusionLine> = inner_walls.iter_mut().flat_map(std::mem::take).filter(|el| !el.junctions.is_empty()).collect();
    if lines.is_empty() {
        return;
    }

    // Lines whose bounding boxes, grown by the widest bead, do not overlap cannot touch.
    let grown_bbox = |el: &ExtrusionLine| {
        let mut bbox = BoundingBox::new();
        let mut widest = 0i64;
        for j in &el.junctions {
            bbox.merge_point(j.p);
            widest = i64::max(widest, j.w);
        }
        bbox.inflated(widest as f64)
    };
    let line_bboxes: Vec<BoundingBox> = lines.iter().map(grown_bbox).collect();
    // Integer coordinates put walls generated exactly the touching distance apart up to a few nanometres further.
    let rounding = scale_(0.001) as i64 as f64;
    let outer_threshold = outer_touch as f64 + rounding;
    let inner_threshold = inner_touch as f64 + rounding;
    let touch = |a: usize, b: usize| line_bboxes[a].overlap(&line_bboxes[b]) && arachne_lines_touch(&lines[a], &lines[b], inner_threshold);

    // Walls numbered from the outer walls.
    let mut depth = vec![0usize; lines.len()];
    let mut frontier: Vec<usize> = Vec::new();
    for outer in outer_walls {
        let outer_bbox = grown_bbox(outer);
        for i in 0..lines.len() {
            if depth[i] == 0 && lines[i].inset_idx == 1 && outer_bbox.overlap(&line_bboxes[i]) && arachne_lines_touch(outer, &lines[i], outer_threshold) {
                depth[i] = 1;
                frontier.push(i);
            }
        }
    }
    let mut numbered = frontier.clone();
    let mut level = 1;
    while !frontier.is_empty() {
        let mut next: Vec<usize> = Vec::new();
        for i in 0..lines.len() {
            if depth[i] == 0 && lines[i].inset_idx == level + 1 && frontier.iter().any(|f| touch(*f, i)) {
                depth[i] = level + 1;
                next.push(i);
            }
        }
        numbered.extend_from_slice(&next);
        frontier = next;
        level += 1;
    }

    // The other walls, working away from those.
    frontier = numbered;
    while !frontier.is_empty() {
        let mut next: Vec<usize> = Vec::new();
        for i in 0..lines.len() {
            if depth[i] != 0 {
                continue;
            }
            let mut deepest = 0;
            for &f in &frontier {
                if depth[f] > deepest && touch(f, i) {
                    deepest = depth[f];
                }
            }
            if deepest > 0 {
                depth[i] = deepest + 1;
                next.push(i);
            }
        }
        frontier = next;
    }

    // Group g holds the walls of inset g + 1, as the caller expects.
    inner_walls.clear();
    for (line, depth) in lines.iter_mut().zip(&depth) {
        if *depth > 0 {
            line.inset_idx = *depth;
        }
        if inner_walls.len() < line.inset_idx {
            inner_walls.resize_with(line.inset_idx, VariableWidthLines::new);
        }
        inner_walls[line.inset_idx - 1].push(line.clone());
    }
}

/// PerimeterGenerator.cpp:2468-2501 `std::vector<int> findAllTouchingPerimeters(entities, referenceIndices,
/// threshold_external, threshold_internal, considered_inset_idx)`: finds all perimeters touching a given set of reference
/// lines, given as indexes.
fn find_all_touching_perimeters(
    lines: &[ExtrusionLine],
    entities: &[PerimeterGeneratorArachneExtrusion],
    reference_indices: &[usize],
    threshold_external: i64,
    threshold_internal: i64,
    considered_inset_idx: usize,
) -> Vec<usize> {
    let mut touching_indices = UnorderedSetOfInt::new();

    for &ref_idx in reference_indices {
        let reference = &lines[entities[ref_idx].extrusion];
        for (i, entity) in entities.iter().enumerate() {
            // Skip already considered references and the reference entity
            if reference_indices.contains(&i) {
                continue;
            }
            let extrusion = &lines[entity.extrusion];
            if extrusion.inset_idx == 0 {
                continue; // Ignore inset index 0 (external) perimeters from the re-ordering even if they are touching
            }

            if extrusion.inset_idx != considered_inset_idx {
                // Find Inset index perimeters that match the requested inset index
                continue; // skip if they dont match
            }

            // Add to touchingIndices if the lines touch.
            let threshold = (if reference.inset_idx == 0 { threshold_external } else { threshold_internal }) as u64 as f64;
            if arachne_lines_touch(reference, extrusion, threshold) {
                touching_indices.insert(i);
            }
        }
    }
    touching_indices.in_order()
}

/// PerimeterGenerator.cpp:2503-2616 `std::vector<PerimeterGeneratorArachneExtrusion> reorderPerimetersByProximity(entities,
/// threshold_external, threshold_internal)`: reorders perimeters based on proximity to the reference perimeter.
///
/// This approach finds all perimeters touching the external perimeter first and then finds all perimeters touching these
/// new ones until none are left. It ensures a level-by-level traversal, similar to BFS in graph theory.
fn reorder_perimeters_by_proximity(
    lines: &[ExtrusionLine],
    entities: &[PerimeterGeneratorArachneExtrusion],
    threshold_external: i64,
    threshold_internal: i64,
) -> Vec<PerimeterGeneratorArachneExtrusion> {
    let mut reordered: Vec<PerimeterGeneratorArachneExtrusion> = Vec::new();
    let mut included = vec![false; entities.len()];
    let line = |idx: usize| &lines[entities[idx].extrusion];
    // `std::max_element`: the first of the longest.
    let longest =
        |indices: &[usize]| (0..indices.len()).fold(0, |best, i| if line(indices[best]).get_length() < line(indices[i]).get_length() { i } else { best });

    // Loop through all perimeters and reorder starting from each inset index 0 perimeter
    for reference_index in 0..entities.len() {
        if line(reference_index).inset_idx != 0 || included[reference_index] {
            continue;
        }

        // Find first level touching perimeters. A first level line touching another outer wall is shared by both: the
        // odd centre line of a wall too narrow for two inner walls, or an inner wall that turns where a narrow wall
        // pinches and runs back along the other outer wall. Those outer walls join this island and are printed before
        // it too, holes first.
        let mut outer_indices = vec![reference_index];
        let mut first_level_touching_indices: Vec<usize> = Vec::new();
        let mut next = 0;
        while next < outer_indices.len() {
            for idx in find_all_touching_perimeters(lines, entities, &[outer_indices[next]], threshold_external, threshold_internal, 1) {
                if first_level_touching_indices.contains(&idx) {
                    continue;
                }
                first_level_touching_indices.push(idx);
                for i in 0..entities.len() {
                    if line(i).inset_idx == 0
                        && !included[i]
                        && !outer_indices.contains(&i)
                        && arachne_lines_touch(line(i), line(idx), threshold_external as u64 as f64)
                    {
                        outer_indices.push(i);
                    }
                }
            }
            next += 1;
        }
        let (holes, others): (Vec<usize>, Vec<usize>) = outer_indices.into_iter().partition(|idx| line(*idx).is_closed && !entities[*idx].is_contour);
        // Bring the largest first level perimeter to the front
        // The longest first neighbour is most likely the dominant proximate perimeter
        // hence printing it immediately after the external perimeter should speed things up
        if !first_level_touching_indices.is_empty() {
            let max_it = longest(&first_level_touching_indices);
            let last = first_level_touching_indices.len() - 1;
            first_level_touching_indices.swap(max_it, last);
        }
        // Insert first level perimeters into reordered list
        for idx in holes.into_iter().chain(others) {
            reordered.push(entities[idx]);
            included[idx] = true;
        }

        for &idx in &first_level_touching_indices {
            if !included[idx] {
                reordered.push(entities[idx]);
                included[idx] = true;
            }
        }

        // Loop through all inset indices above 1
        let mut current_inset_index = 2;
        loop {
            let mut current_level_indices = UnorderedSetOfInt::new();
            first_level_touching_indices.iter().for_each(|idx| current_level_indices.insert(*idx));
            let mut current_level_touching_indices =
                find_all_touching_perimeters(lines, entities, &current_level_indices.in_order(), threshold_external, threshold_internal, current_inset_index);

            // Break if no more touching perimeters are found
            if current_level_touching_indices.is_empty() {
                break;
            }

            // Exclude any already included indices from the current level touching indices
            current_level_touching_indices.retain(|idx| !included[*idx]);

            // Bring the largest current level perimeter to the end
            if !current_level_touching_indices.is_empty() {
                let max_it = longest(&current_level_touching_indices);
                current_level_touching_indices.swap(max_it, 0);
            }

            // Insert current level perimeters into reordered list
            for &idx in &current_level_touching_indices {
                if !included[idx] {
                    reordered.push(entities[idx]);
                    included[idx] = true;
                }
            }

            // Prepare for the next level
            first_level_touching_indices = current_level_touching_indices;
            current_inset_index += 1;
        }
    }

    // Append any remaining entities that were not included
    reordered.extend(entities.iter().zip(&included).filter(|(_, included)| !**included).map(|(e, _)| *e));
    reordered
}

/// The walls of one island and the area they leave: `struct ArachneSurfaceResult` of `process_arachne`.
struct ArachneSurfaceResult {
    loops: Vec<Entity>,
    infill: ExPolygons,
    no_overlap: ExPolygons,
}

impl PerimeterGenerator<'_> {
    /// PerimeterGenerator.cpp:407-612 `static ExtrusionEntityCollection traverse_extrusions(const PerimeterGenerator&
    /// perimeter_generator, std::vector<PerimeterGeneratorArachneExtrusion>& pg_extrusions, bool &steep_overhang_contour,
    /// bool &steep_overhang_hole)`
    fn traverse_extrusions(
        &self,
        all_extrusions: &mut [ExtrusionLine],
        pg_extrusions: &[PerimeterGeneratorArachneExtrusion],
        steep_overhang_contour: &mut bool,
        steep_overhang_hole: &mut bool,
    ) -> Vec<Entity> {
        // Detect steep overhangs
        let overhangs_reverse = self.config.boolean("overhang_reverse") && self.layer_id % 2 == 1; // Only calculate overhang degree on even (from GUI POV) layers

        let mut extrusion_coll: Vec<Entity> = Vec::new();
        for pg_extrusion in pg_extrusions {
            let extrusion = &mut all_extrusions[pg_extrusion.extrusion];
            if extrusion.junctions.is_empty() {
                continue;
            }

            let is_external = extrusion.inset_idx == 0;
            let role = if is_external { ExtrusionRole::ExternalPerimeter } else { ExtrusionRole::Perimeter };
            let flow = if is_external { &self.ext_perimeter_flow } else { &self.perimeter_flow };

            let is_contour = !extrusion.is_closed || pg_extrusion.is_contour;
            let is_closed = extrusion.is_closed;
            apply_fuzzy_skin_extrusion(extrusion, self, is_contour, is_closed);

            let mut paths: Vec<ExtrusionPath> = Vec::new();
            // detect overhanging/bridging perimeters
            if self.config.boolean("detect_overhang_wall") && self.above_first_object_layer() {
                let extrusion_path = to_subject(extrusion);
                let mut extrusion_path_bbox = BoundingBox::new();
                for ej in &extrusion.junctions {
                    extrusion_path_bbox.merge_point(ej.p);
                }

                let mut lower_slices_paths = ZPaths::new();
                bbox_offset_scaled_epsilon(&mut extrusion_path_bbox);
                for poly in &self.m_lower_slices_polygons {
                    let clipped = clip_clipper_polygon_with_subject_bbox(poly, &extrusion_path_bbox, false);
                    if !clipped.points.is_empty() {
                        lower_slices_paths.push(clipped.points.iter().map(|pt| zpoint(pt.x, pt.y, 0)).collect());
                    }
                }

                // get non-overhang paths by intersecting this loop with the grown lower slices
                append_zpaths(&mut paths, &clip_extrusion(&extrusion_path, &lower_slices_paths, ClipType::Intersection), role, flow);

                // Always reverse extrusion if use fuzzy skin: https://github.com/OrcaSlicer/OrcaSlicer/pull/2413#issuecomment-1769735357
                if overhangs_reverse && self.has_fuzzy_skin {
                    if pg_extrusion.is_contour {
                        *steep_overhang_contour = true;
                    } else if self.has_fuzzy_hole {
                        *steep_overhang_hole = true;
                    }
                }
                // Detect steep overhang
                // Skip the check if we already found steep overhangs
                let found_steep_overhang = if pg_extrusion.is_contour { *steep_overhang_contour } else { *steep_overhang_hole };
                if overhangs_reverse && !found_steep_overhang {
                    // `std::map<double, ExtrusionPaths> recognization_paths`: the paths by their width.
                    let mut recognization_paths: Vec<(f64, Polylines)> = Vec::new();
                    for path in &paths {
                        match recognization_paths.iter_mut().find(|(width, _)| *width == path.width) {
                            Some((_, polylines)) => polylines.push(path.polyline.clone()),
                            None => recognization_paths.push((path.width, vec![path.polyline.clone()])),
                        }
                    }
                    recognization_paths.sort_by(|a, b| a.0.total_cmp(&b.0));
                    for (width, be_clipped) in &recognization_paths {
                        let mut extrusion_bboxs = BoundingBox::new();
                        for p in be_clipped.iter().flat_map(|p| &p.points) {
                            extrusion_bboxs.merge_point(*p);
                        }

                        if detect_steep_overhang(
                            self.config,
                            pg_extrusion.is_contour,
                            &extrusion_bboxs,
                            *width,
                            &|limiton_polygons| !diff_pl(be_clipped.as_slice(), limiton_polygons.as_slice()).is_empty(),
                            self.lower_slices,
                            steep_overhang_contour,
                            steep_overhang_hole,
                        ) {
                            break;
                        }
                    }
                }

                // get overhang paths by checking what parts of this loop fall
                // outside the grown lower slices (thus where the distance between
                // the loop centerline and original lower slices is >= half nozzle diameter
                append_zpaths(
                    &mut paths,
                    &clip_extrusion(&extrusion_path, &lower_slices_paths, ClipType::Difference),
                    ExtrusionRole::OverhangPerimeter,
                    &self.overhang_flow,
                );

                // Reapply the nearest point search for starting point.
                // We allow polyline reversal because Clipper may have randomly reversed polylines during clipping.
                // Arachne sometimes creates extrusion with zero-length (just two same endpoints);
                if !paths.is_empty() {
                    let mut start_point = paths[0].first_point();
                    if !extrusion.is_closed {
                        // Especially for open extrusion, we need to select a starting point that is at the start
                        // or the end of the extrusions to make one continuous line. Also, we prefer a non-overhang
                        // starting point.
                        let mut point_occurrence = LibcxxUnorderedPointMap::new();
                        for path in &paths {
                            point_occurrence.entry(path.polyline.first_point()).0 += 1;
                            point_occurrence.entry(path.polyline.last_point()).0 += 1;
                            if path.role == ExtrusionRole::OverhangPerimeter {
                                point_occurrence.entry(path.polyline.first_point()).1 = true;
                                point_occurrence.entry(path.polyline.last_point()).1 = true;
                            }
                        }

                        // Prefer non-overhang point as a starting point.
                        for (pt, (occurrence, is_overhang)) in point_occurrence.in_order() {
                            if occurrence == 1 {
                                start_point = pt;
                                if !is_overhang {
                                    break;
                                }
                            }
                        }
                    }

                    libslic3r::shortest_path::chain_and_reorder_extrusion_paths(&mut paths, Some(&start_point));

                    if overhangs_reverse && paths.iter().any(|path| path.role == ExtrusionRole::OverhangPerimeter) {
                        if pg_extrusion.is_contour {
                            *steep_overhang_contour = true;
                        } else {
                            *steep_overhang_hole = true;
                        }
                    }
                }
            } else {
                if overhangs_reverse && self.above_first_object_layer() {
                    // Always reverse if detect overhang wall is not enabled
                    *steep_overhang_contour = true;
                    *steep_overhang_hole = true;
                }

                extrusion_paths_append_line(&mut paths, extrusion, role, flow, 0.);
            }

            // Append paths to collection.
            if paths.is_empty() {
                continue;
            }
            let inset_idx = extrusion.inset_idx as i32;
            if extrusion.is_closed {
                let mut extrusion_loop =
                    ExtrusionLoop::new(paths, if pg_extrusion.is_contour { ExtrusionLoopRole::DEFAULT } else { ExtrusionLoopRole::PERIMETER_HOLE });
                if self.wall_direction_is_counter_clockwise() == (pg_extrusion.is_contour || pg_extrusions.len() == 2) {
                    extrusion_loop.make_counter_clockwise();
                } else {
                    extrusion_loop.make_clockwise();
                }
                extrusion_coll.push(Entity { entity: ExtrusionEntityType::Loop(extrusion_loop), inset_idx });
                // Orca: Reverse the order of paths for thin wall holes. We define thin wall hole as a hole with only one perimeter.
                let thin_wall_hole = !pg_extrusion.is_contour && pg_extrusions.len() == 2;
                if thin_wall_hole && self.config.int("wall_sequence") != wall_sequence::OUTER_INNER && !self.outer_walls_first_for_brim() {
                    extrusion_coll.reverse();
                }
            } else {
                // Because we are processing one ExtrusionLine all ExtrusionPaths should form one connected path.
                // But there is possibility that due to numerical issue there is poss
                let mut push = |multi_path: ExtrusionMultiPath| extrusion_coll.push(Entity { entity: ExtrusionEntityType::MultiPath(multi_path), inset_idx });
                let mut multi_path = ExtrusionMultiPath::new();
                for path in paths {
                    if multi_path.paths.last().is_some_and(|back| back.last_point() != path.first_point()) {
                        push(std::mem::replace(&mut multi_path, ExtrusionMultiPath::new()));
                    }
                    multi_path.paths.push(path);
                }
                push(multi_path);
            }
        }

        extrusion_coll
    }

    /// PerimeterGenerator.cpp:2634-3166 `void PerimeterGenerator::process_arachne()`. Thanks, Cura developers, for
    /// implementing an algorithm for generating perimeters with variable width (Arachne) that is based on the paper "A
    /// framework for adaptive width control of dense contour-parallel toolpaths in fused deposition modeling".
    pub fn process_arachne(&mut self) {
        group_region_by_fuzzify(self);

        // other perimeters
        self.m_mm3_per_mm = self.perimeter_flow.mm3_per_mm().expect("Flow::mm3_per_mm()");
        let perimeter_spacing = self.perimeter_flow.scaled_spacing();

        // external perimeters
        self.m_ext_mm3_per_mm = self.ext_perimeter_flow.mm3_per_mm().expect("Flow::mm3_per_mm()");
        let ext_perimeter_width = self.ext_perimeter_flow.scaled_width();
        // overhang perimeters
        self.m_mm3_per_mm_overhang = self.overhang_flow.mm3_per_mm().expect("Flow::mm3_per_mm()");

        // prepare grown lower layer slices for overhang detection
        self.prepare_lower_slices_polygons();

        let mut all_surfaces: Vec<Surface> = self.slices.to_vec();

        self.process_no_bridge(&mut all_surfaces, perimeter_spacing, ext_perimeter_width);
        // we need to process each island separately because we might have different
        // extra perimeters for each one
        // Each island is independent up to its outputs. The outputs are then committed in the original island order,
        // which is what the extra overhang perimeters (applied to the last island's loops and to all fill surfaces so
        // far) depend on.
        let results: Vec<ArachneSurfaceResult> = all_surfaces.iter().map(|surface| self.process_arachne_surface(surface)).collect();
        for result in results {
            if !result.loops.is_empty() {
                let mut collection = ExtrusionEntityCollection::new();
                collection.entities = result.loops.into_iter().map(Entity::into_wall).collect();
                self.loops.push(collection);
            }
            self.append_fill_surfaces(&result.infill);
            self.apply_extra_perimeters(&result.infill);
            self.fill_no_overlap.extend(result.no_overlap);
        }
    }

    /// The top of a contour of `process_arachne` (its lambda `get_top_expolygons`), and whether the upper layer leaves any
    /// of the contour uncovered, before bridges and too thin areas are filtered out.
    fn get_top_expolygons(&self, contour: &ExPolygons, top_surface_min_width: f32) -> (ExPolygons, bool) {
        let ext_perimeter_spacing = self.ext_perimeter_flow.scaled_spacing();
        let perimeter_width = self.perimeter_flow.scaled_width();

        // Contour bounding box.
        let mut contour_bbox = get_extents(contour);
        bbox_offset_scaled_epsilon(&mut contour_bbox);

        let upper_slices_clipped = self.upper_slices_clipped(&contour_bbox);

        let mut top = diff_ex(contour.as_slice(), upper_slices_clipped.as_slice());
        if top.is_empty() {
            return (top, false);
        }

        if let Some(lower_slices) = self.lower_slices {
            let bridge_offset = i64::max(ext_perimeter_spacing, perimeter_width) as f32;
            let lower_slices_clipped = clip_to_bbox(lower_slices, &contour_bbox);
            let current_slices_bridges = offset_ex(diff_ex(top.as_slice(), lower_slices_clipped.as_slice()).as_slice(), bridge_offset);

            // Remove bridges from top surface polygons.
            top = diff_ex(top.as_slice(), current_slices_bridges.as_slice());
        }

        // Shrink the polygon to remove the small areas, then expand it back out plus a maragin to hide the wall line a little.
        // ORCA: Expand the polygon with half the perimeter width in addition to the contracted amount,
        // not the full perimeter width as PS does, to enable thin lettering to print on the top surface without nozzle collisions
        // due to thin lines being generated
        top = offset2_ex(top.as_slice(), -top_surface_min_width, top_surface_min_width + (perimeter_width as f64 * 0.85) as f32);

        // Get final top ExPolygons (bridges were excluded above, so they stay walled).
        (intersection_ex(top.as_slice(), contour.as_slice()), true)
    }

    /// PerimeterGenerator.cpp:2691-3155: one island of `process_arachne`.
    fn process_arachne_surface(&self, surface: &Surface) -> ArachneSurfaceResult {
        let perimeter_spacing = self.perimeter_flow.scaled_spacing();
        let ext_perimeter_width = self.ext_perimeter_flow.scaled_width();
        let ext_perimeter_spacing = self.ext_perimeter_flow.scaled_spacing();
        let ext_perimeter_spacing2 = scaled_coord_of_float(0.5f32 * (self.ext_perimeter_flow.spacing() as f32 + self.perimeter_flow.spacing() as f32));
        let solid_infill_spacing = self.solid_infill_flow.scaled_spacing();
        let wall_sequence = self.config.int("wall_sequence");
        // ORCA: neither one-wall option has a surface to act on without the shell behind it, see
        // has_top_shell_layers() / has_bottom_shell_layers(). Gated here so every use below - including the
        // topmost and first layers - sees the same answer.
        let only_one_wall_top = self.only_one_wall_top();
        let only_one_wall_first_layer = self.only_one_wall_first_layer();

        let bead_width_0 = ext_perimeter_spacing;
        // detect how many perimeters must be generated for this island
        let mut loop_number = self.config.int("wall_loops") + surface.extra_perimeters as i32 - 1; // 0-indexed loops
        let sparse_infill_density = self.config.float("sparse_infill_density") as i32;
        if self.config.boolean("alternate_extra_wall") && self.layer_id % 2 == 1 && !self.m_spiral_vase && sparse_infill_density > 0 {
            // add alternating extra wall
            loop_number += 1;
        }

        // Set the bottommost layer to be one wall
        let is_bottom_layer = self.layer_id == self.object_config.int("raft_layers");
        if is_bottom_layer && only_one_wall_first_layer {
            loop_number = 0;
        }

        // Orca: set the topmost layer to be one wall according to the config
        let is_topmost_layer = self.upper_slices.is_none();
        if is_topmost_layer && loop_number > 0 && only_one_wall_top {
            loop_number = 0;
        }

        let apply_precise_outer_wall = self.config.boolean("precise_outer_wall") && wall_sequence == wall_sequence::INNER_OUTER;
        // Orca: properly adjust offset for the outer wall if precise_outer_wall is enabled.
        let last: ExPolygons = offset_ex(
            simplify_p(&surface.expolygon, self.surface_simplify_resolution()).as_slice(),
            if apply_precise_outer_wall {
                -((ext_perimeter_width - ext_perimeter_spacing) as f32)
            } else {
                -((ext_perimeter_width as f64 / 2. - ext_perimeter_spacing as f64 / 2.) as f32)
            },
        );

        let mut input_params = make_paths_params(self.layer_id, self.object_config, self.print_config);
        // Set params is_top_or_bottom_layer for adjusting short-wall removal sensitivity.
        input_params.is_top_or_bottom_layer = is_bottom_layer || is_topmost_layer;

        let mut wall_0_inset = 0i64;
        if apply_precise_outer_wall {
            wall_0_inset = -(ext_perimeter_width / 2 - ext_perimeter_spacing / 2);
        }

        //PS: One wall top surface for Arachne
        let mut top_expolygons = ExPolygons::new();
        // Calculate how many inner loops remain when TopSurfaces is selected.
        let inner_loop_number = if only_one_wall_top && self.upper_slices.is_some() { loop_number - 1 } else { -1 };

        // Set one perimeter when TopSurfaces is selected.
        if only_one_wall_top && loop_number > 0 {
            loop_number = 0;
        }

        let last_p: Polygons = to_polygons(&last);
        let wall_tool_paths = |outline: Polygons, bead_width_0: i64, inset_count: i32, wall_0_inset: i64| {
            WallToolPaths::new(outline, bead_width_0, perimeter_spacing, inset_count as usize, wall_0_inset, self.layer_height, input_params)
        };
        let mut paths = wall_tool_paths(last_p.clone(), bead_width_0, loop_number + 1, wall_0_inset);
        let mut perimeters: Vec<VariableWidthLines> = paths.get_tool_paths().clone();
        let mut infill_contour: ExPolygons = union_ex_polygons(paths.get_inner_contour());

        // Check if there are some remaining perimeters to generate (the number of perimeters
        // is greater than one together with enabled the single perimeter on top surface feature).
        if inner_loop_number >= 0 {
            let perimeter_width = self.perimeter_flow.scaled_width();

            // Filter out areas that are too thin and expand top surface polygons a bit to hide the wall line.
            // ORCA: skip if the top surface area is smaller than "min_width_top_surface"
            let top_surface_min_width = f32::max(
                ext_perimeter_spacing as f32 / 4. + scale_(0.00001) as f32,
                scale_(self.config.float_or_percent("min_width_top_surface").get_abs_value(unscale_(perimeter_width as f64))) as f32 / 4.,
            );

            // Walls with the full count, as generated when the single perimeter feature is disabled. Generated on first use.
            let mut full_perimeters: Option<(Vec<VariableWidthLines>, Polygons)> = None;
            let generate_full_perimeters = || {
                let mut full_tool_paths = wall_tool_paths(last_p.clone(), bead_width_0, inner_loop_number + 2, wall_0_inset);
                let full_perimeters = full_tool_paths.get_tool_paths().clone();
                (full_perimeters, full_tool_paths.get_inner_contour().clone())
            };

            // ORCA: the single wall pass allows Arachne 2 beads across a wall, so it fills a wall narrower than 3 outer wall
            // widths by widening both, where the full pass adds a middle bead. Over the top surface that is the intent;
            // anywhere else it leaves no room for the inner walls. When the single wall pass's outer walls run away from
            // the full pass's outside the top surface, take the full pass's outer walls and the area inside them instead.
            // Walls closer than outer_wall_tolerance count as the same wall: a widened bead's centerline moves by half
            // the width added, and only beads widened by more than twice the tolerance are looked for.
            let outer_wall_tolerance = bead_width_0 / 10;
            if widest_bead(&perimeters) > bead_width_0 + 2 * outer_wall_tolerance {
                // The single wall pass's inner contour where it widens no bead: inside nominal width outer walls.
                let nominal_infill_contour = offset_ex(last.as_slice(), -((bead_width_0 + wall_0_inset) as f32));
                // Grown by an outer wall width to take in the outer walls bordering the top surface.
                let (nominal_top, nominal_uncovered) = self.get_top_expolygons(&nominal_infill_contour, top_surface_min_width);
                let top_zone = offset_ex(nominal_top.as_slice(), bead_width_0 as f32);
                if nominal_uncovered {
                    let (full, _) = full_perimeters.get_or_insert_with(generate_full_perimeters);
                    if !full.is_empty()
                        && !full[0].is_empty()
                        && length_off_reference(&perimeters, &full[0], &top_zone, outer_wall_tolerance) > perimeter_width as f64
                    {
                        infill_contour = diff_ex_safety(nominal_infill_contour.as_slice(), walls_footprint(&full[0]).as_slice());
                        perimeters = vec![full[0].clone()];
                    }
                }
            }

            let uncovered;
            (top_expolygons, uncovered) = self.get_top_expolygons(&infill_contour, top_surface_min_width);

            if uncovered {
                // ORCA: onion the real region (inside the outer wall) so the remaining walls follow the actual
                // geometry, then cut away the parts over the top surface. Re-onioning the non-top complement
                // instead - the fallback when there is no top fill - walls the top/non-top interface and rings
                // top-surface islands with inner walls that don't exist when the feature is disabled.
                let clip_walls_over_top = self.top_fill_replaces_inner_walls();
                let inner_region = to_polygons(&if clip_walls_over_top {
                    offset_ex(infill_contour.as_slice(), wall_0_inset as f32)
                } else {
                    offset_ex(diff_ex(infill_contour.as_slice(), top_expolygons.as_slice()).as_slice(), wall_0_inset as f32)
                });
                let mut inner_wall_tool_paths = wall_tool_paths(inner_region, perimeter_spacing, inner_loop_number + 1, 0);
                let mut inner_perimeters: Vec<VariableWidthLines> = inner_wall_tool_paths.get_tool_paths().clone();

                if clip_walls_over_top {
                    let mut kept_over_top = Polygons::new();
                    clip_inner_walls_over_top(&mut inner_perimeters, &top_expolygons, perimeter_width, &mut kept_over_top);
                    // Route the top fill around the walls kept despite grazing the top.
                    if !kept_over_top.is_empty() {
                        top_expolygons = diff_ex(top_expolygons.as_slice(), kept_over_top.as_slice());
                    }
                }

                // Recalculate indexes of inner perimeters before merging them: they come after the single outer wall.
                if !perimeters.is_empty() {
                    for el in inner_perimeters.iter_mut().flatten() {
                        el.inset_idx += 1;
                    }
                }
                // The not-top region also starts walls at the top surface boundary, numbered from there.
                if !clip_walls_over_top && perimeters.len() == 1 {
                    let outer_touch =
                        if apply_precise_outer_wall { ext_perimeter_spacing + perimeter_spacing / 2 } else { (ext_perimeter_spacing + perimeter_spacing) / 2 };
                    renumber_inner_walls_by_depth(&perimeters[0], &mut inner_perimeters, outer_touch, perimeter_spacing);
                }

                perimeters.extend(inner_perimeters);
                infill_contour = union_ex_expolygons_polygons(&top_expolygons, inner_wall_tool_paths.get_inner_contour());
            } else {
                // There is no top surface ExPolygon, so use the walls generated like when the single perimeter
                // feature is disabled.
                let (full, full_inner_contour) = full_perimeters.unwrap_or_else(generate_full_perimeters);
                perimeters = full;
                infill_contour = union_ex_polygons(&full_inner_contour);
            }
        }
        //PS

        let loop_number = perimeters.len() as i32 - 1;

        let mut is_outer_wall_first = wall_sequence == wall_sequence::OUTER_INNER || wall_sequence == wall_sequence::INNER_OUTER_INNER;
        if self.layer_id == 0 {
            // disable inner outer inner algorithm after the first layer
            is_outer_wall_first = wall_sequence == wall_sequence::OUTER_INNER || self.outer_walls_first_for_brim();
        }

        let perimeters_len = perimeters.len();
        let mut all_extrusions: Vec<ExtrusionLine> =
            if is_outer_wall_first { perimeters.into_iter().flatten().collect() } else { perimeters.into_iter().rev().flatten().collect() };

        let mut ordered_extrusions = order_extrusions(&all_extrusions, is_outer_wall_first);

        // only enable inner outer inner algorithm after first layer; 3 walls minimum needed to do inner outer inner ordering
        if wall_sequence == wall_sequence::INNER_OUTER_INNER && self.layer_id > 0 && ordered_extrusions.len() > 2 {
            // To address any remaining scenarios where the outer perimeter contour is not first on the list as arachne sometimes reorders the perimeters when clustering
            // for OI mode that is used the basis for IOI
            bring_contours_to_front(&all_extrusions, &mut ordered_extrusions);

            // Get searching thresholds. For an external perimeter we take the external perimeter spacing/2 plus the internal perimeter spacing/2 and expand by the factor
            // rounding errors. When precise wall is enabled, the external perimeter full spacing is used.
            let half_spacing = perimeter_spacing as f64 / 2.0;
            let threshold_external = (if apply_precise_outer_wall {
                // Precise outer wall: use the full external spacing
                ext_perimeter_spacing as f64 + half_spacing
            } else {
                // Normal: half ext spacing plus half int spacing
                ext_perimeter_spacing as f64 / 2.0 + half_spacing
            }) as i64;

            // For the intenal perimeter threshold, the distance is the internal perimeter spacing expanded by the factor to cover rounding errors.
            let threshold_internal = perimeter_spacing;

            // Re-order extrusions based on distance
            // Alorithm will aggresively optimise for the appearance of the outermost perimeter
            ordered_extrusions = reorder_perimeters_by_proximity(&all_extrusions, &ordered_extrusions, threshold_external, threshold_internal);
            sandwich_order_islands(&all_extrusions, &mut ordered_extrusions);
        }

        // Skip steep overhang detection no reverse is specified
        let overhang_reverse = self.config.boolean("overhang_reverse");
        let mut steep_overhang_contour = !overhang_reverse;
        let mut steep_overhang_hole = !overhang_reverse;
        let mut loops = self.traverse_extrusions(&mut all_extrusions, &ordered_extrusions, &mut steep_overhang_contour, &mut steep_overhang_hole);
        if !loops.is_empty() {
            if overhang_reverse {
                reorient_perimeters(&mut loops, steep_overhang_contour, steep_overhang_hole, self.config.boolean("overhang_reverse_internal_only"));
            }
            self.defer_unsupported_loops(&mut loops);
        }

        let spacing = if perimeters_len == 1 { ext_perimeter_spacing2 } else { perimeter_spacing };

        if offset_ex(infill_contour.as_slice(), -((spacing as f64 / 2.) as f32)).is_empty() {
            infill_contour.clear(); // Infill region is too small, so let's filter it out.
        }

        // create one more offset to be used as boundary for fill
        // we offset by half the perimeter spacing (to get to the actual infill boundary)
        // and then we offset back and forth by half the infill spacing to only consider the
        // non-collapsing regions
        let inset = match loop_number {
            ..0 => 0,
            // one loop
            0 => ext_perimeter_spacing,
            // two or more loops?
            _ => perimeter_spacing,
        };
        let overlap = |key: &str| scale_(percent_abs_value(self.config.float(key), unscale_(inset as f64))) as i64;
        let top_inset = overlap("top_bottom_infill_wall_overlap");
        let inset = if is_topmost_layer || is_bottom_layer { top_inset } else { overlap("infill_wall_overlap") };

        // simplify infill contours according to resolution
        let mut pp = Polygons::new();
        for ex in &infill_contour {
            pp.extend(simplify_p(ex, self.m_scaled_resolution));
        }
        let not_filled_exp = union_ex_polygons(&pp);
        // collapse too narrow infill areas
        let min_perimeter_infill_spacing = (solid_infill_spacing as f64 * (1. - INSET_OVERLAP_TOLERANCE)) as i64;

        let shrink = ((-min_perimeter_infill_spacing) as f64 / 2.) as f32;
        let mut infill = offset2_ex(not_filled_exp.as_slice(), shrink, (inset as f64 + min_perimeter_infill_spacing as f64 / 2.) as f32);
        // append infill areas to fill_surfaces
        if !top_expolygons.is_empty() {
            infill = union_ex_2(&infill, &offset_ex(top_expolygons.as_slice(), top_inset as f64 as f32));
        }

        // BBS: get the no-overlap infill expolygons
        let mut no_overlap = offset2_ex(not_filled_exp.as_slice(), shrink, (min_perimeter_infill_spacing as f64 / 2.) as f32);
        if !top_expolygons.is_empty() {
            no_overlap = union_ex_2(&no_overlap, &top_expolygons);
        }
        ArachneSurfaceResult { loops, infill, no_overlap }
    }
}

/// `union_ex(const ExPolygons &subject, const Polygons &subject2)`
fn union_ex_expolygons_polygons(subject: &[ExPolygon], subject2: &Polygons) -> ExPolygons {
    use libslic3r::clipper_utils::cpp::UnionEx;
    subject.union_ex(subject2.as_slice())
}
