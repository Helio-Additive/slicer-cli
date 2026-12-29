//! OrcaSlicer's `ClipperUtils.cpp` and `ClipperUtils.hpp`. It has no ClipperLib: every polygon operation runs on
//! Clipper2 2.0.1 (`clipper2`), and the functions here make that library answer in Clipper1's terms.
//!
//! The overloads of ClipperUtils.hpp are the shared ones, `libslic3r::clipper_utils::cpp`; they ask
//! [`OrcaClipperUtils`] (the trait [`Clipper2Utils`]) instead of ClipperLib. The calls with their default
//! arguments are Snapmaker Orca's, re-exported below. Here are the functions of the two anonymous namespaces and
//! what OrcaSlicer added to the header.

use libslic3r::clipper::{libcxx_sort, ClipType, EndType, JoinType, PolyFillType};
use clipper2::{self as c2, Clipper64, ClipperOffset, Path64, Paths64, Point64, PolyPath64, PolyTree64, Rect64};
use libslic3r::clipper_utils::cpp::{
    clip_clipper_polygon_with_subject_bbox, ClipClipperPolygons, Clipper2Utils, ExPolygonsProvider, Expand, MultiPointsProvider, Provider, CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR,
    DEFAULT_JOIN_TYPE,
};
use libslic3r::geometry::area_polygons;
use libslic3r::geometry::polygon::{contains_polygon, polygons_simplify};
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Line, Point, Polygon, Polygons, Polyline, Polylines, Vec2d};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::Coord;
use std::collections::HashMap;

pub use libslic3r::clipper_utils::cpp::{CLIPPER_SAFETY_OFFSET, DEFAULT_MITER_LIMIT};
pub use libslic3r::clipper_utils::ApplySafetyOffset;
pub use libslic3r_snapmaker::clipper_utils::*;

/// libslic3r.h:109 `SCALED_EPSILON`
fn scaled_epsilon() -> f64 {
    EPSILON / scaling_factor()
}

/// ClipperUtils.cpp:161-169
fn to_c2_clip(clip_type: ClipType) -> c2::ClipType {
    match clip_type {
        ClipType::ctIntersection => c2::ClipType::Intersection,
        ClipType::ctUnion => c2::ClipType::Union,
        ClipType::ctDifference => c2::ClipType::Difference,
        ClipType::ctXor => c2::ClipType::Xor,
    }
}

/// ClipperUtils.cpp:171-179
fn to_c2_fill(fill_type: PolyFillType) -> c2::FillRule {
    match fill_type {
        PolyFillType::pftEvenOdd => c2::FillRule::EvenOdd,
        PolyFillType::pftNonZero => c2::FillRule::NonZero,
        PolyFillType::pftPositive => c2::FillRule::Positive,
        PolyFillType::pftNegative => c2::FillRule::Negative,
    }
}

/// ClipperUtils.cpp:181-188
fn to_c2_join(join_type: JoinType) -> c2::JoinType {
    match join_type {
        JoinType::jtSquare => c2::JoinType::Square,
        JoinType::jtRound => c2::JoinType::Round,
        JoinType::jtMiter => c2::JoinType::Miter,
    }
}

/// ClipperUtils.cpp:190-199
fn to_c2_end(end_type: EndType) -> c2::EndType {
    match end_type {
        EndType::etClosedPolygon => c2::EndType::Polygon,
        EndType::etClosedLine => c2::EndType::Joined,
        EndType::etOpenSquare => c2::EndType::Square,
        EndType::etOpenRound => c2::EndType::Round,
        EndType::etOpenButt => c2::EndType::Butt,
    }
}

/// `to_paths64()` of one path.
fn to_path64(points: &[Point]) -> Path64 {
    points.iter().map(|pt| Point64::new(pt.x, pt.y)).collect()
}

/// ClipperUtils.cpp:225-253 `template<class PathT> bool append_offset_path(C2::Paths64 &out, const PathT &path, double
/// shortest, C2::EndType end)`: drops vertices closer than `shortest` to the last kept one, like Clipper1's
/// ShortestEdgeLength.
fn append_offset_path(out: &mut Paths64, path: &[Point64], shortest: f64, end: c2::EndType) -> bool {
    let Some(mut high) = path.len().checked_sub(1) else { return false };
    let shortest2 = shortest * shortest;
    let same = |a: &Point64, b: &Point64| {
        let dx = (a.x - b.x) as f64;
        let dy = (a.y - b.y) as f64;
        if shortest2 > 0. {
            dx.mul_add(dx, dy * dy) < shortest2
        } else {
            dx == 0. && dy == 0.
        }
    };
    if end == c2::EndType::Polygon || end == c2::EndType::Joined {
        while high > 0 && same(&path[high], &path[0]) {
            high -= 1;
        }
    }
    let mut dst = Path64::with_capacity(high + 1);
    dst.push(path[0]);
    let mut last = 0;
    for i in 1..=high {
        if !same(&path[i], &path[last]) {
            dst.push(path[i]);
            last = i;
        }
    }
    if end == c2::EndType::Polygon && dst.len() < 3 {
        return false;
    }
    out.push(dst);
    true
}

/// ClipperUtils.cpp:255-262 `inline Points c2_to_points(const C2::Path64 &path)`.
fn c2_to_points(path: &Path64) -> Vec<Point> {
    path.iter().map(|pt| Point::new(pt.x, pt.y)).collect()
}

/// ClipperUtils.cpp:264-271 `Polygons c2_to_polygons(const C2::Paths64 &paths)`.
pub fn c2_to_polygons(paths: &Paths64) -> Polygons {
    paths.iter().map(|path| Polygon::from_points(c2_to_points(path))).collect()
}

/// ClipperUtils.cpp:273-280 `Polylines c2_to_polylines(const C2::Paths64 &paths)`.
fn c2_to_polylines(paths: &Paths64) -> Polylines {
    paths.iter().map(|path| Polyline::from_points(c2_to_points(path))).collect()
}

/// ClipperUtils.cpp:292-325 `void c2_append_expolygons(const C2::PolyPath64 &outer, ExPolygons &out, std::vector<const
/// C2::Path64*> &stray_holes)`. Clipper2 sometimes puts a path at the wrong level of its PolyTree: a hole beside the outer
/// path around it instead of under it, or an island at the level of holes. Taken as they are, a misplaced hole
/// becomes a clockwise contour and its outer an expolygon that covers it. So the orientation of a path decides its
/// role: a clockwise path where a contour belongs is collected in `stray_holes`, for `c2_attach_stray_holes()` to
/// give to the contour around it.
fn c2_append_expolygons<'t>(outer: &'t PolyPath64, out: &mut ExPolygons, stray_holes: &mut Vec<&'t Path64>) {
    if c2::area(outer.polygon()) < 0. {
        stray_holes.push(outer.polygon());
        for island in outer.iter() {
            c2_append_expolygons(island, out, stray_holes);
        }
        return;
    }
    let idx = out.len();
    out.push(ExPolygon::new(Polygon::from_points(c2_to_points(outer.polygon()))));
    for child in outer.iter() {
        if c2::area(child.polygon()) > 0. {
            c2_append_expolygons(child, out, stray_holes);
        } else {
            out[idx].holes.push(Polygon::from_points(c2_to_points(child.polygon())));
            // Islands inside the hole.
            for island in child.iter() {
                c2_append_expolygons(island, out, stray_holes);
            }
        }
    }
}

/// ClipperUtils.cpp:327-342 `bool path_encloses(const Polygon &outer, const Polygon &inner)`: whether `outer` encloses `inner`,
/// two paths of one Clipper2 result. Such paths don't cross, they only touch, and rounding both to the grid leaves a
/// touching vertex up to about 1.5 units across the other path. So a vertex of `inner` that close to `outer` doesn't
/// count, the first vertex clear of it decides, and a path touching at every vertex goes by a point strictly
/// inside it. A hole closely hugging an island inside it would pass, so callers skip any outer no larger than inner.
fn path_encloses(outer: &Polygon, inner: &Polygon) -> bool {
    // The rounding of the two paths, and of the projection Polygon::on_boundary() measures to.
    const TOUCHING: f64 = 3.;
    for pt in &inner.points {
        if !outer.on_boundary(pt, TOUCHING) {
            return contains_polygon(outer, pt, true);
        }
    }
    interior_point(inner).is_some_and(|pt| contains_polygon(outer, &pt, true))
}

/// The smallest box around the points.
fn extents(points: &[Point]) -> (Point, Point) {
    let mut min = points[0];
    let mut max = points[0];
    for pt in points {
        min = Point::new(min.x.min(pt.x), min.y.min(pt.y));
        max = Point::new(max.x.max(pt.x), max.y.max(pt.y));
    }
    (min, max)
}

/// ClipperUtils.cpp:344-386 `void c2_attach_stray_holes(ExPolygons &out, size_t first, const std::vector<const C2::Path64*>
/// &stray_holes)`: gives each stray hole to the innermost of the contours `out[first..]` around it. Contours of a Clipper2
/// result don't cross, so those around a hole are nested and the innermost one is the smallest: candidates are
/// tried smallest first, from the first one larger than the hole.
///
/// The C++ finds the contours whose box contains the hole's with a tree of the boxes; here every box is looked at.
/// The candidates are sorted before they are used, so the order in which they are found makes no difference.
fn c2_attach_stray_holes(out: &mut ExPolygons, first: usize, stray_holes: &[&Path64]) {
    if stray_holes.is_empty() {
        return;
    }
    // AABBTreeIndirect.hpp:231-234: a box in the tree is larger by SCALED_EPSILON on each side.
    let inflated = scaled_epsilon() as Coord;
    let bboxes: Vec<(Point, Point)> = out[first..].iter().map(|expoly| extents(&expoly.contour.points)).collect();
    // Contour areas, computed when a contour first becomes a candidate.
    let mut areas = vec![0.; out.len()];
    for &path in stray_holes {
        let hole = Polygon::from_points(c2_to_points(path));
        let hole_area = -c2::area(path);
        let (min, max) = extents(&hole.points);
        let mut candidates: Vec<usize> = (first..first + bboxes.len())
            .filter(|&idx| {
                let (bmin, bmax) = bboxes[idx - first];
                bmin.x - inflated <= min.x && bmin.y - inflated <= min.y && bmax.x + inflated >= max.x && bmax.y + inflated >= max.y
            })
            .collect();
        for &idx in &candidates {
            if areas[idx] == 0. {
                areas[idx] = out[idx].contour.area();
            }
        }
        ::libslic3r::libslic3r::std_sort_ties(&mut candidates, |&a, &b| areas[a] < areas[b]);
        let larger = candidates.partition_point(|&idx| !(hole_area < areas[idx]));
        match candidates[larger..].iter().find(|&&idx| path_encloses(&out[idx].contour, &hole)) {
            // Nothing around it: keep the path as Clipper2 returned it.
            None => out.push(ExPolygon::new(hole)),
            Some(&idx) => out[idx].holes.push(hole),
        }
    }
}

/// ClipperUtils.cpp:388-401 `ExPolygons c2_to_expolygons(const C2::PolyTree64 &tree)`.
pub fn c2_to_expolygons(tree: &PolyTree64) -> ExPolygons {
    let mut out = ExPolygons::new();
    let mut stray_holes = Vec::new();
    for outer in tree.iter() {
        c2_append_expolygons(outer, &mut out, &mut stray_holes);
    }
    c2_attach_stray_holes(&mut out, 0, &stray_holes);
    out
}

/// What an operation writes to: `C2::Paths64` or `C2::PolyTree64`, the `TOut` of the templates.
trait Output: Default {
    fn clip(&mut self, clipper: &mut Clipper64, clip_type: c2::ClipType, fill: c2::FillRule);
    fn offset(&mut self, co: &mut ClipperOffset, delta: f64);
}
impl Output for Paths64 {
    fn clip(&mut self, clipper: &mut Clipper64, clip_type: c2::ClipType, fill: c2::FillRule) {
        clipper.execute(clip_type, fill, self);
    }
    fn offset(&mut self, co: &mut ClipperOffset, delta: f64) {
        co.execute(delta, self);
    }
}
impl Output for PolyTree64 {
    fn clip(&mut self, clipper: &mut Clipper64, clip_type: c2::ClipType, fill: c2::FillRule) {
        clipper.execute_tree(clip_type, fill, self);
    }
    fn offset(&mut self, co: &mut ClipperOffset, delta: f64) {
        co.execute_tree(delta, self);
    }
}

/// ClipperUtils.cpp:403-413 `template<class TOut> void c2_clip(..)`.
fn c2_clip<O: Output>(clip_type: c2::ClipType, subject: &Paths64, clip: &Paths64, fill: c2::FillRule) -> O {
    let mut clipper = Clipper64::new();
    // Clipper2 keeps collinear vertices by default, Clipper1 removed them.
    clipper.set_preserve_collinear(false);
    clipper.add_subject(subject);
    if !clip.is_empty() {
        clipper.add_clip(clip);
    }
    let mut out = O::default();
    out.clip(&mut clipper, clip_type, fill);
    out
}

/// ClipperUtils.cpp:415-425 `Polylines c2_clip_open(C2::ClipType type, const C2::Paths64 &subject, const C2::Paths64 &clip)`.
fn c2_clip_open(clip_type: c2::ClipType, subject: &Paths64, clip: &Paths64) -> Polylines {
    let mut clipper = Clipper64::new();
    clipper.set_preserve_collinear(false);
    clipper.add_open_subject(subject);
    if !clip.is_empty() {
        clipper.add_clip(clip);
    }
    let (mut closed, mut open) = (Paths64::new(), Paths64::new());
    clipper.execute_open(clip_type, c2::FillRule::NonZero, &mut closed, &mut open);
    c2_to_polylines(&open)
}

/// `std::min(a, b)` and `std::max(a, b)` of doubles.
fn std_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
fn std_max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// ClipperUtils.cpp:427-438 `void c2_offset_setup(..)`. Clipper1 semantics: miter limit at least 2, arc tolerance (also for
/// round caps) at most a quarter of the offset. Without a round join, a positive `cap_tolerance` replaces Clipper1's
/// 0.25 for the round caps.
fn c2_offset_setup(co: &mut ClipperOffset, delta: f32, join_type: JoinType, miter_limit: f64, cap_tolerance: f64) {
    let max_arc_tolerance = delta.abs() as f64 * 0.25;
    if join_type == JoinType::jtRound {
        co.set_arc_tolerance(if miter_limit > 0. { std_min(miter_limit, max_arc_tolerance) } else { 0.25 });
    } else {
        co.set_miter_limit(std_max(miter_limit, 2.));
        co.set_arc_tolerance(std_min(if cap_tolerance > 0. { cap_tolerance } else { 0.25 }, max_arc_tolerance));
    }
}

/// ClipperUtils.cpp:440-456 `bool c2_offset_as_group(const C2::Paths64 &paths, const std::vector<double> &areas)`: a single group
/// offsets like Clipper1's path by path offset only if every CW path is a hole of a CCW path.
fn c2_offset_as_group(paths: &Paths64, areas: &[f64]) -> bool {
    let contours: Vec<Rect64> = paths.iter().zip(areas).filter(|(_, &area)| area > 0.).map(|(path, _)| c2::get_bounds(path)).collect();
    for (path, &area) in paths.iter().zip(areas) {
        if area < 0. {
            let hole = c2::get_bounds(path);
            if !contours.iter().any(|r| r.left < hole.left && r.right > hole.right && r.top < hole.top && r.bottom > hole.bottom) {
                return false;
            }
        }
    }
    true
}

/// ClipperUtils.cpp:458-489 `template<class TOut> void c2_offset_closed_paths(..)`.
fn c2_offset_closed_paths<O: Output>(paths: Paths64, delta: f32, join_type: JoinType, miter_limit: f64) -> O {
    let areas: Vec<f64> = paths.iter().map(c2::area).collect();
    let mut co = ClipperOffset::default();
    c2_offset_setup(&mut co, delta, join_type, miter_limit, 0.);
    let mut out = O::default();
    if c2_offset_as_group(&paths, &areas) {
        // Clipper2 would grow degenerate paths even for a negative offset.
        if delta < 0. && areas.iter().all(|&a| a == 0.) {
            return out;
        }
        co.add_paths(&paths, to_c2_join(join_type), c2::EndType::Polygon);
        out.offset(&mut co, delta as f64);
        return out;
    }
    let mut offsetted = Paths64::new();
    for (path, &area) in paths.iter().zip(&areas) {
        if area == 0. && delta < 0. {
            continue;
        }
        co.clear();
        co.add_path(path, to_c2_join(join_type), c2::EndType::Polygon);
        // Clipper2 reverses a lone CW path, so the flipped sign shrinks it as a hole.
        let mut single = Paths64::new();
        co.execute(if area < 0. { -delta } else { delta } as f64, &mut single);
        offsetted.append(&mut single);
    }
    c2_clip(c2::ClipType::Union, &offsetted, &Paths64::new(), if delta > 0. { c2::FillRule::NonZero } else { c2::FillRule::Positive })
}

/// `std::abs(delta * ClipperOffsetShortestEdgeFactor)`
fn shortest_edge(delta: f32) -> f64 {
    (delta as f64 * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR).abs()
}

/// ClipperUtils.cpp:491-500 `template<class PathsT, class TOut> void c2_offset_closed(..)`.
fn c2_offset_closed<O: Output>(src: &Paths64, delta: f32, join_type: JoinType, miter_limit: f64) -> O {
    let shortest = shortest_edge(delta);
    let mut paths = Paths64::with_capacity(src.len());
    for path in src {
        append_offset_path(&mut paths, path, shortest, c2::EndType::Polygon);
    }
    c2_offset_closed_paths(paths, delta, join_type, miter_limit)
}

/// ClipperUtils.cpp:502-508 `template<class PathsProvider, class TOut> void c2_offset2_closed(..)`.
fn c2_offset2_closed<O: Output>(src: &Paths64, delta1: f32, delta2: f32, join_type: JoinType, miter_limit: f64) -> O {
    let first: Paths64 = c2_offset_closed(src, delta1, join_type, miter_limit);
    c2_offset_closed(&first, delta2, join_type, miter_limit)
}

/// ClipperUtils.cpp:515-546 `template<class ExPolygonRange, class TOut> void c2_offset_expolygons(..)`. Clipper1 ignored the
/// orientation of expolygons, a single group needs CCW contours and CW holes.
fn c2_offset_expolygons<O: Output>(src: &[&ExPolygon], delta: f32, join_type: JoinType, miter_limit: f64) -> O {
    let shortest = shortest_edge(delta);
    let mut paths = Paths64::new();
    for expoly in src {
        if !append_offset_path(&mut paths, &to_path64(&expoly.contour.points), shortest, c2::EndType::Polygon) {
            continue;
        }
        let area = c2::area(&paths[paths.len() - 1]);
        if area == 0. {
            // A degenerate contour vanishes when shrunk and encloses no hole when grown.
            if delta < 0. {
                paths.pop();
            }
            continue;
        } else if area < 0. {
            let last = paths.len() - 1;
            paths[last].reverse();
        }
        for hole in &expoly.holes {
            if append_offset_path(&mut paths, &to_path64(&hole.points), shortest, c2::EndType::Polygon) {
                let last = paths.len() - 1;
                let area = c2::area(&paths[last]);
                if area == 0. {
                    paths.pop();
                } else if area > 0. {
                    paths[last].reverse();
                }
            }
        }
    }
    let mut co = ClipperOffset::default();
    c2_offset_setup(&mut co, delta, join_type, miter_limit, 0.);
    co.add_paths(&paths, to_c2_join(join_type), c2::EndType::Polygon);
    let mut out = O::default();
    out.offset(&mut co, delta as f64);
    out
}

/// ClipperUtils.cpp:585-594 `template<class PathsProvider> C2::Paths64 c2_clip_paths(PathsProvider &&clip, ApplySafetyOffset
/// do_safety_offset)`.
fn c2_clip_paths(clip: &Paths64, do_safety_offset: ApplySafetyOffset) -> Paths64 {
    if do_safety_offset == ApplySafetyOffset::No {
        return clip.clone();
    }
    c2_offset_closed(clip, CLIPPER_SAFETY_OFFSET, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT)
}

/// ClipperUtils.cpp:1223-1301 `static void traverse_pt_outside_in(const std::vector<const C2::PolyPath64*> &nodes, bool holes,
/// Polygons *retval)`: chains the loops of one level of the tree, each followed by the loops under it, depth first.
/// Clipper2 may put a loop beside the loop around it instead of under it, out of the nesting order the callers rely
/// on. So a loop whose orientation doesn't fit its level goes under the smallest loop of the level around it, and
/// stays where it is if none is.
fn traverse_pt_outside_in(nodes: &[&PolyPath64], holes: bool, retval: &mut Polygons) {
    struct Loop<'t> {
        node: &'t PolyPath64,
        area: f64,
        // The loops to traverse under this one: its children, then the misplaced loops it takes in.
        next: Vec<&'t PolyPath64>,
        moved: bool,
    }
    let mut fitting: Vec<usize> = Vec::new();
    let mut misfits: Vec<usize> = Vec::new();
    let mut loops: Vec<Loop> = Vec::with_capacity(nodes.len());
    for node in nodes {
        let area = c2::area(node.polygon());
        if (area < 0.) == holes {
            fitting.push(loops.len());
        } else {
            misfits.push(loops.len());
        }
        loops.push(Loop { node, area, next: node.iter().collect(), moved: false });
    }
    if !misfits.is_empty() {
        // Candidates are tried smallest first, from the first one larger than the misplaced loop (see path_encloses()).
        ::libslic3r::libslic3r::std_sort_ties(&mut fitting, |&a, &b| loops[a].area.abs() < loops[b].area.abs());
        let bounds: Vec<Rect64> = loops.iter().map(|l| c2::get_bounds(l.node.polygon())).collect();
        // `around.left - SCALED_EPSILON > box.left` and the like are comparisons of doubles.
        let eps = scaled_epsilon();
        for misfit in misfits {
            let bbox = &bounds[misfit];
            let inner = Polygon::from_points(c2_to_points(loops[misfit].node.polygon()));
            for &idx in &fitting {
                // The slack of a vertex rounded across the candidate, as in c2_attach_stray_holes().
                let around = &bounds[idx];
                if loops[idx].area.abs() <= loops[misfit].area.abs()
                    || around.left as f64 - eps > bbox.left as f64
                    || (around.right as f64 + eps) < bbox.right as f64
                    || around.top as f64 - eps > bbox.top as f64
                    || (around.bottom as f64 + eps) < bbox.bottom as f64
                {
                    continue;
                }
                let outer = Polygon::from_points(c2_to_points(loops[idx].node.polygon()));
                if path_encloses(&outer, &inner) {
                    let node = loops[misfit].node;
                    loops[idx].next.push(node);
                    loops[misfit].moved = true;
                    break;
                }
            }
        }
    }

    // Chain the loops staying on this level, push results recursively.
    let staying: Vec<usize> = (0..loops.len()).filter(|&i| !loops[i].moved).collect();
    let ordering_points: Vec<Point> = staying.iter().map(|&i| loops[i].node.polygon()[0]).map(|pt| Point::new(pt.x, pt.y)).collect();
    //FIXME pass the last point to chain_points?
    for idx in libslic3r::shortest_path::chain_points(&ordering_points, None) {
        let l = &loops[staying[idx]];
        let mut polygon = Polygon::from_points(c2_to_points(l.node.polygon()));
        if l.area < 0. {
            // Orient a hole, which is clockwise oriented, to CCW.
            polygon.points.reverse();
        }
        retval.push(polygon);
        traverse_pt_outside_in(&l.next, l.area > 0., retval);
    }
}

/// ClipperUtils.cpp:1367-1474 `Points mittered_offset_path_scaled(const Points &contour, const std::vector<float> &deltas, double
/// miter_limit)`.
pub fn mittered_offset_path_scaled(contour: &[Point], deltas: &[f32], mut miter_limit: f64) -> Vec<Point> {
    debug_assert!(contour.len() == deltas.len());
    let mut out: Vec<Point> = Vec::new();
    // Eigen's operators are functions of their own, so clang fuses no product of them into a sum; it fuses `cross2()`, which is
    // written in scalars. Gate MITTERED_OFFSET_EIGEN (`=0`: fused, as before).
    let fused = !libslic3r::faithful_gate("MITTERED_OFFSET_EIGEN");
    let madd = |a: f64, b: f64, c: f64| if fused { a.mul_add(b, c) } else { a * b + c };
    if deltas.len() > 2 {
        out.reserve(contour.len() * 2);
        // Clamp miter limit to 2.
        miter_limit = if miter_limit > 2. { 2. / (miter_limit * miter_limit) } else { 0.5 };

        // perpenduclar vector
        let perp = |v: Vec2d| Vec2d::new(v.y, -v.x);
        // Add a new point to the output, rounded to coord_t.
        let mut add_offset_point = |pt: Vec2d| {
            let x = pt.x + (0.5 - (pt.x < 0.) as i32 as f64);
            let y = pt.y + (0.5 - (pt.y < 0.) as i32 as f64);
            out.push(Point::new(x as Coord, y as Coord));
        };
        // A point plus a vector times a scalar.
        let along = |pt: Vec2d, v: Vec2d, s: f64| Vec2d::new(madd(v.x, s, pt.x), madd(v.y, s, pt.y));
        let sub = |a: Vec2d, b: Vec2d| Vec2d::new(a.x - b.x, a.y - b.y);
        let norm2 = |v: Vec2d| madd(v.x, v.x, v.y * v.y);
        let normalized = |v: Vec2d| {
            let z = norm2(v);
            if z > 0. {
                let n = z.sqrt();
                Vec2d::new(v.x / n, v.y / n)
            } else {
                v
            }
        };
        let to_d = |p: Point| Vec2d::new(p.x as f64, p.y as f64);

        // Minimum edge length, squared.
        let max_delta = deltas.iter().copied().reduce(|a, b| if a < b { b } else { a }).unwrap();
        let lmin = max_delta as f64 * CLIPPER_OFFSET_SHORTEST_EDGE_FACTOR;
        let l2min = lmin * lmin;
        // Minimum angle to consider two edges to be parallel. Implementation equal to Clipper.
        let sin_min_parallel = 1.;

        // Find the last point further from pt by l2min.
        let mut pt = to_d(contour[0]);
        let mut iprev = contour.len() - 1;
        let mut ptprev = Vec2d::new(0., 0.);
        while iprev > 0 {
            ptprev = to_d(contour[iprev]);
            if norm2(sub(ptprev, pt)) > l2min {
                break;
            }
            iprev -= 1;
        }

        if iprev != 0 {
            let ilast = iprev;
            // Normal to the (pt - ptprev) segment.
            let mut nprev = normalized(perp(sub(pt, ptprev)));
            let mut i = 0;
            loop {
                // Find the next point further from pt by l2min.
                let mut j = i + 1;
                let mut ptnext = Vec2d::new(0., 0.);
                while j <= ilast {
                    ptnext = to_d(contour[j]);
                    let l2 = norm2(sub(ptnext, pt));
                    if l2 > l2min {
                        break;
                    }
                    j += 1;
                }
                if j > ilast {
                    debug_assert!(i <= ilast);
                    // If the last edge is too short, merge it with the previous edge.
                    i = ilast;
                    ptnext = to_d(contour[0]);
                }

                // Normal to the (ptnext - pt) segment.
                let nnext = normalized(perp(sub(ptnext, pt)));

                let delta = deltas[i] as f64;
                // `cross2(nprev, nnext)`: v1.x() * v2.y() - v1.y() * v2.x()
                let sin_a = nprev.x.mul_add(nnext.y, -(nprev.y * nnext.x)).clamp(-1., 1.);
                let convex = sin_a * delta;
                if convex <= -sin_min_parallel {
                    // Concave corner.
                    add_offset_point(along(pt, nprev, delta));
                    add_offset_point(pt);
                    add_offset_point(along(pt, nnext, delta));
                } else {
                    let dot = madd(nprev.x, nnext.x, nprev.y * nnext.y);
                    if convex < sin_min_parallel && dot > 0. {
                        // Nearly parallel.
                        add_offset_point(if dot > 0. { along(pt, nprev, delta) } else { pt });
                    } else {
                        // Convex corner, possibly extremely sharp if convex < sin_min_parallel.
                        let r = 1. + dot;
                        if r >= miter_limit {
                            add_offset_point(along(pt, Vec2d::new(nprev.x + nnext.x, nprev.y + nnext.y), delta / r));
                        } else {
                            let dx = (sin_a.atan2(dot) / 4.).tan();
                            let (pp, pn) = (perp(nprev), perp(nnext));
                            let v1 = Vec2d::new(madd(-pp.x, dx, nprev.x), madd(-pp.y, dx, nprev.y));
                            let v2 = along(nnext, pn, dx);
                            add_offset_point(along(pt, v1, delta));
                            add_offset_point(along(pt, v2, delta));
                        }
                    }
                }

                if i == ilast {
                    break;
                }

                nprev = nnext;
                pt = ptnext;
                i = j;
            }
        }
    }
    out
}

/// ClipperUtils.cpp:1476-1511 `template<class TOut> static void variable_offset(..)`. Clipper1 united the raw contour
/// offsets with the positive rule and the raw hole offsets with the negative rule.
fn variable_offset<O: Output>(expoly: &ExPolygon, deltas: &[Vec<f32>], miter_limit: f64) -> O {
    let unite = |raw: Vec<Point>, fill: c2::FillRule| -> Paths64 {
        if raw.is_empty() {
            return Paths64::new();
        }
        c2_clip(c2::ClipType::Union, &vec![to_path64(&raw)], &Paths64::new(), fill)
    };
    // 1) Offset the outer contour.
    let contours = unite(mittered_offset_path_scaled(&expoly.contour.points, &deltas[0], miter_limit), c2::FillRule::Positive);
    // 2) Offset the holes one by one, collect the results.
    let mut holes = Paths64::with_capacity(expoly.holes.len());
    for (i, hole) in expoly.holes.iter().enumerate() {
        holes.append(&mut unite(mittered_offset_path_scaled(&hole.points, &deltas[1 + i], miter_limit), c2::FillRule::Negative));
    }
    // 3) Subtract holes from the contours.
    c2_clip(c2::ClipType::Difference, &contours, &holes, c2::FillRule::NonZero)
}

/// ClipperUtils.cpp:876-934 `std::optional<Point> interior_point(const Polygon &polygon)`: a grid point strictly inside the
/// polygon, or none if the polygon is at most a few units thick everywhere.
///
/// Between two consecutive heights of its vertices the polygon is a set of trapezoids, and the line through the middle
/// of that band meets no vertex and no horizontal edge: its crossings with the edges alternate into and out of the
/// polygon. So the bands are tried widest first, until the middle of the widest span on that line rounds to a
/// point strictly inside. A band under two units has no grid line inside it.
pub fn interior_point(polygon: &Polygon) -> Option<Point> {
    let mut heights: Vec<Coord> = polygon.points.iter().map(|pt| pt.y).collect();
    heights.sort_unstable();
    heights.dedup();
    let mut bands: Vec<(Coord, Coord)> = heights.windows(2).filter(|w| w[1] - w[0] >= 2).map(|w| (w[0], w[1])).collect();
    libslic3r::clipper::libcxx_sort(&mut bands, &mut |a: &(Coord, Coord), b: &(Coord, Coord)| a.1 - a.0 > b.1 - b.0);
    let n = polygon.points.len();
    for (low, high) in bands {
        let y = low + (high - low) / 2;
        let mut crossings: Vec<f64> = Vec::new();
        for i in 0..n {
            let a = polygon.points[if i == 0 { n - 1 } else { i - 1 }];
            let b = polygon.points[i];
            if (a.y > y) != (b.y > y) {
                crossings.push(a.x as f64 + (y - a.y) as f64 * (b.x - a.x) as f64 / (b.y - a.y) as f64);
            }
        }
        crossings.sort_by(f64::total_cmp);
        // Inside from the first crossing to the second, from the third to the fourth...
        let (mut left, mut right) = (0., 0.);
        for pair in crossings.chunks_exact(2) {
            if pair[1] - pair[0] > right - left {
                (left, right) = (pair[0], pair[1]);
            }
        }
        let pt = Point::new((0.5 * (left + right)).round() as Coord, y);
        if right > left && contains_polygon(polygon, &pt, false) {
            return Some(pt);
        }
    }
    None
}

/// The functions of ClipperUtils.cpp that the overloads of ClipperUtils.hpp come down to.
pub struct OrcaClipperUtils;

impl Clipper2Utils for OrcaClipperUtils {
    /// ClipperUtils.cpp:728-736 `_clipper()`, and the overloads with a fill rule of their own.
    fn clipper(&self, clip_type: ClipType, subject: &Paths64, clip: &Paths64, do_safety_offset: ApplySafetyOffset, fill_type: PolyFillType) -> Polygons {
        c2_to_polygons(&c2_clip(to_c2_clip(clip_type), subject, &c2_clip_paths(clip, do_safety_offset), to_c2_fill(fill_type)))
    }

    /// ClipperUtils.cpp:824-832 `_clipper_ex()`.
    fn clipper_ex(&self, clip_type: ClipType, subject: &Paths64, clip: &Paths64, do_safety_offset: ApplySafetyOffset, fill_type: PolyFillType) -> ExPolygons {
        c2_to_expolygons(&c2_clip(to_c2_clip(clip_type), subject, &c2_clip_paths(clip, do_safety_offset), to_c2_fill(fill_type)))
    }

    /// ClipperUtils.cpp:1024-1026 `_clipper_pl_open()`.
    fn clipper_pl_open(&self, clip_type: ClipType, subject: &Paths64, clip: &Paths64) -> Polylines {
        c2_clip_open(to_c2_clip(clip_type), subject, clip)
    }

    /// ClipperUtils.cpp:598-614 `offset(const Slic3r::Polygon &polygon, ..)`.
    fn offset_polygon(&self, polygon: &Path64, delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
        let mut paths = Paths64::new();
        if !append_offset_path(&mut paths, polygon, shortest_edge(delta), c2::EndType::Polygon) {
            return Polygons::new();
        }
        let area = c2::area(&paths[0]);
        if area == 0. && delta < 0. {
            return Polygons::new();
        }
        let mut co = ClipperOffset::default();
        c2_offset_setup(&mut co, delta, join_type, miter_limit, 0.);
        co.add_paths(&paths, to_c2_join(join_type), c2::EndType::Polygon);
        let mut out = Paths64::new();
        // A CW polygon shrinks as a hole and stays CW.
        co.execute(if area < 0. { -delta } else { delta } as f64, &mut out);
        c2_to_polygons(&out)
    }

    /// ClipperUtils.cpp:616-621 `offset(const Slic3r::Polygons &polygons, ..)`.
    fn offset_closed(&self, paths: &Paths64, delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
        c2_to_polygons(&c2_offset_closed(paths, delta, join_type, miter_limit))
    }

    /// ClipperUtils.cpp:622-627 `offset_ex(const Slic3r::Polygons &polygons, ..)`.
    fn offset_closed_ex(&self, paths: &Paths64, delta: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
        c2_to_expolygons(&c2_offset_closed(paths, delta, join_type, miter_limit))
    }

    /// ClipperUtils.cpp:502-508, 692-699, 721-748: `closing()` and `opening()`, with `- delta` for the shrinking step.
    fn offset2_closed(&self, paths: &Paths64, delta1: f32, delta2: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
        c2_to_polygons(&c2_offset2_closed(paths, delta1, delta2, join_type, miter_limit))
    }

    /// ClipperUtils.cpp:700-716 `closing_ex()`.
    fn offset2_closed_ex(&self, paths: &Paths64, delta1: f32, delta2: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
        c2_to_expolygons(&c2_offset2_closed(paths, delta1, delta2, join_type, miter_limit))
    }

    /// ClipperUtils.cpp:548-554 `c2_expolygons_offset()`.
    fn expolygons_offset(&self, expolygons: &[&ExPolygon], delta: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
        c2_to_polygons(&c2_offset_expolygons(expolygons, delta, join_type, miter_limit))
    }

    /// ClipperUtils.cpp:556-562 `c2_expolygons_offset_ex()`.
    fn expolygons_offset_ex(&self, expolygons: &[&ExPolygon], delta: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
        c2_to_expolygons(&c2_offset_expolygons(expolygons, delta, join_type, miter_limit))
    }

    /// ClipperUtils.cpp:664-670 `offset2()`.
    fn expolygons_offset2(&self, expolygons: &[&ExPolygon], delta1: f32, delta2: f32, join_type: JoinType, miter_limit: f64) -> Polygons {
        let first: Paths64 = c2_offset_expolygons(expolygons, delta1, join_type, miter_limit);
        c2_to_polygons(&c2_offset_closed(&first, delta2, join_type, miter_limit))
    }

    /// ClipperUtils.cpp:671-686 `offset2_ex()`.
    fn expolygons_offset2_ex(&self, expolygons: &[&ExPolygon], delta1: f32, delta2: f32, join_type: JoinType, miter_limit: f64) -> ExPolygons {
        let first: Paths64 = c2_offset_expolygons(expolygons, delta1, join_type, miter_limit);
        c2_to_expolygons(&c2_offset_closed(&first, delta2, join_type, miter_limit))
    }

    /// ClipperUtils.cpp:564-583 `c2_offset_lines()`.
    fn offset_lines(&self, paths: &Paths64, delta: f32, join_type: JoinType, miter_limit: f64, end_type: EndType, cap_tolerance: f64) -> Polygons {
        if end_type == EndType::etClosedPolygon {
            return self.offset_closed(paths, delta, join_type, miter_limit);
        }
        let end = to_c2_end(end_type);
        let shortest = shortest_edge(delta);
        let mut dst = Paths64::with_capacity(paths.len());
        for path in paths {
            append_offset_path(&mut dst, path, shortest, end);
        }
        let mut co = ClipperOffset::default();
        c2_offset_setup(&mut co, delta, join_type, miter_limit, cap_tolerance);
        co.add_paths(&dst, to_c2_join(join_type), end);
        let mut out = Paths64::new();
        co.execute(delta as f64, &mut out);
        c2_to_polygons(&out)
    }

    /// ClipperUtils.cpp:1303-1314 `Polygons union_pt_chained_outside_in(const Polygons &subject)`.
    fn union_pt_chained_outside_in(&self, subject: &Paths64) -> Polygons {
        let tree: PolyTree64 = c2_clip(c2::ClipType::Union, subject, &Paths64::new(), c2::FillRule::EvenOdd);
        let top_level: Vec<&PolyPath64> = tree.iter().collect();
        let mut retval = Polygons::new();
        traverse_pt_outside_in(&top_level, false, &mut retval);
        retval
    }

    /// ClipperUtils.cpp:1332-1342 `Polygons top_level_islands(const Slic3r::Polygons &polygons)`.
    fn top_level_islands(&self, polygons: &Paths64) -> Polygons {
        let tree: PolyTree64 = c2_clip(c2::ClipType::Union, polygons, &Paths64::new(), c2::FillRule::EvenOdd);
        // Convert only the top level islands to the output.
        tree.iter().map(|island| Polygon::from_points(c2_to_points(island.polygon()))).collect()
    }

    /// ClipperUtils.cpp:1513-1541 `variable_offset_inner()`, `variable_offset_outer()`.
    fn variable_offset(&self, expoly: &ExPolygon, deltas: &[Vec<f32>], miter_limit: f64) -> Polygons {
        c2_to_polygons(&variable_offset(expoly, deltas, miter_limit))
    }

    /// ClipperUtils.cpp:1543-1571 `variable_offset_outer_ex()`, `variable_offset_inner_ex()`.
    fn variable_offset_ex(&self, expoly: &ExPolygon, deltas: &[Vec<f32>], miter_limit: f64) -> ExPolygons {
        c2_to_expolygons(&variable_offset(expoly, deltas, miter_limit))
    }
}

/// ClipperUtils.cpp:1344-1365 `ExPolygons top_level_expolygons(const ExPolygons &expolygons, ExPolygons *nested)`: the top level
/// expolygons of the even-odd union; the ones nested in their holes go to `nested`.
pub fn top_level_expolygons(expolygons: &[ExPolygon], nested: Option<&mut ExPolygons>) -> ExPolygons {
    let mut paths = Paths64::new();
    for expoly in expolygons {
        paths.push(to_path64(&expoly.contour.points));
        paths.extend(expoly.holes.iter().map(|hole| to_path64(&hole.points)));
    }
    let tree: PolyTree64 = c2_clip(c2::ClipType::Union, &paths, &Paths64::new(), c2::FillRule::EvenOdd);
    let mut out = ExPolygons::with_capacity(tree.count());
    let mut islands: Vec<&PolyPath64> = Vec::new();
    for outer in tree.iter() {
        let mut expoly = ExPolygon::new(Polygon::from_points(c2_to_points(outer.polygon())));
        for hole in outer.iter() {
            expoly.holes.push(Polygon::from_points(c2_to_points(hole.polygon())));
            islands.extend(hole.iter());
        }
        out.push(expoly);
    }
    if let Some(nested) = nested {
        let first_nested = nested.len();
        let mut stray_holes = Vec::new();
        for island in islands {
            c2_append_expolygons(island, nested, &mut stray_holes);
        }
        c2_attach_stray_holes(nested, first_nested, &stray_holes);
    }
    out
}

/// ClipperUtils.cpp:1573-1582 `Pointfs make_counter_clockwise(const Pointfs& pointfs)`.
pub fn make_counter_clockwise(pointfs: &[Vec2d]) -> Vec<Vec2d> {
    let mut ps = pointfs.to_vec();
    if Polygon::new_scale(pointfs).is_clockwise() {
        ps.reverse();
    }
    ps
}

/// ClipperUtils.hpp:339-343 `struct ExPolygonsTile`: some of the ExPolygons, near each other, and their box.
#[derive(Debug, Clone, Default)]
pub struct ExPolygonsTile {
    pub members: Vec<usize>,
    pub bbox: BoundingBox,
}

/// ClipperUtils.cpp:904-930 `std::vector<ExPolygonsTile> tile_expolygons(const ExPolygons &expolygons, size_t per_tile)`
pub fn tile_expolygons(expolygons: &[ExPolygon], per_tile: usize) -> Vec<ExPolygonsTile> {
    let mut extent = BoundingBox::new();
    let mut bboxes = Vec::with_capacity(expolygons.len());
    for expoly in expolygons {
        let bbox = expoly.contour.bounding_box();
        extent.merge(&bbox);
        bboxes.push(bbox);
    }
    if !extent.is_defined() {
        return Vec::new();
    }
    let tiles = ((expolygons.len() as f64 / per_tile.max(1) as f64).sqrt() as Coord).clamp(1, 32);
    let size = extent.size();
    let (tile_w, tile_h) = ((size.x / tiles + 1).max(1), (size.y / tiles + 1).max(1));
    let mut out = vec![ExPolygonsTile::default(); (tiles * tiles) as usize];
    for (i, bbox) in bboxes.iter().enumerate() {
        let c = bbox.center();
        let row = ((c.y - extent.min.y) / tile_h).clamp(0, tiles - 1);
        let tile = &mut out[(row * tiles + ((c.x - extent.min.x) / tile_w).clamp(0, tiles - 1)) as usize];
        tile.members.push(i);
        tile.bbox.merge(bbox);
    }
    out.retain(|tile| !tile.members.is_empty());
    out
}

/// ClipperUtils.cpp:973-1005 `static ExPolygons clipper_ex_by_piece(ClipType clipType, const ExPolygons &subject, const Polygons
/// &clip, ApplySafetyOffset do_safety_offset)`
fn clipper_ex_by_piece(clip_type: ClipType, subject: &[ExPolygon], clip: &[Polygon], do_safety_offset: ApplySafetyOffset) -> ExPolygons {
    let clipper_ex = |subject: &[ExPolygon], clip: &[Polygon]| {
        OrcaClipperUtils.clipper_ex(clip_type, &ExPolygonsProvider::new(subject).to_paths64(), &MultiPointsProvider::new(clip).to_paths64(), do_safety_offset, PolyFillType::pftNonZero)
    };
    // A few dozen subject ExPolygons to a tile, each tile one Clipper call with the clip cut to the tile's box.
    let tiles = tile_expolygons(subject, 32);
    // One tile is the plain call: cutting the clip would only cost time.
    if tiles.len() <= 1 {
        return clipper_ex(subject, clip);
    }
    let clip_bboxes: Vec<BoundingBox> = clip.iter().map(Polygon::bounding_box).collect();
    let mut out = ExPolygons::new();
    for tile in &tiles {
        let local_subject: ExPolygons = tile.members.iter().map(|&i| subject[i].clone()).collect();
        // Grown so that the cut edges of the clip stay clear of the subject, also after the safety offset.
        let bbox = tile.bbox.inflated(scaled_epsilon());
        let local_clip: Polygons = clip
            .iter()
            .zip(&clip_bboxes)
            .filter(|(_, clip_bbox)| clip_bbox.overlap(&bbox))
            .map(|(polygon, _)| clip_clipper_polygon_with_subject_bbox(polygon, &bbox, false))
            .filter(|clipped| !clipped.points.is_empty())
            .collect();
        out.extend(clipper_ex(&local_subject, &local_clip));
    }
    out
}

/// ClipperUtils.cpp:1006-1007
pub fn diff_ex_by_piece(subject: &[ExPolygon], clip: &[Polygon], do_safety_offset: ApplySafetyOffset) -> ExPolygons {
    clipper_ex_by_piece(ClipType::ctDifference, subject, clip, do_safety_offset)
}

/// ClipperUtils.cpp:1008-1009
pub fn intersection_ex_by_piece(subject: &[ExPolygon], clip: &[Polygon], do_safety_offset: ApplySafetyOffset) -> ExPolygons {
    clipper_ex_by_piece(ClipType::ctIntersection, subject, clip, do_safety_offset)
}

/// ClipperUtils.cpp:751-769 `Polygons diff_expanded(const Polygons &subject, const Polygons &clip, float delta)`: the
/// difference with the expanded clip, empty at once where an expansion of the simplified clip covers the subject already.
pub fn diff_expanded(subject: &[Polygon], clip: &[Polygon], delta: f32) -> Polygons {
    if subject.is_empty() {
        return Polygons::new();
    }
    // Each path simplified on its own, and kept as it is where simplifying would turn a contour into a hole or back.
    let mut coarse = Polygons::new();
    for path in clip {
        let simplified = polygons_simplify(std::slice::from_ref(path), delta as f64 / 8.);
        if !simplified.is_empty() && (area_polygons(&simplified) > 0.) != path.is_counter_clockwise() {
            coarse.push(path.clone());
        } else {
            coarse.extend(simplified);
        }
    }
    // The miter limit argument of a round join is its arc tolerance.
    if diff(subject, coarse.as_slice().expand(0.7f32 * delta, JoinType::jtRound, 0.01 * delta as f64).as_slice()).is_empty() {
        return Polygons::new();
    }
    diff(subject, expand(clip, delta).as_slice())
}

/// ClipperUtils.cpp:777-778 `Polygons intersection(const Polygons &subject, const Polygons &clip, PolyFillType fill_type)`
pub fn intersection_fill(subject: &[Polygon], clip: &[Polygon], fill_type: PolyFillType) -> Polygons {
    OrcaClipperUtils.clipper(ClipType::ctIntersection, &MultiPointsProvider::new(subject).to_paths64(), &MultiPointsProvider::new(clip).to_paths64(), ApplySafetyOffset::No, fill_type)
}

/// ClipperUtils.hpp:330-332 `clip_clipper_polygons_with_subject_bbox()` without the entire polygons.
pub fn clip_near<C: ClipClipperPolygons + ?Sized>(src: &C, bbox: &BoundingBox) -> Polygons {
    src.clip_clipper_polygons_with_subject_bbox(bbox, false)
}

/// ClipperUtils.cpp:1126-1195 `void restore_source_path_order(const Slic3r::Polyline &source, Slic3r::Polylines &fragments)`.
/// Orca: Sort and orient open polyline fragments produced by clipping `source` with intersection_pl(), so that they run in the
/// same order and direction as the source polyline. Clipping creates new endpoints at the clip boundary, but it keeps the
/// interior source vertices intact, so a fragment's position on the source path is recovered exactly by looking its vertices up
/// in the source. Fragments without any surviving source vertex lie on a single source segment, found by a nearest-segment
/// search.
pub fn restore_source_path_order(source: &Polyline, fragments: &mut Polylines) {
    let src = &source.points;
    if src.len() < 2 || fragments.is_empty() {
        return;
    }

    let mut source_index: HashMap<Point, usize> = HashMap::with_capacity(src.len());
    for (i, pt) in src.iter().enumerate() {
        source_index.entry(*pt).or_insert(i);
    }

    // `(a).cast<double>().dot(b.cast<double>())`
    let dot = |a: Point, b: Point| a.x as f64 * b.x as f64 + a.y as f64 * b.y as f64;
    let sub = |a: Point, b: Point| Point::new(a.x - b.x, a.y - b.y);

    // Sort key: index of the source vertex where the fragment starts, then the signed
    // offset of the fragment's start from that vertex, to order multiple fragments cut
    // from one long source segment.
    let mut keys: Vec<(usize, f64)> = Vec::with_capacity(fragments.len());
    for pl in fragments.iter_mut() {
        let front = pl.points.iter().find_map(|pt| source_index.get(pt).copied());
        let back = pl.points.iter().rev().find_map(|pt| source_index.get(pt).copied());
        let (mut front, mut back, source_dir) = match (front, back) {
            (Some(front), Some(back)) => {
                let source_dir = sub(src[(back + 1).min(src.len() - 1)], src[if front > 0 { front - 1 } else { 0 }]);
                (front, back, source_dir)
            }
            _ => {
                // All vertices were created by clipping, thus the whole fragment lies on a
                // single source segment. Find that segment.
                let mut best = f64::MAX;
                let mut front = 0;
                for i in 0..src.len() - 1 {
                    let d = Line::distance_to_squared(pl.first_point(), src[i], src[i + 1]);
                    if d < best {
                        best = d;
                        front = i;
                    }
                }
                (front, front, sub(src[front + 1], src[front]))
            }
        };
        if front > back {
            pl.reverse();
            std::mem::swap(&mut front, &mut back);
        } else if front == back && dot(sub(pl.last_point(), pl.first_point()), source_dir) < 0. {
            pl.reverse();
        }
        let seg = sub(src[(front + 1).min(src.len() - 1)], src[front]);
        keys.push((front, dot(sub(pl.first_point(), src[front]), seg)));
    }

    let mut order: Vec<usize> = (0..fragments.len()).collect();
    libcxx_sort(&mut order, |&a: &usize, &b: &usize| keys[a] < keys[b]);
    *fragments = order.into_iter().map(|n| std::mem::take(&mut fragments[n])).collect();
}
