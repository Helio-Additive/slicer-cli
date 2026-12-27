//! WallRibs.cpp/.hpp of the pellet printers' overlay (from GingerSlicer): wall rib connectors (`single_path_wall_ribs`).
//!
//! Merges the wall loops of one island (outer wall + hole walls, given as their centerline polygons) into ONE closed extrusion
//! walk by inserting a "rib" at the closest approach of each loop to the growing merged walk (Prim-style). A rib is TWO link
//! segments staggered by one extrusion width, so the beads touch side by side but never share a centerline. Each spliced loop
//! gets a cut of one stagger length where the walk detours through the other loop. A rib that must START a column with nothing to
//! stand on gets a FOUNDATION BUTTRESS on the layers below (pellet_wall_ribs.rs).
//!
//! Not here: `WallRibStats`, which only counts for a debug print.

use crate::clipper_utils::*;
use crate::ex_polygon::contains;
use crate::fill_base::SCALED_EPSILON;
use crate::pellet_single_path::{distance, dot, squared_norm, vector, Vec2d};
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::clipper::libcxx_sort;
use libslic3r::geometry::{ExPolygon, Line, Point, Points, Polygon, PointF, Polygons};
use libslic3r::layer::WallRibMerge;
use libslic3r::Coord;

/// The attach points of a rib: on the walk and on the loop.
pub type Link = (Point, Point);

/// What the previous layer offers to stand on. A rib link is only accepted where every sampled point along it rests on one of
/// these ("void" = inside the part's outline but with nothing printed below, e.g. over sparse infill).
#[derive(Default)]
pub struct WallRibSupport {
    /// First object layer prints on the bed: everything is supported.
    pub first_layer: bool,
    /// The previous layer's rib corridors (a rib standing on yesterday's rib = the column).
    pub prev_corridors: Polygons,
    /// The previous layer's wall loop centerlines (a rib may land on a wall bead).
    pub prev_walls: Polygons,
    /// The previous layer's SOLID fill surfaces; sparse infill is NOT support.
    pub prev_solid: Vec<ExPolygon>,
}

/// Extra constraints on rib placement.
pub struct WallRibParams<'a> {
    /// Link separation = the extrusion line width (scaled).
    pub stagger: Coord,
    /// How much the rib quad is expanded into the corridor polygon (bead half width, scaled).
    pub corridor_offset: Coord,
    /// Loops farther apart than this stay unmerged. Scaled.
    pub max_link_length: Coord,
    /// Max per-layer drift of a rib column (scaled). When following the previous layer's anchor would require more, the anchor
    /// is ignored and the rib relocates.
    pub max_drift: Coord,
    /// Printed beads of the layer BEYOND the candidate loops themselves.
    pub extra_obstacles: &'a [Line],
    pub support: &'a WallRibSupport,
    /// Asked when a candidate link rests on nothing: may a foundation buttress be grown below the link?
    pub can_found: &'a dyn Fn(Point, Point) -> bool,
}

fn squared_distance(a: Point, b: Point) -> f64 {
    squared_norm(vector(a, b))
}

/// `(a + b) / 2`
pub(crate) fn middle(a: Point, b: Point) -> Point {
    Point::new((a.x + b.x) / 2, (a.y + b.y) / 2)
}

/// `a + (v * t).cast<coord_t>()`
pub(crate) fn moved(a: Point, v: Vec2d, t: f64) -> Point {
    Point::new(a.x + (v.0 * t) as Coord, a.y + (v.1 * t) as Coord)
}

fn truncated(p: PointF) -> Point {
    Point::new(p.x as Coord, p.y as Coord)
}

/// A position on a polygon: the point lies on the segment starting at vertex `seg`.
#[derive(Clone, Copy)]
struct PolyPos {
    seg: usize,
    pt: Point,
}

/// Advance `pos` along the polygon by arc length `dist`; `forward` follows the stored point order.
fn walk_along(poly: &Polygon, pos: PolyPos, mut dist: f64, forward: bool) -> PolyPos {
    let points = &poly.points;
    let n = points.len();
    let mut cur = pos;
    while dist > 0. {
        let target = points[if forward { (cur.seg + 1) % n } else { cur.seg }];
        let v = vector(cur.pt, target);
        let remaining = distance(cur.pt, target);
        if dist <= remaining {
            if remaining > 0. {
                cur.pt = moved(cur.pt, (v.0 / remaining, v.1 / remaining), dist);
            }
            return cur;
        }
        dist -= remaining;
        cur.pt = target;
        cur.seg = if forward { (cur.seg + 1) % n } else { (cur.seg + n - 1) % n };
        if !forward {
            cur.pt = points[(cur.seg + 1) % n];
        }
    }
    cur
}

/// Unit tangent of the polygon at `pos`, in traversal (stored) direction.
fn tangent_at(poly: &Polygon, pos: PolyPos) -> Vec2d {
    let (a, b) = (poly.points[pos.seg], poly.points[(pos.seg + 1) % poly.points.len()]);
    let (dir, len) = (vector(a, b), distance(a, b));
    if len > 0. {
        (dir.0 / len, dir.1 / len)
    } else {
        (1., 0.)
    }
}

/// Closest approach between two polygons: vertices of each projected onto the segments of the other. The distance and the two
/// matched positions.
fn closest_approach(a: &Polygon, b: &Polygon) -> (f64, PolyPos, PolyPos) {
    let mut best = (f64::MAX, PolyPos { seg: 0, pt: Point::new(0, 0) }, PolyPos { seg: 0, pt: Point::new(0, 0) });
    let dist_a = LinesDistancer::new(a.lines());
    for (seg, &pt) in b.points.iter().enumerate() {
        let (d, line_idx, nearest) = dist_a.distance_from_lines_extra::<false>(pt);
        if d.abs() < best.0 {
            best = (d.abs(), PolyPos { seg: line_idx, pt: truncated(nearest) }, PolyPos { seg, pt });
        }
    }
    let dist_b = LinesDistancer::new(b.lines());
    for (seg, &pt) in a.points.iter().enumerate() {
        let (d, line_idx, nearest) = dist_b.distance_from_lines_extra::<false>(pt);
        if d.abs() < best.0 {
            best = (d.abs(), PolyPos { seg, pt }, PolyPos { seg: line_idx, pt: truncated(nearest) });
        }
    }
    best
}

/// Project a free point onto the lines of a polygon.
fn project_onto(dist: &LinesDistancer, pt: Point) -> (f64, PolyPos) {
    let (d, seg, nearest) = dist.distance_from_lines_extra::<false>(pt);
    (d.abs(), PolyPos { seg, pt: truncated(nearest) })
}

fn append_dedup(points: &mut Points, p: Point) {
    if points.last().is_none_or(|&back| squared_distance(p, back) > SCALED_EPSILON * SCALED_EPSILON) {
        points.push(p);
    }
}

/// Once around the polygon from `from` to `to`, both included.
fn append_around(points: &mut Points, poly: &Polygon, from: PolyPos, to: PolyPos) {
    append_dedup(points, from.pt);
    let mut i = from.seg;
    loop {
        i = (i + 1) % poly.points.len();
        append_dedup(points, poly.points[i]);
        if i == to.seg {
            break;
        }
    }
    append_dedup(points, to.pt);
}

/// Guard against a closing point coincident with the first one.
fn closed_polygon(mut points: Points) -> Polygon {
    if points.len() > 1 && squared_distance(points[0], points[points.len() - 1]) <= SCALED_EPSILON * SCALED_EPSILON {
        points.pop();
    }
    Polygon::from_points(points)
}

/// Minimal distance between two segments that do not cross (endpoint-to-segment, 4 ways).
fn segment_distance(l1: &Line, l2: &Line) -> f64 {
    l1.distance_to(&l2.a).min(l1.distance_to(&l2.b)).min(l2.distance_to(&l1.a).min(l2.distance_to(&l1.b)))
}

/// Splice loop B into walk A through a rib at (p on A, q on B): the walk leaves A over one link, goes once around B, and returns
/// over a second link. Each loop gets a CUT of one stagger around its attach point so the links land in the cut gaps. Returns the
/// walk and the quad of the two links and the two cuts.
fn splice_one(a: &Polygon, p: PolyPos, b: &Polygon, mut q: PolyPos, stagger: Coord) -> (Polygon, Polygon) {
    let mut b = b.clone();
    // The links stay parallel (no X crossing) when the two curves run anti-parallel at the closest approach; if they run the same
    // way, traverse B in the opposite direction.
    let (ta, tb) = (tangent_at(a, p), tangent_at(&b, q));
    if dot(ta, tb) > 0. {
        let m = b.points.len();
        b.reverse();
        // Old segment j = [B[j], B[j+1]] becomes segment m-2-j (mod m) of the reversed polygon.
        q.seg = (2 * m - 2 - q.seg) % m;
    }

    // Cut on A = (u, v): the walk STARTS at v, runs forward all the way around A to u, leaves over link1 at u and returns to v
    // over link2. Cut on B = (w, e): the walk ENTERS B at e, runs forward around to w. The cuts are CENTERED on the attach points;
    // only when the centered pair comes out corner-degenerate fall back to the off-center placements.
    let stagger = stagger as f64;
    let h = 0.5 * stagger;
    let cut_a = [
        (walk_along(a, p, h, false), walk_along(a, p, h, true)), // centered on p
        (p, walk_along(a, p, stagger, true)),                    // cut after p
        (walk_along(a, p, stagger, false), p),                   // cut before p
    ];
    let cut_b = [
        (walk_along(&b, q, h, false), walk_along(&b, q, h, true)), // centered on q
        (walk_along(&b, q, stagger, false), q),                    // cut before q
        (q, walk_along(&b, q, stagger, true)),                     // cut after q
    ];

    // Among the cleanly separated placements take the most CENTERED one, separation only breaks ties; only when no placement is
    // clean (sharp-corner attach) fall back to the best-separated one.
    let clean = 0.8 * stagger;
    let off_of = [0., h, h];
    let placements = || (0..3).flat_map(|i| (0..3).map(move |j| (i, j)));
    let sep = |(i, j): (usize, usize)| {
        let ((u, v), (w, e)) = (cut_a[i], cut_b[j]);
        segment_distance(&Line::new(u.pt, e.pt), &Line::new(w.pt, v.pt))
    };
    let mut best = None;
    let (mut best_off, mut best_sep) = (f64::MAX, -1.);
    for at in placements().filter(|&at| sep(at) >= clean) {
        let off = off_of[at.0] + off_of[at.1];
        if off < best_off || (off == best_off && sep(at) > best_sep) {
            (best_off, best_sep, best) = (off, sep(at), Some(at));
        }
    }
    let (i, j) = best.unwrap_or_else(|| {
        let mut best = (0, 0);
        for at in placements() {
            if sep(at) > best_sep {
                (best_sep, best) = (sep(at), at);
            }
        }
        best
    });
    let ((u, v), (w, e)) = (cut_a[i], cut_b[j]);

    let mut out = Points::with_capacity(a.points.len() + b.points.len() + 4);
    append_around(&mut out, a, v, u);
    append_around(&mut out, &b, e, w);
    // The closing edge w->v of the polygon is the second link.
    (closed_polygon(out), Polygon::from_points(vec![u.pt, e.pt, w.pt, v.pt]))
}

/// Support test against the previous layer.
struct SupportTester<'a> {
    support: &'a WallRibSupport,
    wall_reach: f64,
    walls: Option<LinesDistancer>,
}

impl<'a> SupportTester<'a> {
    fn new(support: &'a WallRibSupport, wall_reach: f64) -> Self {
        let lines: Vec<Line> = support.prev_walls.iter().flat_map(|wall| wall.lines()).collect();
        Self { support, wall_reach, walls: (!lines.is_empty()).then(|| LinesDistancer::new(lines)) }
    }

    /// `corridors_count = false` restricts the test to REAL material of the previous layer.
    fn point_supported(&self, p: Point, corridors_count: bool) -> bool {
        (corridors_count && self.support.prev_corridors.iter().any(|c| c.contains(&p)))
            || self.support.prev_solid.iter().any(|e| contains(e, p, true))
            || self.walls.as_ref().is_some_and(|walls| walls.distance_from_lines::<false>(p).abs() <= self.wall_reach)
    }

    /// The whole link must rest on the previous layer; a single sub-bead gap is tolerated, anything longer is void.
    fn link_supported(&self, a: Point, b: Point, step: f64, corridors_count: bool) -> bool {
        if self.support.first_layer {
            return true;
        }
        let mut consecutive_unsupported = 0;
        for p in samples(a, b, step) {
            if self.point_supported(p, corridors_count) {
                consecutive_unsupported = 0;
            } else {
                consecutive_unsupported += 1;
                if consecutive_unsupported > 1 {
                    return false;
                }
            }
        }
        true
    }
}

/// Points on the segment a-b, its ends included, at most `step` apart.
fn samples(a: Point, b: Point, step: f64) -> impl Iterator<Item = Point> {
    let n = ((distance(a, b) / step).ceil() as i32 + 1).max(2);
    (0..n).map(move |i| moved(a, vector(a, b), i as f64 / (n - 1) as f64))
}

/// May a rib link / buttress stub NOT be extruded along the axis a-b among the layer's beads? `own_a` is the curve the segment
/// legitimately LEAVES at `a`, `own_b` the curve it legitimately LANDS on at `b`, `foreign` every other bead of the layer.
/// Illegal: CROSSING a foreign bead anywhere; crossing the own curves farther than one stagger from the respective attach;
/// RUNNING ALONG any bead: centerlines closer than ~one width for more than about a bead of length.
pub fn rib_segment_conflicts(a: Point, b: Point, stagger: Coord, own_a: &[Line], own_b: &[Line], foreign: &[Line]) -> bool {
    let link = Line::new(a, b);
    let sg = stagger as f64;
    let crosses_away_from = |own: &[Line], attach: Point| own.iter().any(|edge| link.intersection(edge).is_some_and(|hit| distance(attach, hit) > sg));
    if foreign.iter().any(|edge| link.intersection(edge).is_some()) || crosses_away_from(own_a, a) || crosses_away_from(own_b, b) {
        return true;
    }
    // Riding: segment intersection is blind to (near-)collinear overlap. Sample the axis at half a stagger.
    if distance(a, b) <= sg {
        return false; // too short to ride anything
    }
    let prox = 0.9 * sg;
    let run_limit = 2; // > run_limit consecutive samples ~ more than one stagger
    let closer_than = |lines: &[Line], p: Point| lines.iter().any(|l| l.distance_to(&p) < prox);
    let (mut run_foreign, mut run_own) = (0, 0);
    for p in samples(a, b, 0.5 * sg) {
        run_foreign = if closer_than(foreign, p) { run_foreign + 1 } else { 0 };
        // Own curves only count outside the attach zones.
        let in_attach_zone = distance(a, p) <= 1.5 * sg || distance(b, p) <= 1.5 * sg;
        run_own = if !in_attach_zone && (closer_than(own_a, p) || closer_than(own_b, p)) { run_own + 1 } else { 0 };
        if run_foreign > run_limit || run_own > run_limit {
            return true;
        }
    }
    false
}

/// The remaining loop whose link of the previous layer continues: its place in `remaining` and the two attach points of today.
/// The column continues when both endpoints land within the per-layer drift budget.
fn continued_column(merged: &Polygon, loops: &[Polygon], remaining: &[usize], params: &WallRibParams, prev_links: &[Link]) -> Option<(usize, PolyPos, PolyPos)> {
    if prev_links.is_empty() {
        return None;
    }
    let reuse_tol = params.max_drift as f64;
    let walk = LinesDistancer::new(merged.lines());
    let mut best_move = f64::MAX;
    let mut best = None;
    for (k, &i) in remaining.iter().enumerate() {
        let cand = LinesDistancer::new(loops[i].lines());
        for &(first, second) in prev_links {
            // The walk/loop roles of the two endpoints may swap between layers: try both assignments.
            for (end_walk, end_loop) in [(first, second), (second, first)] {
                let (da, pa) = project_onto(&walk, end_walk);
                let (db, qa) = project_onto(&cand, end_loop);
                if da > reuse_tol || db > reuse_tol || distance(qa.pt, pa.pt) > params.max_link_length as f64 {
                    continue;
                }
                let drift = da.max(db);
                if drift < best_move {
                    best_move = drift;
                    best = Some((k, pa, qa));
                }
            }
        }
    }
    best
}

/// A place for a rib: on the walk and on the loop.
type CandPos = (PolyPos, PolyPos);

/// The places for a rib between the walk and `target`, in the order they are tried, and those that need no column below: when a
/// column just died, the positions NEAR the dead column first, then the closest approach, then the rest of the scan around the
/// loop, nearest gap first.
fn candidate_places(merged: &Polygon, target: &Polygon, closest: CandPos, column: Option<CandPos>, params: &WallRibParams, prev_links: &[Link]) -> (Vec<CandPos>, Vec<CandPos>) {
    let stagger = params.stagger as f64;
    let column_died = column.is_none() && !prev_links.is_empty();
    let prox_radius = 8. * stagger;
    let near_dead_column = |&(p, q): &CandPos| {
        let mid = middle(p.pt, q.pt);
        column_died && prev_links.iter().any(|&(a, b)| distance(mid, middle(a, b)) <= prox_radius)
    };
    // Step of at most one stagger: an existing corridor below has a walkable window of about one stagger along the loop.
    let length = target.length();
    let step = (length / 96.).min(stagger);
    let walk = LinesDistancer::new(merged.lines());
    let mut scan: Vec<(f64, CandPos)> = Vec::new();
    let mut cursor = PolyPos { seg: 0, pt: target.points[0] };
    let mut walked = 0.;
    while walked < step.mul_add(-0.5, length) {
        if walked > 0. {
            cursor = walk_along(target, cursor, step, true);
        }
        let (gap, on_walk) = project_onto(&walk, cursor.pt);
        if gap <= params.max_link_length as f64 {
            scan.push((gap, (on_walk, cursor)));
        }
        walked += step;
    }
    libcxx_sort(&mut scan, |l, r| l.0 < r.0);
    let scan: Vec<CandPos> = scan.into_iter().map(|(_, place)| place).collect();

    let mut places: Vec<CandPos> = column.into_iter().collect();
    places.extend(scan.iter().copied().filter(|place| near_dead_column(place)));
    places.push(closest);
    places.extend(scan.iter().copied().filter(|place| !near_dead_column(place)));
    let mut free_places = Vec::new();
    if column_died && !params.support.first_layer {
        free_places.push(closest);
        free_places.extend(scan);
    }
    (places, free_places)
}

/// The merge of `loops` (centerline polygons of one island's wall loops) and the connection axes of the ribs that need a
/// foundation buttress. `prev_links` keeps each rib on the previous layer's position while the local geometry still allows it.
/// None when fewer than two loops end up merged.
pub fn plan_wall_ribs(loops: &[Polygon], params: &WallRibParams, prev_links: &[Link]) -> Option<(WallRibMerge, Vec<Link>)> {
    let stagger = params.stagger;
    if stagger <= 0 {
        return None;
    }

    // Mergeable = enough perimeter to host a cut of one stagger without eating the loop.
    let mut remaining: Vec<usize> = (0..loops.len()).filter(|&i| loops[i].points.len() >= 3 && loops[i].length() > 4. * stagger as f64).collect();
    if remaining.len() < 2 {
        return None;
    }

    // Seed the walk with the biggest loop (the outer wall).
    let mut seed = remaining[0];
    for &i in &remaining {
        if loops[i].area().abs() > loops[seed].area().abs() {
            seed = i;
        }
    }
    let mut merged = loops[seed].clone();
    remaining.retain(|&i| i != seed);

    // Everything NOT in the walk still prints as its own bead this layer and belongs to the obstacle field of later splices.
    let mut in_walk = vec![false; loops.len()];
    in_walk[seed] = true;
    let mut out = WallRibMerge { loop_keys: vec![loops[seed].points[0]], ..WallRibMerge::default() };
    let mut founded_links = Vec::new();
    let support = SupportTester::new(params.support, 0.55 * stagger as f64);

    // Prim: repeatedly splice in the loop closest to the growing walk.
    while !remaining.is_empty() {
        // COLUMN CONTINUITY outranks nearest-first.
        let column = continued_column(&merged, loops, &remaining, params, prev_links);
        let (best_pos, closest) = if let Some((k, _, _)) = column {
            let (_, p, q) = closest_approach(&merged, &loops[remaining[k]]);
            (k, (p, q))
        } else {
            let mut best: Option<(f64, usize, CandPos)> = None;
            for (k, &i) in remaining.iter().enumerate() {
                let (d, p, q) = closest_approach(&merged, &loops[i]);
                if best.is_none_or(|best| d < best.0) {
                    best = Some((d, k, (p, q)));
                }
            }
            match best {
                Some((d, k, closest)) if d <= params.max_link_length as f64 => (k, closest),
                _ => break, // Everything left is farther than the cap.
            }
        };
        let target_idx = remaining.remove(best_pos);
        let target = &loops[target_idx];

        // The obstacle field of THIS splice: the walk as it stands now, the target loop, and every other bead of the layer.
        let walk_lines = merged.lines();
        let target_lines = target.lines();
        let mut foreign_lines = params.extra_obstacles.to_vec();
        for i in (0..loops.len()).filter(|&i| !in_walk[i] && i != target_idx) {
            foreign_lines.extend(loops[i].lines());
        }
        let is_printable = |&(p, q): &CandPos| {
            distance(q.pt, p.pt) <= params.max_link_length as f64 && !rib_segment_conflicts(p.pt, q.pt, stagger, &walk_lines, &target_lines, &foreign_lines)
        };
        let is_supported = |(p, q): CandPos, corridors_count: bool| support.link_supported(p.pt, q.pt, 0.5 * stagger as f64, corridors_count);

        // The FIRST candidate whose link rests on the previous layer wins; when none does, the first candidate whose foundation
        // buttress can be grown is taken. When the column died, a candidate standing on REAL material is position-free: the
        // shortest one is taken before any near-dead preference.
        let (places, free_places) = candidate_places(&merged, target, closest, column.map(|(_, p, q)| (p, q)), params, prev_links);
        let mut accepted = free_places.into_iter().find(|place| is_printable(place) && is_supported(*place, false));
        let mut fallback = None;
        if accepted.is_none() {
            for place in places.into_iter().filter(|place| is_printable(place)) {
                if is_supported(place, true) {
                    accepted = Some(place);
                    break;
                }
                if fallback.is_none() && (params.can_found)(place.0.pt, place.1.pt) {
                    fallback = Some(place);
                }
            }
        }
        let need_foundation = accepted.is_none();
        let Some((p, q)) = accepted.or(fallback) else { continue };

        out.loop_keys.push(target.points[0]);
        let (walk, mut quad) = splice_one(&merged, p, target, q, stagger);
        merged = walk;
        in_walk[target_idx] = true;

        // Corridor = the rib quad expanded by bead half width; a (nearly) degenerate quad means the two loops touch.
        if quad.area().abs() > 0.01 * stagger as f64 * stagger as f64 {
            quad.make_counter_clockwise();
            out.corridors.extend(offset(&quad, params.corridor_offset as f32));
        }
        // The attach pair, not the cut link: the cut may wobble around it.
        if need_foundation {
            founded_links.push((p.pt, q.pt));
        }
        out.anchors.push(middle(p.pt, q.pt));
        out.links.push((p.pt, q.pt));
    }

    if merged.points.len() < 3 || out.loop_keys.len() < 2 {
        return None;
    }
    out.merged = merged;
    Some((out, founded_links))
}

/// Splice an out-and-back STUB into the closed `walk`: base at the walk position nearest `base_hint`, tip at `tip`, the two beads
/// staggered by the cut of one `stagger`. This is one layer of a rib's foundation buttress. Returns the walk and the carved
/// footprint; None for a walk too short to host the cut or a stub that has melted back into the wall.
pub fn splice_wall_stub(walk: &Polygon, base_hint: Point, tip: Point, stagger: Coord) -> Option<(Polygon, Polygon)> {
    if stagger <= 0 || walk.points.len() < 3 || walk.length() <= 4. * stagger as f64 {
        return None;
    }
    let (_, axis) = project_onto(&LinesDistancer::new(walk.lines()), base_hint);
    if distance(axis.pt, tip) <= stagger as f64 {
        return None;
    }
    // Cut centered on the base axis, tips straddling the axis tip.
    let u = walk_along(walk, axis, 0.5 * stagger as f64, false);
    let v = walk_along(walk, axis, 0.5 * stagger as f64, true);
    let (cx, cy) = ((v.pt.x - u.pt.x) / 2, (v.pt.y - u.pt.y) / 2);
    let tip_a = Point::new(tip.x - cx, tip.y - cy);
    let tip_b = Point::new(tip.x + cx, tip.y + cy);
    let mut points = Points::with_capacity(walk.points.len() + 4);
    append_around(&mut points, walk, v, u);
    append_dedup(&mut points, tip_a);
    append_dedup(&mut points, tip_b);
    let stubbed = closed_polygon(points);
    if stubbed.points.len() < 3 {
        return None;
    }
    let mut quad = Polygon::from_points(vec![u.pt, tip_a, tip_b, v.pt]);
    quad.make_counter_clockwise();
    Some((stubbed, quad))
}

/// Does the segment a-b rest on the given previous-layer material?
pub fn wall_rib_link_supported(a: Point, b: Point, stagger: Coord, support: &WallRibSupport) -> bool {
    SupportTester::new(support, 0.55 * stagger as f64).link_supported(a, b, 0.5 * stagger as f64, true)
}
