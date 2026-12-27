//! Fill/PelletSinglePath.inc and Fill/PelletSinglePath.hpp of the pellet printers' overlay (from GingerSlicer): infill printed
//! as one continuous path. Pellet printers only: `FillParams::connect_polygons` is false for every other printer.
//!
//! Not here: the timers of GINGER_SP_PROFILE and the lines of GINGER_SINGLE_PATH_DEBUG, which only observe.

use crate::clipper_utils::*;
use crate::gcode::pellet_g_code::is_pellet_printer;
use crate::fill_base::{connect_infill_expolygon, multiline_fill, Fill, FillParams, SCALED_EPSILON};
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::fill::fill_base::{create_boundary_infill_graph_untrimmed, BoundaryInfillGraph, BOUNDARY_IDX_UNCONNECTED};
use libslic3r::geometry::{BoundingBox, ExPolygon, Line, Point, Points, Polygon, Polygons, Polyline, Polylines};
use libslic3r::multi_point::remove_duplicate_points;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::Coord;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::scale_;
use std::cell::OnceCell;
use std::collections::HashMap;

mod selection;
use selection::{Selection, SinglePathEdge};

/// cos 25deg
const COS_PAR: f64 = 0.90630779;

/// Whether the region is printed as one path. The gate `SINGLE_PATH_MODE=0` prints it as the lines they are.
pub fn is_single_path(print_config: &DynamicPrintConfig, region_config: &DynamicPrintConfig) -> bool {
    is_pellet_printer(print_config) && region_config.boolean("single_path_mode") && libslic3r::faithful_gate("SINGLE_PATH_MODE")
}

pub(crate) type Vec2d = (f64, f64);

/// `(b - a).cast<double>()`
pub(crate) fn vector(a: Point, b: Point) -> Vec2d {
    ((b.x - a.x) as f64, (b.y - a.y) as f64)
}

pub(crate) fn dot(a: Vec2d, b: Vec2d) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

pub(crate) fn squared_norm(v: Vec2d) -> f64 {
    dot(v, v)
}

fn norm(v: Vec2d) -> f64 {
    squared_norm(v).sqrt()
}

/// `(b - a).cast<double>().norm()`
pub(crate) fn distance(a: Point, b: Point) -> f64 {
    norm(vector(a, b))
}

/// `Point((a.cast<double>() + v * t).cast<coord_t>())`
fn point_along(a: Point, v: Vec2d, t: f64) -> Point {
    Point::new((a.x as f64 + v.0 * t) as Coord, (a.y as f64 + v.1 * t) as Coord)
}

fn is_closed(points: &[Point]) -> bool {
    points.first() == points.last()
}

/// `Lines Polygon::lines()`
fn append_lines(lines: &mut Vec<Line>, polygon: &Polygon) {
    let points = &polygon.points;
    if points.len() >= 2 {
        lines.extend(points.windows(2).map(|p| Line::new(p[0], p[1])));
        lines.push(Line::new(points[points.len() - 1], points[0]));
    }
}

/// `intersection_ln(Line(a, b), clip)` and the length of what is left.
fn length_inside(a: Point, b: Point, clip: &Polygons) -> f64 {
    let kept = intersection_pl([Polyline::from_points(vec![a, b])].as_slice(), clip.as_slice());
    let mut total = 0.;
    for pl in &kept {
        if pl.points.len() >= 2 {
            total += distance(pl.points[0], pl.points[pl.points.len() - 1]);
        }
    }
    total
}

/// The lines a link may not retrace.
struct Retrace {
    lines: Vec<Line>,
    distancer: LinesDistancer,
}

impl Retrace {
    fn new(lines: Vec<Line>) -> Self {
        Self { distancer: LinesDistancer::new(lines.clone()), lines }
    }

    /// How far the segment from `a` along `v` rides these lines: nearly parallel (<25deg), closer than 0.8 `width`. Stops
    /// counting beyond `limit`.
    fn coincidence(&self, a: Point, v: Vec2d, len: f64, width: f64, limit: f64) -> f64 {
        let dir = (v.0 / len, v.1 / len);
        let step = 0.5 * width;
        let d_close = 0.8 * width;
        let mut coinc = 0.;
        let mut s = 0.5 * step;
        while s < len && coinc <= limit {
            let (d, idx, _) = self.distancer.distance_from_lines_extra::<false>(point_along(a, dir, s));
            if d.abs() < d_close {
                let t = vector(self.lines[idx].a, self.lines[idx].b);
                let tn = norm(t);
                if tn > 0. && dot(dir, t).abs() > COS_PAR * tn {
                    coinc += step;
                }
            }
            s += step;
        }
        coinc
    }
}

/// The closest point on the segment (a, b) to p.
fn closest_on_segment(p: Point, a: Point, b: Point) -> Point {
    let ab = vector(a, b);
    let len2 = squared_norm(ab);
    if len2 <= 0. {
        return a;
    }
    let t = (dot(vector(a, p), ab) / len2).clamp(0., 1.);
    point_along(a, ab, t)
}

/// Traverse the whole ring once, entering at `entry` (a point on the segment R[seg] -> R[seg+1]) and exiting at the point one
/// `stagger` away from the entry on the far side of the walk; the arc between exit and entry is the cut gap the link segments
/// land in. `walk_forward` selects the traversal direction (the cut gap is always on the side the walk does NOT start towards).
fn walk_ring(ring: &[Point], seg: usize, entry: Point, stagger: f64, walk_forward: bool) -> Points {
    let m = ring.len();
    let mut out = Points::with_capacity(m + 2);
    out.push(entry);
    // Locate the exit point at arc distance `stagger` from the entry, moving against the walk direction; the vertices inside that
    // arc belong to the cut gap and are skipped.
    let mut remaining = stagger;
    let mut cur = entry;
    let mut n_skip = 0;
    let mut ni = if walk_forward { seg } else { (seg + 1) % m };
    loop {
        let seg_len = distance(cur, ring[ni]);
        if seg_len >= remaining || n_skip + 2 >= m {
            break;
        }
        remaining -= seg_len;
        cur = ring[ni];
        ni = if walk_forward { (ni + m - 1) % m } else { (ni + 1) % m };
        n_skip += 1;
    }
    let dir = vector(cur, ring[ni]);
    let dl = norm(dir);
    let exit_pt = if dl <= 0. { cur } else { point_along(cur, dir, (remaining / dl).min(1.)) };
    let first = if walk_forward { (seg + 1) % m } else { seg };
    for cnt in 0..m - n_skip {
        out.push(ring[if walk_forward { (first + cnt) % m } else { (first + m - cnt) % m }]);
    }
    out.push(exit_pt);
    out
}

fn segments_cross(a1: Point, a2: Point, b1: Point, b2: Point) -> bool {
    let ccw = |p: Point, q: Point, r: Point| -> f64 {
        ((q.x - p.x) as f64).mul_add((r.y - p.y) as f64, -((q.y - p.y) as f64 * (r.x - p.x) as f64))
    };
    ccw(a1, a2, b1) * ccw(a1, a2, b2) < 0. && ccw(b1, b2, a1) * ccw(b1, b2, a2) < 0.
}

/// A segment from a point of one line to one of another, with the squared length and where it is.
struct LinkCandidate<T> {
    d2: f64,
    from: Point,
    to: Point,
    place: T,
}

/// The physical rule for the links of `single_path_splice_loops`, and its search for the shortest link that keeps it.
struct LinkRule<'a> {
    stagger: f64,
    island: Option<&'a Polygons>,
    retrace: Option<Retrace>,
}

impl LinkRule<'_> {
    /// A candidate scan validates at most this many (distance-ordered) candidates before giving up for the round.
    const MAX_VALIDATIONS: usize = 64;

    fn rebuild_retrace(&mut self, rings: &[Points], open: &[Points]) {
        if self.island.is_none() {
            return;
        }
        let mut lines = Vec::new();
        for points in rings.iter().chain(open) {
            lines.extend(points.windows(2).map(|p| Line::new(p[0], p[1])));
        }
        // A normalized ring is stored open: close it so the seam segment is testable too.
        for ring in rings {
            if ring.len() > 2 {
                lines.push(Line::new(ring[ring.len() - 1], ring[0]));
            }
        }
        self.retrace = Some(Retrace::new(lines));
    }

    /// A link may be ANY length, but (a) it must stay inside the island - it is a real extruded bead - and (b) it must not
    /// RETRACE an already extruded line: nearly parallel (<25deg) closer than 0.8 stagger over more than 1.5 stagger
    /// accumulated. Links up to 1.5 stagger skip the test. Without an island every link is accepted.
    fn link_valid(&self, la: Point, lb: Point) -> bool {
        let Some(island) = self.island else { return true };
        let guard_free = 1.5 * self.stagger;
        let v = vector(la, lb);
        let len = norm(v);
        if len <= guard_free {
            return true;
        }
        // No-retrace first: the AABB scan is much cheaper than the Clipper clip below, and it is the test that rejects most
        // invalid candidates (links riding an existing bead).
        if let Some(retrace) = &self.retrace {
            if retrace.coincidence(la, v, len, self.stagger, guard_free) > guard_free {
                return false;
            }
        }
        length_inside(la, lb, island) + SCALED_EPSILON >= 0.999 * len // else: would extrude across void outside the part
    }

    /// The shortest valid link of the candidates that `collect` finds inside a radius, for squared lengths in [r_prev2, r2).
    /// Candidates are collected inside a growing radius; a failed one vetoes its neighborhood, so the budget counts distinct
    /// regions.
    fn shortest_link<T>(&self, max_link_distance: f64, mut collect: impl FnMut(f64, f64, f64, &mut Vec<LinkCandidate<T>>)) -> Option<LinkCandidate<T>> {
        let dedup_r = 3. * self.stagger;
        let max_link2 = max_link_distance * max_link_distance;
        let mut failed_links: Vec<(Point, Point)> = Vec::new();
        let mut tried = 0;
        let mut r_prev2 = 0.; // exclusive-below bound of the d2 window already processed
        let mut r = (8. * self.stagger).max(scale_(1.)).min(max_link_distance);
        loop {
            let r2 = (r * r).min(max_link2);
            let mut candidates = Vec::with_capacity(256);
            collect(r, r_prev2, r2, &mut candidates);
            candidates.sort_by(|l, r| l.d2.total_cmp(&r.d2));
            let mut budget_out = false;
            for candidate in candidates {
                let (a, b) = (candidate.from, candidate.to);
                let near = |p: Point, q: Point| distance(q, p) < dedup_r;
                if failed_links.iter().any(|f| (near(a, f.0) && near(b, f.1)) || (near(a, f.1) && near(b, f.0))) {
                    continue; // same invalid region: skip without spending budget
                }
                tried += 1;
                if tried > Self::MAX_VALIDATIONS {
                    budget_out = true;
                    break;
                }
                if self.link_valid(a, b) {
                    return Some(candidate);
                }
                failed_links.push((a, b));
            }
            if budget_out || r >= max_link_distance {
                return None;
            }
            r_prev2 = r2;
            r = (r * 4.).min(max_link_distance);
        }
    }
}

/// The lines of a ring that is stored open, the closing one included; and those of a path.
fn ring_lines(ring: &[Point]) -> Vec<Line> {
    (0..ring.len()).map(|s| Line::new(ring[s], ring[(s + 1) % ring.len()])).collect()
}

/// The segments of `tree` near `p`, with their nearest points to it and the squared distances, in the order of the segments.
fn near_segments(lines: &[Line], tree: &LinesDistancer, p: Point, r: f64, r_prev2: f64, r2: f64) -> Vec<(usize, Point, f64)> {
    // Inflated superset query; the exact filter below uses the same closest_on_segment arithmetic as a full enumeration.
    let mut near = tree.all_lines_in_radius(p, r * 1.01);
    near.sort_unstable();
    near.into_iter()
        .filter_map(|s| {
            let proj = closest_on_segment(p, lines[s].a, lines[s].b);
            let d = squared_norm(vector(proj, p));
            (d >= r_prev2 && d < r2).then_some((s, proj, d))
        })
        .collect()
}

/// Splice a set of closed loops (e.g. the outline walls of a dilated infill band: one outer wall plus the hole walls of the
/// pockets it encloses) into a single closed loop. Loops are linked pairwise at their closest approach with two short link
/// segments crossing the empty space in between; the cuts in the two loops are staggered by ~one extrusion width, so the links
/// land in the cut gaps instead of over already extruded material. Rings that remain (no other ring within reach) are attached
/// to the closest open polyline as a detour; open polylines are otherwise left untouched.
pub fn single_path_splice_loops(loops: &mut Polylines, max_link_distance: f64, stagger: f64, island: Option<&Polygons>) {
    // Separate the closed loops (normalized to an open ring representation) from open polylines.
    let mut rings: Vec<Points> = Vec::new();
    let mut open: Vec<Points> = Vec::new();
    for pl in std::mem::take(loops) {
        let mut points = pl.points;
        if points.len() > 3 && is_closed(&points) {
            points.pop();
            rings.push(points);
        } else if points.len() > 1 {
            open.push(points);
        }
    }
    let mut rule = LinkRule { stagger, island, retrace: None };
    rule.rebuild_retrace(&rings, &open);

    while rings.len() > 1 {
        // Globally closest approach between any two rings: vertices of one against segments of the other. Ties on d2 order by
        // enumeration (i, j, v, s).
        let lines: Vec<Vec<Line>> = rings.iter().map(|ring| ring_lines(ring)).collect();
        let trees: Vec<LinesDistancer> = lines.iter().map(|lines| LinesDistancer::new(lines.clone())).collect();
        let found = rule.shortest_link(max_link_distance, |r, r_prev2, r2, candidates| {
            for i in 0..rings.len() {
                for j in 0..rings.len() {
                    if i == j {
                        continue;
                    }
                    for (v, &vertex) in rings[j].iter().enumerate() {
                        for (s, proj, d2) in near_segments(&lines[i], &trees[i], vertex, r, r_prev2, r2) {
                            candidates.push(LinkCandidate { d2, from: proj, to: vertex, place: (i, j, v, s) });
                        }
                    }
                }
            }
        });
        let Some(LinkCandidate { from: proj, place: (bi, bj, vert, seg), .. }) = found else { break };
        // Cut B at its closest vertex, A at the projected point right across; stagger both cuts and pick the walk direction on A
        // that keeps the closing link short. The merged sequence is B-walk, link, A-walk; the final re-close below adds the
        // second link back to the B entry.
        let piece_b = walk_ring(&rings[bj], vert, rings[bj][vert], stagger, false);
        let piece_a_f = walk_ring(&rings[bi], seg, proj, stagger, true);
        let piece_a_b = walk_ring(&rings[bi], seg, proj, stagger, false);
        // Prefer the A direction whose closing link does not cross the first link, then the shorter one.
        let (b_front, b_back) = (piece_b[0], piece_b[piece_b.len() - 1]);
        let (f_back, a_b_back) = (piece_a_f[piece_a_f.len() - 1], piece_a_b[piece_a_b.len() - 1]);
        let f_cross = segments_cross(b_back, proj, f_back, b_front);
        let b_cross = segments_cross(b_back, proj, a_b_back, b_front);
        let f_len = squared_norm(vector(b_front, f_back));
        let b_len = squared_norm(vector(b_front, a_b_back));
        let forward = if f_cross != b_cross { b_cross } else { f_len <= b_len };
        let mut merged = piece_b;
        merged.extend(if forward { piece_a_f } else { piece_a_b });
        rings[bi] = merged;
        rings.remove(bj);
        rule.rebuild_retrace(&rings, &open);
    }

    // Attach any leftover ring to the closest open polyline (odd multiline with an open centerline: a serpentine over an odd
    // number of rows cannot close, so the centerline stays an open path and the ring wall around it must be reached from it). The
    // path detours from its closest point around the whole ring and back: the out and return links share the junction point but
    // land on the ring one stagger apart, so they diverge instead of overlapping.
    while !rings.is_empty() && !open.is_empty() {
        let lines: Vec<Vec<Line>> = rings.iter().map(|ring| ring_lines(ring)).collect();
        let trees: Vec<LinesDistancer> = lines.iter().map(|lines| LinesDistancer::new(lines.clone())).collect();
        let open_lines: Vec<Vec<Line>> = open.iter().map(|path| path.windows(2).map(|p| Line::new(p[0], p[1])).collect()).collect();
        let open_trees: Vec<LinesDistancer> = open_lines.iter().map(|lines| LinesDistancer::new(lines.clone())).collect();
        let found = rule.shortest_link(max_link_distance, |rad, r_prev2, r2, candidates| {
            for r in 0..rings.len() {
                for o in 0..open.len() {
                    // Path vertex against ring segments...
                    for (k, &vertex) in open[o].iter().enumerate() {
                        for (s, proj, d2) in near_segments(&lines[r], &trees[r], vertex, rad, r_prev2, r2) {
                            candidates.push(LinkCandidate { d2, from: vertex, to: proj, place: (r, o, k, s, false) });
                        }
                    }
                    // ... and ring vertex against path segments (the junction is inserted into the path).
                    for (v, &vertex) in rings[r].iter().enumerate() {
                        for (k, proj, d2) in near_segments(&open_lines[o], &open_trees[o], vertex, rad, r_prev2, r2) {
                            candidates.push(LinkCandidate { d2, from: proj, to: vertex, place: (r, o, k, v, true) });
                        }
                    }
                }
            }
        });
        let Some(LinkCandidate { from: junction, to: entry, place: (br, bo, bk, seg, insert_junction), .. }) = found else { break };
        let walk_f = walk_ring(&rings[br], seg, entry, stagger, true);
        let walk_b = walk_ring(&rings[br], seg, entry, stagger, false);
        let to_junction = |walk: &Points| squared_norm(vector(junction, walk[walk.len() - 1]));
        let walk = if to_junction(&walk_f) < to_junction(&walk_b) { walk_f } else { walk_b };
        let mut ins = Points::with_capacity(walk.len() + 2);
        if insert_junction {
            ins.push(junction);
        }
        ins.extend(walk);
        ins.push(junction); // return link, back to the junction point
        open[bo].splice(bk + 1..bk + 1, ins);
        rings.remove(br);
        rule.rebuild_retrace(&rings, &open);
    }

    // Re-close the rings and emit everything.
    for mut ring in rings {
        if !is_closed(&ring) {
            ring.push(ring[0]);
        }
        loops.push(Polyline::from_points(ring));
    }
    loops.extend(open.into_iter().map(Polyline::from_points));
}

/// Append the boundary points from the vertex at idx_from to the vertex at idx_to (excluding the start point, including the end
/// point), walking the contour forward (increasing indices) or backward.
fn single_path_append_arc(dst: &mut Points, contour: &[Point], idx_from: usize, idx_to: usize, forward: bool) {
    if idx_from == idx_to {
        return;
    }
    let mut i = idx_from;
    loop {
        i = if forward { (i + 1) % contour.len() } else { (i + contour.len() - 1) % contour.len() };
        dst.push(contour[i]);
        if i == idx_to {
            break;
        }
    }
}

/// What `connect_infill_single_path` is asked for.
struct SinglePath {
    spacing: f64,
    /// The line is printed as it is: not a row that is doubled later.
    final_emission: bool,
    /// The reliable extrusion width in scaled units (lightning's `spacing` is not).
    line_w: f64,
    /// (scaled) The user's material-generosity knob for closure overlap.
    anchor_max: f64,
    wall_lining: bool,
}

/// Cura-style single-path infill: Eulerian-trail connector. Builds a small multigraph and extracts as few extrusion trails as
/// possible:
///   - vertices:        infill fragment end points projected onto the boundary contours,
///   - mandatory edges: the infill fragments themselves (each extruded exactly once),
///   - optional edges:  boundary "gaps" between consecutive vertices along a contour, each usable at most once (a gap is extruded
///                      along the inner wall, never twice).
/// The gaps are chosen in `selection`; then Hierholzer's algorithm extracts maximal trails; every trail is one travel-free path.
fn connect_infill_single_path(mut infill_ordered: Polylines, graph: &BoundaryInfillGraph, path: &SinglePath, polylines_out: &mut Polylines) {
    let cps = &graph.map_infill_end_point_to_boundary;
    let n_fragments = infill_ordered.len();
    let n_vertices = 2 * n_fragments;
    let out_begin = polylines_out.len();
    // Island region for the physical link checks (bridges and welds are real extruded beads: they must stay inside the part).
    let island_polys = OnceCell::new();
    let island_region = || island_polys.get_or_init(|| -> Polygons { graph.boundary.iter().map(|contour| Polygon::from_points(contour.clone())).collect() });

    // Fragments that cannot take part in the graph: degenerate, closed (e.g. a ring lying fully inside the surface) or with an
    // end point that could not be projected onto the boundary.
    let standalone: Vec<bool> = infill_ordered
        .iter()
        .enumerate()
        .map(|(i, pl)| {
            pl.points.len() < 2
                || is_closed(&pl.points)
                || cps[2 * i].contour_idx == BOUNDARY_IDX_UNCONNECTED
                || cps[2 * i + 1].contour_idx == BOUNDARY_IDX_UNCONNECTED
        })
        .collect();
    let fragment_lines = || -> Vec<Line> {
        let fragments = infill_ordered.iter().zip(&standalone).filter(|(_, &standalone)| !standalone);
        fragments.flat_map(|(pl, _)| pl.points.windows(2).map(|p| Line::new(p[0], p[1]))).collect()
    };

    if standalone.contains(&false) {
        let mut selection = Selection::new(graph, &standalone, fragment_lines(), path);
        selection.select();
        selection.augment();
        let Selection { mut edges, adjacency, .. } = selection;

        // Pass 4: extract Eulerian trails (Hierholzer) and materialize them into polylines.
        let mut cursor = vec![0; n_vertices];
        let vertex_point = |v: usize| -> Point { graph.boundary[cps[v].contour_idx][cps[v].point_idx] };
        // Mouth-stitch limit for nearly-closed trails: ends this close get joined by one extruded segment so the trail is emitted
        // as a closed loop (seam freely placeable at export).
        let stitch_max = if path.final_emission { 2.5 * path.line_w } else { 0. };
        // Virtual edges are extruded (bridged) instead of split whenever physically sound. Up to 1.5 line widths no check is
        // needed: too short to lay more doubled bead than a legal gap arc is allowed anyway. Beyond that the PHYSICAL rule applies
        // (no length policy): the bridge must stay inside the island and must not retrace an extruded fragment.
        let bridge_free = if path.final_emission { 1.5 * path.line_w } else { 0. };
        let mut bridge_dist: Option<Retrace> = None;
        let mut bridge_valid = |a: Point, b: Point| -> bool {
            if !path.final_emission {
                return false;
            }
            let v = vector(a, b);
            let len = norm(v);
            if len <= 0. {
                return true;
            }
            if length_inside(a, b, island_region()) + SCALED_EPSILON < 0.999 * len {
                return false;
            }
            let limit = 1.5 * path.line_w;
            bridge_dist.get_or_insert_with(|| Retrace::new(fragment_lines())).coincidence(a, v, len, path.line_w, limit) <= limit
        };
        // After the Euler augmentation every component is a circuit; any vertex with unused edges may start it. A circuit
        // containing k virtual edges materializes into k open trails.
        for start in 0..n_vertices {
            if standalone[start / 2] || next_unused(&adjacency, &edges, &mut cursor, start).is_none() {
                continue;
            }
            let trail = euler_trail(&adjacency, &mut edges, &mut cursor, start);
            if trail.len() < 2 {
                continue;
            }
            let mut pieces: Vec<Points> = Vec::new();
            let mut pl: Points = vec![vertex_point(trail[0].0)];
            for pair in trail.windows(2) {
                let (v_from, (v_to, e)) = (pair[0].0, pair[1]);
                let e: &SinglePathEdge = &edges[e];
                if e.is_virtual {
                    let jump = distance(vertex_point(v_from), vertex_point(v_to));
                    if jump <= bridge_free || bridge_valid(vertex_point(v_from), vertex_point(v_to)) {
                        // Bridge: extrude across the split instead of traveling. Also the only way to join defects on DIFFERENT
                        // contours, which no gap arc can ever connect.
                        pl.push(vertex_point(v_to));
                    } else {
                        // Trail split point: never extruded, the printer travels here.
                        let piece = std::mem::replace(&mut pl, vec![vertex_point(v_to)]);
                        if piece.len() > 1 {
                            pieces.push(piece);
                        }
                    }
                } else if e.is_gap {
                    single_path_append_arc(&mut pl, &graph.boundary[e.contour_idx], cps[v_from].point_idx, cps[v_to].point_idx, v_from == e.v1);
                } else {
                    let frag = &infill_ordered[v_from / 2].points;
                    if v_from & 1 == 0 {
                        pl.extend_from_slice(&frag[1..]);
                    } else {
                        pl.extend(frag.iter().rev().skip(1));
                    }
                }
            }
            if pl.len() > 1 {
                pieces.push(pl);
            }
            // The circuit starts at an arbitrary vertex: when it was split by virtual edges, the first and the last piece are the
            // two halves of one and the same trail - join them back.
            if pieces.len() > 1 && pieces[0].first() == pieces[pieces.len() - 1].last() {
                let mut back = pieces.pop().unwrap_or_default();
                back.extend_from_slice(&pieces[0][1..]);
                pieces[0] = back;
            }
            // Close a nearly-closed piece: extrude one short segment across the mouth so the polyline is closed and gets emitted as
            // an ExtrusionLoop downstream - the G-code generator then starts this whole trail wherever the toolhead arrives.
            if stitch_max > 0. {
                for piece in &mut pieces {
                    if piece.len() > 2 && !is_closed(piece) && distance(piece[0], piece[piece.len() - 1]) <= stitch_max {
                        piece.push(piece[0]);
                    }
                }
            }
            polylines_out.extend(pieces.into_iter().map(Polyline::from_points));
        }
    }

    // Emit the fragments that could not take part in the graph.
    for (pl, &standalone) in infill_ordered.iter_mut().zip(&standalone) {
        if standalone && pl.points.len() > 1 {
            polylines_out.push(std::mem::take(pl));
        }
    }

    // Close-range weld of the emitted pieces. A residual closed loop next to another piece costs two chainer hops per layer (enter
    // at the free seam, hop back out); welding it in costs two extruded links instead.
    if path.final_emission && polylines_out.len() - out_begin > 1 {
        let mut tail = polylines_out.split_off(out_begin);
        join_touching_pieces(&mut tail, (1.5 * path.line_w) * (1.5 * path.line_w));
        // Weld residual pieces into the walk under the physical rule only (no length policy): the search is bounded by the island
        // extent, acceptance by inside-island + no-retrace.
        let island = island_region();
        let mut bb = BoundingBox::new();
        for polygon in island {
            bb.merge(&polygon.bounding_box());
        }
        let search_reach = distance(bb.min, bb.max).max(10. * path.line_w);
        single_path_splice_loops(&mut tail, search_reach, path.line_w, Some(island));
        polylines_out.append(&mut tail);
    }
}

/// The first edge of `v` that is active and not used yet.
fn next_unused(adjacency: &[Vec<usize>], edges: &[SinglePathEdge], cursor: &mut [usize], v: usize) -> Option<usize> {
    let lst = &adjacency[v];
    let cur = &mut cursor[v];
    while *cur < lst.len() && (edges[lst[*cur]].used || !edges[lst[*cur]].active) {
        *cur += 1;
    }
    lst.get(*cur).copied()
}

/// Hierholzer's walk of the circuit of `start`: its vertices, each with the edge used to arrive (none counts for the first).
fn euler_trail(adjacency: &[Vec<usize>], edges: &mut [SinglePathEdge], cursor: &mut [usize], start: usize) -> Vec<(usize, usize)> {
    let mut stack = vec![(start, usize::MAX)];
    let mut trail = Vec::new();
    while let Some(&top) = stack.last() {
        match next_unused(adjacency, edges, cursor, top.0) {
            None => {
                trail.push(top);
                stack.pop();
            }
            Some(e) => {
                edges[e].used = true;
                stack.push((edges[e].other(top.0), e));
            }
        }
    }
    trail.reverse();
    trail
}

/// Join OPEN pieces whose ends nearly touch: a trail split re-emitted as two pieces sharing an almost-exact endpoint otherwise
/// survives as a sub-bead travel move. The joint segment is extruded.
fn join_touching_pieces(tail: &mut Polylines, join_max2: f64) {
    let is_open = |pl: &Polyline| pl.points.len() >= 2 && !is_closed(&pl.points);
    'joined: loop {
        for i in 0..tail.len() {
            if !is_open(&tail[i]) {
                continue;
            }
            for j in i + 1..tail.len() {
                if !is_open(&tail[j]) {
                    continue;
                }
                let ends = |pl: &Polyline| (pl.points[0], pl.points[pl.points.len() - 1]);
                let ((a_front, a_back), (b_front, b_back)) = (ends(&tail[i]), ends(&tail[j]));
                let between = |a: Point, b: Point| squared_norm(vector(b, a));
                let (d_bf, d_bb, d_ff, d_fb) = (between(a_back, b_front), between(a_back, b_back), between(a_front, b_front), between(a_front, b_back));
                let dmin = d_bf.min(d_bb).min(d_ff.min(d_fb));
                if dmin > join_max2 {
                    continue;
                }
                let mut b = tail.remove(j).points;
                let a = &mut tail[i].points;
                if dmin == d_bb {
                    b.reverse();
                } else if dmin == d_ff {
                    a.reverse();
                } else if dmin == d_fb {
                    a.reverse();
                    b.reverse();
                }
                let shared = usize::from(a[a.len() - 1] == b[0]);
                a.extend_from_slice(&b[shared..]);
                continue 'joined;
            }
        }
        break;
    }
}

/// Stitch fragments sharing an exact endpoint back together: multiline_fill() produces closed rings whose seam vertex can fall
/// inside the fill surface. intersection_pl() then splits such a ring into two open fragments that meet at the seam - an interior
/// point which can never be projected onto the boundary graph.
fn stitch_split_rings(infill_ordered: &mut Polylines) {
    'stitched: loop {
        for i in 0..infill_ordered.len() {
            if infill_ordered[i].points.is_empty() || is_closed(&infill_ordered[i].points) {
                continue;
            }
            for j in i + 1..infill_ordered.len() {
                let (head, rest) = infill_ordered.split_at_mut(j);
                let (a, b) = (&mut head[i].points, &mut rest[0].points);
                if b.is_empty() || is_closed(b) {
                    continue;
                }
                if a.last() == b.first() {
                } else if a.last() == b.last() {
                    b.reverse();
                } else if a.first() == b.first() {
                    a.reverse();
                } else if a.first() == b.last() {
                    a.reverse();
                    b.reverse();
                } else {
                    continue;
                }
                a.extend_from_slice(&b[1..]);
                b.clear();
                continue 'stitched;
            }
        }
        break;
    }
    infill_ordered.retain(|pl| !pl.points.is_empty());
}

/// The point at arc length `s` of the line, and the direction of the segment it is on.
fn at_length(points: &[Point], mut s: f64) -> (Point, Vec2d) {
    for i in 0..points.len() - 1 {
        let v = vector(points[i], points[i + 1]);
        let l = norm(v);
        if s <= l || i + 2 == points.len() {
            let t = if l > 0. { (s / l).min(1.) } else { 0. };
            let mix = |a: Coord, b: Coord| (a as f64 * (1. - t) + b as f64 * t) as Coord;
            return (Point::new(mix(points[i].x, points[i + 1].x), mix(points[i].y, points[i + 1].y)), v);
        }
        s -= l;
    }
    (points[points.len() - 1], (0., 0.))
}

/// Deviate a fill-line stretch that grazes the boundary: a stretch running nearly tangent to the contour inside the collision
/// distance makes gap_blocked veto the whole arc under it. Re-route just that stretch to sit exactly one line width off the
/// boundary: bead beside bead, the arc becomes legal, and the endpoints stay put so the boundary graph is untouched.
fn deviate_grazing_lines(infill_ordered: &mut Polylines, boundary_src: &[&Polygon], line_w: f64) {
    let mut bnd = Vec::new();
    boundary_src.iter().for_each(|p| append_lines(&mut bnd, p));
    if bnd.is_empty() || line_w <= 0. {
        return;
    }
    let wall = LinesDistancer::new(bnd.clone());
    let d_trip = 0.8 * line_w; // the gap_blocked collision distance
    let d_target = line_w; // deviated stretch: one bead off the wall
    let end_guard = 2.0 * line_w;
    let scan_step = 0.5 * line_w;
    let min_run = 1.5 * line_w; // the gap_blocked coincidence threshold
    for n in 0..infill_ordered.len() {
        let pl = &infill_ordered[n].points;
        if pl.len() < 2 {
            continue;
        }
        let len = infill_ordered[n].length();
        if len <= 2f64.mul_add(end_guard, min_run) {
            continue;
        }
        // Scan the interior for grazing runs. Same riding metric as gap_blocked: a sample counts only when the line also runs
        // PARALLEL (<25deg) to the projected boundary segment.
        let mut runs: Vec<(f64, f64)> = Vec::new();
        let mut run_start = -1.;
        let mut s = end_guard;
        while s <= 0.5f64.mul_add(scan_step, len - end_guard) {
            let (q, ct) = at_length(pl, s);
            let (d, li, _) = wall.distance_from_lines_extra::<false>(q);
            let mut grazing = d.abs() < d_trip;
            if grazing {
                let bt = vector(bnd[li].a, bnd[li].b);
                let (bn, cn) = (norm(bt), norm(ct));
                grazing = bn > 0. && cn > 0. && dot(ct, bt).abs() > COS_PAR * bn * cn;
            }
            if grazing {
                if run_start < 0. {
                    run_start = s;
                }
            } else if run_start >= 0. {
                if s - run_start > min_run {
                    runs.push((run_start, s));
                }
                run_start = -1.;
            }
            s += scan_step;
        }
        if run_start >= 0. && len - end_guard - run_start > min_run {
            runs.push((run_start, len - end_guard));
        }
        if runs.is_empty() {
            continue;
        }
        // Compute the replacement points per run - the offset direction comes from the projected boundary SEGMENT's left normal
        // (material is always to the left of a contour/hole) - and validate them against the OTHER fill lines: at high densities
        // the deviated stretch could land on the next scanline. A colliding run keeps its original geometry.
        let other_lines: Vec<Line> = infill_ordered
            .iter()
            .enumerate()
            .filter(|&(m, _)| m != n)
            .flat_map(|(_, pl)| pl.points.windows(2).map(|p| Line::new(p[0], p[1])))
            .collect();
        let others = (!other_lines.is_empty()).then(|| LinesDistancer::new(other_lines.clone()));
        let mut kept: Vec<((f64, f64), Points)> = Vec::new();
        for run in runs {
            let mut repl = Points::new();
            let mut coinc = 0.; // parallel-coincident stretch vs the other fill lines
            let mut s = run.0;
            while s <= run.1 + 1e-9 && coinc <= 1.5 * line_w {
                let (q, _) = at_length(pl, s.min(run.1));
                s += scan_step;
                let (_, li, np) = wall.distance_from_lines_extra::<false>(q);
                let dir = vector(bnd[li].a, bnd[li].b);
                let dn = norm(dir);
                if dn <= 0. {
                    continue;
                }
                let nrm = (-dir.1 / dn, dir.0 / dn); // left normal = inward
                let dev = Point::new((np.x + nrm.0 * d_target) as Coord, (np.y + nrm.1 * d_target) as Coord);
                if let Some(others) = &others {
                    // Same physical rule as everywhere else: only RIDING another line is a collision.
                    let (od, oi, _) = others.distance_from_lines_extra::<false>(dev);
                    if od.abs() < 0.8 * line_w {
                        let ot = vector(other_lines[oi].a, other_lines[oi].b);
                        let on = norm(ot);
                        if on > 0. && dot(dir, ot).abs() > COS_PAR * dn * on {
                            coinc += scan_step;
                        }
                    }
                }
                if repl.last().is_none_or(|&back| distance(back, dev) > 0.2 * line_w) {
                    repl.push(dev);
                }
            }
            // Beyond the limit it would ride another line: keep the original geometry.
            if coinc <= 1.5 * line_w && !repl.is_empty() {
                kept.push((run, repl));
            }
        }
        if kept.is_empty() {
            continue;
        }
        // Rebuild: original vertices outside the runs, the precomputed points inside.
        let mut out = Points::with_capacity(pl.len() + kept.len() * 32);
        let mut acc = 0.;
        let mut ri = 0;
        let mut ri_emitted = false;
        out.push(pl[0]);
        for pair in pl.windows(2) {
            let s1 = acc + distance(pair[0], pair[1]);
            while ri < kept.len() && kept[ri].0 .0 < s1 {
                if !ri_emitted {
                    for &dev in &kept[ri].1 {
                        if distance(out[out.len() - 1], dev) > 0.2 * line_w {
                            out.push(dev);
                        }
                    }
                    ri_emitted = true;
                }
                if kept[ri].0 .1 <= s1 + 1e-9 {
                    ri += 1;
                    ri_emitted = false;
                } else {
                    break;
                }
            }
            let inside_run = ri < kept.len() && kept[ri].0 .0 <= s1 && kept[ri].0 .1 >= s1;
            if !inside_run && out[out.len() - 1] != pair[1] {
                out.push(pair[1]);
            }
            acc = s1;
        }
        if out[out.len() - 1] != pl[pl.len() - 1] {
            out.push(pl[pl.len() - 1]);
        }
        if out.len() >= 2 {
            infill_ordered[n].points = out;
        }
    }
}

/// `params.flow.scaled_width() > 0 ? double(params.flow.scaled_width()) : scale_(spacing)`
fn line_width(params: &FillParams, spacing: f64) -> f64 {
    let scaled_width = params.flow.scaled_width();
    if scaled_width > 0 {
        scaled_width as f64
    } else {
        scale_(spacing)
    }
}

/// Fill::connect_infill() of a single path.
pub fn pellet_connect_infill(mut infill_ordered: Polylines, boundary_src: &[&Polygon], bbox: &BoundingBox, polylines_out: &mut Polylines, spacing: f64, params: &FillParams) {
    if params.connect_polygons && infill_ordered.len() > 1 {
        stitch_split_rings(&mut infill_ordered);
        if infill_ordered.is_empty() {
            return;
        }
    }
    // Interior stretches only - line ends legitimately land on the contour. NOT under wall lining (lightning): there a wall-hugging
    // stretch is the PRODUCT. Not in GingerSlicer: also not for lines that are doubled already. There the outer line of a pair
    // belongs at the wall, and moving it inwards puts it on top of its partner.
    if params.connect_polygons && !params.sparse_wall_lining && (params.multiline == 1 || params.multiline_intermediate) {
        deviate_grazing_lines(&mut infill_ordered, boundary_src, line_width(params, spacing));
    }

    // The whole inner wall can be traced, so the boundary next to a line is not trimmed.
    let graph = create_boundary_infill_graph_untrimmed(&infill_ordered, boundary_src, bbox, spacing);
    let path = SinglePath {
        spacing,
        final_emission: !params.multiline_intermediate,
        line_w: line_width(params, spacing),
        anchor_max: scale_(params.anchor_length_max as f64),
        wall_lining: params.sparse_wall_lining,
    };
    connect_infill_single_path(infill_ordered, &graph, &path, polylines_out);
}

/// `Point(coord_t(std::round(np.x())), coord_t(std::round(np.y())))` of the point of the wall nearest to `p`, and its distance.
fn wall_anchor(wall: &LinesDistancer, p: Point) -> (f64, Point) {
    let (d, _, np) = wall.distance_from_lines_extra::<false>(p);
    (d.abs(), Point::new(np.x.round() as Coord, np.y.round() as Coord))
}

/// OPEN closed loops that run along the inner wall, so connect_infill can stitch them into the single path via boundary arcs, and
/// extend each floating end of an open fragment with a straight anchor bead to its nearest wall point.
fn anchor_to_wall(infill_ordered: &mut Polylines, boundary: &ExPolygon, line_w: f64, params: &FillParams) {
    let mut bnd = Vec::new();
    std::iter::once(&boundary.contour).chain(&boundary.holes).for_each(|p| append_lines(&mut bnd, p));
    if bnd.is_empty() {
        return;
    }
    let wall = LinesDistancer::new(bnd);
    // Cut radius: racetracks within the user's infill-anchor reach of the wall are opened so the connector can weld them into the
    // walk via boundary arcs. The radius honours the user's anchor setting AS IS.
    let near_wall = (1.5 * line_w).max(scale_(params.anchor_length_max as f64));
    // An endpoint shared by two or more open fragments is an interior JUNCTION of one tree (lightning fragments split at branch
    // points): the fragments already chain there, so the junction needs no anchor. Only a UNIQUE floating end is a true dead end
    // that needs the approach bead to enter the boundary graph.
    let mut open_end_count: HashMap<(Coord, Coord), usize> = HashMap::new();
    for pl in infill_ordered.iter() {
        if pl.points.len() >= 2 && !is_closed(&pl.points) {
            for end in [pl.points[0], pl.points[pl.points.len() - 1]] {
                *open_end_count.entry((end.x, end.y)).or_default() += 1;
            }
        }
    }
    // A LONE loop that already hugs the wall is a perfect closed path with a free seam: leave it.
    let lone = infill_ordered.len() == 1;
    for pl in infill_ordered.iter_mut() {
        let points = &mut pl.points;
        if points.len() < 4 || !is_closed(points) {
            // OPEN fragment (multiline stub, tree arm): the boundary-graph projection radius is EPSILON, so an end that does not
            // lie exactly ON the wall makes the whole fragment unconnectable.
            if points.len() >= 2 && !is_closed(points) {
                for back in [false, true] {
                    let (end, other) = if back { (points[points.len() - 1], points[0]) } else { (points[0], points[points.len() - 1]) };
                    if open_end_count.get(&(end.x, end.y)).is_some_and(|&count| count > 1) {
                        continue; // interior junction: fragments chain here, a bead would print twice
                    }
                    let (d, anchor) = wall_anchor(&wall, end);
                    if d <= SCALED_EPSILON || d >= near_wall || anchor == other {
                        continue; // degenerate: both ends onto the same wall point
                    }
                    if back {
                        points.push(anchor);
                    } else {
                        points.insert(0, anchor);
                    }
                }
            }
            continue;
        }
        let mut best_i = 0;
        let mut best_d = f64::MAX;
        for (k, &p) in points[..points.len() - 1].iter().enumerate() {
            let d = wall.distance_from_lines::<false>(p).abs();
            if d < best_d {
                best_d = d;
                best_i = k;
            }
        }
        if best_d < near_wall && (!lone || best_d > 1.5 * line_w) {
            let n = points.len() - 1; // closed: last == first
            let p_a = points[best_i];
            let p_b = points[(best_i + n - 1) % n];
            // EXTEND both cut ends with a straight approach bead to their nearest wall points, so they lie ON the contour and the
            // connector can weld the tree into the walk.
            let (a_a, a_b) = (wall_anchor(&wall, p_a).1, wall_anchor(&wall, p_b).1);
            if a_a != a_b {
                points.pop(); // drop duplicated closing vertex
                points.rotate_left(best_i); // open at the wall-nearest vertex
                if squared_norm(vector(a_a, p_a)) > SCALED_EPSILON * SCALED_EPSILON {
                    points.insert(0, a_a);
                }
                if squared_norm(vector(a_b, p_b)) > SCALED_EPSILON * SCALED_EPSILON {
                    points.push(a_b);
                }
            }
        }
    }
}

/// Fill::chain_or_connect_infill() of a single path.
pub fn pellet_chain_or_connect_infill(mut infill_ordered: Polylines, boundary: &ExPolygon, polylines_out: &mut Polylines, spacing: f64, params: &FillParams) {
    let line_w = line_width(params, spacing);
    if params.connect_polygons && !infill_ordered.is_empty() {
        anchor_to_wall(&mut infill_ordered, boundary, line_w, params);
    }

    let out_start = polylines_out.len();
    connect_infill_expolygon(infill_ordered, boundary, polylines_out, spacing, params);

    // Remove tiny isolated STRAY fragments from the connector OUTPUT (open OR closed): a leftover whose whole extent is < 1.5 line
    // widths in BOTH axes is a negligible lightning stub that would otherwise print as a separate fragment reached by a long travel.
    if params.connect_polygons && line_w > 0. {
        let max_stray = 1.5 * line_w;
        let mut kept = polylines_out.split_off(out_start);
        kept.retain(|pl| {
            if pl.points.len() < 2 {
                return false;
            }
            let bb = pl.bounding_box();
            !(((bb.max.x - bb.min.x).max(bb.max.y - bb.min.y) as f64) < max_stray)
        });
        polylines_out.append(&mut kept);
    }
}

/// Joins the lines of a line pattern into one path per island and appends it to polylines_out. With more than one line per wall
/// the lines are joined first and doubled after, so the result is one closed loop.
pub fn pellet_single_path_lines(mut lines: Polylines, surface: &ExPolygon, polylines_out: &mut Polylines, spacing: f64, params: &FillParams, min_length: f64) {
    if params.multiline > 1 {
        // Join before doubling. The joined line is not printed itself, so only the number of its pieces counts.
        let mut row_params = params.clone();
        row_params.multiline_intermediate = true;
        let mut connected = Polylines::new();
        for inner in offset_ex(surface, -(scale_(0.5f64.mul_add(params.multiline as f64, 0.15) * spacing) as f32)) {
            let rows = intersection_pl(lines.as_slice(), &inner);
            if rows.is_empty() {
                continue;
            }
            let mut joined = Polylines::new();
            connect_infill_expolygon(rows, &inner, &mut joined, spacing, &row_params);
            // With an even count a closed line would double into two loops: open it. With an odd count the line itself is printed
            // too and must stay closed, so that it joins the loops around it.
            if params.multiline % 2 == 0 {
                for pl in &mut joined {
                    if pl.points.len() > 3 && is_closed(&pl.points) {
                        pl.points.pop();
                    }
                }
            }
            multiline_fill(&mut joined, params, spacing as f32);
            single_path_splice_loops(&mut joined, scale_(4. * spacing * params.multiline as f64), scale_(spacing), None);
            connected.append(&mut joined);
        }
        if connected.is_empty() {
            multiline_fill(&mut lines, params, spacing as f32); // too narrow to join, not too narrow to fill
        } else {
            lines = connected;
        }
    }

    // Half a line off the wall, so the path along the wall does not overlap it. GingerSlicer keeps only the first island of a
    // surface that this splits; here each island gets its path.
    let mut islands = offset_ex(surface, -(scale_(0.5 * spacing) as f32));
    if islands.is_empty() {
        islands = vec![surface.clone()];
    }
    let first = polylines_out.len();
    for island in &islands {
        let mut cut = intersection_pl(lines.as_slice(), island);
        cut.retain(|pl| !(pl.points.len() < 2 || pl.length() < min_length));
        if !cut.is_empty() {
            Fill::chain_or_connect_infill(cut, island, polylines_out, spacing, params);
        }
    }
    for pl in &mut polylines_out[first..] {
        remove_duplicate_points(&mut pl.points);
    }
}
