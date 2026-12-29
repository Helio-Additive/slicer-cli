//! What OrcaSlicer's ShortestPath.cpp adds: chains of a few segments are the shortest ones, and the chain of the entities of a
//! layer is improved by a local search. The greedy chaining is the shared one.

mod local_search;

use crate::gcode::ordering_strategies::{tsp_2opt_improve, tsp_exact_cycle, tsp_remove_crossings, tsp_rotate_minimize_closing};
use libslic3r::extrusion_entity::ExtrusionEntityType;
use libslic3r::geometry::{BoundingBoxF, Point};
use libslic3r::libslic3r::scaled_epsilon;
use libslic3r::shortest_path::{
    chain_extrusion_entities, chain_points, entity_can_reverse, entity_first_point, entity_is_loop, entity_last_point, reorder_extrusion_entities,
};
use local_search::{chain_nearest_next, chain_travel, improve_chain_by_local_search};

pub use libslic3r_snapmaker::shortest_path::extrusion_entity_has_endpoints;

/// The coordinates of a point in double, `Vec2d`.
pub type Coords = [f64; 2];
/// The order of the segments: their index and whether they are reversed.
pub type Chain = Vec<(usize, bool)>;

pub(crate) fn coords(p: &Point) -> Coords {
    [p.x as f64, p.y as f64]
}

/// `(a - b).squaredNorm()`
pub(crate) fn squared_norm(a: &Coords, b: &Coords) -> f64 {
    let (x, y) = (a[0] - b[0], a[1] - b[1]);
    x * x + y * y
}

/// `(a - b).norm()`
pub(crate) fn norm(a: &Coords, b: &Coords) -> f64 {
    squared_norm(a, b).sqrt()
}

/// `(a.cast<double>() - b.cast<double>()).squaredNorm()`
pub(crate) fn squared_distance(a: &Point, b: &Point) -> f64 {
    squared_norm(&coords(a), &coords(b))
}

/// `(a.cast<double>() - b.cast<double>()).norm()`
pub(crate) fn distance(a: &Point, b: &Point) -> f64 {
    norm(&coords(a), &coords(b))
}

/// ShortestPath.cpp:104-139: the shortest chain of a few segments, by dynamic programming over subsets. `end_points` holds the
/// first and the last point of each segment.
pub fn chain_segments_exact(end_points: &[Coords], could_reverse: &[bool], start: Option<&Coords>) -> Chain {
    let n = could_reverse.len();
    debug_assert!((1..=12).contains(&n) && end_points.len() == 2 * n);
    // State (mask * n + j) * 2 + o: the segments of mask visited, the last one j, flipped when o.
    let num_states = (1usize << n) * n * 2;
    let mut cost = vec![f64::MAX; num_states];
    let mut from = vec![usize::MAX; num_states];
    let entry = |j: usize, o: usize| &end_points[2 * j + o];
    let exit = |j: usize, o: usize| &end_points[2 * j + 1 - o];
    for j in 0..n {
        for o in 0..=usize::from(could_reverse[j]) {
            cost[((1 << j) * n + j) * 2 + o] = start.map_or(0., |start| norm(entry(j, o), start));
        }
    }
    for mask in 1..1usize << n {
        for s in mask * n * 2..(mask + 1) * n * 2 {
            if cost[s] < f64::MAX {
                for k in (0..n).filter(|k| mask >> k & 1 == 0) {
                    for o in 0..=usize::from(could_reverse[k]) {
                        let next = (((mask | 1 << k) * n) + k) * 2 + o;
                        let c = cost[s] + norm(entry(k, o), exit(s / 2 % n, s & 1));
                        if c < cost[next] {
                            cost[next] = c;
                            from[next] = s;
                        }
                    }
                }
            }
        }
    }
    let full = (1usize << n) - 1;
    let mut best = full * n * 2;
    for s in best..num_states {
        if cost[s] < cost[best] {
            best = s;
        }
    }
    let mut out = vec![(0, false); n];
    let mut s = best;
    for segment in out.iter_mut().rev() {
        *segment = (s / 2 % n, s & 1 != 0);
        s = from[s];
    }
    out
}

/// ShortestPath.cpp:1098-1191 `template<size_t K> class NearestPoints`: the K points nearest to a point, from a uniform grid over
/// all of them.
pub(crate) struct NearestPoints<'a> {
    points: &'a [Coords],
    origin: Coords,
    cell: f64,
    cols: i32,
    rows: i32,
    first: Vec<usize>,
    index: Vec<usize>,
}

impl<'a> NearestPoints<'a> {
    pub fn new(points: &'a [Coords]) -> Self {
        let mut bbox = BoundingBoxF::new();
        for p in points {
            bbox.merge_point(libslic3r::geometry::PointF::new(p[0], p[1]));
        }
        let size = if points.is_empty() { [0., 0.] } else { [bbox.max.x - bbox.min.x, bbox.max.y - bbox.min.y] };
        let count = points.len().max(1) as f64;
        let mut cell = (2. * size[0] * size[1] / count).sqrt().max(size[0].max(size[1]) / count);
        if cell <= 0. {
            cell = 1.;
        }
        let origin = if points.is_empty() { [0., 0.] } else { [bbox.min.x, bbox.min.y] };
        let cols = (size[0] / cell) as i32 + 1;
        let rows = (size[1] / cell) as i32 + 1;
        let mut this = Self { points, origin, cell, cols, rows, first: vec![0; cols as usize * rows as usize + 1], index: vec![0; points.len()] };
        for p in points {
            let c = this.cell_of(p);
            this.first[c + 1] += 1;
        }
        for c in 1..this.first.len() {
            this.first[c] += this.first[c - 1];
        }
        let mut next = this.first[..this.first.len() - 1].to_vec();
        for (i, p) in points.iter().enumerate() {
            let c = this.cell_of(p);
            this.index[next[c]] = i;
            next[c] += 1;
        }
        this
    }

    /// The indices of the `k` points nearest to `q` that pass the filter, nearest first, fewer if there are no more.
    pub fn query(&self, k: usize, q: &Coords, filter: impl Fn(usize) -> bool) -> Vec<usize> {
        let mut best: Vec<(f64, usize)> = Vec::with_capacity(k + 1);
        let less = |a: &(f64, usize), b: &(f64, usize)| a.0 < b.0 || (!(b.0 < a.0) && a.1 < b.1);
        let cx = ((q[0] - self.origin[0]) / self.cell).floor().clamp(0., f64::from(self.cols - 1)) as i32;
        let cy = ((q[1] - self.origin[1]) / self.cell).floor().clamp(0., f64::from(self.rows - 1)) as i32;
        let visit = |best: &mut Vec<(f64, usize)>, x: i32, y: i32| {
            if x < 0 || y < 0 || x >= self.cols || y >= self.rows {
                return;
            }
            let c = y as usize * self.cols as usize + x as usize;
            for &i in &self.index[self.first[c]..self.first[c + 1]] {
                if !filter(i) {
                    continue;
                }
                let candidate = (squared_norm(&self.points[i], q), i);
                if best.len() == k && !less(&candidate, &best[k - 1]) {
                    continue;
                }
                let at = best.partition_point(|other| !less(&candidate, other));
                best.insert(at, candidate);
                best.truncate(k);
            }
        };
        // Points beyond ring r are at least r cells away.
        for r in 0..=self.cols.max(self.rows) {
            if r == 0 {
                visit(&mut best, cx, cy);
            } else {
                for d in -r..=r {
                    visit(&mut best, cx + d, cy - r);
                    visit(&mut best, cx + d, cy + r);
                    if d != -r && d != r {
                        visit(&mut best, cx - r, cy + d);
                        visit(&mut best, cx + r, cy + d);
                    }
                }
            }
            let reach = f64::from(r) * self.cell;
            if best.len() == k && best[k - 1].0 <= reach * reach {
                break;
            }
        }
        best.into_iter().map(|(_, i)| i).collect()
    }

    fn cell_of(&self, p: &Coords) -> usize {
        let x = (((p[0] - self.origin[0]) / self.cell) as i32).clamp(0, self.cols - 1);
        let y = (((p[1] - self.origin[1]) / self.cell) as i32).clamp(0, self.rows - 1);
        y as usize * self.cols as usize + x as usize
    }
}

/// ShortestPath.cpp:1428-1471 `chain_extrusion_entities_impl()` with `improve`.
fn chain_extrusion_entities_improved(entities: &[ExtrusionEntityType], start_near: &Point) -> Chain {
    let mut out = chain_extrusion_entities(entities, Some(start_near));
    if out.len() > 1 {
        let end_points: Vec<Coords> =
            entities.iter().flat_map(|entity| [coords(&entity_first_point(entity)), coords(&entity_last_point(entity))]).collect();
        let reversible: Vec<bool> = entities.iter().map(|entity| entity_is_loop(entity) || entity_can_reverse(entity)).collect();
        let start = coords(start_near);
        if entities.len() <= 8 {
            // Few paths are chained exactly; the local search below can stop short of the shortest chain.
            out = chain_segments_exact(&end_points, &reversible, Some(&start));
        } else {
            improve_chain_by_local_search(&mut out, &end_points, &reversible, Some(&start));
            // The greedy chain can settle into a sweep that local moves cannot undo, which a nearest-next chain may avoid.
            let mut nearest_next = chain_nearest_next(&end_points, &reversible, &start);
            if chain_travel(&nearest_next, &end_points, &start) < chain_travel(&out, &end_points, &start) - scaled_epsilon() {
                improve_chain_by_local_search(&mut nearest_next, &end_points, &reversible, Some(&start));
                out = nearest_next;
            }
        }
        for segment in &mut out {
            if entity_is_loop(&entities[segment.0]) {
                // Ignore reversals for loops, as the start point equals the end point.
                segment.1 = false;
            }
        }
    }
    out
}

/// ShortestPath.cpp:1501-1505 and 1513-1528 `chain_and_reorder_extrusion_entities()` with a `const Point &start_near`: the
/// functions the G-code export calls. (The one with a `const Point *` is the shared function.)
pub fn chain_and_reorder_extrusion_entities(entities: &mut Vec<ExtrusionEntityType>, start_near: &Point) {
    entities.retain(extrusion_entity_has_endpoints);
    let chain = chain_extrusion_entities_improved(entities, start_near);
    reorder_extrusion_entities(entities, &chain);
}

/// ShortestPath.cpp:1579-1622: moves runs of up to 3 points of a cycle to where it gets shorter.
fn improve_cycle_by_or_opt(path: &mut Vec<usize>, points: &[Point]) -> bool {
    let pn = path.len();
    if pn < 5 {
        return false;
    }
    let coords: Vec<Coords> = points.iter().map(coords).collect();
    let grid = NearestPoints::new(&coords);
    let mut pos = vec![0; points.len()];
    let refresh = |pos: &mut Vec<usize>, path: &[usize]| {
        for (k, &p) in path.iter().enumerate() {
            pos[p] = k;
        }
    };
    refresh(&mut pos, path);
    let dist = |path: &[usize], a: usize, b: usize| norm(&coords[path[a % pn]], &coords[path[b % pn]]);
    let min_gain = scaled_epsilon();
    let mut improved = false;
    let mut moved = true;
    while moved {
        moved = false;
        for len in 1..=3 {
            let mut i = 1;
            while i + len <= pn {
                // The run path[i..last] goes between path[k] and path[k + 1].
                let last = i + len - 1;
                let removal = dist(path, i - 1, i) + dist(path, last, last + 1) - dist(path, i - 1, last + 1);
                let place = || {
                    for end in [path[i], path[last]] {
                        for q in grid.query(8, &coords[end], |idx| idx != end) {
                            for k in [(pos[q] + pn - 1) % pn, pos[q]] {
                                if k + 1 >= i && k <= last {
                                    continue;
                                }
                                let base = dist(path, k, k + 1);
                                let kept = dist(path, k, i) + dist(path, last, k + 1) - base;
                                let reversed = dist(path, k, last) + dist(path, i, k + 1) - base;
                                if kept.min(reversed) > removal - min_gain {
                                    continue;
                                }
                                return Some((k, reversed < kept));
                            }
                        }
                    }
                    None
                };
                if removal > min_gain {
                    if let Some((k, reversed)) = place() {
                        let mut run: Vec<usize> = path.drain(i..=last).collect();
                        if reversed {
                            run.reverse();
                        }
                        let at = if k < i { k + 1 } else { k + 1 - len };
                        path.splice(at..at, run);
                        refresh(&mut pos, path);
                        moved = true;
                        improved = true;
                    }
                }
                i += 1;
            }
        }
    }
    improved
}

/// ShortestPath.cpp:1624-1649 `std::vector<size_t> chain_points_with_postprocessing(const Points &points, const Point
/// *start_near)`
pub fn chain_points_with_postprocessing(points: &[Point], start_near: Option<&Point>) -> Vec<usize> {
    let mut path;
    if points.len() <= 10 {
        // Orca: few points are toured exactly, from the point nearest start_near toward its nearer neighbor.
        path = tsp_exact_cycle(points);
        if let Some(start_near) = start_near.filter(|_| path.len() > 2) {
            let mut nearest = 0;
            for i in 1..path.len() {
                if squared_distance(&points[path[i]], start_near) < squared_distance(&points[path[nearest]], start_near) {
                    nearest = i;
                }
            }
            path.rotate_left(nearest);
            let front = &points[path[0]];
            if squared_distance(&points[path[path.len() - 1]], front) < squared_distance(&points[path[1]], front) {
                path[1..].reverse();
            }
        }
    } else {
        path = chain_points(points, start_near);
        // Alternate 2-opt, or-opt and crossing removal: each can open moves for the others. Break early if none improves.
        for _iter in 0..3 {
            let mut improved = tsp_2opt_improve(&mut path, points);
            improved |= improve_cycle_by_or_opt(&mut path, points);
            improved |= tsp_remove_crossings(&mut path, points);
            if !improved {
                break;
            }
        }
    }
    if start_near.is_none() {
        tsp_rotate_minimize_closing(&mut path, points);
    }
    path
}
