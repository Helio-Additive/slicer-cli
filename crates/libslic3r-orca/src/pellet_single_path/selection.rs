//! Passes 1 to 3 of `connect_infill_single_path` (Fill/PelletSinglePath.inc): which stretches of the contours are extruded.
//!
//! With every gap available each boundary contour is a ring and the fragments are chords, so every vertex has degree 3. A
//! selection where every vertex keeps exactly ONE of its two gaps (all degrees even) is an alternating "phase" of kept gaps along
//! the ring; a phase boundary ("defect") makes its vertex odd. The number of trails is max(1, odd/2): a pure connected phase is
//! one closed loop, two defects give one open path, and so on.

use super::{distance, dot, norm, squared_norm, vector, SinglePath};
use crate::fill_base::SCALED_EPSILON;
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::clipper::libcxx_sort;
use libslic3r::fill::fill_base::{BoundaryInfillGraph, ContourIntersectionPoint, BOUNDARY_IDX_UNCONNECTED};
use libslic3r::geometry::{Line, Point};
use libslic3r_snapmaker::libslic3r::scale_;
use std::f64::consts::PI;

const NONE: usize = usize::MAX;

pub struct SinglePathEdge {
    /// vertex = index into the intersection points; for fragment edges v1 = 2i (front), v2 = 2i + 1 (back)
    pub v1: usize,
    pub v2: usize,
    pub is_gap: bool,
    /// odd-degree pairing edge: splits the trail (one travel move) unless it is bridged
    pub is_virtual: bool,
    /// gaps only
    pub contour_idx: usize,
    /// a released gap stays in the adjacency lists but is skipped everywhere
    pub active: bool,
    pub used: bool,
}

impl SinglePathEdge {
    pub fn other(&self, v: usize) -> usize {
        if self.v1 == v {
            self.v2
        } else {
            self.v1
        }
    }
}

/// A run of gaps on one contour.
#[derive(Clone, Copy)]
struct Arc {
    c: usize,
    first: usize,
    len: usize,
    cost: f64,
}

pub struct Selection<'a> {
    graph: &'a BoundaryInfillGraph,
    cps: &'a [ContourIntersectionPoint],
    standalone: &'a [bool],
    path: &'a SinglePath,
    pub edges: Vec<SinglePathEdge>,
    pub adjacency: Vec<Vec<usize>>,
    /// Vertices of each contour, sorted along the contour. Gap k of a contour joins its k-th and (k+1 modulo m)-th vertex.
    contour_vertices: Vec<Vec<usize>>,
    gap_blocked: Vec<Vec<bool>>,
    gap_taken: Vec<Vec<bool>>,
    gap_edge: Vec<Vec<usize>>,
    gap_degree: Vec<u32>,
}

impl<'a> Selection<'a> {
    pub fn new(graph: &'a BoundaryInfillGraph, standalone: &'a [bool], fragment_lines: Vec<Line>, path: &'a SinglePath) -> Self {
        let cps = graph.map_infill_end_point_to_boundary.as_slice();
        let n_vertices = cps.len();
        let mut contour_vertices = vec![Vec::new(); graph.boundary.len()];
        for v in 0..n_vertices {
            if !standalone[v / 2] && cps[v].contour_idx != BOUNDARY_IDX_UNCONNECTED {
                contour_vertices[cps[v].contour_idx].push(v);
            }
        }
        for cv in &mut contour_vertices {
            libcxx_sort(cv, |&l, &r| cps[l].param < cps[r].param);
        }
        let mut selection = Self {
            graph,
            cps,
            standalone,
            path,
            edges: Vec::new(),
            adjacency: vec![Vec::new(); n_vertices],
            gap_blocked: Vec::new(),
            gap_taken: contour_vertices.iter().map(|cv| vec![false; cv.len()]).collect(),
            gap_edge: contour_vertices.iter().map(|cv| vec![NONE; cv.len()]).collect(),
            gap_degree: vec![0; n_vertices],
            contour_vertices,
        };
        for (i, &standalone) in standalone.iter().enumerate() {
            if !standalone {
                selection.add_edge(SinglePathEdge { v1: 2 * i, v2: 2 * i + 1, is_gap: false, is_virtual: false, contour_idx: 0, active: true, used: false });
            }
        }
        selection.gap_blocked = selection.blocked_gaps(fragment_lines);
        selection
    }

    fn add_edge(&mut self, edge: SinglePathEdge) {
        self.adjacency[edge.v1].push(self.edges.len());
        self.adjacency[edge.v2].push(self.edges.len());
        self.edges.push(edge);
    }

    /// A gap arc that runs nearly PARALLEL to an infill fragment at less than one extrusion width apart would re-extrude that
    /// fragment. Such gaps are treated as nonexistent.
    fn blocked_gaps(&self, fragment_lines: Vec<Line>) -> Vec<Vec<bool>> {
        let distancer = LinesDistancer::new(fragment_lines.clone());
        let dist_colliding = 0.8 * scale_(self.path.spacing);
        let max_coincident = 1.5 * scale_(self.path.spacing);
        let cos_parallel = (25. * PI / 180.).cos();
        let blocked = |c: usize, k: usize| -> bool {
            let cv = &self.contour_vertices[c];
            let contour = &self.graph.boundary[c];
            let idx_to = self.cps[cv[(k + 1) % cv.len()]].point_idx;
            let mut coincident = 0.;
            let mut i = self.cps[cv[k]].point_idx;
            while i != idx_to && coincident <= max_coincident {
                let prev = contour[i];
                i = if i + 1 == contour.len() { 0 } else { i + 1 };
                let seg = vector(prev, contour[i]);
                let len = norm(seg);
                if len <= 0. {
                    continue;
                }
                let mid = Point::new((prev.x + contour[i].x) / 2, (prev.y + contour[i].y) / 2);
                let (dist, line_idx, _) = distancer.distance_from_lines_extra::<false>(mid);
                if dist < dist_colliding {
                    let frag = vector(fragment_lines[line_idx].a, fragment_lines[line_idx].b);
                    let frag_len = norm(frag);
                    if frag_len > 0. && dot(seg, frag).abs() > cos_parallel * len * frag_len {
                        coincident += len;
                    }
                }
            }
            coincident > max_coincident
        };
        (0..self.contour_vertices.len()).map(|c| (0..self.contour_vertices[c].len()).map(|k| blocked(c, k)).collect()).collect()
    }

    /// `force_blocked`: also a gap that re-extrudes a coincident fragment. Without it such a gap leaves a defect.
    fn take_gap(&mut self, c: usize, k: usize, force_blocked: bool) {
        if self.gap_blocked[c][k] && !force_blocked {
            return;
        }
        let cv = &self.contour_vertices[c];
        let (v1, v2) = (cv[k], cv[(k + 1) % cv.len()]);
        let edge = self.gap_edge[c][k];
        if edge != NONE && !self.edges[edge].active {
            self.edges[edge].active = true;
        } else {
            self.gap_edge[c][k] = self.edges.len();
            self.add_edge(SinglePathEdge { v1, v2, is_gap: true, is_virtual: false, contour_idx: c, active: true, used: false });
        }
        self.gap_taken[c][k] = true;
        self.gap_degree[v1] += 1;
        self.gap_degree[v2] += 1;
    }

    fn release_gap(&mut self, c: usize, k: usize) {
        self.edges[self.gap_edge[c][k]].active = false;
        self.gap_taken[c][k] = false;
        let cv = &self.contour_vertices[c];
        self.gap_degree[cv[k]] -= 1;
        self.gap_degree[cv[(k + 1) % cv.len()]] -= 1;
    }

    fn toggle_gap(&mut self, c: usize, k: usize, force_blocked: bool) {
        if self.gap_taken[c][k] {
            self.release_gap(c, k);
        } else {
            self.take_gap(c, k, force_blocked);
        }
    }

    fn toggle_range(&mut self, c: usize, first: usize, len: usize, force_blocked: bool) {
        let m = self.contour_vertices[c].len();
        for l in 0..len {
            self.toggle_gap(c, (first + l) % m, force_blocked);
        }
    }

    fn gap_length(&self, c: usize, v_from: usize, v_to: usize) -> f64 {
        let d = self.cps[v_to].param - self.cps[v_from].param;
        if d < 0. {
            d + self.contour_length(c)
        } else {
            d
        }
    }

    fn contour_length(&self, c: usize) -> f64 {
        self.graph.boundary_params[c].last().copied().unwrap_or(0.)
    }

    fn vertex_point(&self, v: usize) -> Point {
        self.graph.boundary[self.cps[v].contour_idx][self.cps[v].point_idx]
    }

    /// degree = 1 fragment + gap_degree
    fn is_odd(&self, v: usize) -> bool {
        self.gap_degree[v] % 2 == 0
    }

    /// The connected component of each vertex and their number.
    fn component_labels(&self) -> (Vec<usize>, usize) {
        let mut comp = vec![NONE; self.adjacency.len()];
        let mut stack = Vec::new();
        let mut count = 0;
        for v in 0..comp.len() {
            if self.standalone[v / 2] || comp[v] != NONE {
                continue;
            }
            comp[v] = count;
            stack.push(v);
            while let Some(u) = stack.pop() {
                for &e in &self.adjacency[u] {
                    if self.edges[e].active {
                        let w = self.edges[e].other(u);
                        if comp[w] == NONE {
                            comp[w] = count;
                            stack.push(w);
                        }
                    }
                }
            }
            count += 1;
        }
        (comp, count)
    }

    fn count_odd(&self) -> usize {
        self.contour_vertices.iter().flatten().filter(|&&v| self.is_odd(v)).count()
    }

    /// Cost of a selection, in TRAVEL terms at G-code export. A component with all degrees even comes out as ONE CLOSED loop: the
    /// exporter enters it wherever the toolhead happens to arrive, so it costs one short hop. A component with 2k odd vertices
    /// comes out as k OPEN trails whose two fixed ends the toolhead must reach and leave EXACTLY there. For the final emission an
    /// open trail is therefore priced as 4 closed pieces; intermediate multiline rows are re-closed later: the plain trail count.
    fn count_trails(&self) -> usize {
        let open_trail_cost = if self.path.final_emission { 4 } else { 1 };
        let (comp, n_comp) = self.component_labels();
        let mut odd = vec![0; n_comp];
        for &v in self.contour_vertices.iter().flatten() {
            if self.is_odd(v) {
                odd[comp[v]] += 1;
            }
        }
        odd.into_iter().map(|o| if o == 0 { 1 } else { open_trail_cost * (o / 2) }).sum()
    }

    /// Start from the per-contour phase that minimizes the component count, then greedily flip sectors.
    pub fn select(&mut self) {
        if self.solve_exactly() {
            return;
        }
        self.initial_phase();
        self.swap_phases();
        self.flip_sectors();
        if self.path.final_emission {
            self.close_free_runs();
            self.slide_defects();
            self.close_by_last_resort();
        }
    }

    /// Exact min-pieces solve for a SINGLE-contour island: with 0 defects the selection must alternate (2 candidates); fixing a
    /// defect PAIR determines the whole selection up to the same phase bit. The full space is 2 + 2*C(m,2) candidates.
    fn solve_exactly(&mut self) -> bool {
        if self.contour_vertices.len() != 1 {
            return false;
        }
        let cv = &self.contour_vertices[0];
        let m = cv.len();
        if !(4..=160).contains(&m) || m % 2 != 0 {
            return false;
        }
        let lining_tiebreak = self.path.wall_lining && self.path.final_emission;
        // Fragment (chord) connectivity is selection-independent: precompute the pairs of ring positions.
        let mut pos_of = vec![NONE; self.adjacency.len()];
        for (p, &v) in cv.iter().enumerate() {
            pos_of[v] = p;
        }
        let chords = (0..self.standalone.len()).filter(|&i| !self.standalone[i]);
        let chord_pairs: Vec<(usize, usize)> = chords.map(|i| (pos_of[2 * i], pos_of[2 * i + 1])).collect();

        fn find(uf: &mut [usize], mut x: usize) -> usize {
            while uf[x] != x {
                uf[x] = uf[uf[x]];
                x = uf[x];
            }
            x
        }
        let mut uf = vec![0; m];
        let mut solve_components = |sel: &[bool]| -> usize {
            uf.iter_mut().enumerate().for_each(|(i, parent)| *parent = i);
            let gaps = (0..m).filter(|&k| sel[k]).map(|k| (k, (k + 1) % m));
            for (a, b) in chord_pairs.iter().copied().chain(gaps) {
                let (from, to) = (find(&mut uf, a), find(&mut uf, b));
                uf[from] = to;
            }
            (0..m).filter(|&v| uf[v] == v).count()
        };
        // The selection determined by a defect set (ring positions) and the phase bit. Crossing a NON-defect vertex flips the state
        // of the gap, a defect keeps it. Consistent iff the wrap parity matches.
        let build_sel = |da: usize, db: usize, phase: bool, sel: &mut [bool]| -> bool {
            let mut cur = phase;
            for k in 0..m {
                sel[k] = cur;
                let v = (k + 1) % m;
                if v != da && v != db {
                    cur = !cur;
                }
            }
            (sel[0] == sel[m - 1]) == (da == 0 || db == 0)
        };
        // Cost: pieces first, then blocked gaps taken (each is a stretch of doubled bead), then open ends, then the mouth span; on
        // the final lightning emission, ties break toward the selection covering MORE wall.
        struct ExactBest {
            cost: (usize, usize, usize, f64),
            coverage: f64,
            sel: Vec<bool>,
        }
        let mut best: Option<ExactBest> = None;
        let mut sel = vec![false; m];
        let mut consider = |da: usize, db: usize, phase: bool| {
            if !build_sel(da, db, phase, &mut sel) {
                return;
            }
            let blocked_used = (0..m).filter(|&k| sel[k] && self.gap_blocked[0][k]).count();
            let (ndef, mouth) = if da == db { (0, 0.) } else { (2, distance(self.vertex_point(cv[db]), self.vertex_point(cv[da]))) };
            let cost = (solve_components(&sel), blocked_used, ndef, mouth);
            let mut coverage = 0.;
            if lining_tiebreak {
                for k in (0..m).filter(|&k| sel[k]) {
                    coverage += self.gap_length(0, cv[k], cv[(k + 1) % m]);
                }
            }
            let better = best.as_ref().is_none_or(|b| cost < b.cost || (lining_tiebreak && cost == b.cost && coverage > b.coverage));
            if better {
                best = Some(ExactBest { cost, coverage, sel: sel.clone() });
            }
        };
        // 0-defect candidates: the sentinel matches no vertex, so the alternation runs the whole ring (the two pure phases).
        for phase in [false, true] {
            consider(NONE, NONE, phase);
        }
        for da in 0..m {
            for db in da + 1..m {
                for phase in [false, true] {
                    consider(da, db, phase);
                }
            }
        }
        let Some(best) = best else { return false };
        for k in (0..m).filter(|&k| best.sel[k]) {
            self.take_gap(0, k, true);
        }
        true
    }

    /// Initial alternating phase per contour.
    fn initial_phase(&mut self) {
        for c in 0..self.contour_vertices.len() {
            let m = self.contour_vertices[c].len();
            if m >= 2 {
                for k in (0..m).step_by(2) {
                    if k + 1 < m || m % 2 == 0 {
                        self.take_gap(c, k, false);
                    }
                }
            }
        }
    }

    /// Extruded wall coverage of one contour's current phase (taken gap length).
    fn contour_coverage(&self, c: usize) -> f64 {
        let cv = &self.contour_vertices[c];
        let mut coverage = 0.;
        for k in (0..cv.len()).filter(|&k| self.gap_taken[c][k]) {
            coverage += self.gap_length(c, cv[k], cv[(k + 1) % cv.len()]);
        }
        coverage
    }

    /// Greedy per-contour phase swap (toggle all gaps of one contour) while it helps. Under wall lining the phase that covers MORE
    /// wall is preferred on ties.
    fn swap_phases(&mut self) {
        let wall_lining = self.path.wall_lining;
        let mut trails = self.count_trails();
        for c in 0..self.contour_vertices.len() {
            let m = self.contour_vertices[c].len();
            if m < 2 {
                continue;
            }
            let odds_before = if wall_lining { self.count_odd() } else { 0 };
            let cov_before = if wall_lining { self.contour_coverage(c) } else { 0. };
            self.toggle_range(c, 0, m, false);
            let trails_swapped = self.count_trails();
            if trails_swapped < trails {
                trails = trails_swapped;
            } else if wall_lining
                && self.path.final_emission
                && trails_swapped == trails
                && self.count_odd() == odds_before
                && self.contour_coverage(c) > cov_before
            {
                // equal cost, more wall covered: keep the lining phase
            } else {
                self.toggle_range(c, 0, m, false); // revert
            }
        }
    }

    /// Greedy sector flips. Candidate sector boundaries: gaps adjacent to defect vertices and deleted gaps on a component frontier;
    /// a sector is any range between two candidates of the same contour. Accept the flip that lexicographically improves
    /// (components, odd vertices, flipped range length).
    fn flip_sectors(&mut self) {
        for _ in 0..self.adjacency.len() + 16 {
            let (comp, _) = self.component_labels();
            let trails = self.count_trails();
            let odds = self.count_odd();
            if trails <= 1 && odds == 0 {
                break;
            }
            let (mut best_c, mut best_first, mut best_len) = (0, 0, 0);
            let (mut best_trails, mut best_odds) = (trails, odds);
            for c in 0..self.contour_vertices.len() {
                let m = self.contour_vertices[c].len();
                if m < 2 {
                    continue;
                }
                let cand = self.sector_boundaries(c, &comp);
                for &first in &cand {
                    for &last in &cand {
                        let len = (last + m - first) % m;
                        if len == 0 {
                            continue;
                        }
                        self.toggle_range(c, first, len, false);
                        let trails2 = self.count_trails();
                        let odds2 = self.count_odd();
                        self.toggle_range(c, first, len, false); // revert
                        if trails2 < best_trails
                            || (trails2 == best_trails && odds2 < best_odds)
                            || (trails2 == best_trails && odds2 == best_odds && best_len != 0 && len < best_len)
                        {
                            (best_c, best_first, best_len) = (c, first, len);
                            (best_trails, best_odds) = (trails2, odds2);
                        }
                    }
                }
            }
            if best_len == 0 || (best_trails == trails && best_odds >= odds) {
                break;
            }
            self.toggle_range(best_c, best_first, best_len, false);
        }
    }

    fn sector_boundaries(&self, c: usize, comp: &[usize]) -> Vec<usize> {
        let cv = &self.contour_vertices[c];
        let m = cv.len();
        let mut cand = Vec::new();
        for pos in 0..m {
            if self.is_odd(cv[pos]) {
                // defect vertex: both its gaps qualify as boundaries
                cand.extend([(pos + m - 1) % m, pos]);
            }
            if !self.gap_taken[c][pos] && comp[cv[pos]] != comp[cv[(pos + 1) % m]] {
                // deleted frontier gap
                cand.extend([pos, (pos + 1) % m]);
            }
        }
        cand.sort_unstable();
        cand.dedup();
        cand.truncate(48); // keep the search bounded on huge islands
        cand
    }

    /// The arcs between two defects of one contour, both ways round, contour by contour.
    fn defect_arcs(&self) -> Vec<Arc> {
        let mut arcs = Vec::new();
        for (c, cv) in self.contour_vertices.iter().enumerate() {
            let m = cv.len();
            if m < 2 {
                continue;
            }
            let defects: Vec<usize> = (0..m).filter(|&k| self.is_odd(cv[k])).collect();
            for a in 0..defects.len() {
                for b in a + 1..defects.len() {
                    for (from, to) in [(defects[a], defects[b]), (defects[b], defects[a])] {
                        arcs.push(Arc { c, first: from, len: (to + m - from) % m, cost: self.gap_length(c, cv[from], cv[to]) });
                    }
                }
            }
        }
        arcs
    }

    /// Pass 3a (a), free-run closure: when two defects are joined by a run of consecutive FREE gaps, take the whole run. Shortest
    /// runs first; the limit is a quarter of the contour or the user's anchor length.
    fn close_free_runs(&mut self) {
        loop {
            let mut best: Option<Arc> = None;
            for arc in self.defect_arcs() {
                let max_run = (0.25 * self.contour_length(arc.c)).max(self.path.anchor_max);
                if arc.cost > max_run || best.is_some_and(|best| arc.cost >= best.cost) {
                    continue;
                }
                let m = self.contour_vertices[arc.c].len();
                let is_free = |k: usize| !self.gap_taken[arc.c][k] && !self.gap_blocked[arc.c][k];
                if (0..arc.len).all(|l| is_free((arc.first + l) % m)) {
                    best = Some(arc);
                }
            }
            let Some(best) = best else { break };
            self.toggle_range(best.c, best.first, best.len, false);
        }
    }

    /// Pass 3a (b), defect sliding: pair the remaining defects like the virtual pairing of `augment` will and walk them toward
    /// each other one gap at a time. Toggling a single gap moves the defect to the adjacent vertex. Releasing a taken gap may
    /// disconnect the serpentine, so that step is rolled back when it hurts. A blocked gap stops the walk.
    fn slide_defects(&mut self) {
        let (comp, n_comp) = self.component_labels();
        // vertex -> its contour and its position there
        let mut vpos = vec![(NONE, 0); self.adjacency.len()];
        let mut defects_by_comp = vec![Vec::new(); n_comp];
        for (c, cv) in self.contour_vertices.iter().enumerate() {
            for (k, &v) in cv.iter().enumerate() {
                vpos[v] = (c, k);
                if self.is_odd(v) {
                    defects_by_comp[comp[v]].push(v);
                }
            }
        }
        for mut defects in defects_by_comp {
            while let Some((va, vb)) = self.take_nearest_pair(&mut defects) {
                if !self.slide_defect(&vpos, va, vb) {
                    self.slide_defect(&vpos, vb, va);
                }
            }
        }
    }

    /// Whether the walk stepped onto another defect: both resolved, the trail closed there.
    fn slide_defect(&mut self, vpos: &[(usize, usize)], mut v: usize, other: usize) -> bool {
        let target = self.vertex_point(other);
        for _ in 0..512 {
            let (c, k) = vpos[v];
            if c == NONE {
                break;
            }
            let cv = &self.contour_vertices[c];
            let m = cv.len();
            if m < 2 {
                break;
            }
            let mut best_d = distance(self.vertex_point(v), target);
            let mut best = None;
            for (gap, to) in [(k, cv[(k + 1) % m]), ((k + m - 1) % m, cv[(k + m - 1) % m])] {
                if to == v || self.gap_blocked[c][gap] {
                    continue;
                }
                let d = distance(self.vertex_point(to), target);
                if d < best_d - SCALED_EPSILON {
                    best_d = d;
                    best = Some((gap, to));
                }
            }
            let Some((gap, to)) = best else { break };
            let releases = self.gap_taken[c][gap];
            let trails_before = if releases { self.count_trails() } else { 0 };
            let odds_before = self.count_odd();
            self.toggle_gap(c, gap, false);
            if releases && self.count_trails() > trails_before {
                self.toggle_gap(c, gap, false); // roll back: it would split the serpentine
                break;
            }
            if self.count_odd() + 2 <= odds_before {
                return true;
            }
            v = to;
        }
        false
    }

    /// Pass 3a (c), LAST RESORT: the surviving pairs sit behind BLOCKED and/or TAKEN gaps. TOGGLE a whole arc between two defects:
    /// a range toggle flips the parity of exactly its two boundary vertices. Guards: the forced overlapped-bead length is capped,
    /// and the toggle is reverted unless the defect pair is resolved without raising the cost.
    fn close_by_last_resort(&mut self) {
        let max_blocked_take = (25. * self.path.line_w).max(self.path.anchor_max);
        loop {
            // Candidate arcs, shortest first, so the rewiring stays local.
            let mut cand = self.defect_arcs();
            cand.retain(|arc| {
                let cv = &self.contour_vertices[arc.c];
                let m = cv.len();
                let mut blocked_take = 0.;
                for k in (0..arc.len).map(|l| (arc.first + l) % m) {
                    if self.gap_blocked[arc.c][k] && !self.gap_taken[arc.c][k] {
                        blocked_take += self.gap_length(arc.c, cv[k], cv[(k + 1) % m]);
                    }
                }
                blocked_take <= max_blocked_take
            });
            libcxx_sort(&mut cand, |l, r| l.cost < r.cost);
            let applied = cand.into_iter().any(|arc| {
                let trails_before = self.count_trails();
                let odds_before = self.count_odd();
                self.toggle_range(arc.c, arc.first, arc.len, true);
                if self.count_odd() + 2 <= odds_before && self.count_trails() <= trails_before {
                    return true;
                }
                self.toggle_range(arc.c, arc.first, arc.len, true); // revert
                false
            });
            if !applied {
                break;
            }
        }
    }

    /// Takes the pair of vertices with the shortest EUCLIDEAN distance out of the list.
    fn take_nearest_pair(&self, vertices: &mut Vec<usize>) -> Option<(usize, usize)> {
        if vertices.len() < 2 {
            return None;
        }
        let (mut best_i, mut best_j, mut best_d) = (0, 1, f64::MAX);
        for i in 0..vertices.len() {
            for j in i + 1..vertices.len() {
                let d = squared_norm(vector(self.vertex_point(vertices[i]), self.vertex_point(vertices[j])));
                if d < best_d {
                    (best_i, best_j, best_d) = (i, j, d);
                }
            }
        }
        let vb = vertices.remove(best_j);
        let va = vertices.remove(best_i);
        Some((va, vb))
    }

    /// Pass 3b: Euler augmentation. The stack-based Hierholzer is only valid on Eulerian components: pair ALL remaining odd-degree
    /// vertices of each component with virtual edges, each of which splits the trail there (one travel move).
    pub fn augment(&mut self) {
        let (comp, n_comp) = self.component_labels();
        let mut odd_by_comp = vec![Vec::new(); n_comp];
        for v in 0..comp.len() {
            if !self.standalone[v / 2] && self.is_odd(v) {
                odd_by_comp[comp[v]].push(v);
            }
        }
        for mut odd in odd_by_comp {
            while let Some((v1, v2)) = self.take_nearest_pair(&mut odd) {
                self.add_edge(SinglePathEdge { v1, v2, is_gap: false, is_virtual: true, contour_idx: 0, active: true, used: false });
            }
        }
    }
}
