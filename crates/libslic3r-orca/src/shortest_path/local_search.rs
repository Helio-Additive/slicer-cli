//! ShortestPath.cpp:1193-1426: a chain of segments made shorter by moves of its parts (2-opt and or-opt with neighbor lists).

use super::{norm, Chain, Coords, NearestPoints};
use libslic3r::libslic3r::scaled_epsilon;
use std::collections::VecDeque;

/// The position before the first one, `size_t(-1)`.
const FRONT: usize = usize::MAX;
/// The 32 nearest end points are the candidates, which covers every move on short chains; 8 missed much of the gain.
const K: usize = 32;

/// The chain during the search, the variables and lambdas of `improve_chain_by_local_search()`. Positions count along the
/// chain, segments and end points keep their indices; end point `e` is one of segment `e / 2`.
struct Search<'a> {
    n: usize,
    end_points: &'a [Coords],
    could_reverse: &'a [bool],
    start_near: Option<&'a Coords>,
    order: Vec<usize>,
    pos: Vec<usize>,
    /// How many segments before a position cannot reverse.
    fixed_before: Vec<usize>,
    flipped: Vec<bool>,
    neighbors: Vec<Vec<usize>>,
    start_neighbors: Vec<usize>,
    /// Segments to examine, by id, each queued once.
    queue: VecDeque<usize>,
    queued: Vec<bool>,
    min_gain: f64,
}

fn dist(a: Option<&Coords>, b: Option<&Coords>) -> f64 {
    match (a, b) {
        (Some(a), Some(b)) => norm(a, b),
        _ => 0.,
    }
}

impl Search<'_> {
    /// Updates positions lo..hi after a move, which keeps the number of segments that cannot reverse past hi.
    fn refresh(&mut self, lo: usize, hi: usize) {
        for k in lo..=hi {
            self.pos[self.order[k]] = k;
            self.fixed_before[k + 1] = self.fixed_before[k] + usize::from(!self.could_reverse[self.order[k]]);
        }
    }
    fn entry_idx(&self, k: usize) -> usize {
        2 * self.order[k] + usize::from(self.flipped[self.order[k]])
    }
    fn exit_idx(&self, k: usize) -> usize {
        2 * self.order[k] + 1 - usize::from(self.flipped[self.order[k]])
    }
    fn entry(&self, k: usize) -> Option<&Coords> {
        Some(&self.end_points[self.entry_idx(k)])
    }
    fn exit(&self, k: usize) -> Option<&Coords> {
        Some(&self.end_points[self.exit_idx(k)])
    }
    fn is_exit(&self, e: usize) -> bool {
        (e & 1 != 0) != self.flipped[e >> 1]
    }
    fn reversible(&self, i: usize, j: usize) -> bool {
        self.fixed_before[j + 1] == self.fixed_before[i]
    }
    /// Travel end points around position k, null where the chain is open.
    fn prev_exit(&self, k: usize) -> Option<&Coords> {
        if k > 0 {
            self.exit(k - 1)
        } else {
            self.start_near
        }
    }
    fn next_entry(&self, k: usize) -> Option<&Coords> {
        if k + 1 < self.n {
            self.entry(k + 1)
        } else {
            None
        }
    }
    fn enqueue(&mut self, k: usize) {
        if k < self.n && !self.queued[self.order[k]] {
            self.queued[self.order[k]] = true;
            self.queue.push_back(self.order[k]);
        }
    }

    /// Reverses positions i..j if that shortens the chain.
    fn try_2opt(&mut self, i: usize, j: usize) -> bool {
        if !self.reversible(i, j) {
            return false;
        }
        let (a, b) = (self.prev_exit(i), self.next_entry(j));
        if dist(a, self.exit(j)) + dist(self.entry(i), b) > dist(a, self.entry(i)) + dist(self.exit(j), b) - self.min_gain {
            return false;
        }
        self.order[i..=j].reverse();
        for k in i..=j {
            self.flipped[self.order[k]] ^= true;
        }
        self.refresh(i, j);
        for k in [i.wrapping_sub(1), i, j, j + 1] {
            self.enqueue(k);
        }
        true
    }

    /// Moves positions i..last after position gap (`FRONT` for the front) if that shortens the chain.
    fn try_oropt(&mut self, i: usize, last: usize, gap: usize) -> bool {
        let after_gap = gap.wrapping_add(1);
        if after_gap == i || (gap >= i && gap <= last) {
            return false;
        }
        let a = if gap == FRONT { self.start_near } else { self.exit(gap) };
        let b = if after_gap < self.n { self.entry(after_gap) } else { None };
        let removal_gain = self.removal_gain(i, last);
        let base = dist(a, b);
        let cost_kept = dist(a, self.entry(i)) + dist(self.exit(last), b) - base;
        let cost_flipped =
            if self.reversible(i, last) { dist(a, self.exit(last)) + dist(self.entry(i), b) - base } else { f64::MAX };
        if cost_kept.min(cost_flipped) > removal_gain - self.min_gain {
            return false;
        }
        let len = last - i + 1;
        // The run lands on first..first+len-1; lo..hi spans every position that changed.
        let forward = gap > last && gap != FRONT;
        let first = if forward { gap + 1 - len } else { after_gap };
        let lo = if forward { i } else { first };
        let hi = if forward { gap } else { last };
        if forward {
            self.order[i..=gap].rotate_left(last + 1 - i);
        } else {
            self.order[first..=last].rotate_left(i - first);
        }
        if cost_flipped < cost_kept {
            self.order[first..first + len].reverse();
            for k in first..first + len {
                self.flipped[self.order[k]] ^= true;
            }
        }
        self.refresh(lo, hi);
        // The links around the run's new place, and the link closing its old place.
        let closing = if forward { [i.wrapping_sub(1), i] } else { [last, last + 1] };
        for k in [first.wrapping_sub(1), first, first + len - 1, first + len, closing[0], closing[1]] {
            self.enqueue(k);
        }
        true
    }

    /// What the chain gets shorter by without the positions i..last.
    fn removal_gain(&self, i: usize, last: usize) -> f64 {
        dist(self.prev_exit(i), self.entry(i)) + dist(self.exit(last), self.next_entry(last)) - dist(self.prev_exit(i), self.next_entry(last))
    }

    /// The end points of `candidates`, nearest first, while closer to `at` than `limit`.
    fn closer(&self, candidates: &[usize], at: &Coords, limit: f64) -> Vec<usize> {
        candidates.iter().copied().take_while(|&q| norm(&self.end_points[q], at) < limit).collect()
    }

    /// Applies the first move found that breaks a link next to position p.
    /// Candidates are tried nearest first, while closer than the link the move would replace at that end point.
    fn improve_at(&mut self, p: usize) -> bool {
        // 2-opt breaking the link into p, as the first or the last link of the reversed run.
        if let Some(a) = self.prev_exit(p) {
            let old_link = dist(Some(a), self.entry(p));
            let near_exit = if p > 0 { &self.neighbors[self.exit_idx(p - 1)] } else { &self.start_neighbors };
            for q in self.closer(near_exit, a, old_link) {
                if self.is_exit(q) && self.pos[q >> 1] >= p && self.try_2opt(p, self.pos[q >> 1]) {
                    return true;
                }
            }
            if p > 0 {
                let e = self.entry_idx(p);
                for q in self.closer(&self.neighbors[e], &self.end_points[e], old_link) {
                    if !self.is_exit(q) && self.pos[q >> 1] < p && self.try_2opt(self.pos[q >> 1], p - 1) {
                        return true;
                    }
                }
            }
        }
        // 2-opt breaking the link out of p.
        if p + 1 < self.n {
            let old_link = dist(self.exit(p), self.entry(p + 1));
            let e = self.exit_idx(p);
            for q in self.closer(&self.neighbors[e], &self.end_points[e], old_link) {
                if self.is_exit(q) && self.pos[q >> 1] > p && self.try_2opt(p + 1, self.pos[q >> 1]) {
                    return true;
                }
            }
            let e = self.entry_idx(p + 1);
            for q in self.closer(&self.neighbors[e], &self.end_points[e], old_link) {
                if !self.is_exit(q) && self.pos[q >> 1] <= p && self.try_2opt(self.pos[q >> 1], p) {
                    return true;
                }
            }
        }
        // A run of any length that starts or ends next to the start point moves to the front.
        if p == 0 {
            for q in self.start_neighbors.clone() {
                let m = self.pos[q >> 1];
                if m == 0 {
                    continue;
                }
                // Runs m..k enter next to the start, runs k..m leave there and go flipped.
                let exit_near = self.is_exit(q);
                for k in if exit_near { 1..m + 1 } else { m..self.n } {
                    if self.try_oropt(if exit_near { k } else { m }, if exit_near { m } else { k }, FRONT) {
                        return true;
                    }
                }
            }
        }
        // Or-opt of the runs starting at p: next to an exit a run goes after that segment, next to an entry before it.
        for last in p..(p + 3).min(self.n) {
            if self.try_oropt(p, last, FRONT) {
                return true;
            }
            let removal_gain = self.removal_gain(p, last);
            for e in [self.entry_idx(p), self.exit_idx(last)] {
                for q in self.closer(&self.neighbors[e], &self.end_points[e], removal_gain) {
                    let m = self.pos[q >> 1];
                    if m >= p && m <= last {
                        continue;
                    }
                    // The gap before position m of the chain with positions p..last taken out.
                    let gap_before = if m == last + 1 { p.wrapping_sub(1) } else { m.wrapping_sub(1) };
                    if self.try_oropt(p, last, if self.is_exit(q) { m } else { gap_before }) {
                        return true;
                    }
                }
            }
        }
        false
    }
}

/// ShortestPath.cpp:1199-1399 `static void improve_chain_by_local_search(std::vector<std::pair<size_t, bool>> &chain, const
/// std::vector<Vec2d> &end_points, const std::vector<char> &could_reverse, const Vec2d *start_near)`
pub(super) fn improve_chain_by_local_search(chain: &mut Chain, end_points: &[Coords], could_reverse: &[bool], start_near: Option<&Coords>) {
    let n = chain.len();
    if n < 2 {
        return;
    }
    debug_assert!(end_points.len() == 2 * n && could_reverse.len() == n);

    let nearest = NearestPoints::new(end_points);
    let mut flipped = vec![false; n];
    for &(segment, reversed) in chain.iter() {
        flipped[segment] = reversed;
    }
    let mut search = Search {
        n,
        end_points,
        could_reverse,
        start_near,
        order: chain.iter().map(|&(segment, _)| segment).collect(),
        pos: vec![0; n],
        fixed_before: vec![0; n + 1],
        flipped,
        neighbors: end_points.iter().enumerate().map(|(e, point)| nearest.query(K, point, |idx| idx >> 1 != e >> 1)).collect(),
        start_neighbors: start_near.map_or_else(Vec::new, |start_near| nearest.query(K, start_near, |_| true)),
        queue: VecDeque::new(),
        queued: vec![false; n],
        min_gain: scaled_epsilon(),
    };
    search.refresh(0, n - 1);

    // A new link can make room for a run that sits elsewhere, hence the sweeps until one finds no move. Every move shortens
    // the chain, so the search ends; the cap only bounds its time.
    for k in 0..n {
        search.enqueue(k);
    }
    let mut moved_since_sweep = false;
    let mut moves = 0;
    while moves < 50 * n {
        if search.queue.is_empty() {
            if !moved_since_sweep {
                break;
            }
            moved_since_sweep = false;
            for k in 0..n {
                search.enqueue(k);
            }
        }
        let Some(segment) = search.queue.pop_front() else { break };
        search.queued[segment] = false;
        if search.improve_at(search.pos[segment]) {
            moves += 1;
            moved_since_sweep = true;
            search.enqueue(search.pos[segment]);
        }
    }

    for (segment, &id) in chain.iter_mut().zip(&search.order) {
        *segment = (id, search.flipped[id]);
    }
}

/// ShortestPath.cpp:1402-1415: every time the segment with the end point nearest to where the last one ended.
pub(super) fn chain_nearest_next(end_points: &[Coords], could_reverse: &[bool], start: &Coords) -> Chain {
    let nearest = NearestPoints::new(end_points);
    let mut taken = vec![false; could_reverse.len()];
    let mut out = Chain::with_capacity(could_reverse.len());
    let mut at = *start;
    while out.len() < could_reverse.len() {
        let e = nearest.query(1, &at, |idx| !taken[idx >> 1] && (idx & 1 == 0 || could_reverse[idx >> 1]))[0];
        taken[e >> 1] = true;
        out.push((e >> 1, e & 1 != 0));
        at = end_points[e ^ 1];
    }
    out
}

/// ShortestPath.cpp:1417-1426: the length of the travels of a chain.
pub(super) fn chain_travel(chain: &Chain, end_points: &[Coords], start: &Coords) -> f64 {
    let mut travel = 0.;
    let mut at = start;
    for &(segment, reversed) in chain {
        travel += norm(&end_points[2 * segment + usize::from(reversed)], at);
        at = &end_points[2 * segment + 1 - usize::from(reversed)];
    }
    travel
}
