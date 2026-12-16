//! OrcaSlicer's GCode/OrderingStrategies.cpp: tours through the centers of objects and islands.

use crate::shortest_path::{chain_points_with_postprocessing, distance, squared_distance};
use libslic3r::clipper::libcxx_sort;
use libslic3r::geometry::{segments_intersect, BoundingBox, Point};
use std::collections::{BTreeMap, HashMap};

/// PrintConfig.hpp:318-325 `enum class PrintOrder`
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PrintOrder {
    Default,
    AsObjectList,
    /// run all custom strategies, pick the shortest total path
    BestOfStrategies,
    /// snake-like row traversal (back-and-forth) + 2-opt
    Snake,
}

/// OrderingStrategies.cpp:30-104: 2-opt improvement: reverses segments that reduce total cycle path length.
/// Returns true if any improvement was made. `max_passes` is 10 for every caller.
pub fn tsp_2opt_improve(path: &mut [usize], centers: &[Point]) -> bool {
    const MAX_PASSES: usize = 10;
    let pn = path.len();
    if pn <= 2 {
        return false;
    }

    // Pre-compute edge lengths once per pass to avoid redundant norm() calls, and squared edge lengths for early rejection
    // in the inner loop.
    let recompute_edges = |path: &[usize], length: fn(&Point, &Point) -> f64| -> Vec<f64> {
        (0..pn).map(|i| length(&centers[path[i]], &centers[path[(i + 1) % pn]])).collect()
    };

    let mut improved = false;
    for _pass in 0..MAX_PASSES {
        let el = recompute_edges(path, distance);
        let elsq = recompute_edges(path, squared_distance);
        let mut best = None;
        let mut best_gain = 0.;

        for i in 0..pn {
            let pi = &centers[path[i]];
            let p_in = &centers[path[(i + 1) % pn]];
            for j in i + 2..pn {
                let j_next = (j + 1) % pn;
                // Skip the swap that would reverse the entire cycle (removes both
                // edges (0,1) and (pn-1,0), equivalent to traversing the cycle backwards).
                if i == 0 && j_next == 0 {
                    continue;
                }

                // Early rejection using squared distances (avoids 2 sqrt calls).
                let new_a_sq = squared_distance(&centers[path[j]], pi);
                let new_b_sq = squared_distance(&centers[path[j_next]], p_in);
                if new_a_sq >= elsq[i] && new_b_sq >= elsq[j] {
                    continue;
                }

                let gain = el[i] + el[j] - new_a_sq.sqrt() - new_b_sq.sqrt();
                if gain > best_gain {
                    best_gain = gain;
                    best = Some((i, j));
                }
            }
        }

        let Some((best_i, best_j)) = best else { break };
        improved = true;
        // Reverse the best swap segment
        path[best_i + 1..best_j + 1].reverse();
    }
    improved
}

/// OrderingStrategies.cpp:107-113: fast bounding-box overlap test (rejects most non-intersecting pairs).
fn bboxes_overlap(a: &Point, b: &Point, c: &Point, d: &Point) -> bool {
    !(a.x.max(b.x) < c.x.min(d.x) || c.x.max(d.x) < a.x.min(b.x) || a.y.max(b.y) < c.y.min(d.y) || c.y.max(d.y) < a.y.min(b.y))
}

/// OrderingStrategies.cpp:145-163: the edges of a cycle binned in a uniform grid over their boxes, so each edge is only tested
/// against the edges sharing a cell with it.
struct EdgeGrid {
    extent: BoundingBox,
    grid_n: i64,
    cell_w: i64,
    cell_h: i64,
}

impl EdgeGrid {
    fn new(path: &[usize], centers: &[Point]) -> Self {
        let points: Vec<Point> = path.iter().map(|&idx| centers[idx]).collect();
        let extent = BoundingBox::from_points(&points);
        let grid_n = i64::from(((path.len() as f64).sqrt() as i32).clamp(1, 256));
        let cell_w = 1.max((extent.max.x - extent.min.x) / grid_n + 1);
        let cell_h = 1.max((extent.max.y - extent.min.y) / grid_n + 1);
        Self { extent, grid_n, cell_w, cell_h }
    }

    fn cells(&self, a: &Point, b: &Point) -> impl Iterator<Item = usize> {
        let (x0, x1) = ((a.x.min(b.x) - self.extent.min.x) / self.cell_w, (a.x.max(b.x) - self.extent.min.x) / self.cell_w);
        let (y0, y1) = ((a.y.min(b.y) - self.extent.min.y) / self.cell_h, (a.y.max(b.y) - self.extent.min.y) / self.cell_h);
        let grid_n = self.grid_n;
        (y0..=y1).flat_map(move |y| (x0..=x1).map(move |x| (y * grid_n + x) as usize))
    }
}

/// The first two edges of the cycle that cross, OrderingStrategies.cpp:125-143 and, with a grid, 165-194.
fn find_crossing(path: &[usize], centers: &[Point], grid: Option<&EdgeGrid>) -> Option<(usize, usize)> {
    let pn = path.len();
    let edge = |i: usize| (&centers[path[i]], &centers[path[(i + 1) % pn]]);
    let crosses = |i: usize, j: usize| {
        // Skip the (0, pn-1) pair: edges (0,1) and (pn-1,0) share node 0.
        if i == 0 && j == pn - 1 {
            return false;
        }
        let ((ai, bi), (aj, bj)) = (edge(i), edge(j));
        bboxes_overlap(ai, bi, aj, bj) && segments_intersect(*ai, *bi, *aj, *bj)
    };
    let Some(grid) = grid else {
        return (0..pn).find_map(|i| (i + 2..pn).find(|&j| crosses(i, j)).map(|j| (i, j)));
    };

    let mut edge_cells: Vec<Vec<usize>> = vec![Vec::new(); (grid.grid_n * grid.grid_n) as usize];
    for j in 0..pn {
        let (a, b) = edge(j);
        for cell in grid.cells(a, b) {
            edge_cells[cell].push(j);
        }
    }
    (0..pn).find_map(|i| {
        let (ai, bi) = edge(i);
        let mut first_j = usize::MAX;
        for cell in grid.cells(ai, bi) {
            for &j in &edge_cells[cell] {
                if j >= i + 2 && j < first_j && crosses(i, j) {
                    first_j = j;
                }
            }
        }
        (first_j != usize::MAX).then_some((i, first_j))
    })
}

/// OrderingStrategies.cpp:115-228: crossing removal: reverse any segment pair whose edges geometrically cross.
/// Returns true if any crossing was removed.
pub fn tsp_remove_crossings(path: &mut [usize], centers: &[Point]) -> bool {
    let pn = path.len();
    if pn <= 3 {
        return false;
    }
    // The all-pairs scan is quadratic in the edge count and runs again after every reversal; rebuilding the grid costs more
    // than it saves below the threshold.
    const GRID_MIN_SIZE: usize = 500;
    let grid = (pn >= GRID_MIN_SIZE).then(|| EdgeGrid::new(path, centers));

    // Process crossings one at a time: find first, reverse it, restart scan.
    // Cap iterations to prevent infinite loops on collinear/overlapping segments.
    let max_iters = (pn * pn) as i32;
    let mut improved = false;
    // Reversing between two segments that only touch or overlap along a line need not remove the intersection, so on
    // islands laid out on a regular grid (a tiled texture, an array of parts) the loop can cycle through the same
    // orderings until the pn * pn cap. Once an ordering repeats the rest of the loop is periodic, so only the steps
    // to the ordering the capped loop would have stopped on are taken.
    let mut seen_paths: HashMap<u64, i32> = HashMap::new(); // path hash -> reversals done when it was reached
    let path_hash = |path: &[usize]| {
        // FNV-1a
        path.iter().fold(1469598103934665603u64, |h, &idx| (h ^ idx as u64).wrapping_mul(1099511628211))
    };
    let reverse_first_crossing = |path: &mut [usize]| {
        let Some((ci, cj)) = find_crossing(path, centers, grid.as_ref()) else { return false };
        path[ci + 1..cj + 1].reverse();
        true
    };
    seen_paths.insert(path_hash(path), 0);
    let mut iter = 1;
    while iter <= max_iters && reverse_first_crossing(path) {
        improved = true;
        let hash = path_hash(path);
        if let Some(&seen) = seen_paths.get(&hash) {
            for _ in 0..(max_iters - iter) % (iter - seen) {
                reverse_first_crossing(path);
            }
            break;
        }
        seen_paths.insert(hash, iter);
        iter += 1;
    }
    improved
}

/// OrderingStrategies.cpp:230-263: the shortest cycle through the points, starting at point 0, by dynamic programming over
/// subsets; for a few points only.
pub fn tsp_exact_cycle(centers: &[Point]) -> Vec<usize> {
    let n = centers.len();
    let mut path: Vec<usize> = (0..n).collect();
    if n <= 3 {
        return path;
    }
    // State mask * m + j: the points 1..m of mask visited after point 0, the last one j + 1.
    let m = n - 1;
    let mut cost = vec![f64::MAX; (1 << m) * m];
    let mut from = vec![usize::MAX; cost.len()];
    let dist = |a: usize, b: usize| distance(&centers[a], &centers[b]);
    for j in 0..m {
        cost[(1 << j) * m + j] = dist(0, j + 1);
    }
    for mask in 1..1usize << m {
        for j in 0..m {
            let c = cost[mask * m + j];
            if c < f64::MAX {
                for k in (0..m).filter(|k| mask >> k & 1 == 0) {
                    let next = (mask | 1 << k) * m + k;
                    let nc = c + dist(j + 1, k + 1);
                    if nc < cost[next] {
                        cost[next] = nc;
                        from[next] = mask * m + j;
                    }
                }
            }
        }
    }
    let full = (1usize << m) - 1;
    let mut best = full * m;
    for j in 1..m {
        if cost[full * m + j] + dist(j + 1, 0) < cost[best] + dist(best % m + 1, 0) {
            best = full * m + j;
        }
    }
    let mut s = best;
    for k in (1..n).rev() {
        path[k] = s % m + 1;
        s = from[s];
    }
    path
}

/// OrderingStrategies.cpp:265-276: rotate the cycle so the closing edge (last -> first) is minimized.
pub fn tsp_rotate_minimize_closing(path: &mut [usize], centers: &[Point]) {
    let pn = path.len();
    let mut best_start = 0;
    let mut best_closing2 = f64::MAX;
    for start in 0..pn {
        let last = (start + pn - 1) % pn;
        let d2 = squared_distance(&centers[path[start]], &centers[path[last]]);
        if d2 < best_closing2 {
            best_closing2 = d2;
            best_start = start;
        }
    }
    path.rotate_left(best_start);
}

/// OrderingStrategies.hpp `tsp_cycle_path_length()`: total Euclidean path length of a cycle (including closing edge).
fn tsp_cycle_path_length(path: &[usize], centers: &[Point]) -> f64 {
    if path.len() < 2 {
        return 0.;
    }
    (0..path.len()).fold(0., |total, i| total + distance(&centers[path[i]], &centers[path[(i + 1) % path.len()]]))
}

/// OrderingStrategies.hpp `tsp_max_edge_length()`: maximum edge length of a cycle (including closing edge).
fn tsp_max_edge_length(path: &[usize], centers: &[Point]) -> f64 {
    if path.len() < 2 {
        return 0.;
    }
    (0..path.len()).fold(0., |mx: f64, i| mx.max(distance(&centers[path[i]], &centers[path[(i + 1) % path.len()]])))
}

/// OrderingStrategies.cpp:287-342 `compute_row_threshold()`: extract unique Y values and use the median gap between them to
/// determine the row threshold.
fn compute_row_threshold(sorted_ys: &[f64], y_min: f64, y_max: f64, n: usize, fraction_of_y_range: f64, min_threshold_um: f64) -> f64 {
    const MIN_GAP_FILTER: f64 = 1.; // ignore sub-micron gaps

    // Extract unique Y values
    let mut unique_ys = vec![sorted_ys[0]];
    for i in 1..sorted_ys.len() {
        if sorted_ys[i] - sorted_ys[i - 1] > MIN_GAP_FILTER {
            unique_ys.push(sorted_ys[i]);
        }
    }

    let fallback_threshold = (y_max - y_min) * fraction_of_y_range;
    if unique_ys.len() <= 1 {
        return fallback_threshold.max(min_threshold_um);
    }

    // Compute gaps between consecutive unique Y values
    let mut gaps: Vec<f64> = unique_ys.windows(2).map(|w| w[1] - w[0]).collect();

    // Sort gaps to find the median
    gaps.sort_by(f64::total_cmp);
    let median_gap = gaps[gaps.len() / 2];
    let min_gap = gaps[0];

    // Threshold: half the gap between consecutive unique Y values.
    let threshold = if median_gap < min_gap * 1.5 { min_gap * 0.5 } else { median_gap * 0.5 };

    let has_row_structure = if unique_ys.len() * 2 <= n {
        true
    } else {
        // Single-column or sparse: uniform gaps indicate a deliberate grid
        gaps[gaps.len() - 1] < min_gap * 2.
    };

    if has_row_structure {
        // For grid-like data, use the gap-based threshold directly.
        return threshold;
    }

    fallback_threshold.max(min_threshold_um)
}

/// OrderingStrategies.cpp:346-368 `group_into_rows()`: bin points into rows by quantising Y / threshold
fn group_into_rows(centers: &[Point], row_threshold: f64) -> Vec<Vec<usize>> {
    let mut row_map: BTreeMap<i64, Vec<usize>> = BTreeMap::new();
    for (i, center) in centers.iter().enumerate() {
        row_map.entry((center.y as f64 / row_threshold).floor() as i64).or_default().push(i);
    }
    // The C++ sorts the rows by their mean Y, which grows with the key.
    row_map.into_values().collect()
}

/// OrderingStrategies.cpp:372-398 `build_serpentine_path()`: sort each row by X and greedily pick the direction (left->right or
/// right->left) that minimises the transition distance from the previous row's endpoint.
fn build_serpentine_path(centers: &[Point], rows: Vec<Vec<usize>>) -> Vec<usize> {
    let mut path: Vec<usize> = Vec::with_capacity(centers.len());
    for mut row in rows {
        libcxx_sort(&mut row, |&a, &b| centers[a].x < centers[b].x);
        if let Some(&back) = path.last() {
            let prev_end = &centers[back];
            let dist_to_left = squared_distance(prev_end, &centers[row[0]]);
            let dist_to_right = squared_distance(prev_end, &centers[row[row.len() - 1]]);
            if dist_to_left > dist_to_right {
                row.reverse();
            }
        }
        path.extend(row);
    }
    path
}

/// OrderingStrategies.cpp:401-423 `row_serpentine_path()`: row-based serpentine traversal: detect rows, bin points, snake
/// through them.
fn row_serpentine_path(centers: &[Point]) -> Vec<usize> {
    if centers.is_empty() {
        return Vec::new();
    }
    // Collect and sort Y coordinates.
    let mut sorted_ys: Vec<f64> = centers.iter().map(|p| p.y as f64).collect();
    sorted_ys.sort_by(f64::total_cmp);
    let (y_min, y_max) = (sorted_ys[0], sorted_ys[sorted_ys.len() - 1]);
    let row_threshold = compute_row_threshold(&sorted_ys, y_min, y_max, centers.len(), 0.02, 1e4);
    build_serpentine_path(centers, group_into_rows(centers, row_threshold))
}

/// OrderingStrategies.cpp:425-438: snake ordering: row grouping + serpentine traversal + post-processing.
pub fn snake_core(centers: &[Point]) -> Vec<usize> {
    if centers.is_empty() {
        return Vec::new();
    }
    let mut path = row_serpentine_path(centers);
    for _iter in 0..3 {
        let mut improved = tsp_2opt_improve(&mut path, centers);
        improved |= tsp_remove_crossings(&mut path, centers);
        if !improved {
            break;
        }
    }
    path
}

/// The index of the point nearest to `start_near`, the first one of equal distance.
fn nearest_point(points: &[Point], start_near: &Point) -> usize {
    let mut best_start = 0;
    let mut best_d2 = f64::MAX;
    for (k, point) in points.iter().enumerate() {
        let d2 = squared_distance(point, start_near);
        if d2 < best_d2 {
            best_d2 = d2;
            best_start = k;
        }
    }
    best_start
}

/// OrderingStrategies.cpp:440-448 `chain_print_object_instances_snake()` with `chain_instances_with_core()` of the header:
/// the order of the instances, whose centers are `instance_centers`.
pub fn chain_instances_snake(instance_centers: &[Point], start_near: Option<&Point>) -> Vec<usize> {
    if instance_centers.is_empty() {
        return Vec::new();
    }
    let mut instances: Vec<usize> = (0..instance_centers.len()).collect();
    // If start_near is provided, pre-rotate so closest point is first.
    if let Some(start_near) = start_near {
        instances.rotate_left(nearest_point(instance_centers, start_near));
    }
    let centers: Vec<Point> = instances.iter().map(|&i| instance_centers[i]).collect();

    let mut path = snake_core(&centers);

    // Rotate the cycle so the first element is the best starting point.
    // When start_near is provided, pick the point closest to it (preserving
    // the pre-rotation). Otherwise minimise the closing edge.
    if start_near.is_some() && !path.is_empty() {
        // Pre-rotation already put the closest point at index 0.
        // Find where index 0 appears in the path and rotate it to the front.
        if let Some(it) = path.iter().position(|&step| step == 0) {
            path.rotate_left(it);
        }
    } else {
        tsp_rotate_minimize_closing(&mut path, &centers);
    }
    path.into_iter().map(|step| instances[step]).collect()
}

/// The first of the candidates with the shortest cycle, the shortest longest edge among equals.
fn shortest_cycle(candidates: Vec<Vec<usize>>, points: &[Point]) -> Vec<usize> {
    let mut best: Option<(f64, f64, Vec<usize>)> = None;
    for candidate in candidates {
        let len = tsp_cycle_path_length(&candidate, points);
        let edge = tsp_max_edge_length(&candidate, points);
        if best.as_ref().is_none_or(|(best_len, best_edge, _)| len < *best_len || (len == *best_len && edge < *best_edge)) {
            best = Some((len, edge, candidate));
        }
    }
    best.map(|(_, _, candidate)| candidate).unwrap_or_default()
}

/// OrderingStrategies.cpp:454-495 `chain_print_object_instances_best_of()`: run all strategies and return the shortest result.
/// Primary: shortest total path; secondary tiebreaker: smallest max edge.
pub fn chain_instances_best_of(instance_centers: &[Point], start_near: Option<&Point>) -> Vec<usize> {
    shortest_cycle(
        vec![chain_points_with_postprocessing(instance_centers, start_near), chain_instances_snake(instance_centers, start_near)],
        instance_centers,
    )
}

/// OrderingStrategies.cpp:501-548: order raw points with the selected strategy, returning an index permutation. Island-level
/// counterpart of the chain_print_object_instances_* helpers. The returned cycle starts at the
/// point closest to start_near; orders without a dedicated strategy use nearest-neighbor chaining.
pub fn order_points_with_strategy(points: &[Point], print_order: PrintOrder, start_near: Option<&Point>) -> Vec<usize> {
    if points.is_empty() {
        return Vec::new();
    }
    let run_snake = || {
        let mut path = snake_core(points);
        match start_near {
            Some(start_near) if !path.is_empty() => {
                // Start the cycle at the point closest to start_near.
                let best_start = nearest_point(points, start_near);
                if let Some(it) = path.iter().position(|&step| step == best_start) {
                    path.rotate_left(it);
                }
            }
            _ => tsp_rotate_minimize_closing(&mut path, points),
        }
        path
    };
    match print_order {
        // Nearest neighbor + post-processing; honours start_near natively.
        PrintOrder::Default | PrintOrder::AsObjectList => chain_points_with_postprocessing(points, start_near),
        PrintOrder::Snake => run_snake(),
        // Best-of: pick the shortest total cycle; tiebreak on smallest max edge.
        PrintOrder::BestOfStrategies => shortest_cycle(vec![chain_points_with_postprocessing(points, start_near), run_snake()], points),
    }
}
