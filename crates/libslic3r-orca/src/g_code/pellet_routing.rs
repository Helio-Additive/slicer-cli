//! GCode/PelletRouting.inc of the pellet printers' overlay (from GingerSlicer's GCode.cpp): the order of parts, walls and infill
//! in single path mode, so that the nozzle travels little.

use super::extrude::{collect_points, entity_role};
use super::process_layer::Island;
use super::{ExportResult, GCode};
use crate::fill_base::SCALED_EPSILON;
use crate::pellet_single_path::{distance, squared_norm, vector};
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::clipper::libcxx_sort;
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole};
use libslic3r::geometry::{Line, Point, Polyline};
use libslic3r::layer::{Layer, WallRibMerge};
use libslic3r::libslic3r::scaling_factor;
use libslic3r::shortest_path::{entity_can_reverse, entity_first_point, entity_last_point, entity_reverse};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::scale_;
use std::borrow::Cow;

fn squared_distance(a: Point, b: Point) -> f64 {
    squared_norm(vector(a, b))
}

/// Order islands into a short OPEN travel tour that begins at `start`. Each island is described by a set of candidate points, so
/// the tour cost uses the real NEAREST APPROACH to each island. Greedy nearest-neighbour seed; a 2-opt pass over the chosen entry
/// points then refines the open tour. Returns the order and the entry point chosen for each island.
fn order_islands_tour(cand: &[Vec<Point>], start: Point) -> (Vec<usize>, Vec<Point>) {
    let n = cand.len();
    let mut entry = vec![start; n];
    let mut order: Vec<usize> = Vec::with_capacity(n);
    let mut cur = start;
    let mut used = vec![false; n];
    for _ in 0..n {
        let mut best = (f64::MAX, 0, cur);
        for i in (0..n).filter(|&i| !used[i]) {
            for &q in &cand[i] {
                let d = squared_distance(cur, q);
                if d < best.0 {
                    best = (d, i, q);
                }
            }
        }
        used[best.1] = true;
        entry[best.1] = best.2;
        order.push(best.1);
        cur = best.2;
    }

    // 2-opt over the chosen entry points, open tour anchored at `start` (cap to bound the cost).
    if n > 2 && n <= 256 {
        let mut improved = true;
        let mut guard = 0;
        while improved && guard < 1000 {
            guard += 1;
            improved = false;
            for i in 0..n - 1 {
                if improved {
                    break;
                }
                for j in i + 1..n {
                    let a = if i == 0 { start } else { entry[order[i - 1]] };
                    let (b, c) = (entry[order[i]], entry[order[j]]);
                    let to_successor = |p: Point| if j + 1 < n { distance(entry[order[j + 1]], p) } else { 0. };
                    let before = distance(b, a) + to_successor(c);
                    let after = distance(c, a) + to_successor(b);
                    if after + SCALED_EPSILON < before {
                        order[i..=j].reverse();
                        improved = true;
                    }
                }
            }
        }
    }
    (order, entry)
}

/// The order in which to print the islands, and the point where each one starts. Islands without anything to print are left out.
pub(super) fn pellet_island_order(islands: &[Island<'_>], start: Point) -> (Vec<usize>, Vec<Point>) {
    let mut cand = Vec::new();
    let mut used = Vec::new();
    for (i, island) in islands.iter().enumerate() {
        let mut points = Vec::new();
        for ee in island.by_region.iter().flat_map(|region| region.perimeters.iter().chain(&region.infills)) {
            collect_points(ee, &mut points);
        }
        if points.is_empty() {
            continue;
        }
        // About 32 points per island keep the tour cheap and still show its extent.
        used.push(i);
        cand.push(strided(&points, 32));
    }
    let (order, used_entry) = order_islands_tour(&cand, start);
    let mut entry = vec![start; islands.len()];
    for (&i, &point) in used.iter().zip(&used_entry) {
        entry[i] = point;
    }
    (order.into_iter().map(|i| used[i]).collect(), entry)
}

/// About `count` of the points, evenly spread.
fn strided(points: &[Point], count: usize) -> Vec<Point> {
    points.iter().copied().step_by((points.len() / count).max(1)).collect()
}

/// Enumerate every permissible (entry, exit) connection pair of the region's infill. Bridges and ironing are excluded.
fn for_each_infill_connection_candidate(ee: &ExtrusionEntityType, consider: &mut dyn FnMut(Point, Point)) {
    let is_connectable = |ee: &ExtrusionEntityType| {
        matches!(entity_role(ee), ExtrusionRole::InternalInfill | ExtrusionRole::SolidInfill | ExtrusionRole::TopSolidInfill | ExtrusionRole::BottomSurface)
    };
    match ee {
        // A no_sort collection of a connectable role is ONE ordered path printed in stored order: its only valid entry is the
        // sequence start.
        ExtrusionEntityType::Collection(eec) if eec.no_sort && eec.entities.first().is_some_and(is_connectable) => {
            consider(entity_first_point(ee), entity_last_point(ee));
        }
        ExtrusionEntityType::Collection(eec) => eec.entities.iter().for_each(|ee| for_each_infill_connection_candidate(ee, consider)),
        ee if !is_connectable(ee) => {}
        // Closed loop: entry == exit == the chosen seam point.
        ExtrusionEntityType::Loop(_) => {
            let mut points = Vec::new();
            collect_points(ee, &mut points);
            points.into_iter().for_each(|p| consider(p, p));
        }
        // Open path: enter at one end, exit at the other (both print directions considered).
        ee => {
            consider(entity_first_point(ee), entity_last_point(ee));
            consider(entity_last_point(ee), entity_first_point(ee));
        }
    }
}

/// `infill_connection_anchor()` and `infill_connection_min_cost()`: the cheapest infill hook when the wall exits at `from`, the
/// least |entry - from| (+ |exit - to| with a look-ahead target), and its entry.
fn infill_connection(infills: &[&ExtrusionEntityType], from: Point, to: Option<Point>) -> Option<(f64, Point)> {
    let mut best: Option<(f64, Point)> = None;
    for ee in infills {
        for_each_infill_connection_candidate(ee, &mut |entry, exit| {
            let mut cost = distance(from, entry);
            if let Some(to) = to {
                cost += distance(to, exit);
            }
            if best.is_none_or(|best| cost < best.0) {
                best = Some((cost, entry));
            }
        });
    }
    best
}

/// `struct PelletWalls`: a wall of an island, or the loop that a wall rib plan joins several into.
pub(super) struct PelletWall<'a> {
    pub entity: Cow<'a, ExtrusionEntityType>,
    /// the middle of each rib of a joined loop
    anchors: &'a [Point],
}

/// The members of each merge among the walls, None for a merge that cannot be used: every source loop has to be here and be
/// identified unambiguously. The rib corridors were carved out of the fill surfaces already, so a drop leaves the rib slots empty.
fn members_of_merges(merges: &[WallRibMerge], perimeters: &[&ExtrusionEntityType]) -> Vec<Option<Vec<usize>>> {
    let mut members: Vec<Vec<usize>> = vec![Vec::new(); merges.len()];
    let mut key_taken: Vec<Vec<bool>> = merges.iter().map(|merge| vec![false; merge.loop_keys.len()]).collect();
    let mut ambiguous = vec![false; merges.len()];
    for (i, ee) in perimeters.iter().enumerate() {
        // Only closed loops can be plan members.
        let ExtrusionEntityType::Loop(extrusion_loop) = ee else { continue };
        let first_point = extrusion_loop.first_point();
        for (m, merge) in merges.iter().enumerate() {
            let Some(k) = merge.loop_keys.iter().position(|&key| key == first_point) else { continue };
            if key_taken[m][k] {
                // Two distinct loops start on the same vertex: the key cannot tell them apart.
                ambiguous[m] = true;
            } else {
                key_taken[m][k] = true;
                members[m].push(i);
                break;
            }
        }
    }
    members
        .into_iter()
        .enumerate()
        .map(|(m, members)| (!members.is_empty() && !ambiguous[m] && members.len() == merges[m].loop_keys.len()).then_some(members))
        .collect()
}

/// The merged walk as a loop. Every segment inherits the width and flow of the nearest source path (within ~half a bead);
/// segments near no source path are the rib links and flow like the DOMINANT source path. None when the loops have no path.
fn merged_loop(merge: &WallRibMerge, sources: &[&ExtrusionLoop]) -> Option<ExtrusionLoop> {
    let mut src_lines: Vec<Line> = Vec::new();
    let mut src_owner: Vec<&ExtrusionPath> = Vec::new();
    let mut dom: Option<(f64, &ExtrusionPath)> = None;
    for path in sources.iter().flat_map(|source| &source.paths) {
        let length = path.length();
        if dom.is_none_or(|(dom_len, _)| length > dom_len) {
            dom = Some((length, path));
        }
        for pair in path.polyline.points.windows(2) {
            src_lines.push(Line::new(pair[0], pair[1]));
            src_owner.push(path);
        }
    }
    let (_, dominant) = dom?;
    let src_dist = LinesDistancer::new(src_lines);
    let tol = 0.6 * scale_(dominant.width);
    let is_same = |a: Option<&ExtrusionPath>, b: Option<&ExtrusionPath>| match (a, b) {
        (None, None) => true,
        (Some(a), Some(b)) => std::ptr::eq(a, b) || (a.role == b.role && a.width == b.width && a.height == b.height && a.mm3_per_mm == b.mm3_per_mm),
        _ => false,
    };
    let mut merged = ExtrusionLoop::new(Vec::new(), ExtrusionLoopRole::DEFAULT);
    let mut cur_attr = None;
    let closed: Vec<Point> = merge.merged.points.iter().chain(merge.merged.points.first()).copied().collect();
    for pair in closed.windows(2) {
        let mid = Point::new((pair[0].x + pair[1].x) / 2, (pair[0].y + pair[1].y) / 2);
        let (d, line_idx, _) = src_dist.distance_from_lines_extra::<false>(mid);
        let attr = (d.abs() <= tol).then(|| src_owner[line_idx]);
        if merged.paths.is_empty() || !is_same(attr, cur_attr) {
            let like = attr.unwrap_or(dominant);
            let mut path = ExtrusionPath::with_params(like.role, like.mm3_per_mm, like.width, like.height, false);
            path.polyline = Polyline::from_points(vec![pair[0]]);
            merged.paths.push(path);
            cur_attr = attr;
        }
        if let Some(path) = merged.paths.last_mut() {
            path.polyline.points.push(pair[1]);
        }
    }
    Some(merged)
}

/// The walls of an island, with the loops that a wall rib plan joins replaced by the joined loop, in the place of the last one.
pub(super) fn pellet_walls<'a>(layer: &'a Layer, perimeters: &[&'a ExtrusionEntityType]) -> Vec<PelletWall<'a>> {
    let mut walls: Vec<Option<PelletWall<'a>>> = perimeters.iter().map(|&ee| Some(PelletWall { entity: Cow::Borrowed(ee), anchors: &[] })).collect();
    for (merge, members) in layer.wall_ribs.iter().zip(members_of_merges(&layer.wall_ribs, perimeters)) {
        let Some(members) = members else { continue };
        let sources: Vec<&ExtrusionLoop> = members
            .iter()
            .filter_map(|&i| match perimeters[i] {
                ExtrusionEntityType::Loop(extrusion_loop) => Some(extrusion_loop),
                _ => None,
            })
            .collect();
        let Some(merged) = merged_loop(merge, &sources) else { continue };
        members.iter().for_each(|&i| walls[i] = None);
        if let Some(&last) = members.last() {
            walls[last] = Some(PelletWall { entity: Cow::Owned(ExtrusionEntityType::Loop(merged)), anchors: &merge.anchors });
        }
    }
    walls.into_iter().flatten().collect()
}

/// Where a wall starts, which is also where it ends: inside a rib if it has one, else, for the last wall, where the infill
/// starts, else at the point nearest to the nozzle.
pub(super) fn pellet_wall_start(wall: &PelletWall<'_>, is_last: bool, cur: Point, infills: Option<&[&ExtrusionEntityType]>, next_island: Option<Point>) -> Point {
    let infill_from = |from: Point| infills.filter(|_| is_last).and_then(|infills| infill_connection(infills, from, next_island));
    if wall.anchors.is_empty() {
        return infill_from(cur).map_or(cur, |(_, entry)| entry);
    }
    let mut best = (f64::MAX, cur);
    for &anchor in wall.anchors {
        let mut cost = distance(cur, anchor);
        if let Some((hook, _)) = infill_from(anchor) {
            cost += hook;
        } else if let Some(next_island) = next_island.filter(|_| is_last) {
            cost += distance(anchor, next_island);
        }
        if cost < best.0 {
            best = (cost, anchor);
        }
    }
    best.1
}

/// One continuous path or loop of the infill of an island.
struct Unit<'a> {
    ee: &'a ExtrusionEntityType,
    done: bool,
}

impl<'a> Unit<'a> {
    fn append(units: &mut Vec<Self>, ee: &'a ExtrusionEntityType) {
        match ee {
            ExtrusionEntityType::Collection(eec) if eec.entities.is_empty() => {}
            ExtrusionEntityType::Collection(eec) if !eec.no_sort => eec.entities.iter().for_each(|child| Self::append(units, child)),
            _ => units.push(Unit { ee, done: false }),
        }
    }

    /// Entry cost of a unit from `from`: loops may be entered anywhere (free seam), open paths at either end, a collection only at
    /// its stored front.
    fn entry_cost(&self, from: Point) -> f64 {
        match self.ee {
            ExtrusionEntityType::Loop(extrusion_loop) => {
                extrusion_loop.paths.iter().flat_map(|path| &path.polyline.points).fold(f64::MAX, |best, &p| best.min(distance(from, p)))
            }
            ExtrusionEntityType::Collection(_) => distance(from, entity_first_point(self.ee)),
            _ => distance(from, entity_first_point(self.ee)).min(distance(from, entity_last_point(self.ee))),
        }
    }

    /// The points at which it may be entered, a loop thinned out.
    fn entries(&self) -> Vec<Point> {
        match self.ee {
            ExtrusionEntityType::Loop(_) => {
                let mut points = Vec::new();
                collect_points(self.ee, &mut points);
                strided(&points, 64)
            }
            ExtrusionEntityType::Collection(_) => vec![entity_first_point(self.ee)],
            _ => vec![entity_first_point(self.ee), entity_last_point(self.ee)],
        }
    }
}

impl GCode<'_> {
    /// The infill of an island in the order with the least travel: ONE spatial chain, routed greedy nearest-entry, plus LOOP
    /// SUSPENSION: while a closed loop is being laid down and it passes near another unprinted unit, the loop is interrupted right
    /// there, the touching cluster is printed, the head returns to the interruption point and the loop is completed.
    pub(super) fn extrude_infill_routed(&mut self, extrusions: &[&ExtrusionEntityType], extrusion_name: &str) -> ExportResult<String> {
        let mut gcode = String::new();
        let mut units: Vec<Unit> = Vec::new();
        extrusions.iter().for_each(|ee| Unit::append(&mut units, ee));

        loop {
            let cur = self.last_pos();
            let mut best = (f64::MAX, None);
            for (i, unit) in units.iter().enumerate().filter(|(_, unit)| !unit.done) {
                let d = unit.entry_cost(cur);
                if d < best.0 {
                    best = (d, Some(i));
                }
            }
            let Some(best) = best.1 else { break };
            match units[best].ee {
                // Closed single-path loop: look for suspension opportunities before committing to it.
                ExtrusionEntityType::Loop(extrusion_loop) if extrusion_loop.paths.len() == 1 => {
                    units[best].done = true;
                    gcode += &self.extrude_suspended_loop(extrusion_loop, &mut units, extrusion_name)?;
                }
                _ => gcode += &self.emit_unit(&mut units[best], extrusion_name)?,
            }
        }
        Ok(gcode)
    }

    /// Emit one unit from the current position; open paths pick the nearer end, loops split at the current position inside
    /// `extrude_loop`, collections print in stored order.
    fn emit_unit(&mut self, unit: &mut Unit<'_>, extrusion_name: &str) -> ExportResult<String> {
        unit.done = true;
        if let ExtrusionEntityType::Collection(eec) = unit.ee {
            let mut gcode = String::new();
            for ee in &eec.entities {
                gcode += &self.extrude_entity(ee, extrusion_name, -1.0, &[], None, None)?;
            }
            return Ok(gcode);
        }
        let cur = self.last_pos();
        let to_end = |end: Point| squared_distance(cur, end);
        if entity_can_reverse(unit.ee) && to_end(entity_last_point(unit.ee)) < to_end(entity_first_point(unit.ee)) {
            let mut reversed = unit.ee.clone();
            entity_reverse(&mut reversed);
            return self.extrude_entity(&reversed, extrusion_name, -1.0, &[], None, None);
        }
        self.extrude_entity(unit.ee, extrusion_name, -1.0, &[], None, None)
    }

    /// Print every unit reachable from the current position through a chain of touches (each hop <= touch).
    fn route_cluster(&mut self, units: &mut [Unit<'_>], touch: f64, extrusion_name: &str) -> ExportResult<String> {
        let mut gcode = String::new();
        loop {
            let cur = self.last_pos();
            let mut best = (touch, None);
            for (i, unit) in units.iter().enumerate().filter(|(_, unit)| !unit.done) {
                let d = unit.entry_cost(cur);
                if d <= best.0 {
                    best = (d, Some(i));
                }
            }
            let Some(best) = best.1 else { return Ok(gcode) };
            gcode += &self.emit_unit(&mut units[best], extrusion_name)?;
        }
    }

    fn extrude_suspended_loop(&mut self, extrusion_loop: &ExtrusionLoop, units: &mut [Unit<'_>], extrusion_name: &str) -> ExportResult<String> {
        let touch = 4. * scale_(extrusion_loop.paths[0].width);
        // Rotate a copy of the loop so it starts at the point nearest the head (free seam).
        let mut rotated = extrusion_loop.clone();
        rotated.split_at(&self.last_pos(), false, 0.001 / scaling_factor());
        let poly = &rotated.paths[0].polyline;
        // Contacts: for every unprinted unit, the loop vertex nearest to one of its entries.
        let mut contacts: Vec<(usize, usize)> = Vec::new();
        if poly.points.len() >= 3 {
            for (u, unit) in units.iter().enumerate().filter(|(_, unit)| !unit.done) {
                let entries = unit.entries();
                let mut best = (touch, None);
                for (i, &p) in poly.points.iter().enumerate() {
                    for &e in &entries {
                        let d = distance(e, p);
                        if d < best.0 {
                            best = (d, Some(i));
                        }
                    }
                }
                contacts.extend(best.1.map(|i| (i, u)));
            }
        }
        if contacts.is_empty() {
            // No neighbour to interleave: print the loop whole.
            return self.extrude_loop(extrusion_loop.clone(), extrusion_name, -1.0, &[], None, None);
        }
        libcxx_sort(&mut contacts, |l, r| l.0 < r.0);
        // Walk the loop as arcs, suspending at each contact; the final arc carries the seam gap.
        let mut gcode = String::new();
        let mut seg_start = 0;
        for (i, u) in contacts {
            if units[u].done {
                continue; // consumed by an earlier cluster
            }
            gcode += &self.extrude_arc(&extrusion_loop.paths[0], poly, seg_start, i, false, extrusion_name)?;
            seg_start = i; // the loop resumes right where it was suspended
            gcode += &self.emit_unit(&mut units[u], extrusion_name)?;
            gcode += &self.route_cluster(units, touch, extrusion_name)?;
        }
        gcode += &self.extrude_arc(&extrusion_loop.paths[0], poly, seg_start, poly.points.len() - 1, true, extrusion_name)?;
        Ok(gcode)
    }

    /// The part of the loop from one of its points to another.
    fn extrude_arc(&mut self, proto: &ExtrusionPath, poly: &Polyline, from: usize, to: usize, clip_tail: bool, extrusion_name: &str) -> ExportResult<String> {
        if to <= from {
            return Ok(String::new());
        }
        let mut arc = ExtrusionPath::with_params(proto.role, proto.mm3_per_mm, proto.width, proto.height, false);
        arc.polyline = Polyline::from_points(poly.points[from..=to].to_vec());
        if poly.has_heights() {
            arc.polyline.heights = poly.heights[from..=to].to_vec();
        }
        if clip_tail && self.m_enable_loop_clipping {
            let nozzle_diameter = self.m_config.float_at("nozzle_diameter", self.cur_extruder_index());
            let seam_gap = self.m_config.float_or_percent("seam_gap").get_abs_value(nozzle_diameter) / scaling_factor();
            if arc.polyline.length() > 2. * seam_gap {
                arc.polyline.clip_end(seam_gap);
            }
        }
        if arc.polyline.points.len() < 2 {
            return Ok(String::new());
        }
        self.extrude_path(arc, extrusion_name, -1.0)
    }
}
