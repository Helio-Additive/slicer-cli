//! OrcaSlicer's `GCode/PreciseSeam.cpp`, `PreciseSeam.hpp` and `PreciseSeamInternal.hpp`: helper volumes that decide where the
//! seam goes on external perimeters. Strong ones (center, left, right) name the seam point, weak ones (enforced, blocked,
//! neutral) type the candidates of a zone of the loop as paint does.

use super::extrusion_processor::unscaled;
use super::seam_placer::{LayerSeams, SeamCandidate};
use crate::clipper_utils::intersection_pl;
use libslic3r::log_crate as log;
use libslic3r::gcode::seam_placer::{EnforcedBlockedSeamPoint, Vec3f, ENFORCER_OVERSAMPLING_DISTANCE};
use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Polygon, Polyline, Vec2d};
use libslic3r::libslic3r::{scaling_factor, std_sort};
use libslic3r::model::ModelVolumeType;
use libslic3r::print_object::{PrintObject, SeamModifier};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};

/// Squared on-edge tolerance in coordinate units: Clipper truncates cuts to whole units, under 1 unit per axis, so under sqrt(2)
/// from the edge (squared < 2); 2.5 keeps a margin.
const MACHINE_PRECISION_SQUARED: f64 = 2.5;

/// Snapping radius for point insertion, shared by every rule that must match insertion.
const TOLERANCE_LINEAR: i64 = 1000;
const TOLERANCE_SQUARED: i64 = TOLERANCE_LINEAR * TOLERANCE_LINEAR;

/// PreciseSeam.hpp `struct PreciseSeamWarnings`: shared by all layers and objects in one `SeamPlacer::init()`.
#[derive(Default)]
pub(super) struct PreciseSeamWarnings {
    /// Masks of the Precise Seam types that caused each warning reason, one bit per type ([`type_bit`]).
    multiple_intersections: AtomicU32,
    full_containment: AtomicU32,
    failed_types: AtomicU32,
    /// Total discarded fragments, and those saved by the rare-case fallback or accepted as contacts; for the log.
    failed_fragments: AtomicUsize,
    recovered_fragments: AtomicUsize,
    /// Per-modifier flags for the "had no effect" and "covers an entire perimeter" warnings.
    modifier_usage: HashMap<(usize, usize), ModifierUsage>,
}

#[derive(Default)]
struct ModifierUsage {
    /// Extracted on at least one perimeter.
    checked: AtomicBool,
    /// Gave a segment, full containment or a discarded fragment.
    reached: AtomicBool,
    /// Seam Blocked whole zone in effect on a perimeter left Blocked.
    fully_blocked: AtomicBool,
}

/// Bit of a Precise Seam type in the masks, in menu order (Center is bit 0).
fn type_bit(mode: ModelVolumeType) -> u32 {
    1 << (mode as i32 - ModelVolumeType::PreciseSeamCenter as i32)
}

fn set(flag: &AtomicBool) {
    flag.store(true, Ordering::Relaxed);
}

impl PreciseSeamWarnings {
    /// Several print objects of one model object share their volumes and what each recorded.
    pub(super) fn new(objects: &[PrintObject]) -> Self {
        let modifiers = objects.iter().flat_map(|object| &object.seam_modifiers);
        PreciseSeamWarnings { modifier_usage: modifiers.map(|modifier| (modifier.volume, ModifierUsage::default())).collect(), ..Default::default() }
    }

    fn mark(mask: &AtomicU32, mode: ModelVolumeType) {
        mask.fetch_or(type_bit(mode), Ordering::Relaxed);
    }

    /// SeamPlacer.cpp:2214-2317: one combined warning, empty when nothing is to be told.
    pub(super) fn message(&self, objects: &[PrintObject]) -> String {
        // Reasons name the modifier types, as the menu does, not individual modifiers.
        const NAMES: [&str; 6] = ["Seam Center", "Seam Left", "Seam Right", "Seam Enforced", "Seam Blocked", "Seam Neutral"];
        let type_list = |mask: u32| {
            let names: Vec<&str> = NAMES.into_iter().enumerate().filter(|(bit, _)| mask & (1 << bit) != 0).map(|(_, name)| name).collect();
            names.join(", ")
        };
        let mut parts = Vec::new();
        let mut reason = |mask: &AtomicU32, text: &str| {
            let mask = mask.load(Ordering::Relaxed);
            if mask != 0 {
                parts.push(format!("{text} ({})", type_list(mask)));
            }
        };
        reason(&self.failed_types, "failed to process some intersections");
        reason(&self.multiple_intersections, "multiple intersections with a perimeter, only one was used");
        reason(&self.full_containment, "a perimeter is fully inside a modifier, the modifier was not applied to it");
        // Modifiers whose usage flags match, in print and volume order, so the named one is deterministic.
        let collect_modifiers = |matches: &dyn Fn(&ModifierUsage) -> bool| {
            let mut found: Vec<&SeamModifier> = Vec::new();
            for modifier in objects.iter().flat_map(|object| &object.seam_modifiers) {
                if matches(&self.modifier_usage[&modifier.volume]) && found.iter().all(|other| other.volume != modifier.volume) {
                    found.push(modifier);
                }
            }
            found
        };
        let in_total = |count: usize| if count == 1 { String::new() } else { format!(" ({count} in total)") };
        let fully_blocked = collect_modifiers(&|usage| usage.fully_blocked.load(Ordering::Relaxed));
        if let Some(first) = fully_blocked.first() {
            let total = in_total(fully_blocked.len());
            parts.push(format!("Seam Blocked modifier \"{}\" of \"{}\"{total} covers an entire perimeter", first.name, first.object_name));
        }
        // Modifiers evaluated somewhere that never reached a perimeter; never-evaluated ones are not reported.
        let no_effect = collect_modifiers(&|usage| usage.checked.load(Ordering::Relaxed) && !usage.reached.load(Ordering::Relaxed));
        if let Some(first) = no_effect.first() {
            let total = in_total(no_effect.len());
            parts.push(format!(
                "modifier \"{}\" of \"{}\"{total} had no effect on the seam (it might not reach the centerline of the printed perimeter)",
                first.name, first.object_name
            ));
        }
        if parts.is_empty() {
            return String::new();
        }
        // One line: the export warnings dialog shows only the first line of each warning.
        format!("Precise Seam: {}. Seam placement may differ from expected.", parts.join("; "))
    }
}

/// A vertex is represented by its outgoing edge and parameter zero, including vertex 0.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct PerimeterPosition {
    edge_index: usize,
    parameter: f64,
}

/// Prepared against the immutable perimeter, before insertion shifts its edge indices.
#[derive(Clone, Copy, Debug)]
struct StrongSeamTarget {
    point: Point,
    edge_index: usize,
}

struct PerimeterSegment {
    polyline: Vec<Point>,
    /// One bound source edge per polyline interval.
    edge_indices: Vec<usize>,
    begin: PerimeterPosition,
    end: PerimeterPosition,
    /// Absent for weak modifiers and full containment.
    strong_target: Option<StrongSeamTarget>,
    /// Scaled arc length, calculated only for Center or comparison of multiple strong segments.
    length: f64,
}

#[derive(Default)]
struct SegmentExtraction {
    segments: Vec<PerimeterSegment>,
    full_containment: bool,
    /// Clipped fragments whose binding failed; one segment may consist of several fragments.
    discarded_fragments: usize,
}

/// A copy of the perimeter as it was before insertion or refinement.
pub(super) struct PreparedPerimeter {
    polygon: Vec<Point>,
    bounds: BoundingBox,
    line: Polyline,
}

impl PreparedPerimeter {
    /// `None` for an invalid perimeter: fewer than three points or an edge without length.
    pub(super) fn new(perimeter: &Polygon) -> Option<Self> {
        let polygon = perimeter.points.clone();
        let count = polygon.len();
        if count < 3 || (0..count).any(|edge| polygon[edge] == polygon[(edge + 1) % count]) {
            return None;
        }
        // Close an open polyline explicitly; prepare its storage once for all modifier queries.
        let mut line = polygon.clone();
        line.push(polygon[0]);
        Some(PreparedPerimeter { bounds: BoundingBox::from_points(&polygon), line: Polyline::from_points(line), polygon })
    }
}

fn to_f64(p: Point) -> Vec2d {
    Vec2d::new(p.x as f64, p.y as f64)
}

/// `(a - b).cast<double>().squaredNorm()`
fn squared_distance(a: Point, b: Point) -> f64 {
    let d = to_f64(a - b);
    d.x * d.x + d.y * d.y
}

/// `v.cast<coord_t>()` added to `p`
fn plus_truncated(p: Point, v: Vec2d) -> Point {
    Point::new(p.x + v.x as i64, p.y + v.y as i64)
}

/// Binding intermediates retain source edge identity until segment assembly.
#[derive(Clone, Copy, Debug)]
struct ClippedEdgeInterval {
    edge: usize,
    begin: f64,
    end: f64,
    first: Point,
    last: Point,
}

/// Use the existing clipping tolerance only to recover rounded coordinates, not to bridge gaps between intervals.
fn parameter_on_edge(point: Point, a: Point, b: Point) -> Option<f64> {
    // Original vertices need no floating-point projection.
    if point == a {
        return Some(0.0);
    }
    if point == b {
        return Some(1.0);
    }
    let direction = to_f64(b - a);
    let offset = to_f64(point - a);
    let squared_length = direction.x * direction.x + direction.y * direction.y;
    if squared_length == 0.0 {
        return None;
    }
    let parameter = ((offset.x * direction.x + offset.y * direction.y) / squared_length).clamp(0.0, 1.0);
    let beside = Vec2d::new(offset.x - parameter * direction.x, offset.y - parameter * direction.y);
    (beside.x * beside.x + beside.y * beside.y <= MACHINE_PRECISION_SQUARED).then_some(parameter)
}

fn interval_on_edge(first: Point, last: Point, edge: usize, perimeter: &[Point]) -> Option<ClippedEdgeInterval> {
    let (a, b) = (perimeter[edge], perimeter[(edge + 1) % perimeter.len()]);
    // Reject this edge before projecting the second point when the first is outside.
    let t0 = parameter_on_edge(first, a, b)?;
    let t1 = parameter_on_edge(last, a, b)?;
    if t0 == t1 {
        return None;
    }
    let mut interval = ClippedEdgeInterval { edge, begin: t0, end: t1, first, last };
    if interval.begin > interval.end {
        interval = ClippedEdgeInterval { edge, begin: t1, end: t0, first: last, last: first };
    }
    // Canonical endpoints make adjacent original edges join at their shared vertex.
    if interval.begin == 0.0 {
        interval.first = a;
    }
    if interval.end == 1.0 {
        interval.last = b;
    }
    Some(interval)
}

/// Interior clipping vertices normally retain the exact source coordinates. Only the two cut endpoints need projection; a failed
/// sequence tries the next anchor.
fn append_exact_fragment(fragment: &[Point], perimeter: &[Point], intervals: &mut Vec<ClippedEdgeInterval>) -> bool {
    let size = fragment.len();
    let count = perimeter.len();
    // A longer sequence cannot be one exact pass over this contour.
    if size > count + 2 {
        return false;
    }
    for anchor in (0..count).filter(|anchor| fragment[1] == perimeter[*anchor]) {
        // Clipping may return either direction, independent of contour winding.
        for forward in [true, false] {
            let next = |index: usize| if forward { (index + 1) % count } else { (index + count - 1) % count };
            let mut last = anchor;
            let matches = fragment[2..size - 1].iter().all(|point| {
                last = next(last);
                *point == perimeter[last]
            });
            if !matches {
                continue;
            }
            let first_edge = if forward { (anchor + count - 1) % count } else { anchor };
            let last_edge = if forward { last } else { (last + count - 1) % count };
            let first = interval_on_edge(fragment[0], fragment[1], first_edge, perimeter);
            let end = interval_on_edge(fragment[size - 2], fragment[size - 1], last_edge, perimeter);
            let (Some(first), Some(end)) = (first, end) else { continue };
            // Commit only a complete match, so rejected anchors leave no intervals.
            intervals.push(first);
            let mut vertex = anchor;
            for _ in 2..size - 1 {
                let adjacent = next(vertex);
                let edge = if forward { vertex } else { adjacent };
                intervals.push(ClippedEdgeInterval { edge, begin: 0.0, end: 1.0, first: perimeter[edge], last: perimeter[(edge + 1) % count] });
                vertex = adjacent;
            }
            intervals.push(end);
            return true;
        }
    }
    false
}

/// Find the first edge once, then follow the contour without restarting a global search.
fn append_projected_fragment(fragment: &[Point], perimeter: &[Point], intervals: &mut Vec<ClippedEdgeInterval>) -> bool {
    let original_size = intervals.len();
    let mut forward = true;
    let count = perimeter.len();
    for pair in fragment.windows(2) {
        let (from, to) = (pair[0], pair[1]);
        if from == to {
            continue;
        }
        let is_forward = |candidate: &ClippedEdgeInterval| {
            let movement = to_f64(to - from);
            let edge = to_f64(perimeter[(candidate.edge + 1) % count] - perimeter[candidate.edge]);
            movement.x * edge.x + movement.y * edge.y > 0.0
        };
        let matched = if intervals.len() == original_size {
            let matched = (0..count).find_map(|edge| interval_on_edge(from, to, edge, perimeter));
            // The first suitable edge defines orientation; overlapping visits are unsupported.
            if let Some(matched) = &matched {
                forward = is_forward(matched);
            }
            matched
        } else {
            let previous = intervals[intervals.len() - 1];
            let end = if forward { previous.end } else { previous.begin };
            let mut matched = interval_on_edge(from, to, previous.edge, perimeter).filter(|matched| is_forward(matched) == forward);
            // The shared point is the previous pair's last point on the same edge, so continuity holds by construction. Reuse its
            // parameter rather than comparing a recomputed one.
            if let Some(matched) = &mut matched {
                *(if forward { &mut matched.begin } else { &mut matched.end }) = end;
            }
            // Crossing to the neighbor is allowed only at their actual shared vertex.
            let vertex = if forward { (previous.edge + 1) % count } else { previous.edge };
            if matched.is_none() && end == (if forward { 1.0 } else { 0.0 }) && from == perimeter[vertex] {
                let edge = if forward { vertex } else { (previous.edge + count - 1) % count };
                matched = interval_on_edge(from, to, edge, perimeter).filter(|matched| is_forward(matched) == forward);
            }
            matched
        };
        let Some(matched) = matched else {
            // Never leave a partial fragment or discard earlier successful fragments.
            intervals.truncate(original_size);
            return false;
        };
        intervals.push(matched);
    }
    intervals.len() > original_size
}

/// Exact binding first, projection as the general path; both leave intervals unchanged on failure.
fn bind_fragment(fragment: &[Point], perimeter: &[Point], intervals: &mut Vec<ClippedEdgeInterval>) -> bool {
    (fragment.len() > 2 && append_exact_fragment(fragment, perimeter, intervals)) || append_projected_fragment(fragment, perimeter, intervals)
}

/// Rare-case repair, run only after binding has failed: Clipper may place an end cut a unit or two beside a vertex, so it lies on
/// neither edge. Move such an end onto that vertex, taken from the fragment's own chain. Returns false when nothing was changed.
fn snap_cuts_to_adjacent_vertices(fragment: &mut Vec<Point>, perimeter: &[Point]) -> bool {
    let count = perimeter.len();
    // Strict comparison matches the vertex snapping in insert_point_into_perimeter.
    let close = |a: Point, b: Point| squared_distance(a, b) < TOLERANCE_SQUARED as f64;
    let snap_target = |cut: Point, neighbour: Point| -> Option<Point> {
        if cut == neighbour {
            return None;
        }
        let mut neighbour_is_vertex = false;
        let mut ambiguous = false;
        let mut target = None;
        // Scan the whole perimeter before deciding: a cut that is a real vertex must be detected anywhere, and an ambiguity must
        // not pre-empt the neighbour rule below.
        for j in 0..count {
            if perimeter[j] == cut {
                return None; // A real vertex, not a rounded cut.
            }
            if perimeter[j] != neighbour {
                continue;
            }
            neighbour_is_vertex = true;
            for candidate in [perimeter[(j + count - 1) % count], perimeter[(j + 1) % count]] {
                if !close(cut, candidate) {
                    continue;
                }
                if target.is_some_and(|target| target != candidate) {
                    ambiguous = true;
                }
                target = Some(candidate);
            }
        }
        // A cut between two arbitrary points of one edge is not this rounding case.
        if !neighbour_is_vertex {
            return None;
        }
        // The neighbour itself takes precedence, even when both of its chain vertices are close too.
        if close(cut, neighbour) {
            return Some(neighbour);
        }
        // Two different edge-start candidates: keep the failure rather than guess.
        if ambiguous {
            None
        } else {
            target
        }
    };
    let mut changed = false;
    if fragment.len() >= 2 {
        if let Some(target) = snap_target(fragment[0], fragment[1]) {
            if target == fragment[1] {
                fragment.remove(0);
            } else {
                fragment[0] = target;
            }
            changed = true;
        }
    }
    let size = fragment.len();
    if size >= 2 {
        if let Some(target) = snap_target(fragment[size - 1], fragment[size - 2]) {
            if target == fragment[size - 2] {
                fragment.pop();
            } else {
                fragment[size - 1] = target;
            }
            changed = true;
        }
    }
    changed
}

/// Finalize one joined strong segment; only Center needs temporary per-edge lengths.
fn prepare_strong_segment(segment: &mut PerimeterSegment, mode: ModelVolumeType, compare_lengths: bool) {
    let center = mode == ModelVolumeType::PreciseSeamCenter;
    let points = &segment.polyline;
    let mut edge_lengths = Vec::new();
    // A single Left/Right segment needs only its endpoint; Center always needs arc length.
    if center || compare_lengths {
        for i in 0..segment.edge_indices.len() {
            let length = squared_distance(points[i + 1], points[i]).sqrt();
            segment.length += length;
            edge_lengths.push(length);
        }
    }
    if mode == ModelVolumeType::PreciseSeamLeft {
        segment.strong_target = Some(StrongSeamTarget { point: points[0], edge_index: segment.begin.edge_index });
        return;
    }
    segment.strong_target = Some(StrongSeamTarget { point: points[points.len() - 1], edge_index: segment.end.edge_index });
    if !center {
        return;
    }

    // The total is now known; reuse local lengths to locate its half without new square roots.
    let mut remaining = segment.length * 0.5;
    for (i, length) in edge_lengths.into_iter().enumerate() {
        if remaining <= length && length > 0.0 {
            let (a, b) = (points[i], points[i + 1]);
            let share = remaining / length;
            let along = to_f64(b - a);
            let point = plus_truncated(a, Vec2d::new(share * along.x, share * along.y));
            segment.strong_target = Some(StrongSeamTarget { point, edge_index: segment.edge_indices[i] });
            return;
        }
        remaining -= length;
    }
}

/// Inserts a point on edge `edge_start_idx`, or reuses a vertex closer than TOLERANCE_LINEAR.
/// Returns {final coordinates, index}. Requires at least three vertices (callers ensure it).
fn insert_point_into_perimeter(point: Point, edge_start_idx: usize, points: &mut Vec<Point>) -> (Point, usize) {
    let perim_max = points.len();
    // Check proximity to edge vertices
    let vtx_end = (edge_start_idx + 1) % perim_max;
    for vertex in [edge_start_idx, vtx_end] {
        let d = point - points[vertex];
        if d.x * d.x + d.y * d.y < TOLERANCE_SQUARED {
            return (points[vertex], vertex);
        }
    }
    // On the closing edge, append instead of inserting at index 0: callers insert in descending source order and rely on earlier
    // indices staying valid.
    let insert_pos = edge_start_idx + 1;
    points.insert(insert_pos, point);
    (point, insert_pos)
}

/// Adds a helper point TOLERANCE_LINEAR after (`after`) or before vertex `point_idx`; skips edges shorter than
/// 2 * TOLERANCE_LINEAR. Requires at least three vertices.
fn refine_at_vertex(point_idx: usize, after: bool, points: &mut Vec<Point>) {
    let perim_max = points.len();
    let edge_start_idx = if after { point_idx } else { (point_idx + perim_max - 1) % perim_max };
    let edge_start = points[edge_start_idx];
    let edge_end = points[(edge_start_idx + 1) % perim_max];
    let edge_vector = to_f64(edge_end - edge_start);
    let edge_length = (edge_vector.x * edge_vector.x + edge_vector.y * edge_vector.y).sqrt();
    // The helper needs TOLERANCE_LINEAR of edge on both sides.
    if edge_length < 2.0 * TOLERANCE_LINEAR as f64 {
        return; // Edge too short - new point would be too close to end
    }
    let along = |v: f64| (TOLERANCE_LINEAR as f64 * (v / edge_length)) as i64;
    let offset = Point::new(along(edge_vector.x), along(edge_vector.y));
    // Place helper point near point_idx: after it for +1, before it for -1
    let new_point = if after { edge_start + offset } else { edge_end - offset };
    // On the closing edge, append instead of inserting at index 0 (see insert_point_into_perimeter).
    points.insert(edge_start_idx + 1, new_point);
}

/// Result of weak modifier segment processing
pub(super) struct WeakModifierSegment {
    r#type: EnforcedBlockedSeamPoint,
    left_point: Point,
    /// Position on the source perimeter before insertion/refinement.
    left_position: PerimeterPosition,
    right_point: Point,
    right_position: PerimeterPosition,
    /// Full containment of a weak modifier: the zone is the whole perimeter, without boundaries.
    whole_perimeter: bool,
    /// Source modifier, for the warnings.
    modifier: (usize, usize),
}

/// The Precise Seam volumes of one object, shared read-only by its layers.
pub(super) struct Modifiers<'a> {
    /// In priority order.
    strong: Vec<&'a SeamModifier>,
    /// In application order: last-write-wins, so the higher-priority ones come last.
    weak: Vec<&'a SeamModifier>,
    warnings: &'a PreciseSeamWarnings,
}

impl<'a> Modifiers<'a> {
    /// PreciseSeam.cpp:534-568 `init_precise_seam_data()`
    pub(super) fn new(po: &'a PrintObject, warnings: &'a PreciseSeamWarnings) -> Self {
        let (strong, mut weak): (Vec<_>, Vec<_>) = po.seam_modifiers.iter().partition(|modifier| modifier.mode.is_precise_seam_strong());
        weak.reverse();
        Modifiers { strong, weak, warnings }
    }

    pub(super) fn is_empty(&self) -> bool {
        self.strong.is_empty() && self.weak.is_empty()
    }

    /// PreciseSeam.cpp:319-368: binds one fragment. After a failure it tries the rare-case repair and the contact rule. Returns
    /// false when the fragment is discarded.
    fn append_fragment(&self, fragment: &Polyline, perimeter: &[Point], intervals: &mut Vec<ClippedEdgeInterval>) -> bool {
        if bind_fragment(fragment.points(), perimeter, intervals) {
            return true;
        }
        // Rare-case fallback: repair the end cuts and retry once. A recovery is logged but is not a failure.
        let mut cleaned = fragment.points().to_vec();
        // Only a contact shorter than the snapping distance may remain: nothing to bind, nothing lost.
        let repaired = snap_cuts_to_adjacent_vertices(&mut cleaned, perimeter) && (cleaned.len() < 2 || bind_fragment(&cleaned, perimeter, intervals));
        // A failed fragment shorter than the snapping radius is a contact: insertion would collapse it to one point anyway, so
        // accept it instead of reporting a failure.
        let recovered = repaired || fragment.length() < TOLERANCE_LINEAR as f64;
        // Bound diagnostic volume only; every failed or recovered fragment is still counted and handled.
        const FAILED_FRAGMENT_LOG_LIMIT: usize = 10;
        let (count, marker) = if recovered {
            (&self.warnings.recovered_fragments, "[PreciseSeamFragmentRecovered] Rare case resolved after a binding failure")
        } else {
            (&self.warnings.failed_fragments, "[PreciseSeamIntersectionFailed] Unable to process intersection")
        };
        if count.fetch_add(1, Ordering::Relaxed) < FAILED_FRAGMENT_LOG_LIMIT {
            log::warn!("{marker} fragment_points={} perimeter_points={}", fragment.points().len(), perimeter.len());
        }
        recovered
    }

    /// PreciseSeam.cpp:411-532: clips a prepared, unchanged perimeter (>= 3 vertices, no consecutive duplicates, either direction)
    /// against a modifier's regions and returns its segments; strong targets are prepared only where needed.
    fn extract_perimeter_segments(&self, prepared: &PreparedPerimeter, regions: &[ExPolygon], mode: ModelVolumeType) -> SegmentExtraction {
        let mut result = SegmentExtraction::default();
        let perimeter = prepared.polygon.as_slice();
        let count = perimeter.len();
        // Clip as an open line, without offsets or contact rules: modifiers should cross the perimeter clearly, and the open path
        // keeps self-touching vertices apart. Clip only nearby regions, with their holes still attached to the exterior.
        let mut fragments = Vec::new();
        for region in regions {
            if region.contour.points.is_empty() || !prepared.bounds.overlap(&BoundingBox::from_points(&region.contour.points)) {
                continue;
            }
            // Clipper returns a single point where a border only touches the line: nothing to bind.
            let clipped = intersection_pl(std::slice::from_ref(&prepared.line), region);
            fragments.extend(clipped.into_iter().filter(|fragment| fragment.points().len() >= 2));
        }
        let mut intervals: Vec<ClippedEdgeInterval> = Vec::new();
        for fragment in &fragments {
            if !self.append_fragment(fragment, perimeter, &mut intervals) {
                result.discarded_fragments += 1;
            }
        }

        std_sort(&mut intervals, |a, b| (a.edge, a.begin, a.end) < (b.edge, b.begin, b.end));
        // Union overlaps on the same occurrence of an edge, never across equal coordinates.
        let mut merged: Vec<ClippedEdgeInterval> = Vec::new();
        for interval in intervals {
            match merged.last_mut() {
                // Fragments touching on an edge meet at the same integer point. Comparing that point as well keeps them joined even
                // if its two projections differ by an ulp.
                Some(back) if back.edge == interval.edge && (interval.begin <= back.end || interval.first == back.last) => {
                    if interval.end > back.end {
                        back.end = interval.end;
                        back.last = interval.last;
                    }
                }
                _ => merged.push(interval),
            }
        }
        let position = |edge: usize, parameter: f64| {
            if parameter == 1.0 {
                PerimeterPosition { edge_index: (edge + 1) % count, parameter: 0.0 }
            } else {
                PerimeterPosition { edge_index: edge, parameter }
            }
        };
        let segments = &mut result.segments;
        for interval in &merged {
            let begin = position(interval.edge, interval.begin);
            let end = position(interval.edge, interval.end);
            if segments.last().is_none_or(|segment| segment.end != begin) {
                segments.push(PerimeterSegment { polyline: vec![interval.first], edge_indices: Vec::new(), begin, end, strong_target: None, length: 0.0 });
            }
            let segment = segments.last_mut().expect("one was just pushed");
            segment.polyline.push(interval.last);
            segment.edge_indices.push(interval.edge);
            segment.end = end;
        }
        if segments.len() > 1 && segments[segments.len() - 1].end == segments[0].begin {
            // Only the artificial cut at vertex zero can join the last and first intervals.
            let mut tail = segments.pop().expect("more than one");
            let head = &mut segments[0];
            tail.polyline.extend_from_slice(&head.polyline[1..]);
            tail.edge_indices.append(&mut head.edge_indices);
            tail.end = head.end;
            *head = tail;
        }
        // A full loop must cover every original edge, not merely have equal endpoint coordinates.
        let covers_edge = |(i, interval): (usize, &ClippedEdgeInterval)| interval.edge == i && interval.begin == 0.0 && interval.end == 1.0;
        result.full_containment = merged.len() == count && merged.iter().enumerate().all(covers_edge);
        // A touch on an inclined edge leaves a sub-micron gap.
        if let (false, [only]) = (result.full_containment, result.segments.as_slice()) {
            result.full_containment = leaves_no_gap(perimeter, only);
        }
        // Strong skips full containment and weak handles it by type; neither needs strong data for it.
        if !result.full_containment && mode.is_precise_seam_strong() {
            let compare_lengths = result.segments.len() > 1;
            result.segments.iter_mut().for_each(|segment| prepare_strong_segment(segment, mode, compare_lengths));
        }
        result
    }

    /// PreciseSeam.cpp:677-694: records one extraction for the warnings: the type of a modifier with a discarded fragment, the
    /// evaluated/reached flags for "had no effect" (a discarded fragment counts as reached, a contact not).
    fn extract(&self, prepared: &PreparedPerimeter, modifier: &SeamModifier, layer_idx: usize) -> Option<SegmentExtraction> {
        let extracted = self.extract_perimeter_segments(prepared, modifier.slices.get(layer_idx)?, modifier.mode);
        if extracted.discarded_fragments > 0 {
            PreciseSeamWarnings::mark(&self.warnings.failed_types, modifier.mode);
        }
        let usage = &self.warnings.modifier_usage[&modifier.volume];
        set(&usage.checked);
        if !extracted.segments.is_empty() || extracted.full_containment || extracted.discarded_fragments > 0 {
            set(&usage.reached);
        }
        Some(extracted)
    }

    /// PreciseSeam.cpp:697-751: inserts the seam point of the first strong modifier with a usable segment on this perimeter and
    /// returns it. Strong priority is per modifier, never a global maximum across different modifiers.
    pub(super) fn insert_strong_seam_point(&self, polygon: &mut Polygon, prepared: &Option<PreparedPerimeter>, layer_idx: usize) -> Option<Point> {
        let prepared = prepared.as_ref()?;
        for modifier in &self.strong {
            let Some(extracted) = self.extract(prepared, modifier, layer_idx) else { continue };
            // Full containment leaves no intersection to place the point on: skipped with a warning.
            if extracted.full_containment {
                PreciseSeamWarnings::mark(&self.warnings.full_containment, modifier.mode);
                continue;
            }
            // No usable segment, even if all fragments were discarded: pass the turn to the next modifier.
            if extracted.segments.is_empty() {
                continue;
            }
            if extracted.segments.len() > 1 {
                PreciseSeamWarnings::mark(&self.warnings.multiple_intersections, modifier.mode);
            }

            // Lengths are compared exactly: for a symmetric modifier the chosen face may alternate between layers.
            let mut target = StrongSeamTarget { point: Point::new(0, 0), edge_index: 0 };
            let mut longest = -1.0;
            for segment in &extracted.segments {
                let candidate = segment.strong_target.expect("prepare_strong_segment");
                // Slice coordinates already include object rotation and retain bed axes.
                // Centering/instance translation cannot change rear (+Y), then left (-X) ordering.
                let farther_or_left =
                    candidate.point.y > target.point.y || (candidate.point.y == target.point.y && candidate.point.x < target.point.x);
                if segment.length > longest || (segment.length == longest && farther_or_left) {
                    longest = segment.length;
                    target = candidate;
                }
            }
            let points = &mut polygon.points;
            let (seam_point, seam_index) = insert_point_into_perimeter(target.point, target.edge_index, points);
            // Preserve the insertion order: refining before first would shift the seam index.
            refine_at_vertex(seam_index, true, points);
            refine_at_vertex(seam_index, false, points);
            return Some(seam_point); // No later strong modifier or weak processing for this perimeter.
        }
        None
    }

    /// PreciseSeam.cpp:903-943: collects weak zones, inserts their boundaries into `polygon` and subdivides enforced edges.
    pub(super) fn collect_weak_modifier_segments(
        &self,
        polygon: &mut Polygon,
        prepared: &Option<PreparedPerimeter>,
        layer_idx: usize,
    ) -> Vec<WeakModifierSegment> {
        let mut result = Vec::new();
        let Some(prepared) = prepared else { return result };
        for modifier in &self.weak {
            let Some(extracted) = self.extract(prepared, modifier, layer_idx) else { continue };
            // convert_weak_modifier_type
            let r#type = match modifier.mode {
                ModelVolumeType::PreciseSeamEnforced => EnforcedBlockedSeamPoint::Enforced,
                ModelVolumeType::PreciseSeamBlocked => EnforcedBlockedSeamPoint::Blocked,
                _ => EnforcedBlockedSeamPoint::Neutral,
            };
            let mut push = |points: &[Point], left_position, right_position, whole_perimeter| {
                result.push(WeakModifierSegment {
                    r#type,
                    left_point: points[0],
                    left_position,
                    right_point: points[points.len() - 1],
                    right_position,
                    whole_perimeter,
                    modifier: modifier.volume,
                })
            };
            // Full containment works like seam painting all round: the whole perimeter takes the type.
            // A perimeter left whole Blocked also gets a warning (see apply_weak_modifiers_to_perimeter()).
            if extracted.full_containment {
                push(&[Point::new(0, 0)], Default::default(), Default::default(), true);
                continue;
            }
            for segment in &extracted.segments {
                push(&segment.polyline, segment.begin, segment.end, false);
            }
        }
        // Boundary insertion, refinement and last-write-wins priority use the established path.
        prepare_weak_modifier_segments(&mut result, &mut polygon.points);
        result
    }

    /// PreciseSeam.cpp:945-1035: retypes the candidates of a perimeter inside each zone in the given order; sets
    /// `some_point_enforced` when an Enforced zone applies.
    pub(super) fn apply_weak_modifiers_to_perimeter(
        &self,
        weak_segments: &[WeakModifierSegment],
        candidates: &mut [SeamCandidate],
        z_coord: f32,
        some_point_enforced: &mut bool,
    ) {
        for segment in weak_segments {
            // A whole-perimeter zone types every candidate, including painting's oversampled points.
            if segment.whole_perimeter {
                candidates.iter_mut().for_each(|candidate| candidate.r#type = segment.r#type);
            } else {
                // Find boundary point indices, by unscaled coordinates
                let find_point_index = |pt: Point| {
                    let pt = unscaled(&pt);
                    let target = Vec3f::new(pt.x as f32, pt.y as f32, z_coord);
                    candidates.iter().position(|candidate| candidate.position == target)
                };
                let (Some(left_idx), Some(right_idx)) = (find_point_index(segment.left_point), find_point_index(segment.right_point)) else {
                    log::error!("PreciseSeam: boundary point not found in perimeter, skipping segment");
                    continue;
                };
                // Apply modifier type to range [left_idx, right_idx] with wraparound
                let mut idx = left_idx;
                loop {
                    candidates[idx].r#type = segment.r#type;
                    if idx == right_idx {
                        break;
                    }
                    idx = (idx + 1) % candidates.len();
                }
            }
            *some_point_enforced |= segment.r#type == EnforcedBlockedSeamPoint::Enforced;
        }

        // Only the highest whole zone is in effect, and a higher band may still unblock part of it.
        let last_whole = weak_segments.iter().rev().find(|segment| segment.whole_perimeter);
        if let Some(last_whole) = last_whole.filter(|segment| segment.r#type == EnforcedBlockedSeamPoint::Blocked) {
            if candidates.iter().all(|candidate| candidate.r#type == EnforcedBlockedSeamPoint::Blocked) {
                set(&self.warnings.modifier_usage[&last_whole.modifier].fully_blocked);
            }
        }
    }
}

/// PreciseSeam.cpp:494-526: treat the single segment as full containment when the gap is shorter than the snapping radius, or spans
/// one vertex with both ends within it (exact for edges of 2 um and longer). The 2 um end distance is a cheap pre-filter.
fn leaves_no_gap(perimeter: &[Point], only: &PerimeterSegment) -> bool {
    let count = perimeter.len();
    let first = only.polyline[0];
    let last = only.polyline[only.polyline.len() - 1];
    let limit = TOLERANCE_LINEAR as f64;
    if squared_distance(first, last) >= 4.0 * limit * limit {
        return false;
    }
    let edge_length = |edge: usize| squared_distance(perimeter[(edge + 1) % count], perimeter[edge]).sqrt();
    // Uncovered length from the segment's end forward to its begin; stops early once it exceeds the limit.
    let gap_length = |from: &PerimeterPosition, to: &PerimeterPosition| {
        if from.edge_index == to.edge_index && from.parameter <= to.parameter {
            return (to.parameter - from.parameter) * edge_length(from.edge_index);
        }
        let mut gap = (1.0 - from.parameter) * edge_length(from.edge_index);
        let mut edge = (from.edge_index + 1) % count;
        while gap < limit && edge != to.edge_index {
            gap += edge_length(edge);
            edge = (edge + 1) % count;
        }
        to.parameter.mul_add(edge_length(to.edge_index), gap)
    };
    // Strict comparisons match the vertex snapping in insert_point_into_perimeter.
    let within_snap = |a: Point, b: Point| squared_distance(a, b) < limit * limit;
    let vertex = perimeter[only.begin.edge_index];
    let around_one_vertex =
        (only.end.edge_index + 1) % count == only.begin.edge_index && within_snap(last, vertex) && within_snap(first, vertex);
    around_one_vertex || gap_length(&only.end, &only.begin) < limit
}

/// PreciseSeam.cpp:785-900: consume ready boundaries in modifier priority order; geometry extraction is separate.
fn prepare_weak_modifier_segments(result: &mut [WeakModifierSegment], points: &mut Vec<Point>) {
    if result.is_empty() {
        return;
    }

    // Source positions have the same order as arc length, without measuring the perimeter.
    let mut points_to_insert: Vec<(usize, bool, PerimeterPosition)> = Vec::with_capacity(result.len() * 2);
    // A whole-perimeter zone has no boundaries to insert.
    for (seg_idx, seg) in result.iter().enumerate().filter(|(_, seg)| !seg.whole_perimeter) {
        points_to_insert.push((seg_idx, true, seg.left_position));
        points_to_insert.push((seg_idx, false, seg.right_position));
    }

    // Descending order preserves pending source indices; vertex zero is canonical (0, 0).
    // Only insertion events are reordered: modifier priority in result remains unchanged.
    std_sort(&mut points_to_insert, |(_, _, a), (_, _, b)| (a.edge_index, a.parameter) > (b.edge_index, b.parameter));

    for (segment_idx, is_left, position) in points_to_insert {
        let seg = &mut result[segment_idx];
        let point_coords = if is_left { &mut seg.left_point } else { &mut seg.right_point };
        // Take the final coordinates: a boundary close to an existing vertex snaps to it.
        *point_coords = insert_point_into_perimeter(*point_coords, position.edge_index, points).0;
    }

    // Add helpers at boundary vertices, scanning original vertices backwards so insertions do not shift pending indices.
    let zones = || result.iter().filter(|segment| !segment.whole_perimeter);
    for poly_idx in (0..points.len()).rev() {
        let refine_before = zones().any(|segment| points[poly_idx] == segment.left_point);
        let refine_after = zones().any(|segment| points[poly_idx] == segment.right_point);
        // Insert after first: inserting before would shift the current vertex index.
        if refine_after {
            refine_at_vertex(poly_idx, true, points);
        }
        if refine_before {
            refine_at_vertex(poly_idx, false, points);
        }
    }

    // Determine type pattern for each polygon edge (sequential application of hierarchy). Last write wins: zones are sorted lowest
    // priority first.
    let mut edge_types = vec![EnforcedBlockedSeamPoint::Neutral; points.len()];
    for segment in result.iter() {
        // A whole-perimeter zone types every edge, so Enforced subdivides the whole perimeter, as painting it green all round would.
        if segment.whole_perimeter {
            edge_types.fill(segment.r#type);
            continue;
        }
        // Every boundary was inserted or snapped above and later steps only add vertices, so it is found.
        let find_point_index = |pt: Point| points.iter().position(|point| *point == pt);
        let (Some(left_idx), Some(right_idx)) = (find_point_index(segment.left_point), find_point_index(segment.right_point)) else {
            log::error!("PreciseSeam: weak boundary not found in perimeter, skipping zone");
            continue;
        };
        // A zone covers edges [left_idx, right_idx): the edge from the right boundary is outside and must not be subdivided.
        let mut idx = left_idx;
        while idx != right_idx {
            edge_types[idx] = segment.r#type;
            idx = (idx + 1) % points.len();
        }
    }
    if !edge_types.contains(&EnforcedBlockedSeamPoint::Enforced) {
        return;
    }

    // Split edges in enforced zones into segments ≤ enforcer_oversampling_distance
    let step_scaled = ENFORCER_OVERSAMPLING_DISTANCE as f64 / scaling_factor();
    let mut new_points = Vec::with_capacity(points.len() * 10);
    for (i, &p_start) in points.iter().enumerate() {
        new_points.push(p_start);
        if edge_types[i] != EnforcedBlockedSeamPoint::Enforced {
            continue; // Not enforced - don't split
        }
        let edge_vec = to_f64(points[(i + 1) % points.len()] - p_start);
        let edge_length = (edge_vec.x * edge_vec.x + edge_vec.y * edge_vec.y).sqrt();
        if edge_length <= step_scaled {
            continue; // Edge too short - don't split
        }
        // Uniform step: L / num_segments (each segment ≤ S)
        let num_segments = (edge_length / step_scaled).ceil() as usize;
        let actual_step = edge_length / num_segments as f64;
        let step_vec = Vec2d::new(edge_vec.x / edge_length * actual_step, edge_vec.y / edge_length * actual_step);
        // Add intermediate points incrementally
        let mut current_pos = to_f64(p_start);
        for _ in 1..num_segments {
            current_pos.x += step_vec.x;
            current_pos.y += step_vec.y;
            new_points.push(Point::new(current_pos.x as i64, current_pos.y as i64));
        }
    }
    *points = new_points;
}

/// PreciseSeam.cpp:1037-1058: restore precise seam positions that may have been modified by alignment.
pub(super) fn restore_precise_seam_positions(layers: &mut [LayerSeams]) {
    for perimeter in layers.iter_mut().flat_map(|layer| &mut layer.perimeters) {
        if let Some(precise_seam_point) = perimeter.precise_seam_point {
            perimeter.final_seam_position = precise_seam_point;
            perimeter.seam_index = perimeter.precise_seam_index;
        }
    }
}
