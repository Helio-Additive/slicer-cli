//! GCode/ExclusionVolumeTravelAvoidance.cpp: the detours of travel moves around the volumes of the printer that a nozzle must
//! not enter.

use crate::clipper_utils::{offset_ex, union_ex_polygons};
use crate::exclusion_volume_geometry::{active_bed_exclusion_footprints, bed_exclusion_z_ranges_overlap};
use crate::print_config::bed_exclude::{get_bed_excluded_regions_by_extruder, get_bed_shape, BedExcludeRegion};
use libslic3r::geometry::polygon::contains_polygon;
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Point, Polygon, Polyline, Vec2d, Vec3d};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::Coord;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::BTreeMap;

const T_EPSILON: f64 = 1e-9;
const MAX_REROUTE_ITERATIONS: usize = 16;

/// ExclusionVolumeTravelAvoidance.hpp:20-26
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    Unchanged,
    Rerouted,
    EndpointInside,
    Failed,
}

/// ExclusionVolumeTravelAvoidance.hpp:28-39
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Detail {
    None,
    UnknownExtruder,
    NoActiveObstacles,
    NoIntersection,
    EndpointInside,
    SegmentOutsideBed,
    DetourFailed,
    FinalPathInvalid,
    IterationLimit,
}

/// ExclusionVolumeTravelAvoidance.hpp:41-50
#[derive(Debug, Clone)]
pub struct RouteResult {
    pub status: Status,
    pub detail: Detail,
    pub path: Polyline,
    pub active_obstacles: usize,
    pub iterations: usize,
}

impl RouteResult {
    pub fn rerouted(&self) -> bool {
        self.status == Status::Rerouted
    }

    fn with(mut self, status: Status, detail: Detail) -> Self {
        (self.status, self.detail) = (status, detail);
        self
    }
}

/// ExclusionVolumeTravelAvoidance.cpp:30-35
#[derive(Clone, Copy)]
struct SegmentIntersection {
    t: f64,
    point: Point,
    edge_idx: usize,
}

/// `SCALED_EPSILON`
fn scaled_epsilon() -> f64 {
    EPSILON / scaling_factor()
}

/// ExclusionVolumeTravelAvoidance.cpp:37-40
fn boundary_epsilon() -> f64 {
    scaled_epsilon().max(0.005 / scaling_factor())
}

fn vector(p: Point) -> Vec2d {
    Vec2d::new(p.x as f64, p.y as f64)
}

/// Point.hpp `cross2` of two vectors of doubles: the first product is fused into the difference.
fn cross2(v1: Vec2d, v2: Vec2d) -> f64 {
    v1.x.mul_add(v2.y, -(v1.y * v2.x))
}

/// ExclusionVolumeTravelAvoidance.cpp:169-172
fn interpolate(a: Point, b: Point, t: f64) -> Point {
    let (origin, direction) = (vector(a), vector(b - a));
    Point::new((origin.x + t * direction.x) as Coord, (origin.y + t * direction.y) as Coord)
}

/// ExclusionVolumeTravelAvoidance.cpp:42-69
fn line_intersection_t(a: Point, b: Point, c: Point, d: Point) -> Option<(f64, Point)> {
    let (r, s) = (vector(b - a), vector(d - c));
    let denominator = cross2(r, s);
    if denominator.abs() < T_EPSILON {
        return None;
    }

    let qp = Vec2d::new(c.x as f64 - a.x as f64, c.y as f64 - a.y as f64);
    let candidate_t = cross2(qp, s) / denominator;
    let u = cross2(qp, r) / denominator;
    if candidate_t < -T_EPSILON || candidate_t > 1.0 + T_EPSILON || u < -T_EPSILON || u > 1.0 + T_EPSILON {
        return None;
    }

    let t = candidate_t.clamp(0.0, 1.0);
    Some((t, interpolate(a, b, t)))
}

/// ExclusionVolumeTravelAvoidance.cpp:79-86
fn add_unique_param(params: &mut Vec<f64>, t: f64) {
    let clamped = t.clamp(0.0, 1.0);
    if !params.iter().any(|value| (value - clamped).abs() < T_EPSILON) {
        params.push(clamped);
    }
}

/// ExclusionVolumeTravelAvoidance.cpp:88-117
fn contour_intersections(a: Point, b: Point, polygon: &Polygon) -> Vec<SegmentIntersection> {
    let mut intersections: Vec<SegmentIntersection> = Vec::new();
    let points = &polygon.points;
    if points.len() < 2 {
        return intersections;
    }

    for edge_idx in 0..points.len() {
        if let Some((t, point)) = line_intersection_t(a, b, points[edge_idx], points[(edge_idx + 1) % points.len()]) {
            if !intersections.iter().any(|other| (other.t - t).abs() < T_EPSILON) {
                intersections.push(SegmentIntersection { t, point, edge_idx });
            }
        }
    }

    intersections.sort_by(|lhs, rhs| lhs.t.total_cmp(&rhs.t));
    intersections
}

/// ExPolygon.cpp:115-125 `bool ExPolygon::contains(const Point &point, bool border_result) const`
fn contains(expolygon: &ExPolygon, point: Point, border_result: bool) -> bool {
    contains_polygon(&expolygon.contour, &point, border_result) && !expolygon.holes.iter().any(|hole| contains_polygon(hole, &point, !border_result))
}

/// ExclusionVolumeTravelAvoidance.cpp:119-124
fn point_in_expolygons(expolygons: &[ExPolygon], point: Point, border_result: bool) -> bool {
    expolygons.iter().any(|expolygon| contains(expolygon, point, border_result))
}

/// ExclusionVolumeTravelAvoidance.cpp:126-135
fn point_on_expolygon_boundary(expolygon: &ExPolygon, point: Point) -> bool {
    let epsilon = boundary_epsilon();
    expolygon.contour.on_boundary(&point, epsilon) || expolygon.holes.iter().any(|hole| hole.on_boundary(&point, epsilon))
}

/// ExclusionVolumeTravelAvoidance.cpp:137-148
fn point_in_expolygons_interior(expolygons: &[ExPolygon], point: Point) -> bool {
    point_in_expolygons(expolygons, point, false) && !expolygons.iter().any(|expolygon| point_on_expolygon_boundary(expolygon, point))
}

/// ExclusionVolumeTravelAvoidance.cpp:150-167
fn boundary_params_for_segment(a: Point, b: Point, expolygons: &[ExPolygon]) -> Vec<f64> {
    let mut params = vec![0.0, 1.0];
    for expolygon in expolygons {
        for contour in std::iter::once(&expolygon.contour).chain(&expolygon.holes) {
            for intersection in contour_intersections(a, b, contour) {
                add_unique_param(&mut params, intersection.t);
            }
        }
    }
    params.sort_by(f64::total_cmp);
    params
}

/// The start of the first piece of the segment, between two crossings of the outlines, whose middle fulfils a condition.
fn first_piece(a: Point, b: Point, expolygons: &[ExPolygon], condition: impl Fn(Point) -> bool) -> Option<f64> {
    let params = boundary_params_for_segment(a, b, expolygons);
    params.windows(2).find(|piece| !(piece[1] - piece[0] < T_EPSILON) && condition(interpolate(a, b, 0.5 * (piece[0] + piece[1])))).map(|piece| piece[0])
}

/// ExclusionVolumeTravelAvoidance.cpp:174-194
fn segment_enters_expolygons_interior(a: Point, b: Point, expolygons: &[ExPolygon]) -> bool {
    if expolygons.is_empty() {
        return false;
    }
    let inside = |point| point_in_expolygons_interior(expolygons, point);
    inside(a) || inside(b) || first_piece(a, b, expolygons, inside).is_some()
}

/// ExclusionVolumeTravelAvoidance.cpp:196-217
fn first_interior_param_for_segment(a: Point, b: Point, expolygons: &[ExPolygon]) -> Option<f64> {
    if expolygons.is_empty() {
        return None;
    }
    let inside = |point| point_in_expolygons_interior(expolygons, point);
    if inside(a) {
        return Some(0.0);
    }
    first_piece(a, b, expolygons, inside).or_else(|| inside(b).then_some(1.0))
}

/// ExclusionVolumeTravelAvoidance.cpp:219-236
fn segment_inside_bed(a: Point, b: Point, valid_bed: &[ExPolygon]) -> bool {
    if valid_bed.is_empty() {
        return true;
    }
    if !point_in_expolygons(valid_bed, a, true) || !point_in_expolygons(valid_bed, b, true) {
        return false;
    }
    first_piece(a, b, valid_bed, |point| !point_in_expolygons(valid_bed, point, false)).is_none()
}

/// ExclusionVolumeTravelAvoidance.cpp:238-244
fn polyline_length(polyline: &Polyline) -> f64 {
    polyline.points.windows(2).fold(0.0, |length, pair| length + norm(vector(pair[1] - pair[0])))
}

fn norm(v: Vec2d) -> f64 {
    (v.x * v.x + v.y * v.y).sqrt()
}

/// ExclusionVolumeTravelAvoidance.cpp:246-250
fn points_near(lhs: Point, rhs: Point) -> bool {
    let epsilon = boundary_epsilon();
    let difference = vector(lhs - rhs);
    difference.x * difference.x + difference.y * difference.y <= epsilon * epsilon
}

/// ExclusionVolumeTravelAvoidance.cpp:252-256
fn replacement_matches_original_segment(replacement: &Polyline, a: Point, b: Point) -> bool {
    matches!(replacement.points[..], [front, back] if points_near(front, a) && points_near(back, b))
}

/// ExclusionVolumeTravelAvoidance.cpp:258-262
fn append_point(points: &mut Vec<Point>, point: Point) {
    if points.last() != Some(&point) {
        points.push(point);
    }
}

/// ExclusionVolumeTravelAvoidance.cpp:264-309 `make_forward_detour` and `make_backward_detour`: along the outline from the
/// intersection that enters it to the one that leaves it.
fn make_detour(a: Point, b: Point, contour: &Polygon, entry: &SegmentIntersection, exit: &SegmentIntersection, forward: bool) -> Polyline {
    let mut points = Vec::new();
    append_point(&mut points, a);
    append_point(&mut points, entry.point);

    let count = contour.points.len();
    let after_exit = (exit.edge_idx + 1) % count;
    if forward {
        let mut idx = (entry.edge_idx + 1) % count;
        while idx != after_exit {
            append_point(&mut points, contour.points[idx]);
            idx = (idx + 1) % count;
        }
    } else {
        let mut idx = entry.edge_idx;
        loop {
            append_point(&mut points, contour.points[idx]);
            if idx == after_exit {
                break;
            }
            idx = if idx == 0 { count - 1 } else { idx - 1 };
        }
    }

    append_point(&mut points, exit.point);
    append_point(&mut points, b);
    Polyline::from_points(points)
}

/// ExclusionVolumeTravelAvoidance.cpp:311-341
fn routed_polyline_inside_bed(polyline: &Polyline, valid_bed: &[ExPolygon], allow_start_outside: bool, allow_end_outside: bool) -> bool {
    if valid_bed.is_empty() {
        return true;
    }

    let points = &polyline.points;
    let last_idx = points.len() - 1;
    for (idx, &point) in points.iter().enumerate() {
        if (idx == 0 && allow_start_outside) || (idx == last_idx && allow_end_outside) {
            continue;
        }
        if !point_in_expolygons(valid_bed, point, true) {
            return false;
        }
    }

    // A start or end produced by machine G-code may legitimately lie on
    // or beyond the printable boundary. Constrain only the route vertices
    // Orca adds; the firmware-defined transition to the bed remains intact.
    (1..points.len()).all(|idx| {
        (idx == 1 && allow_start_outside) || (idx == last_idx && allow_end_outside) || segment_inside_bed(points[idx - 1], points[idx], valid_bed)
    })
}

/// ExclusionVolumeTravelAvoidance.cpp:343-349
fn polyline_intersects_obstacles(polyline: &Polyline, obstacles: &[ExPolygon]) -> bool {
    polyline.points.windows(2).any(|pair| segment_enters_expolygons_interior(pair[0], pair[1], obstacles))
}

/// ExclusionVolumeTravelAvoidance.cpp:351-367
fn first_intersected_obstacle(a: Point, b: Point, obstacles: &[ExPolygon]) -> Option<usize> {
    let mut best_idx = None;
    let mut best_t = f64::INFINITY;
    for (idx, obstacle) in obstacles.iter().enumerate() {
        if let Some(t) = first_interior_param_for_segment(a, b, std::slice::from_ref(obstacle)).filter(|&t| t < best_t) {
            best_t = t;
            best_idx = Some(idx);
        }
    }
    best_idx
}

/// ExclusionVolumeTravelAvoidance.cpp:369-415. What is around a segment that is routed.
struct Surroundings<'s> {
    obstacles: &'s [ExPolygon],
    valid_bed: &'s [ExPolygon],
    allow_start_outside: bool,
    allow_end_outside: bool,
}

fn detour_around_obstacle(a: Point, b: Point, obstacle: &ExPolygon, around: &Surroundings<'_>) -> Option<Polyline> {
    let intersections = contour_intersections(a, b, &obstacle.contour);
    let [entry, .., exit] = intersections.as_slice() else { return None };
    let forward = make_detour(a, b, &obstacle.contour, entry, exit, true);
    let backward = make_detour(a, b, &obstacle.contour, entry, exit, false);

    let bed_valid = |path: &Polyline| routed_polyline_inside_bed(path, around.valid_bed, around.allow_start_outside, around.allow_end_outside);
    let forward_bed_valid = bed_valid(&forward);
    let backward_bed_valid = bed_valid(&backward);
    let forward_clear = forward_bed_valid && !polyline_intersects_obstacles(&forward, around.obstacles);
    let backward_clear = backward_bed_valid && !polyline_intersects_obstacles(&backward, around.obstacles);

    let choose = |forward_possible: bool, backward_possible: bool| match (forward_possible, backward_possible) {
        (true, false) => true,
        (false, true) => false,
        _ => polyline_length(&forward) <= polyline_length(&backward),
    };
    let take_forward = if forward_clear || backward_clear {
        choose(forward_clear, backward_clear)
    } else if !forward_bed_valid && !backward_bed_valid {
        return None;
    } else {
        // If another obstacle blocks both immediate choices, retain the valid local
        // detour and let the outer repair loop address the next crossing.
        choose(forward_bed_valid, backward_bed_valid)
    };
    Some(if take_forward { forward } else { backward })
}

/// ExclusionVolumeTravelAvoidance.cpp:417-428
fn replace_segment(path: &mut Polyline, segment_idx: usize, replacement: &Polyline) {
    let mut points = Vec::with_capacity(path.points.len() + replacement.points.len());
    let after = path.points.iter().skip(segment_idx + 2);
    for &point in path.points[..segment_idx].iter().chain(&replacement.points).chain(after) {
        append_point(&mut points, point);
    }
    path.points = points;
}

/// ExclusionVolumeTravelAvoidance.cpp:430-451
fn simplify_path(path: &Polyline, obstacles: &[ExPolygon], valid_bed: &[ExPolygon]) -> Polyline {
    let points = &path.points;
    if points.len() <= 2 {
        return path.clone();
    }

    let mut simplified = Vec::with_capacity(points.len());
    let mut current = 0;
    append_point(&mut simplified, points[0]);
    while current + 1 < points.len() {
        let mut next = points.len() - 1;
        while next > current + 1 {
            if segment_inside_bed(points[current], points[next], valid_bed) && !segment_enters_expolygons_interior(points[current], points[next], obstacles) {
                break;
            }
            next -= 1;
        }
        append_point(&mut simplified, points[next]);
        current = next;
    }
    Polyline::from_points(simplified)
}

/// ExclusionVolumeTravelAvoidance.hpp:61-67. The volumes and the bed as one extruder's G-code sees them.
#[derive(Default)]
struct RoutingSpace {
    regions: Vec<BedExcludeRegion>,
    region_bboxes: Vec<BoundingBox>,
    valid_bed: ExPolygons,
    obstacle_cache: BTreeMap<Vec<usize>, ExPolygons>,
}

impl RoutingSpace {
    /// ExclusionVolumeTravelAvoidance.cpp:496-527 `active_obstacles`: the key of the outlines in the cache, none when there are
    /// none between the two heights.
    fn activate(&mut self, z_min: f64, z_max: f64, clearance: Coord) -> Option<Vec<usize>> {
        let is_active = |region: &BedExcludeRegion| bed_exclusion_z_ranges_overlap(z_min, z_max, region.z_min, region.z_max);
        let active_region_ids: Vec<usize> = (0..self.regions.len()).filter(|&region_id| is_active(&self.regions[region_id])).collect();
        if active_region_ids.is_empty() {
            return None;
        }

        if !self.obstacle_cache.contains_key(&active_region_ids) {
            let active_regions: Vec<BedExcludeRegion> = active_region_ids.iter().map(|&region_id| self.regions[region_id].clone()).collect();
            let obstacles = active_bed_exclusion_footprints(&active_regions, z_min, z_max, Point::new(0, 0), clearance);
            self.obstacle_cache.insert(active_region_ids.clone(), obstacles);
        }
        (!self.obstacle_cache[&active_region_ids].is_empty()).then_some(active_region_ids)
    }

    fn obstacles(&self, key: &[usize]) -> &[ExPolygon] {
        &self.obstacle_cache[key]
    }
}

/// ExclusionVolumeTravelAvoidance.hpp:17-81 `class ExclusionVolumeTravelAvoidance`
#[derive(Default)]
pub struct ExclusionVolumeTravelAvoidance {
    m_spaces: Vec<RoutingSpace>,
    m_clearance: Coord,
}

impl ExclusionVolumeTravelAvoidance {
    /// ExclusionVolumeTravelAvoidance.cpp:455-483 `void init(const PrintConfig &config, const Vec3d &plate_origin)`
    pub fn new(config: &DynamicPrintConfig, plate_origin: Vec3d) -> Self {
        let max_nozzle_diameter = config.floats("nozzle_diameter").iter().fold(0.0_f64, |max, &diameter| max.max(diameter));

        // This is a numerical/perimeter-walk clearance, not a hidden toolhead
        // footprint. The exact configured volume remains Stage 2's source of truth.
        let minimum_clearance = scaled_epsilon() as Coord;
        let configured_clearance = (0.05_f64.max(0.1 * max_nozzle_diameter) / scaling_factor()) as Coord;
        let clearance = minimum_clearance.max(configured_clearance);

        let base_bed_shape = Polygon::from_points(get_bed_shape(config, false));
        let extruder_offsets = config.points("extruder_offset");
        let spaces = get_bed_excluded_regions_by_extruder(config).into_iter().enumerate().map(|(extruder_id, mut regions)| {
            regions.retain(BedExcludeRegion::is_collision_volume);

            let extruder_offset = extruder_offsets.get(extruder_id).copied().unwrap_or(Vec2d::new(0.0, 0.0));
            // Resolved regions are in nozzle/model space. The generator routes in
            // emitted G-code space (model - active nozzle offset), before the writer
            // subtracts the plate origin, so transform both obstacles and bed alike.
            let translation = Point::new(
                ((plate_origin.x - extruder_offset.x) / scaling_factor()) as Coord,
                ((plate_origin.y - extruder_offset.y) / scaling_factor()) as Coord,
            );
            let mut region_bboxes = Vec::with_capacity(regions.len());
            for region in &mut regions {
                region.polygon = region.polygon.translated(translation);
                let mut bbox = BoundingBox::from_points(&region.polygon.points);
                bbox.offset(clearance as f64);
                region_bboxes.push(bbox);
            }

            let mut bed_shape = base_bed_shape.translated(translation);
            bed_shape.make_counter_clockwise();
            let mut valid_bed = ExPolygons::new();
            if bed_shape.points.len() >= 3 {
                valid_bed = offset_ex(std::slice::from_ref(&bed_shape), -(clearance as f32));
                if valid_bed.is_empty() {
                    valid_bed = union_ex_polygons(&[bed_shape]);
                }
            }
            RoutingSpace { regions, region_bboxes, valid_bed, obstacle_cache: BTreeMap::new() }
        });
        ExclusionVolumeTravelAvoidance { m_spaces: spaces.collect(), m_clearance: clearance }
    }

    /// ExclusionVolumeTravelAvoidance.cpp:491-494
    pub fn is_empty(&self) -> bool {
        self.m_spaces.iter().all(|space| space.regions.is_empty())
    }

    /// ExclusionVolumeTravelAvoidance.cpp:529-670.
    /// Input and output are scaled XY points in the active nozzle's generated
    /// G-code coordinates before GCodeWriter subtracts the plate offset.
    pub fn route(&mut self, travel: &Polyline, start_z: f64, end_z: f64, extruder_id: i32) -> RouteResult {
        let mut result = RouteResult { status: Status::Unchanged, detail: Detail::None, path: travel.clone(), active_obstacles: 0, iterations: 0 };
        if travel.points.len() < 2 {
            return result;
        }
        let clearance = self.m_clearance;
        let Some(space) = usize::try_from(extruder_id).ok().and_then(|id| self.m_spaces.get_mut(id)) else {
            return result.with(Status::Failed, Detail::UnknownExtruder);
        };
        if space.regions.is_empty() {
            return result.with(Status::Unchanged, Detail::NoActiveObstacles);
        }

        let (z_min, z_max) = if end_z < start_z { (end_z, start_z) } else { (start_z, end_z) };

        // Most travels are nowhere near an exclusion. Reject them using the cheap
        // precomputed boxes before unioning and inflating obstacle polygons.
        let travel_bbox = BoundingBox::from_points(&travel.points);
        let is_active = |region: &BedExcludeRegion| bed_exclusion_z_ranges_overlap(z_min, z_max, region.z_min, region.z_max);
        if !space.regions.iter().any(is_active) {
            return result.with(Status::Unchanged, Detail::NoActiveObstacles);
        }
        if !space.regions.iter().zip(&space.region_bboxes).any(|(region, bbox)| is_active(region) && bbox.overlap(&travel_bbox)) {
            return result.with(Status::Unchanged, Detail::NoIntersection);
        }

        let Some(active) = space.activate(z_min, z_max, clearance) else {
            return result.with(Status::Unchanged, Detail::NoActiveObstacles);
        };
        let start_obstacles = space.activate(start_z, start_z, clearance);
        let end_obstacles = space.activate(end_z, end_z, clearance);
        let space = &*space;
        let active = space.obstacles(&active);
        let valid_bed = space.valid_bed.as_slice();
        result.active_obstacles = active.len();

        let (start, end) = (travel.points[0], travel.points[travel.points.len() - 1]);
        let start_outside_bed = !valid_bed.is_empty() && !point_in_expolygons(valid_bed, start, true);
        let end_outside_bed = !valid_bed.is_empty() && !point_in_expolygons(valid_bed, end, true);
        let inside = |key: Option<Vec<usize>>, point: Point| key.is_some_and(|key| point_in_expolygons_interior(space.obstacles(&key), point));
        if inside(start_obstacles, start) || inside(end_obstacles, end) {
            return result.with(Status::EndpointInside, Detail::EndpointInside);
        }

        if !polyline_intersects_obstacles(travel, active) {
            return result.with(Status::Unchanged, Detail::NoIntersection);
        }

        let mut path = travel.clone();
        let mut rerouted = false;
        for iteration in 0..MAX_REROUTE_ITERATIONS {
            result.iterations = iteration + 1;
            let mut changed = false;
            for segment_idx in 0..path.points.len() - 1 {
                let (a, b) = (path.points[segment_idx], path.points[segment_idx + 1]);
                let around = Surroundings {
                    obstacles: active,
                    valid_bed,
                    allow_start_outside: start_outside_bed && segment_idx == 0,
                    allow_end_outside: end_outside_bed && segment_idx + 2 == path.points.len(),
                };
                let segment = Polyline::from_points(vec![a, b]);
                if !routed_polyline_inside_bed(&segment, valid_bed, around.allow_start_outside, around.allow_end_outside) {
                    return result.with(Status::Failed, Detail::SegmentOutsideBed);
                }

                let Some(obstacle_idx) = first_intersected_obstacle(a, b, active) else { continue };
                let Some(detour) = detour_around_obstacle(a, b, &active[obstacle_idx], &around) else {
                    return result.with(Status::Failed, Detail::DetourFailed);
                };
                if replacement_matches_original_segment(&detour, a, b) {
                    continue;
                }

                replace_segment(&mut path, segment_idx, &detour);
                changed = true;
                rerouted = true;
                break;
            }

            if !changed {
                let path = simplify_path(&path, active, valid_bed);
                if !routed_polyline_inside_bed(&path, valid_bed, start_outside_bed, end_outside_bed) || polyline_intersects_obstacles(&path, active) {
                    return result.with(Status::Failed, Detail::FinalPathInvalid);
                }
                result.path = path;
                return if rerouted {
                    result.with(Status::Rerouted, Detail::None)
                } else {
                    result.with(Status::Unchanged, Detail::NoIntersection)
                };
            }
        }

        result.with(Status::Failed, Detail::IterationLimit)
    }
}
