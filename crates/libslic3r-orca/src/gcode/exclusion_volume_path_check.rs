//! GCode/ExclusionVolumePathCheck.cpp: whether a move of the finished G-code goes through a volume of the printer that a nozzle
//! must not enter.
//!
//! Checks G-code coordinates as they are parsed. Exclusion regions are expressed in nozzle/model space, so each candidate
//! physical extruder offset is applied before testing a motion.

use crate::print_config::bed_exclude::{get_bed_excluded_regions_by_extruder, point_scaled, BedExcludeRegion};
use libslic3r::gcode::g_code_processor::EMoveType;
use libslic3r::geometry::{cross2 as cross2_of_points, BoundingBox, Line, Point, Vec2d, Vec3d};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::Coord;
use libslic3r_snapmaker::config_access::ConfigAccess;

const Z_EPSILON_MM: f64 = 1e-6;

/// ExclusionVolumePathCheck.hpp:16-21
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExclusionVolumeMotionType {
    Travel,
    Extrude,
    Other,
}

/// ExclusionVolumePathCheck.hpp:23-34
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ExclusionVolumePathHit {
    pub move_id: usize,
    pub gcode_id: u32,
    pub motion_type: ExclusionVolumeMotionType,
    pub source_move_type: EMoveType,
    pub extruder_id: i32,
    pub region_id: usize,
    pub from: Vec3d,
    pub to: Vec3d,
    pub used_unknown_z: bool,
}

/// One end of a motion: where it is, and whether the axes X and Y, and the axis Z, are known to be there.
#[derive(Debug, Clone, Copy)]
pub struct MotionEnd {
    pub position: Vec3d,
    pub xy_known: bool,
    pub z_known: bool,
}

/// What of the G-code makes a motion.
#[derive(Debug, Clone, Copy)]
pub struct MotionSource {
    pub extruder_id: i32,
    pub motion_type: ExclusionVolumeMotionType,
    pub move_type: EMoveType,
    pub gcode_id: u32,
    pub move_id: usize,
}

/// ExclusionVolumePathCheck.hpp:75-80 `struct PreparedRegion`
struct PreparedRegion {
    region: BedExcludeRegion,
    bbox: BoundingBox,
    edges: Vec<Line>,
}

fn scaled_point(point: Vec3d) -> Point {
    point_scaled(point.x, point.y)
}

/// ExclusionVolumePathCheck.cpp:33-40
fn line_bbox(a: Point, b: Point) -> BoundingBox {
    let mut bbox = BoundingBox::from_points(&[a, b]);
    bbox.offset(EPSILON / scaling_factor());
    bbox
}

/// ExclusionVolumePathCheck.cpp:42-49
fn intervals_overlap(a: (Coord, Coord), b: (Coord, Coord)) -> bool {
    a.0.min(a.1).max(b.0.min(b.1)) <= a.0.max(a.1).min(b.0.max(b.1))
}

/// ExclusionVolumePathCheck.cpp:51-63
fn collinear_segments_overlap(a: &Line, b: &Line) -> bool {
    let a_dir = a.b - a.a;
    if a_dir == Point::new(0, 0) {
        return a.a == b.a || a.a == b.b;
    }
    if cross2_of_points(a_dir, b.a - a.a) != 0 || cross2_of_points(a_dir, b.b - a.a) != 0 {
        return false;
    }
    if a_dir.x.abs() >= a_dir.y.abs() {
        intervals_overlap((a.a.x, a.b.x), (b.a.x, b.b.x))
    } else {
        intervals_overlap((a.a.y, a.b.y), (b.a.y, b.b.y))
    }
}

/// ExclusionVolumePathCheck.cpp:65-73
fn overlaps_collinear_boundary(line: &Line, edges: &[Line]) -> bool {
    let line_bounds = line_bbox(line.a, line.b);
    edges.iter().any(|edge| line_bounds.overlap(&line_bbox(edge.a, edge.b)) && collinear_segments_overlap(line, edge))
}

/// ExclusionVolumePathCheck.cpp:75-111
fn clip_segment_to_z_range(from: Vec3d, to: Vec3d, z_min: f64, z_max: f64) -> Option<(Vec3d, Vec3d)> {
    if from.z.max(to.z) < z_min - Z_EPSILON_MM || from.z.min(to.z) > z_max + Z_EPSILON_MM {
        return None;
    }

    let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
    let dz = to.z - from.z;
    if dz.abs() < Z_EPSILON_MM {
        if from.z < z_min - Z_EPSILON_MM || from.z > z_max + Z_EPSILON_MM {
            return None;
        }
    } else {
        let (z0, z1) = ((z_min - from.z) / dz, (z_max - from.z) / dz);
        t0 = t0.max(z0.min(z1));
        t1 = t1.min(z0.max(z1));
        if t0 > t1 + Z_EPSILON_MM {
            return None;
        }
    }

    let at = |t: f64| {
        let t = t.clamp(0.0, 1.0);
        Vec3d::new(from.x + t * (to.x - from.x), from.y + t * (to.y - from.y), from.z + t * dz)
    };
    Some((at(t0), at(t1)))
}

/// Point.hpp `cross2` of two vectors of doubles: the first product is fused into the difference.
fn cross2(v1: Point, v2: Point) -> f64 {
    (v1.x as f64).mul_add(v2.y as f64, -(v1.y as f64 * v2.x as f64))
}

/// Line.hpp:126-151 `line_alg::intersection`, whether there is one. AABBTreeLines.hpp:126-163 only asks it for the lines whose
/// boxes meet.
fn intersects(l1: &Line, l2: &Line) -> bool {
    if !BoundingBox::from_points(&[l1.a, l1.b]).overlap(&BoundingBox::from_points(&[l2.a, l2.b])) {
        return false;
    }
    let (v1, v2) = (l1.b - l1.a, l2.b - l2.a);
    let denom = cross2(v1, v2);
    if denom.abs() < EPSILON {
        return false;
    }
    let v12 = l1.a - l2.a;
    let on_line = 0.0..=1.0;
    on_line.contains(&(cross2(v2, v12) / denom)) && on_line.contains(&(cross2(v1, v12) / denom))
}

/// ExclusionVolumePathCheck.cpp:154-182
fn segment_intersects_region(from: Vec3d, to: Vec3d, z_known: bool, region: &PreparedRegion) -> bool {
    let (mut clipped_from, mut clipped_to) = (from, to);
    if z_known {
        let Some(clipped) = clip_segment_to_z_range(from, to, region.region.z_min, region.region.z_max) else { return false };
        (clipped_from, clipped_to) = clipped;
    }

    let (a, b) = (scaled_point(clipped_from), scaled_point(clipped_to));
    if !line_bbox(a, b).overlap(&region.bbox) {
        return false;
    }

    if region.region.polygon.contains(&a) || region.region.polygon.contains(&b) {
        return true;
    }
    if a == b {
        return false;
    }

    let line = Line::new(a, b);
    // The line tree intentionally omits collinear intersections.
    region.edges.iter().any(|edge| intersects(&line, edge)) || overlaps_collinear_boundary(&line, &region.edges)
}

/// ExclusionVolumePathCheck.hpp:47-90 `class ExclusionVolumePathChecker`. Its result is the first motion that hits a volume.
#[derive(Default)]
pub struct ExclusionVolumePathChecker {
    m_configured: bool,
    m_extruder_offsets: Vec<Vec2d>,
    m_regions_by_extruder: Vec<Vec<PreparedRegion>>,
    m_first_hit: Option<ExclusionVolumePathHit>,
}

impl ExclusionVolumePathChecker {
    /// ExclusionVolumePathCheck.cpp:115-144
    pub fn configure(&mut self, config: &DynamicPrintConfig) {
        let prepare = |region: BedExcludeRegion| {
            // Legacy excluded areas are material keep-outs. Some stock profiles
            // deliberately move the nozzle into them (for example, a cutter), so
            // only explicitly configured collision volumes constrain motion.
            if !region.is_collision_volume() || region.polygon.points.len() < 3 || region.z_max < region.z_min {
                return None;
            }
            let mut bbox = BoundingBox::from_points(&region.polygon.points);
            bbox.offset(EPSILON / scaling_factor());
            let edges = region.polygon.lines();
            Some(PreparedRegion { region, bbox, edges })
        };
        let regions = get_bed_excluded_regions_by_extruder(config);
        *self = ExclusionVolumePathChecker {
            m_configured: true,
            m_extruder_offsets: config.points("extruder_offset").to_vec(),
            m_regions_by_extruder: regions.into_iter().map(|regions| regions.into_iter().filter_map(prepare).collect()).collect(),
            m_first_hit: None,
        };
    }

    pub fn clear(&mut self) {
        *self = Self::default();
    }

    pub fn first_hit(&self) -> Option<&ExclusionVolumePathHit> {
        self.m_first_hit.as_ref()
    }

    /// ExclusionVolumePathCheck.cpp:184-233
    pub fn check_motion(&mut self, from: MotionEnd, to: MotionEnd, source: MotionSource) {
        if !self.m_configured || self.m_first_hit.is_some() || !from.xy_known || !to.xy_known || self.m_regions_by_extruder.is_empty() {
            return;
        }

        let z_known = from.z_known && to.z_known;
        let extruders = match usize::try_from(source.extruder_id) {
            Ok(active) if active < self.m_regions_by_extruder.len() => active..active + 1,
            _ => 0..self.m_regions_by_extruder.len(),
        };

        for extruder_id in extruders {
            let offset = self.m_extruder_offsets.get(extruder_id).copied().unwrap_or(Vec2d::new(0.0, 0.0));
            let in_model = |p: Vec3d| Vec3d::new(p.x + offset.x, p.y + offset.y, p.z);
            let (model_from, model_to) = (in_model(from.position), in_model(to.position));

            let regions = &self.m_regions_by_extruder[extruder_id];
            if let Some(region_id) = regions.iter().position(|region| segment_intersects_region(model_from, model_to, z_known, region)) {
                self.m_first_hit = Some(ExclusionVolumePathHit {
                    move_id: source.move_id,
                    gcode_id: source.gcode_id,
                    motion_type: source.motion_type,
                    source_move_type: source.move_type,
                    extruder_id: extruder_id as i32,
                    region_id,
                    from: model_from,
                    to: model_to,
                    used_unknown_z: !z_known,
                });
                return;
            }
        }
    }
}
