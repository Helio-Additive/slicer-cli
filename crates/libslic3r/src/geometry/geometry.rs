//! 1:1 line-by-line port of `Geometry.cpp` (+ `Geometry.hpp`).
//!
//! C++ Reference:
//! - `src/libslic3r/Geometry.cpp`
//! - `src/libslic3r/Geometry.hpp`
//!
//! This file mirrors `Slic3r::Geometry`. The free functions that were already
//! ported live in the parent module (`geometry/mod.rs`) — see
//! `directions_parallel`, `directions_perpendicular`, `rad2deg_dir`, `linint`,
//! `segments_intersect`, `liang_barsky_line_clipping`. This file ports the
//! remaining tractable symbols: the header math helpers and the full
//! `Transformation` / `TransformationSVD` family.
//!
//! coord_t -> i64, coordf_t -> f64. Eigen types map to nalgebra:
//! `Vec3d` == `Vector3<f64>`, `Matrix3d` == `Matrix3<f64>`,
//! `Transform3d` == `Eigen::Transform<double,3,Affine>` ~ nalgebra `Matrix4<f64>`
//! (we store the affine transform as a homogeneous 4x4 matrix, matching Eigen's
//! `.matrix()`).

// Geometry.cpp:1-21 — includes
use crate::geometry::{ExPolygons, Point, Polygon, Polygons};
use crate::libslic3r::EPSILON;
use nalgebra::{Matrix3, Matrix4, UnitQuaternion, Vector3};

// Geometry.hpp:24-28
// Generic result of an orientation predicate.
/// Geometry.hpp:23-28 `enum Orientation`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum Orientation {
    // Geometry.hpp:25
    OrientationCcw = 1,
    // Geometry.hpp:26
    OrientationCw = -1,
    // Geometry.hpp:27
    OrientationColinear = 0,
}

// Geometry.hpp:30-44
// Return orientation of the three points (clockwise, counter-clockwise, colinear)
// The predicate is exact for the coord_t type, using 64bit signed integers for the temporaries.
// which means, the coord_t types must not have some of the topmost bits utilized.
// As the points are limited to 30 bits + signum,
// the temporaries u, v, w are limited to 61 bits + signum,
// and d is limited to 63 bits + signum and we are good.
//
// NOTE: in the C++ codebase coord_t is a 32-bit int and the predicate widens to
// int64_t. Here coord_t == i64, so to retain exactness we widen to i128.
/// Geometry.hpp:36-44 `orient`
#[inline]
pub fn orient(a: &Point, b: &Point, c: &Point) -> Orientation {
    // Geometry.hpp:39
    let u = b.x as i128 * c.y as i128 - b.y as i128 * c.x as i128;
    // Geometry.hpp:40
    let v = a.x as i128 * c.y as i128 - a.y as i128 * c.x as i128;
    // Geometry.hpp:41
    let w = a.x as i128 * b.y as i128 - a.y as i128 * b.x as i128;
    // Geometry.hpp:42
    let d = u - v + w;
    // Geometry.hpp:43
    if d > 0 {
        Orientation::OrientationCcw
    } else if d == 0 {
        Orientation::OrientationColinear
    } else {
        Orientation::OrientationCw
    }
}

// Geometry.hpp:46-73
// Return orientation of the polygon by checking orientation of the left bottom corner of the polygon
// using exact arithmetics. The input polygon must not contain duplicate points
// (or at least the left bottom corner point must not have duplicates).
/// Geometry.hpp:49-73 `is_ccw`
pub fn is_ccw(poly: &Polygon) -> bool {
    // The polygon shall be at least a triangle.
    // Geometry.hpp:52-54
    debug_assert!(poly.points.len() >= 3);
    if poly.points.len() < 3 {
        return true;
    }

    // 1) Find the lowest lexicographical point.
    // Geometry.hpp:57-63
    let mut imin: usize = 0;
    for i in 1..poly.points.len() {
        let pmin = &poly.points[imin];
        let p = &poly.points[i];
        if p.x < pmin.x || (p.x == pmin.x && p.y < pmin.y) {
            imin = i;
        }
    }

    // 2) Detect the orientation of the corner imin.
    // Geometry.hpp:66-67
    let i_prev = (if imin == 0 { poly.points.len() } else { imin }) - 1;
    let i_next = if imin + 1 == poly.points.len() { 0 } else { imin + 1 };
    // Geometry.hpp:68
    let o = orient(&poly.points[i_prev], &poly.points[imin], &poly.points[i_next]);
    // The lowest bottom point must not be collinear if the polygon does not contain duplicate points
    // or overlapping segments.
    // Geometry.hpp:71
    debug_assert!(o != Orientation::OrientationColinear);
    // Geometry.hpp:72
    o == Orientation::OrientationCcw
}

/// `GEOMETRY_INTERSECTION_FMA` (faithful: on unless `GEOMETRY_INTERSECTION_FMA=0`): ray_ray_intersection and
/// segment_segment_intersection with the multiply-adds clang contracts in the pin (a native test of 4,000 cases
/// found the last bits of the intersection point differing in about half of them without it). The `=0` arm is
/// the earlier plain arithmetic.
fn geometry_intersection_fma() -> bool {
    static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *G.get_or_init(|| crate::faithful_gate("GEOMETRY_INTERSECTION_FMA"))
}

// Geometry.hpp:75-84
/// Geometry.hpp:75-84 `ray_ray_intersection`
#[inline]
pub fn ray_ray_intersection(p1: &Vec2d, v1: &Vec2d, p2: &Vec2d, v2: &Vec2d, res: &mut Vec2d) -> bool {
    if geometry_intersection_fma() {
        // clang's contraction: `a*b - c*d` -> fma(a, b, -(c*d)); `p + t*v` -> fma(t, v, p)
        let denom = v1.x.mul_add(v2.y, -(v2.x * v1.y));
        if denom.abs() < EPSILON {
            return false;
        }
        let t = v2.x.mul_add(p1.y - p2.y, -(v2.y * (p1.x - p2.x))) / denom;
        res.x = t.mul_add(v1.x, p1.x);
        res.y = t.mul_add(v1.y, p1.y);
        return true;
    }
    // Geometry.hpp:77
    let denom = v1.x * v2.y - v2.x * v1.y;
    // Geometry.hpp:78-79
    if denom.abs() < EPSILON {
        return false;
    }
    // Geometry.hpp:80
    let t = (v2.x * (p1.y - p2.y) - v2.y * (p1.x - p2.x)) / denom;
    // Geometry.hpp:81-82
    res.x = p1.x + t * v1.x;
    res.y = p1.y + t * v1.y;
    // Geometry.hpp:83
    true
}

// Geometry.hpp:86-115
/// Geometry.hpp:86-115 `segment_segment_intersection`
#[inline]
pub fn segment_segment_intersection(
    p1: &Vec2d,
    v1: &Vec2d,
    p2: &Vec2d,
    v2: &Vec2d,
    res: &mut Vec2d,
) -> bool {
    if geometry_intersection_fma() {
        // clang's contraction as in ray_ray_intersection
        let mut denom = v1.x.mul_add(v2.y, -(v2.x * v1.y));
        if denom.abs() < EPSILON {
            return false;
        }
        let s12_x = p1.x - p2.x;
        let s12_y = p1.y - p2.y;
        let mut s_numer = v1.x.mul_add(s12_y, -(v1.y * s12_x));
        let mut denom_is_positive = false;
        if denom < 0. {
            denom_is_positive = true;
            denom = -denom;
            s_numer = -s_numer;
        }
        if s_numer < 0. {
            return false;
        }
        let mut t_numer = v2.x.mul_add(s12_y, -(v2.y * s12_x));
        if !denom_is_positive {
            t_numer = -t_numer;
        }
        if t_numer < 0. || s_numer > denom || t_numer > denom {
            return false;
        }
        let t = t_numer / denom;
        res.x = t.mul_add(v1.x, p1.x);
        res.y = t.mul_add(v1.y, p1.y);
        return true;
    }
    // Geometry.hpp:88
    let mut denom = v1.x * v2.y - v2.x * v1.y;
    // Geometry.hpp:89-91
    if denom.abs() < EPSILON {
        // Lines are collinear.
        return false;
    }
    // Geometry.hpp:92-93
    let s12_x = p1.x - p2.x;
    let s12_y = p1.y - p2.y;
    // Geometry.hpp:94
    let mut s_numer = v1.x * s12_y - v1.y * s12_x;
    // Geometry.hpp:95
    let mut denom_is_positive = false;
    // Geometry.hpp:96-100
    if denom < 0. {
        denom_is_positive = true;
        denom = -denom;
        s_numer = -s_numer;
    }
    // Geometry.hpp:101-103
    if s_numer < 0. {
        // Intersection outside of the 1st segment.
        return false;
    }
    // Geometry.hpp:104
    let mut t_numer = v2.x * s12_y - v2.y * s12_x;
    // Geometry.hpp:105-106
    if !denom_is_positive {
        t_numer = -t_numer;
    }
    // Geometry.hpp:107-109
    if t_numer < 0. || s_numer > denom || t_numer > denom {
        // Intersection outside of the 1st or 2nd segment.
        return false;
    }
    // Intersection inside both of the segments.
    // Geometry.hpp:111
    let t = t_numer / denom;
    // Geometry.hpp:112-113
    res.x = p1.x + t * v1.x;
    res.y = p1.y + t * v1.y;
    // Geometry.hpp:114
    true
}

// Geometry.hpp:169-175
/// Geometry.hpp:169-175 `foot_pt` (generic, here specialized to 2D `Vec2d`)
#[inline]
pub fn foot_pt_dir(line_pt: &Vec2d, line_dir: &Vec2d, pt: &Vec2d) -> Vec2d {
    // Geometry.hpp:171
    let v = Vec2d::new(pt.x - line_pt.x, pt.y - line_pt.y);
    // Geometry.hpp:172 — squaredNorm
    let l2 = line_dir.x * line_dir.x + line_dir.y * line_dir.y;
    // Geometry.hpp:173
    let t = if l2 == 0. { 0. } else { (v.x * line_dir.x + v.y * line_dir.y) / l2 };
    // Geometry.hpp:174
    Vec2d::new(line_pt.x + line_dir.x * t, line_pt.y + line_dir.y * t)
}

// Geometry.hpp:293
/// Geometry.hpp:293 `rad2deg`
#[inline]
pub fn rad2deg(angle: f64) -> f64 {
    180.0 * angle / std::f64::consts::PI
}

// Geometry.hpp:295
/// Geometry.hpp:295 `deg2rad`
#[inline]
pub fn deg2rad(angle: f64) -> f64 {
    std::f64::consts::PI * angle / 180.0
}

// Geometry.hpp:296-309
/// Geometry.hpp:296-309 `angle_to_0_2PI`
#[inline]
pub fn angle_to_0_2pi(mut angle: f64) -> f64 {
    // Geometry.hpp:298
    const TWO_PI: f64 = 2.0 * std::f64::consts::PI;
    // Geometry.hpp:299-302
    while angle < 0.0 {
        angle += TWO_PI;
    }
    // Geometry.hpp:303-306
    while TWO_PI < angle {
        angle -= TWO_PI;
    }
    // Geometry.hpp:308
    angle
}

// Geometry.hpp:311-319
/// Geometry.hpp:311-319 `to_range_pi_pi`
#[inline]
pub fn to_range_pi_pi(angle: &mut f64) {
    let pi = std::f64::consts::PI;
    // Geometry.hpp:314
    if *angle > pi || *angle <= -pi {
        // Geometry.hpp:315
        let count = (*angle / (2.0 * pi)).round() as i32;
        // Geometry.hpp:316
        *angle -= count as f64 * 2.0 * pi;
        // Geometry.hpp:317
        debug_assert!(*angle <= pi && *angle > -pi);
    }
}

// Geometry.hpp:493-499
// Is the angle close to a multiple of 90 degrees?
/// Geometry.hpp:493-499 `is_rotation_ninety_degrees(double)`
#[inline]
pub fn is_rotation_ninety_degrees_angle(mut a: f64) -> bool {
    let pi = std::f64::consts::PI;
    // Geometry.hpp:495
    a = a.abs() % (0.5 * pi);
    // Geometry.hpp:496-497
    if a > 0.25 * pi {
        a = 0.5 * pi - a;
    }
    // Geometry.hpp:498
    a < 0.001
}

// Geometry.hpp:501-505
// Is the angle close to a multiple of 90 degrees?
/// Geometry.hpp:501-505 `is_rotation_ninety_degrees(const Vec3d&)`
#[inline]
pub fn is_rotation_ninety_degrees(rotation: &Vec3d) -> bool {
    // Geometry.hpp:504
    is_rotation_ninety_degrees_angle(rotation.x)
        && is_rotation_ninety_degrees_angle(rotation.y)
        && is_rotation_ninety_degrees_angle(rotation.z)
}

// ===========================================================================
// Geometry.cpp free functions
// ===========================================================================

// Geometry.cpp:43-51
// template<class T>
// bool contains(const std::vector<T> &vector, const Point &point)
/// Geometry.cpp:43-51 `contains` (instantiated for `ExPolygons`, Geometry.cpp:51)
pub fn contains(vector: &ExPolygons, point: &Point) -> bool {
    // Geometry.cpp:46-48
    // it->contains(point) — ExPolygon::contains(const Point&, bool border_result = true)
    for it in vector.iter() {
        if it.contains(point, true) {
            return true;
        }
    }
    // Geometry.cpp:49
    false
}

// Geometry.cpp:60-71
/// Geometry.cpp:60-71 `simplify_polygons`
///
/// NOTE: the final `Slic3r::simplify_polygons(pp)` call (Geometry.cpp:70) is the
/// Clipper-based `ClipperUtils::simplify_polygons` which performs a NonZero
/// union to remove self-intersections. That symbol lives in `ClipperUtils.cpp`
/// and is not yet ported, so it is threaded in via `clipper_simplify`.
pub fn simplify_polygons<F>(polygons: &Polygons, tolerance: f64, clipper_simplify: F) -> Polygons
where
    F: FnOnce(&Polygons) -> Polygons,
{
    // Geometry.cpp:62
    let mut pp: Polygons = Vec::new();
    // Geometry.cpp:63-69
    for it in polygons.iter() {
        // Geometry.cpp:64
        let mut p: Polygon = it.clone();
        // Geometry.cpp:65 — p.points.push_back(p.points.front());
        let front = p.points[0];
        p.points.push(front);
        // Geometry.cpp:66 — p.points = MultiPoint::_douglas_peucker(p.points, tolerance);
        p.points = crate::geometry::simplify::douglas_peucker(&p.points, tolerance);
        // Geometry.cpp:67 — p.points.pop_back();
        p.points.pop();
        // Geometry.cpp:68
        pp.push(p);
    }
    // Geometry.cpp:70 — *retval = Slic3r::simplify_polygons(pp);
    clipper_simplify(&pp)
}

// Geometry.cpp:147-158 — ArrangeItem / ArrangeItemIndex (the active #else branch)
/// Geometry.cpp:147-152 `class ArrangeItem`
// `pos` mirrors the C++ struct member (Geometry.cpp:149); it is assigned but the
// active arrange() algorithm only reads `index_x`/`index_y`/`dist`, exactly as
// in C++.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy)]
struct ArrangeItem {
    // Geometry.cpp:149 — Vec2d pos = Vec2d::Zero();
    pos: crate::geometry::PointF,
    // Geometry.cpp:150 — size_t index_x, index_y;
    index_x: usize,
    index_y: usize,
    // Geometry.cpp:151 — coordf_t dist;
    dist: f64,
}

/// Geometry.cpp:153-158 `class ArrangeItemIndex`
#[derive(Debug, Clone, Copy)]
struct ArrangeItemIndex {
    // Geometry.cpp:155 — coordf_t index;
    index: f64,
    // Geometry.cpp:156 — ArrangeItem item;
    item: ArrangeItem,
}

// Geometry.cpp:160-282
// bool arrange(size_t total_parts, const Vec2d &part_size, coordf_t dist, const BoundingBoxf* bb, Pointfs &positions)
/// Geometry.cpp:160-282 `arrange` (active `#else` branch, Geometry.cpp:146-283)
pub fn arrange(
    total_parts: usize,
    part_size: &crate::geometry::PointF,
    dist: f64,
    bb: Option<&crate::bounding_box::BoundingBoxf>,
    positions: &mut Vec<crate::geometry::PointF>,
) -> bool {
    use crate::bounding_box::BoundingBoxf;
    use crate::geometry::linint; // Geometry.cpp:73 `linint` lives in geometry/mod.rs
    use crate::geometry::PointF;

    // Geometry.cpp:163
    positions.clear();

    // Geometry.cpp:165
    let mut part = *part_size;

    // use actual part size (the largest) plus separation distance (half on each side) in spacing algorithm
    // Geometry.cpp:168-169
    part.x += dist;
    part.y += dist;

    // Geometry.cpp:171-178
    let mut area = PointF::new(0.0, 0.0);
    if let Some(bb) = bb {
        if bb.defined {
            area = bb.size();
        } else {
            area.x = part.x * total_parts as f64;
            area.y = part.y * total_parts as f64;
        }
    } else {
        // bogus area size, large enough not to trigger the error below
        area.x = part.x * total_parts as f64;
        area.y = part.y * total_parts as f64;
    }

    // this is how many cells we have available into which to put parts
    // Geometry.cpp:181-182
    let cellw = ((area.x + dist) / part.x).floor() as usize;
    let cellh = ((area.y + dist) / part.y).floor() as usize;
    // Geometry.cpp:183-184
    if total_parts > cellw * cellh {
        return false;
    }

    // total space used by cells
    // Geometry.cpp:187
    let cells = PointF::new(cellw as f64 * part.x, cellh as f64 * part.y);

    // bounding box of total space used by cells
    // Geometry.cpp:190-192
    let mut cells_bb = BoundingBoxf::new();
    cells_bb.merge_point(PointF::new(0.0, 0.0)); // min
    cells_bb.merge_point(cells); // max

    // center bounding box to area
    // Geometry.cpp:195-198
    cells_bb.translate((area.x - cells.x) / 2.0, (area.y - cells.y) / 2.0);

    // list of cells, sorted by distance from center
    // Geometry.cpp:201
    let mut cellsorder: Vec<ArrangeItemIndex> = Vec::new();

    // work out distance for all cells, sort into list
    // Geometry.cpp:204-205
    for i in 0..=cellw - 1 {
        for j in 0..=cellh - 1 {
            // Geometry.cpp:206-207
            let cx = linint(i as f64 + 0.5, 0.0, cellw as f64, cells_bb.min.x, cells_bb.max.x);
            let cy = linint(j as f64 + 0.5, 0.0, cellh as f64, cells_bb.min.y, cells_bb.max.y);

            // Geometry.cpp:209-210
            let xd = ((area.x / 2.0) - cx).abs();
            let yd = ((area.y / 2.0) - cy).abs();

            // Geometry.cpp:212-217
            let c = ArrangeItem {
                pos: PointF::new(cx, cy),
                index_x: i,
                index_y: j,
                // `xd * xd + yd * yd - fabs(...)`: clang contracts the first product, fma(xd, xd, yd * yd)
                dist: xd.mul_add(xd, yd * yd) - ((cellw / 2) as f64 - (i as f64 + 0.5)).abs(),
            };

            // binary insertion sort
            // Geometry.cpp:220-238
            {
                let index = c.dist;
                let mut low = 0usize;
                let mut high = cellsorder.len();
                let mut inserted = false;
                while low < high {
                    // Geometry.cpp:225 — (low + ((high - low) / 2)) | 0
                    let mid = low + ((high - low) / 2);
                    let midval = cellsorder[mid].index;

                    if midval < index {
                        low = mid + 1;
                    } else if midval > index {
                        high = mid;
                    } else {
                        cellsorder.insert(mid, ArrangeItemIndex { index, item: c });
                        inserted = true;
                        break;
                    }
                }
                if !inserted {
                    // Geometry.cpp:237
                    cellsorder.insert(low, ArrangeItemIndex { index, item: c });
                }
            }
            // Geometry.cpp:239 ENDSORT: ;
        }
    }

    // the extents of cells actually used by objects
    // Geometry.cpp:244-247
    let mut lx = 0.0f64;
    let mut ty = 0.0f64;
    let mut rx = 0.0f64;
    let mut by = 0.0f64;

    // now find cells actually used by objects, map out the extents so we can position correctly
    // Geometry.cpp:250-263
    for i in 1..=total_parts {
        let c = cellsorder[i - 1];
        let cx = c.item.index_x as f64;
        let cy = c.item.index_y as f64;
        if i == 1 {
            lx = cx;
            rx = cx;
            ty = cy;
            by = cy;
        } else {
            if cx > rx {
                rx = cx;
            }
            if cx < lx {
                lx = cx;
            }
            if cy > by {
                by = cy;
            }
            if cy < ty {
                ty = cy;
            }
        }
    }
    let _ = (rx, by);

    // now we actually place objects into cells, positioned such that the left and bottom borders are at 0
    // Geometry.cpp:265-272
    for _i in 1..=total_parts {
        let c = cellsorder[0];
        cellsorder.remove(0);
        let cx = c.item.index_x as f64 - lx;
        let cy = c.item.index_y as f64 - ty;

        positions.push(PointF::new(cx * part.x, cy * part.y));
    }

    // Geometry.cpp:274-279
    if let Some(bb) = bb {
        if bb.defined {
            for p in positions.iter_mut() {
                p.x += bb.min.x;
                p.y += bb.min.y;
            }
        }
    }

    // Geometry.cpp:281
    true
}

// ===========================================================================
// Transform assembly / extraction (Geometry.cpp:308-440)
// ===========================================================================
//
// Eigen's `Transform3d` is `Eigen::Transform<double, 3, Affine>`, stored as a
// homogeneous 4x4 matrix. We model it as `nalgebra::Matrix4<f64>`. Eigen's
// fluent mutators (`translate`, `rotate`, `scale`) *post-multiply* the current
// matrix (apply the new transform in the current local frame); the helpers
// below reproduce that exactly.

/// Eigen `Transform3d` == homogeneous affine 4x4 matrix.
pub type Transform3d = Matrix4<f64>;

#[inline]
fn make_translation(t: &Vec3d) -> Matrix4<f64> {
    let mut m = Matrix4::<f64>::identity();
    m[(0, 3)] = t.x;
    m[(1, 3)] = t.y;
    m[(2, 3)] = t.z;
    m
}

#[inline]
fn make_rotation4(r: &Matrix3<f64>) -> Matrix4<f64> {
    let mut m = Matrix4::<f64>::identity();
    m.fixed_view_mut::<3, 3>(0, 0).copy_from(r);
    m
}

#[inline]
fn make_scaling(s: &Vec3d) -> Matrix4<f64> {
    let mut m = Matrix4::<f64>::identity();
    m[(0, 0)] = s.x;
    m[(1, 1)] = s.y;
    m[(2, 2)] = s.z;
    m
}

// Eigen's AngleAxisd(angle, unit_axis) -> rotation matrix.
#[inline]
fn angle_axis_matrix(angle: f64, axis: &Vec3d) -> Matrix3<f64> {
    UnitQuaternion::from_axis_angle(&nalgebra::Unit::new_normalize(*axis), angle).to_rotation_matrix().into_inner()
}

#[inline]
fn unit_x() -> Vec3d {
    Vec3d::new(1.0, 0.0, 0.0)
}
#[inline]
fn unit_y() -> Vec3d {
    Vec3d::new(0.0, 1.0, 0.0)
}
#[inline]
fn unit_z() -> Vec3d {
    Vec3d::new(0.0, 0.0, 1.0)
}

// Geometry.cpp:308-314
/// Geometry.cpp:308-314 `assemble_transform(Transform3d&, ...)` (mutating form)
pub fn assemble_transform_into(
    transform: &mut Transform3d,
    translation: &Vec3d,
    rotation: &Vec3d,
    scale: &Vec3d,
    mirror: &Vec3d,
) {
    if transformation_eigen() {
        // Geometry.cpp:310-313
        *transform = eigen::identity();
        eigen::translate(transform, translation);
        eigen::rotate(transform, &eigen::zyx_quaternion(rotation).to_rotation_matrix());
        eigen::scale(transform, &scale.component_mul(mirror));
        return;
    }
    // Geometry.cpp:310
    *transform = Transform3d::identity();
    // Geometry.cpp:311 — transform.translate(translation);
    *transform *= make_translation(translation);
    // Geometry.cpp:312 — transform.rotate(AngleAxisd(z,UnitZ) * AngleAxisd(y,UnitY) * AngleAxisd(x,UnitX));
    let rot = angle_axis_matrix(rotation.z, &unit_z())
        * angle_axis_matrix(rotation.y, &unit_y())
        * angle_axis_matrix(rotation.x, &unit_x());
    *transform *= make_rotation4(&rot);
    // Geometry.cpp:313 — transform.scale(scale.cwiseProduct(mirror));
    *transform *= make_scaling(&scale.component_mul(mirror));
}

// Geometry.cpp:316-321
/// Geometry.cpp:316-321 `assemble_transform(...)` (returning form)
pub fn assemble_transform(
    translation: &Vec3d,
    rotation: &Vec3d,
    scale: &Vec3d,
    mirror: &Vec3d,
) -> Transform3d {
    // Geometry.cpp:318
    let mut transform = Transform3d::identity();
    // Geometry.cpp:319
    assemble_transform_into(&mut transform, translation, rotation, scale, mirror);
    // Geometry.cpp:320
    transform
}

// Geometry.cpp:323-331
// The extracted "rotation" is a triplet of numbers such that Geometry::rotation_transform
// returns the original transform. Because of the chosen order of rotations, the triplet
// is not equivalent to Euler angles in the usual sense.
/// Geometry.cpp:323-331 `extract_euler_angles(const Matrix3d&)`
pub fn extract_euler_angles_from_matrix(rotation_matrix: &Matrix3<f64>) -> Vec3d {
    if transformation_eigen() {
        // Geometry.cpp:328-330
        let angles = eigen::euler_angles(rotation_matrix, 2, 1, 0);
        return Vec3d::new(angles.z, angles.y, angles.x);
    }
    // Geometry.cpp:328 — rotation_matrix.eulerAngles(2, 1, 0)
    let angles = euler_angles_zyx(rotation_matrix);
    // Geometry.cpp:329 — std::swap(angles(0), angles(2));
    // Geometry.cpp:330
    Vec3d::new(angles.z, angles.y, angles.x)
}

// Reproduces Eigen's `Matrix3::eulerAngles(2, 1, 0)` ordering. Eigen returns
// (a0, a1, a2) such that m == AngleAxis(a0,UnitZ) * AngleAxis(a1,UnitY) *
// AngleAxis(a2,UnitX). nalgebra's `Rotation3::euler_angles()` returns
// (roll, pitch, yaw) == (x, y, z) for the *same* composition
// R = Rz(yaw) * Ry(pitch) * Rx(roll), i.e. it equals Eigen's eulerAngles(2,1,0)
// already swapped (a0<->a2). We therefore swap back here so that this helper
// returns the *unswapped* Eigen result (matches C++ `eulerAngles(2, 1, 0)`).
fn euler_angles_zyx(m: &Matrix3<f64>) -> Vec3d {
    let rot = nalgebra::Rotation3::from_matrix_unchecked(*m);
    let (x, y, z) = rot.euler_angles();
    // nalgebra returns (x, y, z); Eigen eulerAngles(2,1,0) is (z, y, x).
    Vec3d::new(z, y, x)
}

// Geometry.cpp:333-335
/// Geometry.cpp:333-335 `extract_rotation(const Transform3d&)`
pub fn extract_rotation(transform: &Transform3d) -> Vec3d {
    // Geometry.cpp:334
    extract_euler_angles(transform)
}

// Geometry.cpp:337-346
// use only the non-translational part of the transform
/// Geometry.cpp:337-346 `extract_euler_angles(const Transform3d&)`
pub fn extract_euler_angles(transform: &Transform3d) -> Vec3d {
    // Geometry.cpp:340 — m = transform.matrix().block(0, 0, 3, 3);
    let mut m: Matrix3<f64> = transform.fixed_view::<3, 3>(0, 0).into();
    if transformation_eigen() {
        // Geometry.cpp:342-344 — m.col(k).normalize()
        for col in 0..3 {
            let c = eigen::normalized3(&Vec3d::new(m[(0, col)], m[(1, col)], m[(2, col)]));
            m[(0, col)] = c.x;
            m[(1, col)] = c.y;
            m[(2, col)] = c.z;
        }
        // Geometry.cpp:345
        return extract_euler_angles_from_matrix(&m);
    }
    // Geometry.cpp:342-344 — remove scale (normalize columns)
    for col in 0..3 {
        let mut c = m.column_mut(col);
        let n = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
        if n != 0.0 {
            c[0] /= n;
            c[1] /= n;
            c[2] /= n;
        }
    }
    // Geometry.cpp:345
    extract_euler_angles_from_matrix(&m)
}

// Geometry.cpp:348-354
// static Transform3d extract_rotation_matrix(const Transform3d &trafo)
/// Geometry.cpp:348-354 `extract_rotation_matrix`
pub fn extract_rotation_matrix(trafo: &Transform3d) -> Transform3d {
    // Geometry.cpp:350-352 — trafo.computeRotationScaling(&rotation, &scale);
    let (rotation, _scale) = compute_rotation_scaling(trafo);
    // Geometry.cpp:353
    if transformation_eigen() {
        return eigen::transform_from_linear(&rotation);
    }
    make_rotation4(&rotation)
}

// Geometry.cpp:356-362
/// Geometry.cpp:356-362 `extract_rotation_scale`
pub fn extract_rotation_scale(trafo: &Transform3d) -> (Transform3d, Transform3d) {
    // Geometry.cpp:358-360
    let (rotation, scale) = compute_rotation_scaling(trafo);
    // Geometry.cpp:361
    if transformation_eigen() {
        return (eigen::transform_from_linear(&rotation), eigen::transform_from_linear(&scale));
    }
    (make_rotation4(&rotation), make_rotation4(&scale))
}

// Geometry.cpp:364-370
/// Geometry.cpp:364-370 `extract_scale`
pub fn extract_scale(trafo: &Transform3d) -> Transform3d {
    // Geometry.cpp:366-368
    let (_rotation, scale) = compute_rotation_scaling(trafo);
    // Geometry.cpp:369
    if transformation_eigen() {
        return eigen::transform_from_linear(&scale);
    }
    make_rotation4(&scale)
}

// Eigen's `Transform::computeRotationScaling(&R, &S)`: polar decomposition of
// the linear (3x3) part M = R * S, where R is a rotation (det >= 0) and S is a
// symmetric (possibly negative-definite) scaling matrix. Implemented via SVD:
// M = U Σ Vᵀ; R = U Vᵀ (with a sign correction so det(R) > 0); S = V Σ' Vᵀ where
// Σ' absorbs the sign correction.
fn compute_rotation_scaling(trafo: &Transform3d) -> (Matrix3<f64>, Matrix3<f64>) {
    let m: Matrix3<f64> = trafo.fixed_view::<3, 3>(0, 0).into();
    if transformation_eigen() {
        return eigen::compute_rotation_scaling(&m);
    }
    let svd = m.svd(true, true);
    let u = svd.u.unwrap();
    let v_t = svd.v_t.unwrap();
    let mut sing = svd.singular_values;
    // Eigen flips the sign of the smallest singular value and the corresponding
    // column of U so that det(R) == +1 (rotation, no reflection).
    let mut u_corr = u;
    let det = (u * v_t).determinant();
    if det < 0.0 {
        let last = 2usize;
        for r in 0..3 {
            u_corr[(r, last)] = -u_corr[(r, last)];
        }
        sing[last] = -sing[last];
    }
    let rotation = u_corr * v_t;
    let v = v_t.transpose();
    let scale = v * Matrix3::from_diagonal(&sing) * v_t;
    (rotation, scale)
}

// Geometry.cpp:374-396
// static bool contains_skew(const Transform3d &trafo)
/// Geometry.cpp:374-396 `contains_skew`
pub fn contains_skew(trafo: &Transform3d) -> bool {
    // Geometry.cpp:376-378
    let (_rotation, scale) = compute_rotation_scaling(trafo);

    let eigen_arm = transformation_eigen();
    // Geometry.cpp:380 — if (scale.isDiagonal()) return false;
    if if eigen_arm { eigen::is_diagonal3(&scale) } else { is_diagonal(&scale) } {
        return false;
    }

    // Geometry.cpp:382 — if (scale.determinant() >= 0.0) return true;
    if (if eigen_arm { eigen::determinant3(&scale) } else { scale.determinant() }) >= 0.0 {
        return true;
    }

    // the matrix contains mirror
    // Geometry.cpp:385 — ratio = scale.cwiseQuotient(trafo.matrix().block<3,3>(0,0));
    let linear: Matrix3<f64> = trafo.fixed_view::<3, 3>(0, 0).into();
    let mut ratio = Matrix3::<f64>::zeros();
    for r in 0..3 {
        for c in 0..3 {
            ratio[(r, c)] = scale[(r, c)] / linear[(r, c)];
        }
    }

    // Geometry.cpp:387-389
    let check_skew = |i: usize, j: usize, skew: &mut bool| {
        if !ratio[(i, j)].is_nan() && !ratio[(j, i)].is_nan() {
            *skew |= (ratio[(i, j)] * ratio[(j, i)] - 1.0).abs() > EPSILON;
        }
    };

    // Geometry.cpp:391-395
    let mut has_skew = false;
    check_skew(0, 1, &mut has_skew);
    check_skew(0, 2, &mut has_skew);
    check_skew(1, 2, &mut has_skew);
    has_skew
}

// Eigen `Matrix3::isDiagonal()` with the default precision.
fn is_diagonal(m: &Matrix3<f64>) -> bool {
    // Eigen's isDiagonal compares off-diagonals against prec * maxDiagAbs.
    let prec = f64::EPSILON;
    let mut max_diag = 0.0_f64;
    for i in 0..3 {
        max_diag = max_diag.max(m[(i, i)].abs());
    }
    for r in 0..3 {
        for c in 0..3 {
            if r != c && m[(r, c)].abs() > prec * max_diag {
                return false;
            }
        }
    }
    true
}

// Geometry.cpp:398-406
// get rotation from two vectors.
/// Geometry.cpp:398-406 `rotation_from_two_vectors`
pub fn rotation_from_two_vectors(
    from: Vec3d,
    to: Vec3d,
    rotation_axis: &mut Vec3d,
    phi: &mut f64,
    rotation_matrix: Option<&mut Matrix3<f64>>,
) {
    if transformation_eigen() {
        // Geometry.cpp:399
        let m = eigen::Quaterniond::set_from_two_vectors(&from, &to).to_rotation_matrix();
        // Geometry.cpp:400
        let aa = eigen::AngleAxisd::from_rotation_matrix(&m);
        // Geometry.cpp:401-402
        *rotation_axis = aa.axis;
        *phi = aa.angle;
        // Geometry.cpp:403-404
        if let Some(rm) = rotation_matrix {
            *rm = m;
        }
        return;
    }
    // Geometry.cpp:400 — Quaterniond().setFromTwoVectors(from, to).toRotationMatrix();
    let quat = UnitQuaternion::rotation_between(&from, &to)
        .unwrap_or_else(UnitQuaternion::identity);
    let m: Matrix3<f64> = quat.to_rotation_matrix().into_inner();
    // Geometry.cpp:401 — AngleAxisd aa(m);
    let rot = nalgebra::Rotation3::from_matrix_unchecked(m);
    let (axis, angle) = match rot.axis_angle() {
        Some((axis, angle)) => (axis.into_inner(), angle),
        None => (Vec3d::new(1.0, 0.0, 0.0), 0.0),
    };
    // Geometry.cpp:402
    *rotation_axis = axis;
    // Geometry.cpp:403
    *phi = angle;
    // Geometry.cpp:404-405
    if let Some(rm) = rotation_matrix {
        *rm = m;
    }
}

// Geometry.cpp:408-413
/// Geometry.cpp:408-413 `translation_transform`
pub fn translation_transform(translation: &Vec3d) -> Transform3d {
    if transformation_eigen() {
        // Geometry.cpp:410-412
        let mut transform = eigen::identity();
        eigen::translate(&mut transform, translation);
        return transform;
    }
    // Geometry.cpp:410
    let mut transform = Transform3d::identity();
    // Geometry.cpp:411 — transform.translate(translation);
    transform *= make_translation(translation);
    // Geometry.cpp:412
    transform
}

// Geometry.cpp:415-420
/// Geometry.cpp:415-420 `rotation_transform`
pub fn rotation_transform(rotation: &Vec3d) -> Transform3d {
    if transformation_eigen() {
        // Geometry.cpp:417-419
        let mut transform = eigen::identity();
        eigen::rotate(&mut transform, &eigen::zyx_quaternion(rotation).to_rotation_matrix());
        return transform;
    }
    // Geometry.cpp:417
    let mut transform = Transform3d::identity();
    // Geometry.cpp:418 — transform.rotate(AngleAxisd(z,UnitZ)*AngleAxisd(y,UnitY)*AngleAxisd(x,UnitX));
    let rot = angle_axis_matrix(rotation.z, &unit_z())
        * angle_axis_matrix(rotation.y, &unit_y())
        * angle_axis_matrix(rotation.x, &unit_x());
    transform *= make_rotation4(&rot);
    // Geometry.cpp:419
    transform
}

// Geometry.cpp:422-424
/// Geometry.cpp:422-424 `scale_transform(Transform3d&, double)`
pub fn scale_transform_uniform_into(transform: &mut Transform3d, scale: f64) {
    // Geometry.cpp:423 — scale_transform(transform, scale * Vec3d::Ones());
    scale_transform_into(transform, &Vec3d::new(scale, scale, scale));
}

// Geometry.cpp:426-430
/// Geometry.cpp:426-430 `scale_transform(Transform3d&, const Vec3d&)`
pub fn scale_transform_into(transform: &mut Transform3d, scale: &Vec3d) {
    if transformation_eigen() {
        // Geometry.cpp:428-429
        *transform = eigen::identity();
        eigen::scale(transform, scale);
        return;
    }
    // Geometry.cpp:428
    *transform = Transform3d::identity();
    // Geometry.cpp:429 — transform.scale(scale);
    *transform *= make_scaling(scale);
}

// Geometry.cpp:431-433
/// Geometry.cpp:431-433 `scale_transform(double)`
pub fn scale_transform_uniform(scale: f64) -> Transform3d {
    // Geometry.cpp:432 — scale_transform(scale * Vec3d::Ones());
    scale_transform(&Vec3d::new(scale, scale, scale))
}

// Geometry.cpp:435-440
/// Geometry.cpp:435-440 `scale_transform(const Vec3d&)`
pub fn scale_transform(scale: &Vec3d) -> Transform3d {
    // Geometry.cpp:437
    let mut transform = Transform3d::identity();
    // Geometry.cpp:438
    scale_transform_into(&mut transform, scale);
    // Geometry.cpp:439
    transform
}

// The overloads of Geometry.hpp:337-374 under their C++ names, by argument type (the free functions above
// carry suffixes where Rust cannot overload).

/// Geometry.hpp:337 `void assemble_transform(Transform3d& transform, ...)` as a method of the transform.
pub trait AssembleTransformInPlace {
    fn assemble_transform(&mut self, translation: &Vec3d, rotation: &Vec3d, scale: &Vec3d, mirror: &Vec3d);
}
impl AssembleTransformInPlace for Transform3d {
    /// Geometry.cpp:308-314 (see [`assemble_transform_into`]).
    fn assemble_transform(&mut self, translation: &Vec3d, rotation: &Vec3d, scale: &Vec3d, mirror: &Vec3d) {
        assemble_transform_into(self, translation, rotation, scale, mirror)
    }
}

/// Geometry.hpp:350 `extract_euler_angles(const Matrix3d&)` and 354 `(const Transform3d&)`.
pub trait ExtractEulerAngles {
    fn extract_euler_angles(&self) -> Vec3d;
}
impl ExtractEulerAngles for Matrix3<f64> {
    /// Geometry.cpp:323-331 (see [`extract_euler_angles_from_matrix`]).
    fn extract_euler_angles(&self) -> Vec3d {
        extract_euler_angles_from_matrix(self)
    }
}
impl ExtractEulerAngles for Transform3d {
    /// Geometry.cpp:337-346 (see [`extract_euler_angles`]).
    fn extract_euler_angles(&self) -> Vec3d {
        extract_euler_angles(self)
    }
}

/// Geometry.hpp:370-371 `void scale_transform(Transform3d &transform, double scale)` and
/// `(Transform3d &transform, const Vec3d &scale)` as methods of the transform.
pub trait ScaleTransformInPlace<S> {
    fn scale_transform(&mut self, scale: S);
}
impl ScaleTransformInPlace<f64> for Transform3d {
    /// Geometry.cpp:422-424 (see [`scale_transform_uniform_into`]).
    fn scale_transform(&mut self, scale: f64) {
        scale_transform_uniform_into(self, scale)
    }
}
impl ScaleTransformInPlace<&Vec3d> for Transform3d {
    /// Geometry.cpp:426-430 (see [`scale_transform_into`]).
    fn scale_transform(&mut self, scale: &Vec3d) {
        scale_transform_into(self, scale)
    }
}

/// Geometry.hpp:373-374 `Transform3d scale_transform(double scale)` and `(const Vec3d &scale)`.
pub trait ScaleTransformArg {
    fn scale_transform(&self) -> Transform3d;
}
impl ScaleTransformArg for f64 {
    /// Geometry.cpp:431-433 (see [`scale_transform_uniform`]).
    fn scale_transform(&self) -> Transform3d {
        scale_transform_uniform(*self)
    }
}
impl ScaleTransformArg for Vec3d {
    /// Geometry.cpp:435-440 (see [`scale_transform`]).
    fn scale_transform(&self) -> Transform3d {
        scale_transform(self)
    }
}

// ===========================================================================
// Transformation (Geometry.cpp:442-630, Geometry.hpp:376-461)
// ===========================================================================

/// `Transform3d * Transform3d` on the arm of [`transformation_eigen`].
#[inline]
fn transform_product(a: &Transform3d, b: &Transform3d) -> Transform3d {
    if transformation_eigen() {
        eigen::transform_mul(a, b)
    } else {
        a * b
    }
}

/// Geometry.hpp:23-28 axis indices for `Transformation` accessors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    X = 0,
    Y = 1,
    Z = 2,
}

/// Geometry.hpp:376-461 `class Transformation`
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transformation {
    // Geometry.hpp:378
    m_matrix: Transform3d,
}

impl Default for Transformation {
    fn default() -> Self {
        // Geometry.hpp:378 — Transform3d m_matrix{Transform3d::Identity()};
        Self { m_matrix: Transform3d::identity() }
    }
}

impl Transformation {
    // Geometry.hpp:385
    pub fn new() -> Self {
        Self::default()
    }

    // Geometry.hpp:387 — explicit Transformation(const Transform3d &transform)
    pub fn from_transform(transform: Transform3d) -> Self {
        Self { m_matrix: transform }
    }

    // Geometry.hpp:389 — const Vec3d& get_offset() const
    pub fn get_offset(&self) -> Vec3d {
        Vec3d::new(self.m_matrix[(0, 3)], self.m_matrix[(1, 3)], self.m_matrix[(2, 3)])
    }

    // Geometry.hpp:390 — double get_offset(Axis axis) const
    pub fn get_offset_axis(&self, axis: Axis) -> f64 {
        self.get_offset()[axis as usize]
    }

    // Geometry.cpp:442 — Transform3d Transformation::get_offset_matrix() const
    pub fn get_offset_matrix(&self) -> Transform3d {
        translation_transform(&self.get_offset())
    }

    // Geometry.hpp:394 — void set_offset(const Vec3d &offset)
    pub fn set_offset(&mut self, offset: &Vec3d) {
        self.m_matrix[(0, 3)] = offset.x;
        self.m_matrix[(1, 3)] = offset.y;
        self.m_matrix[(2, 3)] = offset.z;
    }

    // Geometry.hpp:395 — void set_offset(Axis axis, double offset)
    pub fn set_offset_axis(&mut self, axis: Axis, offset: f64) {
        self.m_matrix[(axis as usize, 3)] = offset;
    }

    // Geometry.cpp:444-448 — const Vec3d &Transformation::get_rotation() const
    pub fn get_rotation(&self) -> Vec3d {
        // Geometry.cpp:446
        extract_rotation(&extract_rotation_matrix(&self.m_matrix))
    }

    // Geometry.cpp:450-458 — get_rotation_by_quaternion
    pub fn get_rotation_by_quaternion(&self) -> Vec3d {
        // Geometry.cpp:452
        let rotation_matrix: Matrix3<f64> = self.m_matrix.fixed_view::<3, 3>(0, 0).into();
        if transformation_eigen() {
            // Geometry.cpp:453-454
            let mut quaternion = eigen::Quaterniond::from_rotation_matrix(&rotation_matrix);
            quaternion.normalize();
            // Geometry.cpp:455-456
            let t = eigen::euler_angles(&quaternion.to_rotation_matrix(), 2, 1, 0);
            return Vec3d::new(t.z, t.y, t.x);
        }
        // Geometry.cpp:453-454 — Quaterniond(rotation_matrix); normalize();
        let quaternion = UnitQuaternion::from_matrix(&rotation_matrix);
        // Geometry.cpp:455 — quaternion.matrix().eulerAngles(2, 1, 0);
        let m: Matrix3<f64> = quaternion.to_rotation_matrix().into_inner();
        let mut temp = euler_angles_zyx(&m);
        // Geometry.cpp:456 — std::swap(m_temp_rotation(0), m_temp_rotation(2));
        let tmp = temp.x;
        temp.x = temp.z;
        temp.z = tmp;
        // Geometry.cpp:457
        temp
    }

    // Geometry.hpp:399 — double get_rotation(Axis axis) const
    pub fn get_rotation_axis(&self, axis: Axis) -> f64 {
        self.get_rotation()[axis as usize]
    }

    // Geometry.cpp:460 — Transform3d Transformation::get_rotation_matrix() const
    pub fn get_rotation_matrix(&self) -> Transform3d {
        extract_rotation_matrix(&self.m_matrix)
    }

    // Geometry.cpp:462-467 — void Transformation::set_rotation_matrix(const Transform3d &rot_mat)
    pub fn set_rotation_matrix(&mut self, rot_mat: &Transform3d) {
        // Geometry.cpp:464
        let offset = self.get_offset();
        // Geometry.cpp:465 — m_matrix = rot_mat * extract_scale(m_matrix);
        self.m_matrix = transform_product(rot_mat, &extract_scale(&self.m_matrix));
        // Geometry.cpp:466
        self.set_offset(&offset);
    }

    // Geometry.cpp:469-474 — void Transformation::set_rotation(const Vec3d &rotation)
    pub fn set_rotation(&mut self, rotation: &Vec3d) {
        // Geometry.cpp:471
        let offset = self.get_offset();
        // Geometry.cpp:472 — m_matrix = rotation_transform(rotation) * extract_scale(m_matrix);
        self.m_matrix = transform_product(&rotation_transform(rotation), &extract_scale(&self.m_matrix));
        // Geometry.cpp:473
        self.set_offset(&offset);
    }

    /// Geometry.cpp of OrcaSlicer and Snapmaker Orca `void Transformation::set_rotation(Axis axis, double rotation)`
    pub fn set_rotation_axis(&mut self, axis: Axis, rotation: f64) {
        let mut rotation = angle_to_0_2pi(rotation);
        if (rotation.abs() - 2.0 * std::f64::consts::PI).abs() < crate::libslic3r::EPSILON {
            rotation = 0.0;
        }
        let (curr_rotation, scale) = extract_rotation_scale(&self.m_matrix);
        let mut angles = extract_euler_angles(&curr_rotation);
        angles[axis as usize] = rotation;
        let offset = self.get_offset();
        self.m_matrix = transform_product(&rotation_transform(&angles), &scale);
        self.set_offset(&offset);
    }

    // Geometry.cpp:476-481 — const Vec3d &Transformation::get_scaling_factor() const
    pub fn get_scaling_factor(&self) -> Vec3d {
        // Geometry.cpp:478
        let scale = extract_scale(&self.m_matrix);
        // Geometry.cpp:479
        Vec3d::new(scale[(0, 0)].abs(), scale[(1, 1)].abs(), scale[(2, 2)].abs())
    }

    // Geometry.hpp:407 — double get_scaling_factor(Axis axis) const
    pub fn get_scaling_factor_axis(&self, axis: Axis) -> f64 {
        self.get_scaling_factor()[axis as usize]
    }

    // Geometry.cpp:483-490 — Transform3d Transformation::get_scaling_factor_matrix() const
    pub fn get_scaling_factor_matrix(&self) -> Transform3d {
        // Geometry.cpp:485
        let mut scale = extract_scale(&self.m_matrix);
        // Geometry.cpp:486-488
        scale[(0, 0)] = scale[(0, 0)].abs();
        scale[(1, 1)] = scale[(1, 1)].abs();
        scale[(2, 2)] = scale[(2, 2)].abs();
        // Geometry.cpp:489
        scale
    }

    // Geometry.hpp:411-415 — bool is_scaling_uniform() const
    pub fn is_scaling_uniform(&self) -> bool {
        // Geometry.hpp:413
        let scale = self.get_scaling_factor();
        // Geometry.hpp:414
        (scale.x - scale.y).abs() < 1e-8 && (scale.x - scale.z).abs() < 1e-8
    }

    // Geometry.cpp:492-499 — void Transformation::set_scaling_factor(const Vec3d &scaling_factor)
    pub fn set_scaling_factor(&mut self, scaling_factor: &Vec3d) {
        // Geometry.cpp:494
        debug_assert!(scaling_factor.x > 0.0 && scaling_factor.y > 0.0 && scaling_factor.z > 0.0);
        // Geometry.cpp:496
        let offset = self.get_offset();
        // Geometry.cpp:497 — m_matrix = extract_rotation_matrix(m_matrix) * scale_transform(scaling_factor);
        self.m_matrix = transform_product(&extract_rotation_matrix(&self.m_matrix), &scale_transform(scaling_factor));
        // Geometry.cpp:498
        self.set_offset(&offset);
    }

    // Geometry.cpp:501-511 — void Transformation::set_scaling_factor(Axis axis, double scaling_factor)
    pub fn set_scaling_factor_axis(&mut self, axis: Axis, scaling_factor: f64) {
        // Geometry.cpp:503
        debug_assert!(scaling_factor > 0.0);
        // Geometry.cpp:505
        let (rotation, mut scale) = extract_rotation_scale(&self.m_matrix);
        // Geometry.cpp:506
        scale[(axis as usize, axis as usize)] = scaling_factor;
        // Geometry.cpp:508
        let offset = self.get_offset();
        // Geometry.cpp:509
        self.m_matrix = transform_product(&rotation, &scale);
        // Geometry.cpp:510
        self.set_offset(&offset);
    }

    // Geometry.cpp:513-518 — const Vec3d &Transformation::get_mirror() const
    pub fn get_mirror(&self) -> Vec3d {
        // Geometry.cpp:515
        let scale = extract_scale(&self.m_matrix);
        // Geometry.cpp:516
        Vec3d::new(
            scale[(0, 0)] / scale[(0, 0)].abs(),
            scale[(1, 1)] / scale[(1, 1)].abs(),
            scale[(2, 2)] / scale[(2, 2)].abs(),
        )
    }

    // Geometry.hpp:421 — double get_mirror(Axis axis) const
    pub fn get_mirror_axis(&self, axis: Axis) -> f64 {
        self.get_mirror()[axis as usize]
    }

    // Geometry.cpp:520-527 — Transform3d Transformation::get_mirror_matrix() const
    pub fn get_mirror_matrix(&self) -> Transform3d {
        // Geometry.cpp:522
        let mut scale = extract_scale(&self.m_matrix);
        // Geometry.cpp:523-525
        scale[(0, 0)] /= scale[(0, 0)].abs();
        scale[(1, 1)] /= scale[(1, 1)].abs();
        scale[(2, 2)] /= scale[(2, 2)].abs();
        // Geometry.cpp:526
        scale
    }

    // Geometry.hpp:425 — bool is_left_handed() const
    pub fn is_left_handed(&self) -> bool {
        let linear: Matrix3<f64> = self.m_matrix.fixed_view::<3, 3>(0, 0).into();
        if transformation_eigen() {
            return eigen::determinant3(&linear) < 0.0;
        }
        linear.determinant() < 0.0
    }

    // Geometry.cpp:529-551 — void Transformation::set_mirror(const Vec3d &mirror)
    pub fn set_mirror(&mut self, mirror: &Vec3d) {
        // Geometry.cpp:531
        let mut copy = *mirror;
        // Geometry.cpp:532 — const Vec3d abs_mirror = copy.cwiseAbs();
        let abs_mirror = Vec3d::new(copy.x.abs(), copy.y.abs(), copy.z.abs());
        // Geometry.cpp:533-538
        for i in 0..3 {
            if abs_mirror[i] == 0.0 {
                copy[i] = 1.0;
            } else if abs_mirror[i] != 1.0 {
                copy[i] /= abs_mirror[i];
            }
        }

        // Geometry.cpp:540
        let (rotation, mut scale) = extract_rotation_scale(&self.m_matrix);
        // Geometry.cpp:541 — const Vec3d curr_scales = {scale(0,0), scale(1,1), scale(2,2)};
        let curr_scales = Vec3d::new(scale[(0, 0)], scale[(1, 1)], scale[(2, 2)]);
        // Geometry.cpp:542 — const Vec3d signs = curr_scales.cwiseProduct(copy);
        let signs = curr_scales.component_mul(&copy);

        // Geometry.cpp:544-546
        if signs[0] < 0.0 {
            scale[(0, 0)] = -scale[(0, 0)];
        }
        if signs[1] < 0.0 {
            scale[(1, 1)] = -scale[(1, 1)];
        }
        if signs[2] < 0.0 {
            scale[(2, 2)] = -scale[(2, 2)];
        }

        // Geometry.cpp:548
        let offset = self.get_offset();
        // Geometry.cpp:549
        self.m_matrix = transform_product(&rotation, &scale);
        // Geometry.cpp:550
        self.set_offset(&offset);
    }

    // Geometry.cpp:553-570 — void Transformation::set_mirror(Axis axis, double mirror)
    pub fn set_mirror_axis(&mut self, axis: Axis, mut mirror: f64) {
        // Geometry.cpp:555
        let abs_mirror = mirror.abs();
        // Geometry.cpp:556-559
        if abs_mirror == 0.0 {
            mirror = 1.0;
        } else if abs_mirror != 1.0 {
            mirror /= abs_mirror;
        }

        // Geometry.cpp:561
        let (rotation, mut scale) = extract_rotation_scale(&self.m_matrix);
        // Geometry.cpp:562
        let curr_scale = scale[(axis as usize, axis as usize)];
        // Geometry.cpp:563
        let sign = curr_scale * mirror;

        // Geometry.cpp:565
        if sign < 0.0 {
            scale[(axis as usize, axis as usize)] = -scale[(axis as usize, axis as usize)];
        }

        // Geometry.cpp:567
        let offset = self.get_offset();
        // Geometry.cpp:568
        self.m_matrix = transform_product(&rotation, &scale);
        // Geometry.cpp:569
        self.set_offset(&offset);
    }

    // Geometry.cpp:572 — bool Transformation::has_skew() const
    pub fn has_skew(&self) -> bool {
        contains_skew(&self.m_matrix)
    }

    // Geometry.cpp:574 — void Transformation::reset()
    pub fn reset(&mut self) {
        self.m_matrix = Transform3d::identity();
    }

    // Geometry.hpp:433 — void reset_offset()
    pub fn reset_offset(&mut self) {
        self.set_offset(&Vec3d::new(0.0, 0.0, 0.0));
    }

    // Geometry.cpp:576-580 — void Transformation::reset_rotation()
    pub fn reset_rotation(&mut self) {
        // Geometry.cpp:578
        let svd = TransformationSVD::from_transformation(self);
        if transformation_eigen() {
            // Geometry.cpp:579
            // `Transform3d(svd.v * svd.s * svd.v.transpose())`: `v * s` into a temporary, then the
            // product assigned to the linear part through a row-major temporary
            let vsv = eigen::mat3_mul_coeff(&eigen::mat3_mul(&svd.v, &svd.s), &svd.v.transpose());
            self.m_matrix = eigen::transform_mul_diag(
                &eigen::transform_mul(&self.get_offset_matrix(), &eigen::transform_from_linear(&vsv)),
                &svd.mirror_diagonal(),
            );
            return;
        }
        // Geometry.cpp:579 — m_matrix = get_offset_matrix() * Transform3d(svd.v * svd.s * svd.v.transpose()) * svd.mirror_matrix();
        self.m_matrix = self.get_offset_matrix()
            * make_rotation4(&(svd.v * svd.s * svd.v.transpose()))
            * svd.mirror_matrix();
    }

    // Geometry.cpp:582-586 — void Transformation::reset_scaling_factor()
    pub fn reset_scaling_factor(&mut self) {
        // Geometry.cpp:584
        let svd = TransformationSVD::from_transformation(self);
        if transformation_eigen() {
            // Geometry.cpp:585
            let ou = eigen::transform_mul(&self.get_offset_matrix(), &eigen::transform_from_linear(&svd.u));
            let ouv = eigen::transform_mul(&ou, &eigen::transform_from_linear(&svd.v.transpose()));
            self.m_matrix = eigen::transform_mul_diag(&ouv, &svd.mirror_diagonal());
            return;
        }
        // Geometry.cpp:585 — m_matrix = get_offset_matrix() * Transform3d(svd.u) * Transform3d(svd.v.transpose()) * svd.mirror_matrix();
        self.m_matrix = self.get_offset_matrix()
            * make_rotation4(&svd.u)
            * make_rotation4(&svd.v.transpose())
            * svd.mirror_matrix();
    }

    // Geometry.hpp:436 — void reset_mirror()
    pub fn reset_mirror(&mut self) {
        self.set_mirror(&Vec3d::new(1.0, 1.0, 1.0));
    }

    // Geometry.cpp:588-596 — void Transformation::reset_skew()
    pub fn reset_skew(&mut self) {
        // Geometry.cpp:590-592
        let new_scale_factor = |s: &Matrix3<f64>| -> f64 {
            (s[(0, 0)] * s[(1, 1)] * s[(2, 2)]).powf(1.0 / 3.0) // scale average
        };

        // Geometry.cpp:594
        let svd = TransformationSVD::from_transformation(self);
        if transformation_eigen() {
            // Geometry.cpp:595
            let ou = eigen::transform_mul(&self.get_offset_matrix(), &eigen::transform_from_linear(&svd.u));
            let ous = eigen::transform_mul(&ou, &scale_transform_uniform(new_scale_factor(&svd.s)));
            let ousv = eigen::transform_mul(&ous, &eigen::transform_from_linear(&svd.v.transpose()));
            self.m_matrix = eigen::transform_mul_diag(&ousv, &svd.mirror_diagonal());
            return;
        }
        // Geometry.cpp:595
        self.m_matrix = self.get_offset_matrix()
            * make_rotation4(&svd.u)
            * scale_transform_uniform(new_scale_factor(&svd.s))
            * make_rotation4(&svd.v.transpose())
            * svd.mirror_matrix();
    }

    // Geometry.cpp:598-614 — const Transform3d &Transformation::get_matrix(bool, bool, bool, bool) const
    pub fn get_matrix(
        &self,
        dont_translate: bool,
        dont_rotate: bool,
        dont_scale: bool,
        dont_mirror: bool,
    ) -> Transform3d {
        // Geometry.cpp:600-602
        if !dont_translate && !dont_rotate && !dont_scale && !dont_mirror {
            return self.m_matrix;
        }
        // Geometry.cpp:603
        let mut refence_tran = Transformation::from_transform(self.m_matrix);
        // Geometry.cpp:604-605
        if dont_translate {
            refence_tran.reset_offset();
        }
        // Geometry.cpp:606-607
        if dont_rotate {
            refence_tran.reset_rotation();
        }
        // Geometry.cpp:608-609
        if dont_scale {
            refence_tran.reset_scaling_factor();
        }
        // Geometry.cpp:610-611
        if dont_mirror {
            refence_tran.reset_mirror();
        }
        // Geometry.cpp:612-613
        refence_tran.get_matrix(false, false, false, false)
    }

    // Geometry.hpp:439 — convenience default-arg overload: get_matrix() == get_matrix(false,false,false,false)
    pub fn matrix(&self) -> Transform3d {
        self.m_matrix
    }

    // Geometry.cpp:616-621 — Transform3d Transformation::get_matrix_no_offset() const
    pub fn get_matrix_no_offset(&self) -> Transform3d {
        // Geometry.cpp:618
        let mut copy = *self;
        // Geometry.cpp:619
        copy.reset_offset();
        // Geometry.cpp:620
        copy.matrix()
    }

    // Geometry.cpp:623-628 — Transform3d Transformation::get_matrix_no_scaling_factor() const
    pub fn get_matrix_no_scaling_factor(&self) -> Transform3d {
        // Geometry.cpp:625
        let mut copy = *self;
        // Geometry.cpp:626
        copy.reset_scaling_factor();
        // Geometry.cpp:627
        copy.matrix()
    }

    // Geometry.hpp:444 — void set_matrix(const Transform3d &transform)
    pub fn set_matrix(&mut self, transform: Transform3d) {
        self.m_matrix = transform;
    }

    // Geometry.hpp:445 — void set_from_transform(const Transform3d &transform)
    pub fn set_from_transform(&mut self, transform: Transform3d) {
        self.m_matrix = transform;
    }

    // Geometry.cpp:634-690 / Geometry.hpp:447 — static Transformation volume_to_bed_transformation(...)
    pub fn volume_to_bed_transformation(
        instance_transformation: &Transformation,
        bbox: &crate::bounding_box::BoundingBoxf3,
    ) -> Transformation {
        // Geometry.cpp:636
        let mut out = Transformation::new();
        if transformation_eigen() {
            Self::volume_to_bed_transformation_eigen(&mut out, instance_transformation, bbox);
            return out;
        }

        // Geometry.cpp:638
        if instance_transformation.is_scaling_uniform() {
            // No need to run the non-linear least squares fitting for uniform scaling.
            // Just set the inverse.
            // Geometry.cpp:641
            let m = instance_transformation.get_matrix(true, false, false, false);
            let inv = m.try_inverse().unwrap_or_else(Transform3d::identity);
            out.set_from_transform(inv);
        }
        // Geometry.cpp:643
        else if is_rotation_ninety_degrees(&instance_transformation.get_rotation()) {
            // Anisotropic scaling, rotation by multiples of ninety degrees.
            // Geometry.cpp:646-649
            let rot = instance_transformation.get_rotation();
            let instance_rotation_trafo = angle_axis_matrix(rot.z, &unit_z())
                * angle_axis_matrix(rot.y, &unit_y())
                * angle_axis_matrix(rot.x, &unit_x());
            // Geometry.cpp:650-653
            let volume_rotation_trafo = angle_axis_matrix(-rot.x, &unit_x())
                * angle_axis_matrix(-rot.y, &unit_y())
                * angle_axis_matrix(-rot.z, &unit_z());

            // 8 corners of the bounding box.
            // Geometry.cpp:656-664
            let mut pts = nalgebra::DMatrix::<f64>::zeros(8, 3);
            let set_pt = |pts: &mut nalgebra::DMatrix<f64>, r: usize, x: f64, y: f64, z: f64| {
                pts[(r, 0)] = x;
                pts[(r, 1)] = y;
                pts[(r, 2)] = z;
            };
            set_pt(&mut pts, 0, bbox.min.x, bbox.min.y, bbox.min.z);
            set_pt(&mut pts, 1, bbox.min.x, bbox.min.y, bbox.max.z);
            set_pt(&mut pts, 2, bbox.min.x, bbox.max.y, bbox.min.z);
            set_pt(&mut pts, 3, bbox.min.x, bbox.max.y, bbox.max.z);
            set_pt(&mut pts, 4, bbox.max.x, bbox.min.y, bbox.min.z);
            set_pt(&mut pts, 5, bbox.max.x, bbox.min.y, bbox.max.z);
            set_pt(&mut pts, 6, bbox.max.x, bbox.max.y, bbox.min.z);
            set_pt(&mut pts, 7, bbox.max.x, bbox.max.y, bbox.max.z);

            // Corners of the bounding box transformed into the modifier mesh coordinate space,
            // with inverse rotation applied to the modifier.
            // Geometry.cpp:667-670
            let sf = instance_transformation.get_scaling_factor();
            let mr = instance_transformation.get_mirror();
            let scaling = make_scaling3(&sf.component_mul(&mr));
            let combined = instance_rotation_trafo * scaling * volume_rotation_trafo;
            let combined_inv = combined.try_inverse().unwrap_or_else(Matrix3::identity);
            let qs = &pts * combined_inv.transpose();

            // Fill in scaling based on least squares fitting of the bounding box corners.
            // Geometry.cpp:672-674
            let mut scale = Vec3d::new(0.0, 0.0, 0.0);
            for i in 0..3 {
                let col_p = pts.column(i);
                let col_q = qs.column(i);
                scale[i] = col_p.dot(&col_q) / col_p.dot(&col_p);
            }

            // Geometry.cpp:676
            out.set_rotation(&extract_euler_angles_from_matrix(&volume_rotation_trafo));
            // Geometry.cpp:677
            out.set_scaling_factor(&Vec3d::new(scale[0].abs(), scale[1].abs(), scale[2].abs()));
            // Geometry.cpp:678
            out.set_mirror(&Vec3d::new(
                if scale[0] > 0.0 { 1.0 } else { -1.0 },
                if scale[1] > 0.0 { 1.0 } else { -1.0 },
                if scale[2] > 0.0 { 1.0 } else { -1.0 },
            ));
        }
        // Geometry.cpp:680
        else {
            // General anisotropic scaling, general rotation.
            // Keep the modifier mesh in the instance coordinate system, so the modifier mesh will not be aligned with the world.
            // Scale it to get the required size.
            // Geometry.cpp:685
            let scling_facor = instance_transformation.get_scaling_factor();
            // Geometry.cpp:686 — out.set_scaling_factor(scling_facor.cwiseInverse());
            out.set_scaling_factor(&Vec3d::new(
                1.0 / scling_facor.x,
                1.0 / scling_facor.y,
                1.0 / scling_facor.z,
            ));
        }

        // Geometry.cpp:689
        out
    }
}

impl Transformation {
    /// Geometry.cpp:638-688 on the Eigen arm of [`transformation_eigen`].
    fn volume_to_bed_transformation_eigen(
        out: &mut Transformation,
        instance_transformation: &Transformation,
        bbox: &crate::bounding_box::BoundingBoxf3,
    ) {
        if instance_transformation.is_scaling_uniform() {
            // Geometry.cpp:641
            out.set_from_transform(eigen::transform_inverse(&instance_transformation.get_matrix(true, false, false, false)));
        } else if is_rotation_ninety_degrees(&instance_transformation.get_rotation()) {
            // Geometry.cpp:646-653
            let r = instance_transformation.get_rotation();
            let qz = eigen::Quaterniond::from_angle_axis(r.z, &unit_z());
            let qy = eigen::Quaterniond::from_angle_axis(r.y, &unit_y());
            let qx = eigen::Quaterniond::from_angle_axis(r.x, &unit_x());
            let instance_rotation_trafo = qz.mul(&qy).mul(&qx).to_rotation_matrix();
            let r = instance_transformation.get_rotation();
            let qx = eigen::Quaterniond::from_angle_axis(-r.x, &unit_x());
            let qy = eigen::Quaterniond::from_angle_axis(-r.y, &unit_y());
            let qz = eigen::Quaterniond::from_angle_axis(-r.z, &unit_z());
            let volume_rotation_trafo = qx.mul(&qy).mul(&qz).to_rotation_matrix();
            // Geometry.cpp:655-664 — auto pts = Eigen::MatrixXd(8, 3): the 8 corners of the bounding box.
            let corners: [[f64; 3]; 8] = [
                [bbox.min.x, bbox.min.y, bbox.min.z],
                [bbox.min.x, bbox.min.y, bbox.max.z],
                [bbox.min.x, bbox.max.y, bbox.min.z],
                [bbox.min.x, bbox.max.y, bbox.max.z],
                [bbox.max.x, bbox.min.y, bbox.min.z],
                [bbox.max.x, bbox.min.y, bbox.max.z],
                [bbox.max.x, bbox.max.y, bbox.min.z],
                [bbox.max.x, bbox.max.y, bbox.max.z],
            ];
            let mut pts = eigen_min::core::matrix::MatrixXd::new(8, 3);
            for (r, pt) in corners.iter().enumerate() {
                for (c, x) in pt.iter().enumerate() {
                    pts.set(r, c, *x);
                }
            }
            // Geometry.cpp:666-670 — qs = pts * (rot * Eigen::Scaling(sf .* mirror) * vrot).inverse().transpose():
            // the 3x3 product (rows 0-1 in a packet, row 2 alone), its inverse, and the n x 3 product evaluated as
            // its evaluator does (eigen-min core/matrix.rs `MatrixXd::product3`; 8 rows: every row in a packet).
            let sm = instance_transformation.get_scaling_factor().component_mul(&instance_transformation.get_mirror());
            let scaled = eigen_min::geometry::scaling::scaling([sm.x, sm.y, sm.z]).mul_from_left(&eigen::to_arr3(&instance_rotation_trafo));
            let p = eigen_min::core::product_evaluators::mat3_mul(&scaled, &eigen::to_arr3(&volume_rotation_trafo));
            let inv = eigen_min::lu::inverse_impl::compute_inverse_size3(&p);
            let mut rt = [[0.0_f64; 3]; 3];
            for (r, row) in rt.iter_mut().enumerate() {
                for (c, x) in row.iter_mut().enumerate() {
                    *x = inv[c][r];
                }
            }
            let qs = pts.product3(&rt);
            // Geometry.cpp:671-674 — scale(i) = pts.col(i).dot(qs.col(i)) / pts.col(i).dot(pts.col(i)) (InnerProduct.h)
            let mut scale = Vec3d::zeros();
            for i in 0..3 {
                scale[i] = pts.col_dot(i, &qs, i) / pts.col_dot(i, &pts, i);
            }
            // Geometry.cpp:676-678
            out.set_rotation(&extract_euler_angles_from_matrix(&volume_rotation_trafo));
            out.set_scaling_factor(&Vec3d::new(scale[0].abs(), scale[1].abs(), scale[2].abs()));
            out.set_mirror(&Vec3d::new(
                if scale[0] > 0.0 { 1.0 } else { -1.0 },
                if scale[1] > 0.0 { 1.0 } else { -1.0 },
                if scale[2] > 0.0 { 1.0 } else { -1.0 },
            ));
        } else {
            // Geometry.cpp:685-686
            let scling_facor = instance_transformation.get_scaling_factor();
            out.set_scaling_factor(&Vec3d::new(1.0 / scling_facor.x, 1.0 / scling_facor.y, 1.0 / scling_facor.z));
        }
    }
}

// Geometry.cpp:630 — Transformation Transformation::operator*(const Transformation &other) const
impl std::ops::Mul for Transformation {
    type Output = Transformation;
    fn mul(self, other: Transformation) -> Transformation {
        // { return Transformation(get_matrix() * other.get_matrix()); }
        Transformation::from_transform(transform_product(&self.matrix(), &other.matrix()))
    }
}

#[inline]
fn make_scaling3(s: &Vec3d) -> Matrix3<f64> {
    let mut m = Matrix3::<f64>::identity();
    m[(0, 0)] = s.x;
    m[(1, 1)] = s.y;
    m[(2, 2)] = s.z;
    m
}

// ===========================================================================
// TransformationSVD (Geometry.cpp:744-786, Geometry.hpp:463-480)
// ===========================================================================

/// Geometry.hpp:463-480 `struct TransformationSVD`
#[derive(Debug, Clone)]
pub struct TransformationSVD {
    // Geometry.hpp:465-467
    pub u: Matrix3<f64>,
    pub s: Matrix3<f64>,
    pub v: Matrix3<f64>,

    // Geometry.hpp:469-474
    pub mirror: bool,
    pub scale: bool,
    pub anisotropic_scale: bool,
    pub rotation: bool,
    pub rotation_90_degrees: bool,
    pub skew: bool,
}

impl TransformationSVD {
    // Geometry.hpp:476 — explicit TransformationSVD(const Transformation &trafo) : TransformationSVD(trafo.get_matrix()) {}
    pub fn from_transformation(trafo: &Transformation) -> Self {
        Self::from_transform(&trafo.matrix())
    }

    // Geometry.cpp:744-786 — TransformationSVD::TransformationSVD(const Transform3d &trafo)
    pub fn from_transform(trafo: &Transform3d) -> Self {
        if transformation_eigen() {
            return Self::from_transform_eigen(trafo);
        }
        // Geometry.cpp:746 — const auto &m0 = trafo.matrix().block<3, 3>(0, 0);
        let m0: Matrix3<f64> = trafo.fixed_view::<3, 3>(0, 0).into();
        // Geometry.cpp:747 — mirror = m0.determinant() < 0.0;
        let mirror = m0.determinant() < 0.0;

        // Geometry.cpp:749-753
        let m = if mirror {
            m0 * Matrix3::from_diagonal(&Vec3d::new(-1.0, 1.0, 1.0))
        } else {
            m0
        };
        // Geometry.cpp:754 — JacobiSVD<Matrix3d> svd(m, ComputeFullU | ComputeFullV);
        let svd = m.svd(true, true);
        // Geometry.cpp:755-757
        let u = svd.u.unwrap();
        let v_t = svd.v_t.unwrap();
        let v = v_t.transpose();
        let s = Matrix3::from_diagonal(&svd.singular_values);

        // Geometry.cpp:759 — scale = !s.isApprox(Matrix3d::Identity());
        let scale = !s.relative_eq(&Matrix3::identity(), f64::EPSILON.sqrt(), f64::EPSILON.sqrt());
        // Geometry.cpp:760 — anisotropic_scale = !is_approx(s(0,0), s(1,1)) || !is_approx(s(1,1), s(2,2));
        let anisotropic_scale =
            !crate::geometry::geometry::is_approx(s[(0, 0)], s[(1, 1)])
                || !crate::geometry::geometry::is_approx(s[(1, 1)], s[(2, 2)]);
        // Geometry.cpp:761 — rotation = !v.isApprox(u);
        let rotation = !v.relative_eq(&u, f64::EPSILON.sqrt(), f64::EPSILON.sqrt());

        let mut rotation_90_degrees = false;
        let skew;
        // Geometry.cpp:763
        if anisotropic_scale {
            // Geometry.cpp:764
            rotation_90_degrees = true;
            // Geometry.cpp:765-773
            for i in 0..3 {
                // const Vec3d row = v.row(i).cwiseAbs();
                let row = Vec3d::new(v[(i, 0)].abs(), v[(i, 1)].abs(), v[(i, 2)].abs());
                let num_zeros = (is_approx(row[0], 0.0) as usize)
                    + (is_approx(row[1], 0.0) as usize)
                    + (is_approx(row[2], 0.0) as usize);
                let num_ones = (is_approx(row[0], 1.0) as usize)
                    + (is_approx(row[1], 1.0) as usize)
                    + (is_approx(row[2], 1.0) as usize);
                if num_zeros != 2 || num_ones != 1 {
                    rotation_90_degrees = false;
                    break;
                }
            }
            // Detect skew by brute force: check if the axes are still orthogonal after transformation
            // Geometry.cpp:775
            let trafo_linear: Matrix3<f64> = trafo.fixed_view::<3, 3>(0, 0).into();
            // Geometry.cpp:776
            let axes = [unit_x(), unit_y(), unit_z()];
            // Geometry.cpp:777-778
            let mut transformed_axes = [Vec3d::zeros(); 3];
            for i in 0..3 {
                transformed_axes[i] = trafo_linear * axes[i];
            }
            // Geometry.cpp:779-780
            skew = transformed_axes[0].dot(&transformed_axes[1]).abs() > EPSILON
                || transformed_axes[1].dot(&transformed_axes[2]).abs() > EPSILON
                || transformed_axes[2].dot(&transformed_axes[0]).abs() > EPSILON;

            // This following old code does not work under all conditions. The v matrix can become non diagonal (see SPE-1492)
            //        skew = ! rotation_90_degrees;
        } else {
            // Geometry.cpp:785
            skew = false;
        }

        TransformationSVD {
            u,
            s,
            v,
            mirror,
            scale,
            anisotropic_scale,
            rotation,
            rotation_90_degrees,
            skew,
        }
    }

    /// Geometry.cpp:744-786 on the Eigen arm of [`transformation_eigen`].
    fn from_transform_eigen(trafo: &Transform3d) -> Self {
        // Geometry.cpp:746-747
        let m0 = eigen::linear(trafo);
        let mirror = eigen::determinant3(&m0) < 0.0;
        // Geometry.cpp:749-753
        // m = m0 * Eigen::DiagonalMatrix<double, 3, 3>(-1.0, 1.0, 1.0) (eigen-min core/diagonal_matrix.rs)
        let m = if mirror {
            eigen::from_arr3(&eigen_min::core::diagonal_matrix::DiagonalMatrix::from_xyz(-1.0, 1.0, 1.0).mul_from_left(&eigen::to_arr3(&m0)))
        } else {
            m0
        };
        // Geometry.cpp:753-757 — JacobiSVD(m, ComputeFullU | ComputeFullV); s = singularValues().asDiagonal()
        let (u, v, sv) = eigen::jacobi_svd3(&m);
        let s = eigen::from_arr3(&eigen_min::core::diagonal_matrix::as_diagonal([sv.x, sv.y, sv.z]).to_dense());
        // Geometry.cpp:759-761
        let scale = !eigen::is_approx3(&s, &Matrix3::identity());
        let anisotropic_scale = !is_approx(s[(0, 0)], s[(1, 1)]) || !is_approx(s[(1, 1)], s[(2, 2)]);
        let rotation = !eigen::is_approx3(&v, &u);
        let mut rotation_90_degrees = false;
        let skew;
        // Geometry.cpp:763
        if anisotropic_scale {
            // Geometry.cpp:764-773
            rotation_90_degrees = true;
            for i in 0..3 {
                let row = Vec3d::new(v[(i, 0)].abs(), v[(i, 1)].abs(), v[(i, 2)].abs());
                let num_zeros =
                    (is_approx(row[0], 0.0) as usize) + (is_approx(row[1], 0.0) as usize) + (is_approx(row[2], 0.0) as usize);
                let num_ones =
                    (is_approx(row[0], 1.0) as usize) + (is_approx(row[1], 1.0) as usize) + (is_approx(row[2], 1.0) as usize);
                if num_zeros != 2 || num_ones != 1 {
                    rotation_90_degrees = false;
                    break;
                }
            }
            // Geometry.cpp:775-780
            let trafo_linear = eigen::linear(trafo);
            let axes = [unit_x(), unit_y(), unit_z()];
            let mut transformed_axes = [Vec3d::zeros(); 3];
            for i in 0..3 {
                transformed_axes[i] = eigen::mat3_mul_vec(&trafo_linear, &axes[i]);
            }
            skew = eigen::dot3(&transformed_axes[0], &transformed_axes[1]).abs() > EPSILON
                || eigen::dot3(&transformed_axes[1], &transformed_axes[2]).abs() > EPSILON
                || eigen::dot3(&transformed_axes[2], &transformed_axes[0]).abs() > EPSILON;
        } else {
            // Geometry.cpp:785
            skew = false;
        }
        TransformationSVD { u, s, v, mirror, scale, anisotropic_scale, rotation, rotation_90_degrees, skew }
    }

    /// The diagonal of `mirror_matrix()`.
    pub fn mirror_diagonal(&self) -> Vec3d {
        Vec3d::new(if self.mirror { -1.0 } else { 1.0 }, 1.0, 1.0)
    }

    // Geometry.hpp:479 — Eigen::DiagonalMatrix<double, 3, 3> mirror_matrix() const
    pub fn mirror_matrix(&self) -> Transform3d {
        // { return DiagonalMatrix(this->mirror ? -1. : 1., 1., 1.); }
        make_scaling(&Vec3d::new(if self.mirror { -1.0 } else { 1.0 }, 1.0, 1.0))
    }
}

// `is_approx(a, b)` with the BambuStudio default precision (matches libslic3r.h
// `is_approx`, which uses `EPSILON` as default precision for double).
#[inline]
pub fn is_approx(value: f64, test_value: f64) -> bool {
    (value - test_value).abs() < EPSILON
}

// Geometry.cpp:693-718
// For parsing a transformation matrix from 3MF / AMF.
/// Geometry.cpp:693-718 `transform3d_from_string`
pub fn transform3d_from_string(transform_str: &str) -> Transform3d {
    // Geometry.cpp:695 — assert(is_decimal_separator_point());
    // Geometry.cpp:696
    let mut transform = Transform3d::identity();

    // Geometry.cpp:698
    if !transform_str.is_empty() {
        // Geometry.cpp:700-701 — boost::split(... is_any_of(" "), token_compress_on);
        // R1033 TRANSFORM3D_FROM_STRING_ATOF (faithful): adjacent spaces are one separator, but a leading or a
        // trailing space still leaves an empty first or last token (so 16 numbers become 17 and the identity
        // stays); `=0` drops every empty token.
        let faithful = crate::faithful_gate("TRANSFORM3D_FROM_STRING_ATOF");
        let mat_elements_str: Vec<&str> = if faithful {
            let tokens: Vec<&str> = transform_str.split(' ').collect();
            let last = tokens.len() - 1;
            tokens.iter().enumerate().filter(|&(k, s)| k == 0 || k == last || !s.is_empty()).map(|(_, s)| *s).collect()
        } else {
            transform_str.split(' ').filter(|s| !s.is_empty()).collect()
        };

        // Geometry.cpp:703
        let size = mat_elements_str.len();
        // Geometry.cpp:704
        if size == 16 {
            // Geometry.cpp:706
            let mut i = 0usize;
            // Geometry.cpp:707-714
            for r in 0..4 {
                for c in 0..4 {
                    // transform(r, c) = ::atof(mat_elements_str[i++].c_str());
                    transform[(r, c)] = if faithful {
                        c_atof(mat_elements_str[i])
                    } else {
                        mat_elements_str[i].parse::<f64>().unwrap_or(0.0)
                    };
                    i += 1;
                }
            }
        }
    }

    // Geometry.cpp:717
    transform
}

/// C's `atof(s)` (`strtod(s, nullptr)`) in the C locale, as Geometry.cpp:712 calls it: leading white space
/// skipped, an optional sign, then the longest prefix that is a decimal number (an exponent only with digits
/// after it), a hexadecimal one (`0x`, `p` exponent), `inf` / `infinity` or `nan` (`nan(...)`), case
/// insensitive; 0 when there is none. Decimal prefixes are read with Rust's correctly rounded parser, as strtod
/// rounds (macOS libc, glibc).
pub fn c_atof(s: &str) -> f64 {
    let b = s.as_bytes();
    let mut i = 0usize;
    while i < b.len() && matches!(b[i], b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r') {
        i += 1;
    }
    let number_start = i;
    let mut negative = false;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        negative = b[i] == b'-';
        i += 1;
    }
    let signed = |v: f64| if negative { -v } else { v };
    let rest = &b[i..];
    let starts_ci = |word: &[u8]| rest.len() >= word.len() && rest[..word.len()].eq_ignore_ascii_case(word);
    if starts_ci(b"inf") {
        return signed(f64::INFINITY);
    }
    if starts_ci(b"nan") {
        // `nan(n-char-sequence)`: the sequence read as an unsigned integer (strtoull, base 0) is the quiet
        // NaN's payload (macOS libc and glibc), a sequence it does not read whole giving none.
        let mut payload = 0u64;
        if rest.len() > 3 && rest[3] == b'(' {
            let seq_len = rest[4..].iter().take_while(|c| c.is_ascii_alphanumeric() || **c == b'_').count();
            if rest.get(4 + seq_len) == Some(&b')') {
                let seq = std::str::from_utf8(&rest[4..4 + seq_len]).unwrap_or("");
                let parsed = if let Some(h) = seq.strip_prefix("0x").or_else(|| seq.strip_prefix("0X")) {
                    u64::from_str_radix(h, 16).ok()
                } else if seq.len() > 1 && seq.starts_with('0') {
                    u64::from_str_radix(&seq[1..], 8).ok()
                } else {
                    seq.parse::<u64>().ok()
                };
                payload = parsed.unwrap_or(0) & 0x0007_ffff_ffff_ffff;
            }
        }
        return signed(f64::from_bits(f64::NAN.to_bits() | payload));
    }
    if rest.len() >= 2 && rest[0] == b'0' && (rest[1] == b'x' || rest[1] == b'X') {
        if let Some(v) = c_atof_hex(&rest[2..]) {
            return signed(v);
        }
        // "0x" without a hexadecimal digit: the "0" is the number.
        return signed(0.0);
    }
    let mut j = 0usize;
    let mut digits = 0usize;
    while j < rest.len() && rest[j].is_ascii_digit() {
        j += 1;
        digits += 1;
    }
    if j < rest.len() && rest[j] == b'.' {
        j += 1;
        while j < rest.len() && rest[j].is_ascii_digit() {
            j += 1;
            digits += 1;
        }
    }
    if digits == 0 {
        return 0.0;
    }
    if j < rest.len() && (rest[j] == b'e' || rest[j] == b'E') {
        let mut k = j + 1;
        if k < rest.len() && (rest[k] == b'+' || rest[k] == b'-') {
            k += 1;
        }
        if k < rest.len() && rest[k].is_ascii_digit() {
            while k < rest.len() && rest[k].is_ascii_digit() {
                k += 1;
            }
            j = k;
        }
    }
    std::str::from_utf8(&b[number_start..i + j]).ok().and_then(|t| t.parse::<f64>().ok()).unwrap_or(0.0)
}

/// The hexadecimal form of [`c_atof`] after the `0x`: hexadecimal digits with an optional point and an optional
/// binary exponent (`p`, only with digits after it). None without a hexadecimal digit.
fn c_atof_hex(rest: &[u8]) -> Option<f64> {
    let hex = |c: u8| (c as char).to_digit(16);
    let (mut mant, mut exp2, mut digits, mut sticky) = (0u128, 0i64, 0usize, false);
    let mut push = |d: u32, fraction: bool, mant: &mut u128, exp2: &mut i64, sticky: &mut bool| {
        if *mant >> 120 == 0 {
            *mant = (*mant << 4) | d as u128;
            if fraction {
                *exp2 -= 4;
            }
        } else {
            *sticky |= d != 0;
            if !fraction {
                *exp2 += 4;
            }
        }
    };
    let mut j = 0usize;
    while j < rest.len() {
        let Some(d) = hex(rest[j]) else { break };
        push(d, false, &mut mant, &mut exp2, &mut sticky);
        digits += 1;
        j += 1;
    }
    if j < rest.len() && rest[j] == b'.' {
        j += 1;
        while j < rest.len() {
            let Some(d) = hex(rest[j]) else { break };
            push(d, true, &mut mant, &mut exp2, &mut sticky);
            digits += 1;
            j += 1;
        }
    }
    if digits == 0 {
        return None;
    }
    if j < rest.len() && (rest[j] == b'p' || rest[j] == b'P') {
        let mut k = j + 1;
        let mut neg = false;
        if k < rest.len() && (rest[k] == b'+' || rest[k] == b'-') {
            neg = rest[k] == b'-';
            k += 1;
        }
        if k < rest.len() && rest[k].is_ascii_digit() {
            let mut e: i64 = 0;
            while k < rest.len() && rest[k].is_ascii_digit() {
                e = (e * 10 + (rest[k] - b'0') as i64).min(1 << 40);
                k += 1;
            }
            exp2 += if neg { -e } else { e };
        }
    }
    if sticky {
        mant |= 1;
    }
    if mant == 0 {
        return Some(0.0);
    }
    // The mantissa rounded once to a double, then scaled by a power of two in steps (exact unless the result
    // is subnormal).
    let mut v = mant as f64;
    let mut e = exp2;
    while e > 0 {
        let step = e.min(1000);
        v *= 2f64.powi(step as i32);
        e -= step;
    }
    while e < 0 {
        let step = (-e).min(1000);
        v /= 2f64.powi(step as i32);
        e += step;
    }
    Some(v)
}

// Geometry.cpp:720-727
/// Geometry.cpp:720-727 `rotation_xyz_diff`
pub fn rotation_xyz_diff(rot_xyz_from: &Vec3d, rot_xyz_to: &Vec3d) -> UnitQuaternion<f64> {
    if transformation_eigen() {
        let q = rotation_xyz_diff_eigen(rot_xyz_from, rot_xyz_to);
        return UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(q.w, q.x, q.y, q.z));
    }
    // Geometry.cpp:722-726
    let from_to_world = angle_axis_matrix(rot_xyz_to.z, &unit_z())
        * angle_axis_matrix(rot_xyz_to.y, &unit_y())
        * angle_axis_matrix(rot_xyz_to.x, &unit_x());
    let world_to_init = angle_axis_matrix(-rot_xyz_from.x, &unit_x())
        * angle_axis_matrix(-rot_xyz_from.y, &unit_y())
        * angle_axis_matrix(-rot_xyz_from.z, &unit_z());
    let m = from_to_world * world_to_init;
    UnitQuaternion::from_matrix(&m)
}

/// Geometry.cpp:720-727 `rotation_xyz_diff` as Eigen evaluates it: the product of six angle-axis
/// rotations is a chain of quaternion products, left to right.
pub fn rotation_xyz_diff_eigen(rot_xyz_from: &Vec3d, rot_xyz_to: &Vec3d) -> eigen::Quaterniond {
    let q = |a: f64, axis: Vec3d| eigen::Quaterniond::from_angle_axis(a, &axis);
    q(rot_xyz_to.z, unit_z())
        .mul(&q(rot_xyz_to.y, unit_y()))
        .mul(&q(rot_xyz_to.x, unit_x()))
        .mul(&q(-rot_xyz_from.x, unit_x()))
        .mul(&q(-rot_xyz_from.y, unit_y()))
        .mul(&q(-rot_xyz_from.z, unit_z()))
}

// Geometry.cpp:729-742
// This should only be called if it is known, that the two rotations only differ in rotation around the Z axis.
/// Geometry.cpp:730-742 `rotation_diff_z`
pub fn rotation_diff_z(rot_xyz_from: &Vec3d, rot_xyz_to: &Vec3d) -> f64 {
    if transformation_eigen() {
        // Geometry.cpp:732-734
        let angle_axis = eigen::AngleAxisd::from_quaternion(&rotation_xyz_diff_eigen(rot_xyz_from, rot_xyz_to));
        let (axis, angle) = (angle_axis.axis, angle_axis.angle);
        // Geometry.cpp:741
        return if axis.z < 0.0 { -angle } else { angle };
    }
    // Geometry.cpp:732 — AngleAxisd angle_axis(rotation_xyz_diff(...));
    let quat = rotation_xyz_diff(rot_xyz_from, rot_xyz_to);
    let rot = quat.to_rotation_matrix();
    let (axis, angle) = match rot.axis_angle() {
        Some((axis, angle)) => (axis.into_inner(), angle),
        None => (Vec3d::new(0.0, 0.0, 1.0), 0.0),
    };
    // Geometry.cpp:733-734
    let _ = &axis;
    // Geometry.cpp:735-740 (NDEBUG-guarded asserts)
    #[cfg(debug_assertions)]
    {
        if angle.abs() > 1e-8 {
            debug_assert!(axis.x.abs() < 1e-8);
            debug_assert!(axis.y.abs() < 1e-8);
        }
    }
    // Geometry.cpp:741 — return (axis.z() < 0) ? -angle : angle;
    if axis.z < 0.0 {
        -angle
    } else {
        angle
    }
}

// Geometry.cpp:788-813
/// Geometry.cpp:788-813 `mat_around_a_point_rotate`
pub fn mat_around_a_point_rotate(
    in_mat: &Transformation,
    pt: &Vec3d,
    axis: &Vec3d,
    rotate_theta_radian: f32,
) -> Transformation {
    if transformation_eigen() {
        return mat_around_a_point_rotate_eigen(in_mat, pt, axis, rotate_theta_radian);
    }
    // Geometry.cpp:790
    let xyz = in_mat.get_offset();
    // Geometry.cpp:791-792 — left.set_offset(-xyz);
    let mut left = Transformation::new();
    left.set_offset(&(-xyz)); // at world origin
    // Geometry.cpp:793 — auto curMat = left * InMat;
    let mut cur_mat = left * *in_mat;

    // Geometry.cpp:795-796 — qua = Quaterniond(AngleAxisd(rotate_theta_radian, axis)); normalize();
    let qua = UnitQuaternion::from_axis_angle(
        &nalgebra::Unit::new_normalize(*axis),
        rotate_theta_radian as f64,
    );
    // Geometry.cpp:797-799 — rotateMat4.set_from_transform(fromPositionOrientationScale(0, qua, 1));
    let mut rotate_mat4 = Transformation::new();
    rotate_mat4.set_from_transform(from_position_orientation_scale(
        &Vec3d::new(0., 0., 0.),
        &qua,
        &Vec3d::new(1., 1., 1.),
    ));

    // Geometry.cpp:801 — curMat = rotateMat4 * curMat;  // along_fix_axis
    cur_mat = rotate_mat4 * cur_mat;
    // rotate mat4 along fix pt
    // Geometry.cpp:803-804
    let mut temp_world = Transformation::new();
    let qua_world =
        UnitQuaternion::from_axis_angle(&nalgebra::Unit::new_normalize(*axis), 0.0);
    // Geometry.cpp:806-807
    temp_world.set_from_transform(from_position_orientation_scale(
        pt,
        &qua_world,
        &Vec3d::new(1., 1., 1.),
    ));
    // Geometry.cpp:808 — auto temp_xyz = temp_world.get_matrix().inverse() * xyz;
    let temp_world_mat = temp_world.matrix();
    let temp_world_inv = temp_world_mat.try_inverse().unwrap_or_else(Transform3d::identity);
    let temp_xyz = transform_point(&temp_world_inv, &xyz);
    // Geometry.cpp:809 — auto new_pos = temp_world.get_matrix() * (rotateMat4.get_matrix() * temp_xyz);
    let inner = transform_point(&rotate_mat4.matrix(), &temp_xyz);
    let new_pos = transform_point(&temp_world_mat, &inner);
    // Geometry.cpp:810
    cur_mat.set_offset(&new_pos);

    // Geometry.cpp:812
    cur_mat
}

/// Geometry.cpp:788-813 on the Eigen arm of [`transformation_eigen`].
fn mat_around_a_point_rotate_eigen(in_mat: &Transformation, pt: &Vec3d, axis: &Vec3d, rotate_theta_radian: f32) -> Transformation {
    // Geometry.cpp:790-793
    let xyz = in_mat.get_offset();
    let mut left = Transformation::new();
    left.set_offset(&(-xyz)); // at world origin
    let mut cur_mat = left * *in_mat;
    // Geometry.cpp:795-799
    let mut qua = eigen::Quaterniond::from_angle_axis(rotate_theta_radian as f64, axis);
    qua.normalize();
    let mut rotate_mat4 = Transformation::new();
    rotate_mat4.set_from_transform(from_position_orientation_scale_eigen(&Vec3d::zeros(), &qua, &Vec3d::new(1.0, 1.0, 1.0)));
    // Geometry.cpp:801
    cur_mat = rotate_mat4 * cur_mat; // along_fix_axis
    // Geometry.cpp:803-807
    let mut temp_world = Transformation::new();
    let mut qua_world = eigen::Quaterniond::from_angle_axis(0.0, axis);
    qua_world.normalize();
    temp_world.set_from_transform(from_position_orientation_scale_eigen(pt, &qua_world, &Vec3d::new(1.0, 1.0, 1.0)));
    // Geometry.cpp:808-810
    let temp_xyz = eigen::transform_mul_vec(&eigen::transform_inverse(&temp_world.matrix()), &xyz);
    let new_pos = eigen::transform_mul_vec(&temp_world.matrix(), &eigen::transform_mul_vec(&rotate_mat4.matrix(), &temp_xyz));
    cur_mat.set_offset(&new_pos);
    // Geometry.cpp:812
    cur_mat
}

/// Eigen `Transform::fromPositionOrientationScale(position, orientation, scale)` (Transform.h
/// 1105-1115): `linear() = toRotationMatrix(orientation); linear() *= scale.asDiagonal();
/// translation() = position; makeAffine()`.
fn from_position_orientation_scale_eigen(pos: &Vec3d, q: &eigen::Quaterniond, scale: &Vec3d) -> Transform3d {
    let l = eigen::mat3_mul_diag(&q.to_rotation_matrix(), scale);
    let mut t = eigen::transform_from_linear(&l);
    t[(0, 3)] = pos.x;
    t[(1, 3)] = pos.y;
    t[(2, 3)] = pos.z;
    t
}

// Eigen `Transform::fromPositionOrientationScale(pos, q, scale)` builds an affine
// transform: translation(pos) * rotation(q) * scaling(scale).
fn from_position_orientation_scale(
    pos: &Vec3d,
    q: &UnitQuaternion<f64>,
    scale: &Vec3d,
) -> Transform3d {
    let rot = q.to_rotation_matrix().into_inner();
    make_translation(pos) * make_rotation4(&rot) * make_scaling(scale)
}

// Apply an affine 4x4 transform to a 3D point (Eigen's `Transform3d * Vec3d`
// treats the Vec3d as a point: result = linear * v + translation).
#[inline]
fn transform_point(m: &Transform3d, v: &Vec3d) -> Vec3d {
    let linear: Matrix3<f64> = m.fixed_view::<3, 3>(0, 0).into();
    let t = Vec3d::new(m[(0, 3)], m[(1, 3)], m[(2, 3)]);
    linear * v + t
}

// Geometry.cpp:815-824
/// Geometry.cpp:815-824 `generate_transform`
pub fn generate_transform(x_dir: &Vec3d, y_dir: &Vec3d, z_dir: &Vec3d, origin: &Vec3d) -> Transformation {
    if transformation_eigen() {
        // Geometry.cpp:816-823
        let mut m = Matrix3::<f64>::zeros();
        m.column_mut(0).copy_from(&eigen::normalized3(x_dir));
        m.column_mut(1).copy_from(&eigen::normalized3(y_dir));
        m.column_mut(2).copy_from(&eigen::normalized3(z_dir));
        let mut tran = Transformation::from_transform(eigen::transform_from_linear(&m));
        tran.set_offset(origin);
        return tran;
    }
    // Geometry.cpp:816-819
    let mut m = Matrix3::<f64>::zeros();
    m.column_mut(0).copy_from(&x_dir.normalize());
    m.column_mut(1).copy_from(&y_dir.normalize());
    m.column_mut(2).copy_from(&z_dir.normalize());
    // Geometry.cpp:820 — Transform3d mm(m);
    let mm = make_rotation4(&m);
    // Geometry.cpp:821 — Transformation tran(mm);
    let mut tran = Transformation::from_transform(mm);
    // Geometry.cpp:822
    tran.set_offset(origin);
    // Geometry.cpp:823
    tran
}

/// Eigen `Vec3d` == nalgebra `Vector3<f64>`.
pub type Vec3d = Vector3<f64>;
/// Eigen `Vec2d` == nalgebra `Vector2<f64>`.
pub type Vec2d = nalgebra::Vector2<f64>;

/// The gate of the Eigen arithmetic of the transformation functions of this file (faithful, on
/// unless `TRANSFORMATION_EIGEN=0`): on, `Transformation`, `TransformationSVD`, the transform
/// builders and decompositions go through [`eigen`] (Eigen 5.0.1's algorithms in the C++ build's
/// order of evaluation); off, through nalgebra (its SVD and its 4x4 products), the earlier arm.
#[inline]
pub fn transformation_eigen() -> bool {
    crate::faithful_gate("TRANSFORMATION_EIGEN")
}

/// Eigen 5.0.1 arithmetic as the C++ build evaluates it: clang -O3 with `-ffp-contract=on` (a
/// product and a sum of one expression fuse, nothing else), on arm64 with NEON packets of two
/// doubles. The operations Geometry.cpp's transformation functions are made of, each with the
/// Eigen source it follows; checked against the pin by
/// `tests/geometry_transformation_native_parity.rs`.
///
/// Products of small fixed-size matrices are Eigen's lazy coefficient-based products
/// (ProductEvaluators.h): where the destination is evaluated two rows at a time (a packet), a row
/// is `pmul` then `pmadd`, `fma(a2, x2, fma(a1, x1, a0 * x0))` ([`packet_dot3`]); a row evaluated
/// alone is `coeff()`, the unrolled sum of the products `e0 + (e1 + e2)` ([`coeff_dot3`]). A 3x3
/// destination is two rows in a packet and the third alone (SliceVectorizedTraversal); a 4-row
/// destination (`Transform3d * Vec3d`, which multiplies the 4x4 matrix by `(x, y, z, 1)`) is two
/// packets.
pub mod eigen {
    //! R1038: the kernels moved to crates/eigen-min under Eigen's header names (core/, geometry/, jacobi/, misc/,
    //! svd/); this module keeps the engine's nalgebra-typed API and converts at the boundary, so no caller changes.
    use eigen_min::core::{dot as em_dot, fuzzy as em_fuzzy, math_functions as em_math, product_evaluators as em_prod};
    use eigen_min::geometry::{angle_axis as em_aa, euler_angles as em_euler, quaternion as em_quat, transform as em_tr};
    use nalgebra::{Matrix3, Matrix4, Vector3};

    pub type Matrix3d = Matrix3<f64>;
    pub type Vec3d = Vector3<f64>;
    pub type Transform3d = Matrix4<f64>;

    #[inline]
    fn v3(v: &Vec3d) -> [f64; 3] {
        [v.x, v.y, v.z]
    }
    #[inline]
    fn from_v3(a: [f64; 3]) -> Vec3d {
        Vec3d::new(a[0], a[1], a[2])
    }
    #[inline]
    fn m4(t: &Transform3d) -> [[f64; 4]; 4] {
        let mut a = [[0.0; 4]; 4];
        for (r, row) in a.iter_mut().enumerate() {
            for (c, x) in row.iter_mut().enumerate() {
                *x = t[(r, c)];
            }
        }
        a
    }
    #[inline]
    fn from_m4(a: &[[f64; 4]; 4]) -> Transform3d {
        let mut t = Transform3d::zeros();
        for r in 0..4 {
            for c in 0..4 {
                t[(r, c)] = a[r][c];
            }
        }
        t
    }

    /// `std::max(a, b)` (eigen-min core/math_functions.rs).
    #[inline]
    pub fn maxi(a: f64, b: f64) -> f64 {
        em_math::maxi(a, b)
    }

    /// `std::min(a, b)` (eigen-min core/math_functions.rs).
    #[inline]
    pub fn mini(a: f64, b: f64) -> f64 {
        em_math::mini(a, b)
    }

    /// One row of a lazy product evaluated in a packet (eigen-min core/product_evaluators.rs).
    #[inline]
    pub fn packet_dot3(a0: f64, a1: f64, a2: f64, x0: f64, x1: f64, x2: f64) -> f64 {
        em_prod::packet_dot3(a0, a1, a2, x0, x1, x2)
    }

    /// One coefficient of a lazy product evaluated alone (eigen-min core/product_evaluators.rs).
    #[inline]
    pub fn coeff_dot3(a0: f64, a1: f64, a2: f64, x0: f64, x1: f64, x2: f64) -> f64 {
        em_prod::coeff_dot3(a0, a1, a2, x0, x1, x2)
    }

    /// `Matrix3d * Matrix3d` (eigen-min `mat3_mul`).
    pub fn mat3_mul(a: &Matrix3d, b: &Matrix3d) -> Matrix3d {
        from_arr3(&em_prod::mat3_mul(&to_arr3(a), &to_arr3(b)))
    }

    /// A 3x3 product evaluated one coefficient at a time (eigen-min `mat3_mul_coeff`).
    pub fn mat3_mul_coeff(a: &Matrix3d, b: &Matrix3d) -> Matrix3d {
        from_arr3(&em_prod::mat3_mul_coeff(&to_arr3(a), &to_arr3(b)))
    }

    /// `Matrix3d * Vec3d` (eigen-min `mat3_mul_vec`).
    pub fn mat3_mul_vec(m: &Matrix3d, v: &Vec3d) -> Vec3d {
        from_v3(em_prod::mat3_mul_vec(&to_arr3(m), &v3(v)))
    }

    /// `Matrix3d * DiagonalMatrix` (eigen-min `mat3_mul_diag`).
    pub fn mat3_mul_diag(m: &Matrix3d, d: &Vec3d) -> Matrix3d {
        from_arr3(&em_prod::mat3_mul_diag(&to_arr3(m), &v3(d)))
    }

    /// Eigen/src/LU/Determinant.h (eigen-min lu/determinant.rs).
    pub fn determinant3(m: &Matrix3d) -> f64 {
        eigen_min::lu::determinant::determinant3(&to_arr3(m))
    }

    /// A nalgebra 3x3 as eigen-min's `[[S; 3]; 3]` (row, column).
    #[inline]
    pub fn to_arr3<S: nalgebra::Scalar + Copy>(m: &Matrix3<S>) -> [[S; 3]; 3] {
        [[m[(0, 0)], m[(0, 1)], m[(0, 2)]], [m[(1, 0)], m[(1, 1)], m[(1, 2)]], [m[(2, 0)], m[(2, 1)], m[(2, 2)]]]
    }

    /// eigen-min's `[[S; 3]; 3]` as a nalgebra 3x3.
    #[inline]
    pub fn from_arr3<S: nalgebra::Scalar + Copy>(a: &[[S; 3]; 3]) -> Matrix3<S> {
        Matrix3::new(a[0][0], a[0][1], a[0][2], a[1][0], a[1][1], a[1][2], a[2][0], a[2][1], a[2][2])
    }

    /// R1037 faithful gate EIGEN_MIN_INVERSE_PIN: the engine's nalgebra `try_inverse()` calls that stand for
    /// Eigen's `inverse()` go through crates/eigen-min (InverseImpl.h, Transform.h) instead; =0 keeps nalgebra
    /// with each caller's fallback.
    pub fn eigen_min_inverse_pin() -> bool {
        static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *G.get_or_init(|| crate::faithful_gate("EIGEN_MIN_INVERSE_PIN"))
    }

    /// `inverse()` of a DYNAMIC-size 3x3 block (`trafo.matrix().block(0, 0, 3, 3).inverse()`): InverseImpl.h's
    /// general case, `partialPivLu().inverse()` (eigen-min lu/partial_piv_lu.rs).
    pub fn block3_inverse_partial_piv_lu(m: &Matrix3d) -> Matrix3d {
        // nalgebra stores column-major, as MatrixXd.
        let inv = eigen_min::lu::partial_piv_lu::PartialPivLu::new(3, m.as_slice()).inverse();
        Matrix3d::from_column_slice(&inv)
    }

    /// R1038 faithful gate EIGEN_MIN_COL_PIV_QR_PIN: Measure.cpp 807-814 solves with Eigen's ColPivHouseholderQR
    /// (eigen-min); =0 keeps the earlier minimum-norm nalgebra solve.
    pub fn eigen_min_col_piv_qr_pin() -> bool {
        static G: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        *G.get_or_init(|| crate::faithful_gate("EIGEN_MIN_COL_PIV_QR_PIN"))
    }

    /// `Matrix3f::inverse()` (InverseImpl.h, eigen-min).
    pub fn mat3f_inverse(m: &Matrix3<f32>) -> Matrix3<f32> {
        from_arr3(&eigen_min::lu::inverse_impl::compute_inverse_size3(&to_arr3(m)))
    }

    /// Eigen/src/LU/InverseImpl.h `compute_inverse<MatrixType, ResultType, 3>`: cofactors
    /// (`cofactor_3x3`, the difference fused), `det = cofactors_col0.cwiseProduct(col(0)).sum()`
    /// (a packet of two products, then the third added), `invdet = 1 / det`.
    pub fn mat3_inverse(m: &Matrix3d) -> Matrix3d {
        // R1037: crates/eigen-min lu/inverse_impl.rs (the same kernel, verified in eigen_min_lu_native_parity).
        from_arr3(&eigen_min::lu::inverse_impl::compute_inverse_size3(&to_arr3(m)))
    }

    /// The linear part of an affine transform.
    #[inline]
    pub fn linear(t: &Transform3d) -> Matrix3d {
        t.fixed_view::<3, 3>(0, 0).into_owned()
    }

    /// The translation of an affine transform.
    #[inline]
    pub fn translation(t: &Transform3d) -> Vec3d {
        Vec3d::new(t[(0, 3)], t[(1, 3)], t[(2, 3)])
    }

    /// `Transform::makeAffine()` (eigen-min geometry/transform.rs).
    #[inline]
    pub fn make_affine(t: &mut Transform3d) {
        let mut a = m4(t);
        em_tr::make_affine(&mut a);
        *t = from_m4(&a);
    }

    /// `Transform3d(const Matrix3d &)` (eigen-min `transform_from_linear`).
    pub fn transform_from_linear(m: &Matrix3d) -> Transform3d {
        from_m4(&em_tr::transform_from_linear(&to_arr3(m)))
    }

    /// `Transform * Transform` of two affine transforms (eigen-min `transform_mul`).
    pub fn transform_mul(a: &Transform3d, b: &Transform3d) -> Transform3d {
        from_m4(&em_tr::transform_mul(&m4(a), &m4(b)))
    }

    /// `Transform * DiagonalMatrix` (eigen-min `transform_mul_diag`).
    pub fn transform_mul_diag(t: &Transform3d, d: &Vec3d) -> Transform3d {
        from_m4(&em_tr::transform_mul_diag(&m4(t), &v3(d)))
    }

    /// `Transform3d * Vec3d` (eigen-min `transform_mul_vec`).
    pub fn transform_mul_vec(t: &Transform3d, v: &Vec3d) -> Vec3d {
        from_v3(em_tr::transform_mul_vec(&m4(t), &v3(v)))
    }

    /// `Transform3d::inverse()` of an affine transform (eigen-min `transform3d_affine_inverse`).
    pub fn transform_inverse(t: &Transform3d) -> Transform3d {
        let a = [
            [t[(0, 0)], t[(0, 1)], t[(0, 2)], t[(0, 3)]],
            [t[(1, 0)], t[(1, 1)], t[(1, 2)], t[(1, 3)]],
            [t[(2, 0)], t[(2, 1)], t[(2, 2)], t[(2, 3)]],
        ];
        let inv = em_tr::transform3d_affine_inverse(&a);
        let mut r = Transform3d::identity();
        for row in 0..3 {
            for c in 0..4 {
                r[(row, c)] = inv[row][c];
            }
        }
        r
    }

    /// `Transform::translate(v)` (eigen-min `translate`).
    pub fn translate(t: &mut Transform3d, v: &Vec3d) {
        let mut a = m4(t);
        em_tr::translate(&mut a, &v3(v));
        *t = from_m4(&a);
    }

    /// `Transform::rotate(rotation)` with the rotation as a matrix (eigen-min `rotate`).
    pub fn rotate(t: &mut Transform3d, rot: &Matrix3d) {
        let mut a = m4(t);
        em_tr::rotate(&mut a, &to_arr3(rot));
        *t = from_m4(&a);
    }

    /// `Transform::scale(const Vec3d &)` (eigen-min `scale`).
    pub fn scale(t: &mut Transform3d, s: &Vec3d) {
        let mut a = m4(t);
        em_tr::scale(&mut a, &v3(s));
        *t = from_m4(&a);
    }

    /// `Transform3d::Identity()`.
    #[inline]
    pub fn identity() -> Transform3d {
        from_m4(&em_tr::identity4())
    }

    /// `Vec3d::squaredNorm()` (eigen-min core/dot.rs).
    #[inline]
    pub fn squared_norm3(v: &Vec3d) -> f64 {
        em_dot::squared_norm3(&v3(v))
    }

    /// `Vec3d::norm()` (eigen-min core/dot.rs).
    #[inline]
    pub fn norm3(v: &Vec3d) -> f64 {
        em_dot::norm3(&v3(v))
    }

    /// `Vec3d::normalized()` (eigen-min core/dot.rs).
    pub fn normalized3(v: &Vec3d) -> Vec3d {
        from_v3(em_dot::normalized3(&v3(v)))
    }

    /// `Vec3d::normalize()`.
    pub fn normalize3(v: &mut Vec3d) {
        *v = normalized3(v);
    }

    /// `a.dot(b)` of two `Vec3d` ([`vec3d_dot`]).
    #[inline]
    pub fn dot3(a: &Vec3d, b: &Vec3d) -> f64 {
        vec3d_dot(&v3(a), &v3(b))
    }

    /// EIGEN_3_3_DOT (faithful): `Vec3d::dot` and `Vec3f::dot` of the engine built with Eigen 3.3
    /// ([`crate::engine::Engine::eigen_3_3`]), read from the disassembly of its build. `=0`: those of Eigen 5 for every
    /// engine, which moved a ray that starts in the plane of a face to the other side of it.
    #[inline]
    fn eigen_3_3_dot() -> bool {
        static GATE: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        crate::engine::eigen_3_3() && *GATE.get_or_init(|| crate::faithful_gate("EIGEN_3_3_DOT"))
    }

    /// EIGEN_3_3_TRANSFORMS (faithful): the product of quaternions, `eulerAngles` and `computeRotationScaling` of the
    /// engine built with Eigen 3.3. `=0`: those of Eigen 5 for every engine, which gave a turned object other last bits.
    #[inline]
    fn eigen_3_3_transforms() -> bool {
        static GATE: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        crate::engine::eigen_3_3() && *GATE.get_or_init(|| crate::faithful_gate("EIGEN_3_3_TRANSFORMS"))
    }

    /// `Vec3d::dot`: Eigen 5 fuses the third product into the sum of the first two (eigen-min core/dot.rs), Eigen 3.3
    /// adds it, `(x + y) + z`.
    #[inline]
    pub fn vec3d_dot(a: &[f64; 3], b: &[f64; 3]) -> f64 {
        if eigen_3_3_dot() {
            return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
        }
        em_dot::dot3(a, b)
    }

    /// `a.dot(p.cast<double>())` of a `Vec3d` and a `Vec3f`: Eigen 3.3 has no packets for the cast and adds `x + (y + z)`,
    /// read from the disassembly of Snapmaker Orca's `ModelObject::update_min_max_z`; Eigen 5 as [`vec3d_dot`].
    #[inline]
    pub fn vec3d_dot_cast(a: &[f64; 3], p: &[f32; 3]) -> f64 {
        let b = p.map(f64::from);
        if eigen_3_3_dot() {
            return a[0] * b[0] + (a[1] * b[1] + a[2] * b[2]);
        }
        em_dot::dot3(a, &b)
    }

    /// `Vec3f::dot`: Eigen 5 as [`vec3d_dot`], Eigen 3.3 `x + (y + z)`.
    #[inline]
    pub fn vec3f_dot(a: &[f32; 3], b: &[f32; 3]) -> f32 {
        if eigen_3_3_dot() {
            return a[0] * b[0] + (a[1] * b[1] + a[2] * b[2]);
        }
        em_dot::dot3f(a, b)
    }

    /// `Vec3f::normalized()`: the squares are added as in [`vec3f_dot`], unfused with either Eigen.
    #[inline]
    pub fn vec3f_normalized(v: &[f32; 3]) -> [f32; 3] {
        if eigen_3_3_dot() {
            let z = v[0] * v[0] + (v[1] * v[1] + v[2] * v[2]);
            if z > 0.0 {
                let l = z.sqrt();
                return [v[0] / l, v[1] / l, v[2] / l];
            }
            return *v;
        }
        em_dot::normalized3f(v)
    }

    /// `a.cross(b)` (eigen-min geometry/ortho_methods.rs).
    #[inline]
    pub fn cross3(a: &Vec3d, b: &Vec3d) -> Vec3d {
        from_v3(eigen_min::geometry::ortho_methods::cross3(&v3(a), &v3(b)))
    }

    /// `m.trace()` of a 3x3 matrix (eigen-min core/redux.rs).
    #[inline]
    pub fn trace3(m: &Matrix3d) -> f64 {
        eigen_min::core::redux::trace3(&to_arr3(m))
    }

    /// `a.isApprox(b)` of two 3x3 matrices (eigen-min core/fuzzy.rs).
    pub fn is_approx3(a: &Matrix3d, b: &Matrix3d) -> bool {
        em_fuzzy::is_approx3(&to_arr3(a), &to_arr3(b))
    }

    /// `m.isDiagonal()` (eigen-min core/fuzzy.rs).
    pub fn is_diagonal3(m: &Matrix3d) -> bool {
        em_fuzzy::is_diagonal3(&to_arr3(m))
    }

    /// Eigen's `numext::hypot` (eigen-min core/math_functions.rs).
    pub fn hypot(x: f64, y: f64) -> f64 {
        em_math::hypot(x, y)
    }

    /// `MatrixBase::eulerAngles(a0, a1, a2)` of a 3x3 matrix (eigen-min geometry/euler_angles.rs).
    pub fn euler_angles(m: &Matrix3d, a0: usize, a1: usize, a2: usize) -> Vec3d {
        if eigen_3_3_transforms() {
            return from_v3(em_euler::euler_angles_3_3(&to_arr3(m), a0, a1, a2));
        }
        from_v3(em_euler::euler_angles(&to_arr3(m), a0, a1, a2))
    }

    /// `Eigen::Quaterniond`, its coefficients in Eigen's order (x, y, z, w); the arithmetic is eigen-min's
    /// geometry/quaternion.rs.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct Quaterniond {
        pub x: f64,
        pub y: f64,
        pub z: f64,
        pub w: f64,
    }

    impl Quaterniond {
        #[inline]
        fn em(&self) -> em_quat::Quaterniond {
            em_quat::Quaterniond { x: self.x, y: self.y, z: self.z, w: self.w }
        }
        #[inline]
        fn of(q: em_quat::Quaterniond) -> Self {
            Quaterniond { x: q.x, y: q.y, z: q.z, w: q.w }
        }

        pub fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
            Quaterniond { x, y, z, w }
        }

        pub fn identity() -> Self {
            Self::of(em_quat::Quaterniond::identity())
        }

        /// `Quaterniond(AngleAxisd(angle, axis))`.
        pub fn from_angle_axis(angle: f64, axis: &Vec3d) -> Self {
            Self::of(em_quat::Quaterniond::from_angle_axis(angle, &v3(axis)))
        }

        /// `Quaterniond(const Matrix3d &)`.
        pub fn from_rotation_matrix(mat: &Matrix3d) -> Self {
            Self::of(em_quat::Quaterniond::from_rotation_matrix(&to_arr3(mat)))
        }

        /// `a * b`. EIGEN_3_3_TRANSFORMS (faithful): the generic product of the engine built with Eigen 3.3; `=0`:
        /// the packet product of Eigen 5 for every engine.
        pub fn mul(&self, b: &Quaterniond) -> Quaterniond {
            if eigen_3_3_transforms() {
                return Self::of(self.em().mul_3_3(&b.em()));
            }
            Self::of(self.em().mul(&b.em()))
        }

        /// `toRotationMatrix()`.
        pub fn to_rotation_matrix(&self) -> Matrix3d {
            from_arr3(&self.em().to_rotation_matrix())
        }

        /// `coeffs().squaredNorm()`.
        pub fn squared_norm(&self) -> f64 {
            self.em().squared_norm()
        }

        /// `normalize()`.
        pub fn normalize(&mut self) {
            let mut q = self.em();
            q.normalize();
            *self = Self::of(q);
        }

        /// `vec()`.
        pub fn vec(&self) -> Vec3d {
            Vec3d::new(self.x, self.y, self.z)
        }

        /// `setFromTwoVectors(a, b)`.
        pub fn set_from_two_vectors(a: &Vec3d, b: &Vec3d) -> Self {
            if eigen_3_3_dot() {
                return Self::of(em_quat::Quaterniond::set_from_two_vectors_3_3(&v3(a), &v3(b)));
            }
            Self::of(em_quat::Quaterniond::set_from_two_vectors(&v3(a), &v3(b)))
        }
    }

    /// `Eigen::AngleAxisd` (eigen-min geometry/angle_axis.rs).
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct AngleAxisd {
        pub angle: f64,
        pub axis: Vec3d,
    }

    impl AngleAxisd {
        #[inline]
        fn em(&self) -> em_aa::AngleAxisd {
            em_aa::AngleAxisd { angle: self.angle, axis: v3(&self.axis) }
        }
        #[inline]
        fn of(a: em_aa::AngleAxisd) -> Self {
            AngleAxisd { angle: a.angle, axis: from_v3(a.axis) }
        }

        pub fn new(angle: f64, axis: Vec3d) -> Self {
            AngleAxisd { angle, axis }
        }

        /// `AngleAxis::operator=(const QuaternionBase &)`.
        pub fn from_quaternion(q: &Quaterniond) -> Self {
            Self::of(em_aa::AngleAxisd::from_quaternion(&q.em()))
        }

        /// `AngleAxisd(const Matrix3d &)`.
        pub fn from_rotation_matrix(m: &Matrix3d) -> Self {
            Self::of(em_aa::AngleAxisd::from_rotation_matrix(&to_arr3(m)))
        }

        /// `toRotationMatrix()`.
        pub fn to_rotation_matrix(&self) -> Matrix3d {
            from_arr3(&self.em().to_rotation_matrix())
        }
    }

    /// `Vec3d::stableNorm()` (eigen-min core/stable_norm.rs).
    pub fn stable_norm3(v: &Vec3d) -> f64 {
        eigen_min::core::stable_norm::stable_norm3(&v3(v))
    }

    /// The rotation of `Transform::rotate(AngleAxisd(z, UnitZ) * AngleAxisd(y, UnitY) * AngleAxisd(x, UnitX))`.
    pub fn zyx_quaternion(rotation: &Vec3d) -> Quaterniond {
        if eigen_3_3_transforms() {
            return Quaterniond::of(em_quat::zyx_quaternion_3_3(&v3(rotation)));
        }
        Quaterniond::of(em_quat::zyx_quaternion(&v3(rotation)))
    }

    /// `JacobiSVD<Matrix3d, ComputeFullU | ComputeFullV>(m)`: `(U, V, singular values)` (eigen-min svd/jacobi_svd.rs).
    pub fn jacobi_svd3(matrix: &Matrix3d) -> (Matrix3d, Matrix3d, Vec3d) {
        let (u, v, sv) = eigen_min::svd::jacobi_svd::jacobi_svd3(&to_arr3(matrix));
        (from_arr3(&u), from_arr3(&v), from_v3(sv))
    }

    /// `Transform::computeRotationScaling(&rotation, &scaling)` of the linear part (eigen-min geometry/transform.rs).
    /// EIGEN_3_3_TRANSFORMS (faithful): that of the engine built with Eigen 3.3; `=0`: that of Eigen 5 for every engine.
    pub fn compute_rotation_scaling(lin: &Matrix3d) -> (Matrix3d, Matrix3d) {
        let (r, s) = if eigen_3_3_transforms() {
            em_tr::compute_rotation_scaling_3_3(&to_arr3(lin))
        } else {
            em_tr::compute_rotation_scaling(&to_arr3(lin))
        };
        (from_arr3(&r), from_arr3(&s))
    }

    /// The third column of V of the 2x3 JacobiSVD of Quaternion.h setFromTwoVectors (eigen-min svd/jacobi_svd.rs).
    pub fn jacobi_svd_2x3_v_col2(v0: &Vec3d, v1: &Vec3d) -> Vec3d {
        from_v3(eigen_min::svd::jacobi_svd::jacobi_svd_2x3_v_col2(&v3(v0), &v3(v1)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn test_orient() {
        let a = Point::new(0, 0);
        let b = Point::new(10, 0);
        let c = Point::new(10, 10);
        assert_eq!(orient(&a, &b, &c), Orientation::OrientationCcw);
        let d = Point::new(10, -10);
        assert_eq!(orient(&a, &b, &d), Orientation::OrientationCw);
        let e = Point::new(20, 0);
        assert_eq!(orient(&a, &b, &e), Orientation::OrientationColinear);
    }

    #[test]
    fn test_rad2deg_deg2rad() {
        assert!(approx(rad2deg(std::f64::consts::PI), 180.0));
        assert!(approx(deg2rad(180.0), std::f64::consts::PI));
    }

    #[test]
    fn test_translation_transform() {
        let t = translation_transform(&Vec3d::new(1.0, 2.0, 3.0));
        assert!(approx(t[(0, 3)], 1.0));
        assert!(approx(t[(1, 3)], 2.0));
        assert!(approx(t[(2, 3)], 3.0));
    }

    #[test]
    fn test_assemble_identity() {
        let t = assemble_transform(
            &Vec3d::new(0.0, 0.0, 0.0),
            &Vec3d::new(0.0, 0.0, 0.0),
            &Vec3d::new(1.0, 1.0, 1.0),
            &Vec3d::new(1.0, 1.0, 1.0),
        );
        assert!(t.relative_eq(&Transform3d::identity(), 1e-12, 1e-12));
    }

    #[test]
    fn test_transformation_offset_roundtrip() {
        let mut tr = Transformation::new();
        tr.set_offset(&Vec3d::new(5.0, -3.0, 2.0));
        let o = tr.get_offset();
        assert!(approx(o.x, 5.0) && approx(o.y, -3.0) && approx(o.z, 2.0));
    }

    #[test]
    fn test_transformation_scaling_roundtrip() {
        let mut tr = Transformation::new();
        tr.set_scaling_factor(&Vec3d::new(2.0, 3.0, 4.0));
        let s = tr.get_scaling_factor();
        assert!(approx(s.x, 2.0) && approx(s.y, 3.0) && approx(s.z, 4.0));
    }

    #[test]
    fn test_is_rotation_ninety_degrees() {
        assert!(is_rotation_ninety_degrees_angle(0.0));
        assert!(is_rotation_ninety_degrees_angle(std::f64::consts::FRAC_PI_2));
        assert!(is_rotation_ninety_degrees_angle(std::f64::consts::PI));
        assert!(!is_rotation_ninety_degrees_angle(0.5));
    }

    #[test]
    fn test_transform3d_from_string() {
        let s = "1 0 0 0 0 1 0 0 0 0 1 0 5 6 7 1";
        let t = transform3d_from_string(s);
        // C++ reads row-major into transform(r,c). So transform(3,0)=5 etc.
        assert!(approx(t[(3, 0)], 5.0));
        assert!(approx(t[(3, 1)], 6.0));
        assert!(approx(t[(3, 2)], 7.0));
    }
}

// ===========================================================================
// Geometry.hpp / Geometry.cpp free functions under their C++ names (R952).
// Vec2d here is the crate's `PointF` (BoundingBoxf's corner type); the Eigen
// 2-vector reductions (squaredNorm, dot) are one packet multiply and a
// horizontal add at the pin (NEON, two doubles), so they are not fused.
// Verified by tests/geometry_cpp_names_native_parity.rs.
// ===========================================================================

type GVec2d = crate::geometry::PointF;

/// Geometry.cpp:28-33 `bool directions_parallel(double angle1, double angle2, double max_diff = 0)`
pub fn directions_parallel(angle1: f64, angle2: f64, mut max_diff: f64) -> bool {
    let diff = (angle1 - angle2).abs();
    max_diff += EPSILON;
    diff < max_diff || (diff - std::f64::consts::PI).abs() < max_diff
}

/// Geometry.cpp:35-40 `bool directions_perpendicular(double angle1, double angle2, double max_diff = 0)`
pub fn directions_perpendicular(angle1: f64, angle2: f64, mut max_diff: f64) -> bool {
    let diff = (angle1 - angle2).abs();
    max_diff += EPSILON;
    let pi = std::f64::consts::PI;
    (diff - 0.5 * pi).abs() < max_diff || (diff - 1.5 * pi).abs() < max_diff
}

/// Geometry.cpp:52-57 `double rad2deg_dir(double angle)`; rad2deg is `T(180.0) * angle / T(PI)` (Geometry.hpp:293).
pub fn rad2deg_dir(mut angle: f64) -> f64 {
    let pi = std::f64::consts::PI;
    angle = if angle < pi { -angle + pi / 2.0 } else { angle + pi / 2.0 };
    if angle < 0.0 {
        angle += pi;
    }
    180.0 * angle / pi
}

/// Geometry.cpp:72-75 `double linint(double value, double oldmin, double oldmax, double newmin, double newmax)`
pub fn linint(value: f64, oldmin: f64, oldmax: f64, newmin: f64, newmax: f64) -> f64 {
    (value - oldmin) * (newmax - newmin) / (oldmax - oldmin) + newmin
}

/// Geometry.hpp:117-167 `bool segments_intersect(const Point &ip1, const Point &ip2, const Point &jp1, const Point &jp2)`.
/// The differences are taken in coord_t (int32 at the pin) and cast to int64 for the cross products.
pub fn segments_intersect(ip1: &Point, ip2: &Point, jp1: &Point, jp2: &Point) -> bool {
    // Geometry.hpp:124-137
    let segments_could_intersect = |ip1: &Point, ip2: &Point, jp1: &Point, jp2: &Point| -> (i32, i32) {
        let d = |a: &Point, b: &Point| -> (i64, i64) {
            (((a.x as i32).wrapping_sub(b.x as i32)) as i64, ((a.y as i32).wrapping_sub(b.y as i32)) as i64)
        };
        let iv = d(ip2, ip1);
        let vij1 = d(jp1, ip1);
        let vij2 = d(jp2, ip1);
        let tij1 = iv.0 * vij1.1 - iv.1 * vij1.0;
        let tij2 = iv.0 * vij2.1 - iv.1 * vij2.0;
        let sg = |t: i64| if t > 0 { 1 } else if t < 0 { -1 } else { 0 };
        (sg(tij1), sg(tij2))
    };
    // Geometry.hpp:139-142
    let sign1 = segments_could_intersect(ip1, ip2, jp1, jp2);
    let sign2 = segments_could_intersect(jp1, jp2, ip1, ip2);
    let test1 = sign1.0 * sign1.1;
    let test2 = sign2.0 * sign2.1;
    // Geometry.hpp:143-165
    if test1 <= 0 && test2 <= 0 {
        if test1 != 0 || test2 != 0 {
            return true;
        }
        if sign1.0 == 0 && sign1.1 == 0 {
            // Geometry.hpp:152-163: collinear, project on the longer coordinate of vi.
            let vi = ((ip2.x as i32).wrapping_sub(ip1.x as i32), (ip2.y as i32).wrapping_sub(ip1.y as i32));
            let axis = if vi.0.abs() > vi.1.abs() { 0 } else { 1 };
            let c = |p: &Point| if axis == 0 { p.x as i32 } else { p.y as i32 };
            let (mut i, mut j, mut k, mut l) = (c(ip1), c(ip2), c(jp1), c(jp2));
            if i > j {
                std::mem::swap(&mut i, &mut j);
            }
            if k > l {
                std::mem::swap(&mut k, &mut l);
            }
            return (k >= i && k <= j) || (i >= k && i <= l);
        }
    }
    false
}

/// Geometry.hpp:169-175 `template<typename T> T foot_pt(const T &line_pt, const T &line_dir, const T &pt)` (T = Vec2d).
pub fn foot_pt(line_pt: &GVec2d, line_dir: &GVec2d, pt: &GVec2d) -> GVec2d {
    let v = GVec2d::new(pt.x - line_pt.x, pt.y - line_pt.y);
    let l2 = line_dir.x * line_dir.x + line_dir.y * line_dir.y;
    let t = if l2 == 0.0 { 0.0 } else { (v.x * line_dir.x + v.y * line_dir.y) / l2 };
    GVec2d::new(line_pt.x + line_dir.x * t, line_pt.y + line_dir.y * t)
}

/// Geometry.hpp:182-185 `ray_point_distance_squared(const T &ray_pt, const T &ray_dir, const T &pt)` (T = Vec2d).
pub fn ray_point_distance_squared(ray_pt: &GVec2d, ray_dir: &GVec2d, pt: &GVec2d) -> f64 {
    let f = foot_pt(ray_pt, ray_dir, pt);
    let (dx, dy) = (f.x - pt.x, f.y - pt.y);
    dx * dx + dy * dy
}

/// Geometry.hpp:187-190 `ray_point_distance(const T &ray_pt, const T &ray_dir, const T &pt)` (T = Vec2d).
pub fn ray_point_distance(ray_pt: &GVec2d, ray_dir: &GVec2d, pt: &GVec2d) -> f64 {
    ray_point_distance_squared(ray_pt, ray_dir, pt).sqrt()
}

/// The `(const Line &iline, const Point &ipt)` overloads of Geometry.hpp:177-200.
pub trait GeometryLinePoint {
    /// Geometry.hpp:177-180 `Vec2d foot_pt(const Line &iline, const Point &ipt)`
    fn foot_pt(&self, ipt: &Point) -> GVec2d;
    /// Geometry.hpp:192-195 `double ray_point_distance_squared(const Line &iline, const Point &ipt)`
    fn ray_point_distance_squared(&self, ipt: &Point) -> f64;
    /// Geometry.hpp:197-200 `double ray_point_distance(const Line &iline, const Point &ipt)`
    fn ray_point_distance(&self, ipt: &Point) -> f64;
}

impl GeometryLinePoint for crate::geometry::Line {
    fn foot_pt(&self, ipt: &Point) -> GVec2d {
        // (iline.b - iline.a) in coord_t, then cast to double.
        let dir = GVec2d::new(
            (self.b.x as i32).wrapping_sub(self.a.x as i32) as f64,
            (self.b.y as i32).wrapping_sub(self.a.y as i32) as f64,
        );
        foot_pt(&GVec2d::new(self.a.x as f64, self.a.y as f64), &dir, &GVec2d::new(ipt.x as f64, ipt.y as f64))
    }
    fn ray_point_distance_squared(&self, ipt: &Point) -> f64 {
        let f = GeometryLinePoint::foot_pt(self, ipt);
        let (dx, dy) = (f.x - ipt.x as f64, f.y - ipt.y as f64);
        dx * dx + dy * dy
    }
    fn ray_point_distance(&self, ipt: &Point) -> f64 {
        GeometryLinePoint::ray_point_distance_squared(self, ipt).sqrt()
    }
}

/// Geometry.hpp:202-252 `liang_barsky_line_clipping_interval(x0, v, bbox, out_interval)` (T = double).
pub fn liang_barsky_line_clipping_interval(
    x0: &GVec2d,
    v: &GVec2d,
    bbox: &crate::bounding_box::BoundingBoxf,
    out_interval: &mut (f64, f64),
) -> bool {
    let mut t0 = 0.0f64;
    let mut t1 = 1.0f64;
    let mut clip_side = |p: f64, q: f64| -> bool {
        if p == 0.0 {
            if q < 0.0 {
                return false;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    return false;
                }
                if r > t0 {
                    t0 = r;
                }
            } else {
                if r < t0 {
                    return false;
                }
                if r < t1 {
                    t1 = r;
                }
            }
        }
        true
    };
    if clip_side(-v.x, -bbox.min.x + x0.x)
        && clip_side(v.x, bbox.max.x - x0.x)
        && clip_side(-v.y, -bbox.min.y + x0.y)
        && clip_side(v.y, bbox.max.y - x0.y)
    {
        out_interval.0 = t0;
        out_interval.1 = t1;
        return true;
    }
    false
}

/// Geometry.hpp:254-271 `liang_barsky_line_clipping(Vec2d &x0, Vec2d &x1, const BoundingBoxf &bbox)` (in place).
pub fn liang_barsky_line_clipping(x0: &mut GVec2d, x1: &mut GVec2d, bbox: &crate::bounding_box::BoundingBoxf) -> bool {
    let v = GVec2d::new(x1.x - x0.x, x1.y - x0.y);
    let mut interval = (0.0f64, 0.0f64);
    if liang_barsky_line_clipping_interval(x0, &v, bbox, &mut interval) {
        *x1 = GVec2d::new(x0.x + interval.1 * v.x, x0.y + interval.1 * v.y);
        *x0 = GVec2d::new(x0.x + interval.0 * v.x, x0.y + interval.0 * v.y);
        return true;
    }
    false
}

/// Geometry.hpp:273-288 `liang_barsky_line_clipping(x0src, x1src, bbox, x0clip, x1clip)`.
pub trait LiangBarskyLineClippingSrc {
    fn liang_barsky_line_clipping(
        &self,
        bbox: &crate::bounding_box::BoundingBoxf,
        x0clip: &mut GVec2d,
        x1clip: &mut GVec2d,
    ) -> bool;
}

impl LiangBarskyLineClippingSrc for (GVec2d, GVec2d) {
    fn liang_barsky_line_clipping(
        &self,
        bbox: &crate::bounding_box::BoundingBoxf,
        x0clip: &mut GVec2d,
        x1clip: &mut GVec2d,
    ) -> bool {
        *x0clip = self.0;
        *x1clip = self.1;
        liang_barsky_line_clipping(x0clip, x1clip, bbox)
    }
}

/// The two `is_rotation_ninety_degrees` overloads (Geometry.hpp:511-524) under the C++ name.
pub trait IsRotationNinetyDegrees {
    fn is_rotation_ninety_degrees(&self) -> bool;
}

impl IsRotationNinetyDegrees for f64 {
    /// Geometry.hpp:512-518 `bool is_rotation_ninety_degrees(double a)`
    fn is_rotation_ninety_degrees(&self) -> bool {
        is_rotation_ninety_degrees_angle(*self)
    }
}

impl IsRotationNinetyDegrees for Vec3d {
    /// Geometry.hpp:521-524 `bool is_rotation_ninety_degrees(const Vec3d &rotation)`
    fn is_rotation_ninety_degrees(&self) -> bool {
        is_rotation_ninety_degrees(self)
    }
}

/// The normal argument of [`transform_normal`]: `const Vec3d &normal` (Geometry.hpp:382) or
/// `const Vec3f &normal`, which Geometry.hpp:390-393 converts with `normal.cast<double>()`.
pub trait TransformNormalArg {
    /// `transform_normal(transform, normal)` of the argument's type.
    fn transform_normal(&self, transform: &Transform3d) -> Vec3d;
}

impl TransformNormalArg for Vec3d {
    /// Geometry.hpp:382-387 `Vec3d transform_normal(const Transform3d &transform, const Vec3d &normal)`.
    fn transform_normal(&self, transform: &Transform3d) -> Vec3d {
        transform_normal_vec3d(transform, self)
    }
}

impl TransformNormalArg for Vector3<f32> {
    /// Geometry.hpp:390-393 `Vec3d transform_normal(const Transform3d &transform, const Vec3f &normal)`:
    /// `transform_normal(transform, Vec3d(normal.cast<double>()))`.
    fn transform_normal(&self, transform: &Transform3d) -> Vec3d {
        transform_normal_vec3d(transform, &Vec3d::new(self.x as f64, self.y as f64, self.z as f64))
    }
}

/// Geometry.hpp:382-387 `Vec3d transform_normal(const Transform3d &transform, const Vec3d &normal)`
/// and Geometry.hpp:390-393 (the `Vec3f` overload, through [`TransformNormalArg`]): the world-space
/// unit normal, `transform.linear().inverse().transpose() * normal` normalized, zero when its
/// length is below EPSILON. Eigen as the pin's build evaluates it (measured against the pin,
/// tests/transform_normal_native_parity.rs): the 3x3 inverse of InverseImpl.h
/// (`eigen::mat3_inverse`); each coefficient of the transposed inverse times the vector as the
/// redux of a contiguous row, a packet of the first two products then the third added,
/// `(e0 + e1) + e2`, nothing fused.
pub fn transform_normal<N: TransformNormalArg>(transform: &Transform3d, normal: &N) -> Vec3d {
    TransformNormalArg::transform_normal(normal, transform)
}

/// The body of Geometry.hpp:382-387 (see [`transform_normal`]).
fn transform_normal_vec3d(transform: &Transform3d, normal: &Vec3d) -> Vec3d {
    let normal = *normal;
    let inv = eigen::mat3_inverse(&eigen::linear(transform));
    // Geometry.hpp:384: row i of the transpose is column i of the inverse.
    let row = |i: usize| (inv[(0, i)] * normal.x + inv[(1, i)] * normal.y) + inv[(2, i)] * normal.z;
    let n = Vec3d::new(row(0), row(1), row(2));
    // Geometry.hpp:385 `n.norm()`: the same redux over the squares.
    let len = ((n.x * n.x + n.y * n.y) + n.z * n.z).sqrt();
    // Geometry.hpp:386
    if len < EPSILON {
        Vec3d::zeros()
    } else {
        Vec3d::new(n.x / len, n.y / len, n.z / len)
    }
}

/// Geometry.cpp:284-291 `template<typename T> T dist(const boost::polygon::point_data<T> &p1, const
/// boost::polygon::point_data<T> &p2)` for `T = double`: `sqrt(dx*dx + dy*dy)`, the sum contracted by clang
/// (`fma(dx, dx, dy*dy)`).
pub fn dist(p1: &crate::geometry::PointF, p2: &crate::geometry::PointF) -> f64 {
    let dx = p2.x - p1.x;
    let dy = p2.y - p1.y;
    dx.mul_add(dx, dy * dy).sqrt()
}

/// Geometry.cpp:293-304 `project_point_to_segment(segment_type &seg, point_type &px)` for
/// `boost::polygon::segment_data<double>` / `point_data<double>` (`low(seg)`, `high(seg)`: the endpoints as stored):
/// `t = (dir . dproj) / (dir . dir)` and `p0 + t * dir`, each sum contracted by clang. The assert on t is compiled out.
pub fn project_point_to_segment(seg: &(crate::geometry::PointF, crate::geometry::PointF), px: &crate::geometry::PointF) -> crate::geometry::PointF {
    let (p0, p1) = (&seg.0, &seg.1);
    let dir = (p1.x - p0.x, p1.y - p0.y);
    let dproj = (px.x - p0.x, px.y - p0.y);
    let t = dir.0.mul_add(dproj.0, dir.1 * dproj.1) / dir.0.mul_add(dir.0, dir.1 * dir.1);
    crate::geometry::PointF::new(t.mul_add(dir.0, p0.x), t.mul_add(dir.1, p0.y))
}
