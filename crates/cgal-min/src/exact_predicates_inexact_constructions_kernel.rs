//! CGAL/Exact_predicates_inexact_constructions_kernel.h (CGAL 5.4): `Epick`, the kernel
//! `Filtered_kernel_adaptor<Type_equality_wrapper<Simple_cartesian<double>::Base<Epick>::Type, Epick>, true>`
//! (Exact_predicates_inexact_constructions_kernel.h:29-39). Its predicates run the static filter
//! (Filtered_kernel/internal/Static_filters/Static_filters.h:106-178), then `Filtered_predicate`
//! (Filtered_predicate.h): the interval stage ([`crate::interval_nt`]) and the exact stage
//! ([`crate::mpzf`]). Only what libslic3r reaches is here (see the crate's inventory).

use crate::interval_nt::Interval_nt;
use crate::kernel_ft_c2::{orientation_c2, side_of_oriented_circle_c2, Nt};
use crate::kernel_ft_c3::orientation_c3;
use crate::mpzf::Mpzf;
use crate::r#enum::{compare_f64, Comparison_result, Orientation, Oriented_side, EQUAL};
use crate::static_filters;

/// `Epick::Point_2`: two doubles (Cartesian/Point_2.h over `Simple_cartesian<double>`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Point_2 {
    pub x: f64,
    pub y: f64,
}

impl Point_2 {
    pub fn new(x: f64, y: f64) -> Self {
        Point_2 { x, y }
    }
    pub fn x(&self) -> f64 {
        self.x
    }
    pub fn y(&self) -> f64 {
        self.y
    }
}

/// `Epick::Point_3`: three doubles.
pub type Point_3 = [f64; 3];

/// Filtered_predicate.h, `Filtered_predicate::operator()`: the interval stage, and the exact stage
/// when the interval answer is uncertain.
fn filtered<F, E>(interval: F, exact: E) -> Orientation
where
    F: FnOnce() -> Option<Orientation>,
    E: FnOnce() -> Option<Orientation>,
{
    if let Some(r) = interval() {
        return r;
    }
    exact().expect("the exact stage always answers")
}

fn orientation_2_nt<T: Nt>(p: &Point_2, q: &Point_2, r: &Point_2) -> Option<Orientation> {
    orientation_c2(&T::from_f64(p.x), &T::from_f64(p.y), &T::from_f64(q.x), &T::from_f64(q.y), &T::from_f64(r.x), &T::from_f64(r.y))
}

/// `Epick::Orientation_2()(p, q, r)`, `CGAL::orientation(p, q, r)` for points of Epick:
/// Static_filters/Orientation_2.h:40-92, then Cartesian/function_objects.h `Orientation_2` =
/// kernel_ftC2.h:403-408 in `Interval_nt` and exactly.
pub fn orientation_2(p: &Point_2, q: &Point_2, r: &Point_2) -> Orientation {
    if let Some(o) = static_filters::orientation_2(p.x, p.y, q.x, q.y, r.x, r.y) {
        return o;
    }
    filtered(|| orientation_2_nt::<Interval_nt>(p, q, r), || orientation_2_nt::<Mpzf>(p, q, r))
}

fn side_of_oriented_circle_2_nt<T: Nt>(p: &Point_2, q: &Point_2, r: &Point_2, t: &Point_2) -> Option<Oriented_side> {
    side_of_oriented_circle_c2(
        &T::from_f64(p.x),
        &T::from_f64(p.y),
        &T::from_f64(q.x),
        &T::from_f64(q.y),
        &T::from_f64(r.x),
        &T::from_f64(r.y),
        &T::from_f64(t.x),
        &T::from_f64(t.y),
    )
}

/// `Epick::Side_of_oriented_circle_2()(p, q, r, t)`: Static_filters/Side_of_oriented_circle_2.h:30-103,
/// then kernel_ftC2.h:479-501 in `Interval_nt` and exactly.
pub fn side_of_oriented_circle_2(p: &Point_2, q: &Point_2, r: &Point_2, t: &Point_2) -> Oriented_side {
    if let Some(o) = static_filters::side_of_oriented_circle_2(p.x, p.y, q.x, q.y, r.x, r.y, t.x, t.y) {
        return o;
    }
    filtered(|| side_of_oriented_circle_2_nt::<Interval_nt>(p, q, r, t), || side_of_oriented_circle_2_nt::<Mpzf>(p, q, r, t))
}

fn orientation_3_nt<T: Nt>(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> Option<Orientation> {
    let c = |a: &Point_3| [T::from_f64(a[0]), T::from_f64(a[1]), T::from_f64(a[2])];
    let (p, q, r, s) = (c(p), c(q), c(r), c(s));
    orientation_c3([&p[0], &p[1], &p[2]], [&q[0], &q[1], &q[2]], [&r[0], &r[1], &r[2]], [&s[0], &s[1], &s[2]])
}

/// `Epick::Orientation_3()(p, q, r, s)`, `CGAL::orientation(p, q, r, s)`:
/// Static_filters/Orientation_3.h:40-139, then kernel_ftC3.h:113-124 in `Interval_nt` and exactly.
pub fn orientation_3(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> Orientation {
    if let Some(o) = static_filters::orientation_3(*p, *q, *r, *s) {
        return o;
    }
    filtered(|| orientation_3_nt::<Interval_nt>(p, q, r, s), || orientation_3_nt::<Mpzf>(p, q, r, s))
}

/// `Epick::Less_x_2()(p, q)`: Cartesian/function_objects.h `Less_x_2`, `p.x() < q.x()`.
pub fn less_x_2(p: &Point_2, q: &Point_2) -> bool {
    p.x < q.x
}

/// `Epick::Less_y_2()(p, q)`: Cartesian/function_objects.h `Less_y_2`, `p.y() < q.y()`.
pub fn less_y_2(p: &Point_2, q: &Point_2) -> bool {
    p.y < q.y
}

/// `Epick::Compare_x_2()(p, q)`: `CGAL::compare(p.x(), q.x())`.
pub fn compare_x_2(p: &Point_2, q: &Point_2) -> Comparison_result {
    compare_f64(p.x, q.x)
}

/// `Epick::Compare_y_2()(p, q)`: `CGAL::compare(p.y(), q.y())`.
pub fn compare_y_2(p: &Point_2, q: &Point_2) -> Comparison_result {
    compare_f64(p.y, q.y)
}

/// `Epick::Compare_xy_2()(p, q)`: Cartesian/function_objects.h `Compare_xy_2` = kernel_ftC2.h
/// `compare_lexicographically_xyC2`: x first, then y.
pub fn compare_xy_2(p: &Point_2, q: &Point_2) -> Comparison_result {
    let c = compare_f64(p.x, q.x);
    if c != EQUAL {
        return c;
    }
    compare_f64(p.y, q.y)
}

fn orientation_c2_nt<T: Nt>(px: f64, py: f64, qx: f64, qy: f64, rx: f64, ry: f64) -> Option<Orientation> {
    orientation_c2(&T::from_f64(px), &T::from_f64(py), &T::from_f64(qx), &T::from_f64(qy), &T::from_f64(rx), &T::from_f64(ry))
}

/// `orientationC2` of three projected points, filtered (interval, then exact)
fn orientation_c2_filtered(px: f64, py: f64, qx: f64, qy: f64, rx: f64, ry: f64) -> Orientation {
    filtered(|| orientation_c2_nt::<Interval_nt>(px, py, qx, qy, rx, ry), || orientation_c2_nt::<Mpzf>(px, py, qx, qy, rx, ry))
}

/// `Sign * Sign` (enum.h `operator*`)
fn sign_mul(a: Orientation, b: Orientation) -> Orientation {
    use crate::r#enum::Sign;
    match (a, b) {
        (Sign::ZERO, _) | (_, Sign::ZERO) => Sign::ZERO,
        (Sign::POSITIVE, s) => s,
        (Sign::NEGATIVE, Sign::POSITIVE) => Sign::NEGATIVE,
        (Sign::NEGATIVE, Sign::NEGATIVE) => Sign::POSITIVE,
    }
}

/// `Epick::Coplanar_orientation_3()(p, q, r)`: kernel_ftC3.h:197-211 `coplanar_orientationC3` of
/// three points: the orientation of the projection on the xy plane, or when that is collinear on
/// the yz plane, or then on the xz plane; each `orientationC2` filtered (an exact evaluation of
/// each sign gives what CGAL's `Filtered_predicate` of the whole function gives)
pub fn coplanar_orientation_3(p: &Point_3, q: &Point_3, r: &Point_3) -> Orientation {
    let oxy_pqr = orientation_c2_filtered(p[0], p[1], q[0], q[1], r[0], r[1]);
    if oxy_pqr != crate::r#enum::COLLINEAR {
        return oxy_pqr;
    }
    let oyz_pqr = orientation_c2_filtered(p[1], p[2], q[1], q[2], r[1], r[2]);
    if oyz_pqr != crate::r#enum::COLLINEAR {
        return oyz_pqr;
    }
    orientation_c2_filtered(p[0], p[2], q[0], q[2], r[0], r[2])
}

/// `Epick::Coplanar_orientation_3()(p, q, r, s)`: kernel_ftC3.h:172-192 `coplanar_orientationC3`
/// of four points: whether `r` and `s` are on the same side of the line `pq` (POSITIVE), on it
/// (COLLINEAR) or on opposite sides (NEGATIVE), in the first projection where `p`, `q`, `r` are not
/// collinear
pub fn coplanar_orientation_3_4(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> Orientation {
    let oxy_pqr = orientation_c2_filtered(p[0], p[1], q[0], q[1], r[0], r[1]);
    if oxy_pqr != crate::r#enum::COLLINEAR {
        return sign_mul(oxy_pqr, orientation_c2_filtered(p[0], p[1], q[0], q[1], s[0], s[1]));
    }
    let oyz_pqr = orientation_c2_filtered(p[1], p[2], q[1], q[2], r[1], r[2]);
    if oyz_pqr != crate::r#enum::COLLINEAR {
        return sign_mul(oyz_pqr, orientation_c2_filtered(p[1], p[2], q[1], q[2], s[1], s[2]));
    }
    let oxz_pqr = orientation_c2_filtered(p[0], p[2], q[0], q[2], r[0], r[2]);
    sign_mul(oxz_pqr, orientation_c2_filtered(p[0], p[2], q[0], q[2], s[0], s[2]))
}

fn collinear_3_nt<T: Nt>(p: &Point_3, q: &Point_3, r: &Point_3) -> Option<bool> {
    use crate::kernel_ft_c2::sign_of_determinant_2;
    use crate::r#enum::Sign;
    let c = |a: f64| T::from_f64(a);
    let dpx = c(p[0]).sub(&c(r[0]));
    let dqx = c(q[0]).sub(&c(r[0]));
    let dpy = c(p[1]).sub(&c(r[1]));
    let dqy = c(q[1]).sub(&c(r[1]));
    if sign_of_determinant_2(&dpx, &dqx, &dpy, &dqy)? != Sign::ZERO {
        return Some(false);
    }
    let dpz = c(p[2]).sub(&c(r[2]));
    let dqz = c(q[2]).sub(&c(r[2]));
    // CGAL_AND: certain once one side is certainly false
    let a = sign_of_determinant_2(&dpx, &dqx, &dpz, &dqz).map(|s| s == Sign::ZERO);
    let b = sign_of_determinant_2(&dpy, &dqy, &dpz, &dqz).map(|s| s == Sign::ZERO);
    match (a, b) {
        (Some(false), _) | (_, Some(false)) => Some(false),
        (Some(true), Some(true)) => Some(true),
        _ => None,
    }
}

/// `Epick::Collinear_3()(p, q, r)`, `CGAL::collinear(p, q, r)`: kernel_ftC3.h:95-110
/// `collinearC3` in `Interval_nt` and exactly
pub fn collinear_3(p: &Point_3, q: &Point_3, r: &Point_3) -> bool {
    if let Some(b) = collinear_3_nt::<Interval_nt>(p, q, r) {
        return b;
    }
    collinear_3_nt::<Mpzf>(p, q, r).expect("the exact stage always answers")
}

fn compare_slope_3_nt<T: Nt>(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> Option<Comparison_result> {
    use crate::r#enum::SMALLER;
    let c = |a: f64| T::from_f64(a);
    let sq = |a: &T| a.mul(a);
    let sign_pq = T::compare(&c(q[2]), &c(p[2]))?;
    let sign_rs = T::compare(&c(s[2]), &c(r[2]))?;

    if sign_pq != sign_rs {
        return Some(compare_f64(sign_pq.as_i32() as f64, sign_rs.as_i32() as f64));
    }

    if sign_pq == EQUAL && sign_rs == EQUAL {
        return Some(EQUAL);
    }

    let lhs = sq(&c(p[2]).sub(&c(q[2]))).mul(&sq(&c(r[0]).sub(&c(s[0]))).add(&sq(&c(r[1]).sub(&c(s[1])))));
    let rhs = sq(&c(r[2]).sub(&c(s[2]))).mul(&sq(&c(p[0]).sub(&c(q[0]))).add(&sq(&c(p[1]).sub(&c(q[1])))));
    let res = T::compare(&lhs, &rhs)?;
    Some(if sign_pq == SMALLER { res.opposite() } else { res })
}

/// `Epick::Compare_slope_3()(p, q, r, s)`: Kernel/function_objects.h (CommonKernelFunctors)
/// `Compare_slope_3`, the slope of `pq` against the slope of `rs` (the signs of the z steps, then
/// the squared slopes compared as products), through `Filtered_predicate`: `Interval_nt`, then
/// exactly (the sign of the exact evaluation is unique)
pub fn compare_slope_3(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> Comparison_result {
    filtered(|| compare_slope_3_nt::<Interval_nt>(p, q, r, s), || compare_slope_3_nt::<Mpzf>(p, q, r, s))
}

/// `CGAL::coplanar(p, q, r, s)` (Kernel/global_functions_3.h): `orientation(p, q, r, s) == COPLANAR`
pub fn coplanar(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> bool {
    orientation_3(p, q, r, s) == crate::r#enum::COPLANAR
}

fn side_of_oriented_sphere_3_nt<T: Nt>(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3, t: &Point_3) -> Option<Oriented_side> {
    let c = |a: &Point_3| [T::from_f64(a[0]), T::from_f64(a[1]), T::from_f64(a[2])];
    let (p, q, r, s, t) = (c(p), c(q), c(r), c(s), c(t));
    crate::kernel_ft_c3::side_of_oriented_sphere_c3([&p[0], &p[1], &p[2]], [&q[0], &q[1], &q[2]], [&r[0], &r[1], &r[2]], [&s[0], &s[1], &s[2]], [&t[0], &t[1], &t[2]])
}

/// `Epick::Side_of_oriented_sphere_3()(p, q, r, s, t)`: kernel_ftC3.h:333-363
/// `side_of_oriented_sphereC3` through `Filtered_predicate` (the static filter of
/// Static_filters/Side_of_oriented_sphere_3.h answers the same sign when it answers: the sign of the
/// exact evaluation is unique), here `Interval_nt`, then exactly
pub fn side_of_oriented_sphere_3(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3, t: &Point_3) -> Oriented_side {
    filtered(|| side_of_oriented_sphere_3_nt::<Interval_nt>(p, q, r, s, t), || side_of_oriented_sphere_3_nt::<Mpzf>(p, q, r, s, t))
}

fn coplanar_side_of_bounded_circle_3_nt<T: Nt>(p: &Point_3, q: &Point_3, r: &Point_3, t: &Point_3) -> Option<crate::r#enum::Sign> {
    let c = |a: &Point_3| [T::from_f64(a[0]), T::from_f64(a[1]), T::from_f64(a[2])];
    let (p, q, r, t) = (c(p), c(q), c(r), c(t));
    crate::kernel_ft_c3::coplanar_side_of_bounded_circle_c3([&p[0], &p[1], &p[2]], [&q[0], &q[1], &q[2]], [&r[0], &r[1], &r[2]], [&t[0], &t[1], &t[2]])
}

/// `Epick::Coplanar_side_of_bounded_circle_3()(p, q, r, t)`: kernel_ftC3.h:214-251
/// `coplanar_side_of_bounded_circleC3` (`enum_cast<Bounded_side>` of a sign) through
/// `Filtered_predicate`: `Interval_nt`, then exactly
pub fn coplanar_side_of_bounded_circle_3(p: &Point_3, q: &Point_3, r: &Point_3, t: &Point_3) -> crate::r#enum::Bounded_side {
    let s = filtered(|| coplanar_side_of_bounded_circle_3_nt::<Interval_nt>(p, q, r, t), || coplanar_side_of_bounded_circle_3_nt::<Mpzf>(p, q, r, t));
    crate::r#enum::bounded_side_from_sign(s)
}

/// `Epick::Compare_xyz_3()(p, q)`: Cartesian/function_objects.h `Compare_xyz_3` = kernel_ftC3.h
/// `compare_lexicographically_xyzC3`: x, then y, then z
pub fn compare_xyz_3(p: &Point_3, q: &Point_3) -> Comparison_result {
    let c = compare_f64(p[0], q[0]);
    if c != EQUAL {
        return c;
    }
    let c = compare_f64(p[1], q[1]);
    if c != EQUAL {
        return c;
    }
    compare_f64(p[2], q[2])
}

/// `Epick::Equal_3()(p, q)`: `p == q` coordinate by coordinate
pub fn equal_3(p: &Point_3, q: &Point_3) -> bool {
    p[0] == q[0] && p[1] == q[1] && p[2] == q[2]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::r#enum::Sign;

    #[test]
    fn exact_stage_decides_near_degenerate_cases() {
        // Three points on a line whose orientation the double formula gets wrong: the exact
        // stage answers the true sign.
        let p = Point_2::new(0.5, 0.5);
        let q = Point_2::new(12.0, 12.0);
        let r = Point_2::new(24.0, 24.0);
        assert_eq!(orientation_2(&p, &q, &r), Sign::ZERO);
        let r2 = Point_2::new(24.0, 24.0f64.next_up());
        assert_eq!(orientation_2(&p, &q, &r2), Sign::POSITIVE);
        let r3 = Point_2::new(24.0, 24.0f64.next_down());
        assert_eq!(orientation_2(&p, &q, &r3), Sign::NEGATIVE);
        // four cocircular points
        let c = [Point_2::new(1.0, 0.0), Point_2::new(0.0, 1.0), Point_2::new(-1.0, 0.0), Point_2::new(0.0, -1.0)];
        assert_eq!(side_of_oriented_circle_2(&c[0], &c[1], &c[2], &c[3]), Sign::ZERO);
        assert_eq!(side_of_oriented_circle_2(&c[0], &c[1], &c[2], &Point_2::new(0.0, 0.0)), Sign::POSITIVE);
        assert_eq!(orientation_3(&[0.0, 0.0, 0.0], &[1.0, 0.0, 0.0], &[0.0, 1.0, 0.0], &[0.0, 0.0, 1.0]), Sign::POSITIVE);
    }
}
