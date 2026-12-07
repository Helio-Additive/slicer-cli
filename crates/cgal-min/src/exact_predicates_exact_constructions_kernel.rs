//! `CGAL::Exact_predicates_exact_constructions_kernel` (Exact_predicates_exact_constructions_kernel.h,
//! CGAL 5.4): `Epeck`, a `Lazy_kernel` over `Simple_cartesian<Gmpq>`, as far as
//! `Arr_segment_traits_2<Epeck>` and the surface sweep reach it (VoronoiUtilsCgal.cpp 148-176):
//! `Point_2` from doubles, `Line_2` through two points, the predicates `Compare_x_2`,
//! `Compare_y_2`, `Compare_xy_2`, `Equal_2`, `Orientation_2`, `Compare_slope_2` (of lines),
//! `Is_vertical_2` (of a line), and the construction `Intersect_2` of two lines.
//!
//! The lazy kernel computes an interval approximation first and the exact `Gmpq` value when the
//! interval cannot decide (Lazy.h, Lazy_exact_nt.h); its predicates return the exact answer
//! either way and its constructions denote the exact value. Here every value is kept exact
//! (gmpq.rs), so every predicate returns what Epeck's returns. Not ported: the interval
//! approximation itself and `to_double` (Lazy_exact_nt.h 1072-1093, the midpoint of the interval
//! when its relative precision is below 1e-5), which nothing on this path reads.

use crate::gmpq::Gmpq;
use crate::r#enum::{Comparison_result, Orientation, Sign, EQUAL, LARGER, SMALLER};

/// `Epeck::FT`.
pub type FT = Gmpq;

/// `Epeck::Point_2`.
#[derive(Debug, Clone)]
pub struct Point_2 {
    x: FT,
    y: FT,
}

impl Point_2 {
    /// `Point_2(double, double)`: exact.
    pub fn new(x: f64, y: f64) -> Point_2 {
        Point_2 { x: Gmpq::from_f64(x), y: Gmpq::from_f64(y) }
    }

    pub fn from_ft(x: FT, y: FT) -> Point_2 {
        Point_2 { x, y }
    }

    pub fn x(&self) -> &FT {
        &self.x
    }

    pub fn y(&self) -> &FT {
        &self.y
    }
}

/// `Epeck::Line_2`: `a*x + b*y + c = 0`.
#[derive(Debug, Clone)]
pub struct Line_2 {
    a: FT,
    b: FT,
    c: FT,
}

impl Line_2 {
    pub fn a(&self) -> &FT {
        &self.a
    }
    pub fn b(&self) -> &FT {
        &self.b
    }
    pub fn c(&self) -> &FT {
        &self.c
    }
}

/// `Compare_x_2` on points (Cartesian/function_objects.h; `CGAL_NTS compare(p.x(), q.x())`).
pub fn compare_x_2(p: &Point_2, q: &Point_2) -> Comparison_result {
    Gmpq::compare(&p.x, &q.x)
}

/// `Compare_y_2` on points.
pub fn compare_y_2(p: &Point_2, q: &Point_2) -> Comparison_result {
    Gmpq::compare(&p.y, &q.y)
}

/// `Compare_xy_2`: predicates/kernel_ftC2.h 391-398 `compare_lexicographically_xyC2`.
pub fn compare_xy_2(p: &Point_2, q: &Point_2) -> Comparison_result {
    let c = Gmpq::compare(&p.x, &q.x);
    if c != EQUAL {
        c
    } else {
        Gmpq::compare(&p.y, &q.y)
    }
}

/// `Equal_2` on points (`p.x() == q.x() && p.y() == q.y()`).
pub fn equal_2(p: &Point_2, q: &Point_2) -> bool {
    Gmpq::equal(&p.x, &q.x) && Gmpq::equal(&p.y, &q.y)
}

/// `Orientation_2`: predicates/kernel_ftC2.h 403-411 `orientationC2`, the sign of
/// `determinant(qx-px, qy-py, rx-px, ry-py)`.
pub fn orientation_2(p: &Point_2, q: &Point_2, r: &Point_2) -> Orientation {
    let a = q.x.sub(&p.x);
    let b = q.y.sub(&p.y);
    let c = r.x.sub(&p.x);
    let d = r.y.sub(&p.y);
    a.mul(&d).sub(&b.mul(&c)).sign()
}

/// `Construct_line_2(p, q)`: constructions/kernel_ftC2.h 179-214 `line_from_pointsC2`.
pub fn construct_line_2(p: &Point_2, q: &Point_2) -> Line_2 {
    let (px, py, qx, qy) = (&p.x, &p.y, &q.x, &q.y);
    let zero = Gmpq::from_i32(0);
    // The horizontal and vertical line get a special treatment
    // in order to make the intersection code robust for doubles
    if Gmpq::equal(py, qy) {
        let a = zero.clone();
        let cmp = Gmpq::compare(qx, px);
        if cmp == LARGER {
            Line_2 { a, b: Gmpq::from_i32(1), c: py.neg() }
        } else if cmp == EQUAL {
            Line_2 { a, b: zero.clone(), c: zero }
        } else {
            Line_2 { a, b: Gmpq::from_i32(-1), c: py.clone() }
        }
    } else if Gmpq::equal(qx, px) {
        let b = zero.clone();
        let cmp = Gmpq::compare(qy, py);
        if cmp == LARGER {
            Line_2 { a: Gmpq::from_i32(-1), b, c: px.clone() }
        } else if cmp == EQUAL {
            Line_2 { a: zero.clone(), b, c: zero }
        } else {
            Line_2 { a: Gmpq::from_i32(1), b, c: px.neg() }
        }
    } else {
        let a = py.sub(qy);
        let b = qx.sub(px);
        // c = -px*a - py*b
        let c = px.neg().mul(&a).sub(&py.mul(&b));
        Line_2 { a, b, c }
    }
}

/// `Is_vertical_2` on a line (Cartesian/Line_2.h `is_vertical`: `CGAL_NTS is_zero(b())`).
pub fn is_vertical_2(l: &Line_2) -> bool {
    l.b.is_zero()
}

fn sign_mul(a: Sign, b: Sign) -> Sign {
    match (a as i32) * (b as i32) {
        x if x < 0 => Sign::NEGATIVE,
        0 => Sign::ZERO,
        _ => Sign::POSITIVE,
    }
}

/// `Compare_slope_2` on two lines: predicates/kernel_ftC2.h 294-320 `compare_slopesC2`.
pub fn compare_slope_2(l1: &Line_2, l2: &Line_2) -> Comparison_result {
    let (l1a, l1b, l2a, l2b) = (&l1.a, &l1.b, &l2.a, &l2.b);
    if l1a.is_zero() {
        // l1 is horizontal
        return if l2b.is_zero() { SMALLER } else { sign_mul(l2a.sign(), l2b.sign()) };
    }
    if l2a.is_zero() {
        // l2 is horizontal
        return if l1b.is_zero() { LARGER } else { sign_mul(l1a.sign(), l1b.sign()).opposite() };
    }
    if l1b.is_zero() {
        return if l2b.is_zero() { EQUAL } else { LARGER };
    }
    if l2b.is_zero() {
        return SMALLER;
    }
    let l1_sign = sign_mul(l1a.sign(), l1b.sign()).opposite();
    let l2_sign = sign_mul(l2a.sign(), l2b.sign()).opposite();

    if (l1_sign as i32) < (l2_sign as i32) {
        return SMALLER;
    }
    if (l1_sign as i32) > (l2_sign as i32) {
        return LARGER;
    }

    if l1_sign == Sign::POSITIVE {
        return Gmpq::compare(&l1a.mul(l2b).abs(), &l2a.mul(l1b).abs());
    }

    Gmpq::compare(&l2a.mul(l1b).abs(), &l1a.mul(l2b).abs())
}

/// The result of `Intersect_2(Line_2, Line_2)`.
#[derive(Debug, Clone)]
pub enum Line_2_Line_2_result {
    Point(Point_2),
    Line(Line_2),
}

/// `Intersect_2(Line_2, Line_2)`: Intersections_2/Line_2_Line_2.h 140-172
/// (`Line_2_Line_2_pair::intersection_type`; `construct_if_finite` 91-108 makes the point
/// `(nom1 / denom, nom2 / denom)`); `None` when the lines are parallel and distinct.
pub fn intersect_2_line_line(l1: &Line_2, l2: &Line_2) -> Option<Line_2_Line_2_result> {
    let denom = l1.a.mul(&l2.b).sub(&l2.a.mul(&l1.b));
    if denom.is_zero() {
        if l1.a.mul(&l2.c).sub(&l2.a.mul(&l1.c)).is_zero() && l1.b.mul(&l2.c).sub(&l2.b.mul(&l1.c)).is_zero() {
            return Some(Line_2_Line_2_result::Line(l1.clone()));
        }
        return None;
    }
    let nom1 = l1.b.mul(&l2.c).sub(&l2.b.mul(&l1.c));
    let nom2 = l2.a.mul(&l1.c).sub(&l1.a.mul(&l2.c));
    Some(Line_2_Line_2_result::Point(Point_2 { x: nom1.div(&denom), y: nom2.div(&denom) }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_intersection_is_exact() {
        let l1 = construct_line_2(&Point_2::new(0.0, 0.0), &Point_2::new(3.0, 1.0));
        let l2 = construct_line_2(&Point_2::new(0.0, 1.0), &Point_2::new(1.0, 0.0));
        match intersect_2_line_line(&l1, &l2) {
            Some(Line_2_Line_2_result::Point(p)) => {
                assert!(Gmpq::equal(p.x(), &Gmpq::from_i32(3).div(&Gmpq::from_i32(4))));
                assert!(Gmpq::equal(p.y(), &Gmpq::from_i32(1).div(&Gmpq::from_i32(4))));
                assert_eq!(orientation_2(&Point_2::new(0.0, 0.0), &Point_2::new(3.0, 1.0), &p), Sign::ZERO);
            }
            _ => panic!("expected a point"),
        }
        assert_eq!(compare_slope_2(&l1, &l2), LARGER);
    }
}
