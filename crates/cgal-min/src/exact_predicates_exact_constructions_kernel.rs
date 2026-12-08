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

// ---------------------------------------------------------------------------------------------
// Epeck in 3D (R1041): the lazy `Point_3` as the corefinement's exact intersection nodes use it
// (Polygon_mesh_processing/internal/Corefinement/intersection_nodes.h 143-320).
// ---------------------------------------------------------------------------------------------

pub mod lazy_3 {
    //! `Epeck::Point_3` (Lazy_kernel.h, Lazy.h of CGAL 5.4): a handle on a reference-counted
    //! `Lazy_rep` that holds the interval approximation (a `Point_3` of
    //! `Simple_cartesian<Interval_nt<false>>`), the exact `Point_3` of `Simple_cartesian<Gmpq>` once
    //! computed, and the construction it came from. Making a point computes the approximation from
    //! the arguments' current approximations (`Lazy_construction`, Lazy.h 1160-1180) under
    //! `Protect_FPU_rounding`; an `Uncertain_conversion_exception` there (an interval comparison
    //! that cannot be decided) makes the exact point at once and takes its approximation from it.
    //! `exact()` computes the exact point from the arguments' exact values and replaces the
    //! approximation by `E2A` of it (`set_at`, Lazy.h 436-441: the non-SSE2 `Lazy_rep` the arm64
    //! build compiles), then drops the arguments.
    //!
    //! Ported constructions: `Point_3(double, double, double)` and
    //! `Construct_plane_line_intersection_point_3(p1, p2, p3, l1, l2)` (Kernel/function_objects.h
    //! 2100-2122). Predicates: `Orientation_3` (`Static_filtered_predicate`: Epick's predicate when
    //! the approximations are points, else `Filtered_predicate`: the interval stage, then the exact
    //! one). The conversion to Epick (`Cartesian_converter<Epeck, Epick>`) is `To_double` of
    //! each coordinate (Lazy_exact_nt.h 1081-1103 on the number `Compute_x_3` makes of the point).

    use std::cell::{Cell, RefCell};
    use std::rc::Rc;

    use crate::gmpq::Gmpq;
    use crate::interval_nt::Interval_nt;
    use crate::lazy_exact_nt::{has_smaller_relative_precision, interval_to_double, RELATIVE_PRECISION_OF_TO_DOUBLE};
    use crate::r#enum::{Orientation, Sign};

    /// The construction a point came from; `Pruned` once its exact value is known (`prune_dag`).
    enum Op {
        Doubles([f64; 3]),
        Plane_line(Box<[Point_3; 5]>),
        Line_line(Box<[Point_3; 4]>),
        Pruned,
    }

    struct Rep {
        at: Cell<[Interval_nt; 3]>,
        et: RefCell<Option<[Gmpq; 3]>>,
        op: RefCell<Op>,
    }

    /// `Epeck::Point_3`
    #[derive(Clone)]
    pub struct Point_3(Rc<Rep>);

    impl std::fmt::Debug for Point_3 {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            let a = self.approx();
            write!(f, "Point_3({:?}, {:?}, {:?})", a[0], a[1], a[2])
        }
    }

    /// Interval_nt.h:318-330 `operator==(Interval_nt, Interval_nt)` as `Uncertain<bool>`: `None`
    /// is indeterminate (its conversion to `bool` throws `Uncertain_conversion_exception`)
    fn interval_eq(a: &Interval_nt, b: &Interval_nt) -> Option<bool> {
        if b.inf() > a.sup() || b.sup() < a.inf() {
            return Some(false);
        }
        if b.inf() == a.sup() && b.sup() == a.inf() {
            return Some(true);
        }
        None
    }

    /// `-a` of an interval (Interval_nt.h `operator-(const Interval_nt&)`): `[-sup, -inf]`
    fn interval_neg(a: &Interval_nt) -> Interval_nt {
        Interval_nt::from_bounds(-a.sup(), -a.inf())
    }

    /// `E2A` of an exact point: `Cartesian_converter<Simple_cartesian<Gmpq>,
    /// Simple_cartesian<Interval_nt<false>>>`, each coordinate `Gmpq::To_interval` (Gmpq.h 104-126)
    fn e2a(e: &[Gmpq; 3]) -> [Interval_nt; 3] {
        let f = |q: &Gmpq| {
            let (lo, hi) = q.to_interval();
            Interval_nt::from_bounds(lo, hi)
        };
        [f(&e[0]), f(&e[1]), f(&e[2])]
    }

    /// The arithmetic both stages share: `plane_from_pointsC3` (Cartesian/plane_constructions_3.h
    /// / predicates/kernel_ftC3.h `plane_from_pointsC3`: `rp = p - r`, `rq = q - r`, `a = rpy*rqz -
    /// rqy*rpz`, `b = rpz*rqx - rqz*rpx`, `c = rpx*rqy - rqx*rpy`, `d = -a*rx - b*ry - c*rz`), the line
    /// through `l1` with the direction `l2 - l1` (`Construct_line_3`, Cartesian/function_objects.h),
    /// and Intersections_3/internal/Line_3_Plane_3_intersection.h 52-85: `num = a*px + b*py + c*pz +
    /// d`, `den = a*dx + b*dy + c*dz`, the point `(den*px - num*dx, den*py - num*dy, den*pz -
    /// num*dz, den)` made Cartesian by `VectorC3(x, y, z, w)` (divided by `w` when `w != 1`).
    trait Field: Clone {
        fn add(&self, b: &Self) -> Self;
        fn sub(&self, b: &Self) -> Self;
        fn mul(&self, b: &Self) -> Self;
        fn div(&self, b: &Self) -> Self;
        fn neg(&self) -> Self;
        /// `x == c` as `Uncertain<bool>`
        fn eq_const(&self, c: f64) -> Option<bool>;
        /// `CGAL_NTS compare(a, b)` as `Uncertain<Comparison_result>` (`None`: indeterminate)
        fn cmp(&self, b: &Self) -> Option<Sign>;
        /// `CGAL_NTS square(x)`
        fn square(&self) -> Self;
        /// `certainly(is_zero(x))`
        fn certainly_zero(&self) -> bool;
        /// `CGAL_NTS sign(x)` as `Uncertain<Sign>`
        fn sgn(&self) -> Option<Sign>;
    }

    impl Field for Interval_nt {
        fn add(&self, b: &Self) -> Self {
            Interval_nt::add(self, b)
        }
        fn sub(&self, b: &Self) -> Self {
            Interval_nt::sub(self, b)
        }
        fn mul(&self, b: &Self) -> Self {
            Interval_nt::mul(self, b)
        }
        fn div(&self, b: &Self) -> Self {
            Interval_nt::div(self, b)
        }
        fn neg(&self) -> Self {
            interval_neg(self)
        }
        fn eq_const(&self, c: f64) -> Option<bool> {
            interval_eq(self, &Interval_nt::new(c))
        }
        fn cmp(&self, b: &Self) -> Option<Sign> {
            Interval_nt::compare(self, b)
        }
        fn square(&self) -> Self {
            Interval_nt::square(self)
        }
        fn certainly_zero(&self) -> bool {
            self.inf() == 0.0 && self.sup() == 0.0
        }
        fn sgn(&self) -> Option<Sign> {
            self.sign()
        }
    }

    impl Field for Gmpq {
        fn add(&self, b: &Self) -> Self {
            Gmpq::add(self, b)
        }
        fn sub(&self, b: &Self) -> Self {
            Gmpq::sub(self, b)
        }
        fn mul(&self, b: &Self) -> Self {
            Gmpq::mul(self, b)
        }
        fn div(&self, b: &Self) -> Self {
            Gmpq::div(self, b)
        }
        fn neg(&self) -> Self {
            Gmpq::neg(self)
        }
        fn eq_const(&self, c: f64) -> Option<bool> {
            Some(Gmpq::equal(self, &Gmpq::from_f64(c)))
        }
        fn cmp(&self, b: &Self) -> Option<Sign> {
            Some(Gmpq::compare(self, b))
        }
        fn square(&self) -> Self {
            self.mul(self)
        }
        fn certainly_zero(&self) -> bool {
            self.is_zero()
        }
        fn sgn(&self) -> Option<Sign> {
            Some(self.sign())
        }
    }

    /// Kernel/function_objects.h 2110-2122 `Construct_plane_line_intersection_point_3::operator()(p1,
    /// p2, p3, l1, l2)` over a number type; `Err(())` where C++ throws `Uncertain_conversion_exception`
    /// (an undecidable `den == 0` or `w != 1`). A line parallel to the plane is a precondition
    /// violation in C++ (the assertion of 2118-2120); it panics here.
    fn plane_line_intersection<F: Field>(p: &[[F; 3]; 5]) -> Result<[F; 3], ()> {
        let [p1, p2, p3, l1, l2] = p;
        // Construct_plane_3(p1, p2, p3): plane_from_pointsC3
        let (px, py, pz) = (&p1[0], &p1[1], &p1[2]);
        let (qx, qy, qz) = (&p2[0], &p2[1], &p2[2]);
        let (rx, ry, rz) = (&p3[0], &p3[1], &p3[2]);
        let rpx = px.sub(rx);
        let rpy = py.sub(ry);
        let rpz = pz.sub(rz);
        let rqx = qx.sub(rx);
        let rqy = qy.sub(ry);
        let rqz = qz.sub(rz);
        // Cross product rp * rq
        let pa = rpy.mul(&rqz).sub(&rqy.mul(&rpz));
        let pb = rpz.mul(&rqx).sub(&rqz.mul(&rpx));
        let pc = rpx.mul(&rqy).sub(&rqx.mul(&rpy));
        let pd = pa.neg().mul(rx).sub(&pb.mul(ry)).sub(&pc.mul(rz));
        // Construct_line_3(l1, l2): the point l1, the vector l2 - l1
        let line_pt = l1;
        let line_dir = [l2[0].sub(&l1[0]), l2[1].sub(&l1[1]), l2[2].sub(&l1[2])];
        // Line_3_Plane_3_intersection.h 61-85 (Cartesian: hx = x, wmult_hw(d, p) = d)
        let num = pa.mul(&line_pt[0]).add(&pb.mul(&line_pt[1])).add(&pc.mul(&line_pt[2])).add(&pd);
        let den = pa.mul(&line_dir[0]).add(&pb.mul(&line_dir[1])).add(&pc.mul(&line_dir[2]));
        match den.eq_const(0.0) {
            None => return Err(()),
            Some(true) => panic!("Construct_plane_line_intersection_point_3: the line is parallel to the plane (CGAL_assertion)"),
            Some(false) => {}
        }
        let hx = den.mul(&line_pt[0]).sub(&num.mul(&line_dir[0]));
        let hy = den.mul(&line_pt[1]).sub(&num.mul(&line_dir[1]));
        let hz = den.mul(&line_pt[2]).sub(&num.mul(&line_dir[2]));
        // PointC3(x, y, z, w) -> VectorC3(x, y, z, w) (Cartesian/Vector_3.h): `w != FT(1)` divides
        match den.eq_const(1.0) {
            None => Err(()),
            Some(false) => Ok([hx.div(&den), hy.div(&den), hz.div(&den)]),
            Some(true) => Ok([hx, hy, hz]),
        }
    }

    impl Point_3 {
        fn make(at: [Interval_nt; 3], et: Option<[Gmpq; 3]>, op: Op) -> Self {
            Point_3(Rc::new(Rep { at: Cell::new(at), et: RefCell::new(et), op: RefCell::new(op) }))
        }

        /// `Epeck::Point_3(double x, double y, double z)`: the point intervals, the exact
        /// coordinates on demand
        pub fn new(x: f64, y: f64, z: f64) -> Self {
            Self::make([Interval_nt::new(x), Interval_nt::new(y), Interval_nt::new(z)], None, Op::Doubles([x, y, z]))
        }

        /// `approx()`: the current interval approximation
        pub fn approx(&self) -> [Interval_nt; 3] {
            self.0.at.get()
        }

        /// whether the exact point has been computed (`!is_lazy()`)
        pub fn is_exact_computed(&self) -> bool {
            self.0.et.borrow().is_some()
        }

        /// `exact()` (Lazy.h `Lazy_rep::exact`, `update_exact`): the exact point, computed once from
        /// the arguments' exact values; the approximation becomes `E2A` of it and the arguments are
        /// dropped
        pub fn exact(&self) -> [Gmpq; 3] {
            if let Some(e) = self.0.et.borrow().as_ref() {
                return e.clone();
            }
            let op = std::mem::replace(&mut *self.0.op.borrow_mut(), Op::Pruned);
            let e: [Gmpq; 3] = match op {
                Op::Doubles([x, y, z]) => [Gmpq::from_f64(x), Gmpq::from_f64(y), Gmpq::from_f64(z)],
                Op::Plane_line(args) => {
                    let ex: [[Gmpq; 3]; 5] = [args[0].exact(), args[1].exact(), args[2].exact(), args[3].exact(), args[4].exact()];
                    plane_line_intersection(&ex).expect("exact comparisons are certain")
                }
                Op::Line_line(args) => {
                    let ex: [[Gmpq; 3]; 4] = [args[0].exact(), args[1].exact(), args[2].exact(), args[3].exact()];
                    line_line_intersection(&ex).expect("exact comparisons are certain")
                }
                Op::Pruned => unreachable!("a pruned point has its exact value"),
            };
            self.0.at.set(e2a(&e));
            *self.0.et.borrow_mut() = Some(e.clone());
            e
        }

        /// The approximation `To_double` reads of coordinate `i` (Lazy_exact_nt.h 1081-1103 on
        /// `Compute_x_3` / `Compute_y_3` / `Compute_z_3` of the point, whose approximation is the
        /// point's current one and whose exact value is the exact point's coordinate): the point
        /// interval's value, else its midpoint when its relative precision is below 1e-5, else the
        /// midpoint of `To_interval` of the exact coordinate
        pub fn to_double(&self, i: usize) -> f64 {
            let app = self.approx()[i];
            if app.is_point() {
                return app.inf();
            }
            if has_smaller_relative_precision(&app, RELATIVE_PRECISION_OF_TO_DOUBLE) {
                return interval_to_double(&app);
            }
            let e = self.exact();
            let (lo, hi) = e[i].to_interval();
            interval_to_double(&Interval_nt::from_bounds(lo, hi))
        }
    }

    /// `Cartesian_converter<Epeck, Epick>` of a point (Cartesian_converter.h: `Point_3(c(a.x()),
    /// c(a.y()), c(a.z()))`, `c` = `NT_converter<Lazy_exact_nt<Gmpq>, double>` = `to_double`): the
    /// coordinates converted in the order x, y, z
    pub fn to_epick(p: &Point_3) -> [f64; 3] {
        crate::cartesian_converter::Cartesian_converter.epeck_to_epick_point_3(p)
    }

    /// `Epeck::Construct_plane_line_intersection_point_3()(p1, p2, p3, l1, l2)` through
    /// `Lazy_construction` (Lazy.h 1160-1180): the approximation from the arguments' approximations;
    /// when that throws, the exact point at once (`Lazy_rep_0` of `ec(exact(l)...)`), its
    /// approximation `E2A` of it
    pub fn construct_plane_line_intersection_point_3(p1: &Point_3, p2: &Point_3, p3: &Point_3, l1: &Point_3, l2: &Point_3) -> Point_3 {
        let a = [p1.approx(), p2.approx(), p3.approx(), l1.approx(), l2.approx()];
        match plane_line_intersection(&a) {
            Ok(at) => Point_3::make(at, None, Op::Plane_line(Box::new([p1.clone(), p2.clone(), p3.clone(), l1.clone(), l2.clone()]))),
            Err(()) => {
                let ex: [[Gmpq; 3]; 5] = [p1.exact(), p2.exact(), p3.exact(), l1.exact(), l2.exact()];
                let e = plane_line_intersection(&ex).expect("exact comparisons are certain");
                Point_3::make(e2a(&e), Some(e), Op::Pruned)
            }
        }
    }

    /// determinant.h 39-52 `determinant(a00, ..., a22)` over a number type
    #[allow(clippy::too_many_arguments)]
    fn determinant_3<F: Field>(a00: &F, a01: &F, a02: &F, a10: &F, a11: &F, a12: &F, a20: &F, a21: &F, a22: &F) -> F {
        // First compute the det2x2
        let m01 = a00.mul(a11).sub(&a10.mul(a01));
        let m02 = a00.mul(a21).sub(&a20.mul(a01));
        let m12 = a10.mul(a21).sub(&a20.mul(a11));
        // Now compute the minors of rank 3
        m01.mul(a22).sub(&m02.mul(a12)).add(&m12.mul(a02))
    }

    /// predicates/kernel_ftC3.h 115-124 `orientationC3(p, q, r, s)`: the vectors from `p`, then
    /// `sign_of_determinant` (predicates/sign_of_determinant.h 39-46)
    fn orientation_c3<F: Field>(p: &[F; 3], q: &[F; 3], r: &[F; 3], s: &[F; 3]) -> F {
        let (qx, rx, sx) = (q[0].sub(&p[0]), r[0].sub(&p[0]), s[0].sub(&p[0]));
        let (qy, ry, sy) = (q[1].sub(&p[1]), r[1].sub(&p[1]), s[1].sub(&p[1]));
        let (qz, rz, sz) = (q[2].sub(&p[2]), r[2].sub(&p[2]), s[2].sub(&p[2]));
        determinant_3(&qx, &rx, &sx, &qy, &ry, &sy, &qz, &rz, &sz)
    }

    /// Static_filtered_predicate.h / Lazy.h `Epic_converter`: the approximation as an Epick point
    /// when every coordinate interval is a point (`fit_in_double`)
    fn epic_convert(p: &Point_3) -> Option<[f64; 3]> {
        let a = p.approx();
        if a[0].is_point() && a[1].is_point() && a[2].is_point() {
            Some([a[0].inf(), a[1].inf(), a[2].inf()])
        } else {
            None
        }
    }

    /// `Epeck::Orientation_3()(p, q, r, s)`: Lazy_kernel.h 276, `Static_filtered_predicate<AK,
    /// Filtered_predicate<EK::Orientation_3, AK::Orientation_3, C2E, C2F>, Epick::Orientation_3>`
    /// (Static_filtered_predicate.h, the four-argument `operator()`): Epick's predicate on the
    /// approximations when all four are points, else the sign of the interval determinant when it is
    /// certain, else the exact one (which computes the exact points, refining their approximations)
    pub fn orientation_3(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> Orientation {
        if let (Some(a1), Some(a2), Some(a3), Some(a4)) = (epic_convert(p), epic_convert(q), epic_convert(r), epic_convert(s)) {
            return crate::exact_predicates_inexact_constructions_kernel::orientation_3(&a1, &a2, &a3, &a4);
        }
        let d = orientation_c3(&p.approx(), &q.approx(), &r.approx(), &s.approx());
        if let Some(sg) = d.sign() {
            return sg;
        }
        orientation_exact(&p.exact(), &q.exact(), &r.exact(), &s.exact())
    }

    /// The exact stage of `orientation_3`. CGAL evaluates `orientationC3` in `Gmpq`; any exact
    /// evaluation has the same sign, and `Gmpq` here is not kept in lowest terms (gmpq.rs), so the
    /// nested differences of `orientationC3` would grow the numbers without bound. The sign is taken
    /// instead from the homogeneous integer coordinates `(x*dy*dz, y*dx*dz, z*dx*dy, dx*dy*dz)`
    /// (positive denominators; `(x, y, z, d)` when the three share `d`): `orientation(p, q, r, s) =
    /// -sign(det [p 1; q 1; r 1; s 1])`, the 4x4
    /// determinant by the Laplace expansion along the first two rows.
    fn orientation_exact(p: &[Gmpq; 3], q: &[Gmpq; 3], r: &[Gmpq; 3], s: &[Gmpq; 3]) -> Sign {
        use crate::mpzf::Mpzf;
        let row = |e: &[Gmpq; 3]| -> [Mpzf; 4] {
            let (dx, dy, dz) = (e[0].denominator(), e[1].denominator(), e[2].denominator());
            debug_assert!(dx.sign() == Sign::POSITIVE && dy.sign() == Sign::POSITIVE && dz.sign() == Sign::POSITIVE);
            if dx == dy && dy == dz {
                // one denominator (a constructed node's three coordinates share it): `(x, y, z, d)`
                return [e[0].numerator().clone(), e[1].numerator().clone(), e[2].numerator().clone(), dx.clone()];
            }
            [e[0].numerator().mul(dy).mul(dz), e[1].numerator().mul(dx).mul(dz), e[2].numerator().mul(dx).mul(dy), dx.mul(dy).mul(dz)]
        };
        let a = [row(p), row(q), row(r), row(s)];
        let m2 = |r0: usize, r1: usize, i: usize, j: usize| a[r0][i].mul(&a[r1][j]).sub(&a[r0][j].mul(&a[r1][i]));
        let (s0, s1, s2, s3, s4, s5) = (m2(0, 1, 0, 1), m2(0, 1, 0, 2), m2(0, 1, 0, 3), m2(0, 1, 1, 2), m2(0, 1, 1, 3), m2(0, 1, 2, 3));
        let (c0, c1, c2, c3, c4, c5) = (m2(2, 3, 0, 1), m2(2, 3, 0, 2), m2(2, 3, 0, 3), m2(2, 3, 1, 2), m2(2, 3, 1, 3), m2(2, 3, 2, 3));
        let det = s0.mul(&c5).sub(&s1.mul(&c4)).add(&s2.mul(&c3)).add(&s3.mul(&c2)).sub(&s4.mul(&c1)).add(&s5.mul(&c0));
        det.sign().opposite()
    }

    /// `Epeck::Orientation_3` on exact coordinates (its exact stage, [`orientation_exact`]): the
    /// predicates of Side_of_triangle_mesh over the exact kernel, whose signs are those of any
    /// exact evaluation
    pub fn orientation_3_exact(p: &[Gmpq; 3], q: &[Gmpq; 3], r: &[Gmpq; 3], s: &[Gmpq; 3]) -> Orientation {
        orientation_exact(p, q, r, s)
    }

    /// `Epeck::Orientation_2` of the points' (x, y) on exact coordinates (`orientationC2`)
    pub fn orientation_2_exact(p: (&Gmpq, &Gmpq), q: (&Gmpq, &Gmpq), r: (&Gmpq, &Gmpq)) -> Orientation {
        orientation_c2_exact(p.0, p.1, q.0, q.1, r.0, r.1)
    }

    /// predicates/kernel_ftC3.h 156-171 `coplanar_orientationC3(p, q, r)` on exact coordinates
    pub fn coplanar_orientation_3_3_exact(p: &[Gmpq; 3], q: &[Gmpq; 3], r: &[Gmpq; 3]) -> Orientation {
        let oxy_pqr = orientation_c2_exact(&p[0], &p[1], &q[0], &q[1], &r[0], &r[1]);
        if oxy_pqr != Sign::ZERO {
            return oxy_pqr;
        }
        let oyz_pqr = orientation_c2_exact(&p[1], &p[2], &q[1], &q[2], &r[1], &r[2]);
        if oyz_pqr != Sign::ZERO {
            return oyz_pqr;
        }
        orientation_c2_exact(&p[0], &p[2], &q[0], &q[2], &r[0], &r[2])
    }

    /// predicates/kernel_ftC2.h `orientationC2(px, py, qx, qy, rx, ry)` on intervals:
    /// `sign_of_determinant(qx-px, qy-py, rx-px, ry-py)` = `compare((qx-px)*(ry-py), (rx-px)*(qy-py))`
    /// (predicates/sign_of_determinant.h 27-33); `None` is indeterminate
    fn orientation_c2_interval(px: &Interval_nt, py: &Interval_nt, qx: &Interval_nt, qy: &Interval_nt, rx: &Interval_nt, ry: &Interval_nt) -> Option<Sign> {
        let a00 = qx.sub(px);
        let a01 = qy.sub(py);
        let a10 = rx.sub(px);
        let a11 = ry.sub(py);
        Interval_nt::compare(&a00.mul(&a11), &a10.mul(&a01))
    }

    /// `orientationC2` exactly
    fn orientation_c2_exact(px: &Gmpq, py: &Gmpq, qx: &Gmpq, qy: &Gmpq, rx: &Gmpq, ry: &Gmpq) -> Sign {
        let a00 = qx.sub(px);
        let a01 = qy.sub(py);
        let a10 = rx.sub(px);
        let a11 = ry.sub(py);
        Gmpq::compare(&a00.mul(&a11), &a10.mul(&a01))
    }

    fn sign_mul(a: Sign, b: Sign) -> Sign {
        match a.as_i32() * b.as_i32() {
            1 => Sign::POSITIVE,
            -1 => Sign::NEGATIVE,
            _ => Sign::ZERO,
        }
    }

    /// predicates/kernel_ftC3.h 173-192 `coplanar_orientationC3(p, q, r, s)` on intervals: `None`
    /// where an `Uncertain` comparison throws or the product is not certain
    fn coplanar_orientation_c3_interval(p: &[Interval_nt; 3], q: &[Interval_nt; 3], r: &[Interval_nt; 3], s: &[Interval_nt; 3]) -> Option<Sign> {
        let oxy_pqr = orientation_c2_interval(&p[0], &p[1], &q[0], &q[1], &r[0], &r[1])?;
        if oxy_pqr != Sign::ZERO {
            return Some(sign_mul(oxy_pqr, orientation_c2_interval(&p[0], &p[1], &q[0], &q[1], &s[0], &s[1])?));
        }
        let oyz_pqr = orientation_c2_interval(&p[1], &p[2], &q[1], &q[2], &r[1], &r[2])?;
        if oyz_pqr != Sign::ZERO {
            return Some(sign_mul(oyz_pqr, orientation_c2_interval(&p[1], &p[2], &q[1], &q[2], &s[1], &s[2])?));
        }
        let oxz_pqr = orientation_c2_interval(&p[0], &p[2], &q[0], &q[2], &r[0], &r[2])?;
        Some(sign_mul(oxz_pqr, orientation_c2_interval(&p[0], &p[2], &q[0], &q[2], &s[0], &s[2])?))
    }

    /// `coplanar_orientationC3(p, q, r, s)` exactly
    fn coplanar_orientation_c3_exact(p: &[Gmpq; 3], q: &[Gmpq; 3], r: &[Gmpq; 3], s: &[Gmpq; 3]) -> Sign {
        let oxy_pqr = orientation_c2_exact(&p[0], &p[1], &q[0], &q[1], &r[0], &r[1]);
        if oxy_pqr != Sign::ZERO {
            return sign_mul(oxy_pqr, orientation_c2_exact(&p[0], &p[1], &q[0], &q[1], &s[0], &s[1]));
        }
        let oyz_pqr = orientation_c2_exact(&p[1], &p[2], &q[1], &q[2], &r[1], &r[2]);
        if oyz_pqr != Sign::ZERO {
            return sign_mul(oyz_pqr, orientation_c2_exact(&p[1], &p[2], &q[1], &q[2], &s[1], &s[2]));
        }
        let oxz_pqr = orientation_c2_exact(&p[0], &p[2], &q[0], &q[2], &r[0], &r[2]);
        sign_mul(oxz_pqr, orientation_c2_exact(&p[0], &p[2], &q[0], &q[2], &s[0], &s[2]))
    }

    /// `Epeck::Coplanar_orientation_3()(p, q, r, s)` (Lazy_kernel.h 276, `Static_filtered_predicate`):
    /// Epick's on point approximations, else the interval stage, else the exact one
    pub fn coplanar_orientation_3_4(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> Orientation {
        if let (Some(a1), Some(a2), Some(a3), Some(a4)) = (epic_convert(p), epic_convert(q), epic_convert(r), epic_convert(s)) {
            return crate::exact_predicates_inexact_constructions_kernel::coplanar_orientation_3_4(&a1, &a2, &a3, &a4);
        }
        if let Some(sg) = coplanar_orientation_c3_interval(&p.approx(), &q.approx(), &r.approx(), &s.approx()) {
            return sg;
        }
        coplanar_orientation_c3_exact(&p.exact(), &q.exact(), &r.exact(), &s.exact())
    }

    /// predicates/kernel_ftC3.h 271-285 `collinear_are_strictly_ordered_along_lineC3(p, q, r)` over a
    /// comparison `less(a, b)` that may be indeterminate (`None`, where `Uncertain<bool>` throws)
    fn collinear_are_strictly_ordered_along_line_c3<T>(p: &[T; 3], q: &[T; 3], r: &[T; 3], less: impl Fn(&T, &T) -> Option<bool>) -> Option<bool> {
        if less(&p[0], &q[0])? {
            return less(&q[0], &r[0]);
        }
        if less(&q[0], &p[0])? {
            return less(&r[0], &q[0]);
        }
        if less(&p[1], &q[1])? {
            return less(&q[1], &r[1]);
        }
        if less(&q[1], &p[1])? {
            return less(&r[1], &q[1]);
        }
        if less(&p[2], &q[2])? {
            return less(&q[2], &r[2]);
        }
        if less(&q[2], &p[2])? {
            return less(&r[2], &q[2]);
        }
        Some(false) // p==q
    }

    /// Interval_nt.h `operator<(Interval_nt, Interval_nt)` as `Uncertain<bool>`
    fn interval_less(a: &Interval_nt, b: &Interval_nt) -> Option<bool> {
        if a.sup() < b.inf() {
            return Some(true);
        }
        if a.inf() >= b.sup() {
            return Some(false);
        }
        None
    }

    /// `Epeck::Collinear_are_strictly_ordered_along_line_3()(p, q, r)` (Lazy_kernel.h 276,
    /// `Static_filtered_predicate`): on the doubles when the approximations are points (Epick's
    /// predicate, whose comparisons of doubles are certain), else the interval stage, else exactly
    pub fn collinear_are_strictly_ordered_along_line(p: &Point_3, q: &Point_3, r: &Point_3) -> bool {
        if let (Some(a1), Some(a2), Some(a3)) = (epic_convert(p), epic_convert(q), epic_convert(r)) {
            return collinear_are_strictly_ordered_along_line_c3(&a1, &a2, &a3, |a: &f64, b: &f64| Some(a < b)).unwrap();
        }
        if let Some(b) = collinear_are_strictly_ordered_along_line_c3(&p.approx(), &q.approx(), &r.approx(), interval_less) {
            return b;
        }
        collinear_are_strictly_ordered_along_line_c3(&p.exact(), &q.exact(), &r.exact(), |a: &Gmpq, b: &Gmpq| Some(Gmpq::compare(a, b) == Sign::NEGATIVE)).unwrap()
    }

    /// `CGAL_AND(a, b)` of `Uncertain<bool>` (Uncertain.h): certainly false when `a` is, else
    /// `a & b` (`b` only evaluated then)
    fn uncertain_and(a: Option<bool>, b: impl FnOnce() -> Option<bool>) -> Option<bool> {
        if a == Some(false) {
            return Some(false);
        }
        let b = b();
        match (a, b) {
            (_, Some(false)) => Some(false),
            (Some(true), b) => b,
            _ => None,
        }
    }

    /// `sign_of_determinant(a00, a01, a10, a11) == ZERO` as `Uncertain<bool>`
    /// (predicates/sign_of_determinant.h 27-33: `compare(a00*a11, a10*a01)`)
    fn det2_is_zero<F: Field>(a00: &F, a01: &F, a10: &F, a11: &F) -> Option<bool> {
        a00.mul(a11).cmp(&a10.mul(a01)).map(|s| s == Sign::ZERO)
    }

    /// predicates/kernel_ftC3.h 95-111 `collinearC3(p, q, r)`: `None` where an `Uncertain`
    /// conversion throws or the result is not certain
    fn collinear_c3<F: Field>(p: &[F; 3], q: &[F; 3], r: &[F; 3]) -> Option<bool> {
        let dpx = p[0].sub(&r[0]);
        let dqx = q[0].sub(&r[0]);
        let dpy = p[1].sub(&r[1]);
        let dqy = q[1].sub(&r[1]);
        // `if (sign_of_determinant(dpx, dqx, dpy, dqy) != ZERO)` converts to bool
        if !det2_is_zero(&dpx, &dqx, &dpy, &dqy)? {
            return Some(false);
        }
        let dpz = p[2].sub(&r[2]);
        let dqz = q[2].sub(&r[2]);
        uncertain_and(det2_is_zero(&dpx, &dqx, &dpz, &dqz), || det2_is_zero(&dpy, &dqy, &dpz, &dqz))
    }

    /// `Epeck::Collinear_3()(p, q, r)` (Lazy_kernel.h 276, `Static_filtered_predicate`): Epick's on
    /// point approximations, else the interval stage, else exactly
    pub fn collinear_3(p: &Point_3, q: &Point_3, r: &Point_3) -> bool {
        if let (Some(a1), Some(a2), Some(a3)) = (epic_convert(p), epic_convert(q), epic_convert(r)) {
            return crate::exact_predicates_inexact_constructions_kernel::collinear_3(&a1, &a2, &a3);
        }
        if let Some(b) = collinear_c3(&p.approx(), &q.approx(), &r.approx()) {
            return b;
        }
        collinear_c3(&p.exact(), &q.exact(), &r.exact()).expect("exact comparisons are certain")
    }

    /// Kernel/function_objects.h 1703-1724 `Construct_line_line_intersection_point_3::operator()(l11,
    /// l12, l21, l22)` over a number type: the lines `l11 + s (l12 - l11)` and `l21 + t (l22 - l21)`
    /// (`Construct_line_3`), Intersections_3/internal/Line_3_Line_3_intersection.h 26-71;
    /// `Err(())` where an `Uncertain` conversion throws. The cases C++ answers with a line or no
    /// intersection (then dereferences the empty result, a precondition violation) panic here.
    fn line_line_intersection<F: Field>(p: &[[F; 3]; 4]) -> Result<[F; 3], ()> {
        let [l11, l12, l21, l22] = p;
        let sub3 = |a: &[F; 3], b: &[F; 3]| [a[0].sub(&b[0]), a[1].sub(&b[1]), a[2].sub(&b[2])];
        let add3 = |a: &[F; 3], b: &[F; 3]| [a[0].add(&b[0]), a[1].add(&b[1]), a[2].add(&b[2])];
        let v1 = sub3(l12, l11); // l1.to_vector()
        let v2 = sub3(l22, l21); // l2.to_vector()
        // k.has_on_3_object()(l1, l2.point()): LineC3::has_on, collinear(point(), point()+to_vector(), p)
        let l1_second = add3(l11, &v1);
        if collinear_c3(l11, &l1_second, l21).ok_or(())? {
            let eq = |a: F, b: F| a.cmp(&b).map(|s| s == Sign::ZERO).ok_or(());
            if eq(v1[0].mul(&v2[1]), v1[1].mul(&v2[0]))? && eq(v1[0].mul(&v2[2]), v1[2].mul(&v2[0]))? && eq(v1[1].mul(&v2[2]), v1[2].mul(&v2[1]))? {
                panic!("Construct_line_line_intersection_point_3: the lines are equal (CGAL_assertion)");
            }
        }
        // k.are_parallel_3_object()(l1, l2): parallelC3 (predicates/kernel_ftC3.h 28-36), CGAL_AND_3
        let parallel = uncertain_and(det2_is_zero(&v1[0], &v2[0], &v1[1], &v2[1]), || uncertain_and(det2_is_zero(&v1[0], &v2[0], &v1[2], &v2[2]), || det2_is_zero(&v1[1], &v2[1], &v1[2], &v2[2])));
        if parallel.ok_or(())? {
            panic!("Construct_line_line_intersection_point_3: the lines are parallel (CGAL_assertion)");
        }
        let p1 = l11;
        let p3 = l21;
        let p2 = add3(p1, &v1);
        let p4 = add3(&p2, &v2);
        // k.coplanar_3_object()(p1, p2, p3, p4): orientation(p1, p2, p3, p4) == COPLANAR
        let coplanar = orientation_c3(p1, &p2, p3, &p4).sgn().map(|s| s == Sign::ZERO);
        if !coplanar.ok_or(())? {
            panic!("Construct_line_line_intersection_point_3: the lines are skew (CGAL_assertion)");
        }
        let v3 = sub3(p3, p1);
        let cross = |v: &[F; 3], w: &[F; 3]| [v[1].mul(&w[2]).sub(&v[2].mul(&w[1])), v[2].mul(&w[0]).sub(&v[0].mul(&w[2])), v[0].mul(&w[1]).sub(&v[1].mul(&w[0]))];
        let v3v2 = cross(&v3, &v2);
        let v1v2 = cross(&v1, &v2);
        // VectorC3::squared_length(): square(x) + square(y) + square(z)
        let sl = v1v2[0].square().add(&v1v2[1].square()).add(&v1v2[2].square());
        if sl.certainly_zero() {
            panic!("Construct_line_line_intersection_point_3: no intersection (CGAL_assertion)");
        }
        let t = v3v2[0].mul(&v1v2[0]).add(&v3v2[1].mul(&v1v2[1])).add(&v3v2[2].mul(&v1v2[2])).div(&sl);
        // p1 + (v1 * t): Construct_scaled_vector_3 is `Vector_3(c * w.x(), ...)` (t on the left,
        // which decides the signed zeros of the bounds), Construct_translated_point_3 `p.x() + v.x()`
        Ok([p1[0].add(&t.mul(&v1[0])), p1[1].add(&t.mul(&v1[1])), p1[2].add(&t.mul(&v1[2]))])
    }

    /// `Epeck::Construct_line_line_intersection_point_3()(l11, l12, l21, l22)` through
    /// `Lazy_construction` (Lazy.h 1160-1180), as `construct_plane_line_intersection_point_3`
    pub fn construct_line_line_intersection_point_3(l11: &Point_3, l12: &Point_3, l21: &Point_3, l22: &Point_3) -> Point_3 {
        let a = [l11.approx(), l12.approx(), l21.approx(), l22.approx()];
        match line_line_intersection(&a) {
            Ok(at) => Point_3::make(at, None, Op::Line_line(Box::new([l11.clone(), l12.clone(), l21.clone(), l22.clone()]))),
            Err(()) => {
                let ex: [[Gmpq; 3]; 4] = [l11.exact(), l12.exact(), l21.exact(), l22.exact()];
                let e = line_line_intersection(&ex).expect("exact comparisons are certain");
                Point_3::make(e2a(&e), Some(e), Op::Pruned)
            }
        }
    }
}
