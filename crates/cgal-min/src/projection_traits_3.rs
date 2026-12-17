//! CGAL/Projection_traits_3.h (CGAL 5.4) over `Epeck`, as the corefinement's triangulation
//! instantiates it (Polygon_mesh_processing/internal/Corefinement/Visitor.h 392,
//! `Projection_traits_3<EK>` with `EK` = Epeck): Epeck has filtered predicates (Lazy_kernel.h 131),
//! so the class is `Filtered_projection_traits_3<Epeck>` (Kernel_23/internal/
//! Filtered_projection_traits_3.h) on `Projection_traits_base_3<Epeck>` (Kernel_23/internal/
//! Projection_traits_base_3.h).
//!
//! The constructor (Projection_traits_base_3.h 386-402) keeps the lazy normal `n` and makes the two
//! base vectors from its lazy coordinates: `b1 = (nz, 0, -nx)` when `|nz| >= |ny|` (a
//! `Lazy_exact_nt` comparison: the intervals, else the exact values, Lazy_exact_nt.h 583-595), else
//! `(ny, -nx, 0)`, and `b2 = n x b1`, each a lazy construction whose approximation is taken from
//! the arguments' approximations at that moment. Each predicate call makes a
//! `Filtered_predicate_with_state` (Filtered_predicate_with_state.h) from the state vector's
//! CURRENT approximation, evaluates the interval predicate on the points' current approximations,
//! and when that is uncertain evaluates the exact predicate on `exact()` of the state and of the
//! points. `exact()` of a lazy object replaces its approximation by the interval of the exact value,
//! so which predicates fall back decides the approximations later constructions and `to_double`
//! read: the interval stages are written in CGAL's operation order.
//!
//! Predicates: `Orientation_2` = `Projected_orientation_with_normal_3` (`orientation(q-p, r-p, n)`,
//! orientationC3 / determinant.h 40-51), `Side_of_oriented_circle_2` =
//! `Projected_side_of_oriented_circle_with_normal_3` (Projection_traits_base_3.h 81-110, the 4x4
//! determinant of determinant.h 57-80), `Compare_x_2` / `Compare_y_2` = `Compare_along_axis` with
//! `b1` / `b2` (`compare(base * (p - q), 0)`). OPEN: `Intersect_2` (`Projected_intersect_3` over
//! Epeck's lazy constructions) and `Compute_squared_distance_2`, which the constrained
//! triangulation calls only when two constraints cross; in the corefinement the constraints are
//! the intersection polylines of two meshes without self-intersections, which do not cross. They
//! panic with that message.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use crate::exact_predicates_exact_constructions_kernel::lazy_3::Point_3;
use crate::gmpq::Gmpq;
use crate::interval_nt::Interval_nt;
use crate::r#enum::{Comparison_result, Orientation, Oriented_side, Sign};
use crate::triangulation_2::Triangulation_traits_2;

/// `To_interval` of an exact number (Gmpq.h 104-126)
fn e2a(q: &Gmpq) -> Interval_nt {
    let (lo, hi) = q.to_interval();
    Interval_nt::from_bounds(lo, hi)
}

/// Interval_nt.h `operator-(const Interval_nt&)`: `[-sup, -inf]`
fn ia_neg(a: &Interval_nt) -> Interval_nt {
    Interval_nt::from_bounds(-a.sup(), -a.inf())
}

/// Interval_nt.h 1180-1197 `abs` (the non-SSE2 arm the arm64 build compiles)
fn ia_abs(d: &Interval_nt) -> Interval_nt {
    if d.inf() >= 0.0 {
        return *d;
    }
    if d.sup() <= 0.0 {
        return ia_neg(d);
    }
    Interval_nt::from_bounds(0.0, (-d.inf()).max(d.sup()))
}

/// Interval_nt.h `operator<(Interval_nt, Interval_nt)` as `Uncertain<bool>`
fn ia_less(a: &Interval_nt, b: &Interval_nt) -> Option<bool> {
    if a.sup() < b.inf() {
        return Some(true);
    }
    if a.inf() >= b.sup() {
        return Some(false);
    }
    None
}

/// The arithmetic both stages share.
trait Ring: Clone {
    fn add(&self, b: &Self) -> Self;
    fn sub(&self, b: &Self) -> Self;
    fn mul(&self, b: &Self) -> Self;
    /// `CGAL_NTS sign(x)` as `Uncertain<Sign>`
    fn sgn(&self) -> Option<Sign>;
    /// `CGAL_NTS compare(x, 0)` as `Uncertain<Comparison_result>`
    fn cmp_zero(&self) -> Option<Comparison_result>;
}

impl Ring for Interval_nt {
    fn add(&self, b: &Self) -> Self {
        Interval_nt::add(self, b)
    }
    fn sub(&self, b: &Self) -> Self {
        Interval_nt::sub(self, b)
    }
    fn mul(&self, b: &Self) -> Self {
        Interval_nt::mul(self, b)
    }
    fn sgn(&self) -> Option<Sign> {
        self.sign()
    }
    fn cmp_zero(&self) -> Option<Comparison_result> {
        Interval_nt::compare(self, &Interval_nt::new(0.0))
    }
}

impl Ring for Gmpq {
    fn add(&self, b: &Self) -> Self {
        Gmpq::add(self, b)
    }
    fn sub(&self, b: &Self) -> Self {
        Gmpq::sub(self, b)
    }
    fn mul(&self, b: &Self) -> Self {
        Gmpq::mul(self, b)
    }
    fn sgn(&self) -> Option<Sign> {
        Some(self.sign())
    }
    fn cmp_zero(&self) -> Option<Comparison_result> {
        Some(self.sign())
    }
}

/// `Construct_vector_3(q, p)`: `p - q` coordinate by coordinate
fn vsub<F: Ring>(p: &[F; 3], q: &[F; 3]) -> [F; 3] {
    [p[0].sub(&q[0]), p[1].sub(&q[1]), p[2].sub(&q[2])]
}

/// Cartesian/function_objects.h 2364-2377 `Construct_cross_product_vector_3`
fn cross<F: Ring>(v: &[F; 3], w: &[F; 3]) -> [F; 3] {
    [
        v[1].mul(&w[2]).sub(&v[2].mul(&w[1])),
        v[2].mul(&w[0]).sub(&v[0].mul(&w[2])),
        v[0].mul(&w[1]).sub(&v[1].mul(&w[0])),
    ]
}

/// `Compute_scalar_product_3`: `v.x()*w.x() + v.y()*w.y() + v.z()*w.z()`
fn dot<F: Ring>(v: &[F; 3], w: &[F; 3]) -> F {
    v[0].mul(&w[0]).add(&v[1].mul(&w[1])).add(&v[2].mul(&w[2]))
}

/// determinant.h 40-51, the 3x3 determinant
#[allow(clippy::too_many_arguments)]
fn determinant_3<F: Ring>(a00: &F, a01: &F, a02: &F, a10: &F, a11: &F, a12: &F, a20: &F, a21: &F, a22: &F) -> F {
    let m01 = a00.mul(a11).sub(&a10.mul(a01));
    let m02 = a00.mul(a21).sub(&a20.mul(a01));
    let m12 = a10.mul(a21).sub(&a20.mul(a11));
    m01.mul(a22).sub(&m02.mul(a12)).add(&m12.mul(a02))
}

/// determinant.h 57-80, the 4x4 determinant
fn determinant_4<F: Ring>(a: &[[F; 4]; 4]) -> F {
    let m01 = a[1][0].mul(&a[0][1]).sub(&a[0][0].mul(&a[1][1]));
    let m02 = a[2][0].mul(&a[0][1]).sub(&a[0][0].mul(&a[2][1]));
    let m03 = a[3][0].mul(&a[0][1]).sub(&a[0][0].mul(&a[3][1]));
    let m12 = a[2][0].mul(&a[1][1]).sub(&a[1][0].mul(&a[2][1]));
    let m13 = a[3][0].mul(&a[1][1]).sub(&a[1][0].mul(&a[3][1]));
    let m23 = a[3][0].mul(&a[2][1]).sub(&a[2][0].mul(&a[3][1]));
    let m012 = m12.mul(&a[0][2]).sub(&m02.mul(&a[1][2])).add(&m01.mul(&a[2][2]));
    let m013 = m13.mul(&a[0][2]).sub(&m03.mul(&a[1][2])).add(&m01.mul(&a[3][2]));
    let m023 = m23.mul(&a[0][2]).sub(&m03.mul(&a[2][2])).add(&m02.mul(&a[3][2]));
    let m123 = m23.mul(&a[1][2]).sub(&m13.mul(&a[2][2])).add(&m12.mul(&a[3][2]));
    m123.mul(&a[0][3]).sub(&m023.mul(&a[1][3])).add(&m013.mul(&a[2][3])).sub(&m012.mul(&a[3][3]))
}

/// Projection_traits_base_3.h 46-53 `Projected_orientation_with_normal_3::operator()`:
/// `orientation(q-p, r-p, normal)` = orientationC3 (kernel_ftC3.h 129-136) =
/// `sign_of_determinant(ux, vx, wx, uy, vy, wy, uz, vz, wz)`
fn projected_orientation<F: Ring>(n: &[F; 3], p: &[F; 3], q: &[F; 3], r: &[F; 3]) -> Option<Sign> {
    let u = vsub(q, p);
    let v = vsub(r, p);
    determinant_3(&u[0], &v[0], &n[0], &u[1], &v[1], &n[1], &u[2], &v[2], &n[2]).sgn()
}

/// Projection_traits_base_3.h 81-110 `Projected_side_of_oriented_circle_with_normal_3::operator()`
fn projected_side_of_oriented_circle<F: Ring>(u: &[F; 3], p: &[F; 3], q: &[F; 3], r: &[F; 3], t: &[F; 3]) -> Option<Sign> {
    let tp = vsub(p, t);
    let tq = vsub(q, t);
    let tr = vsub(r, t);
    let tp2 = dot(&tp, &tp);
    let tq2 = dot(&tq, &tq);
    let tr2 = dot(&tr, &tr);
    let u2 = dot(u, u);
    let k_p = dot(&tp, u);
    let k_q = dot(&tq, u);
    let k_r = dot(&tr, u);
    let lift = |t2: &F, k: &F| t2.add(k).mul(&u2).sub(&k.mul(k));
    let m = [
        [tp[0].clone(), tp[1].clone(), tp[2].clone(), lift(&tp2, &k_p)],
        [tr[0].clone(), tr[1].clone(), tr[2].clone(), lift(&tr2, &k_r)],
        [tq[0].clone(), tq[1].clone(), tq[2].clone(), lift(&tq2, &k_q)],
        [u[0].clone(), u[1].clone(), u[2].clone(), u2.mul(&u2)],
    ];
    determinant_4(&m).sgn()
}

/// Projection_traits_base_3.h 343-345 `Compare_along_axis::operator()`: `compare(base * (p - q), 0)`
fn compare_along_axis<F: Ring>(base: &[F; 3], p: &[F; 3], q: &[F; 3]) -> Option<Comparison_result> {
    dot(base, &vsub(p, q)).cmp_zero()
}

/// The constructions a lazy vector of the traits comes from
enum Vec_op {
    /// `Construct_normal_3()(p, q, r)` (Kernel/function_objects.h 1802-1815: `cross_product(q-p, r-p)`)
    Normal(Point_3, Point_3, Point_3),
    /// `Vector_3(x, y, z)` from three lazy numbers
    From_nts(Lazy_nt, Lazy_nt, Lazy_nt),
    /// `cross_product(v, w)`
    Cross(Vector_3, Vector_3),
    /// the exact value is known (`prune_dag`)
    Pruned,
}

struct Vec_rep {
    at: Cell<[Interval_nt; 3]>,
    et: RefCell<Option<[Gmpq; 3]>>,
    op: RefCell<Vec_op>,
}

/// `Epeck::Vector_3` as the traits make it (Lazy.h `Lazy_rep_n` of a construction)
#[derive(Clone)]
pub struct Vector_3(Rc<Vec_rep>);

impl std::fmt::Debug for Vector_3 {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let a = self.approx();
        write!(f, "Vector_3({:?}, {:?}, {:?})", a[0], a[1], a[2])
    }
}

impl Vector_3 {
    fn make(op: Vec_op) -> Self {
        // Lazy_construction (Lazy.h 1160-1180): the approximation from the arguments' current
        // approximations; none of these constructions compares, so none throws
        let at = match &op {
            Vec_op::Normal(p, q, r) => {
                let (pa, qa, ra) = (p.approx(), q.approx(), r.approx());
                cross(&vsub(&qa, &pa), &vsub(&ra, &pa))
            }
            Vec_op::From_nts(x, y, z) => [x.approx(), y.approx(), z.approx()],
            Vec_op::Cross(v, w) => cross(&v.approx(), &w.approx()),
            Vec_op::Pruned => unreachable!("a new vector has a construction"),
        };
        Vector_3(Rc::new(Vec_rep { at: Cell::new(at), et: RefCell::new(None), op: RefCell::new(op) }))
    }

    /// `Epeck::Construct_normal_3()(p, q, r)`
    pub fn normal(p: &Point_3, q: &Point_3, r: &Point_3) -> Self {
        Self::make(Vec_op::Normal(p.clone(), q.clone(), r.clone()))
    }

    /// `approx()`: the current approximation
    pub fn approx(&self) -> [Interval_nt; 3] {
        self.0.at.get()
    }

    /// `exact()` (Lazy.h `Lazy_rep::exact`): computed once from the arguments' exact values; the
    /// approximation becomes `E2A` of it (`set_at`) and the arguments are dropped
    pub fn exact(&self) -> [Gmpq; 3] {
        if let Some(e) = self.0.et.borrow().as_ref() {
            return e.clone();
        }
        let op = std::mem::replace(&mut *self.0.op.borrow_mut(), Vec_op::Pruned);
        let e: [Gmpq; 3] = match op {
            Vec_op::Normal(p, q, r) => {
                let (pe, qe, re) = (p.exact(), q.exact(), r.exact());
                cross(&vsub(&qe, &pe), &vsub(&re, &pe))
            }
            Vec_op::From_nts(x, y, z) => [x.exact(), y.exact(), z.exact()],
            Vec_op::Cross(v, w) => cross(&v.exact(), &w.exact()),
            Vec_op::Pruned => unreachable!("a pruned vector has its exact value"),
        };
        self.0.at.set([e2a(&e[0]), e2a(&e[1]), e2a(&e[2])]);
        *self.0.et.borrow_mut() = Some(e.clone());
        e
    }

    /// `v.x()` / `v.y()` / `v.z()` (`Lazy_construction_nt` of `Compute_x_3` ...): a lazy number
    /// whose approximation is the vector's current one
    fn coord(&self, i: usize) -> Lazy_nt {
        Lazy_nt::make(Nt_op::Coord(self.clone(), i))
    }
}

/// The operations a lazy number of the traits comes from
enum Nt_op {
    Coord(Vector_3, usize),
    /// `Lazy_exact_Opp`
    Opp(Lazy_nt),
    /// `Lazy_exact_Abs`
    Abs(Lazy_nt),
    /// an `int` argument of a construction (`0`)
    Int(i32),
    Pruned,
}

struct Nt_rep {
    at: Cell<Interval_nt>,
    et: RefCell<Option<Gmpq>>,
    op: RefCell<Nt_op>,
}

/// `Lazy_exact_nt<Gmpq>` as the traits' constructor makes them
#[derive(Clone)]
struct Lazy_nt(Rc<Nt_rep>);

impl Lazy_nt {
    fn make(op: Nt_op) -> Self {
        let at = match &op {
            Nt_op::Coord(v, i) => v.approx()[*i],
            Nt_op::Opp(a) => ia_neg(&a.approx()),
            Nt_op::Abs(a) => ia_abs(&a.approx()),
            Nt_op::Int(i) => Interval_nt::new(*i as f64),
            Nt_op::Pruned => unreachable!("a new number has an operation"),
        };
        Lazy_nt(Rc::new(Nt_rep { at: Cell::new(at), et: RefCell::new(None), op: RefCell::new(op) }))
    }
    fn approx(&self) -> Interval_nt {
        self.0.at.get()
    }
    /// Lazy_exact_nt.h 270-292 `update_exact`: the exact value from the operand's; the
    /// approximation is replaced unless it is a point; the operand is dropped
    fn exact(&self) -> Gmpq {
        if let Some(e) = self.0.et.borrow().as_ref() {
            return e.clone();
        }
        let op = std::mem::replace(&mut *self.0.op.borrow_mut(), Nt_op::Pruned);
        let e = match op {
            Nt_op::Coord(v, i) => v.exact()[i].clone(),
            Nt_op::Opp(a) => a.exact().neg(),
            Nt_op::Abs(a) => a.exact().abs(),
            Nt_op::Int(i) => Gmpq::from_i32(i),
            Nt_op::Pruned => unreachable!("a pruned number has its exact value"),
        };
        if !self.approx().is_point() {
            self.0.at.set(e2a(&e));
        }
        *self.0.et.borrow_mut() = Some(e.clone());
        e
    }
    /// Lazy_exact_nt.h 583-595 `operator<(a, b)` (`a` and `b` never identical here)
    fn less(&self, b: &Lazy_nt) -> bool {
        if let Some(r) = ia_less(&self.approx(), &b.approx()) {
            return r;
        }
        let ea = self.exact();
        let eb = b.exact();
        Gmpq::compare(&ea, &eb) == Sign::NEGATIVE
    }
}

/// `Projection_traits_3<Epeck>` = `Filtered_projection_traits_3<Epeck>`
#[derive(Clone, Debug)]
pub struct Projection_traits_3 {
    n: Vector_3,
    b1: Vector_3,
    b2: Vector_3,
}

impl Projection_traits_3 {
    /// Projection_traits_base_3.h 386-402, `Projection_traits_base_3(const Vector_3& n_)`
    pub fn new(n: Vector_3) -> Self {
        let nx = n.coord(0);
        let ny = n.coord(1);
        let nz = n.coord(2);
        // `CGAL::abs(nz) >= CGAL::abs(ny)` = `!(abs(nz) < abs(ny))` (boost::totally_ordered)
        let abs_nz = Lazy_nt::make(Nt_op::Abs(nz.clone()));
        let abs_ny = Lazy_nt::make(Nt_op::Abs(ny.clone()));
        let b1 = if !abs_nz.less(&abs_ny) {
            let mnx = Lazy_nt::make(Nt_op::Opp(nx));
            Vector_3::make(Vec_op::From_nts(nz, Lazy_nt::make(Nt_op::Int(0)), mnx))
        } else {
            let mnx = Lazy_nt::make(Nt_op::Opp(nx));
            Vector_3::make(Vec_op::From_nts(ny, mnx, Lazy_nt::make(Nt_op::Int(0))))
        };
        let b2 = Vector_3::make(Vec_op::Cross(n.clone(), b1.clone()));
        Projection_traits_3 { n, b1, b2 }
    }

    /// `normal()`
    pub fn normal(&self) -> &Vector_3 {
        &self.n
    }
    /// `base1()`
    pub fn base1(&self) -> &Vector_3 {
        &self.b1
    }
    /// `base2()`
    pub fn base2(&self) -> &Vector_3 {
        &self.b2
    }

    /// `Filtered_predicate_with_state<..., Compare_along_axis, ...>(base)(p, q)`
    fn filtered_compare_along_axis(base: &Vector_3, p: &Point_3, q: &Point_3) -> Comparison_result {
        let ap = base.approx();
        if let Some(r) = compare_along_axis(&ap, &p.approx(), &q.approx()) {
            return r;
        }
        let ep = base.exact();
        compare_along_axis(&ep, &p.exact(), &q.exact()).expect("exact")
    }
}

impl Triangulation_traits_2 for Projection_traits_3 {
    type Point_2 = Point_3;
    /// `Triangulation_structural_filtering_traits<Projection_traits_3<Epeck>>` is the unspecialised
    /// template (Triangulation_structural_filtering_traits.h 20-23): false
    const USE_STRUCTURAL_FILTERING: bool = false;

    /// a default-constructed `Epeck::Point_3` (the origin)
    fn default_point(&self) -> Point_3 {
        Point_3::new(0.0, 0.0, 0.0)
    }

    fn orientation_2(&self, p: &Point_3, q: &Point_3, r: &Point_3) -> Orientation {
        let an = self.n.approx();
        if let Some(s) = projected_orientation(&an, &p.approx(), &q.approx(), &r.approx()) {
            return s;
        }
        let en = self.n.exact();
        projected_orientation(&en, &p.exact(), &q.exact(), &r.exact()).expect("exact")
    }

    fn compare_x_2(&self, p: &Point_3, q: &Point_3) -> Comparison_result {
        Self::filtered_compare_along_axis(&self.b1, p, q)
    }

    fn compare_y_2(&self, p: &Point_3, q: &Point_3) -> Comparison_result {
        Self::filtered_compare_along_axis(&self.b2, p, q)
    }

    fn side_of_oriented_circle_2(&self, p: &Point_3, q: &Point_3, r: &Point_3, t: &Point_3) -> Oriented_side {
        let an = self.n.approx();
        if let Some(s) = projected_side_of_oriented_circle(&an, &p.approx(), &q.approx(), &r.approx(), &t.approx()) {
            return s;
        }
        let en = self.n.exact();
        projected_side_of_oriented_circle(&en, &p.exact(), &q.exact(), &r.exact(), &t.exact()).expect("exact")
    }

    /// Triangulation_2.h 3130-3153 on `Get_approx` of the lazy points: `to_double` of an interval
    /// is `(sup + inf) * 0.5` (Interval_nt.h 1101-1108); the determinant's `a00*a11 - a10*a01`
    /// contracted as Epick's
    fn has_inexact_negative_orientation(&self, p: &Point_3, q: &Point_3, r: &Point_3) -> bool {
        let td = |i: &Interval_nt| (i.sup() + i.inf()) * 0.5;
        let (pa, qa, ra) = (p.approx(), q.approx(), r.approx());
        let (px, py, qx, qy, rx, ry) = (td(&pa[0]), td(&pa[1]), td(&qa[0]), td(&qa[1]), td(&ra[0]), td(&ra[1]));
        let pqx = qx - px;
        let pqy = qy - py;
        let prx = rx - px;
        let pry = ry - py;
        pqx.mul_add(pry, -(prx * pqy)) < 0.0
    }

    fn ct_intersection(&self, _pa: &Point_3, _pb: &Point_3, _pc: &Point_3, _pd: &Point_3) -> Option<Point_3> {
        panic!("Constrained_triangulation_2::intersect over Projection_traits_3<Epeck> (Projected_intersect_3) is not ported: two constraints cross")
    }

    fn ct_limit_intersection(&self, _pa: &Point_3, _pb: &Point_3, _pc: &Point_3, _pd: &Point_3) -> i32 {
        panic!("Constrained_triangulation_2::limit_intersection over Projection_traits_3<Epeck> is not ported: two constraints cross")
    }
}
