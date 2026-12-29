//! CGAL/Lazy_exact_nt.h (with the `Lazy_rep` of CGAL/Lazy.h), CGAL 5.4: `Lazy_exact_nt<Gmpq>`,
//! the number type of `Exact_predicates_exact_constructions_kernel`. A number holds an interval
//! approximation (`Interval_nt<false>`, computed when the number is made from its operands' current
//! approximations) and the expression it came from; its exact value is computed on demand
//! (`exact()`), which computes the operands' exact values first, replaces the approximation by
//! `To_interval` of the exact value unless it was a point, and drops the operands (`prune_dag`).
//!
//! What the corefinement reads of it is `To_double` (Lazy_exact_nt.h:1081-1103): the approximation
//! when it is a point, its midpoint when it is precise enough
//! (`has_smaller_relative_precision(approx, 1e-5)`), else the midpoint after `exact()`.
//!
//! The DAG of C++ (`Lazy_exact_nt` is a handle on a reference-counted `Lazy_rep`) is an `Rc` of a
//! node here; the approximation and the exact value change in place as in C++ (`Cell` /
//! `RefCell`).

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use crate::gmpq::Gmpq;
use crate::interval_nt::Interval_nt;

/// The expression a node came from (Lazy_exact_nt.h:124-360: `Lazy_exact_Cst`, the unary and the
/// binary operation nodes); `Pruned` once its exact value is known (`prune_dag`).
enum Op {
    Cst(f64),
    Opp(Lazy_exact_nt),
    Add(Lazy_exact_nt, Lazy_exact_nt),
    Sub(Lazy_exact_nt, Lazy_exact_nt),
    Mul(Lazy_exact_nt, Lazy_exact_nt),
    Div(Lazy_exact_nt, Lazy_exact_nt),
    Pruned,
}

struct Rep {
    at: Cell<Interval_nt>,
    et: RefCell<Option<Gmpq>>,
    op: RefCell<Op>,
}

/// Lazy_exact_nt.h:368-560 `class Lazy_exact_nt<ET>` with `ET = Gmpq`.
#[derive(Clone)]
pub struct Lazy_exact_nt(Rc<Rep>);

/// Lazy_exact_nt.h:550-553: the relative precision `To_double` accepts without computing the exact
/// value (`relative_precision_of_to_double`, 0.00001 by default).
pub const RELATIVE_PRECISION_OF_TO_DOUBLE: f64 = 0.00001;

impl Lazy_exact_nt {
    fn make(at: Interval_nt, op: Op) -> Self {
        Lazy_exact_nt(Rc::new(Rep { at: Cell::new(at), et: RefCell::new(None), op: RefCell::new(op) }))
    }

    /// `Lazy_exact_nt(double d)` (`Lazy_exact_Cst`, Lazy_exact_nt.h:144-158, 384-388): the point `[d, d]`
    pub fn from_f64(d: f64) -> Self {
        Self::make(Interval_nt::new(d), Op::Cst(d))
    }

    /// `approx()`: the current interval
    pub fn approx(&self) -> Interval_nt {
        self.0.at.get()
    }

    /// `identical(b)`: the same representation
    pub fn identical(&self, b: &Lazy_exact_nt) -> bool {
        Rc::ptr_eq(&self.0, &b.0)
    }

    /// `exact()` (Lazy.h `Lazy::exact()` -> `update_exact()`): the exact value, computed once
    pub fn exact(&self) -> Gmpq {
        if let Some(e) = self.0.et.borrow().as_ref() {
            return e.clone();
        }
        let op = std::mem::replace(&mut *self.0.op.borrow_mut(), Op::Pruned);
        let (et, set_at) = match &op {
            // Lazy_exact_nt.h:151-155 `Lazy_exact_Cst::update_exact` (`keep_at`): the approximation (a point) stays
            Op::Cst(d) => (Gmpq::from_f64(*d), false),
            // Lazy_exact_nt.h:273-294 (unary) and 297-318 (binary): `set_at` unless the
            // approximation is a point
            Op::Opp(a) => (a.exact().neg(), true),
            Op::Add(a, b) => (a.exact().add(&b.exact()), true),
            Op::Sub(a, b) => (a.exact().sub(&b.exact()), true),
            Op::Mul(a, b) => (a.exact().mul(&b.exact()), true),
            Op::Div(a, b) => (a.exact().div(&b.exact()), true),
            Op::Pruned => unreachable!("a pruned node has its exact value"),
        };
        if set_at && !self.0.at.get().is_point() {
            let (i, s) = et.to_interval();
            self.0.at.set(Interval_nt::from_bounds(i, s));
        }
        *self.0.et.borrow_mut() = Some(et.clone());
        drop(op); // prune_dag
        et
    }

    /// Lazy_exact_nt.h:408-412 unary `operator-` (`Lazy_exact_Opp`)
    pub fn opposite(&self) -> Self {
        let a = self.approx();
        Self::make(Interval_nt::from_bounds(-a.sup(), -a.inf()), Op::Opp(self.clone()))
    }

    /// Lazy_exact_nt.h:647-654 `operator+` (`Lazy_exact_Add`)
    pub fn add(&self, b: &Lazy_exact_nt) -> Self {
        Self::make(self.approx().add(&b.approx()), Op::Add(self.clone(), b.clone()))
    }

    /// Lazy_exact_nt.h:656-663 `operator-` (`Lazy_exact_Sub`)
    pub fn sub(&self, b: &Lazy_exact_nt) -> Self {
        Self::make(self.approx().sub(&b.approx()), Op::Sub(self.clone(), b.clone()))
    }

    /// Lazy_exact_nt.h:665-672 `operator*` (`Lazy_exact_Mul`)
    pub fn mul(&self, b: &Lazy_exact_nt) -> Self {
        Self::make(self.approx().mul(&b.approx()), Op::Mul(self.clone(), b.clone()))
    }

    /// Lazy_exact_nt.h:674-682 `operator/` (`Lazy_exact_Div`; its `CGAL_precondition(b != 0)` is
    /// compiled out in the pin's release build)
    pub fn div(&self, b: &Lazy_exact_nt) -> Self {
        Self::make(self.approx().div(&b.approx()), Op::Div(self.clone(), b.clone()))
    }
}

/// Interval_nt.h:868-876 `fit_in_double(d, r)`: the interval is a point
fn fit_in_double(d: &Interval_nt) -> Option<f64> {
    if d.is_point() {
        Some(d.inf())
    } else {
        None
    }
}

/// Interval_nt.h:889-900 `magnitude(d)`: `max(|inf|, |sup|)`
fn magnitude(d: &Interval_nt) -> f64 {
    let (a, b) = (d.inf().abs(), d.sup().abs());
    if a < b {
        b
    } else {
        a
    }
}

/// Interval_nt.h:902-919 `radius(d)`: `width(d) / 2`, `width(d) = sup - inf`
fn radius(d: &Interval_nt) -> f64 {
    (d.sup() - d.inf()) / 2.0
}

/// Interval_nt.h:924-930 `has_smaller_relative_precision(d, prec)`
pub fn has_smaller_relative_precision(d: &Interval_nt, prec: f64) -> bool {
    magnitude(d) == 0.0 || radius(d) < prec * magnitude(d)
}

/// Interval_nt.h:1102-1108 `to_double(const Interval_nt&)`: `(sup + inf) * 0.5`
pub fn interval_to_double(d: &Interval_nt) -> f64 {
    (d.sup() + d.inf()) * 0.5
}

/// Lazy_exact_nt.h:1081-1103 `Real_embeddable_traits<Lazy_exact_nt<ET>>::To_double`
pub fn to_double(a: &Lazy_exact_nt) -> f64 {
    let app = a.approx();
    if let Some(r) = fit_in_double(&app) {
        return r;
    }

    // If it's precise enough, then OK.
    if has_smaller_relative_precision(&app, RELATIVE_PRECISION_OF_TO_DOUBLE) {
        return interval_to_double(&app);
    }

    // Otherwise we trigger exact computation first,
    // which will refine the approximation.
    a.exact();
    interval_to_double(&a.approx())
}
