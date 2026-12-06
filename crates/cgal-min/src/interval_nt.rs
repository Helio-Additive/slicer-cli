//! CGAL/Interval_nt.h (CGAL 5.4): the interval stage of `Filtered_predicate`.
//!
//! CGAL computes each bound with the FPU rounding towards +infinity (`Protect_FPU_rounding`, and
//! `-((-a) op b)` for the lower bound). Safe Rust cannot change the rounding mode, so each bound is
//! the round-to-nearest result moved one ulp outwards exactly when the operation was inexact in that
//! direction, which the exact error term (`two_sum`, FMA `two_product`) tells: that is the directed
//! rounding itself, so every bound equals CGAL's (barring overflow, where both give infinities, and
//! products below 2^-969, where the bounds are one ulp wider).

use crate::kernel_ft_c2::Nt;
use crate::r#enum::{Comparison_result, Sign, EQUAL, LARGER, SMALLER};

/// Interval_nt.h:60, `class Interval_nt`: `[inf, sup]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Interval_nt {
    inf: f64,
    sup: f64,
}

#[inline]
fn two_sum_err(a: f64, b: f64, x: f64) -> f64 {
    let bvirt = x - a;
    let avirt = x - bvirt;
    (a - avirt) + (b - bvirt)
}

/// x = fl(a + b) rounded down and up.
#[inline]
fn add_down_up(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    if !x.is_finite() {
        return (if x.is_nan() { f64::NEG_INFINITY } else { x }, if x.is_nan() { f64::INFINITY } else { x });
    }
    let e = two_sum_err(a, b, x);
    let down = if e < 0.0 { x.next_down() } else { x };
    let up = if e > 0.0 { x.next_up() } else { x };
    (down, up)
}

/// x = fl(a * b) rounded down and up.
#[inline]
fn mul_down_up(a: f64, b: f64) -> (f64, f64) {
    let x = a * b;
    if !x.is_finite() {
        return (if x.is_nan() { f64::NEG_INFINITY } else { x }, if x.is_nan() { f64::INFINITY } else { x });
    }
    // Below 2^-969 the error term of the product can itself fall under the subnormal range and
    // read as exact; there the bounds step one ulp out both ways (wider than CGAL's directed
    // rounding, so an answer is still right, and an uncertain one goes to the exact stage).
    if a != 0.0 && b != 0.0 && x.abs() < f64::from_bits(0x0360_0000_0000_0000) {
        return (x.next_down(), x.next_up());
    }
    let e = a.mul_add(b, -x);
    let down = if e < 0.0 { x.next_down() } else { x };
    let up = if e > 0.0 { x.next_up() } else { x };
    (down, up)
}

impl Interval_nt {
    /// Interval_nt.h, `Interval_nt(double d)`: the point interval.
    pub fn new(d: f64) -> Self {
        Interval_nt { inf: d, sup: d }
    }

    /// Interval_nt.h, `Interval_nt(double i, double s)`
    pub fn from_bounds(inf: f64, sup: f64) -> Self {
        Interval_nt { inf, sup }
    }

    pub fn inf(&self) -> f64 {
        self.inf
    }

    pub fn sup(&self) -> f64 {
        self.sup
    }

    /// Interval_nt.h:457-470, `operator+`
    pub fn add(&self, b: &Interval_nt) -> Interval_nt {
        Interval_nt { inf: add_down_up(self.inf, b.inf).0, sup: add_down_up(self.sup, b.sup).1 }
    }

    /// Interval_nt.h:500-510, `operator-`: `[a.inf - b.sup, a.sup - b.inf]`
    pub fn sub(&self, b: &Interval_nt) -> Interval_nt {
        Interval_nt { inf: add_down_up(self.inf, -b.sup).0, sup: add_down_up(self.sup, -b.inf).1 }
    }

    /// Interval_nt.h:522-580, `operator*`: CGAL picks the corner products by the signs of the
    /// bounds; the lower bound is the smallest corner product rounded down and the upper bound the
    /// largest rounded up, which is what the minimum and maximum over the four corners give.
    pub fn mul(&self, b: &Interval_nt) -> Interval_nt {
        let c = [
            mul_down_up(self.inf, b.inf),
            mul_down_up(self.inf, b.sup),
            mul_down_up(self.sup, b.inf),
            mul_down_up(self.sup, b.sup),
        ];
        let mut inf = c[0].0;
        let mut sup = c[0].1;
        for &(d, u) in &c[1..] {
            if d < inf {
                inf = d;
            }
            if u > sup {
                sup = u;
            }
        }
        // 0 * inf is NaN in a corner; CGAL's case analysis never forms it for finite bounds.
        Interval_nt { inf, sup }
    }

    /// Interval_nt.h:1200-1208, `sign`: `None` is `Uncertain<Sign>::indeterminate()`.
    pub fn sign(&self) -> Option<Sign> {
        if self.inf > 0.0 {
            return Some(Sign::POSITIVE);
        }
        if self.sup < 0.0 {
            return Some(Sign::NEGATIVE);
        }
        if self.inf == self.sup {
            return Some(Sign::ZERO);
        }
        None
    }

    /// Interval_nt.h:1210-1219, `compare`
    pub fn compare(d: &Interval_nt, e: &Interval_nt) -> Option<Comparison_result> {
        if d.inf > e.sup {
            return Some(LARGER);
        }
        if e.inf > d.sup {
            return Some(SMALLER);
        }
        if e.inf == d.sup && d.inf == e.sup {
            return Some(EQUAL);
        }
        None
    }
}

impl Nt for Interval_nt {
    fn from_f64(a: f64) -> Self {
        Interval_nt::new(a)
    }
    fn add(&self, b: &Self) -> Self {
        Interval_nt::add(self, b)
    }
    fn sub(&self, b: &Self) -> Self {
        Interval_nt::sub(self, b)
    }
    fn mul(&self, b: &Self) -> Self {
        Interval_nt::mul(self, b)
    }
    fn sign(&self) -> Option<Sign> {
        Interval_nt::sign(self)
    }
    fn compare(a: &Self, b: &Self) -> Option<Comparison_result> {
        Interval_nt::compare(a, b)
    }
}
