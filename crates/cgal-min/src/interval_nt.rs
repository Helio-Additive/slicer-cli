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


/// x = fl(a / b) rounded down and up: the remainder `a - x*b` (exact by FMA) tells on which side of
/// `x` the quotient lies
#[inline]
fn div_down_up(a: f64, b: f64) -> (f64, f64) {
    let x = a / b;
    if !x.is_finite() || x == 0.0 && a != 0.0 {
        // overflow, or underflow to zero: the outward steps CGAL's rounding gives
        if x.is_nan() {
            return (f64::NEG_INFINITY, f64::INFINITY);
        }
        if x == 0.0 {
            return if (a < 0.0) != (b < 0.0) { (-f64::from_bits(1), x) } else { (x, f64::from_bits(1)) };
        }
        return if x > 0.0 { (f64::MAX, x) } else { (x, -f64::MAX) };
    }
    if x != 0.0 && x.abs() < f64::from_bits(0x0360_0000_0000_0000) {
        // as for products: the remainder can fall under the subnormal range
        return (x.next_down(), x.next_up());
    }
    let r = (-x).mul_add(b, a);
    // sign(q - x) = sign(r) * sign(b)
    let above = (r > 0.0) == (b > 0.0) && r != 0.0;
    let below = (r > 0.0) != (b > 0.0) && r != 0.0;
    let down = if below { x.next_down() } else { x };
    let up = if above { x.next_up() } else { x };
    (down, up)
}


/// `CGAL_IA_ADD(a, b)` under `Protect_FPU_rounding<true>` (rounding towards +infinity)
#[inline]
fn up_add(a: f64, b: f64) -> f64 {
    add_down_up(a, b).1
}

/// `CGAL_IA_MUL(a, b)` rounded towards +infinity
#[inline]
fn up_mul(a: f64, b: f64) -> f64 {
    mul_down_up(a, b).1
}

/// `(std::max)(a, b)`: `(a < b) ? b : a`
#[inline]
fn std_max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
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

    /// Interval_nt.h:457-468, `operator+` (the branch without SSE2, the pin's arm64 build):
    /// `[-CGAL_IA_ADD(-a.inf(), -b.inf()), CGAL_IA_ADD(a.sup(), b.sup())]`, each `CGAL_IA_ADD`
    /// rounded up (so an exact zero lower bound is `-0`)
    pub fn add(&self, b: &Interval_nt) -> Interval_nt {
        Interval_nt { inf: -up_add(-self.inf, -b.inf), sup: up_add(self.sup, b.sup) }
    }

    /// Interval_nt.h:500-508, `operator-`:
    /// `[-CGAL_IA_ADD(b.sup(), -a.inf()), CGAL_IA_ADD(a.sup(), -b.inf())]`
    pub fn sub(&self, b: &Interval_nt) -> Interval_nt {
        Interval_nt { inf: -up_add(b.sup, -self.inf), sup: up_add(self.sup, -b.inf) }
    }

    /// Interval_nt.h:522-687, `operator*`, the branch without SSE2 (636-686): by the signs of the
    /// bounds, each product rounded up (`CGAL_IA_MUL`), the lower bound negated
    pub fn mul(&self, b: &Interval_nt) -> Interval_nt {
        let a = self;
        if a.inf >= 0.0 {
            // a>=0
            let mut aa = a.inf;
            let mut bb = a.sup;
            if bb <= 0.0 {
                return Interval_nt::new(0.0); // In case b has an infinite bound, avoid NaN.
            }
            if b.inf < 0.0 {
                aa = bb;
                if b.sup < 0.0 {
                    bb = a.inf;
                }
            }
            let r = if b.sup == 0.0 { 0.0 } else { up_mul(bb, b.sup) }; // In case bb is infinite, avoid NaN.
            Interval_nt { inf: -up_mul(aa, -b.inf), sup: r }
        } else if a.sup <= 0.0 {
            // a<=0
            let mut aa = a.sup;
            let mut bb = a.inf;
            if b.inf < 0.0 {
                aa = bb;
                if b.sup <= 0.0 {
                    bb = a.sup;
                }
            } else if b.sup <= 0.0 {
                return Interval_nt::new(0.0); // In case a has an infinite bound, avoid NaN.
            }
            Interval_nt { inf: -up_mul(-bb, b.sup), sup: up_mul(-aa, -b.inf) }
        } else {
            // 0 \in a
            if b.inf >= 0.0 {
                // b>=0
                if b.sup <= 0.0 {
                    return Interval_nt::new(0.0); // In case a has an infinite bound, avoid NaN.
                } else {
                    return Interval_nt { inf: -up_mul(-a.inf, b.sup), sup: up_mul(a.sup, b.sup) };
                }
            }
            if b.sup <= 0.0 {
                // b<=0
                return Interval_nt { inf: -up_mul(a.sup, -b.inf), sup: up_mul(-a.inf, -b.inf) };
            }
            // 0 \in b
            let tmp1 = up_mul(-a.inf, b.sup);
            let tmp2 = up_mul(a.sup, -b.inf);
            let tmp3 = up_mul(-a.inf, -b.inf);
            let tmp4 = up_mul(a.sup, b.sup);
            Interval_nt { inf: -std_max(tmp1, tmp2), sup: std_max(tmp3, tmp4) }
        }
    }

    /// Interval_nt.h:722-812 `operator/` (the branch without SSE2, which the pin's arm64 build
    /// compiles): by the sign of the divisor, the lower bound is `a.inf()` over the divisor's bound
    /// rounded down (`-CGAL_IA_DIV(-a.inf(), aa)`), the upper `a.sup()` over the other rounded up;
    /// a divisor containing zero gives `largest()`, `[-inf, +inf]`.
    pub fn div(&self, b: &Interval_nt) -> Interval_nt {
        if b.inf > 0.0 {
            // b>0
            let mut aa = b.sup;
            let mut bb = b.inf;
            if self.inf < 0.0 {
                aa = bb;
                if self.sup < 0.0 {
                    bb = b.sup;
                }
            }
            Interval_nt { inf: div_down_up(self.inf, aa).0, sup: div_down_up(self.sup, bb).1 }
        } else if b.sup < 0.0 {
            // b<0
            let mut aa = b.sup;
            let mut bb = b.inf;
            if self.inf < 0.0 {
                bb = aa;
                if self.sup < 0.0 {
                    aa = b.inf;
                }
            }
            Interval_nt { inf: div_down_up(self.sup, aa).0, sup: div_down_up(self.inf, bb).1 }
        } else {
            // b~0
            Interval_nt { inf: f64::NEG_INFINITY, sup: f64::INFINITY }
        }
    }

    /// Interval_nt.h:1155-1176 `square(d)`, the branch without SSE2: by the signs of the bounds,
    /// each square rounded up, the lower bound negated; `[0, max(-inf, sup)^2]` around zero
    pub fn square(&self) -> Interval_nt {
        let d = self;
        if d.inf >= 0.0 {
            return Interval_nt { inf: -up_mul(-d.inf, d.inf), sup: up_mul(d.sup, d.sup) };
        }
        if d.sup <= 0.0 {
            return Interval_nt { inf: -up_mul(d.sup, -d.sup), sup: up_mul(-d.inf, -d.inf) };
        }
        let m = std_max(-d.inf, d.sup);
        Interval_nt { inf: 0.0, sup: up_mul(m, m) }
    }

    /// Interval_nt.h `is_point()`: `inf == sup`
    pub fn is_point(&self) -> bool {
        self.inf == self.sup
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
