//! The exact field type of `Exact_predicates_exact_constructions_kernel` (CGAL 5.4): `Epeck_ft` is
//! `Exact_field_selector<double>::Type` (Exact_type_selector.h), `Gmpq` with the pin's GMP. A
//! rational number: every value an `Epeck` construction of double coordinates produces is one, and
//! every predicate on it is decided exactly.
//!
//! Here the numerator and the denominator are `Mpzf` integers times powers of two (this crate's
//! exact ring, mpzf.rs); the value is not reduced to lowest terms (`mpq_canonicalize` is not
//! needed for a sign or a comparison, which is all the predicates read), so two equal values may
//! have different representations. `compare` and `sign` are exact.

use crate::mpzf::Mpzf;
use crate::r#enum::{Comparison_result, Sign};

/// `num / den` with `den > 0`.
#[derive(Debug, Clone)]
pub struct Gmpq {
    num: Mpzf,
    den: Mpzf,
}

fn neg_mpzf(a: &Mpzf) -> Mpzf {
    Mpzf::zero().sub(a)
}

impl Gmpq {
    /// Gmpq.h, `Gmpq(double)`: exact.
    pub fn from_f64(d: f64) -> Gmpq {
        Gmpq { num: Mpzf::from_f64(d), den: Mpzf::from_f64(1.0) }
    }

    /// Gmpq.h, `Gmpq(int)`.
    pub fn from_i32(i: i32) -> Gmpq {
        Gmpq::from_f64(i as f64)
    }

    /// `num / den` (`den != 0`).
    pub fn from_num_den(num: Mpzf, den: Mpzf) -> Gmpq {
        match den.sign() {
            Sign::NEGATIVE => Gmpq { num: neg_mpzf(&num), den: neg_mpzf(&den) },
            Sign::POSITIVE => Gmpq { num, den },
            Sign::ZERO => panic!("Gmpq with a zero denominator"),
        }
    }

    pub fn numerator(&self) -> &Mpzf {
        &self.num
    }

    pub fn denominator(&self) -> &Mpzf {
        &self.den
    }

    /// Gmpq.h, `operator+` (mpq_add).
    pub fn add(&self, b: &Gmpq) -> Gmpq {
        Gmpq { num: self.num.mul(&b.den).add(&b.num.mul(&self.den)), den: self.den.mul(&b.den) }
    }

    /// Gmpq.h, `operator-` (mpq_sub).
    pub fn sub(&self, b: &Gmpq) -> Gmpq {
        Gmpq { num: self.num.mul(&b.den).sub(&b.num.mul(&self.den)), den: self.den.mul(&b.den) }
    }

    /// Gmpq.h, `operator*` (mpq_mul).
    pub fn mul(&self, b: &Gmpq) -> Gmpq {
        Gmpq { num: self.num.mul(&b.num), den: self.den.mul(&b.den) }
    }

    /// Gmpq.h, `operator/` (mpq_div), `b != 0`.
    pub fn div(&self, b: &Gmpq) -> Gmpq {
        Gmpq::from_num_den(self.num.mul(&b.den), self.den.mul(&b.num))
    }

    /// Gmpq.h, unary `operator-` (mpq_neg).
    pub fn neg(&self) -> Gmpq {
        Gmpq { num: neg_mpzf(&self.num), den: self.den.clone() }
    }

    /// Gmpq.h, `sign()` (mpq_sgn).
    pub fn sign(&self) -> Sign {
        self.num.sign()
    }

    pub fn is_zero(&self) -> bool {
        self.num.sign() == Sign::ZERO
    }

    /// `CGAL_NTS abs`.
    pub fn abs(&self) -> Gmpq {
        if self.sign() == Sign::NEGATIVE {
            self.neg()
        } else {
            self.clone()
        }
    }

    /// Gmpq.h, `compare` (mpq_cmp).
    pub fn compare(a: &Gmpq, b: &Gmpq) -> Comparison_result {
        a.num.mul(&b.den).sub(&b.num.mul(&a.den)).sign()
    }

    /// Value equality.
    pub fn equal(a: &Gmpq, b: &Gmpq) -> bool {
        Gmpq::compare(a, b) == Sign::ZERO
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_field_operations() {
        let third = Gmpq::from_i32(1).div(&Gmpq::from_i32(3));
        let sum = third.add(&third).add(&third);
        assert!(Gmpq::equal(&sum, &Gmpq::from_i32(1)));
        let a = Gmpq::from_f64(0.1);
        let b = Gmpq::from_f64(-0.3);
        assert_eq!(Gmpq::compare(&a, &b), Sign::POSITIVE);
        assert_eq!(a.div(&b).sign(), Sign::NEGATIVE);
        assert!(Gmpq::equal(&a.div(&b).mul(&b), &a));
        assert_eq!(b.abs().sub(&Gmpq::from_f64(0.3)).sign(), Sign::ZERO);
    }
}
