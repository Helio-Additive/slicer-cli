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
        if self.den == b.den {
            // the same denominator: the same value without growing it (mpq keeps lowest terms)
            return Gmpq { num: self.num.add(&b.num), den: self.den.clone() };
        }
        Gmpq { num: self.num.mul(&b.den).add(&b.num.mul(&self.den)), den: self.den.mul(&b.den) }
    }

    /// Gmpq.h, `operator-` (mpq_sub).
    pub fn sub(&self, b: &Gmpq) -> Gmpq {
        if self.den == b.den {
            return Gmpq { num: self.num.sub(&b.num), den: self.den.clone() };
        }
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
        if a.den == b.den {
            // positive denominators
            return a.num.sub(&b.num).sign();
        }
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

fn bitlen(v: &[u32]) -> i64 {
    match v.last() {
        None => 0,
        Some(&top) => (v.len() as i64 - 1) * 32 + (32 - top.leading_zeros()) as i64,
    }
}

impl Gmpq {
    /// Gmpq.h:104-126 `Real_embeddable_traits<Gmpq>::To_interval` (MPFR 3 or later): the value
    /// rounded away from zero to a double (`mpfr_set_q` and `mpfr_subnormalize` with `MPFR_RNDA`,
    /// `emin = -1073`, i.e. IEEE double rounding with subnormals); a point interval when that is
    /// exact and finite, else that double and the next one toward zero (`nextafter(i, 0)`).
    pub fn to_interval(&self) -> (f64, f64) {
        use crate::mpzf::{cmp_mag, shl, sub_mag};
        let (nneg, nm, ne) = self.num.parts();
        let (dneg, dm, de) = self.den.parts();
        if nm.is_empty() {
            return (0.0, 0.0);
        }
        let neg = nneg != dneg;
        // floor(log2(|num| / |den|))
        let l = bitlen(nm) - bitlen(dm);
        let a = shl(nm, (-l).max(0) as u64);
        let b = shl(dm, l.max(0) as u64);
        let fl = if cmp_mag(&a, &b) != std::cmp::Ordering::Less { l } else { l - 1 };
        let e = fl + ne - de;
        let (mag_bits, inexact): (u64, bool) = if e > 1023 {
            (0x7ff0_0000_0000_0000, true) // overflow: infinity
        } else {
            // the unit in the last place of the result
            let ulp_exp = if e >= -1022 { e - 52 } else { -1074 };
            let shift = ne - de - ulp_exp;
            let num_big = if shift >= 0 { shl(nm, shift as u64) } else { nm.to_vec() };
            let den_big = if shift < 0 { shl(dm, (-shift) as u64) } else { dm.to_vec() };
            // the quotient is below 2^53
            let mut rem = num_big;
            let mut q: u64 = 0;
            for bit in (0..=54u64).rev() {
                let d = shl(&den_big, bit);
                if cmp_mag(&rem, &d) != std::cmp::Ordering::Less {
                    rem = sub_mag(&rem, &d);
                    q |= 1u64 << bit;
                }
            }
            let inexact = !rem.is_empty();
            let q = q + inexact as u64; // away from zero
            let bits = if ulp_exp == -1074 {
                q // subnormal (or the smallest normal when q == 2^52)
            } else {
                let (q, biased) = if q == 1u64 << 53 { (1u64 << 52, ulp_exp + 1076) } else { (q, ulp_exp + 1075) };
                if biased >= 2047 {
                    0x7ff0_0000_0000_0000
                } else {
                    ((biased as u64) << 52) | (q - (1u64 << 52))
                }
            };
            (bits, inexact)
        };
        let i = f64::from_bits(mag_bits);
        if !inexact && i.is_finite() {
            let v = if neg { -i } else { i };
            return (v, v);
        }
        let s = f64::from_bits(mag_bits - 1); // nextafter(i, 0)
        if neg {
            (-i, -s)
        } else {
            (s, i)
        }
    }
}
