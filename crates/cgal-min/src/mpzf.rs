//! The exact stage of the filtered predicates, as CGAL/Mpzf.h's number model (CGAL 5.4): an
//! integer times a power of two (`data_ * 2^(64 * exp)`, Mpzf.h:259), exact under `+`, `-`, `*`.
//!
//! CGAL's `Filtered_predicate` (Filtered_predicate.h) falls back to the exact kernel when the
//! interval stage is not certain (`Mpzf` or `Gmpq`, both exact; Mpzf.h builds on GMP's `mpn`
//! routines, which this crate does not have). Here the integer is a little-endian vector of 32-bit
//! limbs and the exponent counts bits; the value is the same, so is the sign every predicate
//! returns, and it is exact for every finite double input (subnormals included).

use crate::kernel_ft_c2::Nt;
use crate::r#enum::{Comparison_result, Sign};
use std::cmp::Ordering;

/// `sign * mag * 2^exp`; zero has an empty `mag`.
#[derive(Debug, Clone, PartialEq)]
pub struct Mpzf {
    neg: bool,
    mag: Vec<u32>,
    exp: i64,
}

fn trim(v: &mut Vec<u32>) {
    while v.last() == Some(&0) {
        v.pop();
    }
}

pub(crate) fn shl(v: &[u32], bits: u64) -> Vec<u32> {
    if v.is_empty() {
        return Vec::new();
    }
    let limbs = (bits / 32) as usize;
    let r = (bits % 32) as u32;
    let mut out = vec![0u32; limbs];
    out.reserve(v.len() + 1);
    if r == 0 {
        out.extend_from_slice(v);
    } else {
        let mut carry = 0u32;
        for &x in v {
            out.push((x << r) | carry);
            carry = x >> (32 - r);
        }
        out.push(carry);
    }
    trim(&mut out);
    out
}

pub(crate) fn cmp_mag(a: &[u32], b: &[u32]) -> Ordering {
    if a.len() != b.len() {
        return a.len().cmp(&b.len());
    }
    for i in (0..a.len()).rev() {
        if a[i] != b[i] {
            return a[i].cmp(&b[i]);
        }
    }
    Ordering::Equal
}

fn add_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
    let n = a.len().max(b.len());
    let mut out = Vec::with_capacity(n + 1);
    let mut carry = 0u64;
    for i in 0..n {
        let s = *a.get(i).unwrap_or(&0) as u64 + *b.get(i).unwrap_or(&0) as u64 + carry;
        out.push(s as u32);
        carry = s >> 32;
    }
    if carry != 0 {
        out.push(carry as u32);
    }
    out
}

/// a - b with a >= b
pub(crate) fn sub_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
    let mut out = Vec::with_capacity(a.len());
    let mut borrow = 0i64;
    for i in 0..a.len() {
        let mut d = a[i] as i64 - *b.get(i).unwrap_or(&0) as i64 - borrow;
        if d < 0 {
            d += 1i64 << 32;
            borrow = 1;
        } else {
            borrow = 0;
        }
        out.push(d as u32);
    }
    trim(&mut out);
    out
}

fn mul_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
    if a.is_empty() || b.is_empty() {
        return Vec::new();
    }
    let mut out = vec![0u32; a.len() + b.len()];
    for (i, &x) in a.iter().enumerate() {
        let mut carry = 0u64;
        for (j, &y) in b.iter().enumerate() {
            let t = out[i + j] as u64 + (x as u64) * (y as u64) + carry;
            out[i + j] = t as u32;
            carry = t >> 32;
        }
        let mut k = i + b.len();
        while carry != 0 {
            let t = out[k] as u64 + carry;
            out[k] = t as u32;
            carry = t >> 32;
            k += 1;
        }
    }
    trim(&mut out);
    out
}

impl Mpzf {
    /// `(negative, magnitude, exp)` with the value `±magnitude * 2^exp` (magnitude little-endian
    /// 32-bit limbs, empty for zero): what `Gmpq::to_interval` rounds
    pub(crate) fn parts(&self) -> (bool, &[u32], i64) {
        (self.neg, &self.mag, self.exp)
    }

    pub fn zero() -> Self {
        Mpzf { neg: false, mag: Vec::new(), exp: 0 }
    }

    /// Mpzf.h, `Mpzf(double d)`: the double's integer significand and binary exponent.
    pub fn from_f64(d: f64) -> Self {
        assert!(d.is_finite(), "Mpzf(double) of a non-finite value");
        if d == 0.0 {
            return Self::zero();
        }
        let bits = d.to_bits();
        let neg = (bits >> 63) != 0;
        let biased = ((bits >> 52) & 0x7ff) as i64;
        let frac = bits & ((1u64 << 52) - 1);
        let (m, e) = if biased == 0 { (frac, -1074) } else { (frac | (1u64 << 52), biased - 1075) };
        let mut mag = vec![m as u32, (m >> 32) as u32];
        trim(&mut mag);
        Mpzf { neg, mag, exp: e }
    }

    fn signed_add(&self, b: &Mpzf, b_neg: bool) -> Mpzf {
        if b.mag.is_empty() {
            return self.clone();
        }
        if self.mag.is_empty() {
            return Mpzf { neg: b_neg, mag: b.mag.clone(), exp: b.exp };
        }
        let e = self.exp.min(b.exp);
        let a_mag = shl(&self.mag, (self.exp - e) as u64);
        let b_mag = shl(&b.mag, (b.exp - e) as u64);
        if self.neg == b_neg {
            return Mpzf { neg: self.neg, mag: add_mag(&a_mag, &b_mag), exp: e };
        }
        match cmp_mag(&a_mag, &b_mag) {
            Ordering::Equal => Self::zero(),
            Ordering::Greater => Mpzf { neg: self.neg, mag: sub_mag(&a_mag, &b_mag), exp: e },
            Ordering::Less => Mpzf { neg: b_neg, mag: sub_mag(&b_mag, &a_mag), exp: e },
        }
    }

    /// Mpzf.h, `operator+`
    pub fn add(&self, b: &Mpzf) -> Mpzf {
        self.signed_add(b, b.neg)
    }

    /// Mpzf.h, `operator-`
    pub fn sub(&self, b: &Mpzf) -> Mpzf {
        self.signed_add(b, !b.neg)
    }

    /// Mpzf.h, `operator*`
    pub fn mul(&self, b: &Mpzf) -> Mpzf {
        let mag = mul_mag(&self.mag, &b.mag);
        if mag.is_empty() {
            return Self::zero();
        }
        Mpzf { neg: self.neg != b.neg, mag, exp: self.exp + b.exp }
    }

    /// Mpzf.h, `sign()`
    pub fn sign(&self) -> Sign {
        if self.mag.is_empty() {
            Sign::ZERO
        } else if self.neg {
            Sign::NEGATIVE
        } else {
            Sign::POSITIVE
        }
    }
}

impl Nt for Mpzf {
    fn from_f64(a: f64) -> Self {
        Mpzf::from_f64(a)
    }
    fn add(&self, b: &Self) -> Self {
        Mpzf::add(self, b)
    }
    fn sub(&self, b: &Self) -> Self {
        Mpzf::sub(self, b)
    }
    fn mul(&self, b: &Self) -> Self {
        Mpzf::mul(self, b)
    }
    fn sign(&self) -> Option<Sign> {
        Some(Mpzf::sign(self))
    }
    fn compare(a: &Self, b: &Self) -> Option<Comparison_result> {
        Some(a.sub(b).sign())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_ring_operations() {
        let a = Mpzf::from_f64(0.1);
        let b = Mpzf::from_f64(0.2);
        let c = Mpzf::from_f64(0.1 + 0.2);
        // 0.1 + 0.2 != fl(0.1 + 0.2) exactly
        assert_ne!(a.add(&b).sub(&c).sign(), Sign::ZERO);
        let tiny = Mpzf::from_f64(f64::from_bits(1));
        assert_eq!(tiny.mul(&tiny).sign(), Sign::POSITIVE);
        assert_eq!(a.sub(&a).sign(), Sign::ZERO);
        assert_eq!(Mpzf::from_f64(-3.0).mul(&Mpzf::from_f64(2.0)).sub(&Mpzf::from_f64(-6.0)).sign(), Sign::ZERO);
    }
}
