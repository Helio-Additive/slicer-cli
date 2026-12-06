//! The two scalar types libslic3r instantiates Eigen with (`float`, `double`): the arithmetic the kernels use,
//! with `mul_add` for the multiply-adds clang contracts.
use std::ops::{Add, Div, Mul, Neg, Sub};

pub trait Scalar:
    Copy + PartialEq + PartialOrd + Add<Output = Self> + Sub<Output = Self> + Mul<Output = Self> + Div<Output = Self> + Neg<Output = Self>
{
    const ZERO: Self;
    const ONE: Self;
    fn mul_add(self, a: Self, b: Self) -> Self;
}

impl Scalar for f32 {
    const ZERO: Self = 0.0;
    const ONE: Self = 1.0;
    #[inline]
    fn mul_add(self, a: Self, b: Self) -> Self {
        f32::mul_add(self, a, b)
    }
}

impl Scalar for f64 {
    const ZERO: Self = 0.0;
    const ONE: Self = 1.0;
    #[inline]
    fn mul_add(self, a: Self, b: Self) -> Self {
        f64::mul_add(self, a, b)
    }
}

/// A `Matrix3d` as eigen-min stores it: `m[row][column]`.
pub type M3 = [[f64; 3]; 3];
/// A `Vector3d`.
pub type V3 = [f64; 3];
/// A `Transform3d`'s 4x4 matrix: `t[row][column]`.
pub type M4 = [[f64; 4]; 4];
