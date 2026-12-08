//! Eigen/src/Geometry/Rotation2D.h: `Rotation2D<Scalar>` (`Rotation2Df`, `Rotation2Dd`) as libslic3r uses it: made
//! from an angle, `toRotationMatrix()` (`sin`, `cos` of the angle from the C library, the matrix `[cos -sin; sin
//! cos]`), and the product with a 2-vector, `toRotationMatrix() * vec` (a 2x2 lazy product whose two rows are one
//! packet: `pmul` of the first column by `vec(0)`, then `pmadd` of the second by `vec(1)`, so row `r` is
//! `fma(m(r, 1), vec(1), m(r, 0) * vec(0))`), evaluated into a vector before anything is added to it.
use crate::scalar::Scalar;

/// The scalars a `Rotation2D` is instantiated with, with the C library's `sin` and `cos`.
pub trait RotationScalar: Scalar {
    fn sin_c(self) -> Self;
    fn cos_c(self) -> Self;
}

impl RotationScalar for f32 {
    #[inline]
    fn sin_c(self) -> Self {
        self.sin()
    }
    #[inline]
    fn cos_c(self) -> Self {
        self.cos()
    }
}

impl RotationScalar for f64 {
    #[inline]
    fn sin_c(self) -> Self {
        self.sin()
    }
    #[inline]
    fn cos_c(self) -> Self {
        self.cos()
    }
}

/// `Eigen::Rotation2D<Scalar>`: the angle only (`m_angle`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rotation2D<S: RotationScalar> {
    m_angle: S,
}

/// `Eigen::Rotation2Df`
pub type Rotation2Df = Rotation2D<f32>;
/// `Eigen::Rotation2Dd`
pub type Rotation2Dd = Rotation2D<f64>;

impl<S: RotationScalar> Rotation2D<S> {
    /// `Rotation2D(const Scalar& a)`
    pub fn new(a: S) -> Self {
        Self { m_angle: a }
    }

    /// `angle()`
    pub fn angle(&self) -> S {
        self.m_angle
    }

    /// `toRotationMatrix()`: `(Matrix2() << cosA, -sinA, sinA, cosA).finished()`, `m[row][column]`.
    pub fn to_rotation_matrix(&self) -> [[S; 2]; 2] {
        let sin_a = self.m_angle.sin_c();
        let cos_a = self.m_angle.cos_c();
        [[cos_a, -sin_a], [sin_a, cos_a]]
    }

    /// `operator*(const Vector2& vec)`: `toRotationMatrix() * vec`.
    pub fn mul_vec(&self, vec: &[S; 2]) -> [S; 2] {
        let m = self.to_rotation_matrix();
        [m[0][1].mul_add(vec[1], m[0][0] * vec[0]), m[1][1].mul_add(vec[1], m[1][0] * vec[0])]
    }
}
