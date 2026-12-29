//! Eigen/src/Geometry/OrthoMethods.h.
use crate::scalar::Scalar;

/// `MatrixBase::cross` of two 3-vectors (OrthoMethods.h `cross_impl<..., 3>`): each coordinate
/// `lhs(i) * rhs(j) - lhs(j) * rhs(i)`, the difference contracted by clang (`fma(lhs(i), rhs(j), -(lhs(j) * rhs(i)))`).
#[inline]
pub fn cross3<S: Scalar>(a: &[S; 3], b: &[S; 3]) -> [S; 3] {
    [
        a[1].mul_add(b[2], -(a[2] * b[1])),
        a[2].mul_add(b[0], -(a[0] * b[2])),
        a[0].mul_add(b[1], -(a[1] * b[0])),
    ]
}
