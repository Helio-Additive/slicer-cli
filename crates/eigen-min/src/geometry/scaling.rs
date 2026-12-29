//! Eigen/src/Geometry/Scaling.h: `Scaling(const MatrixBase<Derived>& coeffs)`, the scaling by a vector, which is
//! `coeffs.asDiagonal()` (a `DiagonalMatrix`), as Geometry.cpp 668 writes `Eigen::Scaling(scaling .* mirror)`.
//! The other overloads (`Scaling(s)`, a `UniformScaling`, and `Scaling(sx, sy, sz)`) are not called by libslic3r's
//! slicing path and are not ported; SLAPrint.cpp 153's `Scaling(v) * Transform3d` (a scaled transform) is not
//! ported either.
use crate::core::diagonal_matrix::{as_diagonal, DiagonalMatrix};
use crate::scalar::Scalar;

/// `Eigen::Scaling(const MatrixBase<Derived>& coeffs)` for a 3-vector: `coeffs.asDiagonal()`.
pub fn scaling<S: Scalar>(coeffs: [S; 3]) -> DiagonalMatrix<S, 3> {
    as_diagonal(coeffs)
}
