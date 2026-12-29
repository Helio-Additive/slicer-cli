//! Eigen/src/Core/DiagonalMatrix.h (`DiagonalMatrix<Scalar, Size>`, `MatrixBase::asDiagonal`) and the products of
//! a fixed-size 3x3 matrix with a diagonal one (ProductEvaluators.h `diagonal_product_evaluator`): one product per
//! coefficient, `matrix(row, col) * diagonal(col)` on the right, `diagonal(row) * matrix(row, col)` on the left, no
//! sum, so the packet and the scalar paths give the same bits.
use super::product_evaluators::mat3_mul_diag;
use crate::scalar::Scalar;

/// `Eigen::DiagonalMatrix<Scalar, N>`: the diagonal coefficients only (`m_diagonal`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DiagonalMatrix<S: Scalar, const N: usize> {
    m_diagonal: [S; N],
}

impl<S: Scalar, const N: usize> DiagonalMatrix<S, N> {
    /// `DiagonalMatrix(const MatrixBase<OtherDerived>& other)` from the diagonal coefficients.
    pub fn new(diagonal: [S; N]) -> Self {
        Self { m_diagonal: diagonal }
    }

    /// `diagonal()`.
    pub fn diagonal(&self) -> &[S; N] {
        &self.m_diagonal
    }
}

impl<S: Scalar> DiagonalMatrix<S, 3> {
    /// `DiagonalMatrix(const Scalar& x, const Scalar& y, const Scalar& z)` (DiagonalMatrix.h, 3x3 only), as
    /// Geometry.cpp 750 constructs `Eigen::DiagonalMatrix<double, 3, 3>(-1.0, 1.0, 1.0)`.
    pub fn from_xyz(x: S, y: S, z: S) -> Self {
        Self { m_diagonal: [x, y, z] }
    }

    /// `m * diagonal`: column `col` of `m` times `diagonal(col)` (Geometry.cpp 750, `m0 * DiagonalMatrix(...)`).
    pub fn mul_from_left(&self, m: &[[S; 3]; 3]) -> [[S; 3]; 3] {
        mat3_mul_diag(m, &self.m_diagonal)
    }

    /// `diagonal * m`: row `row` of `m` times `diagonal(row)`.
    pub fn mul(&self, m: &[[S; 3]; 3]) -> [[S; 3]; 3] {
        let mut r = *m;
        for (row, line) in r.iter_mut().enumerate() {
            for x in line.iter_mut() {
                *x = self.m_diagonal[row] * *x;
            }
        }
        r
    }

    /// The dense matrix (`Matrix3d s = v.asDiagonal()`, Geometry.cpp 756): the diagonal, zeros elsewhere
    /// (DiagonalBase::evalTo: `setZero()` then the diagonal).
    pub fn to_dense(&self) -> [[S; 3]; 3] {
        let mut r = [[S::ZERO; 3]; 3];
        for i in 0..3 {
            r[i][i] = self.m_diagonal[i];
        }
        r
    }
}

/// `MatrixBase::asDiagonal()` of a vector (DiagonalMatrix.h `DiagonalWrapper`).
pub fn as_diagonal<S: Scalar, const N: usize>(v: [S; N]) -> DiagonalMatrix<S, N> {
    DiagonalMatrix::new(v)
}
