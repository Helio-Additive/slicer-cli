//! Eigen/src/Core/Transpose.h: `DenseBase::transpose()` and `MatrixBase::adjoint()` of a `MatrixXd`, evaluated into
//! a plain object (ColorUtils.cpp 1190: `centered.adjoint() * centered`).
//!
//! For a real scalar `adjoint()` is `transpose()` (`AdjointReturnType` is the `Transpose` expression itself when
//! `NumTraits<Scalar>::IsComplex` is 0: no conjugate): coefficient (i, j) is the nested matrix's (j, i).
use super::matrix::MatrixXd;

impl MatrixXd {
    /// `transpose()` evaluated: a `cols() x rows()` matrix with `dst(i, j) = (*this)(j, i)`.
    pub fn transpose(&self) -> MatrixXd {
        let mut dst = MatrixXd::new(self.cols(), self.rows());
        for j in 0..self.rows() {
            for i in 0..self.cols() {
                dst.set(i, j, self.coeff(j, i));
            }
        }
        dst
    }

    /// `adjoint()` evaluated: the transpose (a real scalar has no conjugate).
    pub fn adjoint(&self) -> MatrixXd {
        self.transpose()
    }
}
