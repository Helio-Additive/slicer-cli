//! Eigen/src/Eigenvalues/Tridiagonalization.h for a real 3x3 matrix.
use crate::scalar::M3;

/// Tridiagonalization.h 444-477 `tridiagonalization_inplace_selector<MatrixType, 3, false>::run`: the direct
/// Householder reflection of a selfadjoint 3x3 matrix (its lower triangle is read), with clang's contractions
/// (`2 * m01 * m21 + m02 * (m22 - m11)` is fma(2 * m01, m21, m02 * (m22 - m11)), the diagonal and subdiagonal
/// updates fma(±m0x, q, ·)); `numext::abs2` is a separate function, so its products are not fused. With `extract_q`
/// `mat` becomes Q.
pub fn tridiagonalization_inplace3(mat: &mut M3, diag: &mut [f64; 3], subdiag: &mut [f64; 2], extract_q: bool) {
    let tol = f64::MIN_POSITIVE;
    diag[0] = mat[0][0];
    let v1norm2 = mat[2][0] * mat[2][0];
    if v1norm2 <= tol {
        diag[1] = mat[1][1];
        diag[2] = mat[2][2];
        subdiag[0] = mat[1][0];
        subdiag[1] = mat[2][1];
        if extract_q {
            *mat = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        }
    } else {
        let beta = (mat[1][0] * mat[1][0] + v1norm2).sqrt();
        let inv_beta = 1.0 / beta;
        let m01 = mat[1][0] * inv_beta;
        let m02 = mat[2][0] * inv_beta;
        let q = (2.0 * m01).mul_add(mat[2][1], m02 * (mat[2][2] - mat[1][1]));
        diag[1] = m02.mul_add(q, mat[1][1]);
        diag[2] = (-m02).mul_add(q, mat[2][2]);
        subdiag[0] = beta;
        subdiag[1] = (-m01).mul_add(q, mat[2][1]);
        if extract_q {
            *mat = [[1., 0., 0.], [0., m01, m02], [0., m02, -m01]];
        }
    }
}
