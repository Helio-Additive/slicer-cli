//! Eigen/src/LU/InverseImpl.h.
use crate::scalar::Scalar;

/// InverseImpl.h `cofactor_3x3<MatrixType, i, j>`: `m(i1, j1) * m(i2, j2) - m(i1, j2) * m(i2, j1)` with
/// `i1 = (i + 1) % 3`, `i2 = (i + 2) % 3` (likewise `j`), the difference contracted by clang.
#[inline]
pub fn cofactor_3x3<S: Scalar>(m: &[[S; 3]; 3], i: usize, j: usize) -> S {
    let (i1, i2, j1, j2) = ((i + 1) % 3, (i + 2) % 3, (j + 1) % 3, (j + 2) % 3);
    m[i1][j1].mul_add(m[i2][j2], -(m[i1][j2] * m[i2][j1]))
}

/// InverseImpl.h `compute_inverse_size3_helper` with `compute_inverse<MatrixType, ResultType, 3>::run`
/// (`matrix.inverse()` of a `Matrix3d` / `Matrix3f`): the first column of cofactors, `det =
/// cofactors_col0.cwiseProduct(matrix.col(0)).sum()` (the first two products summed, then the third),
/// `invdet = 1 / det`, every result coefficient a cofactor times `invdet`. A singular matrix gives what Eigen
/// gives (infinities / NaNs); Eigen does not check.
pub fn compute_inverse_size3<S: Scalar>(m: &[[S; 3]; 3]) -> [[S; 3]; 3] {
    let c0 = [cofactor_3x3(m, 0, 0), cofactor_3x3(m, 1, 0), cofactor_3x3(m, 2, 0)];
    let det = (c0[0] * m[0][0] + c0[1] * m[1][0]) + c0[2] * m[2][0];
    let invdet = S::ONE / det;
    let mut r = [[S::ZERO; 3]; 3];
    // result.row(0) = cofactors_col0 * invdet;
    r[0][0] = c0[0] * invdet;
    r[0][1] = c0[1] * invdet;
    r[0][2] = c0[2] * invdet;
    // result.coeffRef(1, 0) = cofactor_3x3<MatrixType, 0, 1>(matrix) * invdet; ... (the transposed cofactors)
    r[1][0] = cofactor_3x3(m, 0, 1) * invdet;
    r[1][1] = cofactor_3x3(m, 1, 1) * invdet;
    r[1][2] = cofactor_3x3(m, 2, 1) * invdet;
    r[2][0] = cofactor_3x3(m, 0, 2) * invdet;
    r[2][1] = cofactor_3x3(m, 1, 2) * invdet;
    r[2][2] = cofactor_3x3(m, 2, 2) * invdet;
    r
}
