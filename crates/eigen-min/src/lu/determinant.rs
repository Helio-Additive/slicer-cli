//! Eigen/src/LU/Determinant.h.
use crate::scalar::Scalar;

/// Determinant.h:21-24 `bruteforce_det3_helper(matrix, a, b, c)`: `matrix(0,a) * (matrix(1,b) * matrix(2,c) -
/// matrix(1,c) * matrix(2,b))`, the difference contracted by clang (`fma(m1b, m2c, -(m1c * m2b))`).
#[inline]
pub fn bruteforce_det3_helper<S: Scalar>(m: &[[S; 3]; 3], a: usize, b: usize, c: usize) -> S {
    m[0][a] * m[1][b].mul_add(m[2][c], -(m[1][c] * m[2][b]))
}

/// Determinant.h:47-51 `determinant_impl<Derived, 3>::run`: `bruteforce_det3_helper(m,0,1,2) -
/// bruteforce_det3_helper(m,1,0,2) + bruteforce_det3_helper(m,2,0,1)`, left to right.
#[inline]
pub fn determinant3<S: Scalar>(m: &[[S; 3]; 3]) -> S {
    bruteforce_det3_helper(m, 0, 1, 2) - bruteforce_det3_helper(m, 1, 0, 2) + bruteforce_det3_helper(m, 2, 0, 1)
}
