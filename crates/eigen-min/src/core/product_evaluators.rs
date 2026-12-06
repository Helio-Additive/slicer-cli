//! Eigen/src/Core/ProductEvaluators.h: one coefficient of a lazy 3-term product, as the vectorized and the
//! scalar evaluation round it.
use crate::scalar::Scalar;

/// One row of a lazy product evaluated in a packet (`etor_product_packet_impl<ColMajor>`): `pmul` then
/// `pmadd` (fused): `fma(a2, x2, fma(a1, x1, a0 * x0))`.
#[inline]
pub fn packet_dot3<S: Scalar>(a0: S, a1: S, a2: S, x0: S, x1: S, x2: S) -> S {
    a2.mul_add(x2, a1.mul_add(x1, a0 * x0))
}

/// One coefficient of a lazy product evaluated alone (`coeff()`, the redux of Redux.h
/// `redux_novec_unroller`): `e0 + (e1 + e2)`, unfused.
#[inline]
pub fn coeff_dot3<S: Scalar>(a0: S, a1: S, a2: S, x0: S, x1: S, x2: S) -> S {
    a0 * x0 + (a1 * x1 + a2 * x2)
}

/// A 3x3 times 3x3 lazy product assigned to a `Matrix3` (`a * b`): every column's rows 0 and 1 in one packet
/// ([`packet_dot3`]), row 2 alone ([`coeff_dot3`]).
pub fn mat3_mul<S: Scalar>(a: &[[S; 3]; 3], b: &[[S; 3]; 3]) -> [[S; 3]; 3] {
    let mut r = [[S::ZERO; 3]; 3];
    for c in 0..3 {
        for row in 0..2 {
            r[row][c] = packet_dot3(a[row][0], a[row][1], a[row][2], b[0][c], b[1][c], b[2][c]);
        }
        r[2][c] = coeff_dot3(a[2][0], a[2][1], a[2][2], b[0][c], b[1][c], b[2][c]);
    }
    r
}
