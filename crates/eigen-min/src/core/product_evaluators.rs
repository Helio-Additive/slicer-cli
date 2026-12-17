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

/// A 3x3 product evaluated one coefficient at a time ([`coeff_dot3`] for every coefficient): the product assigned
/// through a temporary of the opposite storage order (Product.h: a product whose left side is a product and whose
/// right side is row-major is row-major; the lazy product evaluates column major, so the assignment does not
/// vectorize).
pub fn mat3_mul_coeff<S: Scalar>(a: &[[S; 3]; 3], b: &[[S; 3]; 3]) -> [[S; 3]; 3] {
    let mut r = [[S::ZERO; 3]; 3];
    for c in 0..3 {
        for row in 0..3 {
            r[row][c] = coeff_dot3(a[row][0], a[row][1], a[row][2], b[0][c], b[1][c], b[2][c]);
        }
    }
    r
}

/// `Matrix3 * Vector3`: rows 0 and 1 in one packet ([`packet_dot3`]), row 2 alone ([`coeff_dot3`]).
pub fn mat3_mul_vec<S: Scalar>(m: &[[S; 3]; 3], v: &[S; 3]) -> [S; 3] {
    [
        packet_dot3(m[0][0], m[0][1], m[0][2], v[0], v[1], v[2]),
        packet_dot3(m[1][0], m[1][1], m[1][2], v[0], v[1], v[2]),
        coeff_dot3(m[2][0], m[2][1], m[2][2], v[0], v[1], v[2]),
    ]
}

/// `Matrix3 * DiagonalMatrix` (DiagonalProduct: `m(i, j) * d(j)`).
pub fn mat3_mul_diag<S: Scalar>(m: &[[S; 3]; 3], d: &[S; 3]) -> [[S; 3]; 3] {
    let mut r = *m;
    for c in 0..3 {
        for row in 0..3 {
            r[row][c] = m[row][c] * d[c];
        }
    }
    r
}
