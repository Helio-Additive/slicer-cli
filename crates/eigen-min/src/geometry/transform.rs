//! Eigen/src/Geometry/Transform.h: the affine operations libslic3r calls. The `float` kernels came from the
//! crate `eigen-transform` (TriangleMeshSlicer.cpp 1945-1951, 2007-2008, MultiMaterialSegmentation.cpp 2303),
//! which now re-exports them; `transform3d_affine_inverse` is `Transform<double, 3, Affine>::inverse()`.
use crate::core::product_evaluators::{coeff_dot3, packet_dot3};
use crate::lu::inverse_impl::compute_inverse_size3;

/// An `Eigen::Transform<float, 3, Affine>`: the three rows of its 3x4 affine part.
pub type Transform3f = [[f32; 4]; 3];

/// `Transform3d::cast<float>()` of a row-major 4x4 of doubles.
pub fn transform3d_cast_float(trafo16: &[f64; 16]) -> Transform3f {
    let mut tf = [[0f32; 4]; 3];
    for r in 0..3 {
        for c in 0..4 {
            tf[r][c] = trafo16[r * 4 + c] as f32;
        }
    }
    tf
}

/// `tf * v` for an affine `Transform3f` and a `Vec3f`, as the C++ build
/// evaluates it: the columns of the linear part are accumulated with fused
/// multiply-adds, `fma(m2, v2, fma(m1, v1, m0 * v0))`, and the translation is
/// added last.
#[inline]
pub fn transform3f_mul_vec3f(tf: &Transform3f, v: [f32; 3]) -> [f32; 3] {
    let mut out = [0f32; 3];
    for r in 0..3 {
        let m = &tf[r];
        out[r] = m[2].mul_add(v[2], m[1].mul_add(v[1], m[0] * v[0])) + m[3];
    }
    out
}

/// `a * b` for two affine `Transform3f`: the affine part of `a` times the 4x4
/// of `b`. The C++ build sums the four products of an element without fusing
/// them, in the order `((p1 + p2) + p0) + p3`.
pub fn transform3f_mul_transform3f(a: &Transform3f, b: &Transform3f) -> Transform3f {
    let mut out = [[0f32; 4]; 3];
    let b_row3 = [0f32, 0.0, 0.0, 1.0];
    for r in 0..3 {
        for c in 0..4 {
            let p0 = a[r][0] * b[0][c];
            let p1 = a[r][1] * b[1][c];
            let p2 = a[r][2] * b[2][c];
            let p3 = a[r][3] * b_row3[c];
            out[r][c] = ((p1 + p2) + p0) + p3;
        }
    }
    out
}

/// `Transform<double, 3, Affine>::inverse()` (Transform.h 1171-1192 with `hint & Affine`) of the affine 3x4
/// part `t` (rows of `[linear | translation]`): the linear part inverted (InverseImpl.h, 3x3), the translation
/// `-linear_inv * translation()`: the negated block times the translation as a lazy product, rows 0 and 1 in
/// one packet (fused), row 2 alone (unfused).
pub fn transform3d_affine_inverse(t: &[[f64; 4]; 3]) -> [[f64; 4]; 3] {
    let lin = [[t[0][0], t[0][1], t[0][2]], [t[1][0], t[1][1], t[1][2]], [t[2][0], t[2][1], t[2][2]]];
    let inv = compute_inverse_size3(&lin);
    let tr = [t[0][3], t[1][3], t[2][3]];
    let n = |r: usize, c: usize| -inv[r][c];
    let mut out = [[0f64; 4]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = inv[r][c];
        }
    }
    for r in 0..2 {
        out[r][3] = packet_dot3(n(r, 0), n(r, 1), n(r, 2), tr[0], tr[1], tr[2]);
    }
    out[2][3] = coeff_dot3(n(2, 0), n(2, 1), n(2, 2), tr[0], tr[1], tr[2]);
    out
}
