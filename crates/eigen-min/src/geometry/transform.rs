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

// ------------------------------------------------------------------------------------------------------------------
// `Transform<double, 3, Affine>` as libslic3r's Geometry.cpp uses it, on its 4x4 matrix (`t[row][column]`); moved
// from the engine's geometry::eigen module (R1038), bodies unchanged.
// ------------------------------------------------------------------------------------------------------------------
use crate::core::product_evaluators::{mat3_mul, mat3_mul_diag};
use crate::lu::determinant::determinant3;
use crate::scalar::{M3, M4, V3};
use crate::svd::jacobi_svd::jacobi_svd3;

/// `Transform3d::Identity()`.
pub fn identity4() -> M4 {
    [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
}

/// The linear part of an affine transform.
#[inline]
pub fn linear(t: &M4) -> M3 {
    [[t[0][0], t[0][1], t[0][2]], [t[1][0], t[1][1], t[1][2]], [t[2][0], t[2][1], t[2][2]]]
}

/// The translation of an affine transform.
#[inline]
pub fn translation(t: &M4) -> V3 {
    [t[0][3], t[1][3], t[2][3]]
}

/// `Transform::makeAffine()`: the last row `(0, 0, 0, 1)`.
#[inline]
pub fn make_affine(t: &mut M4) {
    t[3] = [0.0, 0.0, 0.0, 1.0];
}

/// `Transform3d(const Matrix3d &)` (Transform.h `transform_construct_from_matrix<..., Dim, Dim>`): the linear part,
/// a zero translation, `makeAffine()`.
pub fn transform_from_linear(m: &M3) -> M4 {
    let mut t = [[0.0; 4]; 4];
    for r in 0..3 {
        for c in 0..3 {
            t[r][c] = m[r][c];
        }
    }
    make_affine(&mut t);
    t
}

/// `Transform * Transform` of two affine transforms (Transform.h `transform_transform_product_impl`):
/// `res.linear() = lhs.linear() * rhs.linear(); res.translation() = lhs.linear() * rhs.translation() +
/// lhs.translation(); res.makeAffine()`. The product of the translation is evaluated before the sum.
pub fn transform_mul(a: &M4, b: &M4) -> M4 {
    let mut r = [[0.0; 4]; 4];
    for c in 0..4 {
        for row in 0..2 {
            r[row][c] = packet_dot3(a[row][0], a[row][1], a[row][2], b[0][c], b[1][c], b[2][c]);
        }
        r[2][c] = coeff_dot3(a[2][0], a[2][1], a[2][2], b[0][c], b[1][c], b[2][c]);
    }
    for row in 0..3 {
        r[row][3] += a[row][3];
    }
    make_affine(&mut r);
    r
}

/// `Transform * DiagonalMatrix` (Transform.h `operator*(const DiagonalBase &)`: the columns of the linear part
/// scaled).
pub fn transform_mul_diag(t: &M4, d: &V3) -> M4 {
    let mut r = *t;
    for c in 0..3 {
        for row in 0..3 {
            r[row][c] = t[row][c] * d[c];
        }
    }
    r
}

/// `Transform3d * Vector3d` (Transform.h `transform_right_product_impl<..., 2, 1>`: the 4x4 matrix times
/// `(x, y, z, 1)`, two packets of two rows; the last term `t * 1` adds the translation).
pub fn transform_mul_vec(t: &M4, v: &V3) -> V3 {
    let row = |r: usize| t[r][3].mul_add(1.0, packet_dot3(t[r][0], t[r][1], t[r][2], v[0], v[1], v[2]));
    [row(0), row(1), row(2)]
}

/// `Transform::translate(v)` (Transform.h: `translationExt() += linearExt() * other`).
pub fn translate(t: &mut M4, v: &V3) {
    let p0 = packet_dot3(t[0][0], t[0][1], t[0][2], v[0], v[1], v[2]);
    let p1 = packet_dot3(t[1][0], t[1][1], t[1][2], v[0], v[1], v[2]);
    let p2 = coeff_dot3(t[2][0], t[2][1], t[2][2], v[0], v[1], v[2]);
    t[0][3] += p0;
    t[1][3] += p1;
    t[2][3] += p2;
}

/// `Transform::rotate(rotation)` with the rotation as a matrix (Transform.h: `linearExt() *=
/// toRotationMatrix(rotation)`, the product evaluated into a temporary).
pub fn rotate(t: &mut M4, rot: &M3) {
    let l = mat3_mul(&linear(t), rot);
    for r in 0..3 {
        for c in 0..3 {
            t[r][c] = l[r][c];
        }
    }
}

/// `Transform::scale(const Vector3d &)` (Transform.h: `linearExt().noalias() = linearExt() * other.asDiagonal()`).
pub fn scale(t: &mut M4, s: &V3) {
    for c in 0..3 {
        for row in 0..3 {
            t[row][c] *= s[c];
        }
    }
}

/// The transpose of a 3x3 matrix.
#[inline]
pub fn transpose3(m: &M3) -> M3 {
    [[m[0][0], m[1][0], m[2][0]], [m[0][1], m[1][1], m[2][1]], [m[0][2], m[1][2], m[2][2]]]
}

/// `Transform::computeRotationScaling(&rotation, &scaling)` (Geometry/Transform.h 1052-1067) of the linear part.
pub fn compute_rotation_scaling(lin: &M3) -> (M3, M3) {
    let (u, v, sv) = jacobi_svd3(lin);
    let vt = transpose3(&v);
    let x = if determinant3(&mat3_mul(&u, &vt)) < 0.0 { -1.0 } else { 1.0 };
    let mut sv = sv;
    sv[2] *= x;
    // scaling = V * sv.asDiagonal() * V.adjoint()
    let scaling = mat3_mul(&mat3_mul_diag(&v, &sv), &vt);
    // rotation = (U with its last column times x) * V.adjoint()
    let mut m = u;
    for r in 0..3 {
        m[r][2] *= x;
    }
    let rotation = mat3_mul(&m, &vt);
    (rotation, scaling)
}

/// [`compute_rotation_scaling`] of Eigen 3.3.7 (Geometry/Transform.h 1079-1093): the determinant itself, which rounding leaves
/// beside 1, multiplies the first singular value and divides the first column of U.
pub fn compute_rotation_scaling_3_3(lin: &M3) -> (M3, M3) {
    let (u, v, sv) = jacobi_svd3(lin);
    let vt = transpose3(&v);
    let x = determinant3(&mat3_mul(&u, &vt));
    let mut sv = sv;
    sv[0] *= x;
    let scaling = mat3_mul(&mat3_mul_diag(&v, &sv), &vt);
    let mut m = u;
    for row in &mut m {
        row[0] /= x;
    }
    (mat3_mul(&m, &vt), scaling)
}

/// `Transform::prescale(const MatrixBase &other)` (Transform.h: `m_matrix.block<Dim, HDim>(0, 0) = other.asDiagonal() *
/// m_matrix.block<Dim, HDim>(0, 0)`): row `r` of the affine part times `other(r)`, one product per coefficient, as
/// TriangleMeshSlicer.cpp 1949 / 1974 `t.prescale(Vec3d(s, s, 1.))` call it.
pub fn prescale(t: &mut M4, other: &V3) {
    for (r, row) in t.iter_mut().enumerate().take(3) {
        for x in row.iter_mut() {
            *x = other[r] * *x;
        }
    }
}

/// `Transform::pretranslate(const MatrixBase &other)` for an Affine transform (Transform.h: `translation() +=
/// other`), as Brim.cpp 830 and Print.hpp 422 call it.
pub fn pretranslate(t: &mut M4, other: &V3) {
    for (r, o) in other.iter().enumerate() {
        t[r][3] += o;
    }
}

/// [`rotate`] for a `Transform3f` (`Transform::rotate(rotation)`, `Transform * RotationBase`: Transform.h
/// `linearExt() *= toRotationMatrix(rotation)`, the lazy 3x3 product evaluated into a temporary); R1051,
/// SLA/Rotfinder.cpp 184-185 / 228 / 452.
pub fn rotate_f32(t: &mut [[f32; 4]; 4], rot: &[[f32; 3]; 3]) {
    let lin = [[t[0][0], t[0][1], t[0][2]], [t[1][0], t[1][1], t[1][2]], [t[2][0], t[2][1], t[2][2]]];
    let l = mat3_mul(&lin, rot);
    for r in 0..3 {
        for c in 0..3 {
            t[r][c] = l[r][c];
        }
    }
}

/// `Transform3f::Identity()`'s matrix.
pub fn identity4_f32() -> [[f32; 4]; 4] {
    let mut m = [[0.0_f32; 4]; 4];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}
