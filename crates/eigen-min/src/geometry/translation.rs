//! Eigen/src/Geometry/Translation.h: `Translation2d` as PrintExtents.cpp 144-146 uses it,
//! `Transform2d trafo = Eigen::Translation2d(x, y) * Eigen::Rotation2Dd(angle)` and then `trafo * p`.
//! `Translation * RotationBase` is `*this * IsometryTransformType(r)`: the isometry has linear() =
//! r.toRotationMatrix() and a zero translation, and `Translation * Transform` pretranslates it
//! (`translation() += m_coeffs`, so the translation is `0 + x`). `Transform2d * Vector2d` (Affine,
//! transform_right_product_impl) is `linear() * v + translation()`: the lazy 2x2 product as one packet,
//! `fma(m(r, 1), v(1), m(r, 0) * v(0))`, then the translation added.
use crate::geometry::rotation_2d::{Rotation2D, RotationScalar};

/// `Eigen::Translation<Scalar, 2>`
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Translation2<S: RotationScalar> {
    /// `m_coeffs`
    pub coeffs: [S; 2],
}

/// `Eigen::Translation2d`
pub type Translation2d = Translation2<f64>;

/// `Eigen::Transform<Scalar, 2, Affine>`: linear part (row major) and translation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform2<S: RotationScalar> {
    /// `linear()`, `m[row][column]`
    pub linear: [[S; 2]; 2],
    /// `translation()`
    pub translation: [S; 2],
}

/// `Eigen::Transform2d` (libslic3r's `Transform2d`, Affine)
pub type Transform2d = Transform2<f64>;

impl<S: RotationScalar> Translation2<S> {
    /// `Translation(const Scalar& sx, const Scalar& sy)`
    pub fn new(x: S, y: S) -> Self {
        Self { coeffs: [x, y] }
    }

    /// `operator*(const RotationBase<Derived, 2>& r)`: the isometry of r, pretranslated by the coefficients.
    pub fn mul_rotation(&self, r: &Rotation2D<S>) -> Transform2<S> {
        let mut t = Transform2 { linear: r.to_rotation_matrix(), translation: [S::ZERO, S::ZERO] };
        // res.pretranslate(m_coeffs): translation() += other
        t.translation = [t.translation[0] + self.coeffs[0], t.translation[1] + self.coeffs[1]];
        t
    }
}

impl<S: RotationScalar> Transform2<S> {
    /// `operator*(const Vector2& v)` of an Affine transform: `linear() * v + translation()`.
    pub fn mul_vec(&self, v: &[S; 2]) -> [S; 2] {
        let m = &self.linear;
        let lv = [m[0][1].mul_add(v[1], m[0][0] * v[0]), m[1][1].mul_add(v[1], m[1][0] * v[0])];
        [lv[0] + self.translation[0], lv[1] + self.translation[1]]
    }
}

/// `Eigen::Translation3d`: the translation vector.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Translation3d {
    /// `m_coeffs`
    pub coeffs: [f64; 3],
}

impl Translation3d {
    /// `Translation(const Scalar& sx, const Scalar& sy, const Scalar& sz)` / `Translation(const VectorType& vector)`
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self { coeffs: [x, y, z] }
    }
}

/// `Transform3d * Translation3d` (Transform.h `operator*(const TranslationType& t)`: a copy of the transform, then
/// `translate(t.vector())`, `translation() += linear() * other` as geometry/transform.rs translate evaluates it), as
/// CutUtils.cpp 85-86 composes `(*destination_to_source) * Eigen::Translation3d(vol->source.mesh_offset)`.
pub fn transform3d_mul_translation(t: &crate::scalar::M4, tr: &Translation3d) -> crate::scalar::M4 {
    let mut res = *t;
    crate::geometry::transform::translate(&mut res, &tr.coeffs);
    res
}
