//! Eigen/src/plugins/MatrixCwiseUnaryOps.h: `cwiseAbs` on the libslic3r fixed-size types (Point.hpp 268-294,
//! Geometry.cpp 531 / 765): `vabsq` in a packet and `std::abs` alone both clear the sign bit (a NaN's too); a
//! `coord_t` wraps at INT64_MIN either way.

/// `cwiseAbs` of double / float vectors: the sign bits cleared.
#[inline]
pub fn cwise_abs_f64<const N: usize>(a: &[f64; N]) -> [f64; N] {
    std::array::from_fn(|k| a[k].abs())
}

/// `cwiseAbs` of float vectors: the sign bits cleared.
#[inline]
pub fn cwise_abs_f32<const N: usize>(a: &[f32; N]) -> [f32; N] {
    std::array::from_fn(|k| a[k].abs())
}

/// `cwiseAbs` of `coord_t` vectors (Vec2crd, Vec3crd), wrapping at INT64_MIN.
#[inline]
pub fn cwise_abs_i64<const N: usize>(a: &[i64; N]) -> [i64; N] {
    std::array::from_fn(|k| a[k].wrapping_abs())
}
