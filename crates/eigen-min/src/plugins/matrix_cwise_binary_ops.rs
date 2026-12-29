//! Eigen/src/plugins/MatrixCwiseBinaryOps.h: `cwiseMin`, `cwiseMax`, `cwiseProduct`, `cwiseQuotient` on the
//! libslic3r fixed-size types (Point.hpp, all `Eigen::DontAlign`), evaluated as the engine's clang build assigns them
//! on AArch64: a 2-vector of double or float is one packet (`Packet2d` / `Packet2f`), a 3-vector a packet of the first
//! two and the third coefficient scalar; integers (`coord_t`) are exact either way.
use crate::core::arch::neon::packet_math::{maxi, mini, pmax_lane, pmin_lane, PacketLane};

/// `Vec2<T>::cwiseMin` (T = double, float): one packet.
#[inline]
pub fn cwise_min2<T: PacketLane>(a: &[T; 2], b: &[T; 2]) -> [T; 2] {
    [pmin_lane(a[0], b[0]), pmin_lane(a[1], b[1])]
}

/// `Vec2<T>::cwiseMax` (T = double, float): one packet.
#[inline]
pub fn cwise_max2<T: PacketLane>(a: &[T; 2], b: &[T; 2]) -> [T; 2] {
    [pmax_lane(a[0], b[0]), pmax_lane(a[1], b[1])]
}

/// `Vec3<T>::cwiseMin` (T = double, float): a packet of the first two coefficients, the third `numext::mini`.
#[inline]
pub fn cwise_min3<T: PacketLane>(a: &[T; 3], b: &[T; 3]) -> [T; 3] {
    [pmin_lane(a[0], b[0]), pmin_lane(a[1], b[1]), mini(a[2], b[2])]
}

/// `Vec3<T>::cwiseMax` (T = double, float): a packet of the first two coefficients, the third `numext::maxi`.
#[inline]
pub fn cwise_max3<T: PacketLane>(a: &[T; 3], b: &[T; 3]) -> [T; 3] {
    [pmax_lane(a[0], b[0]), pmax_lane(a[1], b[1]), maxi(a[2], b[2])]
}

/// `cwiseMin` of `coord_t` vectors (Vec2crd, Vec3crd).
#[inline]
pub fn cwise_min_i64<const N: usize>(a: &[i64; N], b: &[i64; N]) -> [i64; N] {
    std::array::from_fn(|k| mini(a[k], b[k]))
}

/// `cwiseMax` of `coord_t` vectors (Vec2crd, Vec3crd).
#[inline]
pub fn cwise_max_i64<const N: usize>(a: &[i64; N], b: &[i64; N]) -> [i64; N] {
    std::array::from_fn(|k| maxi(a[k], b[k]))
}

/// `cwiseProduct` (Vec2d / Vec3d / Vec2f / Vec3f): the products, packet or scalar alike.
#[inline]
pub fn cwise_product<T: Copy + std::ops::Mul<Output = T>, const N: usize>(a: &[T; N], b: &[T; N]) -> [T; N] {
    std::array::from_fn(|k| a[k] * b[k])
}

/// `cwiseQuotient` (vectors, and Matrix3d row by row as Geometry.cpp 384): the quotients, packet or scalar alike.
#[inline]
pub fn cwise_quotient<T: Copy + std::ops::Div<Output = T>, const N: usize>(a: &[T; N], b: &[T; N]) -> [T; N] {
    std::array::from_fn(|k| a[k] / b[k])
}

/// `Matrix3d::cwiseQuotient` (Geometry.cpp 384), rows of the row-major arrays.
#[inline]
pub fn cwise_quotient33(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|r| cwise_quotient(&a[r], &b[r]))
}
