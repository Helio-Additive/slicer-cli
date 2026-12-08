//! Eigen/src/Core/util/Constants.h: the `DecompositionOptions` libslic3r passes (Geometry.cpp 753,
//! `Eigen::JacobiSVD<Matrix3d> svd(m, Eigen::ComputeFullU | Eigen::ComputeFullV)`). eigen-min's
//! `svd::jacobi_svd::jacobi_svd3` is that decomposition: it always computes the full U and V of a 3x3.

/// `Eigen::ComputeFullU`: compute the full U of an SVD.
pub const COMPUTE_FULL_U: u32 = 0x04;
/// `Eigen::ComputeThinU`
pub const COMPUTE_THIN_U: u32 = 0x08;
/// `Eigen::ComputeFullV`: compute the full V of an SVD.
pub const COMPUTE_FULL_V: u32 = 0x10;
/// `Eigen::ComputeThinV`
pub const COMPUTE_THIN_V: u32 = 0x20;
