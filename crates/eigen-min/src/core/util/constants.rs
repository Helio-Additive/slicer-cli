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

/// `Eigen::Dynamic` (Constants.h 25, `const int Dynamic = -1`): a size that is not known at compile time
/// (`Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic>` is `MatrixXf`).
pub const DYNAMIC: i32 = -1;

/// `enum StorageOptions` (Constants.h 316-325), `ColMajor`: column-major storage, Eigen's default.
pub const COL_MAJOR: u32 = 0;
/// `enum StorageOptions`, `RowMajor`: row-major storage (MeshBoolean.cpp 35's `Eigen::Map` of the triangles).
pub const ROW_MAJOR: u32 = 0x1;
/// `enum StorageOptions`, `AutoAlign`: Eigen aligns the object when its size allows vectorization.
pub const AUTO_ALIGN: u32 = 0;
/// `enum StorageOptions`, `DontAlign`: no alignment beyond the scalar's (every `Vec*` / `Matrix*` of Point.hpp).
pub const DONT_ALIGN: u32 = 0x2;

/// `enum TransformTraits` (Constants.h 453-463), `Isometry`.
pub const ISOMETRY: u32 = 0x1;
/// `enum TransformTraits`, `Affine`: the mode of Point.hpp's `Transform2*` / `Transform3*`.
pub const AFFINE: u32 = 0x2;
/// `enum TransformTraits`, `AffineCompact`.
pub const AFFINE_COMPACT: u32 = 0x10 | AFFINE;
/// `enum TransformTraits`, `Projective`.
pub const PROJECTIVE: u32 = 0x20;
