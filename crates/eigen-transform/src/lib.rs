//! The affine Eigen operations used by BambuStudio 56a57d0 in TriangleMeshSlicer.cpp 1945–1951, 2007–2008 and
//! MultiMaterialSegmentation.cpp 2303. R1037: moved to the crate `eigen-min` (src/geometry/transform.rs, the
//! file named after Eigen's Transform.h); re-exported here so no caller changes.
#![forbid(unsafe_code)]

pub use eigen_min::geometry::transform::{transform3d_cast_float, transform3f_mul_transform3f, transform3f_mul_vec3f, Transform3f};
