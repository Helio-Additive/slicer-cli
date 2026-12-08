//! The parts of Eigen 5.0.1 that BambuStudio 56a57d0's libslic3r calls, ported as the pin's build compiles them
//! (clang, arm64, -O3, -ffp-contract=on, NEON packets with FMA): the same algorithms, the same order of every
//! rounding. Files are named after Eigen's headers (`qr/householder_qr.rs` is Eigen/src/QR/HouseholderQR.h).
//! Matrices are plain arrays: a fixed-size matrix is `[[S; C]; R]` (row `r`, column `c`), a dynamic one a
//! column-major slice with its sizes, as `MatrixXf` stores it. Verified by the native tests of
//! crates/libslic3r-rs/tests (see each module).
#![forbid(unsafe_code)]

pub mod core;
pub mod eigenvalues;
pub mod geometry;
pub mod jacobi;
pub mod lu;
pub mod misc;
pub mod plugins;
pub mod qr;
pub mod scalar;
pub mod svd;
