//! A faithful Rust port of the parts of mcut (the library the Bambu slicing engine links,
//! references/BambuStudio/src/mcut) that MeshBoolean.cpp's mcut namespace reaches, verified
//! against that library by native tests. Files are named after mcut's sources.
//!
//! Ported so far: shewchuk.c's adaptive `orient2d` / `orient3d` and the expansion arithmetic they
//! use ([`shewchuk`]); math.cpp's leaf functions ([`math`]: `cross_product`, `dot_product`, the
//! orientation wrappers, `compute_polygon_plane_coefficients`, `compute_segment_plane_intersection`,
//! `coplaner`, `collinear`, `Parallellnt`, `compute_segment_intersection`). Open: the rest of
//! math.cpp (the projections, the point-in-polygon tests, `determine_three_noncollinear_vertices`
//! and what calls it) and everything `mcDispatch` runs on top (the BVH, the half-edge mesh, preproc.cpp, kernel.cpp, the CDT, frontend.cpp)
//! and the `mc*` API itself.
#![allow(clippy::too_many_arguments, non_camel_case_types)]

pub mod math;
pub mod shewchuk;
