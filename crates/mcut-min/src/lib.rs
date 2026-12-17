//! A faithful Rust port of the parts of mcut (the library the Bambu slicing engine links,
//! references/BambuStudio/src/mcut) that MeshBoolean.cpp's mcut namespace reaches, verified
//! against that library by native tests. Files are named after mcut's sources.
//!
//! Ported so far, each verified against libmcut.a by a native test: shewchuk.c's adaptive
//! `orient2d` / `orient3d` / `incircle` and the expansion arithmetic ([`shewchuk`]); math.cpp
//! whole but the `#if 0` code ([`math`]: the vector helpers, `bounding_box_t`, `matrix_t`, the
//! plane and segment intersections, the projections, the point-in-polygon tests); mcut.h's types
//! and enumerations ([`mcut`]); the half-edge mesh `hmesh_t` ([`hmesh`]); the oriented-implicit
//! BVH and its traversal ([`bvh`]); preproc.cpp's `client_input_arrays_to_hmesh`, `is_coplanar`,
//! `check_input_mesh`, the three `convert`s ([`preproc`]); kernel.h's status / location enumerations
//! and kernel.cpp's free helpers (`find_connected_components`, `mark_seam_vertices`, `to_string`, ...)
//! ([`kernel`]); the CDT `triangulate_face` runs ([`cdt`]: utils.h, kdtree.h, cdt.h, and
//! triangulate.h but the constructor taking a locator object); libc++'s unordered containers'
//! iteration order ([`libcxx_hash_table`], which the CDT's edge sets need); frontend.cpp's
//! `triangulate_face` ([`frontend`]); the kernel whole ([`kernel::dispatch`] assembled from the
//! stage methods of [`kernel::dispatch_t`], kernel.cpp 1558-10696, with
//! `extract_connected_components`, `update_neighouring_ps_iface_m0_edge_list` and
//! `resolve_intersection_point_descriptor`) but the exhaustive-sealing arms preproc never asks for;
//! preproc.cpp's `resolve_floating_polygons`, `preproc` through its kernel loop and the connected
//! components it stores (`store_connected_components`); frontend.cpp's vertex, triangulation and
//! map queries; utils.h's logger and ordered pair ([`utils`]). MeshBoolean.cpp creates its context with
//! `mcCreateContext`, whose compute pool has no helper thread: every `parallel_for` is one block
//! on the calling thread, and the ports run their loops in order. `SAFE_ACCESS` is `.at()` in the
//! engine's build (utils.h 94): its throws are `Err(kernel_exception_t)`.
//!
//! Open: the other query types of frontend.cpp (FACE, FACE_SIZE, the adjacency, EDGE, SEAM_VERTEX,
//! VERTEX_FLOAT, ...) and the `mc*` entry points; then MeshBoolean.cpp's mcut namespace on this
//! crate.
#![allow(clippy::too_many_arguments, non_camel_case_types)]

pub mod bvh;
pub mod cdt;
pub mod frontend;
pub mod hmesh;
pub mod kernel;
pub mod libcxx_hash_table;
pub mod math;
pub mod mcut;
pub mod preproc;
pub mod shewchuk;
pub mod utils;
