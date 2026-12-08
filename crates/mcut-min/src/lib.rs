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
//! `triangulate_face` ([`frontend`]). MeshBoolean.cpp creates its context with
//! `mcCreateContext`, whose compute pool has no helper thread: every `parallel_for` is one block on
//! the calling thread, and the ports run their loops in order.
//!
//! Open: the kernel's `dispatch` (kernel.cpp 1558-10696, one function in 33 stages) and
//! `extract_connected_components`, preproc.cpp's `preproc` loop and `resolve_floating_polygons`,
//! the rest of frontend.cpp (the connected-component queries) and the `mc*` entry points.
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
