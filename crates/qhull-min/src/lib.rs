//! The parts of qhull 2020.2 (libqhull_r, reentrant) that BambuStudio 56a57d0's libslic3r runs for
//! `its_convex_hull` (`qhull.runQhull("", 3, n, pts, "Qt")`), ported function by function as the engine links
//! the library (realT double). Files are named after libqhull_r's sources (`qset_r.rs` is qset_r.c). Each function
//! here is whole and checked against the library by the native tests in tests/; nothing in the engine calls this
//! crate until the hull is whole (R1045: the set and memory-table functions, the determinant and the Gaussian elimination first).
#![forbid(unsafe_code)]

pub mod geom2_r;
pub mod geom_r;
pub mod global_r;
pub mod io_r;
pub mod libqhull_r;
pub mod mem_r;
pub mod merge_r;
pub mod poly2_r;
pub mod poly_r;
pub mod qhull;
pub mod qhull_facet;
pub mod qhull_point;
pub mod qhull_vertex;
pub mod qset_r;
pub mod random_r;
