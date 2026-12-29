//! Port of the pin's `src/glu-libtess` (SGI GLU libtess, as Bambu Studio
//! vendors it), one Rust file per C file. Tesselate.cpp triangulates with it
//! (`tesselate.rs` of the crate `libslic3r`, whose test `tesselate_native_parity` holds both equal to the C++).

pub mod dict;
pub mod geom;
pub mod mesh;
pub mod normal;
pub mod priorityq;
pub mod priorityq_heap;
pub mod render;
pub mod sweep;
pub mod tess;
pub mod tessmono;

pub use tess::{GluTesselator, TessOut};
