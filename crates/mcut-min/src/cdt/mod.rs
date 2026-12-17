//! mcut's include/mcut/internal/cdt (a fork of the CDT library by Artem Amirkhanov, MPL-2.0): the
//! constrained Delaunay triangulation frontend.cpp's `triangulate_face` runs, as far as ported.
//! Instantiated as the engine's mcut does: coordinates are doubles.

pub mod cdt;
pub mod kdtree;
pub mod triangulate;
pub mod utils;
