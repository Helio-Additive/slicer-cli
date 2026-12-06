//! CGAL/boost/graph/helpers.h: `CGAL::is_closed`. Moved here in R1037 from libslic3r's `texture_to_color/cgal_utils.rs` (written there from the CGAL
//! 6.1.1 source; re-checking against 5.4 is open), which re-exports it; verified there by
//! `tests/texture_to_color_cgal_utils_native_parity.rs` and the TextureToColor tests.

use crate::surface_mesh::Surface_mesh;

/// helpers.h, `CGAL::is_closed(const FaceGraph& g)`: no halfedge is a border halfedge
pub fn is_closed(g: &Surface_mesh) -> bool {
    for hd in g.halfedges() {
        if g.is_border_h(hd) {
            return false;
        }
    }
    true
}
