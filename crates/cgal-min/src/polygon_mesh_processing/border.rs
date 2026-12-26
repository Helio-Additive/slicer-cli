//! CGAL/Polygon_mesh_processing/border.h: `extract_boundary_cycles`. Moved here in R1037 from libslic3r's `texture_to_color/cgal_utils.rs` (written there from the CGAL
//! 6.1.1 source; re-checking against 5.4 is open), which re-exports it; verified there by
//! `tests/texture_to_color_cgal_utils_native_parity.rs` and the TextureToColor tests.

use std::collections::HashSet;

use crate::surface_mesh::{SM_Halfedge_index, Surface_mesh};

/// `PMP::extract_boundary_cycles(pm, out)` (CGAL/Polygon_mesh_processing/border.h): one border
/// halfedge of every border cycle, in the order of the halfedges
pub fn extract_boundary_cycles(pm: &Surface_mesh) -> Vec<SM_Halfedge_index> {
    let mut out: Vec<SM_Halfedge_index> = Vec::new();
    let mut hedge_handled: HashSet<SM_Halfedge_index> = HashSet::new();
    for h in pm.halfedges() {
        if pm.is_border_h(h) && hedge_handled.insert(h) {
            out.push(h);
            for h2 in pm.halfedges_around_face(h) {
                hedge_handled.insert(h2);
            }
        }
    }
    out
}
