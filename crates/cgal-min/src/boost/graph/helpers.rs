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

use crate::surface_mesh::{SM_Halfedge_index, SM_Vertex_index};

/// helpers.h:59-73 `is_border(vertex_descriptor vd, g)`: a border halfedge whose target is `vd`,
/// the first one around `halfedge(vd)`, or none (`boost::optional`)
pub fn is_border_vertex(vd: SM_Vertex_index, g: &Surface_mesh) -> Option<SM_Halfedge_index> {
    for h in g.halfedges_around_target(g.halfedge_v(vd)) {
        if g.is_border_h(h) {
            return Some(h);
        }
    }
    None
}

/// helpers.h:173-177 `is_triangle(hd, g)`: the face loop of `hd` has three halfedges
pub fn is_triangle(hd: SM_Halfedge_index, g: &Surface_mesh) -> bool {
    hd == g.next(g.next(g.next(hd)))
}

/// helpers.h:243-281 `is_tetrahedron(hd, g)`: the connected component of `hd` is a tetrahedron
pub fn is_tetrahedron(hd: SM_Halfedge_index, g: &Surface_mesh) -> bool {
    let h1 = hd;
    if g.is_border_h(h1) {
        return false;
    }
    let h2 = g.next(h1);
    let h3 = g.next(h2);
    let h4 = g.next(g.opposite(h1));
    let h5 = g.next(g.opposite(h2));
    let h6 = g.next(g.opposite(h3));
    // check halfedge combinatorics.
    // at least three edges at vertices 1, 2, 3.
    if h4 == g.opposite(h3) {
        return false;
    }
    if h5 == g.opposite(h1) {
        return false;
    }
    if h6 == g.opposite(h2) {
        return false;
    }
    // exact three edges at vertices 1, 2, 3.
    if g.next(g.opposite(h4)) != g.opposite(h3) {
        return false;
    }
    if g.next(g.opposite(h5)) != g.opposite(h1) {
        return false;
    }
    if g.next(g.opposite(h6)) != g.opposite(h2) {
        return false;
    }
    // three edges at v4.
    if g.opposite(g.next(h4)) != h5 {
        return false;
    }
    if g.opposite(g.next(h5)) != h6 {
        return false;
    }
    if g.opposite(g.next(h6)) != h4 {
        return false;
    }
    // All facets are triangles.
    if g.next(g.next(g.next(h1))) != h1 {
        return false;
    }
    if g.next(g.next(g.next(h4))) != h4 {
        return false;
    }
    if g.next(g.next(g.next(h5))) != h5 {
        return false;
    }
    if g.next(g.next(g.next(h6))) != h6 {
        return false;
    }
    // all edges are non-border edges.
    if g.is_border_h(h1) {
        return false;
    }
    if g.is_border_h(h4) {
        return false;
    }
    if g.is_border_h(h5) {
        return false;
    }
    if g.is_border_h(h6) {
        return false;
    }
    true
}
