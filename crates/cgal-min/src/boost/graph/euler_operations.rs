//! CGAL/boost/graph/Euler_operations.h (CGAL 5.4): the Euler operations the corefinement calls, on
//! `Surface_mesh`, with the helpers of CGAL/boost/graph/internal/helpers.h they use.

use crate::surface_mesh::{SM_Halfedge_index, Surface_mesh};

/// internal/helpers.h:52-56 `set_vertex_halfedge(h, g)`
fn set_vertex_halfedge(h: SM_Halfedge_index, g: &Surface_mesh) {
    g.set_halfedge_v(g.target(h), h);
}

/// internal/helpers.h:116-125 `insert_halfedge(h, f, g)`: `h` after `f` in `f`'s face
fn insert_halfedge(h: SM_Halfedge_index, f: SM_Halfedge_index, g: &Surface_mesh) {
    g.set_next(h, g.next(f));
    g.set_next(f, h);
    g.set_face(h, g.face(f));
}

/// Euler_operations.h:186-219 `split_vertex(h1, h2, g)`: a new vertex and a new edge between the
/// targets of `h1` and `h2` (the same vertex); returns the new halfedge whose target is the old
/// vertex
pub fn split_vertex(h1: SM_Halfedge_index, h2: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    debug_assert!(h1 != h2);
    debug_assert!(g.target(h1) == g.target(h2));

    let hnew = g.add_edge_empty();
    let mut hnewopp = g.opposite(hnew);
    let vnew = g.add_vertex_empty();
    insert_halfedge(hnew, h2, g);
    insert_halfedge(hnewopp, h1, g);
    g.set_target(hnew, g.target(h1));

    let end = hnewopp;
    loop {
        g.set_target(hnewopp, vnew);
        hnewopp = g.opposite(g.next(hnewopp));
        if hnewopp == end {
            break;
        }
    }

    set_vertex_halfedge(hnew, g);
    // internal::set_constant_vertex_is_border(g, target(hnew, g));
    set_vertex_halfedge(hnewopp, g);
    // internal::set_constant_vertex_is_border(g, target(hnewopp, g));
    hnew
}

/// Euler_operations.h:226-229 `split_edge(h, g)`: `opposite(split_vertex(prev(h), opposite(h)))`,
/// the new halfedge pointing to the inserted vertex, followed by `h`
pub fn split_edge(h: SM_Halfedge_index, g: &mut Surface_mesh) -> SM_Halfedge_index {
    let p = g.prev(h);
    let o = g.opposite(h);
    let r = split_vertex(p, o, g);
    g.opposite(r)
}
