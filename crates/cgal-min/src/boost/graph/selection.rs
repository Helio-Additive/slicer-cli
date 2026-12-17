//! CGAL/boost/graph/selection.h (CGAL 5.4): what `PMP::remove_degenerate_edges` calls.

use crate::surface_mesh::{SM_Face_index, Surface_mesh};
use std::collections::HashSet;

/// selection.h:1139-1160 `euler_characteristic_of_selection(face_selection, pm)`: vertices minus
/// edges plus faces of the selection (the two `boost::unordered_set`s count only; their order does
/// not reach the result)
pub fn euler_characteristic_of_selection<'a>(face_selection: impl IntoIterator<Item = &'a SM_Face_index> + Clone, pm: &Surface_mesh) -> i32 {
    let mut sel_vertices = HashSet::new();
    let mut sel_edges = HashSet::new();
    let mut n_faces = 0usize;
    for &f in face_selection.into_iter() {
        n_faces += 1;
        for h in pm.halfedges_around_face(pm.halfedge_f(f)) {
            sel_vertices.insert(pm.target(h));
            sel_edges.insert(pm.edge(h).idx());
        }
    }
    sel_vertices.len() as i32 - sel_edges.len() as i32 + n_faces as i32
}

/// selection.h:1162-1167 `is_selection_a_topological_disk(face_selection, pm)`: the Euler
/// characteristic of the selection is one
pub fn is_selection_a_topological_disk<'a>(face_selection: impl IntoIterator<Item = &'a SM_Face_index> + Clone, pm: &Surface_mesh) -> bool {
    euler_characteristic_of_selection(face_selection, pm) == 1
}
