//! CGAL/Polygon_mesh_processing/shape_predicates.h (CGAL 5.4): the degenerate edge and face
//! predicates `remove_degenerate_faces` / `remove_degenerate_edges` call, with the default named
//! parameters (the mesh's points, `Epick`).

use crate::exact_predicates_inexact_constructions_kernel::collinear_3;
use crate::surface_mesh::{SM_Edge_index, SM_Face_index, Surface_mesh};

/// shape_predicates.h:69-84 `is_degenerate_edge(e, pm, np)`: `Equal_3` of its two points
pub fn is_degenerate_edge(e: SM_Edge_index, pm: &Surface_mesh) -> bool {
    let h = pm.halfedge_e(e);
    let p = pm.point(pm.source(h));
    let q = pm.point(pm.target(h));
    p[0] == q[0] && p[1] == q[1] && p[2] == q[2]
}

/// shape_predicates.h:124-137 `degenerate_edges(edges, tm, out, np)`: the degenerate edges of the
/// range, in its order
pub fn degenerate_edges<'a>(edges: impl IntoIterator<Item = &'a SM_Edge_index>, tm: &Surface_mesh, out: &mut impl FnMut(SM_Edge_index)) {
    for &ed in edges {
        if is_degenerate_edge(ed, tm) {
            out(ed);
        }
    }
}

/// shape_predicates.h:207-228 `is_degenerate_triangle_face(f, tm, np)`: `Collinear_3` of
/// `source(h)`, `target(h)`, `target(next(h))` with `h = halfedge(f)`
pub fn is_degenerate_triangle_face(f: SM_Face_index, tm: &Surface_mesh) -> bool {
    let h = tm.halfedge_f(f);
    collinear_3(&tm.point(tm.source(h)), &tm.point(tm.target(h)), &tm.point(tm.target(tm.next(h))))
}

/// shape_predicates.h:269-282 `degenerate_faces(faces, tm, out, np)`: the degenerate faces of the
/// range, in its order
pub fn degenerate_faces(faces: impl IntoIterator<Item = SM_Face_index>, tm: &Surface_mesh, out: &mut impl FnMut(SM_Face_index)) {
    for fd in faces {
        if is_degenerate_triangle_face(fd, tm) {
            out(fd);
        }
    }
}
