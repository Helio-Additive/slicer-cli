//! CGAL/Polygon_mesh_processing/connected_components.h (CGAL 5.4): `connected_components` with no
//! edge constraint (`internal::No_constraint`, the default) and the mesh's own face index.

use crate::surface_mesh::{SM_Edge_index, SM_Face_index, Surface_mesh};

/// connected_components.h:212-270 `connected_components(pmesh, fcm, np)` with the default
/// `No_constraint`: [`connected_components_constrained`] with no edge constrained
pub fn connected_components(pmesh: &Surface_mesh, fcm: &mut Vec<usize>) -> usize {
    connected_components_constrained(pmesh, fcm, |_| false)
}

/// connected_components.h:212-270 `connected_components(pmesh, fcm, np)`: the component of every
/// face (`fcm[face index]`), components numbered in the order of their first face, each flooded
/// from a stack across the edges that `ecmap` (`edge_is_constrained_map`) does not constrain;
/// returns the number of components
pub fn connected_components_constrained<E: Fn(SM_Edge_index) -> bool>(pmesh: &Surface_mesh, fcm: &mut Vec<usize>, ecmap: E) -> usize {
    let n = pmesh.num_faces() as usize;
    if fcm.len() < n {
        fcm.resize(n, usize::MAX);
    }
    let mut i = 0usize;
    let mut handled = vec![false; n];
    for f in pmesh.faces() {
        if handled[f.idx() as usize] {
            continue;
        }
        let mut queue: Vec<SM_Face_index> = vec![f];
        while let Some(fq) = queue.pop() {
            let fq_id = fq.idx() as usize;
            if handled[fq_id] {
                continue;
            }
            handled[fq_id] = true;
            fcm[fq_id] = i;
            for h in pmesh.halfedges_around_face(pmesh.halfedge_f(fq)) {
                if ecmap(pmesh.edge(h)) {
                    continue;
                }
                let opp = pmesh.opposite(h);
                let fqo = pmesh.face(opp);
                if fqo != SM_Face_index::null() && !handled[fqo.idx() as usize] {
                    queue.push(fqo);
                }
            }
        }
        i += 1;
    }
    i
}
