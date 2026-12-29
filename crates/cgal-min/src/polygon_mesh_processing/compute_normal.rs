//! CGAL/Polygon_mesh_processing/compute_normal.h: `compute_face_normal`. Moved here in R1037 from libslic3r's `texture_to_color/cgal_utils.rs` (written there from the CGAL
//! 6.1.1 source; re-checking against 5.4 is open), which re-exports it; verified there by
//! `tests/texture_to_color_cgal_utils_native_parity.rs` and the TextureToColor tests.

use crate::kernel::function_objects::*;
use crate::surface_mesh::{SM_Face_index, Surface_mesh, Vector_3};

/// `PMP::compute_face_normal(f, pmesh)` (CGAL/Polygon_mesh_processing/compute_normal.h): the sum
/// of the normals of the triangles `(source(he), target(he), target(.))` going around the face
/// from `he = halfedge(f)`, each half the cross product of two of its edges, divided by its length
/// when it is not the null vector and its length is not 0
pub fn compute_face_normal(f: SM_Face_index, pmesh: &Surface_mesh) -> Vector_3 {
    let mut normal: Vector_3 = [0.0, 0.0, 0.0];

    // internal::sum_normals
    let mut he = pmesh.halfedge_f(f);
    let v = pmesh.source(he);
    let mut the = pmesh.target(he);
    he = pmesh.next(he);
    let mut tnhe = pmesh.target(he);

    let pv = pmesh.point(v);

    while v != tnhe {
        let pvn = pmesh.point(the);
        let pvnn = pmesh.point(tnhe);

        // internal::triangle_normal(pv, pvn, pvnn)
        let n = cross_product(&vector(&pvn, &pvnn), &vector(&pvn, &pv));
        // construct_scaled_vector_3_object()(n, FT(1)/FT(2))
        let n: Vector_3 = [0.5 * n[0], 0.5 * n[1], 0.5 * n[2]];

        normal = [normal[0] + n[0], normal[1] + n[1], normal[2] + n[2]];

        the = tnhe;
        he = pmesh.next(he);
        tnhe = pmesh.target(he);
    }

    if !(normal[0] == 0.0 && normal[1] == 0.0 && normal[2] == 0.0) {
        // internal::normalize
        let sx = normal[0] * normal[0];
        let sy = normal[1] * normal[1];
        let sz = normal[2] * normal[2];
        let norm = (sx + sy + sz).sqrt();
        if norm != 0.0 {
            normal = [normal[0] / norm, normal[1] / norm, normal[2] / norm];
        }
    }

    normal
}
