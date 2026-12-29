//! CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h (CGAL 5.4):
//! `PMP::polygon_soup_to_polygon_mesh(points, polygons, out)`, which MeshBoolean.cpp:149 and
//! TextureToColor/Repair.hpp:171 call on a `Surface_mesh<Epick::Point_3>`.

use crate::surface_mesh::{Point_3, SM_Vertex_index, Surface_mesh};

/// polygon_soup_to_polygon_mesh.h:273-298 with the default named parameters, which runs
/// `internal::PS_to_PM_converter::operator()(pmesh, vpm, insert_isolated_vertices = true)`
/// (polygon_soup_to_polygon_mesh.h:78-128): every point becomes a vertex, in order (isolated ones
/// too), then every polygon a face through `CGAL::Euler::add_face(vr, pmesh)` (Surface_mesh's
/// `add_face_range`), in order. The `CGAL_precondition_msg(is_polygon_soup_a_polygon_mesh(..))` of
/// line 283 is compiled out in the pin's release build (NDEBUG), as is the assertion that each face
/// was added; `reserve` (line 86) does not change any index.
pub fn polygon_soup_to_polygon_mesh(points: &[Point_3], polygons: &[Vec<usize>], out: &mut Surface_mesh) {
    // polygon_soup_to_polygon_mesh.h:103-111
    let mut vertices: Vec<SM_Vertex_index> = vec![SM_Vertex_index::null(); points.len()];
    for i in 0..points.len() {
        vertices[i] = out.add_vertex(points[i]);
    }
    // polygon_soup_to_polygon_mesh.h:113-127
    for polygon in polygons {
        let vr: Vec<SM_Vertex_index> = polygon.iter().map(|&j| vertices[j]).collect();
        out.add_face_range(&vr);
    }
}
