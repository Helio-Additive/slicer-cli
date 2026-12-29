//! CGAL/Side_of_triangle_mesh.h (CGAL 5.4): `Side_of_triangle_mesh` built from an AABB tree over a
//! face range (as `volume_connected_components` builds it, orientation.h 984-988), over the faces'
//! triangles (`AABB_face_graph_triangle_primitive`'s datum: target(h), target(next(h)), source(h)
//! of the face's halfedge). See point_inside_vertical_ray_cast.rs for why the tree's traversal is
//! a walk over the triangles here.

use crate::exact_predicates_inexact_constructions_kernel::Point_3;
use crate::polygon_mesh_processing::internal::side_of_triangle_mesh::point_inside_vertical_ray_cast::Point_inside_vertical_ray_cast;
use crate::polygon_mesh_processing::internal::side_of_triangle_mesh::ray_3_triangle_3_traversal_traits::{triangle_bbox, Bbox_3};
use crate::r#enum::Bounded_side;
use crate::surface_mesh::{SM_Face_index, Surface_mesh};

/// Side_of_triangle_mesh.h:80-355 `class Side_of_triangle_mesh<TriangleMesh, GeomTraits>`
pub struct Side_of_triangle_mesh {
    triangles: Vec<[Point_3; 3]>,
    /// `box = tree.bbox()`
    pub bbox: Bbox_3,
    pub ray_cast: Point_inside_vertical_ray_cast,
}

impl Side_of_triangle_mesh {
    /// Side_of_triangle_mesh.h:163-176 `Side_of_triangle_mesh(const AABB_tree& tree)` for the tree
    /// `AABB_tree(faces.begin(), faces.end(), tm, vpm)` (AABB_face_graph_triangle_primitive.h,
    /// boost/graph/property_maps.h 57-66 `Triangle_from_face_descriptor_map`)
    pub fn from_faces(faces: &[SM_Face_index], tm: &Surface_mesh) -> Self {
        let triangles: Vec<[Point_3; 3]> = faces
            .iter()
            .map(|&f| {
                let h = tm.halfedge_f(f);
                [tm.point(tm.target(h)), tm.point(tm.target(tm.next(h))), tm.point(tm.source(h))]
            })
            .collect();
        // AABB_tree::bbox(): the union of the primitives' boxes
        let mut bbox = [f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for t in &triangles {
            let b = triangle_bbox(t);
            for i in 0..3 {
                bbox[i] = bbox[i].min(b[i]);
                bbox[i + 3] = bbox[i + 3].max(b[i + 3]);
            }
        }
        Side_of_triangle_mesh { triangles, bbox, ray_cast: Point_inside_vertical_ray_cast::default() }
    }

    /// Side_of_triangle_mesh.h:253-290 `operator()(point)`
    pub fn bounded_side(&self, point: &Point_3) -> Bounded_side {
        let b = &self.bbox;
        if point[0] < b[0] || point[0] > b[3] || point[1] < b[1] || point[1] > b[4] || point[2] < b[2] || point[2] > b[5] {
            Bounded_side::ON_UNBOUNDED_SIDE
        } else {
            self.ray_cast.call(point, &self.triangles, &self.bbox)
        }
    }
}

/// Side_of_triangle_mesh.h:80-355 `Side_of_triangle_mesh<TriangleMesh, Exact_kernel, VPM, Tree>`
/// as Face_graph_output_builder.h 1349-1355 / 1417-1423 builds it from `Side_of_helper`'s tree
/// (face_graph_utils.h 251-317): the triangles of the faces in `faces(tm)` order with exact
/// vertices (a node's exact point, else the input point made exact) and boxes from the points'
/// approximations. The tree's traversal is a walk over the triangles
/// (point_inside_vertical_ray_cast.rs).
pub struct Side_of_triangle_mesh_exact {
    triangles: Vec<crate::polygon_mesh_processing::internal::side_of_triangle_mesh::ray_3_triangle_3_traversal_traits::Exact_triangle>,
    /// `box = tree.bbox()`
    pub bbox: Bbox_3,
    pub ray_cast: Point_inside_vertical_ray_cast,
}

impl Side_of_triangle_mesh_exact {
    /// Side_of_triangle_mesh.h:163-176 `Side_of_triangle_mesh(const AABB_tree& tree)`; the tree's
    /// box is the union of the triangles' boxes (`custom_build`'s `Compute_bbox`)
    pub fn from_triangles(triangles: Vec<crate::polygon_mesh_processing::internal::side_of_triangle_mesh::ray_3_triangle_3_traversal_traits::Exact_triangle>) -> Self {
        let mut bbox = [f64::INFINITY, f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for t in &triangles {
            for i in 0..3 {
                bbox[i] = bbox[i].min(t.1[i]);
                bbox[i + 3] = bbox[i + 3].max(t.1[i + 3]);
            }
        }
        Side_of_triangle_mesh_exact { triangles, bbox, ray_cast: Point_inside_vertical_ray_cast::default() }
    }

    /// Side_of_triangle_mesh.h:253-290 `operator()(point)` for an exact point
    pub fn bounded_side(&self, point: &[crate::gmpq::Gmpq; 3]) -> Bounded_side {
        use crate::polygon_mesh_processing::internal::side_of_triangle_mesh::ray_3_triangle_3_traversal_traits::{exact_gt, exact_lt};
        let b = &self.bbox;
        if exact_lt(&point[0], b[0]) || exact_gt(&point[0], b[3]) || exact_lt(&point[1], b[1]) || exact_gt(&point[1], b[4]) || exact_lt(&point[2], b[2]) || exact_gt(&point[2], b[5]) {
            Bounded_side::ON_UNBOUNDED_SIDE
        } else {
            self.ray_cast.call_exact(point, &self.triangles, &self.bbox)
        }
    }
}
