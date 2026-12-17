//! CGAL/Polygon_mesh_processing/internal/Corefinement/Intersection_type.h (CGAL 5.4)

/// Intersection_type.h:26 `enum Intersection_type {ON_VERTEX, ON_EDGE, ON_FACE, EMPTY,
/// COPLANAR_TRIANGLES}`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Intersection_type {
    ON_VERTEX = 0,
    ON_EDGE = 1,
    ON_FACE = 2,
    EMPTY = 3,
    COPLANAR_TRIANGLES = 4,
}

use crate::exact_predicates_exact_constructions_kernel::lazy_3::Point_3 as Exact_point_3;
use crate::surface_mesh::SM_Halfedge_index;

/// Intersection_type.h:28-42 `struct Coplanar_intersection<TriangleMesh, Exact_kernel>`
#[derive(Clone)]
pub struct Coplanar_intersection {
    /// intersection type for 1st and 2nd faces
    pub type_1: Intersection_type,
    pub type_2: Intersection_type,
    /// halfedge providing primitive indicated by type_1 and type_2
    pub info_1: SM_Halfedge_index,
    pub info_2: SM_Halfedge_index,
    pub point: Exact_point_3,
}

impl Coplanar_intersection {
    /// Intersection_type.h:36-40, the default constructor: both types `EMPTY`, both halfedges null
    /// (the point is set by every caller before use)
    pub fn new(point: Exact_point_3) -> Self {
        Coplanar_intersection { type_1: Intersection_type::EMPTY, type_2: Intersection_type::EMPTY, info_1: SM_Halfedge_index::null(), info_2: SM_Halfedge_index::null(), point }
    }
}
