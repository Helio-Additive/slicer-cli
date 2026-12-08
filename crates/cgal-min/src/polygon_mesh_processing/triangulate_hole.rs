//! CGAL/Polygon_mesh_processing/triangulate_hole.h (CGAL 5.4): `triangulate_hole(pmesh,
//! border_halfedge, out, np)` with `np = parameters::use_delaunay_triangulation(false)` (and the
//! default `use_2d_constrained_delaunay_triangulation(false)`): the patch over all triangles of the
//! hole's points.
//!
//! OPEN: the default `triangulate_hole(pmesh, border_halfedge, out)` that libslic3r calls
//! (MeshBoolean.cpp 347, TextureToColor/Repair.hpp 97) runs `use_delaunay_triangulation(true)`:
//! `Triangulate_hole_polyline_DT` over a `Delaunay_triangulation_3` of the hole's points first
//! (Triangulate_hole_polyline.h 744-1140), which cgal-min does not have; it falls back to the search
//! ported here only when that finds no valid patch. So `CGAL::Polygon_mesh_processing::triangulate_hole`
//! itself is not ported.

use crate::polygon_mesh_processing::internal::hole_filling::triangulate_hole_polygon_mesh::triangulate_hole_polygon_mesh_all_space;
use crate::surface_mesh::{SM_Face_index, SM_Halfedge_index, Surface_mesh};

/// triangulate_hole.h:124-182 `triangulate_hole(pmesh, border_halfedge, out,
/// parameters::use_delaunay_triangulation(false))`: fills the hole of the border halfedge
/// `border_halfedge` and appends the new faces to `out` (nothing when no valid patch exists or a
/// boundary vertex repeats)
pub fn triangulate_hole_without_delaunay_triangulation(pmesh: &mut Surface_mesh, border_halfedge: SM_Halfedge_index, out: &mut Vec<SM_Face_index>) {
    triangulate_hole_polygon_mesh_all_space(pmesh, border_halfedge, out);
}
