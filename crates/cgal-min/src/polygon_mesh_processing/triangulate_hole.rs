//! CGAL/Polygon_mesh_processing/triangulate_hole.h (CGAL 5.4): `triangulate_hole(pmesh,
//! border_halfedge, out, np)` with `np = parameters::use_delaunay_triangulation(false)` (and the
//! default `use_2d_constrained_delaunay_triangulation(false)`): the patch over all triangles of the
//! hole's points.
//!
//! The default `triangulate_hole(pmesh, border_halfedge, out)` that libslic3r calls
//! (MeshBoolean.cpp 347, TextureToColor/Repair.hpp 97) runs `use_delaunay_triangulation(true)`:
//! `Triangulate_hole_polyline_DT` over a `Delaunay_triangulation_3` of the hole's points first
//! (Triangulate_hole_polyline.h 744-1140), then the search over all triangles when that finds no
//! valid patch.

use crate::polygon_mesh_processing::internal::hole_filling::triangulate_hole_polygon_mesh::{triangulate_hole_polygon_mesh, triangulate_hole_polygon_mesh_all_space};
use crate::surface_mesh::{SM_Face_index, SM_Halfedge_index, Surface_mesh};

/// triangulate_hole.h:124-182 `triangulate_hole(pmesh, border_halfedge, out,
/// parameters::use_delaunay_triangulation(false))`: fills the hole of the border halfedge
/// `border_halfedge` and appends the new faces to `out` (nothing when no valid patch exists or a
/// boundary vertex repeats)
pub fn triangulate_hole_without_delaunay_triangulation(pmesh: &mut Surface_mesh, border_halfedge: SM_Halfedge_index, out: &mut Vec<SM_Face_index>) {
    triangulate_hole_polygon_mesh_all_space(pmesh, border_halfedge, out);
}

/// triangulate_hole.h:124-182 + 184-190 `triangulate_hole(pmesh, border_halfedge, out)` with the
/// default parameters (`use_delaunay_triangulation(true)`, `use_2d_constrained_delaunay_triangulation(false)`):
/// fills the hole of the border halfedge `border_halfedge` and appends the new faces to `out`.
/// FIDELITY-NOTE: the Delaunay triangulation's cell blocks are taken at increasing addresses (the
/// order of its finite edges, and so a tie between equal patches, follows the allocator's addresses
/// in the pin); `triangulate_hole_with_cell_block_address_ranks` takes them as an input.
pub fn triangulate_hole(pmesh: &mut Surface_mesh, border_halfedge: SM_Halfedge_index, out: &mut Vec<SM_Face_index>) {
    triangulate_hole_polygon_mesh(pmesh, border_halfedge, out, true, None);
}

/// `triangulate_hole(pmesh, border_halfedge, out)` with the address order of the Delaunay
/// triangulation's cell blocks given (`None`: increasing addresses)
pub fn triangulate_hole_with_cell_block_address_ranks(pmesh: &mut Surface_mesh, border_halfedge: SM_Halfedge_index, out: &mut Vec<SM_Face_index>, cell_block_address_ranks: Option<Vec<usize>>) {
    triangulate_hole_polygon_mesh(pmesh, border_halfedge, out, true, cell_block_address_ranks);
}
