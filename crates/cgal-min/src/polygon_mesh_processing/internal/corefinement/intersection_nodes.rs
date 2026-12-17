//! CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_nodes.h (CGAL 5.4), the
//! specialisation `Intersection_nodes<TriangleMesh, VPM1, VPM2, true, false>` (143-320) that
//! MeshBoolean's corefinement of Epick meshes instantiates (predicates on constructions needed, the
//! kernel without exact constructions): the new vertices are kept as `Epeck::Point_3`, made exact
//! at once when their approximation is not precise enough for `To_double`, and written into the
//! meshes through `Cartesian_converter<Epeck, Epick>`.
//!
//! The vertex point maps are the meshes' own points (`get(vertex_point, tm)`, as
//! `corefine_and_compute_*` with the default named parameters pass them).

use crate::cartesian_converter::Cartesian_converter;
use crate::exact_predicates_exact_constructions_kernel::lazy_3::{construct_plane_line_intersection_point_3, Point_3 as Exact_point_3};
use crate::lazy_exact_nt::{has_smaller_relative_precision, RELATIVE_PRECISION_OF_TO_DOUBLE};
use crate::surface_mesh::{SM_Face_index, SM_Halfedge_index, Surface_mesh};

/// intersection_nodes.h:145-320 `class Intersection_nodes<TriangleMesh, VertexPointMap1,
/// VertexPointMap2, true, false>`
pub struct Intersection_nodes {
    enodes: Vec<Exact_point_3>,
    doing_autorefinement: bool,
}

impl Intersection_nodes {
    /// intersection_nodes.h:183-193: `doing_autorefinement(&tm1_ == &tm2_)`
    pub fn new(doing_autorefinement: bool) -> Self {
        Intersection_nodes { enodes: Vec::new(), doing_autorefinement }
    }

    pub fn doing_autorefinement(&self) -> bool {
        self.doing_autorefinement
    }

    /// intersection_nodes.h:195-199 `operator[](i)`: `exact_to_double(enodes[i])`
    /// (`Cartesian_converter<Exact_kernel, Input_kernel>`)
    pub fn get(&self, i: usize) -> [f64; 3] {
        Cartesian_converter.epeck_to_epick_point_3(&self.enodes[i])
    }

    /// intersection_nodes.h:201-205 `exact_node(i)`
    pub fn exact_node(&self, i: usize) -> Exact_point_3 {
        self.enodes[i].clone()
    }

    /// intersection_nodes.h:207-211 `to_exact(p)`: `Exact_kernel::Point_3(p.x(), p.y(), p.z())`
    pub fn to_exact(p: &[f64; 3]) -> Exact_point_3 {
        Exact_point_3::new(p[0], p[1], p[2])
    }

    /// intersection_nodes.h:213 `size()`
    pub fn size(&self) -> usize {
        self.enodes.len()
    }

    /// intersection_nodes.h:215-227 `add_new_node(const Exact_kernel::Point_3& p)`: the exact point
    /// is computed now when one coordinate's approximation is not within the relative precision of
    /// `To_double`
    pub fn add_new_node_exact(&mut self, p: Exact_point_3) {
        let p_approx = p.approx();
        let precision = RELATIVE_PRECISION_OF_TO_DOUBLE;
        if !has_smaller_relative_precision(&p_approx[0], precision) || !has_smaller_relative_precision(&p_approx[1], precision) || !has_smaller_relative_precision(&p_approx[2], precision) {
            p.exact();
        }
        self.enodes.push(p);
    }

    /// intersection_nodes.h:229-249 `add_new_node(h_a, f_b, tm_a, tm_b, vpm_a, vpm_b)`: the point
    /// where the line of the edge `h_a` of `tm_a` meets the plane of the face `f_b` of `tm_b`
    pub fn add_new_node(&mut self, h_a: SM_Halfedge_index, f_b: SM_Face_index, tm_a: &Surface_mesh, tm_b: &Surface_mesh) {
        let h_b = tm_b.halfedge(f_b);
        let p = construct_plane_line_intersection_point_3(
            &Self::to_exact(&tm_b.point(tm_b.source(h_b))),
            &Self::to_exact(&tm_b.point(tm_b.target(h_b))),
            &Self::to_exact(&tm_b.point(tm_b.target(tm_b.next(h_b)))),
            &Self::to_exact(&tm_a.point(tm_a.source(h_a))),
            &Self::to_exact(&tm_a.point(tm_a.target(h_a))),
        );
        self.add_new_node_exact(p);
    }

    /// intersection_nodes.h:278-281 `add_new_node(const Point_3& p)`: an input point
    pub fn add_new_node_input(&mut self, p: &[f64; 3]) {
        self.enodes.push(Self::to_exact(p));
    }

    /// intersection_nodes.h:283-284 `all_nodes_created()`
    pub fn all_nodes_created(&mut self) {}

    /// intersection_nodes.h:286-290 `call_put(vpm, vd, i, tm)`: `put(vpm, vd, exact_to_double(enodes[i]))`
    pub fn call_put(&self, vd: crate::surface_mesh::SM_Vertex_index, i: usize, tm: &Surface_mesh) {
        tm.set_point(vd, self.get(i));
    }

    /// intersection_nodes.h:289-313 `finalize(mesh_to_node_id_to_vertex)` without
    /// autorefinement: every node's `exact_to_double` written to its vertex in the first mesh, then
    /// in the second, where it has one
    pub fn finalize(&self, tm1_vertices: &[crate::surface_mesh::SM_Vertex_index], tm2_vertices: &[crate::surface_mesh::SM_Vertex_index], tm1: &Surface_mesh, tm2: &Surface_mesh) {
        debug_assert!(!self.doing_autorefinement);
        for i in 0..self.enodes.len() {
            let pt = self.get(i);
            if tm1_vertices[i] != Surface_mesh::null_vertex() {
                tm1.set_point(tm1_vertices[i], pt);
            }
            if tm2_vertices[i] != Surface_mesh::null_vertex() {
                tm2.set_point(tm2_vertices[i], pt);
            }
        }
    }
}
