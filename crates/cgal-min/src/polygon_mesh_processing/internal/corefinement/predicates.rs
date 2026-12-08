//! CGAL/Polygon_mesh_processing/internal/Corefinement/predicates.h (CGAL 5.4): the predicates the
//! corefinement asks of the exact nodes (`Exact_kernel` = Epeck, intersection_nodes.h 149), on
//! Epeck's lazy points.

use super::intersection_nodes::Intersection_nodes;
use crate::exact_predicates_exact_constructions_kernel::lazy_3::{collinear_are_strictly_ordered_along_line, coplanar_orientation_3_4, orientation_3, Point_3};
use crate::r#enum::Sign::{NEGATIVE, POSITIVE, ZERO};
use crate::surface_mesh::{SM_Halfedge_index, Surface_mesh};

/// predicates.h:27-52 `Less_along_a_halfedge::operator()(i, j)`: node `i` comes before node `j`
/// along `hedge` (the target of `hedge`, node `j` and node `i` strictly ordered on the line)
pub fn less_along_a_halfedge(hedge: SM_Halfedge_index, tm: &Surface_mesh, nodes: &Intersection_nodes, i: usize, j: usize) -> bool {
    collinear_are_strictly_ordered_along_line(&Intersection_nodes::to_exact(&tm.point(tm.target(hedge))), &nodes.exact_node(j), &nodes.exact_node(i))
}

/// predicates.h:54-111 `sorted_around_edge<Kernel>(o_prime, o, p1, p2, q)`: whether the planar
/// projection of `q` lies in the counterclockwise sweep from `p1` to `p2` around `o` (looking from
/// `o_prime`'s side); the preconditions (no collinear triples, no two triangles coplanar on the
/// same side) are not checked, as in the pin's NDEBUG build
pub fn sorted_around_edge(o_prime: &Point_3, o: &Point_3, p1: &Point_3, p2: &Point_3, q: &Point_3) -> bool {
    let s0 = orientation_3(o_prime, o, p1, p2);

    if s0 == ZERO {
        //o, o_prime, p1 and p2 are coplanar
        let orient = orientation_3(o_prime, o, p1, q);
        return orient == POSITIVE;
    }

    //o, o_prime, p1 and p2 are not coplanar
    let s1 = orientation_3(o_prime, o, p1, q);
    let s2 = orientation_3(o_prime, o, q, p2);

    if s0 == POSITIVE {
        // the angle p1,o,p2 is smaller that Pi.
        (s1 == POSITIVE) && (s2 == POSITIVE) //true if the angles p1,o,q and q,o,p2 are smaller than Pi
    } else {
        (s1 != NEGATIVE) || (s2 != NEGATIVE) //true if the angle p1,o,q or the angle q,o,p2 is smaller than or equal to Pi
    }
}

/// predicates.h:113-121 `p_is_below_q<Kernel>(o_prime, o, p, q)`
pub fn p_is_below_q(o_prime: &Point_3, o: &Point_3, p: &Point_3, q: &Point_3) -> bool {
    let res = orientation_3(o_prime, o, p, q);
    res == POSITIVE
}

/// predicates.h:123-133 `are_triangles_coplanar_same_side<Kernel>(o_prime, o, P, q)`
pub fn are_triangles_coplanar_same_side(o_prime: &Point_3, o: &Point_3, p: &Point_3, q: &Point_3) -> bool {
    if orientation_3(o_prime, o, p, q) != ZERO {
        return false;
    }
    let cpl_orient = coplanar_orientation_3_4(o_prime, o, p, q);
    cpl_orient == POSITIVE
}

/// predicates.h:135-186, the node-index overloads: a point is `nodes.exact_node(index)`, or the
/// vertex's input point made exact when the index is `NID`
fn point_or_node(index: usize, v: crate::surface_mesh::SM_Vertex_index, tm: &Surface_mesh, nodes: &Intersection_nodes) -> Point_3 {
    if index == usize::MAX {
        Intersection_nodes::to_exact(&tm.point(v))
    } else {
        nodes.exact_node(index)
    }
}

/// predicates.h:135-153 `are_triangles_coplanar_same_side(o_prime_index, o_index, p_index, q_index,
/// p, q, vpm_p, vpm_q, nodes)`
#[allow(clippy::too_many_arguments)]
pub fn are_triangles_coplanar_same_side_ids(o_prime_index: usize, o_index: usize, p_index: usize, q_index: usize, p: crate::surface_mesh::SM_Vertex_index, q: crate::surface_mesh::SM_Vertex_index, tm_p: &Surface_mesh, tm_q: &Surface_mesh, nodes: &Intersection_nodes) -> bool {
    // the arguments in the order C++ evaluates them for the call (right to left on arm64 clang:
    // only the values matter; the lazy exact() side effects come from the predicate itself)
    let a = nodes.exact_node(o_prime_index);
    let b = nodes.exact_node(o_index);
    let c = point_or_node(p_index, p, tm_p, nodes);
    let d = point_or_node(q_index, q, tm_q, nodes);
    are_triangles_coplanar_same_side(&a, &b, &c, &d)
}

/// predicates.h:155-179 `sorted_around_edge(o_prime_index, o_index, p1_index, p2_index, q_index, p1,
/// p2, q, vpm_p, vpm_q, nodes)`
#[allow(clippy::too_many_arguments)]
pub fn sorted_around_edge_ids(
    o_prime_index: usize,
    o_index: usize,
    p1_index: usize,
    p2_index: usize,
    q_index: usize,
    p1: crate::surface_mesh::SM_Vertex_index,
    p2: crate::surface_mesh::SM_Vertex_index,
    q: crate::surface_mesh::SM_Vertex_index,
    tm_p: &Surface_mesh,
    tm_q: &Surface_mesh,
    nodes: &Intersection_nodes,
) -> bool {
    let a = nodes.exact_node(o_prime_index);
    let b = nodes.exact_node(o_index);
    let c = point_or_node(p1_index, p1, tm_p, nodes);
    let d = point_or_node(p2_index, p2, tm_p, nodes);
    let e = point_or_node(q_index, q, tm_q, nodes);
    sorted_around_edge(&a, &b, &c, &d, &e)
}

/// predicates.h:181-200 `p_is_below_q(o_prime_index, o_index, p_index, q_index, p, q, vpm_p, vpm_q,
/// nodes)`
#[allow(clippy::too_many_arguments)]
pub fn p_is_below_q_ids(o_prime_index: usize, o_index: usize, p_index: usize, q_index: usize, p: crate::surface_mesh::SM_Vertex_index, q: crate::surface_mesh::SM_Vertex_index, tm_p: &Surface_mesh, tm_q: &Surface_mesh, nodes: &Intersection_nodes) -> bool {
    let a = nodes.exact_node(o_prime_index);
    let b = nodes.exact_node(o_index);
    let c = point_or_node(p_index, p, tm_p, nodes);
    let d = point_or_node(q_index, q, tm_q, nodes);
    p_is_below_q(&a, &b, &c, &d)
}
