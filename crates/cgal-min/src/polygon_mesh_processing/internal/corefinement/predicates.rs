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
