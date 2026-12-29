//! CGAL/Polygon_mesh_processing/internal/Corefinement/intersect_triangle_and_segment_3.h (CGAL
//! 5.4): how an edge of one mesh meets a face of the other (`intersection_type`), with Epick's
//! filtered `orientation` (the input meshes' kernel; the points are the meshes' own).

use super::intersection_type::Intersection_type::{self, COPLANAR_TRIANGLES, EMPTY, ON_EDGE, ON_FACE, ON_VERTEX};
use crate::exact_predicates_inexact_constructions_kernel::{orientation_3, Point_3};
use crate::intersections_3::segment_3_triangle_3_do_intersect::do_intersect_coplanar_abc_pq;
use crate::r#enum::Sign::{NEGATIVE, POSITIVE, ZERO};
use crate::surface_mesh::{SM_Face_index, SM_Halfedge_index, Surface_mesh};

/// `std::tuple<Intersection_type, halfedge_descriptor, bool, bool>`: the type, the halfedge naming
/// the primitive hit (null for `EMPTY` and `COPLANAR_TRIANGLES`), and whether the segment's
/// source / target lies in the triangle's plane
pub type Result = (Intersection_type, SM_Halfedge_index, bool, bool);

/// intersect_triangle_and_segment_3.h:29-86 `find_intersection(p, q, a, b, c, hd, tm,
/// is_src_coplanar, is_tgt_coplanar)`: the segment `pq` against the triangle `abc` whose halfedge
/// `hd` has target `a`, `p` seeing the triangle counterclockwise
#[allow(clippy::too_many_arguments)]
pub fn find_intersection(p: &Point_3, q: &Point_3, a: &Point_3, b: &Point_3, c: &Point_3, hd: SM_Halfedge_index, tm: &Surface_mesh, is_src_coplanar: bool, is_tgt_coplanar: bool) -> Result {
    let ab = orientation_3(p, q, a, b);
    let bc = orientation_3(p, q, b, c);
    let ca = orientation_3(p, q, c, a);

    if ab == POSITIVE || bc == POSITIVE || ca == POSITIVE {
        return (EMPTY, SM_Halfedge_index::null(), false, false);
    }

    let nb_coplanar = (ab == ZERO) as i32 + (bc == ZERO) as i32 + (ca == ZERO) as i32;

    if nb_coplanar == 0 {
        return (ON_FACE, hd, is_src_coplanar, is_tgt_coplanar);
    }

    if nb_coplanar == 1 {
        if ab == ZERO {
            // intersection is ab
            return (ON_EDGE, tm.next(hd), is_src_coplanar, is_tgt_coplanar);
        }
        if bc == ZERO {
            // intersection is bc
            return (ON_EDGE, tm.prev(hd), is_src_coplanar, is_tgt_coplanar);
        }
        // intersection is ca
        return (ON_EDGE, hd, is_src_coplanar, is_tgt_coplanar);
    }

    if ab != ZERO {
        // intersection is c
        return (ON_VERTEX, tm.prev(hd), is_src_coplanar, is_tgt_coplanar);
    }
    if bc != ZERO {
        // intersection is a
        return (ON_VERTEX, hd, is_src_coplanar, is_tgt_coplanar);
    }
    // intersection is b
    (ON_VERTEX, tm.next(hd), is_src_coplanar, is_tgt_coplanar)
}

/// intersect_triangle_and_segment_3.h:89-196 `intersection_type(h_1, f_2, tm1, tm2, vpm1, vpm2)`:
/// how the edge `h_1` of `tm1` meets the face `f_2` of `tm2`
pub fn intersection_type(h_1: SM_Halfedge_index, f_2: SM_Face_index, tm1: &Surface_mesh, tm2: &Surface_mesh) -> Result {
    let h_2 = tm2.halfedge(f_2);

    let a = tm2.point(tm2.target(h_2));
    let b = tm2.point(tm2.target(tm2.next(h_2)));
    let c = tm2.point(tm2.source(h_2));
    let p = tm1.point(tm1.source(h_1));
    let q = tm1.point(tm1.target(h_1));

    let abcp = orientation_3(&a, &b, &c, &p);
    let abcq = orientation_3(&a, &b, &c, &q);

    match abcp {
        POSITIVE => match abcq {
            // the segment lies in the positive open halfspaces defined by the
            // triangle's supporting plane
            POSITIVE => (EMPTY, SM_Halfedge_index::null(), false, false),
            // p sees the triangle in counterclockwise order
            NEGATIVE => find_intersection(&p, &q, &a, &b, &c, h_2, tm2, false, false),
            // q belongs to the triangle's supporting plane
            // p sees the triangle in counterclockwise order
            ZERO => find_intersection(&p, &q, &a, &b, &c, h_2, tm2, false, true),
        },
        NEGATIVE => match abcq {
            // q sees the triangle in counterclockwise order
            POSITIVE => find_intersection(&q, &p, &a, &b, &c, h_2, tm2, false, false),
            // the segment lies in the negative open halfspaces defined by the
            // triangle's supporting plane
            NEGATIVE => (EMPTY, SM_Halfedge_index::null(), false, false),
            // q belongs to the triangle's supporting plane
            // p sees the triangle in clockwise order
            ZERO => find_intersection(&q, &p, &a, &b, &c, h_2, tm2, false, true),
        },
        // p belongs to the triangle's supporting plane
        ZERO => match abcq {
            // q sees the triangle in counterclockwise order
            POSITIVE => find_intersection(&q, &p, &a, &b, &c, h_2, tm2, true, false),
            // q sees the triangle in clockwise order
            NEGATIVE => find_intersection(&p, &q, &a, &b, &c, h_2, tm2, true, false),
            // the segment is coplanar with the triangle's supporting plane
            // we test whether the segment intersects the triangle in the common
            // supporting plane
            ZERO => {
                if do_intersect_coplanar_abc_pq(&a, &b, &c, &p, &q) {
                    (COPLANAR_TRIANGLES, SM_Halfedge_index::null(), true, true)
                } else {
                    (EMPTY, SM_Halfedge_index::null(), true, true)
                }
            }
        },
    }
}
