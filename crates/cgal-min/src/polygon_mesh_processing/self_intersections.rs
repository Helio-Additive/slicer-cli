//! CGAL/Polygon_mesh_processing/self_intersections.h (CGAL 5.4): `PMP::does_self_intersect(tmesh)`,
//! as MeshBoolean.cpp (303, 464) and TextureToColor/ColorUtils.cpp (129, 786) call it: a
//! triangle mesh self-intersects when one of its faces is degenerate (its three points collinear)
//! or when two faces whose bounding boxes meet intersect other than in an edge or a vertex they
//! share (`do_faces_intersect`).
//!
//! FIDELITY-NOTE: CGAL enumerates the pairs of faces whose closed bounding boxes meet with
//! `box_self_intersection_d<Sequential_tag>` (Box_intersection_d, cutoff 2000) and throws at the
//! first pair that intersects. The answer is the disjunction over those pairs; each pair's test is
//! exact and symmetric in its two faces (the shared edge's coplanar test, the segment tests of a
//! shared vertex and the triangle test all answer the same with the faces swapped), so the order in
//! which the pairs come does not change it. Here the pairs come from a one-way scan of the boxes
//! sorted by their low x (Box_intersection_d/segment_tree.h `one_way_scan`, closed boxes), which
//! reports every pair whose boxes meet once.

use crate::exact_predicates_inexact_constructions_kernel::{collinear_3, coplanar, coplanar_orientation_3_4};
use crate::intersections_3::{segment_3_triangle_3_do_intersect, triangle_3_triangle_3_do_intersect};
use crate::r#enum::Sign::POSITIVE;
use crate::surface_mesh::{Point_3, SM_Face_index, SM_Halfedge_index, Surface_mesh};

/// self_intersections.h:92-198 `do_faces_intersect(h, g, tmesh, ...)`: whether the faces of `h`
/// and `g` intersect other than in a subface they share
pub fn do_faces_intersect(mut h: SM_Halfedge_index, g: SM_Halfedge_index, tmesh: &Surface_mesh) -> bool {
    let pt = |v| tmesh.point(v);
    let hv = [tmesh.target(h), tmesh.target(tmesh.next(h)), tmesh.source(h)];
    let gv = [tmesh.target(g), tmesh.target(tmesh.next(g)), tmesh.source(g)];

    // check for shared egde
    for i in 0..3 {
        let opp_h = tmesh.opposite(h);
        if tmesh.face(opp_h) == tmesh.face(g) {
            // there is an intersection if the four points are coplanar and the triangles overlap
            if coplanar(&pt(hv[i]), &pt(hv[(i + 1) % 3]), &pt(hv[(i + 2) % 3]), &pt(tmesh.target(tmesh.next(opp_h))))
                && coplanar_orientation_3_4(&pt(hv[(i + 2) % 3]), &pt(hv[i]), &pt(hv[(i + 1) % 3]), &pt(tmesh.target(tmesh.next(opp_h)))) == POSITIVE
            {
                return true;
            } else {
                // there is a shared edge but no intersection
                return false;
            }
        }

        h = tmesh.next(h);
    }

    // check for shared vertex --> maybe intersection, maybe not
    let mut shared: Option<(usize, usize)> = None;
    'outer: for i in 0..3 {
        for j in 0..3 {
            if hv[i] == gv[j] {
                shared = Some((i, j));
                break 'outer;
            }
        }
    }

    if let Some((i, j)) = shared {
        // found shared vertex:
        // geometric check if the opposite segments intersect the triangles
        let t1: [Point_3; 3] = [pt(hv[0]), pt(hv[1]), pt(hv[2])];
        let t2: [Point_3; 3] = [pt(gv[0]), pt(gv[1]), pt(gv[2])];

        let s1: [Point_3; 2] = [pt(hv[(i + 1) % 3]), pt(hv[(i + 2) % 3])];
        let s2: [Point_3; 2] = [pt(gv[(j + 1) % 3]), pt(gv[(j + 2) % 3])];

        if segment_3_triangle_3_do_intersect::do_intersect(&t1, &s2) {
            return true;
        } else if segment_3_triangle_3_do_intersect::do_intersect(&t2, &s1) {
            return true;
        }

        return false;
    }

    // check for geometric intersection
    let th: [Point_3; 3] = [pt(hv[0]), pt(hv[1]), pt(hv[2])];
    let tg: [Point_3; 3] = [pt(gv[0]), pt(gv[1]), pt(gv[2])];
    if triangle_3_triangle_3_do_intersect::do_intersect(&th, &tg) {
        return true;
    }

    false
}

/// `Box_with_info_d<double, 3, face_descriptor>` built from `p.bbox() + q.bbox() + r.bbox()`
/// (self_intersections.h:300): the low and high corner and the face
struct Box {
    lo: [f64; 3],
    hi: [f64; 3],
    info: SM_Face_index,
}

/// self_intersections.h:236-...-420 `self_intersections_impl(face_range, tmesh, out, throw_on_SI =
/// true, np)` as `does_self_intersect` runs it: true at the first degenerate face or intersecting
/// pair (where C++ throws `Throw_at_output_exception`)
fn self_intersections_impl_throw(face_range: &[SM_Face_index], tmesh: &Surface_mesh) -> bool {
    let mut boxes: Vec<Box> = Vec::with_capacity(face_range.len());

    for &f in face_range {
        let h = tmesh.halfedge(f);
        let p = tmesh.point(tmesh.target(h));
        let q = tmesh.point(tmesh.target(tmesh.next(h)));
        let r = tmesh.point(tmesh.target(tmesh.prev(h)));

        if collinear_3(&p, &q, &r) {
            // throw_on_SI
            return true;
        } else {
            let mut lo = p;
            let mut hi = p;
            for x in [q, r] {
                for d in 0..3 {
                    lo[d] = lo[d].min(x[d]);
                    hi[d] = hi[d].max(x[d]);
                }
            }
            boxes.push(Box { lo, hi, info: f });
        }
    }

    // box_self_intersection_d<Sequential_tag>(boxes, throwing_filter, cutoff): see the FIDELITY-NOTE
    // of the file
    let mut order: Vec<usize> = (0..boxes.len()).collect();
    order.sort_by(|&a, &b| boxes[a].lo[0].partial_cmp(&boxes[b].lo[0]).unwrap().then(a.cmp(&b)));
    for (k, &i) in order.iter().enumerate() {
        let bi = &boxes[i];
        for &j in &order[k + 1..] {
            let bj = &boxes[j];
            if bj.lo[0] > bi.hi[0] {
                break;
            }
            if bj.lo[1] <= bi.hi[1] && bi.lo[1] <= bj.hi[1] && bj.lo[2] <= bi.hi[2] && bi.lo[2] <= bj.hi[2] {
                // Strict_intersect_faces::operator() (self_intersections.h:221-231)
                let h = tmesh.halfedge(bi.info);
                let g = tmesh.halfedge(bj.info);
                if do_faces_intersect(h, g, tmesh) {
                    return true;
                }
            }
        }
    }
    false
}

/// self_intersections.h:597-626 `does_self_intersect(face_range, tmesh, np)`
pub fn does_self_intersect_range(face_range: &[SM_Face_index], tmesh: &Surface_mesh) -> bool {
    self_intersections_impl_throw(face_range, tmesh)
}

/// self_intersections.h:671-675 `does_self_intersect(tmesh)`: `does_self_intersect(faces(tmesh),
/// tmesh, all_default())`
pub fn does_self_intersect(tmesh: &Surface_mesh) -> bool {
    let faces: Vec<SM_Face_index> = tmesh.faces().collect();
    does_self_intersect_range(&faces, tmesh)
}
