//! CGAL/Polygon_mesh_processing/self_intersections.h (CGAL 5.4): `PMP::does_self_intersect(tmesh)`,
//! as MeshBoolean.cpp (303, 464) and TextureToColor/ColorUtils.cpp (129, 786) call it, and
//! `PMP::self_intersections(tmesh, out)`, which lists the pairs: a
//! triangle mesh self-intersects when one of its faces is degenerate (its three points collinear)
//! or when two faces whose bounding boxes meet intersect other than in an edge or a vertex they
//! share (`do_faces_intersect`).
//!
//! The pairs of faces whose closed bounding boxes meet come from `box_self_intersection_d`
//! (crate::box_intersection_d, the segment tree with cutoff 2000), in CGAL's order: that order is
//! the order of `self_intersections`' output.

use std::ops::ControlFlow;

use crate::box_intersection_d::box_d::{bbox_3_plus, point_3_bbox, Box_with_info_d};
use crate::box_intersection_d::{box_self_intersection_d, Boxes_by_index, Topology};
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

/// self_intersections.h:192-223, `Strict_intersect_faces::operator()(b, c)`: the pair of faces of
/// two boxes when they intersect other than in a subface they share; `ControlFlow::Break` where the
/// throwing output iterator of `does_self_intersect` throws (self_intersections.h:315-317)
fn strict_intersect_faces(
    b: &Box_with_info_d<SM_Face_index, 3>,
    c: &Box_with_info_d<SM_Face_index, 3>,
    tmesh: &Surface_mesh,
    out: &mut Vec<(SM_Face_index, SM_Face_index)>,
    throw_on_si: bool,
) -> ControlFlow<()> {
    let h = tmesh.halfedge(b.info());
    let g = tmesh.halfedge(c.info());

    if do_faces_intersect(h, g, tmesh) {
        if throw_on_si {
            return ControlFlow::Break(());
        }
        out.push((b.info(), c.info()));
    }
    ControlFlow::Continue(())
}

/// self_intersections.h:225-410 `self_intersections_impl<Sequential_tag>(face_range, tmesh, out,
/// throw_on_SI, np)` with the default named parameters (no `maximum_number`): the degenerate faces
/// as pairs `(f, f)` first, then the pairs of faces whose closed bounding boxes meet
/// (`box_self_intersection_d`, cutoff 2000) and that intersect, in the order the boxes report them.
/// Returns `ControlFlow::Break` where C++ throws `Throw_at_output_exception` (`throw_on_SI`).
fn self_intersections_impl(face_range: &[SM_Face_index], tmesh: &Surface_mesh, out: &mut Vec<(SM_Face_index, SM_Face_index)>, throw_on_si: bool) -> ControlFlow<()> {
    // ID_FROM_BOX_ADDRESS: the boxes live in one vector, so their addresses order as their indices
    let cutoff: isize = 2000;

    // make one box per face
    let mut boxes: Vec<Box_with_info_d<SM_Face_index, 3>> = Vec::with_capacity(face_range.len());

    for &f in face_range {
        let h = tmesh.halfedge(f);
        let p = tmesh.point(tmesh.target(h));
        let q = tmesh.point(tmesh.target(tmesh.next(h)));
        let r = tmesh.point(tmesh.target(tmesh.prev(h)));

        // tiny fixme: if f is degenerate, we might still have a real intersection between f
        // and another face f', but right now we are not creating a box for f and thus not returning those
        if collinear_3(&p, &q, &r) {
            if throw_on_si {
                return ControlFlow::Break(());
            } else {
                out.push((f, f));
            }
        } else {
            let bbox = bbox_3_plus(&bbox_3_plus(&point_3_bbox(&p), &point_3_bbox(&q)), &point_3_bbox(&r));
            let id = boxes.len();
            boxes.push(Box_with_info_d::new(bbox, f, id));
        }
    }

    // generate box pointers
    let mut box_ptr: Vec<usize> = (0..boxes.len()).collect();

    // Sequential version of the code
    // Compute self-intersections filtered out by boxes
    let traits = Boxes_by_index { boxes: &boxes };
    let mut callback = |b: usize, c: usize| strict_intersect_faces(&boxes[b], &boxes[c], tmesh, out, throw_on_si);
    box_self_intersection_d(&mut box_ptr, &mut callback, &traits, cutoff, Topology::CLOSED)
}

/// self_intersections.h:460-472 `self_intersections(face_range, tmesh, out, np)` with the default
/// named parameters: the pairs of `self_intersections_impl` without throwing
pub fn self_intersections_range(face_range: &[SM_Face_index], tmesh: &Surface_mesh) -> Vec<(SM_Face_index, SM_Face_index)> {
    let mut out = Vec::new();
    let _ = self_intersections_impl(face_range, tmesh, &mut out, false);
    out
}

/// self_intersections.h:539-557 `self_intersections(tmesh, out)`: `self_intersections(faces(tmesh),
/// tmesh, out, all_default())`
pub fn self_intersections(tmesh: &Surface_mesh) -> Vec<(SM_Face_index, SM_Face_index)> {
    let faces: Vec<SM_Face_index> = tmesh.faces().collect();
    self_intersections_range(&faces, tmesh)
}

/// self_intersections.h:597-626 `does_self_intersect(face_range, tmesh, np)`
pub fn does_self_intersect_range(face_range: &[SM_Face_index], tmesh: &Surface_mesh) -> bool {
    let mut unused_out = Vec::new();
    self_intersections_impl(face_range, tmesh, &mut unused_out, true).is_break()
}

/// self_intersections.h:671-675 `does_self_intersect(tmesh)`: `does_self_intersect(faces(tmesh),
/// tmesh, all_default())`
pub fn does_self_intersect(tmesh: &Surface_mesh) -> bool {
    let faces: Vec<SM_Face_index> = tmesh.faces().collect();
    does_self_intersect_range(&faces, tmesh)
}
