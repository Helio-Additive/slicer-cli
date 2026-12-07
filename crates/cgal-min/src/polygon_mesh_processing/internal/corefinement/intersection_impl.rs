//! CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_impl.h (CGAL 5.4), what is
//! ported of `class Intersection_of_triangle_meshes`: `filter_intersections` (230-325) in the
//! manifold case (an empty `Non_manifold_feature_map`, as `corefine_and_compute_*` with the
//! default named parameters pass it).
//!
//! FIDELITY-NOTE: the face boxes and the edge boxes live in two vectors with `ID_FROM_BOX_ADDRESS`,
//! so C++ breaks ties between a face box and an edge box by heap address. The ids here are the face
//! boxes' indices, then the edge boxes' after them. Only the order of the callbacks can depend on
//! it (every intersecting pair is reported once either way), and the callbacks fill ordered sets.

use std::collections::BTreeSet;
use std::ops::ControlFlow;

use super::intersection_callbacks::{Callback_with_self_intersection_report, Collect_face_bbox_per_edge_bbox_with_coplanar_handling, Coplanar_face_set, Edge_to_faces};
use crate::box_intersection_d::box_d::{bbox_3_plus, point_3_bbox, Box_with_info_d};
use crate::box_intersection_d::{box_intersection_d, Boxes_by_index, Setting, Topology};
use crate::surface_mesh::{SM_Face_index, SM_Halfedge_index, Surface_mesh};

/// `Self_intersection_exception` (intersection_impl.h 43-52)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Self_intersection_exception;

/// intersection_impl.h:230-325 `filter_intersections(tm_f, tm_e, vpm_f, vpm_e,
/// non_manifold_feature_map, throw_on_self_intersection, tm_f_faces, tm_e_faces, run_check)` for an
/// empty non-manifold map: `edge_to_faces` is the map C++ picks by `&tm_e < &tm_f`
/// (`stm_edge_to_ltm_faces` or `ltm_edge_to_stm_faces`), and `tm_e_lt_tm_f` is that address
/// comparison
#[allow(clippy::too_many_arguments)]
pub fn filter_intersections(
    tm_f: &Surface_mesh,
    tm_e: &Surface_mesh,
    throw_on_self_intersection: bool,
    tm_f_faces: &mut BTreeSet<SM_Face_index>,
    tm_e_faces: &mut BTreeSet<SM_Face_index>,
    run_check: bool,
    edge_to_faces: &mut Edge_to_faces,
    coplanar_faces: &mut Coplanar_face_set,
    tm_e_lt_tm_f: bool,
) -> Result<(), Self_intersection_exception> {
    let mut boxes: Vec<Box_with_info_d<SM_Halfedge_index, 3>> = Vec::new();
    let mut face_boxes_ptr: Vec<usize> = Vec::new();
    let mut edge_boxes_ptr: Vec<usize> = Vec::new();

    for fd in tm_f.faces() {
        let h = tm_f.halfedge_f(fd);
        let bb = bbox_3_plus(&bbox_3_plus(&point_3_bbox(&tm_f.point(tm_f.source(h))), &point_3_bbox(&tm_f.point(tm_f.target(h)))), &point_3_bbox(&tm_f.point(tm_f.target(tm_f.next(h)))));
        let id = boxes.len();
        boxes.push(Box_with_info_d::new(bb, h, id));
        face_boxes_ptr.push(id);
    }

    // general manifold case
    for ed in tm_e.edges() {
        let h = tm_e.halfedge_e(ed);
        let bb = bbox_3_plus(&point_3_bbox(&tm_e.point(tm_e.source(h))), &point_3_bbox(&tm_e.point(tm_e.target(h))));
        let id = boxes.len();
        boxes.push(Box_with_info_d::new(bb, h, id));
        edge_boxes_ptr.push(id);
    }

    // \todo experiments different cutoff values
    let cutoff: isize = 2 * ((face_boxes_ptr.len() + edge_boxes_ptr.len()) as f64).sqrt() as isize;

    let mut callback = Collect_face_bbox_per_edge_bbox_with_coplanar_handling { tm_faces: tm_f, tm_edges: tm_e, edge_to_faces, coplanar_faces, tm_edges_lt_tm_faces: tm_e_lt_tm_f };
    let traits = Boxes_by_index { boxes: &boxes };
    //using pointers in box_intersection_d is about 10% faster
    if throw_on_self_intersection {
        let mut callback_si = Callback_with_self_intersection_report { base: &mut callback, tmf_collected_faces: tm_f_faces, tme_collected_faces: tm_e_faces };
        let mut cb = |f: usize, e: usize| {
            callback_si.call(boxes[f].info(), boxes[e].info());
            ControlFlow::Continue(())
        };
        let _ = box_intersection_d(&mut face_boxes_ptr, &mut edge_boxes_ptr, &mut cb, &traits, cutoff, Topology::CLOSED, Setting::BIPARTITE);
        if run_check && callback_si.self_intersections_found() {
            return Err(Self_intersection_exception);
        }
    } else {
        let mut cb = |f: usize, e: usize| {
            callback.call(boxes[f].info(), boxes[e].info());
            ControlFlow::Continue(())
        };
        let _ = box_intersection_d(&mut face_boxes_ptr, &mut edge_boxes_ptr, &mut cb, &traits, cutoff, Topology::CLOSED, Setting::BIPARTITE);
    }
    Ok(())
}
