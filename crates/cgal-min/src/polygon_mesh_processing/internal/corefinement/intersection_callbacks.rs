//! CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_callbacks.h (CGAL 5.4): the
//! callbacks of the face-box / edge-box filter of the corefinement: which faces of one mesh the
//! edges of the other may cross (`Edge_to_faces`), which faces
//! are coplanar (`Coplanar_face_set`, a `std::set<std::pair<face, face>>`), and the faces involved,
//! for the self-intersection check of `throw_on_self_intersection(true)`.
//!
//! `Edge_to_faces` is Boost's unordered map of unordered sets (intersection_impl.h 196-197), whose
//! order of iteration depends on the order of insertion and so on the order in which
//! `box_intersection_d` reports the pairs; the corefinement numbers its nodes in that order.

use std::collections::BTreeSet;

use crate::boost::unordered::{Boost_unordered_map, Boost_unordered_set};

use crate::exact_predicates_inexact_constructions_kernel::orientation_3;
use crate::polygon_mesh_processing::self_intersections::does_self_intersect_range;
use crate::r#enum::Sign::ZERO;
use crate::surface_mesh::{SM_Edge_index, SM_Face_index, SM_Halfedge_index, Surface_mesh};

/// intersection_impl.h 196 `typedef boost::unordered_set<face_descriptor> Face_set`
pub type Face_set = Boost_unordered_set<SM_Face_index>;
/// intersection_impl.h 197 `typedef boost::unordered_map<edge_descriptor, Face_set> Edge_to_faces`
pub type Edge_to_faces = Boost_unordered_map<SM_Edge_index, Face_set>;
/// `std::set<std::pair<face_descriptor, face_descriptor>>`
pub type Coplanar_face_set = BTreeSet<(SM_Face_index, SM_Face_index)>;

/// intersection_callbacks.h:73-160 `Collect_face_bbox_per_edge_bbox_with_coplanar_handling`
pub struct Collect_face_bbox_per_edge_bbox_with_coplanar_handling<'a> {
    pub tm_faces: &'a Surface_mesh,
    pub tm_edges: &'a Surface_mesh,
    pub edge_to_faces: &'a mut Edge_to_faces,
    pub coplanar_faces: &'a mut Coplanar_face_set,
    /// `&tm_edges < &tm_faces`: C++ compares the meshes' addresses (128, 137) to order the pairs of
    /// `coplanar_faces`; the caller says which comes first
    pub tm_edges_lt_tm_faces: bool,
}

impl<'a> Collect_face_bbox_per_edge_bbox_with_coplanar_handling<'a> {
    /// intersection_callbacks.h:105-150 `operator()(face_box, edge_box)` with the boxes' halfedges
    pub fn call(&mut self, fh: SM_Halfedge_index, mut eh: SM_Halfedge_index) {
        let (tm_faces, tm_edges) = (self.tm_faces, self.tm_edges);
        if tm_edges.is_border_h(eh) {
            eh = tm_edges.opposite(eh);
        }
        let a = tm_faces.point(tm_faces.source(fh));
        let b = tm_faces.point(tm_faces.target(fh));
        let c = tm_faces.point(tm_faces.target(tm_faces.next(fh)));
        let abcp = orientation_3(&a, &b, &c, &tm_edges.point(tm_edges.target(eh)));
        let abcq = orientation_3(&a, &b, &c, &tm_edges.point(tm_edges.source(eh)));
        if abcp == abcq {
            if abcp != ZERO {
                return; //no intersection
            }
            //segment is coplanar with the triangle

            //check if the segment defines a face that is coplanar with the triangle
            if orientation_3(&a, &b, &c, &tm_edges.point(tm_edges.target(tm_edges.next(eh)))) == ZERO {
                self.coplanar_faces.insert(if self.tm_edges_lt_tm_faces { (tm_edges.face(eh), tm_faces.face(fh)) } else { (tm_faces.face(fh), tm_edges.face(eh)) });
            }
            let eh_opp = tm_edges.opposite(eh);
            if !tm_edges.is_border_h(eh_opp) && orientation_3(&a, &b, &c, &tm_edges.point(tm_edges.target(tm_edges.next(eh_opp)))) == ZERO {
                self.coplanar_faces.insert(if self.tm_edges_lt_tm_faces { (tm_edges.face(tm_edges.opposite(eh)), tm_faces.face(fh)) } else { (tm_faces.face(fh), tm_edges.face(tm_edges.opposite(eh))) });
            }
            // in case only the edge is coplanar, the intersections points will be detected using an incident facet
            // (see remark at the beginning of the file)
            return;
        }
        self.edge_to_faces.entry_or_default(tm_edges.edge(eh)).insert(tm_faces.face(fh));
    }
}

/// intersection_callbacks.h:321-363 `Callback_with_self_intersection_report<TriangleMesh, Base>`
pub struct Callback_with_self_intersection_report<'a, 'b> {
    pub base: &'b mut Collect_face_bbox_per_edge_bbox_with_coplanar_handling<'a>,
    pub tmf_collected_faces: &'b mut BTreeSet<SM_Face_index>,
    pub tme_collected_faces: &'b mut BTreeSet<SM_Face_index>,
}

impl<'a, 'b> Callback_with_self_intersection_report<'a, 'b> {
    /// intersection_callbacks.h:340-349 `operator()(fb, eb)`
    pub fn call(&mut self, fh: SM_Halfedge_index, eh: SM_Halfedge_index) {
        let tm_edges = self.base.tm_edges;
        let mut h = eh;
        if !tm_edges.is_border_h(h) {
            self.tme_collected_faces.insert(tm_edges.face(h));
        }
        h = tm_edges.opposite(h);
        if !tm_edges.is_border_h(h) {
            self.tme_collected_faces.insert(tm_edges.face(h));
        }
        self.tmf_collected_faces.insert(self.base.tm_faces.face(fh));
        self.base.call(fh, eh);
    }

    /// intersection_callbacks.h:350-362 `self_intersections_found()`
    pub fn self_intersections_found(&self) -> bool {
        let f: Vec<SM_Face_index> = self.tmf_collected_faces.iter().copied().collect();
        let e: Vec<SM_Face_index> = self.tme_collected_faces.iter().copied().collect();
        does_self_intersect_range(&f, self.base.tm_faces) || does_self_intersect_range(&e, self.base.tm_edges)
    }
}
