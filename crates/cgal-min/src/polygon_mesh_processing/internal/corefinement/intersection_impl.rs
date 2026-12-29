//! CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_impl.h (CGAL 5.4): `class
//! Intersection_of_triangle_meshes` for two meshes (not the autorefinement), with empty
//! `Non_manifold_feature_map`s, as `corefine_and_compute_*` with the default named parameters run it
//! (corefinement.h 404-406: `functor(Emptyset_iterator(), throw_on_self_intersection, true)`): the
//! face-box / edge-box filter, the nodes of the coplanar faces, the nodes of edges crossing faces,
//! the removal of duplicated intersection edges, and the graph walk that reports the polylines to the
//! visitor. The non-manifold branches (a non-empty feature map) are not ported: no libslic3r call
//! passes one.
//!
//! Meshes are named by their index: 0 is the functor's first mesh (`nodes.tm1`), 1 the second. The
//! C++ compares the meshes' addresses (`&tm1 < &tm2`) to pick containers and to order face pairs;
//! the caller says which address is smaller (`tm1_lt_tm2`).
//!
//! FIDELITY-NOTE: the face boxes and the edge boxes of `filter_intersections` live in two
//! `std::vector<Box>` and `ID_FROM_BOX_ADDRESS` breaks ties between a face box and an edge box by
//! their heap addresses, i.e. by which vector the allocator placed lower. That decides the order of
//! the callbacks, hence the order of insertion into the Boost tables and the node numbering. The
//! port takes it per filter call (`face_boxes_below_edge_boxes`); the allocator's choice itself is
//! not reproducible. `f_to_node` (a `boost::unordered_map<Face_pair, Node_id_set>` in C++) is a
//! `BTreeMap` here: its order only decides which of two equal intersection edges
//! `remove_duplicated_intersecting_edges` keeps, and the graph built from it (sorted neighbour
//! sets, one edge either way) and every visitor call do not depend on it.

use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet};
use std::ops::ControlFlow;

use super::intersect_triangle_and_segment_3::{intersection_type, Result as Inter_type};
use super::intersection_callbacks::{Callback_with_self_intersection_report, Collect_face_bbox_per_edge_bbox_with_coplanar_handling, Coplanar_face_set, Edge_to_faces};
use super::intersection_nodes::Intersection_nodes;
use super::intersection_of_coplanar_triangles_3::{intersection_coplanar_faces, List};
use super::intersection_type::Coplanar_intersection;
use super::intersection_type::Intersection_type::{self, COPLANAR_TRIANGLES, EMPTY, ON_EDGE, ON_FACE, ON_VERTEX};
use crate::box_intersection_d::box_d::{bbox_3_plus, point_3_bbox, Box_with_info_d};
use crate::box_intersection_d::{box_intersection_d, Boxes_by_index, Setting, Topology};
use crate::surface_mesh::{SM_Edge_index, SM_Face_index, SM_Halfedge_index, Surface_mesh};

/// `Self_intersection_exception` (intersection_impl.h 43-52)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Self_intersection_exception;

/// intersection_impl.h:230-325 `filter_intersections(tm_f, tm_e, vpm_f, vpm_e,
/// non_manifold_feature_map, throw_on_self_intersection, tm_f_faces, tm_e_faces, run_check)` for an
/// empty non-manifold map: `edge_to_faces` is the map C++ picks by `&tm_e < &tm_f`
/// (`stm_edge_to_ltm_faces` or `ltm_edge_to_stm_faces`), and `tm_e_lt_tm_f` is that address
/// comparison. `face_boxes_below_edge_boxes`: whether the face boxes' vector lies below the edge
/// boxes' in memory (the ids of `ID_FROM_BOX_ADDRESS`, see the module's FIDELITY-NOTE).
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
    face_boxes_below_edge_boxes: bool,
) -> Result<(), Self_intersection_exception> {
    let mut boxes: Vec<Box_with_info_d<SM_Halfedge_index, 3>> = Vec::new();
    let mut face_boxes_ptr: Vec<usize> = Vec::new();
    let mut edge_boxes_ptr: Vec<usize> = Vec::new();
    let (nf, ne) = (tm_f.faces().count(), tm_e.edges().count());
    let (face_id0, edge_id0) = if face_boxes_below_edge_boxes { (0, nf) } else { (ne, 0) };

    for fd in tm_f.faces() {
        let h = tm_f.halfedge_f(fd);
        let bb = bbox_3_plus(&bbox_3_plus(&point_3_bbox(&tm_f.point(tm_f.source(h))), &point_3_bbox(&tm_f.point(tm_f.target(h)))), &point_3_bbox(&tm_f.point(tm_f.target(tm_f.next(h)))));
        let id = face_id0 + face_boxes_ptr.len();
        face_boxes_ptr.push(boxes.len());
        boxes.push(Box_with_info_d::new(bb, h, id));
    }

    // general manifold case
    for ed in tm_e.edges() {
        let h = tm_e.halfedge_e(ed);
        let bb = bbox_3_plus(&point_3_bbox(&tm_e.point(tm_e.source(h))), &point_3_bbox(&tm_e.point(tm_e.target(h))));
        let id = edge_id0 + edge_boxes_ptr.len();
        edge_boxes_ptr.push(boxes.len());
        boxes.push(Box_with_info_d::new(bb, h, id));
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

/// intersection_impl.h:124-180 `struct Node_id_set`
#[derive(Debug, Clone, Default)]
pub struct Node_id_set {
    pub first: usize,
    pub second: usize,
    pub size_: usize,
    pub coplanar_segments: Vec<[usize; 2]>,
}

impl Node_id_set {
    /// intersection_impl.h:137-141 `insert(i, j)`: a segment of a coplanar intersection
    pub fn insert_segment(&mut self, mut i: usize, mut j: usize) {
        if j < i {
            std::mem::swap(&mut i, &mut j);
        }
        self.coplanar_segments.push([i, j]);
    }

    /// intersection_impl.h:143-161 `insert(v)`
    pub fn insert(&mut self, v: usize) {
        if self.size_ == 0 {
            self.first = v;
            self.size_ += 1;
        } else if self.size_ == 1 && v != self.first {
            if v < self.first {
                self.second = self.first;
                self.first = v;
            } else {
                self.second = v;
            }
            self.size_ += 1;
        } else {
            debug_assert!((self.size_ == 2 && (v == self.first || v == self.second)) || v == self.first);
        }
    }

    /// intersection_impl.h:163-166 `size()`
    pub fn size(&self) -> usize {
        self.size_
    }

    /// intersection_impl.h:168-172 `operator[](i)`
    pub fn get(&self, i: usize) -> usize {
        if i == 0 {
            self.first
        } else {
            self.second
        }
    }

    /// intersection_impl.h:174-180 `get_segments(ids)`
    pub fn get_segments(&self, ids: &mut Vec<[usize; 2]>) {
        ids.reserve(if self.size_ == 2 { 1 } else { 0 } + self.coplanar_segments.len());
        if self.size_ == 2 {
            ids.push([self.first, self.second]);
        }
        ids.extend_from_slice(&self.coplanar_segments);
    }
}

/// intersection_impl.h:1070-1094 `struct Graph_node`: the neighbours a
/// `boost::container::flat_set<Node_id>` (sorted)
#[derive(Debug, Clone, Default)]
pub struct Graph_node {
    pub neighbors: BTreeSet<usize>,
    pub degree: u32,
}

impl Graph_node {
    /// 1076-1080 `insert(i)`
    pub fn insert(&mut self, i: usize) {
        self.degree += 1;
        debug_assert!(!self.neighbors.contains(&i));
        self.neighbors.insert(i);
    }
    /// 1082-1085 `erase(i)`
    pub fn erase(&mut self, i: usize) {
        debug_assert!(self.neighbors.contains(&i));
        self.neighbors.remove(&i);
    }
    /// 1086 `make_terminal()`
    pub fn make_terminal(&mut self) {
        if self.degree == 2 {
            self.degree = 45;
        }
    }
    /// 1087 `is_terminal()`
    pub fn is_terminal(&self) -> bool {
        self.degree != 2
    }
    /// 1088 `empty()`
    pub fn empty(&self) -> bool {
        self.neighbors.is_empty()
    }
    /// 1089 `top()`
    pub fn top(&self) -> usize {
        *self.neighbors.iter().next().expect("a neighbour")
    }
    /// 1090-1093 `pop()`
    pub fn pop(&mut self) {
        let t = self.top();
        self.neighbors.remove(&t);
    }
}

/// The node visitor `Intersection_of_triangle_meshes` calls (`Default_surface_intersection_visitor`,
/// intersection_impl.h 87-122, gives every member an empty body). Meshes are named by index (0 =
/// the functor's first mesh); `tms` are the two meshes (the C++ passes the meshes by reference).
pub trait Node_visitor {
    /// `new_node_added(node_id, type, h_1, h_2, tm_of_h_1, tm_of_h_2, is_target_coplanar,
    /// is_source_coplanar)`
    #[allow(clippy::too_many_arguments)]
    fn new_node_added(&mut self, _tms: [&Surface_mesh; 2], _node_id: usize, _type: Intersection_type, _h_1: SM_Halfedge_index, _h_2: SM_Halfedge_index, _tm_of_h_1: usize, _tm_of_h_2: usize, _is_target_coplanar: bool, _is_source_coplanar: bool) {}
    fn annotate_graph(&mut self, _tms: [&Surface_mesh; 2], _graph: &mut Vec<Graph_node>) {}
    fn set_number_of_intersection_points_from_coplanar_faces(&mut self, _n: usize) {}
    fn start_new_polyline(&mut self, _i: usize, _j: usize) {}
    fn add_node_to_polyline(&mut self, _j: usize) {}
    fn input_have_coplanar_faces(&mut self) {}
    fn finalize(&mut self, _nodes: &mut Intersection_nodes, _tm1: &Surface_mesh, _tm2: &Surface_mesh) {}
}

/// A `Face_set*` of the C++: the set of `edge` in one of the two edge-to-faces maps (0 =
/// `stm_edge_to_ltm_faces`, 1 = `ltm_edge_to_stm_faces`), or `nullptr`
type Fset = Option<(usize, SM_Edge_index)>;

/// intersection_impl.h:186-1754 `class Intersection_of_triangle_meshes<TriangleMesh,
/// VertexPointMap1, VertexPointMap2, Node_visitor>` (two meshes, empty non-manifold maps)
pub struct Intersection_of_triangle_meshes<'a, V: Node_visitor> {
    tm: [&'a Surface_mesh; 2],
    tm1_lt_tm2: bool,
    /// `[stm_edge_to_ltm_faces, ltm_edge_to_stm_faces]`
    edge_to_faces: [Edge_to_faces; 2],
    pub coplanar_faces: Coplanar_face_set,
    pub nodes: Intersection_nodes,
    pub visitor: V,
    pub f_to_node: BTreeMap<(SM_Face_index, SM_Face_index), Node_id_set>,
    extra_terminal_nodes: Vec<usize>,
    /// per `filter_intersections` call (tm1's faces against tm2's edges, then the other way): the
    /// address order of the box vectors (module FIDELITY-NOTE)
    pub face_boxes_below_edge_boxes: [bool; 2],
}

impl<'a, V: Node_visitor> Intersection_of_triangle_meshes<'a, V> {
    /// intersection_impl.h:1574-1585 the constructor for two meshes
    pub fn new(tm1: &'a Surface_mesh, tm2: &'a Surface_mesh, tm1_lt_tm2: bool, visitor: V) -> Self {
        Intersection_of_triangle_meshes {
            tm: [tm1, tm2],
            tm1_lt_tm2,
            edge_to_faces: [Edge_to_faces::new(), Edge_to_faces::new()],
            coplanar_faces: Coplanar_face_set::new(),
            nodes: Intersection_nodes::new(false),
            visitor,
            f_to_node: BTreeMap::new(),
            extra_terminal_nodes: Vec::new(),
            face_boxes_below_edge_boxes: [true, true],
        }
    }

    /// `&tm[a] < &tm[b]`
    fn lt(&self, a: usize, b: usize) -> bool {
        a != b && ((a == 0) == self.tm1_lt_tm2)
    }

    /// `&tm[a] <= &tm[b]`
    fn le(&self, a: usize, b: usize) -> bool {
        a == b || self.lt(a, b)
    }

    /// the map `&tm_e < &tm_f ? stm_edge_to_ltm_faces : ltm_edge_to_stm_faces` (an index)
    fn edge_map(&self, e: usize, f: usize) -> usize {
        if self.lt(e, f) {
            0
        } else {
            1
        }
    }

    fn fset_erase(&mut self, fset: Fset, f: SM_Face_index) {
        if let Some((m, e)) = fset {
            if let Some(s) = self.edge_to_faces[m].get_mut(&e) {
                s.erase(&f);
            }
        }
    }

    /// `tm1_edge_to_tm2_faces.find(e)` as a `Face_set*`
    fn find_fset(&self, m: usize, e: SM_Edge_index) -> Fset {
        if self.edge_to_faces[m].contains_key(&e) {
            Some((m, e))
        } else {
            None
        }
    }

    /// intersection_impl.h:377-458 `get_or_create_node(ipt, current_node, coplanar_node_map,
    /// nm_features_map_1, nm_features_map_2, tm1, tm2)` with empty feature maps
    fn get_or_create_node(&mut self, ipt: &Coplanar_intersection, current_node: &mut usize, coplanar_node_map: &mut BTreeMap<(u8, u8, u32, u32), usize>, a: usize, b: usize) -> (usize, bool) {
        let (tm1, tm2) = (self.tm[a], self.tm[b]);
        let h1 = match ipt.type_1 {
            ON_VERTEX => tm1.halfedge_v(tm1.target(ipt.info_1)),
            ON_EDGE => {
                let h = ipt.info_1;
                let o = tm1.opposite(h);
                if o.idx() > h.idx() {
                    o
                } else {
                    h
                }
            }
            ON_FACE => tm1.halfedge_f(tm1.face(ipt.info_1)),
            _ => panic!("Should not get there!"),
        };
        let h2 = match ipt.type_2 {
            ON_VERTEX => tm2.halfedge_v(tm2.target(ipt.info_2)),
            ON_EDGE => {
                let h = ipt.info_2;
                let o = tm2.opposite(h);
                if o.idx() > h.idx() {
                    o
                } else {
                    h
                }
            }
            ON_FACE => tm2.halfedge_f(tm2.face(ipt.info_2)),
            _ => panic!("Should not get there!"),
        };

        let mut key = (ipt.type_1 as u8, ipt.type_2 as u8, h1.idx(), h2.idx());
        if a == b && h2.idx() < h1.idx() {
            key = (ipt.type_2 as u8, ipt.type_1 as u8, h2.idx(), h1.idx());
        }

        match coplanar_node_map.entry(key) {
            Entry::Vacant(v) => {
                //insert a new node
                v.insert(current_node.wrapping_add(1));
                self.nodes.add_new_node_exact(ipt.point.clone());
                *current_node = current_node.wrapping_add(1);
                (*current_node, true)
            }
            Entry::Occupied(o) => (*o.get(), false),
        }
    }

    /// intersection_impl.h:460-493 `add_intersection_point_to_face_and_all_edge_incident_faces(f_1,
    /// h_2, tm1, tm2, node_id)`: `f_1` of mesh `a`, `h_2` of mesh `b`
    fn add_intersection_point_to_face_and_all_edge_incident_faces(&mut self, f_1: SM_Face_index, h_2: SM_Halfedge_index, a: usize, b: usize, node_id: usize) {
        let tm2 = self.tm[b];
        for h_2 in [h_2, tm2.opposite(h_2)] {
            if !tm2.is_border_h(h_2) {
                let f_2 = tm2.face(h_2);
                if a != b || f_1 != f_2 {
                    let face_pair = if a == b {
                        if f_1 < f_2 {
                            (f_1, f_2)
                        } else {
                            (f_2, f_1)
                        }
                    } else if self.lt(a, b) {
                        (f_1, f_2)
                    } else {
                        (f_2, f_1)
                    };
                    if !self.coplanar_faces.contains(&face_pair) {
                        self.f_to_node.entry(face_pair).or_default().insert(node_id);
                    }
                }
            }
        }
    }

    /// intersection_impl.h:495-543 `cip_handle_case_edge(node_id, fset, e_1, edge_intersected, tm1,
    /// tm2)`: `e_1` of mesh `a`, `edge_intersected` of mesh `b`
    fn cip_handle_case_edge(&mut self, node_id: usize, fset: Fset, mut e_1: SM_Halfedge_index, mut edge_intersected: SM_Halfedge_index, a: usize, b: usize) {
        let (tm1, tm2) = (self.tm[a], self.tm[b]);
        //associate the intersection point to all faces incident to the intersected edge using edge
        if !tm2.is_border_h(edge_intersected) {
            let f_2 = tm2.face(edge_intersected);
            self.add_intersection_point_to_face_and_all_edge_incident_faces(f_2, e_1, b, a, node_id);
            self.fset_erase(fset, f_2);
        }
        edge_intersected = tm2.opposite(edge_intersected);
        if !tm2.is_border_h(edge_intersected) {
            let f_2 = tm2.face(edge_intersected);
            self.add_intersection_point_to_face_and_all_edge_incident_faces(f_2, e_1, b, a, node_id);
            self.fset_erase(fset, f_2);
        }

        //associate the intersection point to all faces incident to edge using the intersected edge
        //at least one pair of faces is already handle above
        let m2 = if self.lt(a, b) { 1 } else { 0 };
        let Some(fset_bis) = self.edge_to_faces[m2].get_mut(&tm2.edge(edge_intersected)) else { return };

        if !tm1.is_border_h(e_1) {
            fset_bis.erase(&tm1.face(e_1));
        }
        e_1 = tm1.opposite(e_1);
        if !tm1.is_border_h(e_1) {
            fset_bis.erase(&tm1.face(e_1));
        }
    }

    /// intersection_impl.h:545-557 `cip_handle_case_vertex(node_id, fset, edge, vertex_intersected,
    /// tm1, tm2)`
    fn cip_handle_case_vertex(&mut self, node_id: usize, fset: Fset, edge: SM_Halfedge_index, vertex_intersected: SM_Halfedge_index, a: usize, b: usize) {
        for h_2 in self.tm[b].halfedges_around_target(vertex_intersected) {
            self.cip_handle_case_edge(node_id, fset, edge, h_2, a, b);
        }
    }

    /// intersection_impl.h:559-591 `handle_coplanar_case_VERTEX_FACE(v_1, f_2, tm1, tm2,
    /// nm_features_map_1, node_id, is_new_node)`
    fn handle_coplanar_case_vertex_face(&mut self, v_1: SM_Halfedge_index, f_2: SM_Halfedge_index, a: usize, b: usize, node_id: usize, is_new_node: bool) {
        if is_new_node {
            self.visitor.new_node_added(self.tm, node_id, ON_FACE, v_1, f_2, a, b, true, false);
        }
        let m = if self.le(a, b) { 0 } else { 1 };
        let (tm1, tm2) = (self.tm[a], self.tm[b]);
        for h_1 in tm1.halfedges_around_target(tm1.halfedge_v(tm1.target(v_1))) {
            self.add_intersection_point_to_face_and_all_edge_incident_faces(tm2.face(f_2), h_1, b, a, node_id);
            if let Some(s) = self.edge_to_faces[m].get_mut(&tm1.edge(h_1)) {
                s.erase(&tm2.face(f_2));
            }
        }
    }

    /// intersection_impl.h:593-638 `handle_coplanar_case_VERTEX_EDGE(v_1, h_2, tm1, tm2,
    /// nm_features_map_1, nm_features_map_2, node_id, is_new_node)`
    fn handle_coplanar_case_vertex_edge(&mut self, v_1: SM_Halfedge_index, h_2: SM_Halfedge_index, a: usize, b: usize, node_id: usize, is_new_node: bool) {
        if is_new_node {
            self.visitor.new_node_added(self.tm, node_id, ON_VERTEX, h_2, v_1, b, a, false, false);
        }
        let m = if self.le(a, b) { 0 } else { 1 };
        let (tm1, tm2) = (self.tm[a], self.tm[b]);
        let e2 = tm2.edge(h_2);
        for h_1 in tm1.halfedges_around_target(tm1.halfedge_v(tm1.target(v_1))) {
            let fset = self.find_fset(m, tm1.edge(h_1));
            self.cip_handle_case_edge(node_id, fset, h_1, tm2.halfedge_e(e2), a, b);
        }
    }

    /// intersection_impl.h:640-683 `handle_coplanar_case_VERTEX_VERTEX(v_1, v_2, tm1, tm2,
    /// nm_features_map_1, nm_features_map_2, node_id, is_new_node)`
    fn handle_coplanar_case_vertex_vertex(&mut self, v_1: SM_Halfedge_index, v_2: SM_Halfedge_index, a: usize, b: usize, node_id: usize, is_new_node: bool) {
        if is_new_node {
            self.visitor.new_node_added(self.tm, node_id, ON_VERTEX, v_2, v_1, b, a, true, false);
        }
        let m = if self.le(a, b) { 0 } else { 1 };
        let (tm1, tm2) = (self.tm[a], self.tm[b]);
        for h_1 in tm1.halfedges_around_target(tm1.halfedge_v(tm1.target(v_1))) {
            let fset = self.find_fset(m, tm1.edge(h_1));
            self.cip_handle_case_vertex(node_id, fset, h_1, tm2.halfedge_v(tm2.target(v_2)), a, b);
        }
    }

    /// intersection_impl.h:685-811 `compute_intersection_of_coplanar_faces(current_node, tm1, tm2,
    /// vpm1, vpm2, nm_features_map_1, nm_features_map_2)`
    fn compute_intersection_of_coplanar_faces(&mut self, current_node: &mut usize, a: usize, b: usize) {
        debug_assert!(self.lt(a, b) || a == b);
        let mut coplanar_node_map: BTreeMap<(u8, u8, u32, u32), usize> = BTreeMap::new();
        let pairs: Vec<(SM_Face_index, SM_Face_index)> = self.coplanar_faces.iter().copied().collect();
        for face_pair in pairs {
            let (f1, f2) = face_pair;
            let (tm1, tm2) = (self.tm[a], self.tm[b]);
            let mut inter_pts = List::default();
            // compute the intersection points between the two coplanar faces
            intersection_coplanar_faces(f1, f2, tm1, tm2, &mut inter_pts);
            let inter_pts = inter_pts.to_vec();
            let nb_pts = inter_pts.len();
            let mut cpln_nodes: Vec<usize> = Vec::with_capacity(nb_pts);

            for ipt in &inter_pts {
                let (node_id, is_new_node) = self.get_or_create_node(ipt, current_node, &mut coplanar_node_map, a, b);
                cpln_nodes.push(node_id);

                match ipt.type_1 {
                    ON_VERTEX => match ipt.type_2 {
                        ON_VERTEX => self.handle_coplanar_case_vertex_vertex(ipt.info_1, ipt.info_2, a, b, node_id, is_new_node),
                        ON_EDGE => self.handle_coplanar_case_vertex_edge(ipt.info_1, ipt.info_2, a, b, node_id, is_new_node),
                        ON_FACE => self.handle_coplanar_case_vertex_face(ipt.info_1, ipt.info_2, a, b, node_id, is_new_node),
                        _ => panic!("Should not get there!"),
                    },
                    ON_EDGE => match ipt.type_2 {
                        ON_VERTEX => self.handle_coplanar_case_vertex_edge(ipt.info_2, ipt.info_1, b, a, node_id, is_new_node),
                        ON_EDGE => {
                            let e1 = tm1.edge(ipt.info_1);
                            let e2 = tm2.edge(ipt.info_2);
                            if is_new_node {
                                self.visitor.new_node_added(self.tm, node_id, ON_EDGE, tm1.halfedge_e(e1), tm2.halfedge_e(e2), a, b, false, false);
                            }
                            let fset = self.find_fset(0, e1);
                            self.cip_handle_case_edge(node_id, fset, tm1.halfedge_e(e1), tm2.halfedge_e(e2), a, b);
                        }
                        _ => panic!("Should not get there!"),
                    },
                    ON_FACE => {
                        debug_assert!(ipt.type_2 == ON_VERTEX);
                        self.handle_coplanar_case_vertex_face(ipt.info_2, ipt.info_1, b, a, node_id, is_new_node);
                    }
                    _ => panic!("Should not get there!"),
                }
            }

            match nb_pts {
                0 => {}
                1 => {
                    self.f_to_node.entry(face_pair).or_default().insert(cpln_nodes[0]); // TODO: really?
                }
                _ => {
                    let node_id_set = self.f_to_node.entry(face_pair).or_default();
                    let stop = if nb_pts < 3 { nb_pts - 1 } else { nb_pts };
                    for k in 0..stop {
                        node_id_set.insert_segment(cpln_nodes[k], cpln_nodes[(k + 1) % nb_pts]);
                    }
                }
            }
        }
    }

    /// intersection_impl.h:813-832 `add_new_node(h_1, f_2, tm1, tm2, vpm1, vpm2, inter_res)`
    fn add_new_node(&mut self, h_1: SM_Halfedge_index, f_2: SM_Face_index, a: usize, b: usize, inter_res: &Inter_type) {
        let (tm1, tm2) = (self.tm[a], self.tm[b]);
        if inter_res.3 {
            // is edge target in triangle plane
            self.nodes.add_new_node_input(&tm1.point(tm1.target(h_1)));
        } else if inter_res.2 {
            // is edge source in triangle plane
            self.nodes.add_new_node_input(&tm1.point(tm1.source(h_1)));
        } else {
            self.nodes.add_new_node(h_1, f_2, tm1, tm2);
        }
    }

    /// intersection_impl.h:834-1066 `compute_intersection_points(tm1_edge_to_tm2_faces, tm1, tm2,
    /// vpm1, vpm2, nm_features_map_1, nm_features_map_2, current_node)` with empty feature maps: `m`
    /// names the map, `a` / `b` the meshes. The map's entries are never added or removed here
    /// (`find` only), so its order of iteration is taken once.
    fn compute_intersection_points(&mut self, m: usize, a: usize, b: usize, current_node: &mut usize) {
        let (tm1, tm2) = (self.tm[a], self.tm[b]);
        for e_1 in self.edge_to_faces[m].keys_in_order() {
            let h_1 = tm1.halfedge_e(e_1);
            loop {
                let Some(f_2) = self.edge_to_faces[m].get(&e_1).expect("an entry").first() else { break };

                let res = intersection_type(h_1, f_2, tm1, tm2);
                let type_ = res.0;

                //handle degenerate case: one extremity of edge belong to f_2
                let all_edges: Vec<SM_Halfedge_index> = if res.3 {
                    // is edge target in triangle plane
                    tm1.halfedges_around_target(h_1)
                } else if res.2 {
                    // is edge source in triangle plane
                    tm1.halfedges_around_source(h_1)
                } else {
                    vec![h_1]
                };
                debug_assert!(all_edges[0] == h_1 || all_edges[0] == tm1.opposite(h_1));

                match type_ {
                    COPLANAR_TRIANGLES => panic!("COPLANAR_TRIANGLES : this point should never be reached!"),
                    EMPTY => {
                        self.edge_to_faces[m].get_mut(&e_1).expect("an entry").erase_begin();
                    }
                    // Case when the edge pierces the face in its interior.
                    ON_FACE => {
                        debug_assert!(f_2 == tm2.face(res.1));
                        *current_node = current_node.wrapping_add(1);
                        let node_id = *current_node;
                        self.add_new_node(h_1, f_2, a, b, &res);
                        self.visitor.new_node_added(self.tm, node_id, ON_FACE, h_1, tm2.halfedge_f(f_2), a, b, res.3, res.2);
                        for (k, &it_edge) in all_edges.iter().enumerate() {
                            self.add_intersection_point_to_face_and_all_edge_incident_faces(f_2, it_edge, b, a, node_id);
                            //erase face from the list to test intersection with it_edge
                            if k == 0 {
                                self.edge_to_faces[m].get_mut(&e_1).expect("an entry").erase_begin();
                            } else if let Some(s) = self.edge_to_faces[m].get_mut(&tm1.edge(it_edge)) {
                                s.erase(&f_2);
                            }
                        }
                    }
                    // Case when the edge intersect one edge of the face.
                    ON_EDGE => {
                        *current_node = current_node.wrapping_add(1);
                        let node_id = *current_node;
                        self.add_new_node(h_1, f_2, a, b, &res);
                        let h_2 = res.1;
                        self.visitor.new_node_added(self.tm, node_id, ON_EDGE, h_1, h_2, a, b, res.3, res.2);
                        for (k, &it_edge) in all_edges.iter().enumerate() {
                            let fset = if k != 0 { self.find_fset(m, tm1.edge(it_edge)) } else { Some((m, e_1)) };
                            self.cip_handle_case_edge(node_id, fset, it_edge, h_2, a, b);
                        }
                    }
                    ON_VERTEX => {
                        *current_node = current_node.wrapping_add(1);
                        let node_id = *current_node;
                        let h_2 = res.1;
                        self.nodes.add_new_node_input(&tm2.point(tm2.target(h_2))); //we use the original vertex to create the node
                        //before it was ON_FACE but do not remember why, probably a bug...
                        self.visitor.new_node_added(self.tm, node_id, ON_VERTEX, h_1, h_2, a, b, res.3, res.2);
                        for (k, &it_edge) in all_edges.iter().enumerate() {
                            let fset = if k != 0 { self.find_fset(m, tm1.edge(it_edge)) } else { Some((m, e_1)) };
                            self.cip_handle_case_vertex(node_id, fset, it_edge, h_2, a, b);
                        }
                    }
                }
            }
        }
        debug_assert!(self.nodes.size() == current_node.wrapping_add(1));
    }

    /// intersection_impl.h:1377-1498 `construct_polylines(out)`: the polylines go to an
    /// `Emptyset_iterator` in the corefinement; the conversions `nodes[i]` they would hold are made
    /// all the same (they can refine a node's approximation).
    fn construct_polylines(&mut self) {
        let nb_nodes = self.nodes.size();
        let mut graph: Vec<Graph_node> = vec![Graph_node::default(); nb_nodes];
        //counts the number of time each node has been seen
        let mut isolated_point_seen = false;
        for segment in self.f_to_node.values() {
            debug_assert!(segment.size() <= 2);
            if segment.size() == 2 {
                let i = segment.first;
                let j = segment.second;
                graph[i].insert(j);
                graph[j].insert(i);
            } else if segment.size() == 1 {
                isolated_point_seen = true; // NOT TRUE CAN BE END POINT OF POLYLINE FALLING ONTO AN INPUT EDGE
            } else {
                debug_assert!(!segment.coplanar_segments.is_empty());
            }
            for ij in &segment.coplanar_segments {
                graph[ij[0]].insert(ij[1]);
                graph[ij[1]].insert(ij[0]);
            }
        }

        // these nodes are created by pinchements along an edge of the surface.
        // the node ids being the same for the two edges, the degree of the node
        // in the graph is two while it should be 3
        for &id in &self.extra_terminal_nodes {
            graph[id].make_terminal();
        }

        //visitor call
        self.visitor.annotate_graph(self.tm, &mut graph);

        //collect terminal and interior nodes
        let mut terminal_nodes = vec![false; nb_nodes];
        let mut interior_nodes = vec![false; nb_nodes];
        for i in 0..nb_nodes {
            if graph[i].is_terminal() {
                terminal_nodes[i] = true;
            } else {
                interior_nodes[i] = true;
            }
        }

        //handle isolated points
        if isolated_point_seen {
            for i in 0..nb_nodes {
                if graph[i].degree == 0 {
                    let _ = self.nodes.get(i);
                    self.visitor.start_new_polyline(i, i);
                    terminal_nodes[i] = false;
                }
            }
        }

        // `find_first()`: the bits are only reset from here on, so the first set bit only moves up
        let mut first_terminal = 0usize;
        //handle polylines
        loop {
            while first_terminal < nb_nodes && !terminal_nodes[first_terminal] {
                first_terminal += 1;
            }
            if first_terminal == nb_nodes {
                break;
            }
            let mut i = first_terminal;
            let mut j = graph[i].top();
            self.visitor.start_new_polyline(i, j);
            debug_assert!(i != j);
            graph[i].pop();
            if graph[i].empty() {
                terminal_nodes[i] = false;
            }
            let _ = self.nodes.get(i);
            loop {
                debug_assert!(!graph[j].empty());
                graph[j].erase(i);
                i = j;
                let _ = self.nodes.get(i);
                if graph[j].is_terminal() {
                    if graph[j].empty() {
                        terminal_nodes[j] = false;
                    }
                    break;
                } else {
                    j = graph[i].top();
                    self.visitor.add_node_to_polyline(j);
                    graph[i].pop();
                    debug_assert!(graph[i].empty());
                    interior_nodes[i] = false;
                }
            }
        }

        let mut first_interior = 0usize;
        //handle cycles
        loop {
            while first_interior < nb_nodes && !interior_nodes[first_interior] {
                first_interior += 1;
            }
            if first_interior == nb_nodes {
                break;
            }
            let mut i = first_interior;
            let mut j = graph[i].top();
            self.visitor.start_new_polyline(i, j);
            interior_nodes[i] = false;
            let _ = self.nodes.get(i);
            let first = i;
            loop {
                interior_nodes[j] = false;
                graph[j].erase(i);
                i = j;
                let _ = self.nodes.get(i);
                j = graph[i].top();
                self.visitor.add_node_to_polyline(j);
                if j == first {
                    break;
                }
            }
            let _ = self.nodes.get(j); // we duplicate first point for cycles
        }
    }

    /// intersection_impl.h:1500-1530 `remove_duplicated_intersecting_edges()`
    fn remove_duplicated_intersecting_edges(&mut self) {
        let mut already_seen: BTreeSet<[usize; 2]> = BTreeSet::new();
        let mut to_erase: Vec<(SM_Face_index, SM_Face_index)> = Vec::new();
        for (key, nis) in self.f_to_node.iter_mut() {
            if nis.size() == 2 {
                debug_assert!(nis.first < nis.second);
                if !already_seen.insert([nis.first, nis.second]) {
                    nis.size_ = 0;
                }
            }
            nis.coplanar_segments.retain(|a| {
                debug_assert!(a[0] < a[1]);
                already_seen.insert(*a)
            });
            if nis.size() == 0 && nis.coplanar_segments.is_empty() {
                to_erase.push(*key);
            }
        }
        for k in to_erase {
            self.f_to_node.remove(&k);
        }
    }

    /// intersection_impl.h:1612-1686 `operator()(output, throw_on_self_intersection,
    /// build_polylines)` (the polylines go to an `Emptyset_iterator`)
    pub fn run(&mut self, throw_on_self_intersection: bool, build_polylines: bool) -> Result<(), Self_intersection_exception> {
        let (tm1, tm2) = (self.tm[0], self.tm[1]);
        // used only if throw_on_self_intersection == true
        let mut tm1_faces: BTreeSet<SM_Face_index> = BTreeSet::new();
        let mut tm2_faces: BTreeSet<SM_Face_index> = BTreeSet::new();
        {
            let m = self.edge_map(1, 0);
            let lt = self.lt(1, 0);
            let Self { edge_to_faces, coplanar_faces, face_boxes_below_edge_boxes, .. } = self;
            filter_intersections(tm1, tm2, throw_on_self_intersection, &mut tm1_faces, &mut tm2_faces, false, &mut edge_to_faces[m], coplanar_faces, lt, face_boxes_below_edge_boxes[0])?;
        }
        {
            let m = self.edge_map(0, 1);
            let lt = self.lt(0, 1);
            let Self { edge_to_faces, coplanar_faces, face_boxes_below_edge_boxes, .. } = self;
            filter_intersections(tm2, tm1, throw_on_self_intersection, &mut tm2_faces, &mut tm1_faces, true, &mut edge_to_faces[m], coplanar_faces, lt, face_boxes_below_edge_boxes[1])?;
        }

        let mut current_node = usize::MAX;
        //first handle coplanar triangles
        if self.lt(0, 1) {
            self.compute_intersection_of_coplanar_faces(&mut current_node, 0, 1);
        } else {
            self.compute_intersection_of_coplanar_faces(&mut current_node, 1, 0);
        }

        self.visitor.set_number_of_intersection_points_from_coplanar_faces(current_node.wrapping_add(1));
        if !self.coplanar_faces.is_empty() {
            self.visitor.input_have_coplanar_faces();
        }

        //compute intersection points of segments and triangles.
        //build the nodes of the graph and connectivity infos
        let tm1_edge_to_tm2_faces = if self.lt(0, 1) { 0 } else { 1 };
        let tm2_edge_to_tm1_faces = if self.lt(1, 0) { 0 } else { 1 };

        self.compute_intersection_points(tm1_edge_to_tm2_faces, 0, 1, &mut current_node);
        self.compute_intersection_points(tm2_edge_to_tm1_faces, 1, 0, &mut current_node);

        // nodes.check_no_duplicates(): an assertion

        if !build_polylines {
            self.visitor.finalize(&mut self.nodes, tm1, tm2);
            return Ok(());
        }
        //remove duplicated intersecting edges:
        //  In case two faces are incident along an intersection edge coplanar
        //  in a face of another polyhedron (and one extremity inside the face),
        //  the intersection will be reported twice. We kept track
        //  (check_coplanar_edge(s)) of this so that,
        //  we can remove one intersecting edge out of the two
        self.remove_duplicated_intersecting_edges();

        //using the graph approach (at some point we know all
        // connections between intersection points)
        self.construct_polylines();

        self.visitor.finalize(&mut self.nodes, tm1, tm2);
        Ok(())
    }
}
