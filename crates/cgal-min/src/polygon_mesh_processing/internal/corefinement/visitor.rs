//! CGAL/Polygon_mesh_processing/internal/Corefinement/Visitor.h (CGAL 5.4): what is ported of
//! `Surface_intersection_visitor_for_corefinement` (two meshes, no autorefinement, no non-manifold
//! features; a constant mesh (`do_not_modify`) and the edge marks of `Ecm_bind`, each map a `bool`
//! per edge or `No_mark`): the bookkeeping of the intersection nodes (`new_node_added`,
//! `Graph_node_classifier`, `annotate_graph`, the polyline calls) and `finalize`: the intersection
//! edges between input vertices (step 0), the split of the input edges at their nodes (step 1,
//! `split_halfedges` with `Euler::split_edge`), both as [`Surface_intersection_visitor_for_corefinement::finalize_split`],
//! the triangulation of the intersected faces (step 2, `triangulate_intersected_faces` over a
//! `Constrained_Delaunay_triangulation_2<Projection_traits_3<Epeck>>`) and `nodes.finalize` as
//! [`Surface_intersection_visitor_for_corefinement::finalize_triangulate`]. The output builder's
//! call at the end of `finalize` is a no-op for `No_extra_output_from_corefinement` (what
//! `corefine` passes); `Face_graph_output_builder` (`corefine_and_compute_*`) is OPEN.
//!
//! Meshes are named by index (0 is the functor's first mesh); the C++ keys its per-mesh maps by the
//! meshes' addresses (`std::map<TriangleMesh*, ..>`), so they are walked in address order
//! (`tm1_lt_tm2`). The per-mesh tables keyed by faces, edges and vertices are Boost's unordered
//! maps (Visitor.h 377-386, 832), whose order the corefinement follows.
//!
//! The functor holds the meshes as `const&` and the visitor `const_cast`s them in `finalize`; here
//! `Node_visitor::finalize` does nothing and the caller runs [`Surface_intersection_visitor_for_corefinement::finalize_split`]
//! with the meshes mutable right after `Intersection_of_triangle_meshes::run` returns (the same
//! point of the C++ call sequence: `visitor.finalize` is the functor's last call).

use std::collections::{BTreeMap, BTreeSet};

use super::face_graph_utils::{triangulate_a_face, Corefinement_cdt};
use super::intersection_impl::{Graph_node, Node_visitor};
use super::intersection_nodes::Intersection_nodes;
use super::intersection_type::Intersection_type::{self, ON_EDGE, ON_FACE, ON_VERTEX};
use super::predicates::less_along_a_halfedge;
use crate::boost::graph::euler_operations::split_edge;
use crate::boost::unordered::Boost_unordered_map;
use crate::projection_traits_3::{Projection_traits_3, Vector_3};
use crate::surface_mesh::{SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};
use crate::triangulation_2::Locate_type;
use crate::triangulation_data_structure_2::{ccw, Face_handle, Vertex_handle, NULL_HANDLE};
use libcxx_sort::libcxx_sort;

/// The calls `Surface_intersection_visitor_for_corefinement` makes to its `OutputBuilder`
/// (`No_extra_output_from_corefinement`, Visitor.h 84-103, gives them empty bodies)
pub trait Output_builder {
    fn set_vertex_id(&mut self, _v: SM_Vertex_index, _node_id: usize, _tm: usize) {}
    fn start_new_polyline(&mut self, _i: usize, _j: usize) {}
    fn add_node_to_polyline(&mut self, _i: usize) {}
    fn set_edge_per_polyline(&mut self, _tm: usize, _node_id_pair: (usize, usize), _h: SM_Halfedge_index) {}
}

/// Visitor.h:84-103 `No_extra_output_from_corefinement`
pub struct No_extra_output_from_corefinement;
impl Output_builder for No_extra_output_from_corefinement {}

/// The concept `PMPCorefinementVisitor`: every callback `Corefinement::Default_visitor`
/// (face_graph_utils.h 415-470) defines, each with its empty body; meshes are named by index (0 is
/// the corefinement's first mesh; the copy callbacks name their output mesh by an index the output
/// builder gives)
pub trait User_visitor {
    // face visitor functions
    fn before_subface_creations(&mut self, _f_old: SM_Face_index, _tm: usize) {}
    fn after_subface_creations(&mut self, _tm: usize) {}
    fn before_subface_created(&mut self, _tm: usize) {}
    fn after_subface_created(&mut self, _f_new: SM_Face_index, _tm: usize) {}
    fn before_face_copy(&mut self, _f_old: SM_Face_index, _tm_src: usize, _tm_tgt: usize) {}
    fn after_face_copy(&mut self, _f_old: SM_Face_index, _tm_src: usize, _f_new: SM_Face_index, _tm_tgt: usize) {}
    // edge visitor functions
    fn before_edge_split(&mut self, _h: SM_Halfedge_index, _tm: usize) {}
    fn edge_split(&mut self, _hnew: SM_Halfedge_index, _tm: usize) {}
    fn after_edge_split(&mut self) {}
    /// edges added during split face retriangulation
    fn add_retriangulation_edge(&mut self, _h: SM_Halfedge_index, _tm: usize) {}
    fn before_edge_copy(&mut self, _h_old: SM_Halfedge_index, _tm_src: usize, _tm_tgt: usize) {}
    fn after_edge_copy(&mut self, _h_old: SM_Halfedge_index, _tm_src: usize, _h_new: SM_Halfedge_index, _tm_tgt: usize) {}
    /// called before a patch border edge is duplicated
    fn before_edge_duplicated(&mut self, _h_old: SM_Halfedge_index, _tm: usize) {}
    /// called after a patch border edge is duplicated
    fn after_edge_duplicated(&mut self, _h_old: SM_Halfedge_index, _h_new: SM_Halfedge_index, _tm: usize) {}
    fn intersection_edge_copy(&mut self, _h_old1: SM_Halfedge_index, _tm1: usize, _h_old2: SM_Halfedge_index, _tm2: usize, _h_new: SM_Halfedge_index, _tm_new: usize) {}
    // vertex visitor functions
    fn new_vertex_added(&mut self, _node_id: usize, _vh: SM_Vertex_index, _tm: usize) {}
    #[allow(clippy::too_many_arguments)]
    fn intersection_point_detected(&mut self, _node_id: usize, _sdim: Intersection_type, _principal_edge: SM_Halfedge_index, _additional_edge: SM_Halfedge_index, _tm1: usize, _tm2: usize, _is_target_coplanar: bool, _is_source_coplanar: bool) {}
    fn before_vertex_copy(&mut self, _v_src: SM_Vertex_index, _tm_src: usize, _tm_tgt: usize) {}
    fn after_vertex_copy(&mut self, _v_src: SM_Vertex_index, _tm_src: usize, _v_tgt: SM_Vertex_index, _tm_tgt: usize) {}
    /// `intersection_point_detected(node_id, sdim, principal_edge, additional_edge, tm1, tm2,
    /// is_target_coplanar, is_source_coplanar)` with the two meshes themselves, as C++ passes them
    /// (a visitor such as CutSurface.cpp 1248-1298 reads them); `m1` / `m2` name them. Default:
    /// [`Self::intersection_point_detected`] with the names only.
    #[allow(clippy::too_many_arguments)]
    fn intersection_point_detected_in(&mut self, node_id: usize, sdim: Intersection_type, principal_edge: SM_Halfedge_index, additional_edge: SM_Halfedge_index, _tm1: &Surface_mesh, _tm2: &Surface_mesh, m1: usize, m2: usize, is_target_coplanar: bool, is_source_coplanar: bool) {
        self.intersection_point_detected(node_id, sdim, principal_edge, additional_edge, m1, m2, is_target_coplanar, is_source_coplanar)
    }
    /// `new_vertex_added(node_id, vh, tm)` with the mesh itself; default: [`Self::new_vertex_added`]
    fn new_vertex_added_in(&mut self, node_id: usize, vh: SM_Vertex_index, _tm: &Surface_mesh, m: usize) {
        self.new_vertex_added(node_id, vh, m)
    }
}

/// face_graph_utils.h:416-480 `Corefinement::Default_visitor`
pub struct Default_visitor;
impl User_visitor for Default_visitor {}

/// `boost::graph_traits::is_border_edge(h, tm)`
fn is_border_edge(h: SM_Halfedge_index, tm: &Surface_mesh) -> bool {
    tm.is_border_h(h) || tm.is_border_h(tm.opposite(h))
}

/// Visitor.h:105-241 `Graph_node_classifier<TriangleMesh, false>`: the per-mesh vectors of
/// `m_node_on_vertex_map` / `m_node_on_edge_map` (flat maps keyed by the mesh's address), `None`
/// while the map has no entry for the mesh
#[derive(Default)]
pub struct Graph_node_classifier {
    is_node_on_boundary: Vec<bool>,
    node_on_vertex: [Option<Vec<SM_Vertex_index>>; 2],
    node_on_edge: [Option<Vec<SM_Halfedge_index>>; 2],
    /// `m_tm1_ptr` / `m_tm2_ptr` after `preprocessing`
    tm_first: Option<usize>,
    tm_second: Option<usize>,
}

impl Graph_node_classifier {
    /// Visitor.h:123-171 `is_on_border(node_id1, node_id2, node_on_vertex_ptr, node_on_edge_ptr,
    /// tm_ptr)` for the mesh `m` (`None`: a null `tm_ptr`)
    fn is_on_border(&self, node_id1: usize, node_id2: usize, m: Option<usize>, tms: [&Surface_mesh; 2]) -> bool {
        let Some(m) = m else { return false };
        let tm = tms[m];
        let node_on_vertex = self.node_on_vertex[m].as_ref();
        let node_on_edge = self.node_on_edge[m].as_ref();

        if let Some(nov) = node_on_vertex {
            let v1 = nov[node_id1];
            if v1 != Surface_mesh::null_vertex() {
                let v2 = nov[node_id2];
                if v2 != Surface_mesh::null_vertex() {
                    let h = tm.halfedge_vv(v1, v2);
                    let found = h.is_valid();
                    debug_assert!(found);
                    return found && is_border_edge(h, tm);
                }
                if let Some(noe) = node_on_edge {
                    let h = noe[node_id2];
                    if h != Surface_mesh::null_halfedge() && is_border_edge(h, tm) {
                        return tm.source(h) == v1 || tm.target(h) == v1;
                    }
                    return false;
                }
            }
        }

        if let Some(noe) = node_on_edge {
            let h = noe[node_id1];
            if h != Surface_mesh::null_halfedge() && is_border_edge(h, tm) {
                if let Some(nov) = node_on_vertex {
                    let v2 = nov[node_id2];
                    if v2 != Surface_mesh::null_vertex() {
                        return tm.source(h) == v2 || tm.target(h) == v2;
                    }
                }
                let h_bis = noe[node_id2];
                if h_bis != Surface_mesh::null_halfedge() {
                    return h == h_bis || h == tm.opposite(h_bis);
                }
            }
        }
        false
    }

    /// Visitor.h:173-196 `preprocessing()`: the meshes with an entry, by address
    pub fn preprocessing(&mut self, tm1_lt_tm2: bool) {
        let order = if tm1_lt_tm2 { [0, 1] } else { [1, 0] };
        let mesh_ptrs: Vec<usize> = order.into_iter().filter(|&m| self.node_on_vertex[m].is_some() || self.node_on_edge[m].is_some()).collect();
        if !mesh_ptrs.is_empty() {
            self.tm_first = Some(mesh_ptrs[0]);
            if mesh_ptrs.len() == 2 {
                self.tm_second = Some(mesh_ptrs[1]);
            }
        }
    }

    /// Visitor.h:198-209 `node_on_vertex(node_id, v, tm)`
    pub fn node_on_vertex(&mut self, node_id: usize, v: SM_Vertex_index, m: usize, tm: &Surface_mesh) {
        self.node_on_vertex[m].get_or_insert_with(Vec::new)[node_id] = v;
        //we turn around the hedge and check no halfedge is a border halfedge
        for hc in tm.halfedges_around_target(tm.halfedge_v(v)) {
            if is_border_edge(hc, tm) {
                self.is_node_on_boundary[node_id] = true;
                return;
            }
        }
    }

    /// Visitor.h:211-217 `node_on_edge(node_id, h, tm)`
    pub fn node_on_edge(&mut self, node_id: usize, h: SM_Halfedge_index, m: usize, tm: &Surface_mesh) {
        if is_border_edge(h, tm) {
            self.is_node_on_boundary[node_id] = true;
        }
        self.node_on_edge[m].get_or_insert_with(Vec::new)[node_id] = h;
    }

    /// Visitor.h:219-225 `new_node(node_id, tm)`
    pub fn new_node(&mut self, node_id: usize, m: usize) {
        self.is_node_on_boundary.resize(node_id + 1, false);
        self.node_on_edge[m].get_or_insert_with(Vec::new).resize(node_id + 1, Surface_mesh::null_halfedge());
        self.node_on_vertex[m].get_or_insert_with(Vec::new).resize(node_id + 1, Surface_mesh::null_vertex());
    }

    /// Visitor.h:227-240 `is_terminal(node_id, neighbor_nodes)`
    pub fn is_terminal(&self, node_id: usize, neighbor_nodes: &[usize], tms: [&Surface_mesh; 2]) -> bool {
        if self.is_node_on_boundary[node_id] && neighbor_nodes.len() == 2 {
            let (nn1, nn2) = (neighbor_nodes[0], neighbor_nodes[1]);
            return self.is_on_border(node_id, nn1, self.tm_first, tms) != self.is_on_border(node_id, nn2, self.tm_first, tms)
                || self.is_on_border(node_id, nn1, self.tm_second, tms) != self.is_on_border(node_id, nn2, self.tm_second, tms);
        }
        false
    }
}

/// Visitor.h:760-830 `struct Face_boundary`
#[derive(Debug, Clone)]
pub struct Face_boundary {
    /// the node ids on each halfedge
    pub node_ids_array: [Vec<usize>; 3],
    /// `std::map<halfedge_descriptor, int>`
    pub hedges_ids: BTreeMap<SM_Halfedge_index, i32>,
    /// the three halfedges of the original face
    pub halfedges: [SM_Halfedge_index; 3],
    /// the three vertices of the original face
    pub vertices: [SM_Vertex_index; 3],
}

impl Face_boundary {
    /// Visitor.h:768-782 `Face_boundary(first, tm)`
    pub fn new(first: SM_Halfedge_index, tm: &Surface_mesh) -> Self {
        let h1 = tm.next(first);
        let h2 = tm.next(h1);
        let halfedges = [first, h1, h2];
        let vertices = [tm.source(halfedges[0]), tm.source(halfedges[1]), tm.source(halfedges[2])];
        let mut hedges_ids = BTreeMap::new();
        hedges_ids.insert(halfedges[0], 0);
        hedges_ids.insert(halfedges[1], 1);
        hedges_ids.insert(halfedges[2], 2);
        Face_boundary { node_ids_array: [Vec::new(), Vec::new(), Vec::new()], hedges_ids, halfedges, vertices }
    }

    /// Visitor.h:785-797 `update_original_halfedge(original, new_hedge, tm)`
    pub fn update_original_halfedge(&mut self, original: SM_Halfedge_index, new_hedge: SM_Halfedge_index) {
        let index = self.hedges_ids.remove(&original).expect("an original halfedge");
        debug_assert!(self.halfedges[index as usize] == original);
        self.hedges_ids.insert(new_hedge, index);
        self.halfedges[index as usize] = new_hedge;
    }

    /// Visitor.h:799-805 `copy_node_ids(hedge, begin, end)`
    pub fn copy_node_ids(&mut self, hedge: SM_Halfedge_index, ids: impl Iterator<Item = usize>) {
        let i = *self.hedges_ids.get(&hedge).expect("a halfedge of the face");
        self.node_ids_array[i as usize].extend(ids);
    }
}

/// `std::multimap<Node_id, halfedge_descriptor>` (`Node_to_target_of_hedge_map`): sorted by node
/// id, equal ids in insertion order
#[derive(Debug, Clone, Default)]
pub struct Node_to_target_of_hedge_map {
    pub entries: Vec<(usize, SM_Halfedge_index)>,
}

impl Node_to_target_of_hedge_map {
    /// `insert(make_pair(node_id, h))`: at the upper bound of `node_id`
    pub fn insert(&mut self, node_id: usize, h: SM_Halfedge_index) {
        let pos = self.entries.partition_point(|e| e.0 <= node_id);
        self.entries.insert(pos, (node_id, h));
    }
    /// `find(node_id)`: the first entry of `node_id`
    pub fn find(&self, node_id: usize) -> Option<usize> {
        let pos = self.entries.partition_point(|e| e.0 < node_id);
        (pos < self.entries.len() && self.entries[pos].0 == node_id).then_some(pos)
    }
}

/// Visitor.h:346-1424 `class Surface_intersection_visitor_for_corefinement<TriangleMesh, VPM1, VPM2,
/// OutputBuilder, Ecm_bind<TriangleMesh, No_mark, No_mark>, UserVisitor, false, false>`
pub struct Surface_intersection_visitor_for_corefinement<OB: Output_builder, UV: User_visitor> {
    tm1_lt_tm2: bool,
    pub graph_node_classifier: Graph_node_classifier,
    pub graph_of_constraints: Vec<Vec<usize>>,
    pub is_node_of_degree_one: Vec<bool>,
    /// nb of intersection points between coplanar faces, see fixes XSL_TAG_CPL_VERT
    pub number_coplanar_vertices: usize,
    /// `std::map<TriangleMesh*, On_face_map>`, `On_face_map` = `boost::unordered_map<face, Node_ids>`
    pub on_face: [Option<Boost_unordered_map<SM_Face_index, Vec<usize>>>; 2],
    /// `std::map<TriangleMesh*, On_edge_map>`, `On_edge_map` = `boost::unordered_map<edge, Node_ids>`
    pub on_edge: [Option<Boost_unordered_map<SM_Edge_index, Vec<usize>>>; 2],
    pub mesh_to_vertices_on_inter: [Option<Node_to_target_of_hedge_map>; 2],
    pub mesh_to_node_id_to_vertex: [Option<Vec<SM_Vertex_index>>; 2],
    /// map an input vertex to a node id (input vertex on the intersection)
    pub mesh_to_vertex_to_node_id: [Option<Boost_unordered_map<SM_Vertex_index, usize>>; 2],
    /// `std::map<TriangleMesh*, Face_boundaries>` of `finalize`, kept for the triangulation step
    pub mesh_to_face_boundaries: [Option<Boost_unordered_map<SM_Face_index, Face_boundary>>; 2],
    pub user_visitor: UV,
    pub output_builder: OB,
    pub input_with_coplanar_faces: bool,
    /// Visitor.h:413 `std::map<Node_id, std::set<Node_id>> coplanar_constraints`
    pub coplanar_constraints: BTreeMap<usize, BTreeSet<usize>>,
    /// Visitor.h:423 `const_mesh_ptr`: the mesh (by index) that is not modified (`do_not_modify`)
    pub const_mesh: Option<usize>,
    /// Visitor.h:421 `marks_on_edges` (`Ecm_bind<TriangleMesh, Ecm1, Ecm2>`, Visitor.h 38-82): each
    /// mesh's `edge_is_constrained_map` by edge index, `None` for `No_mark`
    pub marks_on_edges: [Option<Vec<bool>>; 2],
    /// The address ranks of each triangulation's face blocks, in the order the faces are
    /// triangulated (FIDELITY-NOTE in face_graph_utils.rs); a triangulation past the list takes
    /// its blocks at increasing addresses
    pub cdt_face_block_ranks: std::collections::VecDeque<Vec<usize>>,
}

impl<OB: Output_builder, UV: User_visitor> Surface_intersection_visitor_for_corefinement<OB, UV> {
    /// Visitor.h:453-462 the constructor (`const_mesh_ptr` null)
    pub fn new(user_visitor: UV, output_builder: OB, tm1_lt_tm2: bool) -> Self {
        Surface_intersection_visitor_for_corefinement {
            tm1_lt_tm2,
            graph_node_classifier: Graph_node_classifier::default(),
            graph_of_constraints: Vec::new(),
            is_node_of_degree_one: Vec::new(),
            number_coplanar_vertices: 0,
            on_face: [None, None],
            on_edge: [None, None],
            mesh_to_vertices_on_inter: [None, None],
            mesh_to_node_id_to_vertex: [None, None],
            mesh_to_vertex_to_node_id: [None, None],
            mesh_to_face_boundaries: [None, None],
            user_visitor,
            output_builder,
            input_with_coplanar_faces: false,
            coplanar_constraints: BTreeMap::new(),
            const_mesh: None,
            marks_on_edges: [None, None],
            cdt_face_block_ranks: std::collections::VecDeque::new(),
        }
    }

    /// Visitor.h:61-67 / 77-80 `Ecm_bind::call_get(g, e)`: `get(ecm, e)` of the mesh's map (a
    /// property map whose default is false); a `No_mark` map gives false
    fn call_get_mark(&self, m: usize, e: SM_Edge_index) -> bool {
        self.marks_on_edges[m].as_ref().is_some_and(|v| v.get(e.idx() as usize).copied().unwrap_or(false))
    }

    /// Visitor.h:52-60 / 76 `Ecm_bind::call_put(g, e, b)`: `put(ecm, e, b)` of the mesh's map; a
    /// `No_mark` map ignores it
    fn call_put_mark(&mut self, m: usize, e: SM_Edge_index, b: bool) {
        if let Some(v) = self.marks_on_edges[m].as_mut() {
            let i = e.idx() as usize;
            if v.len() <= i {
                v.resize(i + 1, false);
            }
            v[i] = b;
        }
    }

    /// the two meshes in the order of their addresses (`std::map<TriangleMesh*, ..>`)
    fn mesh_order(&self) -> [usize; 2] {
        if self.tm1_lt_tm2 {
            [0, 1]
        } else {
            [1, 0]
        }
    }

    /// Visitor.h:590-595 `check_node_on_boundary_edge_case(node_id, h, tm)`
    fn check_node_on_boundary_edge_case(&mut self, node_id: usize, h: SM_Halfedge_index, m: usize, tm: &Surface_mesh) {
        self.graph_node_classifier.node_on_edge(node_id, h, m, tm);
    }

    /// Visitor.h:597-603 `check_node_on_boundary_vertex_case(node_id, h, tm)`
    fn check_node_on_boundary_vertex_case(&mut self, node_id: usize, h: SM_Halfedge_index, m: usize, tm: &Surface_mesh) {
        self.graph_node_classifier.node_on_vertex(node_id, tm.target(h), m, tm);
    }

    /// Visitor.h:605-614 `all_incident_faces_got_a_node_as_vertex(h, node_id, tm)`
    fn all_incident_faces_got_a_node_as_vertex(&mut self, h: SM_Halfedge_index, node_id: usize, m: usize, tm: &Surface_mesh) {
        self.mesh_to_vertex_to_node_id[m].get_or_insert_with(Boost_unordered_map::new).insert(tm.target(h), node_id);
    }

    /// the vertex of `node_id` in mesh `m`'s `Node_id_to_vertex`, the vector grown as needed
    fn set_node_id_to_vertex(&mut self, m: usize, node_id: usize, v: SM_Vertex_index) {
        let node_id_to_vertex = self.mesh_to_node_id_to_vertex[m].get_or_insert_with(Vec::new);
        if node_id_to_vertex.len() <= node_id {
            node_id_to_vertex.resize(node_id + 1, Surface_mesh::null_vertex());
        }
        node_id_to_vertex[node_id] = v;
    }

    /// Visitor.h:746-758 `sort_vertices_along_hedge(node_ids, hedge, tm, vpm, nodes)`: libc++'s
    /// `std::sort` with `Less_along_a_halfedge`
    fn sort_vertices_along_hedge(node_ids: &mut [usize], hedge: SM_Halfedge_index, tm: &Surface_mesh, nodes: &Intersection_nodes) {
        libcxx_sort(node_ids, |&i, &j| less_along_a_halfedge(hedge, tm, nodes, i, j));
    }

    /// Visitor.h:935-1033 `split_halfedges(it, vpm, nodes, mesh_to_face_boundaries)` for mesh `m`
    fn split_halfedges(&mut self, m: usize, nodes: &Intersection_nodes, tm: &mut Surface_mesh) {
        let mut on_edge_map = self.on_edge[m].take().expect("an on_edge entry");
        let mut on_face_map = self.on_face[m].take().unwrap_or_default();
        let mut face_boundaries = self.mesh_to_face_boundaries[m].take().unwrap_or_default();

        for e in on_edge_map.keys_in_order() {
            //the edge to be split
            let hedge = tm.halfedge_e(e);
            //indices of the nodes to be inserted
            let node_ids = on_edge_map.get_mut(&e).expect("an entry");
            //sort nodes along the egde to allow consecutive splits
            Self::sort_vertices_along_hedge(node_ids, hedge, tm, nodes);
            let node_ids: Vec<usize> = node_ids.clone();

            //save original face and nodes for face of hedge (1)
            if !tm.is_border_h(hedge) {
                let f = tm.face(hedge);
                if !face_boundaries.contains_key(&f) {
                    face_boundaries.insert(f, Face_boundary::new(hedge, tm));
                }
                face_boundaries.get_mut(&f).unwrap().copy_node_ids(hedge, node_ids.iter().copied());
            }

            //save original face and nodes for face of hedge->opposite (2)
            let hedge_opp = tm.opposite(hedge);
            let mut opposite_original_info: Option<SM_Face_index> = None;
            if !tm.is_border_h(hedge_opp) {
                let f = tm.face(hedge_opp);
                if !face_boundaries.contains_key(&f) {
                    face_boundaries.insert(f, Face_boundary::new(hedge_opp, tm));
                }
                face_boundaries.get_mut(&f).unwrap().copy_node_ids(hedge_opp, node_ids.iter().rev().copied());
                opposite_original_info = Some(f);
            }

            debug_assert!(self.mesh_to_node_id_to_vertex[m].is_some());

            //We need an edge incident to the source vertex of hedge. This is the first opposite edge created.
            let mut first = true;
            let mut hedge_incident_to_src = Surface_mesh::null_halfedge();
            let hedge_is_marked = self.call_get_mark(m, tm.edge(hedge));
            //do split the edges
            self.user_visitor.before_edge_split(hedge, m);
            for &node_id in &node_ids {
                let hnew = split_edge(hedge, tm);
                let vnew = tm.target(hnew);
                nodes.call_put(vnew, node_id, tm);
                // register the new vertex in the output builder
                self.output_builder.set_vertex_id(vnew, node_id, m);
                self.mesh_to_node_id_to_vertex[m].as_mut().expect("a Node_id_to_vertex")[node_id] = vnew;
                if first {
                    first = false;
                    hedge_incident_to_src = tm.next(tm.opposite(hedge));
                }

                //update marker tags. If the edge was marked, then the resulting edges in the split must be marked
                if hedge_is_marked {
                    self.call_put_mark(m, tm.edge(hnew), true);
                }
                self.user_visitor.new_vertex_added_in(node_id, tm.target(hnew), &*tm, m);
                self.user_visitor.edge_split(hnew, m);
            }
            self.user_visitor.after_edge_split();

            //save original face and nodes for face of hedge->opposite (2)
            if !tm.is_border_h(hedge_opp) {
                let f = opposite_original_info.expect("the opposite face's boundary");
                face_boundaries.get_mut(&f).unwrap().update_original_halfedge(hedge_opp, hedge_incident_to_src);
            }

            //insert the two incident faces in on_face map so that they will be triangulated.
            if !tm.is_border_h(hedge) {
                on_face_map.entry_or_default(tm.face(hedge));
            }
            if !tm.is_border_h(hedge_opp) {
                on_face_map.entry_or_default(tm.face(hedge_opp));
            }
        }
        self.on_edge[m] = Some(on_edge_map);
        self.on_face[m] = Some(on_face_map);
        self.mesh_to_face_boundaries[m] = Some(face_boundaries);
    }

    /// Visitor.h:1287-1404 `finalize(nodes, tm1, tm2, vpm1, vpm2)`, steps 0 and 1 (what precedes the
    /// triangulation of the intersected faces, which is OPEN): `copy_nodes_ids_for_non_manifold_features`
    /// has nothing to copy (no feature maps), `nodes.all_nodes_created()`, the node-to-vertex
    /// vectors sized `nb_nodes + 3`, the intersection edges joining two input vertices, the splits.
    pub fn finalize_split(&mut self, nodes: &mut Intersection_nodes, tm1: &mut Surface_mesh, tm2: &mut Surface_mesh) {
        nodes.all_nodes_created();

        let nb_nodes = nodes.size();
        // we reserve nb_nodes+3 because we use the last three entries for the
        // face triangulation
        for m in [0, 1] {
            self.mesh_to_node_id_to_vertex[m].get_or_insert_with(Vec::new).resize(nb_nodes + 3, Surface_mesh::null_vertex());
        }

        let tms: [&mut Surface_mesh; 2] = [tm1, tm2];

        //0) For each triangle mesh, collect original vertices that belongs to the intersection.
        //   From the graph of constraints, extract intersection edges that are incident to such vertices. In case
        //   there exists another original vertex adjacent to the first one found, this halfedge must be
        //   marked on the boundary (and possibly update an_edge_per_polyline).
        //   This is done first to avoid halfedges stored to be modified in the steps following.
        for m in self.mesh_order() {
            let Some(nodes_to_hedge) = self.mesh_to_vertices_on_inter[m].clone() else { continue };
            let tm: &Surface_mesh = tms[m];
            // iterate on the vertices that are on the intersection between the input meshes
            for &(node_id_of_first, hedge_of_first) in &nodes_to_hedge.entries {
                // look for neighbors of the current node in the intersection graph
                let neighbors = self.graph_of_constraints[node_id_of_first].clone();
                if !neighbors.is_empty() {
                    // for all neighbors look for input vertices that are also on the intersection
                    for node_id in neighbors {
                        //if already done for the opposite
                        if node_id >= node_id_of_first {
                            continue;
                        }
                        if let Some(two) = nodes_to_hedge.find(node_id) {
                            //a full edge is on intersection
                            //get the corresponding halfedge with vertex corresponding to node_id_of_first
                            let target_two = tm.target(nodes_to_hedge.entries[two].1);
                            let mut hedge = hedge_of_first;
                            let start = hedge;
                            while tm.source(hedge) != target_two {
                                hedge = tm.opposite(tm.next(hedge));
                                debug_assert!(hedge != start);
                            }
                            let edge_pair = (node_id, node_id_of_first);
                            self.call_put_mark(m, tm.edge(hedge), true);
                            self.output_builder.set_edge_per_polyline(m, edge_pair, hedge);
                        }
                    }
                }
            }
        }

        //1) First split halfedges cut by the intersection polyline(s)
        for m in self.mesh_order() {
            if self.on_edge[m].is_some() {
                self.split_halfedges(m, nodes, tms[m]);
            }
        }
    }
}

impl<OB: Output_builder, UV: User_visitor> Surface_intersection_visitor_for_corefinement<OB, UV> {
    /// Visitor.h:832-845 `update_face_indices(f_vertices, f_indices, vertex_to_node_id)`
    fn update_face_indices(f_vertices: &[SM_Vertex_index; 3], f_indices: &mut [usize; 3], vertex_to_node_id: &Boost_unordered_map<SM_Vertex_index, usize>) {
        for k in 0..3 {
            if let Some(&id) = vertex_to_node_id.get(&f_vertices[k]) {
                f_indices[k] = id;
            }
        }
    }

    /// Visitor.h:847-877 `insert_constrained_edges_coplanar_case(node_id, cdt, id_to_CDT_vh)`
    fn insert_constrained_edges_coplanar_case(&self, node_id: usize, cdt: &mut Corefinement_cdt, id_to_cdt_vh: &mut BTreeMap<usize, Vertex_handle>) {
        if node_id < self.number_coplanar_vertices {
            //XSL_TAG_CPL_VERT
            // Insert constrained edges from coplanar faces that have been
            // retriangulated. This ensure that triangulations are compatible.
            // This edges were not constrained in the first mesh but are in the
            // second (ensuring compatibility)
            if let Some(neighbors) = self.coplanar_constraints.get(&node_id) {
                // `id_to_CDT_vh[node_id]` (operator[]: a null handle is inserted when absent)
                let vh = *id_to_cdt_vh.entry(node_id).or_insert(NULL_HANDLE);
                for id in neighbors {
                    // this condition ensures to consider only graph edges that are in
                    // the same triangle (not in a neighbor one when involving node on
                    // a triangle edge) here we can't make the difference between a point
                    // on the interior or the boundary, so points_on_triangle is not used.
                    if let Some(&vh2) = id_to_cdt_vh.get(id) {
                        cdt.insert_constraint(vh, vh2);
                    }
                }
            }
        }
    }

    /// Visitor.h:879-917 `insert_constrained_edges(node_ids, cdt, id_to_CDT_vh, constrained_edges,
    /// points_on_triangle)`
    fn insert_constrained_edges(&self, node_ids: &[usize], cdt: &mut Corefinement_cdt, id_to_cdt_vh: &mut BTreeMap<usize, Vertex_handle>, constrained_edges: &mut Vec<(usize, usize)>, points_on_triangle: bool) {
        for &id in node_ids {
            debug_assert!(id < self.graph_of_constraints.len());
            let neighbors = &self.graph_of_constraints[id];
            if !neighbors.is_empty() {
                let vh = *id_to_cdt_vh.get(&id).expect("a vertex of the node");
                for &id_n in neighbors {
                    let it_vh = id_to_cdt_vh.get(&id_n).copied();
                    // this condition ensures to consider only graph edges that are in
                    // the same triangle
                    if !points_on_triangle || it_vh.is_some() {
                        let Some(vh2) = it_vh else { continue }; // needed for autorefinement (interior nodes)
                        cdt.insert_constraint(vh, vh2);
                        constrained_edges.push((id, id_n));
                        constrained_edges.push((id_n, id));
                    }
                }
            }
            self.insert_constrained_edges_coplanar_case(id, cdt, id_to_cdt_vh);
        }
    }

    /// Visitor.h:919-933 `insert_point_on_ch_edge(cdt, fh, p)`: the point inserted in the hull edge
    /// of the infinite face `fh`, which becomes the infinite face beyond the new vertex's next
    /// hull edge
    fn insert_point_on_ch_edge(cdt: &mut Corefinement_cdt, fh: &mut Face_handle, p: crate::exact_predicates_exact_constructions_kernel::lazy_3::Point_3) -> Vertex_handle {
        debug_assert!(cdt.is_infinite_face(*fh));
        let fi = cdt.f(*fh).index(cdt.infinite_vertex());
        let vh = cdt.insert_located(p, Locate_type::EDGE, *fh, fi);
        let ec = cdt.incident_edges(vh);
        let iv = cdt.infinite_vertex();
        let mut k = 0;
        while cdt.f(ec[k % ec.len()].0).vertex(ccw(ec[k % ec.len()].1)) != iv {
            k += 1;
        }
        let e = ec[k % ec.len()];
        *fh = cdt.f(e.0).neighbor(e.1);
        vh
    }

    /// Visitor.h:1035-1285 `triangulate_intersected_faces(it, vpm, nodes, mesh_to_face_boundaries)`
    /// for mesh `m` (no autorefinement, no non-manifold features)
    fn triangulate_intersected_faces(&mut self, m: usize, nodes: &Intersection_nodes, tm: &mut Surface_mesh) {
        let on_face_map = self.on_face[m].take().expect("an on_face entry");
        let face_boundaries = self.mesh_to_face_boundaries[m].take().unwrap_or_default();
        let mut node_id_to_vertex = self.mesh_to_node_id_to_vertex[m].take().unwrap_or_default();
        let vertex_to_node_id = self.mesh_to_vertex_to_node_id[m].take().unwrap_or_default();

        let nb_nodes = nodes.size();
        let info_of = |id: usize| -> u32 { u32::try_from(id).expect("a node id in the vertex info") };

        for f in on_face_map.keys_in_order() {
            //the face to be triangulated
            let node_ids: Vec<usize> = on_face_map.get(&f).expect("a face of the map").clone(); // ids of nodes in the interior of f
            let it_fb = face_boundaries.get(&f);

            let mut id_to_cdt_vh: BTreeMap<usize, Vertex_handle> = BTreeMap::new();

            //associate an edge of the triangulation to a halfedge in a given polyhedron
            let mut edge_to_hedge: BTreeMap<(usize, usize), SM_Halfedge_index> = BTreeMap::new();

            // the vertices of f
            let f_vertices: [SM_Vertex_index; 3];
            // the node_id of an input vertex or a fake id (>=nb_nodes)
            let mut f_indices: [usize; 3] = [nb_nodes, nb_nodes + 1, nb_nodes + 2];
            if let Some(fb) = it_fb {
                //the boundary of the triangle face was refined
                f_vertices = fb.vertices;
                Self::update_face_indices(&f_vertices, &mut f_indices, &vertex_to_node_id);
            } else {
                let h0 = tm.halfedge(f);
                let h1 = tm.next(h0);
                let h2 = tm.next(h1);
                f_vertices = [tm.target(h0), tm.target(h1), tm.target(h2)];

                Self::update_face_indices(&f_vertices, &mut f_indices, &vertex_to_node_id);
                edge_to_hedge.insert((f_indices[2], f_indices[0]), h0);
                edge_to_hedge.insert((f_indices[0], f_indices[1]), h1);
                edge_to_hedge.insert((f_indices[1], f_indices[2]), h2);
            }

            let p = Intersection_nodes::to_exact(&tm.point(f_vertices[0]));
            let q = Intersection_nodes::to_exact(&tm.point(f_vertices[1]));
            let r = Intersection_nodes::to_exact(&tm.point(f_vertices[2]));
            let traits = Projection_traits_3::new(Vector_3::normal(&p, &q, &r));
            let mut cdt = Corefinement_cdt::with_traits(traits);
            // the allocator's order of this triangulation's face blocks (face_graph_utils.rs)
            cdt.tds.face_block_address_ranks = self.cdt_face_block_ranks.pop_front();

            // insert triangle points
            let mut triangle_vertices: [Vertex_handle; 3] = [NULL_HANDLE; 3];
            //we can do this to_exact because these are supposed to be input points.
            triangle_vertices[0] = cdt.insert_outside_affine_hull(p);
            triangle_vertices[1] = cdt.insert_outside_affine_hull(q);
            let iv = cdt.infinite_vertex();
            triangle_vertices[2] = cdt.tds.insert_dim_up(iv, false);
            cdt.vm(triangle_vertices[2]).set_point(r);

            for k in 0..3 {
                cdt.vm(triangle_vertices[k]).set_info(info_of(f_indices[k]));
            }

            node_id_to_vertex[nb_nodes] = f_vertices[0];
            node_id_to_vertex[nb_nodes + 1] = f_vertices[1];
            node_id_to_vertex[nb_nodes + 2] = f_vertices[2];

            //if one of the triangle input vertex is also a node
            for ik in 0..3 {
                if f_indices[ik] < nb_nodes {
                    id_to_cdt_vh.entry(f_indices[ik]).or_insert(triangle_vertices[ik]);
                }
            }
            //insert points on edges
            if let Some(fb) = it_fb {
                // collect infinite faces incident to the initial triangle
                let mut infinite_faces: [Face_handle; 3] = [NULL_HANDLE; 3];
                for i in 0..3 {
                    let (fh, oi) = cdt.is_edge(triangle_vertices[i], triangle_vertices[(i + 1) % 3]).expect("an edge of the triangle");
                    debug_assert!(cdt.is_infinite_vertex(cdt.f(fh).vertex(oi)));
                    infinite_faces[i] = fh;
                }

                // In this loop, for each original edge of the triangle, we insert
                // the constrained edges and we recover the halfedge_descriptor
                // corresponding to these constrained (they are already in tm)
                for i in 0..3 {
                    //handle case of halfedge starting at triangle_vertices[i]
                    // and ending at triangle_vertices[(i+1)%3]
                    let ids_on_edge = &fb.node_ids_array[i];
                    let mut prev_index = f_indices[i]; // node-id of the mesh vertex
                    let mut hedge = tm.next(fb.halfedges[(i + 2) % 3]);
                    debug_assert!(tm.source(hedge) == fb.vertices[i]);
                    // fh must be an infinite face
                    // The points must be ordered from fh->vertex(cw(infinite_vertex)) to fh->vertex(ccw(infinite_vertex))
                    for &id in ids_on_edge {
                        let vh = Self::insert_point_on_ch_edge(&mut cdt, &mut infinite_faces[i], nodes.exact_node(id));
                        cdt.vm(vh).set_info(info_of(id));
                        id_to_cdt_vh.entry(id).or_insert(vh);
                        edge_to_hedge.insert((prev_index, id), hedge);
                        hedge = tm.next(hedge);
                        prev_index = id;
                    }
                    debug_assert!(hedge == fb.halfedges[i]);
                    edge_to_hedge.insert((prev_index, f_indices[(i + 1) % 3]), fb.halfedges[i]);
                }
            }

            //insert point inside face
            for &node_id in &node_ids {
                let vh = cdt.insert(nodes.exact_node(node_id), NULL_HANDLE);
                cdt.vm(vh).set_info(info_of(node_id));
                id_to_cdt_vh.entry(node_id).or_insert(vh);
            }

            let mut constrained_edges: Vec<(usize, usize)> = Vec::new();

            // insert constraints that are interior to the triangle (in the case
            // no edges are collinear in the meshes)
            self.insert_constrained_edges(&node_ids, &mut cdt, &mut id_to_cdt_vh, &mut constrained_edges, false);

            // insert constraints between points that are on the boundary
            // (not a contrained on the triangle boundary)
            if let Some(fb) = it_fb {
                for i in 0..3 {
                    self.insert_constrained_edges(&fb.node_ids_array[i], &mut cdt, &mut id_to_cdt_vh, &mut constrained_edges, true);
                }
            }

            //insert coplanar edges for endpoints of triangles
            for i in 0..3 {
                let nindex = cdt.v(triangle_vertices[i]).info() as usize;
                if nindex < nb_nodes {
                    self.insert_constrained_edges_coplanar_case(nindex, &mut cdt, &mut id_to_cdt_vh);
                }
            }

            //XSL_TAG_CPL_VERT
            //collect edges incident to a point that is the intersection of two
            // coplanar faces. This ensure that triangulations are compatible.
            if it_fb.is_some() {
                let iv = cdt.infinite_vertex();
                let finite_vertices: Vec<Vertex_handle> = cdt.tds.vertices.iter().filter(|&v| v != iv).collect();
                for vit in finite_vertices {
                    //skip original vertices (that are not nodes) and non-coplanar face
                    // issued vertices (this is working because intersection points
                    // between coplanar facets are the first inserted)
                    let vinfo = cdt.v(vit).info() as usize;
                    if vinfo >= nb_nodes || vinfo >= self.number_coplanar_vertices {
                        continue;
                    }
                    // \todo no need to insert constrained edges (they also are constrained
                    // in the other mesh)!!
                    let res = self.coplanar_constraints.entry(vinfo).or_default();
                    //turn around the vertex and get incident edge
                    for (cf, ci) in cdt.incident_edges(vit) {
                        if cdt.is_infinite_edge(cf, ci) {
                            continue;
                        }
                        let mirror = cdt.mirror_edge((cf, ci));
                        if cdt.is_infinite_vertex(cdt.f(cf).vertex(ci)) || cdt.is_infinite_vertex(cdt.f(mirror.0).vertex(mirror.1)) {
                            continue; // skip edges that are on the boundary of the triangle
                                      // (these are already constrained)
                        }
                        //insert edges in the set of constraints
                        let nindex = if cdt.f(cf).vertex((ci + 1) % 3) == vit { (ci + 2) % 3 } else { (ci + 1) % 3 };
                        let vn = cdt.f(cf).vertex(nindex);
                        let vn_info = cdt.v(vn).info() as usize;
                        if vinfo > vn_info || vn_info >= nb_nodes {
                            continue; //take only one out of the two edges + skip input
                        }
                        res.insert(vn_info);
                    }
                }
            }

            // import the triangle in `cdt` in the face `f` of `tm`
            triangulate_a_face(f, tm, nodes, &node_ids, &mut node_id_to_vertex, &mut edge_to_hedge, &cdt, &mut self.output_builder, &mut self.user_visitor, m);

            // TODO Here we do the update only for internal edges.
            // Update for border halfedges could be done during the split

            //3) mark halfedges that are common to two polyhedral surfaces
            //recover halfedges inserted that are on the intersection
            for &node_id_pair in &constrained_edges {
                //we cannot have an assertion here in case an edge or part of an edge is a constraints.
                //Indeed, the graph_of_constraints report an edge 0,1 and 1,0 for example while only one of the two
                //is defined as one of them defines an adjacent face
                if let Some(&h) = edge_to_hedge.get(&node_id_pair) {
                    self.call_put_mark(m, tm.edge(h), true);
                    self.output_builder.set_edge_per_polyline(m, node_id_pair, h);
                } else {
                    //WARNING: in few case this is needed if the marked edge is on the border
                    //to optimize it might be better to only use sorted pair. TAG_SLXX1
                    let opposite_pair = (node_id_pair.1, node_id_pair.0);
                    let h = *edge_to_hedge.get(&opposite_pair).expect("the opposite pair");
                    self.call_put_mark(m, tm.edge(h), true);
                    self.output_builder.set_edge_per_polyline(m, opposite_pair, h);
                }
            }
        }

        self.on_face[m] = Some(on_face_map);
        self.mesh_to_face_boundaries[m] = Some(face_boundaries);
        self.mesh_to_node_id_to_vertex[m] = Some(node_id_to_vertex);
        self.mesh_to_vertex_to_node_id[m] = Some(vertex_to_node_id);
    }

    /// Visitor.h:1400-1413, `finalize` step 2 and what follows it before the output builder:
    /// the triangulation of the faces with intersection points (in the meshes' address order), then
    /// `nodes.finalize(mesh_to_node_id_to_vertex)`. Run after [`Self::finalize_split`]. The output
    /// builder's `operator()` (Face_graph_output_builder) is OPEN.
    pub fn finalize_triangulate(&mut self, nodes: &mut Intersection_nodes, tm1: &mut Surface_mesh, tm2: &mut Surface_mesh) {
        //2)triangulation of the triangle faces containing intersection point in their interior
        //  and also those with intersection points only on the boundary.
        {
            let tms: [&mut Surface_mesh; 2] = [&mut *tm1, &mut *tm2];
            for m in self.mesh_order() {
                if self.on_face[m].is_some() {
                    self.triangulate_intersected_faces(m, nodes, tms[m]);
                }
            }
        }
        let empty: Vec<SM_Vertex_index> = Vec::new();
        let v1 = self.mesh_to_node_id_to_vertex[0].as_ref().unwrap_or(&empty);
        let v2 = self.mesh_to_node_id_to_vertex[1].as_ref().unwrap_or(&empty);
        nodes.finalize(v1, v2, tm1, tm2);
    }
}

impl<OB: Output_builder, UV: User_visitor> Node_visitor for Surface_intersection_visitor_for_corefinement<OB, UV> {
    /// Visitor.h:635-744 `new_node_added(node_id, type, h_1, h_2, tm1, tm2, is_target_coplanar,
    /// is_source_coplanar)` (no constant mesh, no feature map)
    fn new_node_added(&mut self, tms: [&Surface_mesh; 2], node_id: usize, type_: Intersection_type, h_1: SM_Halfedge_index, h_2: SM_Halfedge_index, a: usize, b: usize, is_target_coplanar: bool, is_source_coplanar: bool) {
        let (tm1, tm2) = (tms[a], tms[b]);
        self.graph_node_classifier.new_node(node_id, a);
        self.graph_node_classifier.new_node(node_id, b);

        //forward to the visitor
        self.user_visitor.intersection_point_detected_in(node_id, type_, h_1, h_2, tm1, tm2, a, b, is_target_coplanar, is_source_coplanar);
        if self.const_mesh != Some(b) {
        match type_ {
            ON_FACE => {
                //Face intersected by an edge
                self.on_face[b].get_or_insert_with(Boost_unordered_map::new).entry_or_default(tm2.face(h_2)).push(node_id);
            }
            ON_EDGE => {
                //Edge intersected by an edge
                self.on_edge[b].get_or_insert_with(Boost_unordered_map::new).entry_or_default(tm2.edge(h_2)).push(node_id);
                self.check_node_on_boundary_edge_case(node_id, h_2, b, tm2);
            }
            ON_VERTEX => {
                //grab original vertex that is on commom intersection
                self.mesh_to_vertices_on_inter[b].get_or_insert_with(Default::default).insert(node_id, h_2);
                self.set_node_id_to_vertex(b, node_id, tm2.target(h_2));
                self.all_incident_faces_got_a_node_as_vertex(h_2, node_id, b, tm2);
                self.check_node_on_boundary_vertex_case(node_id, h_2, b, tm2);
                self.output_builder.set_vertex_id(tm2.target(h_2), node_id, b);
            }
            _ => return,
        }
        }

        if self.const_mesh == Some(a) {
            return;
        }

        debug_assert!(!is_target_coplanar || !is_source_coplanar); //coplanar edge are not forwarded

        if is_target_coplanar {
            //grab original vertex that is on commom intersection
            self.mesh_to_vertices_on_inter[a].get_or_insert_with(Default::default).insert(node_id, h_1);
            self.set_node_id_to_vertex(a, node_id, tm1.target(h_1));
            self.all_incident_faces_got_a_node_as_vertex(h_1, node_id, a, tm1);
            // register the vertex in the output builder
            self.output_builder.set_vertex_id(tm1.target(h_1), node_id, a);
            self.check_node_on_boundary_vertex_case(node_id, h_1, a, tm1);
        } else if is_source_coplanar {
            //grab original vertex that is on commom intersection
            let h_1_opp = tm1.opposite(h_1);
            self.mesh_to_vertices_on_inter[a].get_or_insert_with(Default::default).insert(node_id, h_1_opp);
            self.set_node_id_to_vertex(a, node_id, tm1.source(h_1));
            self.all_incident_faces_got_a_node_as_vertex(h_1_opp, node_id, a, tm1);
            // register the vertex in the output builder
            self.output_builder.set_vertex_id(tm1.source(h_1), node_id, a);
            self.check_node_on_boundary_vertex_case(node_id, h_1_opp, a, tm1);
        } else {
            //handle intersection on principal edge
            self.on_edge[a].get_or_insert_with(Boost_unordered_map::new).entry_or_default(tm1.edge(h_1)).push(node_id);
            self.check_node_on_boundary_edge_case(node_id, h_1, a, tm1);
        }
    }

    /// Visitor.h:527-556 `annotate_graph(graph)`
    fn annotate_graph(&mut self, tms: [&Surface_mesh; 2], graph: &mut Vec<Graph_node>) {
        let nb_nodes = graph.len();
        self.graph_of_constraints.resize(nb_nodes, Vec::new());
        self.is_node_of_degree_one.resize(nb_nodes, false);

        self.graph_node_classifier.preprocessing(self.tm1_lt_tm2);
        for node_id in 0..nb_nodes {
            self.graph_of_constraints[node_id] = graph[node_id].neighbors.iter().copied().collect();

            if self.graph_of_constraints[node_id].len() == 1 {
                self.is_node_of_degree_one[node_id] = true;
            }

            // mark every vertex contained by the intersection polyline, incident to a border and a non-border edge.
            if self.graph_node_classifier.is_terminal(node_id, &self.graph_of_constraints[node_id], tms) {
                graph[node_id].make_terminal();
            }
        }
    }

    /// Visitor.h:558-568 `start_new_polyline(i, j)`
    fn start_new_polyline(&mut self, i: usize, j: usize) {
        if i == j {
            //case of a single point
            //TAG SL001
            //nothing is done
            return;
        }
        self.output_builder.start_new_polyline(i, j);
    }

    /// Visitor.h:570-573 `add_node_to_polyline(i)`
    fn add_node_to_polyline(&mut self, i: usize) {
        self.output_builder.add_node_to_polyline(i);
    }

    /// Visitor.h:575-578 `set_number_of_intersection_points_from_coplanar_faces(n)`
    fn set_number_of_intersection_points_from_coplanar_faces(&mut self, n: usize) {
        self.number_coplanar_vertices = n;
    }

    /// Visitor.h:580-583 `input_have_coplanar_faces()`
    fn input_have_coplanar_faces(&mut self) {
        self.input_with_coplanar_faces = true;
    }
}
