//! CGAL/Polygon_mesh_processing/internal/Corefinement/Visitor.h (CGAL 5.4): what is ported of
//! `Surface_intersection_visitor_for_corefinement` (two meshes, no autorefinement, no non-manifold
//! features, no constant mesh, the edge marks of `Ecm_bind<TriangleMesh, No_mark, No_mark>`, as
//! `corefine_and_compute_*` with the default named parameters instantiate it): the bookkeeping of
//! the intersection nodes (`new_node_added`, `Graph_node_classifier`, `annotate_graph`, the polyline
//! calls), and the first two steps of `finalize`: the intersection edges between input vertices
//! (step 0) and the split of the input edges at their nodes (step 1, `split_halfedges` with
//! `Euler::split_edge`). Step 2 (`triangulate_intersected_faces`, a
//! `Constrained_Delaunay_triangulation_2` over `Projection_traits_3<Epeck>`) and the output builder
//! call are OPEN: cgal-min's triangulation is over Epick points only.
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

use std::collections::BTreeMap;

use super::intersection_impl::{Graph_node, Node_visitor};
use super::intersection_nodes::Intersection_nodes;
use super::intersection_type::Intersection_type::{self, ON_EDGE, ON_FACE, ON_VERTEX};
use super::predicates::less_along_a_halfedge;
use crate::boost::graph::euler_operations::split_edge;
use crate::boost::unordered::Boost_unordered_map;
use crate::surface_mesh::{SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};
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

/// The calls the corefinement makes to the user's visitor in the steps ported here
/// (face_graph_utils.h 416-480 `Corefinement::Default_visitor` gives them empty bodies)
pub trait User_visitor {
    #[allow(clippy::too_many_arguments)]
    fn intersection_point_detected(&mut self, _node_id: usize, _sdim: Intersection_type, _principal_edge: SM_Halfedge_index, _additional_edge: SM_Halfedge_index, _tm1: usize, _tm2: usize, _is_target_coplanar: bool, _is_source_coplanar: bool) {}
    fn before_edge_split(&mut self, _h: SM_Halfedge_index, _tm: usize) {}
    fn edge_split(&mut self, _hnew: SM_Halfedge_index, _tm: usize) {}
    fn after_edge_split(&mut self) {}
    fn new_vertex_added(&mut self, _node_id: usize, _vh: SM_Vertex_index, _tm: usize) {}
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
            // call_get(marks_on_edges, tm, edge(hedge)): No_mark marks nothing
            let hedge_is_marked = false;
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
                let _ = hedge_is_marked;
                self.user_visitor.new_vertex_added(node_id, tm.target(hnew), m);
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
                            // call_put(marks_on_edges, tm, edge(hedge), true): No_mark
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

impl<OB: Output_builder, UV: User_visitor> Node_visitor for Surface_intersection_visitor_for_corefinement<OB, UV> {
    /// Visitor.h:635-744 `new_node_added(node_id, type, h_1, h_2, tm1, tm2, is_target_coplanar,
    /// is_source_coplanar)` (no constant mesh, no feature map)
    fn new_node_added(&mut self, tms: [&Surface_mesh; 2], node_id: usize, type_: Intersection_type, h_1: SM_Halfedge_index, h_2: SM_Halfedge_index, a: usize, b: usize, is_target_coplanar: bool, is_source_coplanar: bool) {
        let (tm1, tm2) = (tms[a], tms[b]);
        self.graph_node_classifier.new_node(node_id, a);
        self.graph_node_classifier.new_node(node_id, b);

        //forward to the visitor
        self.user_visitor.intersection_point_detected(node_id, type_, h_1, h_2, a, b, is_target_coplanar, is_source_coplanar);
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
