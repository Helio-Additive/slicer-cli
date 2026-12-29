//! CGAL/Polygon_mesh_processing/internal/Corefinement/Face_graph_output_builder.h (CGAL 5.4): the
//! output builder of `corefine_and_compute_boolean_operations` (corefinement.h 177-412): the
//! corefined meshes cut into patches along the intersection polylines, each patch classified as
//! inside or outside the other mesh, and the patches of each requested operation copied into its
//! output mesh.
//!
//! What is ported: the builder's bookkeeping (`start_new_polyline`, `add_node_to_polyline`,
//! `set_edge_per_polyline`, `set_vertex_id`), `operator()` with the filter of coplanar
//! intersection edges, the patch classification around every intersection edge (all the arms:
//! two, three or four faces around the edge, coplanar faces, the non-manifold cases), the
//! bitsets of each operation and the operations whose output is a mesh other than `tm1` and `tm2`
//! (`fill_new_triangle_mesh`, face_graph_utils.rs). In Rust the output meshes are separate
//! `&mut` meshes, so the in-place operations (Face_graph_output_builder.h 1800-2111:
//! `compute_inplace_operation*`, `remove_unused_polylines`, `remove_disconnected_patches`, the
//! clipping of a surface) cannot be asked for here; libslic3r's MeshBoolean.cpp 256-272 always
//! passes a third mesh.
//!
//! A patch that no intersection edge bounds (a component that does not meet the other mesh) is
//! classified by `Side_of_triangle_mesh` over the exact kernel on the other mesh
//! (Face_graph_output_builder.h 1340-1475, `Side_of_helper` in face_graph_utils.rs).

use std::collections::{BTreeMap, BTreeSet, HashMap};

use super::face_graph_utils::{append_patches_to_triangle_mesh, compute_border_edge_map, copy_edge_mark_mesh, fill_new_triangle_mesh, put_edge_mark, remove_patches, remove_unused_polylines, side_of_helper_build_tree, Border_edge_map, Intersection_polylines, Patch_container};
use crate::boost::unordered::Boost_unordered_map;
use crate::gmpq::Gmpq;
use crate::r#enum::Bounded_side;
use crate::side_of_triangle_mesh::Side_of_triangle_mesh_exact;
use super::intersection_nodes::Intersection_nodes;
use super::predicates::{are_triangles_coplanar_same_side_ids, p_is_below_q_ids, sorted_around_edge_ids};
use super::visitor::{Output_builder, User_visitor};
use crate::boost::graph::helpers::is_closed;
use crate::polygon_mesh_processing::connected_components::connected_components_constrained;
use crate::polygon_mesh_processing::orientation::is_outward_oriented;
use crate::surface_mesh::{SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

/// Face_graph_output_builder.h:55-56 `enum Boolean_operation_type`
#[allow(non_camel_case_types, clippy::upper_case_acronyms)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boolean_operation_type {
    UNION = 0,
    INTERSECTION,
    TM1_MINUS_TM2,
    TM2_MINUS_TM1,
    NONE,
}

pub use Boolean_operation_type::{INTERSECTION, TM1_MINUS_TM2, TM2_MINUS_TM1, UNION};

const NID: usize = usize::MAX;

/// One entry of `An_edge_per_polyline_map` (Face_graph_output_builder.h 161-170): a halfedge of the
/// polyline in each mesh (`std::map<TriangleMesh*, halfedge_descriptor>`, by mesh index), whether
/// the key was reversed and the number of edges of the polyline minus one
#[derive(Debug, Clone, Default)]
pub struct Edge_per_polyline {
    pub hedges: [Option<SM_Halfedge_index>; 2],
    pub reversed: bool,
    pub nb_edges_minus_one: usize,
}

/// Face_graph_output_builder.h:117-2113 `class Face_graph_output_builder` for one or more output
/// meshes other than `tm1` and `tm2`, with the edge mark maps by edge index
pub struct Face_graph_output_builder {
    /// `requested_output`: which of the four operations have an output mesh
    pub requested_output: [bool; 4],
    pub is_tm1_closed: bool,
    pub is_tm2_closed: bool,
    pub is_tm1_inside_out: bool,
    pub is_tm2_inside_out: bool,
    /// `std::bitset<4> impossible_operation`
    pub impossible_operation: [bool; 4],
    /// `An_edge_per_polyline_map an_edge_per_polyline` (a `std::map` keyed by the sorted node pair)
    pub an_edge_per_polyline: BTreeMap<(usize, usize), Edge_per_polyline>,
    last_polyline: Option<(usize, usize)>,
    /// `vertex_to_node_id1`, `vertex_to_node_id2` (`boost::unordered_map`: only `find` / `insert`)
    pub vertex_to_node_id: [HashMap<SM_Vertex_index, usize>; 2],
    /// `mesh_to_intersection_edges` (`boost::unordered_set<edge_descriptor>` per mesh; iterated only
    /// to put marks, which does not depend on the order)
    pub intersection_edges: [BTreeSet<SM_Edge_index>; 2],
    pub used_to_clip_a_surface: bool,
    pub use_compact_clipper: bool,
    /// the operation whose output is `tm1` itself (`requested_output[op] == &tm1`), set by
    /// `PMP::clip` (clip.rs: the intersection in place, clipping a surface)
    pub inplace_tm1: Option<usize>,
}

impl Face_graph_output_builder {
    /// Face_graph_output_builder.h:433-459 the constructor (before the corefinement: the meshes'
    /// closedness and orientation are those of the input)
    pub fn new(tm1: &Surface_mesh, tm2: &Surface_mesh, requested_output: [bool; 4]) -> Self {
        let is_tm1_closed = is_closed(tm1);
        let is_tm2_closed = is_closed(tm2);
        let is_tm1_inside_out = is_tm1_closed && !is_outward_oriented(tm1);
        let is_tm2_inside_out = is_tm2_closed && !is_outward_oriented(tm2);
        Face_graph_output_builder {
            requested_output,
            is_tm1_closed,
            is_tm2_closed,
            is_tm1_inside_out,
            is_tm2_inside_out,
            impossible_operation: [false; 4],
            an_edge_per_polyline: BTreeMap::new(),
            last_polyline: None,
            vertex_to_node_id: [HashMap::new(), HashMap::new()],
            intersection_edges: [BTreeSet::new(), BTreeSet::new()],
            used_to_clip_a_surface: false,
            use_compact_clipper: false,
            inplace_tm1: None,
        }
    }

    /// Face_graph_output_builder.h:461-465 `setup_for_clipping_a_surface(ucc)`
    pub fn setup_for_clipping_a_surface(&mut self, ucc: bool) {
        self.used_to_clip_a_surface = true;
        self.use_compact_clipper = ucc;
    }

    /// Face_graph_output_builder.h:467-482 `union_is_valid()` .. `tm2_minus_tm1_is_valid()`
    pub fn is_valid(&self, op: Boolean_operation_type) -> bool {
        !self.impossible_operation[op as usize]
    }

    /// Face_graph_output_builder.h:216-223 `get_node_id(v, node_ids)`
    fn get_node_id(&self, v: SM_Vertex_index, m: usize) -> usize {
        self.vertex_to_node_id[m].get(&v).copied().unwrap_or(NID)
    }

    /// Face_graph_output_builder.h:225-245 `is_dangling_edge(src_id, tgt_id, hedge, tm,
    /// is_node_of_degree_one)`
    fn is_dangling_edge(src_id: usize, tgt_id: usize, hedge: SM_Halfedge_index, tm: &Surface_mesh, is_node_of_degree_one: &[bool]) -> bool {
        if is_node_of_degree_one.get(src_id).copied().unwrap_or(false) {
            let mut res = true;
            for h in tm.halfedges_around_source(hedge) {
                if tm.is_border(h) {
                    res = false;
                    break;
                }
            }
            if res {
                return true;
            }
        }
        if is_node_of_degree_one.get(tgt_id).copied().unwrap_or(false) {
            for h in tm.halfedges_around_target(hedge) {
                if tm.is_border(h) {
                    return false;
                }
            }
            return true;
        }
        false
    }

    /// Face_graph_output_builder.h:1358-1407 (tm1) / 1426-1474 (tm2), the body for one face `f`
    /// of mesh `m` whose patch has no status: a face whose three vertices are nodes decides by its
    /// exact centroid (a coplanar patch only joins the union / intersection when both meshes have
    /// the same orientation), any other face by the target of its first halfedge that is not a
    /// node; returns whether the patch lies inside the other mesh
    #[allow(clippy::too_many_arguments)]
    fn classify_isolated_patch(&self, f: SM_Face_index, patch_id: usize, m: usize, tm: &Surface_mesh, nodes: &Intersection_nodes, inside_other: &Side_of_triangle_mesh_exact, in_other: Bounded_side, coplanar_patches: &[bool], coplanar_patches_for_union_and_intersection: &mut [bool]) -> bool {
        let mut h = tm.halfedge_f(f);
        let mut index_p1 = self.get_node_id(tm.target(h), m);
        let mut fnids = [index_p1, index_p1, index_p1];
        if index_p1 != NID {
            h = tm.next(h);
            index_p1 = self.get_node_id(tm.target(h), m);
            fnids[1] = index_p1;
            if index_p1 != NID {
                h = tm.next(h);
                index_p1 = self.get_node_id(tm.target(h), m);
                fnids[2] = index_p1;
            }
        }

        if index_p1 != NID {
            if coplanar_patches[patch_id] {
                if self.is_tm1_inside_out == self.is_tm2_inside_out {
                    coplanar_patches_for_union_and_intersection[patch_id] = true;
                }
                false
            } else {
                // centroid(p, q, r) of the exact kernel: ((px + qx + rx) / 3, ..)
                let e = fnids.map(|i| nodes.exact_node(i).exact());
                let three = Gmpq::from_i32(3);
                let e_centroid: [Gmpq; 3] = std::array::from_fn(|k| e[0][k].add(&e[1][k]).add(&e[2][k]).div(&three));
                let position = inside_other.bounded_side(&e_centroid);
                debug_assert!(position != Bounded_side::ON_BOUNDARY);
                position == in_other
            }
        } else {
            let p = Intersection_nodes::to_exact(&tm.point(tm.target(h))).exact();
            let position = inside_other.bounded_side(&p);
            debug_assert!(position != Bounded_side::ON_BOUNDARY);
            position == in_other
        }
    }

    /// Face_graph_output_builder.h:268-312 `fill_polylines_to_skip(polylines, tm1_patch_ids,
    /// tm2_patch_ids, patches_of_tm1_used, patches_of_tm2_used, fids1, fids2, tm1, tm2)`
    #[allow(clippy::too_many_arguments)]
    pub fn fill_polylines_to_skip(polylines: &mut Intersection_polylines, tm1_patch_ids: &[usize], tm2_patch_ids: &[usize], patches_of_tm1_used: &[bool], patches_of_tm2_used: &[bool], tm1: &Surface_mesh, tm2: &Surface_mesh) {
        for i in 0..polylines.tm1.len() {
            let h1 = polylines.tm1[i];
            let h2 = polylines.tm2[i];
            let mut skip_polyline_in_tm1 = true;
            if !tm1.is_border(h1) {
                let patch_id = tm1_patch_ids[tm1.face(h1).idx() as usize];
                if patches_of_tm1_used[patch_id] {
                    skip_polyline_in_tm1 = false;
                }
            }
            if skip_polyline_in_tm1 && !tm1.is_border(tm1.opposite(h1)) {
                let patch_id = tm1_patch_ids[tm1.face(tm1.opposite(h1)).idx() as usize];
                if patches_of_tm1_used[patch_id] {
                    skip_polyline_in_tm1 = false;
                }
            }
            let mut skip_polyline_in_tm2 = true;
            if !tm2.is_border(h2) {
                let patch_id = tm2_patch_ids[tm2.face(h2).idx() as usize];
                if patches_of_tm2_used[patch_id] {
                    skip_polyline_in_tm2 = false;
                }
            }
            if skip_polyline_in_tm2 && !tm2.is_border(tm2.opposite(h2)) {
                let patch_id = tm2_patch_ids[tm2.face(tm2.opposite(h2)).idx() as usize];
                if patches_of_tm2_used[patch_id] {
                    skip_polyline_in_tm2 = false;
                }
            }

            if skip_polyline_in_tm1 {
                polylines.to_skip_in_tm1[i] = true;
            }
            if skip_polyline_in_tm2 {
                polylines.to_skip_in_tm2[i] = true;
            }
            if skip_polyline_in_tm1 && skip_polyline_in_tm2 {
                polylines.to_skip[i] = true;
            }
        }
    }

    /// Face_graph_output_builder.h:516-2112 `operator()(nodes, input_have_coplanar_faces,
    /// is_node_of_degree_one, mesh_to_node_id_to_vertex)` for output meshes other than `tm1` and
    /// `tm2`: `outputs[op]` is the mesh of operation `op` (`Some` where requested),
    /// `marks_on_input_edges` the meshes' edge-is-constrained maps (`Ecm_in`), `out_edge_mark_maps`
    /// those of the outputs; the user visitor's copy callbacks name the output mesh
    /// `face_graph_utils::OUTPUT_MESH`
    #[allow(clippy::too_many_arguments)]
    pub fn call<UV: User_visitor>(
        &mut self,
        nodes: &Intersection_nodes,
        input_have_coplanar_faces: bool,
        is_node_of_degree_one: &[bool],
        tm1: &mut Surface_mesh,
        tm2: &mut Surface_mesh,
        marks_on_input_edges: &mut [Option<Vec<bool>>; 2],
        outputs: &mut [Option<&mut Surface_mesh>; 4],
        out_edge_mark_maps: &mut [Option<Vec<bool>>; 4],
        user_visitor: &mut UV,
    ) {
        let used_to_classify_patches = !self.requested_output.iter().any(|&b| b);

        // In the following loop we filter intersection edges that are strictly inside a patch
        // of coplanar facets so that we keep only the edges on the border of the patch.
        // This loop is done only if the input have some coplanar faces.
        let mut inter_edges_to_remove1: Vec<SM_Edge_index> = Vec::new();
        let mut inter_edges_to_remove2: Vec<SM_Edge_index> = Vec::new();

        // Each vector contains a subset of coplanar faces (those incident to an intersection edge)
        let mut tm1_coplanar_faces = Vec::new();
        let mut tm2_coplanar_faces = Vec::new();

        if input_have_coplanar_faces {
            let keys: Vec<(usize, usize)> = self.an_edge_per_polyline.keys().copied().collect();
            for key in keys {
                let entry = &self.an_edge_per_polyline[&key];
                let mut h1 = entry.hedges[0].unwrap_or(SM_Halfedge_index::null());
                let h1_opp = tm1.opposite(h1);
                let mut h2 = entry.hedges[1].unwrap_or(SM_Halfedge_index::null());
                let h2_opp = tm2.opposite(h2);

                //vertices from tm1
                let p1 = tm1.target(tm1.next(h1_opp));
                let p2 = tm1.target(tm1.next(h1));
                let index_p1 = self.get_node_id(p1, 0);
                let index_p2 = self.get_node_id(p2, 0);
                //vertices from tm2
                let q1 = tm2.target(tm2.next(h2_opp));
                let q2 = tm2.target(tm2.next(h2));
                let index_q1 = self.get_node_id(q1, 1);
                let index_q2 = self.get_node_id(q2, 1);

                // set boolean for the position of p1 wrt to q1 and q2
                let (mut p1_eq_q1, mut p1_eq_q2) = (false, false);
                if !tm1.is_border(h1_opp) && index_p1 != NID {
                    if !tm2.is_border(h2_opp) {
                        p1_eq_q1 = index_p1 == index_q1;
                        if p1_eq_q1 {
                            //mark coplanar facets if any
                            tm1_coplanar_faces.push(tm1.face(h1_opp));
                            tm2_coplanar_faces.push(tm2.face(h2_opp));
                        }
                    }
                    if !tm2.is_border(h2) {
                        p1_eq_q2 = index_p1 == index_q2;
                        if p1_eq_q2 {
                            tm1_coplanar_faces.push(tm1.face(h1_opp));
                            tm2_coplanar_faces.push(tm2.face(h2));
                        }
                    }
                }

                // set boolean for the position of p2 wrt to q1 and q2
                let (mut p2_eq_q1, mut p2_eq_q2) = (false, false);
                if !tm1.is_border(h1) && index_p2 != NID {
                    if !tm2.is_border(h2_opp) {
                        p2_eq_q1 = index_p2 == index_q1;
                        if p2_eq_q1 {
                            tm1_coplanar_faces.push(tm1.face(h1));
                            tm2_coplanar_faces.push(tm2.face(h2_opp));
                        }
                    }
                    if !tm2.is_border(h2) {
                        p2_eq_q2 = index_p2 == index_q2;
                        if p2_eq_q2 {
                            tm1_coplanar_faces.push(tm1.face(h1));
                            tm2_coplanar_faces.push(tm2.face(h2));
                        }
                    }
                }

                if (p1_eq_q1 || p1_eq_q2) && (p2_eq_q1 || p2_eq_q2) {
                    self.an_edge_per_polyline.remove(&key);
                    inter_edges_to_remove1.push(tm1.edge(h1));
                    inter_edges_to_remove2.push(tm2.edge(h2));

                    // on the border, we can have a degree 2 node so prev/next
                    // halfedge should be also considered for removal
                    if !tm1.is_border(h1) {
                        h1 = tm1.opposite(h1);
                        h2 = tm2.opposite(h2);
                    }
                    if tm1.is_border(h1) {
                        if tm1.opposite(tm1.next(h1)) == tm1.prev(tm1.opposite(h1)) {
                            inter_edges_to_remove1.push(tm1.edge(tm1.next(h1)));
                            inter_edges_to_remove2.push(tm2.edge(tm2.next(h2)));
                        }
                        if tm1.opposite(tm1.prev(h1)) == tm1.next(tm1.opposite(h1)) {
                            inter_edges_to_remove1.push(tm1.edge(tm1.prev(h1)));
                            inter_edges_to_remove2.push(tm2.edge(tm2.prev(h2)));
                        }
                    }
                    // same but for h2
                    if !tm2.is_border(h2) {
                        h1 = tm1.opposite(h1);
                        h2 = tm2.opposite(h2);
                    }
                    if tm2.is_border(h2) {
                        if tm2.opposite(tm2.next(h2)) == tm2.prev(tm2.opposite(h2)) {
                            inter_edges_to_remove1.push(tm1.edge(tm1.next(h1)));
                            inter_edges_to_remove2.push(tm2.edge(tm2.next(h2)));
                        }
                        if tm2.opposite(tm2.prev(h2)) == tm2.next(tm2.opposite(h2)) {
                            inter_edges_to_remove1.push(tm1.edge(tm1.prev(h1)));
                            inter_edges_to_remove2.push(tm2.edge(tm2.prev(h2)));
                        }
                    }
                }
            }
        }
        // (boost::unordered_set: each edge once; the order of the puts does not matter)
        for ed in inter_edges_to_remove1 {
            put_edge_mark(&mut marks_on_input_edges[0], ed, false);
            self.intersection_edges[0].remove(&ed);
        }
        for ed in inter_edges_to_remove2 {
            put_edge_mark(&mut marks_on_input_edges[1], ed, false);
            self.intersection_edges[1].remove(&ed);
        }

        // (1) Assign a patch id to each facet indicating in which connected
        // component limited by intersection edges of the surface they are.
        // ... for tm1
        let mut tm1_patch_ids: Vec<usize> = vec![NID; tm1.num_faces() as usize];
        let nb_patches_tm1 = {
            let is_marked_1 = Border_edge_map { intersection_edges: &self.intersection_edges[0], tm: tm1 };
            connected_components_constrained(tm1, &mut tm1_patch_ids, |e| is_marked_1.get(e))
        };
        // ... for tm2
        let mut tm2_patch_ids: Vec<usize> = vec![NID; tm2.num_faces() as usize];
        let nb_patches_tm2 = {
            let is_marked_2 = Border_edge_map { intersection_edges: &self.intersection_edges[1], tm: tm2 };
            connected_components_constrained(tm2, &mut tm2_patch_ids, |e| is_marked_2.get(e))
        };

        // (2-a) Use the orientation around an edge to classify a patch
        let mut is_patch_inside_tm2 = vec![false; nb_patches_tm1];
        let mut is_patch_inside_tm1 = vec![false; nb_patches_tm2];
        let mut patch_status_not_set_tm1 = vec![true; nb_patches_tm1];
        let mut patch_status_not_set_tm2 = vec![true; nb_patches_tm2];
        let mut coplanar_patches_of_tm1 = vec![false; nb_patches_tm1];
        let mut coplanar_patches_of_tm2 = vec![false; nb_patches_tm2];
        let mut coplanar_patches_of_tm1_for_union_and_intersection = vec![false; nb_patches_tm1];
        let mut coplanar_patches_of_tm2_for_union_and_intersection = vec![false; nb_patches_tm2];

        // first set coplanar status of patches using the coplanar faces collected
        for f1 in &tm1_coplanar_faces {
            coplanar_patches_of_tm1[tm1_patch_ids[f1.idx() as usize]] = true;
        }
        for f2 in &tm2_coplanar_faces {
            coplanar_patches_of_tm2[tm2_patch_ids[f2.idx() as usize]] = true;
        }

        let fid = |tm: &Surface_mesh, h: SM_Halfedge_index| tm.face(h).idx() as usize;

        for (&ids, entry) in self.an_edge_per_polyline.iter() {
            //get the two halfedges incident to the edge [ids.first,ids.second]
            let mut h1 = entry.hedges[0].unwrap_or(SM_Halfedge_index::null());
            let mut h2 = entry.hedges[1].unwrap_or(SM_Halfedge_index::null());

            // different handling depending on the number of incident triangles to the edge
            if tm1.is_border_edge(tm1.edge(h1)) {
                if tm2.is_border_edge(tm2.edge(h2)) {
                    if tm1.is_border(h1) != tm2.is_border(h2) {
                        //No restriction at this level
                        let fid1 = if tm1.is_border(h1) { fid(tm1, tm1.opposite(h1)) } else { fid(tm1, h1) };
                        let fid2 = if tm2.is_border(h2) { fid(tm2, tm2.opposite(h2)) } else { fid(tm2, h2) };
                        let patch_id_p = tm1_patch_ids[fid1];
                        let patch_id_q = tm2_patch_ids[fid2];

                        patch_status_not_set_tm1[patch_id_p] = false;
                        patch_status_not_set_tm2[patch_id_q] = false;
                    } else if !self.used_to_clip_a_surface {
                        if used_to_classify_patches {
                            let (mut index_o_prime, mut index_o) = (ids.0, ids.1);
                            if tm1.is_border(h1) {
                                h1 = tm1.opposite(h1);
                                h2 = tm2.opposite(h2);
                                std::mem::swap(&mut index_o_prime, &mut index_o);
                            }

                            let patch_id_p = tm1_patch_ids[fid(tm1, h1)];
                            let patch_id_q = tm2_patch_ids[fid(tm2, h2)];

                            //indicates that patch status will be updated
                            patch_status_not_set_tm1[patch_id_p] = false;
                            patch_status_not_set_tm2[patch_id_q] = false;

                            if coplanar_patches_of_tm1[patch_id_p] && coplanar_patches_of_tm2[patch_id_q] {
                                coplanar_patches_of_tm1_for_union_and_intersection[patch_id_p] = true;
                                coplanar_patches_of_tm2_for_union_and_intersection[patch_id_q] = true;
                            } else {
                                let p = tm1.target(tm1.next(h1));
                                let q = tm2.target(tm2.next(h2));
                                let index_p = self.get_node_id(p, 0);
                                let index_q = self.get_node_id(q, 1);

                                if p_is_below_q_ids(index_o_prime, index_o, index_p, index_q, p, q, tm1, tm2, nodes) {
                                    is_patch_inside_tm2[patch_id_p] = true;
                                } else {
                                    is_patch_inside_tm1[patch_id_q] = true;
                                }
                            }
                        } else {
                            //Nothing allowed (Non-manifold edge case 1)
                            self.impossible_operation = [true; 4];
                            return;
                        }
                    }
                } else if !self.used_to_clip_a_surface && !used_to_classify_patches {
                    //Ambiguous, we can do nothing (Non-manifold edge case 2)
                    self.impossible_operation = [true; 4];
                    return;
                } else {
                    //Sort the three triangle faces around their common edge
                    let h = if tm1.is_border(h1) { tm1.opposite(h1) } else { h1 };
                    let p = tm1.target(tm1.next(h));
                    let q1 = tm2.target(tm2.next(tm2.opposite(h2)));
                    let q2 = tm2.target(tm2.next(h2));

                    let index_p = self.get_node_id(p, 0);
                    let index_q1 = self.get_node_id(q1, 1);
                    let index_q2 = self.get_node_id(q2, 1);

                    let patch_id_p = tm1_patch_ids[fid(tm1, h)];
                    let patch_id_q1 = tm2_patch_ids[fid(tm2, tm2.opposite(h2))];
                    let patch_id_q2 = tm2_patch_ids[fid(tm2, h2)];

                    if index_p != index_q1 && index_p != index_q2 {
                        //indicates that patch status will be updated
                        patch_status_not_set_tm1[patch_id_p] = false;
                        patch_status_not_set_tm2[patch_id_q1] = false;
                        patch_status_not_set_tm2[patch_id_q2] = false;

                        let p_is_between_q1q2 = sorted_around_edge_ids(ids.0, ids.1, index_q1, index_q2, index_p, q1, q2, p, tm2, tm1, nodes);

                        if p_is_between_q1q2 {
                            is_patch_inside_tm2[patch_id_p] = true;
                            // locally does not really make sense globally
                            if h == h1 {
                                is_patch_inside_tm1[patch_id_q2] = true;
                            } else {
                                is_patch_inside_tm1[patch_id_q1] = true;
                            }
                        } else if h == h1 {
                            is_patch_inside_tm1[patch_id_q1] = true;
                        } else {
                            is_patch_inside_tm1[patch_id_q2] = true;
                        }
                    }
                }
            } else if tm2.is_border_edge(tm2.edge(h2)) {
                if !used_to_classify_patches {
                    // Non-manifold edge case 3
                    self.impossible_operation = [true; 4];
                    return;
                } else {
                    //Sort the three triangle faces around their common edge
                    let h = if tm2.is_border(h2) { tm2.opposite(h2) } else { h2 };
                    let q = tm2.target(tm2.next(h));
                    let p1 = tm1.target(tm1.next(tm1.opposite(h1)));
                    let p2 = tm1.target(tm1.next(h1));

                    let index_q = self.get_node_id(q, 1);
                    let index_p1 = self.get_node_id(p1, 0);
                    let index_p2 = self.get_node_id(p2, 0);

                    let patch_id_q = tm2_patch_ids[fid(tm2, h)];
                    let patch_id_p1 = tm1_patch_ids[fid(tm1, tm1.opposite(h1))];
                    let patch_id_p2 = tm1_patch_ids[fid(tm1, h1)];

                    if index_q != index_p1 && index_q != index_p2 {
                        patch_status_not_set_tm2[patch_id_q] = false;
                        patch_status_not_set_tm1[patch_id_p1] = false;
                        patch_status_not_set_tm1[patch_id_p2] = false;

                        let q_is_between_p1p2 = sorted_around_edge_ids(ids.0, ids.1, index_p1, index_p2, index_q, p1, p2, q, tm1, tm2, nodes);

                        if q_is_between_p1p2 {
                            is_patch_inside_tm1[patch_id_q] = true;
                            if h == h2 {
                                is_patch_inside_tm2[patch_id_p2] = true;
                            } else {
                                is_patch_inside_tm2[patch_id_p1] = true;
                            }
                        } else if h == h2 {
                            is_patch_inside_tm2[patch_id_p1] = true;
                        } else {
                            is_patch_inside_tm2[patch_id_p2] = true;
                        }
                    }
                }
            } else {
                //Sort the four triangle faces around their common edge
                let p1 = tm1.target(tm1.next(tm1.opposite(h1)));
                let p2 = tm1.target(tm1.next(h1));
                let q1 = tm2.target(tm2.next(tm2.opposite(h2)));
                let q2 = tm2.target(tm2.next(h2));

                let index_p1 = self.get_node_id(p1, 0);
                let index_p2 = self.get_node_id(p2, 0);
                let index_q1 = self.get_node_id(q1, 1);
                let index_q2 = self.get_node_id(q2, 1);

                let patch_id_p1 = tm1_patch_ids[fid(tm1, tm1.opposite(h1))];
                let patch_id_p2 = tm1_patch_ids[fid(tm1, h1)];
                let patch_id_q1 = tm2_patch_ids[fid(tm2, tm2.opposite(h2))];
                let patch_id_q2 = tm2_patch_ids[fid(tm2, h2)];

                //indicates that patch status will be updated
                patch_status_not_set_tm1[patch_id_p1] = false;
                patch_status_not_set_tm1[patch_id_p2] = false;
                patch_status_not_set_tm2[patch_id_q1] = false;
                patch_status_not_set_tm2[patch_id_q2] = false;

                // handle case of coplanar facets
                if are_triangles_coplanar_same_side_ids(ids.0, ids.1, index_p1, index_q1, p1, q1, tm1, tm2, nodes) {
                    //p1==q1
                    coplanar_patches_of_tm1[patch_id_p1] = true;
                    coplanar_patches_of_tm2[patch_id_q1] = true;
                    coplanar_patches_of_tm1_for_union_and_intersection[patch_id_p1] = true;
                    coplanar_patches_of_tm2_for_union_and_intersection[patch_id_q1] = true;

                    let q2_is_between_p1p2 = sorted_around_edge_ids(ids.0, ids.1, index_p1, index_p2, index_q2, p1, p2, q2, tm1, tm2, nodes);
                    // (register_halfedge_pair: the visitor has no extra functions)
                    if q2_is_between_p1p2 {
                        is_patch_inside_tm1[patch_id_q2] = true; //case 1
                    } else {
                        is_patch_inside_tm2[patch_id_p2] = true; //case 2
                    }
                    continue;
                } else if are_triangles_coplanar_same_side_ids(ids.0, ids.1, index_p1, index_q2, p1, q2, tm1, tm2, nodes) {
                    //p1==q2
                    coplanar_patches_of_tm1[patch_id_p1] = true;
                    coplanar_patches_of_tm2[patch_id_q2] = true;
                    let q1_is_between_p1p2 = sorted_around_edge_ids(ids.0, ids.1, index_p1, index_p2, index_q1, p1, p2, q1, tm1, tm2, nodes);
                    if q1_is_between_p1p2 {
                        // case 3
                        is_patch_inside_tm1[patch_id_q1] = true;
                        is_patch_inside_tm2[patch_id_p2] = true;
                    } //else case 4
                    continue;
                } else if are_triangles_coplanar_same_side_ids(ids.0, ids.1, index_p2, index_q1, p2, q1, tm1, tm2, nodes) {
                    //p2==q1
                    coplanar_patches_of_tm1[patch_id_p2] = true;
                    coplanar_patches_of_tm2[patch_id_q1] = true;
                    let q2_is_between_p1p2 = sorted_around_edge_ids(ids.0, ids.1, index_p1, index_p2, index_q2, p1, p2, q2, tm1, tm2, nodes);
                    if q2_is_between_p1p2 {
                        //case 5
                        is_patch_inside_tm1[patch_id_q2] = true;
                        is_patch_inside_tm2[patch_id_p1] = true;
                    } // else case 6
                    continue;
                } else if are_triangles_coplanar_same_side_ids(ids.0, ids.1, index_p2, index_q2, p2, q2, tm1, tm2, nodes) {
                    //p2==q2
                    coplanar_patches_of_tm1[patch_id_p2] = true;
                    coplanar_patches_of_tm2[patch_id_q2] = true;
                    coplanar_patches_of_tm1_for_union_and_intersection[patch_id_p2] = true;
                    coplanar_patches_of_tm2_for_union_and_intersection[patch_id_q2] = true;
                    let q1_is_between_p1p2 = sorted_around_edge_ids(ids.0, ids.1, index_p1, index_p2, index_q1, p1, p2, q1, tm1, tm2, nodes);
                    if q1_is_between_p1p2 {
                        is_patch_inside_tm1[patch_id_q1] = true; //case 7
                    } else {
                        is_patch_inside_tm2[patch_id_p1] = true; //case 8
                    }
                    continue;
                }

                let q1_is_between_p1p2 = sorted_around_edge_ids(ids.0, ids.1, index_p1, index_p2, index_q1, p1, p2, q1, tm1, tm2, nodes);
                let q2_is_between_p1p2 = sorted_around_edge_ids(ids.0, ids.1, index_p1, index_p2, index_q2, p1, p2, q2, tm1, tm2, nodes);

                if q1_is_between_p1p2 {
                    is_patch_inside_tm1[patch_id_q1] = true;
                    if q2_is_between_p1p2 {
                        is_patch_inside_tm1[patch_id_q2] = true;
                        let p1_is_between_q1q2 = sorted_around_edge_ids(ids.0, ids.1, index_q1, index_q2, index_p1, q1, q2, p1, tm2, tm1, nodes);
                        if !p1_is_between_q1q2 {
                            // case (a4): Non-manifold edge case 4
                            self.impossible_operation[TM1_MINUS_TM2 as usize] = true; // tm1-tm2 is non-manifold
                        } else {
                            // case (b4)
                            is_patch_inside_tm2[patch_id_p1] = true;
                            is_patch_inside_tm2[patch_id_p2] = true;
                            if !self.used_to_clip_a_surface {
                                // Non-manifold edge case 5
                                self.impossible_operation[INTERSECTION as usize] = true; // tm1 n tm2 is non-manifold
                            }
                        }
                    } else {
                        //case (c4)
                        if (Self::is_dangling_edge(ids.0, ids.1, h1, tm1, is_node_of_degree_one) || Self::is_dangling_edge(ids.0, ids.1, h2, tm2, is_node_of_degree_one)) && !self.used_to_clip_a_surface {
                            // Non-manifold edge case 6
                            self.impossible_operation = [true; 4];
                            return;
                        }
                        is_patch_inside_tm2[patch_id_p2] = true;
                    }
                } else if q2_is_between_p1p2 {
                    //case (d4)
                    if (Self::is_dangling_edge(ids.0, ids.1, h1, tm1, is_node_of_degree_one) || Self::is_dangling_edge(ids.0, ids.1, h2, tm2, is_node_of_degree_one)) && !self.used_to_clip_a_surface {
                        // Non-manifold edge case 7
                        self.impossible_operation = [true; 4];
                        return;
                    }
                    is_patch_inside_tm1[patch_id_q2] = true;
                    is_patch_inside_tm2[patch_id_p1] = true;
                } else {
                    let p1_is_between_q1q2 = sorted_around_edge_ids(ids.0, ids.1, index_q1, index_q2, index_p1, q1, q2, p1, tm2, tm1, nodes);
                    if !p1_is_between_q1q2 {
                        //case (e4): Non-manifold edge case 8
                        self.impossible_operation[UNION as usize] = true; // tm1 U tm2 is non-manifold
                    } else {
                        //case (f4): Non-manifold edge case 9
                        is_patch_inside_tm2[patch_id_p1] = true;
                        is_patch_inside_tm2[patch_id_p2] = true;
                        self.impossible_operation[TM2_MINUS_TM1 as usize] = true; // tm2 - tm1 is non-manifold
                    }
                }
            }
        }

        if used_to_classify_patches {
            // export_flags: the visitor has no extra functions
            return;
        }

        // (2-b) Classify isolated surface patches wrt the other mesh
        if !self.is_tm1_closed {
            patch_status_not_set_tm2.iter_mut().for_each(|b| *b = false);
        }
        if !self.is_tm2_closed {
            patch_status_not_set_tm1.iter_mut().for_each(|b| *b = false);
        }
        if patch_status_not_set_tm1.iter().any(|&b| b) {
            let in_tm2 = if self.is_tm2_inside_out { Bounded_side::ON_UNBOUNDED_SIDE } else { Bounded_side::ON_BOUNDED_SIDE };
            let inside_tm2 = side_of_helper_build_tree(tm2, &self.vertex_to_node_id[1], nodes);
            for f in tm1.faces() {
                let patch_id = tm1_patch_ids[f.idx() as usize];
                if patch_status_not_set_tm1[patch_id] {
                    patch_status_not_set_tm1[patch_id] = false;
                    if self.classify_isolated_patch(f, patch_id, 0, tm1, nodes, &inside_tm2, in_tm2, &coplanar_patches_of_tm1, &mut coplanar_patches_of_tm1_for_union_and_intersection) {
                        is_patch_inside_tm2[patch_id] = true;
                    }
                    if !patch_status_not_set_tm1.iter().any(|&b| b) {
                        break;
                    }
                }
            }
        }

        if self.used_to_clip_a_surface {
            patch_status_not_set_tm2.iter_mut().for_each(|b| *b = false);
        }

        if patch_status_not_set_tm2.iter().any(|&b| b) {
            let in_tm1 = if self.is_tm1_inside_out { Bounded_side::ON_UNBOUNDED_SIDE } else { Bounded_side::ON_BOUNDED_SIDE };
            let inside_tm1 = side_of_helper_build_tree(tm1, &self.vertex_to_node_id[0], nodes);
            for f in tm2.faces() {
                let patch_id = tm2_patch_ids[f.idx() as usize];
                if patch_status_not_set_tm2[patch_id] {
                    patch_status_not_set_tm2[patch_id] = false;
                    if self.classify_isolated_patch(f, patch_id, 1, tm2, nodes, &inside_tm1, in_tm1, &coplanar_patches_of_tm2, &mut coplanar_patches_of_tm2_for_union_and_intersection) {
                        is_patch_inside_tm1[patch_id] = true;
                    }
                    if !patch_status_not_set_tm2.iter().any(|&b| b) {
                        break;
                    }
                }
            }
        }

        //backup an halfedge per polyline
        let mut tm1_polylines: Vec<SM_Halfedge_index> = Vec::new();
        let mut tm2_polylines: Vec<SM_Halfedge_index> = Vec::new();
        let mut polyline_lengths: Vec<usize> = Vec::new();

        for entry in self.an_edge_per_polyline.values() {
            let mut h1 = entry.hedges[0].unwrap_or(SM_Halfedge_index::null());
            let mut h2 = entry.hedges[1].unwrap_or(SM_Halfedge_index::null());

            if entry.reversed {
                h1 = tm1.opposite(h1);
                h2 = tm2.opposite(h2);
            }

            tm1_polylines.push(h1);
            tm2_polylines.push(h2);
            polyline_lengths.push(entry.nb_edges_minus_one + 1);
        }

        // only used if used_to_clip_a_surface == true (boost::unordered_set)
        let mut border_nm_vertices: Boost_unordered_map<SM_Vertex_index, ()> = Boost_unordered_map::new();
        if self.used_to_clip_a_surface && !self.is_tm1_closed {
            // special code to handle non-manifold vertices on the boundary
            for vd in tm1.vertices() {
                // is_border(vd, tm1) (boost/graph/helpers.h 60-73)
                let Some(h) = tm1.halfedges_around_target(tm1.halfedge_v(vd)).into_iter().find(|&h| tm1.is_border(h)) else { continue };
                // check if the target of h is a non-manifold vertex
                let mut nh = tm1.prev(tm1.opposite(h));
                while !tm1.is_border(tm1.opposite(nh)) {
                    nh = tm1.prev(tm1.opposite(nh));
                }
                nh = tm1.opposite(nh);
                if tm1.next(h) != nh {
                    border_nm_vertices.insert(tm1.target(h), ());
                }
            }
        }

        //store the patch description in a container to avoid recomputing it several times
        let tm1_ref: &Surface_mesh = tm1;
        let tm2_ref: &Surface_mesh = tm2;
        let mut patches_of_tm1 = Patch_container::new(tm1_ref, &tm1_patch_ids, &self.intersection_edges[0], nb_patches_tm1);
        let mut patches_of_tm2 = Patch_container::new(tm2_ref, &tm2_patch_ids, &self.intersection_edges[1], nb_patches_tm2);

        // for each boolean operation, define two bitsets of patches contributing to the result
        let mut patches_of_tm1_used: Vec<Vec<bool>> = vec![Vec::new(); 4];
        let mut patches_of_tm2_used: Vec<Vec<bool>> = vec![Vec::new(); 4];
        let not = |v: &[bool]| -> Vec<bool> { v.iter().map(|&b| !b).collect() };
        let minus = |a: &[bool], b: &[bool]| -> Vec<bool> { a.iter().zip(b).map(|(&x, &y)| x && !y).collect() };
        let or_assign = |a: &mut Vec<bool>, b: &[bool]| a.iter_mut().zip(b).for_each(|(x, &y)| *x = *x || y);
        let any = |v: &[bool]| v.iter().any(|&b| b);

        // (no requested output is tm1 or tm2 here: the `requested_output[..]==&tm2` tests are false)
        // handle the bitset for the union
        if !self.impossible_operation[UNION as usize] && self.requested_output[UNION as usize] {
            //define patches to import from P
            patches_of_tm1_used[UNION as usize] = minus(&not(&is_patch_inside_tm2), &coplanar_patches_of_tm1);
            //define patches to import from Q
            patches_of_tm2_used[UNION as usize] = minus(&not(&is_patch_inside_tm1), &coplanar_patches_of_tm2);
            //handle coplanar patches
            if any(&coplanar_patches_of_tm1) {
                or_assign(&mut patches_of_tm1_used[UNION as usize], &coplanar_patches_of_tm1_for_union_and_intersection);
            }
        }

        // handle the bitset for the intersection
        if !self.impossible_operation[INTERSECTION as usize] && self.requested_output[INTERSECTION as usize] {
            patches_of_tm1_used[INTERSECTION as usize] = is_patch_inside_tm2.clone();
            patches_of_tm2_used[INTERSECTION as usize] = is_patch_inside_tm1.clone();
            if any(&coplanar_patches_of_tm1) {
                or_assign(&mut patches_of_tm1_used[INTERSECTION as usize], &coplanar_patches_of_tm1_for_union_and_intersection);
            }
        }
        // handle special cases for clipping case
        if self.used_to_clip_a_surface {
            if any(&coplanar_patches_of_tm1) {
                if self.use_compact_clipper {
                    or_assign(&mut patches_of_tm1_used[INTERSECTION as usize], &coplanar_patches_of_tm1);
                } else {
                    patches_of_tm1_used[INTERSECTION as usize] = minus(&patches_of_tm1_used[INTERSECTION as usize], &coplanar_patches_of_tm1);
                }
            }
            patches_of_tm2_used[INTERSECTION as usize].iter_mut().for_each(|b| *b = false);
        }

        // handle the bitset for P-Q
        if !self.impossible_operation[TM1_MINUS_TM2 as usize] && self.requested_output[TM1_MINUS_TM2 as usize] {
            patches_of_tm1_used[TM1_MINUS_TM2 as usize] = minus(&not(&is_patch_inside_tm2), &coplanar_patches_of_tm1);
            patches_of_tm2_used[TM1_MINUS_TM2 as usize] = is_patch_inside_tm1.clone();
            if any(&coplanar_patches_of_tm1) {
                let extra: Vec<bool> = coplanar_patches_of_tm1_for_union_and_intersection.iter().zip(&coplanar_patches_of_tm1).map(|(&a, &b)| !a && b).collect();
                or_assign(&mut patches_of_tm1_used[TM1_MINUS_TM2 as usize], &extra);
            }
        }

        // handle the bitset for Q-P
        if !self.impossible_operation[TM2_MINUS_TM1 as usize] && self.requested_output[TM2_MINUS_TM1 as usize] {
            patches_of_tm1_used[TM2_MINUS_TM1 as usize] = is_patch_inside_tm2.clone();
            patches_of_tm2_used[TM2_MINUS_TM1 as usize] = minus(&not(&is_patch_inside_tm1), &coplanar_patches_of_tm2);
            if any(&coplanar_patches_of_tm1) {
                let extra: Vec<bool> = coplanar_patches_of_tm1_for_union_and_intersection.iter().zip(&coplanar_patches_of_tm1).map(|(&a, &b)| !a && b).collect();
                or_assign(&mut patches_of_tm1_used[TM2_MINUS_TM1 as usize], &extra);
            }
        }

        // Schedule the order in which the different boolean operations should be done: every
        // output is a mesh different from tm1 and tm2 here
        let mut out_of_place_operations: Vec<usize> = Vec::new();
        let mut inplace_operation_tm1: Option<usize> = None;
        for i in 0..4 {
            if !self.requested_output[i] || self.impossible_operation[i] {
                continue;
            }
            if self.inplace_tm1 == Some(i) {
                inplace_operation_tm1 = Some(i);
            } else {
                out_of_place_operations.push(i);
            }
        }

        // first handle operations in a mesh that is neither tm1 nor tm2
        for operation in out_of_place_operations {
            let Some(output) = outputs[operation].as_deref_mut() else { continue };

            let mut polylines = Intersection_polylines::new(&tm1_polylines, &tm2_polylines, &polyline_lengths);
            // skip the import of polylines only incident to patch(es) not used by the current operation
            Self::fill_polylines_to_skip(&mut polylines, &tm1_patch_ids, &tm2_patch_ids, &patches_of_tm1_used[operation], &patches_of_tm2_used[operation], tm1_ref, tm2_ref);

            let mut shared_edges: Vec<SM_Edge_index> = Vec::new();

            let (ecm1, ecm2) = (&marks_on_input_edges[0], &marks_on_input_edges[1]);
            fill_new_triangle_mesh(
                output,
                &patches_of_tm1_used[operation],
                &patches_of_tm2_used[operation],
                &mut patches_of_tm1,
                &mut patches_of_tm2,
                operation == TM2_MINUS_TM1 as usize,
                operation == TM1_MINUS_TM2 as usize,
                &polylines,
                &self.intersection_edges[0],
                &self.intersection_edges[1],
                ecm1,
                ecm2,
                &mut out_edge_mark_maps[operation],
                &mut shared_edges,
                user_visitor,
            );
            // mark_edges(out_edge_mark_maps, shared_edges, operation)
            for ed in shared_edges {
                put_edge_mark(&mut out_edge_mark_maps[operation], ed, true);
            }
        }

        // handle the operations updating tm1 (Face_graph_output_builder.h 1801-1803, 1937-2083: tm2
        // unchanged, as PMP::clip asks)
        if let Some(op) = inplace_operation_tm1 {
            // mark intersection edges in tm1 (using output constrained edge map)
            for &ed in &self.intersection_edges[0] {
                put_edge_mark(&mut out_edge_mark_maps[op], ed, true);
            }
            let mut polylines = Intersection_polylines::new(&tm1_polylines, &tm2_polylines, &polyline_lengths);
            Self::fill_polylines_to_skip(&mut polylines, &tm1_patch_ids, &tm2_patch_ids, &patches_of_tm1_used[op], &patches_of_tm2_used[op], tm1_ref, tm2_ref);

            // the patches of tm1 every step below reads, extracted while tm1 is as the
            // corefinement left it (C++ extracts them lazily, each before tm1 changes around it)
            let patches_to_remove = not(&patches_of_tm1_used[op]);
            for i in (0..nb_patches_tm1).filter(|&i| patches_to_remove[i]) {
                patches_of_tm1.get(i);
            }
            let mut descs1 = patches_of_tm1.patches.clone();
            let mut tm2_edge_to_tm1_edge: HashMap<SM_Edge_index, SM_Edge_index> = HashMap::new();
            //maps intersection edges from tm2 to the equivalent in tm1 (compute_border_edge_map)
            compute_border_edge_map(tm1_ref, tm2_ref, &polylines, &self.intersection_edges[0], &self.intersection_edges[1], &mut tm2_edge_to_tm1_edge);

            if self.used_to_clip_a_surface {
                for i in (0..nb_patches_tm1).filter(|&i| patches_to_remove[i]) {
                    let patch = &mut descs1[i];
                    let to_rm: Vec<usize> = (0..patch.shared_edges.len()).filter(|&k| tm1_ref.is_border(tm1_ref.opposite(patch.shared_edges[k]))).collect();
                    if !to_rm.is_empty() {
                        for &k in to_rm.iter().rev() {
                            patch.interior_edges.push(patch.shared_edges[k]);
                            let last = patch.shared_edges.len() - 1;
                            if k != last {
                                patch.shared_edges.swap(last, k);
                            }
                            patch.shared_edges.pop();
                        }
                        let mut border_vertices: std::collections::BTreeSet<SM_Vertex_index> = std::collections::BTreeSet::new();
                        for &h in &patch.shared_edges {
                            border_vertices.insert(tm1_ref.target(h));
                            border_vertices.insert(tm1_ref.source(h));
                        }
                        for &h in &patch.interior_edges {
                            if !border_vertices.contains(&tm1_ref.target(h)) {
                                patch.interior_vertices.insert(tm1_ref.target(h));
                            }
                            if !border_vertices.contains(&tm1_ref.source(h)) {
                                patch.interior_vertices.insert(tm1_ref.source(h));
                            }
                        }
                    }
                }
            }
            drop(patches_of_tm1);
            if self.used_to_clip_a_surface {
                for vd in border_nm_vertices.keys_in_order() {
                    let mut id_p_rm: Boost_unordered_map<usize, ()> = Boost_unordered_map::new();
                    let mut all_removed = true;
                    for h in tm1.halfedges_around_target(tm1.halfedge_v(vd)) {
                        let f = tm1.face(h);
                        if f != SM_Face_index::null() {
                            let p_id = tm1_patch_ids[f.idx() as usize];
                            if patches_to_remove[p_id] {
                                id_p_rm.insert(p_id, ());
                            } else {
                                all_removed = false;
                            }
                        }
                    }
                    if all_removed {
                        id_p_rm.erase_begin();
                    }
                    for pid in id_p_rm.keys_in_order() {
                        descs1[pid].interior_vertices.remove(&vd);
                    }
                    if !all_removed && !id_p_rm.is_empty() {
                        let mut hedges_to_link: Vec<(SM_Halfedge_index, SM_Halfedge_index)> = Vec::new();
                        let around = tm1.halfedges_around_target(tm1.halfedge_v(vd));
                        let end = around.len();
                        let mut hit = 0usize;
                        while hit != end {
                            let hh = around[hit];
                            if !tm1.is_border(hh) || patches_to_remove[tm1_patch_ids[tm1.face(tm1.opposite(hh)).idx() as usize]] {
                                hit += 1;
                                continue;
                            }
                            let mut nh = tm1.next(hh);
                            if !patches_to_remove[tm1_patch_ids[tm1.face(tm1.opposite(nh)).idx() as usize]] {
                                hit += 1;
                                continue;
                            }
                            let h = hh;
                            loop {
                                hit += 1;
                                if hit == end {
                                    break;
                                }
                                if tm1.is_border(around[hit]) {
                                    if patches_to_remove[tm1_patch_ids[tm1.face(tm1.opposite(around[hit])).idx() as usize]] {
                                        nh = tm1.next(around[hit]);
                                        if !patches_to_remove[tm1_patch_ids[tm1.face(tm1.opposite(nh)).idx() as usize]] {
                                            hedges_to_link.push((h, nh));
                                            break;
                                        }
                                    } else {
                                        if h != around[hit - 1] {
                                            hit -= 1;
                                        }
                                        break;
                                    }
                                }
                            }
                            if hit == end {
                                break;
                            }
                            hit += 1;
                        }
                        for (a, b) in hedges_to_link {
                            tm1.set_next(a, b);
                        }
                    }
                }
            }

            // compute_inplace_operation(tm1, tm2, .., polylines, user_visitor) (face_graph_utils.h
            // 1831-1880 then 1723-1787)
            let reverse_patch_orientation_tm1 = op == TM2_MINUS_TM1 as usize;
            let reverse_patch_orientation_tm2 = op == TM1_MINUS_TM2 as usize;
            //clean up patches not kept
            remove_patches(tm1, &patches_to_remove, &descs1, &mut marks_on_input_edges[0]);
            // transfer marks of edges of patches kept to the output edge mark property
            copy_edge_mark_mesh(tm1, &marks_on_input_edges[0], &mut out_edge_mark_maps[op]);
            // (reverse_face_orientations_of_mesh_with_polylines for TM2_MINUS_TM1 in tm1: not asked
            // by PMP::clip, the one Rust caller)
            debug_assert!(!reverse_patch_orientation_tm1);
            //we import patches from tm2
            append_patches_to_triangle_mesh(reverse_patch_orientation_tm2, tm1, &patches_of_tm2_used[op], &mut patches_of_tm2, 1, 0, &mut out_edge_mark_maps[op], &marks_on_input_edges[1], &mut tm2_edge_to_tm1_edge, user_visitor);

            if polylines.to_skip.iter().any(|&b| b) {
                remove_unused_polylines(tm1, &patches_to_remove, &descs1);
            }
        }
    }
}

impl Output_builder for Face_graph_output_builder {
    /// Face_graph_output_builder.h:505-514 `set_vertex_id(v, node_id, tm)`
    fn set_vertex_id(&mut self, v: SM_Vertex_index, node_id: usize, tm: usize) {
        self.vertex_to_node_id[tm].entry(v).or_insert(node_id);
    }

    /// Face_graph_output_builder.h:461-473 `start_new_polyline(i, j)`
    fn start_new_polyline(&mut self, i: usize, j: usize) {
        let key = if i < j { (i, j) } else { (j, i) };
        let mut entry = Edge_per_polyline::default();
        if i != key.0 {
            entry.reversed = true;
        }
        self.an_edge_per_polyline.insert(key, entry);
        self.last_polyline = Some(key);
    }

    /// Face_graph_output_builder.h:475-478 `add_node_to_polyline(i)`
    fn add_node_to_polyline(&mut self, _i: usize) {
        if let Some(key) = self.last_polyline {
            if let Some(e) = self.an_edge_per_polyline.get_mut(&key) {
                e.nb_edges_minus_one += 1;
            }
        }
    }

    /// Face_graph_output_builder.h:480-503 `set_edge_per_polyline(tm, indices, hedge)`: the
    /// halfedge is registered as an intersection edge (the visitor calls this with the mesh's
    /// edge, so the mesh is read through `edge_of`)
    fn set_edge_per_polyline(&mut self, tm: usize, node_id_pair: (usize, usize), h: SM_Halfedge_index) {
        // `edge(hedge, tm)` and `opposite(hedge, tm)` of a Surface_mesh are index arithmetic
        self.intersection_edges[tm].insert(SM_Edge_index::from_halfedge(h));
        let mut indices = node_id_pair;
        let mut hedge = h;
        if indices.0 > indices.1 {
            std::mem::swap(&mut indices.0, &mut indices.1);
            hedge = SM_Halfedge_index::new(h.idx() ^ 1);
        }
        if let Some(e) = self.an_edge_per_polyline.get_mut(&indices) {
            if e.hedges[tm].is_none() {
                e.hedges[tm] = Some(hedge);
            }
        }
    }
}
