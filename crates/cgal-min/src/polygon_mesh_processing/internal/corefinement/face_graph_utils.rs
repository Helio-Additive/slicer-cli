//! CGAL/Polygon_mesh_processing/internal/Corefinement/face_graph_utils.h (CGAL 5.4): what the
//! corefinement's triangulation of the intersected faces calls, `triangulate_a_face`.

use std::collections::{BTreeMap, BTreeSet};

use super::intersection_nodes::Intersection_nodes;
use super::visitor::{Output_builder, User_visitor};
use crate::constrained_delaunay_triangulation_2::Constrained_Delaunay_triangulation_2;
use crate::projection_traits_3::Projection_traits_3;
use crate::surface_mesh::{SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};
use crate::triangulation_data_structure_2::{ccw, cw};

/// Visitor.h:392-396, the corefinement's `CDT`: `Constrained_Delaunay_triangulation_2` over
/// `Projection_traits_3<Epeck>` with `Triangulation_vertex_base_with_info_2<Node_id, ..>` (the
/// info is the node id) and `Constrained_triangulation_face_base_2`
pub type Corefinement_cdt = Constrained_Delaunay_triangulation_2<Projection_traits_3>;

/// FIDELITY-NOTE (allocator): the address order of a corefinement CDT's face blocks decides the
/// order of its `Finite_edges_iterator` (a face handle compares by address) and so which new
/// halfedge of `triangulate_a_face` each edge of the triangulation gets. It is the allocator's: the
/// first block (16 faces: macOS's tiny zone) lay above the second (32 faces: the small zone) in all
/// 323 two-block triangulations of one generator process (tests/data/corefinement_triangulate) and
/// below it in 47 of 48 of another (tests/data/corefine). The visitor takes the ranks per
/// triangulation from its caller (`cdt_face_block_ranks`); without them the blocks are taken at
/// increasing addresses.
/// face_graph_utils.h:473-603 `triangulate_a_face(current_face, tm, nodes, node_ids,
/// node_id_to_vertex, edge_to_hedge, cdt, vpm, output_builder, user_visitor)`: the nodes inside the
/// face become vertices of `tm`, every edge of the triangulation inside the face an edge of `tm`,
/// and the triangles faces (the first one reuses `current_face`). `m` names the mesh in the
/// builder's and the visitor's calls.
#[allow(clippy::too_many_arguments)]
pub fn triangulate_a_face<OB: Output_builder, UV: User_visitor>(
    mut current_face: SM_Face_index,
    tm: &mut Surface_mesh,
    nodes: &Intersection_nodes,
    node_ids: &[usize],
    node_id_to_vertex: &mut [SM_Vertex_index],
    edge_to_hedge: &mut BTreeMap<(usize, usize), SM_Halfedge_index>,
    cdt: &Corefinement_cdt,
    output_builder: &mut OB,
    user_visitor: &mut UV,
    m: usize,
) {
    //insert the intersection point interior to the face inside the mesh and
    //save their vertex_descriptor
    for &node_id in node_ids {
        let v = tm.add_vertex_empty();
        nodes.call_put(v, node_id, tm);
        // register the new vertex in the output builder
        output_builder.set_vertex_id(v, node_id, m);
        user_visitor.new_vertex_added(node_id, v, m);
        node_id_to_vertex[node_id] = v;
    }

    //insert the new halfedge and set their incident vertex

    //grab edges that are not on the convex hull (these have already been created)
    for (f, i) in cdt.finite_edges() {
        let cdt_v0 = cdt.f(f).vertex(ccw(i));
        let cdt_v1 = cdt.f(f).vertex(cw(i));

        // consider edges not on the convex hull (not on the boundary of the face)
        // and create the corresponding halfedges
        if !cdt.is_infinite_vertex(cdt.f(f).vertex(i)) && !cdt.is_infinite_vertex(cdt.mirror_vertex(f, i)) {
            let h = tm.add_edge_empty();
            user_visitor.add_retriangulation_edge(h, m);
            let h_opp = tm.opposite(h);

            let i0 = cdt.v(cdt_v0).info() as usize;
            let i1 = cdt.v(cdt_v1).info() as usize;
            debug_assert!(node_id_to_vertex[i0] != Surface_mesh::null_vertex());
            debug_assert!(node_id_to_vertex[i1] != Surface_mesh::null_vertex());

            let v0 = node_id_to_vertex[i0];
            let v1 = node_id_to_vertex[i1];

            tm.set_target(h, v0);
            tm.set_target(h_opp, v1);
            tm.set_halfedge(v0, h);
            tm.set_halfedge(v1, h_opp);

            edge_to_hedge.insert((i0, i1), h_opp);
            edge_to_hedge.insert((i1, i0), h);
        }
    }

    //grab triangles.
    user_visitor.before_subface_creations(current_face, m);
    let faces = cdt.finite_face_handles();
    for (k, &fh) in faces.iter().enumerate() {
        let i0 = cdt.v(cdt.f(fh).vertex(0)).info() as usize;
        let i1 = cdt.v(cdt.f(fh).vertex(1)).info() as usize;
        let i2 = cdt.v(cdt.f(fh).vertex(2)).info() as usize;

        let h01 = *edge_to_hedge.get(&(i0, i1)).expect("edge_to_hedge holds (i0, i1)");
        let h12 = *edge_to_hedge.get(&(i1, i2)).expect("edge_to_hedge holds (i1, i2)");
        let h20 = *edge_to_hedge.get(&(i2, i0)).expect("edge_to_hedge holds (i2, i0)");

        debug_assert!(tm.target(h01) == node_id_to_vertex[i1]);
        debug_assert!(tm.target(h12) == node_id_to_vertex[i2]);
        debug_assert!(tm.target(h20) == node_id_to_vertex[i0]);

        tm.set_next(h01, h12);
        tm.set_next(h12, h20);
        tm.set_next(h20, h01);

        //update face halfedge
        tm.set_halfedge(current_face, h01);

        //update face of halfedges
        tm.set_face(h01, current_face);
        tm.set_face(h12, current_face);
        tm.set_face(h20, current_face);

        if k + 1 != faces.len() {
            user_visitor.before_subface_created(m);
            current_face = tm.add_face_empty();
            user_visitor.after_subface_created(current_face, m);
        }
    }
    user_visitor.after_subface_creations(m);
}

/// face_graph_utils.h:600-627 `Border_edge_map<PolygonMesh>`: `get(map, e)` is false on a border
/// edge, else whether `e` is an intersection edge (the output builder's
/// `boost::unordered_set<edge_descriptor>`, of which only `count` is read)
pub struct Border_edge_map<'a> {
    pub intersection_edges: &'a BTreeSet<SM_Edge_index>,
    pub tm: &'a Surface_mesh,
}

impl Border_edge_map<'_> {
    /// face_graph_utils.h:621-626 `get(map, e)`
    pub fn get(&self, e: SM_Edge_index) -> bool {
        if self.tm.is_border_edge(e) {
            return false;
        }
        self.intersection_edges.contains(&e)
    }
}

/// face_graph_utils.h:629-643 `struct Patch_description<PolygonMesh>`
#[derive(Debug, Clone, Default)]
pub struct Patch_description {
    pub faces: Vec<SM_Face_index>,
    pub interior_vertices: BTreeSet<SM_Vertex_index>,
    pub interior_edges: Vec<SM_Halfedge_index>,
    pub shared_edges: Vec<SM_Halfedge_index>,
    pub is_initialized: bool,
}

/// face_graph_utils.h:645-692 `extract_patch_simplices(pm, patch_faces, interior_vertices,
/// interior_edges, shared_edges, is_intersection_edge)`: `shared_edges` gets the halfedges of the
/// patch's faces on an intersection edge (pointing into the patch), `interior_edges` one halfedge
/// of every other edge (the smaller one, or the one whose opposite is a border), `interior_vertices`
/// the ends of the interior edges that are not on a shared edge
pub fn extract_patch_simplices(
    pm: &Surface_mesh,
    patch_faces: &[SM_Face_index],
    interior_vertices: &mut BTreeSet<SM_Vertex_index>,
    interior_edges: &mut Vec<SM_Halfedge_index>,
    shared_edges: &mut Vec<SM_Halfedge_index>,
    is_intersection_edge: &BTreeSet<SM_Edge_index>,
) {
    for &f in patch_faces {
        for h in pm.halfedges_around_face(pm.halfedge(f)) {
            if !is_intersection_edge.contains(&pm.edge(h)) {
                if h < pm.opposite(h) || pm.is_border(pm.opposite(h)) {
                    interior_edges.push(h);
                }
            } else {
                shared_edges.push(h);
            }
        }
    }

    let mut border_vertices: BTreeSet<SM_Vertex_index> = BTreeSet::new();
    for &h in shared_edges.iter() {
        border_vertices.insert(pm.target(h));
        // if the model is not closed i.e. patch_border_halfedge is not cycle-only
        border_vertices.insert(pm.source(h));
    }

    for &h in interior_edges.iter() {
        if !border_vertices.contains(&pm.target(h)) {
            interior_vertices.insert(pm.target(h));
        }
        if !border_vertices.contains(&pm.source(h)) {
            interior_vertices.insert(pm.source(h));
        }
    }
}

/// face_graph_utils.h:694-730 `struct Patch_container<PolygonMesh, FaceIndexMap,
/// IsIntersectionEdge>` (the face index map of a `Surface_mesh` is the face's index); the debug
/// dumps (731-790) are not ported
pub struct Patch_container<'a> {
    pub patches: Vec<Patch_description>,
    pub pm: &'a Surface_mesh,
    pub patch_ids: &'a [usize],
    pub is_intersection_edge: &'a BTreeSet<SM_Edge_index>,
}

impl<'a> Patch_container<'a> {
    /// face_graph_utils.h:702-718: every face of `pm` in its patch's face list, in the order of
    /// `faces(pm)`
    pub fn new(pm: &'a Surface_mesh, patch_ids: &'a [usize], is_intersection_edge: &'a BTreeSet<SM_Edge_index>, nb_patches: usize) -> Self {
        let mut patches = vec![Patch_description::default(); nb_patches];
        for f in pm.faces() {
            patches[patch_ids[f.idx() as usize]].faces.push(f);
        }
        Patch_container { patches, pm, patch_ids, is_intersection_edge }
    }

    /// face_graph_utils.h:720-733 `operator[](i)`: the patch, its simplices extracted the first time
    pub fn get(&mut self, i: usize) -> &Patch_description {
        if !self.patches[i].is_initialized {
            let p = &mut self.patches[i];
            extract_patch_simplices(self.pm, &p.faces, &mut p.interior_vertices, &mut p.interior_edges, &mut p.shared_edges, self.is_intersection_edge);
            p.is_initialized = true;
        }
        &self.patches[i]
    }
}

/// face_graph_utils.h:807-824 `next_marked_halfedge_around_target_vertex(h, pm, marked_edges)`:
/// from `next(h)`, the outgoing halfedges of `target(h)` in turn until one lies on a marked edge
/// (`h`'s edge must be marked)
pub fn next_marked_halfedge_around_target_vertex(h: SM_Halfedge_index, pm: &Surface_mesh, marked_edges: &BTreeSet<SM_Edge_index>) -> SM_Halfedge_index {
    debug_assert!(marked_edges.contains(&pm.edge(h)));
    let mut nxt = pm.next(h);
    while !marked_edges.contains(&pm.edge(nxt)) {
        nxt = pm.next(pm.opposite(nxt));
    }
    debug_assert!(nxt != h);
    nxt
}
