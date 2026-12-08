//! CGAL/Polygon_mesh_processing/internal/Corefinement/face_graph_utils.h (CGAL 5.4): what the
//! corefinement's triangulation of the intersected faces calls, `triangulate_a_face`.

use std::collections::{BTreeMap, BTreeSet, HashMap};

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
        user_visitor.new_vertex_added_in(node_id, v, &*tm, m);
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

/// `get(edge_mark_map, e)` of an `edge_is_constrained_map` by edge index (`None`: `No_mark`)
pub fn get_edge_mark(map: &Option<Vec<bool>>, e: SM_Edge_index) -> bool {
    map.as_ref().is_some_and(|v| v.get(e.idx() as usize).copied().unwrap_or(false))
}

/// `put(edge_mark_map, e, b)` (nothing for `No_mark`; the map grows with the mesh, new edges false)
pub fn put_edge_mark(map: &mut Option<Vec<bool>>, e: SM_Edge_index, b: bool) {
    if let Some(v) = map.as_mut() {
        let i = e.idx() as usize;
        if v.len() <= i {
            v.resize(i + 1, false);
        }
        v[i] = b;
    }
}

/// face_graph_utils.h:78-117 `copy_edge_mark(ed_in, ed_out, edge_mark_map_in, edge_mark_map_out)`:
/// a marked input edge marks the output edge (nothing when either map is `No_mark`)
pub fn copy_edge_mark(ed_in: SM_Edge_index, ed_out: SM_Edge_index, edge_mark_map_in: &Option<Vec<bool>>, edge_mark_map_out: &mut Option<Vec<bool>>) {
    if edge_mark_map_in.is_none() || edge_mark_map_out.is_none() {
        return;
    }
    if get_edge_mark(edge_mark_map_in, ed_in) {
        put_edge_mark(edge_mark_map_out, ed_out, true);
    }
}

/// The id the user visitor's copy callbacks get for the output mesh of a boolean operation
/// (`tm1` is 0, `tm2` is 1)
pub const OUTPUT_MESH: usize = 2;

/// face_graph_utils.h:826-969 `import_polyline(output, h1, h2, pm1, pm2, nb_segments,
/// pm1_to_output_edges, pm2_to_output_edges, pm1_to_output_vertices, intersection_edges1,
/// intersection_edges2, vpm1, vpm2, vpm_out, output_shared_edges, user_visitor)`: the polyline
/// starting at `h1` (in `pm1`, `h2` in `pm2`) copied into `output` as a chain of new edges, its
/// vertices taken from `pm1`'s points (`m1` / `m2` name the meshes in the visitor's calls). The
/// edge and vertex maps are `boost::unordered_map`s of which only `find` / `insert` are used.
#[allow(clippy::too_many_arguments)]
pub fn import_polyline<UV: User_visitor>(
    output: &mut Surface_mesh,
    mut h1: SM_Halfedge_index,
    mut h2: SM_Halfedge_index,
    pm1: &Surface_mesh,
    pm2: &Surface_mesh,
    m1: usize,
    m2: usize,
    nb_segments: usize,
    pm1_to_output_edges: &mut HashMap<SM_Edge_index, SM_Edge_index>,
    pm2_to_output_edges: &mut HashMap<SM_Edge_index, SM_Edge_index>,
    pm1_to_output_vertices: &mut HashMap<SM_Vertex_index, SM_Vertex_index>,
    intersection_edges1: &BTreeSet<SM_Edge_index>,
    intersection_edges2: &BTreeSet<SM_Edge_index>,
    output_shared_edges: &mut Vec<SM_Edge_index>,
    user_visitor: &mut UV,
) {
    let mut h_out = output.add_edge_empty();
    output_shared_edges.push(SM_Edge_index::from_halfedge(h_out));

    //make sure the first vertex does not already exist
    let src0 = pm1.source(h1);
    let mut src = match pm1_to_output_vertices.get(&src0) {
        None => {
            user_visitor.before_vertex_copy(src0, m1, OUTPUT_MESH);
            let src = output.add_vertex_empty();
            output.set_halfedge_v(src, output.opposite(h_out));
            output.set_point(src, pm1.point(src0));
            user_visitor.after_vertex_copy(src0, m1, src, OUTPUT_MESH);
            pm1_to_output_vertices.insert(src0, src);
            src
        }
        Some(&v) => v,
    };

    //make sure the target vertex does not already exist if it is a polyline endpoint
    let tgt0 = pm1.target(h1);
    let mut tgt;
    if nb_segments == 1 {
        tgt = match pm1_to_output_vertices.get(&tgt0) {
            None => {
                user_visitor.before_vertex_copy(tgt0, m1, OUTPUT_MESH);
                let t = output.add_vertex_empty();
                output.set_halfedge_v(t, h_out);
                output.set_point(t, pm1.point(tgt0));
                user_visitor.after_vertex_copy(tgt0, m1, t, OUTPUT_MESH);
                pm1_to_output_vertices.insert(tgt0, t);
                t
            }
            Some(&v) => v,
        };
    } else {
        user_visitor.before_vertex_copy(tgt0, m1, OUTPUT_MESH);
        tgt = output.add_vertex_empty();
        output.set_halfedge_v(tgt, h_out);
        output.set_point(tgt, pm1.point(tgt0));
        user_visitor.after_vertex_copy(tgt0, m1, tgt, OUTPUT_MESH);
    }

    //update source and target vertex of the edge created
    output.set_target(h_out, tgt);
    output.set_target(output.opposite(h_out), src);

    let mut prev_out = h_out;
    let mut prev1 = h1;
    let mut prev2 = h2;

    //set the correspondance
    pm1_to_output_edges.entry(pm1.edge(prev1)).or_insert(output.edge(prev_out));
    pm2_to_output_edges.entry(pm2.edge(prev2)).or_insert(output.edge(prev_out));

    user_visitor.intersection_edge_copy(prev1, m1, prev2, m2, h_out, OUTPUT_MESH);

    src = tgt;
    for i in 1..nb_segments {
        //create new edge
        h_out = output.add_edge_empty();
        output_shared_edges.push(SM_Edge_index::from_halfedge(h_out));
        //get the new edge
        h1 = next_marked_halfedge_around_target_vertex(prev1, pm1, intersection_edges1);
        h2 = next_marked_halfedge_around_target_vertex(prev2, pm2, intersection_edges2);

        user_visitor.intersection_edge_copy(h1, m1, h2, m2, h_out, OUTPUT_MESH);

        //if this is the final segment, only create a target vertex if it does not exist
        let t1 = pm1.target(h1);
        if i + 1 != nb_segments {
            user_visitor.before_vertex_copy(t1, m1, OUTPUT_MESH);
            tgt = output.add_vertex_empty();
            output.set_halfedge_v(tgt, h_out);
            output.set_point(tgt, pm1.point(t1));
            user_visitor.after_vertex_copy(t1, m1, tgt, OUTPUT_MESH);
        } else {
            // insert(make_pair(target(h1,pm1), tgt)): the previous tgt is the placeholder value
            match pm1_to_output_vertices.get(&t1) {
                None => {
                    user_visitor.before_vertex_copy(t1, m1, OUTPUT_MESH);
                    tgt = output.add_vertex_empty();
                    output.set_halfedge_v(tgt, h_out);
                    output.set_point(tgt, pm1.point(t1));
                    pm1_to_output_vertices.insert(t1, tgt);
                    user_visitor.after_vertex_copy(t1, m1, tgt, OUTPUT_MESH);
                }
                Some(&v) => tgt = v,
            }
        }

        output.set_target(h_out, tgt);
        output.set_target(output.opposite(h_out), src);

        prev_out = h_out;
        prev1 = h1;
        prev2 = h2;
        src = tgt;

        pm1_to_output_edges.entry(pm1.edge(prev1)).or_insert(output.edge(prev_out));
        pm2_to_output_edges.entry(pm2.edge(prev2)).or_insert(output.edge(prev_out));
    }
}

/// face_graph_utils.h:971-1062 `Triangle_mesh_extension_helper<TriangleMesh,
/// reverse_patch_orientation>`: the output halfedge of a halfedge of `tm` (through
/// `tm_to_output_edges`) and a face's three output halfedges, reversed or not
pub struct Triangle_mesh_extension_helper<'a> {
    pub reverse_patch_orientation: bool,
    pub tm: &'a Surface_mesh,
}

impl Triangle_mesh_extension_helper<'_> {
    /// face_graph_utils.h:994-1003 / 1037-1046 `get_hedge(h_tm)`
    pub fn get_hedge(&self, h_tm: SM_Halfedge_index, tm_to_output_edges: &HashMap<SM_Edge_index, SM_Edge_index>, output: &Surface_mesh) -> SM_Halfedge_index {
        // `key_and_value.first` is the key as stored: an `SM_Edge_index` keeps the halfedge it was
        // made from, and an insert of an equal key keeps the first one
        let (&key, &value) = tm_to_output_edges.get_key_value(&self.tm.edge(h_tm)).expect("tm_to_output_edges.count(edge(h_tm, tm))!=0");
        let same = self.tm.halfedge_e(key) == h_tm;
        let first = if self.reverse_patch_orientation { !same } else { same };
        if first {
            output.halfedge_e(value)
        } else {
            output.opposite(output.halfedge_e(value))
        }
    }

    /// face_graph_utils.h:1005-1012 / 1048-1055 `halfedges(f)`
    pub fn halfedges(&self, f: SM_Face_index, tm_to_output_edges: &HashMap<SM_Edge_index, SM_Edge_index>, output: &Surface_mesh) -> [SM_Halfedge_index; 3] {
        let h = self.tm.halfedge_f(f);
        if self.reverse_patch_orientation {
            [self.get_hedge(h, tm_to_output_edges, output), self.get_hedge(self.tm.prev(h), tm_to_output_edges, output), self.get_hedge(self.tm.next(h), tm_to_output_edges, output)]
        } else {
            [self.get_hedge(h, tm_to_output_edges, output), self.get_hedge(self.tm.next(h), tm_to_output_edges, output), self.get_hedge(self.tm.prev(h), tm_to_output_edges, output)]
        }
    }
}

/// face_graph_utils.h:1065-1302 `append_patches_to_triangle_mesh<reverse_patch_orientation>(output,
/// patches_to_append, patches, vpm_out, vpm_tm, edge_mark_map_out, edge_mark_map_in,
/// tm_to_output_edges, user_visitor)`: the patches of `patches.pm` (mesh `m`; `m_out` names the
/// output in the visitor's copy callbacks) set in
/// `patches_to_append` copied into `output` (their interior edges and vertices new, their shared
/// edges the polylines already imported), then the next / prev and vertex pointers linked
#[allow(clippy::too_many_arguments)]
pub fn append_patches_to_triangle_mesh<UV: User_visitor>(
    reverse_patch_orientation: bool,
    output: &mut Surface_mesh,
    patches_to_append: &[bool],
    patches: &mut Patch_container,
    m: usize,
    m_out: usize,
    edge_mark_map_out: &mut Option<Vec<bool>>,
    edge_mark_map_in: &Option<Vec<bool>>,
    tm_to_output_edges: &mut HashMap<SM_Edge_index, SM_Edge_index>,
    user_visitor: &mut UV,
) {
    let tm: &Surface_mesh = patches.pm;
    let helper = Triangle_mesh_extension_helper { reverse_patch_orientation, tm };

    let ids_of_patches_to_append: Vec<usize> = (0..patches_to_append.len()).filter(|&i| patches_to_append[i]).collect();

    let mut interior_vertex_halfedges: Vec<SM_Halfedge_index> = Vec::new();
    for &i in &ids_of_patches_to_append {
        patches.get(i);
        let patch = &patches.patches[i];
        //insert interior halfedges and create interior vertices
        for &h in &patch.interior_edges {
            user_visitor.before_edge_copy(h, m, m_out);
            let new_h = output.add_edge_empty();
            let new_edge = SM_Edge_index::from_halfedge(new_h);
            let ed = tm.edge(h);
            user_visitor.after_edge_copy(h, m, new_h, m_out);
            // copy the mark on input edge to the output edge
            copy_edge_mark(ed, new_edge, edge_mark_map_in, edge_mark_map_out);
            tm_to_output_edges.insert(ed, new_edge);
            output.set_face(new_h, SM_Face_index::null());
            output.set_face(output.opposite(new_h), SM_Face_index::null());

            //create a copy of interior vertices only once
            if tm.halfedge_v(tm.target(h)) == h && patch.interior_vertices.contains(&tm.target(h)) {
                user_visitor.before_vertex_copy(tm.target(h), m, m_out);
                let v = output.add_vertex_empty();
                output.set_halfedge_v(v, new_h);
                output.set_target(new_h, v);
                output.set_point(v, tm.point(tm.target(h)));
                user_visitor.after_vertex_copy(tm.target(h), m, v, m_out);
                interior_vertex_halfedges.push(new_h);
            }
            if tm.halfedge_v(tm.source(h)) == tm.opposite(h) && patch.interior_vertices.contains(&tm.source(h)) {
                user_visitor.before_vertex_copy(tm.source(h), m, m_out);
                let v = output.add_vertex_empty();
                let new_h_opp = output.opposite(new_h);
                output.set_halfedge_v(v, new_h_opp);
                output.set_target(new_h_opp, v);
                output.set_point(v, tm.point(tm.source(h)));
                user_visitor.after_vertex_copy(tm.source(h), m, v, m_out);
                interior_vertex_halfedges.push(new_h_opp);
            }
        }
    }

    for &i in &ids_of_patches_to_append {
        let patch = &patches.patches[i];
        //create faces and connect halfedges
        for &f in &patch.faces {
            let hedges = helper.halfedges(f, tm_to_output_edges, output);
            user_visitor.before_face_copy(f, m, m_out);
            let new_f = output.add_face_empty();
            user_visitor.after_face_copy(f, m, new_f, m_out);
            output.set_halfedge_f(new_f, hedges[0]);
            for k in 0..3 {
                output.set_next(hedges[k], hedges[(k + 1) % 3]);
                output.set_face(hedges[k], new_f);
            }
        }
    }

    // handle interior edges that are on the border of the mesh (face_graph_utils.h 1183-1228)
    let mut border_halfedges_source_to_link: Vec<SM_Halfedge_index> = Vec::new();
    let mut border_halfedges_target_to_link: Vec<SM_Halfedge_index> = Vec::new();
    for &i in &ids_of_patches_to_append {
        let patch = &patches.patches[i];
        for &h0 in &patch.interior_edges {
            let mut h = h0;
            if tm.is_border_edge(tm.edge(h)) {
                if !tm.is_border(h) {
                    h = tm.opposite(h);
                }
                let mut src = tm.source(h);
                let mut tgt = tm.target(h);
                if reverse_patch_orientation {
                    std::mem::swap(&mut src, &mut tgt);
                }
                if !patch.interior_vertices.contains(&src) {
                    border_halfedges_source_to_link.push(helper.get_hedge(h, tm_to_output_edges, output));
                }
                if !patch.interior_vertices.contains(&tgt) {
                    border_halfedges_target_to_link.push(helper.get_hedge(h, tm_to_output_edges, output));
                    continue; // since the next halfedge should not be in the same patch
                }
                // step (i)
                let h_out = helper.get_hedge(h, tm_to_output_edges, output);
                let h_out_next = if reverse_patch_orientation {
                    helper.get_hedge(tm.prev(h), tm_to_output_edges, output)
                } else {
                    helper.get_hedge(tm.next(h), tm_to_output_edges, output)
                };
                output.set_next(h_out, h_out_next);
            }
        }
    }
    // now the step (ii) we look for the candidate halfedge by turning around
    // the vertex in the direction of the interior of the patch
    for &h_out in &border_halfedges_target_to_link {
        let mut candidate = output.opposite(output.prev(output.opposite(h_out)));
        while !output.is_border(candidate) {
            candidate = output.opposite(output.prev(candidate));
        }
        output.set_next(h_out, candidate);
    }
    for &h_out in &border_halfedges_source_to_link {
        let mut candidate = output.opposite(output.next(output.opposite(h_out)));
        while !output.is_border(candidate) {
            candidate = output.opposite(output.next(candidate));
        }
        output.set_next(candidate, h_out);
    }

    // For all interior vertices, update the vertex pointer
    // of all but the vertex halfedge
    for &h_out in &interior_vertex_halfedges {
        let v = output.target(h_out);
        let mut next_around_vertex = h_out;
        loop {
            next_around_vertex = output.opposite(output.next(next_around_vertex));
            output.set_target(next_around_vertex, v);
            if h_out == next_around_vertex {
                break;
            }
        }
    }

    for &i in &ids_of_patches_to_append {
        let patch = &patches.patches[i];
        // For all patch boundary vertices, update the vertex pointer
        // of all but the vertex halfedge
        for &h in &patch.shared_edges {
            //check for a halfedge pointing inside an already imported patch
            let h_out = helper.get_hedge(h, tm_to_output_edges, output);
            // update the pointers on the target
            let mut next_around_target = h_out;
            let mut v = output.target(h_out);
            loop {
                next_around_target = output.opposite(output.next(next_around_target));
                output.set_target(next_around_target, v);
                if !(output.next(next_around_target) != SM_Halfedge_index::null() && next_around_target != h_out && !output.is_border(next_around_target)) {
                    break;
                }
            }
            // update the pointers on the source
            let mut next_around_source = output.prev(h_out);
            v = output.source(h_out);
            loop {
                output.set_target(next_around_source, v);
                next_around_source = output.prev(output.opposite(next_around_source));
                if !(next_around_source != SM_Halfedge_index::null() && next_around_source != output.opposite(h_out) && !output.is_border(next_around_source)) {
                    break;
                }
            }
        }
    }
}

/// The intersection polylines handed to [`fill_new_triangle_mesh`]
/// (Face_graph_output_builder.h:247-266 `Intersection_polylines`)
#[derive(Debug, Clone)]
pub struct Intersection_polylines {
    pub tm1: Vec<SM_Halfedge_index>,
    pub tm2: Vec<SM_Halfedge_index>,
    pub lengths: Vec<usize>,
    pub to_skip: Vec<bool>,
    pub to_skip_in_tm1: Vec<bool>,
    pub to_skip_in_tm2: Vec<bool>,
}

impl Intersection_polylines {
    /// Face_graph_output_builder.h:254-265 the constructor
    pub fn new(tm1_polylines: &[SM_Halfedge_index], tm2_polylines: &[SM_Halfedge_index], lengths: &[usize]) -> Self {
        let n = tm1_polylines.len();
        Intersection_polylines { tm1: tm1_polylines.to_vec(), tm2: tm2_polylines.to_vec(), lengths: lengths.to_vec(), to_skip: vec![false; n], to_skip_in_tm1: vec![false; n], to_skip_in_tm2: vec![false; n] }
    }
}

/// face_graph_utils.h:1304-1400 `fill_new_triangle_mesh(output, patches_of_tm1_to_import,
/// patches_of_tm2_to_import, patches_of_tm1, patches_of_tm2, reverse_orientation_of_patches_from_tm1,
/// reverse_orientation_of_patches_from_tm2, polylines, intersection_edges1, intersection_edges2,
/// vpm1, vpm2, vpm_out, edge_mark_map1, edge_mark_map2, edge_mark_map_out, output_shared_edges,
/// user_visitor)`
#[allow(clippy::too_many_arguments)]
pub fn fill_new_triangle_mesh<UV: User_visitor>(
    output: &mut Surface_mesh,
    patches_of_tm1_to_import: &[bool],
    patches_of_tm2_to_import: &[bool],
    patches_of_tm1: &mut Patch_container,
    patches_of_tm2: &mut Patch_container,
    reverse_orientation_of_patches_from_tm1: bool,
    reverse_orientation_of_patches_from_tm2: bool,
    polylines: &Intersection_polylines,
    intersection_edges1: &BTreeSet<SM_Edge_index>,
    intersection_edges2: &BTreeSet<SM_Edge_index>,
    edge_mark_map1: &Option<Vec<bool>>,
    edge_mark_map2: &Option<Vec<bool>>,
    edge_mark_map_out: &mut Option<Vec<bool>>,
    output_shared_edges: &mut Vec<SM_Edge_index>,
    user_visitor: &mut UV,
) {
    // this is the miminal number of edges that will be marked (intersection edge).
    output_shared_edges.reserve(polylines.lengths.iter().sum::<usize>());

    //add a polyline inside O for each intersection polyline
    let nb_polylines = polylines.lengths.len();
    let mut tm1_to_output_vertices: HashMap<SM_Vertex_index, SM_Vertex_index> = HashMap::new();
    let mut tm1_to_output_edges: HashMap<SM_Edge_index, SM_Edge_index> = HashMap::new();
    let mut tm2_to_output_edges: HashMap<SM_Edge_index, SM_Edge_index> = HashMap::new();

    for i in 0..nb_polylines {
        if !polylines.to_skip[i] {
            import_polyline(
                output,
                polylines.tm1[i],
                polylines.tm2[i],
                patches_of_tm1.pm,
                patches_of_tm2.pm,
                0,
                1,
                polylines.lengths[i],
                &mut tm1_to_output_edges,
                &mut tm2_to_output_edges,
                &mut tm1_to_output_vertices,
                intersection_edges1,
                intersection_edges2,
                output_shared_edges,
                user_visitor,
            );
        }
    }

    //import patches of tm1
    append_patches_to_triangle_mesh(reverse_orientation_of_patches_from_tm1, output, patches_of_tm1_to_import, patches_of_tm1, 0, OUTPUT_MESH, edge_mark_map_out, edge_mark_map1, &mut tm1_to_output_edges, user_visitor);

    //import patches from tm2
    append_patches_to_triangle_mesh(reverse_orientation_of_patches_from_tm2, output, patches_of_tm2_to_import, patches_of_tm2, 1, OUTPUT_MESH, edge_mark_map_out, edge_mark_map2, &mut tm2_to_output_edges, user_visitor);
}

/// face_graph_utils.h:150-187 `Node_vector_exact_vertex_point_map`: a vertex's exact point (its
/// node's, else its input point made exact)
pub fn node_vector_exact_vertex_point(v: SM_Vertex_index, tm: &Surface_mesh, node_ids: &HashMap<SM_Vertex_index, usize>, nodes: &Intersection_nodes) -> crate::exact_predicates_exact_constructions_kernel::lazy_3::Point_3 {
    match node_ids.get(&v) {
        None => Intersection_nodes::to_exact(&tm.point(v)),
        Some(&i) => nodes.exact_node(i),
    }
}

/// face_graph_utils.h:246-317 `Side_of_helper<TriangleMesh, Node_id_map, VertexPointMap,
/// NodeVector, Input_Kernel>::build_tree(tm, tree, node_ids, fid, vpm, node_vector)` (the input
/// kernel is Epick): the primitives are the faces of `tm` (`AABB_face_graph_triangle_primitive`'s
/// datum: target(h), target(next(h)), source(h) on the exact point map), each face's box from its
/// vertices' boxes (`get_v_box`: an input point, or the node's approximation); the tree is the
/// face walk of [`Side_of_triangle_mesh_exact`](crate::side_of_triangle_mesh::Side_of_triangle_mesh_exact)
pub fn side_of_helper_build_tree(tm: &Surface_mesh, node_ids: &HashMap<SM_Vertex_index, usize>, nodes: &Intersection_nodes) -> crate::side_of_triangle_mesh::Side_of_triangle_mesh_exact {
    let get_v_box = |v: SM_Vertex_index| -> [f64; 6] {
        match node_ids.get(&v) {
            None => {
                let p = tm.point(v);
                [p[0], p[1], p[2], p[0], p[1], p[2]]
            }
            Some(&i) => {
                let a = nodes.exact_node(i).approx();
                [a[0].inf(), a[1].inf(), a[2].inf(), a[0].sup(), a[1].sup(), a[2].sup()]
            }
        }
    };
    let add = |a: [f64; 6], b: [f64; 6]| [a[0].min(b[0]), a[1].min(b[1]), a[2].min(b[2]), a[3].max(b[3]), a[4].max(b[4]), a[5].max(b[5])];
    let mut triangles = Vec::with_capacity(tm.number_of_faces() as usize);
    for f in tm.faces() {
        let h = tm.halfedge_f(f);
        let bbox = add(add(get_v_box(tm.source(h)), get_v_box(tm.target(h))), get_v_box(tm.target(tm.next(h))));
        let pts = [tm.target(h), tm.target(tm.next(h)), tm.source(h)].map(|v| node_vector_exact_vertex_point(v, tm, node_ids, nodes).exact());
        triangles.push((pts, bbox));
    }
    crate::side_of_triangle_mesh::Side_of_triangle_mesh_exact::from_triangles(triangles)
}

/// face_graph_utils.h:118-128 `copy_edge_mark(g, edge_mark_map_in, edge_mark_map_out)`: every
/// marked edge of `g` marked in the output map (nothing when either map is `No_mark`)
pub fn copy_edge_mark_mesh(g: &Surface_mesh, edge_mark_map_in: &Option<Vec<bool>>, edge_mark_map_out: &mut Option<Vec<bool>>) {
    if edge_mark_map_in.is_none() || edge_mark_map_out.is_none() {
        return;
    }
    for ed in g.edges() {
        if get_edge_mark(edge_mark_map_in, ed) {
            put_edge_mark(edge_mark_map_out, ed, true);
        }
    }
}

/// face_graph_utils.h:1645-1721 `remove_patches(tm, patches_to_remove, patches, edge_mark_map)`
/// on patch descriptions extracted before `tm` changes (`patches`: the container's, every patch
/// in `patches_to_remove` initialised)
pub fn remove_patches(tm: &mut Surface_mesh, patches_to_remove: &[bool], patches: &[Patch_description], edge_mark_map: &mut Option<Vec<bool>>) {
    for i in (0..patches_to_remove.len()).filter(|&i| patches_to_remove[i]) {
        let patch = &patches[i];
        // put the halfedges on the boundary of the patch on the boundary of tm
        for &h in &patch.shared_edges {
            tm.set_face(h, SM_Face_index::null());
        }
        // set next/prev relationship of border halfedges
        for &h in &patch.shared_edges {
            let mut nxt = tm.next(h);
            while !tm.is_border(nxt) {
                nxt = tm.next(tm.opposite(nxt));
            }
            tm.set_next(h, nxt);
            tm.set_halfedge_v(tm.target(h), h);
        }
        // edges removed must be unmarked (unmark_edges, 60-76)
        for &h in &patch.interior_edges {
            put_edge_mark(edge_mark_map, tm.edge(h), false);
        }
        // a ccb of the patch that is not a cycle: fix the prev pointer of its first halfedge
        for &h0 in &patch.interior_edges {
            let mut h = h0;
            if tm.is_border_edge(tm.edge(h)) {
                if tm.is_border(h) {
                    h = tm.opposite(h);
                }
                if !patch.interior_vertices.contains(&tm.target(h)) {
                    let mut nxt = tm.next(h);
                    while !tm.is_border(nxt) {
                        nxt = tm.next(tm.opposite(nxt));
                    }
                    let prv = tm.prev(tm.opposite(h));
                    tm.set_next(prv, nxt);
                    tm.set_halfedge_v(tm.target(prv), prv);
                }
            }
        }
        //now remove the simplices
        for &h in &patch.interior_edges {
            tm.remove_edge(tm.edge(h));
        }
        for &f in &patch.faces {
            tm.remove_face(f);
        }
        for &v in &patch.interior_vertices {
            tm.remove_vertex(v);
        }
    }
}

/// face_graph_utils.h:1789-1829 `compute_border_edge_map(tm1, tm2, polylines, patches_of_tm1,
/// patches_of_tm2, tm2_edge_to_tm1_edge)`
pub fn compute_border_edge_map(tm1: &Surface_mesh, tm2: &Surface_mesh, polylines: &Intersection_polylines, is_intersection_edge1: &BTreeSet<SM_Edge_index>, is_intersection_edge2: &BTreeSet<SM_Edge_index>, tm2_edge_to_tm1_edge: &mut HashMap<SM_Edge_index, SM_Edge_index>) {
    let nb_polylines = polylines.lengths.len();
    for i in 0..nb_polylines {
        if polylines.to_skip[i] {
            continue;
        }
        let mut h1 = polylines.tm1[i];
        let mut h2 = polylines.tm2[i];
        let nb_segments = polylines.lengths[i];
        let mut k = 0usize;
        loop {
            // operator[]: the key as first inserted, the value replaced
            tm2_edge_to_tm1_edge.insert(tm2.edge(h2), tm1.edge(h1));
            k += 1;
            if k == nb_segments {
                break;
            }
            h2 = next_marked_halfedge_around_target_vertex(h2, tm2, is_intersection_edge2);
            h1 = next_marked_halfedge_around_target_vertex(h1, tm1, is_intersection_edge1);
        }
    }
}

/// face_graph_utils.h:1882-1969 `remove_unused_polylines(tm, patches_to_remove, patches)`
pub fn remove_unused_polylines(tm: &mut Surface_mesh, patches_to_remove: &[bool], patches: &[Patch_description]) {
    let mut vertices_to_remove: BTreeSet<SM_Vertex_index> = BTreeSet::new();
    let mut edges_to_remove: BTreeSet<SM_Edge_index> = BTreeSet::new();
    for i in (0..patches_to_remove.len()).filter(|&i| patches_to_remove[i]) {
        for &h in &patches[i].shared_edges {
            if tm.is_border(h) && tm.is_border(tm.opposite(h)) {
                vertices_to_remove.insert(tm.target(h));
                vertices_to_remove.insert(tm.source(h));
                edges_to_remove.insert(tm.edge(h));
            }
        }
    }

    let mut vertices_kept: Vec<SM_Vertex_index> = Vec::new();
    for &v in &vertices_to_remove {
        let mut to_remove = true;
        for h in tm.halfedges_around_target(tm.halfedge_v(v)) {
            if !tm.is_border(h) || !tm.is_border(tm.opposite(h)) {
                to_remove = false;
                tm.set_halfedge_v(v, h);
                break;
            }
        }
        if to_remove {
            tm.remove_vertex(v);
        } else {
            vertices_kept.push(v);
        }
    }

    for &v in &vertices_kept {
        let mut h = tm.halfedge_v(v);
        let mut start = SM_Halfedge_index::null();
        loop {
            let starter = h;
            while !tm.is_border(h) || tm.is_border(tm.opposite(h)) {
                h = tm.opposite(tm.next(h));
                if starter == h {
                    break; // it might happen that no update is required
                }
            }
            if !tm.is_border(h) || tm.is_border(tm.opposite(h)) {
                break;
            }
            let in_ = h;
            if start == SM_Halfedge_index::null() {
                start = in_;
            } else if start == in_ {
                break;
            }
            while tm.is_border(h) {
                h = tm.opposite(tm.next(h));
            }
            tm.set_next(in_, tm.opposite(h));
        }
    }

    for &e in &edges_to_remove {
        tm.remove_edge(e);
    }
}
