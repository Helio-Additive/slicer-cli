//! CGAL/boost/graph/Face_filtered_graph.h (CGAL 5.4): the view of a `Surface_mesh` restricted to
//! the faces of one patch, as MeshBoolean.cpp 305-334 uses it (`Face_filtered_graph<_EpicMesh>
//! segment_mesh(mesh)`, `set_selected_faces(id, segment_property_map)`, then `copy_face_graph`).
//! The default index maps of a `Surface_mesh` are its indices, so the selections are bitsets over
//! the indices of the underlying mesh (removed elements included).

use crate::surface_mesh::{Point_3, SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

/// Face_filtered_graph.h:82-680 `struct Face_filtered_graph<Graph>`
pub struct Face_filtered_graph<'a> {
    _graph: &'a Surface_mesh,
    selected_faces: Vec<bool>,
    selected_vertices: Vec<bool>,
    selected_halfedges: Vec<bool>,
}

impl<'a> Face_filtered_graph<'a> {
    /// Face_filtered_graph.h:155-170 `Face_filtered_graph(const Graph& graph)`: nothing selected
    pub fn new(graph: &'a Surface_mesh) -> Self {
        Face_filtered_graph {
            _graph: graph,
            selected_faces: vec![false; graph.num_faces() as usize],
            selected_vertices: vec![false; graph.num_vertices() as usize],
            selected_halfedges: vec![false; graph.num_halfedges() as usize],
        }
    }

    /// `graph()`
    pub fn graph(&self) -> &Surface_mesh {
        self._graph
    }

    /// Face_filtered_graph.h:449-476 `set_selected_faces(face_patch_id, face_patch_index_map)`: the
    /// faces whose patch id (`face_patch_index_map[f.idx()]`) is `face_patch_id`, their halfedges and
    /// the opposite ones, their vertices
    pub fn set_selected_faces(&mut self, face_patch_id: usize, face_patch_index_map: &[usize]) {
        let g = self._graph;
        self.selected_faces = vec![false; g.num_faces() as usize];
        self.selected_vertices = vec![false; g.num_vertices() as usize];
        self.selected_halfedges = vec![false; g.num_halfedges() as usize];
        for fd in g.faces() {
            if face_patch_index_map[fd.idx() as usize] == face_patch_id {
                self.selected_faces[fd.idx() as usize] = true;
                for hd in g.halfedges_around_face(g.halfedge_f(fd)) {
                    self.selected_halfedges[hd.idx() as usize] = true;
                    self.selected_halfedges[g.opposite(hd).idx() as usize] = true;
                    self.selected_vertices[g.target(hd).idx() as usize] = true;
                }
            }
        }
        // reset_indices(): the index maps of the view are not used by the callers ported here
    }

    /// Face_filtered_graph.h:562-565 `is_in_cc(face_descriptor)`
    pub fn is_in_cc_f(&self, f: SM_Face_index) -> bool {
        self.selected_faces[f.idx() as usize]
    }
    /// Face_filtered_graph.h:567-570 `is_in_cc(vertex_descriptor)`
    pub fn is_in_cc_v(&self, v: SM_Vertex_index) -> bool {
        self.selected_vertices[v.idx() as usize]
    }
    /// Face_filtered_graph.h:572-575 `is_in_cc(halfedge_descriptor)`
    pub fn is_in_cc_h(&self, h: SM_Halfedge_index) -> bool {
        self.selected_halfedges[h.idx() as usize]
    }
    /// Face_filtered_graph.h:577-580 `is_in_cc(edge_descriptor)`
    pub fn is_in_cc_e(&self, e: SM_Edge_index) -> bool {
        self.selected_halfedges[self._graph.halfedge_e(e).idx() as usize]
    }

    /// Face_filtered_graph.h:886-900 `vertices(w)`: the selected ones in the mesh's order
    pub fn vertices(&self) -> Vec<SM_Vertex_index> {
        self._graph.vertices().filter(|v| self.is_in_cc_v(*v)).collect()
    }
    /// Face_filtered_graph.h:903-917 `edges(w)`
    pub fn edges(&self) -> Vec<SM_Edge_index> {
        self._graph.edges().filter(|e| self.is_in_cc_e(*e)).collect()
    }
    /// Face_filtered_graph.h:1110-1124 `halfedges(w)`
    pub fn halfedges(&self) -> Vec<SM_Halfedge_index> {
        self._graph.halfedges().filter(|h| self.is_in_cc_h(*h)).collect()
    }
    /// Face_filtered_graph.h:1169-1183 `faces(w)`
    pub fn faces(&self) -> Vec<SM_Face_index> {
        self._graph.faces().filter(|f| self.is_in_cc_f(*f)).collect()
    }

    /// Face_filtered_graph.h:973-978 `halfedge(e, w)`
    pub fn halfedge_e(&self, e: SM_Edge_index) -> SM_Halfedge_index {
        self._graph.halfedge_e(e)
    }

    /// Face_filtered_graph.h:985-1001 `halfedge(v, w)`: the first selected halfedge around `v`
    /// from the mesh's own
    pub fn halfedge_v(&self, v: SM_Vertex_index) -> SM_Halfedge_index {
        let g = self._graph;
        let h = g.halfedge_v(v);
        let mut hcirc = h;
        loop {
            if self.is_in_cc_h(hcirc) {
                return hcirc;
            }
            hcirc = g.opposite(g.next(hcirc));
            if hcirc == h {
                break;
            }
        }
        SM_Halfedge_index::null()
    }

    /// Face_filtered_graph.h:1021-1028 `opposite(h, w)`
    pub fn opposite(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self._graph.opposite(h)
    }
    /// Face_filtered_graph.h:1033-1040 `source(h, w)`
    pub fn source(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self._graph.source(h)
    }
    /// Face_filtered_graph.h:1045-1052 `target(h, w)`
    pub fn target(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self._graph.target(h)
    }

    /// Face_filtered_graph.h:1057-1076 `next(h, w)`: the mesh's next when selected, else the next
    /// selected halfedge turning around the target
    pub fn next(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        let g = self._graph;
        if self.is_in_cc_h(g.next(h)) {
            return g.next(h);
        }
        let mut candidate = g.next(h);
        loop {
            candidate = g.next(g.opposite(candidate));
            if self.is_in_cc_h(candidate) {
                break;
            }
        }
        candidate
    }

    /// Face_filtered_graph.h:1081-1100 `prev(h, w)`
    pub fn prev(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        let g = self._graph;
        if self.is_in_cc_h(g.prev(h)) {
            return g.prev(h);
        }
        let mut candidate = g.prev(h);
        loop {
            candidate = g.prev(g.opposite(candidate));
            if self.is_in_cc_h(candidate) {
                break;
            }
        }
        candidate
    }

    /// Face_filtered_graph.h:1139-1152 `face(h, w)`: the null face for a border halfedge of the mesh
    /// or one whose face is not selected
    pub fn face(&self, h: SM_Halfedge_index) -> SM_Face_index {
        let g = self._graph;
        if g.face(h) == Surface_mesh::null_face() {
            Surface_mesh::null_face()
        } else if self.is_in_cc_f(g.face(h)) {
            g.face(h)
        } else {
            Surface_mesh::null_face()
        }
    }

    /// Face_filtered_graph.h:1156-1163 `halfedge(f, w)`
    pub fn halfedge_f(&self, f: SM_Face_index) -> SM_Halfedge_index {
        self._graph.halfedge_f(f)
    }

    /// boost/graph/helpers.h `is_border(h, g)`: `face(h, g) == null_face()`
    pub fn is_border_h(&self, h: SM_Halfedge_index) -> bool {
        self.face(h) == Surface_mesh::null_face()
    }

    /// `get(vertex_point, w)`: the mesh's points
    pub fn point(&self, v: SM_Vertex_index) -> Point_3 {
        self._graph.point(v)
    }
}
