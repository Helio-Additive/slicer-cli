//! CGAL/boost/graph/copy_face_graph.h (CGAL 5.4): `copy_face_graph(sm, tm, np1, np2)` from a
//! `Surface_mesh`, or a `Face_filtered_graph` of one, into a `Surface_mesh` of the same kernel
//! (MeshBoolean.cpp 334 copies a segment of the mesh into an empty `_EpicMesh`; the point conversion
//! `Cartesian_converter<Epick, Epick>` is the identity). The target is not cleared.

use super::face_filtered_graph::Face_filtered_graph;
use crate::surface_mesh::{Point_3, SM_Edge_index, SM_Face_index, SM_Halfedge_index, SM_Vertex_index, Surface_mesh};

/// What `copy_face_graph_impl` reads of its source through the BGL free functions (`edges`,
/// `faces`, `halfedges`, `halfedge`, `opposite`, `next`, `prev`, `source`, `target`, `is_border`,
/// `get(vertex_point)`): a `Surface_mesh`, or a `Face_filtered_graph` of one (MeshBoolean.cpp 334)
pub trait Source_graph {
    fn sg_edges(&self) -> Vec<SM_Edge_index>;
    fn sg_faces(&self) -> Vec<SM_Face_index>;
    fn sg_halfedges(&self) -> Vec<SM_Halfedge_index>;
    fn sg_halfedge_e(&self, e: SM_Edge_index) -> SM_Halfedge_index;
    fn sg_halfedge_v(&self, v: SM_Vertex_index) -> SM_Halfedge_index;
    fn sg_halfedge_f(&self, f: SM_Face_index) -> SM_Halfedge_index;
    fn sg_opposite(&self, h: SM_Halfedge_index) -> SM_Halfedge_index;
    fn sg_next(&self, h: SM_Halfedge_index) -> SM_Halfedge_index;
    fn sg_prev(&self, h: SM_Halfedge_index) -> SM_Halfedge_index;
    fn sg_source(&self, h: SM_Halfedge_index) -> SM_Vertex_index;
    fn sg_target(&self, h: SM_Halfedge_index) -> SM_Vertex_index;
    fn sg_is_border(&self, h: SM_Halfedge_index) -> bool;
    fn sg_point(&self, v: SM_Vertex_index) -> Point_3;
    /// the size of a halfedge property map (`dynamic_halfedge_property_t`): the underlying mesh's
    /// number of halfedges
    fn sg_num_halfedges(&self) -> usize;
    /// boost/graph/iterator.h `halfedges_around_face(h, g)`: `h`, `next(h)`, ... until `h`
    fn sg_halfedges_around_face(&self, h: SM_Halfedge_index) -> Vec<SM_Halfedge_index> {
        let mut out = Vec::new();
        let mut pos = h;
        loop {
            out.push(pos);
            pos = self.sg_next(pos);
            if pos == h {
                break;
            }
        }
        out
    }
}

impl Source_graph for Surface_mesh {
    fn sg_edges(&self) -> Vec<SM_Edge_index> {
        self.edges().collect()
    }
    fn sg_faces(&self) -> Vec<SM_Face_index> {
        self.faces().collect()
    }
    fn sg_halfedges(&self) -> Vec<SM_Halfedge_index> {
        self.halfedges().collect()
    }
    fn sg_halfedge_e(&self, e: SM_Edge_index) -> SM_Halfedge_index {
        self.halfedge_e(e)
    }
    fn sg_halfedge_v(&self, v: SM_Vertex_index) -> SM_Halfedge_index {
        self.halfedge_v(v)
    }
    fn sg_halfedge_f(&self, f: SM_Face_index) -> SM_Halfedge_index {
        self.halfedge_f(f)
    }
    fn sg_opposite(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.opposite(h)
    }
    fn sg_next(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.next(h)
    }
    fn sg_prev(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.prev(h)
    }
    fn sg_source(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self.source(h)
    }
    fn sg_target(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self.target(h)
    }
    fn sg_is_border(&self, h: SM_Halfedge_index) -> bool {
        self.is_border_h(h)
    }
    fn sg_point(&self, v: SM_Vertex_index) -> Point_3 {
        self.point(v)
    }
    fn sg_num_halfedges(&self) -> usize {
        self.num_halfedges() as usize
    }
}

impl<'a> Source_graph for Face_filtered_graph<'a> {
    fn sg_edges(&self) -> Vec<SM_Edge_index> {
        self.edges()
    }
    fn sg_faces(&self) -> Vec<SM_Face_index> {
        self.faces()
    }
    fn sg_halfedges(&self) -> Vec<SM_Halfedge_index> {
        self.halfedges()
    }
    fn sg_halfedge_e(&self, e: SM_Edge_index) -> SM_Halfedge_index {
        self.halfedge_e(e)
    }
    fn sg_halfedge_v(&self, v: SM_Vertex_index) -> SM_Halfedge_index {
        self.halfedge_v(v)
    }
    fn sg_halfedge_f(&self, f: SM_Face_index) -> SM_Halfedge_index {
        self.halfedge_f(f)
    }
    fn sg_opposite(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.opposite(h)
    }
    fn sg_next(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.next(h)
    }
    fn sg_prev(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.prev(h)
    }
    fn sg_source(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self.source(h)
    }
    fn sg_target(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self.target(h)
    }
    fn sg_is_border(&self, h: SM_Halfedge_index) -> bool {
        self.is_border_h(h)
    }
    fn sg_point(&self, v: SM_Vertex_index) -> Point_3 {
        self.point(v)
    }
    fn sg_num_halfedges(&self) -> usize {
        self.graph().num_halfedges() as usize
    }
}

/// The pairs the output iterators of `vertex_to_vertex_output_iterator`,
/// `halfedge_to_halfedge_output_iterator` and `face_to_face_output_iterator` receive, in order
#[derive(Debug, Default, Clone)]
pub struct Copy_maps {
    pub v2v: Vec<(SM_Vertex_index, SM_Vertex_index)>,
    pub h2h: Vec<(SM_Halfedge_index, SM_Halfedge_index)>,
    pub f2f: Vec<(SM_Face_index, SM_Face_index)>,
}

pub mod internal {
    use super::*;

    /// copy_face_graph.h:34-212 `internal::copy_face_graph_impl(sm, tm, v2v, h2h, f2f, sm_vpm,
    /// tm_vpm)`
    pub fn copy_face_graph_impl<S: Source_graph>(sm: &S, tm: &mut Surface_mesh, maps: &mut Copy_maps) {
        // dynamic_halfedge_property_t<tm_halfedge_descriptor> on sm: default the null halfedge
        let mut hs_to_ht: Vec<SM_Halfedge_index> = vec![SM_Halfedge_index::null(); sm.sg_num_halfedges()];

        let mut tm_border_halfedges: Vec<SM_Halfedge_index> = Vec::new();
        let mut sm_border_halfedges: Vec<SM_Halfedge_index> = Vec::new();

        let tm_null_face = Surface_mesh::null_face();
        let tm_null_vertex = Surface_mesh::null_vertex();

        // reserve(tm, ...): capacity only

        let mut new_edges: Vec<SM_Halfedge_index> = Vec::new(); // tm edges by their first halfedge
        let sm_edges = sm.sg_edges();
        for sm_e in sm_edges {
            let tm_h = tm.add_edge_empty();
            new_edges.push(tm_h);
            let sm_h = sm.sg_halfedge_e(sm_e);
            let sm_h_opp = sm.sg_opposite(sm_h);
            let tm_h_opp = tm.opposite(tm_h);

            tm.set_next(tm_h, tm_h);
            tm.set_next(tm_h_opp, tm_h_opp);

            hs_to_ht[sm_h.idx() as usize] = tm_h;
            hs_to_ht[sm_h_opp.idx() as usize] = tm_h_opp;
            maps.h2h.push((sm_h, tm_h));
            maps.h2h.push((sm_h_opp, tm_h_opp));

            if sm.sg_is_border(sm_h) {
                tm_border_halfedges.push(tm_h);
                sm_border_halfedges.push(sm_h);
                tm.set_face(tm_h, tm_null_face);
            }

            if sm.sg_is_border(sm_h_opp) {
                tm_border_halfedges.push(tm_h_opp);
                sm_border_halfedges.push(sm_h_opp);
                tm.set_face(tm_h_opp, tm_null_face);
            }

            //create a copy of interior vertices only once
            let sm_h_src = sm.sg_source(sm_h);
            let sm_h_tgt = sm.sg_target(sm_h);
            if sm.sg_halfedge_v(sm_h_tgt) == sm_h {
                let tm_h_tgt = tm.add_vertex_empty();
                maps.v2v.push((sm_h_tgt, tm_h_tgt));
                tm.set_halfedge_v(tm_h_tgt, tm_h);
                tm.set_target(tm_h, tm_h_tgt);
                tm.set_point(tm_h_tgt, sm.sg_point(sm_h_tgt));
            } else {
                tm.set_target(tm_h, tm_null_vertex);
            }
            if sm.sg_halfedge_v(sm_h_src) == sm_h_opp {
                let tm_h_src = tm.add_vertex_empty();
                maps.v2v.push((sm_h_src, tm_h_src));
                tm.set_halfedge_v(tm_h_src, tm_h_opp);
                tm.set_target(tm_h_opp, tm_h_src);
                tm.set_point(tm_h_src, sm.sg_point(sm_h_src));
            } else {
                tm.set_target(tm_h_opp, tm_null_vertex);
            }
        }
        //create faces and connect halfedges
        let sm_faces = sm.sg_faces();
        for sm_f in sm_faces {
            let tm_f = tm.add_face_empty();
            maps.f2f.push((sm_f, tm_f));

            let sm_h_i = sm.sg_halfedge_f(sm_f);
            let mut tm_h_prev = hs_to_ht[sm.sg_prev(sm_h_i).idx() as usize];
            tm.set_halfedge_f(tm_f, tm_h_prev);

            for sm_h in sm.sg_halfedges_around_face(sm_h_i) {
                let tm_h = hs_to_ht[sm_h.idx() as usize];
                tm.set_next(tm_h_prev, tm_h);
                tm.set_face(tm_h, tm_f);
                tm_h_prev = tm_h;
            }
        }

        // update next/prev of tm border halfedges
        let nb_border_hedges = tm_border_halfedges.len();
        for i in 0..nb_border_hedges {
            let mut tm_h = tm_border_halfedges[i];

            if tm.next(tm_h) != tm_h {
                continue; //already set
            }

            let mut tm_h_prev = tm_h;
            for sm_h in sm.sg_halfedges_around_face(sm.sg_next(sm_border_halfedges[i])) {
                tm_h = hs_to_ht[sm_h.idx() as usize];
                tm.set_next(tm_h_prev, tm_h);
                tm_h_prev = tm_h;
            }
        }

        // update halfedge vertex of all but the vertex halfedge
        let tm_vertices: Vec<_> = tm.vertices().collect();
        for v in tm_vertices {
            let h = tm.halfedge_v(v);
            if h == SM_Halfedge_index::null() {
                continue;
            }
            let mut next_around_vertex = h;
            loop {
                next_around_vertex = tm.opposite(tm.next(next_around_vertex));
                tm.set_target(next_around_vertex, v);
                if h == next_around_vertex {
                    break;
                }
            }
        }

        // detect if there are some non-manifold umbrellas and fix missing halfedge target pointers
        let mut k = 0usize;
        while k < new_edges.len() {
            let e = new_edges[k];
            if tm.target(e) == tm_null_vertex || tm.source(e) == tm_null_vertex {
                // dynamic_halfedge_property_t<sm_halfedge_descriptor> on tm
                let mut ht_to_hs: Vec<SM_Halfedge_index> = vec![SM_Halfedge_index::null(); tm.num_halfedges() as usize];
                let sm_halfedges = sm.sg_halfedges();
                for hs in sm_halfedges {
                    ht_to_hs[hs_to_ht[hs.idx() as usize].idx() as usize] = hs;
                }

                while k < new_edges.len() {
                    let mut nh_t = new_edges[k];
                    for _ in 0..2 {
                        if tm.target(nh_t) == tm_null_vertex {
                            // we recover tm_v using the halfedge associated to the target vertex of
                            // the halfedge in sm corresponding to nh_t. This is working because we
                            // set the vertex halfedge pointer to the "same" halfedges.
                            let hs = ht_to_hs[nh_t.idx() as usize];
                            let tm_v = tm.target(hs_to_ht[sm.sg_halfedge_v(sm.sg_target(hs)).idx() as usize]);
                            for ht in tm.halfedges_around_target(nh_t) {
                                tm.set_target(ht, tm_v);
                            }
                        }
                        nh_t = tm.opposite(nh_t);
                    }
                    k += 1;
                }
                break;
            }
            k += 1;
        }
    }
}

/// copy_face_graph.h:313-346 `copy_face_graph(sm, tm, np1, np2)` with the output-iterator named
/// parameters of np1 collected into the returned maps
pub fn copy_face_graph<S: Source_graph>(sm: &S, tm: &mut Surface_mesh) -> Copy_maps {
    let mut maps = Copy_maps::default();
    internal::copy_face_graph_impl(sm, tm, &mut maps);
    maps
}
