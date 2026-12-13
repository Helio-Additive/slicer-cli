//! mcut's include/mcut/internal/hmesh.h and source/hmesh.cpp: the half-edge mesh (`hmesh_t`) the
//! whole kernel works on, with its descriptors and its array iterators that skip removed elements.
//!
//! hmesh.cpp is compiled with `ENABLE_EDGE_DESCRIPTOR_TRICK 1` (hmesh.cpp 28): a halfedge's opposite
//! is `h ^ 1` and its edge `h / 2`. `MCUT_ASSERT` is empty in the engine's build (utils.h 80, no
//! `MCUT_DEBUG_BUILD`), so nothing here checks what the asserts check. Removal only marks an
//! element: it goes to a free list that `add_*` takes from (the oldest slot first).

use crate::math::Vec3;

/// hmesh.h `descriptor_t_::index_type`
pub type index_type = u32;

macro_rules! descriptor {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        /// (hmesh.h 36-152: an `unsigned int`, `UINT_MAX` = null; `operator<` and `==` on the value).
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub index_type);
        impl Default for $name {
            /// hmesh.h: the default constructor is the null descriptor
            fn default() -> Self {
                $name(index_type::MAX)
            }
        }
        impl $name {
            /// hmesh.h 48-52, `descriptor_t_::reset`
            pub fn reset(&mut self) {
                self.0 = index_type::MAX;
            }
            /// hmesh.h 54-58, `descriptor_t_::is_valid`
            pub fn is_valid(&self) -> bool {
                self.0 != index_type::MAX
            }
            /// `operator index_type`
            pub fn idx(&self) -> usize {
                self.0 as usize
            }
        }
    };
}
descriptor!(halfedge_descriptor_t, "hmesh.h 154-169, `halfedge_descriptor_t`");
descriptor!(edge_descriptor_t, "hmesh.h 171-186, `edge_descriptor_t`");
descriptor!(face_descriptor_t, "hmesh.h 188-203, `face_descriptor_t`");
descriptor!(vertex_descriptor_t, "hmesh.h 205-220, `vertex_descriptor_t`");

/// hmesh.h `vd_t`
pub type vd_t = vertex_descriptor_t;
/// hmesh.h `hd_t`
pub type hd_t = halfedge_descriptor_t;
/// hmesh.h `ed_t`
pub type ed_t = edge_descriptor_t;
/// hmesh.h `fd_t`
pub type fd_t = face_descriptor_t;

/// hmesh.h 233-243, `halfedge_data_t`
#[derive(Debug, Clone, Default, PartialEq)]
pub struct halfedge_data_t {
    /// target vertex
    pub t: vertex_descriptor_t,
    /// face
    pub f: face_descriptor_t,
    /// opposite halfedge
    pub o: halfedge_descriptor_t,
    /// next halfedge
    pub n: halfedge_descriptor_t,
    /// previous halfedge
    pub p: halfedge_descriptor_t,
    /// edge
    pub e: edge_descriptor_t,
}

/// hmesh.h 245-247, `edge_data_t`
#[derive(Debug, Clone, Default, PartialEq)]
pub struct edge_data_t {
    /// primary halfedge (even idx)
    pub h: halfedge_descriptor_t,
}

/// hmesh.h 249-251, `face_data_t`
#[derive(Debug, Clone, Default, PartialEq)]
pub struct face_data_t {
    pub m_halfedges: Vec<halfedge_descriptor_t>,
}

/// hmesh.h 253-256, `vertex_data_t`
#[derive(Debug, Clone, Default, PartialEq)]
pub struct vertex_data_t {
    /// geometry coordinates
    pub p: Vec3,
    /// ... which point to vertex
    pub m_halfedges: Vec<halfedge_descriptor_t>,
}

/// hmesh.h 278-460, `hmesh_t`
#[derive(Debug, Clone, Default, PartialEq)]
pub struct hmesh_t {
    m_vertices: Vec<vertex_data_t>,
    m_edges: Vec<edge_data_t>,
    m_halfedges: Vec<halfedge_data_t>,
    m_faces: Vec<face_data_t>,
    m_faces_removed: Vec<face_descriptor_t>,
    m_edges_removed: Vec<edge_descriptor_t>,
    m_halfedges_removed: Vec<halfedge_descriptor_t>,
    m_vertices_removed: Vec<vertex_descriptor_t>,
}

/// An element kind of `hmesh_t` (the template argument `V` of hmesh.h's `array_iterator_t<V>` and
/// the `id_<...>` overloads of `get_removed_elements` / `elements_begin_`).
pub trait hmesh_element: Copy + PartialEq {
    /// the descriptor of raw index `i`
    fn from_raw(i: u32) -> Self;
    /// the raw index
    fn raw(&self) -> u32;
    /// `m_<elements>.size()`
    fn array_len(m: &hmesh_t) -> usize;
    /// hmesh.cpp 1186-1204, `get_removed_elements(id_<...>)`
    fn removed(m: &hmesh_t) -> &Vec<Self>;
}

macro_rules! element {
    ($d:ident, $arr:ident, $rem:ident) => {
        impl hmesh_element for $d {
            fn from_raw(i: u32) -> Self {
                $d(i)
            }
            fn raw(&self) -> u32 {
                self.0
            }
            fn array_len(m: &hmesh_t) -> usize {
                m.$arr.len()
            }
            fn removed(m: &hmesh_t) -> &Vec<Self> {
                &m.$rem
            }
        }
    };
}
element!(vertex_descriptor_t, m_vertices, m_vertices_removed);
element!(edge_descriptor_t, m_edges, m_edges_removed);
element!(halfedge_descriptor_t, m_halfedges, m_halfedges_removed);
element!(face_descriptor_t, m_faces, m_faces_removed);

/// hmesh.h 466-577, `array_iterator_t<V>`: a `std::vector<...>::const_iterator` (here its raw
/// index) and the mesh; `*it` is the descriptor of the raw index, `++it` skips removed elements.
#[derive(Debug, Clone, Copy)]
pub struct array_iterator_t<'a, D: hmesh_element> {
    mesh_ptr: &'a hmesh_t,
    /// the position in the element array (the base `const_iterator`)
    pub pos: usize,
    _d: std::marker::PhantomData<D>,
}

/// hmesh.h `vertex_array_iterator_t`
pub type vertex_array_iterator_t<'a> = array_iterator_t<'a, vertex_descriptor_t>;
/// hmesh.h `edge_array_iterator_t`
pub type edge_array_iterator_t<'a> = array_iterator_t<'a, edge_descriptor_t>;
/// hmesh.h `halfedge_array_iterator_t`
pub type halfedge_array_iterator_t<'a> = array_iterator_t<'a, halfedge_descriptor_t>;
/// hmesh.h `face_array_iterator_t`
pub type face_array_iterator_t<'a> = array_iterator_t<'a, face_descriptor_t>;

impl<'a, D: hmesh_element> PartialEq for array_iterator_t<'a, D> {
    fn eq(&self, other: &Self) -> bool {
        self.pos == other.pos
    }
}

impl<'a, D: hmesh_element> array_iterator_t<'a, D> {
    /// hmesh.h 483-487, `array_iterator_t(it, mesh)`
    pub fn new(pos: usize, mesh: &'a hmesh_t) -> Self {
        array_iterator_t { mesh_ptr: mesh, pos, _d: std::marker::PhantomData }
    }
    /// hmesh.h 489-492, `get_mesh_ptr`
    pub fn get_mesh_ptr(&self) -> &'a hmesh_t {
        self.mesh_ptr
    }
    /// hmesh.h 494-499, `operator*`: the raw index from `cbegin(false)`
    pub fn deref(&self) -> D {
        let raw_index = self.pos - self.cbegin(false).pos;
        D::from_raw(raw_index as u32)
    }
    /// hmesh.h 501-526, `operator++`
    pub fn inc(&mut self) -> &mut Self {
        self.pos = self.mesh_ptr.iterator_increment::<D>(self.pos);
        self
    }
    /// hmesh.h 528-550, `operator+=`: a raw shift, then on past removed elements
    pub fn add_assign(&mut self, n: isize) -> &mut Self {
        self.pos = (self.pos as isize + n) as usize; // raw ptr shift (i.e. ignoring that there may be removed elements)
        let mut reached_end = *self == self.cend();
        let mut cur_elem_is_removed = self.mesh_ptr.is_removed_elem(self.deref());
        while !reached_end && cur_elem_is_removed {
            self.pos += 1;
            let raw_descriptor = self.deref().raw();
            cur_elem_is_removed = self.mesh_ptr.is_removed_elem(D::from_raw(raw_descriptor));
            if !cur_elem_is_removed {
                break;
            }
            reached_end = *self == self.cend();
        }
        self
    }
    /// the random-access iterator's `operator-` (a raw difference)
    pub fn sub(&self, other: &Self) -> isize {
        self.pos as isize - other.pos as isize
    }
    /// hmesh.h 552-571 and hmesh.cpp 33-78, `cend`
    pub fn cend(&self) -> Self {
        Self::new(D::array_len(self.mesh_ptr), self.mesh_ptr)
    }
    /// hmesh.cpp 33-78, `cbegin(account_for_removed_elems)`
    pub fn cbegin(&self, account_for_removed_elems: bool) -> Self {
        self.mesh_ptr.elements_begin_::<D>(account_for_removed_elems)
    }
}

/// hmesh.h 581-598, `std::distance` specialised for `edge_array_iterator_t`: the raw distance less
/// the removed edges in the range.
pub fn distance_edges(first: edge_array_iterator_t, last: edge_array_iterator_t) -> isize {
    let it = first;
    let mut dist = last.sub(&first);
    let r = it.get_mesh_ptr().count_removed_elements_in_range(&first, &last);
    if r > 0 {
        dist -= r as isize;
    }
    dist
}

impl hmesh_t {
    /// hmesh.cpp 84-86
    pub fn new() -> Self {
        Self::default()
    }

    /// hmesh.cpp 92-95
    pub fn null_vertex() -> vertex_descriptor_t {
        vertex_descriptor_t::default()
    }
    /// hmesh.cpp 97-100
    pub fn null_halfedge() -> halfedge_descriptor_t {
        halfedge_descriptor_t::default()
    }
    /// hmesh.cpp 102-105
    pub fn null_edge() -> edge_descriptor_t {
        edge_descriptor_t::default()
    }
    /// hmesh.cpp 107-110
    pub fn null_face() -> face_descriptor_t {
        face_descriptor_t::default()
    }

    /// hmesh.cpp 115-118
    pub fn number_of_vertices(&self) -> i32 {
        self.number_of_internal_vertices() - self.number_of_vertices_removed()
    }
    /// hmesh.cpp 120-123
    pub fn number_of_edges(&self) -> i32 {
        self.number_of_internal_edges() - self.number_of_edges_removed()
    }
    /// hmesh.cpp 125-128
    pub fn number_of_halfedges(&self) -> i32 {
        self.number_of_internal_halfedges() - self.number_of_halfedges_removed()
    }
    /// hmesh.cpp 130-133
    pub fn number_of_faces(&self) -> i32 {
        self.number_of_internal_faces() - self.number_of_faces_removed()
    }

    /// hmesh.cpp 135-142: the target of the stored opposite
    pub fn source(&self, h: halfedge_descriptor_t) -> vertex_descriptor_t {
        let hd = &self.m_halfedges[h.idx()];
        let ohd = &self.m_halfedges[hd.o.idx()]; // opposite
        ohd.t
    }
    /// hmesh.cpp 144-150
    pub fn target(&self, h: halfedge_descriptor_t) -> vertex_descriptor_t {
        self.m_halfedges[h.idx()].t
    }
    /// hmesh.cpp 152-162 (ENABLE_EDGE_DESCRIPTOR_TRICK)
    pub fn opposite(&self, h: halfedge_descriptor_t) -> halfedge_descriptor_t {
        halfedge_descriptor_t(if h.0 % 2 == 0 { h.0.wrapping_add(1) } else { h.0 - 1 })
    }
    /// hmesh.cpp 164-170
    pub fn prev(&self, h: halfedge_descriptor_t) -> halfedge_descriptor_t {
        self.m_halfedges[h.idx()].p
    }
    /// hmesh.cpp 172-178
    pub fn next(&self, h: halfedge_descriptor_t) -> halfedge_descriptor_t {
        self.m_halfedges[h.idx()].n
    }
    /// hmesh.cpp 180-188
    pub fn set_next(&mut self, h: halfedge_descriptor_t, nxt: halfedge_descriptor_t) {
        self.m_halfedges[h.idx()].n = nxt;
        self.set_previous(nxt, h);
    }
    /// hmesh.cpp 190-197
    pub fn set_previous(&mut self, h: halfedge_descriptor_t, prev: halfedge_descriptor_t) {
        self.m_halfedges[h.idx()].p = prev;
    }
    /// hmesh.cpp 199-209 (ENABLE_EDGE_DESCRIPTOR_TRICK)
    pub fn edge(&self, h: halfedge_descriptor_t) -> edge_descriptor_t {
        edge_descriptor_t(h.0 / 2)
    }
    /// hmesh.cpp 211-217
    pub fn face(&self, h: halfedge_descriptor_t) -> face_descriptor_t {
        self.m_halfedges[h.idx()].f
    }
    /// hmesh.cpp 219-242, `vertex(e, v)` (ENABLE_EDGE_DESCRIPTOR_TRICK)
    pub fn vertex_of_edge(&self, e: edge_descriptor_t, v: i32) -> vertex_descriptor_t {
        self.target(halfedge_descriptor_t(e.0.wrapping_mul(2).wrapping_add(v as u32)))
    }
    /// hmesh.cpp 244-248, `is_border(h)`
    pub fn is_border(&self, h: halfedge_descriptor_t) -> bool {
        self.face(h) == Self::null_face()
    }
    /// hmesh.cpp 250-259, `is_border(e)`
    pub fn is_border_edge(&self, e: edge_descriptor_t) -> bool {
        let h0 = self.halfedge_of_edge(e, 0);
        let h1 = self.halfedge_of_edge(e, 1);
        self.is_border(h0) || self.is_border(h1)
    }
    /// hmesh.cpp 261-285, `halfedge(e, i)` (ENABLE_EDGE_DESCRIPTOR_TRICK)
    pub fn halfedge_of_edge(&self, e: edge_descriptor_t, i: i32) -> halfedge_descriptor_t {
        halfedge_descriptor_t(e.0.wrapping_mul(2).wrapping_add(i as u32))
    }
    /// hmesh.cpp 289-340, `halfedge(s, t, strict_check)`: the first halfedge into `s` whose edge
    /// also has a halfedge into `t`, or its opposite; without `strict_check` only one with a face.
    pub fn halfedge(&self, s: vertex_descriptor_t, t: vertex_descriptor_t, strict_check: bool) -> halfedge_descriptor_t {
        let s_halfedges = &self.m_vertices[s.idx()].m_halfedges;
        let t_halfedges = &self.m_vertices[t.idx()].m_halfedges;

        let mut t_edges = vec![edge_descriptor_t::default(); t_halfedges.len()];
        let mut counter = 0usize;
        for i in t_halfedges.iter() {
            let e = self.edge(*i);
            t_edges[counter] = e;
            counter += 1;
        }

        let mut result = Self::null_halfedge();
        for i in s_halfedges.iter() {
            let s_edge = self.edge(*i);
            if t_edges.iter().any(|x| *x == s_edge) {
                // belong to same edge?
                // check if we need to return the opposite halfedge
                if !(self.source(*i) == s && self.target(*i) == t) {
                    let h = self.opposite(*i);
                    if strict_check || self.face(h) != Self::null_face() {
                        result = h;
                    }
                } else if strict_check || self.face(*i) != Self::null_face() {
                    result = *i; // assume source(*i) and target(*i) match "s" and "t"
                }
                break;
            }
        }
        result
    }
    /// hmesh.cpp 342-346, `edge(s, t, strict_check)`
    pub fn edge_between(&self, s: vertex_descriptor_t, t: vertex_descriptor_t, strict_check: bool) -> edge_descriptor_t {
        let h = self.halfedge(s, t, strict_check);
        if h == Self::null_halfedge() {
            Self::null_edge()
        } else {
            self.edge(h)
        }
    }

    /// hmesh.cpp 348-354, `add_vertex(const vec3&)`
    pub fn add_vertex(&mut self, point: &Vec3) -> vertex_descriptor_t {
        self.add_vertex_xyz(point[0], point[1], point[2])
    }
    /// hmesh.cpp 356-388, `add_vertex(x, y, z)`: the oldest removed slot first
    pub fn add_vertex_xyz(&mut self, x: f64, y: f64, z: f64) -> vertex_descriptor_t {
        let vd;
        let reusing_removed_descr = !self.m_vertices_removed.is_empty();
        if reusing_removed_descr {
            vd = self.m_vertices_removed.remove(0); // take the oldest unused slot
        } else {
            vd = vertex_descriptor_t(self.number_of_vertices() as u32);
            self.m_vertices.push(vertex_data_t::default());
        }
        let data = &mut self.m_vertices[vd.idx()];
        data.p[0] = x;
        data.p[1] = y;
        data.p[2] = z;
        vd
    }

    /// hmesh.cpp 390-505, `add_edge(v0, v1)`: two halfedges and an edge, each from its free list
    /// if it has one; returns the halfedge whose target is `v1`.
    pub fn add_edge(&mut self, v0: vertex_descriptor_t, v1: vertex_descriptor_t) -> halfedge_descriptor_t {
        // primary halfedge(0) of edge
        let mut h0_idx = halfedge_descriptor_t(self.number_of_halfedges() as u32);
        let reusing_removed_h0_descr = !self.m_halfedges_removed.is_empty();
        if reusing_removed_h0_descr {
            h0_idx = self.m_halfedges_removed.remove(0);
        }
        if !reusing_removed_h0_descr {
            self.m_halfedges.push(halfedge_data_t::default());
        }

        // second halfedge(1) of edge
        let mut h1_idx = halfedge_descriptor_t(self.number_of_halfedges() as u32);
        let reusing_removed_h1_descr = !self.m_halfedges_removed.is_empty();
        if reusing_removed_h1_descr {
            h1_idx = self.m_halfedges_removed.remove(0);
        }
        if !reusing_removed_h1_descr {
            self.m_halfedges.push(halfedge_data_t::default());
        }

        // edge
        let mut e_idx = edge_descriptor_t(self.number_of_edges() as u32);
        let reusing_removed_edge_descr = !self.m_edges_removed.is_empty();
        let edge_slot;
        if reusing_removed_edge_descr {
            e_idx = self.m_edges_removed.remove(0);
            edge_slot = e_idx.idx();
        } else {
            self.m_edges.push(edge_data_t::default());
            edge_slot = self.m_edges.len() - 1; // &m_edges.back()
        }

        // update incidence information
        self.m_edges[edge_slot].h = h0_idx; // even/primary halfedge

        {
            let halfedge0_data = &mut self.m_halfedges[h0_idx.idx()];
            halfedge0_data.t = v1; // target vertex of h0
            halfedge0_data.o = h1_idx;
            halfedge0_data.e = e_idx;
        }
        {
            let halfedge1_data = &mut self.m_halfedges[h1_idx.idx()];
            halfedge1_data.t = v0; // target vertex of h1
            halfedge1_data.o = h0_idx;
            halfedge1_data.e = e_idx;
        }

        // update vertex incidence
        let v0_data = &mut self.m_vertices[v0.idx()];
        if !v0_data.m_halfedges.contains(&h1_idx) {
            v0_data.m_halfedges.push(h1_idx); // halfedge whose target is v0
        }
        let v1_data = &mut self.m_vertices[v1.idx()];
        if !v1_data.m_halfedges.contains(&h0_idx) {
            v1_data.m_halfedges.push(h0_idx); // halfedge whose target is v1
        }

        h0_idx // return halfedge whose target is v1
    }

    /// hmesh.cpp 507-629, `add_face(vi)`: null_face if an edge already has a face on this side
    /// (the halfedges, edges and slot taken until then stay as they are).
    pub fn add_face(&mut self, vi: &[vertex_descriptor_t]) -> face_descriptor_t {
        let face_vertex_count = vi.len() as i32;
        let face_count = self.number_of_faces();
        let mut new_face_data = face_data_t::default();
        let mut new_face_idx = face_descriptor_t(face_count as u32);
        let reusing_removed_face_descr = !self.m_faces_removed.is_empty();
        if reusing_removed_face_descr {
            new_face_idx = self.m_faces_removed.remove(0); // slot is going to be used again
        }

        // face_data_ptr = reusing ? &m_faces[new_face_idx] : &new_face_data
        macro_rules! face_data_ptr {
            () => {
                if reusing_removed_face_descr {
                    &mut self.m_faces[new_face_idx.idx()]
                } else {
                    &mut new_face_data
                }
            };
        }
        face_data_ptr!().m_halfedges.clear();
        face_data_ptr!().m_halfedges.reserve(face_vertex_count as usize);

        for i in 0..face_vertex_count {
            let v0 = vi[i as usize]; // i.e. src
            let v1 = vi[((i + 1) % face_vertex_count) as usize]; // i.e. tgt

            let mut v1_h = self.halfedge(v0, v1, true);
            let connecting_edge_exists = v1_h != Self::null_halfedge();
            if !connecting_edge_exists {
                // there exists no edge between v0 and v1, so we create it
                v1_h = self.add_edge(v0, v1);
            }

            if self.m_halfedges[v1_h.idx()].f != Self::null_face() {
                return Self::null_face(); // face is incident to a non-manifold edge
            }

            self.m_halfedges[v1_h.idx()].f = new_face_idx; // associate halfedge with face
            face_data_ptr!().m_halfedges.push(v1_h);
        }

        if !reusing_removed_face_descr {
            self.m_faces.push(new_face_data.clone());
        }

        // update halfedges (next halfedge)
        let halfedges = if reusing_removed_face_descr { self.m_faces[new_face_idx.idx()].m_halfedges.clone() } else { new_face_data.m_halfedges };
        let num_halfedges = halfedges.len();
        for i in 0..num_halfedges {
            let h = halfedges[i];
            let nh = halfedges[(i + 1) % num_halfedges];
            self.set_next(h, nh);
        }

        new_face_idx
    }

    /// hmesh.cpp 631-664, `is_insertable(vi)`
    pub fn is_insertable(&self, vi: &[vertex_descriptor_t]) -> bool {
        let face_vertex_count = vi.len() as i32;
        for i in 0..face_vertex_count {
            let v0 = vi[i as usize];
            let v1 = vi[((i + 1) % face_vertex_count) as usize];
            // halfedge from v0 to v1
            let v1_h = self.halfedge(v0, v1, false);
            let connecting_edge_exists = v1_h != Self::null_halfedge();
            if connecting_edge_exists && self.m_halfedges[v1_h.idx()].f != Self::null_face() {
                return false; // face is incident to a non-manifold edge
            }
        }
        true
    }

    /// hmesh.cpp 666-672, `vertex(vd)`
    pub fn vertex(&self, vd: vertex_descriptor_t) -> &Vec3 {
        &self.m_vertices[vd.idx()].p
    }

    /// hmesh.cpp 674-681
    pub fn get_num_vertices_around_face(&self, f: face_descriptor_t) -> u32 {
        self.get_halfedges_around_face(f).len() as u32
    }

    /// hmesh.cpp 683-698, `get_vertices_around_face(f, prepend_offset)`
    pub fn get_vertices_around_face(&self, f: face_descriptor_t, prepend_offset: u32) -> Vec<vertex_descriptor_t> {
        let halfedges_on_face = self.get_halfedges_around_face(f);
        let mut vertex_descriptors = vec![vertex_descriptor_t::default(); halfedges_on_face.len()];
        for (i, h) in halfedges_on_face.iter().enumerate() {
            vertex_descriptors[i] = vertex_descriptor_t(prepend_offset.wrapping_add(self.target(*h).0));
        }
        vertex_descriptors
    }

    /// hmesh.cpp 700-711, `get_vertices_around_face(out, f, prepend_offset)`
    pub fn get_vertices_around_face_into(&self, vertex_descriptors: &mut Vec<vertex_descriptor_t>, f: face_descriptor_t, prepend_offset: u32) {
        let halfedges_on_face = self.get_halfedges_around_face(f);
        vertex_descriptors.resize(halfedges_on_face.len(), vertex_descriptor_t::default());
        for (i, h) in halfedges_on_face.iter().enumerate() {
            vertex_descriptors[i] = vertex_descriptor_t(prepend_offset.wrapping_add(self.target(*h).0));
        }
    }

    /// hmesh.cpp 713-726, `get_vertices_around_vertex(v)`: the sources of the halfedges into `v`
    pub fn get_vertices_around_vertex(&self, v: vertex_descriptor_t) -> Vec<vertex_descriptor_t> {
        let halfedges = self.get_halfedges_around_vertex(v);
        let mut out = vec![vertex_descriptor_t::default(); halfedges.len()];
        for (counter, h) in halfedges.iter().enumerate() {
            out[counter] = self.source(*h);
        }
        out
    }

    /// hmesh.cpp 728-739, `get_vertices_around_vertex(out, v)` (appends)
    pub fn get_vertices_around_vertex_into(&self, vertices_around_vertex: &mut Vec<vertex_descriptor_t>, v: vertex_descriptor_t) {
        let halfedges = self.get_halfedges_around_vertex(v);
        vertices_around_vertex.reserve(halfedges.len());
        for h in halfedges.iter() {
            vertices_around_vertex.push(self.source(*h));
        }
    }

    /// hmesh.cpp 741-746
    pub fn get_halfedges_around_face(&self, f: face_descriptor_t) -> &Vec<halfedge_descriptor_t> {
        &self.m_faces[f.idx()].m_halfedges
    }

    /// hmesh.cpp 748-772, `get_faces_around_face(f, halfedges_around_face_)`: the faces of the
    /// stored opposites, in the face's halfedge order (repeats kept)
    pub fn get_faces_around_face(&self, f: face_descriptor_t, halfedges_around_face_: Option<&Vec<halfedge_descriptor_t>>) -> Vec<face_descriptor_t> {
        let mut faces_around_face = Vec::new();
        self.get_faces_around_face_into(&mut faces_around_face, f, halfedges_around_face_);
        faces_around_face
    }

    /// hmesh.cpp 774-797, `get_faces_around_face(out, f, halfedges_around_face_)` (clears `out`)
    pub fn get_faces_around_face_into(&self, faces_around_face: &mut Vec<face_descriptor_t>, f: face_descriptor_t, halfedges_around_face_: Option<&Vec<halfedge_descriptor_t>>) {
        faces_around_face.clear();
        let halfedges_on_face = match halfedges_around_face_ {
            Some(v) => v,
            None => self.get_halfedges_around_face(f),
        };
        for h in halfedges_on_face.iter() {
            let hd = &self.m_halfedges[h.idx()];
            if hd.o != Self::null_halfedge() {
                let ohd = &self.m_halfedges[hd.o.idx()];
                if ohd.f != Self::null_face() {
                    faces_around_face.push(ohd.f);
                }
            }
        }
    }

    /// hmesh.cpp 799-827
    pub fn get_num_faces_around_face(&self, f: face_descriptor_t, halfedges_around_face_: Option<&Vec<halfedge_descriptor_t>>) -> u32 {
        let mut num_faces_around_face = 0u32;
        let halfedges_on_face = match halfedges_around_face_ {
            Some(v) => v,
            None => self.get_halfedges_around_face(f),
        };
        for h in halfedges_on_face.iter() {
            let hd = &self.m_halfedges[h.idx()];
            if hd.o != Self::null_halfedge() {
                let ohd = &self.m_halfedges[hd.o.idx()];
                if ohd.f != Self::null_face() {
                    num_faces_around_face += 1;
                }
            }
        }
        num_faces_around_face
    }

    /// hmesh.cpp 829-836: the halfedges whose target is `v`
    pub fn get_halfedges_around_vertex(&self, v: vertex_descriptor_t) -> &Vec<halfedge_descriptor_t> {
        &self.m_vertices[v.idx()].m_halfedges
    }

    /// hmesh.cpp 838-904, `vertices_begin` / `edges_begin` / `halfedges_begin` / `faces_begin`:
    /// the first element not removed (or the first raw one)
    pub fn elements_begin_<D: hmesh_element>(&self, account_for_removed_elems: bool) -> array_iterator_t<'_, D> {
        let len = D::array_len(self);
        let mut it = 0usize;
        if account_for_removed_elems {
            let mut index = 0u32;
            while it != len && {
                let r = self.is_removed_elem(D::from_raw(index));
                index += 1;
                r
            } {
                it += 1; // shift the pointer to the first valid mesh element
            }
        }
        array_iterator_t::new(it, self)
    }
    /// hmesh.cpp 838-848
    pub fn vertices_begin(&self, account_for_removed_elems: bool) -> vertex_array_iterator_t<'_> {
        self.elements_begin_(account_for_removed_elems)
    }
    /// hmesh.cpp 850-853
    pub fn vertices_end(&self) -> vertex_array_iterator_t<'_> {
        array_iterator_t::new(self.m_vertices.len(), self)
    }
    /// hmesh.cpp 855-865
    pub fn edges_begin(&self, account_for_removed_elems: bool) -> edge_array_iterator_t<'_> {
        self.elements_begin_(account_for_removed_elems)
    }
    /// hmesh.cpp 867-870
    pub fn edges_end(&self) -> edge_array_iterator_t<'_> {
        array_iterator_t::new(self.m_edges.len(), self)
    }
    /// hmesh.cpp 872-882
    pub fn halfedges_begin(&self, account_for_removed_elems: bool) -> halfedge_array_iterator_t<'_> {
        self.elements_begin_(account_for_removed_elems)
    }
    /// hmesh.cpp 884-887
    pub fn halfedges_end(&self) -> halfedge_array_iterator_t<'_> {
        array_iterator_t::new(self.m_halfedges.len(), self)
    }
    /// hmesh.cpp 889-899
    pub fn faces_begin(&self, account_for_removed_elems: bool) -> face_array_iterator_t<'_> {
        self.elements_begin_(account_for_removed_elems)
    }
    /// hmesh.cpp 901-904
    pub fn faces_end(&self) -> face_array_iterator_t<'_> {
        array_iterator_t::new(self.m_faces.len(), self)
    }

    /// hmesh.h 501-526, `array_iterator_t::operator++` on a raw position: on to the next element
    /// that is not removed, or the end.
    fn iterator_increment<D: hmesh_element>(&self, mut pos: usize) -> usize {
        let len = D::array_len(self);
        loop {
            pos += 1;
            let reached_end = pos == len;
            let mut cur_elem_is_removed = false;
            if !reached_end {
                let raw_descriptor = D::from_raw(pos as u32);
                cur_elem_is_removed = self.is_removed_elem(raw_descriptor);
                if !cur_elem_is_removed {
                    break;
                }
            }
            if !(cur_elem_is_removed && !reached_end) {
                break;
            }
        }
        pos
    }

    /// hmesh.cpp 906-963, `remove_face(f)`: frees the face's halfedges from it and from their
    /// next / previous links (the halfedges stay)
    pub fn remove_face(&mut self, f: face_descriptor_t) {
        let fd_halfedges = self.m_faces[f.idx()].m_halfedges.clone();
        let mut face_vertices: Vec<vertex_descriptor_t> = Vec::new(); // ... that are used by face

        // disassociate halfedges
        for it in fd_halfedges.iter() {
            self.m_halfedges[it.idx()].f = Self::null_face();

            let hn = self.m_halfedges[it.idx()].n;
            if hn != Self::null_halfedge() {
                // disassociate "next"
                self.m_halfedges[hn.idx()].p = Self::null_halfedge();
                self.m_halfedges[it.idx()].n = Self::null_halfedge();
            }

            let hp = self.m_halfedges[it.idx()].p;
            if hp != Self::null_halfedge() {
                // disassociate "previous"
                self.m_halfedges[hp.idx()].n = Self::null_halfedge();
                self.m_halfedges[it.idx()].p = Self::null_halfedge();
            }

            face_vertices.push(self.m_halfedges[it.idx()].t);
        }
        let _ = face_vertices;
        self.m_faces_removed.push(f);
    }

    /// hmesh.cpp 965-1014, `remove_halfedge(h)`: unlinks next, opposite, previous and the target
    /// vertex's incidence
    pub fn remove_halfedge(&mut self, h: halfedge_descriptor_t) {
        let hn = self.m_halfedges[h.idx()].n;
        if hn != Self::null_halfedge() {
            // disassociate next
            self.m_halfedges[hn.idx()].p = Self::null_halfedge();
            self.m_halfedges[h.idx()].n = Self::null_halfedge();
        }

        let ho = self.m_halfedges[h.idx()].o;
        if ho != Self::null_halfedge() {
            // disassociate opposite
            self.m_halfedges[ho.idx()].o = Self::null_halfedge();
            self.m_halfedges[h.idx()].o = Self::null_halfedge();
        }

        let hp = self.m_halfedges[h.idx()].p;
        if hp != Self::null_halfedge() {
            // disassociate previous
            self.m_halfedges[hp.idx()].n = Self::null_halfedge();
            self.m_halfedges[h.idx()].p = Self::null_halfedge();
        }

        // disassociate target vertex
        let t = self.m_halfedges[h.idx()].t;
        let htd = &mut self.m_vertices[t.idx()];
        // MCUT_ASSERT(hIter != end) holds for a halfedge not yet removed
        let pos = htd.m_halfedges.iter().position(|x| *x == h).expect("hmesh.cpp 1009: the halfedge is in its target's list");
        htd.m_halfedges.remove(pos); // remove association

        self.m_halfedges_removed.push(h);
    }

    /// hmesh.cpp 1016-1041, `remove_edge(e, remove_halfedges)`
    pub fn remove_edge(&mut self, e: edge_descriptor_t, remove_halfedges: bool) {
        let eh = self.m_edges[e.idx()].h;
        let halfedges = [eh, self.opposite(eh)]; // both halfedges incident to edge must be disassociated
        for h in halfedges {
            // disassociate halfedge
            self.m_halfedges[h.idx()].e = Self::null_edge();
            if remove_halfedges {
                self.remove_halfedge(h);
            }
        }
        self.m_edges[e.idx()].h = Self::null_halfedge(); // we are removing the edge so every associated data element must be nullified
        self.m_edges_removed.push(e);
    }

    /// hmesh.cpp 1043-1052, `remove_vertex(v)`
    pub fn remove_vertex(&mut self, v: vertex_descriptor_t) {
        self.m_vertices_removed.push(v);
    }

    /// hmesh.cpp 1054-1071, `remove_elements()`: every face, edge (with its halfedges), halfedge
    /// and vertex not yet removed, in array order
    pub fn remove_elements(&mut self) {
        let mut i = self.faces_begin(true).pos;
        while i != self.m_faces.len() {
            self.remove_face(face_descriptor_t(i as u32));
            i = self.iterator_increment::<face_descriptor_t>(i);
        }
        let mut i = self.edges_begin(true).pos;
        while i != self.m_edges.len() {
            self.remove_edge(edge_descriptor_t(i as u32), true);
            i = self.iterator_increment::<edge_descriptor_t>(i);
        }
        let mut i = self.halfedges_begin(true).pos;
        while i != self.m_halfedges.len() {
            self.remove_halfedge(halfedge_descriptor_t(i as u32));
            i = self.iterator_increment::<halfedge_descriptor_t>(i);
        }
        let mut i = self.vertices_begin(true).pos;
        while i != self.m_vertices.len() {
            self.remove_vertex(vertex_descriptor_t(i as u32));
            i = self.iterator_increment::<vertex_descriptor_t>(i);
        }
    }

    /// hmesh.cpp 1073-1091, `reset()`
    pub fn reset(&mut self) {
        *self = hmesh_t::default();
    }

    /// hmesh.cpp 1093-1096
    pub fn number_of_internal_faces(&self) -> i32 {
        self.m_faces.len() as i32
    }
    /// hmesh.cpp 1098-1101
    pub fn number_of_internal_edges(&self) -> i32 {
        self.m_edges.len() as i32
    }
    /// hmesh.cpp 1103-1106
    pub fn number_of_internal_halfedges(&self) -> i32 {
        self.m_halfedges.len() as i32
    }
    /// hmesh.cpp 1108-1111
    pub fn number_of_internal_vertices(&self) -> i32 {
        self.m_vertices.len() as i32
    }
    /// hmesh.cpp 1114-1117
    pub fn number_of_vertices_removed(&self) -> i32 {
        self.m_vertices_removed.len() as i32
    }
    /// hmesh.cpp 1119-1122
    pub fn number_of_edges_removed(&self) -> i32 {
        self.m_edges_removed.len() as i32
    }
    /// hmesh.cpp 1124-1127
    pub fn number_of_halfedges_removed(&self) -> i32 {
        self.m_halfedges_removed.len() as i32
    }
    /// hmesh.cpp 1129-1132
    pub fn number_of_faces_removed(&self) -> i32 {
        self.m_faces_removed.len() as i32
    }

    /// hmesh.cpp 1134-1152, the four `is_removed` overloads (a linear search of the free list)
    pub fn is_removed_elem<D: hmesh_element>(&self, d: D) -> bool {
        D::removed(self).iter().any(|x| *x == d)
    }
    /// hmesh.cpp 1134-1137
    pub fn is_removed_face(&self, f: face_descriptor_t) -> bool {
        self.is_removed_elem(f)
    }
    /// hmesh.cpp 1139-1142
    pub fn is_removed_edge(&self, e: edge_descriptor_t) -> bool {
        self.is_removed_elem(e)
    }
    /// hmesh.cpp 1144-1147
    pub fn is_removed_halfedge(&self, h: halfedge_descriptor_t) -> bool {
        self.is_removed_elem(h)
    }
    /// hmesh.cpp 1149-1152
    pub fn is_removed_vertex(&self, v: vertex_descriptor_t) -> bool {
        self.is_removed_elem(v)
    }

    /// hmesh.cpp 1154-1157
    pub fn reserve_for_additional_vertices(&mut self, n: u32) {
        let want = self.number_of_internal_vertices() as usize + n as usize;
        self.m_vertices.reserve(want.saturating_sub(self.m_vertices.len()));
    }
    /// hmesh.cpp 1159-1162
    pub fn reserve_for_additional_edges(&mut self, n: u32) {
        let want = self.number_of_internal_edges() as usize + n as usize;
        self.m_edges.reserve(want.saturating_sub(self.m_edges.len()));
    }
    /// hmesh.cpp 1164-1167
    pub fn reserve_for_additional_halfedges(&mut self, n: u32) {
        let want = self.number_of_internal_halfedges() as usize + n as usize;
        self.m_halfedges.reserve(want.saturating_sub(self.m_halfedges.len()));
    }
    /// hmesh.cpp 1169-1172
    pub fn reserve_for_additional_faces(&mut self, n: u32) {
        let want = self.number_of_internal_faces() as usize + n as usize;
        self.m_faces.reserve(want.saturating_sub(self.m_faces.len()));
    }
    /// hmesh.cpp 1174-1184
    pub fn reserve_for_additional_elements(&mut self, n: u32) {
        let nv = n;
        self.reserve_for_additional_vertices(nv);
        let nf = nv.wrapping_mul(2);
        self.reserve_for_additional_faces(nf);
        let ne = ((3.0 / 2.0) * nf as f64) as u32;
        self.reserve_for_additional_edges(ne);
        let nh = ne.wrapping_mul(2);
        self.reserve_for_additional_halfedges(nh);
    }

    /// hmesh.h 401-422, `count_removed_elements_in_range(start, end)`
    pub fn count_removed_elements_in_range<D: hmesh_element>(&self, start: &array_iterator_t<D>, end: &array_iterator_t<D>) -> u32 {
        let n_ = end.sub(start) as u32 as i64; // length including removed elements
        if n_ == 0 {
            return 0;
        }
        let start_ = start.sub(&self.elements_begin_::<D>(false)) as u32;
        let mut n = 0u32;
        for elem_descr in D::removed(self).iter() {
            let descr = elem_descr.raw();
            if descr >= start_ && descr <= start_.wrapping_add((n_ - 1) as u32) {
                n += 1;
            }
        }
        n
    }

    /// hmesh.cpp 1206-1209
    pub fn get_removed_vertices(&self) -> &Vec<vertex_descriptor_t> {
        &self.m_vertices_removed
    }
    /// hmesh.cpp 1211-1214
    pub fn get_removed_edges(&self) -> &Vec<edge_descriptor_t> {
        &self.m_edges_removed
    }
    /// hmesh.cpp 1216-1219
    pub fn get_removed_halfedges(&self) -> &Vec<halfedge_descriptor_t> {
        &self.m_halfedges_removed
    }
    /// hmesh.cpp 1221-1224
    pub fn get_removed_faces(&self) -> &Vec<face_descriptor_t> {
        &self.m_faces_removed
    }

    /// The raw element arrays, for tests that compare the whole state with the library's.
    pub fn raw_state(&self) -> (&[vertex_data_t], &[edge_data_t], &[halfedge_data_t], &[face_data_t]) {
        (&self.m_vertices, &self.m_edges, &self.m_halfedges, &self.m_faces)
    }

    /// A mesh with the given raw element arrays and free lists (the inverse of [`hmesh_t::raw_state`]
    /// plus the removed lists), for tests that rebuild a mesh the library left with removed
    /// elements.
    #[allow(clippy::too_many_arguments)]
    pub fn from_raw_state(
        vertices: Vec<vertex_data_t>,
        edges: Vec<edge_data_t>,
        halfedges: Vec<halfedge_data_t>,
        faces: Vec<face_data_t>,
        faces_removed: Vec<face_descriptor_t>,
        edges_removed: Vec<edge_descriptor_t>,
        halfedges_removed: Vec<halfedge_descriptor_t>,
        vertices_removed: Vec<vertex_descriptor_t>,
    ) -> Self {
        hmesh_t {
            m_vertices: vertices,
            m_edges: edges,
            m_halfedges: halfedges,
            m_faces: faces,
            m_faces_removed: faces_removed,
            m_edges_removed: edges_removed,
            m_halfedges_removed: halfedges_removed,
            m_vertices_removed: vertices_removed,
        }
    }
}

/// `std::ostream << double` with the stream's defaults (precision 6, no format flags), i.e.
/// `printf("%g")`: the shortest of the fixed and the scientific form of six significant digits,
/// trailing zeros dropped.
fn ostream_double(v: f64) -> String {
    if v.is_nan() {
        return "nan".to_string();
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf".to_string() } else { "inf".to_string() };
    }
    if v == 0.0 {
        return if v.is_sign_negative() { "-0".to_string() } else { "0".to_string() };
    }
    fn strip(s: &str) -> &str {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.')
        } else {
            s
        }
    }
    // the exponent of the value rounded to six significant digits decides the form
    let e = format!("{:.5e}", v);
    let (mantissa, exponent) = e.split_once('e').expect("an exponent");
    let x: i32 = exponent.parse().expect("an exponent");
    if !(-4..6).contains(&x) {
        format!("{}e{}{:02}", strip(mantissa), if x < 0 { '-' } else { '+' }, x.abs())
    } else {
        strip(&format!("{:.*}", (5 - x) as usize, v)).to_string()
    }
}

/// hmesh.cpp 1246-1306, `write_off(fpath, mesh)`: the mesh as an OFF file: the header, the
/// vertex and face counts (the edge count is written as 0), every vertex's coordinates through
/// `ostream << double`, every face's vertex count and vertices, each followed by a space.
pub fn write_off(fpath: &str, mesh: &hmesh_t) {
    use std::fmt::Write as _;

    let mut outfile = String::new();

    //
    // file header
    //
    outfile.push_str("OFF\n");

    //
    // #vertices, #faces, #edges
    //
    writeln!(outfile, "{} {} {}", mesh.number_of_vertices(), mesh.number_of_faces(), 0 /*mesh.number_of_edges()*/).unwrap();

    //
    // vertices
    //
    let mut iter = mesh.vertices_begin(true);
    while iter != mesh.vertices_end() {
        let point = mesh.vertex(iter.deref());
        writeln!(outfile, "{} {} {}", ostream_double(point[0]), ostream_double(point[1]), ostream_double(point[2])).unwrap();
        iter.inc();
    }

    //
    // faces
    //
    let mut iter = mesh.faces_begin(true);
    while iter != mesh.faces_end() {
        let vertices_around_face = mesh.get_vertices_around_face(iter.deref(), 0);

        write!(outfile, "{} ", vertices_around_face.len()).unwrap();

        for i in vertices_around_face.iter() {
            write!(outfile, "{} ", i.0).unwrap();
        }
        outfile.push_str(" \n");
        iter.inc();
    }

    // `std::ofstream outfile(fpath); if (!outfile.is_open()) { printf(...); std::exit(1); }`
    if std::fs::write(fpath, outfile.as_bytes()).is_err() {
        println!("error: could not open file: {}", fpath);
        std::process::exit(1);
    }
}

#[cfg(test)]
mod ostream_double_tests {
    use super::ostream_double;

    #[test]
    fn test_ostream_double_is_printf_g() {
        // printf("%g") of the same values
        for (v, s) in [
            (0.0, "0"),
            (-0.0, "-0"),
            (1.0, "1"),
            (-2.5, "-2.5"),
            (0.1, "0.1"),
            (123456.0, "123456"),
            (1234567.0, "1.23457e+06"),
            (999999.5, "1e+06"),
            (0.0001, "0.0001"),
            (0.00001, "1e-05"),
            (0.000123456789, "0.000123457"),
            (3.141592653589793, "3.14159"),
            (-1.5e-10, "-1.5e-10"),
            (1e100, "1e+100"),
            (12.5000001, "12.5"),
            (99999.96, "100000"),
            (0.5, "0.5"),
        ] {
            assert_eq!(ostream_double(v), s, "{v:?}");
        }
    }
}
