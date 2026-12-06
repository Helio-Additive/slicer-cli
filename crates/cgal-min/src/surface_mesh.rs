//! CGAL/Surface_mesh/Surface_mesh.h (with the Euler `add_face` of CGAL/boost/graph/Euler_operations.h
//! and the walks of CGAL/boost/graph/helpers.h and iterator.h): `CGAL::Surface_mesh<Epick::Point_3>`,
//! the halfedge mesh libslic3r's TextureToColor, MeshBoolean and CutSurface units build.
//!
//! Moved here in R1037 from libslic3r's `texture_to_color/cgal_utils.rs`, which re-exports it as
//! `CGALMesh` (CgalUtils.hpp:18). That port was written from the CGAL 6.1.1 source; the pin builds
//! CGAL 5.4. Re-checked against 5.4 in R1038 (Surface_mesh/Surface_mesh.h and
//! boost/graph/Euler_operations.h of both versions compared line by line): `add_vertex` (5.4:931-
//! 960), `add_edge` (962-1000), `add_face()` (1002-1017), `add_face(v0, v1, v2)` (1029-1034, a
//! `boost::array` in 5.4), `Euler::add_face` (Euler_operations.h:694-890, 6.1.1 adds only a
//! precondition), `halfedge(source, target)` (1748-1762), `is_border` (1813-1830), `is_isolated`
//! (1892-1896) and `adjust_incoming_halfedge` (2117-2135) have the same bodies. The one difference is
//! in the per-element `is_valid` (5.4:1531-1600): 5.4 does not test `has_valid_index` first, so for an
//! index past the arrays it reads out of bounds (undefined behaviour); the port keeps 6.1.1's test
//! and answers false there. For every index in range the two agree.
//!
//! FIDELITY-NOTE: the struct holds the connectivity arrays of `Surface_mesh` (`vconn_`, `hconn_`,
//! `fconn_`, `vpoint_`) and the members the ported units call, each following the CGAL source named
//! at it: building (`add_vertex`, `add_edge`, `add_face`, which is `CGAL::Euler::add_face`), walking
//! (`halfedge`, `next`, `opposite`, the circulators) and the validity tests. Missing: removal of
//! elements, the free lists and garbage collection (`is_removed` reads the removed flags only a mesh
//! built by `from_connectivity` carries) and property maps other than the vertex point. The indices
//! a mesh built by libslic3r's `trimesh_to_cgal` gives its vertices, halfedges and faces are those of
//! CGAL: libslic3r's `tests/texture_to_color_cgal_utils_native_parity.rs` compares the whole
//! connectivity with CGAL.
//!
//! libslic3r's `cut_surface.rs` carries a second port of `Surface_mesh` (with property maps); merging
//! it into this file is open.

#![allow(non_camel_case_types)]

/// `Kernel::Point_3` of `CGAL::Exact_predicates_inexact_constructions_kernel` (CgalUtils.hpp:17):
/// three doubles.
pub type Point_3 = [f64; 3];

/// `Kernel::Vector_3`: three doubles.
pub type Vector_3 = [f64; 3];

/// Surface_mesh.h, `SM_Index`: the index every descriptor holds, `(std::numeric_limits<size_type>::max)()`
/// when it is null. `size_type` is `std::uint32_t`.
const SM_NULL: u32 = u32::MAX;

/// Surface_mesh.h, `class SM_Vertex_index`
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SM_Vertex_index(pub u32);

/// Surface_mesh.h, `class SM_Halfedge_index`
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SM_Halfedge_index(pub u32);

/// Surface_mesh.h, `class SM_Face_index`
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SM_Face_index(pub u32);

/// Surface_mesh.h, `class SM_Edge_index`: it keeps the halfedge it was made from; its index, and
/// what `==` and the hash compare, is that halfedge's index halved.
#[derive(Debug, Clone, Copy)]
pub struct SM_Edge_index {
    halfedge_: SM_Halfedge_index,
}

macro_rules! sm_index {
    ($name:ident) => {
        impl $name {
            /// `SM_Index()`: the null descriptor
            pub fn null() -> Self {
                $name(SM_NULL)
            }
            /// `SM_Index::is_valid()`
            pub fn is_valid(&self) -> bool {
                self.0 != SM_NULL
            }
            /// `operator size_type()`, as a position in an array
            pub fn idx(&self) -> usize {
                self.0 as usize
            }
        }
        impl Default for $name {
            fn default() -> Self {
                Self::null()
            }
        }
    };
}
sm_index!(SM_Vertex_index);
sm_index!(SM_Halfedge_index);
sm_index!(SM_Face_index);

impl SM_Edge_index {
    /// `SM_Edge_index(SM_Halfedge_index he)`
    pub fn from_halfedge(he: SM_Halfedge_index) -> Self {
        SM_Edge_index { halfedge_: he }
    }
    /// `SM_Edge_index(size_type idx)`: `halfedge_(idx * 2)`
    pub fn new(idx: u32) -> Self {
        SM_Edge_index { halfedge_: SM_Halfedge_index(idx * 2) }
    }
    /// `SM_Edge_index::halfedge()`
    pub fn halfedge(&self) -> SM_Halfedge_index {
        self.halfedge_
    }
    /// `operator size_type()`: `halfedge_ / 2`, as a position in an array
    pub fn idx(&self) -> usize {
        (self.halfedge_.0 / 2) as usize
    }
    /// `SM_Edge_index::is_valid()`
    pub fn is_valid(&self) -> bool {
        self.halfedge_.is_valid()
    }
}

impl PartialEq for SM_Edge_index {
    fn eq(&self, other: &Self) -> bool {
        self.halfedge_.0 / 2 == other.halfedge_.0 / 2
    }
}
impl Eq for SM_Edge_index {}
impl std::hash::Hash for SM_Edge_index {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        (self.halfedge_.0 / 2).hash(state)
    }
}

/// Surface_mesh.h, `struct Vertex_connectivity`
#[derive(Debug, Clone, Copy, Default)]
struct Vertex_connectivity {
    halfedge_: SM_Halfedge_index,
}

/// Surface_mesh.h, `struct Halfedge_connectivity`
#[derive(Debug, Clone, Copy, Default)]
struct Halfedge_connectivity {
    face_: SM_Face_index,
    vertex_: SM_Vertex_index,
    next_halfedge_: SM_Halfedge_index,
    prev_halfedge_: SM_Halfedge_index,
}

/// Surface_mesh.h, `struct Face_connectivity`
#[derive(Debug, Clone, Copy, Default)]
struct Face_connectivity {
    halfedge_: SM_Halfedge_index,
}

/// Surface_mesh.h, `class Surface_mesh<P>` with `P = Epick::Point_3` (CgalUtils.hpp:18). See the
/// FIDELITY-NOTE of the file.
#[derive(Debug, Clone, Default)]
pub struct Surface_mesh {
    vconn_: Vec<Vertex_connectivity>,
    hconn_: Vec<Halfedge_connectivity>,
    fconn_: Vec<Face_connectivity>,
    vpoint_: Vec<Point_3>,
    /// `vremoved_`, `eremoved_`, `fremoved_` (the "v:removed", "e:removed" and "f:removed"
    /// properties): set only by `from_connectivity`, which takes a mesh CGAL has removed elements
    /// from. An index past the end of one of them is not removed.
    vremoved_: Vec<bool>,
    eremoved_: Vec<bool>,
    fremoved_: Vec<bool>,
}

impl Surface_mesh {
    /// `Surface_mesh()`
    pub fn new() -> Self {
        Self::default()
    }

    /// `Surface_mesh::clear()`
    pub fn clear(&mut self) {
        self.vconn_.clear();
        self.hconn_.clear();
        self.fconn_.clear();
        self.vpoint_.clear();
        self.vremoved_.clear();
        self.eremoved_.clear();
        self.fremoved_.clear();
    }

    /// `Surface_mesh::null_face()`
    pub fn null_face() -> SM_Face_index {
        SM_Face_index::null()
    }

    /// `Surface_mesh::null_halfedge()`
    pub fn null_halfedge() -> SM_Halfedge_index {
        SM_Halfedge_index::null()
    }

    /// `Surface_mesh::num_vertices()`
    pub fn num_vertices(&self) -> usize {
        self.vconn_.len()
    }
    /// `Surface_mesh::num_halfedges()`
    pub fn num_halfedges(&self) -> usize {
        self.hconn_.len()
    }
    /// `Surface_mesh::num_edges()`
    pub fn num_edges(&self) -> usize {
        self.hconn_.len() / 2
    }
    /// `Surface_mesh::num_faces()`
    pub fn num_faces(&self) -> usize {
        self.fconn_.len()
    }
    /// `Surface_mesh::number_of_vertices()`: `num_vertices()` less the removed ones, of which
    /// there are none here
    pub fn number_of_vertices(&self) -> usize {
        self.num_vertices() - self.vremoved_.iter().filter(|r| **r).count()
    }
    /// `Surface_mesh::number_of_halfedges()`
    pub fn number_of_halfedges(&self) -> usize {
        self.num_halfedges() - 2 * self.eremoved_.iter().filter(|r| **r).count()
    }
    /// `Surface_mesh::number_of_edges()`
    pub fn number_of_edges(&self) -> usize {
        self.num_edges() - self.eremoved_.iter().filter(|r| **r).count()
    }
    /// `Surface_mesh::number_of_faces()`
    pub fn number_of_faces(&self) -> usize {
        self.num_faces() - self.fremoved_.iter().filter(|r| **r).count()
    }

    /// `Surface_mesh::add_vertex(const Point& p)` (the branch without a free list)
    pub fn add_vertex(&mut self, p: Point_3) -> SM_Vertex_index {
        self.vconn_.push(Vertex_connectivity::default());
        self.vpoint_.push(p);
        SM_Vertex_index((self.num_vertices() - 1) as u32)
    }

    /// `Surface_mesh::add_edge(Vertex_index v0, Vertex_index v1)`: two opposite halfedges, the
    /// returned one with `v1` as target
    pub fn add_edge(&mut self, v0: SM_Vertex_index, v1: SM_Vertex_index) -> SM_Halfedge_index {
        // add_edge(): eprops_.push_back(); hprops_.push_back(); hprops_.push_back();
        self.hconn_.push(Halfedge_connectivity::default());
        self.hconn_.push(Halfedge_connectivity::default());
        let h = SM_Halfedge_index((self.num_halfedges() - 2) as u32);

        self.set_target(h, v1);
        let o = self.opposite(h);
        self.set_target(o, v0);

        h
    }

    /// `Surface_mesh::add_face()` (the branch without a free list)
    fn add_face_empty(&mut self) -> SM_Face_index {
        self.fconn_.push(Face_connectivity::default());
        SM_Face_index((self.num_faces() - 1) as u32)
    }

    /// `Surface_mesh::add_face(Vertex_index v0, Vertex_index v1, Vertex_index v2)`
    pub fn add_face(&mut self, v0: SM_Vertex_index, v1: SM_Vertex_index, v2: SM_Vertex_index) -> SM_Face_index {
        self.add_face_range(&[v0, v1, v2])
    }

    /// `Surface_mesh::add_face(const Range& vertices)`, which is `CGAL::Euler::add_face(vr, g)`
    /// (Euler_operations.h): the face over the vertices in this order, or the null face when it
    /// cannot be added (a vertex twice, fewer than three vertices, a vertex that is closed, an
    /// edge that has its two faces, a patch that cannot be relinked).
    pub fn add_face_range(&mut self, vr: &[SM_Vertex_index]) -> SM_Face_index {
        let mut vertices: Vec<SM_Vertex_index> = vr.to_vec(); // quick and dirty copy
        let n = vertices.len();
        // check that every vertex is unique
        vertices.sort();
        if vertices.windows(2).any(|w| w[0] == w[1]) {
            return Self::null_face();
        }
        vertices.copy_from_slice(vr);
        // don't allow degenerated faces
        if n <= 2 {
            return Self::null_face();
        }

        let mut halfedges = vec![SM_Halfedge_index::null(); n];
        let mut is_new = vec![false; n];

        for i in 0..n {
            let ii = (i + 1) % n;
            if !self.is_isolated(vertices[i]) && !self.is_border_v_bgl(vertices[i]) {
                return Self::null_face();
            }

            // std::pair<halfedge_descriptor, bool> he = halfedge(vertices[i], vertices[ii], g);
            let he = self.halfedge_vv(vertices[i], vertices[ii]);
            halfedges[i] = he; // collect if exists
            is_new[i] = !he.is_valid();

            if !is_new[i] && !self.is_border_h(halfedges[i]) {
                return Self::null_face();
            }
        }

        let mut inner_next;
        let mut inner_prev;
        let mut outer_next;
        let mut outer_prev;
        let mut border_next;
        let mut border_prev;
        let mut patch_start;
        let mut patch_end;
        // cache for set_next and vertex' set_halfedge
        let mut next_cache: Vec<(SM_Halfedge_index, SM_Halfedge_index)> = Vec::with_capacity(3 * n);

        // re-link patches if necessary
        for i in 0..n {
            let ii = (i + 1) % n;
            if !is_new[i] && !is_new[ii] {
                inner_prev = halfedges[i];
                inner_next = halfedges[ii];

                if self.next(inner_prev) != inner_next {
                    // here comes the ugly part... we have to relink a whole patch

                    // search a free gap
                    // free gap will be between border_prev and border_next
                    outer_prev = self.opposite(inner_next);
                    border_prev = outer_prev;
                    loop {
                        border_prev = self.opposite(self.next(border_prev));
                        if !(!self.is_border_h(border_prev) || border_prev == inner_prev) {
                            break;
                        }
                    }
                    border_next = self.next(border_prev);

                    if border_next == inner_next {
                        return Self::null_face();
                    }

                    // other halfedges' indices
                    patch_start = self.next(inner_prev);
                    patch_end = self.prev(inner_next);

                    // relink
                    next_cache.push((border_prev, patch_start));
                    next_cache.push((patch_end, border_next));
                    next_cache.push((inner_prev, inner_next));
                }
            }
        }
        // create missing edges
        for i in 0..n {
            let ii = (i + 1) % n;
            if is_new[i] {
                // edge_descriptor ne = add_edge(vertices[i], vertices[ii], g); halfedges[i] = halfedge(ne, g);
                halfedges[i] = self.add_edge(vertices[i], vertices[ii]);
                // as it may be recycled we have to reset it
                let o = self.opposite(halfedges[i]);
                self.set_face(o, Self::null_face());
            }
        }
        // create the face
        let f = self.add_face_empty();
        self.set_halfedge_f(f, halfedges[n - 1]);

        // setup halfedges
        for i in 0..n {
            let ii = (i + 1) % n;
            let v = vertices[ii];
            inner_prev = halfedges[i];
            inner_next = halfedges[ii];

            let mut id = 0u32;
            if is_new[i] {
                id |= 1;
            }
            if is_new[ii] {
                id |= 2;
            }

            if id != 0 {
                outer_prev = self.opposite(inner_next);
                outer_next = self.opposite(inner_prev);

                // set outer links
                match id {
                    1 => {
                        // prev is new, next is old
                        border_prev = self.prev(inner_next);
                        next_cache.push((border_prev, outer_next));
                        self.set_halfedge_v(v, border_prev);
                    }
                    2 => {
                        // next is new, prev is old
                        border_next = self.next(inner_prev);
                        next_cache.push((outer_prev, border_next));
                        self.set_halfedge_v(v, outer_prev);
                    }
                    _ => {
                        // both are new
                        // try to pick a border halfedge with v as target
                        let mut hv = self.halfedge_v(v);
                        if hv != Self::null_halfedge() && !self.is_border_h(hv) {
                            for h_around_v in self.halfedges_around_target(hv) {
                                if self.is_border_h(h_around_v) {
                                    hv = h_around_v;
                                    break;
                                }
                            }
                            if !self.is_border_h(hv) {
                                hv = Self::null_halfedge();
                            }
                        }

                        if hv == Self::null_halfedge() {
                            self.set_halfedge_v(v, outer_prev);
                            next_cache.push((outer_prev, outer_next));
                        } else {
                            border_prev = hv;
                            border_next = self.next(border_prev);
                            next_cache.push((border_prev, outer_next));
                            next_cache.push((outer_prev, border_next));
                        }
                    }
                }

                // set inner link
                next_cache.push((inner_prev, inner_next));
            }

            // set face index
            self.set_face(halfedges[i], f);
        }

        // process next halfedge cache
        for &(first, second) in next_cache.iter() {
            self.set_next(first, second);
        }

        // adjust vertices' halfedge index
        for i in 0..n {
            self.adjust_incoming_halfedge(vertices[i]);
        }

        f
    }

    /// `Surface_mesh::adjust_incoming_halfedge(Vertex_index v)`: the halfedge of `v` becomes a
    /// border halfedge when one points to it
    pub fn adjust_incoming_halfedge(&mut self, v: SM_Vertex_index) {
        let mut h = self.halfedge_v(v);
        let mut hh = h;

        if h.is_valid() {
            if self.target(h) != v {
                // wrong target, flip
                h = self.opposite(h);
                hh = h;
                self.set_halfedge_v(v, h);
            }

            loop {
                if self.is_border_h(h) {
                    self.set_halfedge_v(v, h);
                    return;
                }
                h = self.next_around_target(h);
                if h == hh {
                    break;
                }
            }
        }
    }

    /// `Surface_mesh::vertices()`
    pub fn vertices(&self) -> impl Iterator<Item = SM_Vertex_index> + '_ {
        (0..self.num_vertices() as u32).map(SM_Vertex_index).filter(move |v| !self.is_removed_v(*v))
    }
    /// `Surface_mesh::halfedges()`
    pub fn halfedges(&self) -> impl Iterator<Item = SM_Halfedge_index> + '_ {
        (0..self.num_halfedges() as u32).map(SM_Halfedge_index).filter(move |h| !self.is_removed_h(*h))
    }
    /// `Surface_mesh::edges()`
    pub fn edges(&self) -> impl Iterator<Item = SM_Edge_index> + '_ {
        (0..self.num_edges() as u32).map(SM_Edge_index::new).filter(move |e| !self.is_removed_e(*e))
    }
    /// `Surface_mesh::faces()`
    pub fn faces(&self) -> impl Iterator<Item = SM_Face_index> + '_ {
        (0..self.num_faces() as u32).map(SM_Face_index).filter(move |f| !self.is_removed_f(*f))
    }

    /// `Surface_mesh::has_valid_index(Vertex_index)`
    pub fn has_valid_index_v(&self, v: SM_Vertex_index) -> bool {
        v.idx() < self.num_vertices()
    }
    /// `Surface_mesh::has_valid_index(Halfedge_index)`
    pub fn has_valid_index_h(&self, h: SM_Halfedge_index) -> bool {
        h.idx() < self.num_halfedges()
    }
    /// `Surface_mesh::has_valid_index(Edge_index)`
    pub fn has_valid_index_e(&self, e: SM_Edge_index) -> bool {
        e.idx() < self.num_edges()
    }
    /// `Surface_mesh::has_valid_index(Face_index)`
    pub fn has_valid_index_f(&self, f: SM_Face_index) -> bool {
        f.idx() < self.num_faces()
    }

    /// `Surface_mesh::is_removed(Vertex_index)`: the stand-in removes nothing itself, a mesh
    /// taken over by `from_connectivity` may hold removed elements
    pub fn is_removed_v(&self, v: SM_Vertex_index) -> bool {
        self.vremoved_.get(v.idx()).copied().unwrap_or(false)
    }
    /// `Surface_mesh::is_removed(Halfedge_index)`: `eremoved_[edge(h)]`
    pub fn is_removed_h(&self, h: SM_Halfedge_index) -> bool {
        self.eremoved_.get(h.idx() / 2).copied().unwrap_or(false)
    }
    /// `Surface_mesh::is_removed(Edge_index)`
    pub fn is_removed_e(&self, e: SM_Edge_index) -> bool {
        self.eremoved_.get(e.idx()).copied().unwrap_or(false)
    }
    /// `Surface_mesh::is_removed(Face_index)`
    pub fn is_removed_f(&self, f: SM_Face_index) -> bool {
        self.fremoved_.get(f.idx()).copied().unwrap_or(false)
    }

    /// `Surface_mesh::is_valid(Vertex_index v)` (Surface_mesh.h:1531-1539 in 5.4; the first test,
    /// for an index out of range, is 6.1.1's: 5.4 reads past the array there)
    pub fn is_valid_v(&self, v: SM_Vertex_index) -> bool {
        if !self.has_valid_index_v(v) {
            return false;
        }
        let h = self.vconn_[v.idx()].halfedge_;
        if h != Self::null_halfedge() && (!self.has_valid_index_h(h) || self.is_removed_h(h)) {
            return false;
        }
        true
    }

    /// `Surface_mesh::is_valid(Halfedge_index h)` (Surface_mesh.h:1541-1578 in 5.4; the first test
    /// is 6.1.1's)
    pub fn is_valid_h(&self, h: SM_Halfedge_index) -> bool {
        if !self.has_valid_index_h(h) {
            return false;
        }

        let f = self.hconn_[h.idx()].face_;
        let v = self.hconn_[h.idx()].vertex_;
        let hn = self.hconn_[h.idx()].next_halfedge_;
        let hp = self.hconn_[h.idx()].prev_halfedge_;

        let mut valid = true;
        // don't validate the face if this is a border halfedge
        if !self.is_border_h(h) {
            if !self.has_valid_index_f(f) || self.is_removed_f(f) {
                valid = false;
            }
        }
        if !self.has_valid_index_v(v) || self.is_removed_v(v) {
            valid = false;
        }
        if !self.has_valid_index_h(hn) || self.is_removed_h(hn) {
            valid = false;
        }
        if !self.has_valid_index_h(hp) || self.is_removed_h(hp) {
            valid = false;
        }
        valid
    }

    /// `Surface_mesh::is_valid(Edge_index e)`
    pub fn is_valid_e(&self, e: SM_Edge_index) -> bool {
        if !self.has_valid_index_e(e) {
            return false;
        }
        let h = self.halfedge_e(e);
        self.is_valid_h(h) && self.is_valid_h(self.opposite(h))
    }

    /// `Surface_mesh::is_valid(Face_index f)` (Surface_mesh.h:1589-1597 in 5.4; the first test is
    /// 6.1.1's)
    pub fn is_valid_f(&self, f: SM_Face_index) -> bool {
        if !self.has_valid_index_f(f) {
            return false;
        }
        let h = self.fconn_[f.idx()].halfedge_;
        if !self.has_valid_index_h(h) || self.is_removed_h(h) {
            return false;
        }
        true
    }

    /// `Surface_mesh::target(Halfedge_index h)`
    pub fn target(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self.hconn_[h.idx()].vertex_
    }
    /// `Surface_mesh::set_target(Halfedge_index h, Vertex_index v)`
    pub fn set_target(&mut self, h: SM_Halfedge_index, v: SM_Vertex_index) {
        self.hconn_[h.idx()].vertex_ = v;
    }
    /// `Surface_mesh::source(Halfedge_index h)`: `target(opposite(h))`
    pub fn source(&self, h: SM_Halfedge_index) -> SM_Vertex_index {
        self.target(self.opposite(h))
    }
    /// `Surface_mesh::face(Halfedge_index h)`
    pub fn face(&self, h: SM_Halfedge_index) -> SM_Face_index {
        self.hconn_[h.idx()].face_
    }
    /// `Surface_mesh::set_face(Halfedge_index h, Face_index f)`
    pub fn set_face(&mut self, h: SM_Halfedge_index, f: SM_Face_index) {
        self.hconn_[h.idx()].face_ = f;
    }
    /// `Surface_mesh::next(Halfedge_index h)`
    pub fn next(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.hconn_[h.idx()].next_halfedge_
    }
    /// `Surface_mesh::prev(Halfedge_index h)`
    pub fn prev(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.hconn_[h.idx()].prev_halfedge_
    }
    /// `Surface_mesh::set_next(Halfedge_index h, Halfedge_index nh)`: `nh` follows `h` and `h`
    /// precedes `nh`
    pub fn set_next(&mut self, h: SM_Halfedge_index, nh: SM_Halfedge_index) {
        self.hconn_[h.idx()].next_halfedge_ = nh;
        self.hconn_[nh.idx()].prev_halfedge_ = h;
    }
    /// `Surface_mesh::opposite(Halfedge_index h)`
    pub fn opposite(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        SM_Halfedge_index(if (h.0 & 1) != 0 { h.0.wrapping_sub(1) } else { h.0.wrapping_add(1) })
    }
    /// `Surface_mesh::next_around_target(Halfedge_index h)`: `opposite(next(h))`
    pub fn next_around_target(&self, h: SM_Halfedge_index) -> SM_Halfedge_index {
        self.opposite(self.next(h))
    }

    /// `Surface_mesh::halfedge(Vertex_index v)`: an incoming halfedge of `v`, a border one when
    /// `v` is on the border
    pub fn halfedge_v(&self, v: SM_Vertex_index) -> SM_Halfedge_index {
        self.vconn_[v.idx()].halfedge_
    }
    /// `Surface_mesh::set_halfedge(Vertex_index v, Halfedge_index h)`
    pub fn set_halfedge_v(&mut self, v: SM_Vertex_index, h: SM_Halfedge_index) {
        self.vconn_[v.idx()].halfedge_ = h;
    }
    /// `Surface_mesh::halfedge(Face_index f)`
    pub fn halfedge_f(&self, f: SM_Face_index) -> SM_Halfedge_index {
        self.fconn_[f.idx()].halfedge_
    }
    /// `Surface_mesh::set_halfedge(Face_index f, Halfedge_index h)`
    pub fn set_halfedge_f(&mut self, f: SM_Face_index, h: SM_Halfedge_index) {
        self.fconn_[f.idx()].halfedge_ = h;
    }
    /// `Surface_mesh::halfedge(Edge_index e)`
    pub fn halfedge_e(&self, e: SM_Edge_index) -> SM_Halfedge_index {
        e.halfedge()
    }
    /// `Surface_mesh::edge(Halfedge_index h)`
    pub fn edge(&self, h: SM_Halfedge_index) -> SM_Edge_index {
        SM_Edge_index::from_halfedge(h)
    }

    /// `Surface_mesh::halfedge(Vertex_index source, Vertex_index target)`: the halfedge between
    /// the two, or the null halfedge
    pub fn halfedge_vv(&self, source: SM_Vertex_index, target: SM_Vertex_index) -> SM_Halfedge_index {
        let mut h = self.halfedge_v(target);
        let hh = h;

        if h.is_valid() {
            loop {
                if self.source(h) == source {
                    return h;
                }
                h = self.next_around_target(h);
                if h == hh {
                    break;
                }
            }
        }

        SM_Halfedge_index::null()
    }

    /// `Surface_mesh::is_border(Halfedge_index h)`: its face is the null face
    pub fn is_border_h(&self, h: SM_Halfedge_index) -> bool {
        !self.face(h).is_valid()
    }
    /// `Surface_mesh::is_border(Edge_index e)`: one of its two halfedges is a border halfedge
    pub fn is_border_e(&self, e: SM_Edge_index) -> bool {
        self.is_border_h(e.halfedge()) || self.is_border_h(self.opposite(e.halfedge()))
    }
    /// helpers.h, `CGAL::is_border(vertex_descriptor vd, const FaceGraph& g)`: whether a border
    /// halfedge is met going around `vd` from its halfedge (C++ returns that halfedge in an
    /// `optional`, which `add_face` reads as a bool)
    fn is_border_v_bgl(&self, vd: SM_Vertex_index) -> bool {
        for h in self.halfedges_around_target(self.halfedge_v(vd)) {
            if self.is_border_h(h) {
                return true;
            }
        }
        false
    }
    /// `Surface_mesh::is_isolated(Vertex_index v)`
    pub fn is_isolated(&self, v: SM_Vertex_index) -> bool {
        !self.halfedge_v(v).is_valid()
    }

    /// `Surface_mesh::point(Vertex_index v)`
    pub fn point(&self, v: SM_Vertex_index) -> Point_3 {
        self.vpoint_[v.idx()]
    }
    /// `Surface_mesh::point(Vertex_index v)`, the reference to write through
    pub fn point_mut(&mut self, v: SM_Vertex_index) -> &mut Point_3 {
        &mut self.vpoint_[v.idx()]
    }

    /// `Surface_mesh::halfedges_around_target(Halfedge_index h)` (iterator.h,
    /// `Halfedge_around_target_iterator`): `h`, then `opposite(next(.))` until `h` comes again
    pub fn halfedges_around_target(&self, h: SM_Halfedge_index) -> Vec<SM_Halfedge_index> {
        let mut out = Vec::new();
        let mut pos = h;
        loop {
            out.push(pos);
            pos = self.opposite(self.next(pos));
            if pos == h {
                break;
            }
        }
        out
    }

    /// `Surface_mesh::halfedges_around_face(Halfedge_index h)` (iterator.h,
    /// `Halfedge_around_face_iterator`): `h`, then `next(.)` until `h` comes again
    pub fn halfedges_around_face(&self, h: SM_Halfedge_index) -> Vec<SM_Halfedge_index> {
        let mut out = Vec::new();
        let mut pos = h;
        loop {
            out.push(pos);
            pos = self.next(pos);
            if pos == h {
                break;
            }
        }
        out
    }

    /// `Surface_mesh::vertices_around_face(Halfedge_index h)`: the target of each halfedge of
    /// `halfedges_around_face(h)`
    pub fn vertices_around_face(&self, h: SM_Halfedge_index) -> Vec<SM_Vertex_index> {
        self.halfedges_around_face(h).into_iter().map(|hf| self.target(hf)).collect()
    }

    /// `Surface_mesh::faces_around_face(Halfedge_index h)`: the face across each halfedge of
    /// `halfedges_around_face(h)`, the null face across a border edge
    pub fn faces_around_face(&self, h: SM_Halfedge_index) -> Vec<SM_Face_index> {
        self.halfedges_around_face(h).into_iter().map(|hf| self.face(self.opposite(hf))).collect()
    }

    /// `Surface_mesh::faces_around_target(Halfedge_index h)`: the face of each halfedge of
    /// `halfedges_around_target(h)`, the null face for a border halfedge
    pub fn faces_around_target(&self, h: SM_Halfedge_index) -> Vec<SM_Face_index> {
        self.halfedges_around_target(h).into_iter().map(|ht| self.face(ht)).collect()
    }

    /// `Surface_mesh::points()`: the "v:point" property, one point per vertex index, the removed
    /// ones among them
    pub fn points(&self) -> &[Point_3] {
        &self.vpoint_
    }

    /// The connectivity arrays of a `Surface_mesh` as they stand, for a mesh that an algorithm
    /// of CGAL the crate does not have (corefinement, clipping) has worked on: per vertex its
    /// halfedge (`vconn_`), per halfedge its face, target vertex, next and previous halfedge
    /// (`hconn_`), per face its halfedge (`fconn_`), the points, and the three "removed"
    /// properties. `u32::MAX` is the null index.
    pub fn from_connectivity(
        vertex_halfedge: &[u32],
        halfedges: &[[u32; 4]],
        face_halfedge: &[u32],
        points: &[Point_3],
        vremoved: &[bool],
        eremoved: &[bool],
        fremoved: &[bool],
    ) -> Self {
        assert_eq!(vertex_halfedge.len(), points.len());
        Surface_mesh {
            vconn_: vertex_halfedge.iter().map(|&h| Vertex_connectivity { halfedge_: SM_Halfedge_index(h) }).collect(),
            hconn_: halfedges
                .iter()
                .map(|h| Halfedge_connectivity {
                    face_: SM_Face_index(h[0]),
                    vertex_: SM_Vertex_index(h[1]),
                    next_halfedge_: SM_Halfedge_index(h[2]),
                    prev_halfedge_: SM_Halfedge_index(h[3]),
                })
                .collect(),
            fconn_: face_halfedge.iter().map(|&h| Face_connectivity { halfedge_: SM_Halfedge_index(h) }).collect(),
            vpoint_: points.to_vec(),
            vremoved_: vremoved.to_vec(),
            eremoved_: eremoved.to_vec(),
            fremoved_: fremoved.to_vec(),
        }
    }
}
