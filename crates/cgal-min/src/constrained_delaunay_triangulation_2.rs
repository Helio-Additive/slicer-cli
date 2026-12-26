//! CGAL/Constrained_Delaunay_triangulation_2.h (CGAL 5.4) with `Exact_predicates_tag`: the point
//! insertion followed by the flips around the new vertex, and `insert_constraint` whose re-triangulated
//! holes are made Delaunay again by `propagating_flip` over the new edges (the edge set is a
//! `boost::container::flat_set` ordered by `Cdt_2_less_edge`, the edges' points compared
//! lexicographically). CGAL_CDT2_USE_RECURSIVE_PROPAGATING_FLIP is not defined, so
//! `propagating_flip(f, i, depth)` recurses to depth 100 and goes on with the stack version.

use std::ops::{Deref, DerefMut};

use crate::triangulation_2::{Epick_traits_2, Locate_type, Triangulation_traits_2};
use crate::r#enum::{Comparison_result, LARGER, ON_POSITIVE_SIDE, SMALLER};
use crate::constrained_triangulation_2::{Constrained_triangulation_2, Constrained_triangulation_2_virtuals, List_edges, List_faces};
use crate::triangulation_data_structure_2::{ccw, cw, Edge, Face_handle, Vertex_handle};

/// Constrained_Delaunay_triangulation_2.h:88-230, `class Constrained_Delaunay_triangulation_2<Gt, Tds, Itag>`
#[derive(Debug, Clone)]
pub struct Constrained_Delaunay_triangulation_2<Gt: Triangulation_traits_2 = Epick_traits_2> {
    pub ctr: Constrained_triangulation_2<Gt>,
}

impl<Gt: Triangulation_traits_2> Deref for Constrained_Delaunay_triangulation_2<Gt> {
    type Target = Constrained_triangulation_2<Gt>;
    fn deref(&self) -> &Constrained_triangulation_2<Gt> {
        &self.ctr
    }
}

impl<Gt: Triangulation_traits_2> DerefMut for Constrained_Delaunay_triangulation_2<Gt> {
    fn deref_mut(&mut self) -> &mut Constrained_triangulation_2<Gt> {
        &mut self.ctr
    }
}

impl<Gt: Triangulation_traits_2> Constrained_triangulation_2_virtuals for Constrained_Delaunay_triangulation_2<Gt> {
    type Gt = Gt;
    fn ct(&self) -> &Constrained_triangulation_2<Gt> {
        &self.ctr
    }
    fn ct_mut(&mut self) -> &mut Constrained_triangulation_2<Gt> {
        &mut self.ctr
    }
    /// Constrained_Delaunay_triangulation_2.h:860-867, `virtual_insert(a, start)`
    fn virtual_insert(&mut self, a: Gt::Point_2, start: Face_handle) -> Vertex_handle {
        self.insert(a, start)
    }
    /// Constrained_Delaunay_triangulation_2.h:922-937, `triangulate_hole(...)`
    fn triangulate_hole(&mut self, intersected_faces: &mut List_faces, conflict_boundary_ab: &mut List_edges, conflict_boundary_ba: &mut List_edges) {
        let mut new_edges = Vec::new();
        self.ctr.triangulate_hole_with_new_edges(intersected_faces, conflict_boundary_ab, conflict_boundary_ba, &mut new_edges);
        self.propagating_flip_edges(&new_edges);
    }
}

impl Default for Constrained_Delaunay_triangulation_2 {
    fn default() -> Self {
        Self::new()
    }
}

impl Constrained_Delaunay_triangulation_2 {
    pub fn new() -> Self {
        Constrained_Delaunay_triangulation_2 { ctr: Constrained_triangulation_2::new() }
    }
}

impl<Gt: Triangulation_traits_2> Constrained_Delaunay_triangulation_2<Gt> {
    /// Constrained_Delaunay_triangulation_2.h:142-143, `Constrained_Delaunay_triangulation_2(const Gt& gt)`
    pub fn with_traits(gt: Gt) -> Self {
        Constrained_Delaunay_triangulation_2 { ctr: Constrained_triangulation_2::with_traits(gt) }
    }

    /// Constrained_Delaunay_triangulation_2.h:886-897, `insert(a, start)`
    pub fn insert(&mut self, a: Gt::Point_2, start: Face_handle) -> Vertex_handle {
        let va = self.ctr.insert(a, start);
        self.flip_around(va);
        va
    }

    /// Constrained_Delaunay_triangulation_2.h:899-909, `insert(a, lt, loc, li)`: the constrained
    /// triangulation's insertion, then the flips around the new vertex
    pub fn insert_located(&mut self, a: Gt::Point_2, lt: Locate_type, loc: Face_handle, li: i32) -> Vertex_handle {
        let va = self.ctr.insert_located(a, lt, loc, li);
        self.flip_around(va);
        va
    }

    /// Constrained_Delaunay_triangulation_2.h:251-254, `insert_constraint(va, vb)`
    pub fn insert_constraint(&mut self, va: Vertex_handle, vb: Vertex_handle) {
        Constrained_triangulation_2::insert_constraint(self, va, vb)
    }

    /// Constrained_Delaunay_triangulation_2.h:671-682, `is_flipable(f, i, perturb)`
    pub fn is_flipable(&self, f: Face_handle, i: i32, perturb: bool) -> bool {
        let ni = self.f(f).neighbor(i);
        if self.is_infinite_face(f) || self.is_infinite_face(ni) {
            return false;
        }
        if self.f(f).is_constrained(i) {
            return false;
        }
        self.side_of_oriented_circle(ni, &self.pt(self.f(f).vertex(i)), perturb) == ON_POSITIVE_SIDE
    }

    /// Constrained_Delaunay_triangulation_2.h:684-717, `flip(f, i)`: the data structure's flip,
    /// then the constraint flags of the new edge cleared and those of the four wings restored.
    pub fn flip(&mut self, f: Face_handle, i: i32) {
        let g = self.f(f).neighbor(i);
        let j = self.mirror_index(f, i);

        // save wings neighbors to be able to restore contraint status
        let f1 = self.f(f).neighbor(cw(i));
        let i1 = self.mirror_index(f, cw(i));
        let f2 = self.f(f).neighbor(ccw(i));
        let i2 = self.mirror_index(f, ccw(i));
        let f3 = self.f(g).neighbor(cw(j));
        let i3 = self.mirror_index(g, cw(j));
        let f4 = self.f(g).neighbor(ccw(j));
        let i4 = self.mirror_index(g, ccw(j));

        self.tds.flip(f, i);

        // restore constraint status
        let fi = self.f(f).index_of_neighbor(g);
        self.fm(f).set_constraint(fi, false);
        let gi = self.f(g).index_of_neighbor(f);
        self.fm(g).set_constraint(gi, false);
        for (fk, ik) in [(f1, i1), (f2, i2), (f3, i3), (f4, i4)] {
            let n = self.f(fk).neighbor(ik);
            let m = self.mirror_index(fk, ik);
            let c = self.f(fk).is_constrained(ik);
            self.fm(n).set_constraint(m, c);
        }
    }

    /// Constrained_Delaunay_triangulation_2.h:719-736, `flip_around(va)`
    pub fn flip_around(&mut self, va: Vertex_handle) {
        if self.dimension() <= 1 {
            return;
        }
        let mut f = self.v(va).face();
        let start = f;
        loop {
            let i = self.f(f).index(va); // FRAGILE : DIM 1
            let next = self.f(f).neighbor(ccw(i)); // turns ccw around a
            self.propagating_flip(f, i, 0);
            f = next;
            if next == start {
                break;
            }
        }
    }

    /// Constrained_Delaunay_triangulation_2.h:754-775, `non_recursive_propagating_flip(f, i)`
    pub fn non_recursive_propagating_flip(&mut self, f: Face_handle, i: i32) {
        let mut edges: Vec<Edge> = Vec::new();
        let vp = self.f(f).vertex(i);
        edges.push((f, i));
        while let Some(&(f, i)) = edges.last() {
            let ni = self.f(f).neighbor(i);
            self.flip(f, i);
            if !self.is_flipable(f, i, true) {
                edges.pop();
            }
            let i = self.f(ni).index(vp);
            if self.is_flipable(ni, i, true) {
                edges.push((ni, i));
            }
        }
    }

    /// Constrained_Delaunay_triangulation_2.h:777-799, `propagating_flip(f, i, depth)`
    pub fn propagating_flip(&mut self, f: Face_handle, i: i32, depth: i32) {
        if !self.is_flipable(f, i, true) {
            return;
        }
        let max_depth = 100;
        if depth == max_depth {
            self.non_recursive_propagating_flip(f, i);
            return;
        }
        let ni = self.f(f).neighbor(i);
        self.flip(f, i); // flip for constrained triangulations
        self.propagating_flip(f, i, depth + 1);
        let i = self.f(ni).index(self.f(f).vertex(i));
        self.propagating_flip(ni, i, depth + 1);
    }

    /// Constrained_Delaunay_triangulation_2.h:52-86, `Cdt_2_less_edge::operator()(e1, e2)`
    fn less_edge(&self, e1: &Edge, e2: &Edge) -> bool {
        let e1p1 = self.pt(self.f(e1.0).vertex(ccw(e1.1)));
        let e2p1 = self.pt(self.f(e2.0).vertex(ccw(e2.1)));
        let res1: Comparison_result = self.compare_xy(&e1p1, &e2p1);
        if res1 == SMALLER {
            return true;
        }
        if res1 == LARGER {
            return false;
        }
        let e1p2 = self.pt(self.f(e1.0).vertex(cw(e1.1)));
        let e2p2 = self.pt(self.f(e2.0).vertex(cw(e2.1)));
        self.compare_xy(&e1p2, &e2p2) == SMALLER
    }

    /// `flat_set::lower_bound`
    fn edge_set_lower_bound(&self, set: &[Edge], e: &Edge) -> usize {
        let (mut lo, mut hi) = (0usize, set.len());
        while lo < hi {
            let mid = (lo + hi) / 2;
            if self.less_edge(&set[mid], e) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        lo
    }

    /// `flat_set::insert(e)`: no insertion when an equivalent edge is there.
    fn edge_set_insert(&self, set: &mut Vec<Edge>, e: Edge) {
        let pos = self.edge_set_lower_bound(set, &e);
        if pos < set.len() && !self.less_edge(&e, &set[pos]) {
            return;
        }
        set.insert(pos, e);
    }

    /// `flat_set::erase(key)`: the equivalent edge, if any.
    fn edge_set_erase(&self, set: &mut Vec<Edge>, e: &Edge) {
        let pos = self.edge_set_lower_bound(set, e);
        if pos < set.len() && !self.less_edge(e, &set[pos]) {
            set.remove(pos);
        }
    }

    /// Constrained_Delaunay_triangulation_2.h:571-658, `propagating_flip(List_edges& edges, out)`
    pub fn propagating_flip_edges(&mut self, edges: &[Edge]) {
        let mut edge_set: Vec<Edge> = Vec::new();

        // initialization of the set of edges to be flip
        for &(f, i) in edges {
            if self.is_flipable(f, i, true) {
                let eni = (self.f(f).neighbor(i), self.mirror_index(f, i));
                if self.less_edge(&(f, i), &eni) {
                    self.edge_set_insert(&mut edge_set, (f, i));
                } else {
                    self.edge_set_insert(&mut edge_set, eni);
                }
            }
        }

        // flip edges and updates the set of edges to be flipped
        while !edge_set.is_empty() {
            let (f, indf) = edge_set[0];

            // erase from edge_set the 4 edges of the wing of the edge to be
            // flipped (edge_set.begin) , i.e. the edges of the faces f and
            // f->neighbor(indf) that are distinct from the edge to be flipped
            let ni = self.f(f).neighbor(indf);
            let indn = self.mirror_index(f, indf);
            self.edge_set_erase(&mut edge_set, &(f, indf));
            let e = [(f, cw(indf)), (f, ccw(indf)), (ni, cw(indn)), (ni, ccw(indn))];
            for ei in e {
                let (ff, ii) = ei;
                let eni = (self.f(ff).neighbor(ii), self.mirror_index(ff, ii));
                if self.less_edge(&ei, &eni) {
                    self.edge_set_erase(&mut edge_set, &ei);
                } else {
                    self.edge_set_erase(&mut edge_set, &eni);
                }
            }

            // here is the flip
            self.flip(f, indf);

            //insert in edge_set the 4 edges of the wing of the edge that
            //have been flipped
            let e = [(f, indf), (f, cw(indf)), (ni, indn), (ni, cw(indn))];
            for ei in e {
                let (ff, ii) = ei;
                if self.is_flipable(ff, ii, true) {
                    let eni = (self.f(ff).neighbor(ii), self.mirror_index(ff, ii));
                    if self.less_edge(&ei, &eni) {
                        self.edge_set_insert(&mut edge_set, ei);
                    } else {
                        self.edge_set_insert(&mut edge_set, eni);
                    }
                }
            }
        }
    }
}
