//! CGAL/Constrained_triangulation_2.h (CGAL 5.4) with `Exact_predicates_tag`: the insertion of a
//! point that keeps the constraint flags, and `insert_constraint(va, vb)` (the faces the segment
//! crosses, the two half holes re-triangulated, the segment marked). The two virtual members a
//! derived class overrides (`virtual_insert`, `triangulate_hole`) dispatch through
//! [`Constrained_triangulation_2_virtuals`].
//!
//! The branch where a new constraint crosses a constrained edge is `intersect(f, i, vaa, vbb,
//! Exact_predicates_tag)` (Constrained_triangulation_2.h:1071-1135) with `intersection` /
//! `compute_intersection` / `limit_intersection` (1615-1800) and the segment intersection of
//! Intersections_2/Segment_2_Segment_2.h. In C++ `find_intersected_faces` calls `intersect` and
//! then returns true, its lists being dropped; here it returns the crossed edge
//! ([`Constraints_cross`]) and `insert_constraint` calls `intersect`, the same steps in the same
//! order. The vertex `intersect` inserts gets the default info (CGAL leaves it uninitialised).

use std::ops::{Deref, DerefMut};

use crate::bbox_2::{do_overlap, Bbox_2};
use crate::distance_2::point_2_line_2::{line_from_points_c2, squared_distance};
use crate::exact_predicates_inexact_constructions_kernel::Point_2;
use crate::intersections_2::segment_2_segment_2::{self, Segment_2_Segment_2_result};
use crate::r#enum::{COLLINEAR, LEFT_TURN, RIGHT_TURN};
use crate::triangulation_2::{Epick_traits_2, Locate_type, Triangulation_2, Triangulation_traits_2};
use crate::triangulation_data_structure_2::{ccw, cw, Edge, Face_handle, Vertex_handle, NULL_HANDLE};
use crate::triangulation_line_face_circulator_2::Triangulation_line_face_circulator_2;

/// Constrained_triangulation_2.h:44, `struct Exact_predicates_tag{}`: the intersection tag
/// Triangulation.cpp:106 instantiates the CDT with; the members here are those of that tag.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Exact_predicates_tag;

/// The branch of `find_intersected_faces` that calls `intersect` (a constrained edge crossed by
/// the new constraint): the face and the index of the crossed edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Constraints_cross {
    pub face: Face_handle,
    pub index: i32,
}

/// A `std::list` with stable positions (what `triangulate_half_hole` edits while it walks).
/// Position 0 is the end sentinel.
#[derive(Debug, Clone)]
pub struct List<T: Copy> {
    nodes: Vec<(Option<T>, usize, usize)>,
}

impl<T: Copy> Default for List<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Copy> List<T> {
    pub fn new() -> Self {
        List { nodes: vec![(None, 0, 0)] }
    }
    pub fn end(&self) -> usize {
        0
    }
    pub fn begin(&self) -> usize {
        self.nodes[0].2
    }
    pub fn empty(&self) -> bool {
        self.begin() == 0
    }
    pub fn next(&self, it: usize) -> usize {
        self.nodes[it].2
    }
    pub fn prev(&self, it: usize) -> usize {
        self.nodes[it].1
    }
    pub fn get(&self, it: usize) -> T {
        self.nodes[it].0.expect("a list element")
    }
    /// `insert(pos, t)`: before `pos`; returns the new element's position.
    pub fn insert(&mut self, pos: usize, t: T) -> usize {
        let prev = self.nodes[pos].1;
        let idx = self.nodes.len();
        self.nodes.push((Some(t), prev, pos));
        self.nodes[prev].2 = idx;
        self.nodes[pos].1 = idx;
        idx
    }
    pub fn erase(&mut self, it: usize) {
        debug_assert!(it != 0);
        let (prev, next) = (self.nodes[it].1, self.nodes[it].2);
        self.nodes[prev].2 = next;
        self.nodes[next].1 = prev;
        self.nodes[it].0 = None;
    }
    pub fn push_back(&mut self, t: T) {
        self.insert(0, t);
    }
    pub fn push_front(&mut self, t: T) {
        let b = self.begin();
        self.insert(b, t);
    }
    pub fn pop_front(&mut self) -> Option<T> {
        let b = self.begin();
        if b == 0 {
            return None;
        }
        let t = self.get(b);
        self.erase(b);
        Some(t)
    }
    pub fn front(&self) -> T {
        self.get(self.begin())
    }
    pub fn to_vec(&self) -> Vec<T> {
        let mut out = Vec::new();
        let mut it = self.begin();
        while it != 0 {
            out.push(self.get(it));
            it = self.next(it);
        }
        out
    }
}

/// `List_faces` (`std::list<Face_handle>`)
pub type List_faces = List<Face_handle>;
/// `List_edges` (`std::list<Edge>`)
pub type List_edges = List<Edge>;

/// Constrained_triangulation_2.h:58-640, `class Constrained_triangulation_2<Gt, Tds, Itag>`
#[derive(Debug, Clone)]
pub struct Constrained_triangulation_2<Gt: Triangulation_traits_2 = Epick_traits_2> {
    pub tr: Triangulation_2<Gt>,
}

impl<Gt: Triangulation_traits_2> Deref for Constrained_triangulation_2<Gt> {
    type Target = Triangulation_2<Gt>;
    fn deref(&self) -> &Triangulation_2<Gt> {
        &self.tr
    }
}

impl<Gt: Triangulation_traits_2> DerefMut for Constrained_triangulation_2<Gt> {
    fn deref_mut(&mut self) -> &mut Triangulation_2<Gt> {
        &mut self.tr
    }
}

/// The virtual members of `Constrained_triangulation_2` (Constrained_triangulation_2.h:297-312),
/// overridden by `Constrained_Delaunay_triangulation_2`.
pub trait Constrained_triangulation_2_virtuals {
    /// the triangulation's geometric traits
    type Gt: Triangulation_traits_2;
    fn ct(&self) -> &Constrained_triangulation_2<Self::Gt>;
    fn ct_mut(&mut self) -> &mut Constrained_triangulation_2<Self::Gt>;
    /// `virtual_insert(a, start)`
    fn virtual_insert(&mut self, a: <Self::Gt as Triangulation_traits_2>::Point_2, start: Face_handle) -> Vertex_handle;
    /// `triangulate_hole(intersected_faces, conflict_boundary_ab, conflict_boundary_ba)`
    fn triangulate_hole(&mut self, intersected_faces: &mut List_faces, conflict_boundary_ab: &mut List_edges, conflict_boundary_ba: &mut List_edges);
}

impl<Gt: Triangulation_traits_2> Constrained_triangulation_2_virtuals for Constrained_triangulation_2<Gt> {
    type Gt = Gt;
    fn ct(&self) -> &Constrained_triangulation_2<Gt> {
        self
    }
    fn ct_mut(&mut self) -> &mut Constrained_triangulation_2<Gt> {
        self
    }
    /// Constrained_triangulation_2.h:642-650
    fn virtual_insert(&mut self, a: Gt::Point_2, start: Face_handle) -> Vertex_handle {
        self.insert(a, start)
    }
    /// Constrained_triangulation_2.h:1270-1282
    fn triangulate_hole(&mut self, intersected_faces: &mut List_faces, conflict_boundary_ab: &mut List_edges, conflict_boundary_ba: &mut List_edges) {
        let mut new_edges = Vec::new();
        self.triangulate_hole_with_new_edges(intersected_faces, conflict_boundary_ab, conflict_boundary_ba, &mut new_edges);
    }
}

impl Default for Constrained_triangulation_2 {
    fn default() -> Self {
        Self::new()
    }
}

impl Constrained_triangulation_2 {
    pub fn new() -> Self {
        Constrained_triangulation_2 { tr: Triangulation_2::new() }
    }
}

impl<Gt: Triangulation_traits_2> Constrained_triangulation_2<Gt> {
    /// Constrained_triangulation_2.h:216-217, `Constrained_triangulation_2(const Gt& gt)`
    pub fn with_traits(gt: Gt) -> Self {
        Constrained_triangulation_2 { tr: Triangulation_2::with_traits(gt) }
    }

    /// Constrained_triangulation_2.h:1431-1437, `is_constrained(Edge e)`
    pub fn is_constrained(&self, e: Edge) -> bool {
        self.f(e.0).is_constrained(e.1)
    }

    /// Constrained_triangulation_2.h:666-679, `insert(a, start)`
    pub fn insert(&mut self, a: Gt::Point_2, start: Face_handle) -> Vertex_handle {
        let (loc, lt, li) = self.locate(&a, start);
        self.insert_located(a, lt, loc, li)
    }

    /// Constrained_triangulation_2.h:681-736, `insert(a, lt, loc, li)`
    pub fn insert_located(&mut self, a: Gt::Point_2, lt: Locate_type, loc: Face_handle, li: i32) -> Vertex_handle {
        let mut v1 = NULL_HANDLE;
        let mut v2 = NULL_HANDLE;
        let mut insert_in_constrained_edge = false;

        let mut constrained_edges: Vec<(Vertex_handle, Vertex_handle)> = Vec::new();
        let mut one_dimensional = false;
        if self.dimension() == 1 {
            one_dimensional = true;
            for e in self.finite_edges_1d() {
                if self.is_constrained(e) {
                    constrained_edges.push((self.f(e.0).vertex(cw(e.1)), self.f(e.0).vertex(ccw(e.1))));
                }
            }
        }
        if lt == Locate_type::EDGE && self.f(loc).is_constrained(li) {
            insert_in_constrained_edge = true;
            v1 = self.f(loc).vertex(ccw(li)); //endpoint of the constraint
            v2 = self.f(loc).vertex(cw(li)); // endpoint of the constraint
        }

        let va = self.tr.insert_located(a, lt, loc, li);

        if one_dimensional && self.dimension() == 2 {
            for &(a0, b0) in &constrained_edges {
                if let Some((fh, i)) = self.is_edge(a0, b0) {
                    self.fm(fh).set_constraint(i, true);
                    let (fh2, i2) = self.mirror_edge((fh, i));
                    self.fm(fh2).set_constraint(i2, true);
                }
            }
        }

        if insert_in_constrained_edge {
            self.update_constraints_incident(va, v1, v2);
        } else if lt != Locate_type::VERTEX {
            self.clear_constraints_incident(va);
        }
        if self.dimension() == 2 {
            self.update_constraints_opposite(va);
        }
        va
    }

    /// Constrained_triangulation_2.h:778-879, `insert_constraint(vaa, vbb)`; `t` is the
    /// triangulation whose virtual members are called (`this`).
    pub fn insert_constraint<T: Constrained_triangulation_2_virtuals<Gt = Gt> + ?Sized>(t: &mut T, vaa: Vertex_handle, vbb: Vertex_handle) {
        let mut stack: Vec<(Vertex_handle, Vertex_handle)> = vec![(vaa, vbb)];
        while let Some((vaa, vbb)) = stack.pop() {
            debug_assert!(vaa != vbb);
            if let Some((vi, fr, i)) = t.ct().includes_edge(vaa, vbb) {
                t.ct_mut().mark_constraint(fr, i);
                if vi != vbb {
                    stack.push((vi, vbb));
                }
                continue;
            }

            let mut intersected_faces = List_faces::new();
            let mut conflict_boundary_ab = List_edges::new();
            let mut conflict_boundary_ba = List_edges::new();
            match t.ct().find_intersected_faces(vaa, vbb, &mut intersected_faces, &mut conflict_boundary_ab, &mut conflict_boundary_ba) {
                Err(cross) => {
                    // intersection: find_intersected_faces's `vi = intersect(...); return true;`
                    let vi = Self::intersect(t, cross.face, cross.index, vaa, vbb);
                    if vi != vaa && vi != vbb {
                        stack.push((vaa, vi));
                        stack.push((vi, vbb));
                    } else {
                        stack.push((vaa, vbb));
                    }
                    continue;
                }
                Ok(vi) => {
                    //no intersection
                    t.triangulate_hole(&mut intersected_faces, &mut conflict_boundary_ab, &mut conflict_boundary_ba);
                    if vi != vbb {
                        stack.push((vi, vbb));
                    }
                }
            }
        }
    }

    /// Constrained_triangulation_2.h:1071-1135, `intersect(f, i, vaa, vbb, Exact_predicates_tag)`:
    /// the crossing point of the constrained edge (f, i) and [vaa, vbb] inserted (or, when it is not
    /// computed, the nearest of the four endpoints taken), the edge split and constrained again.
    pub fn intersect<T: Constrained_triangulation_2_virtuals<Gt = Gt> + ?Sized>(t: &mut T, f: Face_handle, i: i32, vaa: Vertex_handle, vbb: Vertex_handle) -> Vertex_handle {
        let vcc = t.ct().f(f).vertex(cw(i));
        let vdd = t.ct().f(f).vertex(ccw(i));
        let pa = t.ct().pt(vaa);
        let pb = t.ct().pt(vbb);
        let pc = t.ct().pt(vcc);
        let pd = t.ct().pt(vdd);

        let vi;
        match t.ct().gt.ct_intersection(&pa, &pb, &pc, &pd) {
            None => {
                //intersection detected but not computed
                let int_index = t.ct().gt.ct_limit_intersection(&pa, &pb, &pc, &pd);
                vi = match int_index {
                    0 => vaa,
                    1 => vbb,
                    2 => vcc,
                    _ => vdd,
                };
                if vi == vaa || vi == vbb {
                    t.ct_mut().remove_constrained_edge(f, i);
                }
            }
            Some(pi) => {
                //intersection computed
                t.ct_mut().remove_constrained_edge(f, i);
                vi = t.virtual_insert(pi, f);
            }
        }

        // vi == vc or vi == vd may happen even if intersection==true
        // due to approximate construction of the intersection
        if vi != vcc && vi != vdd {
            Self::insert_constraint(t, vcc, vi);
            Self::insert_constraint(t, vi, vdd);
        } else {
            Self::insert_constraint(t, vcc, vdd);
        }
        vi
    }

    /// Constrained_triangulation_2.h:881-1000, `find_intersected_faces(vaa, vbb, intersected_faces,
    /// list_ab, list_ba, vi)` in the branches that return false: `vi`, the first vertex of the
    /// triangulation on [vaa, vbb]. Where it would call `intersect` (a constrained edge crossed),
    /// the error names that edge.
    pub fn find_intersected_faces(&self, vaa: Vertex_handle, vbb: Vertex_handle, intersected_faces: &mut List_faces, list_ab: &mut List_edges, list_ba: &mut List_edges) -> Result<Vertex_handle, Constraints_cross> {
        let tr = &self.tr;
        let aa = tr.pt(vaa);
        let bb = tr.pt(vbb);
        let mut current_face = Triangulation_line_face_circulator_2::new(tr, vaa, &bb);
        let mut ind = tr.f(current_face.pos).index(vaa);

        // to deal with the case where the first crossed edge
        // is constrained
        if tr.f(current_face.pos).is_constrained(ind) {
            return Err(Constraints_cross { face: current_face.pos, index: ind });
        }

        let mut lf = tr.f(current_face.pos).neighbor(ccw(ind));
        let rf = tr.f(current_face.pos).neighbor(cw(ind));

        list_ab.push_back((lf, tr.f(lf).index_of_neighbor(current_face.pos)));
        list_ba.push_front((rf, tr.f(rf).index_of_neighbor(current_face.pos)));
        intersected_faces.push_front(current_face.pos);

        // initcd
        let mut previous_face = current_face.pos;
        current_face.increment(tr);
        ind = tr.f(current_face.pos).index_of_neighbor(previous_face);
        let mut current_vertex = tr.f(current_face.pos).vertex(ind);

        // loop over triangles intersected by ab
        let mut done = false;
        while current_vertex != vbb && !done {
            let orient = tr.orientation(&aa, &bb, &tr.pt(current_vertex));
            if orient == COLLINEAR {
                done = true; // current_vertex is the new endpoint
            } else {
                let (i1, i2) = if orient == LEFT_TURN {
                    (ccw(ind), cw(ind))
                } else {
                    (cw(ind), ccw(ind))
                };
                if tr.f(current_face.pos).is_constrained(i1) {
                    return Err(Constraints_cross { face: current_face.pos, index: i1 });
                }
                lf = tr.f(current_face.pos).neighbor(i2);
                intersected_faces.push_front(current_face.pos);
                if orient == LEFT_TURN {
                    list_ab.push_back((lf, tr.f(lf).index_of_neighbor(current_face.pos)));
                } else {
                    debug_assert!(orient == RIGHT_TURN);
                    list_ba.push_front((lf, tr.f(lf).index_of_neighbor(current_face.pos)));
                }
                previous_face = current_face.pos;
                current_face.increment(tr);
                ind = tr.f(current_face.pos).index_of_neighbor(previous_face);
                current_vertex = tr.f(current_face.pos).vertex(ind);
            }
        }

        // last triangle
        let vi = current_vertex;
        intersected_faces.push_front(current_face.pos);
        lf = tr.f(current_face.pos).neighbor(cw(ind));
        list_ab.push_back((lf, tr.f(lf).index_of_neighbor(current_face.pos)));
        let rf = tr.f(current_face.pos).neighbor(ccw(ind));
        list_ba.push_front((rf, tr.f(rf).index_of_neighbor(current_face.pos)));
        Ok(vi)
    }

    /// Constrained_triangulation_2.h:1155-1190, `update_constraints_incident(va, c1, c2)`
    pub fn update_constraints_incident(&mut self, va: Vertex_handle, c1: Vertex_handle, c2: Vertex_handle) {
        if self.dimension() == 0 {
            return;
        }
        if self.dimension() == 1 {
            for (f, _) in self.incident_edges(va) {
                self.fm(f).set_constraint(2, true);
            }
        } else {
            //dimension() ==2
            let done = self.v(va).face();
            let mut fc = done;
            loop {
                let indf = self.f(fc).index(va);
                let cwi = cw(indf);
                let ccwi = ccw(indf);
                if self.f(fc).vertex(cwi) == c1 || self.f(fc).vertex(cwi) == c2 {
                    self.fm(fc).set_constraint(ccwi, true);
                    self.fm(fc).set_constraint(cwi, false);
                } else {
                    self.fm(fc).set_constraint(ccwi, false);
                    self.fm(fc).set_constraint(cwi, true);
                }
                // ++fc
                fc = self.f(fc).neighbor(ccw(self.f(fc).index(va)));
                if fc == done {
                    break;
                }
            }
        }
    }

    /// Constrained_triangulation_2.h:1192-1213, `clear_constraints_incident(va)`
    pub fn clear_constraints_incident(&mut self, va: Vertex_handle) {
        for (f, indf) in self.incident_edges(va) {
            self.fm(f).set_constraint(indf, false);
            if self.dimension() == 2 {
                let n = self.f(f).neighbor(indf);
                let m = self.mirror_index(f, indf);
                self.fm(n).set_constraint(m, false);
            }
        }
    }

    /// Constrained_triangulation_2.h:1216-1236, `update_constraints_opposite(va)`
    pub fn update_constraints_opposite(&mut self, va: Vertex_handle) {
        debug_assert_eq!(self.dimension(), 2);
        let start = self.v(va).face();
        let mut f = start;
        loop {
            let indf = self.f(f).index(va);
            let n = self.f(f).neighbor(indf);
            let m = self.mirror_index(f, indf);
            let c = self.f(n).is_constrained(m);
            self.fm(f).set_constraint(indf, c);
            f = self.f(f).neighbor(ccw(indf)); // turns ccw around va
            if f == start {
                break;
            }
        }
    }

    /// Constrained_triangulation_2.h:1257-1267, `mark_constraint(fr, i)`
    pub fn mark_constraint(&mut self, fr: Face_handle, i: i32) {
        if self.dimension() == 1 {
            self.fm(fr).set_constraint(2, true);
        } else {
            self.fm(fr).set_constraint(i, true);
            let n = self.f(fr).neighbor(i);
            let m = self.mirror_index(fr, i);
            self.fm(n).set_constraint(m, true);
        }
    }

    /// Constrained_triangulation_2.h:1372-1384, `remove_constrained_edge(f, i)`
    pub fn remove_constrained_edge(&mut self, f: Face_handle, i: i32) {
        self.fm(f).set_constraint(i, false);
        if self.dimension() == 2 {
            let n = self.f(f).neighbor(i);
            let m = self.mirror_index(f, i);
            self.fm(n).set_constraint(m, false);
        }
    }

    /// Constrained_triangulation_2.h:1284-1318, `triangulate_hole(intersected_faces,
    /// conflict_boundary_ab, conflict_boundary_ba, new_edges)`
    pub fn triangulate_hole_with_new_edges(&mut self, intersected_faces: &mut List_faces, conflict_boundary_ab: &mut List_edges, conflict_boundary_ba: &mut List_edges, new_edges: &mut Vec<Edge>) {
        if !conflict_boundary_ab.empty() {
            self.triangulate_half_hole(conflict_boundary_ab, new_edges);
            self.triangulate_half_hole(conflict_boundary_ba, new_edges);

            // the two faces that share edge ab are neighbors
            // their common edge ab is a constraint
            let fl = conflict_boundary_ab.front().0;
            let fr = conflict_boundary_ba.front().0;
            self.fm(fl).set_neighbor(2, fr);
            self.fm(fr).set_neighbor(2, fl);
            self.fm(fl).set_constraint(2, true);
            self.fm(fr).set_constraint(2, true);

            // delete intersected faces
            while let Some(fl) = intersected_faces.pop_front() {
                self.delete_face(fl);
            }
        }
    }

    /// Constrained_triangulation_2.h:1439-1530, `triangulate_half_hole(list_edges, new_edges)`
    pub fn triangulate_half_hole(&mut self, list_edges: &mut List_edges, new_edges: &mut Vec<Edge>) {
        let mut current = list_edges.begin();
        let (f0, i0) = list_edges.get(current);
        let va = self.f(f0).vertex(ccw(i0));
        let mut next = list_edges.next(current);

        loop {
            let (mut n1, mut ind1) = list_edges.get(current);
            // in case n1 is no longer a triangle of the new triangulation
            if self.f(n1).neighbor(ind1) != NULL_HANDLE {
                let n = self.f(n1).neighbor(ind1);
                // mirror_index does not work in this case
                let ind = cw(self.f(n).index(self.f(n1).vertex(cw(ind1))));
                n1 = self.f(n).neighbor(ind);
                ind1 = self.mirror_index(n, ind);
            }
            let (mut n2, mut ind2) = list_edges.get(next);
            // in case n2 is no longer a triangle of the new triangulation
            if self.f(n2).neighbor(ind2) != NULL_HANDLE {
                let n = self.f(n2).neighbor(ind2);
                // mirror_index does not work in this case
                let ind = cw(self.f(n).index(self.f(n2).vertex(cw(ind2))));
                n2 = self.f(n).neighbor(ind);
                ind2 = self.mirror_index(n, ind);
            }

            let v0 = self.f(n1).vertex(ccw(ind1));
            let v1 = self.f(n1).vertex(cw(ind1));
            let v2 = self.f(n2).vertex(cw(ind2));
            let orient = self.orientation(&self.pt(v0), &self.pt(v1), &self.pt(v2));
            if orient == RIGHT_TURN {
                // creates the new triangle v0v1v2
                // updates the neighbors, the constraints
                //and the list of new edges
                let newlf = self.create_face(v0, v2, v1);
                new_edges.push((newlf, 2));
                self.fm(newlf).set_neighbor(1, n1);
                self.fm(newlf).set_neighbor(0, n2);
                self.fm(n1).set_neighbor(ind1, newlf);
                self.fm(n2).set_neighbor(ind2, newlf);
                if self.f(n1).is_constrained(ind1) {
                    self.fm(newlf).set_constraint(1, true);
                }
                if self.f(n2).is_constrained(ind2) {
                    self.fm(newlf).set_constraint(0, true);
                }
                // v0, v1 or v2.face() may have been removed
                self.vm(v0).set_face(newlf);
                self.vm(v1).set_face(newlf);
                self.vm(v2).set_face(newlf);
                // update list_edges
                let tempo = current;
                current = list_edges.insert(current, (newlf, 2));
                list_edges.erase(tempo);
                list_edges.erase(next);
                next = current;
                if v0 != va {
                    current = list_edges.prev(current);
                } else {
                    next = list_edges.next(next);
                }
            } else {
                // LEFT_TURN, COLLINEAR
                current = list_edges.next(current);
                next = list_edges.next(next);
            }
            if next == list_edges.end() {
                break;
            }
        }
    }
}

/// Constrained_triangulation_2.h:1703-1743, `compute_intersection(gt, pa, pb, pc, pd, pi)`: the
/// point when the two segments meet in a point.
pub fn compute_intersection(pa: &Point_2, pb: &Point_2, pc: &Point_2, pd: &Point_2) -> Option<Point_2> {
    match segment_2_segment_2::intersection(&[*pa, *pb], &[*pc, *pd]) {
        Segment_2_Segment_2_result::Point(p) => Some(p),
        _ => None,
    }
}

/// Constrained_triangulation_2.h:1641-1700, `intersection(gt, pa, pb, pc, pd, pi,
/// Exact_predicates_tag, Tag_true)`: the computed point, snapped to an endpoint whose box overlaps
/// the point's box dilated by 4 ulps (CGAL_CDT_2_INTERSECTION_SNAPPING_ULP_DISTANCE not defined);
/// the last such endpoint wins.
pub fn intersection(pa: &Point_2, pb: &Point_2, pc: &Point_2, pd: &Point_2) -> Option<Point_2> {
    let mut pi = compute_intersection(pa, pb, pc, pd)?;
    if pi == *pa || pi == *pb || pi == *pc || pi == *pd {
        return Some(pi);
    }
    let dist = 4;
    let mut bb = Bbox_2::of_point(&pi);
    bb.dilate(dist);
    if do_overlap(&bb, &Bbox_2::of_point(pa)) {
        pi = *pa;
    }
    if do_overlap(&bb, &Bbox_2::of_point(pb)) {
        pi = *pb;
    }
    if do_overlap(&bb, &Bbox_2::of_point(pc)) {
        pi = *pc;
    }
    if do_overlap(&bb, &Bbox_2::of_point(pd)) {
        pi = *pd;
    }
    Some(pi)
}

/// Constrained_triangulation_2.h:1779-1800, `limit_intersection(gt, pa, pb, pc, pd,
/// Exact_predicates_tag)`: which of the four endpoints is nearest to the other segment's line.
pub fn limit_intersection(pa: &Point_2, pb: &Point_2, pc: &Point_2, pd: &Point_2) -> i32 {
    let l1 = line_from_points_c2(pa, pb);
    let l2 = line_from_points_c2(pc, pd);
    let mut i = 0;
    let mut dx = squared_distance(pa, &l2);
    let db = squared_distance(pb, &l2);
    let dc = squared_distance(pc, &l1);
    let dd = squared_distance(pd, &l1);
    if db < dx {
        dx = db;
        i = 1;
    }
    if dc < dx {
        dx = dc;
        i = 2;
    }
    if dd < dx {
        i = 3;
    }
    i
}
