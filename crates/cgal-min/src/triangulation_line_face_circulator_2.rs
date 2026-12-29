//! CGAL/Triangulation_2/internal/Triangulation_line_face_circulator_2.h (CGAL 5.4): the faces a
//! line from a vertex crosses, as `Constrained_triangulation_2::find_intersected_faces` walks them
//! (the constructor from a vertex and `increment()`).

use crate::exact_predicates_inexact_constructions_kernel::Point_2;
use crate::r#enum::{COLLINEAR, LEFT_TURN, RIGHT_TURN};
use crate::triangulation_2::{Triangulation_2, Triangulation_traits_2};
use crate::triangulation_data_structure_2::{ccw, cw, Face_handle, Vertex_handle, NULL_HANDLE};

/// Triangulation_line_face_circulator_2.h:50-54, `enum State`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    undefined = -1,
    vertex_vertex,
    vertex_edge,
    edge_vertex,
    edge_edge,
}

/// Triangulation_line_face_circulator_2.h:31-140, `class Triangulation_line_face_circulator_2`
#[derive(Debug, Clone)]
pub struct Triangulation_line_face_circulator_2<P = Point_2> {
    pub pos: Face_handle,
    /// `_tr == nullptr` (the null circulator)
    pub is_null: bool,
    pub s: State,
    pub i: i32,
    pub p: P,
    pub q: P,
}

impl<P: Clone> Triangulation_line_face_circulator_2<P> {
    /// Triangulation_line_face_circulator_2.h:146-232, `Triangulation_line_face_circulator_2(v, tr,
    /// dir)`: the face incident to v that the ray from v to dir enters. The face circulator around
    /// v starts at `v->face()`; `++` turns ccw, `--` cw (Triangulation_ds_circulators_2.h:247-283).
    pub fn new<Gt: Triangulation_traits_2<Point_2 = P>>(tr: &Triangulation_2<Gt>, v: Vertex_handle, dir: &P) -> Self {
        let mut c = Triangulation_line_face_circulator_2 { pos: NULL_HANDLE, is_null: false, s: State::undefined, i: 0, p: tr.pt(v), q: dir.clone() };
        let p = c.p.clone();
        let q = c.q.clone();
        let inc = |fc: Face_handle| -> Face_handle { tr.f(fc).neighbor(ccw(tr.f(fc).index(v))) };
        let dec = |fc: Face_handle| -> Face_handle { tr.f(fc).neighbor(cw(tr.f(fc).index(v))) };

        // find a finite vertex to the left of pq
        // if there is no, the line_face_circulator is null
        let mut fc = tr.v(v).face();
        let done = fc;
        let mut ic = tr.f(fc).index(v);
        let mut vt = tr.f(fc).vertex(cw(ic));
        while tr.is_infinite_vertex(vt) || tr.orientation(&p, &q, &tr.pt(vt)) != LEFT_TURN {
            fc = inc(fc);
            ic = tr.f(fc).index(v);
            vt = tr.f(fc).vertex(cw(ic));
            if fc == done {
                c.is_null = true;
                return c;
            }
        }

        // now vt is finite and to the left of pq
        let mut vr = tr.f(fc).vertex(ccw(ic));
        let mut pqr = RIGHT_TURN;
        while !tr.is_infinite_vertex(vr) && {
            pqr = tr.orientation(&p, &q, &tr.pt(vr));
            pqr == LEFT_TURN
        } {
            fc = dec(fc);
            ic = tr.f(fc).index(v);
            vr = tr.f(fc).vertex(ccw(ic));
        }

        // vr can be infinite or finite.
        // If finite [pqr] is COLLINEAR or RIGHT_TURN
        // reset vt and conclude.  vt is still finite and [pqt] still LEFT_TURN
        ic = tr.f(fc).index(v);
        if tr.is_infinite_vertex(vr) {
            fc = dec(fc);
            ic = tr.f(fc).index(v);
            vr = tr.f(fc).vertex(ccw(ic));
            pqr = tr.orientation(&p, &q, &tr.pt(vr));
            if pqr == RIGHT_TURN || pqr == COLLINEAR {
                fc = inc(fc);
                ic = tr.f(fc).index(tr.infinite_vertex());
                c.pos = fc;
                c.s = State::vertex_vertex;
                c.i = ic;
            } else {
                c.is_null = true;
            }
        } else if pqr == COLLINEAR {
            c.pos = fc;
            c.s = State::vertex_vertex;
            c.i = ccw(ic);
        } else {
            // pqr==RIGHT_TURN
            c.pos = fc;
            c.s = State::vertex_edge;
            c.i = ic;
        }
        c
    }

    /// Triangulation_line_face_circulator_2.h:415-465, `increment()`
    pub fn increment<Gt: Triangulation_traits_2<Point_2 = P>>(&mut self, tr: &Triangulation_2<Gt>) {
        debug_assert!(self.pos != NULL_HANDLE);
        if self.s == State::vertex_vertex || self.s == State::edge_vertex {
            let mut o;
            loop {
                let n = tr.f(self.pos).neighbor(cw(self.i));
                self.i = tr.f(n).index_of_neighbor(self.pos);
                self.pos = n;
                if tr.f(self.pos).vertex(self.i) == tr.infinite_vertex() {
                    o = COLLINEAR;
                    self.i = cw(self.i);
                    break;
                }
                o = tr.orientation(&self.p, &self.q, &tr.pt(tr.f(self.pos).vertex(self.i)));
                self.i = cw(self.i);
                if o != LEFT_TURN {
                    break;
                }
            }
            if o == COLLINEAR {
                self.s = State::vertex_vertex;
                self.i = ccw(self.i);
            } else {
                self.s = State::vertex_edge;
            }
        } else {
            let n = tr.f(self.pos).neighbor(self.i);
            let ni = tr.f(n).index_of_neighbor(self.pos);
            self.pos = n;
            let o = if tr.is_infinite_vertex(tr.f(self.pos).vertex(ni)) { COLLINEAR } else { tr.orientation(&self.p, &self.q, &tr.pt(tr.f(self.pos).vertex(ni))) };
            if o == LEFT_TURN {
                self.s = State::edge_edge;
                self.i = ccw(ni);
            } else if o == RIGHT_TURN {
                self.s = State::edge_edge;
                self.i = cw(ni);
            } else {
                self.s = State::edge_vertex;
                self.i = ni;
            }
        }
    }
}
