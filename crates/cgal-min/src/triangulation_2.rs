//! CGAL/Triangulation_2.h (CGAL 5.4) over Epick and the data structure of
//! [`crate::triangulation_data_structure_2`]: the insertion of a point (with the structurally
//! filtered locate: `inexact_locate`, then `exact_locate` from its result, Triangulation_2.h:416-
//! 423, because Epick has `Triangulation_structural_filtering_traits` true), the zig-zag walk with its
//! local `boost::rand48` coin, and the members the constrained triangulations reach. The circulators
//! (Triangulation_ds_circulators_2.h) and the line face circulator
//! (Triangulation_2/internal/Triangulation_line_face_circulator_2.h) are written out where they are
//! used, step by step as their `operator++` / `operator--` go.

use crate::exact_predicates_inexact_constructions_kernel::{compare_x_2, compare_xy_2, compare_y_2, orientation_2, side_of_oriented_circle_2, Point_2};
use crate::r#enum::{Comparison_result, Orientation, Oriented_side, Sign, EQUAL, LARGER, SMALLER};
use crate::spatial_sort::Rand48;
use crate::triangulation_data_structure_2::{ccw, cw, Edge, Face, Face_handle, Triangulation_data_structure_2, Vertex, Vertex_handle, NULL_HANDLE};

/// Triangulation_2.h:213, `enum Locate_type`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Locate_type {
    VERTEX = 0,
    EDGE,
    FACE,
    OUTSIDE_CONVEX_HULL,
    OUTSIDE_AFFINE_HULL,
}

const LEFT_TURN: Orientation = Sign::POSITIVE;
const RIGHT_TURN: Orientation = Sign::NEGATIVE;
const COLLINEAR: Orientation = Sign::ZERO;

/// Triangulation_2.h:59-760, `class Triangulation_2<Gt, Tds>`
#[derive(Debug, Clone)]
pub struct Triangulation_2 {
    /// `_tds`
    pub tds: Triangulation_data_structure_2,
    /// `_infinite_vertex`
    infinite_vertex: Vertex_handle,
}

impl Default for Triangulation_2 {
    fn default() -> Self {
        Self::new()
    }
}

impl Triangulation_2 {
    /// Triangulation_2.h:773-779, `Triangulation_2()`: `_infinite_vertex = _tds.insert_first()`.
    pub fn new() -> Self {
        let mut tds = Triangulation_data_structure_2::new();
        let infinite_vertex = tds.insert_first();
        Triangulation_2 { tds, infinite_vertex }
    }

    pub fn dimension(&self) -> i32 {
        self.tds.dimension()
    }
    /// Triangulation_2.h:268, `number_of_vertices()`: the data structure's minus the infinite one.
    pub fn number_of_vertices(&self) -> usize {
        self.tds.number_of_vertices() - 1
    }
    /// Triangulation_2.h:853-859
    pub fn infinite_vertex(&self) -> Vertex_handle {
        self.infinite_vertex
    }
    /// Triangulation_2.h:871-877, `infinite_face()`: `infinite_vertex()->face()`
    pub fn infinite_face(&self) -> Face_handle {
        self.tds.v(self.infinite_vertex).face()
    }
    /// Triangulation_2.h:862-869, `finite_vertex()`: `finite_vertices_begin()`
    pub fn finite_vertex(&self) -> Vertex_handle {
        self.tds.vertices.iter().find(|&v| v != self.infinite_vertex).expect("a finite vertex")
    }
    pub fn f(&self, f: Face_handle) -> &Face {
        self.tds.f(f)
    }
    pub fn fm(&mut self, f: Face_handle) -> &mut Face {
        self.tds.fm(f)
    }
    pub fn v(&self, v: Vertex_handle) -> &Vertex {
        self.tds.v(v)
    }
    pub fn vm(&mut self, v: Vertex_handle) -> &mut Vertex {
        self.tds.vm(v)
    }
    /// The point of vertex `v`.
    pub fn pt(&self, v: Vertex_handle) -> Point_2 {
        self.tds.v(v).point
    }
    /// Triangulation_2.h:946-952, `is_infinite(Face_handle)`
    pub fn is_infinite_face(&self, f: Face_handle) -> bool {
        self.f(f).has_vertex(self.infinite_vertex)
    }
    /// Triangulation_2.h:954-960, `is_infinite(Vertex_handle)`
    pub fn is_infinite_vertex(&self, v: Vertex_handle) -> bool {
        v == self.infinite_vertex
    }
    /// Triangulation_2.h:962-969, `is_infinite(f, i)`
    pub fn is_infinite_edge(&self, f: Face_handle, i: i32) -> bool {
        self.is_infinite_vertex(self.f(f).vertex(ccw(i))) || self.is_infinite_vertex(self.f(f).vertex(cw(i)))
    }
    /// Triangulation_2.h:3385-3392, `mirror_index(f, i)`
    pub fn mirror_index(&self, f: Face_handle, i: i32) -> i32 {
        self.tds.mirror_index(f, i)
    }
    /// Triangulation_2.h:3376-3383, `mirror_vertex(f, i)`
    pub fn mirror_vertex(&self, f: Face_handle, i: i32) -> Vertex_handle {
        self.tds.mirror_vertex(f, i)
    }
    /// Triangulation_2.h:3394-3401, `mirror_edge(e)`
    pub fn mirror_edge(&self, e: Edge) -> Edge {
        self.tds.mirror_edge(e)
    }
    /// Triangulation_2.h:1004-1010, `is_edge(va, vb, fr, i)`
    pub fn is_edge(&self, va: Vertex_handle, vb: Vertex_handle) -> Option<(Face_handle, i32)> {
        self.tds.is_edge(va, vb)
    }
    /// Triangulation_2.h:2474-2481, `delete_face(f)`
    pub fn delete_face(&mut self, f: Face_handle) {
        self.tds.delete_face(f);
    }
    /// Triangulation_2.h:2437-2444, `create_face(v1, v2, v3)`
    pub fn create_face(&mut self, v1: Vertex_handle, v2: Vertex_handle, v3: Vertex_handle) -> Face_handle {
        self.tds.create_face_vvv(v1, v2, v3)
    }

    /// Triangulation_2.h:3615-3622, `orientation(p, q, r)`
    pub fn orientation(&self, p: &Point_2, q: &Point_2, r: &Point_2) -> Orientation {
        orientation_2(p, q, r)
    }
    /// Triangulation_2.h:3571-3579, `compare_x(p, q)`
    pub fn compare_x(&self, p: &Point_2, q: &Point_2) -> Comparison_result {
        compare_x_2(p, q)
    }
    /// Triangulation_2.h:3596-3604, `compare_y(p, q)`
    pub fn compare_y(&self, p: &Point_2, q: &Point_2) -> Comparison_result {
        compare_y_2(p, q)
    }
    /// Triangulation_2.h:3581-3593, `compare_xy(p, q)`
    pub fn compare_xy(&self, p: &Point_2, q: &Point_2) -> Comparison_result {
        compare_xy_2(p, q)
    }
    /// Triangulation_2.h:3606-3612, `xy_equal(p, q)`: `compare_xy(p, q) == EQUAL`
    pub fn xy_equal(&self, p: &Point_2, q: &Point_2) -> bool {
        compare_xy_2(p, q) == EQUAL
    }

    /// Triangulation_2.h:3547-3566, `collinear_between(p, q, r)`: q strictly between p and r.
    pub fn collinear_between(&self, p: &Point_2, q: &Point_2, r: &Point_2) -> bool {
        let c_pr = self.compare_x(p, r);
        let (c_pq, c_qr);
        if c_pr == EQUAL {
            c_pq = self.compare_y(p, q);
            c_qr = self.compare_y(q, r);
        } else {
            c_pq = self.compare_x(p, q);
            c_qr = self.compare_x(q, r);
        }
        (c_pq == SMALLER && c_qr == SMALLER) || (c_pq == LARGER && c_qr == LARGER)
    }

    /// Triangulation_2.h:3485-3523, `side_of_oriented_circle(p0, p1, p2, p, perturb)` with the
    /// symbolic perturbation; the four points are sorted by `Perturbation_order` (compare_xy
    /// SMALLER), distinct points so the order is unique.
    pub fn side_of_oriented_circle_points(&self, p0: &Point_2, p1: &Point_2, p2: &Point_2, p: &Point_2, perturb: bool) -> Oriented_side {
        let os = side_of_oriented_circle_2(p0, p1, p2, p);
        if os != Sign::ZERO || !perturb {
            return os;
        }
        // We sort the points lexicographically.
        let mut points: [(usize, Point_2); 4] = [(0, *p0), (1, *p1), (2, *p2), (3, *p)];
        points.sort_by(|a, b| match compare_xy_2(&a.1, &b.1) {
            SMALLER => std::cmp::Ordering::Less,
            LARGER => std::cmp::Ordering::Greater,
            _ => std::cmp::Ordering::Equal,
        });
        for i in (1..=3).rev() {
            let which = points[i].0;
            if which == 3 {
                return Sign::NEGATIVE; // since p0 p1 p2 are non collinear
            }
            if which == 2 {
                let o = self.orientation(p0, p1, p);
                if o != COLLINEAR {
                    return o;
                }
            }
            if which == 1 {
                let o = self.orientation(p0, p, p2);
                if o != COLLINEAR {
                    return o;
                }
            }
            if which == 0 {
                let o = self.orientation(p, p1, p2);
                if o != COLLINEAR {
                    return o;
                }
            }
        }
        Sign::NEGATIVE
    }

    /// Triangulation_2.h:3525-3544, `side_of_oriented_circle(f, p, perturb)`
    pub fn side_of_oriented_circle(&self, f: Face_handle, p: &Point_2, perturb: bool) -> Oriented_side {
        if !self.is_infinite_face(f) {
            let fc = self.f(f);
            return self.side_of_oriented_circle_points(&self.pt(fc.vertex(0)), &self.pt(fc.vertex(1)), &self.pt(fc.vertex(2)), p, perturb);
        }
        let i = self.f(f).index(self.infinite_vertex);
        let o = self.orientation(&self.pt(self.f(f).vertex(ccw(i))), &self.pt(self.f(f).vertex(cw(i))), p);
        if o == Sign::NEGATIVE {
            Sign::NEGATIVE
        } else if o == Sign::POSITIVE {
            Sign::POSITIVE
        } else {
            Sign::ZERO
        }
    }

    /// The edges of `incident_edges(va)` (Triangulation_ds_circulators_2.h:482-516): from
    /// `va->face()`, `_ri = ccw(i)` in dimension 2 (2 in dimension 1), turning ccw around `va`.
    pub fn incident_edges(&self, va: Vertex_handle) -> Vec<Edge> {
        let mut out = Vec::new();
        let start = self.v(va).face();
        if start == NULL_HANDLE || self.f(start).dimension() < 1 {
            return out;
        }
        let i = self.f(start).index(va);
        let mut pos = start;
        let mut ri = if self.f(pos).dimension() == 2 { ccw(i) } else { 2 };
        loop {
            out.push((pos, ri));
            // operator++
            let i = self.f(pos).index(va);
            if self.f(pos).dimension() == 1 {
                pos = self.f(pos).neighbor(if i == 0 { 1 } else { 0 });
            } else {
                pos = self.f(pos).neighbor(ccw(i));
                let i = self.f(pos).index(va);
                ri = ccw(i);
            }
            // operator== compares _v, pos and _ri (Triangulation_ds_circulators_2.h:566-571)
            let start_ri = if self.f(start).dimension() == 2 { ccw(self.f(start).index(va)) } else { 2 };
            if pos == start && ri == start_ri {
                break;
            }
        }
        out
    }

    /// Triangulation_2.h:1012-1056, `includes_edge(va, vb, vbb, fr, i)`
    pub fn includes_edge(&self, va: Vertex_handle, vb: Vertex_handle) -> Option<(Vertex_handle, Face_handle, i32)> {
        for (f, second) in self.incident_edges(va) {
            //find the index of the other vertex of *ec
            let indv = 3 - self.f(f).index(va) - second;
            let v = self.f(f).vertex(indv);
            if !self.is_infinite_vertex(v) {
                if v == vb {
                    return Some((vb, f, second));
                }
                let orient = self.orientation(&self.pt(va), &self.pt(vb), &self.pt(v));
                if orient == COLLINEAR && self.collinear_between(&self.pt(va), &self.pt(v), &self.pt(vb)) {
                    return Some((v, f, second));
                }
            }
        }
        None
    }

    /// `finite_edges_begin()` .. `finite_edges_end()` in dimension 1 (Triangulation_ds_iterators_2.h
    /// 75-90: every face of the container, edge 2; Triangulation_2.h:188-193 skips the infinite ones).
    pub fn finite_edges_1d(&self) -> Vec<Edge> {
        debug_assert_eq!(self.dimension(), 1);
        self.tds.faces.iter().filter(|&f| !self.is_infinite_edge(f, 2)).map(|f| (f, 2)).collect()
    }

    /// Triangulation_2.h:3156-3184, `finite_face_handles()`: the faces in the container's order
    /// without the infinite ones; none below dimension 2.
    pub fn finite_face_handles(&self) -> Vec<Face_handle> {
        if self.dimension() < 2 {
            return Vec::new();
        }
        self.tds.faces.iter().filter(|&f| !self.is_infinite_face(f)).collect()
    }

    /// Triangulation_2.h:1180-1188, `insert_first(p)`
    pub fn insert_first(&mut self, p: Point_2) -> Vertex_handle {
        debug_assert_eq!(self.number_of_vertices(), 0);
        let v = self.tds.insert_second();
        self.vm(v).set_point(p);
        v
    }

    /// Triangulation_2.h:1190-1199, `insert_second(p)`
    pub fn insert_second(&mut self, p: Point_2) -> Vertex_handle {
        debug_assert_eq!(self.number_of_vertices(), 1);
        let iv = self.infinite_vertex;
        let v = self.tds.insert_dim_up(iv, true);
        self.vm(v).set_point(p);
        v
    }

    /// Triangulation_2.h:1201-1214, `insert_in_edge(p, f, i)`
    pub fn insert_in_edge(&mut self, p: Point_2, f: Face_handle, i: i32) -> Vertex_handle {
        let v = self.tds.insert_in_edge(f, i);
        self.vm(v).set_point(p);
        v
    }

    /// Triangulation_2.h:1216-1225, `insert_in_face(p, f)`
    pub fn insert_in_face(&mut self, p: Point_2, f: Face_handle) -> Vertex_handle {
        let v = self.tds.insert_in_face(f);
        self.vm(v).set_point(p);
        v
    }

    /// Triangulation_2.h:1227-1240, `insert_outside_convex_hull(p, f)`
    pub fn insert_outside_convex_hull(&mut self, p: Point_2, f: Face_handle) -> Vertex_handle {
        debug_assert!(self.is_infinite_face(f) && self.dimension() >= 1);
        let v = if self.dimension() == 1 { self.insert_outside_convex_hull_1(p, f) } else { self.insert_outside_convex_hull_2(p, f) };
        self.vm(v).set_point(p);
        v
    }

    /// Triangulation_2.h:1242-1257, `insert_outside_convex_hull_1(p, f)`
    fn insert_outside_convex_hull_1(&mut self, p: Point_2, f: Face_handle) -> Vertex_handle {
        let v = self.tds.insert_in_edge(f, 2);
        self.vm(v).set_point(p);
        v
    }

    /// Triangulation_2.h:1259-1317, `insert_outside_convex_hull_2(p, f)`; `incident_faces(inf, f)`
    /// steps with the face circulator's `operator--` (cw) and `operator++` (ccw).
    fn insert_outside_convex_hull_2(&mut self, p: Point_2, f: Face_handle) -> Vertex_handle {
        let iv = self.infinite_vertex;
        let mut ccwlist: Vec<Face_handle> = Vec::new();
        let mut cwlist: Vec<Face_handle> = Vec::new();

        let mut fc = f;
        loop {
            // fc--
            let i = self.f(fc).index(iv);
            fc = self.f(fc).neighbor(cw(i));
            let li = self.f(fc).index(iv);
            let q = self.pt(self.f(fc).vertex(ccw(li)));
            let r = self.pt(self.f(fc).vertex(cw(li)));
            if self.orientation(&p, &q, &r) == LEFT_TURN {
                ccwlist.push(fc);
            } else {
                break;
            }
        }

        fc = f;
        loop {
            // fc++
            let i = self.f(fc).index(iv);
            fc = self.f(fc).neighbor(ccw(i));
            let li = self.f(fc).index(iv);
            let q = self.pt(self.f(fc).vertex(ccw(li)));
            let r = self.pt(self.f(fc).vertex(cw(li)));
            if self.orientation(&p, &q, &r) == LEFT_TURN {
                cwlist.push(fc);
            } else {
                break;
            }
        }

        let v = self.tds.insert_in_face(f);
        self.vm(v).set_point(p);

        for &fh in &ccwlist {
            let li = ccw(self.f(fh).index(iv));
            self.tds.flip(fh, li);
        }
        for &fh in &cwlist {
            let li = cw(self.f(fh).index(iv));
            self.tds.flip(fh, li);
        }

        //reset infinite_vertex()->face();
        let mut fc = self.v(v).face();
        while !self.is_infinite_face(fc) {
            let i = self.f(fc).index(v);
            fc = self.f(fc).neighbor(ccw(i));
        }
        self.vm(iv).set_face(fc);
        v
    }

    /// Triangulation_2.h:1319-1337, `insert_outside_affine_hull(p)`
    pub fn insert_outside_affine_hull(&mut self, p: Point_2) -> Vertex_handle {
        debug_assert!(self.dimension() < 2);
        let mut conform = false;
        if self.dimension() == 1 {
            let f = self.finite_edges_1d()[0].0;
            let orient = self.orientation(&self.pt(self.f(f).vertex(0)), &self.pt(self.f(f).vertex(1)), &p);
            debug_assert!(orient != COLLINEAR);
            conform = orient == Sign::POSITIVE;
        }
        let iv = self.infinite_vertex;
        let v = self.tds.insert_dim_up(iv, conform);
        self.vm(v).set_point(p);
        v
    }

    /// Triangulation_2.h:1359-1386, `insert(p, lt, loc, li)`
    pub fn insert_located(&mut self, p: Point_2, lt: Locate_type, loc: Face_handle, li: i32) -> Vertex_handle {
        if self.number_of_vertices() == 0 {
            return self.insert_first(p);
        }
        if self.number_of_vertices() == 1 {
            if lt == Locate_type::VERTEX {
                return self.finite_vertex();
            } else {
                return self.insert_second(p);
            }
        }
        match lt {
            Locate_type::FACE => self.insert_in_face(p, loc),
            Locate_type::EDGE => self.insert_in_edge(p, loc, li),
            Locate_type::OUTSIDE_CONVEX_HULL => self.insert_outside_convex_hull(p, loc),
            Locate_type::OUTSIDE_AFFINE_HULL => self.insert_outside_affine_hull(p),
            Locate_type::VERTEX => self.f(loc).vertex(li),
        }
    }

    /// Triangulation_2.h:1339-1347, `insert(p, start)`
    pub fn insert(&mut self, p: Point_2, start: Face_handle) -> Vertex_handle {
        let (loc, lt, li) = self.locate(&p, start);
        self.insert_located(p, lt, loc, li)
    }

    /// Triangulation_2.h:440-446 and 416-423, `locate(p, lt, li, start)` with structural
    /// filtering: `exact_locate(p, lt, li, inexact_locate(p, start))`.
    pub fn locate(&self, p: &Point_2, start: Face_handle) -> (Face_handle, Locate_type, i32) {
        let s = self.inexact_locate(p, start, 2500);
        self.exact_locate(p, s)
    }

    /// Triangulation_2.h:2966-3035, `exact_locate(p, lt, li, start)` (CGAL_ZIG_ZAG_WALK)
    pub fn exact_locate(&self, p: &Point_2, mut start: Face_handle) -> (Face_handle, Locate_type, i32) {
        let li = 4;
        let mut lt = Locate_type::OUTSIDE_AFFINE_HULL;
        if self.dimension() < 0 {
            return (NULL_HANDLE, lt, li);
        }
        if self.dimension() == 0 {
            let fv = self.finite_vertex();
            let v0 = self.f(self.v(fv).face()).vertex(0);
            if self.xy_equal(p, &self.pt(v0)) {
                lt = Locate_type::VERTEX;
            }
            return (NULL_HANDLE, lt, li);
        }
        if self.dimension() == 1 {
            return self.march_locate_1d(p);
        }
        if start == NULL_HANDLE {
            let inf = self.infinite_face();
            start = self.f(inf).neighbor(self.f(inf).index(self.infinite_vertex));
        } else if self.is_infinite_face(start) {
            start = self.f(start).neighbor(self.f(start).index(self.infinite_vertex));
        }
        self.march_locate_2d(start, p)
    }

    /// Triangulation_2.h:2492-2556, `march_locate_1D(t, lt, li)`
    pub fn march_locate_1d(&self, t: &Point_2) -> (Face_handle, Locate_type, i32) {
        let iv = self.infinite_vertex;
        let mut ff = self.infinite_face();
        let mut ivi = self.f(ff).index(iv);
        let mut f = self.f(ff).neighbor(ivi);
        let pqt = self.orientation(&self.pt(self.f(f).vertex(0)), &self.pt(self.f(f).vertex(1)), t);
        if pqt == RIGHT_TURN || pqt == LEFT_TURN {
            return (NULL_HANDLE, Locate_type::OUTSIDE_AFFINE_HULL, 4);
        }

        let mut i = self.f(f).index_of_neighbor(ff);
        if self.collinear_between(t, &self.pt(self.f(f).vertex(1 - i)), &self.pt(self.f(f).vertex(i))) {
            return (ff, Locate_type::OUTSIDE_CONVEX_HULL, ivi);
        }
        if self.xy_equal(t, &self.pt(self.f(f).vertex(1 - i))) {
            return (f, Locate_type::VERTEX, 1 - i);
        }

        ff = self.f(ff).neighbor(1 - ivi); //the other infinite face
        ivi = self.f(ff).index(iv);
        f = self.f(ff).neighbor(ivi);
        i = self.f(f).index_of_neighbor(ff);
        if self.collinear_between(t, &self.pt(self.f(f).vertex(1 - i)), &self.pt(self.f(f).vertex(i))) {
            return (ff, Locate_type::OUTSIDE_CONVEX_HULL, ivi);
        }
        if self.xy_equal(t, &self.pt(self.f(f).vertex(1 - i))) {
            return (f, Locate_type::VERTEX, 1 - i);
        }

        for (ef, _) in self.finite_edges_1d() {
            let u = self.f(ef).vertex(0);
            let v = self.f(ef).vertex(1);
            if self.xy_equal(t, &self.pt(v)) {
                return (ef, Locate_type::VERTEX, 1);
            }
            if self.collinear_between(&self.pt(u), t, &self.pt(v)) {
                return (ef, Locate_type::EDGE, 2);
            }
        }
        panic!("march_locate_1D: locate step failed");
    }

    /// Triangulation_2.h:2694-2865, `march_locate_2D(c, t, lt, li)`, the zig-zag walk: a local
    /// `boost::rand48 rng` (2703) and `coin` = `uniform_smallint<>(0, 1)` over it (2705-2706), which
    /// for rand48 is `rng() % 2` (boost/random/uniform_smallint.hpp:239-273); `coin()` is drawn once
    /// per face visited.
    pub fn march_locate_2d(&self, mut c: Face_handle, t: &Point_2) -> (Face_handle, Locate_type, i32) {
        debug_assert!(!self.is_infinite_face(c));
        let mut rng = Rand48::new();
        let mut prev = NULL_HANDLE;
        let mut first = true;
        loop {
            if self.is_infinite_face(c) {
                // c must contain t in its interior
                let li = self.f(c).index(self.infinite_vertex);
                return (c, Locate_type::OUTSIDE_CONVEX_HULL, li);
            }
            let left_first = (rng.next_u32() % 2) % 2;

            let fc = self.f(c);
            let p0 = self.pt(fc.vertex(0));
            let p1 = self.pt(fc.vertex(1));
            let p2 = self.pt(fc.vertex(2));
            let (o0, o1, o2);

            if first {
                prev = c;
                first = false;
                o0 = self.orientation(&p0, &p1, t);
                if o0 == Sign::NEGATIVE {
                    c = fc.neighbor(2);
                    continue;
                }
                o1 = self.orientation(&p1, &p2, t);
                if o1 == Sign::NEGATIVE {
                    c = fc.neighbor(0);
                    continue;
                }
                o2 = self.orientation(&p2, &p0, t);
                if o2 == Sign::NEGATIVE {
                    c = fc.neighbor(1);
                    continue;
                }
            } else if left_first != 0 {
                if fc.neighbor(0) == prev {
                    prev = c;
                    o0 = self.orientation(&p0, &p1, t);
                    if o0 == Sign::NEGATIVE {
                        c = fc.neighbor(2);
                        continue;
                    }
                    o2 = self.orientation(&p2, &p0, t);
                    if o2 == Sign::NEGATIVE {
                        c = fc.neighbor(1);
                        continue;
                    }
                    o1 = Sign::POSITIVE;
                } else if fc.neighbor(1) == prev {
                    prev = c;
                    o1 = self.orientation(&p1, &p2, t);
                    if o1 == Sign::NEGATIVE {
                        c = fc.neighbor(0);
                        continue;
                    }
                    o0 = self.orientation(&p0, &p1, t);
                    if o0 == Sign::NEGATIVE {
                        c = fc.neighbor(2);
                        continue;
                    }
                    o2 = Sign::POSITIVE;
                } else {
                    prev = c;
                    o2 = self.orientation(&p2, &p0, t);
                    if o2 == Sign::NEGATIVE {
                        c = fc.neighbor(1);
                        continue;
                    }
                    o1 = self.orientation(&p1, &p2, t);
                    if o1 == Sign::NEGATIVE {
                        c = fc.neighbor(0);
                        continue;
                    }
                    o0 = Sign::POSITIVE;
                }
            } else {
                // right_first
                if fc.neighbor(0) == prev {
                    prev = c;
                    o2 = self.orientation(&p2, &p0, t);
                    if o2 == Sign::NEGATIVE {
                        c = fc.neighbor(1);
                        continue;
                    }
                    o0 = self.orientation(&p0, &p1, t);
                    if o0 == Sign::NEGATIVE {
                        c = fc.neighbor(2);
                        continue;
                    }
                    o1 = Sign::POSITIVE;
                } else if fc.neighbor(1) == prev {
                    prev = c;
                    o0 = self.orientation(&p0, &p1, t);
                    if o0 == Sign::NEGATIVE {
                        c = fc.neighbor(2);
                        continue;
                    }
                    o1 = self.orientation(&p1, &p2, t);
                    if o1 == Sign::NEGATIVE {
                        c = fc.neighbor(0);
                        continue;
                    }
                    o2 = Sign::POSITIVE;
                } else {
                    prev = c;
                    o1 = self.orientation(&p1, &p2, t);
                    if o1 == Sign::NEGATIVE {
                        c = fc.neighbor(0);
                        continue;
                    }
                    o2 = self.orientation(&p2, &p0, t);
                    if o2 == Sign::NEGATIVE {
                        c = fc.neighbor(1);
                        continue;
                    }
                    o0 = Sign::POSITIVE;
                }
            }

            // now p is in c or on its boundary
            let sum = (o0 == COLLINEAR) as i32 + (o1 == COLLINEAR) as i32 + (o2 == COLLINEAR) as i32;
            let (lt, li) = match sum {
                0 => (Locate_type::FACE, 4),
                1 => (Locate_type::EDGE, if o0 == COLLINEAR { 2 } else if o1 == COLLINEAR { 0 } else { 1 }),
                // case 2
                _ => (Locate_type::VERTEX, if o0 != COLLINEAR { 2 } else if o1 != COLLINEAR { 0 } else { 1 }),
            };
            return (c, lt, li);
        }
    }

    /// Triangulation_2.h:3050-3128, `inexact_locate(t, start, n_of_turns)`
    pub fn inexact_locate(&self, t: &Point_2, mut start: Face_handle, mut n_of_turns: i32) -> Face_handle {
        if self.dimension() < 2 {
            return start;
        }
        if start == NULL_HANDLE {
            let inf = self.infinite_face();
            start = self.f(inf).neighbor(self.f(inf).index(self.infinite_vertex));
        } else if self.is_infinite_face(start) {
            start = self.f(start).neighbor(self.f(start).index(self.infinite_vertex));
        }

        let mut prev = NULL_HANDLE;
        let mut c = start;
        let mut first = true;
        loop {
            let turns = n_of_turns;
            n_of_turns -= 1;
            if turns == 0 {
                return c;
            }
            if self.is_infinite_face(c) {
                return c;
            }
            let fc = self.f(c);
            let p0 = self.pt(fc.vertex(0));
            let p1 = self.pt(fc.vertex(1));
            let p2 = self.pt(fc.vertex(2));
            if first {
                prev = c;
                first = false;
                if has_inexact_negative_orientation(&p0, &p1, t) {
                    c = fc.neighbor(2);
                    continue;
                }
                if has_inexact_negative_orientation(&p1, &p2, t) {
                    c = fc.neighbor(0);
                    continue;
                }
                if has_inexact_negative_orientation(&p2, &p0, t) {
                    c = fc.neighbor(1);
                    continue;
                }
            } else if fc.neighbor(0) == prev {
                prev = c;
                if has_inexact_negative_orientation(&p0, &p1, t) {
                    c = fc.neighbor(2);
                    continue;
                }
                if has_inexact_negative_orientation(&p2, &p0, t) {
                    c = fc.neighbor(1);
                    continue;
                }
            } else if fc.neighbor(1) == prev {
                prev = c;
                if has_inexact_negative_orientation(&p0, &p1, t) {
                    c = fc.neighbor(2);
                    continue;
                }
                if has_inexact_negative_orientation(&p1, &p2, t) {
                    c = fc.neighbor(0);
                    continue;
                }
            } else {
                prev = c;
                if has_inexact_negative_orientation(&p2, &p0, t) {
                    c = fc.neighbor(1);
                    continue;
                }
                if has_inexact_negative_orientation(&p1, &p2, t) {
                    c = fc.neighbor(0);
                    continue;
                }
            }
            break;
        }
        c
    }
}

/// Triangulation_2.h:3130-3153, `has_inexact_negative_orientation(p, q, r)`: determinant.h's
/// `a00*a11 - a10*a01` in double, which clang contracts to `fma(a00, a11, -(a10*a01))`.
pub fn has_inexact_negative_orientation(p: &Point_2, q: &Point_2, r: &Point_2) -> bool {
    let pqx = q.x - p.x;
    let pqy = q.y - p.y;
    let prx = r.x - p.x;
    let pry = r.y - p.y;
    pqx.mul_add(pry, -(prx * pqy)) < 0.0
}
