//! CGAL/Triangulation_3.h (CGAL 5.4) over `Exact_predicates_inexact_constructions_kernel`: the
//! members `Delaunay_triangulation_3`'s insertion reaches (the structural-filtering `locate`:
//! the inexact visibility walk, then the exact remembering stochastic walk with its own default
//! seeded `boost::rand48`; the insertions outside the affine hull and in an edge; the conflict zone
//! search and `insert_in_conflict`), and the finite edges and incident facets that
//! `Triangulate_hole_polyline_DT` walks.

use crate::exact_predicates_inexact_constructions_kernel::{collinear_3, compare_xyz_3, coplanar_orientation_3, equal_3, orientation_3, Point_3};
use crate::r#enum::{Bounded_side, Orientation, Sign, COLLINEAR, COPLANAR, EQUAL};
use crate::spatial_sort::Rand48;
use crate::triangulation_data_structure_3::{ccw, cw, Cell_handle, Edge, Facet, Facet_circulator, Tds_data, Triangulation_data_structure_3, Vertex_handle, NULL_HANDLE};

/// Triangulation_3.h:561-569, `enum Locate_type`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Locate_type {
    VERTEX = 0,
    EDGE,
    FACET,
    CELL,
    OUTSIDE_CONVEX_HULL,
    OUTSIDE_AFFINE_HULL,
}

/// Triangulation_3.h:647-654, `enum COLLINEAR_POSITION`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Collinear_position {
    BEFORE,
    SOURCE,
    MIDDLE,
    TARGET,
    AFTER,
}

/// Triangulation_3.h:926-928, `CGAL_T3_STRUCTURAL_FILTERING_MAX_VISITED_CELLS`
pub const CGAL_T3_STRUCTURAL_FILTERING_MAX_VISITED_CELLS: i32 = 2500;

/// determinant.h:37-52 in double as clang contracts it at -O3 with `-ffp-contract=on` (each
/// `a*b - c*d` fused on its left product, the rank-3 minor's left-associated sum fused term by term)
fn determinant_3_f64(a00: f64, a01: f64, a02: f64, a10: f64, a11: f64, a12: f64, a20: f64, a21: f64, a22: f64) -> f64 {
    let m01 = a00.mul_add(a11, -(a10 * a01));
    let m02 = a00.mul_add(a21, -(a20 * a01));
    let m12 = a10.mul_add(a21, -(a20 * a11));
    let t = m01.mul_add(a22, -(m02 * a12));
    m12.mul_add(a02, t)
}

/// Triangulation_3.h:430-2380, `class Triangulation_3<Epick, Tds>` (sequential)
#[derive(Debug, Clone)]
pub struct Triangulation_3 {
    /// `_tds`
    pub tds: Triangulation_data_structure_3,
    /// `infinite`
    pub infinite: Vertex_handle,
}

impl Default for Triangulation_3 {
    fn default() -> Self {
        Self::new()
    }
}

impl Triangulation_3 {
    /// Triangulation_3.h:720-726, `Triangulation_3()`: `init_tds()` (693-696), the infinite vertex
    pub fn new() -> Self {
        let mut tds = Triangulation_data_structure_3::new();
        let infinite = tds.insert_increase_dimension(NULL_HANDLE);
        Triangulation_3 { tds, infinite }
    }

    /// `dimension()`
    pub fn dimension(&self) -> i32 {
        self.tds.dimension()
    }

    /// `infinite_vertex()`
    pub fn infinite_vertex(&self) -> Vertex_handle {
        self.infinite
    }

    /// Triangulation_3.h:808-812, `infinite_cell()`
    pub fn infinite_cell(&self) -> Cell_handle {
        self.tds.v_cell(self.infinite)
    }

    /// `number_of_vertices()`: the finite ones
    pub fn number_of_vertices(&self) -> usize {
        self.tds.vertices.size() - 1
    }

    /// `is_infinite(v)`
    pub fn is_infinite_vertex(&self, v: Vertex_handle) -> bool {
        v == self.infinite
    }

    /// `is_infinite(c, i, j)` / `is_infinite(const Edge&)`
    pub fn is_infinite_edge(&self, e: Edge) -> bool {
        self.is_infinite_vertex(self.tds.vertex(e.0, e.1)) || self.is_infinite_vertex(self.tds.vertex(e.0, e.2))
    }

    fn pt(&self, c: Cell_handle, i: i32) -> Point_3 {
        *self.tds.point(self.tds.vertex(c, i))
    }

    /// Triangulation_3.h:656-678, `collinear_position(s, p, t)`
    pub fn collinear_position(&self, s: &Point_3, p: &Point_3, t: &Point_3) -> Collinear_position {
        let ps = compare_xyz_3(p, s);
        if ps == EQUAL {
            return Collinear_position::SOURCE;
        }
        let st = compare_xyz_3(s, t);
        if ps == st {
            return Collinear_position::BEFORE;
        }
        let pt = compare_xyz_3(p, t);
        if pt == EQUAL {
            return Collinear_position::TARGET;
        }
        if pt == st {
            return Collinear_position::MIDDLE;
        }
        Collinear_position::AFTER
    }

    /// Triangulation_3.h:3586-3620, `side_of_segment(p, p0, p1, lt, i)`
    pub fn side_of_segment(&self, p: &Point_3, p0: &Point_3, p1: &Point_3) -> (Bounded_side, Locate_type, i32) {
        match self.collinear_position(p0, p, p1) {
            Collinear_position::MIDDLE => (Bounded_side::ON_BOUNDED_SIDE, Locate_type::EDGE, 0),
            Collinear_position::SOURCE => (Bounded_side::ON_BOUNDARY, Locate_type::VERTEX, 0),
            Collinear_position::TARGET => (Bounded_side::ON_BOUNDARY, Locate_type::VERTEX, 1),
            _ => (Bounded_side::ON_UNBOUNDED_SIDE, Locate_type::OUTSIDE_CONVEX_HULL, 0),
        }
    }

    /// Triangulation_3.h:968-1004, `inexact_orientation(p, q, r, s)`
    pub fn inexact_orientation(&self, p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> Orientation {
        let (px, py, pz) = (p[0], p[1], p[2]);
        let (qx, qy, qz) = (q[0], q[1], q[2]);
        let (rx, ry, rz) = (r[0], r[1], r[2]);
        let (sx, sy, sz) = (s[0], s[1], s[2]);

        let pqx = qx - px;
        let pqy = qy - py;
        let pqz = qz - pz;
        let prx = rx - px;
        let pry = ry - py;
        let prz = rz - pz;
        let psx = sx - px;
        let psy = sy - py;
        let psz = sz - pz;

        let det = determinant_3_f64(pqx, pqy, pqz, prx, pry, prz, psx, psy, psz);
        if det > 0.0 {
            return Sign::POSITIVE;
        }
        if det < 0.0 {
            return Sign::NEGATIVE;
        }
        Sign::ZERO
    }

    /// Triangulation_3.h:1006-1018 + 942-955, `locate(p, lt, li, lj, start)` with structural
    /// filtering (Epick's `Triangulation_structural_filtering_traits` has it):
    /// `exact_locate(p, .., inexact_locate(p, start, 2500))`. Returns (cell, lt, li, lj).
    pub fn locate(&self, p: &Point_3, start: Cell_handle) -> (Cell_handle, Locate_type, i32, i32) {
        let ch = self.inexact_locate(p, start, CGAL_T3_STRUCTURAL_FILTERING_MAX_VISITED_CELLS);
        self.exact_locate(p, ch)
    }

    /// Triangulation_3.h:3121-3214, `inexact_locate(t, start, n_of_turns)`: the remembering
    /// visibility walk (not stochastic) with `inexact_orientation`
    pub fn inexact_locate(&self, t: &Point_3, mut start: Cell_handle, mut n_of_turns: i32) -> Cell_handle {
        if self.dimension() < 3 {
            return start;
        }

        // Make sure we continue from here with a finite cell.
        if start == NULL_HANDLE {
            start = self.infinite_cell();
        }

        if let Some(ind_inf) = self.tds.has_vertex(start, self.infinite) {
            start = self.tds.neighbor(start, ind_inf);
        }

        // Remembers the previous cell to avoid useless orientation tests.
        let mut previous = NULL_HANDLE;
        let mut c = start;

        // Now treat the cell c.
        'try_next_cell: loop {
            n_of_turns -= 1;

            let mut pts = [self.pt(c, 0), self.pt(c, 1), self.pt(c, 2), self.pt(c, 3)];

            // (non-stochastic) visibility walk
            for i in 0..4 {
                let next = self.tds.neighbor(c, i);
                if previous == next {
                    continue;
                }

                // We temporarily put p at i's place in pts.
                let backup = pts[i as usize];
                pts[i as usize] = *t;
                if self.inexact_orientation(&pts[0], &pts[1], &pts[2], &pts[3]) != Sign::NEGATIVE {
                    pts[i as usize] = backup;
                    continue;
                }

                if self.tds.has_vertex(next, self.infinite).is_some() {
                    // We are outside the convex hull.
                    return next;
                }

                previous = c;
                c = next;

                if n_of_turns != 0 {
                    continue 'try_next_cell;
                }
            }

            return c;
        }
    }

    /// Triangulation_3.h:2766-3118, `exact_locate(p, lt, li, lj, start)`: the remembering
    /// stochastic walk; the `boost::rand48` is a local, default seeded at each call, and
    /// `uniform_smallint(0, 3)` / `(0, 2)` take `rand48() % 4` / `% 3` (the range is much smaller
    /// than the engine's)
    pub fn exact_locate(&self, p: &Point_3, mut start: Cell_handle) -> (Cell_handle, Locate_type, i32, i32) {
        let mut li = 0;
        let mut lj = 0;

        if self.dimension() >= 1 {
            // Make sure we continue from here with a finite cell.
            if start == NULL_HANDLE {
                start = self.infinite_cell();
            }

            if let Some(ind_inf) = self.tds.has_vertex(start, self.infinite) {
                start = self.tds.neighbor(start, ind_inf);
            }
        }

        let mut rng = Rand48::new();

        match self.dimension() {
            3 => {
                // We implement the remembering visibility/stochastic walk.

                // Remembers the previous cell to avoid useless orientation tests.
                let mut previous = NULL_HANDLE;
                let mut c = start;

                // Stores the results of the 4 orientation tests.  It will be used
                // at the end to decide if p lies on a face/edge/vertex/interior.
                let mut o = [Sign::ZERO; 4];

                // Now treat the cell c.
                let mut try_next_cell = true;
                while try_next_cell {
                    try_next_cell = false;

                    let mut pts = [self.pt(c, 0), self.pt(c, 1), self.pt(c, 2), self.pt(c, 3)];

                    // For the remembering stochastic walk,
                    // we need to start trying with a random index :
                    let mut i = (rng.next_u32() % 4) as i32;

                    // for each vertex
                    let mut j = 0;
                    while !try_next_cell && j != 4 {
                        let next = self.tds.neighbor(c, i);

                        if previous == next {
                            o[i as usize] = Sign::POSITIVE;
                        } else {
                            // We temporarily put p at i's place in pts.
                            let backup = pts[i as usize];
                            pts[i as usize] = *p;
                            o[i as usize] = orientation_3(&pts[0], &pts[1], &pts[2], &pts[3]);
                            if o[i as usize] != Sign::NEGATIVE {
                                pts[i as usize] = backup;
                            } else {
                                if let Some(inf) = self.tds.has_vertex(next, self.infinite) {
                                    // We are outside the convex hull.
                                    return (next, Locate_type::OUTSIDE_CONVEX_HULL, inf, lj);
                                }
                                previous = c;
                                c = next;
                                try_next_cell = true;
                            }
                        }
                        j += 1;
                        i = (i + 1) & 3;
                    } // next vertex
                } // next cell

                // now p is in c or on its boundary
                let sum = o.iter().filter(|&&x| x == COPLANAR).count();
                let lt = match sum {
                    0 => Locate_type::CELL,
                    1 => {
                        li = if o[0] == COPLANAR {
                            0
                        } else if o[1] == COPLANAR {
                            1
                        } else if o[2] == COPLANAR {
                            2
                        } else {
                            3
                        };
                        Locate_type::FACET
                    }
                    2 => {
                        li = if o[0] != COPLANAR {
                            0
                        } else if o[1] != COPLANAR {
                            1
                        } else {
                            2
                        };
                        lj = if o[(li + 1) as usize] != COPLANAR {
                            li + 1
                        } else if o[(li + 2) as usize] != COPLANAR {
                            li + 2
                        } else {
                            li + 3
                        };
                        Locate_type::EDGE
                    }
                    _ => {
                        li = if o[0] != COPLANAR {
                            0
                        } else if o[1] != COPLANAR {
                            1
                        } else if o[2] != COPLANAR {
                            2
                        } else {
                            3
                        };
                        Locate_type::VERTEX
                    }
                };
                (c, lt, li, lj)
            }
            2 => {
                let mut c = start;

                //first tests whether p is coplanar with the current triangulation
                if orientation_3(&self.pt(c, 0), &self.pt(c, 1), &self.pt(c, 2), p) != COPLANAR {
                    return (c, Locate_type::OUTSIDE_AFFINE_HULL, 3, lj);
                }

                // if p is coplanar, location in the triangulation
                // only the facet numbered 3 exists in each cell
                loop {
                    if let Some(inf) = self.tds.has_vertex(c, self.infinite) {
                        // c must contain p in its interior
                        return (c, Locate_type::OUTSIDE_CONVEX_HULL, cw(inf), ccw(inf));
                    }

                    // else c is finite
                    // we test its edges in a random order until we find a
                    // neighbor to go further
                    let i = (rng.next_u32() % 3) as i32;
                    let p0 = self.pt(c, i);
                    let p1 = self.pt(c, ccw(i));
                    let p2 = self.pt(c, cw(i));
                    let mut o = [Sign::ZERO; 3];
                    o[0] = coplanar_orientation_3(&p0, &p1, p);
                    if o[0] == Sign::NEGATIVE {
                        c = self.tds.neighbor(c, cw(i));
                        continue;
                    }

                    o[1] = coplanar_orientation_3(&p1, &p2, p);
                    if o[1] == Sign::NEGATIVE {
                        c = self.tds.neighbor(c, i);
                        continue;
                    }

                    o[2] = coplanar_orientation_3(&p2, &p0, p);
                    if o[2] == Sign::NEGATIVE {
                        c = self.tds.neighbor(c, ccw(i));
                        continue;
                    }

                    // now p is in c or on its boundary
                    let sum = o.iter().filter(|&&x| x == COLLINEAR).count();
                    let lt = match sum {
                        0 => {
                            li = 3; // useless ?
                            Locate_type::FACET
                        }
                        1 => {
                            li = if o[0] == COLLINEAR {
                                i
                            } else if o[1] == COLLINEAR {
                                ccw(i)
                            } else {
                                cw(i)
                            };
                            lj = ccw(li);
                            Locate_type::EDGE
                        }
                        _ => {
                            li = if o[0] != COLLINEAR {
                                cw(i)
                            } else if o[1] != COLLINEAR {
                                i
                            } else {
                                ccw(i)
                            };
                            Locate_type::VERTEX
                        }
                    };
                    return (c, lt, li, lj);
                }
            }
            1 => {
                let mut c = start;

                //first tests whether p is collinear with the current triangulation
                if !collinear_3(p, &self.pt(c, 0), &self.pt(c, 1)) {
                    return (c, Locate_type::OUTSIDE_AFFINE_HULL, li, lj);
                }
                // if p is collinear, location :
                loop {
                    if self.tds.has_vertex(c, self.infinite).is_some() {
                        // c must contain p in its interior
                        return (c, Locate_type::OUTSIDE_CONVEX_HULL, li, lj);
                    }

                    // else c is finite
                    // we test on which direction to continue the traversal
                    match self.collinear_position(&self.pt(c, 0), p, &self.pt(c, 1)) {
                        Collinear_position::AFTER => {
                            c = self.tds.neighbor(c, 0);
                            continue;
                        }
                        Collinear_position::BEFORE => {
                            c = self.tds.neighbor(c, 1);
                            continue;
                        }
                        Collinear_position::MIDDLE => return (c, Locate_type::EDGE, 0, 1),
                        Collinear_position::SOURCE => return (c, Locate_type::VERTEX, 0, lj),
                        Collinear_position::TARGET => return (c, Locate_type::VERTEX, 1, lj),
                    }
                }
            }
            0 => {
                // finite_vertices_begin()
                let vit = self.tds.vertices.iter().find(|&v| v != self.infinite).expect("a finite vertex");
                let lt = if !equal_3(p, self.tds.point(vit)) {
                    Locate_type::OUTSIDE_AFFINE_HULL
                } else {
                    li = 0;
                    Locate_type::VERTEX
                };
                (self.tds.v_cell(vit), lt, li, lj)
            }
            _ => (NULL_HANDLE, Locate_type::OUTSIDE_AFFINE_HULL, li, lj),
        }
    }

    /// Triangulation_3.h:3855-3887, `insert(p, start)` then `insert(p, lt, c, li, lj)`
    pub fn insert(&mut self, p: &Point_3, start: Cell_handle) -> Vertex_handle {
        let (c, lt, li, lj) = self.locate(p, start);
        self.insert_located(p, lt, c, li, lj)
    }

    /// Triangulation_3.h:3866-3887, `insert(p, lt, c, li, lj)` (the cell and facet arms are the
    /// dimension-3 / 2 insertions `Delaunay_triangulation_3` does not route here)
    pub fn insert_located(&mut self, p: &Point_3, lt: Locate_type, c: Cell_handle, li: i32, lj: i32) -> Vertex_handle {
        match lt {
            Locate_type::VERTEX => self.tds.vertex(c, li),
            Locate_type::EDGE => self.insert_in_edge(p, c, li, lj),
            Locate_type::OUTSIDE_CONVEX_HULL => self.insert_outside_convex_hull(p, c),
            Locate_type::FACET | Locate_type::CELL => unreachable!("Triangulation_3::insert_in_facet / insert_in_cell: not reached from Delaunay_triangulation_3"),
            Locate_type::OUTSIDE_AFFINE_HULL => self.insert_outside_affine_hull(p),
        }
    }

    /// Triangulation_3.h:4131-4170, `insert_in_edge(p, c, i, j)`
    pub fn insert_in_edge(&mut self, p: &Point_3, c: Cell_handle, i: i32, j: i32) -> Vertex_handle {
        let v = self.tds.insert_in_edge(c, i, j);
        self.tds.vertices[v].point = *p;
        v
    }

    /// Triangulation_3.h:4172-4210, `insert_outside_convex_hull(p, c)` in dimension 1 (the
    /// dimension 2 / 3 arms are `Delaunay_triangulation_3`'s conflict insertion)
    pub fn insert_outside_convex_hull(&mut self, p: &Point_3, c: Cell_handle) -> Vertex_handle {
        debug_assert!(self.dimension() == 1, "insert_outside_convex_hull in dimension 2 / 3 is not reached from Delaunay_triangulation_3");
        self.insert_in_edge(p, c, 0, 1)
    }

    /// Triangulation_3.h:4212-4252, `insert_outside_affine_hull(p)`
    pub fn insert_outside_affine_hull(&mut self, p: &Point_3) -> Vertex_handle {
        debug_assert!(self.dimension() < 3);
        let reorient = match self.dimension() {
            1 => {
                let c = self.infinite_cell();
                let n = self.tds.neighbor(c, self.tds.index(c, self.infinite));
                let o = coplanar_orientation_3(&self.pt(n, 0), &self.pt(n, 1), p);
                debug_assert!(o != COLLINEAR);
                o == Sign::NEGATIVE
            }
            2 => {
                let c = self.infinite_cell();
                let n = self.tds.neighbor(c, self.tds.index(c, self.infinite));
                let o = orientation_3(&self.pt(n, 0), &self.pt(n, 1), &self.pt(n, 2), p);
                debug_assert!(o != COPLANAR);
                o == Sign::NEGATIVE
            }
            _ => false,
        };

        let v = self.tds.insert_increase_dimension(self.infinite);
        self.tds.vertices[v].point = *p;

        if reorient {
            self.tds.reorient();
        }

        v
    }

    /// Triangulation_3.h:1318-1440, `find_conflicts(d, tester, it)`: the boundary facets and the
    /// cells of the conflict zone, in the order the depth-first search (a stack) meets them; the
    /// internal facets (an `Emptyset_iterator` at every call reached here) are not collected
    pub fn find_conflicts(&mut self, d: Cell_handle, tester: &dyn Fn(&Triangulation_3, Cell_handle) -> bool) -> (Vec<Facet>, Vec<Cell_handle>) {
        debug_assert!(self.dimension() >= 2);
        let mut facets: Vec<Facet> = Vec::new();
        let mut cells: Vec<Cell_handle> = Vec::new();

        let mut cell_stack: Vec<Cell_handle> = vec![d];
        self.tds.cells[d].tds_data = Tds_data::In_conflict;
        cells.push(d);

        while let Some(c) = cell_stack.pop() {
            // For each neighbor cell
            for i in 0..self.dimension() + 1 {
                let test = self.tds.neighbor(c, i);

                // "test" is either in the conflict zone,
                // either facet-adjacent to the CZ

                if self.tds.cells[test].tds_data == Tds_data::In_conflict {
                    continue; // test was already in conflict.
                }
                if self.tds.cells[test].tds_data == Tds_data::Clear {
                    if tester(self, test) {
                        // "test" is in the conflict zone
                        cell_stack.push(test);
                        self.tds.cells[test].tds_data = Tds_data::In_conflict;
                        cells.push(test);
                        continue;
                    }

                    self.tds.cells[test].tds_data = Tds_data::On_boundary;
                }

                facets.push((c, i)); // Boundary facet.
            }
        }

        (facets, cells)
    }

    /// Triangulation_3.h:3889-4040, `insert_in_conflict(p, lt, c, li, lj, tester, hider)` in
    /// dimensions 3 and 2 with the Delaunay testers (no point is hidden: `test_initial_cell` is true
    /// and `compare_weight` is zero)
    pub fn insert_in_conflict(&mut self, p: &Point_3, lt: Locate_type, c: Cell_handle, li: i32, tester: &dyn Fn(&Triangulation_3, Cell_handle) -> bool) -> Vertex_handle {
        match self.dimension() {
            3 => {
                if lt == Locate_type::VERTEX {
                    return self.tds.vertex(c, li);
                }

                // Ok, we really insert the point now.
                // First, find the conflict region.
                let (facets, cells) = self.find_conflicts(c, tester);

                let facet = *facets.last().expect("a boundary facet");

                let v = if self.tds.is_small_hole(facets.len()) {
                    self.tds.insert_in_small_hole(&cells, &facets)
                } else {
                    let newv = self.tds.create_vertex();
                    self.tds.insert_in_hole_marked(&cells, facet.0, facet.1, newv)
                };
                self.tds.vertices[v].point = *p;
                v
            }
            2 => {
                // This check is added compared to the 3D case
                if lt == Locate_type::OUTSIDE_AFFINE_HULL {
                    return self.insert_outside_affine_hull(p);
                }

                if lt == Locate_type::VERTEX {
                    return self.tds.vertex(c, li);
                }

                // Ok, we really insert the point now.
                // First, find the conflict region.
                // (the boundary facets go to a `Oneset_iterator<Facet>`: the last one stays)
                let (facets, cells) = self.find_conflicts(c, tester);
                let facet = *facets.last().expect("a boundary facet");

                let newv = self.tds.create_vertex();
                let v = self.tds.insert_in_hole_marked(&cells, facet.0, facet.1, newv);
                self.tds.vertices[v].point = *p;
                v
            }
            _ => unreachable!("insert_in_conflict in dimension <= 1: Delaunay_triangulation_3 calls Triangulation_3::insert"),
        }
    }

    /// Triangulation_3.h `finite_edges_begin()` .. `finite_edges_end()`: the TDS's edges without
    /// those of the infinite vertex
    pub fn finite_edges(&self) -> Vec<Edge> {
        self.tds.edges().into_iter().filter(|&e| !self.is_infinite_edge(e)).collect()
    }

    /// Triangulation_3.h `incident_facets(const Edge& e)` (dimension 3): `_tds.incident_facets(e)`
    pub fn incident_facets(&self, e: Edge) -> Facet_circulator {
        debug_assert!(self.dimension() == 3);
        Facet_circulator::new(&self.tds, e)
    }
}
