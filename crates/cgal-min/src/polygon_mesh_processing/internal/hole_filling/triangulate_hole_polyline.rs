//! CGAL/Polygon_mesh_processing/internal/Hole_filling/Triangulate_hole_polyline.h (CGAL 5.4): the
//! pieces of the hole filling that the search over all triangles uses: `Lookup_table`, the validity
//! functors, `Weight_min_max_dihedral_and_area`, `Weight_calculator`, `Triangulate_hole_polyline`
//! (the search over the whole space, `Fill`) and the internal entry `triangulate_hole_polyline` with
//! `use_delaunay_triangulation == false`.
//!
//! OPEN: `Triangulate_hole_polyline_DT` (`Fill_DT`, lines 744-1140), which restricts the search to
//! the faces of a `Delaunay_triangulation_3` of the hole's points and walks that triangulation's
//! finite edges and incident facets in its own order; cgal-min has no `Delaunay_triangulation_3`.
//! It is what `PMP::triangulate_hole` runs by default (`use_delaunay_triangulation(true)`), falling
//! back to `Fill` when it finds no valid patch. `Lookup_table_map` (only `Fill_DT` uses it), the
//! 2D constrained Delaunay arm (`triangulate_hole_polyline_with_cdt`, off by default),
//! `Weight_total_edge` and `Weight_incomplete` (not selected by any libslic3r call) are not ported.

use crate::exact_predicates_inexact_constructions_kernel::collinear_3;
use crate::kernel::function_objects::approximate_dihedral_angle;
use crate::polygon_mesh_processing::measure::squared_area;
use crate::surface_mesh::Point_3;

/// Triangulate_hole_polyline.h:58-86 `Lookup_table<T>`: an `n * n` table
#[derive(Debug, Clone)]
pub struct Lookup_table<T: Clone> {
    pub n: i32,
    table: Vec<T>,
}

impl<T: Clone> Lookup_table<T> {
    /// `Lookup_table(int n, const T& t)`
    pub fn new(n: i32, t: T) -> Self {
        Lookup_table { n, table: vec![t; (n.max(0) as usize) * (n.max(0) as usize)] }
    }
    /// `put(i, j, t)`
    pub fn put(&mut self, i: i32, j: i32, t: T) {
        self.table[(i * self.n + j) as usize] = t;
    }
    /// `get(i, j)`
    pub fn get(&self, i: i32, j: i32) -> &T {
        &self.table[(i * self.n + j) as usize]
    }
}

/// Triangulate_hole_polyline.h:151-188 `Is_valid_existing_edges`: a triangle of the patch must not
/// use an edge the mesh already has between two boundary vertices that are not neighbours on the
/// boundary
#[derive(Debug, Clone)]
pub struct Is_valid_existing_edges {
    pub existing_edges: Vec<(i32, i32)>,
}

impl Is_valid_existing_edges {
    /// `Is_valid_existing_edges(existing_edges)`: sorts them
    pub fn new(mut existing_edges: Vec<(i32, i32)>) -> Self {
        existing_edges.sort();
        Is_valid_existing_edges { existing_edges }
    }

    /// `operator()(P, v0, v1, v2)`
    pub fn call(&self, _p: &[Point_3], v0: i32, v1: i32, v2: i32) -> bool {
        // border edges can not be inside existing_edges, so no need to check
        if v0 + 1 != v1 && self.existing_edges.binary_search(&(v0, v1)).is_ok() {
            return false;
        }

        if v1 + 1 != v2 && self.existing_edges.binary_search(&(v1, v2)).is_ok() {
            return false;
        }

        if self.existing_edges.binary_search(&(v2, v0)).is_ok() {
            return false;
        }

        true
    }
}

/// Triangulate_hole_polyline.h:190-197 `Is_not_degenerate_triangle`: `!CGAL::collinear`
pub fn is_not_degenerate_triangle(p: &[Point_3], v0: i32, v1: i32, v2: i32) -> bool {
    !collinear_3(&p[v0 as usize], &p[v1 as usize], &p[v2 as usize])
}

/// Triangulate_hole_polyline.h:200-214 `Is_valid_existing_edges_and_degenerate_triangle`
#[derive(Debug, Clone)]
pub struct Is_valid_existing_edges_and_degenerate_triangle {
    pub is_valid_edges: Is_valid_existing_edges,
}

impl Is_valid_existing_edges_and_degenerate_triangle {
    pub fn new(edges: Vec<(i32, i32)>) -> Self {
        Is_valid_existing_edges_and_degenerate_triangle { is_valid_edges: Is_valid_existing_edges::new(edges) }
    }
    /// `operator()(P, v0, v1, v2)`
    pub fn call(&self, p: &[Point_3], v0: i32, v1: i32, v2: i32) -> bool {
        is_not_degenerate_triangle(p, v0, v1, v2) && self.is_valid_edges.call(p, v0, v1, v2)
    }
}

/// Triangulate_hole_polyline.h:221-313 `Weight_min_max_dihedral_and_area`: first the worst
/// dihedral angle between patch triangles, then the total area
#[derive(Debug, Clone, Copy)]
pub struct Weight_min_max_dihedral_and_area {
    pub w: (f64, f64),
}

impl PartialEq for Weight_min_max_dihedral_and_area {
    /// `operator==`
    fn eq(&self, w2: &Self) -> bool {
        self.w.0 == w2.w.0 && self.w.1 == w2.w.1
    }
}

impl Weight_min_max_dihedral_and_area {
    /// `Weight_min_max_dihedral_and_area(double angle, double area)`
    pub fn from_pair(angle: f64, area: f64) -> Self {
        Weight_min_max_dihedral_and_area { w: (angle, area) }
    }

    /// Triangulate_hole_polyline.h:237-277, the constructor from the triangle `(i, j, k)` of the
    /// polyline `P` (whose first and last points are equal), `Q` the third points of the border
    /// edges (or empty) and `lambda` the table of the patch so far
    pub fn new(p: &[Point_3], q: &[Point_3], i: i32, j: i32, k: i32, lambda: &Lookup_table<i32>) -> Self {
        let n = p.len() as i32 - 1; // because the first and last point are equal

        // The CGAL::dihedral angle is measured between the oriented triangles, that is it goes from [-pi, pi]
        // What we need is the angle between the normals of the triangles between [0, pi]
        let mut ang_max: f64 = 0.0;

        // Test each edge
        let vertices = [i, j, k];
        for e in 0..3 {
            let v0 = vertices[e];
            let v1 = vertices[(e + 1) % 3];
            let v_other = vertices[(e + 2) % 3];
            let mut angle: f64 = 0.0;
            // check whether the edge is border
            if (v0 + 1 == v1 || (v0 == n - 1 && v1 == 0)) && !q.is_empty() {
                angle = 180.0 - approximate_dihedral_angle(&p[v0 as usize], &p[v1 as usize], &p[v_other as usize], &q[v0 as usize]).abs();
            } else {
                if e == 2 {
                    continue;
                }
                if *lambda.get(v0, v1) != -1 {
                    let p01 = &p[*lambda.get(v0, v1) as usize];
                    angle = 180.0 - approximate_dihedral_angle(&p[v0 as usize], &p[v1 as usize], &p[v_other as usize], p01).abs();
                }
            }
            // (std::max)(ang_max, angle): `(a < b) ? b : a`
            ang_max = if ang_max < angle { angle } else { ang_max };
        }

        Weight_min_max_dihedral_and_area { w: (ang_max, squared_area(&p[i as usize], &p[j as usize], &p[k as usize]).sqrt()) }
    }

    /// Triangulate_hole_polyline.h:280-286 `operator+`
    pub fn add(&self, w2: &Self) -> Self {
        let first = if self.w.0 < w2.w.0 { w2.w.0 } else { self.w.0 };
        Weight_min_max_dihedral_and_area::from_pair(first, self.w.1 + w2.w.1)
    }

    /// Triangulate_hole_polyline.h:288-296 `operator<`
    pub fn less(&self, w2: &Self) -> bool {
        if self.w.0 == w2.w.0 {
            return self.w.1 < w2.w.1;
        }
        self.w.0 < w2.w.0
    }

    /// `DEFAULT()`: `x + DEFAULT() == x`
    pub fn default_() -> Self {
        Weight_min_max_dihedral_and_area::from_pair(0.0, 0.0)
    }
    /// `NOT_VALID()`
    pub fn not_valid() -> Self {
        Weight_min_max_dihedral_and_area::from_pair(-1.0, -1.0)
    }
}

/// Triangulate_hole_polyline.h:439-460 `Weight_calculator<Weight_min_max_dihedral_and_area,
/// Is_valid_existing_edges_and_degenerate_triangle>`, the one `triangulate_hole_polygon_mesh` uses
#[derive(Debug, Clone)]
pub struct Weight_calculator {
    pub is_valid: Is_valid_existing_edges_and_degenerate_triangle,
}

impl Weight_calculator {
    /// `operator()(P, Q, i, j, k, lambda)`
    pub fn call(&self, p: &[Point_3], q: &[Point_3], i: i32, j: i32, k: i32, lambda: &Lookup_table<i32>) -> Weight_min_max_dihedral_and_area {
        if !self.is_valid.call(p, i, j, k) {
            return Weight_min_max_dihedral_and_area::not_valid();
        }
        Weight_min_max_dihedral_and_area::new(p, q, i, j, k, lambda)
    }
}

/// What `Triangulate_hole_polyline` hands the table of the best patch to (`Tracer_polyhedron` of
/// Triangulate_hole_polygon_mesh.h for a mesh)
pub trait Tracer {
    /// `tracer(lambda, i, k)` (with `last = true`)
    fn trace(&mut self, lambda: &Lookup_table<i32>, i: i32, k: i32);
}

/// Triangulate_hole_polyline.h:1142-1226 `Triangulate_hole_polyline<K, Tracer, WeightCalculator,
/// Lookup_table>`: the best patch over all triangles of the polyline's points
pub struct Triangulate_hole_polyline;

impl Triangulate_hole_polyline {
    /// Triangulate_hole_polyline.h:1154-1180 `operator()(P, Q, tracer, WC)`
    pub fn call(&self, p: &[Point_3], q: &[Point_3], tracer: &mut dyn Tracer, wc: &Weight_calculator) -> Weight_min_max_dihedral_and_area {
        let n = p.len() as i32 - 1; // because the first and last point are equal
        let mut w = Lookup_table::new(n, Weight_min_max_dihedral_and_area::default_()); // do not forget that these default values are not changed for [i, i+1]
        let mut lambda = Lookup_table::new(n, -1i32);

        self.triangulate_all(p, q, wc, (0, n - 1), &mut w, &mut lambda);

        if n <= 2 || *w.get(0, n - 1) == Weight_min_max_dihedral_and_area::not_valid() {
            return Weight_min_max_dihedral_and_area::not_valid();
        }

        tracer.trace(&lambda, 0, n - 1);
        *w.get(0, n - 1)
    }

    /// Triangulate_hole_polyline.h:1182-1225 `triangulate_all(P, Q, WC, range, W, lambda)`
    pub fn triangulate_all(
        &self,
        p: &[Point_3],
        q: &[Point_3],
        wc: &Weight_calculator,
        range: (i32, i32),
        w_table: &mut Lookup_table<Weight_min_max_dihedral_and_area>,
        lambda: &mut Lookup_table<i32>,
    ) {
        let mut j = 2;
        while j <= range.1 {
            // determines range (2 - 3 - 4 )
            let mut i = range.0;
            while i <= range.1 - j {
                // iterates over ranges and find min triangulation in those ranges
                let k = i + j; // like [0-2, 1-3, 2-4, ...], [0-3, 1-4, 2-5, ...]

                let mut m_min: i32 = -1;
                let mut w_min = Weight_min_max_dihedral_and_area::not_valid();
                // i is the range start (e.g. 1) k is the range end (e.g. 5) -> [1-5]. Now subdivide the region [1-5] with m -> 2,3,4
                for m in i + 1..k {
                    // now the regions i-m and m-k might be valid(constructed) patches,
                    if *w_table.get(i, m) == Weight_min_max_dihedral_and_area::not_valid() || *w_table.get(m, k) == Weight_min_max_dihedral_and_area::not_valid() {
                        continue;
                    }

                    let w_imk = wc.call(p, q, i, m, k, lambda);
                    if w_imk == Weight_min_max_dihedral_and_area::not_valid() {
                        continue;
                    }

                    let w = w_table.get(i, m).add(w_table.get(m, k)).add(&w_imk);
                    if m_min == -1 || w.less(&w_min) {
                        w_min = w;
                        m_min = m;
                    }
                }

                // can be m_min = -1 and w_min = NOT_VALID which means no possible triangulation between i-k
                w_table.put(i, k, w_min);
                lambda.put(i, k, m_min);
                i += 1;
            }
            j += 1;
        }
    }
}

/// Triangulate_hole_polyline.h:1476-1532 `triangulate_hole_polyline(points, third_points, tracer,
/// WC, use_delaunay_triangulation, k)` with `use_delaunay_triangulation == false`: the polyline
/// closed (its first point repeated at its end, the third points likewise), then `Fill`. The
/// `true` arm (`Fill_DT`, then `Fill` when it finds nothing) is OPEN (see the file's doc).
pub fn triangulate_hole_polyline_all_space(points: &[Point_3], third_points: &[Point_3], tracer: &mut dyn Tracer, wc: &Weight_calculator) -> Weight_min_max_dihedral_and_area {
    let mut p: Vec<Point_3> = points.to_vec();
    let mut q: Vec<Point_3> = third_points.to_vec();

    let front = p[0];
    let back = *p.last().expect("non-empty");
    if front[0] != back[0] || front[1] != back[1] || front[2] != back[2] {
        p.push(front);
        if !q.is_empty() && p.len() > q.len() {
            q.push(q[0]);
        }
    }

    Triangulate_hole_polyline.call(&p, &q, tracer, wc)
}

// ---------------------------------------------------------------------------------------------
// Triangulate hole with support of 3D Triangulation (Triangulate_hole_polyline.h 503-1140)
// ---------------------------------------------------------------------------------------------

use crate::boost::unordered::Boost_unordered_set;
use crate::delaunay_triangulation_3::Delaunay_triangulation_3;
use crate::triangulation_data_structure_3::{Cell_handle, Edge as Dt_edge, Facet as Dt_facet};
use std::collections::BTreeMap;

/// The search space `triangulate_DT` walks: an edge type with `vertex_first()` / `vertex_second()`
/// (the smaller and the larger vertex id), and the `IncidentFacetCirculator` of an edge as the list
/// of its facets in the circulator's order, with `get_third()`, `edge_first()` and `edge_second()`
/// of a facet (Triangulate_hole_polyline.h 916-928)
pub trait Dt_search_space {
    type Edge: Copy;
    type Facet: Copy;
    /// `Edge_wrapper::vertex_first()`
    fn vertex_first(&self, e: &Self::Edge) -> i32;
    /// `Edge_wrapper::vertex_second()`
    fn vertex_second(&self, e: &Self::Edge) -> i32;
    /// the facets `IncidentFacetCirculator fb(e, tr); do { .. } while(++fb);` visits
    fn incident_facets(&self, e: &Self::Edge) -> Vec<Self::Facet>;
    /// `fb.get_third()`
    fn get_third(&self, f: &Self::Facet, e: &Self::Edge) -> i32;
    /// `fb.edge_first()`
    fn edge_first(&self, f: &Self::Facet, e: &Self::Edge) -> Self::Edge;
    /// `fb.edge_second()`
    fn edge_second(&self, f: &Self::Facet, e: &Self::Edge) -> Self::Edge;
}

/// Triangulate_hole_polyline.h:507-571, `Incident_facet_circulator_base<Triangulate_hole_polyline_DT>`
/// over the triangulation; `DIM` picks `Incident_facet_circulator<2, ..>` (573-610: the facets 3 of
/// the edge's cell and of its neighbor across the edge) or `<3, ..>` (612-640: the TDS's facet
/// circulator)
pub struct Incident_facet_circulator_dt<'a, const DIM: i32> {
    pub tr: &'a Delaunay_triangulation_3,
}

impl<const DIM: i32> Incident_facet_circulator_dt<'_, DIM> {
    fn info(&self, c: Cell_handle, i: i32) -> i32 {
        let tds = &self.tr.tr.tds;
        tds.vertices[tds.vertex(c, i)].info
    }

    /// 563-570, `get_vertex_index(ch, info)`
    fn get_vertex_index(&self, ch: Cell_handle, info: i32) -> i32 {
        for i in 0..4 {
            if self.info(ch, i) == info {
                return i;
            }
        }
        debug_assert!(false);
        -1
    }
}

impl<const DIM: i32> Dt_search_space for Incident_facet_circulator_dt<'_, DIM> {
    type Edge = Dt_edge;
    type Facet = Dt_facet;

    /// 520-521, `Edge_wrapper::vertex_first()`
    fn vertex_first(&self, e: &Dt_edge) -> i32 {
        self.info(e.0, e.1).min(self.info(e.0, e.2))
    }

    /// 522-523, `Edge_wrapper::vertex_second()`
    fn vertex_second(&self, e: &Dt_edge) -> i32 {
        self.info(e.0, e.1).max(self.info(e.0, e.2))
    }

    fn incident_facets(&self, e: &Dt_edge) -> Vec<Dt_facet> {
        let tds = &self.tr.tr.tds;
        if DIM == 2 {
            // 582-596: f1 = Facet(e.first, 3), f2 = Facet(e.first->neighbor(3 - e.second - e.third), 3);
            // `it` starts at f1, `++` swaps, the circulator is true while it != f1
            let f1 = (e.0, 3);
            let f2 = (tds.neighbor(e.0, 3 - e.1 - e.2), 3);
            vec![f1, f2]
        } else {
            let mut fc = self.tr.tr.incident_facets(*e);
            let end = fc.pos;
            let mut out = Vec::new();
            loop {
                out.push(fc.get(tds));
                fc.increment(tds);
                if fc.pos == end {
                    break;
                }
            }
            out
        }
    }

    /// 529-543, `get_third(f, e)`: the vertex of `f` other than the edge's (may be the infinite one)
    fn get_third(&self, f: &Dt_facet, e: &Dt_edge) -> i32 {
        let v0_info = self.info(e.0, e.1);
        let v1_info = self.info(e.0, e.2);
        for i in 0..4 {
            if i == f.1 {
                continue; // skip the vertex which is not on `f`
            }
            let f3 = self.info(f.0, i);
            if f3 != v0_info && f3 != v1_info {
                return f3;
            }
        }
        debug_assert!(false);
        -1
    }

    /// 545-551, `edge_first(f, e)`
    fn edge_first(&self, f: &Dt_facet, e: &Dt_edge) -> Dt_edge {
        let v0_info = self.vertex_first(e);
        (f.0, self.get_vertex_index(f.0, v0_info), self.get_vertex_index(f.0, self.get_third(f, e)))
    }

    /// 553-559, `edge_second(f, e)`
    fn edge_second(&self, f: &Dt_facet, e: &Dt_edge) -> Dt_edge {
        let v1_info = self.vertex_second(e);
        (f.0, self.get_vertex_index(f.0, v1_info), self.get_vertex_index(f.0, self.get_third(f, e)))
    }
}

/// Triangulate_hole_polyline.h:642-732, `struct Edge_graph`: the search space of the triangulation
/// extended by every triangle on a border edge the triangulation lacks. `graph` is a `std::map`
/// keyed by the unordered pair (`Edge_comp`), each value a `boost::unordered_set<int>` of the third
/// vertices, circulated in that set's order.
#[derive(Debug, Default)]
pub struct Edge_graph {
    /// `graph`, keyed by `(min, max)`
    pub graph: BTreeMap<(i32, i32), Boost_unordered_set<i32>>,
    /// `n`
    pub n: i32,
}

fn edge_comp_key(e: (i32, i32)) -> (i32, i32) {
    if e.0 > e.1 {
        (e.1, e.0)
    } else {
        e
    }
}

impl Edge_graph {
    fn at(&mut self, e: (i32, i32)) -> &mut Boost_unordered_set<i32> {
        self.graph.entry(edge_comp_key(e)).or_default()
    }

    /// 693-718, `init<IncidentFacetCirculator>(tr, edge_exist)`
    pub fn init<S: Dt_search_space<Edge = Dt_edge>>(&mut self, tr: &Delaunay_triangulation_3, ifc: &S, edge_exist: &[bool]) {
        self.n = edge_exist.len() as i32;
        for eb in tr.tr.finite_edges() {
            let tds = &tr.tr.tds;
            let v0 = tds.vertices[tds.vertex(eb.0, eb.1)].info;
            let v1 = tds.vertices[tds.vertex(eb.0, eb.2)].info;
            self.at((v0, v1));

            for fb in ifc.incident_facets(&eb) {
                let v2 = ifc.get_third(&fb, &eb);
                if v2 == -1 {
                    continue;
                }
                self.at((v0, v1)).insert(v2);
            }
        }

        let n = self.n;
        for i in 0..n {
            if edge_exist[i as usize] {
                continue;
            }
            let v0 = if i == n - 1 { 0 } else { i };
            let v1 = if i == n - 1 { n - 1 } else { i + 1 };
            self.add_all_possible_to_edge((v0, v1));
        }
    }

    /// 720-728, `add_all_possible_to_edge(e)`
    pub fn add_all_possible_to_edge(&mut self, e: (i32, i32)) {
        self.at(e);
        for i in 0..self.n {
            if i == e.0 || i == e.1 {
                continue;
            }
            self.at(e).insert(i);
            self.at((i, e.0)).insert(e.1);
            self.at((i, e.1)).insert(e.0);
        }
    }
}

impl Dt_search_space for Edge_graph {
    type Edge = (i32, i32);
    type Facet = i32;

    /// 662, `Edge_wrapper::vertex_first()`
    fn vertex_first(&self, e: &(i32, i32)) -> i32 {
        e.0.min(e.1)
    }

    /// 663, `Edge_wrapper::vertex_second()`
    fn vertex_second(&self, e: &(i32, i32)) -> i32 {
        e.0.max(e.1)
    }

    /// 667-676: the edge's set in its order (the edge is in the graph)
    fn incident_facets(&self, e: &(i32, i32)) -> Vec<i32> {
        self.graph.get(&edge_comp_key(*e)).expect("the edge is in the graph").in_order()
    }

    /// 683, `get_third()`
    fn get_third(&self, f: &i32, _e: &(i32, i32)) -> i32 {
        *f
    }

    /// 684, `edge_first()`
    fn edge_first(&self, f: &i32, e: &(i32, i32)) -> (i32, i32) {
        (self.vertex_first(e), *f)
    }

    /// 685, `edge_second()`
    fn edge_second(&self, f: &i32, e: &(i32, i32)) -> (i32, i32) {
        (self.vertex_second(e), *f)
    }
}

/// Triangulate_hole_polyline.h:744-1140, `Triangulate_hole_polyline_DT<K, Tracer, WeightCalculator,
/// Lookup_table_map>` (`Lookup_table_map`'s `get` of an absent key is the default and its `put` of
/// the default erases: the dense `Lookup_table` holds the same values). `cell_block_address_ranks`
/// is the allocator's order of the triangulation's cell blocks (`None`: increasing addresses), which
/// decides the order of its finite edges.
#[derive(Debug, Clone, Default)]
pub struct Triangulate_hole_polyline_DT {
    pub cell_block_address_ranks: Option<Vec<usize>>,
}

impl Triangulate_hole_polyline_DT {
    /// Triangulate_hole_polyline.h:775-841, `operator()(P, Q, tracer, WC)`
    pub fn call(&self, p: &[Point_3], q: &[Point_3], tracer: &mut dyn Tracer, wc: &Weight_calculator) -> Weight_min_max_dihedral_and_area {
        let n = p.len() as i32 - 1; // because the first and last point are equal
        let mut tr = Delaunay_triangulation_3::new();
        let mut edge_exist: Vec<bool> = Vec::new();
        let range = (0, n - 1);
        let res = self.construct_3d_triangulation(p, range, &mut tr, &mut edge_exist);
        if !res.2 {
            return Weight_min_max_dihedral_and_area::not_valid();
        }

        // all border edges inside 3D Triangulation
        if res.1 {
            let mut w = Lookup_table::new(n, Weight_min_max_dihedral_and_area::default_()); // do not forget that these default values are not changed for [i, i+1]
            let mut lambda = Lookup_table::new(n, -1i32);

            let e_start = res.0.expect("the start edge");
            if tr.dimension() == 3 {
                let ifc = Incident_facet_circulator_dt::<3> { tr: &tr };
                Self::triangulate_dt(p, q, &mut w, &mut lambda, e_start, &ifc, wc, false);
            } else {
                debug_assert!(tr.dimension() == 2);
                let ifc = Incident_facet_circulator_dt::<2> { tr: &tr };
                Self::triangulate_dt(p, q, &mut w, &mut lambda, e_start, &ifc, wc, false);
            }

            if *w.get(0, n - 1) == Weight_min_max_dihedral_and_area::not_valid() {
                return Weight_min_max_dihedral_and_area::not_valid();
            }

            tracer.trace(&lambda, 0, n - 1);
            return *w.get(0, n - 1);
        }

        // How to handle missing border edges
        self.fill_by_extra_triangles(&tr, &edge_exist, p, q, tracer, wc)
    }

    /// Triangulate_hole_polyline.h:856-927, `triangulate_DT<IncidentFacetCirculator>(P, Q, W,
    /// lambda, e, tr, WC, produce_incomplete)`
    #[allow(clippy::too_many_arguments)]
    pub fn triangulate_dt<S: Dt_search_space>(
        p: &[Point_3],
        q: &[Point_3],
        w_table: &mut Lookup_table<Weight_min_max_dihedral_and_area>,
        lambda: &mut Lookup_table<i32>,
        e: S::Edge,
        tr: &S,
        wc: &Weight_calculator,
        produce_incomplete: bool,
    ) {
        let v0 = tr.vertex_first(&e);
        let v1 = tr.vertex_second(&e);
        debug_assert!(v0 < v1); // vertex_first() should always return vertex with smaller index
        debug_assert!(v0 != -1); // edge can not be incident to infinite vertex

        if v0 + 1 == v1 || // border edge - should not check v0 = 0, v1 = n-1, because it is the initial edge where the algorithm starts
            *w_table.get(v0, v1) != Weight_min_max_dihedral_and_area::default_()
        // the range is previously processed
        {
            return;
        }

        let mut m_min: i32 = -1;
        let mut w_min = Weight_min_max_dihedral_and_area::not_valid();

        for fb in tr.incident_facets(&e) {
            let v2 = tr.get_third(&fb, &e);
            if v2 < v0 || v2 > v1 {
                continue; // this will also skip infinite vertex
            }

            if wc.call(p, q, v0, v2, v1, lambda) == Weight_min_max_dihedral_and_area::not_valid() {
                continue; // computed weight in here is not correct weight
                          // since max dih angle requires neighbor ranges to be already computed. It is just for checking validity.
            }

            let mut w = Weight_min_max_dihedral_and_area::default_();

            let e0 = tr.edge_first(&fb, &e); // edge v0-v2
            debug_assert!(tr.vertex_first(&e0) == v0 && tr.vertex_second(&e0) == v2);
            Self::triangulate_dt(p, q, w_table, lambda, e0, tr, wc, produce_incomplete); // region v0-v2
            let we0 = *w_table.get(v0, v2);

            if !produce_incomplete && we0 == Weight_min_max_dihedral_and_area::not_valid() {
                continue; // not producing incomplete patches and failed to fill sub-range v0-v2, so no reason to proceed
            }
            if we0 != Weight_min_max_dihedral_and_area::not_valid() {
                // to not consider we0 if it is NOT_VALID (it is valid when produce_incomplete = true)
                w = w.add(&we0);
            }

            let e1 = tr.edge_second(&fb, &e); // edge v2-v1
            debug_assert!(tr.vertex_first(&e1) == v2 && tr.vertex_second(&e1) == v1);
            Self::triangulate_dt(p, q, w_table, lambda, e1, tr, wc, produce_incomplete); // region v2-v1
            let we1 = *w_table.get(v2, v1);

            if !produce_incomplete && we1 == Weight_min_max_dihedral_and_area::not_valid() {
                continue;
            }
            if we1 != Weight_min_max_dihedral_and_area::not_valid() {
                // to not consider we1 if it is NOT_VALID (it is valid when produce_incomplete = true)
                w = w.add(&we1);
            }

            w = w.add(&wc.call(p, q, v0, v2, v1, lambda));
            if m_min == -1 || w.less(&w_min) {
                w_min = w;
                m_min = v2;
            }
        }

        // can be m_min = -1 and w_min = NOT_VALID which means no possible triangulation between v0-v1
        w_table.put(v0, v1, w_min);
        lambda.put(v0, v1, m_min);
    }

    /// Triangulate_hole_polyline.h:929-978, `construct_3D_triangulation(P, h, tr, edge_exist)`:
    /// returns [the h.first-h.second edge, whether all border edges are in the triangulation,
    /// whether its dimension is at least 2]
    pub fn construct_3d_triangulation(&self, p: &[Point_3], h: (i32, i32), tr: &mut Delaunay_triangulation_3, edge_exist: &mut Vec<bool>) -> (Option<Dt_edge>, bool, bool) {
        // construct 3D tr with P[h.first], P[h.second] also assign ids from h.first to h.second
        let mut e: Option<Dt_edge> = None;
        let n_border = h.1 - h.0 + 1;
        let values: Vec<(Point_3, i32)> = (h.0..=h.1).map(|i| (p[i as usize], i)).collect();
        tr.insert_with_info(&values);
        let inf = tr.tr.infinite_vertex();
        tr.tr.tds.vertices[inf].info = -1;
        tr.tr.tds.cell_block_address_ranks = self.cell_block_address_ranks.clone();

        if tr.dimension() < 2 {
            return (e, false, false);
        }

        // check whether all edges are included in DT, and get v0-vn-1 edge
        *edge_exist = vec![false; n_border as usize];
        let mut nb_exists = 0;
        let mut v_first_v_second_edge: Option<Dt_edge> = None; // range.first - range.second edge
        let tds = &tr.tr.tds;
        for eb in tr.tr.finite_edges() {
            let mut v0_id = tds.vertices[tds.vertex(eb.0, eb.1)].info;
            let mut v1_id = tds.vertices[tds.vertex(eb.0, eb.2)].info;
            if v0_id > v1_id {
                std::mem::swap(&mut v0_id, &mut v1_id);
            }

            // to start from v0 vn-1 edge
            if v0_id == h.0 && v1_id == h.1 {
                v_first_v_second_edge = Some(eb);
            }

            // check whether the edge is border edge
            let mut border_id = -1;
            if v0_id + 1 == v1_id {
                border_id = v0_id;
            } else if v0_id == h.0 && v1_id == h.1 {
                border_id = v1_id;
            }

            if border_id != -1 && !edge_exist[(border_id - h.0) as usize] {
                nb_exists += 1;
                edge_exist[(border_id - h.0) as usize] = true;
            }
        }
        debug_assert!(n_border >= nb_exists);

        let is_3d_t_complete = nb_exists == n_border;
        if edge_exist[(n_border - 1) as usize] {
            e = v_first_v_second_edge;
        }
        (e, is_3d_t_complete, true)
    }

    /// Triangulate_hole_polyline.h:1101-1138, `fill_by_extra_triangles(tr, edge_exist, P, Q, tracer, WC)`
    pub fn fill_by_extra_triangles(&self, tr: &Delaunay_triangulation_3, edge_exist: &[bool], p: &[Point_3], q: &[Point_3], tracer: &mut dyn Tracer, wc: &Weight_calculator) -> Weight_min_max_dihedral_and_area {
        let n = edge_exist.len() as i32;
        let mut w = Lookup_table::new(n, Weight_min_max_dihedral_and_area::default_()); // do not forget that these default values are not changed for [i, i+1]
        let mut lambda = Lookup_table::new(n, -1i32);

        let mut edge_graph = Edge_graph::default();

        if tr.dimension() == 3 {
            edge_graph.init(tr, &Incident_facet_circulator_dt::<3> { tr }, edge_exist);
        } else {
            edge_graph.init(tr, &Incident_facet_circulator_dt::<2> { tr }, edge_exist);
        }

        let e_start = (0, n - 1);
        Self::triangulate_dt(p, q, &mut w, &mut lambda, e_start, &edge_graph, wc, false);

        if *w.get(0, n - 1) == Weight_min_max_dihedral_and_area::not_valid() {
            return Weight_min_max_dihedral_and_area::not_valid();
        }

        tracer.trace(&lambda, 0, n - 1);
        *w.get(0, n - 1)
    }
}

/// Triangulate_hole_polyline.h:1476-1532 `triangulate_hole_polyline(points, third_points, tracer,
/// WC, use_delaunay_triangulation, k)`: the polyline closed (its first point repeated at its end,
/// the third points likewise), then `Fill_DT` when `use_delaunay_triangulation`, and `Fill` when it
/// was not used or found no valid patch. `cell_block_address_ranks`: see
/// `Triangulate_hole_polyline_DT`.
pub fn triangulate_hole_polyline(
    points: &[Point_3],
    third_points: &[Point_3],
    tracer: &mut dyn Tracer,
    wc: &Weight_calculator,
    use_delaunay_triangulation: bool,
    cell_block_address_ranks: Option<Vec<usize>>,
) -> Weight_min_max_dihedral_and_area {
    let mut p: Vec<Point_3> = points.to_vec();
    let mut q: Vec<Point_3> = third_points.to_vec();

    let front = p[0];
    let back = *p.last().expect("non-empty");
    if front[0] != back[0] || front[1] != back[1] || front[2] != back[2] {
        p.push(front);
        if !q.is_empty() && p.len() > q.len() {
            q.push(q[0]);
        }
    }

    let mut w = if use_delaunay_triangulation {
        Triangulate_hole_polyline_DT { cell_block_address_ranks }.call(&p, &q, tracer, wc)
    } else {
        Triangulate_hole_polyline.call(&p, &q, tracer, wc)
    };

    if use_delaunay_triangulation && w == Weight_min_max_dihedral_and_area::not_valid() {
        w = Triangulate_hole_polyline.call(&p, &q, tracer, wc);
    }

    w
}
