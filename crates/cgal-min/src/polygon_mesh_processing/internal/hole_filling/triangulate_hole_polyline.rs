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
