//! CGAL/Delaunay_triangulation_3.h (CGAL 5.4) over `Exact_predicates_inexact_constructions_kernel`
//! with `Triangulation_vertex_base_with_info_3<int>` and `Delaunay_triangulation_cell_base_3`, as
//! `Triangulate_hole_polyline_DT` uses it: the range insertion of (point, info) pairs (spatially
//! sorted, then one point after the other with the previous vertex as the hint), and the insertion
//! of a point through the conflict zone with the symbolically perturbed in-sphere and in-circle
//! tests.

use crate::exact_predicates_inexact_constructions_kernel::{compare_xyz_3, coplanar_orientation_3, coplanar_side_of_bounded_circle_3, orientation_3, side_of_oriented_sphere_3, Point_3};
use crate::r#enum::{bounded_side_from_sign, Bounded_side, Oriented_side, Sign, COLLINEAR, COPLANAR, ON_ORIENTED_BOUNDARY, SMALLER};
use crate::spatial_sort::spatial_sort_3;
use crate::triangulation_3::{Locate_type, Triangulation_3};
use crate::triangulation_data_structure_3::{next_around_edge, Cell_handle, Vertex_handle, NULL_HANDLE};

fn sign_mul(a: Sign, b: Sign) -> Sign {
    match a.as_i32() * b.as_i32() {
        x if x < 0 => Sign::NEGATIVE,
        0 => Sign::ZERO,
        _ => Sign::POSITIVE,
    }
}

/// libc++'s `std::sort` of a few distinct points under `Perturbation_order` (Triangulation_3.h
/// 680-690: `compare_xyz(*p, *q) == SMALLER`): the points are distinct, so the order is the unique
/// lexicographic one whatever the sorting network
fn perturbation_sort(points: &mut [usize], pts: &[Point_3]) {
    points.sort_by(|&a, &b| {
        let c = compare_xyz_3(&pts[a], &pts[b]);
        if c == SMALLER {
            std::cmp::Ordering::Less
        } else if c == Sign::ZERO {
            std::cmp::Ordering::Equal
        } else {
            std::cmp::Ordering::Greater
        }
    });
}

/// Delaunay_triangulation_3.h:78-1060, `class Delaunay_triangulation_3<Epick, Tds>` (sequential)
#[derive(Debug, Clone, Default)]
pub struct Delaunay_triangulation_3 {
    pub tr: Triangulation_3,
}

impl Delaunay_triangulation_3 {
    /// `Delaunay_triangulation_3()`
    pub fn new() -> Self {
        Delaunay_triangulation_3 { tr: Triangulation_3::new() }
    }

    /// `dimension()`
    pub fn dimension(&self) -> i32 {
        self.tr.dimension()
    }

    /// Delaunay_triangulation_3.h:405-475, `insert_with_info<pair<Point, int>>(first, last)`
    /// (sequential): the indices spatially sorted through `Spatial_sort_traits_adapter_3`, then
    /// each point inserted with the previous vertex as the hint and its info set
    pub fn insert_with_info(&mut self, values: &[(Point_3, i32)]) -> usize {
        let n = self.tr.number_of_vertices();
        let points: Vec<Point_3> = values.iter().map(|v| v.0).collect();
        let infos: Vec<i32> = values.iter().map(|v| v.1).collect();
        let mut indices: Vec<usize> = (0..values.len()).collect();

        spatial_sort_3(&mut indices, |&i: &usize| points[i]);

        let mut hint = NULL_HANDLE;
        for &it in &indices {
            hint = self.insert_hint(&points[it], hint);
            if hint != NULL_HANDLE {
                self.tr.tds.vertices[hint].info = infos[it];
            }
        }

        self.tr.number_of_vertices() - n
    }

    /// Delaunay_triangulation_3.h:508-512, `insert(p, hint)`
    pub fn insert_hint(&mut self, p: &Point_3, hint: Vertex_handle) -> Vertex_handle {
        let start = if hint == NULL_HANDLE { self.tr.infinite_cell() } else { self.tr.tds.v_cell(hint) };
        self.insert(p, start)
    }

    /// Delaunay_triangulation_3.h:1073-1095, `insert(p, start)` (sequential)
    pub fn insert(&mut self, p: &Point_3, start: Cell_handle) -> Vertex_handle {
        let (c, lt, li, lj) = self.tr.locate(p, start);
        self.insert_located(p, lt, c, li, lj)
    }

    /// Delaunay_triangulation_3.h:1097-1123, `insert(p, lt, c, li, lj)`
    pub fn insert_located(&mut self, p: &Point_3, lt: Locate_type, c: Cell_handle, li: i32, _lj: i32) -> Vertex_handle {
        match self.dimension() {
            3 => {
                let pp = *p;
                // Conflict_tester_3 (805-827): side_of_sphere(c, p, true) == ON_BOUNDED_SIDE
                let tester = move |t: &Triangulation_3, c: Cell_handle| Self::side_of_sphere_cell(t, c, &pp, true) == Bounded_side::ON_BOUNDED_SIDE;
                self.tr.insert_in_conflict(p, lt, c, li, &tester)
            }
            2 => {
                let pp = *p;
                // Conflict_tester_2 (829-851): side_of_circle(c, 3, p, true) == ON_BOUNDED_SIDE
                let tester = move |t: &Triangulation_3, c: Cell_handle| Self::side_of_circle(t, c, 3, &pp, true) == Bounded_side::ON_BOUNDED_SIDE;
                self.tr.insert_in_conflict(p, lt, c, li, &tester)
            }
            _ => {
                // dimension <= 1
                // Do not use the generic insert.
                self.tr.insert(p, c)
            }
        }
    }

    /// Delaunay_triangulation_3.h:1379-1418, `side_of_oriented_sphere(p0, p1, p2, p3, p, perturb)`
    pub fn side_of_oriented_sphere(p0: &Point_3, p1: &Point_3, p2: &Point_3, p3: &Point_3, p: &Point_3, perturb: bool) -> Oriented_side {
        let os = side_of_oriented_sphere_3(p0, p1, p2, p3, p);

        if os != ON_ORIENTED_BOUNDARY || !perturb {
            return os;
        }

        // We are now in a degenerate case => we do a symbolic perturbation.

        // We sort the points lexicographically.
        let pts = [*p0, *p1, *p2, *p3, *p];
        let mut points = [0usize, 1, 2, 3, 4];
        perturbation_sort(&mut points, &pts);

        // We successively look whether the leading monomial, then 2nd monomial
        // of the determinant has non null coefficient.
        // 2 iterations are enough (cf paper)
        for i in (3..=4).rev() {
            if points[i] == 4 {
                return Sign::NEGATIVE; // since p0 p1 p2 p3 are non coplanar
                                       // and positively oriented
            }
            if points[i] == 3 {
                let o = orientation_3(p0, p1, p2, p);
                if o != COPLANAR {
                    return o;
                }
            }
            if points[i] == 2 {
                let o = orientation_3(p0, p1, p, p3);
                if o != COPLANAR {
                    return o;
                }
            }
            if points[i] == 1 {
                let o = orientation_3(p0, p, p2, p3);
                if o != COPLANAR {
                    return o;
                }
            }
            if points[i] == 0 {
                let o = orientation_3(p, p1, p2, p3);
                if o != COPLANAR {
                    return o;
                }
            }
        }

        debug_assert!(false);
        Sign::NEGATIVE
    }

    /// Delaunay_triangulation_3.h:1420-1468, `coplanar_side_of_bounded_circle(p0, p1, p2, p, perturb)`
    pub fn coplanar_side_of_bounded_circle(p0: &Point_3, p1: &Point_3, p2: &Point_3, p: &Point_3, perturb: bool) -> Bounded_side {
        let bs = coplanar_side_of_bounded_circle_3(p0, p1, p2, p);

        if bs != Bounded_side::ON_BOUNDARY || !perturb {
            return bs;
        }

        // We are now in a degenerate case => we do a symbolic perturbation.

        // We sort the points lexicographically.
        let pts = [*p0, *p1, *p2, *p];
        let mut points = [0usize, 1, 2, 3];
        perturbation_sort(&mut points, &pts);

        let local = coplanar_orientation_3(p0, p1, p2);

        // we successively look whether the leading monomial, then 2nd monimial,
        // then 3rd monomial, of the determinant which has non null coefficient
        for i in (1..=3).rev() {
            if points[i] == 3 {
                return Bounded_side::ON_UNBOUNDED_SIDE; // since p0 p1 p2 are non collinear
                                                        // but not necessarily positively oriented
            }
            if points[i] == 2 {
                let o = coplanar_orientation_3(p0, p1, p);
                if o != COLLINEAR {
                    return bounded_side_from_sign(sign_mul(o, local));
                }
            }
            if points[i] == 1 {
                let o = coplanar_orientation_3(p0, p, p2);
                if o != COLLINEAR {
                    return bounded_side_from_sign(sign_mul(o, local));
                }
            }
            if points[i] == 0 {
                let o = coplanar_orientation_3(p, p1, p2);
                if o != COLLINEAR {
                    return bounded_side_from_sign(sign_mul(o, local));
                }
            }
        }

        // case when the first non null coefficient is the coefficient of
        // the 4th monomial
        bounded_side_from_sign(local.opposite()) //ON_UNBOUNDED_SIDE;
    }

    /// Delaunay_triangulation_3.h:741-745, `side_of_sphere(c, p, perturb)`
    fn side_of_sphere_cell(t: &Triangulation_3, c: Cell_handle, p: &Point_3, perturb: bool) -> Bounded_side {
        let v = t.tds.cells[c].v;
        Self::side_of_sphere(t, v[0], v[1], v[2], v[3], p, perturb)
    }

    /// Delaunay_triangulation_3.h:1474-1521, `side_of_sphere(v0, v1, v2, v3, p, perturb)`
    pub fn side_of_sphere(t: &Triangulation_3, v0: Vertex_handle, v1: Vertex_handle, v2: Vertex_handle, v3: Vertex_handle, p: &Point_3, perturb: bool) -> Bounded_side {
        debug_assert!(t.dimension() == 3);
        let pt = |v: Vertex_handle| *t.tds.point(v);

        if t.is_infinite_vertex(v0) {
            let o = orientation_3(&pt(v2), &pt(v1), &pt(v3), p);
            if o != COPLANAR {
                return bounded_side_from_sign(o);
            }
            return Self::coplanar_side_of_bounded_circle(&pt(v2), &pt(v1), &pt(v3), p, perturb);
        }

        if t.is_infinite_vertex(v1) {
            let o = orientation_3(&pt(v2), &pt(v3), &pt(v0), p);
            if o != COPLANAR {
                return bounded_side_from_sign(o);
            }
            return Self::coplanar_side_of_bounded_circle(&pt(v2), &pt(v3), &pt(v0), p, perturb);
        }

        if t.is_infinite_vertex(v2) {
            let o = orientation_3(&pt(v1), &pt(v0), &pt(v3), p);
            if o != COPLANAR {
                return bounded_side_from_sign(o);
            }
            return Self::coplanar_side_of_bounded_circle(&pt(v1), &pt(v0), &pt(v3), p, perturb);
        }

        if t.is_infinite_vertex(v3) {
            let o = orientation_3(&pt(v0), &pt(v1), &pt(v2), p);
            if o != COPLANAR {
                return bounded_side_from_sign(o);
            }
            return Self::coplanar_side_of_bounded_circle(&pt(v0), &pt(v1), &pt(v2), p, perturb);
        }

        bounded_side_from_sign(Self::side_of_oriented_sphere(&pt(v0), &pt(v1), &pt(v2), &pt(v3), p, perturb))
    }

    /// Delaunay_triangulation_3.h:1522-1610, `side_of_circle(c, i, p, perturb)`
    pub fn side_of_circle(t: &Triangulation_3, c: Cell_handle, i: i32, p: &Point_3, perturb: bool) -> Bounded_side {
        debug_assert!(t.dimension() >= 2);
        let pt = |v: Vertex_handle| *t.tds.point(v);
        let cv = |k: i32| t.tds.vertex(c, k);

        if t.dimension() == 2 {
            debug_assert!(i == 3);
            // the triangulation is supposed to be valid, ie the facet
            // with vertices 0 1 2 in this order is positively oriented
            let Some(i3) = t.tds.has_vertex(c, t.infinite_vertex()) else {
                return Self::coplanar_side_of_bounded_circle(&pt(cv(0)), &pt(cv(1)), &pt(cv(2)), p, perturb);
            };
            // else infinite facet
            // v1, v2 finite vertices of the facet such that v1,v2,infinite
            // is positively oriented
            let v1 = cv(crate::triangulation_data_structure_3::ccw(i3));
            let v2 = cv(crate::triangulation_data_structure_3::cw(i3));
            let o = coplanar_orientation_3(&pt(v1), &pt(v2), p);
            if o != COLLINEAR {
                return bounded_side_from_sign(o);
            }
            // because p is in f iff
            // it does not lie on the same side of v1v2 as vn
            // case when p collinear with v1v2
            return t.side_of_segment(p, &pt(v1), &pt(v2)).0;
        }

        // else dimension == 3
        debug_assert!((0..4).contains(&i));
        let i3 = t.tds.has_vertex(c, t.infinite_vertex());
        if i3.is_none() || i3 != Some(i) {
            // finite facet
            // initialization of i0 i1 i2, vertices of the facet positively
            // oriented (if the triangulation is valid)
            let i0 = if i > 0 { 0 } else { 1 };
            let i1 = if i > 1 { 1 } else { 2 };
            let i2 = if i > 2 { 2 } else { 3 };
            return Self::coplanar_side_of_bounded_circle(&pt(cv(i0)), &pt(cv(i1)), &pt(cv(i2)), p, perturb);
        }
        let i3 = i3.expect("infinite facet");

        //else infinite facet
        // v1, v2 finite vertices of the facet such that v1,v2,infinite
        // is positively oriented
        let v1 = cv(next_around_edge(i3, i));
        let v2 = cv(next_around_edge(i, i3));
        let o = sign_mul(coplanar_orientation_3(&pt(v1), &pt(v2), &pt(cv(i))), coplanar_orientation_3(&pt(v1), &pt(v2), p));
        // then the code is duplicated from 2d case
        if o != COLLINEAR {
            return bounded_side_from_sign(o.opposite());
        }
        // because p is in f iff
        // it is not on the same side of v1v2 as c->vertex(i)
        // case when p collinear with v1v2
        t.side_of_segment(p, &pt(v1), &pt(v2)).0
    }
}
