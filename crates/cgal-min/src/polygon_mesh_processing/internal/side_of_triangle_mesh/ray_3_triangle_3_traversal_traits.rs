//! CGAL/Polygon_mesh_processing/internal/Side_of_triangle_mesh/Ray_3_Triangle_3_traversal_traits.h
//! (CGAL 5.4): what the AABB traversal of `Point_inside_vertical_ray_cast` does at each triangle:
//! count the crossings, stop on the boundary or on a degenerate crossing. The vertical arm
//! (`Tag_true`) works in the xy projection; the general arm calls Ray_3_Triangle_3_do_intersect's
//! endpoint visitor.

use crate::exact_predicates_inexact_constructions_kernel::{orientation_2, orientation_3, Point_2, Point_3};
use crate::exact_predicates_exact_constructions_kernel::lazy_3;
use crate::gmpq::Gmpq;
use crate::intersections_3::ray_3_triangle_3_do_intersect::{do_intersect as r3t3_do_intersect, do_intersect_k, Epeck_exact_r3t3, R3T3_intersection, R3t3_do_intersect_endpoint_position_visitor};
use crate::r#enum::Sign::{NEGATIVE, POSITIVE, ZERO};

/// `boost::logic::tribool`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tribool {
    True,
    False,
    Indeterminate,
}

/// `Bbox_3` as `[xmin, ymin, zmin, xmax, ymax, zmax]`
pub type Bbox_3 = [f64; 6];

/// `Triangle_3::bbox()`: the union of its points' boxes
pub fn triangle_bbox(t: &[Point_3; 3]) -> Bbox_3 {
    let mut b = [t[0][0], t[0][1], t[0][2], t[0][0], t[0][1], t[0][2]];
    for p in &t[1..] {
        for i in 0..3 {
            b[i] = b[i].min(p[i]);
            b[i + 3] = b[i + 3].max(p[i]);
        }
    }
    b
}

/// Ray_3_Triangle_3_traversal_traits.h:32-102 `class Ray_3_Triangle_3_traversal_traits<AABBTraits,
/// Kernel, Helper, Tag_false>` and its `Tag_true` specialisation (104-237): the status
/// (`std::pair<tribool, size_t>`) and the stop flag
pub struct Ray_3_Triangle_3_traversal_traits<'a> {
    pub m_status: &'a mut (Tribool, usize),
    m_stop: bool,
    ray_is_vertical: bool,
}

impl<'a> Ray_3_Triangle_3_traversal_traits<'a> {
    /// 44-49 the constructor: `m_status.first = true`
    pub fn new(status: &'a mut (Tribool, usize), ray_is_vertical: bool) -> Self {
        status.0 = Tribool::True;
        Ray_3_Triangle_3_traversal_traits { m_status: status, m_stop: false, ray_is_vertical }
    }

    /// 51 `go_further()`
    pub fn go_further(&self) -> bool {
        !self.m_stop
    }

    /// 125-136 (`Tag_true`) `do_intersect(query, bbox)`: the vertical ray against a box
    pub fn do_intersect_vertical(query: &[Point_3; 2], bbox: &Bbox_3) -> bool {
        let source = &query[0];
        let target = &query[1];
        let inc_z = target[2] > source[2];
        if (inc_z && source[2] > bbox[5]) || (!inc_z && source[2] < bbox[2]) {
            return false;
        }
        if source[0] > bbox[3] || source[0] < bbox[0] {
            return false;
        }
        source[1] <= bbox[4] && source[1] >= bbox[1]
    }

    /// 53-78 `intersection(query, primitive)` (`Tag_false`) and 157-235 (`Tag_true`)
    pub fn intersection(&mut self, query: &[Point_3; 2], t: &[Point_3; 3]) {
        if self.ray_is_vertical {
            self.intersection_vertical(query, t);
            return;
        }
        let visitor = R3t3_do_intersect_endpoint_position_visitor::default();
        let res = r3t3_do_intersect(t, query, visitor);
        if res.0 {
            match res.1 {
                R3T3_intersection::CROSS_FACET => self.m_status.1 += 1,
                R3T3_intersection::ENDPOINT_IN_TRIANGLE => {
                    self.m_status.0 = Tribool::False;
                    self.m_stop = true;
                }
                _ => {
                    self.m_status.0 = Tribool::Indeterminate;
                    self.m_stop = true;
                }
            }
        }
    }

    /// 145-147 `z_project(p)`
    fn z_project(p: &Point_3) -> Point_2 {
        Point_2::new(p[0], p[1])
    }

    /// 157-235 `intersection(query, primitive)` of the vertical arm
    fn intersection_vertical(&mut self, query: &[Point_3; 2], t: &[Point_3; 3]) {
        if !Self::do_intersect_vertical(query, &triangle_bbox(t)) {
            return;
        }

        let p0 = Self::z_project(&t[0]);
        let mut p1 = Self::z_project(&t[1]);
        let mut p2 = Self::z_project(&t[2]);

        let mut indices = [0usize, 1, 2]; //to track whether triangle points have been swapt
        let q = Self::z_project(&query[0]);

        let orient_2 = orientation_2(&p0, &p1, &p2);

        if orient_2 == ZERO {
            //check if the vertical ray is in the plane of the triangle
            let other_point = if p0 != p1 { p1 } else { p2 };
            if orientation_2(&p0, &other_point, &q) != ZERO {
                return; // no intersection
            }
            //vertical triangle: the ray is degenerate
            self.m_status.0 = Tribool::Indeterminate;
            self.m_stop = true;
            return;
        }

        if orient_2 == NEGATIVE {
            std::mem::swap(&mut p1, &mut p2);
            indices.swap(1, 2);
        }

        //check whether the ray has its source in the triangle's plane or its direction crosses it
        let orient_3 = orientation_3(&t[indices[0]], &t[indices[1]], &t[indices[2]], &query[0]);

        //check whether the ray is on the right side of the triangle
        let z = query[1][2] - query[0][2]; // query.to_vector().z()
        if orient_3 != ZERO && ((POSITIVE == crate::r#enum::compare_f64(z, 0.0)) == (orient_3 == POSITIVE)) {
            return; //no intersection
        }

        //position of the query on the triangle: inside, on an edge or outside
        for (a, b) in [(&p0, &p1), (&p1, &p2), (&p2, &p0)] {
            match orientation_2(a, b, &q) {
                ZERO => {
                    //no conclusion possible
                    self.m_status.0 = Tribool::Indeterminate;
                    self.m_stop = true;
                    return;
                }
                NEGATIVE => return,
                POSITIVE => {}
            }
        }

        //the query is inside the projected triangle
        if orient_3 == ZERO {
            //the source of the ray lies in the triangle
            self.m_status.0 = Tribool::False;
            self.m_stop = true;
        } else {
            self.m_status.1 += 1;
        }
    }
}

/// A triangle of the exact kernel's tree (Face_graph_output_builder's `Side_of_helper`,
/// face_graph_utils.h 251-317): its exact vertices and its box from the points' approximations
pub type Exact_triangle = ([[Gmpq; 3]; 3], Bbox_3);

/// `x < d` of an exact number and a double (`Lazy_exact_nt < double`: the exact comparison)
pub fn exact_lt(x: &Gmpq, d: f64) -> bool {
    Gmpq::compare(x, &Gmpq::from_f64(d)) == crate::r#enum::SMALLER
}

/// `x > d` of an exact number and a double
pub fn exact_gt(x: &Gmpq, d: f64) -> bool {
    Gmpq::compare(x, &Gmpq::from_f64(d)) == crate::r#enum::LARGER
}

impl Ray_3_Triangle_3_traversal_traits<'_> {
    /// 125-136 (`Tag_true`) `do_intersect(query, bbox)` over the exact kernel
    pub fn do_intersect_vertical_exact(query: &[[Gmpq; 3]; 2], bbox: &Bbox_3) -> bool {
        let source = &query[0];
        let target = &query[1];
        let inc_z = Gmpq::compare(&target[2], &source[2]) == crate::r#enum::LARGER;
        if (inc_z && exact_gt(&source[2], bbox[5])) || (!inc_z && exact_lt(&source[2], bbox[2])) {
            return false;
        }
        if exact_gt(&source[0], bbox[3]) || exact_lt(&source[0], bbox[0]) {
            return false;
        }
        !exact_gt(&source[1], bbox[4]) && !exact_lt(&source[1], bbox[1])
    }

    /// 53-78 (`Tag_false`) and 157-235 (`Tag_true`) `intersection(query, primitive)` over the exact
    /// kernel (the ray's second point is `source + vector`, exact)
    pub fn intersection_exact(&mut self, query: &[[Gmpq; 3]; 2], t: &Exact_triangle) {
        if self.ray_is_vertical {
            self.intersection_vertical_exact(query, t);
            return;
        }
        let visitor = R3t3_do_intersect_endpoint_position_visitor::default();
        let res = do_intersect_k::<Epeck_exact_r3t3>(&t.0, query, visitor);
        if res.0 {
            match res.1 {
                R3T3_intersection::CROSS_FACET => self.m_status.1 += 1,
                R3T3_intersection::ENDPOINT_IN_TRIANGLE => {
                    self.m_status.0 = Tribool::False;
                    self.m_stop = true;
                }
                _ => {
                    self.m_status.0 = Tribool::Indeterminate;
                    self.m_stop = true;
                }
            }
        }
    }

    /// 157-235 `intersection(query, primitive)` of the vertical arm over the exact kernel
    fn intersection_vertical_exact(&mut self, query: &[[Gmpq; 3]; 2], t: &Exact_triangle) {
        if !Self::do_intersect_vertical_exact(query, &t.1) {
            return;
        }
        let tp = &t.0;
        // z_project
        let p0 = (&tp[0][0], &tp[0][1]);
        let mut p1 = (&tp[1][0], &tp[1][1]);
        let mut p2 = (&tp[2][0], &tp[2][1]);

        let mut indices = [0usize, 1, 2]; //to track whether triangle points have been swapt
        let q = (&query[0][0], &query[0][1]);

        let orient_2 = lazy_3::orientation_2_exact(p0, p1, p2);

        if orient_2 == ZERO {
            //check if the vertical ray is in the plane of the triangle
            let p0_ne_p1 = !(Gmpq::equal(p0.0, p1.0) && Gmpq::equal(p0.1, p1.1));
            let other_point = if p0_ne_p1 { p1 } else { p2 };
            if lazy_3::orientation_2_exact(p0, other_point, q) != ZERO {
                return; // no intersection
            }
            //vertical triangle: the ray is degenerate
            self.m_status.0 = Tribool::Indeterminate;
            self.m_stop = true;
            return;
        }

        if orient_2 == NEGATIVE {
            std::mem::swap(&mut p1, &mut p2);
            indices.swap(1, 2);
        }

        //check whether the ray has its source in the triangle's plane or its direction crosses it
        let orient_3 = lazy_3::orientation_3_exact(&tp[indices[0]], &tp[indices[1]], &tp[indices[2]], &query[0]);

        //check whether the ray is on the right side of the triangle
        let z_sign = Gmpq::compare(&query[1][2], &query[0][2]); // sign(query.to_vector().z())
        if orient_3 != ZERO && ((POSITIVE == z_sign) == (orient_3 == POSITIVE)) {
            return; //no intersection
        }

        //position of the query on the triangle: inside, on an edge or outside
        for (a, b) in [(p0, p1), (p1, p2), (p2, p0)] {
            match lazy_3::orientation_2_exact(a, b, q) {
                ZERO => {
                    //no conclusion possible
                    self.m_status.0 = Tribool::Indeterminate;
                    self.m_stop = true;
                    return;
                }
                NEGATIVE => return,
                POSITIVE => {}
            }
        }

        //the query is inside the projected triangle
        if orient_3 == ZERO {
            //the source of the ray lies in the triangle
            self.m_status.0 = Tribool::False;
            self.m_stop = true;
        } else {
            self.m_status.1 += 1;
        }
    }
}
