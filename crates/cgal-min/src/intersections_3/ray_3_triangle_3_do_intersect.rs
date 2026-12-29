//! CGAL/Intersections_3/internal/Ray_3_Triangle_3_do_intersect.h (CGAL 5.4) on Epick, with the
//! visitor `r3t3_do_intersect_endpoint_position_visitor` that `Side_of_triangle_mesh`'s traversal
//! uses to tell a crossing of the facet from a degenerate one. A ray is its two points
//! (`point(0)`, `point(1)`), a triangle its three vertices.

use crate::exact_predicates_exact_constructions_kernel::lazy_3;
use crate::exact_predicates_inexact_constructions_kernel::{coplanar_orientation_3, orientation_3, Point_3};
use crate::gmpq::Gmpq;
use crate::r#enum::Orientation;
use crate::r#enum::Sign::{NEGATIVE, POSITIVE, ZERO};

/// Ray_3_Triangle_3_do_intersect.h:23-33 `R3T3_intersection::type`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum R3T3_intersection {
    CROSS_FACET = 0,
    CROSS_SEGMENT = 1,
    CROSS_VERTEX = 2,
    COPLANAR_RAY = 3,
    ENDPOINT_IN_TRIANGLE = 4,
}

/// Ray_3_Triangle_3_do_intersect.h:44-65 `r3t3_do_intersect_endpoint_position_visitor`
#[derive(Debug, Clone, Copy, Default)]
pub struct R3t3_do_intersect_endpoint_position_visitor {
    m_intersection_type: i32,
}

impl R3t3_do_intersect_endpoint_position_visitor {
    /// 51-55 `result(b)`
    fn result(&self, b: bool) -> (bool, R3T3_intersection) {
        debug_assert!(self.m_intersection_type > -1 && self.m_intersection_type < 5);
        let t = match self.m_intersection_type {
            0 => R3T3_intersection::CROSS_FACET,
            1 => R3T3_intersection::CROSS_SEGMENT,
            2 => R3T3_intersection::CROSS_VERTEX,
            3 => R3T3_intersection::COPLANAR_RAY,
            _ => R3T3_intersection::ENDPOINT_IN_TRIANGLE,
        };
        (b, t)
    }
    /// 57-61 `update(orient)`
    fn update(&mut self, orient: Orientation) {
        if orient == ZERO {
            self.m_intersection_type += 1;
        }
    }
    /// 63 `ray_coplanar()`
    fn ray_coplanar(&mut self) {
        self.m_intersection_type = 3;
    }
    /// 64 `end_point_in_triangle()`
    fn end_point_in_triangle(&mut self) {
        self.m_intersection_type = 4;
    }
}

/// The kernel functions `do_intersect` asks of its kernel `k` (Ray_3_Triangle_3_do_intersect.h:
/// `Orientation_3`, `Coplanar_orientation_3`, `Construct_vector_3`, `Construct_ray_3` /
/// `point_on`): Epick ([`Epick_r3t3`], constructions in double) or Epeck's exact values
/// ([`Epeck_exact_r3t3`]: Side_of_triangle_mesh over the exact kernel, Face_graph_output_builder)
pub trait R3t3_kernel {
    type Point;
    fn orientation_3(p: &Self::Point, q: &Self::Point, r: &Self::Point, s: &Self::Point) -> Orientation;
    fn coplanar_orientation_3(p: &Self::Point, q: &Self::Point, r: &Self::Point) -> Orientation;
    /// `point_on(construct_ray(a, construct_vector(r)), 1)` = `a + (q - p)`
    fn a_plus_q_minus_p(a: &Self::Point, p: &Self::Point, q: &Self::Point) -> Self::Point;
}

/// Epick
pub struct Epick_r3t3;

impl R3t3_kernel for Epick_r3t3 {
    type Point = Point_3;
    fn orientation_3(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> Orientation {
        orientation_3(p, q, r, s)
    }
    fn coplanar_orientation_3(p: &Point_3, q: &Point_3, r: &Point_3) -> Orientation {
        coplanar_orientation_3(p, q, r)
    }
    fn a_plus_q_minus_p(a: &Point_3, p: &Point_3, q: &Point_3) -> Point_3 {
        let v = [q[0] - p[0], q[1] - p[1], q[2] - p[2]];
        [a[0] + v[0], a[1] + v[1], a[2] + v[2]]
    }
}

/// Epeck on exact values (`[Gmpq; 3]`): the signs of any exact evaluation
pub struct Epeck_exact_r3t3;

impl R3t3_kernel for Epeck_exact_r3t3 {
    type Point = [Gmpq; 3];
    fn orientation_3(p: &[Gmpq; 3], q: &[Gmpq; 3], r: &[Gmpq; 3], s: &[Gmpq; 3]) -> Orientation {
        lazy_3::orientation_3_exact(p, q, r, s)
    }
    fn coplanar_orientation_3(p: &[Gmpq; 3], q: &[Gmpq; 3], r: &[Gmpq; 3]) -> Orientation {
        lazy_3::coplanar_orientation_3_3_exact(p, q, r)
    }
    fn a_plus_q_minus_p(a: &[Gmpq; 3], p: &[Gmpq; 3], q: &[Gmpq; 3]) -> [Gmpq; 3] {
        [a[0].add(&q[0].sub(&p[0])), a[1].add(&q[1].sub(&p[1])), a[2].add(&q[2].sub(&p[2]))]
    }
}

/// Ray_3_Triangle_3_do_intersect.h:75-202 `do_intersect_coplanar(t, r, k, visitor)` on Epick
pub fn do_intersect_coplanar(t: &[Point_3; 3], r: &[Point_3; 2], visitor: R3t3_do_intersect_endpoint_position_visitor) -> (bool, R3T3_intersection) {
    do_intersect_coplanar_k::<Epick_r3t3>(t, r, visitor)
}

/// Ray_3_Triangle_3_do_intersect.h:204-328 `do_intersect(t, r, k, visitor)` on Epick: the direction
/// test is `orientation(a, b, c, a + (q - p))` (Epick's constructions in double)
pub fn do_intersect(t: &[Point_3; 3], r: &[Point_3; 2], visitor: R3t3_do_intersect_endpoint_position_visitor) -> (bool, R3T3_intersection) {
    do_intersect_k::<Epick_r3t3>(t, r, visitor)
}

/// Ray_3_Triangle_3_do_intersect.h:75-202 `do_intersect_coplanar(t, r, k, visitor)` for the kernel `K`
pub fn do_intersect_coplanar_k<K: R3t3_kernel>(t: &[K::Point; 3], r: &[K::Point; 2], mut visitor: R3t3_do_intersect_endpoint_position_visitor) -> (bool, R3T3_intersection) {
    visitor.ray_coplanar();
    let (p, q) = (&r[0], &r[1]);
    let (a_, b_, c_) = (&t[0], &t[1], &t[2]);
    let a = a_;
    let (mut b, mut c) = (b_, c_);

    // Determine the orientation of the triangle in the common plane
    if K::coplanar_orientation_3(a_, b_, c_) != POSITIVE {
        // The triangle is not counterclockwise oriented
        // swap two vertices.
        b = c_;
        c = b_;
    }

    // Test whether the ray's supporting line intersects the
    // triangle in the common plane
    let pqa = K::coplanar_orientation_3(p, q, a);
    let pqb = K::coplanar_orientation_3(p, q, b);
    let pqc = K::coplanar_orientation_3(p, q, c);

    match pqa {
        POSITIVE => match pqb {
            POSITIVE => {
                if pqc == POSITIVE {
                    // the triangle lies in the positive halfspace
                    // defined by the ray's supporting line.
                    return visitor.result(false);
                }
                // c is isolated on the negative side
                visitor.result(K::coplanar_orientation_3(a, c, p) != POSITIVE)
            }
            NEGATIVE => {
                if pqc == POSITIVE {
                    // b is isolated on the negative side
                    return visitor.result(K::coplanar_orientation_3(c, b, p) != POSITIVE);
                }
                // a is isolated on the positive side
                visitor.result(K::coplanar_orientation_3(a, c, p) != POSITIVE)
            }
            ZERO => {
                if pqc == POSITIVE {
                    // b is isolated on the negative side
                    return visitor.result(K::coplanar_orientation_3(c, b, p) != POSITIVE);
                }
                // a is isolated on the positive side
                visitor.result(K::coplanar_orientation_3(a, c, p) != POSITIVE)
            }
        },
        NEGATIVE => match pqb {
            POSITIVE => {
                if pqc == POSITIVE {
                    // a is isolated on the negative side
                    return visitor.result(K::coplanar_orientation_3(b, a, p) != POSITIVE);
                }
                // b is isolated on the positive side
                visitor.result(K::coplanar_orientation_3(b, a, p) != POSITIVE)
            }
            NEGATIVE => {
                if pqc == NEGATIVE {
                    // the triangle lies in the negative halfspace
                    // defined by the ray's supporting line.
                    return visitor.result(false);
                }
                // c is isolated on the positive side
                visitor.result(K::coplanar_orientation_3(c, b, p) != POSITIVE)
            }
            ZERO => {
                if pqc == NEGATIVE {
                    // b is isolated on the positive side
                    return visitor.result(K::coplanar_orientation_3(b, a, p) != POSITIVE);
                }
                // a is isolated on the negative side
                visitor.result(K::coplanar_orientation_3(b, a, p) != POSITIVE)
            }
        },
        ZERO => match pqb {
            POSITIVE => {
                if pqc == POSITIVE {
                    // a is isolated on the negative side
                    return visitor.result(K::coplanar_orientation_3(b, a, p) != POSITIVE);
                }
                // b is isolated on the positive side
                visitor.result(K::coplanar_orientation_3(b, a, p) != POSITIVE)
            }
            NEGATIVE => {
                if pqc == NEGATIVE {
                    // a is isolated on the positive side
                    return visitor.result(K::coplanar_orientation_3(a, c, p) != POSITIVE);
                }
                // b is isolated on the negative side
                visitor.result(K::coplanar_orientation_3(c, b, p) != POSITIVE)
            }
            ZERO => {
                if pqc == POSITIVE {
                    // c is isolated on the positive side
                    return visitor.result(K::coplanar_orientation_3(c, b, p) != POSITIVE);
                }
                // c is isolated on the negative side
                visitor.result(K::coplanar_orientation_3(a, c, p) != POSITIVE)
                // case pqc == COLLINEAR is imposiible
            }
        },
    }
}

/// Ray_3_Triangle_3_do_intersect.h:204-328 `do_intersect(t, r, k, visitor)` for the kernel `K`: the
/// direction test is `orientation(a, b, c, a + (q - p))` (the kernel's constructions)
pub fn do_intersect_k<K: R3t3_kernel>(t: &[K::Point; 3], r: &[K::Point; 2], visitor: R3t3_do_intersect_endpoint_position_visitor) -> (bool, R3T3_intersection) {
    let (a, b, c) = (&t[0], &t[1], &t[2]);
    let (p, q) = (&r[0], &r[1]);

    // construct_vector(r) = q - p; point_on(construct_ray(a, v), 1) = a + v
    let a_plus_v = K::a_plus_q_minus_p(a, p, q);
    let ray_direction = K::orientation_3(a, b, c, &a_plus_v);
    let mut visitor = visitor;

    if ray_direction == ZERO {
        if K::orientation_3(a, b, c, p) == ZERO {
            return do_intersect_coplanar_k::<K>(t, r, visitor);
        } else {
            return visitor.result(false);
        }
    }

    let abcp = K::orientation_3(a, b, c, p);

    match abcp {
        POSITIVE => match ray_direction {
            POSITIVE => {
                // the ray lies in the positive open halfspaces defined by the
                // triangle's supporting plane
                visitor.result(false)
            }
            NEGATIVE => {
                // The ray straddles the triangle's plane
                // p sees the triangle in counterclockwise order
                let mut orient = K::orientation_3(p, q, a, b);
                if orient == POSITIVE {
                    return visitor.result(false);
                }
                visitor.update(orient);
                orient = K::orientation_3(p, q, b, c);
                if orient == POSITIVE {
                    return visitor.result(false);
                }
                visitor.update(orient);
                orient = K::orientation_3(p, q, c, a);
                if orient == POSITIVE {
                    return visitor.result(false);
                }
                visitor.update(orient);
                visitor.result(true)
            }
            ZERO => unreachable!("handled above"),
        },
        NEGATIVE => match ray_direction {
            POSITIVE => {
                // The ray straddles the triangle's plane
                // q sees the triangle in counterclockwise order
                let mut orient = K::orientation_3(q, p, a, b);
                if orient == POSITIVE {
                    return visitor.result(false);
                }
                visitor.update(orient);
                orient = K::orientation_3(q, p, b, c);
                if orient == POSITIVE {
                    return visitor.result(false);
                }
                visitor.update(orient);
                orient = K::orientation_3(q, p, c, a);
                if orient == POSITIVE {
                    return visitor.result(false);
                }
                visitor.update(orient);
                visitor.result(true)
            }
            NEGATIVE => {
                // the ray lies in the negative open halfspaces defined by the
                // triangle's supporting plane
                visitor.result(false)
            }
            ZERO => unreachable!("handled above"),
        },
        ZERO => {
            // p belongs to the triangle's supporting plane
            visitor.end_point_in_triangle();
            match ray_direction {
                POSITIVE => {
                    // q sees the triangle in counterclockwise order
                    let r = K::orientation_3(q, p, a, b) != POSITIVE && K::orientation_3(q, p, b, c) != POSITIVE && K::orientation_3(q, p, c, a) != POSITIVE;
                    visitor.result(r)
                }
                NEGATIVE => {
                    // q sees the triangle in clockwise order
                    let r = K::orientation_3(p, q, a, b) != POSITIVE && K::orientation_3(p, q, b, c) != POSITIVE && K::orientation_3(p, q, c, a) != POSITIVE;
                    visitor.result(r)
                }
                ZERO => unreachable!("handled above"),
            }
        }
    }
}
