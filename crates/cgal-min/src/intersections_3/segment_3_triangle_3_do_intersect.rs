//! CGAL/Intersections_3/internal/Segment_3_Triangle_3_do_intersect.h (CGAL 5.4):
//! `do_intersect(Triangle_3, Segment_3)` of Epick. Every sign is the exact one (the filtered
//! orientation predicates of [`crate::exact_predicates_inexact_constructions_kernel`]), which is
//! what Epick's `Filtered_predicate` over the whole test answers.

use crate::exact_predicates_inexact_constructions_kernel::{coplanar_orientation_3, orientation_3, Point_3};
use crate::r#enum::Sign::{NEGATIVE, POSITIVE, ZERO};

/// Segment_3_Triangle_3_do_intersect.h:23-150 `do_intersect_coplanar(A, B, C, p, q, k)`: the
/// segment `pq` and the triangle `ABC` in one plane
pub fn do_intersect_coplanar_abc_pq(A: &Point_3, B: &Point_3, C: &Point_3, p: &Point_3, q: &Point_3) -> bool {
    let a = A;
    let mut b = B;
    let mut c = C;

    // Determine the orientation of the triangle in the common plane
    if coplanar_orientation_3(A, B, C) != POSITIVE {
        // The triangle is not counterclockwise oriented
        // swap two vertices.
        b = C;
        c = B;
    }

    // Test whether the segment's supporting line intersects the
    // triangle in the common plane
    let pqa = coplanar_orientation_3(p, q, a);
    let pqb = coplanar_orientation_3(p, q, b);
    let pqc = coplanar_orientation_3(p, q, c);

    let co = coplanar_orientation_3;
    match pqa {
        // Most probable case first
        POSITIVE => match pqb {
            POSITIVE => {
                if pqc == POSITIVE {
                    return false;
                }
                // the triangle lies in the positive halfspace
                // defined by the segment's supporting line.
                // c is isolated on the negative side
                co(b, c, q) != NEGATIVE && co(c, a, p) != NEGATIVE
            }
            NEGATIVE => {
                if pqc == POSITIVE {
                    // b is isolated on the negative side
                    return co(a, b, q) != NEGATIVE && co(b, c, p) != NEGATIVE;
                }
                // a is isolated on the positive side
                co(a, b, q) != NEGATIVE && co(c, a, p) != NEGATIVE
            }
            ZERO => {
                if pqc == POSITIVE {
                    // b is isolated on the negative side
                    return co(a, b, q) != NEGATIVE && co(b, c, p) != NEGATIVE;
                }
                // a is isolated on the positive side
                co(a, b, q) != NEGATIVE && co(c, a, p) != NEGATIVE
            }
        },
        NEGATIVE => match pqb {
            POSITIVE => {
                if pqc == POSITIVE {
                    // a is isolated on the negative side
                    return co(a, b, p) != NEGATIVE && co(c, a, q) != NEGATIVE;
                }
                // b is isolated on the positive side
                co(a, b, p) != NEGATIVE && co(b, c, q) != NEGATIVE
            }
            NEGATIVE => {
                if pqc == NEGATIVE {
                    return false;
                }
                // c is isolated on the positive side
                co(b, c, p) != NEGATIVE && co(c, a, q) != NEGATIVE
            }
            ZERO => {
                if pqc == NEGATIVE {
                    // b is isolated on the positive side
                    return co(a, b, p) != NEGATIVE && co(b, c, q) != NEGATIVE;
                }
                // a is isolated on the negative side
                co(a, b, p) != NEGATIVE && co(c, a, q) != NEGATIVE
            }
        },
        ZERO => match pqb {
            POSITIVE => {
                if pqc == POSITIVE {
                    // a is isolated on the negative side
                    return co(a, b, p) != NEGATIVE && co(c, a, q) != NEGATIVE;
                }
                // b is isolated on the positive side
                co(a, b, p) != NEGATIVE && co(b, c, q) != NEGATIVE
            }
            NEGATIVE => {
                if pqc == NEGATIVE {
                    // a is isolated on the positive side
                    return co(a, b, q) != NEGATIVE && co(c, a, p) != NEGATIVE;
                }
                // b is isolated on the negative side
                co(a, b, q) != NEGATIVE && co(b, c, p) != NEGATIVE
            }
            ZERO => {
                if pqc == POSITIVE {
                    // c is isolated on the positive side
                    return co(b, c, p) != NEGATIVE && co(c, a, q) != NEGATIVE;
                }
                // b is isolated on the negative side
                co(b, c, q) != NEGATIVE && co(c, a, p) != NEGATIVE
            }
        },
    }
}

/// Segment_3_Triangle_3_do_intersect.h:152-173 `do_intersect_coplanar(t, s, k)`
pub fn do_intersect_coplanar(t: &[Point_3; 3], s: &[Point_3; 2]) -> bool {
    do_intersect_coplanar_abc_pq(&t[0], &t[1], &t[2], &s[0], &s[1])
}

/// Segment_3_Triangle_3_do_intersect.h:175-268 `do_intersect(Triangle_3 t, Segment_3 s, k)`
pub fn do_intersect(t: &[Point_3; 3], s: &[Point_3; 2]) -> bool {
    let (a, b, c) = (&t[0], &t[1], &t[2]);
    let (p, q) = (&s[0], &s[1]);

    let abcp = orientation_3(a, b, c, p);
    let abcq = orientation_3(a, b, c, q);

    let o = orientation_3;
    let pq_side = || o(p, q, a, b) != POSITIVE && o(p, q, b, c) != POSITIVE && o(p, q, c, a) != POSITIVE;
    let qp_side = || o(q, p, a, b) != POSITIVE && o(q, p, b, c) != POSITIVE && o(q, p, c, a) != POSITIVE;
    match abcp {
        POSITIVE => match abcq {
            POSITIVE => false, // the segment lies in the positive open halfspaces defined by the triangle's supporting plane
            NEGATIVE => pq_side(), // p sees the triangle in counterclockwise order
            ZERO => pq_side(),     // q belongs to the triangle's supporting plane; p sees the triangle in counterclockwise order
        },
        NEGATIVE => match abcq {
            POSITIVE => qp_side(), // q sees the triangle in counterclockwise order
            NEGATIVE => false,     // the segment lies in the negative open halfspaces defined by the triangle's supporting plane
            ZERO => qp_side(),     // q belongs to the triangle's supporting plane; p sees the triangle in clockwise order
        },
        ZERO => match abcq {
            // p belongs to the triangle's supporting plane
            POSITIVE => qp_side(), // q sees the triangle in counterclockwise order
            NEGATIVE => pq_side(), // q sees the triangle in clockwise order
            ZERO => do_intersect_coplanar(t, s), // the segment is coplanar with the triangle's supporting plane
        },
    }
}
