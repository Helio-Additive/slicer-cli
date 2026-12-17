//! CGAL/Intersections_3/internal/Triangle_3_Triangle_3_do_intersect.h (CGAL 5.4):
//! `do_intersect(Triangle_3, Triangle_3)` of Epick. Every sign is the exact one (the filtered
//! orientation predicates of [`crate::exact_predicates_inexact_constructions_kernel`]), which is
//! what Epick's `Filtered_predicate` over the whole test answers. The C++ points through
//! `const Point_3*`; here the six points are an array and the pointers indices into it.

use crate::exact_predicates_inexact_constructions_kernel::{coplanar_orientation_3, orientation_3, Point_3};
use crate::r#enum::Sign::{NEGATIVE, POSITIVE, ZERO};

/// Triangle_3_Triangle_3_do_intersect.h:24-64 `_intersection_test_vertex(p, q, r, a, b, c, k)`
fn _intersection_test_vertex(p: &Point_3, q: &Point_3, r: &Point_3, a: &Point_3, b: &Point_3, c: &Point_3) -> bool {
    let co = coplanar_orientation_3;
    if co(c, a, q) != NEGATIVE {
        if co(c, b, q) != POSITIVE {
            if co(p, a, q) == POSITIVE {
                return co(p, b, q) != POSITIVE;
            }
            return co(p, a, r) != NEGATIVE && co(q, r, a) != NEGATIVE;
        }

        if co(p, b, q) != POSITIVE {
            return co(c, b, r) != POSITIVE && co(q, r, b) != NEGATIVE;
        }
        return false;
    }

    if co(c, a, r) != NEGATIVE {
        // qr straddles (ac)
        if co(q, r, c) != NEGATIVE {
            return co(p, a, r) != NEGATIVE;
        }

        return co(q, r, b) != NEGATIVE && co(c, r, b) != NEGATIVE;
    }

    false // ca separes
}

/// Triangle_3_Triangle_3_do_intersect.h:66-97 `_intersection_test_edge(p, q, r, a, b, c, k)` (`b`
/// is not read)
fn _intersection_test_edge(p: &Point_3, q: &Point_3, r: &Point_3, a: &Point_3, _b: &Point_3, c: &Point_3) -> bool {
    let co = coplanar_orientation_3;
    if co(c, a, q) != NEGATIVE {
        // pq straddles (ac)
        if co(p, a, q) != NEGATIVE {
            return co(p, q, c) != NEGATIVE;
        }

        return co(q, r, a) != NEGATIVE && co(r, p, a) != NEGATIVE;
    }

    if co(c, a, r) != NEGATIVE {
        return co(p, a, r) != NEGATIVE && (co(p, r, c) != NEGATIVE || co(q, r, c) != NEGATIVE);
    }

    false // ac separes
}

/// Triangle_3_Triangle_3_do_intersect.h:99-176 `do_intersect_coplanar(t1, t2, k)`
fn do_intersect_coplanar(t1: &[Point_3; 3], t2: &[Point_3; 3]) -> bool {
    let co = coplanar_orientation_3;
    let (P, Q, R) = (&t1[0], &t1[1], &t1[2]);
    let (A, B, C) = (&t2[0], &t2[1], &t2[2]);

    let p = P;
    let mut q = Q;
    let mut r = R;

    let a = A;
    let mut b = B;
    let mut c = C;

    // Determine the orientation of the triangles in the common plane

    if co(P, Q, R) == NEGATIVE {
        // Triangle t1 is clockwise oriented
        q = R;
        r = Q;
    }

    if co(A, B, C) == NEGATIVE {
        // Triangle t2 is clockwise oriented
        b = C;
        c = B;
    }

    // Localize p with respect to the triangle t2
    if co(a, b, p) != NEGATIVE {
        if co(b, c, p) != NEGATIVE {
            if co(c, a, p) != NEGATIVE {
                // p is inside triangle t2
                return true;
            }

            // p sees ca
            return _intersection_test_edge(p, q, r, a, b, c);
        }

        if co(c, a, p) != NEGATIVE {
            //p sees bc
            return _intersection_test_edge(p, q, r, c, a, b);
        }

        // p sees c
        return _intersection_test_vertex(p, q, r, a, b, c);
    }

    if co(b, c, p) != NEGATIVE {
        if co(c, a, p) != NEGATIVE {
            //p sees ab
            return _intersection_test_edge(p, q, r, b, c, a);
        }

        // p sees a
        return _intersection_test_vertex(p, q, r, b, c, a);
    }

    // p sees b
    _intersection_test_vertex(p, q, r, c, a, b)
}

/// The choice of `s_min`, `t_min`, `s_max`, `t_max` of one triangle (indices 0, 1, 2 of its
/// vertices) from the orientations of its three vertices with respect to the other triangle's
/// plane (Triangle_3_Triangle_3_do_intersect.h:205-296 for `p, q, r`, 309-398 for `a, b, c`, the
/// same switch); `None` when the triangle is on one side (no intersection), `Some(None)` when all
/// three are coplanar
fn choose(d0: crate::r#enum::Orientation, d1: crate::r#enum::Orientation, d2: crate::r#enum::Orientation) -> Option<Option<[usize; 4]>> {
    // indices: 0 = p, 1 = q, 2 = r
    Some(Some(match d0 {
        POSITIVE => {
            if d1 == POSITIVE {
                if d2 == POSITIVE {
                    return None;
                }
                [1, 2, 2, 0]
            } else if d2 == POSITIVE {
                [0, 1, 1, 2]
            } else {
                [0, 1, 2, 0]
            }
        }
        NEGATIVE => {
            if d1 == NEGATIVE {
                if d2 == NEGATIVE {
                    return None;
                }
                [2, 0, 1, 2]
            } else if d2 == NEGATIVE {
                [1, 2, 0, 1]
            } else {
                [2, 0, 0, 1]
            }
        }
        ZERO => match d1 {
            POSITIVE => {
                if d2 == POSITIVE {
                    [2, 0, 0, 1]
                } else {
                    [1, 2, 0, 1]
                }
            }
            NEGATIVE => {
                if d2 == NEGATIVE {
                    [0, 1, 2, 0]
                } else {
                    [0, 1, 1, 2]
                }
            }
            ZERO => match d2 {
                POSITIVE => [2, 0, 1, 2],
                NEGATIVE => [1, 2, 2, 0],
                ZERO => return Some(None),
            },
        },
    }))
}

/// Triangle_3_Triangle_3_do_intersect.h:178-450 `do_intersect(Triangle_3 t1, Triangle_3 t2, k)`
pub fn do_intersect(t1: &[Point_3; 3], t2: &[Point_3; 3]) -> bool {
    let (a, b, c) = (&t2[0], &t2[1], &t2[2]);

    // Compute distance signs  of p, q and r to the plane of triangle(a,b,c)
    let dp = orientation_3(a, b, c, &t1[0]);
    let dq = orientation_3(a, b, c, &t1[1]);
    let dr = orientation_3(a, b, c, &t1[2]);

    let m1 = match choose(dp, dq, dr) {
        None => return false,
        Some(None) => return do_intersect_coplanar(t1, t2),
        Some(Some(m)) => m,
    };

    // Compute distance signs  of a, b and c to the plane of triangle(p,q,r)
    let (p, q, r) = (&t1[0], &t1[1], &t1[2]);
    let da = orientation_3(p, q, r, a);
    let db = orientation_3(p, q, r, b);
    let dc = orientation_3(p, q, r, c);

    let m2 = match choose(da, db, dc) {
        None => return false,
        Some(None) => return do_intersect_coplanar(t1, t2),
        Some(Some(m)) => m,
    };

    let (s_min1, t_min1, s_max1, t_max1) = (&t1[m1[0]], &t1[m1[1]], &t1[m1[2]], &t1[m1[3]]);
    let (s_min2, t_min2, s_max2, t_max2) = (&t2[m2[0]], &t2[m2[1]], &t2[m2[2]], &t2[m2[3]]);
    orientation_3(s_min1, t_min1, s_min2, t_min2) != POSITIVE && orientation_3(s_max1, t_max1, t_max2, s_max2) != POSITIVE
}
