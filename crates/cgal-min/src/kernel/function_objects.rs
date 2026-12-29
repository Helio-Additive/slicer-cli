//! What libslic3r reaches of Epick's 3D constructions and predicates (CGAL/Kernel/function_objects.h,
//! Cartesian/function_objects.h, predicates/kernel_ftC3.h, Intersections_3 Triangle_3-Ray_3,
//! the projected point of a triangle), each citing its header. `Kernel` is
//! `Exact_predicates_inexact_constructions_kernel`: constructions in double with the fused
//! multiply-adds the reference build makes, predicates exact. Moved here in R1037 from libslic3r's `texture_to_color/cgal_utils.rs` (written there from the CGAL
//! 6.1.1 source; re-checking against 5.4 is open), which re-exports it; verified there by
//! `tests/texture_to_color_cgal_utils_native_parity.rs` and the TextureToColor tests.

use crate::surface_mesh::{Point_3, Vector_3};

// -------------------------------------------------------------------------------------------------
// What ColorUtils.cpp and Repair.hpp use of the CGAL kernel and of CGAL's algorithms over a mesh.
// `Kernel` is `Exact_predicates_inexact_constructions_kernel`: its constructions are the Cartesian
// ones over `double` (written out here from the CGAL source named at each, with the fused
// multiply-adds the reference build makes of them), its predicates are exact.

/// `CGAL::squared_distance` of two points, `Compute_squared_distance_3(pt1, pt2)`
/// (CGAL/Kernel/function_objects.h): `vec = pt2 - pt1; return vec * vec;`, the scalar product of
/// the difference with itself
pub fn squared_distance(pt1: &Point_3, pt2: &Point_3) -> f64 {
    let vec = vector(pt1, pt2);
    scalar_product(&vec, &vec)
}

/// `Construct_vector_3(p, q)`: `q - p`
#[inline]
pub fn vector(p: &Point_3, q: &Point_3) -> Vector_3 {
    [q[0] - p[0], q[1] - p[1], q[2] - p[2]]
}

/// CGAL/Cartesian/function_objects.h, `Construct_cross_product_vector_3`
#[inline]
pub fn cross_product(v: &Vector_3, w: &Vector_3) -> Vector_3 {
    [v[1].mul_add(w[2], -(v[2] * w[1])), v[2].mul_add(w[0], -(v[0] * w[2])), v[0].mul_add(w[1], -(v[1] * w[0]))]
}

/// CGAL/Cartesian/function_objects.h, `Compute_scalar_product_3`:
/// `v.x() * w.x() + v.y() * w.y() + v.z() * w.z()`
#[inline]
pub fn scalar_product(v: &Vector_3, w: &Vector_3) -> f64 {
    v[2].mul_add(w[2], v[0].mul_add(w[0], v[1] * w[1]))
}

/// `a + b` and its rounding error (Knuth)
#[inline]
pub fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bv = x - a;
    let av = x - bv;
    (x, (a - av) + (b - bv))
}

/// `a * b` and its rounding error
#[inline]
pub fn two_product(a: f64, b: f64) -> (f64, f64) {
    let x = a * b;
    (x, a.mul_add(b, -x))
}

/// The terms whose sum is exactly the squared distance of `p` and `q`, each multiplied by `sign`
pub fn squared_distance_terms(p: &Point_3, q: &Point_3, sign: f64, out: &mut Vec<f64>) {
    for i in 0..3 {
        let (s, t) = two_sum(p[i], -q[i]);
        for (a, b) in [(s, s), (2.0 * s, t), (t, t)] {
            let (x, e) = two_product(a, b);
            out.push(sign * x);
            out.push(sign * e);
        }
    }
}

/// The sign of the exact sum of the terms (Shewchuk's expansions: the terms are added one by one
/// to a sum kept as doubles that do not overlap, of which the last one that is not zero has the
/// sign of the whole)
pub fn sign_of_sum(terms: &[f64]) -> std::cmp::Ordering {
    let mut e: Vec<f64> = Vec::new();
    for &b in terms.iter() {
        let mut q = b;
        let mut h: Vec<f64> = Vec::with_capacity(e.len() + 1);
        for &ei in e.iter() {
            let (s, r) = two_sum(q, ei);
            q = s;
            if r != 0.0 {
                h.push(r);
            }
        }
        if q != 0.0 {
            h.push(q);
        }
        e = h;
    }
    match e.last() {
        None => std::cmp::Ordering::Equal,
        Some(&v) => v.partial_cmp(&0.0).expect("a number"),
    }
}

/// `Compare_distance_3(p, q, r)` of the kernel (CGAL/predicates/kernel_ftC3.h,
/// `cmp_dist_to_pointC3`): the distance of `p` to `q` against its distance to `r`. An exact
/// predicate: when the two squared distances computed in doubles are too close to tell, their
/// exact difference decides (CGAL does it with intervals and then with exact numbers; the result
/// is the same).
pub fn compare_distance_3(p: &Point_3, q: &Point_3, r: &Point_3) -> std::cmp::Ordering {
    // squared_distanceC3 (CGAL/constructions/kernel_ftC3.h)
    let sq = |a: &Point_3, b: &Point_3| -> f64 {
        let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
        dx * dx + dy * dy + dz * dz
    };
    let dq = sq(p, q);
    let dr = sq(p, r);
    let bound = 16.0 * f64::EPSILON * (dq + dr);
    if dq.is_finite() && dr.is_finite() && dq + dr > 1e-280 && (dq - dr).abs() > bound {
        return dq.partial_cmp(&dr).expect("finite");
    }
    let mut terms: Vec<f64> = Vec::with_capacity(36);
    squared_distance_terms(p, q, 1.0, &mut terms);
    squared_distance_terms(p, r, -1.0, &mut terms);
    sign_of_sum(&terms)
}

/// The terms whose sum is exactly `a * b * c`
pub fn product3_terms(a: f64, b: f64, c: f64, sign: f64, out: &mut Vec<f64>) {
    let (p, e) = two_product(a, b);
    for x in [p, e] {
        if x != 0.0 {
            let (y, f) = two_product(x, c);
            out.push(sign * y);
            out.push(sign * f);
        }
    }
}

/// The sign of the determinant whose rows are the three differences `u1 - u0`, `v1 - v0` and
/// `w1 - w0`, the differences taken exactly (CGAL/determinant.h `determinant` of a 3x3 over an
/// exact number type, as the filtered predicates of the kernel end up computing it).
pub fn sign_of_determinant3_of_differences(u: (&Point_3, &Point_3), v: (&Point_3, &Point_3), w: (&Point_3, &Point_3)) -> std::cmp::Ordering {
    // Shewchuk's filter (predicates.c, `orient3d`, o3derrboundA): the determinant in doubles
    // decides when it is larger than the bound on its rounding error.
    let d = |t: (&Point_3, &Point_3), i: usize| t.0[i] - t.1[i];
    let (ux, uy, uz) = (d(u, 0), d(u, 1), d(u, 2));
    let (vx, vy, vz) = (d(v, 0), d(v, 1), d(v, 2));
    let (wx, wy, wz) = (d(w, 0), d(w, 1), d(w, 2));
    let (vxwy, wxvy) = (vx * wy, wx * vy);
    let (wxuy, uxwy) = (wx * uy, ux * wy);
    let (uxvy, vxuy) = (ux * vy, vx * uy);
    let det = uz * (vxwy - wxvy) + vz * (wxuy - uxwy) + wz * (uxvy - vxuy);
    let permanent = (vxwy.abs() + wxvy.abs()) * uz.abs() + (wxuy.abs() + uxwy.abs()) * vz.abs() + (uxvy.abs() + vxuy.abs()) * wz.abs();
    let errbound = (7.0 + 56.0 * (f64::EPSILON / 2.0)) * (f64::EPSILON / 2.0) * permanent;
    if det.is_finite() && permanent.is_finite() && permanent > 1e-290 && (det > errbound || -det > errbound) {
        return det.partial_cmp(&0.0).expect("finite");
    }
    // each difference as the sum of two doubles
    let ex = |t: (&Point_3, &Point_3), i: usize| -> [f64; 2] {
        let (s, e) = two_sum(t.0[i], -t.1[i]);
        [s, e]
    };
    let r = [[ex(u, 0), ex(u, 1), ex(u, 2)], [ex(v, 0), ex(v, 1), ex(v, 2)], [ex(w, 0), ex(w, 1), ex(w, 2)]];
    let mut terms: Vec<f64> = Vec::with_capacity(192);
    for (perm, sign) in [([0, 1, 2], 1.0), ([1, 2, 0], 1.0), ([2, 0, 1], 1.0), ([0, 2, 1], -1.0), ([1, 0, 2], -1.0), ([2, 1, 0], -1.0)] {
        for a in r[0][perm[0]] {
            for b in r[1][perm[1]] {
                for c in r[2][perm[2]] {
                    if a != 0.0 && b != 0.0 && c != 0.0 {
                        product3_terms(a, b, c, sign, &mut terms);
                    }
                }
            }
        }
    }
    sign_of_sum(&terms)
}

/// `Orientation_3(p, q, r, s)` of the kernel (CGAL/predicates/kernel_ftC3.h, `orientationC3`):
/// the sign of the determinant of `q - p`, `r - p`, `s - p`; `Greater` is `CGAL::POSITIVE`. An
/// exact predicate (CGAL filters with intervals and falls back on exact numbers; the sign is the
/// same).
/// Since R1037 the Epick predicate of `exact_predicates_inexact_constructions_kernel` (static
/// filter, interval, exact Mpzf), verified there against CGAL 5.4; the sign is the one the
/// expansion form gave.
pub fn orientation_3(p: &Point_3, q: &Point_3, r: &Point_3, s: &Point_3) -> std::cmp::Ordering {
    match crate::exact_predicates_inexact_constructions_kernel::orientation_3(p, q, r, s) {
        crate::r#enum::Sign::POSITIVE => std::cmp::Ordering::Greater,
        crate::r#enum::Sign::ZERO => std::cmp::Ordering::Equal,
        crate::r#enum::Sign::NEGATIVE => std::cmp::Ordering::Less,
    }
}

/// `orientationC2(px, py, qx, qy, rx, ry)` (CGAL/predicates/kernel_ftC2.h):
/// `sign_of_determinant(qx - px, qy - py, rx - px, ry - py)`, exactly.
pub fn orientation_c2(px: f64, py: f64, qx: f64, qy: f64, rx: f64, ry: f64) -> std::cmp::Ordering {
    let d = |a: f64, b: f64| -> [f64; 2] {
        let (s, e) = two_sum(a, -b);
        [s, e]
    };
    let (a00, a01, a10, a11) = (d(qx, px), d(qy, py), d(rx, px), d(ry, py));
    let mut terms: Vec<f64> = Vec::with_capacity(16);
    for (x, y, sign) in [(a00, a11, 1.0), (a10, a01, -1.0)] {
        for a in x {
            for b in y {
                let (p, e) = two_product(a, b);
                terms.push(sign * p);
                terms.push(sign * e);
            }
        }
    }
    sign_of_sum(&terms)
}

/// `Coplanar_orientation_3(p, q, r)` (CGAL/predicates/kernel_ftC3.h, `coplanar_orientationC3`
/// of three points): the orientation of the projection on the xy plane, or when that is
/// collinear on the yz plane, or then on the xz plane.
pub fn coplanar_orientation_3(p: &Point_3, q: &Point_3, r: &Point_3) -> std::cmp::Ordering {
    use std::cmp::Ordering::Equal;
    let oxy_pqr = orientation_c2(p[0], p[1], q[0], q[1], r[0], r[1]);
    if oxy_pqr != Equal {
        return oxy_pqr;
    }
    let oyz_pqr = orientation_c2(p[1], p[2], q[1], q[2], r[1], r[2]);
    if oyz_pqr != Equal {
        return oyz_pqr;
    }
    orientation_c2(p[0], p[2], q[0], q[2], r[0], r[2])
}

/// CGAL/Intersections_3/internal/Ray_3_Triangle_3_do_intersect.h, `do_intersect_coplanar(t, r,
/// k, visitor)` with the empty visitor: the ray from `p` through `q` in the plane of the triangle
pub fn do_intersect_coplanar_triangle_3_ray_3(t: &[Point_3; 3], p: &Point_3, q: &Point_3) -> bool {
    use std::cmp::Ordering::{Equal, Greater, Less};
    let a = &t[0];
    let (mut b, mut c) = (&t[1], &t[2]);
    if coplanar_orientation_3(&t[0], &t[1], &t[2]) != Greater {
        b = &t[2];
        c = &t[1];
    }
    let pqa = coplanar_orientation_3(p, q, a);
    let pqb = coplanar_orientation_3(p, q, b);
    let pqc = coplanar_orientation_3(p, q, c);
    let co = |x: &Point_3, y: &Point_3| coplanar_orientation_3(x, y, p) != Greater;
    match pqa {
        Greater => match pqb {
            Greater => {
                if pqc == Greater {
                    return false;
                }
                co(a, c)
            }
            // b is isolated on the negative side
            Less | Equal => {
                if pqc == Greater {
                    return co(c, b);
                }
                co(a, c)
            }
        },
        Less => match pqb {
            // a is isolated on the negative side
            Greater => co(b, a),
            Less => {
                if pqc == Less {
                    return false;
                }
                co(c, b)
            }
            // b is isolated on the positive side
            Equal => co(b, a),
        },
        Equal => match pqb {
            // a is isolated on the negative side
            Greater => co(b, a),
            Less => {
                // a is isolated on the positive side
                if pqc == Less {
                    return co(a, c);
                }
                co(c, b)
            }
            Equal => {
                // c is isolated on the positive side
                if pqc == Greater {
                    return co(c, b);
                }
                co(a, c)
            }
        },
    }
}

/// `Do_intersect_3(Triangle_3, Ray_3)` of the kernel
/// (CGAL/Intersections_3/internal/Ray_3_Triangle_3_do_intersect.h, `do_intersect(t, r, k,
/// visitor)` with the empty visitor): the triangle `t` and the ray from `p` through `q`. The
/// orientations are exact, that of the ray's direction too: the C++ builds the point
/// `a + (q - p)` in the number type of the predicate, which is exact when it matters.
pub fn do_intersect_triangle_3_ray_3(t: &[Point_3; 3], p: &Point_3, q: &Point_3) -> bool {
    use std::cmp::Ordering::{Equal, Greater, Less};
    let (a, b, c) = (&t[0], &t[1], &t[2]);
    // orientation(a, b, c, a + (q - p))
    let ray_direction = sign_of_determinant3_of_differences((b, a), (c, a), (q, p));
    if ray_direction == Equal {
        if orientation_3(a, b, c, p) == Equal {
            return do_intersect_coplanar_triangle_3_ray_3(t, p, q);
        }
        return false;
    }
    let abcp = orientation_3(a, b, c, p);
    match abcp {
        Greater => match ray_direction {
            Greater => false,
            _ => {
                if orientation_3(p, q, a, b) == Greater {
                    return false;
                }
                if orientation_3(p, q, b, c) == Greater {
                    return false;
                }
                if orientation_3(p, q, c, a) == Greater {
                    return false;
                }
                true
            }
        },
        Less => match ray_direction {
            Greater => {
                if orientation_3(q, p, a, b) == Greater {
                    return false;
                }
                if orientation_3(q, p, b, c) == Greater {
                    return false;
                }
                if orientation_3(q, p, c, a) == Greater {
                    return false;
                }
                true
            }
            _ => false,
        },
        // p belongs to the triangle's supporting plane
        Equal => match ray_direction {
            Greater => orientation_3(q, p, a, b) != Greater && orientation_3(q, p, b, c) != Greater && orientation_3(q, p, c, a) != Greater,
            _ => orientation_3(p, q, a, b) != Greater && orientation_3(p, q, b, c) != Greater && orientation_3(p, q, c, a) != Greater,
        },
    }
}

/// `Construct_projected_point_3(Line_3(p1, p2), p)` (CGAL/Cartesian/function_objects.h): `p`
/// projected on the line through `p1` with direction `p2 - p1`
pub fn projection_on_line(p1: &Point_3, p2: &Point_3, p: &Point_3) -> Point_3 {
    // projects p on the line l
    let (lpx, lpy, lpz) = (p1[0], p1[1], p1[2]);
    let (ldx, ldy, ldz) = (p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]);
    let dpx = p[0] - lpx;
    let dpy = p[1] - lpy;
    let dpz = p[2] - lpz;
    let lambda = ldz.mul_add(dpz, ldx.mul_add(dpx, ldy * dpy)) / ldz.mul_add(ldz, ldx.mul_add(ldx, ldy * ldy));
    [lambda.mul_add(ldx, lpx), lambda.mul_add(ldy, lpy), lambda.mul_add(ldz, lpz)]
}

/// `CommonKernelFunctors::Construct_projected_point_3::is_inside_triangle_3_aux`
/// (CGAL/Kernel/function_objects.h)
pub fn is_inside_triangle_3_aux(w: &Vector_3, p1: &Point_3, p2: &Point_3, q: &Point_3, result: &mut Point_3, outside: &mut bool) -> bool {
    let v = cross_product(&vector(p1, p2), &vector(p1, q));
    if scalar_product(&v, w) < 0.0 {
        if scalar_product(&vector(p1, q), &vector(p1, p2)) >= 0.0 && scalar_product(&vector(p2, q), &vector(p2, p1)) >= 0.0 {
            *result = projection_on_line(p1, p2, q);
            return true;
        }
        *outside = true;
    }

    false
}

/// `Construct_projected_point_3::nearest_point_3`: the nearest of `p1`, `p2`, `p3` from `origin`
pub fn nearest_point_3(origin: &Point_3, p1: &Point_3, p2: &Point_3, p3: &Point_3) -> Point_3 {
    let dist_origin_p1 = squared_distance(origin, p1);
    let dist_origin_p2 = squared_distance(origin, p2);
    let dist_origin_p3 = squared_distance(origin, p3);

    if dist_origin_p2 >= dist_origin_p1 && dist_origin_p3 >= dist_origin_p1 {
        return *p1;
    }
    if dist_origin_p3 >= dist_origin_p2 {
        return *p2;
    }

    *p3
}

/// `Construct_projected_point_3::is_inside_triangle_3`: whether `p`, in the plane of `t`, is
/// inside `t`; when it is not, `result` is the nearest point of `t`
pub fn is_inside_triangle_3(p: &Point_3, t: &[Point_3; 3], w: &Vector_3, result: &mut Point_3) -> bool {
    let (t0, t1, t2) = (&t[0], &t[1], &t[2]);

    let mut outside = false;
    if is_inside_triangle_3_aux(w, t0, t1, p, result, &mut outside)
        || is_inside_triangle_3_aux(w, t1, t2, p, result, &mut outside)
        || is_inside_triangle_3_aux(w, t2, t0, p, result, &mut outside)
    {
        return false;
    }

    if outside {
        *result = nearest_point_3(p, t0, t1, t2);
        false
    } else {
        true
    }
}

/// `Construct_projected_point_3(Segment_3(a, b), query)` (CGAL/Kernel/function_objects.h)
pub fn projection_on_segment(a: &Point_3, b: &Point_3, query: &Point_3) -> Point_3 {
    // is_degenerate(segment)
    if a == b {
        return *a;
    }

    let to_vector = vector(a, b);
    if scalar_product(&to_vector, &vector(a, query)) <= 0.0 {
        return *a;
    }
    if scalar_product(&to_vector, &vector(b, query)) >= 0.0 {
        return *b;
    }
    // If proj is inside segment, returns it
    projection_on_line(a, b, query)
}

/// `Construct_projected_point_3(Triangle_3, Point_3)` of the kernel
/// (`CommonKernelFunctors::Construct_projected_point_3`, CGAL/Kernel/function_objects.h): the
/// point of the triangle nearest to `origin`
pub fn construct_projected_point_3(triangle: &[Point_3; 3], origin: &Point_3) -> Point_3 {
    // supporting_plane(triangle): plane_from_pointsC3 (CGAL/constructions/kernel_ftC3.h)
    let (p, q, r) = (&triangle[0], &triangle[1], &triangle[2]);
    let rpx = p[0] - r[0];
    let rpy = p[1] - r[1];
    let rpz = p[2] - r[2];
    let rqx = q[0] - r[0];
    let rqy = q[1] - r[1];
    let rqz = q[2] - r[2];
    // Cross product rp * rq
    let pa = rpy.mul_add(rqz, -(rqy * rpz));
    let pb = rpz.mul_add(rqx, -(rqz * rpx));
    let pc = rpx.mul_add(rqy, -(rqx * rpy));
    // pd = - pa*rx - pb*ry - pc*rz;
    let pd = (-pc).mul_add(r[2], (-pa).mul_add(r[0], -(pb * r[1])));

    // is_degenerate(plane)
    if pa == 0.0 && pb == 0.0 && pc == 0.0 {
        // If the plane is degenerate, then the triangle is degenerate, and
        // one tries to find to which segment it is equivalent.
        let (a, b, c) = (p, q, r);
        let ab = vector(a, b);
        let ac = vector(a, c);
        let bc = vector(b, c);
        // (std::max)((std::max)(x(ab), y(ab)), z(ab))
        let max3 = |v: &Vector_3| -> f64 {
            let m = if v[0] < v[1] { v[1] } else { v[0] };
            if m < v[2] {
                v[2]
            } else {
                m
            }
        };
        let linf_ab = max3(&ab);
        let linf_ac = max3(&ac);
        let linf_bc = max3(&bc);

        if linf_ab > linf_ac {
            if linf_ab > linf_bc {
                // ab is the maximal segment
                return projection_on_segment(a, b, origin);
            } else {
                // ab > ac, bc >= ab, use bc
                return projection_on_segment(b, c, origin);
            }
        } else {
            // ab <= ac
            if linf_ac > linf_bc {
                // ac is the maximal segment
                return projection_on_segment(a, c, origin);
            } else {
                // ab <= ac, ac <= bc, use bc
                return projection_on_segment(b, c, origin);
            }
        }
    } // degenerate plane

    // Project origin on triangle supporting plane: projection_planeC3
    let num = pc.mul_add(origin[2], pa.mul_add(origin[0], pb * origin[1])) + pd;
    let den = pc.mul_add(pc, pa.mul_add(pa, pb * pb));
    let lambda = num / den;
    let proj: Point_3 = [(-lambda).mul_add(pa, origin[0]), (-lambda).mul_add(pb, origin[1]), (-lambda).mul_add(pc, origin[2])];

    let mut moved_point: Point_3 = [0.0; 3];
    let inside = is_inside_triangle_3(&proj, triangle, &[pa, pb, pc], &mut moved_point);

    // If proj is inside triangle, return it
    if inside {
        return proj;
    }

    // Else return the constructed point
    moved_point
}

/// CGAL/Kernel/function_objects.h:906-938 `Compute_approximate_dihedral_angle_3(a, b, c, d)`
/// (`CGAL::approximate_dihedral_angle`): the angle in degrees, in [-180, 180], between the
/// triangles `abc` and `abd` around `ab`; each scalar and cross product contracted as the
/// Cartesian functors are
pub fn approximate_dihedral_angle(a: &Point_3, b: &Point_3, c: &Point_3, d: &Point_3) -> f64 {
    let ab = vector(a, b);
    let ac = vector(a, c);
    let ad = vector(a, d);

    let abad = cross_product(&ab, &ad);
    let x = scalar_product(&cross_product(&ab, &ac), &abad);
    let l_ab = squared_distance(a, b).sqrt();
    let y = l_ab * scalar_product(&ac, &abad);

    // CGAL_PI (CGAL/number_type_basic.h)
    const CGAL_PI: f64 = 3.14159265358979323846;
    y.atan2(x) * 180.0 / CGAL_PI
}
