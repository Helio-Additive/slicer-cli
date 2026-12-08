//! mcut's source/math.cpp and include/mcut/internal/math.h: the leaf geometry the kernel builds
//! on, as far as ported (`vec2` / `vec3` are `[f64; 2]` / `[f64; 3]`; mcut is built without
//! `MCUT_WITH_ARBITRARY_PRECISION_NUMBERS`, so its numbers are doubles).
//!
//! clang compiles math.cpp at -O3 with `-ffp-contract=on`: a product added to or subtracted from
//! something within one source expression is fused (the left product of `a*b + c*d`), including
//! a compound `out += a*b`; inlining makes no new fusions.

use crate::shewchuk;

/// math.h `vec2` (`vec2_<double>`)
pub type Vec2 = [f64; 2];
/// math.h `vec3` (`vec3_<double>`)
pub type Vec3 = [f64; 3];

/// math.h `sign_t`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sign_t {
    ON_NEGATIVE_SIDE = -1,
    ON_ORIENTED_BOUNDARY = 0,
    ON_POSITIVE_SIDE = 1,
}

/// math.cpp:29-37, `square_root(number)`
pub fn square_root(number: f64) -> f64 {
    number.sqrt()
}

/// math.cpp:40-49, `absolute_value(number)`
pub fn absolute_value(number: f64) -> f64 {
    number.abs()
}

/// math.cpp:51-71, `sign(number)`: `(0 < number) - (number < 0)`
pub fn sign(number: f64) -> Sign_t {
    let s = (0.0 < number) as i32 - (number < 0.0) as i32;
    if s > 0 {
        Sign_t::ON_POSITIVE_SIDE
    } else if s < 0 {
        Sign_t::ON_NEGATIVE_SIDE
    } else {
        Sign_t::ON_ORIENTED_BOUNDARY
    }
}

/// math.h `vec3_::operator-`
pub fn sub3(a: &Vec3, b: &Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// math.h `vec3_::operator+`
pub fn add3(a: &Vec3, b: &Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// math.h:424-432, `dot_product(a, b)`: `out += a[i] * b[i]` from `out = 0`, each step fused
pub fn dot_product<const N: usize>(a: &[f64; N], b: &[f64; N]) -> f64 {
    let mut out = 0.0f64;
    for i in 0..N {
        out = a[i].mul_add(b[i], out);
    }
    out
}

/// math.h:467-471, `squared_length(v)`
pub fn squared_length<const N: usize>(v: &[f64; N]) -> f64 {
    dot_product(v, v)
}

/// math.cpp:85-91, `cross_product(a, b)`
pub fn cross_product(a: &Vec3, b: &Vec3) -> Vec3 {
    [a[1].mul_add(b[2], -(a[2] * b[1])), a[2].mul_add(b[0], -(a[0] * b[2])), a[0].mul_add(b[1], -(a[1] * b[0]))]
}

/// math.cpp:93-100, `orient2d(pa, pb, pc)`: shewchuk's predicate
pub fn orient2d(pa: &Vec2, pb: &Vec2, pc: &Vec2) -> f64 {
    shewchuk::orient2d(pa, pb, pc)
}

/// math.cpp:102-112, `orient3d(pa, pb, pc, pd)`: shewchuk's predicate
pub fn orient3d(pa: &Vec3, pb: &Vec3, pc: &Vec3, pd: &Vec3) -> f64 {
    shewchuk::orient3d(pa, pb, pc, pd)
}

/// math.cpp:124-153, `compute_polygon_plane_coefficients(normal, d_coeff, polygon_vertices,
/// polygon_vertex_count)`: the (unnormalised) normal of the polygon, the plane's d coefficient,
/// and returns the index of the normal's largest component
pub fn compute_polygon_plane_coefficients(normal: &mut Vec3, d_coeff: &mut f64, polygon_vertices: &[Vec3], polygon_vertex_count: i32) -> i32 {
    // compute polygon normal (http://cs.haifa.ac.il/~gordon/plane.pdf)
    *normal = [0.0; 3];
    for i in 0..(polygon_vertex_count - 1).max(0) {
        let i = i as usize;
        let c = cross_product(&sub3(&polygon_vertices[i], &polygon_vertices[0]), &sub3(&polygon_vertices[(i + 1) % polygon_vertex_count as usize], &polygon_vertices[0]));
        *normal = add3(normal, &c);
    }

    *d_coeff = dot_product(&polygon_vertices[0], normal);

    let mut largest_component = 0.0f64;
    let mut largest_component_idx = 0;

    for i in 0..3 {
        let tmp = absolute_value(normal[i]);
        if tmp > largest_component {
            largest_component = tmp;
            largest_component_idx = i as i32;
        }
    }

    largest_component_idx
}

/// math.cpp:162-200, `compute_segment_plane_intersection(p, normal, d_coeff, q, r)`: 'p' the
/// segment lies in the plane, 'q' / 'r' that endpoint is on it, '0' no intersection, '1' a proper
/// one (p set whenever the segment is not parallel)
pub fn compute_segment_plane_intersection(p: &mut Vec3, normal: &Vec3, d_coeff: f64, q: &Vec3, r: &Vec3) -> u8 {
    let num = d_coeff - dot_product(q, normal);
    let rq = sub3(r, q);
    let denom = dot_product(&rq, normal);

    if denom == 0.0 {
        // Segment is parallel to plane.
        if num == 0.0 {
            // 'q' is on plane.
            return b'p'; // The segment lies wholly within the plane
        } else {
            return b'0';
        }
    }

    let t = num / denom;

    for i in 0..3 {
        p[i] = t.mul_add(r[i] - q[i], q[i]);
    }

    if 0.0 < t && t < 1.0 {
        b'1' // The segment intersects the plane, and none of {p, q, r} hold
    } else if num == 0.0 {
        // t==0
        b'q' // The (first) q endpoint is on the plane (but not 'p').
    } else if num == denom {
        // t==1
        b'r' // The (second) r endpoint is on the plane (but not 'p').
    } else {
        b'0' // The segment lies strictly to one side or the other of the plane
    }
}

/// math.cpp:761-771, `Between(a, b, c)`: c on the segment ab of collinear points
pub fn between(a: &Vec2, b: &Vec2, c: &Vec2) -> bool {
    // If ab not vertical check betweenness on x; else on y.
    if a[0] != b[0] {
        ((a[0] <= c[0]) && (c[0] <= b[0])) || ((a[0] >= c[0]) && (c[0] >= b[0]))
    } else {
        ((a[1] <= c[1]) && (c[1] <= b[1])) || ((a[1] >= c[1]) && (c[1] >= b[1]))
    }
}

/// math.cpp:773-790, `coplaner(pa, pb, pc, pd)`: `|orient3d| <= 4e-7`
pub fn coplaner(pa: &Vec3, pb: &Vec3, pc: &Vec3, pd: &Vec3) -> bool {
    let val = orient3d(pa, pb, pc, pd);
    absolute_value(val) <= 4e-7
}

/// math.cpp:792-796, `collinear(a, b, c, predResult)`
pub fn collinear_pred(a: &Vec2, b: &Vec2, c: &Vec2, pred_result: &mut f64) -> bool {
    *pred_result = orient2d(a, b, c);
    *pred_result == 0.0
}

/// math.cpp:798-801, `collinear(a, b, c)`
pub fn collinear(a: &Vec2, b: &Vec2, c: &Vec2) -> bool {
    orient2d(a, b, c) == 0.0
}

/// math.cpp:803-830, `Parallellnt(a, b, c, d, p)`: the intersection of two parallel segments
pub fn parallellnt(a: &Vec2, b: &Vec2, c: &Vec2, d: &Vec2, p: &mut Vec2) -> u8 {
    if !collinear(a, b, c) {
        return b'0';
    }
    if between(a, b, c) {
        *p = *c;
        return b'e';
    }
    if between(a, b, d) {
        *p = *d;
        return b'e';
    }
    if between(c, d, a) {
        *p = *a;
        return b'e';
    }
    if between(c, d, b) {
        *p = *b;
        return b'e';
    }
    b'0'
}

/// math.cpp:832-880, `compute_segment_intersection(a, b, c, d, p, s, t)`: '1' proper crossing,
/// 'v' an endpoint on the other segment, 'e' collinear overlap, '0' none, '?' otherwise
pub fn compute_segment_intersection(a: &Vec2, b: &Vec2, c: &Vec2, d: &Vec2, p: &mut Vec2, s: &mut f64, t: &mut f64) -> u8 {
    let mut code = b'?'; // Return char characterizing intersection.

    // a0*(d1-c1) + b0*(c1-d1) + d0*(b1-a1) + c0*(a1-b1), left to right, each product fused
    let denom = c[0].mul_add(a[1] - b[1], d[0].mul_add(b[1] - a[1], a[0].mul_add(d[1] - c[1], b[0] * (c[1] - d[1]))));

    // If denom is zero, then segments are parallel: handle separately.
    if denom == 0.0 {
        return parallellnt(a, b, c, d, p);
    }

    let num = d[0].mul_add(c[1] - a[1], a[0].mul_add(d[1] - c[1], c[0] * (a[1] - d[1])));

    if num == 0.0 || num == denom {
        code = b'v';
    }

    *s = num / denom;

    // -(a0*(c1-b1) + b0*(a1-c1) + c0*(b1-a1)): the negated last fused add is one AArch64 FNMADD,
    // `(-x)*y + (-z)` rounded once (an exact zero comes out +0, not the -0 of a negated fma)
    let num = (-c[0]).mul_add(b[1] - a[1], -a[0].mul_add(c[1] - b[1], b[0] * (a[1] - c[1])));

    if num == 0.0 || num == denom {
        code = b'v';
    }

    *t = num / denom;

    if (0.0 < *s) && (*s < 1.0) && (0.0 < *t) && (*t < 1.0) {
        code = b'1';
    } else if (0.0 > *s) || (*s > 1.0) || (0.0 > *t) || (*t > 1.0) {
        code = b'0';
    }

    p[0] = s.mul_add(b[0] - a[0], a[0]);
    p[1] = s.mul_add(b[1] - a[1], a[1]);

    code
}
