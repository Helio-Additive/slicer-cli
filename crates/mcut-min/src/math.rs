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

    // -(a0*(c1-b1) + b0*(a1-c1) + c0*(b1-a1)): the pin's math.cpp.o (libmcut.a) computes the
    // inner sum as a plain `fmadd` (a0*(c1-b1) fused onto the rounded b0*(a1-c1)) and folds the
    // negation into the LAST fused add only, one AArch64 `fnmadd d1, c0, (b1-a1), inner` =
    // `(-c0)*(b1-a1) + (-inner)` rounded once (an exact zero comes out +0 where a negated fma
    // gives -0). The inner value is negated exactly, never fused with its own negation (a folded
    // inner FNMADD gives +0 where the pin's `-inner` is -0 when inner cancels to +0): written out
    // as such, R1050 (math_native_parity's exact-zero cases, both builds).
    let inner = a[0].mul_add(c[1] - b[1], b[0] * (a[1] - c[1]));
    let num = (-c[0]).mul_add(b[1] - a[1], -inner);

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

/// math.h 386-389, mcut's own `min(a, b)`: `(b < a) ? b : a`
pub fn min_f64(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// math.h 391-394, mcut's own `max(a, b)`: `(a < b) ? b : a`
pub fn max_f64(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// math.h 411-414, `compwise_min(vec3, vec3)`
pub fn compwise_min(a: &Vec3, b: &Vec3) -> Vec3 {
    [min_f64(a[0], b[0]), min_f64(a[1], b[1]), min_f64(a[2], b[2])]
}

/// math.h 417-420, `compwise_max(vec3, vec3)`
pub fn compwise_max(a: &Vec3, b: &Vec3) -> Vec3 {
    [max_f64(a[0], b[0]), max_f64(a[1], b[1]), max_f64(a[2], b[2])]
}

/// math.h 592-655, `bounding_box_t<vec3>`; the default box is inverted (`+DBL_MAX` / `-DBL_MAX`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct bounding_box_t {
    pub m_minimum: Vec3,
    pub m_maximum: Vec3,
}

impl Default for bounding_box_t {
    /// math.h 604-608
    fn default() -> Self {
        bounding_box_t { m_minimum: [f64::MAX; 3], m_maximum: [-f64::MAX; 3] }
    }
}

impl bounding_box_t {
    /// math.h 598-602
    pub fn new(minimum: Vec3, maximum: Vec3) -> Self {
        bounding_box_t { m_minimum: minimum, m_maximum: maximum }
    }
    /// math.h 610-613
    pub fn minimum(&self) -> &Vec3 {
        &self.m_minimum
    }
    /// math.h 615-618
    pub fn maximum(&self) -> &Vec3 {
        &self.m_maximum
    }
    /// math.h 620-624, `expand(point)`
    pub fn expand(&mut self, point: &Vec3) {
        self.m_maximum = compwise_max(&self.m_maximum, point);
        self.m_minimum = compwise_min(&self.m_minimum, point);
    }
    /// math.h 626-630, `expand(bbox)`
    pub fn expand_bbox(&mut self, bbox: &bounding_box_t) {
        self.m_maximum = compwise_max(&self.m_maximum, bbox.maximum());
        self.m_minimum = compwise_min(&self.m_minimum, bbox.minimum());
    }
    /// math.h 632-636, `enlarge(eps)` (`vec3 + vec3(eps)`)
    pub fn enlarge(&mut self, eps_: f64) {
        self.m_maximum = [self.m_maximum[0] + eps_, self.m_maximum[1] + eps_, self.m_maximum[2] + eps_];
        self.m_minimum = [self.m_minimum[0] - eps_, self.m_minimum[1] - eps_, self.m_minimum[2] - eps_];
    }
}

/// math.h 657-667, `intersect_bounding_boxes(a, b)` (closed boxes)
pub fn intersect_bounding_boxes(a: &bounding_box_t, b: &bounding_box_t) -> bool {
    let amin = a.minimum();
    let amax = a.maximum();
    let bmin = b.minimum();
    let bmax = b.maximum();
    (amin[0] <= bmax[0] && amax[0] >= bmin[0]) && (amin[1] <= bmax[1] && amax[1] >= bmin[1]) && (amin[2] <= bmax[2] && amax[2] >= bmin[2])
}

/// math.h 240-372, `matrix_t<double>`: row-major entries, zero-initialised.
#[derive(Debug, Clone, PartialEq)]
pub struct matrix_t {
    m_rows: i32,
    m_cols: i32,
    m_entries: Vec<f64>,
}

impl matrix_t {
    /// math.h 249-254, `matrix_t(rows, cols)` (zeroes)
    pub fn new(rows: u32, cols: u32) -> Self {
        matrix_t { m_rows: rows as i32, m_cols: cols as i32, m_entries: vec![0.0; rows as usize * cols as usize] }
    }
    /// math.h 256-264, `operator()(row, col)`
    pub fn at(&self, row: u32, col: u32) -> f64 {
        self.m_entries[row as usize * self.m_cols as usize + col as usize]
    }
    /// math.h 256-259, `operator()(row, col)` as an lvalue
    pub fn at_mut(&mut self, row: u32, col: u32) -> &mut f64 {
        let c = self.m_cols as usize;
        &mut self.m_entries[row as usize * c + col as usize]
    }
    /// math.h 361-364
    pub fn rows(&self) -> i32 {
        self.m_rows
    }
    /// math.h 366-369
    pub fn cols(&self) -> i32 {
        self.m_cols
    }
    /// math.h 267-279, `operator*(matrix)`: `result(i, j) += a(i, k) * b(k, j)`, each step fused
    pub fn mul(&self, other: &matrix_t) -> matrix_t {
        let mut result = matrix_t::new(self.rows() as u32, other.cols() as u32);
        for i in 0..self.rows() as u32 {
            for j in 0..other.cols() as u32 {
                for k in 0..self.cols() as u32 {
                    let acc = result.at(i, j);
                    *result.at_mut(i, j) = self.at(i, k).mul_add(other.at(k, j), acc);
                }
            }
        }
        result
    }
    /// math.h 281-291, `operator*(double)`
    pub fn mul_scalar(&self, s: f64) -> matrix_t {
        let mut result = matrix_t::new(self.m_rows as u32, self.m_cols as u32);
        for i in 0..self.m_rows as u32 {
            for j in 0..self.m_cols as u32 {
                *result.at_mut(i, j) = self.at(i, j) * s;
            }
        }
        result
    }
    /// math.h 293-303, `operator/(double)`
    pub fn div_scalar(&self, s: f64) -> matrix_t {
        let mut result = matrix_t::new(self.m_rows as u32, self.m_cols as u32);
        for i in 0..self.m_rows as u32 {
            for j in 0..self.m_cols as u32 {
                *result.at_mut(i, j) = self.at(i, j) / s;
            }
        }
        result
    }
    /// math.h 305-317, `operator-(matrix)`
    pub fn sub(&self, m: &matrix_t) -> matrix_t {
        let mut result = matrix_t::new(self.m_rows as u32, self.m_cols as u32);
        for i in 0..self.m_rows as u32 {
            for j in 0..self.m_cols as u32 {
                *result.at_mut(i, j) = self.at(i, j) - m.at(i, j);
            }
        }
        result
    }
    /// math.h 320-344, `operator*(vec3)` (2x3 times 3x1), column by column:
    /// `result[row] = result[row] + (m(row, col) * v[col])`, fused
    pub fn mul_vec3(&self, v: &Vec3) -> Vec2 {
        let mut result: Vec2 = [0.0; 2];
        for col in 0..self.cols() as u32 {
            for row in 0..2u32 {
                result[row as usize] = self.at(row, col).mul_add(v[col as usize], result[row as usize]);
            }
        }
        result
    }
}

/// math.h 435-460, `outer_product(a, b)` for vec3: columns `a * b[c]`
pub fn outer_product(a: &Vec3, b: &Vec3) -> matrix_t {
    let mut out = matrix_t::new(3, 3);
    let c0 = [a[0] * b[0], a[1] * b[0], a[2] * b[0]]; // colmuns
    let c1 = [a[0] * b[1], a[1] * b[1], a[2] * b[1]];
    let c2 = [a[0] * b[2], a[1] * b[2], a[2] * b[2]];
    *out.at_mut(0, 0) = c0[0];
    *out.at_mut(1, 0) = c0[1];
    *out.at_mut(2, 0) = c0[2];
    *out.at_mut(0, 1) = c1[0];
    *out.at_mut(1, 1) = c1[1];
    *out.at_mut(2, 1) = c1[2];
    *out.at_mut(0, 2) = c2[0];
    *out.at_mut(1, 2) = c2[1];
    *out.at_mut(2, 2) = c2[2];
    out
}

/// math.h 473-477, `length(v)`
pub fn length<const N: usize>(v: &[f64; N]) -> f64 {
    square_root(squared_length(v))
}

/// math.h 479-483, `normalize(v)`: `v / length(v)`
pub fn normalize(v: &Vec3) -> Vec3 {
    let l = length(v);
    [v[0] / l, v[1] / l, v[2] / l]
}

/// math.cpp 202-255, `determine_three_noncollinear_vertices(i, j, k, polygon_vertices, normal,
/// largest_component)`. The three loops share their counters and never reset `j` or `k`, so only
/// the triplets (0, 1, k) are tried (as the library does); the non-collinear ones are sorted by
/// `|orient2d|`, largest first, with libc++'s `std::sort`. With no such triplet the library reads
/// `front()` of an empty vector (undefined); here `i`, `j`, `k` are left at the counters' end and
/// false is returned.
pub fn determine_three_noncollinear_vertices(i: &mut i32, j: &mut i32, k: &mut i32, polygon_vertices: &[Vec3], polygon_normal: &Vec3, polygon_normal_largest_component: i32) -> bool {
    let polygon_vertex_count = polygon_vertices.len() as i32;

    let mut x: Vec<Vec2> = Vec::new();
    project_to_2d(&mut x, polygon_vertices, polygon_normal, polygon_normal_largest_component);

    *i = 0;
    *j = *i + 1;
    *k = *j + 1;
    let mut non_colinear_triplets: Vec<(i32, i32, i32, f64)> = Vec::new();

    while *i < polygon_vertex_count {
        while *j < polygon_vertex_count {
            while *k < polygon_vertex_count {
                let mut pred_res = 0.0;
                if !collinear_pred(&x[*i as usize], &x[*j as usize], &x[*k as usize], &mut pred_res) {
                    non_colinear_triplets.push((*i, *j, *k, pred_res));
                }
                *k += 1;
            }
            *j += 1;
        }
        *i += 1;
    }

    libcxx_sort::libcxx_sort(&mut non_colinear_triplets, |a: &(i32, i32, i32, f64), b: &(i32, i32, i32, f64)| a.3.abs() > b.3.abs());

    let Some(best_triplet) = non_colinear_triplets.first().copied() else {
        return false;
    };
    *i = best_triplet.0;
    *j = best_triplet.1;
    *k = best_triplet.2;
    !non_colinear_triplets.is_empty()
}

/// math.cpp 257-292, `compute_segment_plane_intersection_type(q, r, polygon_vertices, normal,
/// largest_component)`: 'p', 'q', 'r', '0' or '1' from the two exact orientations
pub fn compute_segment_plane_intersection_type(q: &Vec3, r: &Vec3, polygon_vertices: &[Vec3], polygon_normal: &Vec3, polygon_normal_largest_component: i32) -> u8 {
    let polygon_vertex_count = polygon_vertices.len() as i32;
    let (mut i, mut j, mut k) = (0i32, 1i32, 2i32);
    if polygon_vertex_count > 3 {
        let b = determine_three_noncollinear_vertices(&mut i, &mut j, &mut k, polygon_vertices, polygon_normal, polygon_normal_largest_component);
        if !b {
            return b'0'; // all polygon points are collinear
        }
    }
    let q_res = orient3d(&polygon_vertices[i as usize], &polygon_vertices[j as usize], &polygon_vertices[k as usize], q);
    let r_res = orient3d(&polygon_vertices[i as usize], &polygon_vertices[j as usize], &polygon_vertices[k as usize], r);
    if q_res == 0.0 && r_res == 0.0 {
        b'p'
    } else if q_res == 0.0 {
        b'q'
    } else if r_res == 0.0 {
        b'r'
    } else if (r_res < 0.0 && q_res < 0.0) || (r_res > 0.0 && q_res > 0.0) {
        b'0'
    } else {
        b'1'
    }
}

/// math.cpp 294-338, `compute_segment_line_plane_intersection_type(q, r, polygon_vertices,
/// max_comp, normal)`
pub fn compute_segment_line_plane_intersection_type(q: &Vec3, r: &Vec3, polygon_vertices: &[Vec3], polygon_normal_max_comp: i32, polygon_plane_normal: &Vec3) -> u8 {
    let polygon_vertex_count = polygon_vertices.len() as i32;
    let (mut i, mut j, mut k) = (0i32, 1i32, 2i32);
    if polygon_vertex_count > 3 {
        let b = determine_three_noncollinear_vertices(&mut i, &mut j, &mut k, polygon_vertices, polygon_plane_normal, polygon_normal_max_comp);
        if !b {
            return b'0'; // all polygon points are collinear
        }
    }
    let q_res = orient3d(&polygon_vertices[i as usize], &polygon_vertices[j as usize], &polygon_vertices[k as usize], q);
    let r_res = orient3d(&polygon_vertices[i as usize], &polygon_vertices[j as usize], &polygon_vertices[k as usize], r);
    if q_res == 0.0 && r_res == 0.0 {
        return b'p';
    } else if (r_res < 0.0 && q_res < 0.0) || (r_res > 0.0 && q_res > 0.0) {
        // check if line is parallel to plane
        let rq = sub3(r, q);
        let denom = dot_product(&rq, polygon_plane_normal);
        if denom == 0.0 {
            return b'0';
        }
    }
    // q and r are on difference sides of the plane, therefore we have an intersection
    b'1'
}

/// math.cpp 357-406, `compute_line_plane_intersection(p, q, r, polygon_vertices, max_comp, normal,
/// d_coeff)`: '0' parallel, 'p' both points on the plane, '1' with `p` set
pub fn compute_line_plane_intersection(
    p: &mut Vec3,
    q: &Vec3,
    r: &Vec3,
    polygon_vertices: &[Vec3],
    polygon_normal_max_comp: i32,
    polygon_plane_normal: &Vec3,
    polygon_plane_d_coeff: f64,
) -> u8 {
    let polygon_vertex_count = polygon_vertices.len() as i32;
    let (mut i, mut j, mut k) = (0i32, 1i32, 2i32);
    if polygon_vertex_count > 3 {
        let b = determine_three_noncollinear_vertices(&mut i, &mut j, &mut k, polygon_vertices, polygon_plane_normal, polygon_normal_max_comp);
        if !b {
            return b'0'; // all polygon points are collinear
        }
    }
    let q_res = orient3d(&polygon_vertices[i as usize], &polygon_vertices[j as usize], &polygon_vertices[k as usize], q);
    let r_res = orient3d(&polygon_vertices[i as usize], &polygon_vertices[j as usize], &polygon_vertices[k as usize], r);
    if q_res == 0.0 && r_res == 0.0 {
        b'p'
    } else {
        let num = polygon_plane_d_coeff - dot_product(q, polygon_plane_normal);
        let rq = sub3(r, q);
        let denom = dot_product(&rq, polygon_plane_normal);
        if ((r_res < 0.0 && q_res < 0.0) || (r_res > 0.0 && q_res > 0.0)) && denom == 0.0 {
            return b'0';
        }
        let t = num / denom;
        for it in 0..3 {
            p[it] = t.mul_add(r[it] - q[it], q[it]);
        }
        b'1'
    }
}

/// math.cpp 415-566, `compute_point_in_polygon_test(q, polygon_vertices)` for 2D (O'Rourke's
/// crossing test, the `#else` arm): 'v' a vertex, 'e' on an edge, 'i' inside, 'o' outside
pub fn compute_point_in_polygon_test_2d(q: &Vec2, polygon_vertices: &[Vec2]) -> u8 {
    let polygon_vertex_count = polygon_vertices.len() as i32;
    let mut vertices: Vec<Vec2> = vec![[0.0; 2]; polygon_vertex_count as usize];
    for i in 0..polygon_vertex_count as usize {
        for d in 0..2 {
            vertices[i][d] = polygon_vertices[i][d] - q[d];
        }
    }
    let mut rcross = 0i32;
    let mut lcross = 0i32;
    for i in 0..polygon_vertex_count {
        let vi = vertices[i as usize];
        if vi[0] == 0.0 && vi[1] == 0.0 {
            return b'v';
        }
        let il = ((i + polygon_vertex_count - 1) % polygon_vertex_count) as usize;
        let vil = vertices[il];
        let rstrad = (vi[1] > 0.0) != (vil[1] > 0.0);
        let lstrad = (vi[1] < 0.0) != (vil[1] < 0.0);
        if rstrad || lstrad {
            // (vi.x * vil.y - vil.x * vi.y) / (vil.y - vi.y): the left product fused
            let x = vi[0].mul_add(vil[1], -(vil[0] * vi[1])) / (vil[1] - vi[1]);
            if rstrad && x > 0.0 {
                rcross += 1;
            }
            if lstrad && x < 0.0 {
                lcross += 1;
            }
        }
    }
    if (rcross % 2) != (lcross % 2) {
        return b'e';
    }
    if (rcross % 2) == 1 {
        b'i'
    } else {
        b'o'
    }
}

/// math.cpp 572-655, `calculate_projection_matrix(normal, largest_component)`: `K * R`, R the
/// reflection-rotation taking the unit normal to the signed basis vector of its largest component
/// (`I` with `I(1,1) = -1` when they are equal), K the 2x3 selector of the other two axes
pub fn calculate_projection_matrix(polygon_normal: &Vec3, polygon_normal_largest_component: i32) -> matrix_t {
    // unit length normal vector of polygon
    let a = normalize(polygon_normal);
    // unit length basis vector corresponding to the largest component of the normal vector
    let b = {
        let mut x: Vec3 = [0.0; 3];
        let s = sign(polygon_normal[polygon_normal_largest_component as usize]);
        x[polygon_normal_largest_component as usize] = s as i32 as f64;
        x
    };

    let mut i_m = matrix_t::new(3, 3); // 3x3 identity with reflection
    *i_m.at_mut(0, 0) = 1.0;
    *i_m.at_mut(1, 1) = -1.0;
    *i_m.at_mut(2, 2) = 1.0;

    let mut r_m = i_m.clone();

    if (a[0] != b[0]) || (a[1] != b[1]) || (a[2] != b[2]) {
        let a_plus_b = add3(&a, &b);
        let a_dot_b = dot_product(&a, &b);
        let outer = outer_product(&a_plus_b, &a_plus_b);
        r_m = outer.div_scalar(a_dot_b).mul_scalar(2.0).sub(&i_m); // rotation
    }

    let mut k_m = matrix_t::new(2, 3);
    if polygon_normal_largest_component == 0 {
        // project by removing x-component
        *k_m.at_mut(0, 1) = 1.0;
        *k_m.at_mut(1, 2) = 1.0;
    } else if polygon_normal_largest_component == 1 {
        // project by removing y-component
        *k_m.at_mut(0, 0) = 1.0;
        *k_m.at_mut(1, 2) = 1.0;
    } else if polygon_normal_largest_component == 2 {
        // project by removing z-component
        *k_m.at_mut(0, 0) = 1.0;
        *k_m.at_mut(1, 1) = 1.0;
    }

    k_m.mul(&r_m)
}

/// math.cpp 658-679, `project_to_2d(out, polygon_vertices, normal)`: onto the plane's basis
/// `u = (-n.y, n.x, n.z)`, `v = normalize(u x n)` of the unit normal
pub fn project_to_2d_on_plane(out: &mut Vec<Vec2>, polygon_vertices: &[Vec3], polygon_normal: &Vec3) {
    let n = polygon_vertices.len();
    out.resize(n, [0.0; 2]);
    let normal = normalize(polygon_normal);
    // first unit vector on plane (rotation by 90 degrees)
    let u: Vec3 = [-normal[1], normal[0], normal[2]];
    let v = normalize(&cross_product(&u, &normal));
    for i in 0..n {
        let point = polygon_vertices[i];
        out[i] = [dot_product(&point, &u), dot_product(&point, &v)];
    }
}

/// math.cpp 681-708, `project_to_2d(out, polygon_vertices, normal, largest_component)`: each
/// vertex times `calculate_projection_matrix`
pub fn project_to_2d(out: &mut Vec<Vec2>, polygon_vertices: &[Vec3], polygon_normal: &Vec3, polygon_normal_largest_component: i32) {
    let polygon_vertex_count = polygon_vertices.len();
    out.clear();
    out.resize(polygon_vertex_count, [0.0; 2]);
    let p = calculate_projection_matrix(polygon_normal, polygon_normal_largest_component);
    for i in 0..polygon_vertex_count {
        out[i] = p.mul_vec3(&polygon_vertices[i]); // vertex in xz plane
    }
}

/// math.cpp 711-759, `compute_point_in_polygon_test(p, polygon_vertices, normal,
/// largest_component)`: the 2D test after `calculate_projection_matrix`
pub fn compute_point_in_polygon_test(p: &Vec3, polygon_vertices: &[Vec3], polygon_normal: &Vec3, polygon_normal_largest_component: i32) -> u8 {
    let polygon_vertex_count = polygon_vertices.len();
    let pm = calculate_projection_matrix(polygon_normal, polygon_normal_largest_component);
    let pp = pm.mul_vec3(p);
    let mut polygon_vertices2d: Vec<Vec2> = vec![[0.0; 2]; polygon_vertex_count];
    for i in 0..polygon_vertex_count {
        polygon_vertices2d[i] = pm.mul_vec3(&polygon_vertices[i]); // vertex in xz plane
    }
    compute_point_in_polygon_test_2d(&pp, &polygon_vertices2d)
}

/// math.cpp 892-902, `point_in_bounding_box(vec3, bbox)` (inline in math.cpp: the library emits
/// no symbol for it, so no native test reaches it)
pub fn point_in_bounding_box(point: &Vec3, bbox: &bounding_box_t) -> bool {
    !((point[0] < bbox.m_minimum[0] || point[0] > bbox.m_maximum[0])
        || (point[1] < bbox.m_minimum[1] || point[1] > bbox.m_maximum[1])
        || (point[2] < bbox.m_minimum[2] || point[2] > bbox.m_maximum[2]))
}
