//! Eigen/src/Geometry/Hyperplane.h: `Hyperplane<double, 3>` and `Hyperplane<double, 2>` as Measure.cpp uses them:
//! from a normal and a point (`offset = -n.dot(e)`), `Through(p0, p1)` in 2-d (`(p1 - p0).unitOrthogonal()`),
//! `signedDistance`, `absDistance`, `projection` (`p - signedDistance(p) * normal()`: Eigen's expression
//! templates multiply then subtract, packet or scalar, never fused) and the 2-d `intersection` of two lines.
use crate::core::dot::dot3;
use crate::scalar::V3;

/// `Hyperplane<double, 3>`: the normal and the offset (`m_coeffs`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hyperplane3d {
    /// `normal()`
    pub normal: V3,
    /// `offset()`
    pub offset: f64,
}

impl Hyperplane3d {
    /// `Hyperplane(const VectorType& n, const VectorType& e)`: `offset() = -n.dot(e)`. The engine's clang build
    /// folds the negation into the dot's fma (FNMADD: `fma(-n2, e2, -(n0 * e0 + n1 * e1))`), which gives +0.0
    /// where `-fma(..)` gives -0.0. Written out, because LLVM folds `-x.mul_add(..)` the same way only where its
    /// instruction selection sees the pair, which changes with inlining (R1048: `n = (-1, 0, -0)`,
    /// `e = (-0, 8.6, 0)` gave +0.0 in one build and -0.0 in another).
    pub fn new(n: &V3, e: &V3) -> Self {
        Self { normal: *n, offset: (-n[2]).mul_add(e[2], -(n[0] * e[0] + n[1] * e[1])) }
    }

    /// `signedDistance(p)`: `normal().dot(p) + offset()`.
    pub fn signed_distance(&self, p: &V3) -> f64 {
        dot3(&self.normal, p) + self.offset
    }

    /// `absDistance(p)`: `abs(signedDistance(p))`.
    pub fn abs_distance(&self, p: &V3) -> f64 {
        self.signed_distance(p).abs()
    }

    /// `projection(p)`: `p - signedDistance(p) * normal()` (a product then a difference per coefficient).
    pub fn projection(&self, p: &V3) -> V3 {
        let s = self.signed_distance(p);
        std::array::from_fn(|k| p[k] - s * self.normal[k])
    }
}

/// `Hyperplane<double, 2>` (a line): the normal and the offset.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hyperplane2d {
    /// `normal()`
    pub normal: [f64; 2],
    /// `offset()`
    pub offset: f64,
}

/// `Vector2d::dot` (one packet: `pmul`, `predux`).
fn dot2d(a: &[f64; 2], b: &[f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// `Vector2d::normalized()`: `v / sqrt(squaredNorm)` when `squaredNorm > 0`.
fn normalized2d(v: &[f64; 2]) -> [f64; 2] {
    let z = dot2d(v, v);
    if z > 0.0 {
        let s = z.sqrt();
        [v[0] / s, v[1] / s]
    } else {
        *v
    }
}

impl Hyperplane2d {
    /// `Through(p0, p1)`: `normal = (p1 - p0).unitOrthogonal()` (`(-y, x).normalized()`), `offset = -p0.dot(normal)`.
    pub fn through(p0: &[f64; 2], p1: &[f64; 2]) -> Self {
        let d = [p1[0] - p0[0], p1[1] - p0[1]];
        let normal = normalized2d(&[-d[1], d[0]]);
        Self { normal, offset: -dot2d(p0, &normal) }
    }

    /// `intersection(other)` (Hyperplane.h 181-198): the crossing of two lines; for nearly parallel ones
    /// (`isMuchSmallerThan(det, 1)`, |det| <= 1e-12) a point of this line.
    pub fn intersection(&self, other: &Hyperplane2d) -> [f64; 2] {
        let c = [self.normal[0], self.normal[1], self.offset];
        let o = [other.normal[0], other.normal[1], other.offset];
        let det = c[0].mul_add(o[1], -(c[1] * o[0])); // contracted
        if det.abs() <= 1e-12 {
            // special case where the two lines are approximately parallel.  Pick any point on the first line.
            if c[1].abs() > c[0].abs() {
                [c[1], -c[2] / c[1] - c[0]]
            } else {
                [-c[2] / c[0] - c[1], c[0]]
            }
        } else {
            let invdet = 1.0 / det;
            [invdet * c[1].mul_add(o[2], -(o[1] * c[2])), invdet * o[0].mul_add(c[2], -(c[0] * o[2]))]
        }
    }
}

/// `Hyperplane<float, 3>` (R1051; SLA/Hollowing.cpp 170 / 208-231): the normal and the offset.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hyperplane3f {
    /// `normal()`
    pub normal: [f32; 3],
    /// `offset()`
    pub offset: f32,
}

impl Hyperplane3f {
    /// `Hyperplane(const VectorType& n, const VectorType& e)`: `offset() = -n.dot(e)`, the negation folded into
    /// the dot's fma as for `double` ([`Hyperplane3d::new`]).
    pub fn new(n: &[f32; 3], e: &[f32; 3]) -> Self {
        Self { normal: *n, offset: (-n[2]).mul_add(e[2], -(n[0] * e[0] + n[1] * e[1])) }
    }

    /// `signedDistance(p)`: `normal().dot(p) + offset()`.
    pub fn signed_distance(&self, p: &[f32; 3]) -> f32 {
        crate::core::dot::dot3f(&self.normal, p) + self.offset
    }

    /// `projection(p)`: `p - signedDistance(p) * normal()` (a product then a difference per coefficient).
    pub fn projection(&self, p: &[f32; 3]) -> [f32; 3] {
        let s = self.signed_distance(p);
        std::array::from_fn(|k| p[k] - s * self.normal[k])
    }
}
