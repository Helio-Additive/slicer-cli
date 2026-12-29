//! Eigen/src/Jacobi/Jacobi.h for `double` and 3x3 matrices.
use crate::scalar::M3;

/// The scalar loop of Jacobi.h `apply_rotation_in_the_plane_selector` (the rows and columns of a
/// 3x3 or 2x2 matrix are not packet aligned): `x = c * x + s * y`, `y = -s * x + c * y`, each
/// fused; nothing when `c == 1 && s == 0`.
#[inline]
pub fn rotate_pair(x: &mut f64, y: &mut f64, c: f64, s: f64) {
    let (xi, yi) = (*x, *y);
    *x = c.mul_add(xi, s * yi);
    *y = (-s).mul_add(xi, c * yi);
}

/// `JacobiRotation<double>`.
#[derive(Debug, Clone, Copy)]
pub struct JacobiRotation {
    pub c: f64,
    pub s: f64,
}

impl JacobiRotation {
    pub fn transpose(&self) -> Self {
        JacobiRotation { c: self.c, s: -self.s }
    }
    /// Jacobi.h `operator*`: `(c * o.c - s * o.s, c * o.s + s * o.c)`, each fused.
    pub fn mul(&self, o: &JacobiRotation) -> Self {
        JacobiRotation { c: self.c.mul_add(o.c, -(self.s * o.s)), s: self.c.mul_add(o.s, self.s * o.c) }
    }
    pub fn is_identity(&self) -> bool {
        self.c == 1.0 && self.s == 0.0
    }
    /// Jacobi.h `makeJacobi(x, y, z)`.
    pub fn make_jacobi(x: f64, y: f64, z: f64) -> Self {
        let deno = 2.0 * y.abs();
        if deno < f64::MIN_POSITIVE {
            return JacobiRotation { c: 1.0, s: 0.0 };
        }
        let tau = (x - z) / deno;
        let w = (tau * tau + 1.0).sqrt();
        let t = if tau > 0.0 { 1.0 / (tau + w) } else { 1.0 / (tau - w) };
        let sign_t = if t > 0.0 { 1.0 } else { -1.0 };
        let n = 1.0 / (t * t + 1.0).sqrt();
        JacobiRotation { c: n, s: -sign_t * (y / y.abs()) * t.abs() * n }
    }
}

/// `applyOnTheLeft(p, q, j)` of a 3x3 matrix: rows p and q.
pub fn apply_on_the_left3(m: &mut M3, p: usize, q: usize, j: &JacobiRotation) {
    if j.is_identity() {
        return;
    }
    for i in 0..3 {
        let (mut x, mut y) = (m[p][i], m[q][i]);
        rotate_pair(&mut x, &mut y, j.c, j.s);
        m[p][i] = x;
        m[q][i] = y;
    }
}

/// `applyOnTheRight(p, q, j)` of a 3x3 matrix: columns p and q with `j.transpose()`.
pub fn apply_on_the_right3(m: &mut M3, p: usize, q: usize, j: &JacobiRotation) {
    let jt = j.transpose();
    if jt.is_identity() {
        return;
    }
    for i in 0..3 {
        let (mut x, mut y) = (m[i][p], m[i][q]);
        rotate_pair(&mut x, &mut y, jt.c, jt.s);
        m[i][p] = x;
        m[i][q] = y;
    }
}
