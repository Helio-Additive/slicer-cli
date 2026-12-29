//! Eigen/src/Geometry/EulerAngles.h.
use crate::core::math_functions::hypot;
use crate::scalar::{M3, V3};

/// `MatrixBase::eulerAngles(a0, a1, a2)` of a 3x3 matrix (Eigen/src/Geometry/EulerAngles.h).
pub fn euler_angles(m: &M3, a0: usize, a1: usize, a2: usize) -> V3 {
    euler_angles_with(m, a0, a1, a2, hypot)
}

/// [`euler_angles`] of Eigen 3.3.7 (EulerAngles.h 36-110): the length in it is `Vector2(a, b).norm()`, the root of the
/// sum of the two squares.
pub fn euler_angles_3_3(m: &M3, a0: usize, a1: usize, a2: usize) -> V3 {
    euler_angles_with(m, a0, a1, a2, |a, b| (a * a + b * b).sqrt())
}

fn euler_angles_with(m: &M3, a0: usize, a1: usize, a2: usize, hypot: impl Fn(f64, f64) -> f64) -> V3 {
    let pi = std::f64::consts::PI;
    let mut res = [0.0_f64; 3];
    let odd = if (a0 + 1) % 3 == a1 { 0 } else { 1 };
    let i = a0;
    let j = (a0 + 1 + odd) % 3;
    let k = (a0 + 2 - odd) % 3;
    let odd = odd != 0;
    if a0 == a2 {
        res[0] = m[j][i].atan2(m[k][i]);
        if (odd && res[0] < 0.0) || (!odd && res[0] > 0.0) {
            if res[0] > 0.0 {
                res[0] -= pi;
            } else {
                res[0] += pi;
            }
            let s2 = hypot(m[j][i], m[k][i]);
            res[1] = -s2.atan2(m[i][i]);
        } else {
            let s2 = hypot(m[j][i], m[k][i]);
            res[1] = s2.atan2(m[i][i]);
        }
        let s1 = res[0].sin();
        let c1 = res[0].cos();
        res[2] = c1.mul_add(m[j][k], -(s1 * m[k][k])).atan2(c1.mul_add(m[j][j], -(s1 * m[k][j])));
    } else {
        res[0] = m[j][k].atan2(m[k][k]);
        let c2 = hypot(m[i][i], m[i][j]);
        if (odd && res[0] < 0.0) || (!odd && res[0] > 0.0) {
            if res[0] > 0.0 {
                res[0] -= pi;
            } else {
                res[0] += pi;
            }
            res[1] = (-m[i][k]).atan2(-c2);
        } else {
            res[1] = (-m[i][k]).atan2(c2);
        }
        let s1 = res[0].sin();
        let c1 = res[0].cos();
        res[2] = s1.mul_add(m[k][i], -(c1 * m[j][i])).atan2(c1.mul_add(m[j][j], -(s1 * m[k][j])));
    }
    if !odd {
        for r in res.iter_mut() {
            *r = -*r;
        }
    }
    [res[0], res[1], res[2]]
}
