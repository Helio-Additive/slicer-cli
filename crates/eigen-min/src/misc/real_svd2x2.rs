//! Eigen/src/misc/RealSvd2x2.h for `double`.
use crate::jacobi::jacobi::{rotate_pair, JacobiRotation};
use crate::scalar::M3;

/// misc/RealSvd2x2.h `real_2x2_jacobi_svd` of the block (p, q) of `m`: `(j_left, j_right)`.
pub fn real_2x2_jacobi_svd(m: &M3, p: usize, q: usize) -> (JacobiRotation, JacobiRotation) {
    let mut m2 = [[m[p][p], m[p][q]], [m[q][p], m[q][q]]];
    let t = m2[0][0] + m2[1][1];
    let d = m2[1][0] - m2[0][1];
    let rot1 = if d.abs() < f64::MIN_POSITIVE {
        JacobiRotation { c: 1.0, s: 0.0 }
    } else {
        let u = t / d;
        let tmp = (1.0 + u * u).sqrt();
        JacobiRotation { c: u / tmp, s: 1.0 / tmp }
    };
    // m.applyOnTheLeft(0, 1, rot1)
    if !rot1.is_identity() {
        for i in 0..2 {
            let (mut x, mut y) = (m2[0][i], m2[1][i]);
            rotate_pair(&mut x, &mut y, rot1.c, rot1.s);
            m2[0][i] = x;
            m2[1][i] = y;
        }
    }
    let j_right = JacobiRotation::make_jacobi(m2[0][0], m2[0][1], m2[1][1]);
    let j_left = rot1.mul(&j_right.transpose());
    (j_left, j_right)
}
