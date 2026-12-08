//! CGAL/predicates/kernel_ftC3.h, predicates/sign_of_determinant.h and determinant.h (CGAL 5.4):
//! the 3D predicates the filtered kernel evaluates in its interval and exact stages.

use crate::kernel_ft_c2::Nt;
use crate::r#enum::{Orientation, Sign};

/// determinant.h:37-52, the 3x3 `determinant(a00, ..., a22)`
pub fn determinant_3<RT: Nt>(a00: &RT, a01: &RT, a02: &RT, a10: &RT, a11: &RT, a12: &RT, a20: &RT, a21: &RT, a22: &RT) -> RT {
    // determinant.h:46-48
    let m01 = a00.mul(a11).sub(&a10.mul(a01));
    let m02 = a00.mul(a21).sub(&a20.mul(a01));
    let m12 = a10.mul(a21).sub(&a20.mul(a11));
    // determinant.h:50
    m01.mul(a22).sub(&m02.mul(a12)).add(&m12.mul(a02))
}

/// sign_of_determinant.h:36-46, the 3x3 `sign_of_determinant`: `sign(determinant(...))`.
pub fn sign_of_determinant_3<RT: Nt>(a00: &RT, a01: &RT, a02: &RT, a10: &RT, a11: &RT, a12: &RT, a20: &RT, a21: &RT, a22: &RT) -> Option<Sign> {
    determinant_3(a00, a01, a02, a10, a11, a12, a20, a21, a22).sign()
}

/// kernel_ftC3.h:113-124, `orientationC3(p, q, r, s)`:
/// `sign_of_determinant(qx-px, rx-px, sx-px, qy-py, ry-py, sy-py, qz-pz, rz-pz, sz-pz)`.
pub fn orientation_c3<FT: Nt>(p: [&FT; 3], q: [&FT; 3], r: [&FT; 3], s: [&FT; 3]) -> Option<Orientation> {
    sign_of_determinant_3(
        &q[0].sub(p[0]),
        &r[0].sub(p[0]),
        &s[0].sub(p[0]),
        &q[1].sub(p[1]),
        &r[1].sub(p[1]),
        &s[1].sub(p[1]),
        &q[2].sub(p[2]),
        &r[2].sub(p[2]),
        &s[2].sub(p[2]),
    )
}

/// determinant.h:55-77, the 4x4 `determinant(a00, ..., a33)`
#[allow(clippy::too_many_arguments)]
pub fn determinant_4<RT: Nt>(
    a00: &RT, a01: &RT, a02: &RT, a03: &RT,
    a10: &RT, a11: &RT, a12: &RT, a13: &RT,
    a20: &RT, a21: &RT, a22: &RT, a23: &RT,
    a30: &RT, a31: &RT, a32: &RT, a33: &RT,
) -> RT {
    // First compute the det2x2
    let m01 = a10.mul(a01).sub(&a00.mul(a11));
    let m02 = a20.mul(a01).sub(&a00.mul(a21));
    let m03 = a30.mul(a01).sub(&a00.mul(a31));
    let m12 = a20.mul(a11).sub(&a10.mul(a21));
    let m13 = a30.mul(a11).sub(&a10.mul(a31));
    let m23 = a30.mul(a21).sub(&a20.mul(a31));
    // Now compute the minors of rank 3
    let m012 = m12.mul(a02).sub(&m02.mul(a12)).add(&m01.mul(a22));
    let m013 = m13.mul(a02).sub(&m03.mul(a12)).add(&m01.mul(a32));
    let m023 = m23.mul(a02).sub(&m03.mul(a22)).add(&m02.mul(a32));
    let m123 = m23.mul(a12).sub(&m13.mul(a22)).add(&m12.mul(a32));
    // Now compute the minors of rank 4
    m123.mul(a03).sub(&m023.mul(a13)).add(&m013.mul(a23)).sub(&m012.mul(a33))
}

/// kernel_ftC3.h:333-363, `side_of_oriented_sphereC3(p, q, r, s, t)`: the sign of
/// `det(P, R, Q, S)` of the lifted points (Q and R swapped)
pub fn side_of_oriented_sphere_c3<FT: Nt>(p: [&FT; 3], q: [&FT; 3], r: [&FT; 3], s: [&FT; 3], t: [&FT; 3]) -> Option<Sign> {
    let sq = |a: &FT| a.mul(a);
    let ptx = p[0].sub(t[0]);
    let pty = p[1].sub(t[1]);
    let ptz = p[2].sub(t[2]);
    let pt2 = sq(&ptx).add(&sq(&pty)).add(&sq(&ptz));
    let qtx = q[0].sub(t[0]);
    let qty = q[1].sub(t[1]);
    let qtz = q[2].sub(t[2]);
    let qt2 = sq(&qtx).add(&sq(&qty)).add(&sq(&qtz));
    let rtx = r[0].sub(t[0]);
    let rty = r[1].sub(t[1]);
    let rtz = r[2].sub(t[2]);
    let rt2 = sq(&rtx).add(&sq(&rty)).add(&sq(&rtz));
    let stx = s[0].sub(t[0]);
    let sty = s[1].sub(t[1]);
    let stz = s[2].sub(t[2]);
    let st2 = sq(&stx).add(&sq(&sty)).add(&sq(&stz));
    determinant_4(&ptx, &pty, &ptz, &pt2, &rtx, &rty, &rtz, &rt2, &qtx, &qty, &qtz, &qt2, &stx, &sty, &stz, &st2).sign()
}

/// kernel_ftC3.h:214-251, `coplanar_side_of_bounded_circleC3(p, q, r, t)`:
/// `side_of_bounded_sphere(p, q, r, t + v, t)` with `v = pq ^ pr`
pub fn coplanar_side_of_bounded_circle_c3<FT: Nt>(p: [&FT; 3], q: [&FT; 3], r: [&FT; 3], t: [&FT; 3]) -> Option<Sign> {
    let sq = |a: &FT| a.mul(a);
    let ptx = p[0].sub(t[0]);
    let pty = p[1].sub(t[1]);
    let ptz = p[2].sub(t[2]);
    let pt2 = sq(&ptx).add(&sq(&pty)).add(&sq(&ptz));
    let qtx = q[0].sub(t[0]);
    let qty = q[1].sub(t[1]);
    let qtz = q[2].sub(t[2]);
    let qt2 = sq(&qtx).add(&sq(&qty)).add(&sq(&qtz));
    let rtx = r[0].sub(t[0]);
    let rty = r[1].sub(t[1]);
    let rtz = r[2].sub(t[2]);
    let rt2 = sq(&rtx).add(&sq(&rty)).add(&sq(&rtz));
    let pqx = q[0].sub(p[0]);
    let pqy = q[1].sub(p[1]);
    let pqz = q[2].sub(p[2]);
    let prx = r[0].sub(p[0]);
    let pry = r[1].sub(p[1]);
    let prz = r[2].sub(p[2]);
    let vx = pqy.mul(&prz).sub(&pqz.mul(&pry));
    let vy = pqz.mul(&prx).sub(&pqx.mul(&prz));
    let vz = pqx.mul(&pry).sub(&pqy.mul(&prx));
    let v2 = sq(&vx).add(&sq(&vy)).add(&sq(&vz));
    determinant_4(&ptx, &pty, &ptz, &pt2, &rtx, &rty, &rtz, &rt2, &qtx, &qty, &qtz, &qt2, &vx, &vy, &vz, &v2).sign()
}
