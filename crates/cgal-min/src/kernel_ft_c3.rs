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
