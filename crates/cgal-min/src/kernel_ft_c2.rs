//! CGAL/predicates/kernel_ftC2.h and predicates/sign_of_determinant.h (CGAL 5.4): the 2D
//! predicates the filtered kernel evaluates in its interval and exact stages, generic over the
//! number type as in CGAL.

use crate::r#enum::{Comparison_result, Orientation, Oriented_side, Sign};

/// The operations the predicates use of a number type `FT`/`RT`. `sign` and `compare` return
/// `None` where CGAL's `Uncertain<>` would be indeterminate (the interval stage); an exact type
/// always answers.
pub trait Nt: Clone {
    fn from_f64(a: f64) -> Self;
    fn add(&self, b: &Self) -> Self;
    fn sub(&self, b: &Self) -> Self;
    fn mul(&self, b: &Self) -> Self;
    fn sign(&self) -> Option<Sign>;
    fn compare(a: &Self, b: &Self) -> Option<Comparison_result>;
}

/// sign_of_determinant.h:28-34, `sign_of_determinant(a00, a01, a10, a11)`:
/// `compare(a00*a11, a10*a01)`.
pub fn sign_of_determinant_2<FT: Nt>(a00: &FT, a01: &FT, a10: &FT, a11: &FT) -> Option<Sign> {
    FT::compare(&a00.mul(a11), &a10.mul(a01))
}

/// kernel_ftC2.h:403-408, `orientationC2(px, py, qx, qy, rx, ry)`:
/// `sign_of_determinant(qx-px, qy-py, rx-px, ry-py)`.
pub fn orientation_c2<FT: Nt>(px: &FT, py: &FT, qx: &FT, qy: &FT, rx: &FT, ry: &FT) -> Option<Orientation> {
    sign_of_determinant_2(&qx.sub(px), &qy.sub(py), &rx.sub(px), &ry.sub(py))
}

/// kernel_ftC2.h:479-501, `side_of_oriented_circleC2(px, py, qx, qy, rx, ry, tx, ty)`
pub fn side_of_oriented_circle_c2<FT: Nt>(
    px: &FT,
    py: &FT,
    qx: &FT,
    qy: &FT,
    rx: &FT,
    ry: &FT,
    tx: &FT,
    ty: &FT,
) -> Option<Oriented_side> {
    // kernel_ftC2.h:489-494: translate so that p is the origin.
    let qpx = qx.sub(px);
    let qpy = qy.sub(py);
    let rpx = rx.sub(px);
    let rpy = ry.sub(py);
    let tpx = tx.sub(px);
    let tpy = ty.sub(py);
    // kernel_ftC2.h:499-500
    let a00 = qpx.mul(&tpy).sub(&qpy.mul(&tpx));
    let a01 = tpx.mul(&tx.sub(qx)).add(&tpy.mul(&ty.sub(qy)));
    let a10 = qpx.mul(&rpy).sub(&qpy.mul(&rpx));
    let a11 = rpx.mul(&rx.sub(qx)).add(&rpy.mul(&ry.sub(qy)));
    sign_of_determinant_2(&a00, &a01, &a10, &a11)
}
