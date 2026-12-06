//! Eigen/src/Core/Dot.h for `Vector3d`: `squaredNorm`, `norm`, `normalized`, and `dot` (InnerProduct.h).
use crate::scalar::V3;

/// `Vector3d::squaredNorm()` (`squared_norm_impl`: the redux of the squares, Redux.h LinearVectorizedTraversal: a
/// packet of the first two, `predux`, then the third added).
#[inline]
pub fn squared_norm3(v: &V3) -> f64 {
    (v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]
}

/// `Vector3d::norm()`.
#[inline]
pub fn norm3(v: &V3) -> f64 {
    squared_norm3(v).sqrt()
}

/// `Vector3d::normalized()`: `n / sqrt(z)` when `z > 0`, else a copy.
pub fn normalized3(v: &V3) -> V3 {
    let z = squared_norm3(v);
    if z > 0.0 {
        let s = z.sqrt();
        [v[0] / s, v[1] / s, v[2] / s]
    } else {
        *v
    }
}

/// `a.dot(b)` of two `Vector3d` (InnerProduct.h `inner_product_impl<Evaluator, true>`: a packet of the first two
/// products, `predux`, then `pmadd` of the third).
#[inline]
pub fn dot3(a: &V3, b: &V3) -> f64 {
    a[2].mul_add(b[2], a[0] * b[0] + a[1] * b[1])
}
