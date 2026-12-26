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

// ------------------------------------------------------------------------------------------------------------------
// `float` (R1040), measured on the pin's build (the disassembly of noinline Eigen calls compiled with the engine's
// flags): Vector3f reductions take a two-lane half packet for x, y (`fmul.2s` + `faddp`) and the third coordinate
// alone; Vector2f is the half packet only (squaredNorm then adds +0.0).
// ------------------------------------------------------------------------------------------------------------------

/// `Vector3f::dot` (InnerProduct.h over Packet2f): `fma(a2, b2, a0 * b0 + a1 * b1)`.
#[inline]
pub fn dot3f(a: &[f32; 3], b: &[f32; 3]) -> f32 {
    a[2].mul_add(b[2], a[0] * b[0] + a[1] * b[1])
}

/// `Vector3f::squaredNorm()`: `(x * x + y * y) + z * z`, nothing fused.
#[inline]
pub fn squared_norm3f(v: &[f32; 3]) -> f32 {
    (v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]
}

/// `Vector3f::norm()`.
#[inline]
pub fn norm3f(v: &[f32; 3]) -> f32 {
    squared_norm3f(v).sqrt()
}

/// `Vector3f::normalized()`: `v / sqrt(z)` when `z > 0`, else a copy.
pub fn normalized3f(v: &[f32; 3]) -> [f32; 3] {
    let z = squared_norm3f(v);
    if z > 0.0 {
        let s = z.sqrt();
        [v[0] / s, v[1] / s, v[2] / s]
    } else {
        *v
    }
}

/// `Vector2f::dot`: `a0 * b0 + a1 * b1` (the half packet's `faddp`).
#[inline]
pub fn dot2f(a: &[f32; 2], b: &[f32; 2]) -> f32 {
    a[0] * b[0] + a[1] * b[1]
}

/// `Vector2f::squaredNorm()`: `(x * x + y * y) + 0.0`.
#[inline]
pub fn squared_norm2f(v: &[f32; 2]) -> f32 {
    (v[0] * v[0] + v[1] * v[1]) + 0.0
}

/// `Vector2f::norm()`.
#[inline]
pub fn norm2f(v: &[f32; 2]) -> f32 {
    squared_norm2f(v).sqrt()
}
