//! Eigen/src/Core/MathFunctions.h and MathFunctionsImpl.h: the scalar helpers the kernels use.

/// `numext::maxi(a, b)` = `std::max(a, b)`: `(a < b) ? b : a`.
#[inline]
pub fn maxi(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// `numext::mini(a, b)` = `std::min(a, b)`: `(b < a) ? b : a`.
#[inline]
pub fn mini(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// `numext::hypot` (MathFunctionsImpl.h `positive_real_hypot`): `p * sqrt(1 + qp * qp)` with the sum fused.
pub fn hypot(x: f64, y: f64) -> f64 {
    let (x, y) = (x.abs(), y.abs());
    if x.is_infinite() || y.is_infinite() {
        return f64::INFINITY;
    }
    if x.is_nan() || y.is_nan() {
        return f64::NAN;
    }
    let p = maxi(x, y);
    if p == 0.0 {
        return 0.0;
    }
    let qp = mini(y, x) / p;
    p * qp.mul_add(qp, 1.0).sqrt()
}
