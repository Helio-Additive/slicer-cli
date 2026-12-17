//! Eigen/src/Core/StableNorm.h for `Vector3d`.
use crate::core::dot::squared_norm3;
use crate::core::math_functions::maxi;
use crate::scalar::V3;

/// `Vec3d::stableNorm()` (StableNorm.h `stable_norm_impl`, one block).
pub fn stable_norm3(v: &V3) -> f64 {
    let mut scale = 0.0_f64;
    let mut inv_scale = 1.0_f64;
    let mut ssq = 0.0_f64;
    let max_coeff = maxi(maxi(v[0].abs(), v[1].abs()), v[2].abs());
    if max_coeff > scale {
        let r = scale / max_coeff;
        ssq = ssq * (r * r);
        let tmp = 1.0 / max_coeff;
        if tmp > f64::MAX {
            inv_scale = f64::MAX;
            scale = 1.0 / inv_scale;
        } else if max_coeff > f64::MAX {
            inv_scale = 1.0;
            scale = max_coeff;
        } else {
            scale = max_coeff;
            inv_scale = tmp;
        }
    } else if max_coeff != max_coeff {
        scale = max_coeff;
    }
    if scale > 0.0 {
        let b = [v[0] * inv_scale, v[1] * inv_scale, v[2] * inv_scale];
        ssq += squared_norm3(&b);
    }
    scale * ssq.sqrt()
}
