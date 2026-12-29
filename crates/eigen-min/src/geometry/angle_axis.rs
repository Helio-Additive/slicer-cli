//! Eigen/src/Geometry/AngleAxis.h for `double`.
use crate::core::dot::norm3;
use crate::core::stable_norm::stable_norm3;
use crate::geometry::quaternion::Quaterniond;
use crate::scalar::{M3, V3};

/// `Eigen::AngleAxisd`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AngleAxisd {
    pub angle: f64,
    pub axis: V3,
}

impl AngleAxisd {
    pub fn new(angle: f64, axis: V3) -> Self {
        AngleAxisd { angle, axis }
    }

    /// `AngleAxis::operator=(const QuaternionBase &)` (AngleAxis.h 178-193).
    pub fn from_quaternion(q: &Quaterniond) -> Self {
        let v = q.vec();
        let mut n = norm3(&v);
        if n < f64::EPSILON {
            n = stable_norm3(&v);
        }
        if n != 0.0 {
            let angle = 2.0 * n.atan2(q.w.abs());
            if q.w < 0.0 {
                n = -n;
            }
            AngleAxisd { angle, axis: [v[0] / n, v[1] / n, v[2] / n] }
        } else {
            AngleAxisd { angle: 0.0, axis: [1.0, 0.0, 0.0] }
        }
    }

    /// `AngleAxisd(const M3 &)` (AngleAxis.h 199-203: through the quaternion).
    pub fn from_rotation_matrix(m: &M3) -> Self {
        Self::from_quaternion(&Quaterniond::from_rotation_matrix(m))
    }

    /// `toRotationMatrix()` (AngleAxis.h 213-240; the diagonal `cos1_axis.cwiseProduct(axis) +
    /// c` vector operations, unfused).
    pub fn to_rotation_matrix(&self) -> M3 {
        let axis = &self.axis;
        let sa = self.angle.sin();
        let sin_axis = [sa * axis[0], sa * axis[1], sa * axis[2]];
        let c = self.angle.cos();
        let c1 = 1.0 - c;
        let cos1_axis = [c1 * axis[0], c1 * axis[1], c1 * axis[2]];
        let mut res = [[0.0_f64; 3]; 3];
        let mut tmp = cos1_axis[0] * axis[1];
        res[0][1] = tmp - sin_axis[2];
        res[1][0] = tmp + sin_axis[2];
        tmp = cos1_axis[0] * axis[2];
        res[0][2] = tmp + sin_axis[1];
        res[2][0] = tmp - sin_axis[1];
        tmp = cos1_axis[1] * axis[2];
        res[1][2] = tmp - sin_axis[0];
        res[2][1] = tmp + sin_axis[0];
        res[0][0] = cos1_axis[0] * axis[0] + c;
        res[1][1] = cos1_axis[1] * axis[1] + c;
        res[2][2] = cos1_axis[2] * axis[2] + c;
        res
    }
}

/// `Eigen::AngleAxisf` (R1051; SLA/Rotfinder.cpp 184-185).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AngleAxisf {
    pub angle: f32,
    pub axis: [f32; 3],
}

impl AngleAxisf {
    pub fn new(angle: f32, axis: [f32; 3]) -> Self {
        AngleAxisf { angle, axis }
    }

    /// `toRotationMatrix()` (AngleAxis.h 213-240) for `float`, with the sine and cosine of the angle given (the
    /// pin's build takes both from one call, see the caller).
    pub fn to_rotation_matrix_sin_cos(&self, sa: f32, c: f32) -> [[f32; 3]; 3] {
        let axis = &self.axis;
        let sin_axis = [sa * axis[0], sa * axis[1], sa * axis[2]];
        let c1 = 1.0_f32 - c;
        let cos1_axis = [c1 * axis[0], c1 * axis[1], c1 * axis[2]];
        let mut res = [[0.0_f32; 3]; 3];
        let mut tmp = cos1_axis[0] * axis[1];
        res[0][1] = tmp - sin_axis[2];
        res[1][0] = tmp + sin_axis[2];
        tmp = cos1_axis[0] * axis[2];
        res[0][2] = tmp + sin_axis[1];
        res[2][0] = tmp - sin_axis[1];
        tmp = cos1_axis[1] * axis[2];
        res[1][2] = tmp - sin_axis[0];
        res[2][1] = tmp + sin_axis[0];
        res[0][0] = cos1_axis[0] * axis[0] + c;
        res[1][1] = cos1_axis[1] * axis[1] + c;
        res[2][2] = cos1_axis[2] * axis[2] + c;
        res
    }

    /// `toRotationMatrix()` with `sinf` / `cosf` of the angle.
    pub fn to_rotation_matrix(&self) -> [[f32; 3]; 3] {
        self.to_rotation_matrix_sin_cos(self.angle.sin(), self.angle.cos())
    }
}
