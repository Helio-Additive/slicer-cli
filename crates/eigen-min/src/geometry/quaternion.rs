//! Eigen/src/Geometry/Quaternion.h (and the arm64 `quat_product` of Geometry/arch/Geometry_SIMD.h) for `double`.
use crate::core::dot::{dot3, normalized3};
use crate::core::math_functions::maxi;
use crate::core::redux::trace3;
use crate::geometry::ortho_methods::cross3;
use crate::scalar::{M3, V3};
use crate::svd::jacobi_svd::jacobi_svd_2x3_v_col2;

/// `Eigen::Quaterniond`, its coefficients in Eigen's order (x, y, z, w).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quaterniond {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub w: f64,
}

impl Quaterniond {
    pub fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
        Quaterniond { x, y, z, w }
    }

    pub fn identity() -> Self {
        Quaterniond { x: 0.0, y: 0.0, z: 0.0, w: 1.0 }
    }

    /// `Quaterniond(AngleAxisd(angle, axis))` (Quaternion.h `QuaternionBase::operator=(const
    /// AngleAxisType &)`): `w = cos(angle / 2)`, `vec = sin(angle / 2) * axis`.
    pub fn from_angle_axis(angle: f64, axis: &V3) -> Self {
        let ha = 0.5 * angle;
        let s = ha.sin();
        Quaterniond { w: ha.cos(), x: s * axis[0], y: s * axis[1], z: s * axis[2] }
    }

    /// `Quaterniond(const M3 &)` (Quaternion.h `quaternionbase_assign_impl<Other, 3, 3>`,
    /// Shoemake's algorithm).
    pub fn from_rotation_matrix(mat: &M3) -> Self {
        let mut q = [0.0_f64; 4]; // x y z w
        let mut t = trace3(mat);
        if t > 0.0 {
            t = (t + 1.0).sqrt();
            q[3] = 0.5 * t;
            t = 0.5 / t;
            q[0] = (mat[2][1] - mat[1][2]) * t;
            q[1] = (mat[0][2] - mat[2][0]) * t;
            q[2] = (mat[1][0] - mat[0][1]) * t;
        } else {
            let mut i = 0;
            if mat[1][1] > mat[0][0] {
                i = 1;
            }
            if mat[2][2] > mat[i][i] {
                i = 2;
            }
            let j = (i + 1) % 3;
            let k = (j + 1) % 3;
            t = (mat[i][i] - mat[j][j] - mat[k][k] + 1.0).sqrt();
            q[i] = 0.5 * t;
            t = 0.5 / t;
            q[3] = (mat[k][j] - mat[j][k]) * t;
            q[j] = (mat[j][i] + mat[i][j]) * t;
            q[k] = (mat[k][i] + mat[i][k]) * t;
        }
        Quaterniond { x: q[0], y: q[1], z: q[2], w: q[3] }
    }

    /// `a * b` (Geometry/arch/Geometry_SIMD.h `quat_product<Architecture::Target, ..., double>`,
    /// the arm64 / SSE specialization: packets, nothing fused).
    pub fn mul(&self, b: &Quaterniond) -> Quaterniond {
        let a = self;
        // t1 = ww*xy + yy*zw; t2 = zz*xy - xx*zw; res.xy = t1 +/- swap(t2)
        let t1_0 = a.w * b.x + a.y * b.z;
        let t1_1 = a.w * b.y + a.y * b.w;
        let t2_0 = a.z * b.x - a.x * b.z;
        let t2_1 = a.z * b.y - a.x * b.w;
        let x = t1_0 - t2_1;
        let y = t1_1 + t2_0;
        // t1 = ww*zw - yy*xy; t2 = zz*zw + xx*xy; res.zw = swap(swap(t1) +/- t2)
        let u1_0 = a.w * b.z - a.y * b.x;
        let u1_1 = a.w * b.w - a.y * b.y;
        let u2_0 = a.z * b.z + a.x * b.x;
        let u2_1 = a.z * b.w + a.x * b.y;
        let z = u1_0 + u2_1;
        let w = u1_1 - u2_0;
        Quaterniond { x, y, z, w }
    }

    /// `a * b` of Eigen 3.3.7 (Geometry/Quaternion.h 431-442: the generic `quat_product`, 3.3 has a packet one for SSE
    /// only), each coefficient one contracted expression.
    pub fn mul_3_3(&self, b: &Quaterniond) -> Quaterniond {
        let a = self;
        let w = (-a.z).mul_add(b.z, (-a.y).mul_add(b.y, a.w.mul_add(b.w, -(a.x * b.x))));
        let x = (-a.z).mul_add(b.y, a.y.mul_add(b.z, a.w.mul_add(b.x, a.x * b.w)));
        let y = (-a.x).mul_add(b.z, a.z.mul_add(b.x, a.w.mul_add(b.y, a.y * b.w)));
        let z = (-a.y).mul_add(b.x, a.x.mul_add(b.y, a.w.mul_add(b.z, a.z * b.w)));
        Quaterniond { x, y, z, w }
    }

    /// `toRotationMatrix()` (Quaternion.h).
    pub fn to_rotation_matrix(&self) -> M3 {
        let tx = 2.0 * self.x;
        let ty = 2.0 * self.y;
        let tz = 2.0 * self.z;
        let twx = tx * self.w;
        let twy = ty * self.w;
        let twz = tz * self.w;
        let txx = tx * self.x;
        let txy = ty * self.x;
        let txz = tz * self.x;
        let tyy = ty * self.y;
        let tyz = tz * self.y;
        let tzz = tz * self.z;
        let mut res = [[0.0_f64; 3]; 3];
        res[0][0] = 1.0 - (tyy + tzz);
        res[0][1] = txy - twz;
        res[0][2] = txz + twy;
        res[1][0] = txy + twz;
        res[1][1] = 1.0 - (txx + tzz);
        res[1][2] = tyz - twx;
        res[2][0] = txz - twy;
        res[2][1] = tyz + twx;
        res[2][2] = 1.0 - (txx + tyy);
        res
    }

    /// `coeffs().squaredNorm()` of the four coefficients (Redux.h LinearVectorizedTraversal:
    /// two packets added, then `predux`).
    pub fn squared_norm(&self) -> f64 {
        (self.x * self.x + self.z * self.z) + (self.y * self.y + self.w * self.w)
    }

    /// `normalize()` (Dot.h `MatrixBase::normalize`: divided by the norm when the squared norm
    /// is positive).
    pub fn normalize(&mut self) {
        let z = self.squared_norm();
        if z > 0.0 {
            let s = z.sqrt();
            self.x /= s;
            self.y /= s;
            self.z /= s;
            self.w /= s;
        }
    }

    /// `vec()`.
    pub fn vec(&self) -> V3 {
        [self.x, self.y, self.z]
    }

    /// `inverse()` (Quaternion.h): `conjugate().coeffs() / squaredNorm()` when the squared norm is positive, else zero.
    pub fn inverse(&self) -> Self {
        let n2 = self.squared_norm();
        if n2 > 0.0 {
            Quaterniond { x: -self.x / n2, y: -self.y / n2, z: -self.z / n2, w: self.w / n2 }
        } else {
            Quaterniond { x: 0.0, y: 0.0, z: 0.0, w: 0.0 }
        }
    }

    /// `operator*(const Vector3& v)` (`_transformVector`): `uv = vec().cross(v); uv += uv;
    /// v + w() * uv + vec().cross(uv)`, the expression templates unfused.
    pub fn mul_vec(&self, v: &V3) -> V3 {
        let q = self.vec();
        let mut uv = cross3(&q, v);
        uv = [uv[0] + uv[0], uv[1] + uv[1], uv[2] + uv[2]];
        let c = cross3(&q, &uv);
        std::array::from_fn(|k| (v[k] + self.w * uv[k]) + c[k])
    }

    /// `setFromTwoVectors(a, b)` (Quaternion.h 690-731). The branch of nearly opposite vectors
    /// takes the axis from a 2x3 JacobiSVD with a column-pivoting QR preconditioner
    /// ([`jacobi_svd_2x3_v_col2`]).
    pub fn set_from_two_vectors(a: &V3, b: &V3) -> Self {
        Self::set_from_two_vectors_with(a, b, dot3)
    }

    /// `setFromTwoVectors(a, b)` of Eigen 3.3.7: the same steps over its dot product, which fuses nothing.
    pub fn set_from_two_vectors_3_3(a: &V3, b: &V3) -> Self {
        Self::set_from_two_vectors_with(a, b, |p, q| (p[0] * q[0] + p[1] * q[1]) + p[2] * q[2])
    }

    fn set_from_two_vectors_with(a: &V3, b: &V3, dot: impl Fn(&V3, &V3) -> f64) -> Self {
        let v0 = normalized3(a);
        let v1 = normalized3(b);
        let mut c = dot(&v1, &v0);
        // if dot == -1, vectors are nearly opposites
        if c < -1.0 + 1e-12 {
            c = maxi(c, -1.0);
            let axis = jacobi_svd_2x3_v_col2(&v0, &v1);
            let w2 = (1.0 + c) * 0.5;
            let s = (1.0 - w2).sqrt();
            return Quaterniond { w: w2.sqrt(), x: axis[0] * s, y: axis[1] * s, z: axis[2] * s };
        }
        let axis = cross3(&v0, &v1);
        let s = ((1.0 + c) * 2.0).sqrt();
        let invs = 1.0 / s;
        Quaterniond { x: axis[0] * invs, y: axis[1] * invs, z: axis[2] * invs, w: s * 0.5 }
    }
}

/// `Eigen::Quaternionf`, its coefficients in Eigen's order (x, y, z, w) (R1051; SLA/Rotfinder.cpp 227 / 451,
/// SLA/Hollowing.cpp 154).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quaternionf {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

impl Quaternionf {
    /// `vec()`.
    pub fn vec(&self) -> [f32; 3] {
        [self.x, self.y, self.z]
    }

    /// `setFromTwoVectors(a, b)` / `FromTwoVectors(a, b)` (Quaternion.h 690-731) for `float`
    /// (`NumTraits<float>::dummy_precision()` is 1e-5f). The branch of nearly opposite vectors takes the axis
    /// from a 2x3 JacobiSVD ([`crate::svd::jacobi_svd::jacobi_svd_2x3_v_col2_f32`]).
    pub fn set_from_two_vectors(a: &[f32; 3], b: &[f32; 3]) -> Self {
        use crate::core::dot::{dot3f, normalized3f};
        let v0 = normalized3f(a);
        let v1 = normalized3f(b);
        let mut c = dot3f(&v1, &v0);
        // if dot == -1, vectors are nearly opposites
        if c < -1.0_f32 + 1e-5_f32 {
            c = if c < -1.0 { -1.0 } else { c }; // numext::maxi(c, Scalar(-1))
            let axis = crate::svd::jacobi_svd::jacobi_svd_2x3_v_col2_f32(&v0, &v1);
            let w2 = (1.0_f32 + c) * 0.5_f32;
            let s = (1.0_f32 - w2).sqrt();
            return Quaternionf { w: w2.sqrt(), x: axis[0] * s, y: axis[1] * s, z: axis[2] * s };
        }
        let axis = cross3(&v0, &v1);
        let s = ((1.0_f32 + c) * 2.0_f32).sqrt();
        let invs = 1.0_f32 / s;
        Quaternionf { x: axis[0] * invs, y: axis[1] * invs, z: axis[2] * invs, w: s * 0.5_f32 }
    }

    /// `operator*(const Vector3& v)` (`_transformVector`) for `float`: `uv = vec().cross(v); uv += uv;
    /// v + w() * uv + vec().cross(uv)`.
    pub fn mul_vec(&self, v: &[f32; 3]) -> [f32; 3] {
        let q = self.vec();
        let mut uv = cross3(&q, v);
        uv = [uv[0] + uv[0], uv[1] + uv[1], uv[2] + uv[2]];
        let c = cross3(&q, &uv);
        std::array::from_fn(|k| (v[k] + self.w * uv[k]) + c[k])
    }

    /// `toRotationMatrix()` (Quaternion.h) for `float`.
    pub fn to_rotation_matrix(&self) -> [[f32; 3]; 3] {
        let tx = 2.0_f32 * self.x;
        let ty = 2.0_f32 * self.y;
        let tz = 2.0_f32 * self.z;
        let twx = tx * self.w;
        let twy = ty * self.w;
        let twz = tz * self.w;
        let txx = tx * self.x;
        let txy = ty * self.x;
        let txz = tz * self.x;
        let tyy = ty * self.y;
        let tyz = tz * self.y;
        let tzz = tz * self.z;
        let mut res = [[0.0_f32; 3]; 3];
        res[0][0] = 1.0 - (tyy + tzz);
        res[0][1] = txy - twz;
        res[0][2] = txz + twy;
        res[1][0] = txy + twz;
        res[1][1] = 1.0 - (txx + tzz);
        res[1][2] = tyz - twx;
        res[2][0] = txz - twy;
        res[2][1] = tyz + twx;
        res[2][2] = 1.0 - (txx + tyy);
        res
    }
}

/// `Transform::rotate(Eigen::AngleAxisd(z, UnitZ) * Eigen::AngleAxisd(y, UnitY) *
/// Eigen::AngleAxisd(x, UnitX))`'s rotation: the quaternion product `(qz * qy) * qx`.
pub fn zyx_quaternion(rotation: &V3) -> Quaterniond {
    let qz = Quaterniond::from_angle_axis(rotation[2], &[0.0, 0.0, 1.0]);
    let qy = Quaterniond::from_angle_axis(rotation[1], &[0.0, 1.0, 0.0]);
    let qx = Quaterniond::from_angle_axis(rotation[0], &[1.0, 0.0, 0.0]);
    qz.mul(&qy).mul(&qx)
}

/// [`zyx_quaternion`] with the products of Eigen 3.3.7 ([`Quaterniond::mul_3_3`]).
pub fn zyx_quaternion_3_3(rotation: &V3) -> Quaterniond {
    let qz = Quaterniond::from_angle_axis(rotation[2], &[0.0, 0.0, 1.0]);
    let qy = Quaterniond::from_angle_axis(rotation[1], &[0.0, 1.0, 0.0]);
    let qx = Quaterniond::from_angle_axis(rotation[0], &[1.0, 0.0, 0.0]);
    qz.mul_3_3(&qy).mul_3_3(&qx)
}
