//! Eigen/src/Core/CwiseNullaryOp.h: the unit vectors `MatrixBase::Unit(i)` / `UnitX()` / `UnitY()` / `UnitZ()` of a
//! fixed-size 3-vector of double (`Eigen::Vector3d::UnitZ()`, Model.cpp 4594; `Vec3d::UnitX/Y/Z()`, Geometry.cpp).

/// `Vector3d::Unit(i)`: zero except coefficient i, which is 1.
#[inline]
pub fn unit3(i: usize) -> [f64; 3] {
    std::array::from_fn(|k| if k == i { 1.0 } else { 0.0 })
}

/// `Vector3d::UnitX()`
#[inline]
pub fn unit_x() -> [f64; 3] {
    unit3(0)
}

/// `Vector3d::UnitY()`
#[inline]
pub fn unit_y() -> [f64; 3] {
    unit3(1)
}

/// `Vector3d::UnitZ()`
#[inline]
pub fn unit_z() -> [f64; 3] {
    unit3(2)
}
