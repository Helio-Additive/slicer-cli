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

/// `VectorXf::Zero(n)` (Orient.cpp 193): n zeros.
pub fn vector_xf_zero(n: usize) -> Vec<f32> {
    vec![0.0; n]
}

/// `VectorXf::Ones(n)` (Orient.cpp 431): n ones.
pub fn vector_xf_ones(n: usize) -> Vec<f32> {
    vec![1.0; n]
}

/// `MatrixXf::Zero(rows, cols)` (Orient.cpp 195): a rows x cols matrix of zeros (column major).
pub fn matrix_xf_zero(rows: usize, cols: usize) -> Vec<f32> {
    vec![0.0; rows * cols]
}

/// `VectorXi::LinSpaced(size, low, high)` (CwiseNullaryOp.h, NullaryFunctors.h `linspaced_op` with the integer
/// `linspaced_op_impl`: low becomes high for a single step; then `low + i / divisor` when the range is shorter than
/// the size, else `low + i * multiplier`, integer arithmetic), as Orient.cpp 407 makes the indices of an argsort.
pub fn vector_xi_lin_spaced(size: usize, low: i32, high: i32) -> Vec<i32> {
    let num_steps = size as i32;
    let low = if num_steps == 1 { high } else { low }; // linspaced_op
    let multiplier = (high - low) / (if num_steps <= 1 { 1 } else { num_steps - 1 });
    let range = (high - low).wrapping_abs() + 1;
    let divisor = ((if high >= low { num_steps } else { -num_steps }) + (high - low)) / (if range == 0 { 1 } else { range });
    let use_divisor = num_steps > 1 && range < num_steps;
    (0..num_steps).map(|i| if use_divisor { low + i / divisor } else { low + i * multiplier }).collect()
}
