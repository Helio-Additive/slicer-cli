//! Eigen/src/Core/Matrix.h: the typedefs `Matrix3d` and `MatrixXd` as libslic3r uses them in Geometry.cpp's
//! `Transformation::volume_to_bed_transformation` (Geometry.cpp 645-674), with the product of a `MatrixXd` by a
//! fixed-size 3x3 and the column inner products read from it.
//!
//! `MatrixXd * Matrix3d-expression` (n x 3 times 3 x 3): GeneralProduct.h's product_type<Large, Small, Small> is
//! CoeffBasedProductMode, whose evaluator (ProductEvaluators.h, the default `product_evaluator`) evaluates the
//! product into a temporary `MatrixXd` as soon as it is read (`qs.col(i)` of the `auto` expression):
//! generic_product_impl<..., CoeffBasedProductMode>::evalTo, `call_restricted_packet_assignment_no_alias(dst,
//! lhs.lazyProduct(rhs))`, a SliceVectorizedTraversal over the columns (AssignEvaluator.h): per column the
//! coefficients before `alignedStart` and from `alignedEnd` on are read alone, the others in packets of two rows.
//! The destination's first column is aligned (`alignedStart` 0); each next column moves it by `alignedStep =
//! (2 - rows % 2) & 1`. A packet row is `pmul` then two `pmadd`, `fma(a2, x2, fma(a1, x1, a0 * x0))`
//! (`packet_dot3`); a coefficient read alone is `lhs.row(row).transpose().cwiseProduct(rhs.col(col)).sum()`, a
//! redux the left side's dynamic row does not unroll: `(e0 + e1) + e2` ([`coeff_dot3_seq`]).
use super::inner_product::dot_f64;
use super::product_evaluators::packet_dot3;

/// `Eigen::Matrix3d` (`m[row][column]`).
pub type Matrix3d = [[f64; 3]; 3];

/// `Eigen::MatrixXd`: a dynamic-size matrix of doubles, column major (DenseStorage<double, Dynamic, Dynamic,
/// Dynamic>).
#[derive(Clone, Debug, PartialEq)]
pub struct MatrixXd {
    m_rows: usize,
    m_cols: usize,
    m_data: Vec<f64>,
}

impl MatrixXd {
    /// `MatrixXd(rows, cols)`. Eigen leaves the coefficients uninitialized; they are zero here (libslic3r writes
    /// every coefficient before it reads one).
    pub fn new(rows: usize, cols: usize) -> Self {
        Self { m_rows: rows, m_cols: cols, m_data: vec![0.0; rows * cols] }
    }

    /// `rows()`.
    pub fn rows(&self) -> usize {
        self.m_rows
    }

    /// `cols()`.
    pub fn cols(&self) -> usize {
        self.m_cols
    }

    /// `coeff(row, col)` / `operator()(row, col)`.
    pub fn coeff(&self, row: usize, col: usize) -> f64 {
        self.m_data[col * self.m_rows + row]
    }

    /// `operator()(row, col) = value`.
    pub fn set(&mut self, row: usize, col: usize, value: f64) {
        self.m_data[col * self.m_rows + row] = value;
    }

    /// `col(col)`: a contiguous column.
    pub fn col(&self, col: usize) -> &[f64] {
        &self.m_data[col * self.m_rows..(col + 1) * self.m_rows]
    }

    /// `*this * rhs` with a fixed-size 3x3 `rhs`, evaluated as the product's evaluator evaluates it (see the
    /// module): a `rows() x 3` matrix. Only the coefficient-based product is ported: `cols() == 3` and
    /// `rows() + 3 + 3 < 20` (EIGEN_GEMM_TO_COEFFBASED_THRESHOLD, below which GeneralMatrixMatrix.h does not run
    /// GEMM).
    pub fn product3(&self, rhs: &Matrix3d) -> MatrixXd {
        assert_eq!(self.m_cols, 3, "MatrixXd::product3: the left side has 3 columns");
        assert!(self.m_rows + 6 < 20, "MatrixXd::product3: the GEMM path (rows + 6 >= 20) is not ported");
        let n = self.m_rows;
        let mut dst = MatrixXd::new(n, 3);
        // AssignEvaluator.h dense_assignment_loop<Kernel, SliceVectorizedTraversal, NoUnrolling>
        const PACKET_SIZE: usize = 2;
        let aligned_step = (PACKET_SIZE - n % PACKET_SIZE) & (PACKET_SIZE - 1);
        let mut aligned_start = 0usize;
        for col in 0..3 {
            let aligned_end = aligned_start + ((n - aligned_start) & !(PACKET_SIZE - 1));
            for row in 0..n {
                let (a0, a1, a2) = (self.coeff(row, 0), self.coeff(row, 1), self.coeff(row, 2));
                let (x0, x1, x2) = (rhs[0][col], rhs[1][col], rhs[2][col]);
                let v = if row >= aligned_start && row < aligned_end {
                    packet_dot3(a0, a1, a2, x0, x1, x2)
                } else {
                    coeff_dot3_seq(a0, a1, a2, x0, x1, x2)
                };
                dst.set(row, col, v);
            }
            aligned_start = ((aligned_start + aligned_step) % PACKET_SIZE).min(n);
        }
        dst
    }

    /// `col(col).dot(other.col(other_col))` of two contiguous columns of the same length (InnerProduct.h,
    /// [`dot_f64`]), as Geometry.cpp 674 writes `pts.col(i).dot(qs.col(i))`.
    pub fn col_dot(&self, col: usize, other: &MatrixXd, other_col: usize) -> f64 {
        dot_f64(self.col(col), other.col(other_col))
    }
}

/// A coefficient of the product read alone when the left side is a `MatrixXd` (ProductEvaluators.h `coeff`):
/// `lhs.row(row).transpose().cwiseProduct(rhs.col(col)).sum()` with the dynamic row not unrolled (Redux.h
/// `redux_impl<Func, Evaluator, DefaultTraversal, NoUnrolling>`), `(e0 + e1) + e2`, unfused.
#[inline]
pub fn coeff_dot3_seq(a0: f64, a1: f64, a2: f64, x0: f64, x1: f64, x2: f64) -> f64 {
    (a0 * x0 + a1 * x1) + a2 * x2
}

/// The scalar types of the dynamic objects below (`float`, `double`, `int`) with the reductions Eigen 5.0.1
/// compiles for each on arm64 NEON: `Packet4f`, `Packet2d`, `Packet4i`.
pub trait Scalar: Copy + Default + PartialOrd + std::fmt::Debug {
    /// The lanes of the type's full packet (`packet_traits<Scalar>::size`).
    const PACKET_SIZE: usize;
    /// `Scalar(1)`.
    fn one() -> Self;
    /// `DenseBase::sum()` (Redux.h, `scalar_sum_op`): 0 for an empty object.
    fn redux_sum(size: usize, coeff: impl Fn(usize) -> Self) -> Self;
    /// `DenseBase::minCoeff()` (Redux.h, `scalar_min_op<PropagateFast>`).
    fn redux_min(size: usize, coeff: impl Fn(usize) -> Self) -> Self;
    /// `DenseBase::maxCoeff()` (Redux.h, `scalar_max_op<PropagateFast>`).
    fn redux_max(size: usize, coeff: impl Fn(usize) -> Self) -> Self;
    /// `pmin` of one lane (`scalar_min_op::packetOp`).
    fn pmin(a: Self, b: Self) -> Self;
    /// `scalar_product_op`.
    fn mul(self, other: Self) -> Self;
    /// `scalar_abs_op` (`numext::abs`).
    fn abs(self) -> Self;
}

impl Scalar for f32 {
    const PACKET_SIZE: usize = 4;
    fn one() -> Self {
        1.0
    }
    fn redux_sum(size: usize, coeff: impl Fn(usize) -> Self) -> Self {
        super::redux::redux_sum(size, coeff)
    }
    fn redux_min(size: usize, coeff: impl Fn(usize) -> Self) -> Self {
        use super::arch::neon::packet_math::{mini, pmin_lane};
        super::redux::redux_packet::<f32, 4>(size, coeff, pmin_lane, mini)
    }
    fn redux_max(size: usize, coeff: impl Fn(usize) -> Self) -> Self {
        use super::arch::neon::packet_math::{maxi, pmax_lane};
        super::redux::redux_packet::<f32, 4>(size, coeff, pmax_lane, maxi)
    }
    fn pmin(a: Self, b: Self) -> Self {
        super::arch::neon::packet_math::pmin_lane(a, b)
    }
    fn mul(self, other: Self) -> Self {
        self * other
    }
    fn abs(self) -> Self {
        f32::abs(self)
    }
}

impl Scalar for f64 {
    const PACKET_SIZE: usize = 2;
    fn one() -> Self {
        1.0
    }
    fn redux_sum(size: usize, coeff: impl Fn(usize) -> Self) -> Self {
        super::redux::redux_sum_f64(size, coeff)
    }
    fn redux_min(size: usize, coeff: impl Fn(usize) -> Self) -> Self {
        use super::arch::neon::packet_math::{mini, pmin_lane};
        super::redux::redux_packet::<f64, 2>(size, coeff, pmin_lane, mini)
    }
    fn redux_max(size: usize, coeff: impl Fn(usize) -> Self) -> Self {
        use super::arch::neon::packet_math::{maxi, pmax_lane};
        super::redux::redux_packet::<f64, 2>(size, coeff, pmax_lane, maxi)
    }
    fn pmin(a: Self, b: Self) -> Self {
        super::arch::neon::packet_math::pmin_lane(a, b)
    }
    fn mul(self, other: Self) -> Self {
        self * other
    }
    fn abs(self) -> Self {
        f64::abs(self)
    }
}

impl Scalar for i32 {
    const PACKET_SIZE: usize = 4;
    fn one() -> Self {
        1
    }
    // `Packet4i`: `vaddq_s32`, `vminq_s32`, `vmaxq_s32` are exact, so the order of the reduction does not show
    // (an overflowing sum is undefined in C++; it wraps here as the NEON adds wrap).
    fn redux_sum(size: usize, coeff: impl Fn(usize) -> Self) -> Self {
        (0..size).fold(0i32, |r, i| r.wrapping_add(coeff(i)))
    }
    fn redux_min(size: usize, coeff: impl Fn(usize) -> Self) -> Self {
        use super::arch::neon::packet_math::mini;
        super::redux::redux_packet::<i32, 4>(size, coeff, mini, mini)
    }
    fn redux_max(size: usize, coeff: impl Fn(usize) -> Self) -> Self {
        use super::arch::neon::packet_math::maxi;
        super::redux::redux_packet::<i32, 4>(size, coeff, maxi, maxi)
    }
    fn pmin(a: Self, b: Self) -> Self {
        super::arch::neon::packet_math::mini(a, b)
    }
    fn mul(self, other: Self) -> Self {
        self.wrapping_mul(other)
    }
    fn abs(self) -> Self {
        self.wrapping_abs()
    }
}

/// `Eigen::MatrixX<Scalar>` (Matrix.h's alias template of `Matrix<Scalar, Dynamic, Dynamic>`): a dynamic-size
/// matrix, column major (DenseStorage<Scalar, Dynamic, Dynamic, Dynamic>).
#[derive(Clone, Debug, PartialEq)]
pub struct MatrixX<S> {
    m_rows: usize,
    m_cols: usize,
    m_data: Vec<S>,
}

/// `Eigen::VectorX<Scalar>` (`Matrix<Scalar, Dynamic, 1>`): a dynamic-size column vector.
#[derive(Clone, Debug, PartialEq)]
pub struct VectorX<S> {
    m_data: Vec<S>,
}

/// `Eigen::MatrixXf`.
pub type MatrixXf = MatrixX<f32>;
/// `Eigen::MatrixXi`.
pub type MatrixXi = MatrixX<i32>;
/// `Eigen::VectorXf`.
pub type VectorXf = VectorX<f32>;
/// `Eigen::VectorXi`.
pub type VectorXi = VectorX<i32>;
/// `Eigen::VectorXd`.
pub type VectorXd = VectorX<f64>;

// The members both dynamic objects share (DenseBase / MatrixBase over a plain object's linear storage).
macro_rules! dense_members {
    ($name:ident) => {
        impl<S: Scalar> $name<S> {
            /// `size()`: `rows() * cols()`.
            pub fn size(&self) -> usize {
                self.m_data.len()
            }

            /// `data()`: the coefficients in storage order (column major).
            pub fn data(&self) -> &[S] {
                &self.m_data
            }

            /// `sum()` (Redux.h): the linear vectorized redux of the type's packet; 0 when empty.
            pub fn sum(&self) -> S {
                S::redux_sum(self.m_data.len(), |i| self.m_data[i])
            }

            /// `minCoeff()` (Redux.h, `scalar_min_op`): `pmin` in the packets, `numext::mini` in the tail.
            pub fn min_coeff(&self) -> S {
                S::redux_min(self.m_data.len(), |i| self.m_data[i])
            }

            /// `maxCoeff()` (Redux.h, `scalar_max_op`): `pmax` in the packets, `numext::maxi` in the tail.
            pub fn max_coeff(&self) -> S {
                S::redux_max(self.m_data.len(), |i| self.m_data[i])
            }

            /// `cwiseProduct(other)` evaluated into a plain object (one rounding per coefficient).
            pub fn cwise_product(&self, other: &Self) -> Self {
                assert_eq!(self.m_data.len(), other.m_data.len(), "cwiseProduct: the sizes differ");
                let mut out = self.clone();
                for (o, b) in out.m_data.iter_mut().zip(other.m_data.iter()) {
                    *o = o.mul(*b);
                }
                out
            }

            /// `cwiseAbs()` evaluated into a plain object.
            pub fn cwise_abs(&self) -> Self {
                let mut out = self.clone();
                for o in out.m_data.iter_mut() {
                    *o = o.abs();
                }
                out
            }

            /// `cwiseMin(scalar)` assigned to a plain object (AssignEvaluator.h, LinearVectorizedTraversal with
            /// the destination aligned): the whole packets take `pmin(coeff, scalar)`, the coefficients after the
            /// last whole packet `numext::mini(coeff, scalar)`; the two differ on the zeros and on a NaN.
            pub fn cwise_min(&self, scalar: S) -> Self {
                let size = self.m_data.len();
                let aligned_end = (size / S::PACKET_SIZE) * S::PACKET_SIZE;
                let mut out = self.clone();
                for (i, o) in out.m_data.iter_mut().enumerate() {
                    *o = if i < aligned_end {
                        S::pmin(*o, scalar)
                    } else {
                        super::arch::neon::packet_math::mini(*o, scalar)
                    };
                }
                out
            }
        }
    };
}
dense_members!(MatrixX);
dense_members!(VectorX);

impl<S: Scalar> MatrixX<S> {
    /// `MatrixX<Scalar>::Zero(rows, cols)` (CwiseNullaryOp.h).
    pub fn zero(rows: usize, cols: usize) -> Self {
        Self { m_rows: rows, m_cols: cols, m_data: vec![S::default(); rows * cols] }
    }

    /// `MatrixX<Scalar>::Ones(rows, cols)`.
    pub fn ones(rows: usize, cols: usize) -> Self {
        Self { m_rows: rows, m_cols: cols, m_data: vec![S::one(); rows * cols] }
    }

    /// `rows()`.
    pub fn rows(&self) -> usize {
        self.m_rows
    }

    /// `cols()`.
    pub fn cols(&self) -> usize {
        self.m_cols
    }

    /// `coeff(row, col)` / `operator()(row, col)`.
    pub fn coeff(&self, row: usize, col: usize) -> S {
        self.m_data[col * self.m_rows + row]
    }

    /// `operator()(row, col) = value`.
    pub fn set(&mut self, row: usize, col: usize, value: S) {
        self.m_data[col * self.m_rows + row] = value;
    }

    /// `row(row)` read into a plain row.
    pub fn row(&self, row: usize) -> Vec<S> {
        (0..self.m_cols).map(|col| self.coeff(row, col)).collect()
    }

    /// `row(row) = values`.
    pub fn set_row(&mut self, row: usize, values: &[S]) {
        assert_eq!(values.len(), self.m_cols, "row(i) = v: the sizes differ");
        for (col, v) in values.iter().enumerate() {
            self.set(row, col, *v);
        }
    }

    /// `col(col)`: a contiguous column.
    pub fn col(&self, col: usize) -> &[S] {
        &self.m_data[col * self.m_rows..(col + 1) * self.m_rows]
    }
}

impl<S: Scalar> std::ops::Index<(usize, usize)> for MatrixX<S> {
    type Output = S;
    fn index(&self, (row, col): (usize, usize)) -> &S {
        &self.m_data[col * self.m_rows + row]
    }
}

impl<S: Scalar> std::ops::IndexMut<(usize, usize)> for MatrixX<S> {
    fn index_mut(&mut self, (row, col): (usize, usize)) -> &mut S {
        &mut self.m_data[col * self.m_rows + row]
    }
}

impl<S: Scalar> VectorX<S> {
    /// `VectorX<Scalar>::Zero(size)`.
    pub fn zero(size: usize) -> Self {
        Self { m_data: vec![S::default(); size] }
    }

    /// `VectorX<Scalar>::Ones(size)`.
    pub fn ones(size: usize) -> Self {
        Self { m_data: vec![S::one(); size] }
    }

    /// A vector of the given coefficients (the comma initializer, or an assignment of an evaluated expression).
    pub fn from_vec(data: Vec<S>) -> Self {
        Self { m_data: data }
    }

    /// `rows()`: the size.
    pub fn rows(&self) -> usize {
        self.m_data.len()
    }

    /// `cols()`: 1.
    pub fn cols(&self) -> usize {
        1
    }

    /// `coeff(index)` / `operator()(index)`.
    pub fn coeff(&self, index: usize) -> S {
        self.m_data[index]
    }

    /// `operator()(index) = value`.
    pub fn set(&mut self, index: usize, value: S) {
        self.m_data[index] = value;
    }
}

impl<S: Scalar> std::ops::Index<usize> for VectorX<S> {
    type Output = S;
    fn index(&self, index: usize) -> &S {
        &self.m_data[index]
    }
}

impl<S: Scalar> std::ops::IndexMut<usize> for VectorX<S> {
    fn index_mut(&mut self, index: usize) -> &mut S {
        &mut self.m_data[index]
    }
}

impl VectorX<i32> {
    /// `VectorXi::LinSpaced(size, low, high)` (CwiseNullaryOp.h; NullaryFunctors.h `linspaced_op` and
    /// `linspaced_op_impl<Scalar, /*IsInteger*/ true>`): one step keeps `high`; else `low + i * multiplier`, or
    /// `low + i / divisor` when the range is shorter than the size.
    pub fn lin_spaced(size: usize, low: i32, high: i32) -> Self {
        Self { m_data: super::cwise_nullary_op::vector_xi_lin_spaced(size, low, high) }
    }
}
