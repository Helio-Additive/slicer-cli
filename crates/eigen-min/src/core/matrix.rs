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
