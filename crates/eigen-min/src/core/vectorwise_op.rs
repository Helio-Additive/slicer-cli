//! Eigen/src/Core/VectorwiseOp.h and PartialReduxEvaluator.h: `colwise().sum()` / `colwise().mean()` of a column-major
//! `MatrixXd`, as TextureToColor/ColorUtils.cpp 1181 writes `data.colwise().mean()`, and `rowwise() - v` (1182). A vertical partial redux of a
//! column-major matrix has no packet access, so each coefficient is the full redux of its column (Redux.h
//! LinearVectorizedTraversal, the packets from the column's first 16-byte aligned coefficient: the matrix data is
//! 16-byte aligned, so a column at an odd offset starts its packets at its second coefficient).
use crate::core::redux::redux_sum_f64_from;

/// `colwise().sum()` of a rows x cols column-major `MatrixXd`.
pub fn colwise_sum_xd(data: &[f64], rows: usize, cols: usize) -> Vec<f64> {
    (0..cols).map(|j| redux_sum_f64_from(rows, (j * rows) % 2, |i| data[j * rows + i])).collect()
}

/// `colwise().mean()`: `sum() / Scalar(rows())` per column.
pub fn colwise_mean_xd(data: &[f64], rows: usize, cols: usize) -> Vec<f64> {
    colwise_sum_xd(data, rows, cols).into_iter().map(|s| s / rows as f64).collect()
}

/// `m.rowwise() - v` of a rows x cols column-major `MatrixXd` and a `RowVector` of `cols` (VectorwiseOp.h `operator-`: the
/// row vector replicated, one subtraction per coefficient), column major.
pub fn rowwise_sub_xd(data: &[f64], rows: usize, cols: usize, v: &[f64]) -> Vec<f64> {
    let mut out = Vec::with_capacity(rows * cols);
    for j in 0..cols {
        for i in 0..rows {
            out.push(data[j * rows + i] - v[j]);
        }
    }
    out
}
