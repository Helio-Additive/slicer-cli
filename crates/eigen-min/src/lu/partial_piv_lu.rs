//! Eigen/src/LU/PartialPivLU.h: `PartialPivLU<MatrixXd>` (dynamic size) as the pin's libslic3r reaches it through
//! `MatrixBase::inverse()` of a dynamic-size block (InverseImpl.h `compute_inverse<..., Dynamic>`:
//! `result = matrix.partialPivLu().inverse()`), e.g. TriangleSelector.cpp 349 and 399
//! (`trafo.matrix().block(0, 0, 3, 3).inverse()`). Sizes up to 16 take `partial_lu_impl::unblocked_lu`
//! (`blocked_lu` returns to it below `UnBlockedBound`); larger ones are not ported (`new` panics on them).
//! The solve of `inverse()` (`solve(Identity)`) runs the two triangular solves through
//! `triangular_solve_matrix` (Eigen/src/Core/products/TriangularSolverMatrix.h); for these sizes one panel of
//! `trsmKernelL` covers the whole triangle (SmallPanelWidth = max(mr, nr) >= the size), no GEBP update.
use crate::scalar::Scalar;

/// `PartialPivLU<Matrix<S, Dynamic, Dynamic>>` after `compute()`.
#[derive(Debug, Clone)]
pub struct PartialPivLu<S: Scalar> {
    /// `m_lu`, column-major `n x n`.
    lu: Vec<S>,
    n: usize,
    /// `m_rowsTranspositions`
    rows_transpositions: Vec<usize>,
}

impl<S: Scalar> PartialPivLu<S> {
    /// `PartialPivLU(const EigenBase<InputType>& matrix)` + `compute()` (PartialPivLU.h:492-512) on the
    /// column-major `n x n` `matrix`: `partial_lu_inplace` -> `blocked_lu` -> `unblocked_lu` (size <= 16).
    pub fn new(n: usize, matrix: &[S]) -> Self {
        assert_eq!(matrix.len(), n * n);
        assert!(n <= 16, "PartialPivLU: the blocked path (size > 16) is not ported");
        let mut me = PartialPivLu { lu: matrix.to_vec(), n, rows_transpositions: vec![0; n] };
        me.unblocked_lu();
        me
    }

    #[inline]
    fn at(&self, i: usize, j: usize) -> S {
        self.lu[i + j * self.n]
    }

    /// `partial_lu_impl<Scalar, ColMajor, PivIndex, Dynamic>::unblocked_lu` (PartialPivLU.h:338-391) with
    /// `UnBlockedAtCompileTime == false` (dynamic size): every column, the last one included, in the loop.
    fn unblocked_lu(&mut self) {
        let n = self.n;
        for k in 0..n {
            let rrows = n - k - 1;
            let rcols = n - k - 1;
            // Score biggest_in_corner = lu.col(k).tail(rows - k).unaryExpr(Scoring()).maxCoeff(&row_of_biggest_in_col);
            // (the first coefficient of the largest |x|)
            let mut row_of_biggest_in_col = k;
            let mut biggest_in_corner = abs(self.at(k, k));
            for i in k + 1..n {
                let v = abs(self.at(i, k));
                if v > biggest_in_corner {
                    biggest_in_corner = v;
                    row_of_biggest_in_col = i;
                }
            }
            self.rows_transpositions[k] = row_of_biggest_in_col;
            if biggest_in_corner != S::ZERO {
                if k != row_of_biggest_in_col {
                    // lu.row(k).swap(lu.row(row_of_biggest_in_col));
                    for j in 0..n {
                        self.lu.swap(k + j * n, row_of_biggest_in_col + j * n);
                    }
                }
                // lu.col(k).tail(rrows) /= lu.coeff(k, k);
                let p = self.at(k, k);
                for i in k + 1..n {
                    self.lu[i + k * n] = self.lu[i + k * n] / p;
                }
            }
            // if (k < rows - 1) lu.bottomRightCorner(rrows, rcols).noalias() -= lu.col(k).tail(rrows) * lu.row(k).tail(rcols);
            // (an outer product, ProductEvaluators.h outer_product_selector_run: `dst.col(j) -= rhs(j) * lhs`, the
            // product rounded, then the difference)
            if k + 1 < n {
                for j in 0..rcols {
                    let rj = self.at(k, k + 1 + j);
                    for i in 0..rrows {
                        let prod = rj * self.at(k + 1 + i, k);
                        let idx = (k + 1 + i) + (k + 1 + j) * n;
                        self.lu[idx] = self.lu[idx] - prod;
                    }
                }
            }
        }
    }

    /// `trsmKernelL<..., Mode, false, ColMajor, 1>::kernel` (TriangularSolverMatrix.h:41-79) over the whole
    /// triangle, column-major `other` of `n x cols`: per pivot, `other(i, j) *= a` (a = 1 for a unit diagonal,
    /// else `1 / tri(i, i)`), then `r(i3) -= b * l(i3)`, which clang contracts (`fma(-b, l, r)`).
    fn trsm_kernel_l(&self, lower_unit: bool, other: &mut [S], cols: usize) {
        let n = self.n;
        for k in 0..n {
            let i = if lower_unit { k } else { n - 1 - k };
            let rs = n - k - 1;
            let s = if lower_unit { i + 1 } else { i - rs };
            let a = if lower_unit { S::ONE } else { S::ONE / self.at(i, i) };
            for j in 0..cols {
                let otherij = other[i + j * n] * a;
                other[i + j * n] = otherij;
                let b = otherij;
                for i3 in 0..rs {
                    let idx = (s + i3) + j * n;
                    other[idx] = (-b).mul_add(self.at(s + i3, i), other[idx]);
                }
            }
        }
    }

    /// `PartialPivLU::inverse()` (PartialPivLU.h:540-552, `solve(MatrixType::Identity(rows, cols))`) with
    /// `_solve_impl` (PartialPivLU.h:229-244): `dst = permutationP() * Identity`, then the unit-lower and the upper
    /// triangular solves in place. The result is column-major `n x n`.
    pub fn inverse(&self) -> Vec<S> {
        let n = self.n;
        // permutationP() * Identity: the row transpositions of the factorization applied in order to the rows of
        // the identity (`dst = P * b` permutes b's rows as the factorization permuted the matrix's).
        let mut dst = vec![S::ZERO; n * n];
        for i in 0..n {
            dst[i + i * n] = S::ONE;
        }
        for k in 0..n {
            let r = self.rows_transpositions[k];
            if r != k {
                for j in 0..n {
                    dst.swap(k + j * n, r + j * n);
                }
            }
        }
        self.trsm_kernel_l(true, &mut dst, n);
        self.trsm_kernel_l(false, &mut dst, n);
        dst
    }
}

#[inline]
fn abs<S: Scalar>(x: S) -> S {
    if x < S::ZERO {
        -x
    } else {
        x
    }
}
