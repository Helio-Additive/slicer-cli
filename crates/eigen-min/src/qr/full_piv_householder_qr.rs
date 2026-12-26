//! Eigen/src/QR/FullPivHouseholderQR.h (`FullPivHouseholderQR<MatrixXf>`), with the Householder kernels of
//! Eigen/src/Householder/Householder.h and the triangular solve of Eigen/src/Core/products/TriangularSolverVector.h.
// Eigen 5.0.1 as the pin's build compiles it: clang, arm64, -O3, -ffp-contract=on, NEON 4-lane float packets
// (Packet4f, half packet Packet2f) with EIGEN_VECTORIZE_FMA, so `pmadd` is a fused multiply-add per lane; the
// kernels reproduce the order of every rounding the vectorized code makes.

/// `Eigen::FullPivHouseholderQR<Eigen::MatrixXf>` (QR/FullPivHouseholderQR.h), the decomposition
/// `fit_curve` solves with (Curves.hpp:168-173). Column-major storage as `MatrixXf`.
#[derive(Debug, Clone)]
pub struct FullPivHouseholderQrF32 {
    /// `m_qr`, column-major `rows x cols`.
    qr: Vec<f32>,
    rows: usize,
    cols: usize,
    /// `m_hCoeffs`
    h_coeffs: Vec<f32>,
    /// `m_rows_transpositions`
    rows_transpositions: Vec<usize>,
    /// `m_cols_transpositions`
    cols_transpositions: Vec<usize>,
    /// `m_cols_permutation.indices()`
    cols_permutation: Vec<usize>,
    /// `m_nonzero_pivots`
    nonzero_pivots: usize,
    /// `m_maxpivot`
    maxpivot: f32,
    /// The matrix-vector products of Eigen 3.3.7 in place of Eigen 5.0.1's.
    eigen_3_3: bool,
}

impl FullPivHouseholderQrF32 {
    /// `FullPivHouseholderQR(const EigenBase<InputType>& matrix)` + `computeInPlace()`
    /// (FullPivHouseholderQR.h, computeInPlace).
    /// `matrix` is column-major `rows x cols`, as `MatrixXf` stores it.
    pub fn new(rows: usize, cols: usize, matrix: &[f32]) -> Self {
        Self::with_version(rows, cols, matrix, false)
    }

    /// [`Self::new`] as Eigen 3.3.7 computes it: the algorithm is the same, its matrix-vector kernels
    /// (Core/products/GeneralMatrixVector.h) add in another order.
    pub fn new_3_3(rows: usize, cols: usize, matrix: &[f32]) -> Self {
        Self::with_version(rows, cols, matrix, true)
    }

    fn with_version(rows: usize, cols: usize, matrix: &[f32], eigen_3_3: bool) -> Self {
        assert_eq!(matrix.len(), rows * cols);
        let qr: Vec<f32> = matrix.to_vec();
        let mut me = FullPivHouseholderQrF32 {
            qr,
            rows,
            cols,
            h_coeffs: Vec::new(),
            rows_transpositions: Vec::new(),
            cols_transpositions: Vec::new(),
            cols_permutation: Vec::new(),
            nonzero_pivots: 0,
            maxpivot: 0.0,
            eigen_3_3,
        };
        me.compute_in_place();
        me
    }

    #[inline]
    fn at(&self, i: usize, j: usize) -> f32 {
        self.qr[i + j * self.rows]
    }

    #[inline]
    fn at_mut(&mut self, i: usize, j: usize) -> &mut f32 {
        let rows = self.rows;
        &mut self.qr[i + j * rows]
    }

    /// `FullPivHouseholderQR::computeInPlace()`.
    fn compute_in_place(&mut self) {
        let rows = self.rows;
        let cols = self.cols;
        let size = rows.min(cols);
        self.h_coeffs = vec![0.0; size];
        // m_precision = NumTraits<Scalar>::epsilon() * RealScalar(size);
        let precision = f32::EPSILON * size as f32;
        self.rows_transpositions = vec![0; size];
        self.cols_transpositions = vec![0; size];
        let mut biggest = 0.0f32;
        self.nonzero_pivots = size;
        self.maxpivot = 0.0;
        for k in 0..size {
            // Score score = m_qr.bottomRightCorner(rows - k, cols - k).unaryExpr(Scoring())
            //                   .maxCoeff(&row_of_biggest_in_corner, &col_of_biggest_in_corner);
            // FindCoeff.h: the first coefficient of the largest |x| in column-major order (strict >;
            // the vectorized loop re-scans the winning packet, which gives the same position).
            let mut score = self.at(k, k).abs();
            let mut row_of_biggest_in_corner = k;
            let mut col_of_biggest_in_corner = k;
            for j in k..cols {
                for i in k..rows {
                    let v = self.at(i, j).abs();
                    if v > score {
                        score = v;
                        row_of_biggest_in_corner = i;
                        col_of_biggest_in_corner = j;
                    }
                }
            }
            let biggest_in_corner = score;
            if k == 0 {
                biggest = biggest_in_corner;
            }
            // if (internal::isMuchSmallerThan(biggest_in_corner, biggest, m_precision))
            if biggest_in_corner.abs() <= biggest.abs() * precision {
                self.nonzero_pivots = k;
                for i in k..size {
                    self.rows_transpositions[i] = i;
                    self.cols_transpositions[i] = i;
                    self.h_coeffs[i] = 0.0;
                }
                break;
            }
            self.rows_transpositions[k] = row_of_biggest_in_corner;
            self.cols_transpositions[k] = col_of_biggest_in_corner;
            if k != row_of_biggest_in_corner {
                // m_qr.row(k).tail(cols - k).swap(m_qr.row(row_of_biggest_in_corner).tail(cols - k));
                for j in k..cols {
                    self.qr.swap(k + j * rows, row_of_biggest_in_corner + j * rows);
                }
            }
            if k != col_of_biggest_in_corner {
                // m_qr.col(k).swap(m_qr.col(col_of_biggest_in_corner));
                for i in 0..rows {
                    self.qr.swap(i + k * rows, i + col_of_biggest_in_corner * rows);
                }
            }
            // m_qr.col(k).tail(rows - k).makeHouseholderInPlace(m_hCoeffs.coeffRef(k), beta);
            let (tau, beta) = self.make_householder_in_place(k);
            self.h_coeffs[k] = tau;
            *self.at_mut(k, k) = beta;
            if beta.abs() > self.maxpivot {
                self.maxpivot = beta.abs();
            }
            // m_qr.bottomRightCorner(rows - k, cols - k - 1)
            //     .applyHouseholderOnTheLeft(m_qr.col(k).tail(rows - k - 1), m_hCoeffs.coeffRef(k), ..);
            self.apply_householder_on_the_left_corner(k, tau);
        }
        // m_cols_permutation.setIdentity(cols);
        // for (Index k = 0; k < size; ++k) m_cols_permutation.applyTranspositionOnTheRight(k, m_cols_transpositions.coeff(k));
        self.cols_permutation = (0..cols).collect();
        for k in 0..size {
            self.cols_permutation.swap(k, self.cols_transpositions[k]);
        }
    }

    /// `MatrixBase::makeHouseholder` (Householder/Householder.h) on `m_qr.col(k).tail(rows - k)`:
    /// returns (tau, beta) and writes the essential part into the tail.
    fn make_householder_in_place(&mut self, k: usize) -> (f32, f32) {
        let rows = self.rows;
        let n = rows - k;
        let base = k + k * rows;
        // RealScalar tailSqNorm = size() == 1 ? RealScalar(0) : tail.squaredNorm();
        let tail_sq_norm = if n == 1 {
            0.0
        } else {
            let qr = &self.qr;
            crate::core::redux::redux_sum(n - 1, |i| {
                let v = qr[base + 1 + i];
                v * v
            })
        };
        let c0 = self.qr[base];
        let tol = f32::MIN_POSITIVE;
        if tail_sq_norm <= tol {
            for i in 1..n {
                self.qr[base + i] = 0.0;
            }
            (0.0, c0)
        } else {
            // beta = numext::sqrt(numext::abs2(c0) + tailSqNorm): abs2 is a call, no contraction.
            let mut beta = (c0 * c0 + tail_sq_norm).sqrt();
            if c0 >= 0.0 {
                beta = -beta;
            }
            // essential = tail / (c0 - beta);
            let d = c0 - beta;
            for i in 1..n {
                self.qr[base + i] = self.qr[base + i] / d;
            }
            // tau = conj((beta - c0) / beta);
            ((beta - c0) / beta, beta)
        }
    }

    /// `MatrixBase::applyHouseholderOnTheLeft` (Householder/Householder.h) on
    /// `m_qr.bottomRightCorner(rows - k, cols - k - 1)` with `essential = m_qr.col(k).tail(rows - k - 1)`.
    fn apply_householder_on_the_left_corner(&mut self, k: usize, tau: f32) {
        let rows = self.rows;
        let cols = self.cols;
        let nr = rows - k;
        let nc = cols - k - 1;
        if nr == 1 {
            // *this *= Scalar(1) - tau;
            let f = 1.0 - tau;
            for j in 0..nc {
                *self.at_mut(k, k + 1 + j) *= f;
            }
            return;
        }
        if tau == 0.0 || nc == 0 {
            return;
        }
        let ne = nr - 1;
        let essential: Vec<f32> = (0..ne).map(|i| self.at(k + 1 + i, k)).collect();
        // tmp.noalias() = essential.adjoint() * bottom;  (GemvProduct; a runtime 1x1 result falls
        // back to `dst(0,0) += alpha * lhs.row(0).dot(rhs.col(0))`, ProductEvaluators.h:381-387)
        let mut tmp: Vec<f32> = if self.eigen_3_3 {
            let qr = &self.qr;
            crate::core::products::general_matrix_vector::gemv_row_major_3_3(
                nc,
                ne,
                |r, c| qr[(k + 1 + c) + (k + 1 + r) * rows],
                (k + 1) + (k + 1) * rows,
                &essential,
                (k + 1) + k * rows,
            )
        } else if nc == 1 {
            let col: Vec<f32> = (0..ne).map(|i| self.at(k + 1 + i, k + 1)).collect();
            vec![1.0f32.mul_add(crate::core::inner_product::dot(&essential, &col), 0.0)]
        } else {
            let qr = &self.qr;
            crate::core::products::general_matrix_vector::gemv_row_major(nc, ne, |r, c| qr[(k + 1 + c) + (k + 1 + r) * rows], &essential)
        };
        // tmp += this->row(0);
        for j in 0..nc {
            tmp[j] = tmp[j] + self.at(k, k + 1 + j);
        }
        // this->row(0) -= tau * tmp;
        for j in 0..nc {
            let v = self.at(k, k + 1 + j) - tau * tmp[j];
            *self.at_mut(k, k + 1 + j) = v;
        }
        // bottom.noalias() -= tau * essential * tmp;  (OuterProduct: `tau * essential` evaluated
        // into a temporary, then `dst.col(j) -= tmp(j) * actual_lhs`, ProductEvaluators.h:259-268)
        let te: Vec<f32> = essential.iter().map(|e| tau * e).collect();
        for j in 0..nc {
            let tj = tmp[j];
            for i in 0..ne {
                let v = self.at(k + 1 + i, k + 1 + j) - tj * te[i];
                *self.at_mut(k + 1 + i, k + 1 + j) = v;
            }
        }
    }

    /// `FullPivHouseholderQR::threshold()` with no prescribed threshold:
    /// `NumTraits<Scalar>::epsilon() * RealScalar(m_qr.diagonalSize())`.
    fn threshold(&self) -> f32 {
        f32::EPSILON * self.rows.min(self.cols) as f32
    }

    /// `FullPivHouseholderQR::rank()`.
    pub fn rank(&self) -> usize {
        let premultiplied_threshold = self.maxpivot.abs() * self.threshold();
        let mut result = 0;
        for i in 0..self.nonzero_pivots {
            if self.at(i, i).abs() > premultiplied_threshold {
                result += 1;
            }
        }
        result
    }

    /// `FullPivHouseholderQR::_solve_impl(rhs, dst)` for one right-hand side (`rows` values),
    /// as `QR.solve(data_points.row(dim).transpose())` calls it (Curves.hpp:171-173).
    pub fn solve(&self, rhs: &[f32]) -> Vec<f32> {
        let rows = self.rows;
        let cols = self.cols;
        let l_rank = self.rank();
        let mut dst = vec![0.0f32; cols];
        if l_rank == 0 {
            return dst;
        }
        let mut c: Vec<f32> = rhs.to_vec();
        for k in 0..l_rank {
            let remaining_size = rows - k;
            // c.row(k).swap(c.row(m_rows_transpositions.coeff(k)));
            c.swap(k, self.rows_transpositions[k]);
            // c.bottomRightCorner(remainingSize, rhs.cols()).applyHouseholderOnTheLeft(
            //     m_qr.col(k).tail(remainingSize - 1), m_hCoeffs.coeff(k), &temp.coeffRef(0));
            let tau = self.h_coeffs[k];
            if remaining_size == 1 {
                c[k] *= 1.0 - tau;
                continue;
            }
            if tau == 0.0 {
                continue;
            }
            let ne = remaining_size - 1;
            // tmp.noalias() = essential.adjoint() * bottom: the block of a vector has one column at
            // most, so the product is coefficient-based (GeneralProduct.h product_type_selector<1,
            // Small, Large>) and its coefficient is `(lhs.row(0).transpose().cwiseProduct(rhs.col(0))).sum()`
            // (ProductEvaluators.h:607-609): products rounded, then the vectorized sum.
            let mut tmp = {
                let qr = &self.qr;
                let cc = &c;
                crate::core::redux::redux_sum(ne, |i| qr[(k + 1 + i) + k * rows] * cc[k + 1 + i])
            };
            // tmp += this->row(0);
            tmp = tmp + c[k];
            // this->row(0) -= tau * tmp;
            c[k] = c[k] - tau * tmp;
            // bottom.noalias() -= tau * essential * tmp;  (lazy: (tau * e_i) * tmp)
            for i in 0..ne {
                let te = tau * self.at(k + 1 + i, k);
                c[k + 1 + i] = c[k + 1 + i] - te * tmp;
            }
        }
        // m_qr.topLeftCorner(l_rank, l_rank).template triangularView<Upper>().solveInPlace(c.topRows(l_rank));
        self.triangular_solve_upper_in_place(l_rank, &mut c);
        // for (Index i = 0; i < l_rank; ++i) dst.row(m_cols_permutation.indices().coeff(i)) = c.row(i);
        // for (Index i = l_rank; i < cols(); ++i) dst.row(m_cols_permutation.indices().coeff(i)).setZero();
        for i in 0..l_rank {
            dst[self.cols_permutation[i]] = c[i];
        }
        for i in l_rank..cols {
            dst[self.cols_permutation[i]] = 0.0;
        }
        dst
    }

    /// `triangular_solve_vector<float, float, Index, OnTheLeft, Upper, false, ColMajor>::run`
    /// (products/TriangularSolverVector.h:77-116), panel width EIGEN_TUNE_TRIANGULAR_PANEL_WIDTH = 8
    /// (arch/Default/Settings.h:37).
    fn triangular_solve_upper_in_place(&self, size: usize, rhs: &mut [f32]) {
        const PANEL_WIDTH: usize = 8;
        let rows = self.rows;
        let mut pi = size;
        while pi > 0 {
            let actual_panel_width = pi.min(PANEL_WIDTH);
            let start_block = pi - actual_panel_width;
            for k in 0..actual_panel_width {
                let i = pi - k - 1;
                if rhs[i] != 0.0 || self.eigen_3_3 {
                    rhs[i] = rhs[i] / self.at(i, i);
                    let r = actual_panel_width - k - 1;
                    let s = i - r;
                    // Map(rhs + s, r) -= rhs[i] * cjLhs.col(i).segment(s, r);
                    let xi = rhs[i];
                    for t in 0..r {
                        rhs[s + t] = rhs[s + t] - xi * self.at(s + t, i);
                    }
                }
            }
            let r = start_block;
            if r > 0 {
                let x: Vec<f32> = rhs[start_block..start_block + actual_panel_width].to_vec();
                let qr = &self.qr;
                let lhs = |rr: usize, cc: usize| qr[rr + (start_block + cc) * rows];
                if self.eigen_3_3 {
                    crate::core::products::general_matrix_vector::gemv_col_major_minus_3_3(
                        r,
                        actual_panel_width,
                        lhs,
                        start_block * rows,
                        rows,
                        &x,
                        &mut rhs[0..r],
                    );
                } else {
                    crate::core::products::general_matrix_vector::gemv_col_major_minus(
                        r,
                        actual_panel_width,
                        lhs,
                        &x,
                        &mut rhs[0..r],
                    );
                }
            }
            pi -= actual_panel_width;
        }
    }
}
