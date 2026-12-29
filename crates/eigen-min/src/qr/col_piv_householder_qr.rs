//! Eigen/src/QR/ColPivHouseholderQR.h (`ColPivHouseholderQR<MatrixXd>`), with the Householder kernels of
//! Eigen/src/Householder/Householder.h, HouseholderSequence::applyThisOnTheLeft for one right-hand side and the
//! triangular solve of Eigen/src/Core/products/TriangularSolverVector.h, as the pin's build compiles them for
//! `double` (clang, arm64, -O3, -ffp-contract=on, NEON Packet2d with FMA). libslic3r calls it at Measure.cpp 813
//! (`m.colPivHouseholderQr().solve(b)` on a 2x3 matrix).
use crate::core::inner_product::dot_f64;
use crate::core::products::general_matrix_vector::gemv_row_major_f64;
use crate::core::redux::redux_sum_f64;

/// `ColPivHouseholderQR<MatrixXd>` after `computeInPlace()`. Column-major storage as `MatrixXd`.
#[derive(Debug, Clone)]
pub struct ColPivHouseholderQrF64 {
    /// `m_qr`, column-major `rows x cols`.
    qr: Vec<f64>,
    rows: usize,
    cols: usize,
    /// `m_hCoeffs`
    h_coeffs: Vec<f64>,
    /// `m_colsPermutation.indices()`
    cols_permutation: Vec<usize>,
    /// `m_nonzero_pivots`
    nonzero_pivots: usize,
    /// `m_maxpivot`
    maxpivot: f64,
}

impl ColPivHouseholderQrF64 {
    /// `ColPivHouseholderQR(const EigenBase<InputType>& matrix)` + `computeInPlace()` (ColPivHouseholderQR.h:488-584);
    /// `matrix` is column-major `rows x cols`.
    pub fn new(rows: usize, cols: usize, matrix: &[f64]) -> Self {
        assert_eq!(matrix.len(), rows * cols);
        let mut me = ColPivHouseholderQrF64 {
            qr: matrix.to_vec(),
            rows,
            cols,
            h_coeffs: Vec::new(),
            cols_permutation: Vec::new(),
            nonzero_pivots: 0,
            maxpivot: 0.0,
        };
        me.compute_in_place();
        me
    }

    #[inline]
    fn at(&self, i: usize, j: usize) -> f64 {
        self.qr[i + j * self.rows]
    }

    /// `m_qr.col(j).tail(len).norm()`: the square root of the vectorized sum of squares.
    fn col_tail_norm(&self, j: usize, start: usize) -> f64 {
        let rows = self.rows;
        let qr = &self.qr;
        redux_sum_f64(rows - start, |i| {
            let v = qr[start + i + j * rows];
            v * v
        })
        .sqrt()
    }

    fn compute_in_place(&mut self) {
        let rows = self.rows;
        let cols = self.cols;
        let size = rows.min(cols);
        self.h_coeffs = vec![0.0; size];
        let mut cols_transpositions = vec![0usize; cols];
        let mut col_norms_updated = vec![0.0f64; cols];
        let mut col_norms_direct = vec![0.0f64; cols];
        for k in 0..cols {
            // m_colNormsDirect.coeffRef(k) = m_qr.col(k).norm();
            col_norms_direct[k] = self.col_tail_norm(k, 0);
            col_norms_updated[k] = col_norms_direct[k];
        }
        // threshold_helper = abs2(m_colNormsUpdated.maxCoeff() * epsilon) / rows;
        let mut max_norm = col_norms_updated.first().copied().unwrap_or(0.0);
        for &v in col_norms_updated.iter().skip(1) {
            if v > max_norm {
                max_norm = v;
            }
        }
        let t = max_norm * f64::EPSILON;
        let threshold_helper = (t * t) / rows as f64;
        // norm_downdate_threshold = sqrt(epsilon);
        let norm_downdate_threshold = f64::EPSILON.sqrt();
        self.nonzero_pivots = size;
        self.maxpivot = 0.0;
        for k in 0..size {
            // biggest_col_sq_norm = abs2(m_colNormsUpdated.tail(cols - k).maxCoeff(&biggest_col_index));
            let mut biggest_col_index = k;
            let mut biggest = col_norms_updated[k];
            for j in k + 1..cols {
                if col_norms_updated[j] > biggest {
                    biggest = col_norms_updated[j];
                    biggest_col_index = j;
                }
            }
            let biggest_col_sq_norm = biggest * biggest;
            if self.nonzero_pivots == size && biggest_col_sq_norm < threshold_helper * (rows - k) as f64 {
                self.nonzero_pivots = k;
            }
            cols_transpositions[k] = biggest_col_index;
            if k != biggest_col_index {
                for i in 0..rows {
                    self.qr.swap(i + k * rows, i + biggest_col_index * rows);
                }
                col_norms_updated.swap(k, biggest_col_index);
                col_norms_direct.swap(k, biggest_col_index);
            }
            // m_qr.col(k).tail(rows - k).makeHouseholderInPlace(m_hCoeffs.coeffRef(k), beta);
            let (tau, beta) = self.make_householder_in_place(k);
            self.h_coeffs[k] = tau;
            self.qr[k + k * rows] = beta;
            if beta.abs() > self.maxpivot {
                self.maxpivot = beta.abs();
            }
            // m_qr.bottomRightCorner(rows - k, cols - k - 1).applyHouseholderOnTheLeft(m_qr.col(k).tail(rows - k - 1), ...);
            self.apply_householder_on_the_left_corner(k, tau);
            // the stable norm downdate (LAPACK xGEQPF)
            for j in k + 1..cols {
                if col_norms_updated[j] != 0.0 {
                    let mut temp = self.at(k, j).abs() / col_norms_updated[j];
                    temp = (1.0 + temp) * (1.0 - temp);
                    temp = if temp < 0.0 { 0.0 } else { temp };
                    let r = col_norms_updated[j] / col_norms_direct[j];
                    let temp2 = temp * (r * r);
                    if temp2 <= norm_downdate_threshold {
                        col_norms_direct[j] = self.col_tail_norm(j, k + 1);
                        col_norms_updated[j] = col_norms_direct[j];
                    } else {
                        col_norms_updated[j] *= temp.sqrt();
                    }
                }
            }
        }
        // m_colsPermutation.setIdentity(cols); for k < size: applyTranspositionOnTheRight(k, m_colsTranspositions(k));
        self.cols_permutation = (0..cols).collect();
        for k in 0..size {
            self.cols_permutation.swap(k, cols_transpositions[k]);
        }
    }

    /// `MatrixBase::makeHouseholderInPlace` (Householder.h:42-79) on `m_qr.col(k).tail(rows - k)`.
    fn make_householder_in_place(&mut self, k: usize) -> (f64, f64) {
        let rows = self.rows;
        let n = rows - k;
        let base = k + k * rows;
        let tail_sq_norm = if n == 1 {
            0.0
        } else {
            let qr = &self.qr;
            redux_sum_f64(n - 1, |i| {
                let v = qr[base + 1 + i];
                v * v
            })
        };
        let c0 = self.qr[base];
        let tol = f64::MIN_POSITIVE;
        if tail_sq_norm <= tol {
            for i in 1..n {
                self.qr[base + i] = 0.0;
            }
            (0.0, c0)
        } else {
            let mut beta = (c0 * c0 + tail_sq_norm).sqrt();
            if c0 >= 0.0 {
                beta = -beta;
            }
            let d = c0 - beta;
            for i in 1..n {
                self.qr[base + i] = self.qr[base + i] / d;
            }
            ((beta - c0) / beta, beta)
        }
    }

    /// `MatrixBase::applyHouseholderOnTheLeft` (Householder.h:105-123) on `m_qr.bottomRightCorner(rows - k,
    /// cols - k - 1)` with `essential = m_qr.col(k).tail(rows - k - 1)`.
    fn apply_householder_on_the_left_corner(&mut self, k: usize, tau: f64) {
        let rows = self.rows;
        let cols = self.cols;
        let nr = rows - k;
        let nc = cols - k - 1;
        if nr == 1 {
            let f = 1.0 - tau;
            for j in 0..nc {
                self.qr[k + (k + 1 + j) * rows] *= f;
            }
            return;
        }
        if tau == 0.0 || nc == 0 {
            return;
        }
        let ne = nr - 1;
        let essential: Vec<f64> = (0..ne).map(|i| self.at(k + 1 + i, k)).collect();
        // tmp.noalias() = essential.adjoint() * bottom;  (GemvProduct; a runtime 1x1 result is a dot)
        let mut tmp: Vec<f64> = if nc == 1 {
            let col: Vec<f64> = (0..ne).map(|i| self.at(k + 1 + i, k + 1)).collect();
            vec![1.0f64.mul_add(dot_f64(&essential, &col), 0.0)]
        } else {
            let qr = &self.qr;
            gemv_row_major_f64(nc, ne, |r, c| qr[(k + 1 + c) + (k + 1 + r) * rows], &essential)
        };
        // tmp += this->row(0);
        for j in 0..nc {
            tmp[j] = tmp[j] + self.at(k, k + 1 + j);
        }
        // this->row(0) -= tau * tmp;
        for j in 0..nc {
            let idx = k + (k + 1 + j) * rows;
            self.qr[idx] = self.qr[idx] - tau * tmp[j];
        }
        // bottom.noalias() -= tau * essential * tmp;  (outer product: `tau * essential` evaluated, then per column)
        let te: Vec<f64> = essential.iter().map(|e| tau * e).collect();
        for j in 0..nc {
            let tj = tmp[j];
            for i in 0..ne {
                let idx = (k + 1 + i) + (k + 1 + j) * rows;
                self.qr[idx] = self.qr[idx] - tj * te[i];
            }
        }
    }

    /// `ColPivHouseholderQR::nonzeroPivots()`.
    pub fn nonzero_pivots(&self) -> usize {
        self.nonzero_pivots
    }

    /// `ColPivHouseholderQR::_solve_impl(rhs, dst)` (ColPivHouseholderQR.h:589-608) for one right-hand side (`rows`
    /// values): Q^T applied with the vector's InnerProduct (the fused packet dot), the upper triangular solve of the
    /// leading `nonzero_pivots` block, the permutation, zeros for the rest.
    pub fn solve(&self, rhs: &[f64]) -> Vec<f64> {
        let rows = self.rows;
        let cols = self.cols;
        let nz = self.nonzero_pivots;
        let mut dst = vec![0.0f64; cols];
        if nz == 0 {
            return dst;
        }
        let mut c: Vec<f64> = rhs.to_vec();
        // c.applyOnTheLeft(householderQ().setLength(nonzero_pivots).adjoint());
        for k in 0..nz {
            let dst_rows = rows - k;
            let tau = self.h_coeffs[k];
            if dst_rows == 1 {
                c[k] *= 1.0 - tau;
                continue;
            }
            if tau == 0.0 {
                continue;
            }
            let ne = dst_rows - 1;
            let essential = &self.qr[(k + 1) + k * rows..rows + k * rows];
            let mut tmp = dot_f64(essential, &c[k + 1..k + 1 + ne]);
            tmp = tmp + c[k];
            c[k] = c[k] - tau * tmp;
            for i in 0..ne {
                let te = tau * essential[i];
                c[k + 1 + i] = c[k + 1 + i] - te * tmp;
            }
        }
        // m_qr.topLeftCorner(nz, nz).triangularView<Upper>().solveInPlace(c.topRows(nz));
        self.triangular_solve_upper_in_place(nz, &mut c);
        for i in 0..nz {
            dst[self.cols_permutation[i]] = c[i];
        }
        for i in nz..cols {
            dst[self.cols_permutation[i]] = 0.0;
        }
        dst
    }

    /// `triangular_solve_vector<double, double, Index, OnTheLeft, Upper, false, ColMajor>::run`
    /// (TriangularSolverVector.h:77-116), panel width 8: within a panel `rhs[i] /= lhs(i, i)` and
    /// `rhs.segment(s, r) -= rhs[i] * lhs.col(i).segment(s, r)` (product, then difference); the rows above a panel
    /// through the column-major gemv with alpha -1.
    fn triangular_solve_upper_in_place(&self, size: usize, rhs: &mut [f64]) {
        const PANEL_WIDTH: usize = 8;
        let mut pi = size;
        while pi > 0 {
            let actual_panel_width = pi.min(PANEL_WIDTH);
            let start_block = pi - actual_panel_width;
            for k in 0..actual_panel_width {
                let i = pi - k - 1;
                if rhs[i] != 0.0 {
                    rhs[i] = rhs[i] / self.at(i, i);
                    let r = actual_panel_width - k - 1;
                    let s = i - r;
                    let xi = rhs[i];
                    for t in 0..r {
                        rhs[s + t] = rhs[s + t] - xi * self.at(s + t, i);
                    }
                }
            }
            let r = start_block;
            if r > 0 {
                // general_matrix_vector_product<..., ColMajor> with alpha = -1 (rows in packets fused; the last odd
                // row with a separate product and add)
                let x: Vec<f64> = rhs[start_block..start_block + actual_panel_width].to_vec();
                let packet_rows = r - r % 2;
                for row in 0..r {
                    let mut acc = 0.0f64;
                    if row < packet_rows {
                        for (j, xj) in x.iter().enumerate() {
                            acc = self.at(row, start_block + j).mul_add(*xj, acc);
                        }
                        rhs[row] = acc.mul_add(-1.0, rhs[row]);
                    } else {
                        for (j, xj) in x.iter().enumerate() {
                            acc = acc + self.at(row, start_block + j) * xj;
                        }
                        rhs[row] = (-1.0f64).mul_add(acc, rhs[row]);
                    }
                }
            }
            pi -= actual_panel_width;
        }
    }
}
