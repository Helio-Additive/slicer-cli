//! Eigen/src/QR/HouseholderQR.h (`HouseholderQR<MatrixXf>`), with HouseholderSequence::applyThisOnTheLeft
//! (Eigen/src/Householder/HouseholderSequence.h) and the triangular solve of TriangularSolverVector.h.
// Eigen 5.0.1 as the pin's build compiles it: clang, arm64, -O3, -ffp-contract=on, NEON 4-lane float packets
// (Packet4f, half packet Packet2f) with EIGEN_VECTORIZE_FMA, so `pmadd` is a fused multiply-add per lane; the
// kernels reproduce the order of every rounding the vectorized code makes.

/// `Eigen::HouseholderQR<Eigen::MatrixXf>` (QR/HouseholderQR.h, Eigen 5.0.1), the decomposition
/// `fit_polynomial` solves with (`T.householderQr()`, Curves.hpp:51-56), as the pin's build runs it
/// (float, NEON 4-lane packets with FMA, -ffp-contract=on; the kernels are the ones
/// `FullPivHouseholderQrF32` uses). Column-major storage as `MatrixXf`.
#[derive(Debug, Clone)]
pub struct HouseholderQrF32 {
    /// `m_qr`, column-major `rows x cols`.
    qr: Vec<f32>,
    rows: usize,
    cols: usize,
    /// `m_hCoeffs`
    h_coeffs: Vec<f32>,
}

impl HouseholderQrF32 {
    /// `HouseholderQR(const EigenBase<InputType>& matrix)` + `computeInPlace()` (HouseholderQR.h:517-528):
    /// `householder_qr_inplace_blocked::run(m_qr, m_hCoeffs, 48, m_temp.data())`.
    /// `matrix` is column-major `rows x cols`, as `MatrixXf` stores it.
    pub fn new(rows: usize, cols: usize, matrix: &[f32]) -> Self {
        assert_eq!(matrix.len(), rows * cols);
        let mut me = HouseholderQrF32 { qr: matrix.to_vec(), rows, cols, h_coeffs: Vec::new() };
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

    /// `HouseholderQR::computeInPlace()` (HouseholderQR.h:517-528) with
    /// `householder_qr_inplace_blocked<MatrixXf, VectorXf>::run(mat, hCoeffs, 48, tempData)`
    /// (HouseholderQR.h:427-468).
    fn compute_in_place(&mut self) {
        let rows = self.rows;
        let cols = self.cols;
        let size = rows.min(cols);
        self.h_coeffs = vec![0.0; size];
        // Index blockSize = (std::min)(maxBlockSize, size);
        let block_size = 48usize.min(size);
        let mut k = 0;
        while k < size {
            // Index bs = (std::min)(size - k, blockSize); Index tcols = cols - k - bs;
            let bs = (size - k).min(block_size);
            let tcols = cols - k - bs;
            // householder_qr_inplace_unblocked(A11_21, hCoeffsSegment, tempData);
            self.householder_qr_inplace_unblocked(k, bs);
            if tcols > 0 {
                // apply_block_householder_on_the_left(A21_22, A11_21, hCoeffsSegment, false);
                // FIDELITY-NOTE: the blocked update (BlockHouseholder.h: the triangular factor and the
                // TRMM / GEMM kernels) is not ported. It runs only when cols > 48 or rows < cols; the
                // latter breaks `fit_polynomial`'s precondition (Curves.hpp:35
                // `assert(observation_points.size() >= cols)`). The block's reflectors are applied one
                // at a time here instead: the same transformation, other roundings.
                for j in 0..bs {
                    self.apply_householder_on_the_left(k + j, k + bs, cols);
                }
            }
            k += block_size;
        }
    }

    /// `householder_qr_inplace_unblocked(mat, hCoeffs, tempData)` (HouseholderQR.h:356-384) on
    /// `mat = m_qr.block(k0, k0, rows - k0, bs)`.
    fn householder_qr_inplace_unblocked(&mut self, k0: usize, bs: usize) {
        for j in 0..bs {
            let k = k0 + j;
            // mat.col(k).tail(remainingRows).makeHouseholderInPlace(hCoeffs.coeffRef(k), beta);
            let (tau, beta) = self.make_householder_in_place(k);
            self.h_coeffs[k] = tau;
            // mat.coeffRef(k, k) = beta;
            *self.at_mut(k, k) = beta;
            // mat.bottomRightCorner(remainingRows, remainingCols)
            //     .applyHouseholderOnTheLeft(mat.col(k).tail(remainingRows - 1), hCoeffs.coeffRef(k), tempData + k + 1);
            self.apply_householder_on_the_left(k, k + 1, k0 + bs);
        }
    }

    /// `MatrixBase::makeHouseholderInPlace` (Householder/Householder.h:42-79) on
    /// `m_qr.col(k).tail(rows - k)`: returns (tau, beta) and writes the essential part into the tail.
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
        // const RealScalar tol = (std::numeric_limits<RealScalar>::min)();
        let tol = f32::MIN_POSITIVE;
        if tail_sq_norm <= tol {
            // tau = RealScalar(0); beta = numext::real(c0); essential.setZero();
            for i in 1..n {
                self.qr[base + i] = 0.0;
            }
            (0.0, c0)
        } else {
            // beta = sqrt(numext::abs2(c0) + tailSqNorm); if (numext::real(c0) >= RealScalar(0)) beta = -beta;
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

    /// `MatrixBase::applyHouseholderOnTheLeft(essential, tau, workspace)` (Householder/Householder.h:
    /// 105-123) on `m_qr.block(k, col_begin, rows - k, col_end - col_begin)` with
    /// `essential = m_qr.col(k).tail(rows - k - 1)` and `tau = m_hCoeffs(k)`.
    fn apply_householder_on_the_left(&mut self, k: usize, col_begin: usize, col_end: usize) {
        let rows = self.rows;
        let tau = self.h_coeffs[k];
        let nr = rows - k;
        let nc = col_end - col_begin;
        if nr == 1 {
            // *this *= Scalar(1) - tau;
            let f = 1.0 - tau;
            for j in 0..nc {
                *self.at_mut(k, col_begin + j) *= f;
            }
            return;
        }
        // else if (!numext::is_exactly_zero(tau))
        if tau == 0.0 || nc == 0 {
            return;
        }
        let ne = nr - 1;
        let essential: Vec<f32> = (0..ne).map(|i| self.at(k + 1 + i, k)).collect();
        // tmp.noalias() = essential.adjoint() * bottom;  (GemvProduct; a runtime 1x1 result falls
        // back to `dst(0,0) += alpha * lhs.row(0).dot(rhs.col(0))`, ProductEvaluators.h:381-387)
        let mut tmp: Vec<f32> = if nc == 1 {
            let col: Vec<f32> = (0..ne).map(|i| self.at(k + 1 + i, col_begin)).collect();
            vec![1.0f32.mul_add(crate::core::inner_product::dot(&essential, &col), 0.0)]
        } else {
            let qr = &self.qr;
            crate::core::products::general_matrix_vector::gemv_row_major(nc, ne, |r, c| qr[(k + 1 + c) + (col_begin + r) * rows], &essential)
        };
        // tmp += this->row(0);
        for j in 0..nc {
            tmp[j] = tmp[j] + self.at(k, col_begin + j);
        }
        // this->row(0) -= tau * tmp;
        for j in 0..nc {
            let v = self.at(k, col_begin + j) - tau * tmp[j];
            *self.at_mut(k, col_begin + j) = v;
        }
        // bottom.noalias() -= tau * essential * tmp;  (OuterProduct: `tau * essential` into a
        // temporary, then `dst.col(j) -= tmp(j) * actual_lhs`, ProductEvaluators.h:259-268)
        let te: Vec<f32> = essential.iter().map(|e| tau * e).collect();
        for j in 0..nc {
            let tj = tmp[j];
            for i in 0..ne {
                let v = self.at(k + 1 + i, col_begin + j) - tj * te[i];
                *self.at_mut(k + 1 + i, col_begin + j) = v;
            }
        }
    }

    /// `HouseholderQR::_solve_impl(rhs, dst)` (HouseholderQR.h:471-484) for one right-hand side
    /// (`rows` values), as `QR.solve(data_points.row(dim).transpose())` calls it (Curves.hpp:53-56).
    pub fn solve(&self, rhs: &[f32]) -> Vec<f32> {
        let rows = self.rows;
        let cols = self.cols;
        // const Index rank = (std::min)(rows(), cols());
        let rank = rows.min(cols);
        // typename RhsType::PlainObject c(rhs);
        let mut c: Vec<f32> = rhs.to_vec();
        // c.applyOnTheLeft(householderQ().setLength(rank).adjoint());
        // HouseholderSequence::applyThisOnTheLeft (HouseholderSequence.h:329-372): the adjoint runs the
        // reflectors forward (m_reverse); one column, so never the blocked branch.
        for k in 0..rank {
            let dst_rows = rows - k;
            let tau = self.h_coeffs[k];
            // dst.bottomRows(dstRows).applyHouseholderOnTheLeft(essentialVector(k), m_coeffs.coeff(k), workspace.data());
            if dst_rows == 1 {
                // *this *= Scalar(1) - tau;
                c[k] *= 1.0 - tau;
                continue;
            }
            if tau == 0.0 {
                continue;
            }
            let ne = dst_rows - 1;
            let essential = &self.qr[(k + 1) + k * rows..rows + k * rows];
            // tmp.noalias() = essential.adjoint() * bottom: `bottom` is a `Block<VectorXf, Dynamic, 1>`,
            // so the product is an InnerProduct (GeneralProduct.h:106-108), evaluated by
            // `default_inner_product_impl` (ProductEvaluators.h:237-242): the fused packet dot.
            let mut tmp = crate::core::inner_product::dot(essential, &c[k + 1..k + 1 + ne]);
            // tmp += this->row(0);
            tmp = tmp + c[k];
            // this->row(0) -= tau * tmp;
            c[k] = c[k] - tau * tmp;
            // bottom.noalias() -= tau * essential * tmp;  (lazy coefficient product: (tau * e_i) * tmp)
            for i in 0..ne {
                let te = tau * essential[i];
                c[k + 1 + i] = c[k + 1 + i] - te * tmp;
            }
        }
        // m_qr.topLeftCorner(rank, rank).template triangularView<Upper>().solveInPlace(c.topRows(rank));
        self.triangular_solve_upper_in_place(rank, &mut c);
        // dst.topRows(rank) = c.topRows(rank); dst.bottomRows(cols() - rank).setZero();
        let mut dst = vec![0.0f32; cols];
        dst[..rank].copy_from_slice(&c[..rank]);
        dst
    }

    /// `triangular_solve_vector<float, float, Index, OnTheLeft, Upper, false, ColMajor>::run`
    /// (products/TriangularSolverVector.h:77-116), panel width EIGEN_TUNE_TRIANGULAR_PANEL_WIDTH = 8.
    fn triangular_solve_upper_in_place(&self, size: usize, rhs: &mut [f32]) {
        const PANEL_WIDTH: usize = 8;
        let rows = self.rows;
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
                crate::core::products::general_matrix_vector::gemv_col_major_minus(r, actual_panel_width, |rr, cc| qr[rr + (start_block + cc) * rows], &x, &mut rhs[0..r]);
            }
            pi -= actual_panel_width;
        }
    }
}
