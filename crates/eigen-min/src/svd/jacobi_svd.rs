//! Eigen/src/SVD/JacobiSVD.h for `Matrix3d` (no preconditioner) and for the 2x3 matrix of Quaternion.h
//! setFromTwoVectors (the ColPivHouseholderQR preconditioner of its adjoint).
use crate::core::dot::squared_norm3;
use crate::core::math_functions::maxi;
use crate::jacobi::jacobi::{apply_on_the_left3, apply_on_the_right3};
use crate::misc::real_svd2x2::real_2x2_jacobi_svd;
use crate::scalar::{M3, V3};

/// The 3x3 identity.
pub fn identity3() -> M3 {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

/// `JacobiSVD<M3, ComputeFullU | ComputeFullV>(m)` (SVD/JacobiSVD.h `compute_impl`, the
/// square case without a QR preconditioner, real scalars): `(U, V, singular values)`, the
/// singular values sorted in decreasing order. A matrix with a coefficient that is not finite
/// returns the identities and zeros (Eigen marks it invalid).
pub fn jacobi_svd3(matrix: &M3) -> (M3, M3, V3) {
    let precision = 2.0 * f64::EPSILON;
    let consider_as_zero = f64::MIN_POSITIVE;
    // maxCoeff<PropagateNaN> of the absolute values
    let mut scale = 0.0_f64;
    let mut nan = false;
    for k in 0..9 {
        let a = matrix[k % 3][k / 3].abs();
        if a.is_nan() {
            nan = true;
        }
        scale = maxi(scale, a);
    }
    if nan || !scale.is_finite() {
        return (identity3(), identity3(), [0.0_f64; 3]);
    }
    if scale == 0.0 {
        scale = 1.0;
    }
    let mut work = [[0.0_f64; 3]; 3];
    for c in 0..3 {
        for r in 0..3 {
            work[r][c] = matrix[r][c] / scale;
        }
    }
    let mut u = identity3();
    let mut v = identity3();
    let mut max_diag_entry = maxi(maxi(work[0][0].abs(), work[1][1].abs()), work[2][2].abs());
    let mut finished = false;
    while !finished {
        finished = true;
        for p in 1..3 {
            for q in 0..p {
                let threshold = maxi(consider_as_zero, precision * max_diag_entry);
                if work[p][q].abs() > threshold || work[q][p].abs() > threshold {
                    finished = false;
                    let (j_left, j_right) = real_2x2_jacobi_svd(&work, p, q);
                    apply_on_the_left3(&mut work, p, q, &j_left);
                    apply_on_the_right3(&mut u, p, q, &j_left.transpose());
                    apply_on_the_right3(&mut work, p, q, &j_right);
                    apply_on_the_right3(&mut v, p, q, &j_right);
                    max_diag_entry = maxi(max_diag_entry, maxi(work[p][p].abs(), work[q][q].abs()));
                }
            }
        }
    }
    let mut sv = [0.0_f64; 3];
    for i in 0..3 {
        let a = work[i][i];
        sv[i] = a.abs();
        if a < 0.0 {
            for r in 0..3 {
                u[r][i] = -u[r][i];
            }
        }
    }
    for i in 0..3 {
        sv[i] *= scale;
    }
    for i in 0..3 {
        // maxCoeff(&pos) of the tail: the first index of the largest value
        let mut pos = 0;
        let mut max = sv[i];
        for k in (i + 1)..3 {
            if sv[k] > max {
                max = sv[k];
                pos = k - i;
            }
        }
        if max == 0.0 {
            break;
        }
        if pos != 0 {
            let pos = pos + i;
            sv.swap(i, pos);
            for r in 0..3 {
                u[r].swap(i, pos);
                v[r].swap(i, pos);
            }
        }
    }
    (u, v, sv)
}

/// The third column of V of `JacobiSVD<Matrix<double, 2, 3>, ComputeFullV>` of the matrix with
/// rows `v0` and `v1` (Quaternion.h setFromTwoVectors). Eigen preconditions the 2x3 matrix with
/// a ColPivHouseholderQR of its adjoint (SVD/JacobiSVD.h `qr_preconditioner_impl<...,
/// PreconditionIfMoreColsThanRows>`), `V = householderQ()`; the Jacobi sweeps of the 2x2 block
/// and the sorting only touch columns 0 and 1, so the column is the third column of that Q.
/// QR/ColPivHouseholderQR.h `computeInPlace`, Householder/Householder.h `makeHouseholder` /
/// `applyHouseholderOnTheLeft`, Householder/HouseholderSequence.h `evalTo`; the products of
/// `applyHouseholderOnTheLeft` are an inner product (a 1x1 result) or a row-major GEMV
/// (Core/products/GeneralMatrixVector.h: packets of two products from zero, `predux`, the
/// result added to the zeroed destination).
pub fn jacobi_svd_2x3_v_col2(v0: &V3, v1: &V3) -> V3 {
    // JacobiSVD compute_impl: scale = max |m_ij|; the matrix divided by it
    let mut scale = 0.0_f64;
    for k in 0..3 {
        scale = maxi(scale, maxi(v0[k].abs(), v1[k].abs()));
    }
    if !scale.is_finite() {
        return [f64::NAN, f64::NAN, f64::NAN];
    }
    if scale == 0.0 {
        scale = 1.0;
    }
    // m_adjoint = (matrix / scale).adjoint(): 3x2, column 0 = v0, column 1 = v1
    let mut a = [[0.0_f64; 2]; 3];
    for i in 0..3 {
        a[i][0] = v0[i] / scale;
        a[i][1] = v1[i] / scale;
    }
    // ColPivHouseholderQR::computeInPlace (rows 3, cols 2, size 2)
    let (rows, cols, size) = (3usize, 2usize, 2usize);
    let col_norm = |a: &[[f64; 2]; 3], k: usize| squared_norm3(&[a[0][k], a[1][k], a[2][k]]).sqrt();
    let mut norms_direct = [col_norm(&a, 0), col_norm(&a, 1)];
    let mut norms_updated = norms_direct;
    let max_norm = maxi(norms_updated[0], norms_updated[1]);
    let th = max_norm * f64::EPSILON;
    let threshold_helper = (th * th) / rows as f64;
    let norm_downdate_threshold = f64::EPSILON.sqrt();
    let mut nonzero_pivots = size;
    let mut h_coeffs = [0.0_f64; 2];
    for k in 0..size {
        // the first column of the largest updated norm
        let mut biggest = k;
        for j in (k + 1)..cols {
            if norms_updated[j] > norms_updated[biggest] {
                biggest = j;
            }
        }
        let biggest_col_sq_norm = norms_updated[biggest] * norms_updated[biggest];
        if nonzero_pivots == size && biggest_col_sq_norm < threshold_helper * (rows - k) as f64 {
            nonzero_pivots = k;
        }
        if k != biggest {
            for row in a.iter_mut() {
                row.swap(k, biggest);
            }
            norms_updated.swap(k, biggest);
            norms_direct.swap(k, biggest);
        }
        // makeHouseholderInPlace of a[k..3][k]
        let c0 = a[k][k];
        let tail_sq_norm = if rows - k == 1 {
            0.0
        } else if rows - k - 1 == 1 {
            a[k + 1][k] * a[k + 1][k]
        } else {
            a[k + 1][k] * a[k + 1][k] + a[k + 2][k] * a[k + 2][k]
        };
        let (tau, beta);
        if tail_sq_norm <= f64::MIN_POSITIVE {
            tau = 0.0;
            beta = c0;
            for i in (k + 1)..rows {
                a[i][k] = 0.0;
            }
        } else {
            let mut b = (c0 * c0 + tail_sq_norm).sqrt();
            if c0 >= 0.0 {
                b = -b;
            }
            beta = b;
            for i in (k + 1)..rows {
                a[i][k] /= c0 - beta;
            }
            tau = (beta - c0) / beta;
        }
        h_coeffs[k] = tau;
        a[k][k] = beta;
        // bottomRightCorner(rows - k, cols - k - 1).applyHouseholderOnTheLeft(essential, tau)
        for j in (k + 1)..cols {
            if rows - k == 1 {
                a[k][j] *= 1.0 - tau;
            } else if tau != 0.0 {
                // tmp = essential.adjoint() * bottom: a 1x1 inner product (packet, predux)
                let mut d = 0.0;
                let n = rows - k - 1;
                if n == 2 {
                    d = a[k + 1][k] * a[k + 1][j] + a[k + 2][k] * a[k + 2][j];
                } else if n == 1 {
                    d = a[k + 1][k] * a[k + 1][j];
                }
                let mut tmp = 1.0f64.mul_add(d, 0.0);
                tmp += a[k][j];
                a[k][j] -= tau * tmp;
                for i in (k + 1)..rows {
                    let l = tau * a[i][k];
                    a[i][j] -= tmp * l;
                }
            }
        }
        // update the table of norms of the columns
        for j in (k + 1)..cols {
            if norms_updated[j] != 0.0 {
                let mut temp = a[k][j].abs() / norms_updated[j];
                temp = (1.0 + temp) * (1.0 - temp);
                temp = if temp < 0.0 { 0.0 } else { temp };
                let q = norms_updated[j] / norms_direct[j];
                let temp2 = temp * (q * q);
                if temp2 <= norm_downdate_threshold {
                    let n = rows - k - 1;
                    let sq = if n == 2 {
                        a[k + 1][j] * a[k + 1][j] + a[k + 2][j] * a[k + 2][j]
                    } else if n == 1 {
                        a[k + 1][j] * a[k + 1][j]
                    } else {
                        0.0
                    };
                    norms_direct[j] = sq.sqrt();
                    norms_updated[j] = norms_direct[j];
                } else {
                    norms_updated[j] *= temp.sqrt();
                }
            }
        }
    }
    let _ = nonzero_pivots;
    // householderQ().evalTo(V): V = I, then for k = 1, 0 the bottom-right corner of size
    // 3 - k applyHouseholderOnTheLeft(essentialVector(k), hCoeffs(k))
    let mut q = [[0.0_f64; 3]; 3];
    for (i, row) in q.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for k in (0..size).rev() {
        let tau = h_coeffs[k];
        let corner = rows - k;
        if corner == 1 {
            q[k][k] *= 1.0 - tau;
            continue;
        }
        if tau == 0.0 {
            continue;
        }
        let n = corner - 1; // essential size
        let ess: Vec<f64> = ((k + 1)..rows).map(|i| a[i][k]).collect();
        let mut tmp = vec![0.0_f64; corner];
        for (jj, t) in tmp.iter_mut().enumerate() {
            let j = k + jj;
            if corner == 1 {
                // a 1x1 result: the inner product
                *t = 1.0f64.mul_add(ess[0] * q[k + 1][j], 0.0);
            } else if n == 2 {
                // row-major GEMV, two products in a packet from zero, predux
                let l0 = ess[0].mul_add(q[k + 1][j], 0.0);
                let l1 = ess[1].mul_add(q[k + 2][j], 0.0);
                *t = 1.0f64.mul_add(l0 + l1, 0.0);
            } else {
                // row-major GEMV of depth 1: no packet, `cc = 0; cc += l * b`
                let cc = 0.0 + ess[0] * q[k + 1][j];
                *t = 1.0f64.mul_add(cc, 0.0);
            }
        }
        for (jj, t) in tmp.iter_mut().enumerate() {
            *t += q[k][k + jj];
        }
        for (jj, t) in tmp.iter().enumerate() {
            q[k][k + jj] -= tau * t;
        }
        let l: Vec<f64> = ess.iter().map(|e| tau * e).collect();
        for (jj, t) in tmp.iter().enumerate() {
            for (ii, li) in l.iter().enumerate() {
                q[k + 1 + ii][k + jj] -= t * li;
            }
        }
    }
    [q[0][2], q[1][2], q[2][2]]
}

/// `numext::maxi` for `float`.
#[inline]
fn maxi_f32(a: f32, b: f32) -> f32 {
    if a < b {
        b
    } else {
        a
    }
}

/// [`jacobi_svd_2x3_v_col2`] for `float`: the third column of V of `JacobiSVD<Matrix<float, 2, 3>, ComputeFullV>`
/// (Quaternion.h `Quaternionf::setFromTwoVectors`, the branch of nearly opposite vectors; SLA/Rotfinder.cpp 227 /
/// 451, SLA/Hollowing.cpp 155). The same steps with `float`'s epsilon and smallest normal.
pub fn jacobi_svd_2x3_v_col2_f32(v0: &[f32; 3], v1: &[f32; 3]) -> [f32; 3] {
    // JacobiSVD compute_impl: scale = max |m_ij|; the matrix divided by it
    let mut scale = 0.0_f32;
    for k in 0..3 {
        scale = maxi_f32(scale, maxi_f32(v0[k].abs(), v1[k].abs()));
    }
    if !scale.is_finite() {
        return [f32::NAN, f32::NAN, f32::NAN];
    }
    if scale == 0.0 {
        scale = 1.0;
    }
    // m_adjoint = (matrix / scale).adjoint(): 3x2, column 0 = v0, column 1 = v1
    let mut a = [[0.0_f32; 2]; 3];
    for i in 0..3 {
        a[i][0] = v0[i] / scale;
        a[i][1] = v1[i] / scale;
    }
    // ColPivHouseholderQR::computeInPlace (rows 3, cols 2, size 2)
    let (rows, cols, size) = (3usize, 2usize, 2usize);
    let col_norm = |a: &[[f32; 2]; 3], k: usize| crate::core::dot::squared_norm3f(&[a[0][k], a[1][k], a[2][k]]).sqrt();
    let mut norms_direct = [col_norm(&a, 0), col_norm(&a, 1)];
    let mut norms_updated = norms_direct;
    let max_norm = maxi_f32(norms_updated[0], norms_updated[1]);
    let th = max_norm * f32::EPSILON;
    let threshold_helper = (th * th) / rows as f32;
    let norm_downdate_threshold = f32::EPSILON.sqrt();
    let mut nonzero_pivots = size;
    let mut h_coeffs = [0.0_f32; 2];
    for k in 0..size {
        // the first column of the largest updated norm
        let mut biggest = k;
        for j in (k + 1)..cols {
            if norms_updated[j] > norms_updated[biggest] {
                biggest = j;
            }
        }
        let biggest_col_sq_norm = norms_updated[biggest] * norms_updated[biggest];
        if nonzero_pivots == size && biggest_col_sq_norm < threshold_helper * (rows - k) as f32 {
            nonzero_pivots = k;
        }
        if k != biggest {
            for row in a.iter_mut() {
                row.swap(k, biggest);
            }
            norms_updated.swap(k, biggest);
            norms_direct.swap(k, biggest);
        }
        // makeHouseholderInPlace of a[k..3][k]
        let c0 = a[k][k];
        let tail_sq_norm = if rows - k == 1 {
            0.0
        } else if rows - k - 1 == 1 {
            a[k + 1][k] * a[k + 1][k]
        } else {
            a[k + 1][k] * a[k + 1][k] + a[k + 2][k] * a[k + 2][k]
        };
        let (tau, beta);
        if tail_sq_norm <= f32::MIN_POSITIVE {
            tau = 0.0;
            beta = c0;
            for i in (k + 1)..rows {
                a[i][k] = 0.0;
            }
        } else {
            let mut b = (c0 * c0 + tail_sq_norm).sqrt();
            if c0 >= 0.0 {
                b = -b;
            }
            beta = b;
            for i in (k + 1)..rows {
                a[i][k] /= c0 - beta;
            }
            tau = (beta - c0) / beta;
        }
        h_coeffs[k] = tau;
        a[k][k] = beta;
        // bottomRightCorner(rows - k, cols - k - 1).applyHouseholderOnTheLeft(essential, tau)
        for j in (k + 1)..cols {
            if rows - k == 1 {
                a[k][j] *= 1.0 - tau;
            } else if tau != 0.0 {
                // tmp = essential.adjoint() * bottom: a 1x1 inner product (packet, predux)
                let mut d = 0.0;
                let n = rows - k - 1;
                if n == 2 {
                    d = a[k + 1][k] * a[k + 1][j] + a[k + 2][k] * a[k + 2][j];
                } else if n == 1 {
                    d = a[k + 1][k] * a[k + 1][j];
                }
                let mut tmp = 1.0f32.mul_add(d, 0.0);
                tmp += a[k][j];
                a[k][j] -= tau * tmp;
                for i in (k + 1)..rows {
                    let l = tau * a[i][k];
                    a[i][j] -= tmp * l;
                }
            }
        }
        // update the table of norms of the columns
        for j in (k + 1)..cols {
            if norms_updated[j] != 0.0 {
                let mut temp = a[k][j].abs() / norms_updated[j];
                temp = (1.0 + temp) * (1.0 - temp);
                temp = if temp < 0.0 { 0.0 } else { temp };
                let q = norms_updated[j] / norms_direct[j];
                let temp2 = temp * (q * q);
                if temp2 <= norm_downdate_threshold {
                    let n = rows - k - 1;
                    let sq = if n == 2 {
                        a[k + 1][j] * a[k + 1][j] + a[k + 2][j] * a[k + 2][j]
                    } else if n == 1 {
                        a[k + 1][j] * a[k + 1][j]
                    } else {
                        0.0
                    };
                    norms_direct[j] = sq.sqrt();
                    norms_updated[j] = norms_direct[j];
                } else {
                    norms_updated[j] *= temp.sqrt();
                }
            }
        }
    }
    let _ = nonzero_pivots;
    // householderQ().evalTo(V): V = I, then for k = 1, 0 the bottom-right corner of size
    // 3 - k applyHouseholderOnTheLeft(essentialVector(k), hCoeffs(k))
    let mut q = [[0.0_f32; 3]; 3];
    for (i, row) in q.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for k in (0..size).rev() {
        let tau = h_coeffs[k];
        let corner = rows - k;
        if corner == 1 {
            q[k][k] *= 1.0 - tau;
            continue;
        }
        if tau == 0.0 {
            continue;
        }
        let n = corner - 1; // essential size
        let ess: Vec<f32> = ((k + 1)..rows).map(|i| a[i][k]).collect();
        let mut tmp = vec![0.0_f32; corner];
        for (jj, t) in tmp.iter_mut().enumerate() {
            let j = k + jj;
            if corner == 1 {
                // a 1x1 result: the inner product
                *t = 1.0f32.mul_add(ess[0] * q[k + 1][j], 0.0);
            } else if n == 2 {
                // row-major GEMV, two products in a packet from zero, predux
                let l0 = ess[0].mul_add(q[k + 1][j], 0.0);
                let l1 = ess[1].mul_add(q[k + 2][j], 0.0);
                *t = 1.0f32.mul_add(l0 + l1, 0.0);
            } else {
                // row-major GEMV of depth 1: no packet, `cc = 0; cc += l * b`
                let cc = 0.0 + ess[0] * q[k + 1][j];
                *t = 1.0f32.mul_add(cc, 0.0);
            }
        }
        for (jj, t) in tmp.iter_mut().enumerate() {
            *t += q[k][k + jj];
        }
        for (jj, t) in tmp.iter().enumerate() {
            q[k][k + jj] -= tau * t;
        }
        let l: Vec<f32> = ess.iter().map(|e| tau * e).collect();
        for (jj, t) in tmp.iter().enumerate() {
            for (ii, li) in l.iter().enumerate() {
                q[k + 1 + ii][k + jj] -= t * li;
            }
        }
    }
    [q[0][2], q[1][2], q[2][2]]
}
