//! Eigen/src/Eigenvalues/SelfAdjointEigenSolver.h for `SelfAdjointEigenSolver<Matrix3d>` (the general `compute`, as
//! the constructor runs it with `ComputeEigenvectors`): scale to [-1, 1], tridiagonalize (the 3x3 selector),
//! Francis implicit QR steps with Wilkinson shifts, sort ascending, scale back. Every expression as clang
//! contracts it (`a * b + c * d` is fma(a, b, c * d), `a * b - c * d` fma(a, b, -(c * d))).
use super::tridiagonalization::tridiagonalization_inplace3;
use crate::core::math_functions::hypot;
use crate::jacobi::jacobi::{apply_on_the_right3, JacobiRotation};
use crate::scalar::M3;

/// `Eigen::ComputationInfo`: Success or NoConvergence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ComputationInfo {
    Success,
    NoConvergence,
}

/// The result of `SelfAdjointEigenSolver<Matrix3d>`: `eigenvalues()` (ascending), `eigenvectors()` (one column per
/// eigenvalue, `eigenvectors[row][col]`) and `info()`.
#[derive(Debug, Clone, Copy)]
pub struct SelfAdjointEigenSolver3 {
    pub eigenvalues: [f64; 3],
    pub eigenvectors: M3,
    pub info: ComputationInfo,
}

/// `m_maxIterations` (SelfAdjointEigenSolver.h `m_maxIterations = 30`).
pub const MAX_ITERATIONS: usize = 30;

impl SelfAdjointEigenSolver3 {
    /// SelfAdjointEigenSolver.h 409-447 `compute(matrix, ComputeEigenvectors)`; only the lower triangle is read.
    pub fn compute(matrix: &M3) -> Self {
        // mat = matrix.triangularView<Lower>()
        let mut mat: M3 = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in 0..=r {
                mat[r][c] = matrix[r][c];
            }
        }
        // scale = mat.cwiseAbs().maxCoeff(), 1 when zero
        let mut scale = 0.0f64;
        for row in &mat {
            for v in row {
                let a = v.abs();
                if a > scale {
                    scale = a;
                }
            }
        }
        if scale == 0.0 {
            scale = 1.0;
        }
        for r in 0..3 {
            for c in 0..=r {
                mat[r][c] /= scale;
            }
        }
        let mut diag = [0.0f64; 3];
        let mut subdiag = [0.0f64; 2];
        tridiagonalization_inplace3(&mut mat, &mut diag, &mut subdiag, true);
        let info = compute_from_tridiagonal_impl(&mut diag, &mut subdiag, MAX_ITERATIONS, true, &mut mat);
        for d in diag.iter_mut() {
            *d *= scale;
        }
        SelfAdjointEigenSolver3 { eigenvalues: diag, eigenvectors: mat, info }
    }
}

/// Jacobi.h 206-232 `JacobiRotation<double>::makeGivens(p, q)` (real case; `1 + abs2(t)` unfused: abs2 is a
/// separate function).
pub fn make_givens(p: f64, q: f64) -> JacobiRotation {
    if q == 0.0 {
        JacobiRotation { c: if p < 0.0 { -1.0 } else { 1.0 }, s: 0.0 }
    } else if p == 0.0 {
        JacobiRotation { c: 0.0, s: if q < 0.0 { 1.0 } else { -1.0 } }
    } else if p.abs() > q.abs() {
        let t = q / p;
        let mut u = (1.0 + t * t).sqrt();
        if p < 0.0 {
            u = -u;
        }
        let c = 1.0 / u;
        JacobiRotation { c, s: -t * c }
    } else {
        let t = p / q;
        let mut u = (1.0 + t * t).sqrt();
        if q < 0.0 {
            u = -u;
        }
        let s = -1.0 / u;
        JacobiRotation { c: -t * s, s }
    }
}

/// SelfAdjointEigenSolver.h 484-544 `computeFromTridiagonal_impl`: deflate, QR steps on the largest unreduced block
/// at the end, then the selection sort of the eigenvalues (first minimum) with their columns.
pub fn compute_from_tridiagonal_impl(
    diag: &mut [f64; 3],
    subdiag: &mut [f64; 2],
    max_iterations: usize,
    compute_eigenvectors: bool,
    eivec: &mut M3,
) -> ComputationInfo {
    let n = 3usize;
    let mut end = n - 1;
    let mut start = 0usize;
    let mut iter = 0usize;
    let consider_as_zero = f64::MIN_POSITIVE;
    let precision_inv = 1.0 / f64::EPSILON;
    while end > 0 {
        for i in start..end {
            if subdiag[i].abs() < consider_as_zero {
                subdiag[i] = 0.0;
            } else {
                let scaled_subdiag = precision_inv * subdiag[i];
                if scaled_subdiag * scaled_subdiag <= diag[i].abs() + diag[i + 1].abs() {
                    subdiag[i] = 0.0;
                }
            }
        }
        while end > 0 && subdiag[end - 1] == 0.0 {
            end -= 1;
        }
        if end == 0 {
            break;
        }
        iter += 1;
        if iter > max_iterations * n {
            break;
        }
        start = end - 1;
        while start > 0 && subdiag[start - 1] != 0.0 {
            start -= 1;
        }
        tridiagonal_qr_step(diag, subdiag, start, end, if compute_eigenvectors { Some(&mut *eivec) } else { None });
    }
    let info = if iter <= max_iterations * n { ComputationInfo::Success } else { ComputationInfo::NoConvergence };
    if info == ComputationInfo::Success {
        for i in 0..n - 1 {
            // diag.segment(i, n - i).minCoeff(&k): the first minimum.
            let mut k = 0usize;
            for j in 1..n - i {
                if diag[i + j] < diag[i + k] {
                    k = j;
                }
            }
            if k > 0 {
                diag.swap(i, k + i);
                if compute_eigenvectors {
                    for row in eivec.iter_mut() {
                        row.swap(i, k + i);
                    }
                }
            }
        }
    }
    info
}

/// SelfAdjointEigenSolver.h 786-842 `tridiagonal_qr_step`: one Francis implicit QR step with the Wilkinson shift,
/// chasing the bulge with Givens rotations, Q = Q * G (columns k and k + 1, the 3-element scalar loop of
/// apply_rotation_in_the_plane).
pub fn tridiagonal_qr_step(diag: &mut [f64; 3], subdiag: &mut [f64; 2], start: usize, end: usize, mut matrix_q: Option<&mut M3>) {
    let td = (diag[end - 1] - diag[end]) * 0.5;
    let e = subdiag[end - 1];
    let mut mu = diag[end];
    if td == 0.0 {
        mu -= e.abs();
    } else if e != 0.0 {
        let e2 = e * e;
        let h = hypot(td, e);
        if e2 == 0.0 {
            mu -= e / ((td + if td > 0.0 { h } else { -h }) / e);
        } else {
            mu -= e2 / (td + if td > 0.0 { h } else { -h });
        }
    }
    let mut x = diag[start] - mu;
    let mut z = subdiag[start];
    let mut k = start;
    while k < end && z != 0.0 {
        let rot = make_givens(x, z);
        let (c, s) = (rot.c, rot.s);
        let sdk = s.mul_add(diag[k], c * subdiag[k]);
        let dkp1 = s.mul_add(subdiag[k], c * diag[k + 1]);
        let inner1 = c.mul_add(diag[k], -(s * subdiag[k]));
        let inner2 = c.mul_add(subdiag[k], -(s * diag[k + 1]));
        diag[k] = c.mul_add(inner1, -(s * inner2));
        diag[k + 1] = s.mul_add(sdk, c * dkp1);
        subdiag[k] = c.mul_add(sdk, -(s * dkp1));
        if k > start {
            subdiag[k - 1] = c.mul_add(subdiag[k - 1], -(s * z));
        }
        x = subdiag[k];
        if k < end - 1 {
            z = -s * subdiag[k + 1];
            subdiag[k + 1] = c * subdiag[k + 1];
        }
        if let Some(q) = matrix_q.as_deref_mut() {
            apply_on_the_right3(q, k, k + 1, &rot);
        }
        k += 1;
    }
}
