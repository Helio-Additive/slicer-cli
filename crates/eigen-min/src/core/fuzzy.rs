//! Eigen/src/Core/Fuzzy.h (`isApprox`) and `MatrixBase::isDiagonal` (DiagonalMatrix.h) for `Matrix3d`.
use crate::core::math_functions::mini;
use crate::core::redux::sum_abs2_9;
use crate::scalar::M3;

/// `a.isApprox(b)` with the default precision (`isApprox_selector`): `(a - b).cwiseAbs2().sum() <= prec * prec *
/// min(a.cwiseAbs2().sum(), b.cwiseAbs2().sum())`, prec = 1e-12.
pub fn is_approx3(a: &M3, b: &M3) -> bool {
    let prec = 1e-12;
    let mut d = [0.0; 9];
    let mut ea = [0.0; 9];
    let mut eb = [0.0; 9];
    for k in 0..9 {
        // column-major linear index
        let (r, c) = (k % 3, k / 3);
        d[k] = a[r][c] - b[r][c];
        ea[k] = a[r][c];
        eb[k] = b[r][c];
    }
    sum_abs2_9(&d) <= prec * prec * mini(sum_abs2_9(&ea), sum_abs2_9(&eb))
}

/// `m.isDiagonal()` with the default precision: every off-diagonal coefficient much smaller than the largest
/// diagonal one, `|x| <= |y| * prec`, prec = 1e-12.
pub fn is_diagonal3(m: &M3) -> bool {
    let prec = 1e-12;
    let mut max_abs_on_diagonal = -1.0f64;
    for j in 0..3 {
        let abs_on_diagonal = m[j][j].abs();
        if abs_on_diagonal > max_abs_on_diagonal {
            max_abs_on_diagonal = abs_on_diagonal;
        }
    }
    for j in 0..3 {
        for i in 0..j {
            if !(m[i][j].abs() <= max_abs_on_diagonal.abs() * prec) {
                return false;
            }
            if !(m[j][i].abs() <= max_abs_on_diagonal.abs() * prec) {
                return false;
            }
        }
    }
    true
}
