//! geom2_r.c (qhull 2020.2), infrequently used geometric routines, as the engine's libqhullstatic_r computes them.
use crate::geom_r::{det2_, det3_, fabs_, qh_gausselim};
use crate::libqhull_r::{QhRestart, QhT, RealT};

/// `qh_determinant(qh, rows, dim, nearzero)` (geom2_r.c 84-112): the determinant of the dim x dim matrix `rows`
/// (det2_ / det3_, else Gaussian elimination, which reorders `rows`); `nearzero` if it is near zero.
pub fn qh_determinant(qh: &QhT, rows: &mut [&mut [RealT]], dim: usize, nearzero: &mut bool) -> Result<RealT, QhRestart> {
    let mut det: RealT;
    let mut sign = false;
    *nearzero = false;
    if dim < 2 {
        panic!("qhull internal error (qh_determinate): only implemented for dimension >= 2");
    } else if dim == 2 {
        det = det2_(rows[0][0], rows[0][1], rows[1][0], rows[1][1]);
        if fabs_(det) < 10.0 * qh.NEARzero[1] {
            *nearzero = true;
        }
    } else if dim == 3 {
        det = det3_(rows[0][0], rows[0][1], rows[0][2], rows[1][0], rows[1][1], rows[1][2], rows[2][0], rows[2][1], rows[2][2]);
        if fabs_(det) < 10.0 * qh.NEARzero[2] {
            *nearzero = true;
        }
    } else {
        qh_gausselim(qh, rows, dim, dim, &mut sign, nearzero)?; // if nearzero, diagonal still ok
        det = 1.0;
        for i in (0..dim).rev() {
            det *= rows[i][i];
        }
        if sign {
            det = -det;
        }
    }
    Ok(det)
}

/// `qh_divzero(numer, denom, mindenom1, zerodiv)` (geom2_r.c 446-468): numer / denom, or 0 with `zerodiv` when
/// the quotient would overflow 1 / mindenom1.
pub fn qh_divzero(numer: RealT, denom: RealT, mindenom1: RealT, zerodiv: &mut bool) -> RealT {
    if numer < mindenom1 && numer > -mindenom1 {
        let numerx = fabs_(numer);
        let denomx = fabs_(denom);
        if numerx < denomx {
            *zerodiv = false;
            return numer / denom;
        } else {
            *zerodiv = true;
            return 0.0;
        }
    }
    let temp = denom / numer;
    if temp > mindenom1 || temp < -mindenom1 {
        *zerodiv = false;
        numer / denom
    } else {
        *zerodiv = true;
        0.0
    }
}

/// `qh_maxabsval(normal, dim)` (geom2_r.c 1058-1071): the index of the coordinate of largest absolute value (the
/// first of equal ones), None if every one is NaN.
pub fn qh_maxabsval(normal: &[RealT], dim: usize) -> Option<usize> {
    let mut maxval = -crate::libqhull_r::REAL_MAX;
    let mut maxp = None;
    for (k, &x) in normal.iter().enumerate().take(dim) {
        let absval = fabs_(x);
        if absval > maxval {
            maxval = absval;
            maxp = Some(k);
        }
    }
    maxp
}
