//! geom_r.c / geom_r.h (qhull 2020.2), geometric routines, as the engine's libqhullstatic_r computes them (clang,
//! arm64, -ffp-contract=on: `det2_(a1,a2,b1,b2)` is `fma(a1, b2, -(a2 * b1))`; the elimination's
//! `*ai -= n * *ak` one rounding). qhull's statistics (`zzinc_`, `wmin_`) and trace output (`qh.IStracing`) do not
//! change a result and are not kept.
use crate::libqhull_r::{qh_joggle_restart, QhRestart, QhT, RealT};

/// `fabs_(a)` (geom_r.h 27): `((a) < 0) ? -(a) : (a)`.
#[inline]
pub fn fabs_(a: RealT) -> RealT {
    if a < 0.0 {
        -a
    } else {
        a
    }
}

/// `det2_(a1, a2, b1, b2)` (geom_r.h 69): `a1 * b2 - a2 * b1`, contracted.
#[inline]
pub fn det2_(a1: RealT, a2: RealT, b1: RealT, b2: RealT) -> RealT {
    a1.mul_add(b2, -(a2 * b1))
}

/// `det3_(a1, ..., c3)` (geom_r.h 80-81): `a1 * det2_(b2,b3,c2,c3) - b1 * det2_(a2,a3,c2,c3) + c1 *
/// det2_(a2,a3,b2,b3)`, contracted: `fma(c1, D3, fma(a1, D1, -(b1 * D2)))`.
#[inline]
#[allow(clippy::too_many_arguments)]
pub fn det3_(a1: RealT, a2: RealT, a3: RealT, b1: RealT, b2: RealT, b3: RealT, c1: RealT, c2: RealT, c3: RealT) -> RealT {
    let d1 = det2_(b2, b3, c2, c3);
    let d2 = det2_(a2, a3, c2, c3);
    let d3 = det2_(a2, a3, b2, b3);
    c1.mul_add(d3, a1.mul_add(d1, -(b1 * d2)))
}

/// `qh_gausselim(qh, rows, numrow, numcol, sign, nearzero)` (geom_r.c 620-669): Gaussian elimination with partial
/// pivoting of the numrow x numcol matrix whose rows are `rows` (rows are swapped as pointers are); flips `sign`
/// per swap; `nearzero` if a pivot is at most qh.NEARzero. A zero pivot column restarts qhull when joggle allows
/// it (`qh_joggle_restart`).
pub fn qh_gausselim(qh: &QhT, rows: &mut [&mut [RealT]], numrow: usize, numcol: usize, sign: &mut bool, nearzero: &mut bool) -> Result<(), QhRestart> {
    *nearzero = false;
    for k in 0..numrow {
        let mut pivot_abs = fabs_(rows[k][k]);
        let mut pivoti = k;
        for i in (k + 1)..numrow {
            let temp = fabs_(rows[i][k]);
            if temp > pivot_abs {
                pivot_abs = temp;
                pivoti = i;
            }
        }
        if pivoti != k {
            rows.swap(pivoti, k);
            *sign ^= true;
        }
        if pivot_abs <= qh.NEARzero[k] {
            *nearzero = true;
            if pivot_abs == 0.0 {
                // remainder of column == 0; zzinc_(Zgauss0)
                qh_joggle_restart(qh, "zero pivot for Gaussian elimination")?;
                continue; // goto LABELnextcol
            }
        }
        let pivot = rows[k][k]; // signed value of pivot, and remainder of row
        for i in (k + 1)..numrow {
            let n = rows[i][k] / pivot; // divzero() not needed since |pivot| >= |*ai|
            for j in (k + 1)..numcol {
                let ak = rows[k][j];
                let ai = rows[i][j];
                rows[i][j] = (-n).mul_add(ak, ai);
            }
        }
    }
    // wmin_(Wmindenom, pivot_abs); /* last pivot element */
    Ok(())
}

/// `qh_normalize2(qh, normal, dim, toporient, minnorm, ismin)` (geom_r.c 845-916): normalizes `normal` (its
/// first dim coordinates), negated if !toporient; a norm at most qh.MINdenom divides with `qh_divzero` and, when
/// that fails, makes the normal the unit vector of its largest coordinate. `minnorm` / `ismin`: whether the norm is
/// below *minnorm. The squared norms are contracted as clang does (`fma(n1, n1, n0 * n0)`, then each further
/// square fused onto the sum).
pub fn qh_normalize2(qh: &QhT, normal: &mut [RealT], dim: usize, toporient: bool, minnorm: Option<RealT>, ismin: &mut bool) {
    use crate::geom2_r::{qh_divzero, qh_maxabsval};
    let mut norm: RealT = 0.0;
    if dim == 2 {
        norm = normal[0].mul_add(normal[0], normal[1] * normal[1]).sqrt();
    } else if dim == 3 {
        norm = normal[2].mul_add(normal[2], normal[0].mul_add(normal[0], normal[1] * normal[1])).sqrt();
    } else if dim == 4 {
        norm = normal[3]
            .mul_add(normal[3], normal[2].mul_add(normal[2], normal[0].mul_add(normal[0], normal[1] * normal[1])))
            .sqrt();
    } else if dim > 4 {
        norm = normal[3].mul_add(normal[3], normal[2].mul_add(normal[2], normal[0].mul_add(normal[0], normal[1] * normal[1])));
        for k in 4..dim {
            norm = normal[k].mul_add(normal[k], norm);
        }
        norm = norm.sqrt();
    }
    if let Some(minnorm) = minnorm {
        *ismin = norm < minnorm;
    }
    // wmin_(Wmindenom, norm);
    if norm > qh.MINdenom {
        if !toporient {
            norm = -norm;
        }
        for x in normal.iter_mut().take(dim) {
            *x /= norm;
        }
    } else if norm == 0.0 {
        let temp = (1.0 / dim as RealT).sqrt();
        for x in normal.iter_mut().take(dim) {
            *x = temp;
        }
    } else {
        if !toporient {
            norm = -norm;
        }
        for k in 0..dim {
            let mut zerodiv = false;
            let temp = qh_divzero(normal[k], norm, qh.MINdenom_1, &mut zerodiv);
            if !zerodiv {
                normal[k] = temp;
            } else {
                let maxp = qh_maxabsval(normal, dim).expect("a coordinate");
                let temp = if normal[maxp] * norm >= 0.0 { 1.0 } else { -1.0 };
                for x in normal.iter_mut().take(dim) {
                    *x = 0.0;
                }
                normal[maxp] = temp;
                // zzinc_(Znearlysingular); trace0 "qh_normalize: norm=%2.2g too small during p%d"
                return;
            }
        }
    }
}
