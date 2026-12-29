// Copyright (c) 2007-2014 Massachusetts Institute of Technology
//
// Permission is hereby granted, free of charge, to any person obtaining
// a copy of this software and associated documentation files (the
// "Software"), to deal in the Software without restriction, including
// without limitation the rights to use, copy, modify, merge, publish,
// distribute, sublicense, and/or sell copies of the Software, and to
// permit persons to whom the Software is furnished to do so, subject to
// the following conditions:
//
// The above copyright notice and this permission notice shall be
// included in all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
// EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
// MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
// NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE
// LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION
// OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
// WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
//
//! Port of NLopt 2.10.1 src/algs/neldermead/nldrmd.c: the Nelder-Mead simplex with bound constraints
//! (Richardson and Kuester 1973), used by the subplex method. 2.5.0 differs only in names (the constants
//! `alpha, beta, gamm, delta`, `rb_tree_*`), the `(int)` cast of the tie-breaker and the unguarded
//! `memset(xcur)`: the same iterates.
//!
//! The simplex `pts` is `(n+1) x (n+1)`: row `i` holds `f` at `pts[i*(n+1)]` and the point after it. The
//! red-black tree keys are the rows; `simplex_compare` orders them by `f` and breaks ties by the row (the C
//! compares the row pointers).

use super::redblack::{
    nlopt_rb_tree_destroy, nlopt_rb_tree_init, nlopt_rb_tree_insert, nlopt_rb_tree_max, nlopt_rb_tree_min, nlopt_rb_tree_pred,
    nlopt_rb_tree_resort, RbTree,
};
use super::stop::{nlopt_stop_evals, nlopt_stop_forced, nlopt_stop_ftol, nlopt_stop_time, nlopt_stop_x, NloptStopping};
use super::{NloptFunc, NloptResult, HUGE_VAL};

/// nldrmd.c:35 heuristic "strategy" constants.
const ALPHA: f64 = 1.0;
const BETA: f64 = 0.5;
const GAMMA: f64 = 2.0;
const DELTA: f64 = 0.5;

/// nldrmd.c:38-43 `simplex_compare(k1, k2)`: by f(x), then by the row (`(int)(k1 - k2)` of the row
/// pointers, i.e. `(row1 - row2) * (n + 1)`).
fn simplex_compare(pts: &[f64], n: usize, k1: usize, k2: usize) -> i32 {
    let (f1, f2) = (pts[k1 * (n + 1)], pts[k2 * (n + 1)]);
    if f1 < f2 {
        return -1;
    }
    if f1 > f2 {
        return 1;
    }
    ((k1 as i64 - k2 as i64) * (n as i64 + 1)) as i32 // tie-breaker
}

/// nldrmd.c:47-50 `close(a, b)`: approximately equal relative to floating-point precision.
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-13 * (a.abs() + b.abs())
}

/// nldrmd.c:63-77 `reflectpt(n, xnew, c, scale, xold, lb, ub)`: `xnew = c + scale * (c - xold)` pinned to
/// the bounds; false when `xnew` coincides with `c` or `xold`. Each coordinate reads `c[i]` and `xold[i]`
/// before `xnew[i]` is written, so `xnew` may be `xold` (the callers pass the same row): the result is
/// computed into `out` and copied by the caller.
fn reflectpt(n: usize, out: &mut [f64], c: &[f64], scale: f64, xold: &[f64], lb: &[f64], ub: &[f64]) -> bool {
    let mut equalc = true;
    let mut equalold = true;
    for i in 0..n {
        let mut newx = c[i] + scale * (c[i] - xold[i]);
        if newx < lb[i] {
            newx = lb[i];
        }
        if newx > ub[i] {
            newx = ub[i];
        }
        equalc = equalc && close(newx, c[i]);
        equalold = equalold && close(newx, xold[i]);
        out[i] = newx;
    }
    !(equalc || equalold)
}

/// nldrmd.c:79-87 `CHECK_EVAL(xc, fc)`: counts the evaluation, keeps the best point in `x`, and returns the
/// result that ends the run, if any.
fn check_eval(stop: &mut NloptStopping, xc: &[f64], fc: f64, x: &mut [f64], minf: &mut f64, n: usize) -> Option<NloptResult> {
    stop.nevals += 1;
    if nlopt_stop_forced(stop) {
        return Some(NloptResult::ForcedStop);
    }
    if fc <= *minf {
        *minf = fc;
        x[..n].copy_from_slice(&xc[..n]);
        if *minf < stop.minf_max {
            return Some(NloptResult::MinfMaxReached);
        }
    }
    if nlopt_stop_evals(stop) {
        return Some(NloptResult::MaxevalReached);
    }
    if nlopt_stop_time(stop) {
        return Some(NloptResult::MaxtimeReached);
    }
    None
}

/// nldrmd.c:106-288 `nldrmd_minimize_(n, f, f_data, lb, ub, x, minf, xstep, stop, psi, scratch, fdiff)`:
/// `*minf` holds f(x) on entry; with `psi > 0` the run ends when the simplex diameter has shrunk by `psi`
/// (the subplex use) instead of the xtol / ftol tests. `scratch` has at least `(n+1)*(n+1) + 2*n` values.
#[allow(clippy::too_many_arguments)]
pub fn nldrmd_minimize_(
    n: usize,
    f: &mut NloptFunc<'_>,
    lb: &[f64],
    ub: &[f64],
    x: &mut [f64],
    minf: &mut f64,
    xstep: &[f64],
    stop: &mut NloptStopping,
    psi: f64,
    scratch: &mut [f64],
    fdiff: &mut f64,
) -> NloptResult {
    let w = n + 1;
    let (pts, rest) = scratch.split_at_mut(w * w);
    let (c, rest) = rest.split_at_mut(n);
    let xcur = &mut rest[..n];
    let mut t = RbTree::new();
    let ninv = 1.0 / n as f64;
    let ret: NloptResult; // nldrmd.c:120 `ret = NLOPT_SUCCESS`, assigned on every exit
    let mut init_diam = 0.0;

    nlopt_rb_tree_init(&mut t);

    *fdiff = HUGE_VAL;

    'done: {
        // initialize the simplex based on the starting xstep
        pts[1..1 + n].copy_from_slice(&x[..n]);
        pts[0] = *minf;
        if *minf < stop.minf_max {
            ret = NloptResult::MinfMaxReached;
            break 'done;
        }
        for i in 0..n {
            let o = (i + 1) * w;
            pts[o + 1..o + 1 + n].copy_from_slice(&x[..n]);
            pts[o + 1 + i] += xstep[i];
            if pts[o + 1 + i] > ub[i] {
                if ub[i] - x[i] > xstep[i].abs() * 0.1 {
                    pts[o + 1 + i] = ub[i];
                } else {
                    // ub is too close to pt, go in other direction
                    pts[o + 1 + i] = x[i] - xstep[i].abs();
                }
            }
            if pts[o + 1 + i] < lb[i] {
                if x[i] - lb[i] > xstep[i].abs() * 0.1 {
                    pts[o + 1 + i] = lb[i];
                } else {
                    // lb is too close to pt, go in other direction
                    pts[o + 1 + i] = x[i] + xstep[i].abs();
                    if pts[o + 1 + i] > ub[i] {
                        // go towards further of lb, ub
                        pts[o + 1 + i] = 0.5 * ((if ub[i] - x[i] > x[i] - lb[i] { ub[i] } else { lb[i] }) + x[i]);
                    }
                }
            }
            if close(pts[o + 1 + i], x[i]) {
                // nlopt_stop_msg: "starting step size led to simplex that was too small in dimension %d"
                ret = NloptResult::Failure;
                break 'done;
            }
            pts[o] = f(&pts[o + 1..o + 1 + n]);
            let pt: Vec<f64> = pts[o + 1..o + 1 + n].to_vec();
            if let Some(r) = check_eval(stop, &pt, pts[o], x, minf, n) {
                ret = r;
                break 'done;
            }
        }

        'restart: loop {
            for i in 0..n + 1 {
                let cmp = |a: usize, b: usize| simplex_compare(pts, n, a, b);
                nlopt_rb_tree_insert(&mut t, i, &cmp);
            }

            loop {
                let low = nlopt_rb_tree_min(&t).expect("non-empty simplex");
                let high = nlopt_rb_tree_max(&t).expect("non-empty simplex");
                let row_l = t.nodes[low].k;
                let row_h = t.nodes[high].k;
                let (ol, oh) = (row_l * w, row_h * w);
                let fl = pts[ol];
                let mut fh = pts[oh];
                let fr;

                *fdiff = fh - fl;

                if init_diam == 0.0 {
                    // initialize diam. for psi convergence test
                    for i in 0..n {
                        init_diam += (pts[ol + 1 + i] - pts[oh + 1 + i]).abs();
                    }
                }

                if psi <= 0.0 && nlopt_stop_ftol(stop, fl, fh) {
                    ret = NloptResult::FtolReached;
                    break 'done;
                }

                // compute centroid
                for v in c.iter_mut() {
                    *v = 0.0;
                }
                for i in 0..n + 1 {
                    if i != row_h {
                        for j in 0..n {
                            c[j] += pts[i * w + 1 + j];
                        }
                    }
                }
                for i in 0..n {
                    c[i] *= ninv;
                }

                // x convergence check: find xcur = max radius from centroid
                if n > 0 {
                    for v in xcur.iter_mut() {
                        *v = 0.0;
                    }
                }
                for i in 0..n + 1 {
                    for j in 0..n {
                        let dx = (pts[i * w + 1 + j] - c[j]).abs();
                        if dx > xcur[j] {
                            xcur[j] = dx;
                        }
                    }
                }
                for i in 0..n {
                    xcur[i] += c[i];
                }
                if psi > 0.0 {
                    let mut diam = 0.0;
                    for i in 0..n {
                        diam += (pts[ol + 1 + i] - pts[oh + 1 + i]).abs();
                    }
                    if diam < psi * init_diam {
                        ret = NloptResult::XtolReached;
                        break 'done;
                    }
                } else if nlopt_stop_x(stop, c, xcur) {
                    ret = NloptResult::XtolReached;
                    break 'done;
                }

                // reflection
                let xh: Vec<f64> = pts[oh + 1..oh + 1 + n].to_vec();
                if !reflectpt(n, xcur, c, ALPHA, &xh, lb, ub) {
                    ret = NloptResult::XtolReached;
                    break 'done;
                }
                fr = f(xcur);
                if let Some(r) = check_eval(stop, xcur, fr, x, minf, n) {
                    ret = r;
                    break 'done;
                }

                if fr < fl {
                    // new best point, expand simplex
                    let mut xnew = vec![0.0; n];
                    let ok = reflectpt(n, &mut xnew, c, GAMMA, &xh, lb, ub);
                    pts[oh + 1..oh + 1 + n].copy_from_slice(&xnew);
                    if !ok {
                        ret = NloptResult::XtolReached;
                        break 'done;
                    }
                    fh = f(&pts[oh + 1..oh + 1 + n]);
                    if let Some(r) = check_eval(stop, &xnew, fh, x, minf, n) {
                        ret = r;
                        break 'done;
                    }
                    if fh >= fr {
                        // expanding didn't improve
                        fh = fr;
                        pts[oh + 1..oh + 1 + n].copy_from_slice(xcur);
                    }
                } else if fr < pts[t.nodes[nlopt_rb_tree_pred(&t, Some(high)).expect("simplex of two or more")].k * w] {
                    // accept new point
                    pts[oh + 1..oh + 1 + n].copy_from_slice(xcur);
                    fh = fr;
                } else {
                    // new worst point, contract
                    let fc;
                    if !reflectpt(n, xcur, c, if fh <= fr { -BETA } else { BETA }, &xh, lb, ub) {
                        ret = NloptResult::XtolReached;
                        break 'done;
                    }
                    fc = f(xcur);
                    if let Some(r) = check_eval(stop, xcur, fc, x, minf, n) {
                        ret = r;
                        break 'done;
                    }
                    if fc < fr && fc < fh {
                        // successful contraction
                        pts[oh + 1..oh + 1 + n].copy_from_slice(xcur);
                        fh = fc;
                    } else {
                        // failed contraction, shrink simplex
                        nlopt_rb_tree_destroy(&mut t);
                        nlopt_rb_tree_init(&mut t);
                        let xl: Vec<f64> = pts[ol + 1..ol + 1 + n].to_vec();
                        for i in 0..n + 1 {
                            let o = i * w;
                            if i != row_l {
                                let old: Vec<f64> = pts[o + 1..o + 1 + n].to_vec();
                                let mut xnew = vec![0.0; n];
                                let ok = reflectpt(n, &mut xnew, &xl, -DELTA, &old, lb, ub);
                                pts[o + 1..o + 1 + n].copy_from_slice(&xnew);
                                if !ok {
                                    ret = NloptResult::XtolReached;
                                    break 'done;
                                }
                                pts[o] = f(&pts[o + 1..o + 1 + n]);
                                if let Some(r) = check_eval(stop, &xnew, pts[o], x, minf, n) {
                                    ret = r;
                                    break 'done;
                                }
                            }
                        }
                        continue 'restart;
                    }
                }

                pts[oh] = fh;
                let cmp = |a: usize, b: usize| simplex_compare(pts, n, a, b);
                nlopt_rb_tree_resort(&mut t, high, &cmp);
            }
        }
    }

    // done:
    nlopt_rb_tree_destroy(&mut t);
    ret
}

/// nldrmd.c:290-313 `nldrmd_minimize(n, f, f_data, lb, ub, x, minf, xstep, stop)`: `LN_NELDERMEAD`.
#[allow(clippy::too_many_arguments)]
pub fn nldrmd_minimize(
    n: usize,
    f: &mut NloptFunc<'_>,
    lb: &[f64],
    ub: &[f64],
    x: &mut [f64],
    minf: &mut f64,
    xstep: &[f64],
    stop: &mut NloptStopping,
) -> NloptResult {
    let mut fdiff = 0.0;
    *minf = f(&x[..n]);
    stop.nevals += 1;
    if nlopt_stop_forced(stop) {
        return NloptResult::ForcedStop;
    }
    if *minf < stop.minf_max {
        return NloptResult::MinfMaxReached;
    }
    if nlopt_stop_evals(stop) {
        return NloptResult::MaxevalReached;
    }
    if nlopt_stop_time(stop) {
        return NloptResult::MaxtimeReached;
    }
    let mut scratch = vec![0.0; (n + 1) * (n + 1) + 2 * n];
    nldrmd_minimize_(n, f, lb, ub, x, minf, xstep, stop, 0.0, &mut scratch, &mut fdiff)
}
