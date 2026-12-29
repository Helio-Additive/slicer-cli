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
//! Port of NLopt 2.10.1 src/algs/neldermead/sbplx.c: Rowan's subplex method (`LN_SBPLX`), Nelder-Mead on
//! subspaces of the coordinates sorted by the size of their last change. 2.5.0 differs in the unused
//! `fprev` and in reading `stop->xtol_abs[j]` without the null check (sbplx.c:198): the same iterates.

use super::nldrmd::nldrmd_minimize_;
use super::qsort_r::nlopt_qsort_r;
use super::stop::{nlopt_stop_evals, nlopt_stop_forced, nlopt_stop_ftol, nlopt_stop_time, nlopt_stop_x, NloptStopping};
use super::{NloptFunc, NloptResult, HUGE_VAL};

/// sbplx.c:31-32 subplex strategy constants.
const PSI: f64 = 0.25;
const OMEGA: f64 = 0.1;
const NSMIN: usize = 2;
const NSMAX: usize = 5;

/// sbplx.c:37-43 `p_compare(dx, i, j)`: by decreasing `|dx|`.
fn p_compare(dx: &[f64], i: i32, j: i32) -> i32 {
    let dxi = dx[i as usize].abs();
    let dxj = dx[j as usize].abs();
    if dxi > dxj {
        -1
    } else if dxi < dxj {
        1
    } else {
        0
    }
}

/// sbplx.c:66-237 `sbplx_minimize(n, f, f_data, lb, ub, x, minf, xstep0, stop)`.
#[allow(clippy::too_many_arguments)]
pub fn sbplx_minimize(
    n: usize,
    f: &mut NloptFunc<'_>,
    lb: &[f64],
    ub: &[f64],
    x: &mut [f64],
    minf: &mut f64,
    xstep0: &[f64],
    stop: &mut NloptStopping,
) -> NloptResult {
    let mut ret;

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

    // sbplx.c:86-93: the work arrays
    let mut xstep = xstep0[..n].to_vec();
    let mut xprev = vec![0.0; n];
    let mut dx = vec![0.0; n];
    let mut xs = vec![0.0; NSMAX];
    let mut xsstep = vec![0.0; NSMAX];
    let mut lbs = vec![0.0; NSMAX];
    let mut ubs = vec![0.0; NSMAX];
    let mut scratch = vec![0.0; (NSMAX + 1) * (NSMAX + 1) + 2 * NSMAX];
    // permuted indices of x sorted by decreasing magnitude |dx|
    let mut p: Vec<i32> = vec![0; n];

    loop {
        let mut normi = 0.0;
        let mut normdx = 0.0;
        let mut ns;
        let mut nsubs = 0;
        let mut fdiff = 0.0;
        let mut fdiff_max = 0.0;

        xprev.copy_from_slice(&x[..n]);

        // sort indices into the progress vector dx by decreasing order of magnitude |dx|
        for (i, v) in p.iter_mut().enumerate() {
            *v = i as i32;
        }
        nlopt_qsort_r(&mut p, &|i, j| p_compare(&dx, i, j));

        // find the subspaces, and perform nelder-mead on each one
        for i in 0..n {
            normdx += dx[i].abs(); // L1 norm
        }
        let mut i = 0usize;
        while i + NSMIN < n {
            // find subspace starting at index i
            let mut ns_goodness = -HUGE_VAL;
            let mut norm = normi;
            let nk = if i + NSMAX > n { n } else { i + NSMAX }; // max k for this subspace
            for k in i..i + NSMIN - 1 {
                norm += dx[p[k] as usize].abs();
            }
            ns = NSMIN;
            for k in i + NSMIN - 1..nk {
                let goodness;
                norm += dx[p[k] as usize].abs();
                // remaining subspaces must be big enough to partition
                if n - (k + 1) < NSMIN {
                    continue;
                }
                // maximize figure of merit defined by Rowan thesis: look for sudden drops in average |dx|
                if k + 1 < n {
                    goodness = norm / (k + 1) as f64 - (normdx - norm) / (n - (k + 1)) as f64;
                } else {
                    goodness = normdx / n as f64;
                }
                if goodness > ns_goodness {
                    ns_goodness = goodness;
                    ns = (k + 1) - i;
                }
            }
            for k in i..i + ns {
                normi += dx[p[k] as usize].abs();
            }
            // do nelder-mead on subspace of dimension ns starting w/i
            let is = i;
            for k in i..i + ns {
                xs[k - i] = x[p[k] as usize];
                xsstep[k - i] = xstep[p[k] as usize];
                lbs[k - i] = lb[p[k] as usize];
                ubs[k - i] = ub[p[k] as usize];
            }
            nsubs += 1;
            ret = run_subspace(n, ns, is, &p, f, x, &lbs, &ubs, &mut xs, minf, &xsstep, stop, &mut scratch, &mut fdiff);
            if fdiff > fdiff_max {
                fdiff_max = fdiff;
            }
            for k in i..i + ns {
                x[p[k] as usize] = xs[k - i];
            }
            if ret == NloptResult::Failure {
                return NloptResult::XtolReached;
            }
            if ret != NloptResult::XtolReached {
                return ret;
            }
            i += ns;
        }
        // nelder-mead on last subspace
        ns = n - i;
        let is = i;
        while i < n {
            xs[i - is] = x[p[i] as usize];
            xsstep[i - is] = xstep[p[i] as usize];
            lbs[i - is] = lb[p[i] as usize];
            ubs[i - is] = ub[p[i] as usize];
            i += 1;
        }
        nsubs += 1;
        ret = run_subspace(n, ns, is, &p, f, x, &lbs, &ubs, &mut xs, minf, &xsstep, stop, &mut scratch, &mut fdiff);
        if fdiff > fdiff_max {
            fdiff_max = fdiff;
        }
        for i in is..n {
            x[p[i] as usize] = xs[i - is];
        }
        if ret == NloptResult::Failure {
            return NloptResult::XtolReached;
        }
        if ret != NloptResult::XtolReached {
            return ret;
        }

        // termination tests:
        if nlopt_stop_ftol(stop, *minf, *minf + fdiff_max) {
            return NloptResult::FtolReached;
        }
        if nlopt_stop_x(stop, &x[..n], &xprev) {
            // as explained in Rowan's thesis, it is important to check |xstep| as well as |x-xprev|, since
            // if the step size is too large (in early iterations), the inner Nelder-Mead may not make much
            // progress
            let mut j = 0;
            while j < n {
                let xtol_abs_j = match stop.xtol_abs.as_deref() {
                    Some(a) => a[j],
                    None => 0.0,
                };
                if xstep[j].abs() * PSI > xtol_abs_j && xstep[j].abs() * PSI > stop.xtol_rel * x[j].abs() {
                    break;
                }
                j += 1;
            }
            if j == n {
                return NloptResult::XtolReached;
            }
        }

        // compute change in optimal point
        for i in 0..n {
            dx[i] = x[i] - xprev[i];
        }

        // setting stepsizes
        {
            let mut scale;
            if nsubs == 1 {
                scale = PSI;
            } else {
                let mut stepnorm = 0.0;
                let mut dxnorm = 0.0;
                for i in 0..n {
                    stepnorm += xstep[i].abs();
                    dxnorm += dx[i].abs();
                }
                scale = dxnorm / stepnorm;
                if scale < OMEGA {
                    scale = OMEGA;
                }
                if scale > 1.0 / OMEGA {
                    scale = 1.0 / OMEGA;
                }
            }
            for i in 0..n {
                xstep[i] = if dx[i] == 0.0 { -(xstep[i] * scale) } else { (xstep[i] * scale).copysign(dx[i]) };
            }
        }
    }
}

/// sbplx.c:139-140 / 162-163: `nldrmd_minimize_` on the subspace `p[is..is+ns]` through sbplx.c:54-64's
/// `subspace_func`, which writes the subspace point into the full `x` and evaluates `f` there.
#[allow(clippy::too_many_arguments)]
fn run_subspace(
    n: usize,
    ns: usize,
    is: usize,
    p: &[i32],
    f: &mut NloptFunc<'_>,
    x: &mut [f64],
    lbs: &[f64],
    ubs: &[f64],
    xs: &mut [f64],
    minf: &mut f64,
    xsstep: &[f64],
    stop: &mut NloptStopping,
    scratch: &mut [f64],
    fdiff: &mut f64,
) -> NloptResult {
    // sbplx.c:54-64 subspace_func
    let mut subspace_func = |xs_: &[f64]| -> f64 {
        for i in is..is + ns {
            x[p[i] as usize] = xs_[i - is];
        }
        f(&x[..n])
    };
    nldrmd_minimize_(ns, &mut subspace_func, lbs, ubs, xs, minf, xsstep, stop, PSI, scratch, fdiff)
}
