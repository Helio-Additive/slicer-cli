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
//! Port of the subplex path of NLopt 2.10.1 src/api/optimize.c: `nlopt_optimize` (the maximization
//! wrapper `f_max`, the elimination of fixed dimensions `elimdim_*`) and `nlopt_optimize_`'s prelude and
//! its `NLOPT_LN_NELDERMEAD` / `NLOPT_LN_SBPLX` case. The memoizing wrapper (optimize.c:486-506) applies to
//! COBYLA and TNEWTON only and is not on this path.

use super::nldrmd::nldrmd_minimize;
use super::options::{nlopt_set_default_initial_step, nlopt_set_force_stop, NloptOpt};
use super::sbplx::sbplx_minimize;
use super::stop::{nlopt_seconds, NloptStopping};
use super::{NloptAlgorithm, NloptFunc, NloptResult, HUGE_VAL};

/// optimize.c:289-296 `elimdim_dimension(n, lb, ub)`: the number of dimensions with `lb[i] != ub[i]`.
fn elimdim_dimension(n: usize, lb: &[f64], ub: &[f64]) -> usize {
    let mut n0 = 0;
    for i in 0..n {
        n0 += if lb[i] != ub[i] { 1 } else { 0 };
    }
    n0
}

/// optimize.c:298-305 `elimdim_shrink(n, v, lb, ub)`.
fn elimdim_shrink(n: usize, v: &mut [f64], lb: &[f64], ub: &[f64]) {
    let mut j = 0;
    for i in 0..n {
        if lb[i] != ub[i] {
            v[j] = v[i];
            j += 1;
        }
    }
}

/// optimize.c:307-323 `elimdim_expand(n, v, lb, ub)`, the inverse of `elimdim_shrink`.
fn elimdim_expand(n: usize, v: &mut [f64], lb: &[f64], ub: &[f64]) {
    if n > 0 {
        let mut j = elimdim_dimension(n, lb, ub) as isize - 1;
        let mut i = n - 1;
        while i > 0 {
            if lb[i] != ub[i] {
                v[i] = v[j as usize];
                j -= 1;
            } else {
                v[i] = lb[i];
            }
            i -= 1;
        }
        if lb[0] == ub[0] {
            v[0] = lb[0];
        }
    }
}

/// optimize.c:412-444 `elimdim_wrapcheck(opt)` for the two methods of this port.
fn elimdim_wrapcheck(opt: &NloptOpt) -> bool {
    if elimdim_dimension(opt.n, &opt.lb, &opt.ub) == opt.n {
        return false;
    }
    matches!(opt.algorithm, NloptAlgorithm::LnNeldermead | NloptAlgorithm::LnSbplx)
}

/// optimize.c:325-367 `elimdim_create(opt)`: a copy with the fixed dimensions removed from the bounds,
/// `xtol_abs` and `dx` (not from `x_weights`, as the C).
fn elimdim_create(opt: &NloptOpt) -> NloptOpt {
    let mut opt0 = opt.clone();
    opt0.n = elimdim_dimension(opt.n, &opt.lb, &opt.ub);
    elimdim_shrink(opt.n, &mut opt0.lb, &opt.lb, &opt.ub);
    elimdim_shrink(opt.n, &mut opt0.ub, &opt.lb, &opt.ub);
    if let Some(v) = opt0.xtol_abs.as_mut() {
        elimdim_shrink(opt.n, v, &opt.lb, &opt.ub);
    }
    if let Some(v) = opt0.dx.as_mut() {
        elimdim_shrink(opt.n, v, &opt.lb, &opt.ub);
    }
    opt0.lb.truncate(opt0.n);
    opt0.ub.truncate(opt0.n);
    if let Some(v) = opt0.xtol_abs.as_mut() {
        v.truncate(opt0.n);
    }
    if let Some(v) = opt0.dx.as_mut() {
        v.truncate(opt0.n);
    }
    opt0
}

/// optimize.c:514-575 and 878-896 `nlopt_optimize_(opt, x, minf)` for `LN_NELDERMEAD` / `LN_SBPLX`.
pub fn nlopt_optimize_(opt: &mut NloptOpt, f: &mut NloptFunc<'_>, x: &mut [f64], minf: &mut f64) -> NloptResult {
    let n = opt.n;
    if n == 0 {
        // trivial case: no degrees of freedom
        *minf = f(&x[..0]);
        return NloptResult::Success;
    }

    *minf = HUGE_VAL;

    // check bound constraints
    for i in 0..n {
        if opt.lb[i] > opt.ub[i] || x[i] < opt.lb[i] || x[i] > opt.ub[i] {
            // nlopt_set_errmsg(opt, "bounds %d fail %g <= %g <= %g", ...)
            return NloptResult::InvalidArgs;
        }
    }

    opt.numevals = 0;
    let mut stop = NloptStopping {
        n,
        minf_max: opt.stopval,
        ftol_rel: opt.ftol_rel,
        ftol_abs: opt.ftol_abs,
        xtol_rel: opt.xtol_rel,
        xtol_abs: opt.xtol_abs.clone(),
        x_weights: opt.x_weights.clone(),
        nevals: 0,
        maxeval: opt.maxeval,
        maxtime: opt.maxtime,
        start: nlopt_seconds(),
        force_stop: opt.force_stop.clone(),
    };

    // optimize.c:878-896
    let mut freedx = false;
    if opt.dx.is_none() {
        freedx = true;
        if nlopt_set_default_initial_step(opt, x) != NloptResult::Success {
            return NloptResult::OutOfMemory; // "failed to allocate initial step"
        }
    }
    let dx = opt.dx.clone().expect("initial step");
    let ret = if opt.algorithm == NloptAlgorithm::LnNeldermead {
        nldrmd_minimize(n, f, &opt.lb.clone(), &opt.ub.clone(), x, minf, &dx, &mut stop)
    } else {
        sbplx_minimize(n, f, &opt.lb.clone(), &opt.ub.clone(), x, minf, &dx, &mut stop)
    };
    opt.numevals = stop.nevals;
    if freedx {
        opt.dx = None;
    }
    ret
}

/// optimize.c:982-1075 `nlopt_optimize(opt, x, opt_f)` on the subplex path.
pub fn nlopt_optimize(opt: &mut NloptOpt, f: &mut NloptFunc<'_>, x: &mut [f64], opt_f: &mut f64) -> NloptResult {
    // reset stopping flag
    nlopt_set_force_stop(opt, 0);

    // for maximizing, just minimize the f_max wrapper (optimize.c:961-971), which flips the sign of everything
    let maximize = opt.maximize;
    if maximize {
        opt.stopval = -opt.stopval;
        opt.maximize = false;
        let mut f_max = |xv: &[f64]| -> f64 { -f(xv) };
        let ret = optimize_elim(opt, &mut f_max, x, opt_f);
        // restore original signs
        opt.maximize = maximize;
        opt.stopval = -opt.stopval;
        *opt_f = -*opt_f;
        ret
    } else {
        optimize_elim(opt, f, x, opt_f)
    }
}

/// optimize.c:1027-1049: possibly eliminate `lb == ub` dimensions, then `nlopt_optimize_`.
fn optimize_elim(opt: &mut NloptOpt, f: &mut NloptFunc<'_>, x: &mut [f64], opt_f: &mut f64) -> NloptResult {
    if elimdim_wrapcheck(opt) {
        let mut elim_opt = elimdim_create(opt);
        let (n, lb, ub) = (opt.n, opt.lb.clone(), opt.ub.clone());
        elimdim_shrink(n, x, &lb, &ub);
        let n0 = elim_opt.n;
        // optimize.c:245-268 elimdim_func: the full point from the reduced one, fixed dimensions at lb
        let mut xfull = vec![0.0; n];
        let mut elimdim_func = |x0: &[f64]| -> f64 {
            let mut j = 0;
            for i in 0..n {
                if lb[i] == ub[i] {
                    xfull[i] = lb[i];
                } else {
                    xfull[i] = x0[j];
                    j += 1;
                }
            }
            f(&xfull)
        };
        let ret = nlopt_optimize_(&mut elim_opt, &mut elimdim_func, &mut x[..n0], opt_f);
        opt.numevals = elim_opt.numevals;
        elimdim_expand(n, x, &lb, &ub);
        ret
    } else {
        nlopt_optimize_(opt, f, x, opt_f)
    }
}
