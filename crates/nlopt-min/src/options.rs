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
//! Port of the parts of NLopt 2.10.1 src/api/options.c that libnest2d's settings reach: `nlopt_create`'s
//! defaults, the bounds, the tolerances, `maxeval`, the initial step and its default heuristic. (2.5.0's
//! `nlopt_set_default_initial_step` is the same; its `xtol_abs` defaults to an array of zeros where 2.10.1
//! leaves it absent.)

use super::stop::{nlopt_isinf, nlopt_istiny};
use super::{NloptAlgorithm, NloptResult, HUGE_VAL};
use std::cell::Cell;
use std::rc::Rc;

/// nlopt-internal.h `struct nlopt_opt_s`, the fields the subplex path uses.
#[derive(Debug, Clone)]
pub struct NloptOpt {
    pub algorithm: NloptAlgorithm,
    pub n: usize,
    pub lb: Vec<f64>,
    pub ub: Vec<f64>,
    pub maximize: bool,
    pub stopval: f64,
    pub ftol_rel: f64,
    pub ftol_abs: f64,
    pub xtol_rel: f64,
    pub xtol_abs: Option<Vec<f64>>,
    pub x_weights: Option<Vec<f64>>,
    pub maxeval: i32,
    pub maxtime: f64,
    pub numevals: i32,
    pub force_stop: Rc<Cell<i32>>,
    pub dx: Option<Vec<f64>>,
}

/// options.c:69-125 `nlopt_create(algorithm, n)`.
pub fn nlopt_create(algorithm: NloptAlgorithm, n: usize) -> NloptOpt {
    let mut opt = NloptOpt {
        algorithm,
        n,
        lb: vec![0.0; n],
        ub: vec![0.0; n],
        maximize: false,
        stopval: -HUGE_VAL,
        ftol_rel: 0.0,
        ftol_abs: 0.0,
        xtol_rel: 0.0,
        xtol_abs: None,
        x_weights: None,
        maxeval: 0,
        maxtime: 0.0,
        numevals: 0,
        force_stop: Rc::new(Cell::new(0)),
        dx: None,
    };
    if n > 0 {
        nlopt_set_lower_bounds1(&mut opt, -HUGE_VAL);
        nlopt_set_upper_bounds1(&mut opt, HUGE_VAL);
    }
    opt
}

/// options.c:368-381 `nlopt_set_lower_bounds(opt, lb)`: a range of subnormal width collapses to `ub`.
pub fn nlopt_set_lower_bounds(opt: &mut NloptOpt, lb: &[f64]) -> NloptResult {
    if opt.n > 0 {
        opt.lb.copy_from_slice(&lb[..opt.n]);
    }
    for i in 0..opt.n {
        if opt.lb[i] < opt.ub[i] && nlopt_istiny(opt.ub[i] - opt.lb[i]) {
            opt.lb[i] = opt.ub[i];
        }
    }
    NloptResult::Success
}

/// options.c:383-396 `nlopt_set_lower_bounds1(opt, lb)`.
pub fn nlopt_set_lower_bounds1(opt: &mut NloptOpt, lb: f64) -> NloptResult {
    for i in 0..opt.n {
        opt.lb[i] = lb;
        if opt.lb[i] < opt.ub[i] && nlopt_istiny(opt.ub[i] - opt.lb[i]) {
            opt.lb[i] = opt.ub[i];
        }
    }
    NloptResult::Success
}

/// options.c:422-435 `nlopt_set_upper_bounds(opt, ub)`: a range of subnormal width collapses to `lb`.
pub fn nlopt_set_upper_bounds(opt: &mut NloptOpt, ub: &[f64]) -> NloptResult {
    if opt.n > 0 {
        opt.ub.copy_from_slice(&ub[..opt.n]);
    }
    for i in 0..opt.n {
        if opt.lb[i] < opt.ub[i] && nlopt_istiny(opt.ub[i] - opt.lb[i]) {
            opt.ub[i] = opt.lb[i];
        }
    }
    NloptResult::Success
}

/// options.c:437-450 `nlopt_set_upper_bounds1(opt, ub)`.
pub fn nlopt_set_upper_bounds1(opt: &mut NloptOpt, ub: f64) -> NloptResult {
    for i in 0..opt.n {
        opt.ub[i] = ub;
        if opt.lb[i] < opt.ub[i] && nlopt_istiny(opt.ub[i] - opt.lb[i]) {
            opt.ub[i] = opt.lb[i];
        }
    }
    NloptResult::Success
}

/// options.c:322-337 `nlopt_set_precond_min_objective` (via `nlopt_set_min_objective`, :339-342): minimize; an
/// infinite positive stopval (the maximization default) becomes `-HUGE_VAL`. The objective itself is
/// passed to `nlopt_optimize`.
pub fn nlopt_set_min_objective(opt: &mut NloptOpt) -> NloptResult {
    opt.maximize = false;
    if nlopt_isinf(opt.stopval) && opt.stopval > 0.0 {
        opt.stopval = -HUGE_VAL; // switch default from max to min
    }
    NloptResult::Success
}

/// options.c:344-359 `nlopt_set_precond_max_objective` (via `nlopt_set_max_objective`, :361-364): maximize; an
/// infinite negative stopval (the minimization default) becomes `+HUGE_VAL`.
pub fn nlopt_set_max_objective(opt: &mut NloptOpt) -> NloptResult {
    opt.maximize = true;
    if nlopt_isinf(opt.stopval) && opt.stopval < 0.0 {
        opt.stopval = HUGE_VAL; // switch default from min to max
    }
    NloptResult::Success
}

/// options.c:813-816 `nlopt_force_stop(opt)`: `nlopt_set_force_stop(opt, 1)`.
pub fn nlopt_force_stop(opt: &mut NloptOpt) -> NloptResult {
    nlopt_set_force_stop(opt, 1)
}

/// options.c `GETSET(stopval, double, stopval)`.
pub fn nlopt_set_stopval(opt: &mut NloptOpt, stopval: f64) -> NloptResult {
    opt.stopval = stopval;
    NloptResult::Success
}

/// options.c `GETSET(ftol_rel, double, ftol_rel)`.
pub fn nlopt_set_ftol_rel(opt: &mut NloptOpt, ftol_rel: f64) -> NloptResult {
    opt.ftol_rel = ftol_rel;
    NloptResult::Success
}

/// options.c `GETSET(ftol_abs, double, ftol_abs)`.
pub fn nlopt_set_ftol_abs(opt: &mut NloptOpt, ftol_abs: f64) -> NloptResult {
    opt.ftol_abs = ftol_abs;
    NloptResult::Success
}

/// options.c `GETSET(xtol_rel, double, xtol_rel)`.
pub fn nlopt_set_xtol_rel(opt: &mut NloptOpt, xtol_rel: f64) -> NloptResult {
    opt.xtol_rel = xtol_rel;
    NloptResult::Success
}

/// options.c `GETSET(maxeval, int, maxeval)`.
pub fn nlopt_set_maxeval(opt: &mut NloptOpt, maxeval: i32) -> NloptResult {
    opt.maxeval = maxeval;
    NloptResult::Success
}

/// options.c `nlopt_set_force_stop(opt, force_stop)` (no child optimizer on this path).
pub fn nlopt_set_force_stop(opt: &mut NloptOpt, force_stop: i32) -> NloptResult {
    opt.force_stop.set(force_stop);
    NloptResult::Success
}

/// options.c:854-870 `nlopt_set_initial_step1(opt, dx)`.
pub fn nlopt_set_initial_step1(opt: &mut NloptOpt, dx: f64) -> NloptResult {
    if dx == 0.0 {
        return NloptResult::InvalidArgs; // "zero step size"
    }
    if opt.dx.is_none() && opt.n > 0 {
        opt.dx = Some(vec![0.0; opt.n]);
    }
    if let Some(d) = opt.dx.as_mut() {
        for v in d.iter_mut() {
            *v = dx;
        }
    }
    NloptResult::Success
}

/// options.c:912-957 `nlopt_set_default_initial_step(opt, x)`: crude heuristics for the initial step of the
/// derivative-free methods.
pub fn nlopt_set_default_initial_step(opt: &mut NloptOpt, x: &[f64]) -> NloptResult {
    if opt.dx.is_none() && nlopt_set_initial_step1(opt, 1.0) == NloptResult::OutOfMemory {
        return NloptResult::OutOfMemory;
    }
    let (lb, ub) = (opt.lb.clone(), opt.ub.clone());
    let dx = opt.dx.as_mut().expect("initial step allocated");
    for i in 0..opt.n {
        let mut step = HUGE_VAL;

        if !nlopt_isinf(ub[i]) && !nlopt_isinf(lb[i]) && (ub[i] - lb[i]) * 0.25 < step && ub[i] > lb[i] {
            step = (ub[i] - lb[i]) * 0.25;
        }
        if !nlopt_isinf(ub[i]) && ub[i] - x[i] < step && ub[i] > x[i] {
            step = (ub[i] - x[i]) * 0.75;
        }
        if !nlopt_isinf(lb[i]) && x[i] - lb[i] < step && x[i] > lb[i] {
            step = (x[i] - lb[i]) * 0.75;
        }

        if nlopt_isinf(step) {
            if !nlopt_isinf(ub[i]) && (ub[i] - x[i]).abs() < step.abs() {
                step = (ub[i] - x[i]) * 1.1;
            }
            if !nlopt_isinf(lb[i]) && (x[i] - lb[i]).abs() < step.abs() {
                step = (x[i] - lb[i]) * 1.1;
            }
        }
        if nlopt_isinf(step) || nlopt_istiny(step) {
            step = x[i];
        }
        if nlopt_isinf(step) || step == 0.0 {
            step = 1.0;
        }

        dx[i] = step;
    }
    NloptResult::Success
}
