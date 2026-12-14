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
//! Port of NLopt 2.10.1 src/util/stop.c: the stopping criteria (`nlopt_stopping`, nlopt-util.h:79-91).
//! 2.5.0 differs in `nlopt_stop_x` / `nlopt_stop_dx` / `nlopt_stop_xs`: a per-coordinate
//! `relstop(oldx, x, xtol_rel, xtol_abs[i])` where 2.10.1 tests the weighted L1 norms and then
//! `xtol_abs` (which may be absent). With no xtol set (libnest2d's case) both never stop on x.

use std::cell::Cell;
use std::rc::Rc;

/// nlopt-util.h:79-91 `nlopt_stopping`. `nevals_p` is the counter itself (the optimizer copies it back to
/// `opt->numevals`), `force_stop` a cell an objective can set (`nlopt_force_stop`).
#[derive(Debug, Clone)]
pub struct NloptStopping {
    pub n: usize,
    pub minf_max: f64,
    pub ftol_rel: f64,
    pub ftol_abs: f64,
    pub xtol_rel: f64,
    pub xtol_abs: Option<Vec<f64>>,
    pub x_weights: Option<Vec<f64>>,
    pub nevals: i32,
    pub maxeval: i32,
    pub maxtime: f64,
    pub start: f64,
    pub force_stop: Rc<Cell<i32>>,
}

/// stop.c:32-35 `sc(x, smin, smax)`.
#[inline]
fn sc(x: f64, smin: f64, smax: f64) -> f64 {
    smin + x * (smax - smin)
}

/// stop.c:37-57 `vector_norm(n, vec, w, scale_min, scale_max)`.
fn vector_norm(n: usize, vec: &[f64], w: Option<&[f64]>, scale_min: Option<&[f64]>, scale_max: Option<&[f64]>) -> f64 {
    let mut ret = 0.0;
    if let (Some(smin), Some(smax)) = (scale_min, scale_max) {
        if let Some(w) = w {
            for i in 0..n {
                ret += w[i] * sc(vec[i], smin[i], smax[i]).abs();
            }
        } else {
            for i in 0..n {
                ret += sc(vec[i], smin[i], smax[i]).abs();
            }
        }
    } else if let Some(w) = w {
        for i in 0..n {
            ret += w[i] * vec[i].abs();
        }
    } else {
        for i in 0..n {
            ret += vec[i].abs();
        }
    }
    ret
}

/// stop.c:59-79 `diff_norm(n, x, oldx, w, scale_min, scale_max)`.
fn diff_norm(n: usize, x: &[f64], oldx: &[f64], w: Option<&[f64]>, scale_min: Option<&[f64]>, scale_max: Option<&[f64]>) -> f64 {
    let mut ret = 0.0;
    if let (Some(smin), Some(smax)) = (scale_min, scale_max) {
        if let Some(w) = w {
            for i in 0..n {
                ret += w[i] * (sc(x[i], smin[i], smax[i]) - sc(oldx[i], smin[i], smax[i])).abs();
            }
        } else {
            for i in 0..n {
                ret += (sc(x[i], smin[i], smax[i]) - sc(oldx[i], smin[i], smax[i])).abs();
            }
        }
    } else if let Some(w) = w {
        for i in 0..n {
            ret += w[i] * (x[i] - oldx[i]).abs();
        }
    } else {
        for i in 0..n {
            ret += (x[i] - oldx[i]).abs();
        }
    }
    ret
}

/// stop.c:81-86 `relstop(vold, vnew, reltol, abstol)`.
fn relstop(vold: f64, vnew: f64, reltol: f64, abstol: f64) -> bool {
    if nlopt_isinf(vold) {
        return false;
    }
    (vnew - vold).abs() < abstol || (vnew - vold).abs() < reltol * (vnew.abs() + vold.abs()) * 0.5 || (reltol > 0.0 && vnew == vold)
    // catch vnew == vold == 0
}

/// stop.c:88-91 `nlopt_stop_ftol(s, f, oldf)`.
pub fn nlopt_stop_ftol(s: &NloptStopping, f: f64, oldf: f64) -> bool {
    relstop(oldf, f, s.ftol_rel, s.ftol_abs)
}

/// stop.c:93-96 `nlopt_stop_f(s, f, oldf)`.
pub fn nlopt_stop_f(s: &NloptStopping, f: f64, oldf: f64) -> bool {
    f <= s.minf_max || nlopt_stop_ftol(s, f, oldf)
}

/// stop.c:98-108 `nlopt_stop_x(s, x, oldx)`.
pub fn nlopt_stop_x(s: &NloptStopping, x: &[f64], oldx: &[f64]) -> bool {
    let w = s.x_weights.as_deref();
    if diff_norm(s.n, x, oldx, w, None, None) < s.xtol_rel * vector_norm(s.n, x, w, None, None) {
        return true;
    }
    let Some(xtol_abs) = s.xtol_abs.as_deref() else { return false };
    for i in 0..s.n {
        if (x[i] - oldx[i]).abs() >= xtol_abs[i] {
            return false;
        }
    }
    true
}

/// stop.c:110-120 `nlopt_stop_dx(s, x, dx)`.
pub fn nlopt_stop_dx(s: &NloptStopping, x: &[f64], dx: &[f64]) -> bool {
    let w = s.x_weights.as_deref();
    if vector_norm(s.n, dx, w, None, None) < s.xtol_rel * vector_norm(s.n, x, w, None, None) {
        return true;
    }
    let Some(xtol_abs) = s.xtol_abs.as_deref() else { return false };
    for i in 0..s.n {
        if dx[i].abs() >= xtol_abs[i] {
            return false;
        }
    }
    true
}

/// stop.c:124-134 `nlopt_stop_xs(s, xs, oldxs, scale_min, scale_max)`.
pub fn nlopt_stop_xs(s: &NloptStopping, xs: &[f64], oldxs: &[f64], scale_min: &[f64], scale_max: &[f64]) -> bool {
    let w = s.x_weights.as_deref();
    if diff_norm(s.n, xs, oldxs, w, Some(scale_min), Some(scale_max)) < s.xtol_rel * vector_norm(s.n, xs, w, Some(scale_min), Some(scale_max)) {
        return true;
    }
    let Some(xtol_abs) = s.xtol_abs.as_deref() else { return false };
    for i in 0..s.n {
        if (sc(xs[i], scale_min[i], scale_max[i]) - sc(oldxs[i], scale_min[i], scale_max[i])).abs() >= xtol_abs[i] {
            return false;
        }
    }
    true
}

/// stop.c:136-139 `nlopt_stop_evals(s)`.
pub fn nlopt_stop_evals(s: &NloptStopping) -> bool {
    s.maxeval > 0 && s.nevals >= s.maxeval
}

/// timer.c `nlopt_seconds()`: wall-clock seconds.
pub fn nlopt_seconds() -> f64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

/// stop.c:141-144 `nlopt_stop_time_(start, maxtime)`.
pub fn nlopt_stop_time_(start: f64, maxtime: f64) -> bool {
    maxtime > 0.0 && nlopt_seconds() - start >= maxtime
}

/// stop.c:146-149 `nlopt_stop_time(s)`.
pub fn nlopt_stop_time(s: &NloptStopping) -> bool {
    nlopt_stop_time_(s.start, s.maxtime)
}

/// stop.c:151-154 `nlopt_stop_evalstime(stop)`.
pub fn nlopt_stop_evalstime(stop: &NloptStopping) -> bool {
    nlopt_stop_evals(stop) || nlopt_stop_time(stop)
}

/// stop.c:156-159 `nlopt_stop_forced(stop)`.
pub fn nlopt_stop_forced(stop: &NloptStopping) -> bool {
    stop.force_stop.get() != 0
}

/// stop.c:219-229 `nlopt_isinf(x)`.
pub fn nlopt_isinf(x: f64) -> bool {
    x.abs() >= f64::INFINITY * 0.99 || x.is_infinite()
}

/// stop.c:241-252 `nlopt_istiny(x)`: zero or subnormal.
pub fn nlopt_istiny(x: f64) -> bool {
    if x == 0.0 {
        true
    } else {
        x.is_subnormal()
    }
}
