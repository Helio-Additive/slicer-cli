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
//! NLopt 2.10.1 as far as the arrangement reaches it: the subplex method (`NLOPT_LN_SBPLX`, sbplx.c) over
//! Nelder-Mead (nldrmd.c), with the options, the stopping rules and `nlopt_optimize` (api/options.c, util/stop.c,
//! api/optimize.c), one Rust file per C file. The engines link NLopt as a library; libnest2d's wrapper of it is
//! `arrange/nlopt_optimizer.rs` of the crate `libslic3r`.

pub mod nldrmd;
pub mod optimize;
pub mod options;
pub mod qsort_r;
pub mod redblack;
pub mod sbplx;
pub mod stop;

/// nlopt.h `nlopt_result`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NloptResult {
    Failure = -1,
    InvalidArgs = -2,
    OutOfMemory = -3,
    RoundoffLimited = -4,
    ForcedStop = -5,
    Success = 1,
    StopvalReached = 2,
    FtolReached = 3,
    XtolReached = 4,
    MaxevalReached = 5,
    MaxtimeReached = 6,
}

impl NloptResult {
    /// nlopt.h: `NLOPT_MINF_MAX_REACHED = NLOPT_STOPVAL_REACHED`.
    #[allow(non_upper_case_globals)]
    pub const MinfMaxReached: NloptResult = NloptResult::StopvalReached;

    pub fn code(self) -> i32 {
        self as i32
    }
}

/// nlopt.h `nlopt_algorithm`: the two methods of nldrmd.c / sbplx.c.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NloptAlgorithm {
    LnNeldermead,
    LnSbplx,
}

/// C's `HUGE_VAL`.
pub const HUGE_VAL: f64 = f64::INFINITY;

/// The objective function `nlopt_func` without a gradient: `f(x)` with `x.len() == n`.
pub type NloptFunc<'a> = dyn FnMut(&[f64]) -> f64 + 'a;
