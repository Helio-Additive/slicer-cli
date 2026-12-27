// libnest2d (BambuStudio src/libnest2d, LGPLv3) drives NLopt here; NLopt: Copyright (c) 2007-2014 Massachusetts Institute of Technology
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
//! Port of libnest2d's `NloptOptimizer` (optimizers/nlopt/nlopt_boilerplate.hpp:35-198) with the method of
//! optimizers/nlopt/subplex.hpp (`TOptimizer<Method::L_SUBPLEX>` = `NLOPT_LN_SBPLX`) and the
//! `StopCriteria` of optimizer.hpp:96-116: the settings it hands to NLopt and the result it returns.

use nlopt_min::optimize::nlopt_optimize;
use nlopt_min::options::{
    nlopt_create, nlopt_set_ftol_abs, nlopt_set_ftol_rel, nlopt_set_lower_bounds, nlopt_set_max_objective, nlopt_set_maxeval,
    nlopt_set_min_objective, nlopt_set_stopval, nlopt_set_upper_bounds,
};
use nlopt_min::{NloptAlgorithm, NloptResult};

/// optimizer.hpp:96-116 `struct StopCriteria`.
///
/// `optimize_min` / `optimize_max` (optimizer.hpp:152-198) set `dir` and call `optimize`.
pub struct StopCriteria {
    pub absolute_score_difference: f64,
    pub relative_score_difference: f64,
    pub stop_score: f64,
    pub stop_condition: Box<dyn Fn() -> bool>,
    pub max_iterations: u32,
}

impl Default for StopCriteria {
    fn default() -> Self {
        StopCriteria {
            absolute_score_difference: f64::NAN,
            relative_score_difference: f64::NAN,
            stop_score: f64::NAN,
            stop_condition: Box::new(|| false),
            max_iterations: 0,
        }
    }
}

/// optimizer.hpp:29-38 `class Bound<double>`: an interval of possible input values; the default is
/// `limits<double>` (optimizer.hpp:18-27: minus and plus infinity).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bound {
    min_: f64,
    max_: f64,
}

impl Default for Bound {
    fn default() -> Self {
        Bound { min_: f64::NEG_INFINITY, max_: f64::INFINITY }
    }
}

impl Bound {
    pub fn new(min: f64, max: f64) -> Self {
        Bound { min_: min, max_: max }
    }
    pub fn min(&self) -> f64 {
        self.min_
    }
    pub fn max(&self) -> f64 {
        self.max_
    }
}

/// optimizer.hpp:44-45 `bound(min, max)`.
pub fn bound(min: f64, max: f64) -> Bound {
    Bound::new(min, max)
}

/// optimizer.hpp `enum class OptDir`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OptDir {
    Min,
    Max,
}

/// optimizer.hpp `struct Result`: the result code (`nlopt::result`, or `FORCED_STOP` when the optimizer
/// threw `nlopt::forced_stop`), the optimum and its score.
#[derive(Debug, Clone, PartialEq)]
pub struct OptResult {
    pub resultcode: i32,
    pub optimum: Vec<f64>,
    pub score: f64,
}

/// nlopt_boilerplate.hpp:35-198 `class NloptOptimizer`.
pub struct NloptOptimizer {
    pub alg: NloptAlgorithm,
    pub stopcr: StopCriteria,
    pub dir: OptDir,
}

impl NloptOptimizer {
    /// subplex.hpp: `TOptimizer<Method::L_SUBPLEX>(const StopCriteria&)`.
    pub fn subplex(stopcr: StopCriteria) -> Self {
        NloptOptimizer { alg: NloptAlgorithm::LnSbplx, stopcr, dir: OptDir::Min }
    }

    /// nlopt_boilerplate.hpp:120-188 `optimize(func, initvals, bounds...)`: one bound per argument
    /// (`Bound::default()` for optimizer.hpp:162-169's overload without bounds). An NLopt failure code other than a forced stop makes the C++ wrapper throw (nlopt.hpp
    /// `mythrow`), which libnest2d does not catch; it is returned here as the code.
    pub fn optimize(&mut self, func: &mut dyn FnMut(&[f64]) -> f64, initvals: &[f64], bounds: &[Bound]) -> OptResult {
        let n = initvals.len();
        let lower_bounds: Vec<f64> = bounds.iter().map(|b| b.min()).collect();
        let upper_bounds: Vec<f64> = bounds.iter().map(|b| b.max()).collect();
        let mut opt = nlopt_create(self.alg, n);
        nlopt_set_lower_bounds(&mut opt, &lower_bounds);
        nlopt_set_upper_bounds(&mut opt, &upper_bounds);

        let abs_diff = self.stopcr.absolute_score_difference;
        let rel_diff = self.stopcr.relative_score_difference;
        let stopval = self.stopcr.stop_score;
        if !abs_diff.is_nan() {
            nlopt_set_ftol_abs(&mut opt, abs_diff);
        }
        if !rel_diff.is_nan() {
            nlopt_set_ftol_rel(&mut opt, rel_diff);
        }
        if !stopval.is_nan() {
            nlopt_set_stopval(&mut opt, stopval);
        }
        if self.stopcr.max_iterations > 0 {
            nlopt_set_maxeval(&mut opt, self.stopcr.max_iterations as i32);
        }

        let mut initvals_ = initvals.to_vec();
        // nlopt_boilerplate.hpp:166-172
        match self.dir {
            OptDir::Min => nlopt_set_min_objective(&mut opt),
            OptDir::Max => nlopt_set_max_objective(&mut opt),
        };
        let force = opt.force_stop.clone();
        let stop_condition = &self.stopcr.stop_condition;
        // nlopt_boilerplate.hpp:97-118 optfunc
        let mut optfunc = |params: &[f64]| -> f64 {
            if stop_condition() {
                force.set(1); // opt_.force_stop()
            }
            func(params)
        };
        let mut score = 0.0;
        let rescode = nlopt_optimize(&mut opt, &mut optfunc, &mut initvals_, &mut score);
        let resultcode = if rescode == NloptResult::ForcedStop { NloptResult::ForcedStop.code() } else { rescode.code() };
        OptResult { resultcode, optimum: initvals_, score }
    }
}
