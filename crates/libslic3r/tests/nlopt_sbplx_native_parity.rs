//! Native parity of crate::nlopt (NLopt 2.10.1's subplex chain and libnest2d's NloptOptimizer) against
//! traces the Homebrew NLopt 2.10.1 library wrote on macOS arm64 (tests/data/nlopt_sbplx):
//! - v.txt (gen.cpp): LN_SBPLX as libnest2d's placer drives it, 200 cases;
//! - v2.txt (gen2.cpp): LN_SBPLX and LN_NELDERMEAD with n = 1..8, bounds, starts on a bound, fixed
//!   dimensions, maximization, stopval, ftol_abs, xtol_rel and forced stops (420 cases), and 300 runs of
//!   libnest2d's TOptimizer<Method::L_SUBPLEX> with bounds and a stop_condition;
//! - v3.txt (gen3.cpp): edge cases (infinite and one-sided bounds, a range too narrow for the first
//!   simplex, a subnormal-width range, a start outside the bounds, lb > ub, stopval at once), 400 cases;
//! - qs.txt (qsort_probe.cpp): the index sort of sbplx by the macOS system qsort_r and by NLopt's
//!   qsort_r_fallback.
//! Every evaluation point and value, the result code, the minimum, the optimum and the evaluation count
//! compare bit for bit. Not checked: Linux and Windows builds of the library, the max-time stop.
use libslic3r::nlopt::nlopt_optimizer::{bound, Bound, NloptOptimizer, OptDir, StopCriteria};
use libslic3r::nlopt::optimize::nlopt_optimize;
use libslic3r::nlopt::options::{
    nlopt_create, nlopt_set_ftol_abs, nlopt_set_ftol_rel, nlopt_set_lower_bounds, nlopt_set_max_objective, nlopt_set_maxeval,
    nlopt_set_min_objective, nlopt_set_stopval, nlopt_set_upper_bounds, nlopt_set_xtol_rel,
};
use libslic3r::nlopt::qsort_r::qsort_r_bsd;
use libslic3r::nlopt::NloptAlgorithm;
use std::cell::{Cell, RefCell};
use std::io::Read;
use std::rc::Rc;

fn read_gz(name: &str) -> String {
    let file = std::fs::File::open(format!("{}/tests/data/nlopt_sbplx/{name}", env!("CARGO_MANIFEST_DIR"))).expect("trace");
    let mut text = String::new();
    flate2::read::GzDecoder::new(file).read_to_string(&mut text).expect("gzip");
    text
}

fn hb(s: &str) -> f64 {
    f64::from_bits(u64::from_str_radix(s, 16).unwrap())
}

// ---- v.txt (gen.cpp) ----

/// The generator's object functions with the arithmetic its arm64 build performs (otool -tV of
/// `objf` in gen_sbplx): clang contracted `x - 0.3*(i+1)` into fmadd (with -0.3), the accumulation
/// `f += d*d` into fmadd (the scalar loop, n < 4), Rosenbrock's `x1 - x0*x0` into fmsub and
/// `100*t^2 + u^2` into fmadd (`pow(., 2)` became a multiply), `|x0-0.25| + 2|x1+0.5|` into fmadd, and
/// `sin*cos + 0.1*(x0*x0 + x1*x1)` into fmadd(sin, cos, 0.1 * fmadd(x0, x0, x1*x1)).
fn objf1(fn_: i32, x: &[f64]) -> f64 {
    let n = x.len();
    let mut f = 0.0;
    match fn_ {
        0 => {
            assert!(n < 4, "the trace's sphere cases are n < 4 (the generator's scalar loop)");
            for i in 0..n {
                let d = ((i + 1) as f64).mul_add(-0.3, x[i]);
                f = d.mul_add(d, f);
            }
        }
        1 => {
            let t = (-x[0]).mul_add(x[0], x[1]);
            let u = 1.0 - x[0];
            f = (t * t).mul_add(100.0, u * u);
        }
        2 => f = (x[1] + 0.5).abs().mul_add(2.0, (x[0] + -0.25).abs()),
        _ => {
            let s = (3.0 * x[0]).sin();
            let c = (x[1] + x[1]).cos();
            let q = x[0].mul_add(x[0], x[1] * x[1]);
            f = s.mul_add(c, q * 0.1);
        }
    }
    f
}

struct Case1 {
    fn_: i32,
    x0: Vec<f64>,
    lb: Vec<f64>,
    ub: Vec<f64>,
    ftol_rel: f64,
    maxeval: i32,
    evals: Vec<Vec<u64>>,
    result: Vec<String>,
}

#[test]
fn sbplx_replays_the_library_trace() {
    let text = read_gz("v.txt.gz");
    let mut cases: Vec<Case1> = Vec::new();
    for line in text.lines() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        match t[0] {
            "C" => {
                let fn_: i32 = t[2].parse().unwrap();
                let n: usize = t[3].parse().unwrap();
                let x0 = (0..n).map(|i| hb(t[4 + i])).collect();
                let lb = (0..n).map(|i| hb(t[4 + n + 2 * i])).collect();
                let ub = (0..n).map(|i| hb(t[5 + n + 2 * i])).collect();
                let ftol_rel = hb(t[4 + 3 * n]);
                let maxeval = t[5 + 3 * n].parse().unwrap();
                cases.push(Case1 { fn_, x0, lb, ub, ftol_rel, maxeval, evals: Vec::new(), result: Vec::new() });
            }
            "E" => cases.last_mut().unwrap().evals.push(t[1..].iter().map(|s| u64::from_str_radix(s, 16).unwrap()).collect()),
            "R" => cases.last_mut().unwrap().result = t[1..].iter().map(|s| s.to_string()).collect(),
            k => panic!("tag {k}"),
        }
    }
    let (mut ok_cases, mut ok_evals, mut total_evals) = (0usize, 0usize, 0usize);
    let mut first: Option<String> = None;
    for (ci, c) in cases.iter().enumerate() {
        let n = c.x0.len();
        let mut opt = nlopt_create(NloptAlgorithm::LnSbplx, n);
        nlopt_set_lower_bounds(&mut opt, &c.lb);
        nlopt_set_upper_bounds(&mut opt, &c.ub);
        nlopt_set_ftol_rel(&mut opt, c.ftol_rel);
        nlopt_set_maxeval(&mut opt, c.maxeval);
        let mut trace: Vec<Vec<u64>> = Vec::new();
        let fn_ = c.fn_;
        let mut f = |x: &[f64]| -> f64 {
            let v = objf1(fn_, x);
            let mut row: Vec<u64> = x.iter().map(|q| q.to_bits()).collect();
            row.push(v.to_bits());
            trace.push(row);
            v
        };
        let mut x = c.x0.clone();
        let mut minf = 0.0;
        let ret = nlopt_optimize(&mut opt, &mut f, &mut x, &mut minf);
        // nlopt.hpp mythrow: a negative code other than... throws; the generator printed -100 for any throw
        let code = if ret.code() < 0 { -100 } else { ret.code() };
        let mut got: Vec<String> = vec![code.to_string(), format!("{:016x}", minf.to_bits())];
        got.extend(x.iter().map(|q| format!("{:016x}", q.to_bits())));
        total_evals += c.evals.len();
        let same_prefix = trace.iter().zip(c.evals.iter()).take_while(|(a, b)| a == b).count();
        ok_evals += same_prefix;
        let all = same_prefix == c.evals.len() && trace.len() == c.evals.len() && got == c.result && opt.numevals as usize == c.evals.len();
        if all {
            ok_cases += 1;
        } else if first.is_none() {
            first = Some(format!(
                "case {ci} (fn {}, n {n}): {} of {} evaluations equal (Rust made {}), first difference at {}: want {:?} got {:?}; result want {:?} got {:?}, numevals {}",
                c.fn_,
                same_prefix,
                c.evals.len(),
                trace.len(),
                same_prefix,
                c.evals.get(same_prefix).map(|r| r.iter().map(|b| f64::from_bits(*b)).collect::<Vec<_>>()),
                trace.get(same_prefix).map(|r| r.iter().map(|b| f64::from_bits(*b)).collect::<Vec<_>>()),
                c.result,
                got,
                opt.numevals
            ));
        }
    }
    eprintln!("sbplx trace: {ok_cases} of {} cases, {ok_evals} of {total_evals} evaluations equal", cases.len());
    assert_eq!(cases.len(), 200);
    assert!(first.is_none(), "{}", first.unwrap());
}

// ---- v2.txt, v3.txt (gen2.cpp, gen3.cpp) ----

/// gen2.cpp `fval`, compiled there with contraction off: plain arithmetic in the same order.
fn fval(fn_: i32, x: &[f64]) -> f64 {
    let n = x.len();
    let mut f = 0.0;
    match fn_ {
        0 => {
            for i in 0..n {
                let d = x[i] - 0.3 * (i + 1) as f64;
                let w = 1.0 + 0.5 * i as f64;
                f = f + w * (d * d);
            }
        }
        1 => {
            for i in 0..n.saturating_sub(1) {
                let t = x[i + 1] - x[i] * x[i];
                let u = 1.0 - x[i];
                f = f + (100.0 * (t * t) + u * u);
            }
            if n == 1 {
                let u = 1.0 - x[0];
                f = u * u;
            }
        }
        2 => {
            for i in 0..n {
                f = f + (i + 1) as f64 * (x[i] - 0.1 * i as f64).abs();
            }
        }
        _ => {
            for i in 0..n {
                let s = (3.0 * x[i]).sin();
                let c = (2.0 * x[(i + 1) % n]).cos();
                f = f + (s * c + 0.1 * (x[i] * x[i]));
            }
        }
    }
    f
}

fn row(x: &[f64], f: f64) -> Vec<u64> {
    let mut r: Vec<u64> = x.iter().map(|q| q.to_bits()).collect();
    r.push(f.to_bits());
    r
}

#[derive(Default)]
struct Case {
    head: Vec<String>,
    evals: Vec<Vec<u64>>,
    result: Vec<String>,
}

/// Replays one trace file; returns (cases equal, cases, nlopt::opt cases, libnest2d cases).
fn replay(name: &str) -> (usize, usize, usize, usize) {
    let text = read_gz(name);
    let mut cases: Vec<Case> = Vec::new();
    for line in text.lines() {
        let t: Vec<&str> = line.split_ascii_whitespace().collect();
        match t[0] {
            "C" | "L" => cases.push(Case { head: t.iter().map(|s| s.to_string()).collect(), ..Default::default() }),
            "E" => cases.last_mut().unwrap().evals.push(t[1..].iter().map(|s| u64::from_str_radix(s, 16).unwrap()).collect()),
            "R" | "Q" => cases.last_mut().unwrap().result = t[1..].iter().map(|s| s.to_string()).collect(),
            k => panic!("tag {k}"),
        }
    }
    let (mut ok_cases, mut ok_evals, mut total_evals) = (0usize, 0usize, 0usize);
    let (mut n_c, mut n_l) = (0usize, 0usize);
    let mut fails: Vec<String> = Vec::new();
    for c in &cases {
        let h = &c.head;
        let trace: Rc<RefCell<Vec<Vec<u64>>>> = Rc::new(RefCell::new(Vec::new()));
        let got: Vec<String>;
        if h[0] == "C" {
            n_c += 1;
            let alg = if h[2] == "1" { NloptAlgorithm::LnNeldermead } else { NloptAlgorithm::LnSbplx };
            let fn_: i32 = h[3].parse().unwrap();
            let n: usize = h[4].parse().unwrap();
            let maximize = h[5] == "1";
            let x0: Vec<f64> = (0..n).map(|i| hb(&h[6 + i])).collect();
            let lb: Vec<f64> = (0..n).map(|i| hb(&h[6 + n + 2 * i])).collect();
            let ub: Vec<f64> = (0..n).map(|i| hb(&h[7 + n + 2 * i])).collect();
            let k = 6 + 3 * n;
            let (ftol_rel, ftol_abs, xtol_rel, stopval) = (hb(&h[k]), hb(&h[k + 1]), hb(&h[k + 2]), hb(&h[k + 3]));
            let maxeval: i32 = h[k + 4].parse().unwrap();
            let force_after: i64 = h[k + 5].parse().unwrap();
            let mut opt = nlopt_create(alg, n);
            nlopt_set_lower_bounds(&mut opt, &lb);
            nlopt_set_upper_bounds(&mut opt, &ub);
            if ftol_rel != 0.0 {
                nlopt_set_ftol_rel(&mut opt, ftol_rel);
            }
            if ftol_abs != 0.0 {
                nlopt_set_ftol_abs(&mut opt, ftol_abs);
            }
            if xtol_rel != 0.0 {
                nlopt_set_xtol_rel(&mut opt, xtol_rel);
            }
            if stopval.is_finite() {
                nlopt_set_stopval(&mut opt, stopval);
            }
            nlopt_set_maxeval(&mut opt, maxeval);
            if maximize {
                nlopt_set_max_objective(&mut opt);
            } else {
                nlopt_set_min_objective(&mut opt);
            }
            let force = opt.force_stop.clone();
            let tr = trace.clone();
            let mut count = 0i64;
            let mut f = |x: &[f64]| -> f64 {
                let mut v = fval(fn_, x);
                if maximize {
                    v = -v;
                }
                count += 1;
                if force_after > 0 && count >= force_after {
                    force.set(1); // nlopt::opt::force_stop()
                }
                tr.borrow_mut().push(row(x, v));
                v
            };
            let mut x = x0.clone();
            let mut minf = 0.0;
            let ret = nlopt_optimize(&mut opt, &mut f, &mut x, &mut minf);
            let code = match ret.code() {
                -5 => -5,
                c if c < 0 => -100,
                c => c,
            };
            let mut g = vec![code.to_string(), format!("{:016x}", minf.to_bits())];
            g.extend(x.iter().map(|q| format!("{:016x}", q.to_bits())));
            g.push(opt.numevals.to_string());
            got = g;
        } else {
            n_l += 1;
            let fn_: i32 = h[2].parse().unwrap();
            let n: usize = h[3].parse().unwrap();
            let maximize = h[4] == "1";
            let x0: Vec<f64> = (0..n).map(|i| hb(&h[5 + i])).collect();
            let bounds: Vec<Bound> = (0..n).map(|i| bound(hb(&h[5 + n + 2 * i]), hb(&h[6 + n + 2 * i]))).collect();
            let k = 5 + 3 * n;
            let ftol_rel = hb(&h[k]);
            let maxeval: u32 = h[k + 1].parse().unwrap();
            let stop_after: i64 = h[k + 2].parse().unwrap();
            let count = Rc::new(Cell::new(0i64));
            let cnt = count.clone();
            let stopcr = StopCriteria {
                max_iterations: maxeval,
                relative_score_difference: ftol_rel,
                stop_condition: Box::new(move || stop_after > 0 && cnt.get() >= stop_after),
                ..Default::default()
            };
            let mut solver = NloptOptimizer::subplex(stopcr);
            solver.dir = if maximize { OptDir::Max } else { OptDir::Min };
            let tr = trace.clone();
            let mut func = |x: &[f64]| -> f64 {
                let v = fval(fn_, x);
                count.set(count.get() + 1);
                tr.borrow_mut().push(row(x, v));
                v
            };
            let r = solver.optimize(&mut func, &x0, &bounds);
            let mut g = vec![r.resultcode.to_string(), format!("{:016x}", r.score.to_bits())];
            g.extend(r.optimum.iter().map(|q| format!("{:016x}", q.to_bits())));
            got = g;
        }
        let trace = trace.borrow();
        total_evals += c.evals.len();
        let same = trace.iter().zip(c.evals.iter()).take_while(|(a, b)| a == b).count();
        ok_evals += same;
        if same == c.evals.len() && trace.len() == c.evals.len() && got == c.result {
            ok_cases += 1;
        } else if fails.len() < 3 {
            fails.push(format!(
                "{}: {} of {} evaluations equal (Rust {}), first difference at {}: want {:?} got {:?}; result want {:?} got {:?}",
                h[..6.min(h.len())].join(" "),
                same,
                c.evals.len(),
                trace.len(),
                same,
                c.evals.get(same).map(|r| r.iter().map(|b| f64::from_bits(*b)).collect::<Vec<_>>()),
                trace.get(same).map(|r| r.iter().map(|b| f64::from_bits(*b)).collect::<Vec<_>>()),
                c.result,
                got
            ));
        }
    }
    eprintln!("{name}: {ok_cases} of {} cases ({n_c} nlopt::opt, {n_l} libnest2d), {ok_evals} of {total_evals} evaluations equal", cases.len());
    assert!(fails.is_empty(), "{}", fails.join("\n"));
    (ok_cases, cases.len(), n_c, n_l)
}

#[test]
fn sbplx_replays_the_second_trace() {
    assert_eq!(replay("v2.txt.gz"), (720, 720, 420, 300));
}

/// tests/data/nlopt_sbplx/gen3.cpp: infinite and one-sided bounds, a range too narrow for the first simplex, a
/// subnormal-width range, a start outside the bounds, lb > ub, a stopval reached at once, maxeval from 1.
#[test]
fn sbplx_replays_the_edge_case_trace() {
    assert_eq!(replay("v3.txt.gz"), (400, 400, 400, 0));
}

// ---- qs.txt (qsort_probe.cpp) ----

fn p_compare(dx: &[f64], i: i32, j: i32) -> i32 {
    let (a, b) = (dx[i as usize].abs(), dx[j as usize].abs());
    if a > b {
        -1
    } else if a < b {
        1
    } else {
        0
    }
}

#[test]
fn qsort_variants_against_the_probe() {
    let mut matched = Vec::new();
    let text = read_gz("qs.txt.gz");
    for thr in [7usize, 8] {
        let (mut sys, mut fb, mut total) = (0, 0, 0);
        for line in text.lines() {
            let (lhs, rhs) = line.split_once(" -> ").unwrap();
            let t: Vec<&str> = lhs.split_ascii_whitespace().collect();
            let n: usize = t[1].parse().unwrap();
            let dx: Vec<f64> = (0..n).map(|i| f64::from_bits(u64::from_str_radix(t[2 + i], 16).unwrap())).collect();
            let (a, b) = rhs.split_once(" | ").unwrap();
            let want_sys: Vec<i32> = a.split_ascii_whitespace().map(|s| s.parse().unwrap()).collect();
            let want_fb: Vec<i32> = b.split_ascii_whitespace().map(|s| s.parse().unwrap()).collect();
            let mut p: Vec<i32> = (0..n as i32).collect();
            qsort_r_bsd(&mut p, 0, n, &|i, j| p_compare(&dx, i, j), thr);
            total += 1;
            sys += (p == want_sys) as usize;
            fb += (p == want_fb) as usize;
        }
        eprintln!("insertion below {thr}: equal to the system qsort_r in {sys} of {total}, to qsort_r_fallback in {fb}");
        matched.push((thr, sys, fb, total));
    }
    // qsort_r.c's fallback: insertion sort below 7; the macOS system qsort_r: below 8 (nlopt_qsort_r takes it there)
    assert_eq!(matched, vec![(7, 2821, 3000, 3000), (8, 3000, 2821, 3000)]);
}
