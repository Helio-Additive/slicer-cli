// Second trace (v2.txt) of nlopt 2.10.1 (Homebrew, as slicer_cli links it) for
// tests/nlopt_sbplx_native_parity.rs: the options the first
// trace left out. Part 1 through nlopt::opt: LN_SBPLX and LN_NELDERMEAD, n = 1..8 (subspace partitions,
// the index sort of 7 and 8 coordinates), random bounds, starting points on a bound, fixed dimensions
// (lb == ub: elimdim), maximization, stopval, ftol_abs, xtol_rel, and a forced stop from the objective.
// Part 2 through libnest2d's TOptimizer<Method::L_SUBPLEX> (optimize_min / optimize_max with bounds, a
// stop_condition after k evaluations), as the arrangement calls it. Object functions are compiled with
// contraction off, so the Rust test can mirror them with plain arithmetic.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > v2.txt.gz
// Format: C <case> <alg 0 sbplx 1 nm> <fn> <n> <max> <x0>*n <lb ub>*n <ftol_rel> <ftol_abs> <xtol_rel> <stopval> <maxeval> <force_after>
//         E <x>*n <f>
//         R <code or -100 for another exception> <minf> <x>*n <numevals>
//         L <case> <fn> <n> <max> <x0>*n <lb ub>*n <ftol_rel> <maxeval> <stop_after>   (libnest2d)
//         Q <resultcode> <score> <optimum>*n
#include <nlopt.hpp>
#include <libnest2d/optimizers/nlopt/subplex.hpp>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static uint64_t g_state = 0x3C6EF372FE94F82BULL;
static uint64_t xs() { g_state ^= g_state << 13; g_state ^= g_state >> 7; g_state ^= g_state << 17; return g_state; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }

#pragma clang fp contract(off)
static double fval(int fn, const double *x, unsigned n) {
    double f = 0;
    switch (fn) {
    case 0: for (unsigned i = 0; i < n; ++i) { double d = x[i] - 0.3 * double(i + 1); double w = 1.0 + 0.5 * double(i); f = f + w * (d * d); } break;
    case 1: for (unsigned i = 0; i + 1 < n; ++i) { double t = x[i + 1] - x[i] * x[i]; double u = 1.0 - x[i]; f = f + (100.0 * (t * t) + u * u); }
            if (n == 1) { double u = 1.0 - x[0]; f = u * u; } break;
    case 2: for (unsigned i = 0; i < n; ++i) f = f + double(i + 1) * std::fabs(x[i] - 0.1 * double(i)); break;
    default: for (unsigned i = 0; i < n; ++i) { double s = std::sin(3.0 * x[i]); double c = std::cos(2.0 * x[(i + 1) % n]); f = f + (s * c + 0.1 * (x[i] * x[i])); } break;
    }
    return f;
}
#pragma clang fp contract(on)

struct Data { int fn; unsigned n; int maximize; long force_after; long count; nlopt::opt *o; };

static double objf(const std::vector<double> &x, std::vector<double> &, void *d) {
    Data *data = static_cast<Data *>(d);
    double f = fval(data->fn, x.data(), data->n);
    if (data->maximize) f = -f;
    ++data->count;
    if (data->force_after > 0 && data->count >= data->force_after) data->o->force_stop();
    std::printf("E");
    for (unsigned i = 0; i < data->n; ++i) std::printf(" %016" PRIx64, bits(x[i]));
    std::printf(" %016" PRIx64 "\n", bits(f));
    return f;
}

int main() {
    for (int c = 0; c < 420; ++c) {
        int alg = (c % 5 == 4) ? 1 : 0;
        int fn = int(xs() % 4);
        unsigned n = 1 + unsigned(xs() % 8);
        int maximize = (c % 7 == 3);
        std::vector<double> x(n), lb(n), ub(n);
        for (unsigned i = 0; i < n; ++i) {
            double a = -2.0 + 2.0 * rd(), b = a + 0.5 + 3.0 * rd();
            if (xs() % 9 == 0) b = a;                          // fixed dimension
            lb[i] = a; ub[i] = b;
            unsigned k = unsigned(xs() % 6);
            x[i] = k == 0 ? a : (k == 1 ? b : a + (b - a) * rd());
        }
        double ftol_rel = (xs() % 3 == 0) ? 0.0 : ((c % 2) ? 1e-3 : 1e-20);
        double ftol_abs = (xs() % 4 == 0) ? 1e-6 : 0.0;
        double xtol_rel = (xs() % 5 == 0) ? 1e-4 : 0.0;
        double stopval = (xs() % 6 == 0) ? (maximize ? -0.05 : 0.05) : -HUGE_VAL;
        if (maximize && stopval == -HUGE_VAL) stopval = HUGE_VAL;
        int maxeval = 10 + int(xs() % 400);
        long force_after = (xs() % 8 == 0) ? long(1 + xs() % 60) : 0;
        std::printf("C %d %d %d %u %d", c, alg, fn, n, maximize);
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64, bits(x[i]));
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64 " %016" PRIx64, bits(lb[i]), bits(ub[i]));
        std::printf(" %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %d %ld\n", bits(ftol_rel), bits(ftol_abs), bits(xtol_rel), bits(stopval), maxeval, force_after);
        nlopt::opt opt(alg ? nlopt::LN_NELDERMEAD : nlopt::LN_SBPLX, n);
        Data data{fn, n, maximize, force_after, 0, &opt};
        opt.set_lower_bounds(lb);
        opt.set_upper_bounds(ub);
        if (ftol_rel != 0) opt.set_ftol_rel(ftol_rel);
        if (ftol_abs != 0) opt.set_ftol_abs(ftol_abs);
        if (xtol_rel != 0) opt.set_xtol_rel(xtol_rel);
        if (stopval != -HUGE_VAL && stopval != HUGE_VAL) opt.set_stopval(stopval);
        opt.set_maxeval(maxeval);
        if (maximize) opt.set_max_objective(objf, &data); else opt.set_min_objective(objf, &data);
        double minf = 0;
        int code;
        try { code = int(opt.optimize(x, minf)); }
        catch (nlopt::forced_stop &) { code = -5; }
        catch (...) { code = -100; }
        std::printf("R %d %016" PRIx64, code, bits(minf));
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64, bits(x[i]));
        std::printf(" %d\n", opt.get_numevals());
    }
    // Part 2: libnest2d
    using namespace libnest2d;
    for (int c = 0; c < 300; ++c) {
        int fn = int(xs() % 4);
        unsigned n = 1 + unsigned(xs() % 2);
        int maximize = (c % 5 == 2);
        double x[2], lb[2], ub[2];
        for (unsigned i = 0; i < n; ++i) { lb[i] = (c % 3 == 0) ? 0.0 : -1.0; ub[i] = 1.0; x[i] = lb[i] + (ub[i] - lb[i]) * rd(); }
        double ftol_rel = (c % 2) ? 1e-3 : 1e-20;
        unsigned maxeval = (c % 2) ? 30u : unsigned(std::floor(1000 * (0.1 + 0.9 * rd())));
        long stop_after = (c % 6 == 5) ? long(1 + xs() % 25) : 0;
        std::printf("L %d %d %u %d", c, fn, n, maximize);
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64, bits(x[i]));
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64 " %016" PRIx64, bits(lb[i]), bits(ub[i]));
        std::printf(" %016" PRIx64 " %u %ld\n", bits(ftol_rel), maxeval, stop_after);
        long count = 0;
        opt::StopCriteria stopcr;
        stopcr.max_iterations = maxeval;
        stopcr.relative_score_difference = ftol_rel;
        stopcr.stop_condition = [&count, stop_after] { return stop_after > 0 && count >= stop_after; };
        opt::TOptimizer<opt::Method::L_SUBPLEX> solver(stopcr);
        auto print_e = [&](const double *v, double f) {
            std::printf("E");
            for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64, bits(v[i]));
            std::printf(" %016" PRIx64 "\n", bits(f));
        };
        if (n == 1) {
            auto func = [&](double a) { double v[1] = {a}; double f = fval(fn, v, 1); ++count; print_e(v, f); return f; };
            auto r = maximize ? solver.optimize_max(func, opt::initvals(x[0]), opt::bound(lb[0], ub[0]))
                              : solver.optimize_min(func, opt::initvals(x[0]), opt::bound(lb[0], ub[0]));
            std::printf("Q %d %016" PRIx64 " %016" PRIx64 "\n", int(r.resultcode), bits(r.score), bits(std::get<0>(r.optimum)));
        } else {
            auto func = [&](double a, double b) { double v[2] = {a, b}; double f = fval(fn, v, 2); ++count; print_e(v, f); return f; };
            auto r = maximize ? solver.optimize_max(func, opt::initvals(x[0], x[1]), opt::bound(lb[0], ub[0]), opt::bound(lb[1], ub[1]))
                              : solver.optimize_min(func, opt::initvals(x[0], x[1]), opt::bound(lb[0], ub[0]), opt::bound(lb[1], ub[1]));
            std::printf("Q %d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n", int(r.resultcode), bits(r.score), bits(std::get<0>(r.optimum)), bits(std::get<1>(r.optimum)));
        }
    }
    return 0;
}
