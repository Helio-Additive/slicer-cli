// Third trace (v3.txt, edge cases) of nlopt 2.10.1 for tests/nlopt_sbplx_native_parity.rs, same format as
// gen2.cpp's part 1: infinite and one-sided
// bounds (the default-step fallbacks), a range too narrow for the first simplex (nldrmd FAILURE),
// a subnormal-width range (collapsed by nlopt_set_lower_bounds), a start outside the bounds and lb > ub
// (NLOPT_INVALID_ARGS, thrown by the C++ wrapper), a stopval reached at once, maxeval from 1.
// Built from gen2.cpp. Original header of gen2.cpp follows.
// Second trace of nlopt 2.10.1 (Homebrew, as slicer_cli links it) for nlopt_port: the options the first
// trace left out. Part 1 through nlopt::opt: LN_SBPLX and LN_NELDERMEAD, n = 1..8 (subspace partitions,
// the index sort of 7 and 8 coordinates), random bounds, starting points on a bound, fixed dimensions
// (lb == ub: elimdim), maximization, stopval, ftol_abs, xtol_rel, and a forced stop from the objective.
// Part 2 through libnest2d's TOptimizer<Method::L_SUBPLEX> (optimize_min / optimize_max with bounds, a
// stop_condition after k evaluations), as the arrangement calls it. Object functions are compiled with
// contraction off, so the Rust test can mirror them with plain arithmetic.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > v3.txt.gz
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
    for (int c = 0; c < 400; ++c) {
        int alg = (c % 3 == 2) ? 1 : 0;
        int fn = int(xs() % 4);
        unsigned n = 1 + unsigned(xs() % 4);
        int maximize = (c % 11 == 5);
        std::vector<double> x(n), lb(n), ub(n);
        int kind = c % 8;
        for (unsigned i = 0; i < n; ++i) {
            double v = -1.0 + 2.0 * rd();
            switch (kind) {
            case 0: lb[i] = -HUGE_VAL; ub[i] = HUGE_VAL; x[i] = (xs() % 3 == 0) ? 0.0 : v; break;            // default bounds
            case 1: lb[i] = -HUGE_VAL; ub[i] = 1.0; x[i] = (xs() % 2) ? 1.0 : v; break;                       // one-sided
            case 2: lb[i] = -1.0; ub[i] = HUGE_VAL; x[i] = (xs() % 2) ? -1.0 : v; break;
            case 3: lb[i] = 1.0; ub[i] = 1.0 + 1e-15; x[i] = 1.0; break;                                         // step too small
            case 4: lb[i] = 0.0; ub[i] = 4.9406564584124654e-324; x[i] = 0.0; break;                           // subnormal width
            case 5: lb[i] = -1.0; ub[i] = 1.0; x[i] = (i == 0 && xs() % 2) ? 1.5 : v; break;                   // start outside
            case 6: lb[i] = (i == 0 && xs() % 2) ? 2.0 : -1.0; ub[i] = 1.0; x[i] = v; break;                   // lb > ub
            default: lb[i] = -1.0; ub[i] = 1.0; x[i] = v; break;
            }
        }
        double ftol_rel = (xs() % 2) ? 1e-3 : 0.0;
        double ftol_abs = 0.0;
        double xtol_rel = (xs() % 3 == 0) ? 1e-6 : 0.0;
        double stopval = (kind == 7 && xs() % 2) ? (maximize ? -1e9 : 1e9) : -HUGE_VAL;  // reached at once
        if (maximize && stopval == -HUGE_VAL) stopval = HUGE_VAL;
        int maxeval = 1 + int(xs() % 120);
        long force_after = 0;
        std::printf("C %d %d %d %u %d", c, alg, fn, n, maximize);
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64, bits(x[i]));
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64 " %016" PRIx64, bits(lb[i]), bits(ub[i]));
        std::printf(" %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %d %ld\n", bits(ftol_rel), bits(ftol_abs), bits(xtol_rel), bits(stopval), maxeval, force_after);
        nlopt::opt opt(alg ? nlopt::LN_NELDERMEAD : nlopt::LN_SBPLX, n);
        Data data{fn, n, maximize, force_after, 0, &opt};
        opt.set_lower_bounds(lb);
        opt.set_upper_bounds(ub);
        if (ftol_rel != 0) opt.set_ftol_rel(ftol_rel);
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
    return 0;
}
