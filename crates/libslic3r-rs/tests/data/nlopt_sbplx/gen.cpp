// Native vectors (v.txt) for tests/nlopt_sbplx_native_parity.rs: nlopt's LN_SBPLX (the library slicer_cli
// links, 2.10.1) as libnest2d's TOptimizer<Method::L_SUBPLEX> drives it (nlopt_boilerplate.hpp:120-188:
// bounds, ftol_rel, maxeval, the min objective, the default initial step), on a few object functions;
// every evaluation point is printed in order, bit for bit.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > v.txt.gz
// Format: C <case> <fn> <n> <x0 bits>*n <lb ub bits>*n <ftol_rel bits> <maxeval>
//         E <x bits>*n <f bits>   (one line per evaluation)
//         R <result code> <minf bits> <x bits>*n
#include <nlopt.hpp>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static uint64_t g_state = 0x082EFA98EC4E6C89ULL;
static uint64_t xs() { g_state ^= g_state << 13; g_state ^= g_state >> 7; g_state ^= g_state << 17; return g_state; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }

struct Data { int fn; unsigned n; };

static double objf(const std::vector<double> &x, std::vector<double> &, void *d) {
    const Data *data = static_cast<const Data *>(d);
    double f = 0;
    switch (data->fn) {
    case 0: for (unsigned i = 0; i < data->n; ++i) f += (x[i] - 0.3 * (i + 1)) * (x[i] - 0.3 * (i + 1)); break;      // shifted sphere
    case 1: f = 100. * std::pow(x[1] - x[0] * x[0], 2) + std::pow(1. - x[0], 2); break;                                  // Rosenbrock
    case 2: f = std::fabs(x[0] - 0.25) + 2. * std::fabs(x[1] + 0.5); break;                                               // non-smooth
    default: f = std::sin(3. * x[0]) * std::cos(2. * x[1]) + 0.1 * (x[0] * x[0] + x[1] * x[1]); break;                    // multimodal
    }
    std::printf("E");
    for (unsigned i = 0; i < data->n; ++i) std::printf(" %016" PRIx64, bits(x[i]));
    std::printf(" %016" PRIx64 "\n", bits(f));
    return f;
}

int main() {
    for (int c = 0; c < 200; ++c) {
        Data data{c % 4, (c % 4 == 0) ? unsigned(1 + c % 3) : 2u};
        unsigned n = data.n;
        std::vector<double> x(n), lb(n), ub(n);
        for (unsigned i = 0; i < n; ++i) { lb[i] = -1.; ub[i] = 1.; x[i] = (c % 5 == 0) ? 0. : 2. * rd() - 1.; }
        double ftol_rel = (c % 2) ? 1e-3 : 1e-20;
        unsigned maxeval = (c % 2) ? 30u : unsigned(std::floor(1000 * (0.1 + 0.9 * rd())));
        std::printf("C %d %d %u", c, data.fn, n);
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64, bits(x[i]));
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64 " %016" PRIx64, bits(lb[i]), bits(ub[i]));
        std::printf(" %016" PRIx64 " %u\n", bits(ftol_rel), maxeval);
        nlopt::opt opt(nlopt::LN_SBPLX, n);
        opt.set_lower_bounds(lb);
        opt.set_upper_bounds(ub);
        opt.set_ftol_rel(ftol_rel);
        opt.set_maxeval(int(maxeval));
        opt.set_min_objective(objf, &data);
        double minf = 0;
        int code = 0;
        try { code = int(opt.optimize(x, minf)); } catch (...) { code = -100; }
        std::printf("R %d %016" PRIx64, code, bits(minf));
        for (unsigned i = 0; i < n; ++i) std::printf(" %016" PRIx64, bits(x[i]));
        std::printf("\n");
    }
    return 0;
}
