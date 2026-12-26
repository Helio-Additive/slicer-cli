// Native vectors for crates/cgal-min/tests/lazy_exact_nt_native_parity.rs: CGAL 5.4's
// Lazy_exact_nt<Gmpq> (Epeck::FT), as the corefinement's Intersection_nodes and
// Cartesian_converter<Epeck, Epick> use it: random expression DAGs over double leaves (full
// mantissas, small integers, values of very different magnitudes and nearly equal ones, so that
// subtractions cancel and intervals become imprecise), with the operations +, -, *, / (by a number
// whose interval excludes zero) and unary -, and CGAL::to_double asked of random nodes between the
// operations (which computes exact values and refines intervals as it goes); every to_double result
// and, at the end, every node's interval bounds and to_double.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers, GMP, MPFR), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>

typedef CGAL::Epeck::FT FT;

static uint64_t g_state = 0x1A270E9AC7ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg()) / 4294967296.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static double leaf() {
    switch (lcg() % 6) {
    case 0: return std::ldexp(rnd() + rnd() / 4294967296.0, int(lcg() % 40) - 20) * (lcg() & 1 ? -1 : 1); // full mantissa
    case 1: return double(int(lcg() % 21) - 10); // small integers (zero included)
    case 2: return 0.1 * (1 + lcg() % 9);
    case 3: return 1.0 + std::ldexp(double(lcg() % 1024), -50); // nearly 1
    case 4: return std::ldexp(1.0, int(lcg() % 30) - 15);
    default: return 1e6 * (rnd() - 0.5);
    }
}

int main() {
    for (int t = 0; t < 300; ++t) {
        std::vector<FT> n;
        int nleaves = 2 + lcg() % 5;
        std::printf("case %d", nleaves);
        for (int i = 0; i < nleaves; ++i) { double d = leaf(); n.emplace_back(d); std::printf(" %llx", bits(d)); }
        int nops = 4 + lcg() % 22;
        for (int s = 0; s < nops; ++s) {
            int sz = int(n.size());
            int i = (lcg() % 3) ? sz - 1 - int(lcg() % std::min(sz, 4)) : int(lcg() % sz);
            int j = int(lcg() % sz);
            int op = lcg() % 5;
            if (op == 3 && !(n[j].approx().inf() > 0 || n[j].approx().sup() < 0)) op = 2;
            FT r = op == 0 ? n[i] + n[j] : op == 1 ? n[i] - n[j] : op == 2 ? n[i] * n[j] : op == 3 ? n[i] / n[j] : -n[i];
            n.push_back(r);
            std::printf(" o %d %d %d", op, i, j);
            if (lcg() % 10 < 3) {
                int k = int(lcg() % n.size());
                double d = CGAL::to_double(n[k]);
                std::printf(" d %d %llx", k, bits(d));
            }
        }
        std::printf(" a");
        for (const FT &x : n) std::printf(" %llx %llx", bits(x.approx().inf()), bits(x.approx().sup()));
        std::printf(" f");
        for (const FT &x : n) std::printf(" %llx", bits(CGAL::to_double(x)));
        std::printf("\n");
    }
    return 0;
}
