// Native vectors for crates/cgal-min/tests/kernel_native_parity.rs: CGAL 5.4's Epick predicates
// (orientation_2, side_of_oriented_circle_2, orientation_3) on degenerate and near-degenerate
// inputs, and CGAL::spatial_sort with Spatial_sort_traits_adapter_2 exactly as
// Triangulation.cpp:110-123 calls it.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers on the include path), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> > vectors.txt  (no arguments; doubles are printed as their IEEE-754 bits in hex).
#include <boost/next_prior.hpp> // Triangulation.cpp:3 includes it before CGAL too
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/spatial_sort.h>
#include <CGAL/Spatial_sort_traits_adapter_2.h>
#include <CGAL/property_map.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>
#include <utility>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using P2 = K::Point_2;
using P3 = K::Point_3;

static uint64_t g_state = 0x2545F4914F6CDD1DULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static int64_t irange(int64_t lo, int64_t hi) { return lo + int64_t(lcg() % uint64_t(hi - lo + 1)); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static double ulp_step(double d, int k) { while (k > 0) { d = std::nextafter(d, INFINITY); --k; } while (k < 0) { d = std::nextafter(d, -INFINITY); ++k; } return d; }
static double rnd_coord(int kind) {
    switch (kind) {
    case 0: return double(irange(-1000000, 1000000));          // scaled integer coordinates
    case 1: return double(irange(-20, 20));                    // a small grid: many exact degeneracies
    case 2: return double(irange(-1000000, 1000000)) * 1e-5;   // unscaled mm
    default: return double(int64_t(lcg()) - (1ll << 31)) / double(1 + lcg() % 1000);
    }
}

static void o2(const P2 &p, const P2 &q, const P2 &r) {
    int s = int(CGAL::orientation(p, q, r));
    std::printf("o2 %llx %llx %llx %llx %llx %llx %d\n", (unsigned long long)bits(p.x()), (unsigned long long)bits(p.y()), (unsigned long long)bits(q.x()), (unsigned long long)bits(q.y()), (unsigned long long)bits(r.x()), (unsigned long long)bits(r.y()), s);
}
static void ic(const P2 &p, const P2 &q, const P2 &r, const P2 &t) {
    int s = int(K::Side_of_oriented_circle_2()(p, q, r, t));
    std::printf("ic %llx %llx %llx %llx %llx %llx %llx %llx %d\n", (unsigned long long)bits(p.x()), (unsigned long long)bits(p.y()), (unsigned long long)bits(q.x()), (unsigned long long)bits(q.y()), (unsigned long long)bits(r.x()), (unsigned long long)bits(r.y()), (unsigned long long)bits(t.x()), (unsigned long long)bits(t.y()), s);
}
static void o3(const P3 &p, const P3 &q, const P3 &r, const P3 &s) {
    int o = int(CGAL::orientation(p, q, r, s));
    std::printf("o3");
    for (const P3 *a : {&p, &q, &r, &s}) std::printf(" %llx %llx %llx", (unsigned long long)bits(a->x()), (unsigned long long)bits(a->y()), (unsigned long long)bits(a->z()));
    std::printf(" %d\n", o);
}

int main() {
    // orientation_2
    for (int i = 0; i < 800; ++i) {
        int kind = i % 4;
        P2 p(rnd_coord(kind), rnd_coord(kind)), q(rnd_coord(kind), rnd_coord(kind));
        o2(p, q, P2(rnd_coord(kind), rnd_coord(kind)));
        // collinear: r = p + k (q - p) for an integer k, exact on the integer kinds
        double k = double(irange(-3, 3));
        P2 r(p.x() + k * (q.x() - p.x()), p.y() + k * (q.y() - p.y()));
        o2(p, q, r);
        // one and two ulps off the line, both ways
        for (int d : {-2, -1, 1, 2}) {
            o2(p, q, P2(r.x(), ulp_step(r.y(), d)));
            o2(p, q, P2(ulp_step(r.x(), d), r.y()));
        }
        // the midpoint of a segment (collinear in doubles only sometimes)
        o2(p, q, P2((p.x() + q.x()) * 0.5, (p.y() + q.y()) * 0.5));
        // coincident points and points one ulp apart
        o2(p, p, q);
        o2(p, P2(ulp_step(p.x(), 1), p.y()), P2(p.x(), ulp_step(p.y(), 1)));
    }
    // the classic near-collinear sweep (Kettner et al.): p + (i, j) ulps around a diagonal
    for (int i = 0; i < 32; ++i)
        for (int j = 0; j < 32; ++j)
            o2(P2(ulp_step(0.5, i), ulp_step(0.5, j)), P2(12.0, 12.0), P2(24.0, 24.0));
    // side_of_oriented_circle_2
    for (int i = 0; i < 500; ++i) {
        int kind = i % 4;
        P2 p(rnd_coord(kind), rnd_coord(kind)), q(rnd_coord(kind), rnd_coord(kind)), r(rnd_coord(kind), rnd_coord(kind));
        ic(p, q, r, P2(rnd_coord(kind), rnd_coord(kind)));
        // cocircular integer points: (a, b), (-b, a), (-a, -b), (b, -a) around a centre
        double a = double(irange(-5000, 5000)), b = double(irange(-5000, 5000));
        double cx = double(irange(-100000, 100000)), cy = double(irange(-100000, 100000));
        P2 c0(cx + a, cy + b), c1(cx - b, cy + a), c2(cx - a, cy - b), c3(cx + b, cy - a);
        ic(c0, c1, c2, c3);
        ic(c0, c2, c1, c3);
        for (int d : {-1, 1}) {
            ic(c0, c1, c2, P2(ulp_step(c3.x(), d), c3.y()));
            ic(c0, c1, c2, P2(c3.x(), ulp_step(c3.y(), d)));
        }
        ic(c0, c1, c2, P2(cx, cy));
        // collinear p, q, r
        ic(p, q, P2(2 * q.x() - p.x(), 2 * q.y() - p.y()), r);
        // t equal to one of the points
        ic(p, q, r, q);
    }
    // orientation_3
    for (int i = 0; i < 500; ++i) {
        int kind = i % 4;
        P3 p(rnd_coord(kind), rnd_coord(kind), rnd_coord(kind)), q(rnd_coord(kind), rnd_coord(kind), rnd_coord(kind)),
            r(rnd_coord(kind), rnd_coord(kind), rnd_coord(kind));
        o3(p, q, r, P3(rnd_coord(kind), rnd_coord(kind), rnd_coord(kind)));
        double u = double(irange(-3, 3)), v = double(irange(-3, 3));
        P3 s(p.x() + u * (q.x() - p.x()) + v * (r.x() - p.x()), p.y() + u * (q.y() - p.y()) + v * (r.y() - p.y()),
             p.z() + u * (q.z() - p.z()) + v * (r.z() - p.z()));
        o3(p, q, r, s);
        for (int d : {-1, 1}) {
            o3(p, q, r, P3(ulp_step(s.x(), d), s.y(), s.z()));
            o3(p, q, r, P3(s.x(), s.y(), ulp_step(s.z(), d)));
        }
        o3(p, p, q, r);
    }
    // spatial_sort as Triangulation.cpp:110-123 calls it
    using Point_with_ord = std::pair<P2, size_t>;
    using SearchTrait = CGAL::Spatial_sort_traits_adapter_2<K, CGAL::First_of_pair_property_map<Point_with_ord>>;
    for (int t = 0; t < 200; ++t) {
        size_t n = t < 100 ? size_t(t) : size_t(irange(1, t < 190 ? 300 : 2000));
        int kind = t % 3;
        std::vector<Point_with_ord> pts;
        for (size_t i = 0; i < n; ++i) {
            double x = kind == 0 ? double(irange(-1000000, 1000000)) : kind == 1 ? double(irange(-30, 30)) : double(irange(-1000, 1000)) * 0.25;
            double y = kind == 0 ? double(irange(-1000000, 1000000)) : kind == 1 ? double(irange(-30, 30)) : double(irange(-1000, 1000)) * 0.25;
            pts.emplace_back(P2(x, y), i);
        }
        std::printf("ss %zu", n);
        for (const auto &p : pts) std::printf(" %llx %llx", (unsigned long long)bits(p.first.x()), (unsigned long long)bits(p.first.y()));
        std::printf("\n");
        SearchTrait st;
        CGAL::spatial_sort(pts.begin(), pts.end(), st);
        std::printf("sr");
        for (const auto &p : pts) std::printf(" %zu", p.second);
        std::printf("\n");
    }
    return 0;
}
