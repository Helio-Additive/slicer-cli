// Native vectors for tests/voronoi_utils_cgal_native_parity.rs: the pin's two filtered parabola
// predicates of Geometry/VoronoiUtilsCgal.cpp (impl::ParabolicTangentToSegmentOrientationPredicateFiltered,
// impl::ParabolicTangentToParabolicTangentOrientationPredicateFiltered, VoronoiUtilsCgal.cpp:125-126)
// on generic, degenerate (exactly parallel) and near-degenerate (one ulp off) inputs.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o), e.g.
// target/parity-tools/build.sh <this file> <out binary>. Run: <binary> > vectors.txt
// Doubles are printed as their IEEE-754 bits in hex; orientations as -1 / 0 / 1.
#include "libslic3r/Geometry/VoronoiUtilsCgal.cpp"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>

using namespace Slic3r::Geometry;
using P = impl::K::Point_2;

static uint64_t g_state = 0x9E3779B97F4A7C15ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static int64_t irange(int64_t lo, int64_t hi) { return lo + int64_t(lcg() % uint64_t(hi - lo + 1)); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static double ulp_step(double d, int k) { while (k > 0) { d = std::nextafter(d, INFINITY); --k; } while (k < 0) { d = std::nextafter(d, -INFINITY); ++k; } return d; }
static void pp(const P &p) { std::printf(" %llx %llx", bits(p.x()), bits(p.y())); }
static double c(int kind) { return kind == 0 ? double(irange(-1000, 1000)) : kind == 1 ? double(irange(-1000000, 1000000)) : double(irange(-100000, 100000)) * 1e-5; }

// The tangent the predicates compute, in exact small-integer arithmetic (kind 0 only).
static void tangent(const P &p, const P &f, const P &u, const P &v, CGAL::Orientation o, double &tx, double &ty) {
    double dx = v.x() - u.x(), dy = v.y() - u.y();
    double l = dx * dx + dy * dy;
    double s = dx * (p.x() - u.x()) + dy * (p.y() - u.y());
    double fx = (f.x() - u.x()) * l - dx * s, fy = (f.y() - u.y()) * l - dy * s;
    if (o == CGAL::LEFT_TURN) { tx = -fy; ty = fx; } else { tx = fy; ty = -fx; }
}

int main() {
    impl::ParabolicTangentToSegmentOrientationPredicateFiltered seg;
    impl::ParabolicTangentToParabolicTangentOrientationPredicateFiltered par;
    for (int i = 0; i < 3000; ++i) {
        int kind = i % 3;
        P p(c(kind), c(kind)), q(c(kind), c(kind)), f(c(kind), c(kind)), u(c(kind), c(kind)), v(c(kind), c(kind));
        CGAL::Orientation o = (lcg() & 1) ? CGAL::LEFT_TURN : CGAL::RIGHT_TURN;
        std::vector<P> qs{q};
        if (kind == 0) {
            double tx, ty;
            tangent(p, f, u, v, o, tx, ty);
            double k = double(irange(-2, 2));
            P qd(p.x() + k * tx, p.y() + k * ty); // exactly on the tangent line
            qs.push_back(qd);
            qs.push_back(P(ulp_step(qd.x(), 1), qd.y()));
            qs.push_back(P(qd.x(), ulp_step(qd.y(), -1)));
        }
        qs.push_back(p);
        for (const P &qq : qs) {
            int r = int(seg(p, qq, f, u, v, o));
            std::printf("seg"); pp(p); pp(qq); pp(f); pp(u); pp(v); std::printf(" %d %d\n", int(o), r);
        }
        // the second parabola: random, the same one (parallel tangents), the same one turned the other way
        P f1(c(kind), c(kind)), u1(c(kind), c(kind)), v1(c(kind), c(kind));
        CGAL::Orientation o1 = (lcg() & 1) ? CGAL::LEFT_TURN : CGAL::RIGHT_TURN;
        CGAL::Orientation oo = o == CGAL::LEFT_TURN ? CGAL::RIGHT_TURN : CGAL::LEFT_TURN;
        struct Par { P f, u, v; CGAL::Orientation o; };
        std::vector<Par> ps{{f1, u1, v1, o1}, {f, u, v, o}, {f, u, v, oo}, {P(ulp_step(f.x(), 1), f.y()), u, v, o}};
        for (const Par &s : ps) {
            int r = int(par(p, f, u, v, o, s.f, s.u, s.v, s.o));
            std::printf("par"); pp(p); pp(f); pp(u); pp(v); std::printf(" %d", int(o)); pp(s.f); pp(s.u); pp(s.v); std::printf(" %d %d\n", int(s.o), r);
        }
    }
    return 0;
}
