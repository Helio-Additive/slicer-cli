// Native vectors for tests/geometry_circle_native_parity.rs: Geometry/Circle.hpp / Circle.cpp of the pin:
// circle_center, CircleSq / Circle (invalid, valid, contains, contains with epsilon, inflated, make_invalid),
// circle_center_taubin_newton and circle_taubin_newton of Vec2ds, circle_ransac, smallest_enclosing_circle2_welzl
// and smallest_enclosing_circle_welzl of Points, circle_center_taubin_newton of Points (R1036).
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Geometry/Circle.hpp"
#include <boost/log/core.hpp>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
using namespace Slic3r::Geometry;
static uint64_t g = 0x4C957F2D5851F42DULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static void pv(const Vec2d &v) { std::printf(" %016" PRIx64 " %016" PRIx64, bits(v.x()), bits(v.y())); }
int main() {
    boost::log::core::get()->set_logging_enabled(false);  // the fits log "going in the wrong direction" to stdout
    for (int c = 0; c < 1500; ++c) {
        double sc = (c % 3 == 0) ? 1. : (c % 3 == 1 ? 1000. : 1e6);
        Vec2d a((rd() - 0.5) * sc, (rd() - 0.5) * sc), b((rd() - 0.5) * sc, (rd() - 0.5) * sc), d((rd() - 0.5) * sc, (rd() - 0.5) * sc);
        if (c % 7 == 0) d = a + (b - a) * 0.5;  // collinear
        double eps = (c % 2) ? 1e-9 * sc : 0.;
        Vec2d p((rd() - 0.5) * sc, (rd() - 0.5) * sc);
        double ie = rd() * sc * 0.01;
        std::printf("C"); pv(a); pv(b); pv(d); pv(p);
        std::printf(" %016" PRIx64 " %016" PRIx64 " ->", bits(eps), bits(ie));
        pv(circle_center(a, b, d, eps));
        CircleSq<Vec2d> s2(a, b), s3(a, b, d, eps);
        Circle<Vec2d> c2(a, b), c3(a, b, d, eps);
        for (auto *s : {&s2, &s3}) {
            std::printf(" %d %d %d %d", int(s->invalid()), int(s->valid()), int(s->contains(p)), int(s->contains(p, ie * ie)));
            if (s->valid()) { auto si = s->inflated(ie); pv(si.center); std::printf(" %016" PRIx64, bits(si.radius2)); }
        }
        for (auto *s : {&c2, &c3}) {
            std::printf(" %d %d %d %d", int(s->invalid()), int(s->valid()), int(s->contains(p)), int(s->contains(p, ie)));
            if (s->valid()) { auto si = s->inflated(ie); pv(si.center); std::printf(" %016" PRIx64, bits(si.radius)); }
        }
        auto mi = CircleSq<Vec2d>::make_invalid(); auto mc = Circle<Vec2d>::make_invalid();
        std::printf(" %016" PRIx64 " %016" PRIx64 "\n", bits(mi.radius2), bits(mc.radius));
        // fits over points near a circle
        int n = 3 + int(xs() % 20);
        double r = 10 + rd() * 1000, cx = (rd() - 0.5) * 1000, cy = (rd() - 0.5) * 1000;
        Vec2ds v;
        Points pts;
        for (int i = 0; i < n; ++i) {
            double an = rd() * 2 * M_PI, rr = r * (1 + (rd() - 0.5) * 0.05);
            v.emplace_back(cx + rr * std::cos(an), cy + rr * std::sin(an));
            pts.emplace_back(coord_t(std::lround(v.back().x() * 1000)), coord_t(std::lround(v.back().y() * 1000)));
        }
        size_t cycles = 1 + xs() % 30;
        std::printf("F %zu", cycles);
        for (auto &q : v) pv(q);
        std::printf(" ->");
        pv(circle_center_taubin_newton(v, cycles));
        Circled ct = circle_taubin_newton(v, cycles);
        pv(ct.center); std::printf(" %016" PRIx64, bits(ct.radius));
        auto w2 = smallest_enclosing_circle2_welzl<Vec2d>(pts, 10.);
        pv(w2.center); std::printf(" %016" PRIx64, bits(w2.radius2));
        auto w = smallest_enclosing_circle_welzl(pts);
        pv(w.center); std::printf(" %016" PRIx64, bits(w.radius));
        // the Points overload (Circle.hpp `(const Points&, size_t)` -> Circle.cpp:11-18): unscale, fit, new_scale
        Point pc = circle_center_taubin_newton(pts, cycles);
        std::printf(" %lld %lld\n", (long long) pc.x(), (long long) pc.y());
    }
    return 0;
}
