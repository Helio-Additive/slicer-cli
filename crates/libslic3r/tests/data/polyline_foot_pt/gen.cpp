// Native vectors for tests/polyline_foot_pt_native_parity.rs: foot_pt(const Points&, const Point&) (Polyline.cpp
// 588-607), Polyline::new_scale(const std::vector<Vec2d>&) (Polyline.hpp 49-57) and Geometry's
// contains(const ExPolygons&, const Point&) (Geometry.cpp 42-50) of the pin.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Polyline.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Geometry.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x6A09E667F3BCC909ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
int main() {
    for (int c = 0; c < 3000; ++c) {
        // foot_pt over a polyline of 0 to 10 points (repeated points included)
        Points pl;
        int n = int(xs() % 11);
        for (int i = 0; i < n; ++i) pl.push_back((i > 0 && xs() % 5 == 0) ? pl.back() : Point(rc(1000000), rc(1000000)));
        Point pt = (c % 4 == 0 && ! pl.empty()) ? pl[xs() % pl.size()] : Point(rc(1500000), rc(1500000));
        auto fp = foot_pt(pl, pt);
        std::printf("F %zu", pl.size());
        for (auto &p : pl) std::printf(" %d %d", int(p.x()), int(p.y()));
        std::printf(" %d %d -> %d %d %d\n", int(pt.x()), int(pt.y()), fp.first, int(fp.second.x()), int(fp.second.y()));
        // new_scale over unscaled points
        std::vector<Vec2d> v;
        int m = int(xs() % 6);
        for (int i = 0; i < m; ++i) v.emplace_back((rd() - 0.5) * 500., (rd() - 0.5) * 500.);
        Polyline ns = Polyline::new_scale(v);
        std::printf("N %zu", v.size());
        for (auto &q : v) std::printf(" %016" PRIx64 " %016" PRIx64, bits(q.x()), bits(q.y()));
        std::printf(" ->");
        for (auto &p : ns.points) std::printf(" %d %d", int(p.x()), int(p.y()));
        std::printf("\n");
        // contains over 0 to 3 star polygons, one with a hole
        ExPolygons ex;
        int ne = int(xs() % 4);
        for (int e = 0; e < ne; ++e) {
            ExPolygon x;
            int k = 3 + int(xs() % 8);
            double cx = double(rc(800000)), cy = double(rc(800000)), r = 100000 + double(xs() % 400000);
            for (int i = 0; i < k; ++i) { double a = 2. * M_PI * i / k, rr = r * ((i % 2 && xs() % 2) ? 0.5 : 1.0); x.contour.points.emplace_back(coord_t(std::lround(cx + rr * std::cos(a))), coord_t(std::lround(cy + rr * std::sin(a)))); }
            if (xs() % 3 == 0) { Polygon h; for (int i = 0; i < 4; ++i) { double a = -2. * M_PI * i / 4; h.points.emplace_back(coord_t(std::lround(cx + 0.2 * r * std::cos(a))), coord_t(std::lround(cy + 0.2 * r * std::sin(a)))); } x.holes.push_back(h); }
            ex.push_back(x);
        }
        Point q = (c % 3 == 0 && ! ex.empty()) ? ex[0].contour.points[0] : Point(rc(1200000), rc(1200000));
        std::printf("C %zu", ex.size());
        for (auto &x : ex) {
            std::printf(" %zu", x.contour.points.size()); for (auto &p : x.contour.points) std::printf(" %d %d", int(p.x()), int(p.y()));
            std::printf(" %zu", x.holes.size()); for (auto &h : x.holes) { std::printf(" %zu", h.points.size()); for (auto &p : h.points) std::printf(" %d %d", int(p.x()), int(p.y())); }
        }
        std::printf(" %d %d -> %d\n", int(q.x()), int(q.y()), int(Geometry::contains(ex, q)));
    }
    return 0;
}
