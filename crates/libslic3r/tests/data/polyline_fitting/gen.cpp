// Native vectors for tests/polyline_fitting_native_parity.rs: the fitting result bookkeeping of Polyline
// (Polyline.cpp 358-447): append(const Point&) with append_fitting_result_after_append_points, append(const
// Polyline&) with append_fitting_result_after_append_polyline (fitted and unfitted sources, an empty target) and
// reset_to_linear_move, on polylines fitted with simplify_by_fitting_arc (arcs and straight runs).
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Polyline.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
using namespace Slic3r;
static uint64_t g = 0xBB67AE8584CAA73BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static Polyline make() {
    Polyline pl;
    double x = double(rc(2000000)), y = double(rc(2000000));
    int parts = 1 + int(xs() % 3);
    for (int p = 0; p < parts; ++p) {
        if (xs() % 2) {  // an arc of radius 1-6 mm sampled every few degrees
            double r = 1000000 + double(xs() % 5000000), a0 = double(xs() % 628) / 100., da = (xs() % 2 ? 1 : -1) * (0.05 + double(xs() % 10) / 100.);
            double cx = x - r * std::cos(a0), cy = y - r * std::sin(a0);
            int n = 6 + int(xs() % 20);
            for (int i = 0; i < n; ++i) { double a = a0 + da * i; pl.points.emplace_back(coord_t(std::lround(cx + r * std::cos(a))), coord_t(std::lround(cy + r * std::sin(a)))); }
            x = double(pl.points.back().x()); y = double(pl.points.back().y());
        } else {  // a straight or zig-zag run
            int n = 2 + int(xs() % 5);
            for (int i = 0; i < n; ++i) { x += double(rc(3000000)); y += double(rc(3000000)); pl.points.emplace_back(coord_t(x), coord_t(y)); }
        }
    }
    if (xs() % 4 != 0) pl.simplify_by_fitting_arc(double(10000 + xs() % 40000));
    return pl;
}
static void pr(const Polyline &pl) {
    std::printf(" %zu", pl.points.size());
    for (auto &p : pl.points) std::printf(" %d %d", int(p.x()), int(p.y()));
    std::printf(" %zu", pl.fitting_result.size());
    for (auto &f : pl.fitting_result) std::printf(" %zu %zu %d", f.start_point_index, f.end_point_index, int(f.path_type));
}
int main() {
    for (int c = 0; c < 1500; ++c) {
        Polyline a = make(), b = make();
        Point q = (xs() % 5 == 0 && ! a.points.empty()) ? a.points.back() : Point(rc(3000000), rc(3000000));
        bool empty_target = xs() % 8 == 0;
        std::printf("P");
        pr(a);
        pr(b);
        std::printf(" %d %d %d ->", int(q.x()), int(q.y()), int(empty_target));
        Polyline a1 = a;
        a1.append(q);
        pr(a1);
        Polyline a2 = empty_target ? Polyline() : a;
        a2.append(b);
        pr(a2);
        Polyline a3 = a;
        a3.reset_to_linear_move();
        pr(a3);
        std::printf("\n");
    }
    return 0;
}
