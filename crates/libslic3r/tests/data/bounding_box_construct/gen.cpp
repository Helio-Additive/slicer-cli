// Native vectors for tests/bounding_box_construct_native_parity.rs: BoundingBoxBase::construct
// (BoundingBox.hpp:85-102, private: reached with `private` defined as `public`) with
// IncludeBoundary false and true, on BoundingBox (Point) and BoundingBoxf (Vec2d), from an
// undefined box and from a defined one, over empty, single-point, collinear and general point sets.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <ostream>
#include <sstream>
#include <string>
#include <vector>
#include <Eigen/Geometry>
#define private public
#include "libslic3r/BoundingBox.hpp"
#undef private
using namespace Slic3r;
static uint64_t g = 0xBF58476D1CE4E5B9ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
int main() {
    for (int c = 0; c < 3000; ++c) {
        int n = int(xs() % 7), shape = int(xs() % 4);
        Points pts;
        std::vector<Vec2d> fpts;
        coord_t x0 = rc(1000), y0 = rc(1000);
        for (int k = 0; k < n; ++k) {
            Point p(rc(1000), rc(1000));
            if (shape == 1) p.x() = x0;             // vertical: same x
            else if (shape == 2) p.y() = y0;        // horizontal: same y
            else if (shape == 3) p = Point(x0, y0); // one point repeated
            pts.push_back(p);
            fpts.emplace_back(double(p.x()) * 0.37 + 0.125, double(p.y()) * 0.61 - 0.375);
        }
        bool pre = xs() % 2;
        BoundingBox a, b;
        BoundingBoxf fa, fb;
        if (pre) {
            a = BoundingBox(Point(-5, -6), Point(7, 8)); b = a;
            fa = BoundingBoxf(Vec2d(-5.5, -6.5), Vec2d(7.5, 8.5)); fb = fa;
        }
        BoundingBox::construct<false>(a, pts.begin(), pts.end());
        BoundingBox::construct<true>(b, pts.begin(), pts.end());
        BoundingBoxf::construct<false>(fa, fpts.begin(), fpts.end());
        BoundingBoxf::construct<true>(fb, fpts.begin(), fpts.end());
        std::printf("C %d %zu", int(pre), pts.size());
        for (auto &p : pts) std::printf(" %d %d", int(p.x()), int(p.y()));
        std::printf(" ->");
        for (auto *bb : {&a, &b}) std::printf(" %d %d %d %d %d", int(bb->defined), int(bb->min.x()), int(bb->min.y()), int(bb->max.x()), int(bb->max.y()));
        for (auto *bb : {&fa, &fb}) std::printf(" %d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64, int(bb->defined), bits(bb->min.x()), bits(bb->min.y()), bits(bb->max.x()), bits(bb->max.y()));
        std::printf("\n");
    }
    return 0;
}
