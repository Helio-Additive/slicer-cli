// Native vectors for tests/geometry_small_helpers_native_parity.rs: the pin's Geometry.hpp / Geometry.cpp helpers
// orient (:36-44), is_ccw (:49-73), ray_ray_intersection (:75-84), segment_segment_intersection (:86-99),
// rad2deg / deg2rad / angle_to_0_2PI / to_range_pi_pi (:293-318) and Geometry::arrange (Geometry.cpp, the grid
// arrangement of equal parts with and without a bed box), compiled with slicer_cli's flags.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: O <ax ay bx by cx cy> -> <orient>
//         C <n> <x y>* -> <is_ccw>
//         R <p1 v1 p2 v2 bits (8)> -> <ray ok> <x bits> <y bits> | <seg ok> <x bits> <y bits>
//         A <angle bits> -> <rad2deg> <deg2rad> <angle_to_0_2PI> <to_range_pi_pi>
//         G <n> <w bits> <h bits> <gap bits> <hasbb> <bb 4 bits> -> <ok> <n> (<x bits> <y bits>)*
#include "libslic3r/Geometry.hpp"
#include "libslic3r/BoundingBox.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace Slic3r;
using namespace Slic3r::Geometry;

static uint64_t g_state = 0xA54FF53A5F1D36F1ULL;
static uint64_t xs() { g_state ^= g_state << 13; g_state ^= g_state >> 7; g_state ^= g_state << 17; return g_state; }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static coord_t rc(int64_t span) { return coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span); }

int main() {
    for (int c = 0; c < 4000; ++c) {
        int64_t span = (c % 3 == 0) ? 5 : ((c % 3 == 1) ? 100000 : 500000000);
        Point a(rc(span), rc(span)), b(rc(span), rc(span)), cc(rc(span), rc(span));
        if (c % 5 == 0) cc = Point(a.x() + 2 * (b.x() - a.x()) / 2, a.y() + 2 * (b.y() - a.y()) / 2);
        std::printf("O %d %d %d %d %d %d -> %d\n", int(a.x()), int(a.y()), int(b.x()), int(b.y()), int(cc.x()), int(cc.y()), int(orient(a, b, cc)));
    }
    for (int c = 0; c < 3000; ++c) {
        Points pts;
        int n = 3 + int(xs() % 8);
        for (int i = 0; i < n; ++i) {
            Point p(rc(1000), rc(1000));
            bool dup = false;
            for (auto &q : pts) dup |= q == p;
            if (!dup) pts.push_back(p);
        }
        if (pts.size() < 3) continue;
        Polygon poly(pts);
        std::printf("C %zu", pts.size());
        for (auto &q : pts) std::printf(" %d %d", int(q.x()), int(q.y()));
        std::printf(" -> %d\n", int(is_ccw(poly)));
    }
    for (int c = 0; c < 4000; ++c) {
        Vec2d p1((rd() - 0.5) * 100, (rd() - 0.5) * 100), v1((rd() - 0.5) * 50, (rd() - 0.5) * 50), p2((rd() - 0.5) * 100, (rd() - 0.5) * 100), v2((rd() - 0.5) * 50, (rd() - 0.5) * 50);
        if (c % 7 == 0) v2 = v1 * 2.0;
        if (c % 11 == 0) v2 = Vec2d(v1.x() * (1 + 1e-9), v1.y());
        Vec2d r1(0, 0), r2(0, 0);
        bool ok1 = ray_ray_intersection(p1, v1, p2, v2, r1);
        bool ok2 = segment_segment_intersection(p1, v1, p2, v2, r2);
        std::printf("R");
        for (double d : {p1.x(), p1.y(), v1.x(), v1.y(), p2.x(), p2.y(), v2.x(), v2.y()}) std::printf(" %016" PRIx64, bits(d));
        std::printf(" -> %d %016" PRIx64 " %016" PRIx64 " | %d %016" PRIx64 " %016" PRIx64 "\n", int(ok1), bits(r1.x()), bits(r1.y()), int(ok2), bits(r2.x()), bits(r2.y()));
    }
    for (int c = 0; c < 3000; ++c) {
        double a = (c % 4 == 0) ? double(int(xs() % 9) - 4) * M_PI / 2 : (rd() - 0.5) * 40.0;
        double r = a;
        to_range_pi_pi(r);
        std::printf("A %016" PRIx64 " -> %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n", bits(a), bits(rad2deg(a)), bits(deg2rad(a)), bits(angle_to_0_2PI(a)), bits(r));
    }
    for (int c = 0; c < 1500; ++c) {
        size_t n = 1 + xs() % 12;
        Vec2d part(1 + rd() * 60, 1 + rd() * 60);
        double gap = rd() * 10;
        bool hasbb = (xs() % 2) != 0;
        BoundingBoxf bb(Vec2d(rd() * 20, rd() * 20), Vec2d(100 + rd() * 200, 100 + rd() * 200));
        Pointfs pos;
        bool ok = arrange(n, part, gap, hasbb ? &bb : nullptr, pos);
        std::printf("G %zu %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " -> %d %zu", n, bits(part.x()), bits(part.y()), bits(gap), int(hasbb),
                    bits(bb.min.x()), bits(bb.min.y()), bits(bb.max.x()), bits(bb.max.y()), int(ok), pos.size());
        for (auto &q : pos) std::printf(" %016" PRIx64 " %016" PRIx64, bits(q.x()), bits(q.y()));
        std::printf("\n");
    }
    return 0;
}
