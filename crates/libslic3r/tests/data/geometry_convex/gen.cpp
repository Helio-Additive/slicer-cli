// Native vectors for tests/geometry_convex_native_parity.rs: Geometry/ConvexHull.cpp's convex_polygons_intersect
// (260-349, the rotating calipers through visit_antipodals), decompose_convex_polygon_top_bottom (351-396) and
// inside_convex_polygon (398-...) of the pin, over convex polygons from convex_hull of random points.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Geometry/ConvexHull.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
using namespace Slic3r::Geometry;
static uint64_t g = 0x8BADF00DDEADBEEFULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static Polygon rconv(coord_t cx, coord_t cy, int64_t r) {
    Points pts; int n = 3 + int(xs() % 12);
    for (int i = 0; i < n; ++i) pts.emplace_back(cx + rc(r), cy + rc(r));
    return convex_hull(pts);
}
int main() {
    for (int c = 0; c < 3000; ++c) {
        int64_t r = 1000000;
        Polygon a = rconv(0, 0, r);
        coord_t off = coord_t(xs() % uint64_t(3 * r));
        Polygon b = rconv(rc(off), rc(off), r);
        if (a.size() < 3 || b.size() < 3) continue;
        std::printf("I %zu", a.points.size()); for (auto &p : a.points) std::printf(" %d %d", int(p.x()), int(p.y()));
        std::printf(" %zu", b.points.size()); for (auto &p : b.points) std::printf(" %d %d", int(p.x()), int(p.y()));
        std::vector<Vec2d> av; for (auto &p : a.points) av.emplace_back(double(p.x()), double(p.y()));
        auto dec = decompose_convex_polygon_top_bottom(av);
        Vec2d q(double(rc(r)), double(rc(r)));
        if (c % 5 == 0) q = av[xs() % av.size()];
        std::printf(" %016" PRIx64 " %016" PRIx64 " -> %d", bits(q.x()), bits(q.y()), int(convex_polygons_intersect(a, b)));
        std::printf(" %zu", dec.first.size()); for (auto &v : dec.first) std::printf(" %016" PRIx64 " %016" PRIx64, bits(v.x()), bits(v.y()));
        std::printf(" %zu", dec.second.size()); for (auto &v : dec.second) std::printf(" %016" PRIx64 " %016" PRIx64, bits(v.x()), bits(v.y()));
        std::printf(" %d\n", int(inside_convex_polygon(dec, q)));
    }
    return 0;
}
