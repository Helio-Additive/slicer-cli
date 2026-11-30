// Native vectors for tests/nfp_convex_only_native_parity.rs: the pin's libnest2d
// nfp::nfpConvexOnly<ExPolygon, boost::rational<LargeInt>> (geometry_traits_nfp.hpp:271-385 with
// __nfp::buildPolygon :31-68), the NFP the arrangement uses (Arrange.cpp:42-48, NfpLevel::CONVEX_ONLY),
// compiled with slicer_cli's flags, on deterministic convex polygons (convex hulls of random points,
// counter-clockwise as the backend's Polygon; some with a repeated vertex, which the BBS code skips;
// rectangles and regular polygons, whose edges share directions).
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line: <n> <x y>*n <m> <x y>*m -> <k> <x y>*k <top.x top.y>
// (the stationary polygon, the orbiting one, the NFP contour, its reference vertex).
#include "libslic3r/Arrange.cpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include <cinttypes>
#include <cstdio>

using namespace Slic3r;

static uint64_t g_state = 0x13198A2E03707344ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static coord_t rc(int64_t span) { return coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span); }

static Polygon rand_convex(int c) {
    Polygon p;
    int kind = int(xs() % 4);
    int64_t span = (c % 2) ? 1000000 : 300;
    if (kind == 0) {                                   // rectangle
        coord_t x = rc(span), y = rc(span), w = 1 + coord_t(xs() % uint64_t(span)), h = 1 + coord_t(xs() % uint64_t(span));
        p.points = {Point(x, y), Point(x + w, y), Point(x + w, y + h), Point(x, y + h)};
        return p;
    }
    if (kind == 1) {                                   // regular polygon, shared edge directions
        int n = 3 + int(xs() % 6);
        double r = 10. + double(xs() % uint64_t(span));
        for (int i = 0; i < n; ++i) { double a = 2. * M_PI * i / n; p.points.emplace_back(coord_t(std::lround(r * std::cos(a))), coord_t(std::lround(r * std::sin(a)))); }
        p = Geometry::convex_hull(p.points);
        return p;
    }
    Points pts;
    for (int i = 0; i < 4 + int(xs() % 12); ++i) pts.emplace_back(rc(span), rc(span));
    p = Geometry::convex_hull(pts);
    if (kind == 3 && p.points.size() >= 3) p.points.insert(p.points.begin() + 1, p.points[1]); // repeated vertex
    return p;
}

int main() {
    using namespace libnest2d;
    for (int c = 0; c < 4000; ++c) {
        Polygon a = rand_convex(c), b = rand_convex(c);
        if (a.points.size() < 3 || b.points.size() < 3) continue;
        ExPolygon sh(a), other(b);
        auto res = nfp::nfpConvexOnly<ExPolygon, boost::rational<LargeInt>>(sh, other);
        std::printf("%zu", a.points.size()); for (const Point &q : a.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        std::printf(" %zu", b.points.size()); for (const Point &q : b.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        const Polygon &r = res.first.contour;
        std::printf(" -> %zu", r.points.size()); for (const Point &q : r.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        std::printf(" %d %d\n", int(res.second.x()), int(res.second.y()));
    }
    return 0;
}
