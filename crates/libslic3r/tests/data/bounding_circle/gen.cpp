// Native vectors for tests/bounding_circle_native_parity.rs: libnest2d's placers::boundingCircle /
// minimizeCircle (nfpplacer.hpp:407-463: the subplex optimizer over the centre's offset, 30 evaluations,
// relative score difference 1e-3) on convex hulls, compiled with slicer_cli's flags.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: K <n> <x y>* -> <cx> <cy> <r bits>
#include "libslic3r/Arrange.cpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xD1B54A32D192ED03ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
int main() {
    for (int c = 0; c < 2000; ++c) {
        int64_t span = (c % 3 == 0) ? 1000 : ((c % 3 == 1) ? 3000000 : 15000000);
        Points pts;
        coord_t ox = rc(10000000), oy = rc(10000000);
        for (int i = 0; i < 3 + int(xs() % 20); ++i) pts.emplace_back(ox + rc(span), oy + rc(span));
        Polygon hull = Geometry::convex_hull(pts);
        if (hull.points.size() < 3) continue;
        ExPolygon sh(hull);
        auto circ = libnest2d::placers::boundingCircle(sh);
        std::printf("K %zu", hull.points.size());
        for (auto &q : hull.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        std::printf(" -> %d %d %016" PRIx64 "\n", int(circ.center().x()), int(circ.center().y()), bits(circ.radius()));
    }
    return 0;
}
