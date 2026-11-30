// Native vectors for tests/nest_convex_hull_native_parity.rs: libnest2d's shapelike::convexHull of a set of
// shapes (geometry_traits.hpp:1115-1124, the contours concatenated, then :1036-1039 / 1047-1112 the monotone
// chain over the contour) as the arrangement's object function and finalAlign call it, compiled with
// slicer_cli's flags. Shapes: random contours (convex and not), repeated and collinear points, closed contours.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: H <k> (<n> <x y>*)* -> <m> <x y>*
#include "libslic3r/Arrange.cpp"
#include <cinttypes>
#include <cstdio>
using namespace Slic3r;
static uint64_t g = 0x9E3779B185EBCA87ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
int main() {
    for (int c = 0; c < 3000; ++c) {
        int64_t span = (c % 3 == 0) ? 10 : ((c % 3 == 1) ? 3000000 : 20000000);
        int k = 1 + int(xs() % 4);
        std::vector<ExPolygon> shapes;
        for (int i = 0; i < k; ++i) {
            Polygon p;
            int n = 1 + int(xs() % 8);
            if (xs() % 5 == 0) {  // collinear run
                Point a(rc(span), rc(span)), d(rc(5), rc(5));
                for (int j = 0; j < n; ++j) p.points.push_back(a + Point(d.x() * j, d.y() * j));
            } else
                for (int j = 0; j < n; ++j) p.points.emplace_back(rc(span), rc(span));
            if (xs() % 4 == 0 && !p.points.empty()) p.points.push_back(p.points.front());  // closed
            if (xs() % 4 == 0 && p.points.size() > 1) p.points.insert(p.points.begin() + 1, p.points[1]);
            shapes.emplace_back(p);
        }
        ExPolygon hull = libnest2d::shapelike::convexHull(shapes);
        std::printf("H %d", k);
        for (auto &e : shapes) { std::printf(" %zu", e.contour.points.size()); for (auto &q : e.contour.points) std::printf(" %d %d", int(q.x()), int(q.y())); }
        std::printf(" -> %zu", hull.contour.points.size());
        for (auto &q : hull.contour.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        std::printf("\n");
    }
    return 0;
}
