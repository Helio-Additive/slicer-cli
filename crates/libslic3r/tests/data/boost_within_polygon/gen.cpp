// Native vectors for tests/boost_within_polygon_native_parity.rs: libnest2d's sl::isInside(shape, bin) for two
// ExPolygons (boost_alg.hpp 378-382: boost::geometry::within over counter-clockwise open int32_t polygons), as
// AutoArranger<ExPolygon>'s object function asks it for the pile's convex hull and an irregular bed (Arrange.cpp
// 852-883): 1 inside, 0 not, T when boost throws (boost::numeric::bad_numeric_cast from the cartesian intersection
// strategy's cast of the intersection point back to int32_t).
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/libslic3r.h"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include <libnest2d/backends/libslic3r/geometries.hpp>
#include <cinttypes>
#include <cstdio>
using namespace Slic3r;
static uint64_t g = 0x5851F42D4C957F2DULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static void pr(const ExPolygon &e) {
    std::printf(" %zu", e.contour.points.size());
    for (auto &q : e.contour.points) std::printf(" %d %d", int(q.x()), int(q.y()));
    std::printf(" %zu", e.holes.size());
    for (auto &h : e.holes) { std::printf(" %zu", h.points.size()); for (auto &q : h.points) std::printf(" %d %d", int(q.x()), int(q.y())); }
}
int main() {
    for (int c = 0; c < 4000; ++c) {
        // an irregular bed as the arrangement test makes them: chamfered corners or an L shape, scaled coordinates
        coord_t bw = coord_t(90000000 + xs() % 200000000), bh = coord_t(90000000 + xs() % 200000000);
        coord_t bx = (c % 4 == 1) ? coord_t(500000) : 0;
        coord_t ch = coord_t(std::min(bw, bh) / (4 + int(xs() % 4)));
        ExPolygon bed;
        if (xs() % 2)
            bed.contour.points = {Point(bx + ch, bx), Point(bx + bw - ch, bx), Point(bx + bw, bx + ch), Point(bx + bw, bx + bh - ch), Point(bx + bw - ch, bx + bh),
                                  Point(bx + ch, bx + bh), Point(bx, bx + bh - ch), Point(bx, bx + ch)};
        else
            bed.contour.points = {Point(bx, bx), Point(bx + bw, bx), Point(bx + bw, bx + bh / 2), Point(bx + bw / 2, bx + bh / 2), Point(bx + bw / 2, bx + bh), Point(bx, bx + bh)};
        // a convex hull of a pile: inside, across the boundary or outside, small to bed-sized
        Points pts;
        int n = 3 + int(xs() % 12);
        coord_t cx = bx + coord_t(xs() % uint64_t(bw)), cy = bx + coord_t(xs() % uint64_t(bh));
        int64_t r = 1000000 + int64_t(xs() % uint64_t(std::max<coord_t>(bw, bh) / 2));
        if (c % 5 == 0) { cx = bx + bw / 2; cy = bx + bh / 2; }
        for (int i = 0; i < n; ++i) pts.emplace_back(coord_t(cx + rc(r)), coord_t(cy + rc(r)));
        ExPolygon hull(Geometry::convex_hull(pts));
        int res;
        try {
            res = libnest2d::shapelike::isInside(hull, bed) ? 1 : 0;
        } catch (std::exception &) {
            res = 2;
        }
        std::printf("W");
        pr(hull);
        pr(bed);
        std::printf(" -> %s\n", res == 2 ? "T" : (res ? "1" : "0"));
    }
    return 0;
}
