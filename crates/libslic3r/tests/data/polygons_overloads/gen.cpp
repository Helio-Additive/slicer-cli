// Native vectors for tests/polygons_overloads_native_parity.rs: the pin's Polygons overloads of
// Polygon.cpp / Polygon.hpp (get_extents 416-425, get_extents_rotated 432-441, remove_sticks 566-588,
// remove_collinear 652-657, to_points hpp 190-197) and polygon_is_convex(const Points &) (453-469),
// compiled with slicer_cli's flags, on deterministic polygon sets (sticks, collinear runs,
// duplicates, convex and concave polygons, empty sets).
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line:
//   <m> (<n> <x y>*n)*m <angle %a> -> <bbox> <bbox rotated> <convex of each polygon>*m
//     <remove_sticks result> <polygons after remove_sticks> <polygons after remove_collinear> <points>
// a bbox `<defined> <min x y> <max x y>`, polygons `<m> (<n> <x y>*n)*m`, points `<n> <x y>*n`.
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Polygon.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x1F83D9ABFB41BD6BULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static Polygon rand_poly() {
    Polygon p;
    int kind = int(xs() % 5);
    size_t n = 3 + xs() % 6;
    if (kind == 0) {            // convex: points on a circle in order
        double r = 1000. + double(xs() % 100000);
        for (size_t i = 0; i < n; ++i) { double a = 2. * M_PI * double(i) / double(n); p.points.emplace_back(coord_t(r * std::cos(a)), coord_t(r * std::sin(a))); }
        return p;
    }
    for (size_t i = 0; i < n; ++i) p.points.emplace_back(coord_t(xs() % 200001) - 100000, coord_t(xs() % 200001) - 100000);
    if (kind == 1 && n > 3) p.points[2] = p.points[0];                                    // a stick
    if (kind == 2) { Point a = p.points[0], b = p.points[1]; p.points.insert(p.points.begin() + 1, (a + b) / 2); } // collinear
    if (kind == 3) p.points.push_back(p.points.back());                                   // duplicate
    return p;
}
static void pts(const Points &p) { std::printf(" %zu", p.size()); for (const Point &q : p) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y())); }
static void polys(const Polygons &pp) { std::printf(" %zu", pp.size()); for (const Polygon &p : pp) pts(p.points); }
static void bb(const BoundingBox &b) { std::printf(" %d %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64, int(b.defined), int64_t(b.min.x()), int64_t(b.min.y()), int64_t(b.max.x()), int64_t(b.max.y())); }

int main() {
    for (int c = 0; c < 3000; ++c) {
        Polygons pp(xs() % 4);
        for (Polygon &p : pp) p = rand_poly();
        double angle = double(xs() % 6283) / 1000.;
        polys(pp); std::printf(" %a ->", angle);
        bb(get_extents(pp)); bb(get_extents_rotated(pp, angle));
        for (const Polygon &p : pp) std::printf(" %d", int(polygon_is_convex(p.points)));
        Polygons st = pp; bool r = remove_sticks(st); std::printf(" %d", int(r)); polys(st);
        Polygons co = pp; remove_collinear(co); polys(co);
        pts(to_points(pp));
        std::printf("\n");
    }
    return 0;
}
