// Native vectors for tests/point_extents_native_parity.rs: the pin's Point.cpp get_extents overloads
// (252-280: `get_extents<IncludeBoundary>(const Points &)`, `get_extents<IncludeBoundary>(const
// VecOfPoints &)` for both values of IncludeBoundary, and `get_extents(const std::vector<Vec2d> &)`),
// compiled with slicer_cli's flags, on deterministic point sets (empty, one point, duplicates,
// collinear, random).
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line:
//   p <n> <x y>*n -> <bbox false> <bbox true>            Points
//   v <m> (<n> <x y>*n)*m -> <bbox false> <bbox true>    VecOfPoints
//   d <n> (<x y as %a>)*n -> <bboxf>                     std::vector<Vec2d>
// a bbox `<defined> <min x> <min y> <max x> <max y>` (integers, or %a doubles for the bboxf).
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Point.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x9B05688C2B3E6C1FULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static Points rand_points() {
    Points pts;
    size_t n = xs() % 7;
    int kind = int(xs() % 4);
    for (size_t i = 0; i < n; ++i) {
        Point p(coord_t(xs() % 2000001) - 1000000, coord_t(xs() % 2000001) - 1000000);
        if (kind == 1 && i > 0) p = pts[0];                              // duplicates
        if (kind == 2 && i > 0) p = Point(pts[0].x(), p.y());            // collinear (vertical)
        pts.push_back(p);
    }
    return pts;
}
static void pts_out(const Points &p) { std::printf(" %zu", p.size()); for (const Point &q : p) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y())); }
static void bb(const BoundingBox &b) { std::printf(" %d %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64, int(b.defined), int64_t(b.min.x()), int64_t(b.min.y()), int64_t(b.max.x()), int64_t(b.max.y())); }

int main() {
    for (int c = 0; c < 3000; ++c) {
        Points p = rand_points();
        std::printf("p"); pts_out(p); std::printf(" ->"); bb(get_extents<false>(p)); bb(get_extents<true>(p)); std::printf("\n");
    }
    for (int c = 0; c < 1500; ++c) {
        VecOfPoints v(xs() % 4);
        for (Points &p : v) p = rand_points();
        std::printf("v %zu", v.size()); for (const Points &p : v) pts_out(p);
        std::printf(" ->"); bb(get_extents<false>(v)); bb(get_extents<true>(v)); std::printf("\n");
    }
    for (int c = 0; c < 1500; ++c) {
        std::vector<Vec2d> d(xs() % 6);
        for (Vec2d &q : d) q = Vec2d(double(int64_t(xs() % 2000001) - 1000000) / 977., double(int64_t(xs() % 2000001) - 1000000) / 131.);
        std::printf("d %zu", d.size()); for (const Vec2d &q : d) std::printf(" %a %a", q.x(), q.y());
        BoundingBoxf b = get_extents(d);
        std::printf(" -> %d %a %a %a %a\n", int(b.defined), b.min.x(), b.min.y(), b.max.x(), b.max.y());
    }
    return 0;
}
