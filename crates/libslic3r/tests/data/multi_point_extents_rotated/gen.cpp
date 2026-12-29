// Native vectors for tests/multi_point_extents_rotated_native_parity.rs: the pin's MultiPoint.cpp
// get_extents_rotated(const Points &, double) and get_extents_rotated(const MultiPoint &, double)
// (441-470), compiled with slicer_cli's flags, on deterministic point sets and angles.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line: <n> <x y>*n <angle %a> -> <bbox of the Points> <bbox of a Polyline of them>
// a bbox `<defined> <min x y> <max x y>`.
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/MultiPoint.hpp"
#include "libslic3r/Polyline.hpp"

using namespace Slic3r;

static uint64_t g_state = 0xA4093822299F31D0ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static void bb(const BoundingBox &b) { std::printf(" %d %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64, int(b.defined), int64_t(b.min.x()), int64_t(b.min.y()), int64_t(b.max.x()), int64_t(b.max.y())); }

int main() {
    for (int c = 0; c < 5000; ++c) {
        Points pts(xs() % 7);
        int64_t span = (c % 2) ? 30000000 : 100000;
        for (Point &p : pts) p = Point(coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span), coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span));
        double angle = (c % 5 == 0) ? double(int(xs() % 8)) * M_PI / 4. : double(int64_t(xs() % 2000001) - 1000000) / 1e5;
        std::printf("%zu", pts.size());
        for (const Point &p : pts) std::printf(" %" PRId64 " %" PRId64, int64_t(p.x()), int64_t(p.y()));
        std::printf(" %a ->", angle);
        bb(get_extents_rotated(pts, angle));
        bb(get_extents_rotated(Polyline(pts), angle));
        std::printf("\n");
    }
    return 0;
}
