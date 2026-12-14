// Native vectors for tests/bounding_box_members_native_parity.rs: the pin's BoundingBox members (BoundingBox.hpp
// / BoundingBox.cpp: size, radius, center, scale, translate, offset, inflated, contains(Point), overlap,
// align_to_grid, rotated(angle)), compiled with slicer_cli's flags, on deterministic boxes built from 1-4
// points (one point, zero-width, random; an empty set leaves the pin's box uninitialised), to compare BOTH Rust bounding box types with them.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line (integers decimal, doubles %a):
//   <n> <x y>*n <other: n2 <x y>*n2> <p.x p.y> <factor> <dx dy> <delta> <cell> <angle>
//   -> <box> | size <x y> | radius <r> | center <x y> | scale <box> | translate <box> | offset <box>
//      | inflated <box> | contains <0/1> | overlap <0/1> | align <box> | rotated <box>
// a box `<defined> <min x y> <max x y>`.
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include "libslic3r/BoundingBox.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x082EFA98EC4E6C89ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static coord_t rc(int64_t span) { return coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span); }
static Points rand_points(int64_t span) {
    // At least one point: BoundingBoxBase(It from, It to) leaves min, max and defined uninitialised
    // for an empty range (BoundingBox.hpp:27-31, 89-102).
    Points p(1 + xs() % 4);
    for (Point &q : p) q = Point(rc(span), rc(span));
    if (p.size() >= 2 && xs() % 4 == 0) p[1] = Point(p[0].x(), p[1].y());
    return p;
}
static void pts(const Points &p) { std::printf(" %zu", p.size()); for (const Point &q : p) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y())); }
static void bb(const BoundingBox &b) { std::printf(" %d %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64, int(b.defined), int64_t(b.min.x()), int64_t(b.min.y()), int64_t(b.max.x()), int64_t(b.max.y())); }

int main() {
    for (int c = 0; c < 6000; ++c) {
        int64_t span = (c % 3 == 0) ? 30000000 : (c % 3 == 1) ? 100000 : 100;
        Points a = rand_points(span), o = rand_points(span);
        Point p(rc(span), rc(span));
        double factor = double(int64_t(xs() % 4001)) / 1000.;
        double dx = double(int64_t(xs() % 2000001) - 1000000) / 7., dy = double(int64_t(xs() % 2000001) - 1000000) / 3.;
        double delta = double(int64_t(xs() % 200001) - 100000) / 9.;
        coord_t cell = coord_t(1 + xs() % 100000);
        double angle = double(int64_t(xs() % 2000001) - 1000000) / 1e5;
        BoundingBox box(a), other(o);
        pts(a); pts(o); std::printf(" %" PRId64 " %" PRId64 " %a %a %a %a %" PRId64 " %a ->", int64_t(p.x()), int64_t(p.y()), factor, dx, dy, delta, int64_t(cell), angle);
        bb(box);
        Point sz = box.size(); std::printf(" | %" PRId64 " %" PRId64, int64_t(sz.x()), int64_t(sz.y()));
        std::printf(" | %a", box.radius());
        Point ce = box.center(); std::printf(" | %" PRId64 " %" PRId64, int64_t(ce.x()), int64_t(ce.y()));
        { BoundingBox b = box; b.scale(factor); std::printf(" |"); bb(b); }
        { BoundingBox b = box; b.translate(dx, dy); std::printf(" |"); bb(b); }
        { BoundingBox b = box; b.offset(delta); std::printf(" |"); bb(b); }
        { std::printf(" |"); bb(box.inflated(delta)); }
        std::printf(" | %d", int(box.contains(p)));
        std::printf(" | %d", int(box.overlap(other)));
        { BoundingBox b = box; b.align_to_grid(cell); std::printf(" |"); bb(b); }
        { std::printf(" |"); bb(box.rotated(angle)); }
        std::printf("\n");
    }
    return 0;
}
