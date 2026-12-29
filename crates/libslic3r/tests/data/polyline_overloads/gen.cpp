// Native vectors for tests/polyline_overloads_native_parity.rs: the pin's Polyline.cpp get_extents
// (517-531: a Polyline and Polylines) and Polyline.hpp to_lines (170-195: a Polyline and Polylines),
// compiled with slicer_cli's flags, on deterministic polylines (one point, duplicates, random; not empty:
// to_lines(const Polylines &) is undefined for an empty polyline).
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line:
//   <m> (<n> <x y>*n)*m -> <bbox of the first polyline (m > 0) or 0 0 0 0 0> <bbox of all>
//     <lines of the first polyline> <lines of all>
// a bbox `<defined> <min x y> <max x y>`, lines `<k> (<ax ay bx by>)*k`.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Polyline.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x452821E638D01377ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static void bb(const BoundingBox &b) { std::printf(" %d %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64, int(b.defined), int64_t(b.min.x()), int64_t(b.min.y()), int64_t(b.max.x()), int64_t(b.max.y())); }
static void lines(const Lines &ls) { std::printf(" %zu", ls.size()); for (const Line &l : ls) std::printf(" %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64, int64_t(l.a.x()), int64_t(l.a.y()), int64_t(l.b.x()), int64_t(l.b.y())); }

int main() {
    for (int c = 0; c < 4000; ++c) {
        Polylines pls(xs() % 4);
        for (Polyline &pl : pls) {
            size_t n = 1 + xs() % 5; // to_lines(const Polylines &) runs points.end()-1 on an empty polyline (undefined)
            for (size_t i = 0; i < n; ++i) {
                if (i > 0 && xs() % 5 == 0) pl.points.push_back(pl.points.back());
                else pl.points.emplace_back(coord_t(xs() % 2000001) - 1000000, coord_t(xs() % 2000001) - 1000000);
            }
        }
        std::printf("%zu", pls.size());
        for (const Polyline &pl : pls) { std::printf(" %zu", pl.points.size()); for (const Point &q : pl.points) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y())); }
        std::printf(" ->");
        if (!pls.empty()) bb(get_extents(pls.front())); else std::printf(" 0 0 0 0 0");
        bb(get_extents(pls));
        if (!pls.empty()) lines(to_lines(pls.front())); else std::printf(" 0");
        lines(to_lines(pls));
        std::printf("\n");
    }
    return 0;
}
