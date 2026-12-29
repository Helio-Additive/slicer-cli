// Native vectors for tests/line_member_distances_native_parity.rs: the pin's Line member overloads
// distance_to_squared(const Point &), distance_to_squared(const Point &, Point *closest_point) and
// distance_to_infinite_squared(const Point &, Point *closest_point) (Line.hpp:167-170, through
// line_alg::distance_to_squared / distance_to_infinite_squared, Line.hpp:41-100), compiled with
// slicer_cli's flags, on deterministic lines and points (random, degenerate lines, points beyond either end).
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line, doubles as %a:
//   <a.x a.y> <b.x b.y> <p.x p.y> -> <d2> <d2c> <c.x c.y> <di2> <ci.x ci.y>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include "libslic3r/Line.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x3243F6A8885A308DULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static coord_t rc(int64_t span) { return coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span); }

int main() {
    for (int c = 0; c < 20000; ++c) {
        int64_t span = (c % 3 == 0) ? 30000000 : (c % 3 == 1) ? 200000 : 50;
        Point a(rc(span), rc(span)), b(rc(span), rc(span)), p(rc(span), rc(span));
        if (xs() % 8 == 0) b = a;
        Line l(a, b);
        Point cl(0, 0), ci(0, 0);
        double d2 = l.distance_to_squared(p);
        double d2c = l.distance_to_squared(p, &cl);
        double di2 = l.distance_to_infinite_squared(p, &ci);
        std::printf("%d %d %d %d %d %d -> %a %a %d %d %a %d %d\n", int(a.x()), int(a.y()), int(b.x()), int(b.y()), int(p.x()), int(p.y()),
                    d2, d2c, int(cl.x()), int(cl.y()), di2, int(ci.x()), int(ci.y()));
    }
    return 0;
}
