// Native vectors for tests/line_rotate_native_parity.rs: Line::rotate(double angle, const Point &center)
// (Line.hpp 161, Point::rotate of Point.cpp 48-58 on both ends) of the pin.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Line.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x1D8E4E27C47D124FULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
int main() {
    for (int c = 0; c < 5000; ++c) {
        int64_t s = (c % 3 == 0) ? 1000 : (c % 3 == 1 ? 1000000 : 100000000);
        Line l(Point(rc(s), rc(s)), Point(rc(s), rc(s)));
        Point center(rc(s), rc(s));
        double angle = (c % 5 == 0) ? M_PI * double(int(xs() % 8)) / 4. : (rd() - 0.5) * 4. * M_PI;
        std::printf("L %d %d %d %d %d %d %016" PRIx64, int(l.a.x()), int(l.a.y()), int(l.b.x()), int(l.b.y()), int(center.x()), int(center.y()), bits(angle));
        l.rotate(angle, center);
        std::printf(" -> %d %d %d %d\n", int(l.a.x()), int(l.a.y()), int(l.b.x()), int(l.b.y()));
    }
    return 0;
}
