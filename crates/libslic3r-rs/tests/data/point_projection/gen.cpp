// Native vectors for tests/point_projection_native_parity.rs: the pin's Point::projection_onto(const
// Line &) (Point.cpp:157-180) and Point::projection_onto(const MultiPoint &) (141-155), compiled with
// slicer_cli's flags (clang contracts the first product of theta's numerator into a multiply-add, as
// build-bambu's Point.cpp.o has it: fmul d3 = (b.y - p.y) * ly; fmadd d2 = (b.x - p.x) * lx + d3), on
// deterministic points and segments: random ones over 0-600 mm, points near a segment's perpendicular
// through an end (theta near 0 and 1), long thin segments, coincident ends, collinear points.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line, integers decimal:
//   l <p.x p.y> <a.x a.y> <b.x b.y> -> <x y>             projection_onto(Line(a, b))
//   m <p.x p.y> <n> <x y>*n -> <x y>                     projection_onto(Polyline of the n points)
// The `l` lines end with up to 3,000 cases found by search (points on or within two units of a
// segment) where an unfused numerator, computed here in separate statements so not contracted, would
// give a different point: they separate the arms.
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include "libslic3r/Line.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polyline.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x6A09E667F3BCC909ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static double unit() { return double(xs() >> 11) / 9007199254740992.0; }
static coord_t rc(double span) { return coord_t(std::llround((unit() * 2. - 1.) * span)); }

// Point.cpp:170-179 with the numerator's two products rounded separately (each in its own statement).
static Point projection_unfused(const Point &p, const Line &line) {
    if (line.a == line.b) return line.a;
    double lx = (double)(line.b(0) - line.a(0));
    double ly = (double)(line.b(1) - line.a(1));
    volatile double m0 = (double)(line.b(0) - p(0)) * lx;
    volatile double m1 = (double)(line.b(1) - p(1)) * ly;
    double num = m0 + m1;
    volatile double d0 = lx * lx;
    volatile double d1 = ly * ly;
    double theta = num / (d0 + d1);
    if (0.0 <= theta && theta <= 1.0) {
        volatile double ax = theta * double(line.a.x()), bx = (1.0 - theta) * double(line.b.x());
        volatile double ay = theta * double(line.a.y()), by = (1.0 - theta) * double(line.b.y());
        return Point(coord_t(ax + bx), coord_t(ay + by));
    }
    return ((line.a - p).cast<double>().squaredNorm() < (line.b - p).cast<double>().squaredNorm()) ? line.a : line.b;
}

int main() {
    for (int c = 0; c < 60000; ++c) {
        double span = (c % 4 == 0) ? 3.0e7 : (c % 4 == 1) ? 2.0e6 : (c % 4 == 2) ? 5.0e4 : 300.;
        Point a(rc(span), rc(span)), b(rc(span), rc(span));
        Point p(rc(span), rc(span));
        switch (xs() % 6) {
        case 0: b = a; break;                                    // coincident ends
        case 1: {                                                 // near the perpendicular through a or b
            Point e = (xs() & 1) ? a : b;
            double dx = double(b.x() - a.x()), dy = double(b.y() - a.y());
            double t = (unit() - 0.5) * 1e-3;
            p = Point(coord_t(e.x() + t * dx - dy * unit()), coord_t(e.y() + t * dy + dx * unit()));
            break;
        }
        case 2: {                                                 // on the segment's line
            double t = unit() * 1.4 - 0.2;
            p = Point(coord_t(a.x() + t * (b.x() - a.x())), coord_t(a.y() + t * (b.y() - a.y())));
            break;
        }
        case 3: b = Point(a.x() + rc(span), a.y() + rc(3.)); break; // long thin, nearly axis-parallel
        default: break;
        }
        Point r = p.projection_onto(Line(a, b));
        std::printf("l %d %d %d %d %d %d -> %d %d\n", int(p.x()), int(p.y()), int(a.x()), int(a.y()), int(b.x()), int(b.y()), int(r.x()), int(r.y()));
    }
    for (int found = 0, tries = 0; found < 3000 && tries < 200000000; ++tries) {
        // A point exactly on the segment (a + j * d, b = a + m * d): the exact projection is the point
        // itself, an integer, so a one-ulp difference in theta moves the truncated result.
        double span = (tries % 3 == 0) ? 3.0e7 : (tries % 3 == 1) ? 2.0e6 : 5.0e4;
        Point a(rc(span), rc(span));
        coord_t dx = rc(2000.), dy = rc(2000.);
        if (dx == 0 && dy == 0) continue;
        coord_t m = 2 + coord_t(xs() % 2000), j = 1 + coord_t(xs() % (m - 1));
        Point b(a.x() + m * dx, a.y() + m * dy), p(a.x() + j * dx, a.y() + j * dy);
        if (xs() % 3 == 0) p += Point(rc(2.), rc(2.));
        Line line(a, b);
        Point r = p.projection_onto(line);
        if (r == projection_unfused(p, line)) continue;
        ++found;
        std::printf("l %d %d %d %d %d %d -> %d %d\n", int(p.x()), int(p.y()), int(a.x()), int(a.y()), int(b.x()), int(b.y()), int(r.x()), int(r.y()));
    }
    for (int c = 0; c < 4000; ++c) {
        double span = (c % 2) ? 2.0e6 : 5.0e4;
        Polyline pl;
        size_t n = 1 + xs() % 8;
        for (size_t i = 0; i < n; ++i) pl.points.emplace_back(rc(span), rc(span));
        Point p(rc(span), rc(span));
        Point r = p.projection_onto(pl);
        std::printf("m %d %d %zu", int(p.x()), int(p.y()), n);
        for (const Point &q : pl.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        std::printf(" -> %d %d\n", int(r.x()), int(r.y()));
    }
    return 0;
}
