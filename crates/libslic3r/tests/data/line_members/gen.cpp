// Native vectors for tests/line_members_native_parity.rs: Line::scale, Line::translate(const Point&),
// Line::reverse (Line.hpp 158-162) and line_alg::intersection(const Line&, const Line&, Point*) (Line.hpp 123-148)
// of the pin.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Line.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xA54FF53A5F1D36F1ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
int main() {
    for (int c = 0; c < 4000; ++c) {
        int64_t s = (c % 3 == 0) ? 1000 : (c % 3 == 1 ? 1000000 : 50000000);
        Line l(Point(rc(s), rc(s)), Point(rc(s), rc(s)));
        Line m(Point(rc(s), rc(s)), Point(rc(s), rc(s)));
        if (c % 7 == 0) m = Line(l.a, Point(l.a.x() + (l.b.x() - l.a.x()) * 2, l.a.y() + (l.b.y() - l.a.y()) * 2));  // collinear
        if (c % 11 == 0) m = Line(Point((l.a.x() + l.b.x()) / 2, rc(s)), Point((l.a.x() + l.b.x()) / 2, rc(s)));
        double f = (c % 5 == 0) ? double(int(xs() % 5)) - 2. : (rd() - 0.5) * 6.;
        Point t(rc(s), rc(s));
        std::printf("L %d %d %d %d %d %d %d %d %016" PRIx64 " %d %d ->", int(l.a.x()), int(l.a.y()), int(l.b.x()), int(l.b.y()),
                    int(m.a.x()), int(m.a.y()), int(m.b.x()), int(m.b.y()), bits(f), int(t.x()), int(t.y()));
        Line ls = l; ls.scale(f);
        Line lt = l; lt.translate(t);
        Line lr = l; lr.reverse();
        Point ip(0, 0);
        bool hit = line_alg::intersection(l, m, &ip);
        std::printf(" %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n", int(ls.a.x()), int(ls.a.y()), int(ls.b.x()), int(ls.b.y()),
                    int(lt.a.x()), int(lt.a.y()), int(lt.b.x()), int(lt.b.y()), int(lr.a.x()), int(lr.a.y()), int(lr.b.x()), int(lr.b.y()),
                    int(hit), int(hit ? ip.x() : 0), int(hit ? ip.y() : 0));
    }
    return 0;
}
