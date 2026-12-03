// Generator of the vectors of tests/arachne_extrusion_line_native_parity.rs: libslic3r's
// Arachne/utils/ExtrusionLine.cpp and ExtrusionLine.hpp at the pin (references/BambuStudio/src/libslic3r; the
// override layer has no copy of them).
//
// Build, with REPO = this repository, BUILD = a built tree of the Bambu Studio engine (docs/building.md,
// -DENGINE=bambu) and DATA = this directory: compile with the compile line the build uses for a libslic3r
// source (its defines and include directories, the override layer $REPO/libslic3r/bambustudio before the pin,
// -std=c++17 -O3 -DNDEBUG and the forced include of cgal_54_compat.hpp), then link with the build's
// libslic3r_core and the libraries it links:
//
//   c++ <the build's defines and include directories> -std=c++17 -O3 -DNDEBUG \
//       -include $REPO/libslic3r/bambustudio/cgal_54_compat.hpp -c $DATA/gen.cpp -o gen.o
//   c++ gen.o $BUILD/libslic3r_core.a <the libraries libslic3r_core links> -o gen
//   ./gen > $DATA/vectors.txt && gzip -9n $DATA/vectors.txt
//
// Made on macOS arm64 with Apple clang and libc++. Inputs from a fixed linear congruential generator.
// Lines (integers in decimal, doubles as the 16 hexadecimal digits of their bits):
//   L <is_closed> <inset_idx> <is_odd> <n> { <x> <y> <w> <perimeter_index> <hole_compensation_flag> }
//   R <getLength> <polylineLength> <getMinimalWidth> <is_contour> <area or -> <shouldApplyHoleCompensation(0.8)>
//     <shouldApplyHoleCompensation(0.5)> <toPolygon: n { x y }>
//   T <to_thick_polyline: n { x y } m { w }>              (lines of two junctions or more)
//   P <to_polygon: n { x y }>                             (closed lines whose last junction repeats the first)
//   S <smallest_line_segment_squared> <allowed_error_distance_squared> <maximum_extrusion_area_deviation>
//     <n> { <x> <y> <w> }                                 (the line after ExtrusionLine::simplify)
//   D <ax> <ay> <aw> <bx> <by> <bw> <cx> <cy> <cw> <error> <weighted_average_width>
//                                                         (ExtrusionLine::calculateExtrusionAreaDeviationError)
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "libslic3r/Arachne/utils/ExtrusionLine.hpp"

using namespace Slic3r;
using namespace Slic3r::Arachne;

static uint64_t g_state = 0x2545F4914F6CDD1DULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static int64_t rnd(int64_t lo, int64_t hi) { return lo + int64_t(lcg() % uint64_t(hi - lo + 1)); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }

static void print_line(const ExtrusionLine &l)
{
    printf("L %d %lld %d %zu", int(l.is_closed), (long long) l.inset_idx, int(l.is_odd), l.junctions.size());
    for (const ExtrusionJunction &j : l.junctions)
        printf(" %lld %lld %lld %lld %d", (long long) j.p.x(), (long long) j.p.y(), (long long) j.w,
               (long long) j.perimeter_index, int(j.hole_compensation_flag));
    printf("\n");
}

int main()
{
    for (int c = 0; c < 600; ++c) {
        bool closed = (lcg() & 1) != 0;
        size_t n = size_t(rnd(closed ? 3 : 2, 14));
        int64_t step = c % 3 == 0 ? 2000 : (c % 3 == 1 ? 20000 : 200000);
        ExtrusionLine line(size_t(rnd(0, 4)), (lcg() & 1) != 0, closed);
        int64_t x = rnd(-1000000, 1000000), y = rnd(-1000000, 1000000);
        bool all_flags = (lcg() % 4) == 0;
        for (size_t i = 0; i < n; ++i) {
            line.junctions.emplace_back(Point(x, y), coord_t(rnd(20000, 60000)), coord_t(line.inset_idx),
                                        all_flags || (lcg() % 3) == 0);
            x += rnd(-step, step);
            y += rnd(-step, step);
        }
        // A closed line half of the time repeats its first junction at its end (as Arachne's loops do).
        bool dup = closed && (lcg() & 1) != 0;
        if (dup)
            line.junctions.push_back(line.junctions.front());
        print_line(line);
        printf("R %lld %lld %lld %d", (long long) line.getLength(), (long long) line.polylineLength(),
               (long long) line.getMinimalWidth(), int(line.is_contour()));
        if (line.is_closed)
            printf(" %016llx", (unsigned long long) bits(line.area()));
        else
            printf(" -");
        printf(" %d %d", int(line.shouldApplyHoleCompensation()), int(line.shouldApplyHoleCompensation(0.5)));
        Polygon poly = line.toPolygon();
        printf(" %zu", poly.points.size());
        for (const Point &p : poly.points)
            printf(" %lld %lld", (long long) p.x(), (long long) p.y());
        printf("\n");
        if (line.junctions.size() >= 2) {
            ThickPolyline tp = to_thick_polyline(line);
            printf("T %zu", tp.points.size());
            for (const Point &p : tp.points)
                printf(" %lld %lld", (long long) p.x(), (long long) p.y());
            printf(" %zu", tp.width.size());
            for (coord_t w : tp.width)
                printf(" %lld", (long long) w);
            printf("\n");
        }
        if (dup && line.junctions.size() >= 3) {
            Polygon p2 = to_polygon(line);
            printf("P %zu", p2.points.size());
            for (const Point &p : p2.points)
                printf(" %lld %lld", (long long) p.x(), (long long) p.y());
            printf("\n");
        }
        const int64_t params[3][3] = {{5000LL * 5000LL, 250LL * 250LL, 50000LL},
                                      {50000LL * 50000LL, 2500LL * 2500LL, 2000000LL},
                                      {500000LL * 500000LL, 25000LL * 25000LL, 200000000LL}};
        for (const auto &pr : params) {
            ExtrusionLine s = line;
            s.simplify(pr[0], pr[1], pr[2]);
            printf("S %lld %lld %lld %zu", (long long) pr[0], (long long) pr[1], (long long) pr[2], s.junctions.size());
            for (const ExtrusionJunction &j : s.junctions)
                printf(" %lld %lld %lld", (long long) j.p.x(), (long long) j.p.y(), (long long) j.w);
            printf("\n");
        }
    }
    for (int c = 0; c < 2000; ++c) {
        int64_t s = c % 2 == 0 ? 5000 : 500000;
        ExtrusionJunction a(Point(rnd(-s, s), rnd(-s, s)), coord_t(rnd(20000, 60000)), 0);
        ExtrusionJunction b(Point(rnd(-s, s), rnd(-s, s)), c % 5 == 0 ? a.w : coord_t(rnd(20000, 60000)), 0);
        ExtrusionJunction cc(Point(rnd(-s, s), rnd(-s, s)), coord_t(rnd(20000, 60000)), 0);
        coord_t waw = -1;
        int64_t err = ExtrusionLine::calculateExtrusionAreaDeviationError(a, b, cc, waw);
        printf("D %lld %lld %lld %lld %lld %lld %lld %lld %lld %lld %lld\n", (long long) a.p.x(), (long long) a.p.y(),
               (long long) a.w, (long long) b.p.x(), (long long) b.p.y(), (long long) b.w, (long long) cc.p.x(),
               (long long) cc.p.y(), (long long) cc.w, (long long) err, (long long) waw);
    }
    return 0;
}
