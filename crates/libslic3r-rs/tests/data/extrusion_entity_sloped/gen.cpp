// Generator of the vectors of tests/extrusion_entity_sloped_native_parity.rs: libslic3r's ExtrusionEntity.cpp and
// ExtrusionEntity.hpp at the pin (references/BambuStudio/src/libslic3r; the override layer has no copy of them).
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
// Lines (integers in decimal, doubles as the 16 hexadecimal digits of their bits; a polyline as its number of
// points and the points, scaled):
//   C <role> <number of paths> { <polyline> } <seam_gap> <slope_min_length> <slope_max_segment_length>
//     <start_slope_ratio> <target_speed> <clip distance>           the ExtrusionLoopSloped constructor's input
//   K <starts> <paths> <ends>   after the constructor: each list as its size and, per path, <polyline> and, for
//     the sloped ones, <slope_begin.z_ratio> <slope_begin.e_ratio> <slope_end.z_ratio> <slope_end.e_ratio>
//   G <get_all_paths: size { number of points }>
//   V <slope_path_length> { <starts' slope_begin / slope_end speed_record> } { <ends' ...> }  after slowdown_slope_speed
//   A <starts> <ends> (polylines only) after clip_slope(<clip distance>)
//   E <starts> <ends> after clip_end(<clip distance>) of a fresh copy
//   F <starts> <ends> after clip_front(<clip distance>) of a fresh copy
//   I { <ratio> <z_ratio> <e_ratio> <speed_record> } <is_flat>   ExtrusionPathSloped::interpolate on the first start
//   P <polyline> <number of rectangles> { x0 y0 x1 y1 } <clip distance> <tolerance>   an ExtrusionPath's input
//   R <intersect_expolygons: n { <polyline> }> S <subtract_expolygons: ...> Q <clip_end: polyline>
//     M <simplify: polyline> H <as_polyline: polyline>
//   O <polygon> <is_clockwise> <check_seam_point_angle()> <check_seam_point_angle(0.5, 0.4)>   an ExtrusionLoop
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/ExPolygon.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x9E3779B97F4A7C15ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static int64_t rnd(int64_t lo, int64_t hi) { return lo + int64_t(lcg() % uint64_t(hi - lo + 1)); }
static double rndd(double lo, double hi) { return lo + (hi - lo) * double(lcg() % 1000000) / 1000000.; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static void pl(const Polyline &p)
{
    printf(" %zu", p.points.size());
    for (const Point &q : p.points)
        printf(" %lld %lld", (long long) q.x(), (long long) q.y());
}
static void sloped(const std::vector<ExtrusionPathSloped> &v, bool slopes)
{
    printf(" %zu", v.size());
    for (const ExtrusionPathSloped &p : v) {
        pl(p.polyline);
        if (slopes)
            printf(" %016llx %016llx %016llx %016llx", bits(p.slope_begin.z_ratio), bits(p.slope_begin.e_ratio),
                   bits(p.slope_end.z_ratio), bits(p.slope_end.e_ratio));
    }
}
static Polyline random_polyline(size_t n, int64_t step)
{
    Polyline p;
    int64_t x = rnd(-3000000, 3000000), y = rnd(-3000000, 3000000);
    for (size_t i = 0; i < n; ++i) {
        p.points.emplace_back(x, y);
        x += rnd(-step, step);
        y += rnd(-step, step);
    }
    return p;
}

int main()
{
    for (int c = 0; c < 400; ++c) {
        ExtrusionRole role = (lcg() & 1) ? erPerimeter : erExternalPerimeter;
        size_t np = size_t(rnd(1, 4));
        int64_t step = c % 2 == 0 ? 300000 : 3000000;
        ExtrusionPaths paths;
        Point last(rnd(-3000000, 3000000), rnd(-3000000, 3000000));
        for (size_t k = 0; k < np; ++k) {
            ExtrusionPath path(role, rndd(0.01, 0.1), float(rnd(300, 600)) / 1000.f, float(rnd(100, 300)) / 1000.f);
            path.polyline.points.push_back(last);
            size_t n = size_t(rnd(1, 8));
            for (size_t i = 0; i < n; ++i) {
                last = Point(last.x() + rnd(-step, step), last.y() + rnd(-step, step));
                path.polyline.points.push_back(last);
            }
            paths.push_back(path);
        }
        double seam_gap = double(rnd(0, 60000));
        // The constructor asserts that the slope fits in the loop (ExtrusionEntity.cpp 593-594).
        double total_mm = 0.;
        for (const ExtrusionPath &p : paths)
            total_mm += unscale_(p.length());
        double slope_min_length = std::min(rndd(0.5, 25.), total_mm * rndd(0.1, 0.95));
        double slope_max_segment_length = double(rnd(50000, 2000000));
        double start_slope_ratio = rndd(0., 1.);
        double target_speed = rndd(20., 300.);
        double clip = double(rnd(0, 3000000));
        printf("C %d %zu", int(role), paths.size());
        for (const ExtrusionPath &p : paths)
            pl(p.polyline);
        printf(" %016llx %016llx %016llx %016llx %016llx %016llx\n", bits(seam_gap), bits(slope_min_length),
               bits(slope_max_segment_length), bits(start_slope_ratio), bits(target_speed), bits(clip));
        ExtrusionPaths input = paths;
        ExtrusionLoopSloped loop(input, seam_gap, slope_min_length, slope_max_segment_length, start_slope_ratio);
        printf("K");
        sloped(loop.starts, true);
        printf(" %zu", loop.paths.size());
        for (const ExtrusionPath &p : loop.paths)
            pl(p.polyline);
        sloped(loop.ends, true);
        printf("\nG %zu", loop.get_all_paths().size());
        for (const ExtrusionPath *p : loop.get_all_paths())
            printf(" %zu", p->polyline.points.size());
        printf("\n");
        {
            ExtrusionLoopSloped l = loop;
            l.target_speed = target_speed;
            l.slowdown_slope_speed();
            printf("V %016llx %zu", bits(l.slope_path_length()), l.starts.size());
            for (const auto &p : l.starts)
                printf(" %016llx %016llx", bits(p.slope_begin.speed_record), bits(p.slope_end.speed_record));
            printf(" %zu", l.ends.size());
            for (const auto &p : l.ends)
                printf(" %016llx %016llx", bits(p.slope_begin.speed_record), bits(p.slope_end.speed_record));
            printf("\n");
        }
        { ExtrusionLoopSloped l = loop; l.clip_slope(clip); printf("A"); sloped(l.starts, false); sloped(l.ends, false); printf("\n"); }
        { ExtrusionLoopSloped l = loop; l.clip_end(clip); printf("E"); sloped(l.starts, false); sloped(l.ends, false); printf("\n"); }
        { ExtrusionLoopSloped l = loop; l.clip_front(clip); printf("F"); sloped(l.starts, false); sloped(l.ends, false); printf("\n"); }
        if (!loop.starts.empty()) {
            ExtrusionPathSloped s = loop.starts.front();
            s.slope_end.speed_record = target_speed;
            printf("I");
            for (double r : {0., 0.25, 0.5, rndd(0., 1.), 1.}) {
                ExtrusionPathSloped::Slope sl = s.interpolate(r);
                printf(" %016llx %016llx %016llx %016llx", bits(r), bits(sl.z_ratio), bits(sl.e_ratio), bits(sl.speed_record));
            }
            printf(" %d\n", int(s.is_flat()));
        }
    }
    for (int c = 0; c < 400; ++c) {
        ExtrusionPath path(erExternalPerimeter, rndd(0.01, 0.1), 0.45f, 0.2f);
        path.polyline = random_polyline(size_t(rnd(2, 12)), c % 2 == 0 ? 300000 : 2000000);
        size_t nr = size_t(rnd(1, 3));
        ExPolygons rects;
        printf("P");
        pl(path.polyline);
        printf(" %zu", nr);
        for (size_t k = 0; k < nr; ++k) {
            int64_t x0 = rnd(-4000000, 3000000), y0 = rnd(-4000000, 3000000);
            int64_t x1 = x0 + rnd(100000, 4000000), y1 = y0 + rnd(100000, 4000000);
            ExPolygon e;
            e.contour.points = {Point(x0, y0), Point(x1, y0), Point(x1, y1), Point(x0, y1)};
            rects.push_back(e);
            printf(" %lld %lld %lld %lld", (long long) x0, (long long) y0, (long long) x1, (long long) y1);
        }
        double clip = double(rnd(0, 4000000)), tol = double(rnd(0, 200000));
        printf(" %016llx %016llx\n", bits(clip), bits(tol));
        ExtrusionEntityCollection in, out;
        path.intersect_expolygons(rects, &in);
        path.subtract_expolygons(rects, &out);
        printf("R %zu", in.entities.size());
        for (const ExtrusionEntity *e : in.entities)
            pl(static_cast<const ExtrusionPath *>(e)->polyline);
        printf(" S %zu", out.entities.size());
        for (const ExtrusionEntity *e : out.entities)
            pl(static_cast<const ExtrusionPath *>(e)->polyline);
        ExtrusionPath q = path;
        q.clip_end(clip);
        printf(" Q");
        pl(q.polyline);
        ExtrusionPath m = path;
        m.simplify(tol);
        printf(" M");
        pl(m.polyline);
        printf(" H");
        pl(path.as_polyline());
        printf("\n");
        // A loop of one path closed on its first point.
        Polyline lp = random_polyline(size_t(rnd(3, 12)), c % 2 == 0 ? 50000 : 1500000);
        lp.points.push_back(lp.points.front());
        ExtrusionPath lpath(erExternalPerimeter, 0.05, 0.45f, 0.2f);
        lpath.polyline = lp;
        ExtrusionLoop loop(ExtrusionPaths{lpath});
        printf("O");
        pl(lp);
        printf(" %d %d %d\n", int(loop.is_clockwise()), int(loop.check_seam_point_angle()),
               int(loop.check_seam_point_angle(0.5, 0.4)));
    }
    return 0;
}
