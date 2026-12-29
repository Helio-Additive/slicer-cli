// Vectors for tests/tree_support_helpers_native_parity.rs: TreeSupport.cpp's geometry helpers at the pin:
// `dot_with_unscale`, `vsize2_with_unscale`, `normal` (56-71), `move_inside_expoly` (275-399), `move_inside_expolys`
// (401-433), `find_closest_ex` (526-548), `move_outside_expolys` (545-548), `is_inside_ex` of ExPolygons (550-566),
// `move_out_expolys` (569-597), `bounding_box_middle` (599-602), `is_stable` (785-793) and
// `avoid_object_remove_extra_small_parts` (the first ExPolygon minus the others, the largest piece).
// They are static / inline in TreeSupport.cpp: TreeSupport.cpp is included, so its symbols come from this file.
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// Lines (doubles as 16 hex digits of their bits):
//   D <ax> <ay> <bx> <by> <scale> | <dot_with_unscale(a, b)> <vsize2_with_unscale(a)> <normal(a, scale): x y>
//   E <expolygon count> (<contour n x y ...> <hole count> (<n x y ...>)*)* <px> <py> <distance> <max_move> |
//     <move_inside_expoly(first, p): ok x y> <move_inside_expolys(all, p): ok x y> <find_closest_ex: x y>
//     <is_inside_ex: 0/1> <move_outside_expolys(all, p): ok x y> <move_out_expolys(all, p, |distance|, limit or 30):
//     ok x y> <avoid count> <avoid ExPolygons> <avoid_object_remove_extra_small_parts(first, avoid): count ExPolygons>
//     <height as 8 hex digits of its float bits> <is_stable(height, first, 1)>; an ExPolygon is `<contour n x y ...>
//     <hole count> (<n x y ...>)*`
//   B <minx> <miny> <maxx> <maxy> | <bounding_box_middle: x y>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "libslic3r/Support/TreeSupport.cpp"

using namespace Slic3r;

static uint64_t g_state = 0x5BE0CD19137E2179ull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static void pd(double v) { uint64_t b; std::memcpy(&b, &v, 8); std::printf(" %016llx", (unsigned long long)b); }
static coord_t rc(coord_t span) { return coord_t(lcg() % uint32_t(2 * span + 1)) - span; }
static void ppts(const Points &pts)
{
    std::printf(" %d", (int)pts.size());
    for (const Point &p : pts) std::printf(" %lld %lld", (long long)p.x(), (long long)p.y());
}
static Polygon rquad(coord_t cx, coord_t cy, coord_t hx, coord_t hy, bool cw)
{
    Polygon p;
    coord_t j = std::min(hx, hy) / 3;
    p.points = { Point(cx - hx + rc(j), cy - hy + rc(j)), Point(cx + hx + rc(j), cy - hy + rc(j)),
                 Point(cx + hx + rc(j), cy + hy + rc(j)), Point(cx - hx + rc(j), cy + hy + rc(j)) };
    if (cw) p.reverse();
    return p;
}

int main()
{
    for (int c = 0; c < 1000; ++c) {
        Point a(rc(50000000), rc(50000000)), b(rc(50000000), rc(50000000));
        if (a == Point(0, 0)) a = Point(1, 0);
        double scale = double(1 + lcg() % 3000000) / 3.7;
        Point n = normal(a, scale);
        std::printf("D %lld %lld %lld %lld", (long long)a.x(), (long long)a.y(), (long long)b.x(), (long long)b.y()); pd(scale);
        std::printf(" |"); pd(dot_with_unscale(a, b)); pd(vsize2_with_unscale(a)); std::printf(" %lld %lld\n", (long long)n.x(), (long long)n.y());
    }
    for (int c = 0; c < 1500; ++c) {
        int count = 1 + int(lcg() % 3);
        ExPolygons polys;
        for (int i = 0; i < count; ++i) {
            coord_t cx = rc(20000000), cy = rc(20000000), hx = 200000 + coord_t(lcg() % 8000000), hy = 200000 + coord_t(lcg() % 8000000);
            ExPolygon ex;
            ex.contour = rquad(cx, cy, hx, hy, false);
            if (lcg() % 3 == 0) ex.holes.push_back(rquad(cx, cy, hx / 3, hy / 3, true));
            polys.push_back(ex);
        }
        Point p(rc(30000000), rc(30000000));
        // in millimetres, as the callers pass them (scale_(distance), and max_move against unscaled squared distances)
        double distance = (lcg() % 4 == 0) ? 0. : double(int(lcg() % 6001) - 1000) / 1000.7;
        double max_move = (lcg() % 3 == 0) ? std::numeric_limits<double>::max() : double(lcg() % 20000) / 1000.3;
        std::printf("E %d", count);
        for (const ExPolygon &ex : polys) {
            ppts(ex.contour.points);
            std::printf(" %d", (int)ex.holes.size());
            for (const Polygon &h : ex.holes) ppts(h.points);
        }
        std::printf(" %lld %lld", (long long)p.x(), (long long)p.y()); pd(distance); pd(max_move);
        std::printf(" |");
        { Point q = p; bool ok = move_inside_expoly(polys.front(), q, distance, max_move); std::printf(" %d %lld %lld", ok ? 1 : 0, (long long)q.x(), (long long)q.y()); }
        { Point q = p; bool ok = move_inside_expolys(polys, q, distance, max_move); std::printf(" %d %lld %lld", ok ? 1 : 0, (long long)q.x(), (long long)q.y()); }
        { Point q = find_closest_ex(p, polys); std::printf(" %lld %lld", (long long)q.x(), (long long)q.y()); }
        std::printf(" %d", is_inside_ex(polys, p) ? 1 : 0);
        { Point q = p; bool ok = move_outside_expolys(polys, q, distance, max_move); std::printf(" %d %lld %lld", ok ? 1 : 0, (long long)q.x(), (long long)q.y()); }
        {
            // move_out_expolys dilates by the distance: only a non-negative one, with a finite limit (it moves by it)
            double d = std::abs(distance), m = max_move == std::numeric_limits<double>::max() ? 30. : max_move;
            Point q = p; bool ok = move_out_expolys(polys, q, d, m); std::printf(" %d %lld %lld", ok ? 1 : 0, (long long)q.x(), (long long)q.y());
        }
        {
            // the first ExPolygon minus the others (shifted onto it), the largest piece kept
            ExPolygons avoid;
            for (size_t i = 1; i < polys.size(); ++i) {
                ExPolygon a = polys[i];
                a.translate(polys.front().contour.points.front() - a.contour.points.front() + Point(rc(3000000), rc(3000000)));
                avoid.push_back(a);
            }
            ExPolygons out = avoid_object_remove_extra_small_parts(polys.front(), avoid);
            std::printf(" %d", (int)avoid.size());
            for (const ExPolygon &a : avoid) { ppts(a.contour.points); std::printf(" %d", (int)a.holes.size()); for (const Polygon &h : a.holes) ppts(h.points); }
            std::printf(" %d", (int)out.size());
            for (const ExPolygon &o : out) { ppts(o.contour.points); std::printf(" %d", (int)o.holes.size()); for (const Polygon &h : o.holes) ppts(h.points); }
        }
        float height = float(1 + lcg() % 500000) / 97.f;
        std::printf(" %08x %d\n", [&]{ uint32_t b; std::memcpy(&b, &height, 4); return (unsigned)b; }(), is_stable(height, polys.front(), 1.f) ? 1 : 0);
    }
    for (int c = 0; c < 500; ++c) {
        Point mn(rc(50000000), rc(50000000));
        Point mx(mn.x() + coord_t(lcg() % 30000001), mn.y() + coord_t(lcg() % 30000001));
        BoundingBox bb(mn, mx);
        Point m = bounding_box_middle(bb);
        std::printf("B %lld %lld %lld %lld | %lld %lld\n", (long long)mn.x(), (long long)mn.y(), (long long)mx.x(), (long long)mx.y(), (long long)m.x(), (long long)m.y());
    }
    return 0;
}
