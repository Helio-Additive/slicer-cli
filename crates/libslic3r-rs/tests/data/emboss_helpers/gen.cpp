// Reference vectors for crates/libslic3r-rs/tests/emboss_helpers_native_parity.rs, taken from
// Emboss.cpp at the pin: the helpers of its anonymous namespaces that the shape healing and the
// model creation use: remove_bad (Polygons and ExPolygons), collect_duplicit_indices, get_points,
// get_holes_with_points, fill_trouble_holes, add_quad, polygons2model_unique,
// polygons2model_duplicit (with Emboss::ProjectZ), point_in_distance and
// point_in_reverse_distance (which call the six-argument point_in_distance).
//
// The program compiles Emboss.cpp into itself (so that the functions of its anonymous namespaces
// can be called) and links the engine's libslic3r for the rest. Build with the engine's compile
// and link line (slicer_cli's flags from build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link
// line in place of main.cpp.o), e.g. target/parity-tools/build.sh <this file> <out binary>, then:
//   <binary> | gzip -9n > crates/libslic3r-rs/tests/data/emboss_helpers/vectors.txt.gz
//
// One case per line, `TAG inputs -> outputs`. Integers are decimal, floats the hex of their bits.
// A polygon is `n x y ...`, polygons are `k` then each polygon, expolygons are `k` then per
// expolygon the contour, the number of holes and the holes.
#include "libslic3r/Emboss.cpp"

#include <cstdio>
#include <cstring>

using namespace Slic3r;

static uint64_t s = 0xE1B055C0FFEE1234ull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
static unsigned fb(float f) { unsigned u; memcpy(&u, &f, 4); return u; }

static void out(const Point &p) { printf(" %lld %lld", (long long) p.x(), (long long) p.y()); }
static void out(const Points &ps) { printf(" %zu", ps.size()); for (const Point &p : ps) out(p); }
static void out(const Polygon &p) { out(p.points); }
static void out(const Polygons &ps) { printf(" %zu", ps.size()); for (const Polygon &p : ps) out(p); }
static void out(const ExPolygons &es) { printf(" %zu", es.size()); for (const ExPolygon &e : es) { out(e.contour); out(e.holes); } }
static void out(const indexed_triangle_set &its)
{
    printf(" %zu", its.vertices.size());
    for (const Vec3f &v : its.vertices) printf(" %08x %08x %08x", fb(v.x()), fb(v.y()), fb(v.z()));
    printf(" %zu", its.indices.size());
    for (const Vec3i32 &t : its.indices) printf(" %d %d %d", t.x(), t.y(), t.z());
}

// Random polygons on a grid coarse enough that points coincide and edges cross.
static Polygons random_polygons(int c)
{
    int64_t grid  = (c % 4 == 0) ? 10 : (c % 4 == 1) ? 1000 : (c % 4 == 2) ? 100000 : 7;
    int     cells = 6 + int(rnd() % 10);
    Polygons polys(1 + rnd() % 3);
    for (Polygon &p : polys) {
        size_t n = 3 + rnd() % 8;
        for (size_t i = 0; i < n; ++i)
            p.points.emplace_back(coord_t(int64_t(rnd() % cells) * grid), coord_t(int64_t(rnd() % cells) * grid));
    }
    return polys;
}

// Rectangles: valid rings that touch, overlap and nest.
static Polygons rect_polygons(int c)
{
    int64_t  grid = (c % 3 == 0) ? 100 : (c % 3 == 1) ? 2500 : 100000;
    Polygons polys(1 + rnd() % 4);
    for (Polygon &p : polys) {
        int64_t x = int64_t(rnd() % 12) * grid, y = int64_t(rnd() % 12) * grid;
        int64_t w = int64_t(1 + rnd() % 8) * grid, h = int64_t(1 + rnd() % 8) * grid;
        p.points = {Point(x, y), Point(x + w, y), Point(x + w, y + h), Point(x, y + h)};
    }
    return polys;
}

int main()
{
    for (int c = 0; c < 400; ++c) {
        Polygons polys = (c % 2 == 0) ? random_polygons(c) : rect_polygons(c);

        // ---- remove_bad: polygons with fewer than three points among them
        Polygons bad = polys;
        int nbad = rnd() % 3;
        for (int i = 0; i < nbad; ++i) {
            Polygon p;
            int n = rnd() % 3;
            for (int k = 0; k < n; ++k) p.points.emplace_back(coord_t(rnd() % 100), coord_t(rnd() % 100));
            bad.insert(bad.begin() + rnd() % (bad.size() + 1), p);
        }
        printf("BAD"); out(bad); printf(" ->");
        { Polygons b = bad; remove_bad(b); out(b); }
        ExPolygons ebad;
        for (size_t i = 0; i < bad.size(); ++i) {
            ExPolygon e(bad[i]);
            if (rnd() % 2) e.holes = bad;
            ebad.push_back(e);
        }
        out(ebad);
        { ExPolygons b = ebad; remove_bad(b); out(b); }
        printf("\n");

        // ---- collect_duplicit_indices, get_points, get_holes_with_points, fill_trouble_holes
        ExPolygons raw;
        for (const Polygon &p : polys) raw.emplace_back(p);
        if (!raw.empty() && rnd() % 2) raw.front().holes = random_polygons(c + 1);
        Duplicates d = collect_duplicit_indices(raw);
        printf("DUP"); out(raw); printf(" -> %zu", d.size());
        for (const Duplicate &x : d) { out(x.point); printf(" %zu", x.indices.size()); for (uint32_t i : x.indices) printf(" %u", i); }
        Points dp = get_points(d);
        out(dp);
        Polygons holes = random_polygons(c + 2);
        if (rnd() % 2) holes.push_back(polys.front());
        Points pts;
        int np = rnd() % 6;
        for (int i = 0; i < np; ++i) {
            const Polygon &h = holes[rnd() % holes.size()];
            pts.push_back(rnd() % 3 ? h.points[rnd() % h.points.size()] : Point(coord_t(rnd() % 1000), coord_t(rnd() % 1000)));
        }
        out(holes); out(pts);
        out(get_holes_with_points(holes, pts));
        Points inter;
        if (rnd() % 2 && !pts.empty()) inter.push_back(pts.front());
        if (rnd() % 3 == 0) inter.push_back(Point(coord_t(rnd() % 1000), coord_t(rnd() % 1000)));
        Points dups = (rnd() % 3 == 0) ? Points() : dp;
        { ExPolygons shape = raw; bool r = fill_trouble_holes(holes, dups, inter, shape); out(dups); out(inter); printf(" %d", int(r)); out(shape); }
        printf("\n");

        // ---- add_quad
        {
            indexed_triangle_set its;
            int nq = 1 + rnd() % 4;
            printf("QUAD %d", nq);
            for (int i = 0; i < nq; ++i) {
                uint32_t i1 = rnd() % 50, i2 = rnd() % 50, cp = rnd() % 100;
                printf(" %u %u %u", i1, i2, cp);
                add_quad(i1, i2, its, cp);
            }
            printf(" ->"); out(its); printf("\n");
        }

        // ---- polygons2model_unique / polygons2model_duplicit on a valid shape
        {
            ExPolygons shape = union_ex(rect_polygons(c + 3));
            double depth = double(1 + rnd() % 1000) / 7.;
            Emboss::ProjectZ project(depth);
            Points points = to_points(shape);
            Points duplicits = collect_duplicates(points);
            printf("MODEL %a", depth); out(shape); printf(" ->"); out(duplicits);
            // as polygons2model (Emboss.cpp 1842-1852) chooses; create_changes asserts a non-empty
            // list of fewer duplicates than half the points (Triangulation.cpp 306-307)
            if (duplicits.empty()) { printf(" U"); out(polygons2model_unique(shape, project, points)); }
            else if (duplicits.size() < points.size() / 2) { printf(" D"); out(polygons2model_duplicit(shape, project, points, duplicits)); }
            printf("\n");
        }

        // ---- point_in_distance / point_in_reverse_distance
        {
            const Polygon &poly = polys.front();
            size_t n = poly.points.size();
            int ntries = 3;
            printf("DIST"); out(poly); printf(" %d", ntries);
            for (int t = 0; t < ntries; ++t) {
                size_t index = rnd() % n;
                const Point &a = poly.points[index], &b = poly.points[(index + 1) % n];
                Point start = (rnd() % 2) ? a : Point((a.x() + b.x()) / 2, (a.y() + b.y()) / 2);
                int32_t dist = int32_t(rnd() % 200000);
                if (rnd() % 3 == 0) dist = int32_t(rnd() % 20);
                printf(" %zu", index); out(start); printf(" %d ->", dist);
                PolygonPoint pp{index, start};
                point_in_distance(dist, pp, poly);
                printf(" %zu", pp.index); out(pp.point);
                PolygonPoint pr{index, start};
                point_in_reverse_distance(dist, pr, poly);
                printf(" %zu", pr.index); out(pr.point);
            }
            printf("\n");
        }
    }
    return 0;
}
