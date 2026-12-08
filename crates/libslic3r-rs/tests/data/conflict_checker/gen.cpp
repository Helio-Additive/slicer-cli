// Vectors for tests/conflict_checker_native_parity.rs: the pin's ConflictChecker (GCode/ConflictChecker.cpp,
// ConflictChecker.hpp) on deterministic inputs: RasterizationImpl::line_rasterization / point_map_grid_index /
// nearly_equal, ConflictChecker::line_intersect, ConflictChecker::find_inter_of_lines, and LinesBucket /
// LinesBucketQueue (emplace_back_bucket, getCurLines, getCurrBottomZ, valid) over buckets of extrusion layers.
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line in place
// of main.cpp.o. Usage: gen > vectors.txt
// Roles are printed as an index into {erPerimeter, erExternalPerimeter, erSupportMaterial, erSupportMaterialInterface,
// erSupportTransition}; object ids as small integers (the pointer value).
#include "libslic3r/GCode/ConflictChecker.cpp"
#include <cstdio>
#include <cstdint>

using namespace Slic3r;

static uint64_t s = 0x9E3779B97F4A7C15ULL;
static uint32_t lcg() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(s >> 33); }
static int64_t rnd(int64_t lo, int64_t hi) { return lo + int64_t(lcg() % uint32_t(hi - lo + 1)); }

static const ExtrusionRole ROLES[5] = {erPerimeter, erExternalPerimeter, erSupportMaterial, erSupportMaterialInterface,
                                       erSupportTransition};

static Line rnd_line(int64_t span, int kind)
{
    Point a(rnd(-span, span), rnd(-span, span));
    Point b(rnd(-span, span), rnd(-span, span));
    if (kind == 1) b.x() = a.x();          // vertical
    if (kind == 2) b.y() = a.y();          // horizontal
    if (kind == 3) b = a;                  // degenerate
    return Line(a, b);
}

static void print_line(const Line &l) { printf(" %lld %lld %lld %lld", (long long) l.a.x(), (long long) l.a.y(), (long long) l.b.x(), (long long) l.b.y()); }

int main()
{
    int n_r = 0, n_i = 0, n_f = 0, n_q = 0;
    // line_rasterization on its default grid (scale_(1)), and point_map_grid_index / nearly_equal.
    for (int i = 0; i < 1500; ++i) {
        int kind = i % 11 == 0 ? 1 : i % 13 == 0 ? 2 : i % 97 == 0 ? 3 : 0;
        Line l = rnd_line(i % 3 == 0 ? 25000000 : 6000000, kind);
        auto g = RasterizationImpl::line_rasterization(l);
        printf("R");
        print_line(l);
        printf(" %zu", g.size());
        for (auto &p : g) printf(" %lld %lld", (long long) p.first, (long long) p.second);
        auto q = RasterizationImpl::point_map_grid_index(l.a, 700000, 1300000);
        printf(" %lld %lld %d\n", (long long) q.first, (long long) q.second, int(RasterizationImpl::nearly_equal(l.a, l.b)));
        ++n_r;
    }
    // line_intersect: crossings, touching ends, collinear overlaps, same id, supports.
    for (int i = 0; i < 4000; ++i) {
        Line l1 = rnd_line(3000000, i % 17 == 0 ? 1 : i % 19 == 0 ? 2 : 0);
        Line l2 = rnd_line(3000000, i % 23 == 0 ? 1 : i % 29 == 0 ? 2 : 0);
        if (i % 5 == 0) { // collinear, shifted along the line
            Point d = l1.b - l1.a;
            int64_t t = rnd(-3, 3);
            l2 = Line(l1.a + Point(d.x() * t / 4, d.y() * t / 4), l1.b + Point(d.x() * t / 4, d.y() * t / 4));
        }
        if (i % 7 == 0) l2.a = l1.b; // touching end
        int id1 = 1 + int(lcg() % 2), id2 = 1 + int(lcg() % 2);
        int r1 = int(lcg() % 5), r2 = int(lcg() % 5);
        LineWithID a(l1, (const void *) (intptr_t) id1, ROLES[r1]), b(l2, (const void *) (intptr_t) id2, ROLES[r2]);
        auto res = ConflictChecker::line_intersect(a, b);
        printf("I");
        print_line(l1);
        printf(" %d %d", id1, r1);
        print_line(l2);
        printf(" %d %d", id2, r2);
        if (res) printf(" %d %d\n", int((intptr_t) res->_obj1), int((intptr_t) res->_obj2));
        else printf(" -1 -1\n");
        ++n_i;
    }
    // find_inter_of_lines over sets of lines of up to three objects.
    for (int i = 0; i < 600; ++i) {
        int n = 2 + int(lcg() % 40);
        LineWithIDs lines;
        int64_t span = i % 2 ? 20000000 : 5000000;
        for (int k = 0; k < n; ++k) {
            int id = 1 + int(lcg() % 3);
            int64_t ox = (id - 2) * (i % 3 == 0 ? 15000000 : 4000000);
            Line l = rnd_line(span / 4, 0);
            l.a.x() += ox; l.b.x() += ox;
            lines.emplace_back(l, (const void *) (intptr_t) id, ROLES[lcg() % 5]);
        }
        auto res = ConflictChecker::find_inter_of_lines(lines);
        printf("F %d", n);
        for (auto &l : lines) {
            print_line(l._line);
            int r = 0;
            for (int k = 0; k < 5; ++k) if (ROLES[k] == l._role) r = k;
            printf(" %d %d", int((intptr_t) l._id), r);
        }
        if (res) printf(" %d %d\n", int((intptr_t) res->_obj1), int((intptr_t) res->_obj2));
        else printf(" -1 -1\n");
        ++n_f;
    }
    // LinesBucketQueue: buckets of extrusion layers (bottom_z on a few grids, some empty), the queue walked as
    // find_inter_of_lines_in_diff_objs walks it (ConflictChecker.cpp 248-255): per step the number of lines, the
    // first and last line, and the bottom z.
    for (int i = 0; i < 300; ++i) {
        int nb = 1 + int(lcg() % 5);
        LinesBucketQueue q;
        printf("Q %d", nb);
        for (int b = 0; b < nb; ++b) {
            int nl = int(lcg() % 7); // layers (0: an empty bucket)
            float h = (lcg() % 3 == 0) ? 0.1f : 0.2f;
            float z0 = (lcg() % 2) ? 0.f : 0.3f;
            ExtrusionLayers els;
            printf(" B %d %d", b + 1, nl);
            Point off(rnd(-2000000, 2000000), rnd(-2000000, 2000000));
            printf(" %lld %lld", (long long) off.x(), (long long) off.y());
            for (int k = 0; k < nl; ++k) {
                ExtrusionLayer el;
                el.layer    = nullptr;
                el.bottom_z = (lcg() % 6 == 0 && k > 0) ? els.back().bottom_z : z0 + h * float(k);
                el.height   = h;
                int np = int(lcg() % 3);
                printf(" L %a %d", el.bottom_z, np);
                for (int p = 0; p < np; ++p) {
                    int r = int(lcg() % 5);
                    ExtrusionPath path(ROLES[r], 0.1, 0.4f, h);
                    int npts = 2 + int(lcg() % 3);
                    printf(" P %d %d", r, npts);
                    for (int t = 0; t < npts; ++t) {
                        Point pt(rnd(-3000000, 3000000), rnd(-3000000, 3000000));
                        path.polyline.points.push_back(pt);
                        printf(" %lld %lld", (long long) pt.x(), (long long) pt.y());
                    }
                    el.paths.push_back(path);
                }
                els.push_back(el);
            }
            q.emplace_back_bucket(std::move(els), (const void *) (intptr_t) (b + 1), off);
        }
        printf(" S");
        int steps = 0;
        while (q.valid()) {
            LineWithIDs lines = q.getCurLines();
            float z = q.getCurrBottomZ();
            printf(" %zu %a", lines.size(), z);
            if (!lines.empty()) {
                print_line(lines.front()._line);
                print_line(lines.back()._line);
                printf(" %d", int((intptr_t) lines.back()._id));
            }
            if (++steps > 100) break;
        }
        printf(" E\n");
        ++n_q;
    }
    fprintf(stderr, "%d rasterizations, %d intersections, %d sets, %d queues\n", n_r, n_i, n_f, n_q);
    return 0;
}
