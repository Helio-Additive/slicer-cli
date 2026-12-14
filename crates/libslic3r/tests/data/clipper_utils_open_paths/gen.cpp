// Generator of the vectors of tests/clipper_utils_open_paths_native_parity.rs: every open-path operation of
// ClipperUtils (ClipperUtils.cpp 909-938 `diff_pl` / `intersection_pl` in all their overloads, ClipperUtils.hpp
// 496-546 `diff_ln` / `intersection_ln`) on polylines against axis-aligned rectangles, star polygons, expolygons
// with holes, polylines running along and through the clip's edges and vertices, and degenerate polylines.
//
// Build with the compile line the build uses for a libslic3r source (its defines and include directories,
// -std=c++17 -O3 -DNDEBUG), link with the engine's libraries and run `./gen vectors.txt`.
//
// A case is an `in` line and one line per call. All tokens are integers.
//   in kind PLS PGS_A PGS_B EXS_B LNS
//     PLS: the subject polylines (the first one is the Polyline of the single-polyline overloads);
//     PGS_A: the subject polygons of the Polygons / Polygons overloads;
//     PGS_B: the clip polygons (the first one is the Polygon of `intersection_pl(Polylines, Polygon)`);
//     EXS_B: the clip expolygons (the first one is the ExPolygon of the single-expolygon overloads);
//     LNS: the subject lines (the first one is the Line of `intersection_ln(Line, Polygons)`).
//     polygons / polylines: n (m (x y)*m)*n; expolygons: n (contour holes)*n, holes: h polygon*h;
//     lines: n (ax ay bx by)*n.
//   <id> result: polylines n (m (x y)*m)*n, lines n (ax ay bx by)*n.
// The id names the function and the types of its arguments (Pg Polygon, Pgs Polygons, Ex ExPolygon,
// Exs ExPolygons, Pl Polyline, Pls Polylines, Ln Line, Lns Lines).
// The vectors were made on macOS arm64 with Apple clang.

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Line.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Polyline.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

using namespace Slic3r;

static uint64_t g_state = 0x243F6A8885A308D3ull;
static uint32_t rnd()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static int ri(int lo, int hi) { return lo + int(rnd() % uint32_t(hi - lo + 1)); }

static void p_pts(FILE *f, const Points &pts)
{
    fprintf(f, " %zu", pts.size());
    for (const Point &p : pts)
        fprintf(f, " %lld %lld", (long long) p.x(), (long long) p.y());
}
static void p_pls(FILE *f, const Polylines &v)
{
    fprintf(f, " %zu", v.size());
    for (const Polyline &p : v)
        p_pts(f, p.points);
}
static void p_pgs(FILE *f, const Polygons &v)
{
    fprintf(f, " %zu", v.size());
    for (const Polygon &p : v)
        p_pts(f, p.points);
}
static void p_exs(FILE *f, const ExPolygons &v)
{
    fprintf(f, " %zu", v.size());
    for (const ExPolygon &e : v) {
        p_pts(f, e.contour.points);
        p_pgs(f, e.holes);
    }
}
static void p_lns(FILE *f, const Lines &v)
{
    fprintf(f, " %zu", v.size());
    for (const Line &l : v)
        fprintf(f, " %lld %lld %lld %lld", (long long) l.a.x(), (long long) l.a.y(), (long long) l.b.x(), (long long) l.b.y());
}

static Polygon rect(int x0, int y0, int x1, int y1)
{
    Polygon p;
    p.points = { Point(x0, y0), Point(x1, y0), Point(x1, y1), Point(x0, y1) };
    return p;
}
static Polygon rand_rect(int lo, int hi)
{
    int x0 = ri(lo, hi - 10), y0 = ri(lo, hi - 10);
    int x1 = ri(x0 + 5, hi), y1 = ri(y0 + 5, hi);
    return rect(x0, y0, x1, y1);
}
static Polygon star(int cx, int cy, int r, int n)
{
    std::vector<double> a;
    for (int i = 0; i < n; ++i)
        a.push_back(double(rnd() % 100000) / 100000. * 2. * M_PI);
    std::sort(a.begin(), a.end());
    Polygon p;
    for (double t : a) {
        double rr = double(ri(r / 4, r));
        p.points.emplace_back(cx + int(std::lround(rr * std::cos(t))), cy + int(std::lround(rr * std::sin(t))));
    }
    return p;
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: gen <vectors.txt>\n");
        return 1;
    }
    FILE *f = fopen(argv[1], "w");
    const int R = 2000000;
    const int n_cases = 600;
    for (int ci = 0; ci < n_cases; ++ci) {
        const int kind = ci % 6;
        Polygons pgs_b;
        ExPolygons exs_b;
        // Coordinates the polylines of kinds 3 and 5 snap to: the clip's own vertex coordinates.
        std::vector<int> xs, ys;
        if (kind == 0 || kind == 3) {
            // One to three axis-aligned rectangles (worker D's polylines against rectangles).
            int n = ri(1, 3);
            for (int i = 0; i < n; ++i)
                pgs_b.push_back(rand_rect(-R, R));
        } else if (kind == 1 || kind == 4) {
            int n = ri(1, 2);
            for (int i = 0; i < n; ++i)
                pgs_b.push_back(star(ri(-R / 2, R / 2), ri(-R / 2, R / 2), ri(R / 4, R), ri(3, 9)));
        } else {
            // An expolygon with one or two rectangular holes, and sometimes a second expolygon.
            int n = ri(1, 2);
            for (int i = 0; i < n; ++i) {
                int x0 = ri(-R, 0), y0 = ri(-R, 0), x1 = ri(x0 + R / 2, R), y1 = ri(y0 + R / 2, R);
                ExPolygon ex;
                ex.contour = rect(x0, y0, x1, y1);
                int nh = ri(1, 2);
                int w = (x1 - x0) / (2 * nh + 1);
                for (int h = 0; h < nh; ++h) {
                    int hx0 = x0 + w * (2 * h + 1), hx1 = hx0 + w;
                    int hy0 = ri(y0 + 1, (y0 + y1) / 2), hy1 = ri(hy0 + 2, y1 - 1);
                    Polygon hole = rect(hx0, hy0, hx1, hy1);
                    hole.reverse();
                    ex.holes.push_back(hole);
                }
                exs_b.push_back(ex);
            }
            for (const ExPolygon &e : exs_b)
                polygons_append(pgs_b, to_polygons(e));
        }
        if (exs_b.empty())
            for (const Polygon &p : pgs_b)
                exs_b.push_back(ExPolygon(p));
        for (const Polygon &p : pgs_b)
            for (const Point &pt : p.points) {
                xs.push_back(int(pt.x()));
                ys.push_back(int(pt.y()));
            }

        Polylines pls;
        int npl = ri(1, 5);
        for (int i = 0; i < npl; ++i) {
            Polyline pl;
            int m = ri(2, 8);
            if (kind == 4 && i == 0)
                m = ri(0, 1);
            for (int j = 0; j < m; ++j) {
                Point pt;
                if ((kind == 3 || kind == 5) && rnd() % 3 != 0) {
                    // On the clip's vertex grid: runs along edges and through vertices.
                    pt = Point(xs[rnd() % xs.size()], ys[rnd() % ys.size()]);
                } else if (j > 0 && rnd() % 4 == 0) {
                    // Axis-aligned step or a repeated point.
                    const Point &q = pl.points.back();
                    int r = rnd() % 3;
                    pt = r == 0 ? q : r == 1 ? Point(q.x(), ri(-R - R / 4, R + R / 4)) : Point(ri(-R - R / 4, R + R / 4), q.y());
                } else
                    pt = Point(ri(-R - R / 4, R + R / 4), ri(-R - R / 4, R + R / 4));
                pl.points.push_back(pt);
            }
            pls.push_back(pl);
        }
        if (pls.front().points.empty())
            pls.front().points.push_back(Point(ri(-R, R), ri(-R, R)));

        Polygons pgs_a;
        int npa = ri(1, 2);
        for (int i = 0; i < npa; ++i)
            pgs_a.push_back(rnd() % 2 ? rand_rect(-R, R) : star(ri(-R / 2, R / 2), ri(-R / 2, R / 2), ri(R / 4, R), ri(3, 8)));

        Lines lns;
        for (const Polyline &pl : pls)
            for (size_t j = 1; j < pl.points.size() && lns.size() < 6; ++j)
                lns.emplace_back(pl.points[j - 1], pl.points[j]);
        if (lns.empty())
            lns.emplace_back(Point(-R, 0), Point(R, 1));

        fprintf(f, "in %d", kind);
        p_pls(f, pls);
        p_pgs(f, pgs_a);
        p_pgs(f, pgs_b);
        p_exs(f, exs_b);
        p_lns(f, lns);
        fprintf(f, "\n");

        const Polyline  &pl = pls.front();
        const Polygon   &pg = pgs_b.front();
        const ExPolygon &ex = exs_b.front();
        const Line      &ln = lns.front();
#define OUT_PLS(ID, EXPR) do { fprintf(f, "%s", ID); p_pls(f, EXPR); fprintf(f, "\n"); } while (0)
#define OUT_LNS(ID, EXPR) do { fprintf(f, "%s", ID); p_lns(f, EXPR); fprintf(f, "\n"); } while (0)
        OUT_PLS("diff_pl:Pl:Pgs", diff_pl(pl, pgs_b));
        OUT_PLS("diff_pl:Pls:Pgs", diff_pl(pls, pgs_b));
        OUT_PLS("diff_pl:Pl:Ex", diff_pl(pl, ex));
        OUT_PLS("diff_pl:Pl:Exs", diff_pl(pl, exs_b));
        OUT_PLS("diff_pl:Pls:Ex", diff_pl(pls, ex));
        OUT_PLS("diff_pl:Pls:Exs", diff_pl(pls, exs_b));
        OUT_PLS("diff_pl:Pgs:Pgs", diff_pl(pgs_a, pgs_b));
        OUT_PLS("intersection_pl:Pls:Pg", intersection_pl(pls, pg));
        OUT_PLS("intersection_pl:Pl:Ex", intersection_pl(pl, ex));
        OUT_PLS("intersection_pl:Pls:Ex", intersection_pl(pls, ex));
        OUT_PLS("intersection_pl:Pl:Pgs", intersection_pl(pl, pgs_b));
        OUT_PLS("intersection_pl:Pl:Exs", intersection_pl(pl, exs_b));
        OUT_PLS("intersection_pl:Pls:Pgs", intersection_pl(pls, pgs_b));
        OUT_PLS("intersection_pl:Pls:Exs", intersection_pl(pls, exs_b));
        OUT_PLS("intersection_pl:Pgs:Pgs", intersection_pl(pgs_a, pgs_b));
        OUT_LNS("diff_ln:Lns:Pgs", diff_ln(lns, pgs_b));
        OUT_LNS("intersection_ln:Lns:Pgs", intersection_ln(lns, pgs_b));
        OUT_LNS("intersection_ln:Ln:Pgs", intersection_ln(ln, pgs_b));
#undef OUT_PLS
#undef OUT_LNS
    }
    fclose(f);
    return 0;
}
