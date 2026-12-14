// Native vectors for tests/polyline_members_native_parity.rs: Polyline::lines, is_closed,
// equally_spaced_points, equally_spaced_lines, is_straight, simplify, rebase_at, append_before and
// clear, and total_length / remove_degenerate over the case's polylines.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Polyline.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xE7037ED1A0B428DBULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static void pr_pts(const Points &ps) { std::printf(" %zu", ps.size()); for (auto &p : ps) std::printf(" %d %d", int(p.x()), int(p.y())); }
int main() {
    for (int c = 0; c < 500; ++c) {
        Polylines pls;
        int npl = 1 + int(xs() % 4);
        for (int k = 0; k < npl; ++k) {
            Polyline pl;
            int n = 2 + int(xs() % 12), shape = int(xs() % 4);
            Point dir(rc(1000), rc(1000));
            for (int i = 0; i < n; ++i) {
                Point p;
                if (shape == 0) p = Point(dir.x() * i, dir.y() * i);                         // straight
                else if (shape == 1 && i > 0 && xs() % 3 == 0) p = pl.points.back();        // duplicates
                else p = Point(rc(100000), rc(100000));
                pl.points.push_back(p);
            }
            if (xs() % 3 == 0) pl.points.push_back(pl.points.front());  // closed
            pls.push_back(pl);
        }
        double dist = 1000. + double(xs() % 60000) + double(xs() % 1000) / 7.;
        double tol = double(xs() % 20000);
        std::printf("C %016" PRIx64 " %016" PRIx64 " %zu", bits(dist), bits(tol), pls.size());
        for (auto &pl : pls) pr_pts(pl.points);
        std::printf(" ->");
        for (auto &pl : pls) {
            Lines ls = pl.lines();
            std::printf(" L %zu", ls.size());
            for (auto &l : ls) std::printf(" %d %d %d %d", int(l.a.x()), int(l.a.y()), int(l.b.x()), int(l.b.y()));
            std::printf(" %d %d", int(pl.is_closed()), int(pl.is_straight()));
            pr_pts(pl.equally_spaced_points(dist));
            Polylines esl = pl.equally_spaced_lines(dist);
            std::printf(" %zu", esl.size());
            for (auto &e : esl) pr_pts(e.points);
            Polyline s = pl;
            s.simplify(tol);
            pr_pts(s.points);
            size_t idx = xs() % pl.points.size();
            Polyline r = pl.rebase_at(idx);
            std::printf(" %zu", idx);
            pr_pts(r.points);
            Polyline ab = pl;
            ab.append_before(Point(rc(100), rc(100)));
            pr_pts(ab.points);
            ab.clear();
            std::printf(" %zu", ab.points.size());
        }
        Polylines rd = pls;
        bool changed = remove_degenerate(rd);
        std::printf(" | %016" PRIx64 " %d %zu", bits(total_length(pls)), int(changed), rd.size());
        for (auto &pl : rd) pr_pts(pl.points);
        std::printf("\n");
    }
    return 0;
}
