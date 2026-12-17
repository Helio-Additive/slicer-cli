// Native vectors for tests/voronoi_offset_native_parity.rs (R1042): Geometry/VoronoiOffset.cpp of the pin,
// Voronoi::edge_offset_contour_intersections (1012-1327) and Voronoi::offset (1329-1511 with the signed vertex
// distances, 1513-1522 the overload that annotates first) on the boost Voronoi diagram (Geometry::VoronoiDiagram,
// construct_voronoi without repair) of the lines of random star polygons, every third with a rectangular hole.
// Per case: S n (ax ay bx by)*n; then per offset distance: O d e (the distance as %016llx, the discretization error
// as %016llx), I m (x y)*m (one point per half-edge, NaN x for none, y the 0 / 1 mark), P k (n (x y)*n)*k (the
// offset polygons of the signed-distance overload), Q k ... (the polygons of the annotating overload on a fresh
// diagram). Z marks an offset the pin crashed on; X marks a case skipped because boost left the diagram degenerate (a vertex at NaN).
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Geometry/VoronoiOffset.hpp"
#include <boost/log/core.hpp>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
using namespace Slic3r;
static uint64_t g = 0xBB67AE8584CAA73BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static std::string buf;
static void bp(const char *fmt, long long a) { char t[64]; std::snprintf(t, sizeof t, fmt, a); buf += t; }
static void bd(double v) { uint64_t u; std::memcpy(&u, &v, 8); char t[32]; std::snprintf(t, sizeof t, " %016" PRIx64, u); buf += t; }
static void print_polys(const char *tag, const Polygons &ps)
{
    buf += tag;
    bp(" %lld", (long long)ps.size());
    for (const Polygon &p : ps) {
        bp(" %lld", (long long)p.size());
        for (const Point &q : p.points) { bp(" %lld", (long long)q.x()); bp(" %lld", (long long)q.y()); }
    }
    buf += "\n";
}
int main() {
    boost::log::core::get()->set_logging_enabled(false);
    for (int c = 0; c < 150; ++c) {
        int n = 3 + int(xs() % 12);
        std::vector<double> ang;
        for (int i = 0; i < n; ++i) ang.push_back(rd() * 2 * M_PI);
        std::sort(ang.begin(), ang.end());
        ang.erase(std::unique(ang.begin(), ang.end()), ang.end());
        Polygon contour;
        for (double a : ang) {
            double r = 2000000 + rd() * 6000000;
            contour.points.emplace_back(coord_t(std::lround(r * std::cos(a))), coord_t(std::lround(r * std::sin(a))));
        }
        Lines lines = contour.lines();
        if (c % 3 == 0) {
            Polygon hole;
            int h = 400000;
            hole.points = {Point(-h, -h), Point(-h, h), Point(h, h), Point(h, -h)};  // clockwise
            Lines hl = hole.lines();
            lines.insert(lines.end(), hl.begin(), hl.end());
        }
        Geometry::VoronoiDiagram vd;
        vd.construct_voronoi(lines.begin(), lines.end(), false);
        // A diagram boost leaves degenerate (a vertex at NaN; the engine repairs those first) is skipped: the pin's
        // offset dereferences a null edge on it.
        bool degenerate = false;
        for (const auto &v : vd.vertices())
            if (!std::isfinite(v.x()) || !std::isfinite(v.y())) degenerate = true;
        if (degenerate) { std::printf("X\n"); continue; }
        Voronoi::annotate_inside_outside(vd, lines);
        std::vector<double> d = Voronoi::signed_vertex_distances(vd, lines);
        std::printf("S %zu", lines.size());
        for (const Line &l : lines) std::printf(" %d %d %d %d", int(l.a.x()), int(l.a.y()), int(l.b.x()), int(l.b.y()));
        std::printf("\n");
        for (int k = 0; k < 4; ++k) {
            double off = (k < 2 ? -1. : 1.) * (50000. + rd() * 1500000.);
            double err = 2000. + rd() * 20000.;
            std::printf("O"); pd(off); pd(err); std::printf("\n");
            // The pin's offset dereferences a null edge when next_offset_edge finds none (an assert in a debug
            // build); each offset runs in a child process, and a case that crashes there is marked Z.
            std::fflush(stdout);
            pid_t pid = fork();
            if (pid == 0) {
                buf.clear();
                std::vector<Vec2d> ip = Voronoi::edge_offset_contour_intersections(vd, lines, d, off);
                buf += "I"; bp(" %lld", (long long)ip.size());
                for (const Vec2d &p : ip) { bd(p.x()); bd(p.y()); }
                buf += "\n";
                print_polys("P", Voronoi::offset(vd, lines, d, off, err));
                Geometry::VoronoiDiagram vd2;
                vd2.construct_voronoi(lines.begin(), lines.end(), false);
                print_polys("Q", Voronoi::offset(vd2, lines, off, err));
                std::fwrite(buf.data(), 1, buf.size(), stdout);
                std::fflush(stdout);
                _exit(0);
            }
            int st = 0;
            waitpid(pid, &st, 0);
            if (!(WIFEXITED(st) && WEXITSTATUS(st) == 0)) std::printf("Z\n");
        }
    }
    return 0;
}
