// Native vectors for tests/voronoi_signed_distances_native_parity.rs: Geometry/VoronoiOffset.cpp of the pin,
// annotate_inside_outside then signed_vertex_distances and skeleton_edges_rough, on the boost Voronoi diagram (Geometry::VoronoiDiagram,
// construct_voronoi without repair) of the lines of random star polygons, some with a rectangular hole.
// Per case: S n (ax ay bx by)*n, then D m dist*m (%016llx doubles, one per diagram vertex), then K e (x y)*e,
// skeleton_edges_rough with threshold_alpha pi/3 (odd cases) or 2 pi/3 (even), one point per edge (NaN for none).
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Geometry/VoronoiOffset.hpp"
#include <boost/log/core.hpp>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x6A09E667F3BCC909ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main() {
    boost::log::core::get()->set_logging_enabled(false);
    for (int c = 0; c < 300; ++c) {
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
        Voronoi::annotate_inside_outside(vd, lines);
        std::vector<double> d = Voronoi::signed_vertex_distances(vd, lines);
        std::printf("S %zu", lines.size());
        for (const Line &l : lines) std::printf(" %d %d %d %d", int(l.a.x()), int(l.a.y()), int(l.b.x()), int(l.b.y()));
        std::printf("\nD %zu", d.size());
        for (double v : d) pd(v);
        std::printf("\n");
        double alpha = (c % 2) ? M_PI / 3. : 2. * M_PI / 3.;
        std::vector<Vec2d> sk = Voronoi::skeleton_edges_rough(vd, lines, alpha);
        std::printf("K %zu", sk.size());
        for (const Vec2d &p : sk) { pd(p.x()); pd(p.y()); }
        std::printf("\n");
    }
    return 0;
}
