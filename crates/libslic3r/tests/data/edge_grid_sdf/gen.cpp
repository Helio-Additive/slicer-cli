// Native vectors for tests/edge_grid_sdf_native_parity.rs: the pin's EdgeGrid::Grid built from polygons
// (create(Polygons, resolution), calculate_sdf) and queried with signed_distance_bilinear,
// signed_distance_edges (with on_segment), signed_distance, has_intersecting_edges, and the Contour accessors
// (open/closed/num_segments/get_segment), compiled with slicer_cli's flags.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: G <res> <np> (<n> <x y>*)* -> <has_intersecting> <ncontours> (<nseg> <open> <closed> <seg0 x0 y0 x1 y1>)*
//         Q <x> <y> <radius> -> <bilinear bits> <edges ok> <edges dist bits> <on_segment> <sd ok> <sd dist bits>
//         (Q lines follow their G line)
#include "libslic3r/EdgeGrid.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x6C8E9CF570932BD5ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static uint32_t fbits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
int main() {
    for (int c = 0; c < 150; ++c) {
        Polygons polys;
        int np = 1 + int(xs() % 3);
        for (int i = 0; i < np; ++i) {
            Polygon p;
            int n = 3 + int(xs() % 10);
            double cx = double(rc(3000000)), cy = double(rc(3000000)), r = 300000 + double(xs() % 2000000);
            for (int k = 0; k < n; ++k) {
                double a = 2. * M_PI * k / n, rr = r * ((k % 2 && xs() % 2) ? 0.5 : 1.0);
                p.points.emplace_back(coord_t(std::lround(cx + rr * std::cos(a))), coord_t(std::lround(cy + rr * std::sin(a))));
            }
            if (xs() % 2) p.reverse();
            polys.push_back(p);
        }
        coord_t res = coord_t(50000 + xs() % 400000);
        EdgeGrid::Grid grid;
        grid.create(polys, res);
        grid.calculate_sdf();
        std::printf("G %d %zu", int(res), polys.size());
        for (auto &p : polys) { std::printf(" %zu", p.points.size()); for (auto &q : p.points) std::printf(" %d %d", int(q.x()), int(q.y())); }
        std::printf(" -> %d %zu", int(grid.has_intersecting_edges()), grid.contours().size());
        for (const auto &ct : grid.contours()) {
            auto s0 = ct.get_segment(0);
            std::printf(" %zu %d %d %d %d %d %d", ct.num_segments(), int(ct.open()), int(ct.closed()), int(s0.a.x()), int(s0.a.y()), int(s0.b.x()), int(s0.b.y()));
        }
        std::printf("\n");
        for (int q = 0; q < 40; ++q) {
            Point pt(rc(5000000), rc(5000000));
            coord_t radius = coord_t(res * (1 + xs() % 3));
            float bl = grid.signed_distance_bilinear(pt);
            double d1 = 0, d2 = 0;
            bool on = false;
            bool ok1 = grid.signed_distance_edges(pt, radius, d1, &on);
            bool ok2 = grid.signed_distance(pt, radius, d2);
            std::printf("Q %d %d %d -> %08" PRIx32 " %d %016" PRIx64 " %d %d %016" PRIx64 "\n", int(pt.x()), int(pt.y()), int(radius), fbits(bl), int(ok1), bits(ok1 ? d1 : 0.0), int(ok1 && on), int(ok2), bits(ok2 ? d2 : 0.0));
        }
    }
    return 0;
}
