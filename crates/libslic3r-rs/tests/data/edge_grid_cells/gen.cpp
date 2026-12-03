// Native vectors for tests/edge_grid_cells_native_parity.rs: EdgeGrid::Grid built from polygons,
// its bbox / resolution / rows / cols, visit_cells_intersecting_box (an early stop included) with
// every visited cell's cell_data_range and the segment() and line() of each entry, and
// closest_point_signed_distance. Build against the slicer_cli build tree's flags; run with no
// arguments, output on stdout.
#include "libslic3r/EdgeGrid.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x3C6EF372FE94F82BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
int main() {
    for (int c = 0; c < 120; ++c) {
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
        std::printf("G %d %zu", int(res), polys.size());
        for (auto &p : polys) { std::printf(" %zu", p.points.size()); for (auto &q : p.points) std::printf(" %d %d", int(q.x()), int(q.y())); }
        const BoundingBox &bb = grid.bbox();
        std::printf(" -> %d %d %d %d %d %zu %zu\n", int(bb.min.x()), int(bb.min.y()), int(bb.max.x()), int(bb.max.y()), int(grid.resolution()), grid.rows(), grid.cols());
        for (int q = 0; q < 20; ++q) {
            Point lo(rc(6000000), rc(6000000));
            Point hi = lo + Point(coord_t(xs() % 3000000), coord_t(xs() % 3000000));
            size_t stop = 1 + xs() % 400;
            Point pt(rc(5000000), rc(5000000));
            coord_t radius = coord_t(res * (1 + xs() % 3));
            std::printf("Q %d %d %d %d %zu %d %d %d ->", int(lo.x()), int(lo.y()), int(hi.x()), int(hi.y()), stop, int(pt.x()), int(pt.y()), int(radius));
            size_t visited = 0;
            auto visitor = [&](coord_t iy, coord_t ix) {
                auto range = grid.cell_data_range(iy, ix);
                std::printf(" %d,%d:%d", int(iy), int(ix), int(range.second - range.first));
                for (auto it = range.first; it != range.second; ++it) {
                    auto seg = grid.segment(*it);
                    Line ln = grid.line(*it);
                    std::printf(" %zu/%zu/%d/%d/%d/%d", it->first, it->second, int(seg.first.x()), int(seg.first.y()), int(seg.second.x()), int(seg.second.y()));
                    std::printf("/%d/%d/%d/%d", int(ln.a.x()), int(ln.a.y()), int(ln.b.x()), int(ln.b.y()));
                }
                return ++visited < stop;
            };
            grid.visit_cells_intersecting_box(BoundingBox(lo, hi), visitor);
            auto r = grid.closest_point_signed_distance(pt, radius);
            std::printf(" | %d %" PRIu64 " %" PRIu64 " %016" PRIx64 " %016" PRIx64 "\n", int(r.valid()), uint64_t(r.contour_idx), uint64_t(r.start_point_idx), bits(r.distance), bits(r.t));
        }
    }
    return 0;
}
