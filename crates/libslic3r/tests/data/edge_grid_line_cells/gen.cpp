// Native vectors for tests/edge_grid_line_cells_native_parity.rs: EdgeGrid::Grid::visit_cells_intersecting_line
// (EdgeGrid.hpp 291-366, need_consider_eps false and true) over grids created from polygons: the cells a visitor
// sees, in order, for segments inside the grid's box, endpoints on cell boundaries and within eps of them
// included, and a visitor that stops early.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/EdgeGrid.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
using namespace Slic3r;
static uint64_t g = 0x3C6EF372FE94F82AULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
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
            polys.push_back(p);
        }
        coord_t res = coord_t(50000 + xs() % 400000);
        EdgeGrid::Grid grid;
        grid.create(polys, res);
        const BoundingBox &bb = grid.bbox();
        std::printf("G %d %zu", int(res), polys.size());
        for (auto &p : polys) { std::printf(" %zu", p.points.size()); for (auto &q : p.points) std::printf(" %d %d", int(q.x()), int(q.y())); }
        std::printf(" ->\n");
        coord_t w = coord_t(grid.cols() * size_t(res)), h = coord_t(grid.rows() * size_t(res));
        auto pick = [&](int mode) {
            // inside [bb.min, bb.min + (cols*res, rows*res)): random, on a cell boundary, or a few units off one
            coord_t x = coord_t(xs() % uint64_t(w)), y = coord_t(xs() % uint64_t(h));
            if (mode >= 1) { x = coord_t((x / res) * res); y = (mode == 2) ? coord_t((y / res) * res) : y; }
            if (mode == 3) { x += coord_t(xs() % 3) - 1; y += coord_t(int(xs() % 200)) - 100; }
            x = std::max<coord_t>(0, std::min<coord_t>(w - 1, x)); y = std::max<coord_t>(0, std::min<coord_t>(h - 1, y));
            return Point(bb.min.x() + x, bb.min.y() + y);
        };
        for (int q = 0; q < 20; ++q) {
            Point p1 = pick(int(xs() % 4)), p2 = pick(int(xs() % 4));
            bool eps = (q % 2) == 1;
            size_t stop = 1 + xs() % 300, visited = 0;
            std::printf("Q %d %d %d %d %d %zu ->", int(p1.x()), int(p1.y()), int(p2.x()), int(p2.y()), int(eps), stop);
            auto visitor = [&](coord_t iy, coord_t ix) { std::printf(" %d,%d", int(iy), int(ix)); return ++visited < stop; };
            grid.visit_cells_intersecting_line(p1, p2, visitor, eps);
            std::printf("\n");
        }
    }
    return 0;
}
