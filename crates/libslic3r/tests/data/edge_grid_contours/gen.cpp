// Native vectors for tests/edge_grid_contours_native_parity.rs: EdgeGrid::Grid::create(const std::vector<Points>&,
// resolution, open_polylines) (EdgeGrid.cpp 52-73: an open polyline whose ends meet is a closed contour without
// its last point) over open and closed polylines, then for every contour its points [begin, end), num_segments, open,
// segment_idx_prev
// and segment_idx_next of every segment (EdgeGrid.hpp 50-62) and get_segments (72-81).
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/EdgeGrid.hpp"
#include <cinttypes>
#include <cstdio>
using namespace Slic3r;
static uint64_t g = 0x2127599BF4325C37ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
int main() {
    for (int c = 0; c < 300; ++c) {
        std::vector<Points> pls;
        int np = 1 + int(xs() % 4);
        for (int i = 0; i < np; ++i) {
            Points p;
            int n = 1 + int(xs() % 10);
            for (int k = 0; k < n; ++k) p.emplace_back(rc(3000000), rc(3000000));
            if (n > 2 && xs() % 3 == 0) p.push_back(p.front());  // ends meet: a closed contour
            pls.push_back(p);
        }
        bool open = (xs() % 4) != 0;
        coord_t res = coord_t(100000 + xs() % 400000);
        EdgeGrid::Grid grid;
        grid.create(pls, res, open);
        std::printf("G %d %d %zu", int(res), int(open), pls.size());
        for (auto &p : pls) { std::printf(" %zu", p.size()); for (auto &q : p) std::printf(" %d %d", int(q.x()), int(q.y())); }
        std::printf(" -> %zu", grid.contours().size());
        for (const auto &ct : grid.contours()) {
            std::printf(" [%zu %d", ct.num_segments(), int(ct.open()));
            std::printf(" %d", int(ct.end() - ct.begin()));
            for (const Point *p = ct.begin(); p != ct.end(); ++p) std::printf(" %d %d", int(p->x()), int(p->y()));
            for (size_t i = 0; i < ct.num_segments(); ++i) {
                if (i > 0 || ! ct.open()) std::printf(" %zu", ct.segment_idx_prev(i)); else std::printf(" -");
                std::printf(" %zu", ct.segment_idx_next(i));
            }
            Lines ls = ct.get_segments();
            std::printf(" | %zu", ls.size());
            for (auto &l : ls) std::printf(" %d %d %d %d", int(l.a.x()), int(l.a.y()), int(l.b.x()), int(l.b.y()));
            std::printf("]");
        }
        std::printf("\n");
    }
    return 0;
}
