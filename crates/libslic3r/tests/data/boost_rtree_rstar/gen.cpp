// Native vectors for tests/boost_rtree_rstar_native_parity.rs: Arrange.cpp's spatial index
// (`bgi::rtree<std::pair<Box, unsigned>, bgi::rstar<16, 4>>` over libnest2d's `_Box<Slic3r::Point>`, coord_t = int32_t,
// Arrange.cpp 69-77), filled one box at a time as AutoArranger's before-packing hook fills it
// (Arrange.cpp 687-699), then queried with `bgi::intersects` (Arrange.cpp 454-460, 571-575):
// for every tree the values a box covering everything returns (the tree's leaf order), and for
// random query boxes the values in the order the query returns them; also `bounds()`.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"
#include <libnest2d/backends/libslic3r/geometries.hpp>
#include <boost/geometry/index/rtree.hpp>
#include <cinttypes>
#include <cstdio>
#include <vector>
using namespace Slic3r;
using Box = libnest2d::_Box<Point>;
namespace bgi = boost::geometry::index;
using SpatElement = std::pair<Box, unsigned>;
using SpatIndex = bgi::rtree<SpatElement, bgi::rstar<16, 4>>;
static uint64_t g = 0xC2B2AE3D27D4EB4FULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static void pr(const std::vector<SpatElement> &r) { std::printf(" %zu", r.size()); for (auto &e : r) std::printf(" %u", e.second); }
int main() {
    for (int t = 0; t < 400; ++t) {
        int n = 1 + int(xs() % 300);
        if (t < 200) n = 17 + int(xs() % 44);  // the plates arrange sees: 17 to 60 items
        int kind = int(xs() % 4);
        std::vector<Box> boxes;
        coord_t w = coord_t(1000000 + xs() % 30000000), h = coord_t(1000000 + xs() % 30000000);
        int cols = 1 + int(xs() % 12);
        // keep the grid inside int32_t (coord_t) as an arrangement's coordinates are: no overflow
        int rows = (n + cols - 1) / cols;
        while (int64_t(cols) * (int64_t(w) + 2000000) > 900000000) w /= 2;
        while (int64_t(rows) * (int64_t(h) + 2000000) > 900000000) h /= 2;
        for (int i = 0; i < n; ++i) {
            Point mn, mx;
            if (kind == 0) {  // identical items on a grid with a gap: equal widths, many equal coordinates
                coord_t gap = 2000000;
                mn = Point((i % cols) * (w + gap), (i / cols) * (h + gap));
                mx = mn + Point(w, h);
            } else if (kind == 1) {  // random boxes
                mn = Point(rc(200000000), rc(200000000));
                mx = mn + Point(coord_t(xs() % 60000000), coord_t(xs() % 60000000));
            } else if (kind == 2) {  // packed toward a corner, touching and overlapping
                mn = Point(coord_t(xs() % 8) * w / 2, coord_t(xs() % 8) * h / 2);
                mx = mn + Point(w, h);
            } else {  // a few distinct sizes, some repeated boxes
                if (i > 0 && xs() % 4 == 0) { boxes.push_back(boxes[xs() % boxes.size()]); continue; }
                coord_t s = coord_t(1 + xs() % 3) * 5000000;
                mn = Point(rc(100000000), rc(100000000));
                mx = mn + Point(s, s + coord_t(xs() % 2) * 3000000);
            }
            boxes.emplace_back(mn, mx);
        }
        SpatIndex index;
        for (unsigned i = 0; i < boxes.size(); ++i) index.insert({boxes[i], i});
        std::printf("T %zu", boxes.size());
        for (auto &b : boxes) std::printf(" %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64, int64_t(b.minCorner().x()), int64_t(b.minCorner().y()), int64_t(b.maxCorner().x()), int64_t(b.maxCorner().y()));
        auto bb = index.bounds();
        namespace bg = boost::geometry;
        int64_t bminx = bg::get<bg::min_corner, 0>(bb), bminy = bg::get<bg::min_corner, 1>(bb);
        std::printf(" -> %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64, bminx, bminy, int64_t(bg::get<bg::max_corner, 0>(bb)), int64_t(bg::get<bg::max_corner, 1>(bb)));
        std::vector<SpatElement> all;
        Box everything(Point(-(1 << 30), -(1 << 30)), Point(1 << 30, 1 << 30));
        index.query(bgi::intersects(everything), std::back_inserter(all));
        pr(all);
        std::printf("\n");
        for (int q = 0; q < 12; ++q) {
            Box qb;
            if (q % 3 == 0) qb = boxes[xs() % boxes.size()];  // an item's own box, as the object function asks
            else {
                Point mn(coord_t(bminx + rc(100000000)), coord_t(bminy + rc(100000000)));
                qb = Box(mn, mn + Point(coord_t(xs() % 150000000), coord_t(xs() % 150000000)));
            }
            std::vector<SpatElement> r;
            index.query(bgi::intersects(qb), std::back_inserter(r));
            std::printf("Q %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64 " ->", int64_t(qb.minCorner().x()), int64_t(qb.minCorner().y()), int64_t(qb.maxCorner().x()), int64_t(qb.maxCorner().y()));
            pr(r);
            std::printf("\n");
        }
    }
    return 0;
}
