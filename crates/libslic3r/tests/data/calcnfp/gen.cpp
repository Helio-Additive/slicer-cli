// Native vectors for tests/calcnfp_native_parity.rs: the pin's private
// _NofitPolyPlacer<ExPolygon, Box>::calcnfp(trsh, bed, Lvl<NfpLevel::CONVEX_ONLY>) (nfpplacer.hpp:613-702,
// with nfp::subtract = diff_ex and the NFP of Arrange.cpp's CONVEX_ONLY level) on a box bed with 0 to 5
// placed items (convex hulls, translated, rotated, some inflated, some bed-flush with useRawShape and the
// expected inflation cached), the item itself likewise; beds of random size, exactly the item's size in
// one or both axes (the degenerate inner NFP) and smaller than the item. The placer's members are made
// reachable by defining private/protected as public around nfpplacer.hpp only.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: N <bx0 by0 bx1 by1> <k items> (<item>)* <trsh item> -> <m> (<npts> <x y>* <nholes> (<n> <x y>*)*)*
//   <item> = <npts> <x y>* <tx> <ty> <rot bits> <infl> <raw 0/1> <expected infl>
#include "libslic3r/Arrange.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/BoundingBox.hpp"
#include <libnest2d/backends/libslic3r/geometries.hpp>
#include <libnest2d/optimizers/nlopt/subplex.hpp>
#include <libnest2d/selections/firstfit.hpp>
#include <libnest2d/utils/rotcalipers.hpp>
#include <future>
#include <atomic>
#include <iomanip>
#include <iostream>
#include <functional>
#include <iterator>
#include <numeric>
#define private public
#define protected public
#include <libnest2d/placers/nfpplacer.hpp>
#undef private
#undef protected
#include "libslic3r/Arrange.cpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>

using namespace Slic3r;
using namespace libnest2d;

static uint64_t g_state = 0x8B6F1E3A9C2D4F57ULL;
static uint64_t xs() { g_state ^= g_state << 13; g_state ^= g_state >> 7; g_state ^= g_state << 17; return g_state; }
static coord_t rc(int64_t span) { return coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }

struct Spec { Polygon p; Point tr; double rot; coord_t infl; bool raw; coord_t expected; };

static Spec rand_spec(int64_t span, int64_t place) {
    Spec s;
    Points pts;
    int k = 3 + int(xs() % 9);
    if (xs() % 3 == 0) { coord_t w = 1 + coord_t(xs() % uint64_t(span)), h = 1 + coord_t(xs() % uint64_t(span)); pts = {Point(0, 0), Point(w, 0), Point(w, h), Point(0, h)}; }
    else for (int i = 0; i < k; ++i) pts.emplace_back(rc(span), rc(span));
    s.p = Geometry::convex_hull(pts);
    s.tr = Point(rc(place), rc(place));
    const double rots[] = {0.0, PI / 4, PI / 2, 3 * PI / 4};
    s.rot = (xs() % 2) ? 0.0 : rots[xs() % 4];
    s.infl = (xs() % 3 == 0) ? coord_t(xs() % 200000) : 0;
    s.raw = (s.infl == 0 && xs() % 4 == 0);
    s.expected = s.raw ? coord_t(1 + xs() % 150000) : 0;
    return s;
}

static void apply(_Item<ExPolygon> &it, const Spec &s) {
    it.inflation(s.infl);
    it.translation(s.tr);
    it.rotation(s.rot);
    it.useRawShape(s.raw);
    if (s.raw) it.cacheExpectedInflTransShape(s.expected);
}

static void print_spec(const Spec &s) {
    std::printf(" %zu", s.p.points.size());
    for (const Point &q : s.p.points) std::printf(" %d %d", int(q.x()), int(q.y()));
    std::printf(" %d %d %016" PRIx64 " %d %d %d", int(s.tr.x()), int(s.tr.y()), bits(s.rot), int(s.infl), int(s.raw), int(s.expected));
}

int main() {
    for (int c = 0; c < 2000; ++c) {
        int64_t span = (c % 2) ? 3000000 : 800000;
        int k = int(xs() % 6);
        std::vector<Spec> specs;
        for (int i = 0; i < k; ++i) specs.push_back(rand_spec(span, 12000000));
        Spec ts = rand_spec(span, 12000000);
        std::vector<_Item<ExPolygon>> items;
        items.reserve(k);
        for (int i = 0; i < k; ++i) { items.emplace_back(ExPolygon(specs[i].p)); apply(items.back(), specs[i]); }
        _Item<ExPolygon> trsh{ExPolygon(ts.p)};
        apply(trsh, ts);
        auto tbb = trsh.boundingBox();
        coord_t bx = rc(1000000), by = rc(1000000);
        coord_t bw = coord_t(4000000 + xs() % 26000000), bh = coord_t(4000000 + xs() % 26000000);
        int kind = int(xs() % 6);
        if (kind == 0) bw = tbb.width();
        else if (kind == 1) { bw = tbb.width(); bh = tbb.height(); }
        else if (kind == 2) bw = tbb.width() > 10 ? tbb.width() - 1 - coord_t(xs() % 5) : 0;
        _Box<Point> bed(Point(bx, by), Point(bx + bw, by + bh));
        placers::_NofitPolyPlacer<ExPolygon, _Box<Point>> placer(bed);
        _ItemGroup<ExPolygon> group;
        for (auto &it : items) group.emplace_back(it);
        placer.preload(group); // PlacerBoilerplate::preload: the items become items_
        auto nfps = placer.calcnfp(trsh, bed, placers::Lvl<nfp::NfpLevel::CONVEX_ONLY>());
        std::printf("N %d %d %d %d %d", int(bx), int(by), int(bx + bw), int(by + bh), k);
        for (auto &s : specs) print_spec(s);
        print_spec(ts);
        std::printf(" -> %zu", nfps.size());
        for (const ExPolygon &e : nfps) {
            std::printf(" %zu", e.contour.points.size());
            for (const Point &q : e.contour.points) std::printf(" %d %d", int(q.x()), int(q.y()));
            std::printf(" %zu", e.holes.size());
            for (const Polygon &h : e.holes) { std::printf(" %zu", h.points.size()); for (const Point &q : h.points) std::printf(" %d %d", int(q.x()), int(q.y())); }
        }
        std::printf("\n");
    }
    return 0;
}
