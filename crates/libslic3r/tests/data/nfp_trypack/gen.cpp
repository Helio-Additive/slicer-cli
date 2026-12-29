// Native vectors for tests/nfp_trypack_native_parity.rs: the pin's _NofitPolyPlacer<ExPolygon, Box>::trypack
// (nfpplacer.hpp:564-575 -> _trypack :793-1061: the rotations and inflations an item allows, placeOutsideOfBin,
// calcnfp, the edge caches by accuracy, the subplex optimizer from every corner, the default object function
// with the CENTER, BOTTOM_LEFT and DONT_ALIGN alignments) and accept (:577-585: the merged pile) on a box bed
// with 0 to 3 preloaded items, packing 1 to 3 items in turn. The optimizer runs sequentially
// (config.parallel = false). Private members are reachable by defining private/protected as public around
// nfpplacer.hpp only.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: T <bx0 by0 bx1 by1> <alignment> <accuracy bits> <norm bits> <k fixed> (<item>)* <m packed> (<item> <nrot> (<rot bits> <infl>)*)*
//   -> per packed item: <ok> <tx> <ty> <rot bits> <score bits> <infl> <raw>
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
    for (int c = 0; c < 400; ++c) {
        int64_t span = (c % 2) ? 3000000 : 800000;
        coord_t bw = coord_t(8000000 + xs() % 22000000), bh = coord_t(8000000 + xs() % 22000000);
        _Box<Point> bed(Point(0, 0), Point(bw, bh));
        // the items outlive the placer (its destructor aligns the items it holds references to)
        std::vector<_Item<ExPolygon>> fitems, pitems;
        fitems.reserve(8);
        pitems.reserve(8);
        placers::_NofitPolyPlacer<ExPolygon, _Box<Point>> placer(bed);
        placers::NfpPConfig<ExPolygon> cfg;
        int al = int(xs() % 3);
        cfg.alignment = al == 0 ? placers::NfpPConfig<ExPolygon>::Alignment::CENTER : (al == 1 ? placers::NfpPConfig<ExPolygon>::Alignment::BOTTOM_LEFT : placers::NfpPConfig<ExPolygon>::Alignment::DONT_ALIGN);
        const float accs[] = {0.65f, 1.0f, 0.3f};
        cfg.accuracy = accs[xs() % 3];
        cfg.parallel = false;
        cfg.progressFunc = [](std::string) {};
        placer.configure(cfg);
        int k = int(xs() % 4);
        std::vector<Spec> fixed;
        for (int i = 0; i < k; ++i) {
            Spec s = rand_spec(span, 1);
            s.tr = Point(coord_t(xs() % uint64_t(bw)), coord_t(xs() % uint64_t(bh)));
            fixed.push_back(s);
            fitems.emplace_back(ExPolygon(s.p));
            apply(fitems.back(), s);
        }
        _ItemGroup<ExPolygon> group;
        for (auto &it : fitems) group.emplace_back(it);
        placer.preload(group);
        int m = 1 + int(xs() % 3);
        std::vector<Spec> packs;
        std::vector<std::vector<std::pair<double, coord_t>>> rots;
        for (int i = 0; i < m; ++i) {
            Spec s = rand_spec(span, 4000000);
            s.raw = false; s.expected = 0;
            packs.push_back(s);
            std::vector<std::pair<double, coord_t>> ar = {{0.0, 0}};
            int rk = int(xs() % 3);
            if (rk == 1) ar = {{0.0, 0}, {PI / 2, 0}};
            if (rk == 2) ar = {{0.0, s.infl}, {0.0, 0}, {PI / 2, s.infl}};
            rots.push_back(ar);
        }
        std::printf("T 0 0 %d %d %d %016" PRIx64 " %016" PRIx64 " %d", int(bw), int(bh), al, bits(double(cfg.accuracy)), bits(placer.norm_), k);
        for (auto &s : fixed) print_spec(s);
        std::printf(" %d", m);
        for (int i = 0; i < m; ++i) {
            print_spec(packs[i]);
            std::printf(" %zu", rots[i].size());
            for (auto &r : rots[i]) std::printf(" %016" PRIx64 " %d", bits(r.first), int(r.second));
        }
        std::printf(" ->");
        for (int i = 0; i < m; ++i) {
            pitems.emplace_back(ExPolygon(packs[i].p));
            _Item<ExPolygon> &it = pitems.back();
            apply(it, packs[i]);
            it.allowed_rotations = rots[i];
            auto r = placer.trypack(it);
            bool ok = bool(r);
            std::printf(" %d %d %d %016" PRIx64 " %016" PRIx64 " %d %d", int(ok), int(it.translation().x()), int(it.translation().y()), bits(double(it.rotation())),
                        bits(r.score()), int(it.inflation()), int(it.useRawShape()));
            if (ok) placer.accept(r);
        }
        std::printf("\n");
    }
    return 0;
}
