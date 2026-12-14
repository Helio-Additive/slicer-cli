// Native vectors for tests/nester_firstfit_native_parity.rs: the pin's AutoArranger<Box>::operator()
// (Arrange.cpp 762-767) with the arrangement's _Nester<_NofitPolyPlacer<ExPolygon, Box>,
// _FirstFitSelection<ExPolygon>>::execute (nester.hpp 911-926: the inflation by half the minimal object
// distance), first-fit packItems (firstfit.hpp: the BBS sort, plates, fixed items preloaded, unfit items)
// and the placers' finalAlign(Box) at their destruction; fed as Arrange.cpp 1056-1065 does (fixed items
// preloaded into the arranger and appended after the items). Items: 2 to 8 convex hulls and concave-free
// rectangles with heights, filament types and priorities; beds 256 x 256 mm and random, sometimes too
// small for all items (more plates, unfit items).
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: N <bw> <bh> <seq> <multi> <acc bits> <acx bits> <acy bits> <final 0/1> <rot> <mindist> <k fixed> <m items>
//   (<item>)* (<fixed item>)* -> per item in input order: <tx> <ty> <rot bits> <bin> <infl>
//   <item> = <npts> <x y>* <tx> <ty> <rot bits> <height bits> <temp type> <priority> <nextr> (<id> <type>)*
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

struct ISpec { Polygon p; Point tr; double rot; double height; int temp; int prio; std::map<int, std::string> ext; };

static ISpec rand_ispec(int64_t span, coord_t bw, coord_t bh) {
    ISpec s;
    Points pts;
    if (xs() % 3 == 0) { coord_t w = 1 + coord_t(xs() % uint64_t(span)), h = 1 + coord_t(xs() % uint64_t(span)); pts = {Point(0, 0), Point(w, 0), Point(w, h), Point(0, h)}; }
    else for (int i = 0; i < 3 + int(xs() % 9); ++i) pts.emplace_back(rc(span), rc(span));
    s.p = Geometry::convex_hull(pts);
    s.tr = Point(coord_t(xs() % uint64_t(bw)), coord_t(xs() % uint64_t(bh)));
    s.rot = 0.0;
    s.height = double(1 + xs() % 300) * 0.5;
    s.temp = int(xs() % 3) - 1;
    s.prio = (xs() % 4 == 0) ? int(xs() % 3) : 0;
    int ne = 1 + int(xs() % 2);
    const char *types[] = {"PLA", "PETG", "PLA", "ABS"};
    for (int i = 0; i < ne; ++i) s.ext[int(xs() % 3)] = types[xs() % 4];
    return s;
}

static void set_item(_Item<ExPolygon> &it, const ISpec &s) {
    it.translation(s.tr);
    it.rotation(s.rot);
    it.height = s.height;
    it.filament_temp_type = s.temp;
    it.priority(s.prio);
    it.extrude_id_filament_types = s.ext;
}

static void print_ispec(const ISpec &s) {
    std::printf(" %zu", s.p.points.size());
    for (const Point &q : s.p.points) std::printf(" %d %d", int(q.x()), int(q.y()));
    std::printf(" %d %d %016" PRIx64 " %016" PRIx64 " %d %d %zu", int(s.tr.x()), int(s.tr.y()), bits(s.rot), bits(s.height), s.temp, s.prio, s.ext.size());
    for (auto &e : s.ext) std::printf(" %d %s", e.first, e.second.c_str());
}

int main() {
    for (int c = 0; c < 200; ++c) {
        coord_t bw = (c % 3 == 0) ? 25600000 : coord_t(9000000 + xs() % 20000000), bh = (c % 3 == 0) ? 25600000 : coord_t(9000000 + xs() % 20000000);
        int64_t span = (c % 2) ? 4000000 : 1500000;
        if (c % 7 == 6) span = 6000000;
        _Box<Point> bed(Point(0, 0), Point(bw, bh));
        arrangement::ArrangeParams params;
        params.is_seq_print = (c % 5 == 4);
        params.allow_multi_materials_on_same_plate = true;
        const float accs[] = {0.65f, 1.0f, 0.3f};
        params.accuracy = accs[xs() % 3];
        params.align_center = (xs() % 5 == 0) ? Vec2d(0.3, 0.7) : Vec2d(0.5, 0.5);
        params.do_final_align = (xs() % 4) != 0;
        params.printable_height = 250.f;
        params.clearance_height_to_rod = 36.f;
        params.clearance_height_to_lid = 140.f;
        params.allow_rotations = (xs() % 2) == 0;
        params.min_obj_distance = (xs() % 3 == 0) ? 0 : coord_t(scale_(double(1 + xs() % 12)));
        params.parallel = false;
        int k = (xs() % 3 == 0) ? int(1 + xs() % 2) : 0, m = 2 + int(xs() % 7);
        std::vector<ISpec> fixed, packs;
        for (int i = 0; i < k; ++i) fixed.push_back(rand_ispec(span, bw, bh));
        for (int i = 0; i < m; ++i) packs.push_back(rand_ispec(span, bw, bh));
        std::vector<_Item<ExPolygon>> shapes, excludes;
        shapes.reserve(16); excludes.reserve(4);
        for (int i = 0; i < m; ++i) {
            shapes.emplace_back(ExPolygon(packs[i].p)); set_item(shapes.back(), packs[i]);
            if (params.allow_rotations) shapes.back().allowed_rotations = {{0.0, 0}, {PI / 2, 0}};
        }
        for (int i = 0; i < k; ++i) { excludes.emplace_back(ExPolygon(fixed[i].p)); set_item(excludes.back(), fixed[i]); excludes.back().markAsFixedInBin(0); }
        std::printf("N %d %d %d %d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %d %d %d %d %d", int(bw), int(bh), int(params.is_seq_print),
                    int(params.allow_multi_materials_on_same_plate), bits(double(params.accuracy)), bits(params.align_center.x()), bits(params.align_center.y()),
                    int(params.do_final_align), int(params.allow_rotations), int(params.min_obj_distance), k, m);
        for (auto &s : packs) print_ispec(s);
        for (auto &s : fixed) print_ispec(s);
        std::printf(" ->");
        {
            arrangement::AutoArranger<_Box<Point>> arranger(bed, params, {}, {});
            arranger.config().progressFunc = [](const std::string &) {};
            if (!excludes.empty()) arranger.preload(excludes);
            std::vector<std::reference_wrapper<_Item<ExPolygon>>> inp;
            for (auto &itm : shapes) inp.emplace_back(itm);
            for (auto &itm : excludes) inp.emplace_back(itm);
            arranger(inp.begin(), inp.end());
        }
        for (auto *v : {&shapes, &excludes})
            for (auto &it : *v)
                std::printf(" %d %d %016" PRIx64 " %d %d", int(it.translation().x()), int(it.translation().y()), bits(double(it.rotation())), it.binId(), int(it.inflation()));
        std::printf("\n");
    }
    return 0;
}
