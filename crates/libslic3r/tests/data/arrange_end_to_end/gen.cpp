// Native vectors for tests/arrange_end_to_end_native_parity.rs: the pin's arrangement::arrange(ArrangePolygons &,
// const ArrangePolygons &, const Points &bed, const ArrangeParams &) (Arrange.cpp 1195-1236 with
// process_arrangeable, _arrange 915-1099 for a box bed, AutoArranger, _Nester, first-fit, finalAlign), with
// parameters of the kind main.cpp 4665-4714 passes (min_obj_distance, the items' inflation, bed shrink,
// allow_rotations, align_to_y_axis, sequential printing) on 2 to 8 convex and concave items, 0 to 2
// unselected (fixed) items, rectangular beds (256 x 256 mm, shrunk, random, too small for all items), then
// circular beds (an even number, 48 to 78, of points on a circle: call_with_bed's CircleBed; with an odd count the
// bounding box centre is off the circle and the bed is an irregular polygon). Irregular beds are not part of the
// test: arrange() refuses them (the polygon bin's boost::geometry::within path is not ported).
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: E <nbed> <x y>* <seq> <rot> <y_axis> <final> <mindist> <shrink bits> <acc bits> <ph bits> <m> (<ap>)* <k> (<ap>)*
//   -> per arrangeable: <tx> <ty> <rot bits> <bed_idx> <itemid>
//   <ap> = <npts> <x y>* <tx> <ty> <rot bits> <infl> <bed_idx> <prio> <height bits> <bed_temp> <nextr> (<id> <type>)*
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

struct APSpec { Polygon p; Point tr; double rot; int infl; int bed_idx; int prio; double height; int bed_temp; std::map<int, std::string> ext; };

static APSpec rand_ap(int64_t span, coord_t bw, coord_t bh, bool fixed) {
    APSpec s;
    Points pts;
    int kind = int(xs() % 3);
    if (kind == 0) { coord_t w = 1 + coord_t(xs() % uint64_t(span)), h = 1 + coord_t(xs() % uint64_t(span)); pts = {Point(0, 0), Point(w, 0), Point(w, h), Point(0, h)}; s.p.points = pts; }
    else if (kind == 1) { for (int i = 0; i < 3 + int(xs() % 9); ++i) pts.emplace_back(rc(span), rc(span)); s.p = Geometry::convex_hull(pts); }
    else {  // concave: an L shape
        coord_t w = 2 + coord_t(xs() % uint64_t(span)), h = 2 + coord_t(xs() % uint64_t(span));
        s.p.points = {Point(0, 0), Point(w, 0), Point(w, h / 2), Point(w / 2, h / 2), Point(w / 2, h), Point(0, h)};
    }
    if (xs() % 2) s.p.reverse();
    s.tr = Point(coord_t(xs() % uint64_t(bw)), coord_t(xs() % uint64_t(bh)));
    s.rot = (xs() % 4 == 0) ? 0.3 : 0.0;
    s.infl = int(xs() % 3) * 150000;
    s.bed_idx = 0;  // get_arrange_poly sets 0 (ModelArrange.cpp 95-98)
    s.prio = (xs() % 5 == 0) ? 1 : 0;
    s.height = double(1 + xs() % 300) * 0.5;
    s.bed_temp = int(55 + 5 * (xs() % 3));
    s.ext[int(xs() % 2)] = (xs() % 2) ? "PLA" : "PETG";
    return s;
}

static arrangement::ArrangePolygon to_ap(const APSpec &s) {
    arrangement::ArrangePolygon ap;
    ap.poly = ExPolygon(s.p);
    ap.translation = Vec2crd(s.tr.x(), s.tr.y());
    ap.rotation = s.rot;
    ap.inflation = s.infl;
    ap.bed_idx = s.bed_idx;
    ap.priority = s.prio;
    ap.height = s.height;
    ap.first_bed_temp = s.bed_temp;
    ap.extrude_id_filament_types = s.ext;
    return ap;
}

static void print_ap(const APSpec &s) {
    std::printf(" %zu", s.p.points.size());
    for (const Point &q : s.p.points) std::printf(" %d %d", int(q.x()), int(q.y()));
    std::printf(" %d %d %016" PRIx64 " %d %d %d %016" PRIx64 " %d %zu", int(s.tr.x()), int(s.tr.y()), bits(s.rot), s.infl, s.bed_idx, s.prio, bits(s.height), s.bed_temp, s.ext.size());
    for (auto &e : s.ext) std::printf(" %d %s", e.first, e.second.c_str());
}

int main() {
    for (int c = 0; c < 280; ++c) {
        coord_t bw = (c % 3 == 0) ? 25600000 : coord_t(9000000 + xs() % 20000000), bh = (c % 3 == 0) ? 25600000 : coord_t(9000000 + xs() % 20000000);
        coord_t bx = (c % 4 == 1) ? coord_t(500000) : 0;
        int64_t span = (c % 2) ? 4000000 : 1500000;
        if (c % 7 == 6) span = 7000000;
        Points bed = {Point(bx, bx), Point(bx + bw, bx), Point(bx + bw, bx + bh), Point(bx, bx + bh)};
        if (c >= 200 && c < 280) {  // circular bed (call_with_bed: CircleBed)
            double r = 0.5 * double(std::min(bw, bh));
            bed.clear();
            int n = 48 + 2 * int(xs() % 16);  // even: an odd count moves the bounding box centre off the circle
            for (int i = 0; i < n; ++i) {
                double a = 2. * M_PI * i / n;
                bed.emplace_back(coord_t(bx + std::lround(r + r * std::cos(a))), coord_t(bx + std::lround(r + r * std::sin(a))));
            }
        } else if (c >= 280) {  // irregular bed (call_with_bed: Polygon): chamfered corners or an L shape
            coord_t ch = coord_t(std::min(bw, bh) / (4 + int(xs() % 4)));
            if (xs() % 2)
                bed = {Point(bx + ch, bx), Point(bx + bw - ch, bx), Point(bx + bw, bx + ch), Point(bx + bw, bx + bh - ch), Point(bx + bw - ch, bx + bh),
                       Point(bx + ch, bx + bh), Point(bx, bx + bh - ch), Point(bx, bx + ch)};
            else
                bed = {Point(bx, bx), Point(bx + bw, bx), Point(bx + bw, bx + bh / 2), Point(bx + bw / 2, bx + bh / 2), Point(bx + bw / 2, bx + bh), Point(bx, bx + bh)};
        }
        arrangement::ArrangeParams params;
        params.is_seq_print = (c % 6 == 5);
        params.allow_rotations = (xs() % 2) == 0;
        params.align_to_y_axis = (xs() % 4) == 0;
        params.do_final_align = true;
        params.min_obj_distance = (xs() % 3 == 0) ? 0 : coord_t(scale_(double(1 + xs() % 8)));
        float shrink = (params.is_seq_print && (xs() % 2)) ? 5.f : 0.f;
        params.bed_shrink_x = params.bed_shrink_y = shrink;
        const float accs[] = {0.65f, 1.0f};
        params.accuracy = accs[xs() % 2];
        params.printable_height = 250.f;
        params.clearance_height_to_rod = 36.f;
        params.clearance_height_to_lid = 140.f;
        params.parallel = false;
        int m = 2 + int(xs() % 7), k = (xs() % 3 == 0) ? int(1 + xs() % 2) : 0;
        std::vector<APSpec> sel, unsel;
        for (int i = 0; i < m; ++i) sel.push_back(rand_ap(span, bw, bh, false));
        for (int i = 0; i < k; ++i) unsel.push_back(rand_ap(span, bw, bh, true));
        arrangement::ArrangePolygons selected, unselected;
        for (auto &s : sel) selected.push_back(to_ap(s));
        for (auto &s : unsel) unselected.push_back(to_ap(s));
        std::printf("E %zu", bed.size());
        for (const Point &q : bed) std::printf(" %d %d", int(q.x()), int(q.y()));
        std::printf(" %d %d %d %d %d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %d", int(params.is_seq_print), int(params.allow_rotations), int(params.align_to_y_axis),
                    int(params.do_final_align), int(params.min_obj_distance), bits(double(shrink)), bits(double(params.accuracy)), bits(double(params.printable_height)), m);
        for (auto &s : sel) print_ap(s);
        std::printf(" %d", k);
        for (auto &s : unsel) print_ap(s);
        std::printf(" ->");
        arrangement::arrange(selected, unselected, bed, params);
        for (auto &ap : selected)
            std::printf(" %d %d %016" PRIx64 " %d %d", int(ap.translation.x()), int(ap.translation.y()), bits(ap.rotation), ap.bed_idx, ap.itemid);
        std::printf("\n");
    }
    return 0;
}
