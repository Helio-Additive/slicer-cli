// Native vectors for tests/print_extents_wipe_tower_native_parity.rs: the pin's
// get_wipe_tower_extrusions_extents and get_wipe_tower_priming_extrusions_extents
// (GCode/PrintExtents.cpp 134-190, the library's own compiled functions), called on a Print without
// objects (so Print::wipe_tower_data() returns m_wipe_tower_data unchanged, Print.cpp 3671-3679) whose
// wipe_tower_x / wipe_tower_y / wipe_tower_rotation_angle, plate index, plate origin, tool changes and
// priming results are set from a deterministic generator.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line (doubles 16 hex digits, floats 8 hex digits, counts decimal):
//   C <plate idx> <origin x y z> <nx> <x>*nx <ny> <y>*ny <angle> <max_print_z>
//     <layers> { <tcrs> { <print_z f> <n> { <x f> <y f> <width f> <tool> }*n }*tcrs }*layers
//     <has priming 0/1> [ <tcrs> { tcr }*tcrs ]
//     R <defined> <min x> <min y> <max x> <max y>  P <defined> <min x> <min y> <max x> <max y>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <set>

#define private public
#define protected public
#include "libslic3r/Print.hpp"
#undef protected
#undef private
#include "libslic3r/GCode/PrintExtents.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static uint64_t below(uint64_t n) { return xs() % n; }
static double unit() { return double(xs() >> 11) / double(1ULL << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }

static float rand_pos() {
    switch (below(10)) {
    case 0: return 0.f;
    case 1: return -0.f;
    case 2: return float(below(400)) * 0.5f - 50.f; // on a half-millimetre grid
    default: return float(unit() * 350.0 - 50.0);
    }
}

static float rand_width() {
    switch (below(6)) {
    case 0: return 0.f; // a travel
    case 1: return float(below(1000)) * 1e-4f;
    default: return float(0.3 + unit() * 0.7);
    }
}

static double rand_angle() {
    static const double fixed[] = {0., 90., 180., 270., 45., 30., 15., -30., 360., 17.};
    if (below(3) == 0) return unit() * 720.0 - 360.0;
    return fixed[below(sizeof(fixed) / sizeof(fixed[0]))];
}

static WipeTower::ToolChangeResult rand_tcr(float print_z) {
    WipeTower::ToolChangeResult tcr;
    tcr.print_z = print_z;
    size_t n = below(9);
    for (size_t i = 0; i < n; ++i) {
        if (i > 0 && below(7) == 0)
            tcr.extrusions.emplace_back(tcr.extrusions.back().pos, rand_width(), unsigned(below(4))); // a repeated point
        else
            tcr.extrusions.emplace_back(Vec2f(rand_pos(), rand_pos()), rand_width(), unsigned(below(4)));
    }
    return tcr;
}

static void print_tcr(const WipeTower::ToolChangeResult &tcr) {
    pf(tcr.print_z);
    std::printf(" %zu", tcr.extrusions.size());
    for (const WipeTower::Extrusion &e : tcr.extrusions) {
        pf(e.pos.x());
        pf(e.pos.y());
        pf(e.width);
        std::printf(" %u", e.tool);
    }
}

static void print_bbox(const BoundingBoxf &b) {
    std::printf(" %d", b.defined ? 1 : 0);
    pd(b.min.x());
    pd(b.min.y());
    pd(b.max.x());
    pd(b.max.y());
}

int main() {
    for (int c = 0; c < 2000; ++c) {
        Print print;
        int plate_idx = int(below(4));
        Vec3d origin = below(3) == 0 ? Vec3d(0., 0., 0.) : Vec3d(double(below(4)) * 307.2, double(below(3)) * 307.2, 0.);
        if (below(5) == 0) origin = Vec3d(unit() * 500., unit() * 500., unit());
        std::vector<double> wx, wy;
        size_t nx = 1 + below(3), ny = 1 + below(3);
        for (size_t i = 0; i < nx; ++i) wx.push_back(below(3) == 0 ? double(below(256)) : unit() * 300.0 - 20.0);
        for (size_t i = 0; i < ny; ++i) wy.push_back(below(3) == 0 ? double(below(256)) : unit() * 300.0 - 20.0);
        double angle = rand_angle();
        print.m_config.wipe_tower_x.values = wx;
        print.m_config.wipe_tower_y.values = wy;
        print.m_config.wipe_tower_rotation_angle.value = angle;
        print.set_plate_index(plate_idx);
        print.set_plate_origin(origin);

        size_t layers = below(5);
        std::vector<float> zs;
        for (size_t l = 0; l < layers; ++l) {
            float z = float(0.2 * double(l + 1));
            zs.push_back(z);
            std::vector<WipeTower::ToolChangeResult> tcs;
            size_t k = below(4);
            for (size_t t = 0; t < k; ++t) tcs.push_back(rand_tcr(t == 0 ? z : float(z + 0.01 * t)));
            print.m_wipe_tower_data.tool_changes.push_back(std::move(tcs));
        }
        double max_print_z;
        if (!zs.empty() && below(2) == 0) max_print_z = double(zs[below(zs.size())]); // equal to a layer's print_z
        else max_print_z = unit() * 1.2;
        bool has_priming = below(2) == 0;
        if (has_priming) {
            print.m_wipe_tower_data.priming.reset(new std::vector<WipeTower::ToolChangeResult>());
            size_t k = below(3);
            for (size_t t = 0; t < k; ++t) print.m_wipe_tower_data.priming->push_back(rand_tcr(0.2f));
        }

        BoundingBoxf r = get_wipe_tower_extrusions_extents(print, max_print_z);
        BoundingBoxf p = get_wipe_tower_priming_extrusions_extents(print);

        std::printf("C %d", plate_idx);
        pd(origin.x());
        pd(origin.y());
        pd(origin.z());
        std::printf(" %zu", wx.size());
        for (double v : wx) pd(v);
        std::printf(" %zu", wy.size());
        for (double v : wy) pd(v);
        pd(angle);
        pd(max_print_z);
        std::printf(" %zu", print.m_wipe_tower_data.tool_changes.size());
        for (const auto &tcs : print.m_wipe_tower_data.tool_changes) {
            std::printf(" %zu", tcs.size());
            for (const auto &tcr : tcs) print_tcr(tcr);
        }
        std::printf(" %d", has_priming ? 1 : 0);
        if (has_priming) {
            std::printf(" %zu", print.m_wipe_tower_data.priming->size());
            for (const auto &tcr : *print.m_wipe_tower_data.priming) print_tcr(tcr);
        }
        std::printf(" R");
        print_bbox(r);
        std::printf(" P");
        print_bbox(p);
        std::printf("\n");
    }
    return 0;
}
