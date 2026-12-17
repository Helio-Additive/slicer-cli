// Vectors for tests/orient_cost_items_native_parity.rs (R1051): Orient.cpp 45-53 CostItems::field_names and
// CostItems::field_values (the pin's translation unit compiled here with the engine's flags), and Orient.hpp 47
// OrientMesh::apply (the setter called with the mesh, or nothing without one).
// Build: slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o (the round's build.sh recipe). Run: gen | gzip -9n > vectors.txt.gz
// Lines:
//   N|<field_names()>
//   V <overhang bottom bottom_hull contour area_laf area_projected unprintability as %08x>|<field_values()>
//   A <setter: 0 or 1> <angle %016llx> <orientation x y z> <name> = <calls> [<angle> <orientation x y z> <name>]
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <limits>
static uint64_t g = 0x3C6EF372FE94F82BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
using namespace Slic3r;
// a cost as the orienter produces them and the values where the one-decimal rounding is decided
static float cost()
{
    switch (xs() % 12) {
    case 0: return 0.f;
    case 1: return -0.f;
    case 2: return float(int(xs() % 2001) - 1000) * 0.05f;            // ties of the decimal rounding in float
    case 3: return float(int(xs() % 2001) - 1000) * 0.25f;            // exact quarters: 0.25, 0.75 round to even / odd
    case 4: return float((rd() - 0.5) * 1e-3);
    case 5: return float((rd() - 0.5) * 1e7);
    case 6: return float((rd() - 0.5) * 1e12);
    case 7: return float(rd() * 3e38);
    case 8: { switch (xs() % 5) { case 0: return std::numeric_limits<float>::infinity(); case 1: return -std::numeric_limits<float>::infinity();
              case 2: return std::numeric_limits<float>::quiet_NaN(); case 3: return -std::numeric_limits<float>::quiet_NaN(); default: return std::numeric_limits<float>::denorm_min(); } }
    case 9: return float(int(xs() % 200001) - 100000) / 100.f;
    default: return float((rd() - 0.5) * 2000.);
    }
}
int main()
{
    std::printf("N|%s\n", orientation::CostItems::field_names().c_str());
    for (int c = 0; c < 4000; ++c) {
        orientation::CostItems ci;
        ci.overhang = cost(); ci.bottom = cost(); ci.bottom_hull = cost(); ci.contour = cost(); ci.area_laf = cost(); ci.area_projected = cost();
        ci.unprintability = cost();
        ci.volume = cost(); ci.area_total = cost(); ci.radius = cost(); ci.height_to_bottom_hull_ratio = cost(); // not printed
        std::printf("V");
        pf(ci.overhang); pf(ci.bottom); pf(ci.bottom_hull); pf(ci.contour); pf(ci.area_laf); pf(ci.area_projected); pf(ci.unprintability);
        std::printf("|%s\n", ci.field_values().c_str());
    }
    for (int c = 0; c < 200; ++c) {
        orientation::OrientMesh om;
        om.angle = (rd() - 0.5) * 6.;
        om.orientation = Vec3d(rd() - 0.5, rd() - 0.5, rd() - 0.5);
        om.name = "mesh_" + std::to_string(int(xs() % 1000));
        int has = int(xs() % 3) != 0;
        int calls = 0; double angle = 0; Vec3d o = Vec3d::Zero(); std::string name;
        if (has) om.setter = [&](const orientation::OrientMesh &m) { ++calls; angle = m.angle; o = m.orientation; name = m.name; };
        int times = 1 + int(xs() % 2);
        for (int t = 0; t < times; ++t) om.apply();
        std::printf("A %d %d", has, times); pd(om.angle); pd(om.orientation.x()); pd(om.orientation.y()); pd(om.orientation.z());
        std::printf(" %s = %d", om.name.c_str(), calls);
        if (calls) { pd(angle); pd(o.x()); pd(o.y()); pd(o.z()); std::printf(" %s", name.c_str()); }
        std::printf("\n");
    }
    return 0;
}
