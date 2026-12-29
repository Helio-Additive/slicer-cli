// Vectors for tests/orient_target_native_parity.rs (R1042): Orient.cpp 519-538 AutoOrienter::target_function (a
// member of a class defined in the .cpp; the pin's translation unit compiled here with the engine's flags) on random
// costs and parameters, both arms (min_volume or not). A line: min_volume, use_low_angle_face, then TAR_A TAR_B
// RELATIVE_F CONTOUR_F BOTTOM_F BOTTOM_HULL_F TAR_C TAR_D TAR_E TAR_LAF TAR_PROJ_AREA BOTTOM_MIN, then the costs
// overhang bottom bottom_hull contour area_laf area_projected, `->`, the result and costs.unprintability (%08x).
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x9B05688C2B3E6C1FULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static float rf(float m) { return float(double(int64_t(xs() >> 11)) / double(1ull << 53)) * m; }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
int main()
{
    using namespace Slic3r;
    TriangleMesh cube(its_make_cube(10., 20., 30.));
    orientation::AutoOrienter ao(&cube);
    for (int c = 0; c < 3000; ++c) {
        auto &p = ao.params;
        if (c % 4) {
            p.TAR_A = rf(2.f); p.TAR_B = rf(2.f); p.RELATIVE_F = rf(20.f); p.CONTOUR_F = rf(1.f); p.BOTTOM_F = rf(2.f);
            p.BOTTOM_HULL_F = rf(1.f); p.TAR_C = rf(1.f); p.TAR_D = 0.01f + rf(2.f); p.TAR_E = rf(0.1f); p.TAR_LAF = rf(0.1f);
            p.TAR_PROJ_AREA = rf(0.1f); p.BOTTOM_MIN = rf(1.f); p.use_low_angle_face = (xs() & 1) != 0;
        } else {
            p = orientation::OrientParams();
        }
        orientation::CostItems costs;
        costs.overhang = rf(5000.f); costs.bottom = rf(500.f); costs.bottom_hull = rf(800.f); costs.contour = rf(300.f);
        costs.area_laf = rf(400.f); costs.area_projected = rf(1000.f);
        bool min_volume = (xs() & 1) != 0;
        float r = ao.target_function(costs, min_volume);
        std::printf("T %d %d", int(min_volume), int(p.use_low_angle_face));
        for (float v : { p.TAR_A, p.TAR_B, p.RELATIVE_F, p.CONTOUR_F, p.BOTTOM_F, p.BOTTOM_HULL_F, p.TAR_C, p.TAR_D, p.TAR_E, p.TAR_LAF, p.TAR_PROJ_AREA, p.BOTTOM_MIN }) pf(v);
        for (float v : { costs.overhang, costs.bottom, costs.bottom_hull, costs.contour, costs.area_laf, costs.area_projected }) pf(v);
        std::printf(" ->"); pf(r); pf(costs.unprintability); std::printf("\n");
    }
    return 0;
}
