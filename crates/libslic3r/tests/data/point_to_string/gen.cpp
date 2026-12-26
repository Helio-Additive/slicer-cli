// Native vectors for tests/point_to_string_native_parity.rs: Point.hpp 138-141's to_string overloads (Vec2crd,
// Vec2d, Vec3crd, Vec3d through float_to_string_decimal_point) and Point.cpp 251-270's get_extents<IncludeBoundary>
// of Points and of VecOfPoints, for IncludeBoundary false and true.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Point.hpp"
#include "libslic3r/BoundingBox.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x71D67FFFEDA60000ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static double rv() {
    switch (xs() % 6) {
    case 0: return double(rc(1000));
    case 1: return (rd() - 0.5) * 1e-3;
    case 2: return (rd() - 0.5) * 1e7;
    case 3: return (rd() - 0.5) * 1e12;
    case 4: return double(int(xs() % 7)) * 0.125;
    default: return (rd() - 0.5) * 300.;
    }
}
int main() {
    for (int c = 0; c < 3000; ++c) {
        int64_t s = (c % 3 == 0) ? 1000 : (c % 3 == 1 ? 1000000 : 2000000000LL);
        Vec2crd a(rc(s), rc(s));
        Vec2d b(rv(), rv());
        Vec3crd d(rc(s), rc(s), rc(s));
        Vec3d e(rv(), rv(), rv());
        std::printf("T %d %d %016" PRIx64 " %016" PRIx64 " %d %d %d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n", int(a.x()), int(a.y()), bits(b.x()), bits(b.y()),
                    int(d.x()), int(d.y()), int(d.z()), bits(e.x()), bits(e.y()), bits(e.z()));
        std::printf("R %s|%s|%s|%s\n", to_string(a).c_str(), to_string(b).c_str(), to_string(d).c_str(), to_string(e).c_str());
        // get_extents of Points and of VecOfPoints, both IncludeBoundary arms
        VecOfPoints vp(xs() % 4);
        for (auto &pts : vp) {
            int n = int(xs() % 5), shape = int(xs() % 3);
            Point base(rc(1000000), rc(1000000));
            for (int i = 0; i < n; ++i) pts.push_back(shape == 0 ? base : (shape == 1 ? Point(base.x(), rc(1000000)) : Point(rc(1000000), rc(1000000))));
        }
        std::printf("E %zu", vp.size());
        for (auto &pts : vp) { std::printf(" %zu", pts.size()); for (auto &p : pts) std::printf(" %d %d", int(p.x()), int(p.y())); }
        std::printf(" ->");
        auto pb = [](const BoundingBox &bb) { std::printf(" %d %d %d %d %d", int(bb.defined), int(bb.min.x()), int(bb.min.y()), int(bb.max.x()), int(bb.max.y())); };
        Points first = vp.empty() ? Points() : vp[0];
        pb(get_extents<false>(first));
        pb(get_extents<true>(first));
        pb(get_extents<false>(vp));
        pb(get_extents<true>(vp));
        std::printf("\n");
    }
    return 0;
}
