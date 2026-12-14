// Vectors for tests/slice_facet_intersection_native_parity.rs (R1043): TriangleMeshSlicer.cpp 261 and 277-278,
// the intersection of a face edge with a slicing plane, `t = (double(slice_z) - double(b->z())) / (double(a->z()) -
// double(b->z()))` and `double(b->x()) + (double(a->x()) - double(b->x())) * t + 0.5` (before the floor), in a
// noinline function compiled with the engine's flags (the engine's slice_facet has the product and the first sum as
// one `fmla.2d`). Random scaled float coordinates and z's around the plane. A line: ax bx az bz slice_z (%08x),
// `->`, t and the value (%016llx) and the floored coordinate.
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x1F83D9ABFB41BD6BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
__attribute__((noinline)) static double edge_t(float slice_z, float az, float bz) { return (double(slice_z) - double(bz)) / (double(az) - double(bz)); }
__attribute__((noinline)) static double edge_coord(float ax, float bx, double t) { return double(bx) + (double(ax) - double(bx)) * t + 0.5; }
int main()
{
    for (int c = 0; c < 20000; ++c) {
        float s = float(1e5 * (1. + 9. * rd()));
        float ax = float((rd() - 0.5) * 400. * s / 100.), bx = float((rd() - 0.5) * 400. * s / 100.);
        float az = float((rd() - 0.5) * 50.), bz = float((rd() - 0.5) * 50.);
        if (az == bz) continue;
        float lo = std::min(az, bz), hi = std::max(az, bz);
        float z = float(lo + (hi - lo) * rd());
        double t = edge_t(z, az, bz);
        if (!(t > 0. && t < 1.)) continue;
        double v = edge_coord(ax, bx, t);
        std::printf("E"); pf(ax); pf(bx); pf(az); pf(bz); pf(z); std::printf(" ->"); pd(t); pd(v); std::printf(" %lld\n", (long long)std::floor(v));
    }
    return 0;
}
