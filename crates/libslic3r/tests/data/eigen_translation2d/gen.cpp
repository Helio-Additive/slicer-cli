// Generator of tests/data/eigen_translation2d/vectors.txt.gz: Eigen 5.0.1 compiled with the engine's flags, as
// PrintExtents.cpp 144-158 writes it: `Transform2d trafo = Eigen::Translation2d(x, y) * Eigen::Rotation2Dd(a)` (the
// pin's Transform2d, Point.hpp) and `Vec2d p = trafo * pos.cast<double>()` for a float position, on wipe-tower
// placements (x, y from a plate origin plus an offset, signed zeros among them; angles at multiples of 90 and 1
// degrees and random ones).
// Lines: <x> <y> <a> <px float> <py float> | <linear row major 4> <translation 2> <trafo * p 2>, doubles %016llx,
// floats %08x.
#include "libslic3r/Point.hpp"
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x2545F4914F6CDD1DULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
__attribute__((noinline)) Transform2d make(double x, double y, double a) { return Eigen::Translation2d(x, y) * Eigen::Rotation2Dd(a); }
__attribute__((noinline)) Vec2d apply(const Transform2d &t, const Vec2f &p) { return t * p.cast<double>(); }
int main()
{
    for (int c = 0; c < 4000; ++c) {
        int k = int(xs() % 6);
        double x = k == 0 ? 0.0 : k == 1 ? -0.0 : double(int(xs() % 4)) * 256. + (rd() - 0.3) * 300.;
        double y = (xs() % 6 == 0) ? -0.0 : double(int(xs() % 4)) * 256. + (rd() - 0.3) * 300.;
        int m = int(xs() % 3);
        double deg = m == 0 ? double(int(xs() % 9) - 4) * 90. : m == 1 ? double(int(xs() % 721) - 360) : (rd() - 0.5) * 720.;
        double a = deg * 3.14159265358979323846 / 180.;
        Vec2f p(float((rd() - 0.5) * 300.), float((rd() - 0.5) * 300.));
        Transform2d t = make(x, y, a);
        Vec2d q = apply(t, p);
        pd(x); pd(y); pd(a); pf(p.x()); pf(p.y());
        pd(t.linear()(0, 0)); pd(t.linear()(0, 1)); pd(t.linear()(1, 0)); pd(t.linear()(1, 1));
        pd(t.translation().x()); pd(t.translation().y());
        pd(q.x()); pd(q.y());
        std::printf("\n");
    }
    return 0;
}
