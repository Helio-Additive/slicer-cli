// Native vectors for tests/eigen_float_vec_native_parity.rs: Eigen 5.0.1 compiled with the engine's flags, the float
// reductions SeamPlacer.cpp and GCodeProcessor.cpp evaluate: Vec3f squaredNorm, norm, dot, normalized and
// (a - b).norm(); Vec2f squaredNorm, norm, dot and (a - b).norm(). 5,000 pairs over twelve decades with cancellation.
// Each line: a(3) b(3) -> sq3 n3 dot3 nz3(3) dn3 sq2 n2 dot2 dn2 (%08x floats).
#include "libslic3r/Point.hpp"
#include <Eigen/Dense>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static float rf() { return float(double(int64_t(xs() >> 11)) / double(1ull << 53)); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static float val() { float m = std::pow(10.f, int(xs() % 13) - 6); return (rf() - 0.5f) * 2.f * m; }
__attribute__((noinline)) static float sq3(const Vec3f &a) { return a.squaredNorm(); }
__attribute__((noinline)) static float n3(const Vec3f &a) { return a.norm(); }
__attribute__((noinline)) static float d3(const Vec3f &a, const Vec3f &b) { return a.dot(b); }
__attribute__((noinline)) static Vec3f nz3(const Vec3f &a) { return a.normalized(); }
__attribute__((noinline)) static float dn3(const Vec3f &a, const Vec3f &b) { return (a - b).norm(); }
__attribute__((noinline)) static float sq2(const Vec2f &a) { return a.squaredNorm(); }
__attribute__((noinline)) static float n2(const Vec2f &a) { return a.norm(); }
__attribute__((noinline)) static float d2(const Vec2f &a, const Vec2f &b) { return a.dot(b); }
__attribute__((noinline)) static float dn2(const Vec2f &a, const Vec2f &b) { return (a - b).norm(); }
int main() {
    for (int c = 0; c < 5000; ++c) {
        Vec3f a(val(), val(), val()), b(val(), val(), val());
        if (c % 5 == 1) b = a + Vec3f(val(), val(), val()) * 1e-4f;
        if (c % 17 == 2) a = Vec3f::Zero();
        std::printf("F"); for (int i = 0; i < 3; ++i) pf(a(i)); for (int i = 0; i < 3; ++i) pf(b(i)); std::printf(" ->");
        pf(sq3(a)); pf(n3(a)); pf(d3(a, b));
        Vec3f z = nz3(a); for (int i = 0; i < 3; ++i) pf(z(i));
        pf(dn3(a, b));
        Vec2f a2(a.x(), a.y()), b2(b.x(), b.y());
        pf(sq2(a2)); pf(n2(a2)); pf(d2(a2, b2)); pf(dn2(a2, b2));
        std::printf("\n");
    }
    return 0;
}
