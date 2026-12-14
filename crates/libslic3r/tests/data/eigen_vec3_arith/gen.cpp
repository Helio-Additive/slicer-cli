// Native vectors for tests/eigen_vec3_arith_native_parity.rs: Eigen 5.0.1 compiled with the engine's flags:
// Vec3d::dot, Vec3d::cross, Vec3d::squaredNorm / norm / normalized, Vec2d::dot and Slic3r::cross2 of Vec2d, on 5,000
// pairs (random magnitudes over twenty decades, signs, cancellation-prone near-parallel pairs, zeros).
// Each line: a(3) b(3) -> dot cross(3) squaredNorm norm normalized(3) dot2 cross2 (%016llx doubles).
#include "libslic3r/Point.hpp"
#include <Eigen/Dense>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x123456789ABCDEF1ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static double val() { double m = std::pow(10.0, int(xs() % 21) - 10); return (rd() - 0.5) * 2 * m; }
int main() {
    for (int c = 0; c < 5000; ++c) {
        Vec3d a(val(), val(), val()), b(val(), val(), val());
        if (c % 5 == 1) b = a * (1. + 1e-9 * rd()) + Vec3d(rd(), rd(), rd()) * 1e-12;
        if (c % 11 == 3) a.z() = 0.;
        if (c % 13 == 4) b = Vec3d::Zero();
        std::printf("V"); for (int i = 0; i < 3; ++i) pd(a(i)); for (int i = 0; i < 3; ++i) pd(b(i)); std::printf(" ->");
        pd(a.dot(b));
        Vec3d cr = a.cross(b); for (int i = 0; i < 3; ++i) pd(cr(i));
        pd(a.squaredNorm()); pd(a.norm());
        Vec3d n = a.normalized(); for (int i = 0; i < 3; ++i) pd(n(i));
        Vec2d a2(a.x(), a.y()), b2(b.x(), b.y());
        pd(a2.dot(b2)); pd(cross2(a2, b2));
        std::printf("\n");
    }
    return 0;
}
