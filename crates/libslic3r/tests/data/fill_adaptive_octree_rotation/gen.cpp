// Native vectors for tests/fill_adaptive_octree_rotation_native_parity.rs: FillAdaptive.cpp 404-415 of the pin
// (transform_to_world, transform_to_octree) and the products of 1463, 1504 and 1510-1512 as the pin evaluates them:
// transform_to_world().toRotationMatrix(), transform_to_octree() * Vec3d(0, 0, 1), and rot * center for 2,000
// centers (%016llx doubles).
#include "libslic3r/Point.hpp"
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
namespace Slic3r { namespace FillAdaptive {
Eigen::Quaterniond transform_to_world();
Eigen::Quaterniond transform_to_octree();
} }
using namespace Slic3r;
static uint64_t g = 0x2545F4914F6CDD1DULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main() {
    auto rot = FillAdaptive::transform_to_world().toRotationMatrix();
    std::printf("R"); for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) pd(rot(i, j)); std::printf("\n");
    Vec3d up = Vec3d(FillAdaptive::transform_to_octree() * Vec3d(0., 0., 1.));
    std::printf("U"); for (int i = 0; i < 3; ++i) pd(up(i)); std::printf("\n");
    for (int c = 0; c < 2000; ++c) {
        double m = std::pow(10.0, int(xs() % 8));
        Vec3d p((rd() - 0.5) * m, (rd() - 0.5) * m, (rd() - 0.5) * m);
        Vec3d q = rot * p;
        std::printf("P"); for (int i = 0; i < 3; ++i) pd(p(i)); std::printf(" ->"); for (int i = 0; i < 3; ++i) pd(q(i)); std::printf("\n");
    }
    return 0;
}
