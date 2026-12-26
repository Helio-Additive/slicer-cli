// Generator of tests/data/eigen_unit_z/vectors.txt.gz: Eigen 5.0.1 compiled with the engine's flags, as
// Model.cpp 4594 (ModelInstance::apply_arrange_result) writes it:
// `Eigen::AngleAxisd(rotation, Eigen::Vector3d::UnitZ()).toRotationMatrix()`, on arrange rotations (multiples of 90
// and 1 degrees, random ones, signed zeros), with UnitX() and UnitY() alongside.
// Lines: <rotation> | <UnitX 3> <UnitY 3> <UnitZ 3> <toRotationMatrix row major 9>, doubles %016llx.
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x7A3C5E9B1D2F4086ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
__attribute__((noinline)) Eigen::Matrix3d arrange_rot(double rotation) { return Eigen::AngleAxisd(rotation, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }
int main()
{
    for (int c = 0; c < 3000; ++c) {
        int m = int(xs() % 4);
        double r = m == 0 ? double(int(xs() % 9) - 4) * 1.57079632679489661923 : m == 1 ? double(int(xs() % 721) - 360) * 3.14159265358979323846 / 180. : m == 2 ? ((xs() & 1) ? 0.0 : -0.0) : (rd() - 0.5) * 20.;
        Eigen::Matrix3d R = arrange_rot(r);
        pd(r);
        for (const Eigen::Vector3d &u : {Eigen::Vector3d::UnitX().eval(), Eigen::Vector3d::UnitY().eval(), Eigen::Vector3d::UnitZ().eval()}) { pd(u.x()); pd(u.y()); pd(u.z()); }
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) pd(R(i, j));
        std::printf("\n");
    }
    return 0;
}
