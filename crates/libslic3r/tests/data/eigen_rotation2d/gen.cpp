// Generator of tests/data/eigen_rotation2d/vectors.txt.gz: Eigen 5.0.1's Rotation2Df and Rotation2Dd compiled with
// the engine's flags (clang, arm64, -O3, -ffp-contract=on), as libslic3r writes them (GCode.cpp 409 / 763 / 1424
// `Eigen::Rotation2Df(angle) * pos + translation`, Print.cpp 3097 / 3964 / 4075 and PrintExtents.cpp 146
// `Eigen::Rotation2Dd(deg2rad(angle)) * pt`, TriangleMesh.cpp 1038-1042 / 1327-1329): toRotationMatrix() and the
// product with a 2-vector, on random angles (multiples of 90 degrees and of 1 degree among them) and vectors.
// Lines: F <angle> <x> <y> <tx> <ty> <4: toRotationMatrix, row major> <2: R * v> <2: R * v + t>, floats %08x;
//        D <angle> <x> <y> <4: toRotationMatrix> <2: R * v>, doubles %016llx.
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x3C6EF372FE94F82BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static double angle_d()
{
    int k = int(xs() % 4);
    if (k == 0) return double(int(xs() % 9) - 4) * (3.14159265358979323846 / 2.);
    if (k == 1) return double(int(xs() % 721) - 360) * 3.14159265358979323846 / 180.;
    return (rd() - 0.5) * 20.;
}
int main()
{
    for (int c = 0; c < 4000; ++c) {
        float a = float(angle_d());
        Eigen::Vector2f v(float((rd() - 0.5) * 500.), float((rd() - 0.5) * 500.));
        Eigen::Vector2f t(float((rd() - 0.5) * 300.), float((rd() - 0.5) * 300.));
        Eigen::Matrix2f m = Eigen::Rotation2Df(a).toRotationMatrix();
        Eigen::Vector2f r = Eigen::Rotation2Df(a) * v;
        Eigen::Vector2f rt = Eigen::Rotation2Df(a) * v + t;
        std::printf("F"); pf(a); pf(v.x()); pf(v.y()); pf(t.x()); pf(t.y());
        pf(m(0, 0)); pf(m(0, 1)); pf(m(1, 0)); pf(m(1, 1)); pf(r.x()); pf(r.y()); pf(rt.x()); pf(rt.y());
        std::printf("\n");
    }
    for (int c = 0; c < 4000; ++c) {
        double a = angle_d();
        Eigen::Vector2d v((rd() - 0.5) * 500., (rd() - 0.5) * 500.);
        Eigen::Matrix2d m = Eigen::Rotation2Dd(a).toRotationMatrix();
        Eigen::Vector2d r = Eigen::Rotation2Dd(a) * v;
        std::printf("D"); pd(a); pd(v.x()); pd(v.y());
        pd(m(0, 0)); pd(m(0, 1)); pd(m(1, 0)); pd(m(1, 1)); pd(r.x()); pd(r.y());
        std::printf("\n");
    }
    return 0;
}
