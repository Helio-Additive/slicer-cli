// Native vectors for tests/eigen_min_col_piv_qr_native_parity.rs: Eigen 5.0.1 (compiled with the engine's flags)
// ColPivHouseholderQR<MatrixXd>::solve.
//   P lines: Measure.cpp 807-814 `intersection_plane_plane`: m (2x3) from two plane normals, b = (o1.dot(n1),
//            o2.dot(n2)) (Vector3d::dot), x = m.colPivHouseholderQr().solve(b), n1.cross(n2) and its normalized().
//   G lines: general shapes (2x2, 2x3, 3x2, 3x3, 4x3, 3x4, 5x5) and rank-deficient ones, solve of a random rhs.
// All values as %016llx doubles.
#include "libslic3r/Point.hpp"
#include <Eigen/Dense>
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xA0761D6478BD642FULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main() {
    for (int c = 0; c < 1000; ++c) {
        Vec3d n1 = Vec3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized();
        Vec3d n2 = Vec3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized();
        if (c % 5 == 0) n2 = Vec3d(0, 0, 1);
        if (c % 7 == 0) n1 = Vec3d(1, 0, 0);
        Vec3d o1((rd() - 0.5) * 200, (rd() - 0.5) * 200, rd() * 50);
        Vec3d o2((rd() - 0.5) * 200, (rd() - 0.5) * 200, rd() * 50);
        Eigen::MatrixXd m(2, 3);
        m << n1.x(), n1.y(), n1.z(), n2.x(), n2.y(), n2.z();
        Eigen::VectorXd b(2);
        b << o1.dot(n1), o2.dot(n2);
        Eigen::VectorXd x = m.colPivHouseholderQr().solve(b);
        std::printf("P");
        for (int i = 0; i < 3; ++i) { pd(n1(i)); }
        for (int i = 0; i < 3; ++i) { pd(n2(i)); }
        for (int i = 0; i < 3; ++i) { pd(o1(i)); }
        for (int i = 0; i < 3; ++i) { pd(o2(i)); }
        std::printf(" ->");
        pd(b(0)); pd(b(1)); pd(x(0)); pd(x(1)); pd(x(2));
        Vec3d cr = n1.cross(n2);
        Vec3d dir = n1.cross(n2).normalized();
        for (int i = 0; i < 3; ++i) pd(cr(i));
        for (int i = 0; i < 3; ++i) pd(dir(i));
        std::printf("\n");
    }
    const int shapes[7][2] = {{2, 2}, {2, 3}, {3, 2}, {3, 3}, {4, 3}, {3, 4}, {5, 5}};
    for (int c = 0; c < 700; ++c) {
        int r = shapes[c % 7][0], k = shapes[c % 7][1];
        Eigen::MatrixXd m(r, k);
        for (int i = 0; i < r; ++i) for (int j = 0; j < k; ++j) m(i, j) = (rd() - 0.5) * 10.;
        if (c % 3 == 0 && k >= 2) m.col(k - 1) = m.col(0) * 2.;
        Eigen::VectorXd b(r);
        for (int i = 0; i < r; ++i) b(i) = (rd() - 0.5) * 10.;
        Eigen::VectorXd x = m.colPivHouseholderQr().solve(b);
        std::printf("G %d %d", r, k);
        for (int j = 0; j < k; ++j) for (int i = 0; i < r; ++i) pd(m(i, j));
        for (int i = 0; i < r; ++i) pd(b(i));
        std::printf(" ->");
        for (int i = 0; i < k; ++i) pd(x(i));
        std::printf("\n");
    }
    return 0;
}
