// Native vectors for tests/eigen_min_lu_native_parity.rs: Eigen 5.0.1 as the pin's libslic3r calls it, compiled with
// the engine's flags (clang, arm64, -O3, -ffp-contract=on):
//   Matrix3d::inverse(), Matrix3f::inverse(), Matrix3d::determinant(), Matrix3f::determinant(),
//   Transform<double, 3, Affine, DontAlign>::inverse() (Slic3r::Transform3d),
//   Matrix3d::inverse() * Matrix3d (print_apply.rs / PrintApply.cpp `m2.inverse() * m1`).
// 1,500 matrices: well-conditioned, rotations times scalings (with mirrors), near-singular, integer-valued and
// singular ones. Each line: kind, the inputs and the results as hex bits (%016llx doubles, %08x floats).
// Build with the compile line of a libslic3r source and run with no arguments, output on stdout.
#include "libslic3r/Point.hpp"
#include <Eigen/Dense>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bd(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static uint32_t bf(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static void pd(double v) { std::printf(" %016" PRIx64, bd(v)); }
static void pf(float v) { std::printf(" %08x", bf(v)); }
static Eigen::Matrix3d make(int c) {
    Eigen::Matrix3d m;
    int kind = c % 5;
    if (kind == 0) {
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m(i, j) = (rd() - 0.5) * 20.;
    } else if (kind == 1) {
        Eigen::Matrix3d r = (Eigen::AngleAxisd(rd() * 6.3, Eigen::Vector3d::UnitZ()) *
                             Eigen::AngleAxisd(rd() * 6.3, Eigen::Vector3d::UnitY()) *
                             Eigen::AngleAxisd(rd() * 6.3, Eigen::Vector3d::UnitX())).toRotationMatrix();
        Eigen::Vector3d s(0.1 + rd() * 3, 0.1 + rd() * 3, 0.1 + rd() * 3);
        if (xs() % 3 == 0) s(xs() % 3) *= -1.;
        m = r * s.asDiagonal();
    } else if (kind == 2) {
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m(i, j) = (rd() - 0.5) * 2.;
        m.col(2) = m.col(0) * (rd() - 0.5) + m.col(1) * (rd() - 0.5) + Eigen::Vector3d(rd(), rd(), rd()) * 1e-9;
    } else if (kind == 3) {
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m(i, j) = double(int64_t(xs() % 21) - 10);
    } else {
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m(i, j) = (rd() - 0.5) * 1e3;
        if (c % 10 == 4) m.row(1) = m.row(0) * 2.;
    }
    return m;
}
int main() {
    for (int c = 0; c < 1500; ++c) {
        Eigen::Matrix3d m = make(c);
        Eigen::Matrix3d m1 = make(c + 7);
        Eigen::Vector3d t((rd() - 0.5) * 100, (rd() - 0.5) * 100, (rd() - 0.5) * 100);
        Eigen::Matrix3f mf = m.cast<float>();
        std::printf("M %d", c % 5);
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) pd(m(i, j));
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) pd(m1(i, j));
        for (int i = 0; i < 3; ++i) pd(t(i));
        std::printf(" ->");
        Eigen::Matrix3d inv = m.inverse();
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) pd(inv(i, j));
        Eigen::Matrix3f invf = mf.inverse();
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) pf(invf(i, j));
        pd(m.determinant());
        pf(mf.determinant());
        Transform3d tr = Transform3d::Identity();
        tr.linear() = m;
        tr.translation() = t;
        Transform3d ti = tr.inverse();
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 4; ++j) pd(ti.matrix()(i, j));
        Eigen::Matrix3d p = m.inverse() * m1;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) pd(p(i, j));
        std::printf("\n");
    }
    return 0;
}
