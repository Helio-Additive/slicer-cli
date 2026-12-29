// Native vectors for tests/eigen_min_partial_piv_lu_native_parity.rs: Eigen 5.0.1, compiled with the engine's flags,
// inverting the dynamic-size 3x3 block of a Transform3d as TriangleSelector.cpp 349 and 399 do:
//   trafo.matrix().block(0, 0, 3, 3).inverse()            (InverseImpl.h -> PartialPivLU, dynamic size)
//   ... .inverse().transpose().cast<float>()               (the Matrix3f normal matrix of those lines)
// 1,500 transforms: rotations times scalings (with mirrors), general, near-singular, integer-valued, singular,
// permutation-like (pivoting on every column). Each line: the 3x3 block row by row, then the inverse row by row
// (doubles, %016llx) and the float normal matrix row by row (%08x).
#include "libslic3r/Point.hpp"
#include <Eigen/Dense>
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xD1B54A32D192ED03ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bd(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static uint32_t bf(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
int main() {
    for (int c = 0; c < 1500; ++c) {
        Transform3d t = Transform3d::Identity();
        Eigen::Matrix3d m;
        int kind = c % 6;
        if (kind == 0) {
            Eigen::Matrix3d r = (Eigen::AngleAxisd(rd() * 6.3, Eigen::Vector3d::UnitZ()) *
                                 Eigen::AngleAxisd(rd() * 6.3, Eigen::Vector3d::UnitY()) *
                                 Eigen::AngleAxisd(rd() * 6.3, Eigen::Vector3d::UnitX())).toRotationMatrix();
            Eigen::Vector3d s(0.1 + rd() * 3, 0.1 + rd() * 3, 0.1 + rd() * 3);
            if (xs() % 3 == 0) s(xs() % 3) *= -1.;
            m = r * s.asDiagonal();
        } else if (kind == 1) {
            for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m(i, j) = (rd() - 0.5) * 20.;
        } else if (kind == 2) {
            for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m(i, j) = (rd() - 0.5) * 2.;
            m.col(2) = m.col(0) * (rd() - 0.5) + m.col(1) * (rd() - 0.5) + Eigen::Vector3d(rd(), rd(), rd()) * 1e-9;
        } else if (kind == 3) {
            for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m(i, j) = double(int64_t(xs() % 21) - 10);
        } else if (kind == 4) {
            for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m(i, j) = (rd() - 0.5) * 1e-3;
            m(xs() % 3, xs() % 3) += 5.;
            m(2, 0) = 7. * (rd() + 0.5);
        } else {
            m.setZero();
            int p[3] = {0, 1, 2};
            for (int i = 2; i > 0; --i) std::swap(p[i], p[xs() % (i + 1)]);
            for (int i = 0; i < 3; ++i) m(i, p[i]) = (rd() + 0.1) * (xs() % 2 ? 1. : -1.);
            for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m(i, j) += (rd() - 0.5) * 1e-2;
            if (c % 12 == 5) m.row(2) = m.row(1) * 3.;
        }
        t.linear() = m;
        t.translation() = Eigen::Vector3d((rd() - 0.5) * 100, (rd() - 0.5) * 100, (rd() - 0.5) * 100);
        Eigen::MatrixXd inv = t.matrix().block(0, 0, 3, 3).inverse();
        Matrix3f nm = static_cast<Matrix3f>(t.matrix().block(0, 0, 3, 3).inverse().transpose().cast<float>());
        std::printf("B");
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) std::printf(" %016" PRIx64, bd(m(i, j)));
        std::printf(" ->");
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) std::printf(" %016" PRIx64, bd(inv(i, j)));
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) std::printf(" %08x", bf(nm(i, j)));
        std::printf("\n");
    }
    return 0;
}
