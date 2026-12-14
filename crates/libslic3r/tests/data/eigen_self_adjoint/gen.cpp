// Vectors for tests/eigen_self_adjoint_native_parity.rs (R1043): Eigen 5.0.1 SelfAdjointEigenSolver<Matrix3d> (as
// Orient.cpp's add_principal_axes constructs it, computing eigenvectors) compiled with the engine's flags, on random
// covariance matrices of point sets, random symmetric matrices of mixed scales, diagonal ones, ones with repeated
// eigenvalues, a zero row / column and the zero matrix. A line: the nine entries (%016llx), `->`, info, the three
// eigenvalues and the nine entries of the eigenvector matrix (row-major).
#include <Eigen/Dense>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x5BE0CD19137E2179ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main()
{
    for (int c = 0; c < 6000; ++c) {
        Eigen::Matrix3d m;
        int kind = c % 6;
        if (kind == 0) {
            // covariance of random points, as add_principal_axes forms it
            Eigen::Vector3d mean = Eigen::Vector3d::Zero();
            Eigen::Matrix3d sm = Eigen::Matrix3d::Zero();
            int n = 3 + int(xs() % 40);
            double sx = 0.1 + rd() * 50., sy = 0.1 + rd() * 50., sz = 0.1 + rd() * 50.;
            for (int k = 0; k < n; ++k) {
                Eigen::Vector3d p((rd() - 0.5) * sx, (rd() - 0.5) * sy, (rd() - 0.5) * sz);
                mean += p;
                sm += p * p.transpose();
            }
            mean /= double(n);
            m = sm / double(n) - mean * mean.transpose();
        } else if (kind == 1 || kind == 2) {
            double s = std::pow(10., int(xs() % 9) - 4);
            for (int r = 0; r < 3; ++r) for (int k = 0; k <= r; ++k) m(r, k) = m(k, r) = (rd() - 0.5) * s;
        } else if (kind == 3) {
            m.setZero();
            for (int r = 0; r < 3; ++r) m(r, r) = (xs() % 3 == 0) ? 1.0 : (rd() - 0.5) * 10.;
        } else if (kind == 4) {
            // repeated eigenvalue: R diag(a, a, b) R^T
            Eigen::Matrix3d R = Eigen::AngleAxisd(rd() * 6.283185307179586, Eigen::Vector3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized()).toRotationMatrix();
            double a = (rd() - 0.5) * 4., b = (xs() & 1) ? a : (rd() - 0.5) * 4.;
            m = R * Eigen::Vector3d(a, a, b).asDiagonal() * R.transpose();
            m = (0.5 * (m + m.transpose())).eval();
        } else {
            for (int r = 0; r < 3; ++r) for (int k = 0; k <= r; ++k) m(r, k) = m(k, r) = (rd() - 0.5);
            int z = int(xs() % 4);
            if (z < 3) { for (int k = 0; k < 3; ++k) if (k != z) m(z, k) = m(k, z) = 0.; }
            else m.setZero();
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(m);
        std::printf("M");
        for (int r = 0; r < 3; ++r) for (int k = 0; k < 3; ++k) pd(m(r, k));
        std::printf(" -> %d", int(solver.info()));
        for (int k = 0; k < 3; ++k) pd(solver.eigenvalues()(k));
        for (int r = 0; r < 3; ++r) for (int k = 0; k < 3; ++k) pd(solver.eigenvectors()(r, k));
        std::printf("\n");
    }
    return 0;
}
