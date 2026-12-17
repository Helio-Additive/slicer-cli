// Eigen 5.0.1's dynamic float, double and integer objects (MatrixXf, VectorXf, MatrixXi, VectorXi, VectorXd) over the
// operations Orient.cpp runs on them: Zero, Ones, sum, minCoeff, maxCoeff, cwiseProduct, cwiseAbs, cwiseMin, row and
// VectorXi::LinSpaced, and MatrixXd's transpose and adjoint. Every row is a result's bits (or an FNV-1a hash of a result's coefficients' bits in storage
// order); the inputs come from the generator below, which the Rust test repeats.
//   c++ -std=c++17 -O3 -DNDEBUG $(pkg-config --cflags eigen3) gen.cpp -o gen && ./gen > vectors.txt
#include <Eigen/Core>
#include <cstdint>
#include <cstdio>
#include <cstring>
static uint64_t st;
static uint64_t next() { st = st * 6364136223846793005ULL + 1442695040888963407ULL; return st; }
static int32_t next_i() { return (int32_t) (next() >> 40) - (1 << 23); }
static float next_f()
{
    uint64_t s = next(), k = (s >> 33) % 7;
    if (k == 0) return -0.0f;
    if (k == 1) return 0.0f;
    return (float) ((int32_t) (s >> 40) - (1 << 23)) / 1024.0f;
}
static double next_d()
{
    uint64_t s = next(), k = (s >> 33) % 7;
    if (k == 0) return -0.0;
    if (k == 1) return 0.0;
    return (double) ((int32_t) (s >> 40) - (1 << 23)) / 1024.0;
}
static uint32_t bits(float v) { uint32_t b; std::memcpy(&b, &v, 4); return b; }
static uint64_t bits(double v) { uint64_t b; std::memcpy(&b, &v, 8); return b; }
struct Fnv {
    uint64_t h = 1469598103934665603ULL;
    void u32(uint32_t v) { for (int i = 0; i < 4; ++i) { h ^= (v >> (8 * i)) & 0xff; h *= 1099511628211ULL; } }
};
template<class M> static unsigned long long hash_f(const M &m)
{
    Fnv f;
    for (Eigen::Index i = 0; i < m.size(); ++i) f.u32(bits((float) m.data()[i]));
    return f.h;
}
template<class M> static unsigned long long hash_i(const M &m)
{
    Fnv f;
    for (Eigen::Index i = 0; i < m.size(); ++i) f.u32((uint32_t) m.data()[i]);
    return f.h;
}
template<class M> static unsigned long long hash_d(const M &m)
{
    Fnv f;
    for (Eigen::Index i = 0; i < m.size(); ++i) {
        uint64_t b = bits((double) m.data()[i]);
        f.u32((uint32_t) b);
        f.u32((uint32_t) (b >> 32));
    }
    return f.h;
}
int main()
{
    std::printf("eigen_version %d.%d.%d\n", EIGEN_MAJOR_VERSION, EIGEN_MINOR_VERSION, EIGEN_PATCH_VERSION);
    for (int n = 0; n <= 41; ++n) {
        st = 1000 + n;
        Eigen::VectorXf a(n), b(n);
        for (int i = 0; i < n; ++i) a(i) = next_f();
        for (int i = 0; i < n; ++i) b(i) = next_f();
        std::printf("VectorXf dims %d %ld %ld %ld\n", n, (long) a.rows(), (long) a.cols(), (long) a.size());
        std::printf("VectorXf sum %d %08x\n", n, bits(a.sum()));
        if (n > 0) {
            std::printf("VectorXf minCoeff %d %08x\n", n, bits(a.minCoeff()));
            std::printf("VectorXf maxCoeff %d %08x\n", n, bits(a.maxCoeff()));
        }
        Eigen::VectorXf r = Eigen::VectorXf::Zero(n);
        std::printf("VectorXf Zero %d %016llx\n", n, hash_f(r));
        r = Eigen::VectorXf::Ones(n);
        std::printf("VectorXf Ones %d %016llx\n", n, hash_f(r));
        r = a.cwiseProduct(b);
        std::printf("VectorXf cwiseProduct %d %016llx\n", n, hash_f(r));
        r = a.cwiseAbs();
        std::printf("VectorXf cwiseAbs %d %016llx\n", n, hash_f(r));
        r = a.cwiseMin(0);
        std::printf("VectorXf cwiseMin0 %d %016llx\n", n, hash_f(r));
        r = a.cwiseMin(-0.0f);
        std::printf("VectorXf cwiseMinNeg0 %d %016llx\n", n, hash_f(r));
        r = a.cwiseMin(1.5f);
        std::printf("VectorXf cwiseMin1.5 %d %016llx\n", n, hash_f(r));

        Eigen::MatrixXf m(n, 3);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < 3; ++j) m(i, j) = next_f();
        std::printf("MatrixXf dims %d %ld %ld %ld\n", n, (long) m.rows(), (long) m.cols(), (long) m.size());
        std::printf("MatrixXf sum %d %08x\n", n, bits(m.sum()));
        if (n > 0) {
            std::printf("MatrixXf minCoeff %d %08x\n", n, bits(m.minCoeff()));
            std::printf("MatrixXf maxCoeff %d %08x\n", n, bits(m.maxCoeff()));
        }
        {
            Fnv f;
            for (int i = 0; i < n; ++i) {
                Eigen::Vector3f row = m.row(i);
                for (int j = 0; j < 3; ++j) f.u32(bits(row(j)));
            }
            std::printf("MatrixXf row %d %016llx\n", n, (unsigned long long) f.h);
        }
        Eigen::MatrixXf mr = Eigen::MatrixXf::Zero(n, 3);
        std::printf("MatrixXf Zero %d %016llx\n", n, hash_f(mr));
        mr = Eigen::MatrixXf::Ones(n, 3);
        std::printf("MatrixXf Ones %d %016llx\n", n, hash_f(mr));
        mr = m.cwiseMin(0).cwiseAbs();
        std::printf("MatrixXf cwiseMin0Abs %d %016llx\n", n, hash_f(mr));

        Eigen::VectorXd d(n);
        for (int i = 0; i < n; ++i) d(i) = next_d();
        std::printf("VectorXd dims %d %ld %ld %ld\n", n, (long) d.rows(), (long) d.cols(), (long) d.size());
        std::printf("VectorXd sum %d %016llx\n", n, (unsigned long long) bits(d.sum()));
        if (n > 0) {
            std::printf("VectorXd minCoeff %d %016llx\n", n, (unsigned long long) bits(d.minCoeff()));
            std::printf("VectorXd maxCoeff %d %016llx\n", n, (unsigned long long) bits(d.maxCoeff()));
        }

        Eigen::VectorXi vi(n);
        for (int i = 0; i < n; ++i) vi(i) = next_i();
        std::printf("VectorXi dims %d %ld %ld %ld\n", n, (long) vi.rows(), (long) vi.cols(), (long) vi.size());
        std::printf("VectorXi sum %d %d\n", n, vi.sum());
        if (n > 0) {
            std::printf("VectorXi minCoeff %d %d\n", n, vi.minCoeff());
            std::printf("VectorXi maxCoeff %d %d\n", n, vi.maxCoeff());
        }
        Eigen::MatrixXi mi(n, 3);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < 3; ++j) mi(i, j) = next_i();
        std::printf("MatrixXi dims %d %ld %ld %ld\n", n, (long) mi.rows(), (long) mi.cols(), (long) mi.size());
        std::printf("MatrixXi sum %d %d\n", n, mi.sum());
        if (n > 0) {
            std::printf("MatrixXi minCoeff %d %d\n", n, mi.minCoeff());
            std::printf("MatrixXi maxCoeff %d %d\n", n, mi.maxCoeff());
        }
        Eigen::MatrixXi mz = Eigen::MatrixXi::Zero(n, 3);
        std::printf("MatrixXi Zero %d %016llx\n", n, hash_i(mz));
        const int ranges[4][2] = {{0, n - 1}, {0, 2 * n}, {5, 2}, {-3, 3}};
        for (const auto &lh : ranges) {
            // Orient.cpp 407: Eigen::VectorXi::LinSpaced(vec.size(), 0, vec.size() - 1)
            Eigen::VectorXi l = Eigen::VectorXi::LinSpaced(n, lh[0], lh[1]);
            std::printf("VectorXi LinSpaced %d %d %d %016llx\n", n, lh[0], lh[1], hash_i(l));
        }
    }
    // MatrixXd::transpose() and adjoint() evaluated into a plain object (ColorUtils.cpp 1190's `centered.adjoint()`)
    for (int n = 0; n <= 41; ++n) {
        st = 5000 + n;
        Eigen::MatrixXd c(n, 3);
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < 3; ++j) c(i, j) = next_d();
        Eigen::MatrixXd t = c.transpose(), a = c.adjoint();
        std::printf("MatrixXd transpose %d %ld:%ld:%016llx\n", n, (long) t.rows(), (long) t.cols(), hash_d(t));
        std::printf("MatrixXd adjoint %d %ld:%ld:%016llx\n", n, (long) a.rows(), (long) a.cols(), hash_d(a));
    }
    return 0;
}
