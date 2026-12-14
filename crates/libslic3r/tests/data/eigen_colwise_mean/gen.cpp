// Generator of tests/data/eigen_colwise_mean/vectors.txt.gz: Eigen 5.0.1 compiled with the engine's flags, as
// TextureToColor/ColorUtils.cpp 1171-1181 writes it: an n x 3 MatrixXd of colors / 255.0 and
// `Eigen::RowVector3d mean = data.colwise().mean();` and `Eigen::MatrixXd centered = data.rowwise() - mean;` (1181-1182),
// plus colwise().sum(), on colors and random values, n from 1 to 70.
// Lines: <n> <n*3 column major> | <sum 3> <mean 3> <centered n*3 column major>, doubles %016llx.
#include <Eigen/Dense>
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x48E2A6C0F1B3D597ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
__attribute__((noinline)) Eigen::RowVector3d mean(const Eigen::MatrixXd &d) { return d.colwise().mean(); }
__attribute__((noinline)) Eigen::MatrixXd center(const Eigen::MatrixXd &d, const Eigen::RowVector3d &m) { return d.rowwise() - m; }
__attribute__((noinline)) Eigen::RowVector3d sum(const Eigen::MatrixXd &d) { return d.colwise().sum(); }
int main()
{
    for (int c = 0; c < 3000; ++c) {
        int n = 1 + int(xs() % 70);
        Eigen::MatrixXd data(n, 3);
        bool colors = xs() % 2;
        for (int i = 0; i < n; ++i)
            for (int k = 0; k < 3; ++k) data(i, k) = colors ? double(int(xs() % 256)) / 255.0 : (rd() - 0.5) * 1000.;
        Eigen::RowVector3d s = sum(data), m = mean(data);
        std::printf("%d", n);
        for (int k = 0; k < n * 3; ++k) pd(data.data()[k]);
        pd(s[0]); pd(s[1]); pd(s[2]); pd(m[0]); pd(m[1]); pd(m[2]);
        Eigen::MatrixXd centered = center(data, m);
        for (int k = 0; k < n * 3; ++k) pd(centered.data()[k]);
        std::printf("\n");
    }
    return 0;
}
