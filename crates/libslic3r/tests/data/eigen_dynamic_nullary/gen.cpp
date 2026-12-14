// Generator of tests/data/eigen_dynamic_nullary/vectors.txt.gz: Eigen 5.0.1 compiled with the engine's flags, the
// dynamic-size constructors Orient.cpp uses: `Eigen::VectorXf::Zero(n)` (193), `Eigen::MatrixXf::Zero(n, 3)` (195),
// `Eigen::VectorXf::Ones(n)` (431) and `Eigen::VectorXi::LinSpaced(size, low, high)` (407, `(vec.size(), 0,
// vec.size() - 1)`, and other ranges: shorter and longer than the size, descending, single step).
// Lines: Z <n> | <n float bits>;  M <rows> <cols> | <rows*cols float bits, column major>;  O <n> | <n float bits>;
//        L <size> <low> <high> | <size ints>.
#include <Eigen/Dense>
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x2D4F6A8C1E3B5079ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
__attribute__((noinline)) Eigen::VectorXi lin(int size, int low, int high) { return Eigen::VectorXi::LinSpaced(size, low, high); }
int main()
{
    for (int c = 0; c < 1000; ++c) {
        int n = int(xs() % 40);
        Eigen::VectorXf z = Eigen::VectorXf::Zero(n);
        std::printf("Z %d", n); for (int k = 0; k < n; ++k) pf(z[k]); std::printf("\n");
        Eigen::MatrixXf m = Eigen::MatrixXf::Zero(n, 3);
        std::printf("M %d 3", n); for (int k = 0; k < n * 3; ++k) pf(m.data()[k]); std::printf("\n");
        Eigen::VectorXf o = Eigen::VectorXf::Ones(n);
        std::printf("O %d", n); for (int k = 0; k < n; ++k) pf(o[k]); std::printf("\n");
        int size = 1 + int(xs() % 60), low, high;
        switch (int(xs() % 4)) {
        case 0: low = 0; high = size - 1; break;
        case 1: low = int(xs() % 100) - 50; high = low + int(xs() % 200) - 100; break;
        case 2: low = int(xs() % 10); high = low + int(xs() % 5); break;
        default: low = int(xs() % 1000); high = low - int(xs() % 30); break;
        }
        Eigen::VectorXi l = lin(size, low, high);
        std::printf("L %d %d %d", size, low, high); for (int k = 0; k < size; ++k) std::printf(" %d", l[k]); std::printf("\n");
    }
    return 0;
}
