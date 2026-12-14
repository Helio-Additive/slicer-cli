// Generator of tests/data/eigen_coeff_redux/vectors.txt.gz: Eigen 5.0.1's maxCoeff / minCoeff (Redux.h, without an
// index) and maxCoeff(&index) / minCoeff(&index) (Visitor.h) on the pin's Point.hpp types (Vec2d, Vec3d, Vec2f, Vec3f,
// Vec2crd, Vec3crd, Eigen::DontAlign) compiled with the engine's flags, as FillAdaptive.cpp 492 / 1305 / 1489,
// AABBTreeIndirect.hpp 140, MeshRaycast.cpp 33, MeshDiagnostics.cpp 118 and Measure.cpp 72 call them, on values
// drawn from +0, -0, quiet NaNs of either sign, +-1, +-inf, repeats and random ones.
// Lines: <tag> <n inputs> <max> <min> <max(&i) value> <i> <min(&i) value> <i>.
#include "libslic3r/Point.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xD1B54A32D192ED03ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pv(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pv(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pv(coord_t v) { std::printf(" %016" PRIx64, uint64_t(v)); }
static double sd(double prev)
{
    switch (int(xs() % 10)) {
    case 0: return 0.0;
    case 1: return -0.0;
    case 2: return std::nan("");
    case 3: return -std::nan("");
    case 4: return (xs() & 1) ? 1.0 : -1.0;
    case 5: return (xs() & 1) ? INFINITY : -INFINITY;
    case 6: case 7: return prev;
    default: return (rd() - 0.5) * 200.;
    }
}
template<class V> __attribute__((noinline)) typename V::Scalar mx(const V &a) { return a.maxCoeff(); }
template<class V> __attribute__((noinline)) typename V::Scalar mn(const V &a) { return a.minCoeff(); }
template<class V> __attribute__((noinline)) typename V::Scalar mxi(const V &a, int &i) { return a.maxCoeff(&i); }
template<class V> __attribute__((noinline)) typename V::Scalar mni(const V &a, int &i) { return a.minCoeff(&i); }
template<class V> static void run(const char *tag, bool ints)
{
    V a;
    double p = 0.;
    for (int k = 0; k < a.size(); ++k) {
        if (ints) { int r = int(xs() % 4); a[k] = r == 0 ? typename V::Scalar(0) : r == 1 ? a[k > 0 ? k - 1 : 0] : typename V::Scalar(int64_t(xs() % 2001) - 1000); }
        else { p = sd(p); a[k] = typename V::Scalar(p); }
    }
    std::printf("%s", tag);
    for (int k = 0; k < a.size(); ++k) pv(a[k]);
    pv(mx(a)); pv(mn(a));
    int i = -1, j = -1;
    typename V::Scalar vi = mxi(a, i), vj = mni(a, j);
    pv(vi); std::printf(" %d", i); pv(vj); std::printf(" %d\n", j);
}
int main()
{
    for (int c = 0; c < 3000; ++c) {
        run<Vec2d>("D2", false);
        run<Vec3d>("D3", false);
        run<Vec2f>("F2", false);
        run<Vec3f>("F3", false);
        run<Vec2crd>("I2", true);
        run<Vec3crd>("I3", true);
    }
    return 0;
}
