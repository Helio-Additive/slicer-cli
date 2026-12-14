// Generator of tests/data/eigen_cwise/vectors.txt.gz: Eigen 5.0.1's coefficient-wise operations on the pin's
// libslic3r types (Point.hpp: Vec2d, Vec3d, Vec2f, Vec3f, Vec2crd, Vec3crd, Matrix3d, all Eigen::DontAlign), compiled
// with the engine's flags (clang, arm64, -O3, -ffp-contract=on), as BoundingBox.cpp 77-78 / 103-104 / 141-142 /
// 165-166 and BoundingBox.hpp 97-98 / 126-127 (cwiseMin, cwiseMax), Point.hpp 268-294 and Geometry.cpp 531 / 765
// (cwiseAbs), Geometry.cpp 312 / 541 / 668 (cwiseProduct) and Geometry.cpp 384 (cwiseQuotient) write them, on values
// drawn from +0, -0, a quiet NaN of either sign, +-1, +-inf, equal pairs and random ones; plus the pin's own
// BoundingBoxf / BoundingBoxf3 / BoundingBox merge of two points.
// Lines: <tag> <inputs> <outputs>, doubles %016llx, floats %08x, coord_t %016llx.
#include "libslic3r/Point.hpp"
#include "libslic3r/BoundingBox.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pi(coord_t v) { std::printf(" %016" PRIx64, uint64_t(v)); }
static double sd(double prev)
{
    switch (int(xs() % 10)) {
    case 0: return 0.0;
    case 1: return -0.0;
    case 2: return std::nan("");
    case 3: return -std::nan("");
    case 4: return (xs() & 1) ? 1.0 : -1.0;
    case 5: return (xs() & 1) ? INFINITY : -INFINITY;
    case 6: return prev;
    default: return (rd() - 0.5) * 200.;
    }
}
static coord_t si()
{
    switch (int(xs() % 6)) {
    case 0: return 0;
    case 1: return INT64_MIN;
    case 2: return INT64_MAX;
    default: return coord_t(int64_t(xs() % 2000001) - 1000000);
    }
}
template<class V> __attribute__((noinline)) V cmin(const V &a, const V &b) { return a.cwiseMin(b); }
template<class V> __attribute__((noinline)) V cmax(const V &a, const V &b) { return a.cwiseMax(b); }
template<class V> __attribute__((noinline)) V cabs(const V &a) { return a.cwiseAbs(); }
template<class V> __attribute__((noinline)) V cprod(const V &a, const V &b) { return a.cwiseProduct(b); }
template<class V> __attribute__((noinline)) V cquot(const V &a, const V &b) { return a.cwiseQuotient(b); }
template<class V> static void rv(V &v) { double p = 0.; for (int k = 0; k < v.size(); ++k) { p = sd(p); v[k] = typename V::Scalar(p); } }
template<class V> static void pair(V &a, V &b) { rv(a); rv(b); for (int k = 0; k < a.size(); ++k) if (xs() % 5 == 0) b[k] = a[k]; }
static void out(const Vec2d &v) { pd(v.x()); pd(v.y()); }
static void out(const Vec3d &v) { pd(v.x()); pd(v.y()); pd(v.z()); }
static void out(const Vec2f &v) { pf(v.x()); pf(v.y()); }
static void out(const Vec3f &v) { pf(v.x()); pf(v.y()); pf(v.z()); }
static void out(const Vec2crd &v) { pi(v.x()); pi(v.y()); }
static void out(const Vec3crd &v) { pi(v.x()); pi(v.y()); pi(v.z()); }
static void out(const Matrix3d &m) { for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) pd(m(r, c)); }
int main()
{
    for (int c = 0; c < 3000; ++c) {
        { Vec2d a, b; pair(a, b); std::printf("D2"); out(a); out(b); out(cmin(a, b)); out(cmax(a, b)); out(cabs(a)); out(cprod(a, b)); out(cquot(a, b)); std::printf("\n"); }
        { Vec3d a, b; pair(a, b); std::printf("D3"); out(a); out(b); out(cmin(a, b)); out(cmax(a, b)); out(cabs(a)); out(cprod(a, b)); out(cquot(a, b)); std::printf("\n"); }
        { Vec2f a, b; pair(a, b); std::printf("F2"); out(a); out(b); out(cmin(a, b)); out(cmax(a, b)); out(cabs(a)); out(cprod(a, b)); out(cquot(a, b)); std::printf("\n"); }
        { Vec3f a, b; pair(a, b); std::printf("F3"); out(a); out(b); out(cmin(a, b)); out(cmax(a, b)); out(cabs(a)); out(cprod(a, b)); out(cquot(a, b)); std::printf("\n"); }
        { Vec2crd a(si(), si()), b(si(), si()); if (xs() % 4 == 0) b.x() = a.x(); std::printf("I2"); out(a); out(b); out(cmin(a, b)); out(cmax(a, b)); out(cabs(a)); std::printf("\n"); }
        { Vec3crd a(si(), si(), si()), b(si(), si(), si()); std::printf("I3"); out(a); out(b); out(cmin(a, b)); out(cmax(a, b)); out(cabs(a)); std::printf("\n"); }
        { Matrix3d a, b; for (int k = 0; k < 9; ++k) { a(k / 3, k % 3) = sd(0.5); b(k / 3, k % 3) = sd(0.25); } std::printf("M3"); out(a); out(b); out(cquot(a, b)); std::printf("\n"); }
        {   // the pin's merges: BoundingBoxf(a).merge(b), BoundingBoxf3(a).merge(b), BoundingBox(a).merge(b)
            Vec2d a, b; pair(a, b);
            BoundingBoxf bb; bb.merge(a); bb.merge(b);
            Vec3d a3, b3; pair(a3, b3);
            BoundingBoxf3 bb3; bb3.merge(a3); bb3.merge(b3);
            Point p(si(), si()), q(si(), si());
            BoundingBox bi; bi.merge(p); bi.merge(q);
            std::printf("BB"); out(a); out(b); out(bb.min); out(bb.max); out(a3); out(b3); out(bb3.min); out(bb3.max);
            out(Vec2crd(p)); out(Vec2crd(q)); out(Vec2crd(bi.min)); out(Vec2crd(bi.max)); std::printf("\n");
        }
    }
    return 0;
}
