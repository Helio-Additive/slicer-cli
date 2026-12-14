// Generator of tests/data/eigen_aligned_box/vectors.txt.gz: Eigen 5.0.1's AlignedBox as AABBTreeIndirect.hpp uses it
// (AlignedBox<float, 3> and AlignedBox<double, 3> of the mesh trees, AlignedBox<coord_t, 2> of BoundingBoxWrapper),
// compiled with the engine's flags: the box from (min, max), extend(point), extend(box), diagonal(), contains(point),
// contains(box), intersects(box) and squaredExteriorDistance(point) (AABBTreeIndirect.hpp 136-140, 566, 631-633,
// 725-729, 903-915, 935, 952), on random boxes and points with signed zeros, NaNs and shared coordinates among them.
// Lines: <tag> <min> <max> <p> <min2> <max2> | <extend(p) min max> <extend(box2) min max> <diagonal> <contains p>
//        <contains box2> <intersects box2> <squaredExteriorDistance p>.
#include "libslic3r/Point.hpp"
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x4F1BBCDCBFA53E0AULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pv(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pv(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pv(coord_t v) { std::printf(" %016" PRIx64, uint64_t(v)); }
template<class S> static S sv(S lo)
{
    switch (int(xs() % 12)) {
    case 0: return S(0.0);
    case 1: return S(-0.0);
    case 2: return S(std::nan(""));
    case 3: return lo;
    default: return S((rd() - 0.5) * 100.);
    }
}
template<class S, int N, class B> __attribute__((noinline)) void ext_p(B &b, const Eigen::Matrix<S, N, 1> &p) { b.extend(p); }
template<class S, int N, class B> __attribute__((noinline)) void ext_b(B &b, const B &c) { b.extend(c); }
template<class B, class V> __attribute__((noinline)) V diag(const B &b) { return b.diagonal(); }
template<class B, class V> __attribute__((noinline)) bool cont_p(const B &b, const V &p) { return b.contains(p); }
template<class B> __attribute__((noinline)) bool cont_b(const B &b, const B &c) { return b.contains(c); }
template<class B> __attribute__((noinline)) bool inter(const B &b, const B &c) { return b.intersects(c); }
template<class B, class V> __attribute__((noinline)) typename B::Scalar sqd(const B &b, const V &p) { return b.squaredExteriorDistance(p); }
template<class S, int N> static void run(const char *tag, bool ints)
{
    using V = Eigen::Matrix<S, N, 1>;
    using B = Eigen::AlignedBox<S, N>;
    V mn, mx, p, mn2, mx2;
    for (int k = 0; k < N; ++k) {
        if (ints) {
            auto r = [&]() { return S(int64_t(xs() % 2001) - 1000); };
            mn[k] = r(); mx[k] = mn[k] + S(xs() % 500); p[k] = (xs() % 4 == 0) ? mn[k] : r(); mn2[k] = r(); mx2[k] = mn2[k] + S(xs() % 500);
        } else {
            mn[k] = sv<S>(S(1)); mx[k] = (xs() % 5 == 0) ? mn[k] : S(double(mn[k]) + rd() * 50.); p[k] = sv<S>(mn[k]); mn2[k] = sv<S>(mx[k]); mx2[k] = S(double(mn2[k]) + rd() * 50.);
        }
    }
    B b(mn, mx), c(mn2, mx2);
    std::printf("%s", tag);
    for (const V *v : {&mn, &mx, &p, &mn2, &mx2}) for (int k = 0; k < N; ++k) pv((*v)[k]);
    B e1 = b; ext_p<S, N>(e1, p);
    B e2 = b; ext_b<S, N>(e2, c);
    for (int k = 0; k < N; ++k) pv(e1.min()[k]); for (int k = 0; k < N; ++k) pv(e1.max()[k]);
    for (int k = 0; k < N; ++k) pv(e2.min()[k]); for (int k = 0; k < N; ++k) pv(e2.max()[k]);
    V d = diag<B, V>(b); for (int k = 0; k < N; ++k) pv(d[k]);
    std::printf(" %d %d %d", int(cont_p(b, p)), int(cont_b(b, c)), int(inter(b, c)));
    pv(sqd(b, p));
    std::printf("\n");
}
int main()
{
    for (int c = 0; c < 4000; ++c) {
        run<float, 3>("F3", false);
        run<double, 3>("D3", false);
        run<coord_t, 2>("I2", true);
    }
    return 0;
}
