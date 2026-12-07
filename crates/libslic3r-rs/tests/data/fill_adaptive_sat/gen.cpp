// Vectors for tests/fill_adaptive_sat_native_parity.rs (R1040).
// T lines: random triangles against random boxes through the engine's own compiled
// Slic3r::FillAdaptive::triangle_AABB_intersects<Vec3d> (FillAdaptive.cpp 41-160, exported by libslic3r_core),
// and FillAdaptive.cpp 1451-1456 is_overhang_triangle (static inline there, its two lines here verbatim).
// P lines: the two scalar forms of FillAdaptive.cpp 88-157, `t.y() * ac.z() - t.z() * ac.y()` and
// `h.y() * at.z() + h.z() * at.y()`, compiled with the engine's flags (clang contracts both into one fma).
#include "libslic3r/Point.hpp"
#include "libslic3r/BoundingBox.hpp"
#include <Eigen/Dense>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
namespace Slic3r { namespace FillAdaptive {
template<typename Vector> bool triangle_AABB_intersects(const Vector &a, const Vector &b, const Vector &c, const BoundingBoxBase<Vector> &aabb);
extern template bool triangle_AABB_intersects<Vec3d>(const Vec3d &, const Vec3d &, const Vec3d &, const BoundingBoxBase<Vec3d> &);
} }
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static double val() { double m = std::pow(10., int(xs() % 9) - 3); return (rd() - 0.5) * 2. * m; }
__attribute__((noinline)) static double d_expr(const Vec3d &t, const Vec3d &ac) { return t.y() * ac.z() - t.z() * ac.y(); }
__attribute__((noinline)) static double r_expr(const Vec3d &h, const Vec3d &at) { return h.y() * at.z() + h.z() * at.y(); }
__attribute__((noinline)) static bool is_overhang_triangle(const Vec3d &a, const Vec3d &b, const Vec3d &c, const Vec3d &up)
{
    // Calculate triangle normal.
    auto n = (b - a).cross(c - b);
    return n.dot(up) > 0.707 * n.norm();
}
int main()
{
    for (int i = 0; i < 5000; ++i) {
        double p = val(), q = val(), u = val(), v = val();
        if (i % 2) { u = p * (1. + (rd() - 0.5) * 1e-9); v = q * (1. + (rd() - 0.5) * 1e-9); }
        double d = d_expr(Vec3d(0., p, u), Vec3d(0., v, q));
        double r = r_expr(Vec3d(0., p, u), Vec3d(0., v, q));
        std::printf("P"); pd(p); pd(q); pd(u); pd(v); pd(d); pd(r); std::printf("\n");
    }
    for (int i = 0; i < 6000; ++i) {
        double s = std::pow(10., int(xs() % 4) - 1);
        Vec3d c0(val(), val(), val()), hs(s * (0.1 + rd()), s * (0.1 + rd()), s * (0.1 + rd()));
        Vec3d mn = c0 - hs, mx = c0 + hs;
        Vec3d v[3];
        double spread = (i % 3 == 0) ? 3. : (i % 3 == 1) ? 6. : 12.;
        for (int k = 0; k < 3; ++k)
            v[k] = c0 + Vec3d((rd() - 0.5) * spread * hs.x(), (rd() - 0.5) * spread * hs.y(), (rd() - 0.5) * spread * hs.z());
        Vec3d up(rd() - 0.5, rd() - 0.5, rd() - 0.5);
        up /= std::sqrt(up.x() * up.x() + up.y() * up.y() + up.z() * up.z());
        BoundingBoxBase<Vec3d> bb(mn, mx);
        bool hit = FillAdaptive::triangle_AABB_intersects<Vec3d>(v[0], v[1], v[2], bb);
        bool oh = is_overhang_triangle(v[0], v[1], v[2], up);
        std::printf("T");
        for (int k = 0; k < 3; ++k) { pd(v[k].x()); pd(v[k].y()); pd(v[k].z()); }
        pd(mn.x()); pd(mn.y()); pd(mn.z()); pd(mx.x()); pd(mx.y()); pd(mx.z()); pd(up.x()); pd(up.y()); pd(up.z());
        std::printf(" %d %d\n", int(hit), int(oh));
    }
    return 0;
}
