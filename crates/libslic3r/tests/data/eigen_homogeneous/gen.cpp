// Vectors for tests/eigen_homogeneous_native_parity.rs (R1046): Eigen 5.0.1's `t * m.colwise().homogeneous()` as the
// pin's libslic3r calls it (Point.cpp 22 and 41: transform of Vec3f / Pointf3s; Polygon.cpp 402 Polygon::transform;
// Line.cpp 18 transform of a Linef3; BoundingBox.cpp 279 BoundingBoxf3::transformed), and Transform::prescale /
// pretranslate (TriangleMeshSlicer.cpp 1949 `t.prescale(Vec3d(s, s, 1.))` then cast<float>; Brim.cpp 830 /
// Print.hpp 422 `pretranslate`), compiled with the engine's flags, on 800 random affine transforms.
// Line: T n <12: 3x4 of the Transform3d> <n points (double)> = <Point.cpp double> | <Point.cpp float on the points
//   cast to float, with the transform cast to float> | <Polygon::transform of the points rounded to integers (x, y,
//   as Point)> | <Linef3 of the first two points> | <BoundingBoxf3 of the first two points: min, max> |
//   <prescale(s, s, 1) of the transform then cast<float> (12 floats)> | <pretranslate(v): v, then the 12 doubles>
#include "Point.hpp"
#include "Polygon.hpp"
#include "Line.hpp"
#include "BoundingBox.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x8C3F2D1E9A7B6C5DULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
int main()
{
    using namespace Slic3r;
    for (int c = 0; c < 800; ++c) {
        int n = 2 + int(xs() % 12);
        Transform3d t = Transform3d::Identity();
        double sc = (xs() % 3 == 0) ? 1e6 : 1.0;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 4; ++j) t.matrix()(i, j) = (rd() - 0.5) * 4. * (j == 3 ? 50. * sc : 1.);
        Pointf3s pts(n);
        double ps = (xs() % 3 == 0) ? 1e7 : 200.;
        for (auto &p : pts) p = Vec3d((rd() - 0.5) * ps, (rd() - 0.5) * ps, (xs() % 4 == 0) ? 0.0 : (rd() - 0.5) * ps);
        std::printf("T %d", n);
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 4; ++j) pd(t.matrix()(i, j));
        for (auto &p : pts) { pd(p.x()); pd(p.y()); pd(p.z()); }
        std::printf(" =");
        for (auto &p : transform(pts, t)) { pd(p.x()); pd(p.y()); pd(p.z()); }
        std::printf(" |");
        std::vector<Vec3f> fpts;
        for (auto &p : pts) fpts.push_back(p.cast<float>());
        Transform3f tf = t.cast<float>();
        for (auto &p : transform(fpts, tf)) { pf(p.x()); pf(p.y()); pf(p.z()); }
        std::printf(" |");
        Polygon poly;
        for (auto &p : pts) poly.points.emplace_back(coord_t(p.x() / 1e3), coord_t(p.y() / 1e3));
        for (auto &p : poly.points) std::printf(" %lld %lld", (long long)p.x(), (long long)p.y());
        std::printf(" ->");
        for (auto &p : poly.transform(t).points) std::printf(" %lld %lld", (long long)p.x(), (long long)p.y());
        std::printf(" |");
        Linef3 l = transform(Linef3(pts[0], pts[1]), t);
        pd(l.a.x()); pd(l.a.y()); pd(l.a.z()); pd(l.b.x()); pd(l.b.y()); pd(l.b.z());
        std::printf(" |");
        BoundingBoxf3 bb(pts[0].cwiseMin(pts[1]), pts[0].cwiseMax(pts[1]));
        BoundingBoxf3 tb = bb.transformed(t);
        pd(tb.min.x()); pd(tb.min.y()); pd(tb.min.z()); pd(tb.max.x()); pd(tb.max.y()); pd(tb.max.z());
        std::printf(" |");
        Transform3d t2 = t;
        static constexpr const double s = 1. / SCALING_FACTOR;
        t2.prescale(Vec3d(s, s, 1.));
        Transform3f t2f = t2.cast<float>();
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 4; ++j) pf(t2f.matrix()(i, j));
        std::printf(" |");
        Vec3d v((rd() - 0.5) * 300., (rd() - 0.5) * 300., (xs() % 2) ? 0.0 : (rd() - 0.5) * 300.);
        Transform3d t3 = t;
        t3 = t3.pretranslate(v);
        pd(v.x()); pd(v.y()); pd(v.z());
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 4; ++j) pd(t3.matrix()(i, j));
        std::printf("\n");
    }
    return 0;
}
