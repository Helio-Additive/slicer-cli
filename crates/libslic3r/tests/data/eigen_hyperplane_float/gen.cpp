// Generator of tests/data/eigen_hyperplane_float/vectors.txt.gz (R1051): Eigen 5.0.1's Hyperplane<float, 3>,
// ParametrizedLine<float, 3> and Quaternionf compiled with the engine's flags, as SLA/Hollowing.cpp 154-262 uses
// them (DrainHole::to_mesh / is_inside / get_intersections): a plane from a unit normal and a point, its
// signedDistance and projection of a point; a line from an origin and a unit direction, its squaredDistance,
// projection, pointAt, intersectionParameter and intersectionPoint with the plane; the quaternion
// setFromTwoVectors(UnitZ, normal) and `q * p + pos`.
// Build: slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o (the round's build.sh recipe). Run: gen | gzip -9n > vectors.txt.gz
// Line: P <n 3> <e 3> <p 3> <o 3> <d 3> <t> | <offset> <signed> <projection 3> <sqdist> <line proj 3> <pointAt(t) 3>
//         <intersection param> <intersection point 3> <q x y z w> <q * p + e 3>     (floats as %08x)
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
typedef Eigen::Matrix<float, 3, 1, Eigen::DontAlign> Vec3f;
typedef Eigen::Hyperplane<float, 3> Plane;
typedef Eigen::ParametrizedLine<float, 3> Line;
static uint64_t g = 0xA54FF53A5F1D36F1ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void p3(const Vec3f &v) { pf(v.x()); pf(v.y()); pf(v.z()); }
static float rv() { int k = int(xs() % 10); if (k == 0) return 0.f; if (k == 1) return -0.f; if (k == 2) return float(int(xs() % 9) - 4); return float((rd() - 0.5) * 50.); }
__attribute__((noinline)) Plane mkplane(const Vec3f &n, const Vec3f &e) { return Plane(n, e); }
__attribute__((noinline)) float sd(const Plane &h, const Vec3f &p) { return h.signedDistance(p); }
__attribute__((noinline)) Vec3f pr(const Plane &h, const Vec3f &p) { return h.projection(p); }
__attribute__((noinline)) Line mkline(const Vec3f &o, const Vec3f &d) { return Line(o, d); }
__attribute__((noinline)) float lsq(const Line &l, const Vec3f &p) { return l.squaredDistance(p); }
__attribute__((noinline)) Vec3f lproj(const Line &l, const Vec3f &p) { return l.projection(p); }
__attribute__((noinline)) Vec3f lat(const Line &l, float t) { return l.pointAt(t); }
__attribute__((noinline)) float lpar(const Line &l, const Plane &h) { return l.intersectionParameter(h); }
__attribute__((noinline)) Vec3f lpt(const Line &l, const Plane &h) { return l.intersectionPoint(h); }
__attribute__((noinline)) Eigen::Quaternionf mkq(const Vec3f &n) { Eigen::Quaternionf q; q.setFromTwoVectors(Vec3f{0.f, 0.f, 1.f}, n); return q; }
__attribute__((noinline)) Vec3f qmul(const Eigen::Quaternionf &q, const Vec3f &p, const Vec3f &pos) { return q * p + pos; }
int main()
{
    for (int c = 0; c < 6000; ++c) {
        Vec3f n(rv(), rv(), rv());
        if (n.squaredNorm() == 0) n = Vec3f(0, 0, 1);
        n.normalize();
        if (xs() % 12 == 0) n = Vec3f(0.f, 0.f, -1.f);                                             // straight down: the SVD branch
        if (xs() % 12 == 0) n = Vec3f(float((rd() - 0.5) * 1e-3), float((rd() - 0.5) * 1e-3), -1.f).normalized(); // nearly down
        Vec3f e(rv(), rv(), rv()), p(rv(), rv(), rv()), o(rv(), rv(), rv()), d(rv(), rv(), rv());
        if (d.squaredNorm() == 0) d = Vec3f(1, 0, 0);
        d.normalize();
        if (xs() % 6 == 0) d = n;                                // the axis of the hole
        if (xs() % 8 == 0) { e = Vec3f(float(int(xs() % 9) - 4), float(int(xs() % 9) - 4), float(int(xs() % 9) - 4)); p = e + Vec3f(float(int(xs() % 5) - 2), float(int(xs() % 5) - 2), 0.f); }
        float t = float((rd() - 0.5) * 20.);
        Plane h = mkplane(n, e);
        Line l = mkline(o, d);
        std::printf("P"); p3(n); p3(e); p3(p); p3(o); p3(d); pf(t);
        std::printf(" |");
        pf(h.offset()); pf(sd(h, p)); p3(pr(h, p));
        pf(lsq(l, p)); p3(lproj(l, p)); p3(lat(l, t));
        pf(lpar(l, h)); p3(lpt(l, h));
        Eigen::Quaternionf q = mkq(n);
        pf(q.x()); pf(q.y()); pf(q.z()); pf(q.w());
        p3(qmul(q, p, e));
        std::printf("\n");
    }
    return 0;
}
