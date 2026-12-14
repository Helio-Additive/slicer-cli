// Generator of tests/data/eigen_hyperplane/vectors.txt.gz: Eigen 5.0.1's Hyperplane<double, 3 / 2> and
// ParametrizedLine<double, 3> compiled with the engine's flags, as Measure.cpp 694-953 uses them: a plane from a unit
// normal and a point, its signedDistance / absDistance / projection of a point; a line Through two points (and from
// an origin and direction), its projection / distance / intersectionPoint with the plane; two 2-d lines Through two
// points each and their intersection (nearly parallel ones among them).
// Lines: P <n 3> <e 3> <p 3> <a 3> <b 3> | <offset> <signed> <abs> <projection 3> <line dir 3> <line proj 3>
//          <line dist> <intersection param> <intersection point 3> <pointAt(0.37) 3>
//        L <p0 2> <p1 2> <q0 2> <q1 2> | <normal 2> <offset> <normal 2> <offset> <intersection 2>
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
typedef Eigen::Matrix<double, 3, 1, Eigen::DontAlign> Vec3d;
typedef Eigen::Matrix<double, 2, 1, Eigen::DontAlign> Vec2d;
static uint64_t g = 0x6C1E9B3F2A7D5048ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static double rv() { int k = int(xs() % 10); if (k == 0) return 0.0; if (k == 1) return -0.0; return (rd() - 0.5) * 50.; }
__attribute__((noinline)) Eigen::Hyperplane<double, 3> mkplane(const Vec3d &n, const Vec3d &e) { return Eigen::Hyperplane<double, 3>(n, e); }
__attribute__((noinline)) double sd(const Eigen::Hyperplane<double, 3> &h, const Vec3d &p) { return h.signedDistance(p); }
__attribute__((noinline)) double ad(const Eigen::Hyperplane<double, 3> &h, const Vec3d &p) { return h.absDistance(p); }
__attribute__((noinline)) Vec3d pr(const Eigen::Hyperplane<double, 3> &h, const Vec3d &p) { return h.projection(p); }
__attribute__((noinline)) Eigen::ParametrizedLine<double, 3> through(const Vec3d &a, const Vec3d &b) { return Eigen::ParametrizedLine<double, 3>::Through(a, b); }
__attribute__((noinline)) Vec3d lproj(const Eigen::ParametrizedLine<double, 3> &l, const Vec3d &p) { return l.projection(p); }
__attribute__((noinline)) double ldist(const Eigen::ParametrizedLine<double, 3> &l, const Vec3d &p) { return l.distance(p); }
__attribute__((noinline)) double lpar(const Eigen::ParametrizedLine<double, 3> &l, const Eigen::Hyperplane<double, 3> &h) { return l.intersectionParameter(h); }
__attribute__((noinline)) Vec3d lpt(const Eigen::ParametrizedLine<double, 3> &l, const Eigen::Hyperplane<double, 3> &h) { return l.intersectionPoint(h); }
__attribute__((noinline)) Vec3d lat(const Eigen::ParametrizedLine<double, 3> &l, double t) { return l.pointAt(t); }
__attribute__((noinline)) Eigen::Hyperplane<double, 2> through2(const Vec2d &a, const Vec2d &b) { return Eigen::Hyperplane<double, 2>::Through(a, b); }
__attribute__((noinline)) Vec2d inter2(const Eigen::Hyperplane<double, 2> &a, const Eigen::Hyperplane<double, 2> &b) { return a.intersection(b); }
int main()
{
    for (int c = 0; c < 4000; ++c) {
        Vec3d n(rv(), rv(), rv());
        if (n.squaredNorm() == 0) n = Vec3d(0, 0, 1);
        n.normalize();
        Vec3d e(rv(), rv(), rv()), p(rv(), rv(), rv()), a(rv(), rv(), rv()), b(rv(), rv(), rv());
        if (xs() % 5 == 0) b = a + Vec3d(rv(), 0, 0);
        Eigen::Hyperplane<double, 3> h = mkplane(n, e);
        Eigen::ParametrizedLine<double, 3> l = through(a, b);
        std::printf("P");
        for (const Vec3d *v : {&n, &e, &p, &a, &b}) { pd(v->x()); pd(v->y()); pd(v->z()); }
        pd(h.offset()); pd(sd(h, p)); pd(ad(h, p));
        Vec3d q = pr(h, p); pd(q.x()); pd(q.y()); pd(q.z());
        pd(l.direction().x()); pd(l.direction().y()); pd(l.direction().z());
        Vec3d lp = lproj(l, p); pd(lp.x()); pd(lp.y()); pd(lp.z());
        pd(ldist(l, p)); pd(lpar(l, h));
        Vec3d ip = lpt(l, h); pd(ip.x()); pd(ip.y()); pd(ip.z());
        Vec3d at = lat(l, 0.37); pd(at.x()); pd(at.y()); pd(at.z());
        std::printf("\n");
        Vec2d p0(rv(), rv()), p1(rv(), rv()), q0(rv(), rv()), q1(rv(), rv());
        if (xs() % 4 == 0) { q0 = p0 + Vec2d(0.0, 1e-3 * rd()); q1 = q0 + (p1 - p0) * (1.0 + 1e-14 * rd()); }
        Eigen::Hyperplane<double, 2> h1 = through2(p0, p1), h2 = through2(q0, q1);
        Vec2d x = inter2(h1, h2);
        std::printf("L");
        for (const Vec2d *v : {&p0, &p1, &q0, &q1}) { pd(v->x()); pd(v->y()); }
        pd(h1.normal().x()); pd(h1.normal().y()); pd(h1.offset()); pd(h2.normal().x()); pd(h2.normal().y()); pd(h2.offset()); pd(x.x()); pd(x.y());
        std::printf("\n");
    }
    return 0;
}
