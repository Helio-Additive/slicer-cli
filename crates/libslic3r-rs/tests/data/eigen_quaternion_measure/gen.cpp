// Generator of tests/data/eigen_quaternion_measure/vectors.txt.gz: Eigen 5.0.1 compiled with the engine's flags, as
// Measure.cpp 703-706 writes it: `auto qp = Eigen::Quaternion<double>::FromTwoVectors(normal, Vec3d::UnitZ());
// auto qp_inverse = qp.inverse(); const Vec3d e11_rot = qp * e11_proj;` and the inverse applied back, on random unit
// normals (axis-aligned and nearly opposite to UnitZ among them) and points.
// Lines: <normal 3> <p 3> | <qp x y z w> <inverse x y z w> <qp * p 3> <inverse * (qp * p) 3>, doubles %016llx.
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
typedef Eigen::Matrix<double, 3, 1, Eigen::DontAlign> Vec3d;
static uint64_t g = 0x0B5F27C4E9A1D386ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
__attribute__((noinline)) Eigen::Quaterniond ftv(const Vec3d &n) { return Eigen::Quaternion<double>::FromTwoVectors(n, Vec3d::UnitZ()); }
__attribute__((noinline)) Eigen::Quaterniond inv(const Eigen::Quaterniond &q) { return q.inverse(); }
__attribute__((noinline)) Vec3d rot(const Eigen::Quaterniond &q, const Vec3d &p) { return q * p; }
int main()
{
    for (int c = 0; c < 4000; ++c) {
        Vec3d n;
        int k = int(xs() % 6);
        if (k == 0) n = Vec3d(0, 0, (xs() & 1) ? 1.0 : -1.0);
        else if (k == 1) n = Vec3d(1e-9 * (rd() - 0.5), 1e-9 * (rd() - 0.5), -1.0);
        else if (k == 2) n = Vec3d((xs() & 1) ? 1.0 : -1.0, 0, 0);
        else n = Vec3d(rd() - 0.5, rd() - 0.5, rd() - 0.5);
        n.normalize();
        Vec3d p((rd() - 0.5) * 100, (rd() - 0.5) * 100, (rd() - 0.5) * 100);
        Eigen::Quaterniond q = ftv(n), qi = inv(q);
        Vec3d r = rot(q, p), b = rot(qi, r);
        pd(n.x()); pd(n.y()); pd(n.z()); pd(p.x()); pd(p.y()); pd(p.z());
        pd(q.x()); pd(q.y()); pd(q.z()); pd(q.w()); pd(qi.x()); pd(qi.y()); pd(qi.z()); pd(qi.w());
        pd(r.x()); pd(r.y()); pd(r.z()); pd(b.x()); pd(b.y()); pd(b.z());
        std::printf("\n");
    }
    return 0;
}
