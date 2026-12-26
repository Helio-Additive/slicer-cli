// Generator of tests/data/eigen_fixed_vectors/vectors.txt.gz: Eigen 5.0.1 compiled with the engine's flags, the fixed-size
// vector types as libslic3r writes them:
//   C  TriangleMesh.cpp 1022-1042 its_make_cylinder: `Eigen::Rotation2Df(angle_step * i) * Eigen::Vector2f(0, float(r))`
//      (i = 0 as 1038 writes it, `Eigen::Vector2f(0, r)` from a double);
//   S  TriangleMesh.cpp 1323-1329 / 1376 / 1391 its_make_snap: `Eigen::Vector2f(0, len)` and `Eigen::Rotation2Df(angle) * vec`;
//   D  SLA/SupportTreeMesher.cpp 41-45 / 56-61: `Eigen::Rotation2Dd(ring[i]) * Eigen::Vector2d(0, r)`,
//      r = sqrt(abs(rho * rho - z * z));
//   B  MeshDiagnostics.cpp 102-109: `Eigen::Vector3f bmin_f = vertices.front(), bmax_f = bmin_f`, cwiseMin / cwiseMax over
//      the vertices, then cast<double>().
// Lines: C <r> <angle_step> <i> | <2 floats>;  S <len> <angle> | <2 floats>;  D <rho> <z> <ring> | <2 doubles>;
//        B <n> <3n floats> | <3 + 3 doubles>.  Floats %08x, doubles %016llx.
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
static uint64_t g = 0x1F83D9ABFB41BD6BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
__attribute__((noinline)) Eigen::Vector2f cyl(double r, double angle_step, size_t i)
{
    if (i == 0) return Eigen::Rotation2Df(0.f) * Eigen::Vector2f(0, r);
    return Eigen::Rotation2Df(angle_step * i) * Eigen::Vector2f(0, float(r));
}
__attribute__((noinline)) Eigen::Vector2f snap(float len, float angle)
{
    const Eigen::Vector2f vec = Eigen::Vector2f(0, len);
    return Eigen::Rotation2Df(angle) * vec;
}
__attribute__((noinline)) Eigen::Vector2d sphere(double rho, double z, double ring)
{
    const double r = std::sqrt(std::abs(rho * rho - z * z));
    return Eigen::Rotation2Dd(ring) * Eigen::Vector2d(0, r);
}
__attribute__((noinline)) void bbox(const std::vector<Eigen::Vector3f> &vs, Eigen::Vector3d &bmin, Eigen::Vector3d &bmax)
{
    Eigen::Vector3f bmin_f = vs.front();
    Eigen::Vector3f bmax_f = bmin_f;
    for (const auto &v : vs) {
        bmin_f = bmin_f.cwiseMin(v);
        bmax_f = bmax_f.cwiseMax(v);
    }
    bmin = bmin_f.cast<double>();
    bmax = bmax_f.cast<double>();
}
int main()
{
    const double PI = 3.141592653589793238;
    for (int c = 0; c < 1000; ++c) {
        double r = xs() % 4 == 0 ? double(int(xs() % 50) + 1) : rd() * 100.;
        double fa = xs() % 2 ? 2. * PI / 360. : 0.01 + rd();
        size_t n_steps = (size_t)ceil(2. * PI / fa);
        double angle_step = 2. * PI / n_steps;
        size_t i = c % 10 == 0 ? 0 : size_t(xs() % n_steps);
        Eigen::Vector2f p = cyl(r, angle_step, i);
        std::printf("C"); pd(r); pd(angle_step); std::printf(" %zu", i); pf(p.x()); pf(p.y()); std::printf("\n");
    }
    for (int c = 0; c < 1000; ++c) {
        float len = float(rd() * 20.);
        float angle = float((rd() - 0.5) * 4.);
        Eigen::Vector2f p = snap(len, angle);
        std::printf("S"); pf(len); pf(angle); pf(p.x()); pf(p.y()); std::printf("\n");
    }
    for (int c = 0; c < 1000; ++c) {
        double rho = rd() * 10.;
        double z = (rd() - 0.5) * 2. * rho * 1.1;
        double ring = double(int(xs() % 64)) * (2. * PI / 64.);
        Eigen::Vector2d b = sphere(rho, z, ring);
        std::printf("D"); pd(rho); pd(z); pd(ring); pd(b.x()); pd(b.y()); std::printf("\n");
    }
    for (int c = 0; c < 1000; ++c) {
        int n = 1 + int(xs() % 40);
        std::vector<Eigen::Vector3f> vs(n);
        for (auto &v : vs)
            for (int k = 0; k < 3; ++k) {
                uint64_t t = xs() % 16;
                v[k] = t == 0 ? 0.f : t == 1 ? -0.f : float((rd() - 0.5) * 400.);
            }
        Eigen::Vector3d bmin, bmax;
        bbox(vs, bmin, bmax);
        std::printf("B %d", n);
        for (auto &v : vs) { pf(v.x()); pf(v.y()); pf(v.z()); }
        for (int k = 0; k < 3; ++k) pd(bmin[k]);
        for (int k = 0; k < 3; ++k) pd(bmax[k]);
        std::printf("\n");
    }
    return 0;
}
