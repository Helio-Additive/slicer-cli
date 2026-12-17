// Vectors for tests/sla_rotfinder_chull_native_parity.rs (R1051): SLA/Rotfinder.cpp (the pin's translation unit
// compiled here with the engine's flags; its functions are in an anonymous namespace):
//   Q  `Eigen::Quaternionf{}.FromTwoVectors(normal, DOWN)` (227 / 451), the float matrix of
//      `Transform3f::Identity() * q` and `from_transform3f` of it (190-194)
//   T  `to_transform3f(rot)` (181-188: two `Eigen::AngleAxisf` rotations of a Transform3f)
//   C  `get_chull_rotations(mesh, max_count)` (205-253) on TriangleMesh::convex_hull_3d() (qhull 2020.2 "Qt")
// Build: slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o (the round's build.sh recipe). Run: gen | grep '^[QTC] ' | gzip -9n > vectors.txt.gz
// Lines (floats %08x, doubles %016llx):
//   Q <normal x y z> = <q x y z w> | <the 4x4 float matrix, row major> | <rot x y>
//   T <rot x y> = <the 4x4 float matrix, row major>
//   C <max_count> <its: nv nf, vertices, faces> = <n> <rot x y>...
#include "libslic3r/SLA/Rotfinder.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0xBB67AE8584CAA73BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(xs() >> 11) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
using namespace Slic3r;
using namespace Slic3r::sla;
static void pm(const Transform3f &t) { for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) pf(t.matrix()(r, c)); }
static indexed_triangle_set shape(int k)
{
    switch (k) {
    case 0: return its_make_cube(1.0 + 40.0 * rd(), 1.0 + 40.0 * rd(), 1.0 + 40.0 * rd());
    case 1: return its_make_prism(float(1.0 + 30.0 * rd()), float(1.0 + 30.0 * rd()), float(1.0 + 30.0 * rd()));
    case 2: return its_make_cylinder(1.0 + 20.0 * rd(), 1.0 + 30.0 * rd(), 2.0 * PI / double(5 + xs() % 20));
    case 3: return its_make_cone(1.0 + 20.0 * rd(), 1.0 + 30.0 * rd(), 2.0 * PI / double(5 + xs() % 20));
    case 4: return its_make_pyramid(float(1.0 + 30.0 * rd()), float(1.0 + 30.0 * rd()));
    default: return its_make_sphere(1.0 + 20.0 * rd(), 2.0 * PI / double(6 + xs() % 10));
    }
}
static void turn(indexed_triangle_set &its)
{
    double a = 2.0 * PI * rd(), b = 2.0 * PI * rd(), c = 2.0 * PI * rd();
    Eigen::Matrix3f m = (Eigen::AngleAxisd(a, Vec3d::UnitZ()) * Eigen::AngleAxisd(b, Vec3d::UnitY()) * Eigen::AngleAxisd(c, Vec3d::UnitX())).toRotationMatrix().cast<float>();
    Vec3f o(float(200.0 * rd() - 100.0), float(200.0 * rd() - 100.0), float(50.0 * rd()));
    for (Vec3f &v : its.vertices) v = m * v + o;
}
int main()
{
    // Q: normals as Facestats makes them (normalized float cross products), the axes, straight up and nearly up
    for (int c = 0; c < 4000; ++c) {
        Vec3f n;
        switch (xs() % 8) {
        case 0: { int a = int(xs() % 3); n = Vec3f::Zero(); n(a) = (xs() % 2) ? 1.f : -1.f; break; }
        case 1: n = Vec3f(float((rd() - 0.5) * 1e-2), float((rd() - 0.5) * 1e-2), 1.f).normalized(); break; // nearly up
        case 2: n = Vec3f(float((rd() - 0.5) * 1e-5), float((rd() - 0.5) * 1e-5), 1.f).normalized(); break; // up within the precision
        case 3: n = Vec3f(float((rd() - 0.5) * 1e-3), float((rd() - 0.5) * 1e-3), -1.f).normalized(); break; // nearly down
        case 4: { double t = 2.0 * PI * rd(); n = Vec3f(float(std::cos(t)), float(std::sin(t)), 0.f); break; } // horizontal
        case 5: { int k = int(xs() % 8); double t = PI / 4.0 * k; n = Vec3f(float(std::cos(t)), 0.f, float(std::sin(t))).normalized(); break; }
        default: n = Vec3f(float(rd() - 0.5), float(rd() - 0.5), float(rd() - 0.5)).normalized(); break;
        }
        auto q = Eigen::Quaternionf{}.FromTwoVectors(n, DOWN);
        Transform3f t = Transform3f::Identity() * q;
        XYRotation rot = from_transform3f(t);
        std::printf("Q"); pf(n.x()); pf(n.y()); pf(n.z());
        std::printf(" ="); pf(q.x()); pf(q.y()); pf(q.z()); pf(q.w());
        std::printf(" |"); pm(t);
        std::printf(" |"); pd(rot[0]); pd(rot[1]);
        std::printf("\n");
    }
    // T
    for (int c = 0; c < 3000; ++c) {
        XYRotation rot;
        switch (xs() % 4) {
        case 0: rot = {PI / 2.0 * double(int(xs() % 9) - 4), PI / 2.0 * double(int(xs() % 9) - 4)}; break;
        case 1: rot = {0.0, (rd() - 0.5) * 2.0 * PI}; break;
        case 2: rot = {(rd() - 0.5) * 2.0 * PI, 0.0}; break;
        default: rot = {(rd() - 0.5) * 2.0 * PI, (rd() - 0.5) * 2.0 * PI}; break;
        }
        Transform3f t = to_transform3f(rot);
        std::printf("T"); pd(rot[0]); pd(rot[1]); std::printf(" ="); pm(t); std::printf("\n");
    }
    // C
    for (int c = 0; c < 300; ++c) {
        indexed_triangle_set its = shape(int(xs() % 6));
        int kind = int(xs() % 4);
        if (kind == 1) turn(its);
        if (kind == 2) { indexed_triangle_set b = shape(int(xs() % 6)); Vec3f o(float(40.0 * rd() - 20.0), float(40.0 * rd() - 20.0), float(20.0 * rd() - 10.0)); for (Vec3f &v : b.vertices) v += o; its_merge(its, b); }
        if (kind == 3) { turn(its); for (Vec3f &v : its.vertices) if (xs() % 4 == 0) v += Vec3f(float((rd() - 0.5) * 1e-4), float((rd() - 0.5) * 1e-4), float((rd() - 0.5) * 1e-4)); }
        size_t max_count = (xs() % 3 == 0) ? 0 : size_t(1 + xs() % 20);
        TriangleMesh mesh(its);
        std::vector<XYRotation> rots = get_chull_rotations(mesh, max_count);
        std::fflush(stdout);
        std::printf("C %zu %zu %zu", max_count, its.vertices.size(), its.indices.size());
        for (const Vec3f &v : its.vertices) { pf(v.x()); pf(v.y()); pf(v.z()); }
        for (const Vec3i &f : its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
        std::printf(" = %zu", rots.size());
        for (const XYRotation &r : rots) { pd(r[0]); pd(r[1]); }
        std::printf("\n");
    }
    return 0;
}
