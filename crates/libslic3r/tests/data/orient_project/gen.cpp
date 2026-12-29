// Vectors for tests/orient_project_native_parity.rs (R1043): Orient.cpp 373-403 AutoOrienter::project_vertices (the
// pin's translation unit compiled here with the engine's flags) on orienters of transformed cubes, cylinders and
// spheres, four random orientations each: the mesh (M), its convex hull as preprocess() made it (H), the orientation
// (O), then z_projected (P, row-major), z_max, z_median, z_mean (X, D, A) and z_max_hull (Y). Floats as %08x.
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x3C6EF372A54FF53AULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
using namespace Slic3r;
static void pits(const char *tag, const indexed_triangle_set &m)
{
    std::printf("%s %zu %zu", tag, m.vertices.size(), m.indices.size());
    for (auto &v : m.vertices) { pf(v.x()); pf(v.y()); pf(v.z()); }
    for (auto &f : m.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
    std::printf("\n");
}
static void pvec(const char *tag, const Eigen::VectorXf &v) { std::printf("%s %d", tag, int(v.size())); for (int i = 0; i < v.size(); ++i) pf(v(i)); std::printf("\n"); }
int main()
{
    for (int c = 0; c < 60; ++c) {
        indexed_triangle_set its;
        switch (xs() % 3) {
        case 0: its = its_make_cube(1. + rd() * 20., 1. + rd() * 20., 1. + rd() * 20.); break;
        case 1: its = its_make_cylinder(0.5 + rd() * 10., 1. + rd() * 20., (5. + rd() * 20.) * PI / 180.); break;
        default: its = its_make_sphere(0.5 + rd() * 10., (8. + rd() * 20.) * PI / 180.);
        }
        Transform3d t = Transform3d::Identity();
        t.pretranslate(Vec3d((rd() - 0.5) * 40., (rd() - 0.5) * 40., (rd() - 0.5) * 40.));
        t.rotate(Eigen::AngleAxisd(rd() * 6.283185307179586, Eigen::Vector3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized()));
        its_transform(its, t);
        TriangleMesh mesh(its);
        orientation::AutoOrienter ao(&mesh);
        pits("M", mesh.its);
        pits("H", ao.mesh_convex_hull.its);
        for (int k = 0; k < 4; ++k) {
            Vec3f o = Vec3f(float(rd() - 0.5), float(rd() - 0.5), float(rd() - 0.5)).normalized();
            ao.project_vertices(o);
            std::printf("O"); pf(o.x()); pf(o.y()); pf(o.z()); std::printf("\n");
            std::printf("P %d", int(ao.z_projected.rows()));
            for (int r = 0; r < ao.z_projected.rows(); ++r) for (int j = 0; j < 3; ++j) pf(ao.z_projected(r, j));
            std::printf("\n");
            pvec("X", ao.z_max); pvec("D", ao.z_median); pvec("A", ao.z_mean); pvec("Y", ao.z_max_hull);
        }
    }
    return 0;
}
