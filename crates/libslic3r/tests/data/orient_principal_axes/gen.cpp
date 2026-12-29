// Vectors for tests/orient_principal_axes_native_parity.rs (R1043): Orient.cpp 300-344
// AutoOrienter::add_principal_axes (the pin's translation unit compiled here with the engine's flags) on orienters of
// transformed cubes, long boxes, cylinders, spheres and pairs: the mesh (M V / F lines), the face normals preprocess()
// computed (N), and the candidates add_principal_axes appends to an emptied list (O). Floats as %08x.
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x6A09E667BB67AE85ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
using namespace Slic3r;
static indexed_triangle_set shape()
{
    indexed_triangle_set its;
    switch (xs() % 4) {
    case 0: its = its_make_cube(1. + rd() * 20., 1. + rd() * 20., 1. + rd() * 20.); break;
    case 1: its = its_make_cube(0.5 + rd(), 0.5 + rd(), 10. + rd() * 40.); break; // a rod
    case 2: its = its_make_cylinder(0.5 + rd() * 10., 1. + rd() * 20., (5. + rd() * 20.) * PI / 180.); break;
    default: its = its_make_sphere(0.5 + rd() * 10., (8. + rd() * 20.) * PI / 180.);
    }
    Transform3d t = Transform3d::Identity();
    t.pretranslate(Vec3d((rd() - 0.5) * 40., (rd() - 0.5) * 40., (rd() - 0.5) * 40.));
    if (xs() % 4) t.rotate(Eigen::AngleAxisd(rd() * 6.283185307179586, Eigen::Vector3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized()));
    its_transform(its, t);
    return its;
}
int main()
{
    for (int c = 0; c < 120; ++c) {
        indexed_triangle_set its = shape();
        if (c % 5 == 4) its_merge(its, shape());
        TriangleMesh mesh(its);
        orientation::AutoOrienter ao(&mesh);
        ao.orientations.clear();
        ao.add_principal_axes();
        const indexed_triangle_set &m = mesh.its;
        std::printf("M %zu %zu\n", m.vertices.size(), m.indices.size());
        for (auto &v : m.vertices) { std::printf("V"); pf(v.x()); pf(v.y()); pf(v.z()); std::printf("\n"); }
        for (auto &f : m.indices) std::printf("F %d %d %d\n", f(0), f(1), f(2));
        std::printf("N %zu", ao.face_normals.size());
        for (auto &n : ao.face_normals) { pf(n.x()); pf(n.y()); pf(n.z()); }
        std::printf("\nO %zu", ao.orientations.size());
        for (auto &o : ao.orientations) { pf(o.x()); pf(o.y()); pf(o.z()); }
        std::printf("\n");
    }
    return 0;
}
