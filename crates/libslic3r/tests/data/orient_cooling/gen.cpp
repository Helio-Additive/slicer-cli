// Vectors for tests/orient_cooling_native_parity.rs (R1044): Orient.cpp AutoOrienter::find_cooling_direction (607-645)
// and find_cooling_direction2 (540-605), and the free orient_for_cooling (742-835), with the pin's translation unit
// compiled here with the engine's flags. Per mesh: M (the mesh), then per case K (Euler angles, the machine's
// cooling direction, the number of faces the orienter's `areas` has, areas_in), T (the mesh copy those functions
// make: rotated, centred on the bed, its vertices), R (find_cooling_direction, find_cooling_direction2); then per fan
// direction C (fan_dir, the mesh after orient_for_cooling). Floats as %08x, doubles as %016llx.
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0xCBBB9D5D629A292AULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
using namespace Slic3r;
static void pits(const char *tag, const indexed_triangle_set &m, bool faces)
{
    std::printf("%s %zu %zu", tag, m.vertices.size(), faces ? m.indices.size() : size_t(0));
    for (auto &v : m.vertices) { pf(v.x()); pf(v.y()); pf(v.z()); }
    if (faces) for (auto &f : m.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
    std::printf("\n");
}
int main()
{
    for (int c = 0; c < 60; ++c) {
        indexed_triangle_set its;
        switch (xs() % 4) {
        case 0: its = its_make_cube(1. + rd() * 20., 1. + rd() * 20., 1. + rd() * 20.); break;
        case 1: its = its_make_cylinder(0.5 + rd() * 10., 1. + rd() * 20., (5. + rd() * 20.) * PI / 180.); break;
        case 2: its = its_make_cone(1. + rd() * 10., 1. + rd() * 20., (5. + rd() * 20.) * PI / 180.); break;
        default: its = its_make_sphere(0.5 + rd() * 10., (8. + rd() * 20.) * PI / 180.);
        }
        Transform3d t = Transform3d::Identity();
        t.pretranslate(Vec3d((rd() - 0.5) * 40., (rd() - 0.5) * 40., (rd() - 0.5) * 40.));
        t.rotate(Eigen::AngleAxisd(rd() * 6.283185307179586, Eigen::Vector3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized()));
        its_transform(its, t);
        orientation::OrientMesh om;
        om.mesh = TriangleMesh(its);
        pits("M", om.mesh.its, true);
        for (int k = 0; k < 3; ++k) {
            switch (xs() % 4) {
            case 0: om.cooling_direction = Vec3d(1, 0, 0); break;
            case 1: om.cooling_direction = Vec3d(-1, 0, 0); break;
            case 2: om.cooling_direction = Vec3d(0, 0, 0); break;
            default: { double a = rd() * 6.283185307179586; om.cooling_direction = Vec3d(std::cos(a), std::sin(a), 0); }
            }
            orientation::AutoOrienter ao(&om, orientation::OrientParams(), {}, {});
            Vec3d euler((rd() - 0.5) * 6.28, (rd() - 0.5) * 6.28, (rd() - 0.5) * 6.28);
            if (k == 0) euler = Vec3d::Zero();
            int nf = int(ao.areas.rows());
            Eigen::VectorXf areas_in(nf);
            for (int i = 0; i < nf; ++i) areas_in(i) = (xs() % 3 == 0) ? 0.f : float(rd() * 20. - 2.);
            std::printf("K"); pd(euler.x()); pd(euler.y()); pd(euler.z());
            pd(om.cooling_direction.x()); pd(om.cooling_direction.y()); pd(om.cooling_direction.z());
            std::printf(" %d", nf); for (int i = 0; i < nf; ++i) pf(areas_in(i)); std::printf("\n");
            // the mesh copy, as both functions make it
            TriangleMesh mesh_copy = TriangleMesh(om.mesh.its);
            mesh_copy.rotate_x(euler(0, 0));
            mesh_copy.rotate_y(euler(1, 0));
            mesh_copy.rotate_z(euler(2, 0));
            auto bounding_box = mesh_copy.bounding_box();
            Eigen::VectorXf translate_distance = bounding_box.min.array().cast<float>();
            Vec3d mesh_center = mesh_copy.center();
            mesh_copy.translate(-mesh_center(0), -mesh_center(1), -translate_distance(2));
            pits("T", mesh_copy.its, false);
            Vec3d r1 = ao.find_cooling_direction(euler, areas_in, om.mesh);
            Vec3d r2 = ao.find_cooling_direction2(euler, areas_in, om.mesh);
            std::printf("R"); pd(r1.x()); pd(r1.y()); pd(r1.z()); pd(r2.x()); pd(r2.y()); pd(r2.z()); std::printf("\n");
        }
        for (int fd = 0; fd < 4; ++fd) {
            TriangleMesh m2 = om.mesh;
            orientation::orient_for_cooling(m2, FanDirection(fd));
            std::printf("C %d", fd); pits("", m2.its, false);
        }
    }
    return 0;
}
