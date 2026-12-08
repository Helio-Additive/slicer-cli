// Vectors for tests/orient_process_native_parity.rs (R1045): Orient.cpp AutoOrienter::process (116-187), a member of
// a class defined in the .cpp (the pin's translation unit is compiled here with the engine's flags), on 90 meshes
// (cubes, cylinders, spheres, cones, rotated and scaled copies, two-part meshes), each after the constructor's
// preprocess(). The crate has no port of qhull, so the line carries what preprocess() computed, the convex hull
// included, and the test runs the port's process() on it.
// One line per mesh: M nv <vertices> nf <indices> | H nv <vertices> nf <indices> | the preprocess members
// (face_normals, normals_quantize, areas, is_apperance, face_normals_hull, normals_hull_quantize, areas_hull) |
// bbox area and radius (%016llx), volume as get_features takes it | after process(): the orientations, areas_cooling
// and the returned Vec3d. Floats as %08x.
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0xBB67AE8584CAA73BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pits(const indexed_triangle_set &its)
{
    std::printf(" %zu", its.vertices.size());
    for (auto &v : its.vertices) { pf(v.x()); pf(v.y()); pf(v.z()); }
    std::printf(" %zu", its.indices.size());
    for (auto &f : its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
}
static void pvs(const std::vector<Slic3r::Vec3f> &vs) { std::printf(" %zu", vs.size()); for (auto &v : vs) { pf(v.x()); pf(v.y()); pf(v.z()); } }
static void pm(const Eigen::MatrixXf &m) { std::printf(" %d", int(m.rows())); for (int i = 0; i < m.rows(); ++i) { pf(m(i, 0)); pf(m(i, 1)); pf(m(i, 2)); } }
static void pvx(const Eigen::VectorXf &v) { std::printf(" %d", int(v.size())); for (int i = 0; i < v.size(); ++i) pf(v(i)); }
int main()
{
    using namespace Slic3r;
    for (int c = 0; c < 90; ++c) {
        indexed_triangle_set its;
        int kind = c % 6;
        if (kind == 0) its = its_make_cube(1. + rd() * 30., 1. + rd() * 30., 1. + rd() * 30.);
        else if (kind == 1) its = its_make_cylinder(1. + rd() * 10., 1. + rd() * 40., (5. + rd() * 25.) * PI / 180.);
        else if (kind == 2) its = its_make_sphere(1. + rd() * 15., (8. + rd() * 20.) * PI / 180.);
        else if (kind == 3) its = its_make_cone(1. + rd() * 10., 1. + rd() * 30., (5. + rd() * 25.) * PI / 180.);
        else if (kind == 4) {
            its = its_make_cube(2. + rd() * 10., 2. + rd() * 10., 2. + rd() * 10.);
            indexed_triangle_set b = its_make_cylinder(1. + rd() * 4., 1. + rd() * 20., 15. * PI / 180.);
            its_translate(b, Vec3f(float(rd() * 6.), float(rd() * 6.), float(2. + rd() * 8.)));
            its_merge(its, b);
        } else {
            its = its_make_cone(2. + rd() * 6., 2. + rd() * 20., 12. * PI / 180.);
            indexed_triangle_set b = its_make_sphere(1. + rd() * 5., 20. * PI / 180.);
            its_translate(b, Vec3f(0.f, 0.f, float(rd() * 10.)));
            its_merge(its, b);
        }
        TriangleMesh mesh(its);
        if (c >= 12) {
            int r = int(xs() % 3);
            if (r == 0) mesh.rotate(float((xs() % 4) * PI / 2.), Axis(int(xs() % 3)));
            else if (r == 1) mesh.rotate(float(rd() * 2. * PI), Vec3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized());
            if (xs() % 3 == 0) mesh.scale(Vec3f(float(0.5 + rd() * 2.), float(0.5 + rd() * 2.), float(0.5 + rd() * 2.)));
        }
        orientation::AutoOrienter ao(&mesh);
        std::printf("M"); pits(mesh.its);
        std::printf(" H"); pits(ao.mesh_convex_hull.its);
        pvs(ao.face_normals); pm(ao.normals_quantize); pvx(ao.areas); pvx(ao.is_apperance);
        pvs(ao.face_normals_hull); pm(ao.normals_hull_quantize); pvx(ao.areas_hull);
        float vol = mesh.stats().volume > 0 ? mesh.stats().volume : its_volume(mesh.its);
        pd(mesh.bounding_box().area()); pd(mesh.bounding_box().radius()); pf(vol);
        Vec3d best = ao.process();
        pvs(ao.orientations); pvx(ao.areas_cooling); pd(best.x()); pd(best.y()); pd(best.z());
        std::printf("\n");
    }
    return 0;
}
