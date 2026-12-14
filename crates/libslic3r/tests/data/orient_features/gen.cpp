// Vectors for tests/orient_features_native_parity.rs (R1043): Orient.cpp 428-517 AutoOrienter::get_features after
// project_vertices (the pin's translation unit compiled here with the engine's flags) on orienters of transformed
// meshes, four orientations each, both arms of min_volume, with and without has_cooling_fan. Per mesh: the
// preprocess() state the function reads (G: normals row-major, areas, is_apperance, areas_hull; the bounding box's
// area and radius and the volume), per orientation: O (orientation, min_volume, has_cooling_fan, FIRST_LAY_H, ASCENT,
// APPERANCE_FACE_SUPP, LAF_MAX, LAF_MIN), Z (z_projected, z_max, z_mean, z_max_hull as project_vertices left them),
// C (the costs) and W (areas_cooling). Floats as %08x, doubles as %016llx.
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x1F83D9AB5BE0CD19ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pv(const Eigen::VectorXf &v) { std::printf(" %d", int(v.size())); for (int i = 0; i < v.size(); ++i) pf(v(i)); }
using namespace Slic3r;
int main()
{
    for (int c = 0; c < 50; ++c) {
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
        float volume = mesh.stats().volume > 0 ? mesh.stats().volume : its_volume(mesh.its);
        std::printf("G %d", int(ao.normals.rows()));
        for (int r = 0; r < ao.normals.rows(); ++r) for (int k = 0; k < 3; ++k) pf(ao.normals(r, k));
        pv(ao.areas); pv(ao.is_apperance); pv(ao.areas_hull);
        pd(mesh.bounding_box().area()); pd(mesh.bounding_box().radius()); pf(volume);
        std::printf("\n");
        for (int k = 0; k < 4; ++k) {
            Vec3f o = Vec3f(float(rd() - 0.5), float(rd() - 0.5), float(rd() - 0.5)).normalized();
            if (k == 0) o = Vec3f(0.f, 0.f, -1.f);
            bool min_volume = (k % 2) == 0;
            ao.has_cooling_fan = (xs() & 1) != 0;
            ao.project_vertices(o);
            orientation::CostItems costs = ao.get_features(o, min_volume);
            auto &p = ao.params;
            std::printf("O"); pf(o.x()); pf(o.y()); pf(o.z());
            std::printf(" %d %d", int(min_volume), int(ao.has_cooling_fan));
            pf(p.FIRST_LAY_H); pf(p.ASCENT); pf(p.APPERANCE_FACE_SUPP); pf(p.LAF_MAX); pf(p.LAF_MIN);
            std::printf("\nZ %d", int(ao.z_projected.rows()));
            for (int r = 0; r < ao.z_projected.rows(); ++r) for (int j = 0; j < 3; ++j) pf(ao.z_projected(r, j));
            pv(ao.z_max); pv(ao.z_mean); pv(ao.z_max_hull);
            std::printf("\nC");
            for (float v : { costs.overhang, costs.bottom, costs.bottom_hull, costs.contour, costs.area_laf, costs.area_projected, costs.volume, costs.area_total, costs.radius }) pf(v);
            std::printf("\nW"); pv(costs.areas_cooling); std::printf("\n");
        }
    }
    return 0;
}
