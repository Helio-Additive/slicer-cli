// Vectors for crates/libslic3r-rs/tests/orient_model_native_parity.rs (R1050): Orient.cpp 656-740, the pin's
// `orient(ModelObject*)`, `orient(ModelInstance*)` and `orient(OrientMeshs&, excludes, params)` (`_orient`, both the
// plain loop and the `params.parallel` arm with Euler angles and cooling directions), as slicer_cli links them
// (qhull 2020.2 "Qt" for the convex hull).
// Build: slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o (the round's build.sh recipe). Run: gen | gzip -9n > vectors.txt.gz
// Line: C <case> <mesh: nv xyz-bits... nf ijk...> <angle or -1> <instances: n, each offset / rotation / scale as
// double bits> = O <volume matrices> <instance matrices> <assemble matrices> | I <instance matrices> | M <OrientMesh
// results> (each matrix a Transform3d's 3x4 coefficients, row by row, as double bits).
#include "libslic3r/Orient.hpp"
#include "libslic3r/Model.hpp"
#include <tbb/global_control.h>
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x3C6EF372FE94F82BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(xs() >> 11) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pt(const Transform3d &t) { for (int r = 0; r < 3; ++r) for (int c = 0; c < 4; ++c) pd(t(r, c)); }
static void pv(const Vec3d &v) { pd(v.x()); pd(v.y()); pd(v.z()); }
static void pm3(const Matrix3d &m) { for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) pd(m(r, c)); }
struct Inst { Vec3d offset, rotation, scale; };
static void build(Model &model, const indexed_triangle_set &its, int angle, const std::vector<Inst> &insts)
{
    ModelObject *o = model.add_object();
    o->add_volume(TriangleMesh(its));
    if (angle >= 0) o->config.set_key_value("support_threshold_angle", new ConfigOptionInt(angle));
    for (const Inst &in : insts) {
        ModelInstance *i = o->add_instance();
        i->set_offset(in.offset);
        i->set_rotation(in.rotation);
        i->set_scaling_factor(in.scale);
    }
}
int main()
{
    tbb::global_control gc(tbb::global_control::max_allowed_parallelism, 1);
    for (int c = 0; c < 120; ++c) {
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
        // a tilted copy: rotate the vertices about a random axis
        if (c >= 12 && xs() % 2 == 0) {
            Transform3d t = Transform3d::Identity();
            t.rotate(Eigen::AngleAxisd(rd() * 2. * PI, Vec3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized()));
            its_transform(its, t);
        }
        int angle = (xs() % 2) ? int(10 + xs() % 70) : -1;
        int ni = 1 + int(xs() % 2);
        std::vector<Inst> insts;
        for (int k = 0; k < ni; ++k) {
            Inst in;
            in.offset = Vec3d(rd() * 200., rd() * 200., rd() * 5.);
            in.rotation = (xs() % 2) ? Vec3d(0., 0., rd() * 2. * PI) : Vec3d(rd() * PI, rd() * PI, rd() * PI);
            in.scale = (xs() % 3) ? Vec3d(1., 1., 1.) : Vec3d(0.5 + rd(), 0.5 + rd(), 0.5 + rd());
            insts.push_back(in);
        }
        bool parallel = xs() % 2;
        bool fan = xs() % 2;
        Vec3d cool = (xs() % 2) ? Vec3d(1., 0., 0.) : Vec3d(-1., 0., 0.);
        double overhang = 20. + rd() * 50.;

        std::printf("C %d %zu", c, its.vertices.size());
        for (auto &v : its.vertices) { pf(v.x()); pf(v.y()); pf(v.z()); }
        std::printf(" %zu", its.indices.size());
        for (auto &f : its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
        std::printf(" %d %d", angle, ni);
        for (const Inst &in : insts) { pv(in.offset); pv(in.rotation); pv(in.scale); }
        std::printf(" %d %d", int(parallel), int(fan)); pv(cool); pd(overhang);
        std::printf(" =");
        {   // orient(ModelObject*)
            Model model;
            build(model, its, angle, insts);
            ModelObject *o = model.objects.front();
            orientation::orient(o);
            std::printf(" O %zu", o->volumes.size());
            for (ModelVolume *v : o->volumes) pt(v->get_matrix());
            std::printf(" %zu", o->instances.size());
            for (ModelInstance *i : o->instances) { pt(i->get_matrix()); pt(i->get_assemble_transformation().get_matrix()); }
            pv(o->origin_translation);
        }
        {   // orient(ModelInstance*) on the first instance
            Model model;
            build(model, its, angle, insts);
            ModelObject *o = model.objects.front();
            orientation::orient(o->instances.front());
            std::printf(" I %zu", o->instances.size());
            for (ModelInstance *i : o->instances) pt(i->get_matrix());
        }
        {   // orient(OrientMeshs&, excludes, params)
            Model model;
            build(model, its, angle, insts);
            orientation::OrientMeshs meshes(1);
            orientation::OrientMesh &om = meshes.front();
            om.mesh = model.objects.front()->mesh();
            om.overhang_angle = overhang;
            om.has_cooling_fan = fan;
            om.cooling_direction = cool;
            om.name = "m";
            orientation::OrientParams params;
            params.parallel = parallel;
            params.progressind = [](unsigned, std::string) {};
            orientation::orient(meshes, {}, params);
            std::printf(" M");
            pv(om.orientation); pv(om.axis); pd(om.angle); pm3(om.rotation_matrix); pv(om.euler_angles);
            pv(om.orientation_vertical); pv(om.axis_vertical); pd(om.angle_vertical); pm3(om.rotation_matrix_vertical);
        }
        std::printf("\n");
    }
    return 0;
}
