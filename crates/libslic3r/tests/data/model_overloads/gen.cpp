// Generator of the vectors of tests/model_overloads_native_parity.rs: the overloads of libslic3r's
// Model.hpp / Model.cpp at the pin (references/BambuStudio/src/libslic3r; the override layer has no
// copy of them) that the port carries under their C++ names as traits (model.rs, R1028).
//
// Build as tests/data/model/gen.cpp (its header gives the compile and link lines: the engine
// build's defines and include directories, the override layer before the pin, -std=c++17 -O3
// -DNDEBUG, the forced include of cgal_54_compat.hpp, libslic3r_core and its libraries), or with
// this repository's target/parity-tools/build.sh <gen.cpp> <binary>; then `./gen > vectors.txt`.
//
// It runs a fixed script on one model built in code (a box volume, instances with offsets,
// scales, rotations and mirrors) and prints one line per result. Line format: tokens separated by
// one space; a double is its 16 hexadecimal digits, an integer decimal, a boolean 0 / 1. The
// arithmetic of this file is compiled with `#pragma clang fp contract(off)`.

// ModelVolume::transform_this_mesh is protected (Model.hpp:1211): opened for this script only.
#define protected public
#include "libslic3r/Model.hpp"
#undef protected
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/BoundingBox.hpp"

#include <boost/log/core.hpp>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

using namespace Slic3r;

#pragma clang fp contract(off)

static std::string hD(double v)
{
    uint64_t u;
    std::memcpy(&u, &v, 8);
    char b[32];
    std::snprintf(b, sizeof(b), "%016llx", (unsigned long long) u);
    return b;
}
static std::string hI(long long v) { return std::to_string(v); }
static std::string hB(bool v) { return v ? "1" : "0"; }
static std::string V3(const Vec3d &v) { return hD(v.x()) + " " + hD(v.y()) + " " + hD(v.z()); }
static std::string BBX(const BoundingBoxf3 &b) { return hB(b.defined) + " " + V3(b.min) + " " + V3(b.max); }
static std::string hM(const Transform3d &t)
{
    std::string o;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c) o += (o.empty() ? "" : " ") + hD(t.matrix()(r, c));
    return o;
}
// FNV-1a over the float bits of the vertices and the indices
static std::string ITS(const indexed_triangle_set &its)
{
    uint64_t h = 1469598103934665603ULL;
    auto mix = [&h](uint32_t v) {
        for (int k = 0; k < 4; ++k) {
            h ^= (v >> (8 * k)) & 0xff;
            h *= 1099511628211ULL;
        }
    };
    for (const Vec3f &v : its.vertices)
        for (int k = 0; k < 3; ++k) {
            uint32_t u;
            float f = v(k);
            std::memcpy(&u, &f, 4);
            mix(u);
        }
    for (const Vec3i &f : its.indices)
        for (int k = 0; k < 3; ++k) mix(uint32_t(f(k)));
    char b[32];
    std::snprintf(b, sizeof(b), "%016llx", (unsigned long long) h);
    return hI(its.vertices.size()) + " " + hI(its.indices.size()) + " " + b;
}
static void out(const std::string &s) { std::printf("%s\n", s.c_str()); }

static indexed_triangle_set box_its(double sx, double sy, double sz, float ox, float oy, float oz)
{
    indexed_triangle_set its = its_make_cube(sx, sy, sz);
    for (Vec3f &v : its.vertices) v += Vec3f(ox, oy, oz);
    return its;
}

// A rotation about Z by `a` with a uniform scale and a translation (cos / sin of libm).
static Transform3d z_affine(double a, double sc, const Vec3d &tr)
{
    Transform3d t = Transform3d::Identity();
    double c = std::cos(a), s = std::sin(a);
    t.matrix()(0, 0) = c * sc;
    t.matrix()(0, 1) = -s * sc;
    t.matrix()(1, 0) = s * sc;
    t.matrix()(1, 1) = c * sc;
    t.matrix()(2, 2) = sc;
    t.matrix()(0, 3) = tr.x();
    t.matrix()(1, 3) = tr.y();
    t.matrix()(2, 3) = tr.z();
    return t;
}

int main()
{
    boost::log::core::get()->set_logging_enabled(false);
    Model m;
    ModelObject *ob = m.add_object();
    ModelVolume *v  = ob->add_volume(TriangleMesh(box_its(10, 20, 30, 0.f, 0.f, 0.f)), ModelVolumeType::MODEL_PART, true);
    ModelInstance *i0 = ob->add_instance();
    i0->set_offset(Vec3d(5, 6, 0));

    // Model.cpp:1614-1620, 1622-1630
    ModelInstance *i1 = ob->add_instance(*i0);
    out("add_instance_copy " + hI(ob->instances.size()) + " " + hM(i1->get_matrix()));
    ModelInstance *i2 = ob->add_instance(Vec3d(1, 2, 3), Vec3d(1.5, 2, 0.5), Vec3d(0.1, 0.2, 0.3), Vec3d(1, -1, 1));
    out("add_instance_with " + hI(ob->instances.size()) + " " + hM(i2->get_matrix()));

    // ModelObject::instance_bounding_box / instance_convex_hull_bounding_box of an instance (1789-1797, 1805-1814)
    out("instance_bbox " + BBX(ob->instance_bounding_box(*ob->instances[2], false)) + " " +
        BBX(ob->instance_bounding_box(*ob->instances[2], true)));
    out("instance_hull_bbox " + BBX(ob->instance_convex_hull_bounding_box(ob->instances[2], false)) + " " +
        BBX(ob->instance_convex_hull_bounding_box(ob->instances[2], true)));

    // ModelInstance setters by axis (Model.hpp:1506, 1527; Model.cpp:4012-4016)
    i1->set_offset(Axis::X, 7.5);
    i1->set_scaling_factor(Axis::Y, 2.0);
    i1->set_mirror(Axis::Z, -1.0);
    out("instance_axis " + hM(i1->get_matrix()));

    // ModelVolume setters by axis (Model.hpp:1137, 1148, 1155)
    v->set_offset(Axis::Y, -3.25);
    v->set_scaling_factor(Axis::Z, 0.5);
    v->set_mirror(Axis::X, -1.0);
    out("volume_axis " + hM(v->get_matrix()));

    // ModelVolume scalar overloads (Model.hpp:1085, 1088, 1089; Model.cpp:3865-3874)
    v->translate(1, 2, 3);
    out("volume_translate " + hM(v->get_matrix()));
    v->scale(1.1, 0.9, 1.0);
    out("volume_scale3 " + hM(v->get_matrix()));
    v->scale(1.25);
    out("volume_scale1 " + hM(v->get_matrix()));
    v->rotate(0.3, Axis::Z);
    out("volume_rotate " + hM(v->get_matrix()));

    // ModelVolume::set_transformation(const Transform3d &) (Model.cpp:3622-3624)
    v->set_transformation(z_affine(0.4, 1.5, Vec3d(2, 3, 4)));
    out("volume_set_transformation " + hM(v->get_matrix()));

    // ModelObject::scale(double, double, double) (Model.hpp:482) and rotate(double, Axis) (Model.cpp:1940-1947)
    ob->scale(1.5, 1.0, 2.0);
    out("object_scale " + hM(v->get_matrix()) + " " + hM(ob->instances[0]->get_matrix()) + " " + BBX(ob->instance_bounding_box(0, false)));
    ob->rotate(0.5, Axis::X);
    out("object_rotate " + hM(v->get_matrix()) + " " + BBX(ob->instance_bounding_box(0, false)));

    // ModelVolume::transform_this_mesh(const Matrix3d &, bool) (Model.cpp:3917-3927)
    Matrix3d mm;
    mm << 1.0, 0.25, 0.0, -0.5, 1.5, 0.0, 0.0, 0.125, 0.75;
    v->transform_this_mesh(mm, true);
    out("transform_this_mesh " + ITS(v->mesh().its) + " " + BBX(v->get_convex_hull().bounding_box()));

    // ModelVolume::scale_geometry_after_creation(const float) (Model.hpp:1096)
    v->scale_geometry_after_creation(1.5f);
    out("scale_geometry_after_creation " + ITS(v->mesh().its) + " " + BBX(v->get_convex_hull().bounding_box()));

    // ModelVolume::set_mesh(const TriangleMesh &) and set_mesh(std::shared_ptr<const TriangleMesh> &) (Model.hpp:990, 994)
    TriangleMesh tm(box_its(2, 2, 2, 1.f, 1.f, 1.f));
    v->set_mesh(tm);
    out("set_mesh_copy " + ITS(v->mesh().its));
    std::shared_ptr<const TriangleMesh> sp = std::make_shared<const TriangleMesh>(box_its(3, 1, 2, 0.f, 0.f, 0.f));
    v->set_mesh(sp);
    out("set_mesh_shared " + ITS(v->mesh().its));

    // Model::delete_object(ObjectID) (Model.cpp:701-717)
    ModelObject *ob2 = m.add_object();
    ObjectID id2 = ob2->id();
    bool r0 = m.delete_object(ObjectID(0));
    bool r1 = m.delete_object(id2);
    bool r2 = m.delete_object(id2);
    out("delete_object " + hB(r0) + " " + hB(r1) + " " + hB(r2) + " " + hI(m.objects.size()));

    // Model::add_material(t_model_material_id, const ModelMaterial &) (Model.cpp:796-807)
    ModelMaterial *a = m.add_material("a");
    a->attributes["name"] = "first";
    a->attributes["colour"] = "red";
    ModelMaterial *b = m.add_material("b", *a);
    out("add_material " + hI(m.materials.size()) + " " + hI(b->attributes.size()) + " " + hB(b->attributes["colour"] == "red") + " " +
        hB(b->get_model() == &m));
    ModelMaterial *c = m.add_material("a", *b);
    out("add_material_replace " + hI(m.materials.size()) + " " + hI(c->attributes.size()));
    return 0;
}
