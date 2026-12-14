// R1041: native vectors for ModelArrange.cpp / .hpp (get_arrange_polys, apply_arrange_polys, duplicate,
// duplicate_objects, arrange_objects and the arranged duplicate_objects) on one Model: a 20 mm cube with two
// instances (the second turned 0.3 rad about Z) and a 10 x 30 x 15 box with one. Printed per step: the arrange polygons
// (contour points, translation, rotation) or every instance's offset and Z rotation as `%a`, the return values and the
// number of VirtualBedFn calls.
//
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o, against the pinned libslic3r; `gen > vectors.txt`.
#include <cstdio>
#include "libslic3r/Model.hpp"
#include "libslic3r/ModelArrange.hpp"

using namespace Slic3r;

static Model build()
{
    Model m;
    ModelObject *a = m.add_object();
    a->add_volume(TriangleMesh(its_make_cube(20, 20, 20)));
    a->add_instance()->set_offset(Vec3d(50, 50, 0));
    ModelInstance *a1 = a->add_instance();
    a1->set_offset(Vec3d(120, 60, 0));
    a1->set_rotation(Vec3d(0, 0, 0.3));
    ModelObject *b = m.add_object();
    b->add_volume(TriangleMesh(its_make_cube(10, 30, 15)));
    b->add_instance()->set_offset(Vec3d(100, 150, 0));
    return m;
}

static void offsets(const char *tag, const Model &m)
{
    for (size_t o = 0; o < m.objects.size(); ++o)
        for (const ModelInstance *i : m.objects[o]->instances) {
            const Vec3d off = i->get_offset();
            printf("%s %zu %a %a %a %a\n", tag, o, off.x(), off.y(), off.z(), i->get_rotation().z());
        }
}

static Points bed()
{
    return {Point(0, 0), Point(scaled(256.), 0), Point(scaled(256.), scaled(256.)), Point(0, scaled(256.))};
}

int main()
{
    {
        Model m = build();
        ModelInstancePtrs instances;
        ArrangePolygons polys = get_arrange_polys(m, instances);
        for (const ArrangePolygon &ap : polys) {
            printf("poly %zu", ap.poly.contour.points.size());
            for (const Point &p : ap.poly.contour.points) printf(" %lld %lld", (long long) p.x(), (long long) p.y());
            printf(" t %lld %lld r %a\n", (long long) ap.translation.x(), (long long) ap.translation.y(), ap.rotation);
        }
        polys[0].translation = Point(scaled(30.), scaled(40.));
        polys[0].rotation = 0.5;
        polys[0].bed_idx = 0;
        polys[1].bed_idx = 1;
        polys[2].bed_idx = -1;
        int calls = 0;
        bool ret = apply_arrange_polys(polys, instances, [&calls](ArrangePolygon &) { ++calls; });
        printf("apply %d %d\n", (int) ret, calls);
        offsets("applied", m);
    }
    {
        Model m = build();
        arrangement::ArrangeParams params;
        int calls = 0;
        bool ret = arrange_objects(m, bed(), params, [&calls](ArrangePolygon &ap) { ++calls; printf("offbed %d\n", ap.bed_idx); });
        printf("arrange %d %d\n", (int) ret, calls);
        offsets("arranged", m);
    }
    {
        Model m = build();
        duplicate_objects(m, 3);
        offsets("dupobj", m);
    }
    {
        Model m = build();
        ArrangePolygons copies(2);
        copies[0].translation = Point(scaled(10.), scaled(20.));
        copies[0].bed_idx = 0;
        copies[1].translation = Point(scaled(-5.), scaled(7.));
        copies[1].bed_idx = 2;
        int calls = 0;
        duplicate(m, copies, [&calls](ArrangePolygon &) { ++calls; });
        printf("dup %d\n", calls);
        offsets("dup", m);
    }
    {
        Model m = build();
        arrangement::ArrangeParams params;
        int calls = 0;
        duplicate_objects(m, 2, bed(), params, [&calls](ArrangePolygon &) { ++calls; });
        printf("duparr %d\n", calls);
        offsets("duparr", m);
    }
    return 0;
}
