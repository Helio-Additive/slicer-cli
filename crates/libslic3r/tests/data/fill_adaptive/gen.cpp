// Generator of the vectors of tests/fill_adaptive_native_parity.rs: FillAdaptive's `build_octree` and the
// adaptive cubic `Filler` (Fill/FillAdaptive.cpp at the pin, references/BambuStudio/src/libslic3r; the override
// layer has no copy) through the public `Fill::fill_surface` (FillBase.cpp 99-113: the surface offset by half a
// spacing, then `Filler::_fill_surface_single` per island).
//
// Build with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line in
// place of main.cpp.o, then `./gen vectors.txt`.
//
// The mesh is a box, given in the octree's frame (as PrintObject::prepare_adaptive_infill_data hands the mesh
// rotated by transform_to_octree), with float vertices that are exact in double. Lines:
// "case <name> <support_overhangs_only> <line_spacing %a> <z %a> <spacing %a> <anchor %a> <anchor_max %a> <n>"
// then n lines "pl <points> x y x y ..." (scaled integers) of the polylines `fill_surface` returns, in order.

#include <cstdio>
#include <vector>

#include "libslic3r/libslic3r.h"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/Fill/FillBase.hpp"
#include "libslic3r/Fill/FillAdaptive.hpp"

using namespace Slic3r;

static indexed_triangle_set box_mesh(float x0, float y0, float z0, float x1, float y1, float z1)
{
    indexed_triangle_set its;
    its.vertices = {{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0},
                    {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}};
    its.indices = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4},
                   {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    return its;
}

int main(int argc, char **argv)
{
    if (argc < 2) return 1;
    FILE *out = fopen(argv[1], "w");
    struct Case { const char *name; bool support; double line_spacing; };
    const Case cases[] = {{"adaptive", false, 4.5}, {"adaptive_fine", false, 2.25}, {"support", true, 4.5}};
    const double zs[] = {0.2, 1.0, 5.3, 10.0, 14.6, 19.9};
    // A box with a slanted roof would need more triangles; two boxes stacked give an overhang (the upper one wider).
    indexed_triangle_set mesh = box_mesh(0.f, 0.f, 0.f, 20.f, 20.f, 10.f);
    indexed_triangle_set top  = box_mesh(-5.f, -5.f, 10.f, 25.f, 25.f, 20.f);
    for (const auto &v : top.vertices) mesh.vertices.push_back(v);
    for (const auto &f : top.indices) mesh.indices.push_back(f + Vec3i32(8, 8, 8));
    for (const Case &c : cases) {
        FillAdaptive::OctreePtr octree = FillAdaptive::build_octree(mesh, {}, c.line_spacing, c.support);
        for (double z : zs) {
            FillAdaptive::Filler f;
            f.z = z;
            f.spacing = 0.45;
            f.layer_id = 0;
            f.angle = 0.f;
            f.adapt_fill_octree = octree.get();
            f.set_bounding_box(BoundingBox(Point(scaled<coord_t>(-5.), scaled<coord_t>(-5.)), Point(scaled<coord_t>(25.), scaled<coord_t>(25.))));
            FillParams params;
            params.density = 0.15f;
            params.anchor_length = 2.;
            params.anchor_length_max = 12.;
            ExPolygon square;
            square.contour.points = {Point(scaled<coord_t>(-4.), scaled<coord_t>(-4.)), Point(scaled<coord_t>(24.), scaled<coord_t>(-4.)),
                                     Point(scaled<coord_t>(24.), scaled<coord_t>(24.)), Point(scaled<coord_t>(-4.), scaled<coord_t>(24.))};
            Polygon hole;
            hole.points = {Point(scaled<coord_t>(8.), scaled<coord_t>(8.)), Point(scaled<coord_t>(8.), scaled<coord_t>(12.)),
                           Point(scaled<coord_t>(12.), scaled<coord_t>(12.)), Point(scaled<coord_t>(12.), scaled<coord_t>(8.))};
            square.holes.push_back(hole);
            Surface surface(stInternal, square);
            Polylines polylines;
            try {
                polylines = f.fill_surface(&surface, params);
            } catch (...) {
                polylines.clear();
            }
            fprintf(out, "case %s %d %a %a %a %a %a %zu\n", c.name, int(c.support), c.line_spacing, z, f.spacing, params.anchor_length,
                    params.anchor_length_max, polylines.size());
            for (const Polyline &pl : polylines) {
                fprintf(out, "pl %zu", pl.points.size());
                for (const Point &p : pl.points) fprintf(out, " %lld %lld", (long long) p.x(), (long long) p.y());
                fprintf(out, "\n");
            }
        }
    }
    fclose(out);
    return 0;
}
