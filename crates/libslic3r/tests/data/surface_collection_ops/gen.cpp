// R1044: SurfaceCollection's operations on one collection of six surfaces (two internal, two top, a bottom, a bottom
// bridge; one internal with a bridge angle): group, filter_by_type (SurfacesPtr, by types, into polygons), has,
// empty, any_internal_contains / any_bottom_contains (points), keep_type (with the kept expolygons), keep_types,
// remove_type, remove_types, set_type, change_to_new_type, each printed as the surfaces' types and contours' first
// points. Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line
// with this file in place of main.cpp.o, against the pinned libslic3r; `gen > vectors.txt`.
#include <cstdio>
#include <string>
#include "libslic3r/SurfaceCollection.hpp"
using namespace Slic3r;
static ExPolygon sq(coord_t x, coord_t y, coord_t s) { ExPolygon e; e.contour = Polygon({{x, y}, {x + s, y}, {x + s, y + s}, {x, y + s}}); return e; }
static std::string SS(const Surfaces &ss) { std::string s = std::to_string(ss.size()); for (const Surface &f : ss) s += " " + std::to_string(int(f.surface_type)) + "@" + std::to_string(f.expolygon.contour.points[0].x()); return s; }
static std::string SP(const SurfacesPtr &ss) { std::string s = std::to_string(ss.size()); for (const Surface *f : ss) s += " " + std::to_string(int(f->surface_type)) + "@" + std::to_string(f->expolygon.contour.points[0].x()); return s; }
static SurfaceCollection make() {
    SurfaceCollection c;
    c.surfaces.emplace_back(stInternal, sq(0, 0, 100));
    c.surfaces.emplace_back(stTop, sq(200, 0, 100));
    c.surfaces.emplace_back(stInternal, sq(400, 0, 100));
    c.surfaces.emplace_back(stBottom, sq(600, 0, 100));
    c.surfaces.emplace_back(stTop, sq(800, 0, 100));
    c.surfaces.emplace_back(stBottomBridge, sq(1000, 0, 100));
    Surface s(stInternal, sq(1200, 0, 100)); s.bridge_angle = 0.5; c.surfaces.push_back(s);
    return c;
}
int main() {
    SurfaceCollection c = make();
    std::vector<SurfacesPtr> groups;
    c.group(&groups);
    std::string g = "group " + std::to_string(groups.size());
    for (const SurfacesPtr &p : groups) g += " [" + SP(p) + "]";
    printf("%s\n", g.c_str());
    printf("fbt %s\n", SP(c.filter_by_type(stTop)).c_str());
    printf("fbts %s\n", SP(c.filter_by_types({stBottom, stBottomBridge})).c_str());
    Polygons polys{Polygon({{1, 1}, {2, 1}, {2, 2}})};
    c.filter_by_type(stInternal, &polys);
    printf("fbtp %zu %lld\n", polys.size(), (long long) polys.back().points[0].x());
    printf("has %d %d %d %d\n", int(c.has(stTop)), int(c.has(stInternalVoid)), int(c.empty()), int(SurfaceCollection().empty()));
    printf("contains %d %d %d %d\n", int(c.any_internal_contains(Point(50, 50))), int(c.any_internal_contains(Point(250, 50))),
           int(c.any_bottom_contains(Point(650, 50))), int(c.any_bottom_contains(Point(1050, 50))));
    { SurfaceCollection d = make(); ExPolygons exps; d.keep_type(stTop, exps); printf("ktx %s %zu\n", SS(d.surfaces).c_str(), exps.size()); }
    { SurfaceCollection d = make(); d.keep_type(stInternal); printf("kt %s\n", SS(d.surfaces).c_str()); }
    { SurfaceCollection d = make(); d.keep_types({stTop, stBottom}); printf("kts %s\n", SS(d.surfaces).c_str()); }
    { SurfaceCollection d = make(); d.remove_type(stInternal); printf("rt %s\n", SS(d.surfaces).c_str()); }
    { SurfaceCollection d = make(); d.remove_types({stTop, stBottomBridge}); printf("rts %s\n", SS(d.surfaces).c_str()); }
    { SurfaceCollection d = make(); d.set_type(stInternalSolid); printf("st %s\n", SS(d.surfaces).c_str()); }
    { SurfaceCollection d = make(); d.change_to_new_type(stTop, stInternalVoid); printf("ct %s\n", SS(d.surfaces).c_str()); }
    return 0;
}
