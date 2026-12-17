// R1044: Surface.hpp / Surface.cpp free functions on three surfaces (a square with a hole, a triangle, a square with two
// holes): to_polygons of a Surface, of Surfaces and of SurfacesPtr, to_expolygons (Surfaces, SurfacesPtr),
// number_polygons, polygons_append (onto a non-empty list), get_extents (Surface, Surfaces, SurfacesPtr) and the
// surfaces_append overloads (type, template, Surfaces). Built with slicer_cli's compile flags
// (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this file in place of main.cpp.o, against
// the pinned libslic3r; `gen > vectors.txt`.
#include <cstdio>
#include <string>
#include "libslic3r/Surface.hpp"
#include "libslic3r/BoundingBox.hpp"
using namespace Slic3r;
static std::string PL(const Polygon &p) { std::string s = "("; for (const Point &q : p.points) s += std::to_string(q.x()) + "," + std::to_string(q.y()) + ";"; return s + ")"; }
static std::string PS(const Polygons &ps) { std::string s = std::to_string(ps.size()); for (const Polygon &p : ps) s += " " + PL(p); return s; }
static std::string EX(const ExPolygons &es) { std::string s = std::to_string(es.size()); for (const ExPolygon &e : es) { s += " [" + PL(e.contour); for (const Polygon &h : e.holes) s += " " + PL(h); s += "]"; } return s; }
static std::string BB(const BoundingBox &b) { return std::to_string(int(b.defined)) + " " + std::to_string(b.min.x()) + " " + std::to_string(b.min.y()) + " " + std::to_string(b.max.x()) + " " + std::to_string(b.max.y()); }
static std::string SF(const Surfaces &ss) { std::string s = std::to_string(ss.size()); for (const Surface &f : ss) { char b[160]; std::snprintf(b, sizeof b, " {%d %a %d %a %d ", int(f.surface_type), f.thickness, int(f.thickness_layers), f.bridge_angle, int(f.extra_perimeters)); s += b + PL(f.expolygon.contour) + " " + std::to_string(f.expolygon.holes.size()) + "}"; } return s; }
int main() {
    ExPolygon a; a.contour = Polygon({{0, 0}, {1000000, 0}, {1000000, 1000000}, {0, 1000000}}); a.holes = {Polygon({{200000, 200000}, {200000, 400000}, {400000, 400000}, {400000, 200000}})};
    ExPolygon b; b.contour = Polygon({{-500000, -300000}, {700000, -250000}, {100000, 900000}});
    ExPolygon c; c.contour = Polygon({{2000000, 0}, {3000000, 0}, {3000000, 1500000}, {2000000, 1500000}});
    c.holes = {Polygon({{2100000, 100000}, {2100000, 300000}, {2300000, 300000}, {2300000, 100000}}), Polygon({{2500000, 600000}, {2500000, 900000}, {2800000, 900000}, {2800000, 600000}})};
    Surfaces ss{Surface(stTop, a), Surface(stInternal, b), Surface(stBottom, c)};
    SurfacesPtr sp{&ss[2], &ss[0]};
    printf("tp1 %s\n", PS(to_polygons(ss[0])).c_str());
    printf("tps %s\n", PS(to_polygons(ss)).c_str());
    printf("tpp %s\n", PS(to_polygons(sp)).c_str());
    printf("tes %s\n", EX(to_expolygons(ss)).c_str());
    printf("tep %s\n", EX(to_expolygons(sp)).c_str());
    printf("nps %zu %zu\n", number_polygons(ss), number_polygons(sp));
    Polygons dst{Polygon({{5, 5}, {6, 5}, {6, 6}})};
    polygons_append(dst, ss);
    polygons_append(dst, sp);
    printf("pap %s\n", PS(dst).c_str());
    printf("ge1 %s\n", BB(get_extents(ss[1])).c_str());
    printf("ges %s\n", BB(get_extents(ss)).c_str());
    printf("gep %s\n", BB(get_extents(sp)).c_str());
    printf("ge0 %s\n", BB(get_extents(Surfaces())).c_str());
    Surface templ(stInternalBridge, b); templ.thickness = 0.4; templ.thickness_layers = 2; templ.bridge_angle = 1.25; templ.extra_perimeters = 3;
    Surfaces out{Surface(stTop, a)};
    surfaces_append(out, ExPolygons{b, c}, stInternalSolid);
    surfaces_append(out, ExPolygons{a}, templ);
    surfaces_append(out, Surfaces{Surface(stBottomBridge, c)});
    printf("sap %s\n", SF(out).c_str());
    return 0;
}
