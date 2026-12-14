// Native vectors for tests/surface_collection_native_parity.rs: the pin's surfaces_append (Surface.hpp
// 247-285, all six overloads) and SurfaceCollection::set / append (SurfaceCollection.hpp 57-73, all
// eight overloads each), compiled with slicer_cli's flags, on deterministic collections.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line:
//   <op> <start surfaces> <expolygons> <template surface> <other surfaces> -> <result surfaces>
// op: the overload (see OPS below); surfaces `<count> <surface>*count`, a surface `<type 0..3>
// <thickness %a> <thickness_layers> <bridge_angle %a> <extra_perimeters> <expolygon>`, an expolygon
// `<holes> <contour> <hole>*holes`, a polygon `<n> <x y>*n`. Types: 0 stTop, 1 stBottom, 2 stInternal,
// 3 stInternalSolid; the overload's SurfaceType is the template's type.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include "libslic3r/SurfaceCollection.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x510E527FADE682D1ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static const SurfaceType types[4] = {stTop, stBottom, stInternal, stInternalSolid};
static int type_idx(SurfaceType t) { for (int i = 0; i < 4; ++i) if (types[i] == t) return i; return -1; }
static Polygon rand_poly() {
    Polygon p;
    size_t n = 3 + xs() % 4;
    for (size_t i = 0; i < n; ++i) p.points.emplace_back(coord_t(xs() % 200001) - 100000, coord_t(xs() % 200001) - 100000);
    return p;
}
static ExPolygon rand_expoly() { ExPolygon e; e.contour = rand_poly(); for (size_t j = xs() % 3; j > 0; --j) e.holes.push_back(rand_poly()); return e; }
static Surface rand_surface() {
    Surface s(types[xs() % 4], rand_expoly());
    if (xs() % 2) { s.thickness = double(xs() % 1000) / 1000.; s.thickness_layers = (unsigned short)(1 + xs() % 4); s.bridge_angle = double(xs() % 628) / 100.; s.extra_perimeters = (unsigned short)(xs() % 3); }
    return s;
}
static void poly(const Polygon &p) { std::printf(" %zu", p.points.size()); for (const Point &q : p.points) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y())); }
static void expoly(const ExPolygon &e) { std::printf(" %zu", e.holes.size()); poly(e.contour); for (const Polygon &h : e.holes) poly(h); }
static void surface(const Surface &s) { std::printf(" %d %a %d %a %d", type_idx(s.surface_type), s.thickness, int(s.thickness_layers), s.bridge_angle, int(s.extra_perimeters)); expoly(s.expolygon); }
static void surfaces(const Surfaces &ss) { std::printf(" %zu", ss.size()); for (const Surface &s : ss) surface(s); }

// OPS: 0-5 surfaces_append(dst, ...): 0 (const ExPolygons &, type), 1 (const ExPolygons &, templ),
// 2 (const Surfaces &), 3 (ExPolygons &&, type), 4 (ExPolygons &&, templ), 5 (Surfaces &&);
// 6-13 SurfaceCollection::set and 14-21 ::append: (const coll &), (coll &&), (const ExPolygons &, type),
// (const ExPolygons &, templ), (const Surfaces &), (ExPolygons &&, type), (ExPolygons &&, templ),
// (Surfaces &&).
int main() {
    for (int c = 0; c < 2200; ++c) {
        int op = c % 22;
        Surfaces start, other;
        for (size_t i = xs() % 3; i > 0; --i) start.push_back(rand_surface());
        for (size_t i = xs() % 3; i > 0; --i) other.push_back(rand_surface());
        ExPolygons ex;
        for (size_t i = xs() % 4; i > 0; --i) ex.push_back(rand_expoly());
        Surface templ = rand_surface();
        std::printf("%d", op); surfaces(start);
        std::printf(" %zu", ex.size()); for (const ExPolygon &e : ex) expoly(e);
        surface(templ); surfaces(other);
        Surfaces result;
        if (op < 6) {
            Surfaces dst = start;
            switch (op) {
            case 0: surfaces_append(dst, ex, templ.surface_type); break;
            case 1: surfaces_append(dst, ex, templ); break;
            case 2: surfaces_append(dst, other); break;
            case 3: { ExPolygons m = ex; surfaces_append(dst, std::move(m), templ.surface_type); break; }
            case 4: { ExPolygons m = ex; surfaces_append(dst, std::move(m), templ); break; }
            default: { Surfaces m = other; surfaces_append(dst, std::move(m)); break; }
            }
            result = dst;
        } else {
            SurfaceCollection coll; coll.surfaces = start;
            SurfaceCollection oc; oc.surfaces = other;
            int k = (op - 6) % 8;
            bool set = op < 14;
            ExPolygons m = ex; Surfaces ms = other; SurfaceCollection mc = oc;
            switch (k) {
            case 0: if (set) coll.set(oc); else coll.append(oc); break;
            case 1: if (set) coll.set(std::move(mc)); else coll.append(std::move(mc)); break;
            case 2: if (set) coll.set(ex, templ.surface_type); else coll.append(ex, templ.surface_type); break;
            case 3: if (set) coll.set(ex, templ); else coll.append(ex, templ); break;
            case 4: if (set) coll.set(other); else coll.append(other); break;
            case 5: if (set) coll.set(std::move(m), templ.surface_type); else coll.append(std::move(m), templ.surface_type); break;
            case 6: if (set) coll.set(std::move(m), templ); else coll.append(std::move(m), templ); break;
            default: if (set) coll.set(std::move(ms)); else coll.append(std::move(ms)); break;
            }
            result = coll.surfaces;
        }
        std::printf(" ->"); surfaces(result); std::printf("\n");
    }
    return 0;
}
