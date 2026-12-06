// R1036: the Surface predicates and the SurfaceCollection queries and filters against the pinned engine.
// Each line: the input collection (type, thickness bits, thickness_layers, bridge_angle bits, expolygon; the
// surface's index is its extra_perimeters, which none of these functions reads), two types, a type list and a
// point; after "->" what Surface.hpp 102-115 / 291-298 and SurfaceCollection.hpp 21-55 / SurfaceCollection.cpp
// 25-136 give for them.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "libslic3r/SurfaceCollection.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x9B05688C2B3E6C1FULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static Polygon rand_poly() {
    Polygon p;
    size_t n = 3 + xs() % 4;
    for (size_t i = 0; i < n; ++i) p.points.emplace_back(coord_t(xs() % 2001) - 1000, coord_t(xs() % 2001) - 1000);
    return p;
}
static ExPolygon rand_expoly() {
    ExPolygon e; e.contour = rand_poly();
    for (size_t j = xs() % 3; j > 0; --j) e.holes.push_back(rand_poly());
    return e;
}
static const double thick[3] = {-1., 0.2, 0.4};
static const double bridge[3] = {-1., 0., 1.5};
static void poly(const Polygon &p) { std::printf(" %zu", p.points.size()); for (const Point &q : p.points) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y())); }
static void expoly(const ExPolygon &e) { std::printf(" %zu", e.holes.size()); poly(e.contour); for (const Polygon &h : e.holes) poly(h); }
static void ids(const Surfaces &ss) { std::printf(" %zu", ss.size()); for (const Surface &s : ss) std::printf(" %d", int(s.extra_perimeters)); }
static void types(const Surfaces &ss) { for (const Surface &s : ss) std::printf(" %d", int(s.surface_type)); }

int main() {
    for (int c = 0; c < 3000; ++c) {
        Surfaces start;
        for (size_t i = xs() % 7; i > 0; --i) {
            Surface s(SurfaceType(xs() % stCount), rand_expoly());
            s.thickness = thick[xs() % 3];
            s.thickness_layers = (unsigned short)(1 + xs() % 2);
            s.bridge_angle = bridge[xs() % 3];
            s.extra_perimeters = (unsigned short)start.size();
            start.push_back(s);
        }
        SurfaceType t1 = SurfaceType(xs() % stCount), t2 = SurfaceType(xs() % stCount);
        SurfaceType tl[3] = {SurfaceType(xs() % stCount), SurfaceType(xs() % stCount), SurfaceType(xs() % stCount)};
        size_t ntl = 1 + xs() % 3;
        Point pt(coord_t(xs() % 2001) - 1000, coord_t(xs() % 2001) - 1000);
        if (! start.empty() && xs() % 4 == 0) {
            // A vertex of a contour or a hole: the border cases of ExPolygon::contains.
            const ExPolygon &e = start[xs() % start.size()].expolygon;
            const Polygon &p = (e.holes.empty() || xs() % 2) ? e.contour : e.holes[xs() % e.holes.size()];
            pt = p.points[xs() % p.points.size()];
        }
        std::printf("%zu", start.size());
        for (const Surface &s : start) { std::printf(" %d %016" PRIx64 " %d %016" PRIx64, int(s.surface_type), bits(s.thickness), int(s.thickness_layers), bits(s.bridge_angle)); expoly(s.expolygon); }
        std::printf(" %d %d %zu", int(t1), int(t2), ntl);
        for (size_t i = 0; i < ntl; ++i) std::printf(" %d", int(tl[i]));
        std::printf(" %" PRId64 " %" PRId64 " ->", int64_t(pt.x()), int64_t(pt.y()));
        // Surface: area and the predicates.
        for (const Surface &s : start)
            std::printf(" %016" PRIx64 " %d%d%d%d%d%d%d%d%d%d", bits(s.area()), s.is_top(), s.is_bottom(), s.is_bridge(), s.is_external(), s.is_internal(),
                s.is_floating_vertical_shell(), s.is_sub_top(), s.is_solid(), s.is_solid_infill(), s.empty());
        // surfaces_could_merge of every pair.
        std::printf(" m");
        for (size_t i = 0; i < start.size(); ++i) for (size_t j = 0; j < start.size(); ++j) std::printf("%d", surfaces_could_merge(start[i], start[j]));
        SurfaceCollection coll(start);
        std::vector<SurfacesPtr> groups;
        coll.group(&groups);
        std::printf(" g %zu", groups.size());
        for (const SurfacesPtr &g : groups) { std::printf(" %zu", g.size()); for (const Surface *s : g) std::printf(" %d", int(s - coll.surfaces.data())); }
        SurfacesPtr f = coll.filter_by_type(t1);
        std::printf(" f %zu", f.size()); for (const Surface *s : f) std::printf(" %d", int(s - coll.surfaces.data()));
        SurfacesPtr fs = ntl == 1 ? coll.filter_by_types({tl[0]}) : ntl == 2 ? coll.filter_by_types({tl[0], tl[1]}) : coll.filter_by_types({tl[0], tl[1], tl[2]});
        std::printf(" fs %zu", fs.size()); for (const Surface *s : fs) std::printf(" %d", int(s - coll.surfaces.data()));
        Polygons polys;
        if (xs() % 2) polys.push_back(rand_poly());
        coll.filter_by_type(t1, &polys);
        std::printf(" fp %zu", polys.size()); for (const Polygon &p : polys) poly(p);
        std::printf(" h %d %d %zu c %d %d", coll.has(t1), coll.empty(), coll.size(), coll.any_internal_contains(pt), coll.any_bottom_contains(pt));
        { SurfaceCollection k(start); ExPolygons exps; if (xs() % 2) exps.push_back(rand_expoly()); k.keep_type(t1, exps); std::printf(" ke"); ids(k.surfaces); std::printf(" %zu", exps.size()); for (const ExPolygon &e : exps) expoly(e); }
        { SurfaceCollection k(start); k.keep_type(t1); std::printf(" k"); ids(k.surfaces); }
        { SurfaceCollection k(start); if (ntl == 1) k.keep_types({tl[0]}); else if (ntl == 2) k.keep_types({tl[0], tl[1]}); else k.keep_types({tl[0], tl[1], tl[2]}); std::printf(" ks"); ids(k.surfaces); }
        { SurfaceCollection k(start); k.remove_type(t1); std::printf(" r"); ids(k.surfaces); }
        { SurfaceCollection k(start); if (ntl == 1) k.remove_types({tl[0]}); else if (ntl == 2) k.remove_types({tl[0], tl[1]}); else k.remove_types({tl[0], tl[1], tl[2]}); std::printf(" rs"); ids(k.surfaces); }
        { SurfaceCollection k(start); k.set_type(t2); std::printf(" st"); types(k.surfaces); }
        { SurfaceCollection k(start); k.change_to_new_type(t1, t2); std::printf(" ct"); types(k.surfaces); }
        { SurfaceCollection k(start); if (! k.surfaces.empty()) { k.surfaces.front().clear(); std::printf(" cl %d %zu", k.surfaces.front().empty(), k.surfaces.front().expolygon.holes.size()); } k.clear(); std::printf(" e %d %zu", k.empty(), k.size()); }
        std::printf("\n");
    }
    return 0;
}
