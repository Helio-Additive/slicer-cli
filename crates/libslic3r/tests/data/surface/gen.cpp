// Native vectors for tests/surface_native_parity.rs: the pin's Surface.cpp get_extents (7-32, all three
// overloads) and Surface.hpp to_polygons (121-156), to_expolygons (158-186), number_polygons (188-201)
// and polygons_append (204-244), every overload, compiled with slicer_cli's flags, on deterministic
// surfaces (expolygons with up to three holes; a SurfacesPtr is a shuffled subset of the surfaces).
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line, integers decimal:
//   <m> (<holes> <contour> <hole>*holes)*m <q> <index>*q -> E <bbox> <bbox> <bbox>
//     P <polygons> <polygons> <polygons> <polygons> X <expolygons>*3 N <n> <n> A <polygons>*3
// a polygon is `<n> <x y>*n`, polygons `<count> <polygon>*count`, a bbox `<defined> <min x y> <max x y>`,
// expolygons `<count> (<holes> <contour> <hole>*holes)*count`. E: get_extents of surface 0 (an empty
// polygon when m = 0 is skipped: the Surface overload is taken of the first surface only when m > 0,
// else 0 0 0 0 0), of the Surfaces, of the SurfacesPtr; P: to_polygons of surface 0 (same rule), of the
// Surfaces, of the SurfacesPtr, of a moved copy of surface 0; X: to_expolygons of the Surfaces, of a
// moved copy, of the SurfacesPtr; N: number_polygons of the Surfaces, of the SurfacesPtr; A:
// polygons_append onto an empty vector of the Surfaces, of a moved copy, of the SurfacesPtr.
#include <algorithm>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/Surface.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x3C6EF372FE94F82BULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static Polygon rand_poly() {
    Polygon p;
    size_t n = 3 + xs() % 6;
    for (size_t i = 0; i < n; ++i) p.points.emplace_back(coord_t(xs() % 4000001) - 2000000, coord_t(xs() % 4000001) - 2000000);
    return p;
}
static void poly(const Polygon &p) {
    std::printf(" %zu", p.points.size());
    for (const Point &q : p.points) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y()));
}
static void polys(const Polygons &pp) { std::printf(" %zu", pp.size()); for (const Polygon &p : pp) poly(p); }
static void expoly(const ExPolygon &e) { std::printf(" %zu", e.holes.size()); poly(e.contour); for (const Polygon &h : e.holes) poly(h); }
static void expolys(const ExPolygons &ee) { std::printf(" %zu", ee.size()); for (const ExPolygon &e : ee) expoly(e); }
static void bbox(const BoundingBox &b) {
    std::printf(" %d %" PRId64 " %" PRId64 " %" PRId64 " %" PRId64, int(b.defined), int64_t(b.min.x()), int64_t(b.min.y()), int64_t(b.max.x()), int64_t(b.max.y()));
}

int main() {
    for (int c = 0; c < 2000; ++c) {
        size_t m = xs() % 5;
        Surfaces surfaces;
        for (size_t i = 0; i < m; ++i) {
            ExPolygon e;
            e.contour = rand_poly();
            size_t h = xs() % 4;
            for (size_t j = 0; j < h; ++j) e.holes.push_back(rand_poly());
            surfaces.emplace_back(stInternal, e);
        }
        std::vector<size_t> idx;
        for (size_t i = 0; i < m; ++i) if (xs() % 3) idx.push_back(i);
        for (size_t i = idx.size(); i > 1; --i) std::swap(idx[i - 1], idx[xs() % i]);
        SurfacesPtr ptrs;
        for (size_t i : idx) ptrs.push_back(&surfaces[i]);
        std::printf("%zu", m);
        for (const Surface &s : surfaces) expoly(s.expolygon);
        std::printf(" %zu", idx.size());
        for (size_t i : idx) std::printf(" %zu", i);
        std::printf(" -> E");
        if (m > 0) bbox(get_extents(surfaces.front())); else std::printf(" 0 0 0 0 0");
        bbox(get_extents(surfaces));
        bbox(get_extents(ptrs));
        std::printf(" P");
        if (m > 0) polys(to_polygons(surfaces.front())); else std::printf(" 0");
        polys(to_polygons(surfaces));
        polys(to_polygons(ptrs));
        if (m > 0) { Surface copy = surfaces.front(); polys(to_polygons(std::move(copy))); } else std::printf(" 0");
        std::printf(" X");
        expolys(to_expolygons(surfaces));
        { Surfaces copy = surfaces; expolys(to_expolygons(std::move(copy))); }
        expolys(to_expolygons(ptrs));
        std::printf(" N %zu %zu", number_polygons(surfaces), number_polygons(ptrs));
        std::printf(" A");
        { Polygons d; polygons_append(d, surfaces); polys(d); }
        { Polygons d; Surfaces copy = surfaces; polygons_append(d, std::move(copy)); polys(d); }
        { Polygons d; polygons_append(d, ptrs); polys(d); }
        std::printf("\n");
    }
    return 0;
}
