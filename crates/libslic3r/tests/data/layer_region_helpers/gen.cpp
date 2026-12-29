// Native vectors for tests/layer_region_helpers_native_parity.rs: the pin's file-local helpers of
// LayerRegion.cpp, fill_surfaces_extract_expolygons (:211-228) and group_id (:241-250) with its
// struct Bridge (:231-239), reached by including the .cpp, compiled with slicer_cli's flags.
//
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format:
//   E <thickness0 bits> <k types> <t>*k <n surfaces> (<type> <thickness bits> <npts> <x y>*npts)*n ->
//     <thickness bits> <m> (<npts> <x y>*npts)*m <n> <npts after>*n
//   G <n> <parent>*n <q queries> <src>*q -> <result>*q <parent after>*n   (queries run in order)
#include "libslic3r/LayerRegion.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>

using namespace Slic3r;

static uint64_t g_state = 0x243F6A8885A308D3ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }

int main() {
    for (int c = 0; c < 3000; ++c) {
        double thickness = 0.1 * double(xs() % 5);
        size_t k = xs() % 4;
        std::vector<SurfaceType> types;
        for (size_t i = 0; i < k; ++i) types.push_back(SurfaceType(xs() % 10));
        Surfaces surfaces;
        size_t n = xs() % 7;
        for (size_t i = 0; i < n; ++i) {
            Polygon p;
            size_t np = 3 + xs() % 3;
            for (size_t j = 0; j < np; ++j) p.points.emplace_back(coord_t(xs() % 1000), coord_t(xs() % 1000));
            Surface s(SurfaceType(xs() % 10), ExPolygon(p));
            s.thickness = 0.04 * double(1 + xs() % 10);
            surfaces.push_back(s);
        }
        std::printf("E %016" PRIx64 " %zu", bits(thickness), k);
        for (SurfaceType t : types) std::printf(" %d", int(t));
        std::printf(" %zu", n);
        for (const Surface &s : surfaces) {
            std::printf(" %d %016" PRIx64 " %zu", int(s.surface_type), bits(s.thickness), s.expolygon.contour.points.size());
            for (const Point &q : s.expolygon.contour.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        }
        ExPolygons out;
        // the initializer_list overload: built for the cases of 0-3 types
        switch (k) {
        case 0: out = fill_surfaces_extract_expolygons(surfaces, {}, thickness); break;
        case 1: out = fill_surfaces_extract_expolygons(surfaces, {types[0]}, thickness); break;
        case 2: out = fill_surfaces_extract_expolygons(surfaces, {types[0], types[1]}, thickness); break;
        default: out = fill_surfaces_extract_expolygons(surfaces, {types[0], types[1], types[2]}, thickness); break;
        }
        std::printf(" -> %016" PRIx64 " %zu", bits(thickness), out.size());
        for (const ExPolygon &e : out) {
            std::printf(" %zu", e.contour.points.size());
            for (const Point &q : e.contour.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        }
        std::printf(" %zu", surfaces.size());
        for (const Surface &s : surfaces) std::printf(" %zu", s.expolygon.contour.points.size());
        std::printf("\n");
    }
    for (int c = 0; c < 3000; ++c) {
        // a forest: each bridge links to itself or to a lower id
        size_t n = 1 + xs() % 12;
        std::vector<Bridge> bridges;
        for (size_t i = 0; i < n; ++i) {
            uint32_t parent = (i == 0 || xs() % 3 == 0) ? uint32_t(i) : uint32_t(xs() % i);
            bridges.push_back(Bridge{ExPolygon(), parent, {}, std::nullopt, uint32_t(i)});
        }
        size_t q = 1 + xs() % 6;
        std::vector<uint32_t> qs;
        for (size_t i = 0; i < q; ++i) qs.push_back(uint32_t(xs() % n));
        std::printf("G %zu", n);
        for (const Bridge &b : bridges) std::printf(" %u", b.group_id);
        std::printf(" %zu", q);
        for (uint32_t s : qs) std::printf(" %u", s);
        std::printf(" ->");
        for (uint32_t s : qs) std::printf(" %u", group_id(bridges, s));
        for (const Bridge &b : bridges) std::printf(" %u", b.group_id);
        std::printf("\n");
    }
    return 0;
}
