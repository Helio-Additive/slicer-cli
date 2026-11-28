// Native vectors for tests/extrusion_entity_append_native_parity.rs: the pin's five
// extrusion_paths_append overloads of ExtrusionEntity.hpp (595-646), compiled with slicer_cli's flags,
// on deterministic polylines of zero to four points.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line, doubles as 16 hex digits, floats as 8:
//   <overload 0..4> <overhang_degree> <curva_degree> <mm3_per_mm> <width> <height> <m> (<n> <x y>*n)*m
//   -> <count> (<overhang_degree> <curve_degree> <mm3_per_mm> <width> <height> <n> <x y>*n)*count
// Overloads: 0 (Polylines &, no degrees), 1 (Polylines &, degrees), 2 (Polylines &&), 3 (Polylines &&,
// degrees), 4 (Polyline &&, degrees: the first polyline only). All with role erPerimeter.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "libslic3r/ExtrusionEntity.hpp"

using namespace Slic3r;

static uint64_t g_state = 0xE7037ED1A0B428DBULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pts(const Points &p) {
    std::printf(" %zu", p.size());
    for (const Point &q : p) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y()));
}

int main() {
    for (int c = 0; c < 1500; ++c) {
        int overload = c % 5;
        double overhang = double(xs() % 1000) / 100.;
        int curva = int(xs() % 7) - 1;
        double mm3 = double(xs() % 100000) / 1e6;
        float w = float(xs() % 10000) / 1e4f, h = float(xs() % 10000) / 2e4f;
        size_t m = (overload == 4) ? 1 : xs() % 5;
        Polylines pls(m);
        for (Polyline &pl : pls) {
            size_t n = xs() % 5;
            for (size_t i = 0; i < n; ++i) pl.points.emplace_back(coord_t(xs() % 200001) - 100000, coord_t(xs() % 200001) - 100000);
        }
        std::printf("%d", overload); pd(overhang); std::printf(" %d", curva); pd(mm3); pf(w); pf(h); std::printf(" %zu", m);
        for (const Polyline &pl : pls) pts(pl.points);
        ExtrusionPaths dst;
        switch (overload) {
        case 0: extrusion_paths_append(dst, pls, erPerimeter, mm3, w, h); break;
        case 1: extrusion_paths_append(dst, pls, overhang, curva, erPerimeter, mm3, w, h); break;
        case 2: extrusion_paths_append(dst, std::move(pls), erPerimeter, mm3, w, h); break;
        case 3: extrusion_paths_append(dst, std::move(pls), overhang, curva, erPerimeter, mm3, w, h); break;
        default: extrusion_paths_append(dst, std::move(pls.front()), overhang, curva, erPerimeter, mm3, w, h); break;
        }
        std::printf(" -> %zu", dst.size());
        for (const ExtrusionPath &p : dst) { pd(p.overhang_degree); std::printf(" %d", p.curve_degree); pd(p.mm3_per_mm); pf(p.width); pf(p.height); pts(p.polyline.points); }
        std::printf("\n");
    }
    return 0;
}
