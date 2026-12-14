// Native vectors for tests/spiral_vase_native_parity.rs: the pin's SpiralVaseHelpers of
// GCode/SpiralVase.cpp (distance 12-14, subtract 16-19, add 21-23, scale 25-27, dot 30-32,
// nearest_point_on_line 35-45, nearest_point_on_lines 49-71), compiled with slicer_cli's flags, on
// deterministic float points (G-code coordinates in mm, as process_layer hands them).
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line, every float as its 8 hex digits:
//   h <a.x a.y> <b.x b.y> <c.x c.y> <factor> -> <distance(a,b)> <subtract(a,b)> <add(a,b)>
//       <scale(a,factor)> <dot(a,b)> <nearest_point_on_line(c,a,b): x y dist>
//   l <p.x p.y> <n> <x y>*n -> <found> <x y> <dist>      nearest_point_on_lines, found false before
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "libslic3r/GCode/SpiralVase.cpp"

using namespace Slic3r;
using namespace Slic3r::SpiralVaseHelpers;

static uint64_t g_state = 0x8CB92BA72F3D8DD7ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static double unit() { return double(xs() >> 11) / 9007199254740992.0; }
static float coordf() {
    switch (xs() % 6) {
    case 0: return float(int(xs() % 512)) * 0.125f;           // exactly representable
    case 1: return float(unit() * 2e-3);                       // tiny
    default: return float(unit() * 350. - 25.);
    }
}
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pp(const SpiralVase::SpiralPoint &p) { pf(p.x); pf(p.y); }

int main() {
    for (int i = 0; i < 6000; ++i) {
        SpiralVase::SpiralPoint a(coordf(), coordf());
        SpiralVase::SpiralPoint b = xs() % 10 == 0 ? a : SpiralVase::SpiralPoint(coordf(), coordf());
        if (xs() % 5 == 0) b = SpiralVase::SpiralPoint(a.x + float(unit() * 0.5), a.y - float(unit() * 0.5));
        SpiralVase::SpiralPoint c(coordf(), coordf());
        float factor = float(unit() * 4. - 1.);
        float dist = -1.f;
        SpiralVase::SpiralPoint np = nearest_point_on_line(c, a, b, dist);
        std::printf("h"); pp(a); pp(b); pp(c); pf(factor);
        std::printf(" ->"); pf(distance(a, b)); pp(subtract(a, b)); pp(add(a, b)); pp(scale(a, factor));
        pf(dot(a, b)); pp(np); pf(dist); std::printf("\n");
    }
    for (int i = 0; i < 2000; ++i) {
        SpiralVase::SpiralPoint p(coordf(), coordf());
        auto pts = std::make_shared<std::vector<SpiralVase::SpiralPoint>>();
        size_t n = xs() % 12;
        float cx = coordf(), cy = coordf();
        for (size_t k = 0; k < n; ++k)
            pts->emplace_back(cx + float(unit() * 20. - 10.), cy + float(unit() * 20. - 10.));
        bool found = false;
        float dist = -1.f;
        SpiralVase::SpiralPoint r = nearest_point_on_lines(p, pts, found, dist);
        std::printf("l"); pp(p); std::printf(" %zu", n);
        for (const auto &q : *pts) pp(q);
        std::printf(" -> %d", int(found)); pp(r); pf(dist); std::printf("\n");
    }
    return 0;
}
