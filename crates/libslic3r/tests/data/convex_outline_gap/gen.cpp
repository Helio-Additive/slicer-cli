// Vectors for tests/convex_outline_gap_native_parity.rs: Print.cpp's static `convex_outline_gap` (3749-3761: the
// smallest distance between a vertex of one polygon and an edge of the other, both ways, unscaled) at the pin.
// Print.cpp is included, so its symbols come from this file.
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// One line per case: `<a: n x y ...> <b: n x y ...> <gap as 16 hex digits of its bits>`.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "libslic3r/Print.cpp"

using namespace Slic3r;

static uint64_t g_state = 0xA54FF53A5F1D36F1ull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static Polygon rpoly(coord_t cx, coord_t cy)
{
    int n = 1 + int(lcg() % 7);
    Polygon p;
    for (int i = 0; i < n; ++i)
        p.points.emplace_back(cx + coord_t(lcg() % 20000001) - 10000000, cy + coord_t(lcg() % 20000001) - 10000000);
    return p;
}
static void ppts(const Points &pts)
{
    std::printf(" %d", (int)pts.size());
    for (const Point &p : pts) std::printf(" %lld %lld", (long long)p.x(), (long long)p.y());
}

int main()
{
    for (int c = 0; c < 2000; ++c) {
        Polygon a = rpoly(coord_t(lcg() % 100000000), coord_t(lcg() % 100000000));
        // b near a half of the time, anywhere otherwise
        Polygon b = (lcg() % 2) ? rpoly(a.points.front().x(), a.points.front().y()) : rpoly(coord_t(lcg() % 100000000), coord_t(lcg() % 100000000));
        double gap = convex_outline_gap(a, b);
        uint64_t bits; std::memcpy(&bits, &gap, 8);
        std::printf("%c", 'G'); ppts(a.points); ppts(b.points); std::printf(" %016llx\n", (unsigned long long)bits);
    }
    return 0;
}
