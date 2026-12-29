// Vectors for tests/fill_rectilinear_segment_append_native_parity.rs: FillRectilinear.cpp's
// `polygon_segment_append` (84-97) and `polygon_segment_append_reversed` (103-117) at the pin, static functions of
// FillRectilinear.cpp (included here, so its symbols come from this file).
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// One line per case: `<reversed 0/1> <seg1> <seg2> <polygon n x y ...> <out before: n x y ...> | <out after: n x y ...>`.
#include <cstdio>
#include <cstdint>
#include "libslic3r/Fill/FillRectilinear.cpp"

using namespace Slic3r;

static uint64_t g_state = 0x6C8E9CF570932BD5ull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static void ppts(const Points &pts)
{
    std::printf(" %d", (int)pts.size());
    for (const Point &p : pts) std::printf(" %lld %lld", (long long)p.x(), (long long)p.y());
}

int main()
{
    for (int c = 0; c < 2000; ++c) {
        int n = 3 + int(lcg() % 9);
        Polygon poly;
        for (int i = 0; i < n; ++i)
            poly.points.emplace_back(coord_t(lcg() % 2000001) - 1000000, coord_t(lcg() % 2000001) - 1000000);
        Points out;
        int prefix = int(lcg() % 3);
        for (int i = 0; i < prefix; ++i) out.emplace_back(coord_t(lcg() % 1000), coord_t(lcg() % 1000));
        bool reversed = (c % 2) == 1;
        // indices of edge end points: 0..n-1 (an index n would be the end iterator; the forward arm takes it too)
        size_t seg1 = lcg() % size_t(reversed ? n : n + 1);
        size_t seg2 = lcg() % size_t(reversed ? n : n + 1);
        std::printf("%d %d %d", reversed ? 1 : 0, (int)seg1, (int)seg2);
        ppts(poly.points);
        ppts(out);
        if (reversed)
            polygon_segment_append_reversed(out, poly, seg1, seg2);
        else
            polygon_segment_append(out, poly, seg1, seg2);
        std::printf(" |");
        ppts(out);
        std::printf("\n");
    }
    return 0;
}
