// Vectors for tests/shortest_path_flip_native_parity.rs: ShortestPath.cpp's `FlipEdge::flip` (1272-1278) and
// `ConnectionCost::flip` (1280-1286) at the pin, local structs of ShortestPath.cpp (included here, so its symbols come
// from this file).
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// Lines (doubles as 16 hex digits of their bits): `E <p1x> <p1y> <p2x> <p2y> <source_index> <flips> | <p1x> <p1y>
// <p2x> <p2y> <source_index>` and `C <cost> <cost_flipped> <flips> | <cost> <cost_flipped>`, after `flips` calls.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "libslic3r/ShortestPath.cpp"

using namespace Slic3r;

static uint64_t g_state = 0x9FB21C651E98DF25ull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static double rd() { return (double(lcg()) - 2147483648.) / 1000.7; }
static void pd(double v) { uint64_t b; std::memcpy(&b, &v, 8); std::printf(" %016llx", (unsigned long long)b); }

int main()
{
    for (int c = 0; c < 300; ++c) {
        FlipEdge e(Vec2d(rd(), rd()), Vec2d(rd(), rd()), size_t(lcg() % 1000));
        int flips = int(lcg() % 4);
        std::printf("E"); pd(e.p1.x()); pd(e.p1.y()); pd(e.p2.x()); pd(e.p2.y()); std::printf(" %d %d |", (int)e.source_index, flips);
        for (int i = 0; i < flips; ++i) e.flip();
        pd(e.p1.x()); pd(e.p1.y()); pd(e.p2.x()); pd(e.p2.y()); std::printf(" %d\n", (int)e.source_index);
    }
    for (int c = 0; c < 300; ++c) {
        ConnectionCost k(rd(), rd());
        int flips = int(lcg() % 4);
        std::printf("C"); pd(k.cost); pd(k.cost_flipped); std::printf(" %d |", flips);
        for (int i = 0; i < flips; ++i) k.flip();
        pd(k.cost); pd(k.cost_flipped); std::printf("\n");
    }
    return 0;
}
