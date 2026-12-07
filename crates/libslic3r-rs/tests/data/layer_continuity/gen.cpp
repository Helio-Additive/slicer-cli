// Vectors for tests/layer_continuity_native_parity.rs: Layer.cpp's perimeter continuity helpers at the pin,
// `ContinuitiousDistancer::to_lines` (446-454) and `get_node_continuity_rang_limit` (458-467), which live in Layer.cpp
// only (a local class and a static function): Layer.cpp is included, so its symbols come from this file.
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// Lines: `T <n> <x y>* | <line count> <ax ay bx by>*` (to_lines) and
//        `W <n> <width>* <prev_pt_idx> <limit as 16 hex digits of its bits>` (get_node_continuity_rang_limit).
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "libslic3r/Layer.cpp"

using namespace Slic3r;

static uint64_t g_state = 0xDA3E39CB94B95BDBull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}

int main()
{
    for (int c = 0; c < 300; ++c) {
        int n = c < 4 ? c : int(lcg() % 12);
        Points pts;
        for (int i = 0; i < n; ++i)
            pts.emplace_back(coord_t(lcg() % 4000001) - 2000000, coord_t(lcg() % 4000001) - 2000000);
        ContinuitiousDistancer distancer(pts);
        Lines lines = distancer.to_lines(pts);
        std::printf("T %d", n);
        for (const Point &p : pts) std::printf(" %lld %lld", (long long)p.x(), (long long)p.y());
        std::printf(" | %d", (int)lines.size());
        for (const Line &l : lines)
            std::printf(" %lld %lld %lld %lld", (long long)l.a.x(), (long long)l.a.y(), (long long)l.b.x(), (long long)l.b.y());
        std::printf("\n");
    }
    for (int c = 0; c < 600; ++c) {
        int n = 1 + int(lcg() % 8);
        std::vector<coord_t> widths;
        for (int i = 0; i < n; ++i) widths.push_back(coord_t(lcg() % 2000000) - (lcg() % 4 == 0 ? 1000000 : 0));
        int idx = int(lcg() % (n + 4)) - 2;
        double limit = get_node_continuity_rang_limit(widths, idx);
        uint64_t b; std::memcpy(&b, &limit, 8);
        std::printf("W %d", n);
        for (coord_t w : widths) std::printf(" %lld", (long long)w);
        std::printf(" %d %016llx\n", idx, (unsigned long long)b);
    }
    return 0;
}
