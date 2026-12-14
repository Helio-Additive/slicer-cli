// Vectors for tests/slicing_layer_height_limits_native_parity.rs: Slicing.cpp's layer height limits of a nozzle at
// the pin, the inline `min_layer_height_from_nozzle` / `max_layer_height_from_nozzle` over a PrintConfig (31-45) and
// `Slicing::min_layer_height_from_nozzle` / `Slicing::max_layer_height_from_nozzle` over a DynamicPrintConfig (48-61).
// Slicing.cpp is included to reach the inline functions; its symbols then come from this file, not the library.
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// One line per case: `<n> <min_layer_height>*n <max_layer_height>*n <nozzle_diameter>*n` then per nozzle index
// 1..n `<inline min> <inline max> <Slicing::min> <Slicing::max>`, doubles as 16 hex digits of their bits.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "libslic3r/Slicing.cpp"

using namespace Slic3r;

static uint64_t g_state = 0x853C49E6748FEA9Bull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static void pd(double v) { uint64_t b; std::memcpy(&b, &v, 8); std::printf(" %016llx", (unsigned long long)b); }
// 0 a fifth of the time (the defaults' arm), otherwise a height from 0.001 to 1.2 mm in odd steps
static double rheight() { return (lcg() % 5) == 0 ? 0. : double(1 + lcg() % 1200) / 1000.3; }

int main()
{
    for (int c = 0; c < 1000; ++c) {
        int n = 1 + int(lcg() % 3);
        std::vector<double> mins, maxs, nozzles;
        for (int i = 0; i < n; ++i) mins.push_back(rheight());
        for (int i = 0; i < n; ++i) maxs.push_back(rheight());
        for (int i = 0; i < n; ++i) nozzles.push_back(double(1 + lcg() % 1000) / 999.7);
        PrintConfig pc;
        pc.min_layer_height.values = mins;
        pc.max_layer_height.values = maxs;
        pc.nozzle_diameter.values = nozzles;
        DynamicPrintConfig dc;
        dc.set_key_value("min_layer_height", new ConfigOptionFloatsNullable(mins));
        dc.set_key_value("max_layer_height", new ConfigOptionFloatsNullable(maxs));
        dc.set_key_value("nozzle_diameter", new ConfigOptionFloatsNullable(nozzles));
        std::printf("%d", n);
        for (double v : mins) pd(v);
        for (double v : maxs) pd(v);
        for (double v : nozzles) pd(v);
        for (int idx = 1; idx <= n; ++idx) {
            pd(min_layer_height_from_nozzle(pc, idx));
            pd(max_layer_height_from_nozzle(pc, idx));
            pd(Slicing::min_layer_height_from_nozzle(dc, idx));
            pd(Slicing::max_layer_height_from_nozzle(dc, idx));
        }
        std::printf("\n");
    }
    return 0;
}
