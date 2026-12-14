// Vectors for tests/g_code_editor_cooling_line_native_parity.rs: the pin's CoolingLine methods (GCodeEditor.hpp 71-103:
// the three `adjustable` overloads, total_time, total_length, total_time_max) on deterministic lines.
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line in place
// of main.cpp.o. Usage: gen > vectors.txt
#include "libslic3r/GCode/GCodeEditor.hpp"
#include <cstdio>
#include <cstdint>
#include <cstring>

using namespace Slic3r;
static uint64_t s = 0x9E3779B97F4A7C15ULL;
static uint32_t lcg() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(s >> 33); }
static float rf() { return float(lcg() % 1000) / 37.f; }
static unsigned fb(float f) { unsigned u; std::memcpy(&u, &f, 4); return u; }

int main()
{
    const unsigned bits[] = { CoolingLine::TYPE_ADJUSTABLE, CoolingLine::TYPE_EXTERNAL_PERIMETER, CoolingLine::TYPE_FIRST_INTERNAL_PERIMETER,
                              CoolingLine::TYPE_G1, CoolingLine::TYPE_INTERNAL_PERIMETER };
    for (int i = 0; i < 1800; ++i) {
        unsigned type = 0;
        for (unsigned b : bits) if (lcg() % 2) type |= b;
        CoolingLine l(type, 0, 0);
        l.time = rf(); l.time_max = (lcg() % 4 == 0) ? l.time : rf();
        l.adjustable_time = rf(); l.adjustable_time_max = (lcg() % 4 == 0) ? l.adjustable_time : rf();
        l.non_adjustable_time = rf(); l.adjustable_length = rf(); l.non_adjustable_length = rf();
        unsigned feat = lcg() % 4;
        bool ext = lcg() % 2;
        printf("%u %08x %08x %08x %08x %08x %08x %08x %u %d %d %d %d %08x %08x %08x\n", type, fb(l.time), fb(l.time_max),
               fb(l.adjustable_time), fb(l.adjustable_time_max), fb(l.non_adjustable_time), fb(l.adjustable_length),
               fb(l.non_adjustable_length), feat, int(ext), int(l.adjustable(ext)), int(l.adjustable()),
               int(l.adjustable(static_cast<AdjustableFeatureType>(feat))), fb(l.total_time()), fb(l.total_length()), fb(l.total_time_max()));
    }
    return 0;
}
