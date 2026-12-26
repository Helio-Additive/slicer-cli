// Vectors for tests/need_smooth_speed_native_parity.rs: GCode.cpp's static `need_smooth_speed` (7205-7211: this
// path's smooth_speed exceeds the other's by more than smooth_speed_step, 10) at the pin. GCode.cpp is included, so
// its symbols come from this file.
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// One line per case: `<other smooth_speed> <this smooth_speed> <result>`, doubles as 16 hex digits of their bits.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "libslic3r/GCode.cpp"

using namespace Slic3r;

static uint64_t g_state = 0x9B05688C2B3E6C1Full;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static void pd(double v) { uint64_t b; std::memcpy(&b, &v, 8); std::printf("%016llx ", (unsigned long long)b); }

int main()
{
    for (int c = 0; c < 2000; ++c) {
        ExtrusionPath other(erPerimeter), self(erPerimeter);
        other.smooth_speed = double(lcg() % 40000) / 97.3;
        // near the step half of the time: this = other + 10 + a few ulps or hundredths either way
        if (lcg() % 2) {
            self.smooth_speed = other.smooth_speed + 10.;
            int nudge = int(lcg() % 7) - 3;
            for (int i = 0; i < std::abs(nudge); ++i)
                self.smooth_speed = std::nextafter(self.smooth_speed, nudge > 0 ? 1e300 : -1e300);
        } else {
            self.smooth_speed = double(lcg() % 40000) / 97.3;
        }
        pd(other.smooth_speed); pd(self.smooth_speed);
        std::printf("%d\n", need_smooth_speed(other, self) ? 1 : 0);
    }
    return 0;
}
