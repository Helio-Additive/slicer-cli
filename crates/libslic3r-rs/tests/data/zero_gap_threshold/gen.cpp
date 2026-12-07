// Vectors for tests/zero_gap_threshold_native_parity.rs: PrintObject.cpp's `zero_gap_threshold_rad` (658-663: the
// support threshold angle + 1 when positive, else 0, at most 89 degrees, in radians) at the pin. The function is in
// PrintObject.cpp's anonymous namespace: PrintObject.cpp is included, so its symbols come from this file.
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// One line per angle: `<support_threshold_angle> <result as 16 hex digits of its bits>`.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "libslic3r/PrintObject.cpp"

using namespace Slic3r;

int main()
{
    for (int angle = -10; angle <= 120; ++angle) {
        PrintObjectConfig config;
        config.support_threshold_angle.value = angle;
        double r = zero_gap_threshold_rad(config);
        uint64_t b; std::memcpy(&b, &r, 8);
        std::printf("%d %016llx\n", angle, (unsigned long long)b);
    }
    return 0;
}
