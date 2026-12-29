// Vectors for tests/g_code_editor_aux_fan_native_parity.rs: the pin's static calc_aux_fan_speed
// (GCodeEditor.cpp 363-375) on deterministic inputs.
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line in place
// of main.cpp.o. Usage: gen > vectors.txt
#include "libslic3r/GCode/GCodeEditor.cpp"
#include <cstdio>
#include <cstdint>

static uint64_t s = 0x2545F4914F6CDD1DULL;
static uint32_t lcg() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(s >> 33); }

int main()
{
    int n = 0;
    for (int i = 0; i < 6000; ++i) {
        size_t layer_id = lcg() % 80;
        int target = int(lcg() % 101);
        int initial = int(lcg() % 101);
        int initial_layers = int(lcg() % 8);
        int full_speed_layer = int(lcg() % 50);
        if (i % 7 == 0) full_speed_layer = initial_layers;
        int r = Slic3r::calc_aux_fan_speed(layer_id, target, initial, initial_layers, full_speed_layer);
        printf("%zu %d %d %d %d %d\n", layer_id, target, initial, initial_layers, full_speed_layer, r);
        ++n;
    }
    fprintf(stderr, "%d cases\n", n);
    return 0;
}
