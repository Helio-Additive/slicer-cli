// Vectors for tests/layer_height_texture_native_parity.rs: Slicing.cpp's `generate_layer_height_texture` (887-985) at
// the pin: the RGBA cells of the 0th level and, when asked, of the 2nd level of detail, and the cell count.
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// One line per case: `<rows> <cols> <lod2> <layer_height> <min_layer_height> <max_layer_height> <object_print_z_min>
// <object_print_z_max> <value count> <layer values>* | <ncells> <buffer as hex bytes, rows * cols * (lod2 ? 5 : 4)>`;
// doubles as 16 hex digits of their bits. The buffer starts zeroed.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include "libslic3r/Slicing.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x1F83D9ABFB41BD6Bull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static void pd(double v) { uint64_t b; std::memcpy(&b, &v, 8); std::printf(" %016llx", (unsigned long long)b); }

int main()
{
    for (int c = 0; c < 240; ++c) {
        int rows = 4 + int(lcg() % 21), cols = 4 + int(lcg() % 21);
        bool lod2 = (lcg() % 2) == 1;
        SlicingParameters sp;
        sp.min_layer_height = double(5 + lcg() % 100) / 1000.3;
        sp.max_layer_height = sp.min_layer_height + double(lcg() % 300) / 999.1;
        sp.layer_height = (lcg() % 5 == 0) ? sp.min_layer_height : sp.min_layer_height + (sp.max_layer_height - sp.min_layer_height) * double(lcg() % 1000) / 1000.;
        sp.object_print_z_min = double(lcg() % 1000) / 1001.;
        // every other object short (a few minimum layer heights), so the 2nd level's cells fit in it
        sp.object_print_z_max = sp.object_print_z_min + ((c % 2) ? sp.min_layer_height * double(1 + lcg() % 12) + double(lcg() % 100) / 1e5
                                                                 : double(1 + lcg() % 4000) / 97.1);
        double height = sp.object_print_z_height();
        std::vector<coordf_t> layers;
        double z = 0.;
        while (z < height && layers.size() < 4000) {
            double h = sp.min_layer_height + (sp.max_layer_height - sp.min_layer_height) * double(lcg() % 1000) / 999.;
            double hi = std::min(z + h, height);
            if (hi <= z) break;
            layers.push_back(z);
            layers.push_back(hi);
            z = hi;
        }
        // The 2nd level only where its cells stay inside it (Slicing.cpp 905-906 asserts it; the GUI sizes the
        // texture so): the last cell's row below rows / 2.
        {
            int ncells  = std::min((cols - 1) * rows, int(ceil(16. * (height / sp.min_layer_height))));
            int ncells1 = ncells / 2, cols1 = cols / 2;
            if (ncells1 < 1 || (ncells1 - 1) / (cols1 - 1) >= rows / 2)
                lod2 = false;
        }
        std::vector<unsigned char> data(size_t(rows) * cols * (lod2 ? 5 : 4), 0);
        int ncells = generate_layer_height_texture(sp, layers, data.data(), rows, cols, lod2);
        std::printf("%d %d %d", rows, cols, lod2 ? 1 : 0);
        pd(sp.layer_height); pd(sp.min_layer_height); pd(sp.max_layer_height); pd(sp.object_print_z_min); pd(sp.object_print_z_max);
        std::printf(" %d", (int)layers.size());
        for (double v : layers) pd(v);
        std::printf(" | %d ", ncells);
        for (unsigned char b : data) std::printf("%02x", b);
        std::printf("\n");
    }
    return 0;
}
