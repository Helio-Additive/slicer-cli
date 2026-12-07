// Vectors for tests/layer_accessors_native_parity.rs: Layer.hpp's `Layer::id`, `Layer::set_id`, `Layer::bottom_z`
// (158-169) and `zs_from_layers` (411-418) at the pin, on layers made through a subclass (the constructor is
// protected, Layer.hpp 314).
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// One line per list: `<count>` then per layer `<id> <height> <print_z> <slice_z> <new id> | <id()> <id() after
// set_id(new id)> <bottom_z()>`, then `| <zs_from_layers: one float per layer>`; doubles as 16 hex digits of their
// bits, floats as 8.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <memory>
#include "libslic3r/Layer.hpp"

using namespace Slic3r;

struct TestLayer : public Layer
{
    TestLayer(size_t id, coordf_t height, coordf_t print_z, coordf_t slice_z) : Layer(id, nullptr, height, print_z, slice_z) {}
    ~TestLayer() override = default;
};

static uint64_t g_state = 0x510E527FADE682D1ull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static void pd(double v) { uint64_t b; std::memcpy(&b, &v, 8); std::printf(" %016llx", (unsigned long long)b); }
static void pf(float v) { uint32_t b; std::memcpy(&b, &v, 4); std::printf(" %08x", (unsigned)b); }

int main()
{
    for (int c = 0; c < 300; ++c) {
        int count = int(lcg() % 6);
        std::vector<std::unique_ptr<TestLayer>> owned;
        std::vector<Layer*> layers;
        double z = 0.;
        std::printf("%d", count);
        for (int i = 0; i < count; ++i) {
            double height = double(1 + lcg() % 1000) / 1234.567;
            z += height;
            double slice_z = z - 0.5 * height + double(int(lcg() % 3) - 1) / 77777.;
            size_t id = lcg() % 1000, new_id = lcg() % 1000;
            owned.emplace_back(new TestLayer(id, height, z, slice_z));
            Layer *l = owned.back().get();
            layers.push_back(l);
            std::printf(" %d", (int)id); pd(height); pd(z); pd(slice_z); std::printf(" %d |", (int)new_id);
            std::printf(" %d", (int)l->id());
            l->set_id(new_id);
            std::printf(" %d", (int)l->id());
            pd(l->bottom_z());
        }
        std::printf(" |");
        for (float f : zs_from_layers(layers)) pf(f);
        std::printf("\n");
    }
    return 0;
}
