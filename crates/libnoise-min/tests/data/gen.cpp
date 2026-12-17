// Writes noise.txt: what libnoise's four modules of fuzzy skin return at random points.
// c++ -std=c++17 -O2 -I<prefix>/include gen.cpp <prefix>/lib/liblibnoise_static.a -o gen && ./gen > noise.txt
// One line per point: module, scale, octaves, persistence, x, y, z, value; the numbers as the bits of a double.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include "libnoise/noise.h"

static unsigned long long bits(double v) { uint64_t b; memcpy(&b, &v, 8); return b; }

int main()
{
    std::mt19937 rng(7);
    auto u = [&](double a, double b) { return a + (b - a) * (rng() / 4294967296.0); };
    for (int i = 0; i < 1200; ++i) {
        int kind = i % 4, octaves = 1 + rng() % 10;
        double scale = i % 3 ? u(0.1, 5) : u(0.1, 500), persistence = u(0.01, 1);
        double range = i % 5 ? 300 : 1e8;
        double x = u(-range, range), y = u(-range, range), z = i % 7 ? u(0, 300) : 0.;
        noise::module::Perlin p; noise::module::Billow b; noise::module::RidgedMulti r; noise::module::Voronoi v;
        noise::module::Module *m;
        if (kind == 0) { p.SetFrequency(1 / scale); p.SetOctaveCount(octaves); p.SetPersistence(persistence); m = &p; }
        else if (kind == 1) { b.SetFrequency(1 / scale); b.SetOctaveCount(octaves); b.SetPersistence(persistence); m = &b; }
        else if (kind == 2) { r.SetFrequency(1 / scale); r.SetOctaveCount(octaves); m = &r; }
        else { v.SetFrequency(1 / scale); v.SetDisplacement(1.0); m = &v; }
        printf("%d %llx %d %llx %llx %llx %llx %llx\n", kind, bits(scale), octaves, bits(persistence), bits(x), bits(y), bits(z), bits(m->GetValue(x, y, z)));
    }
}
