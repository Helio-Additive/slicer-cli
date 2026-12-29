// Native vectors for crates/mcut-min/tests/shewchuk_native_parity.rs: mcut's shewchuk.c
// orient2d / orient3d (the C functions math.cpp's orient2d / orient3d call) from the libmcut.a the
// engine links, on fixed-seed inputs: random points, points exactly and nearly collinear /
// coplanar (moved by a few ulps), integer and dyadic grids, tiny and huge magnitudes. Printed per
// line: "o2" or "o3", the coordinates and the result as hex bits.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o, which
// links mcut/libmcut.a), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>

extern "C" double orient2d(const double *pa, const double *pb, const double *pc);
extern "C" double orient3d(const double *pa, const double *pb, const double *pc, const double *pd);

static uint64_t g_state = 0x5EED5E7C1C0DEULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static double ulps(double x, int k) { for (int i = 0; i < (k < 0 ? -k : k); ++i) x = std::nextafter(x, k < 0 ? -INFINITY : INFINITY); return x; }

static double coord(int mode) {
    switch (mode) {
    case 0: return urand() * 2 - 1;
    case 1: return double(int(lcg() % 21) - 10);
    case 2: return (int(lcg() % 1025) - 512) / 256.0;
    case 3: return (urand() - 0.5) * 1e-12;
    case 4: return (urand() - 0.5) * 1e12;
    default: return urand() * 1000 + 0.1 * (lcg() % 7);
    }
}

int main() {
    for (int t = 0; t < 12000; ++t) {
        int mode = lcg() % 6;
        int deg = lcg() % 4; // 0 random, 1 exactly degenerate (as far as the doubles allow), 2 nudged by ulps, 3 shared points
        if (t % 2 == 0) {
            double p[3][2];
            for (auto &q : p) for (double &c : q) c = coord(mode);
            if (deg >= 1) { // pc on the line pa-pb
                double s = (deg == 3) ? double(lcg() % 3) - 0.5 : urand() * 3 - 1;
                for (int k = 0; k < 2; ++k) p[2][k] = p[0][k] + s * (p[1][k] - p[0][k]);
                if (deg == 2) for (int k = 0; k < 2; ++k) p[2][k] = ulps(p[2][k], int(lcg() % 5) - 2);
                if (deg == 3 && (lcg() & 1)) { p[2][0] = p[0][0]; p[2][1] = p[0][1]; }
            }
            double r = orient2d(p[0], p[1], p[2]);
            std::printf("o2");
            for (auto &q : p) for (double c : q) std::printf(" %llx", bits(c));
            std::printf(" %llx\n", bits(r));
        } else {
            double p[4][3];
            for (auto &q : p) for (double &c : q) c = coord(mode);
            if (deg >= 1) { // pd on the plane pa pb pc
                double s = urand() * 2 - 0.5, u = urand() * 2 - 0.5;
                if (deg == 3) { s = double(lcg() % 3) - 0.5; u = double(lcg() % 2); }
                for (int k = 0; k < 3; ++k) p[3][k] = p[0][k] + s * (p[1][k] - p[0][k]) + u * (p[2][k] - p[0][k]);
                if (deg == 2) for (int k = 0; k < 3; ++k) p[3][k] = ulps(p[3][k], int(lcg() % 5) - 2);
                if (deg == 3 && (lcg() & 1)) for (int k = 0; k < 3; ++k) p[2][k] = p[0][k] + 2.0 * (p[1][k] - p[0][k]);
            }
            double r = orient3d(p[0], p[1], p[2], p[3]);
            std::printf("o3");
            for (auto &q : p) for (double c : q) std::printf(" %llx", bits(c));
            std::printf(" %llx\n", bits(r));
        }
    }
    return 0;
}
