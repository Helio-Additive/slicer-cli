// Native vectors for crates/mcut-min/tests/incircle_native_parity.rs: shewchuk.c's adaptive
// incircle (and incircleadapt through it) from the libmcut.a the engine links, on fixed-seed points:
// random, integer, dyadic, tiny and huge coordinates, points exactly cocircular where the doubles
// allow (on axis-aligned circles through integer points, and Pythagorean triples), nudged by a few
// ulps off the circle, repeated points and collinear triples. Printed as hex bits.
//
// Build with build.sh's compile line and its link line, which links mcut/libmcut.a.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

extern "C" double incircle(const double *pa, const double *pb, const double *pc, const double *pd);

static uint64_t g_state = 0x1C1C1E5EEDULL;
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
    // Pythagorean points on circles of radius 5, 13, 25, 65 (exactly cocircular)
    const int trip[][2] = { { 3, 4 }, { 5, 12 }, { 7, 24 }, { 15, 20 }, { 16, 63 }, { 33, 56 }, { 25, 60 }, { 39, 52 } };
    for (int t = 0; t < 16000; ++t) {
        int mode = lcg() % 6;
        int deg = lcg() % 5; // 0 random, 1 cocircular (Pythagorean), 2 cocircular nudged, 3 repeated point, 4 collinear triple
        double p[4][2];
        for (auto &q : p) for (double &c : q) c = coord(mode);
        if (deg == 1 || deg == 2) {
            double cx = coord(mode % 3), cy = coord(mode % 3), s = (mode == 3) ? 1e-13 : (mode == 4) ? 1e10 : 1.0;
            int r = lcg() % 4; // radius 5, 13, 25, 65 scaled
            for (int k = 0; k < 4; ++k) {
                int a = 0, b = 0;
                int pick = lcg() % 6;
                const int R[4] = { 5, 13, 25, 65 };
                if (pick < 2) { a = (pick == 0) ? R[r] : -R[r]; b = 0; }
                else { const int *tp = trip[(r * 2 + (lcg() % 2)) % 8]; double sc = double(R[r]) / std::sqrt(double(tp[0] * tp[0] + tp[1] * tp[1])); a = int(tp[0] * sc); b = int(tp[1] * sc); if (a * a + b * b != R[r] * R[r]) { a = R[r]; b = 0; } if (lcg() & 1) a = -a; if (lcg() & 1) b = -b; if (lcg() & 1) { int x = a; a = b; b = x; } }
                p[k][0] = cx + a * s;
                p[k][1] = cy + b * s;
            }
            if (deg == 2) for (int k = 0; k < 2; ++k) p[3][k] = ulps(p[3][k], int(lcg() % 7) - 3);
        } else if (deg == 3) {
            int a = lcg() % 4, b = lcg() % 4;
            p[a][0] = p[b][0];
            p[a][1] = p[b][1];
        } else if (deg == 4) {
            double s = urand() * 3 - 1;
            for (int k = 0; k < 2; ++k) p[2][k] = p[0][k] + s * (p[1][k] - p[0][k]);
        }
        double r = incircle(p[0], p[1], p[2], p[3]);
        std::printf("ic");
        for (auto &q : p) for (double c : q) std::printf(" %llx", bits(c));
        std::printf(" %llx\n", bits(r));
    }
    return 0;
}
