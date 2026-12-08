// Vectors for crates/qhull-min/tests/angle_native_parity.rs (R1046): geom_r.c qh_getangle (dimension 2 to 9, 'Rn' in one
// case in four) and geom2_r.c qh_crossproduct (3-d) of qhull 2020.2 as the engine links it (libqhullstatic_r), on
// random vectors (zeros and exact cancellations among them).
// A dim randomdist last_random RANDOMfactor <v1> <v2> = angle last_random
// C <a> <b> = <a x b>
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x550C7DC372BE5D74ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static double comp() { int k = int(xs() % 6); return k == 0 ? 0.0 : k == 1 ? -0.0 : k == 2 ? double(int(xs() % 5) - 2) : rd() - 0.5; }
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    for (int c = 0; c < 4000; ++c) {
        qh_zero(qh, stderr);
        int dim = 2 + int(xs() % 8);
        qh->hull_dim = dim;
        qh->RANDOMdist = (boolT)(xs() % 4 == 0);
        qh->last_random = 1 + int(xs() % 2000000000);
        qh->RANDOMfactor = rd() * 1e-9;
        realT a[9], b[9];
        for (int k = 0; k < dim; ++k) { a[k] = comp(); b[k] = comp(); }
        std::printf("A %d %d %d", dim, int(qh->RANDOMdist), qh->last_random); pd(qh->RANDOMfactor);
        for (int k = 0; k < dim; ++k) pd(a[k]);
        for (int k = 0; k < dim; ++k) pd(b[k]);
        realT ang = qh_getangle(qh, a, b);
        std::printf(" ="); pd(ang); std::printf(" %d\n", qh->last_random);
    }
    for (int c = 0; c < 3000; ++c) {
        realT a[3], b[3], r[3];
        for (int k = 0; k < 3; ++k) { a[k] = comp(); b[k] = comp(); }
        qh_crossproduct(3, a, b, r);
        std::printf("C"); for (int k = 0; k < 3; ++k) pd(a[k]); for (int k = 0; k < 3; ++k) pd(b[k]);
        std::printf(" ="); for (int k = 0; k < 3; ++k) pd(r[k]); std::printf("\n");
    }
    return 0;
}
