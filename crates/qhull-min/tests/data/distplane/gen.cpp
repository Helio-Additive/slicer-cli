// Vectors for crates/qhull-min/tests/distplane_native_parity.rs (R1046): geom_r.c qh_distplane of qhull 2020.2 as the
// engine links it (libqhullstatic_r): 3,000 distances in dimension 2 to 10 (the unrolled cases 2-8 and the loop), from
// random normals and offsets; 'Rn' (qh_rand from a random qh.last_random) in one case in four.
// Line: D dim randomdist last_random RANDOMfactor MAXabs_coord offset <normal> <point> = dist last_random
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x243185BE550C7DC3ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    for (int c = 0; c < 3000; ++c) {
        qh_zero(qh, stderr);
        int dim = 2 + int(xs() % 9);
        qh->hull_dim = dim;
        qh->RANDOMdist = (boolT)(xs() % 4 == 0);
        qh->last_random = 1 + int(xs() % 2000000000);
        qh->RANDOMfactor = rd() * 1e-9;
        qh->MAXabs_coord = rd() * 1000.;
        static coordT normal[10], point[10];
        static facetT facet;
        std::memset(&facet, 0, sizeof(facet));
        facet.normal = normal;
        facet.offset = (rd() - 0.5) * 200.;
        for (int k = 0; k < dim; ++k) { normal[k] = rd() - 0.5; point[k] = (xs() % 6 == 0) ? 0.0 : (rd() - 0.5) * 300.; }
        std::printf("D %d %d %d", dim, int(qh->RANDOMdist), qh->last_random); pd(qh->RANDOMfactor); pd(qh->MAXabs_coord); pd(facet.offset);
        for (int k = 0; k < dim; ++k) pd(normal[k]);
        for (int k = 0; k < dim; ++k) pd(point[k]);
        realT dist;
        qh_distplane(qh, point, &facet, &dist);
        std::printf(" ="); pd(dist); std::printf(" %d\n", qh->last_random);
    }
    return 0;
}
