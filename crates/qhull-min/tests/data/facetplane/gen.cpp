// Vectors for crates/qhull-min/tests/facetplane_native_parity.rs (R1046): geom_r.c qh_setfacetplane (with
// qh_sethyperplane_det / _gauss, qh_orientoutside, poly_r.c qh_checkflipped, random_r.c qh_randomfactor) of qhull
// 2020.2 as the engine links it (libqhullstatic_r): 3,000 facets of dimension 2 to 5 (dimension 5 by elimination),
// random vertex points (some nearly degenerate), toporient, 'Rn' (with RANDOMa / RANDOMb), 'd' / 'Qu', statistics or
// joggle (the vertex distance pass), a random interior point; qh_initstatistics first.
// Line: P dim top randomdist last_random RANDOMa RANDOMb delaunay upper printstats joggle num_facets DISTround
//   MINdenom MINdenom_1 MINdenom_1_2 MINdenom_2 ANGLEround max_outside <NEARzero> <interior> <points>
//   = <normal> offset upperdelaunay flipped max_outside Wnewvertexmax Zsetplane last_random
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x9BDC06A7C19BF174ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    static realT pts[6 * 5];
    static realT interior[5];
    realT nearzero[8];
    static coordT gm_matrix[7 * 6];
    static coordT *gm_row[7];
    for (int c = 0; c < 3000; ++c) {
        qh_zero(qh, stderr);
        qh_initstatistics(qh);
        int dim = 2 + int(xs() % 4);
        qh->hull_dim = dim;
        qh->normal_size = dim * int(sizeof(coordT));
        qh->NEARzero = nearzero;
        qh->gm_matrix = gm_matrix;
        qh->gm_row = gm_row;
        qh->tracefacet_id = UINT_MAX;
        qh->tracevertex_id = UINT_MAX;
        qh->TRACEdist = REALmax;
        qh_meminitbuffers(qh, 0, qh_MEMalign, 18, qh_MEMbufsize, qh_MEMinitbuf);
        qh_memsize(qh, (int)sizeof(vertexT)); qh_memsize(qh, (int)sizeof(ridgeT)); qh_memsize(qh, (int)sizeof(mergeT)); qh_memsize(qh, (int)sizeof(facetT));
        int i = (int)sizeof(setT) + (dim - 1) * SETelemsize; qh_memsize(qh, i); qh_memsize(qh, qh->normal_size); qh_memsize(qh, i + SETelemsize);
        qh_memsetup(qh);
        boolT top = (boolT)(xs() % 2);
        qh->RANDOMdist = (boolT)(xs() % 5 == 0);
        qh->last_random = 1 + int(xs() % 2000000000);
        qh->RANDOMa = 2.0 * 1e-12 / 2147483646.0;
        qh->RANDOMb = 1.0 - 1e-12;
        qh->DELAUNAY = (boolT)(xs() % 4 == 0);
        qh->UPPERdelaunay = (boolT)(xs() % 2);
        qh->PRINTstatistics = (boolT)(xs() % 4 == 0);
        bool joggle = xs() % 4 == 0;
        qh->JOGGLEmax = joggle ? 1e-6 : REALmax;
        qh->ALLOWrestart = False;
        qh->num_facets = int(xs() % 10);
        qh->DISTround = rd() * 1e-12;
        qh->MINdenom_1 = 2.2250738585072014e-308;
        qh->MINdenom = qh->MINdenom_1 * 100.;
        qh->MINdenom_1_2 = sqrt(qh->MINdenom_1 * dim);
        qh->MINdenom_2 = qh->MINdenom_1_2 * 100.;
        qh->ANGLEround = 1.01 * dim * 2.220446049250313e-16;
        qh->max_outside = (xs() % 2) ? 0.0 : rd() * 1e-12;
        for (int k = 0; k < dim; ++k) nearzero[k] = 80 * 300. * 2.220446049250313e-16 * (k + 1);
        for (int k = 0; k < dim; ++k) interior[k] = (rd() - 0.5) * 10.;
        qh->interior_point = interior;
        for (int k = 0; k < dim * dim; ++k) pts[k] = (xs() % 6 == 0) ? double(int(xs() % 5) - 2) : (rd() - 0.5) * 100.;
        if (xs() % 5 == 0) for (int k = 0; k < dim; ++k) pts[(dim - 1) * dim + k] = pts[k] + (rd() - 0.5) * 1e-10;
        qh->facet_id = qh->vertex_id = 0;
        facetT *facet = qh_newfacet(qh);
        facet->toporient = top;
        facet->vertices = qh_setnew(qh, dim);
        for (int v = 0; v < dim; ++v) qh_setappend(qh, &facet->vertices, qh_newvertex(qh, pts + v * dim));
        std::printf("P %d %d %d %d", dim, int(top), int(qh->RANDOMdist), qh->last_random); pd(qh->RANDOMa); pd(qh->RANDOMb);
        std::printf(" %d %d %d %d %d", int(qh->DELAUNAY), int(qh->UPPERdelaunay), int(qh->PRINTstatistics), int(joggle), qh->num_facets);
        pd(qh->DISTround); pd(qh->MINdenom); pd(qh->MINdenom_1); pd(qh->MINdenom_1_2); pd(qh->MINdenom_2); pd(qh->ANGLEround); pd(qh->max_outside);
        for (int k = 0; k < dim; ++k) pd(nearzero[k]);
        for (int k = 0; k < dim; ++k) pd(interior[k]);
        for (int k = 0; k < dim * dim; ++k) pd(pts[k]);
        qh_setfacetplane(qh, facet);
        std::printf(" =");
        for (int k = 0; k < dim; ++k) pd(facet->normal[k]);
        pd(facet->offset); std::printf(" %d %d", int(facet->upperdelaunay), int(facet->flipped));
        pd(qh->max_outside); pd(qh->qhstat.stats[Wnewvertexmax].r); std::printf(" %d %d\n", qh->qhstat.stats[Zsetplane].i, qh->last_random);
    }
    return 0;
}
