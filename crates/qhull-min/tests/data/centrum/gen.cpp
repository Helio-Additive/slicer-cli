// Vectors for crates/qhull-min/tests/centrum_native_parity.rs (R1046): geom_r.c qh_getcenter, qh_getcentrum (with
// qh_distplane, qh_projectpoint) of qhull 2020.2 as the engine links it (libqhullstatic_r): 3,000 facets of dimension
// 2 to 5 with 2 to 8 vertices on random points, random normals and offsets.
// Line: F dim nv <offset> <normal> <nv points> = <center> | <centrum>
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x80DEB1FE9BDC06A7ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    static realT pts[8 * 5];
    for (int c = 0; c < 3000; ++c) {
        qh_zero(qh, stderr);
        int dim = 2 + int(xs() % 4);
        int nv = 2 + int(xs() % 7);
        qh->hull_dim = dim;
        qh->normal_size = dim * int(sizeof(coordT));
        qh_meminitbuffers(qh, 0, qh_MEMalign, 18, qh_MEMbufsize, qh_MEMinitbuf);
        qh_memsize(qh, (int)sizeof(vertexT)); qh_memsize(qh, (int)sizeof(ridgeT)); qh_memsize(qh, (int)sizeof(mergeT)); qh_memsize(qh, (int)sizeof(facetT));
        int i = (int)sizeof(setT) + (dim - 1) * SETelemsize; qh_memsize(qh, i); qh_memsize(qh, qh->normal_size); qh_memsize(qh, i + SETelemsize);
        qh_memsetup(qh);
        for (int k = 0; k < nv * dim; ++k) pts[k] = (xs() % 5 == 0) ? double(int(xs() % 7) - 3) : (rd() - 0.5) * 100.;
        facetT *facet = qh_newfacet(qh);
        facet->normal = (coordT *)qh_memalloc(qh, qh->normal_size);
        for (int k = 0; k < dim; ++k) facet->normal[k] = rd() - 0.5;
        facet->offset = (rd() - 0.5) * 50.;
        facet->vertices = qh_setnew(qh, nv);
        for (int v = 0; v < nv; ++v) qh_setappend(qh, &facet->vertices, qh_newvertex(qh, pts + v * dim));
        std::printf("F %d %d", dim, nv); pd(facet->offset);
        for (int k = 0; k < dim; ++k) pd(facet->normal[k]);
        for (int k = 0; k < nv * dim; ++k) pd(pts[k]);
        pointT *center = qh_getcenter(qh, facet->vertices);
        pointT *centrum = qh_getcentrum(qh, facet);
        std::printf(" =");
        for (int k = 0; k < dim; ++k) pd(center[k]);
        std::printf(" |");
        for (int k = 0; k < dim; ++k) pd(centrum[k]);
        std::printf("\n");
    }
    return 0;
}
