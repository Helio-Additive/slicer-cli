// Vectors for crates/qhull-min/tests/maxsimplex_native_parity.rs (R1046): geom2_r.c qh_maxsimplex (with qh_detsimplex)
// of qhull 2020.2 as the engine links it (libqhullstatic_r), as qh_initialvertices calls it: after qh_maxmin, on an
// empty temporary simplex; 2,000 full-dimensional point sets of dimension 2 to 4 (random, nearly flat with a few points
// off the plane, duplicates, integer grids), 'Qs' sometimes; joggle off (qh.JOGGLEmax REALmax, as "Qt").
// Line: X dim n allpoints <n*dim coords> = <simplex: point offsets in order>
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x923F82A4AB1C5ED5ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    static realT pts[60 * 4];
    realT nearzero[8];
    static coordT gm_matrix[5 * 4];
    static coordT *gm_row[5];
    for (int c = 0; c < 2000; ++c) {
        qh_zero(qh, stderr);
        int dim = 2 + int(xs() % 3);
        int n = dim + 1 + int(xs() % 40);
        qh->hull_dim = dim;
        qh->NEARzero = nearzero;
        qh->gm_matrix = gm_matrix;   /* qh_initqhull_buffers' scratch rows */
        qh->gm_row = gm_row;
        qh->JOGGLEmax = REALmax;
        qh->ALLpoints = (boolT)(xs() % 5 == 0);
        qh_meminitbuffers(qh, 0, qh_MEMalign, 18, qh_MEMbufsize, qh_MEMinitbuf);
        qh_memsize(qh, (int)sizeof(vertexT)); qh_memsize(qh, (int)sizeof(ridgeT)); qh_memsize(qh, (int)sizeof(mergeT)); qh_memsize(qh, (int)sizeof(facetT));
        int i = (int)sizeof(setT) + (dim - 1) * SETelemsize; qh_memsize(qh, i); qh_memsize(qh, dim * (int)sizeof(coordT)); qh_memsize(qh, i + SETelemsize);
        qh_memsetup(qh);
        int kind = int(xs() % 4);
        for (int p = 0; p < n; ++p) {
            for (int k = 0; k < dim; ++k) {
                double v = (rd() - 0.5) * 100.;
                if (kind == 1 && k == dim - 1 && p > dim) v = (rd() - 0.5) * 1e-9;      /* nearly flat */
                if (kind == 2) v = double(int(xs() % 5) - 2);                           /* grid, duplicates */
                pts[p * dim + k] = v;
            }
            if (kind == 3 && p > 0 && xs() % 3 == 0) std::memcpy(pts + p * dim, pts + (p - 1) * dim, dim * sizeof(realT));
        }
        if (kind == 2) { for (int k = 0; k < dim; ++k) for (int p = 0; p <= dim; ++p) pts[p * dim + k] = (p == k + 1) ? 3.0 : 0.0; } /* a full simplex among them */
        std::printf("X %d %d %d", dim, n, int(qh->ALLpoints));
        for (int k = 0; k < n * dim; ++k) pd(pts[k]);
        setT *maxpoints = qh_maxmin(qh, pts, n, dim);
        setT *simplex = qh_settemp(qh, dim + 1);
        qh_maxsimplex(qh, dim, maxpoints, pts, n, &simplex);
        std::printf(" =");
        void *p, **pp; FOREACHsetelement_(void, simplex, p) std::printf(" %ld", long((realT *)p - pts));
        (void)pp;
        std::printf("\n");
        qh_settempfree(qh, &simplex);
        qh_settempfree(qh, &maxpoints);
    }
    return 0;
}
