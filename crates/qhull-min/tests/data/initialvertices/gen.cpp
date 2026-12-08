// Vectors for crates/qhull-min/tests/initialvertices_native_parity.rs (R1046): poly2_r.c qh_initialvertices (with
// qh_point, random_r.c qh_rand) of qhull 2020.2 as the engine links it (libqhullstatic_r): 800 full-dimensional point
// sets of dimension 2 to 4 and 8 (the qh_INITIALmax branch), the default branch, 'Qs' (ALLpoints) and 'Qr'
// (RANDOMoutside, from a random qh.last_random); after qh_maxmin; joggle off.
// Line: V dim n allpoints randomoutside last_random <coords> = <vertices: id point_offset ...> | <maxpoints after:
//   point offsets, - for NULL> | last_random tempstack_size
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0xD807AA98A3030242ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    static realT pts[60 * 8];
    realT nearzero[8];
    static coordT gm_matrix[9 * 8];
    static coordT *gm_row[9];
    for (int c = 0; c < 800; ++c) {
        qh_zero(qh, stderr);
        int dims[4] = {2, 3, 4, 8};
        int dim = dims[xs() % 4];
        int n = dim + 1 + int(xs() % 40);
        qh->hull_dim = dim;
        qh->NEARzero = nearzero;
        qh->gm_matrix = gm_matrix;
        qh->gm_row = gm_row;
        qh->JOGGLEmax = REALmax;
        int mode = int(xs() % 4);
        qh->ALLpoints = (boolT)(mode == 1);
        qh->RANDOMoutside = (boolT)(mode == 2);
        qh->last_random = 1 + int(xs() % 2000000000);
        qh->num_points = n;
        qh->first_point = pts;
        qh_meminitbuffers(qh, 0, qh_MEMalign, 18, qh_MEMbufsize, qh_MEMinitbuf);
        qh_memsize(qh, (int)sizeof(vertexT)); qh_memsize(qh, (int)sizeof(ridgeT)); qh_memsize(qh, (int)sizeof(mergeT)); qh_memsize(qh, (int)sizeof(facetT));
        int i = (int)sizeof(setT) + (dim - 1) * SETelemsize; qh_memsize(qh, i); qh_memsize(qh, dim * (int)sizeof(coordT)); qh_memsize(qh, i + SETelemsize);
        qh_memsetup(qh);
        qh->vertex_id = 0;
        qh_newvertex(qh, NULL); /* the vertex_tail sentinel takes id 0 */
        for (int p = 0; p < n; ++p)
            for (int k = 0; k < dim; ++k) pts[p * dim + k] = (xs() % 6 == 0) ? double(int(xs() % 5) - 2) : (rd() - 0.5) * 100.;
        std::printf("V %d %d %d %d %d", dim, n, int(qh->ALLpoints), int(qh->RANDOMoutside), qh->last_random);
        for (int k = 0; k < n * dim; ++k) pd(pts[k]);
        setT *maxpoints = qh_maxmin(qh, pts, n, dim);
        setT *vertices = qh_initialvertices(qh, dim, maxpoints, pts, n);
        std::printf(" =");
        vertexT *vertex, **vertexp; FOREACHvertex_(vertices) std::printf(" %u %ld", vertex->id, long(vertex->point - pts));
        std::printf(" |");
        for (int k = 0; k < qh_setsize(qh, maxpoints); ++k) { void *p = SETelem_(maxpoints, k); if (p) std::printf(" %ld", long((realT *)p - pts)); else std::printf(" -"); }
        std::printf(" | %d %d\n", qh->last_random, qh_setsize(qh, qh->qhmem.tempstack));
        qh_settempfree(qh, &vertices);
        qh_settempfree(qh, &maxpoints);
    }
    return 0;
}
