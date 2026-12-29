// Vectors for crates/qhull-min/tests/initialhull_native_parity.rs (R1047): poly2_r.c qh_initialhull (with
// qh_resetlists, qh_checkpolygon / qh_checklists / qh_checkfacet / qh_checkvertex, qh_checkconvex, poly_r.c qh_pointid)
// of qhull 2020.2 as the engine links it (libqhullstatic_r), run as qh_initbuild runs it: qh_maxmin, qh_detroundoff,
// qh_initialvertices, qh_initialhull, on 1,500 full-dimensional point sets of dimension 2 to 5, with "Qt"'s default
// premerge ('C-0': MERGING, PREmerge, ZEROcentrum, CENTERtype qh_AScentrum) or without merging, 'Po' and 'Q10'
// sometimes; joggle off.
// Line: I dim n merging forceoutput nonarrow <coords> = facets: (id toporient flipped newfacet normal offset |
//   vertices | neighbors | center or -) ... # vertices: (id newfacet visitid seen) ... # interior | facet_next
//   newfacet_list visible_list NARROWhull vertex_visit visit_id Zprocessed max_outside Wnewvertexmax DISTround
//   num_facets num_vertices options
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x3956C25BF348B538ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static long fid(facetT *f) { return f ? long(f->id) : -1; }
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    static realT pts[40 * 5];
    realT nearzero[8];
    static coordT gm_matrix[7 * 6];
    static coordT *gm_row[7];
    for (int c = 0; c < 1500; ++c) {
        qh_zero(qh, stderr);
        qh_initstatistics(qh);
        int dim = 2 + int(xs() % 4);
        int n = dim + 1 + int(xs() % 30);
        qh->hull_dim = dim;
        qh->normal_size = dim * int(sizeof(coordT));
        qh->NEARzero = nearzero;
        qh->gm_matrix = gm_matrix;
        qh->gm_row = gm_row;
        qh->JOGGLEmax = REALmax;
        qh->premerge_cos = qh->postmerge_cos = REALmax;
        qh->MINvisible = qh->MAXcoplanar = REALmax;
        qh->MINdenom_1 = fmax_(1.0 / REALmax, REALmin);
        qh->TRACEdist = REALmax;
        qh->tracefacet_id = UINT_MAX;
        qh->tracevertex_id = UINT_MAX;
        int merging = int(xs() % 3 != 0);
        qh->MERGING = qh->PREmerge = qh->ZEROcentrum = (boolT)merging;
        qh->CENTERtype = merging ? qh_AScentrum : qh_ASnone;
        qh->FORCEoutput = (boolT)(xs() % 5 == 0);
        qh->NOnarrow = (boolT)(xs() % 5 == 0);
        qh->num_points = n;
        qh->first_point = pts;
        qh->qhull_options[0] = 0;
        qh_meminitbuffers(qh, 0, qh_MEMalign, 18, qh_MEMbufsize, qh_MEMinitbuf);
        qh_memsize(qh, (int)sizeof(vertexT)); qh_memsize(qh, (int)sizeof(ridgeT)); qh_memsize(qh, (int)sizeof(mergeT)); qh_memsize(qh, (int)sizeof(facetT));
        int i = (int)sizeof(setT) + (dim - 1) * SETelemsize; qh_memsize(qh, i); qh_memsize(qh, qh->normal_size); qh_memsize(qh, i + SETelemsize);
        qh_memsetup(qh);
        for (int k = 0; k < n * dim; ++k) pts[k] = (xs() % 6 == 0) ? double(int(xs() % 5) - 2) : (rd() - 0.5) * 100.;
        for (int k = 0; k < dim; ++k) for (int p = 0; p <= dim; ++p) pts[p * dim + k] = (p == k + 1) ? 7.0 + rd() : rd() * 0.5; /* a full simplex among them */
        std::printf("I %d %d %d %d %d", dim, n, merging, int(qh->FORCEoutput), int(qh->NOnarrow));
        for (int k = 0; k < n * dim; ++k) pd(pts[k]);
        qh->facet_id = qh->vertex_id = qh->ridge_id = 0;
        qh->visit_id = qh->vertex_visit = 0;
        qh->facet_list = qh->newfacet_list = qh->facet_tail = qh_newfacet(qh);
        qh->num_facets = qh->num_vertices = qh->num_visible = 0;
        qh->vertex_list = qh->newvertex_list = qh->vertex_tail = qh_newvertex(qh, NULL);
        setT *maxpoints = qh_maxmin(qh, pts, n, dim);
        qh_detroundoff(qh);
        setT *vertices = qh_initialvertices(qh, dim, maxpoints, pts, n);
        qh_initialhull(qh, vertices);
        std::printf(" =");
        for (facetT *f = qh->facet_list; f && f->next; f = f->next) {
            std::printf(" %ld %d %d %d", fid(f), int(f->toporient), int(f->flipped), int(f->newfacet));
            for (int k = 0; k < dim; ++k) pd(f->normal[k]);
            pd(f->offset); std::printf(" |");
            vertexT *vertex, **vertexp; FOREACHvertex_(f->vertices) std::printf(" %u", vertex->id);
            std::printf(" |");
            facetT *neighbor, **neighborp; FOREACHneighbor_(f) std::printf(" %ld", fid(neighbor));
            std::printf(" |");
            if (f->center) { for (int k = 0; k < dim; ++k) pd(f->center[k]); } else std::printf(" -");
            std::printf(" ;");
        }
        std::printf(" #");
        for (vertexT *v = qh->vertex_list; v && v->next; v = v->next) std::printf(" %u %d %u %d", v->id, int(v->newfacet), v->visitid, int(v->seen));
        std::printf(" #");
        for (int k = 0; k < dim; ++k) pd(qh->interior_point[k]);
        std::printf(" | %ld %ld %ld %d %u %u %d", fid(qh->facet_next), fid(qh->newfacet_list), fid(qh->visible_list), int(qh->NARROWhull), qh->vertex_visit, qh->visit_id, qh->qhstat.stats[Zprocessed].i);
        pd(qh->max_outside); pd(qh->qhstat.stats[Wnewvertexmax].r); pd(qh->DISTround);
        std::printf(" %d %d ", qh->num_facets, qh->num_vertices);
        for (const char *s = qh->qhull_options; *s; ++s) std::printf("%02x", (unsigned char)*s);
        std::printf("\n");
        qh_settempfree(qh, &vertices);
        qh_settempfree(qh, &maxpoints);
    }
    return 0;
}
