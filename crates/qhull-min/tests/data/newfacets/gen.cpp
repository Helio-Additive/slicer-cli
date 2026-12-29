// Vectors for crates/qhull-min/tests/newfacets_native_parity.rs (R1047): poly2_r.c qh_makenewfacets (with poly_r.c
// qh_makenew_simplicial, qh_makenew_nonsimplicial, qh_makenewfacet, qh_facetintersect) of qhull 2020.2 as the engine
// links it (libqhullstatic_r), after qh_nextfurthest and qh_findhorizon on the initial hull, on 1,500 point sets of
// dimension 2 to 5 with the options of horizon/gen.cpp.
// Line: N ... (as horizon/gen.cpp's H) <coords> = furthest point id, apex id (or "none") # facets: (id visible newfacet
//   toporient mergehorizon f-as-facet | vertices (set order) | neighbors (set order to qh_setsize, -1 for NULL)) ...
//   # vertices: (id newfacet) ... # newfacet_list newvertex_list NEWfacets num_facets num_vertices visit_id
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
    static realT pts[60 * 5];
    for (int c = 0; c < 1500; ++c) {
        qh_zero(qh, stderr);
        qh_initstatistics(qh);
        int dim = 2 + int(xs() % 4);
        int n = dim + 1 + int(xs() % 55);
        qh->hull_dim = dim;
        qh->input_dim = dim;
        qh->normal_size = dim * int(sizeof(coordT));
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
        qh->KEEPcoplanar = (boolT)(xs() % 3 == 0);
        qh->KEEPinside = (boolT)(xs() % 6 == 0);
        qh->BESToutside = (boolT)(xs() % 6 == 0);
        qh->PICKfurthest = (boolT)(xs() % 5 == 0);
        qh->RANDOMoutside = (boolT)(xs() % 5 == 0);
        qh->VIRTUALmemory = (boolT)(xs() % 6 == 0);
        qh->last_random = 1 + int(xs() % 2000000000);
        qh->num_points = n;
        qh->first_point = pts;
        qh->qhull_options[0] = 0;
        qh_meminitbuffers(qh, 0, qh_MEMalign, 18, qh_MEMbufsize, qh_MEMinitbuf);
        qh_memsize(qh, (int)sizeof(vertexT)); qh_memsize(qh, (int)sizeof(ridgeT)); qh_memsize(qh, (int)sizeof(mergeT)); qh_memsize(qh, (int)sizeof(facetT));
        int i = (int)sizeof(setT) + (dim - 1) * SETelemsize; qh_memsize(qh, i); qh_memsize(qh, qh->normal_size); qh_memsize(qh, i + SETelemsize);
        qh_memsetup(qh);
        qh_initqhull_buffers(qh);
        for (int k = 0; k < n * dim; ++k) pts[k] = (xs() % 6 == 0) ? double(int(xs() % 5) - 2) : (rd() - 0.5) * 100.;
        for (int k = 0; k < dim; ++k) for (int p = 0; p <= dim; ++p) pts[p * dim + k] = (p == k + 1) ? 7.0 + rd() : rd() * 0.5; /* a full simplex among them */
        if (xs() % 3 == 0) for (int p = dim + 1; p < n; p += 2) pts[p * dim + dim - 1] = (rd() - 0.5) * 1e-9; /* nearly in a plane */
        std::printf("N %d %d %d %d %d %d %d %d %d %d %d %d", dim, n, merging, int(qh->FORCEoutput), int(qh->NOnarrow), int(qh->KEEPcoplanar), int(qh->KEEPinside), int(qh->BESToutside), int(qh->PICKfurthest), int(qh->RANDOMoutside), int(qh->VIRTUALmemory), qh->last_random);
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
        qh_partitionall(qh, vertices, pts, n);
        facetT *visible = NULL;
        pointT *furthest = qh_nextfurthest(qh, &visible);
        std::printf(" =");
        if (furthest) {
            int goodvisible, goodhorizon;
            qh_findhorizon(qh, furthest, visible, &goodvisible, &goodhorizon);
            vertexT *apex = qh_makenewfacets(qh, furthest);
            std::printf(" %d %u", qh_pointid(qh, furthest), apex->id);
        } else
            std::printf(" none");
        std::printf(" #");
        for (facetT *f = qh->facet_list; f && f->next; f = f->next) {
            std::printf(" %ld %d %d %d %d %ld |", fid(f), int(f->visible), int(f->newfacet), int(f->toporient), int(f->mergehorizon), fid(f->f.replace));
            vertexT *vertex, **vertexp; FOREACHvertex_(f->vertices) std::printf(" %u", vertex->id);
            std::printf(" |");
            int ns = qh_setsize(qh, f->neighbors);
            for (int k = 0; k < ns; ++k) std::printf(" %ld", fid(SETelemt_(f->neighbors, k, facetT)));
            std::printf(" ;");
        }
        std::printf(" #");
        for (vertexT *v = qh->vertex_list; v && v->next; v = v->next) std::printf(" %u %d", v->id, int(v->newfacet));
        std::printf(" # %ld %ld %d %d %d %u\n", fid(qh->newfacet_list), qh->newvertex_list ? long(qh->newvertex_list->id) : -1L, int(qh->NEWfacets), qh->num_facets, qh->num_vertices, qh->visit_id);
        qh_settempfree(qh, &vertices);
        qh_settempfree(qh, &maxpoints);
    }
    return 0;
}
