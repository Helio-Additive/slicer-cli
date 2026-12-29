// Vectors for crates/qhull-min/tests/horizon_native_parity.rs (R1047): libqhull_r.c qh_nextfurthest (with
// qh_furthestout, poly2_r.c qh_furthestnext) and qh_findhorizon of qhull 2020.2 as the engine links it
// (libqhullstatic_r), after qh_partitionall as qh_initbuild runs it, on 1,500 point sets of dimension 2 to 5, with
// "Qt"'s default premerge or without merging, 'Qc', 'Qi', 'Qf', 'Po', 'Q9' (PICKfurthest), 'Qr' (RANDOMoutside, from a
// random qh.last_random) and 'Q7' (VIRTUALmemory) sometimes.
// Line: H dim n merging forceoutput nonarrow keepcoplanar keepinside bestoutside pick random virtual last_random
//   <coords> = furthest point id, its facet, goodvisible goodhorizon (or "none") # facets: (id visible
//   coplanarhorizon maxoutside | outsideset) ... # visible_list num_visible facet_next facet_list max_outside
//   max_vertex min_vertex visit_id last_random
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
        std::printf("H %d %d %d %d %d %d %d %d %d %d %d %d", dim, n, merging, int(qh->FORCEoutput), int(qh->NOnarrow), int(qh->KEEPcoplanar), int(qh->KEEPinside), int(qh->BESToutside), int(qh->PICKfurthest), int(qh->RANDOMoutside), int(qh->VIRTUALmemory), qh->last_random);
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
            std::printf(" %d %ld", qh_pointid(qh, furthest), fid(visible));
            qh_findhorizon(qh, furthest, visible, &goodvisible, &goodhorizon);
            std::printf(" %d %d", goodvisible, goodhorizon);
        } else
            std::printf(" none");
        std::printf(" #");
        for (facetT *f = qh->facet_list; f && f->next; f = f->next) {
            std::printf(" %ld %d %d", fid(f), int(f->visible), int(f->coplanarhorizon)); pd(f->maxoutside); std::printf(" |");
            void *p, **pp;
            if (f->outsideset) { FOREACHsetelement_(void, f->outsideset, p) std::printf(" %d", qh_pointid(qh, (pointT *)p)); }
            (void)pp;
            std::printf(" ;");
        }
        std::printf(" # %ld %d %ld %ld", fid(qh->visible_list), qh->num_visible, fid(qh->facet_next), fid(qh->facet_list)); pd(qh->max_outside); pd(qh->max_vertex); pd(qh->min_vertex);
        std::printf(" %u %d\n", qh->visit_id, qh->last_random);
        qh_settempfree(qh, &vertices);
        qh_settempfree(qh, &maxpoints);
    }
    return 0;
}
