// Vectors for crates/qhull-min/tests/partitionall_native_parity.rs (R1047): libqhull_r.c qh_partitionall (with
// qh_partitionpoint, qh_partitioncoplanar, geom_r.c qh_findbestnew / qh_findbest / qh_findbesthorizon, poly2_r.c
// qh_findbestlower, qh_sharpnewfacets, geom2_r.c qh_vertex_bestdist, global_r.c qh_initqhull_buffers) of qhull 2020.2
// as the engine links it (libqhullstatic_r), after qh_initialhull as qh_initbuild runs it, on 1,500 point sets of
// dimension 2 to 5 (up to 60 points, some nearly coplanar with the simplex), with "Qt"'s default premerge or without
// merging, 'Qc', 'Qi', 'Qf' and 'Po' sometimes.
// Line: P dim n merging forceoutput keepcoplanar keepinside bestoutside <coords> = facets: (id newfacet furthestdist
//   maxoutside | outsideset point ids | coplanarset point ids) ... # facet_next num_outside max_outside WAScoplanar
//   visit_id findbest_notsharp findbestnew NARROWhull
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
        std::printf("P %d %d %d %d %d %d %d %d", dim, n, merging, int(qh->FORCEoutput), int(qh->NOnarrow), int(qh->KEEPcoplanar), int(qh->KEEPinside), int(qh->BESToutside));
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
        std::printf(" =");
        for (facetT *f = qh->facet_list; f && f->next; f = f->next) {
            std::printf(" %ld %d", fid(f), int(f->newfacet)); pd(f->furthestdist); pd(f->maxoutside); std::printf(" |");
            void *p, **pp;
            if (f->outsideset) { FOREACHsetelement_(void, f->outsideset, p) std::printf(" %d", qh_pointid(qh, (pointT *)p)); }
            std::printf(" |");
            if (f->coplanarset) { FOREACHsetelement_(void, f->coplanarset, p) std::printf(" %d", qh_pointid(qh, (pointT *)p)); }
            (void)pp;
            std::printf(" ;");
        }
        std::printf(" # %ld %d", fid(qh->facet_next), qh->num_outside); pd(qh->max_outside);
        std::printf(" %d %u %d %d %d\n", int(qh->WAScoplanar), qh->visit_id, int(qh->findbest_notsharp), int(qh->findbestnew), int(qh->NARROWhull));
        qh_settempfree(qh, &vertices);
        qh_settempfree(qh, &maxpoints);
    }
    return 0;
}
