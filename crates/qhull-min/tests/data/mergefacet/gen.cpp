// Vectors for crates/qhull-min/tests/matchnew_native_parity.rs (R1047): poly_r.c qh_matchnewfacets (with
// qh_matchneighbor, qh_gethash, poly2_r.c qh_matchvertices, qh_newhashtable, qh_addhash, qh_matchdupridge, geom_r.c
// qh_getdistance) of qhull 2020.2 as the engine links it (libqhullstatic_r), after qh_makenewfacets on the initial
// hull, on 1,500 point sets of dimension 2 to 5 with the options of horizon/gen.cpp.
// Line: M ... <coords> = furthest point id (or "none") dupridge maxdupdist # facets: (id visible newfacet dupridge |
//   neighbors (set order to qh_setsize, -1 for NULL)) ... # visit_id
// "dupridge" is 1 when a new facet has a duplicate ridge: the match then follows qhull's hash table order, which comes
// from the vertices' heap addresses.
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x58C1E7A93F2D6B04ULL;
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
        int n = dim + 1 + int(xs() % 40);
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
        qh->MERGING = qh->ZEROcentrum = (boolT)merging;
        qh->PREmerge = False;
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
        for (int k = 0; k < n * dim; ++k) pts[k] = (rd() - 0.5) * 100.;
        int vn = int(xs() % 2);
        int mode = int(xs() % 2);
        int iters = mode ? 1 + int(xs() % n) : 1000000;
        int maxm = 1 + int(xs() % 4);

        for (int k = 0; k < dim; ++k) for (int p = 0; p <= dim; ++p) pts[p * dim + k] = (p == k + 1) ? 7.0 + rd() : rd() * 0.5; /* a full simplex among them */
        if (xs() % 3 == 0) for (int p = dim + 1; p < n; p += 2) pts[p * dim + dim - 1] = (rd() - 0.5) * 1e-9; /* nearly in a plane */
        std::printf("M %d %d %d %d %d %d %d %d %d %d %d %d", dim, n, merging, int(qh->FORCEoutput), int(qh->NOnarrow), int(qh->KEEPcoplanar), int(qh->KEEPinside), int(qh->BESToutside), int(qh->PICKfurthest), int(qh->RANDOMoutside), int(qh->VIRTUALmemory), qh->last_random);
        std::printf(" %d %d %d %d", vn, mode, iters, maxm);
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
        if (vn) qh_vertexneighbors(qh);
        qh->facet_next = qh->facet_list;
        facetT *facet = NULL;
        pointT *furthest;
        int it = 0, numpoints = 0;
        std::printf(" =");
        while (it < iters && (furthest = qh_nextfurthest(qh, &facet))) {
            ++it;
            qh->num_outside--;
            qh->maxoutdone = False;
            qh_detmaxoutside(qh);
            qh->furthest_id = qh_pointid(qh, furthest);
            int goodvisible, goodhorizon;
            qh_findhorizon(qh, furthest, facet, &goodvisible, &goodhorizon);
            qh->first_newfacet = qh->facet_id;
            qh->NEWtentative = False;
            qh_makenewfacets(qh, furthest);
            qh_matchnewfacets(qh);
            qh_makenewplanes(qh);
            qh_update_vertexneighbors_cone(qh);
            if (it == iters) break;
            qh->findbestnew = qh->BESToutside;
            qh_partitionvisible(qh, !qh_ALL, &numpoints);
            qh->findbestnew = False;
            qh->findbest_notsharp = False;
            qh_deletevisible(qh);
            qh->NEWfacets = False;
            qh_resetlists(qh, True, qh_RESETvisible);
        }
        if (!mode) qh->facet_next = qh->facet_list;
        std::printf(" %d", it);
        qh_initmergesets(qh);
        qh->traceridge_id = UINT_MAX;
        int nm = 0;
        if (mode && it == iters) {
            for (facetT *f = qh->newfacet_list, *next; f && f->next && nm < maxm; f = next) {
                next = f->next;
                if (f->id % 4 != 0 || f->visible) continue;
                facetT *h = SETfirstt_(f->neighbors, facetT);
                if (!h || h->visible || h->newfacet || h->degenerate || h->redundant) continue;
                if (qh->num_facets - qh->num_visible <= qh->hull_dim + 3) break;
                qh_mergefacet(qh, f, h, MRGcoplanarhorizon, NULL, NULL, qh_MERGEapex);
                ++nm;
            }
        } else if (!mode) {
            qh->visible_list = qh->facet_list;
            qh->newfacet_list = NULL;
            for (facetT *f = qh->facet_list, *next; f && f->next && nm < maxm; f = next) {
                next = f->next;
                if (f->id % 5 != 0 || f->visible || f->degenerate || f->redundant || qh_setsize(qh, f->neighbors) < qh->hull_dim) continue;
                facetT *n2 = SETfirstt_(f->neighbors, facetT);
                if (!n2 || n2->visible || n2->degenerate || n2->redundant || qh_setsize(qh, n2->neighbors) < qh->hull_dim) continue;
                if (qh->num_facets - qh->num_visible <= qh->hull_dim + 3) break;
                realT mn = -0.5 * qh->ONEmerge, mx = 0.5 * qh->ONEmerge;
                if (f->id % 2) qh_mergefacet(qh, f, n2, MRGcoplanar, NULL, NULL, !qh_MERGEapex);
                else qh_mergefacet(qh, f, n2, MRGconcave, &mn, &mx, !qh_MERGEapex);
                if (next == f || (next && next->visible)) next = qh->facet_list;
                ++nm;
            }
        }
        std::printf(" %d %d %u %u", nm, zzval_(Ztotmerge), qh->ridge_id, qh->vertex_id);
        pd(qh->max_outside); pd(qh->min_vertex); pd(qh->max_vertex);
        std::printf(" D");
        int ns = qh_setsize(qh, qh->degen_mergeset);
        for (int k = 0; k < ns; ++k) { mergeT *m = SETelemt_(qh->degen_mergeset, k, mergeT); std::printf(" %d %ld %ld", int(m->mergetype), fid(m->facet1), fid(m->facet2)); }
        std::printf(" V %d F %d #", qh_setsize(qh, qh->vertex_mergeset), qh_setsize(qh, qh->facet_mergeset));
        for (facetT *f = qh->facet_list; f && f->next; f = f->next) {
            std::printf(" %ld %d", fid(f), int(f->visible));
            if (f->visible) { std::printf(" %ld ;", fid(f->f.replace)); continue; }
            std::printf(" %d %d %d %d %d %d %d %d %d %d", int(f->newfacet), int(f->simplicial), int(f->toporient), int(f->nummerge), int(f->newmerge), int(f->keepcentrum), int(f->tested), int(f->degenerate), int(f->redundant), int(f->center != NULL));
            pd(f->maxoutside);
            std::printf(" n");
            int k2 = qh_setsize(qh, f->neighbors);
            for (int k = 0; k < k2; ++k) std::printf(" %ld", fid(SETelemt_(f->neighbors, k, facetT)));
            std::printf(" v");
            k2 = qh_setsize(qh, f->vertices);
            for (int k = 0; k < k2; ++k) std::printf(" %u", SETelemt_(f->vertices, k, vertexT)->id);
            std::printf(" r");
            ridgeT *r, **rp;
            FOREACHsetelement_(ridgeT, f->ridges, r) {
                std::printf(" %u:%ld:%ld:%d%d%d%d", r->id, fid(r->top), fid(r->bottom), int(r->simplicialtop), int(r->simplicialbot), int(r->tested), int(r->nonconvex));
                vertexT *v, **vp; FOREACHsetelement_(vertexT, r->vertices, v) std::printf(",%u", v->id);
            }
            std::printf(" ;");
        }
        std::printf(" #");
        for (vertexT *v = qh->vertex_list; v && v->next; v = v->next) {
            std::printf(" %u %d %d %d", v->id, int(v->deleted), int(v->delridge), int(v->newfacet));
            int k2 = qh_setsize(qh, v->neighbors);
            for (int k = 0; k < k2; ++k) std::printf(" %ld", fid(SETelemt_(v->neighbors, k, facetT)));
            std::printf(" ;");
        }
        std::printf(" X");
        { vertexT *v, **vp; FOREACHsetelement_(vertexT, qh->del_vertices, v) std::printf(" %u", v->id); }
        std::printf(" %d %d", qh->num_visible, qh->num_facets);
        qh_settruncate(qh, qh->facet_mergeset, 0);
        qh_settruncate(qh, qh->degen_mergeset, 0);
        qh_settruncate(qh, qh->vertex_mergeset, 0);
        qh_freemergesets(qh);
        std::printf(" # %u %u\n", qh->visit_id, qh->vertex_visit);
        qh_settempfree(qh, &vertices);
        qh_settempfree(qh, &maxpoints);
    }
    return 0;
}
