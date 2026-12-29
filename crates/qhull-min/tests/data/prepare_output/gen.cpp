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
#include <sys/wait.h>
#include <unistd.h>
static uint64_t g = 0x71C3A9E5D82B0F46ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static long fid(facetT *f) { return f ? long(f->id) : -1; }
static uint64_t fnv(uint64_t h, uint64_t v) { for (int b = 0; b < 8; ++b) { h ^= (v >> (8 * b)) & 0xff; h *= 1099511628211ULL; } return h; }
static uint64_t digest(qhT *qh)
{
    uint64_t h = 1469598103934665603ULL;
    for (facetT *f = qh->facet_list; f && f->next; f = f->next) {
        h = fnv(h, f->id);
        facetT *n, **np; FOREACHsetelement_(facetT, f->neighbors, n) h = fnv(h, n->id);
        h = fnv(h, 0xffffffffULL);
        ridgeT *r, **rp; FOREACHsetelement_(ridgeT, f->ridges, r) h = fnv(h, r->id);
        h = fnv(h, 0xfffffffeULL);
        vertexT *v, **vp; FOREACHsetelement_(vertexT, f->vertices, v) h = fnv(h, v->id);
    }
    return h;
}
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    static realT pts[60 * 5];
    for (int printed = 0; printed < 1500;) {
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
        merging = 1;
        qh->MERGING = qh->ZEROcentrum = qh->ZEROall_ok = qh->PREmerge = True;
        qh->MERGEvertices = qh->MERGEindependent = True;
        qh->KEEPnearinside = (boolT)(xs() % 2);
        qh->MERGEexact = (boolT)(xs() % 6 == 0);
        qh->ANGLEmerge = (boolT)(xs() % 6 == 0);
        qh->AVOIDold = (boolT)(xs() % 6 == 0);
        int jog = int(xs() % 4 == 0); /* 'QJ' (QJ0: qh_detjoggle), without merging */
        int tri = int(xs() % 2), area = int(xs() % 2), karea = int(xs() % 3 == 0) * int(1 + xs() % 5), kmerge = int(xs() % 4 == 0) * int(1 + xs() % 5), kmin = int(xs() % 4 == 0), gp = int(xs() % 4) - 1;
        if (gp > 1) gp = 0;
        if (karea || kmin) area = 1; /* 'PAn' / 'PFn' set qh.GETarea */
        kmerge = 0; /* 'PMn' sorts f.nummerge, mostly 0: the order of the ties is the C library qsort's (not ported) */
        if (jog) { qh->MERGING = qh->PREmerge = qh->ZEROcentrum = qh->ZEROall_ok = qh->MERGEexact = False; qh->JOGGLEmax = 0.0; }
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
        if (jog) merging = 0;
        int kind = int(xs() % 5);

        if (kind == 1 || kind == 3 || kind == 4) { /* points on the faces of a box: coplanar sets; 3: off by up to 2e-12; 4: on a grid of 5 */
            for (int p = 0; p < n; ++p) {
                int a = int(xs() % dim);
                for (int k = 0; k < dim; ++k) {
                    double v = (k == a) ? ((xs() & 1) ? 20.0 : -20.0) : (rd() - 0.5) * 40.;
                    if (kind == 3 && k == a) v += (rd() - 0.5) * 4e-12;
                    if (kind == 4 && k != a) v = 5.0 * std::floor(v / 5.0 + 0.5);
                    pts[p * dim + k] = v;
                }
            }
        } else {
            for (int k = 0; k < dim; ++k) for (int p = 0; p <= dim; ++p) pts[p * dim + k] = (p == k + 1) ? 7.0 + rd() : rd() * 0.5; /* a full simplex among them */
            if (kind == 2) for (int p = dim + 1; p < n; p += 2) pts[p * dim + dim - 1] = (rd() - 0.5) * 1e-9; /* nearly in a plane */
        }
        /* qhull's own error and warning paths cannot run without a Qhull object (they abort): try the case in a child
           first and keep only the cases that run through */
        bool child = false;
        {
            std::fflush(stdout);
            pid_t pid = fork();
            if (pid == 0) { child = true; if (!std::freopen("/dev/null", "w", stdout)) _exit(3); if (!std::freopen("/dev/null", "w", stderr)) _exit(3); }
            else { int st = 0; waitpid(pid, &st, 0); if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) continue; }
        }
        std::printf("M %d %d %d %d %d %d %d %d %d %d %d %d", dim, n, merging, int(qh->FORCEoutput), int(qh->NOnarrow), int(qh->KEEPcoplanar), int(qh->KEEPinside), int(qh->BESToutside), int(qh->PICKfurthest), int(qh->RANDOMoutside), int(qh->VIRTUALmemory), qh->last_random);
        std::printf(" %d %d %d %d %d %d %d", vn, kind, int(qh->KEEPnearinside), int(qh->MERGEexact), int(qh->ANGLEmerge), int(qh->AVOIDold), jog);
        std::printf(" %d %d %d %d %d %d", tri, area, karea, kmerge, kmin, gp);
        for (int k = 0; k < n * dim; ++k) pd(pts[k]);
        qh->DOcheckmax = (boolT)!jog;
        qh->CENTERtype = jog ? qh_ASnone : qh_AScentrum;
        qh->traceridge_id = UINT_MAX;
        std::printf(" =");
        qh->GOODpoint = gp;
        qh_qhull(qh); /* qh_initbuild, qh_buildhull, the post-build checks */
        qh->TRIangulate = (boolT)tri;
        qh->GETarea = (boolT)area;
        qh->KEEParea = karea;
        qh->KEEPmerge = kmerge;
        qh->KEEPminArea = kmin ? 50.0 : REALmax;
        qh->AREAfactor = dim == 3 ? 0.5 : dim == 4 ? 1.0 / 6 : dim == 5 ? 1.0 / 24 : 1.0;
        qh_prepare_output(qh);
        int it = -1;
        int nm = 0;
        std::printf(" %d %d %d %d", it, int(qh->hasTriangulation), qh->build_cnt, int(strlen(qh->qhull_options)));
        pd(qh->JOGGLEmax);
        std::printf(" %d", qh->num_good); pd(qh->totarea); pd(qh->totvol); std::printf(" %d", int(qh->hasAreaVolume));
        std::printf(" %d %d %u %u", nm, zzval_(Ztotmerge), qh->ridge_id, qh->vertex_id);
        pd(qh->max_outside); pd(qh->min_vertex); pd(qh->max_vertex);
        std::printf(" %d %d #", int(qh->ZEROall_ok), int(qh->VERTEXneighbors));
        for (facetT *f = qh->facet_list; f && f->next; f = f->next) {
            std::printf(" %ld %d", fid(f), int(f->visible));
            if (f->visible) { std::printf(" %ld ;", fid(f->f.replace)); continue; }
            std::printf(" %d %d %d %d %d %d %d %d %d %d", int(f->newfacet), int(f->simplicial), int(f->toporient), int(f->nummerge), int(f->newmerge), int(f->keepcentrum), int(f->tested), int(f->degenerate), int(f->redundant), int(f->center != NULL));
            std::printf(" t%d %ld %d %d", int(f->tricoplanar), f->tricoplanar ? fid(f->f.triowner) : -2L, qh_setsize(qh, f->coplanarset), qh_setsize(qh, f->outsideset));
            std::printf(" g%d a%d", int(f->good), int(f->isarea)); pd(f->isarea ? f->f.area : 0.0);
            for (int k = 0; k < dim; ++k) pd(f->normal ? f->normal[k] : 0.0);
            pd(f->offset);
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
        std::printf(" # %u %u\n", qh->visit_id, qh->vertex_visit);
        if (child) { std::fflush(stdout); _exit(0); }
        ++printed;
    }
    return 0;
}
