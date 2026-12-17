// Vectors for crates/qhull-min/tests/simplex_native_parity.rs (R1046): poly2_r.c qh_createsimplex of qhull 2020.2 as
// the engine links it (libqhullstatic_r): 2,000 simplices of dimension 2 to 4 on dim+1 new vertices in a random order,
// after the memory sizes of qh_initqhull_mem and the lists of qh_initbuild (0 to 3 facets made and dropped before, so
// that ids and set sizes vary).
// Line: S dim skipped <vertex ids in set order> <their point offsets> = facets: (id toporient newfacet simplicial
//   | vertices | neighbors maxsize sizeslot ids) ... # vertices: (id newfacet) ... # newfacet_list newvertex_list
//   num_facets num_vertices tempstack_size
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x71374491B5C0FBCFULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static realT pts[64 * 4];
static long fid(facetT *f) { return f ? long(f->id) : -1; }
static long vid(vertexT *v) { return v ? long(v->id) : -1; }
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    for (int c = 0; c < 2000; ++c) {
        qh_zero(qh, stderr);
        int dim = 2 + int(xs() % 3);
        qh->hull_dim = dim;
        qh->normal_size = dim * int(sizeof(coordT));
        qh->tracefacet_id = UINT_MAX;
        qh->tracevertex_id = UINT_MAX;
        qh_meminitbuffers(qh, 0, qh_MEMalign, 18, qh_MEMbufsize, qh_MEMinitbuf);
        qh_memsize(qh, (int)sizeof(vertexT)); qh_memsize(qh, (int)sizeof(ridgeT)); qh_memsize(qh, (int)sizeof(mergeT)); qh_memsize(qh, (int)sizeof(facetT));
        int i = (int)sizeof(setT) + (dim - 1) * SETelemsize; qh_memsize(qh, i); qh_memsize(qh, qh->normal_size); qh_memsize(qh, i + SETelemsize);
        qh_memsetup(qh);
        qh->facet_id = qh->vertex_id = qh->ridge_id = 0;
        qh->facet_list = qh->newfacet_list = qh->facet_tail = qh_newfacet(qh);
        qh->num_facets = qh->num_vertices = qh->num_visible = 0;
        qh->vertex_list = qh->newvertex_list = qh->vertex_tail = qh_newvertex(qh, NULL);
        int skipped = int(xs() % 4);
        for (int k = 0; k < skipped; ++k) qh_newfacet(qh);   /* made and dropped: ids move on */
        vertexT *vs[5];
        long off[5];
        for (int k = 0; k <= dim; ++k) { off[k] = long(xs() % 64) * dim; vs[k] = qh_newvertex(qh, pts + off[k]); }
        for (int k = dim; k > 0; --k) { int j = int(xs() % (k + 1)); vertexT *t = vs[k]; vs[k] = vs[j]; vs[j] = t; long o = off[k]; off[k] = off[j]; off[j] = o; }
        setT *vertices = qh_settemp(qh, dim + 1);
        for (int k = 0; k <= dim; ++k) qh_setappend(qh, &vertices, vs[k]);
        std::printf("S %d %d", dim, skipped);
        for (int k = 0; k <= dim; ++k) std::printf(" %ld", vid(vs[k]));
        for (int k = 0; k <= dim; ++k) std::printf(" %ld", off[k]);
        qh_createsimplex(qh, vertices);
        std::printf(" =");
        for (facetT *f = qh->facet_list; f; f = f->next) {
            std::printf(" %ld %d %d %d |", fid(f), int(f->toporient), int(f->newfacet), int(f->simplicial));
            if (f->vertices) { vertexT *vertex, **vertexp; FOREACHvertex_(f->vertices) std::printf(" %ld", vid(vertex)); }
            std::printf(" |");
            std::printf(" %d %d", f->neighbors->maxsize, f->neighbors->e[f->neighbors->maxsize].i);
            facetT *neighbor, **neighborp; FOREACHneighbor_(f) std::printf(" %ld", fid(neighbor));
            std::printf(" ;");
        }
        std::printf(" #");
        for (vertexT *v = qh->vertex_list; v; v = v->next) std::printf(" %ld %d", vid(v), int(v->newfacet));
        std::printf(" # %ld %ld %d %d %d\n", fid(qh->newfacet_list), vid(qh->newvertex_list), qh->num_facets, qh->num_vertices, qh_setsize(qh, qh->qhmem.tempstack));
        qh_settempfree(qh, &vertices);
    }
    return 0;
}
