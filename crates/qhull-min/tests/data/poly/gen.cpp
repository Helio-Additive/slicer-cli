// Vectors for crates/qhull-min/tests/poly_native_parity.rs (R1046): poly_r.c qh_appendfacet, qh_appendvertex,
// qh_newfacet, qh_newridge, qh_removefacet, qh_removevertex and poly2_r.c qh_newvertex, qh_prependfacet of qhull
// 2020.2 as the engine links it (libqhullstatic_r), on random sequences of list operations. Each case sets up the
// memory sizes as qh_initqhull_mem does for a 3-d hull with merging, and the lists as qh_initbuild does
// (facet_tail and vertex_tail sentinels from qh_newfacet / qh_newvertex(NULL) with ids from 0).
// Lines: "C dim DISTround MINoutside FORCEoutput APPROXhull" starts a case; then one line per operation:
//   <op> <args> = <result> | facets: (id previous_id)... | newfacet_list facet_next visible_list num_facets
//                          | vertices: (id previous_id newfacet point)... | newvertex_list num_vertices
// A pointer is printed as its id, NULL as -1. A new facet's result is: id neighbors->maxsize maxoutside(hex)
// simplicial good newfacet; a new vertex's: id point; a new ridge's: id.
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <vector>
static uint64_t g = 0xCBBB9D5DC1059ED8ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static long fid(facetT *f) { return f ? long(f->id) : -1; }
static long vid(vertexT *v) { return v ? long(v->id) : -1; }
static realT pts[64 * 3];

static void state(qhT *qh)
{
    std::printf(" | F");
    for (facetT *f = qh->facet_list; f; f = f->next) std::printf(" %ld %ld", fid(f), fid(f->previous));
    std::printf(" | %ld %ld %ld %d | V", fid(qh->newfacet_list), fid(qh->facet_next), fid(qh->visible_list), qh->num_facets);
    for (vertexT *v = qh->vertex_list; v; v = v->next)
        std::printf(" %ld %ld %d %ld", vid(v), vid(v->previous), int(v->newfacet), v->point ? long((v->point - pts) / 3) : -1);
    std::printf(" | %ld %d\n", vid(qh->newvertex_list), qh->num_vertices);
}

static std::vector<facetT *> facets_in(qhT *qh, bool with_tail)
{
    std::vector<facetT *> out;
    for (facetT *f = qh->facet_list; f; f = f->next) if (with_tail || f != qh->facet_tail) out.push_back(f);
    return out;
}
static std::vector<vertexT *> vertices_in(qhT *qh, bool with_tail)
{
    std::vector<vertexT *> out;
    for (vertexT *v = qh->vertex_list; v; v = v->next) if (with_tail || v != qh->vertex_tail) out.push_back(v);
    return out;
}

int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    for (int c = 0; c < 300; ++c) {
        qh_zero(qh, stderr);
        qh->hull_dim = 2 + int(xs() % 3);
        qh->normal_size = qh->hull_dim * int(sizeof(coordT));
        qh->DISTround = rd() * 1e-12;
        qh->MINoutside = rd() * 1e-3;
        qh->FORCEoutput = (boolT)(xs() % 2);
        qh->APPROXhull = (boolT)(xs() % 2);
        qh->tracefacet_id = UINT_MAX;
        qh->tracevertex_id = UINT_MAX;
        qh_meminitbuffers(qh, 0, qh_MEMalign, 18, qh_MEMbufsize, qh_MEMinitbuf);
        qh_memsize(qh, (int)sizeof(vertexT));
        qh_memsize(qh, (int)sizeof(ridgeT));
        qh_memsize(qh, (int)sizeof(mergeT));
        qh_memsize(qh, (int)sizeof(facetT));
        int i = (int)sizeof(setT) + (qh->hull_dim - 1) * SETelemsize;
        qh_memsize(qh, i);
        qh_memsize(qh, qh->normal_size);
        i += SETelemsize;
        qh_memsize(qh, i);
        qh_memsetup(qh);
        std::printf("C %d", qh->hull_dim); pd(qh->DISTround); pd(qh->MINoutside); std::printf(" %d %d\n", int(qh->FORCEoutput), int(qh->APPROXhull));
        qh->facet_id = qh->vertex_id = qh->ridge_id = 0;
        qh->facet_list = qh->newfacet_list = qh->facet_tail = qh_newfacet(qh);
        qh->num_facets = qh->num_vertices = qh->num_visible = 0;
        qh->vertex_list = qh->newvertex_list = qh->vertex_tail = qh_newvertex(qh, NULL);
        facetT *local = NULL;
        int nops = 10 + int(xs() % 60);
        for (int o = 0; o < nops; ++o) {
            int op = int(xs() % 9);
            switch (op) {
            case 0: case 1: { facetT *f = qh_newfacet(qh); qh_appendfacet(qh, f);
                std::printf("appendfacet = %ld %d", fid(f), f->neighbors->maxsize); pd(f->maxoutside); std::printf(" %d %d %d", int(f->simplicial), int(f->good), int(f->newfacet)); break; }
            case 2: { int which = int(xs() % 4); facetT *f = qh_newfacet(qh);
                facetT **lp = which == 0 ? &qh->facet_list : which == 1 ? &qh->visible_list : which == 2 ? &qh->newfacet_list : &local;
                qh_prependfacet(qh, f, lp);
                std::printf("prependfacet %d = %ld %ld", which, fid(f), fid(local)); break; }
            case 3: { std::vector<facetT *> fs = facets_in(qh, false); if (fs.empty()) { std::printf("skip ="); break; }
                facetT *f = fs[xs() % fs.size()]; if (f == local) local = NULL;
                std::printf("removefacet %ld =", fid(f)); qh_removefacet(qh, f); break; }
            case 4: { std::vector<facetT *> fs = facets_in(qh, true); int which = int(xs() % 3); facetT *f = fs[xs() % fs.size()];
                if (which == 0) qh->newfacet_list = f; else if (which == 1) qh->facet_next = f; else qh->visible_list = f;
                std::printf("setfacetptr %d %ld =", which, fid(f)); break; }
            case 5: case 6: { long p = (xs() % 4 == 0) ? -1 : long(xs() % 64); vertexT *v = qh_newvertex(qh, p < 0 ? NULL : pts + 3 * p); qh_appendvertex(qh, v);
                std::printf("appendvertex %ld = %ld", p, vid(v)); break; }
            case 7: { std::vector<vertexT *> vs = vertices_in(qh, false); if (vs.empty()) { std::printf("skip ="); break; }
                vertexT *v = vs[xs() % vs.size()]; std::printf("removevertex %ld =", vid(v)); qh_removevertex(qh, v);
                if (xs() % 2) { std::vector<vertexT *> ws = vertices_in(qh, true); vertexT *w = ws[xs() % ws.size()]; qh->newvertex_list = w; std::printf(" newvertexlist %ld", vid(w)); }
                break; }
            case 8: { ridgeT *r = qh_newridge(qh); std::printf("newridge = %u", r->id); break; }
            }
            state(qh);
        }
    }
    return 0;
}
