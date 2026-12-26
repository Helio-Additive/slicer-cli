// Vectors for crates/qhull-min/tests/maxmin_native_parity.rs (R1046): geom2_r.c qh_maxmin and qh_distround of
// qhull 2020.2 as the engine links it (libqhullstatic_r): 1,500 point sets (1 to 40 points of dimension 2 to 4, ties
// and repeated coordinates among them; 'QGn' good point, 'Qbb' scaled last coordinate, 'C-0' and 'Rn' sometimes),
// after the memory sizes of qh_initqhull_mem.
// Lines: M dim n good scalelast zerocentrum randomdist <randomfactor> <MAXabs_coord in> <n*dim coords>
//        = <set maxsize> <set: point offsets> | max_outside MAXabs_coord MAXwidth MAXsumcoord min_vertex WAScoplanar
//          ZEROall_ok MINlastcoord MAXlastcoord <NEARzero...> | distround
// Doubles as %016llx.
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x629A292A367CD507ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    static realT pts[40 * 4];
    realT nearzero[8];
    for (int c = 0; c < 1500; ++c) {
        qh_zero(qh, stderr);
        int dim = 2 + int(xs() % 3);
        int n = 1 + int(xs() % 40);
        qh->hull_dim = dim;
        qh->NEARzero = nearzero;
        qh_meminitbuffers(qh, 0, qh_MEMalign, 18, qh_MEMbufsize, qh_MEMinitbuf);
        qh_memsize(qh, (int)sizeof(vertexT)); qh_memsize(qh, (int)sizeof(ridgeT)); qh_memsize(qh, (int)sizeof(mergeT)); qh_memsize(qh, (int)sizeof(facetT));
        int i = (int)sizeof(setT) + (dim - 1) * SETelemsize; qh_memsize(qh, i); qh_memsize(qh, dim * (int)sizeof(coordT)); qh_memsize(qh, i + SETelemsize);
        qh_memsetup(qh);
        double scale = (xs() % 4 == 0) ? 1e-3 : (xs() % 3 == 0) ? 1e4 : 100.;
        for (int k = 0; k < n * dim; ++k) {
            int kind = int(xs() % 6);
            pts[k] = kind == 0 ? 0.0 : kind == 1 ? double(int(xs() % 7) - 3) : (rd() - 0.5) * scale;
        }
        int good = (n >= 2 && xs() % 5 == 0) ? int(xs() % n) : -1; /* with the good point first, qhull starts at the second */
        qh->GOODpointp = good >= 0 ? pts + good * dim : NULL;
        qh->SCALElast = (boolT)(xs() % 6 == 0);
        qh->ZEROcentrum = (boolT)(xs() % 3 == 0);
        qh->RANDOMdist = (boolT)(xs() % 5 == 0);
        qh->RANDOMfactor = rd() * 1e-10;
        qh->MAXabs_coord = rd();   /* overwritten by qh_maxmin */
        std::printf("M %d %d %d %d %d %d", dim, n, good, int(qh->SCALElast), int(qh->ZEROcentrum), int(qh->RANDOMdist));
        pd(qh->RANDOMfactor); pd(qh->MAXabs_coord);
        for (int k = 0; k < n * dim; ++k) pd(pts[k]);
        setT *set = qh_maxmin(qh, pts, n, dim);
        std::printf(" = %d", set->maxsize);
        void *p, **pp;
        FOREACHsetelement_(void, set, p) std::printf(" %ld", long((realT *)p - pts));
        (void)pp;
        std::printf(" |"); pd(qh->max_outside); pd(qh->MAXabs_coord); pd(qh->MAXwidth); pd(qh->MAXsumcoord); pd(qh->min_vertex);
        std::printf(" %d %d", int(qh->WAScoplanar), int(qh->ZEROall_ok)); pd(qh->MINlastcoord); pd(qh->MAXlastcoord);
        for (int k = 0; k < dim; ++k) pd(nearzero[k]);
        std::printf(" |"); pd(qh_distround(qh, dim, qh->MAXabs_coord, qh->MAXsumcoord));
        std::printf("\n");
        qh_settempfree(qh, &set);
    }
    return 0;
}
