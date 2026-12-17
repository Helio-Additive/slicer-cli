// Vectors for crates/qhull-min/tests/hyperplane_native_parity.rs (R1046): geom_r.c qh_sethyperplane_det (dimension 2 to
// 4), qh_sethyperplane_gauss and qh_backnormal (dimension 2 to 6) of qhull 2020.2 as the engine links it
// (libqhullstatic_r), on random points (some nearly coplanar, some repeated) and random round-off thresholds; one in
// six Gaussian cases with joggle set and restarts allowed.
// R1051 (the opt-level audit): cases 3000 to 5999 are zero-rich, so that exact zeros reach every negated fused
// multiply-add: points on an integer or half-integer lattice, one or two coordinates constant over all points
// (dimension 2 to 4 by determinants, 2 to 6 by elimination); the first 3000 cases are unchanged.
// Build: sh <build recipe> gen.cpp <binary> (slicer_cli's compile flags and link line, libqhullstatic_r); run it
// without arguments and gzip -9n its output to vectors.txt.gz.
// H dim r0 toporient DISTround MINdenom MINdenom_1 <dim points> = <normal> offset nearzero
// G dim toporient restart NEARzero... MINdenom MINdenom_1 MINdenom_1_2 MINdenom_2 <point0> <(dim-1) x dim rows>
//   = <rows after: original index, values> <normal> offset nearzero | R
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <csetjmp>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x12835B0145706FBEULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static double coord() { int k = int(xs() % 8); return k == 0 ? 0.0 : k == 1 ? double(int(xs() % 5) - 2) : (rd() - 0.5) * 100.; }
// zero-rich coordinates (R1051): kind 0 integers, 1 half integers, 2 integers times a random factor of the case, 3 mixed
static double zscale = 1.0;
static double zcoord(int kind)
{
    switch (kind) {
    case 0: return double(int(xs() % 7) - 3);
    case 1: return double(int(xs() % 9) - 4) * 0.5;
    case 2: return double(int(xs() % 5) - 2) * zscale;
    default: { int k = int(xs() % 4); return k == 0 ? 0.0 : k == 1 ? double(int(xs() % 5) - 2) : k == 2 ? -0.0 : (rd() - 0.5) * 100.; }
    }
}
// fills n rows of dim coordinates; then makes one or two coordinates constant over the rows (and p0, if given)
static void zfill(realT *pts, int n, int dim, realT *p0)
{
    int kind = int(xs() % 4);
    zscale = (rd() - 0.5) * 10.;
    for (int i = 0; i < n * dim; ++i) pts[i] = zcoord(kind);
    if (p0) for (int k = 0; k < dim; ++k) p0[k] = zcoord(kind);
    int nconst = int(xs() % 3); /* 0, 1 or 2 constant coordinates */
    for (int t = 0; t < nconst; ++t) {
        int a = int(xs() % dim);
        int w = int(xs() % 4);
        double v = w == 0 ? 0.0 : w == 1 ? double(int(xs() % 5) - 2) : w == 2 ? -0.0 : (rd() - 0.5) * 100.;
        for (int i = 0; i < n; ++i) pts[i * dim + a] = v;
        if (p0 && (xs() % 2)) p0[a] = v;
    }
}
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    realT nearzero[8];
    const double mind1[3] = {2.2250738585072014e-308, 1e-10, 1e-3};
    for (int c = 0; c < 6000; ++c) {
        const bool zr = c >= 3000;
        qh_zero(qh, stderr);
        qh->NEARzero = nearzero;
        qh->JOGGLEmax = REALmax;
        bool det = (c % 2) == 0;
        int dim = det ? 2 + int(xs() % 3) : 2 + int(xs() % 5);
        qh->hull_dim = dim;
        qh->MINdenom_1 = mind1[xs() % 3];
        qh->MINdenom = qh->MINdenom_1 * (1.0 + rd() * 100.);
        qh->MINdenom_1_2 = sqrt(qh->MINdenom_1 * dim);
        qh->MINdenom_2 = qh->MINdenom_1_2 * (1.0 + rd() * 100.);
        boolT top = (boolT)(xs() % 2);
        if (det) {
            static realT pts[4 * 4];
            if (zr) zfill(pts, dim, dim, nullptr);
            else {
            for (int i = 0; i < dim * dim; ++i) pts[i] = coord();
            if (xs() % 4 == 0) for (int k = 0; k < dim; ++k) pts[(dim - 1) * dim + k] = pts[k] + (rd() - 0.5) * 1e-9; /* nearly the same point */
            }
            realT *rows[4];
            for (int i = 0; i < dim; ++i) rows[i] = pts + i * dim;
            int r0 = (xs() % 3 == 0) ? int(xs() % dim) : 0;
            qh->DISTround = (xs() % 2) ? rd() * 1e-13 : rd() * 1e-3;
            std::printf("H %d %d %d", dim, r0, int(top)); pd(qh->DISTround); pd(qh->MINdenom); pd(qh->MINdenom_1);
            for (int i = 0; i < dim * dim; ++i) pd(pts[i]);
            realT normal[4], offset = 0; boolT nz = False;
            qh_sethyperplane_det(qh, dim, rows, rows[r0], top, normal, &offset, &nz);
            std::printf(" =");
            for (int k = 0; k < dim; ++k) pd(normal[k]);
            pd(offset); std::printf(" %d\n", int(nz));
        } else {
            for (int k = 0; k < dim; ++k) nearzero[k] = (xs() % 3 == 0) ? 0.0 : rd() * 1e-9;
            int restart = int(xs() % 6) == 0;
            qh->JOGGLEmax = restart ? 1.0 : REALmax;
            qh->ALLOWrestart = restart ? True : False;
            realT p0[6], m[6][6];
            realT *rows[6];
            if (zr) {
                realT flat[5 * 6];
                zfill(flat, dim - 1, dim, p0);
                for (int i = 0; i < dim - 1; ++i) { for (int k = 0; k < dim; ++k) m[i][k] = flat[i * dim + k]; rows[i] = m[i]; }
            } else {
            for (int k = 0; k < dim; ++k) p0[k] = coord();
            for (int i = 0; i < dim - 1; ++i) { for (int k = 0; k < dim; ++k) m[i][k] = coord(); rows[i] = m[i]; }
            if (xs() % 5 == 0) { int a = int(xs() % dim); for (int i = 0; i < dim - 1; ++i) m[i][a] = 0.0; }
            if (xs() % 6 == 0 && dim > 2) { for (int k = 0; k < dim; ++k) m[dim - 2][k] = m[0][k] * 2.0; }
            }
            std::printf("G %d %d %d", dim, int(top), restart);
            for (int k = 0; k < dim; ++k) pd(nearzero[k]);
            pd(qh->MINdenom); pd(qh->MINdenom_1); pd(qh->MINdenom_1_2); pd(qh->MINdenom_2);
            for (int k = 0; k < dim; ++k) pd(p0[k]);
            for (int i = 0; i < dim - 1; ++i) for (int k = 0; k < dim; ++k) pd(m[i][k]);
            std::printf(" =");
            realT normal[6], offset = 0; boolT nz = False;
            if (setjmp(qh->restartexit)) { std::printf(" R\n"); continue; }
            qh_sethyperplane_gauss(qh, dim, rows, p0, top, normal, &offset, &nz);
            for (int i = 0; i < dim - 1; ++i) { std::printf(" %d", int(rows[i] - &m[0][0]) / 6); for (int k = 0; k < dim; ++k) pd(rows[i][k]); }
            std::printf(" |");
            for (int k = 0; k < dim; ++k) pd(normal[k]);
            pd(offset); std::printf(" %d\n", int(nz));
        }
    }
    return 0;
}
