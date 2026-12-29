// Vectors for crates/qhull-min/tests/geom_native_parity.rs (R1045): geom2_r.c qh_determinant and geom_r.c
// qh_gausselim of qhull 2020.2 as the engine links it (libqhullstatic_r, realT double), on random matrices of
// dimension 2 to 6 (some with zero or repeated columns, some tiny) and random NEARzero thresholds; and the joggle
// restart of a zero pivot (libqhull_r.c qh_joggle_restart) when qh.JOGGLEmax is set and qh.ALLOWrestart; geom_r.c
// qh_normalize2 (dimensions 2 to 6, zero, tiny and ordinary normals, random MINdenom / MINdenom_1), geom2_r.c qh_divzero
// and qh_maxabsval.
// Lines: D dim <dim NEARzero> <dim*dim rows> = det nearzero
//        G dim <NEARzero...> <rows> sign_in restart_flags = rows_after(row order as left) sign nearzero | R (restarted)
//        N, Z, X: see below.
// Doubles as %016llx.
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <csetjmp>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x1F83D9ABFB41BD6BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static double coord()
{
    int k = int(xs() % 10);
    if (k == 0) return 0.0;
    if (k == 1) return double(int(xs() % 9) - 4);
    if (k == 2) return (rd() - 0.5) * 1e-9;
    return (rd() - 0.5) * 200.;
}
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    qh_zero(qh, stderr);
    realT nearzero[8];
    qh->NEARzero = nearzero;
    for (int c = 0; c < 3000; ++c) {
        int dim = 2 + int(xs() % 5);
        for (int k = 0; k < dim; ++k) nearzero[k] = (xs() % 3 == 0) ? 0.0 : rd() * 1e-6;
        realT m[6][6];
        realT *rows[6];
        for (int i = 0; i < dim; ++i) { for (int j = 0; j < dim; ++j) m[i][j] = coord(); rows[i] = m[i]; }
        if (xs() % 8 == 0) { int a = int(xs() % dim), b = int(xs() % dim); for (int i = 0; i < dim; ++i) m[i][b] = m[i][a]; }
        if (xs() % 8 == 0) { int a = int(xs() % dim); for (int i = 0; i < dim; ++i) m[i][a] = 0.0; }
        bool gauss = (c % 2) == 1;
        if (!gauss) {
            qh->JOGGLEmax = REALmax;
            qh->ALLOWrestart = False;
            std::printf("D %d", dim);
            for (int k = 0; k < dim; ++k) pd(nearzero[k]);
            for (int i = 0; i < dim; ++i) for (int j = 0; j < dim; ++j) pd(m[i][j]);
            boolT nz = 7;
            realT det = qh_determinant(qh, rows, dim, &nz);
            std::printf(" ="); pd(det); std::printf(" %d\n", int(nz));
        } else {
            int numcol = dim + int(xs() % 2);
            if (numcol > 6) numcol = 6;
            if (numcol > dim) for (int i = 0; i < dim; ++i) m[i][dim] = coord();
            boolT sign = (boolT)(xs() % 2);
            int restart = int(xs() % 4) == 0;
            qh->JOGGLEmax = restart ? 1.0 : REALmax;
            qh->ALLOWrestart = restart ? True : False;
            qh->PREmerge = False;
            qh->MERGEexact = False;
            std::printf("G %d %d", dim, numcol);
            for (int k = 0; k < dim; ++k) pd(nearzero[k]);
            for (int i = 0; i < dim; ++i) for (int j = 0; j < numcol; ++j) pd(m[i][j]);
            std::printf(" %d %d =", int(sign), restart);
            boolT nz = 7;
            int jumped = setjmp(qh->restartexit);
            if (jumped) {
                std::printf(" R\n");
                continue;
            }
            qh_gausselim(qh, rows, dim, numcol, &sign, &nz);
            for (int i = 0; i < dim; ++i) {
                std::printf(" %d", int(rows[i] - &m[0][0]) / 6);
                for (int j = 0; j < numcol; ++j) pd(rows[i][j]);
            }
            std::printf(" %d %d\n", int(sign), int(nz));
        }
    }
    // N dim toporient hasmin minnorm MINdenom MINdenom_1 <dim normal> = <dim normal after> ismin
    const double mind[4] = {1e-300, 1e-6, 1.0, 10.0}, mind1[3] = {2.2250738585072014e-308, 1e-3, 0.5};
    for (int c = 0; c < 3000; ++c) {
        int dim = 2 + int(xs() % 5);
        realT n[8];
        int kind = int(xs() % 5);
        for (int k = 0; k < dim; ++k) n[k] = kind == 0 ? 0.0 : kind == 1 ? (rd() - 0.5) * 1e-5 : kind == 2 ? ((xs() % 2) ? 0.0 : (rd() - 0.5) * 1e-3) : coord();
        boolT top = (boolT)(xs() % 2);
        int hasmin = int(xs() % 2);
        realT minnorm = rd() * 50.;
        qh->MINdenom = mind[xs() % 4];
        qh->MINdenom_1 = mind1[xs() % 3];
        std::printf("N %d %d %d", dim, int(top), hasmin); pd(minnorm); pd(qh->MINdenom); pd(qh->MINdenom_1);
        for (int k = 0; k < dim; ++k) pd(n[k]);
        boolT ismin = 7;
        qh_normalize2(qh, n, dim, top, hasmin ? &minnorm : NULL, &ismin);
        std::printf(" =");
        for (int k = 0; k < dim; ++k) pd(n[k]);
        std::printf(" %d\n", hasmin ? int(ismin) : 7);
    }
    // Z numer denom mindenom1 = result zerodiv
    for (int c = 0; c < 2000; ++c) {
        realT a = coord(), b = coord(), m1 = mind1[xs() % 3];
        if (xs() % 4 == 0) a *= 1e-300;
        boolT zd = 7;
        realT r = qh_divzero(a, b, m1, &zd);
        std::printf("Z"); pd(a); pd(b); pd(m1); std::printf(" ="); pd(r); std::printf(" %d\n", int(zd));
    }
    // X dim <dim values> = index
    for (int c = 0; c < 1000; ++c) {
        int dim = 1 + int(xs() % 6);
        realT n[8];
        for (int k = 0; k < dim; ++k) n[k] = (xs() % 3 == 0) ? double(int(xs() % 5) - 2) : coord();
        std::printf("X %d", dim);
        for (int k = 0; k < dim; ++k) pd(n[k]);
        realT *p = qh_maxabsval(n, dim);
        std::printf(" = %d\n", p ? int(p - n) : -1);
    }
    return 0;
}
