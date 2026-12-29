// Vectors for crates/qhull-min/tests/roundoff_native_parity.rs (R1046): global_r.c qh_option and geom2_r.c
// qh_detroundoff / qh_detmaxoutside of qhull 2020.2 as the engine links it (libqhullstatic_r).
// O lines (1,500): qh_option on random options, ints and reals (every magnitude, for "%2.2g"), from a random start of
//          qh.qhull_options (up to the 512-byte buffer) and qh.qhull_optionlen:
//          O <optionlen in> <len in> <prefix> | <option> <hasint> <int> <hasreal> <real> = <optionlen> <options>
// R lines: qh_detroundoff on random inputs (the fields it reads), then the fields it writes and qh.qhull_options.
// Strings are written as hex bytes; doubles as %016llx.
#include "libqhull_r/qhull_ra.h"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x1F83D9ABFB41BD6BULL ^ 0x5BE0CD19137E2179ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void phex(const char *s) { std::printf(" "); if (!*s) std::printf("-"); for (; *s; ++s) std::printf("%02x", (unsigned char)*s); }
static double anyreal()
{
    int k = int(xs() % 10);
    if (k == 0) return 0.0;
    if (k == 1) return -0.0;
    if (k == 2) return double(int(xs() % 2001) - 1000) / 8.0;   /* exact ties for 2 digits */
    if (k == 3) return (xs() % 2 ? 1 : -1) * std::pow(10.0, double(int(xs() % 40) - 20));
    if (k == 4) return 9.95 * std::pow(10.0, double(int(xs() % 12) - 6));
    return (rd() - 0.5) * std::pow(10.0, double(int(xs() % 30) - 15));
}
static const char *names[] = {"_max-width", "Error-roundoff", "Qt", "Angle-premerge-with-random", "_one-merge", "Visible-distance",
                              "U-max-coplanar", "Width-outside", "_wide-facet", "_near-inside", "Q", "Centrum-premerge-with-random"};
int main()
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    for (int c = 0; c < 1500; ++c) {
        qh_zero(qh, stderr);
        int len = (xs() % 4 == 0) ? int(xs() % 511) : int(xs() % 120);
        for (int k = 0; k < len; ++k) qh->qhull_options[k] = (k % 23 == 22) ? '\n' : char('a' + xs() % 26);
        qh->qhull_options[len] = 0;
        qh->qhull_optionlen = int(xs() % 100);
        const char *name = names[xs() % 12];
        int hasint = int(xs() % 3 == 0), ival = int(xs() % 2001) - 1000;
        int hasreal = int(xs() % 4 != 0);
        double r = anyreal();
        std::printf("O %d %d", qh->qhull_optionlen, len); phex(qh->qhull_options); std::printf(" |"); phex(name);
        std::printf(" %d %d %d", hasint, ival, hasreal); pd(r);
        qh_option(qh, name, hasint ? &ival : NULL, hasreal ? &r : NULL);
        std::printf(" = %d", qh->qhull_optionlen); phex(qh->qhull_options); std::printf("\n");
    }
    for (int c = 0; c < 3000; ++c) {
        qh_zero(qh, stderr);
        qh->hull_dim = 2 + int(xs() % 4);
        double scale = std::pow(10.0, double(int(xs() % 10) - 4));
        qh->MAXabs_coord = rd() * scale;
        qh->MAXsumcoord = qh->MAXabs_coord * (1.0 + rd() * (qh->hull_dim - 1));
        qh->MAXwidth = rd() * 2.0 * qh->MAXabs_coord;
        qh->max_outside = (xs() % 2) ? 0.0 : rd() * 1e-9 * scale;
        qh->SETroundoff = (boolT)(xs() % 5 == 0);
        qh->DISTround = rd() * 1e-12 * scale;
        qh->MINdenom_1 = (xs() % 2) ? fmax_(1.0 / REALmax, REALmin) : rd() * 1e-6;
        qh->RANDOMdist = (boolT)(xs() % 5 == 0);
        qh->RANDOMfactor = rd() * 1e-10;
        qh->premerge_cos = (xs() % 3) ? REALmax : std::cos(rd() * 0.2);
        qh->postmerge_cos = (xs() % 3) ? REALmax : std::cos(rd() * 0.2);
        qh->premerge_centrum = (xs() % 2) ? 0.0 : rd() * 1e-3 * scale;
        qh->postmerge_centrum = (xs() % 2) ? 0.0 : rd() * 1e-3 * scale;
        qh->MERGEexact = (boolT)(xs() % 4 == 0);
        qh->PREmerge = (boolT)(xs() % 2);
        qh->POSTmerge = (boolT)(xs() % 3 == 0);
        qh->MERGING = (boolT)(qh->PREmerge || qh->POSTmerge || qh->MERGEexact);
        qh->JOGGLEmax = (xs() % 4 == 0) ? 1e-6 * scale + 1e-9 : REALmax;
        qh->KEEPcoplanar = (boolT)(xs() % 2);
        qh->KEEPinside = (boolT)(xs() % 4 == 0);
        qh->KEEPnearinside = (boolT)(xs() % 6 == 0);
        qh->MINvisible = (xs() % 3) ? REALmax : rd() * 1e-6 * scale;
        qh->MAXcoplanar = (xs() % 3) ? REALmax : rd() * 1e-6 * scale;
        qh->APPROXhull = (boolT)(xs() % 4 == 0);
        qh->MINoutside = rd() * 1e-5 * scale;
        /* one of 'Qf' and 'Po' is set: without them a visibility above the outside width writes a warning through
           qh_fprintf, which the engine's libqhullcpp routes to a Qhull object this test does not have */
        qh->BESToutside = (boolT)(xs() % 2);
        qh->FORCEoutput = (boolT)(!qh->BESToutside || xs() % 2);
        std::strcpy(qh->qhull_options, "  Qt");
        qh->qhull_optionlen = 4;
        std::printf("R %d", qh->hull_dim);
        pd(qh->MAXabs_coord); pd(qh->MAXsumcoord); pd(qh->MAXwidth); pd(qh->max_outside); std::printf(" %d", int(qh->SETroundoff)); pd(qh->DISTround);
        pd(qh->MINdenom_1); std::printf(" %d", int(qh->RANDOMdist)); pd(qh->RANDOMfactor); pd(qh->premerge_cos); pd(qh->postmerge_cos);
        pd(qh->premerge_centrum); pd(qh->postmerge_centrum);
        std::printf(" %d %d %d %d", int(qh->MERGEexact), int(qh->PREmerge), int(qh->POSTmerge), int(qh->MERGING)); pd(qh->JOGGLEmax);
        std::printf(" %d %d %d", int(qh->KEEPcoplanar), int(qh->KEEPinside), int(qh->KEEPnearinside)); pd(qh->MINvisible); pd(qh->MAXcoplanar);
        std::printf(" %d", int(qh->APPROXhull)); pd(qh->MINoutside); std::printf(" %d %d", int(qh->BESToutside), int(qh->FORCEoutput));
        if (qh->JOGGLEmax < REALmax / 2 && qh->JOGGLEmax < qh_distround(qh, qh->hull_dim, qh->MAXabs_coord, qh->MAXsumcoord) * 2 + qh->DISTround) {
            std::printf(" = skip\n"); /* the joggle error exits */
            continue;
        }
        qh_detroundoff(qh);
        std::printf(" =");
        pd(qh->DISTround); pd(qh->MINdenom); pd(qh->MINdenom_1_2); pd(qh->MINdenom_2); pd(qh->ANGLEround); pd(qh->premerge_cos); pd(qh->postmerge_cos);
        pd(qh->premerge_centrum); pd(qh->postmerge_centrum); pd(qh->ONEmerge); pd(qh->NEARinside); std::printf(" %d", int(qh->KEEPnearinside));
        pd(qh->MINvisible); pd(qh->MAXcoplanar); pd(qh->MINoutside); pd(qh->WIDEfacet); pd(qh->max_vertex); pd(qh->min_vertex); pd(qh->MAXoutside);
        std::printf(" %d", qh->qhull_optionlen); phex(qh->qhull_options); std::printf("\n");
    }
    return 0;
}
