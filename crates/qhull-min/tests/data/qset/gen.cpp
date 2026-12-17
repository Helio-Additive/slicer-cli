/* Vectors for crates/qhull-min/tests/qset_native_parity.rs (R1045): qset_r.c and mem_r.c's size table of qhull
   2020.2 as the engine links it (libqhullstatic_r), on random sequences of set operations over three set variables
   (A, B unsorted, C kept sorted), after a memory size table of 1 to 8 random sizes (qh_meminitbuffers, qh_memsize, qh_memsetup; qhull refuses a long allocation before qh_memsetup),
   plus the temporary stack (qh_settemp, qh_settemppush, qh_settemppop, qh_settempfree) across qh_setlarger.
   Elements are small integers cast to pointers (0 is NULL). One line per operation:
     <op> <args...> = <result> | <A> | <B> | <C>
   where a set is "-" for NULL, else "maxsize sizeslot e0 e1 ..." (the elements up to the NULL terminator, which
   is printed when the set is not full). "M <n> <sizes...>" starts a case with its size table. */
#include "libqhull_r/qhull_ra.h"
#include <stdint.h>
#include <stdio.h>

static uint64_t g = 0x9B05688C2B3E6C1FULL;
static uint64_t xs(void) { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static void *E(uint64_t v) { return (void *)(uintptr_t)v; }
static unsigned long U(void *p) { return (unsigned long)(uintptr_t)p; }

static void pset(setT *s)
{
    if (!s) { printf(" | -"); return; }
    int slot = s->e[s->maxsize].i;
    int size = slot ? slot - 1 : s->maxsize;
    printf(" | %d %d", s->maxsize, slot);
    for (int k = 0; k < size; k++) printf(" %lu", U(s->e[k].p));
    if (size < s->maxsize) printf(" %lu", U(s->e[size].p));
}

static qhT *QH;
static int sizeof_(setT *s) { return s ? qh_setsize(QH, s) : 0; }

int main(void)
{
    qhT qh_qh;
    qhT *qh = &qh_qh;
    QH = qh;
    for (int c = 0; c < 400; c++) {
        qh_zero(qh, stderr);
        int ntab = 1 + (int)(xs() % 8);
        qh_meminitbuffers(qh, 0, 8, 18, 0x10000, 0x20000);
        printf("M %d", ntab);
        for (int k = 0; k < ntab; k++) {
            int sz = 16 + 8 * (int)(1 + xs() % 12) + (int)(xs() % 3) * 4;
            printf(" %d", sz);
            qh_memsize(qh, sz);
        }
        printf("\n");
        if (ntab) qh_memsetup(qh);
        setT *v[3] = {NULL, NULL, NULL};
        int nops = 20 + (int)(xs() % 80);
        for (int o = 0; o < nops; o++) {
            int op = (int)(xs() % 27);
            int x = (int)(xs() % 2);           /* A or B for unsorted ops */
            int y = 1 - x;
            uint64_t el = xs() % 30;           /* 0 is NULL */
            long res = 0;
            switch (op) {
            case 0: printf("append %d %lu", x, (unsigned long)el); qh_setappend(qh, &v[x], E(el)); break;
            case 1: { int n = (int)(xs() % (sizeof_(v[x]) + 1)); uint64_t e1 = 1 + el; printf("addnth %d %d %lu", x, n, (unsigned long)e1); qh_setaddnth(qh, &v[x], n, E(e1)); break; }
            case 2: { uint64_t e1 = 1 + el; printf("addsorted %lu", (unsigned long)e1); qh_setaddsorted(qh, &v[2], E(e1)); break; }
            case 3: { uint64_t e1 = 1 + el; if (sizeof_(v[x]) < 1) { printf("skip"); break; } printf("append2ndlast %d %lu", x, (unsigned long)e1); qh_setappend2ndlast(qh, &v[x], E(e1)); break; }
            case 4: { uint64_t e1 = 1 + el; printf("del %d %lu", x, (unsigned long)e1); res = (long)U(qh_setdel(v[x], E(e1))); break; }
            case 5: printf("dellast %d", x); res = (long)U(qh_setdellast(v[x])); break;
            case 6: { int s = sizeof_(v[x]); if (!s) { printf("skip"); break; } int n = (int)(xs() % s); printf("delnth %d %d", x, n); res = (long)U(qh_setdelnth(qh, v[x], n)); break; }
            case 7: { int s = sizeof_(v[2]); if (!s) { printf("skip"); break; } int n = (int)(xs() % s); printf("delnthsorted %d", n); res = (long)U(qh_setdelnthsorted(qh, v[2], n)); break; }
            case 8: { uint64_t e1 = 1 + el; printf("delsorted %lu", (unsigned long)e1); res = (long)U(qh_setdelsorted(v[2], E(e1))); break; }
            case 9: { int z = (int)(xs() % 3); uint64_t e1 = 1 + el; printf("in %d %lu", z, (unsigned long)e1); res = qh_setin(v[z], E(e1)); break; }
            case 10: { int z = (int)(xs() % 3); uint64_t e1 = 1 + el; printf("index %d %lu", z, (unsigned long)e1); res = qh_setindex(v[z], E(e1)); break; }
            case 11: { int z = (int)(xs() % 3); printf("last %d", z); res = (long)U(qh_setlast(v[z])); break; }
            case 12: { int z = (int)(xs() % 3); printf("size %d", z); res = qh_setsize(qh, v[z]); break; }
            case 13: { int z = (int)(xs() % 3), w = (int)(xs() % 3); printf("equal %d %d", z, w); res = qh_setequal(v[z], v[w]); break; }
            case 14: printf("appendset %d %d", x, y); qh_setappend_set(qh, &v[x], v[y]); break;
            case 15: { if (!v[y]) { printf("skip"); break; } int extra = (int)(xs() % 6) - 1; printf("copy %d %d %d", x, y, extra); setT *n = qh_setcopy(qh, v[y], extra); qh_setfree(qh, &v[x]); v[x] = n; break; }
            case 16: { int s = 0; while (s < sizeof_(v[x]) && SETelem_(v[x], s)) s++; if (!s) { printf("skip"); break; } uint64_t old = U(SETelem_(v[x], (int)(xs() % s))); uint64_t e1 = 1 + el; if (!old) { printf("skip"); break; } printf("replace %d %lu %lu", x, (unsigned long)old, (unsigned long)e1); qh_setreplace(qh, v[x], E(old), E(e1)); break; }
            case 17: { if (!v[x]) { printf("skip"); break; } int s = sizeof_(v[x]); int n = (int)(xs() % (s + 1)); printf("truncate %d %d", x, n); qh_settruncate(qh, v[x], n); break; }
            case 18: { uint64_t e1 = 1 + el; printf("unique %d %lu", x, (unsigned long)e1); res = qh_setunique(qh, &v[x], E(e1)); break; }
            case 19: { if (!v[x] || v[x]->maxsize < 1) { printf("skip"); break; } int size = 1 + (int)(xs() % v[x]->maxsize); int idx = (int)(xs() % size); if (idx > sizeof_(v[x])) idx = sizeof_(v[x]); if (idx >= size) { printf("skip"); break; } printf("zero %d %d %d", x, idx, size); qh_setzero(qh, v[x], idx, size); break; }
            case 20: { int k = (int)(xs() % 9); printf("new %d %d", x, k); qh_setfree(qh, &v[x]); v[x] = qh_setnew(qh, k); break; }
            case 21: printf("free %d", x); qh_setfree(qh, &v[x]); break;
            case 22: {
                int k = (int)(xs() % 4), m = (int)(xs() % 12);
                uint64_t els[12];
                for (int i = 0; i < m; i++) els[i] = 1 + xs() % 30;
                printf("temp %d %d %d", k, m, x);
                for (int i = 0; i < m; i++) printf(" %lu", (unsigned long)els[i]);
                setT *t = qh_settemp(qh, k);
                for (int i = 0; i < m; i++) qh_setappend(qh, &t, E(els[i]));
                int pushed = v[x] != NULL;
                if (pushed) qh_settemppush(qh, v[x]);
                long ok = 1;
                if (pushed) ok &= (qh_settemppop(qh) == v[x]);
                setT *t2 = qh_settemp(qh, 1);
                qh_setappend(qh, &t2, E(7)); qh_setappend(qh, &t2, E(9));
                qh_settempfree(qh, &t2);
                ok &= (t2 == NULL);
                ok &= ((setT *)qh_settemppop(qh) == t);
                ok &= (qh_setsize(qh, qh->qhmem.tempstack) == 0);
                ok &= (qh_setsize(qh, t) == m);
                qh_setfree(qh, &t);
                res = ok;
                break;
            }
            case 23: { int z = (int)(xs() % 3), w = (int)(xs() % 3); if (!v[z] || !v[w]) { printf("skip"); break; }
                int sz = sizeof_(v[z]); uint64_t sa = (sz && xs() % 2) ? U(SETelem_(v[z], (int)(xs() % sz))) : 1 + el;
                int sw = sizeof_(v[w]); uint64_t sb = (xs() % 3 == 0) ? 0 : ((sw && xs() % 2) ? U(SETelem_(v[w], (int)(xs() % sw))) : 1 + xs() % 30);
                if (!sa) { printf("skip"); break; }
                printf("equalexcept %d %lu %d %lu", z, (unsigned long)sa, w, (unsigned long)sb); res = qh_setequal_except(v[z], E(sa), v[w], E(sb)); break; }
            case 24: { int z = (int)(xs() % 3), w = (int)(xs() % 3); if (!v[z] || !v[w]) { printf("skip"); break; }
                if (!sizeof_(v[z]) || !sizeof_(v[w])) { printf("skip"); break; } /* skipping a terminator reads past it */
                int sa = (int)(xs() % sizeof_(v[z])), sb = (int)(xs() % sizeof_(v[w]));
                printf("equalskip %d %d %d %d", z, sa, w, sb); res = qh_setequal_skip(v[z], sa, v[w], sb); break; }
            case 25: printf("compact %d", x); qh_setcompact(qh, v[x]); break;
            case 26: { int z = (int)(xs() % 3); int s = sizeof_(v[z]); if (!s || z == x) { printf("skip"); break; }
                int nth = (int)(xs() % s), pre = (int)(xs() % 3);
                printf("newdelnthsorted %d %d %d %d %d", x, z, s, nth, pre); setT *n = qh_setnew_delnthsorted(qh, v[z], s, nth, pre);
                for (int i = 0; i < pre; i++) n->e[i].p = E(31 + i); /* the caller fills the prepended slots */
                qh_setfree(qh, &v[x]); v[x] = n; break; }
            }
            printf(" = %ld", res);
            pset(v[0]); pset(v[1]); pset(v[2]);
            printf("\n");
        }
        for (int k = 0; k < 3; k++) qh_setfree(qh, &v[k]);
        qh_setfree(qh, &qh->qhmem.tempstack);
    }
    return 0;
}
