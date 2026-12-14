// Probe: the order the system qsort_r (which libnlopt's nlopt_qsort_r calls on macOS) and libnlopt's own
// qsort_r_fallback give sbplx's index sort (p_compare: decreasing |dx|) for 7 to 12 indices with ties.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > qs.txt.gz
// Format: S <n> <dx bits>*n -> <system order>*n | <fallback order>*n
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
extern "C" void qsort_r_fallback(void *a, size_t n, size_t es, void *thunk, int (*cmp)(void *, const void *, const void *));
static int p_compare(void *dx_, const void *i_, const void *j_) {
    const double *dx = (const double *) dx_;
    int i = *((const int *) i_), j = *((const int *) j_);
    double dxi = std::fabs(dx[i]), dxj = std::fabs(dx[j]);
    return (dxi > dxj ? -1 : (dxi < dxj ? +1 : 0));
}
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
int main() {
    for (int c = 0; c < 3000; ++c) {
        int n = 1 + int(xs() % 12);
        double dx[12];
        int kind = int(xs() % 3);
        for (int i = 0; i < n; ++i) dx[i] = kind == 0 ? 0.0 : (kind == 1 ? double(int(xs() % 3)) - 1.0 : (double(int64_t(xs() >> 11)) / 9e15 - 0.5));
        int p1[12], p2[12];
        for (int i = 0; i < n; ++i) p1[i] = p2[i] = i;
        qsort_r(p1, size_t(n), sizeof(int), dx, p_compare);
        qsort_r_fallback(p2, size_t(n), sizeof(int), dx, p_compare);
        std::printf("S %d", n);
        for (int i = 0; i < n; ++i) { uint64_t u; std::memcpy(&u, &dx[i], 8); std::printf(" %016" PRIx64, u); }
        std::printf(" ->");
        for (int i = 0; i < n; ++i) std::printf(" %d", p1[i]);
        std::printf(" |");
        for (int i = 0; i < n; ++i) std::printf(" %d", p2[i]);
        std::printf("\n");
    }
    return 0;
}
