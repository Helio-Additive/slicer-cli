// Vectors for tests/orient_argsort_native_parity.rs (R1042): Orient.cpp 405-424 AutoOrienter::argsort (a static
// member of a class defined in the .cpp, so the pin's translation unit is compiled here with the engine's flags),
// "ascend" and "descend", on random float vectors of 0 to 300 entries, most with many equal values (where
// libc++'s std::sort decides the order). A line: A or D, n, the values as %08x, `->`, the indices.
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0xA54FF53A5F1D36F1ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
int main()
{
    for (int c = 0; c < 600; ++c) {
        int n = int(xs() % 301);
        Eigen::VectorXf v(n);
        int distinct = (c % 3 == 0) ? 1000000 : 1 + int(xs() % 8);
        for (int k = 0; k < n; ++k) v(k) = float(int(xs() % uint64_t(distinct)) - distinct / 2) * 0.25f + ((c % 3 == 0) ? float(rd()) : 0.f);
        for (const char *order : { "ascend", "descend" }) {
            Eigen::VectorXi ind = Slic3r::orientation::AutoOrienter::argsort(v, order);
            std::printf("%c %d", order[0] == 'a' ? 'A' : 'D', n);
            for (int k = 0; k < n; ++k) { uint32_t u; float f = v(k); std::memcpy(&u, &f, 4); std::printf(" %08x", u); }
            std::printf(" ->");
            for (int k = 0; k < ind.size(); ++k) std::printf(" %d", ind(k));
            std::printf("\n");
        }
    }
    return 0;
}
