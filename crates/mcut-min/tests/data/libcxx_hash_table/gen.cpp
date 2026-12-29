// Native vectors for crates/mcut-min/tests/libcxx_hash_table_native_parity.rs: the iteration order
// of the engine's libc++ std::unordered_set<cdt::edge_t> (mcut's edge hash),
// std::unordered_map<cdt::edge_t, unsigned short> and std::unordered_set<std::uint32_t> after
// fixed-seed sequences of insert, operator[], erase and copy assignment (between tables of other
// bucket counts, as triangulator_t::finalise_triangulation assigns its rebuilt sets). Printed: each
// operation with its result, and after each the bucket count and the elements in iteration order.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and its link
// line. Run: <binary> | gzip -9n > vectors.txt.gz
#include <cstdint>
#include <cstdio>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "mcut/internal/math.h"
#include "mcut/internal/cdt/utils.h"

static uint64_t g_state = 0x4A5471B1EULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }

static void pe(const std::unordered_set<cdt::edge_t> &s) {
    std::printf(" | %zu %zu", s.bucket_count(), s.size());
    for (auto &e : s) std::printf(" %u %u", e.v1(), e.v2());
    std::printf("\n");
}

int main() {
    for (int c = 0; c < 300; ++c) {
        std::unordered_set<cdt::edge_t> a, b;
        std::unordered_map<cdt::edge_t, unsigned short> m;
        std::unordered_set<std::uint32_t> u;
        int range = 4 + lcg() % 60;
        int nops = 10 + lcg() % 150;
        std::printf("C %d %d\n", c, nops);
        for (int op = 0; op < nops; ++op) {
            uint32_t v1 = lcg() % range, v2 = lcg() % range;
            cdt::edge_t e(v1, v2);
            int r = lcg() % 100;
            if (r < 40) {
                bool ins = a.insert(e).second;
                std::printf("IA %u %u %d", e.v1(), e.v2(), (int) ins);
                pe(a);
            } else if (r < 55) {
                bool ins = b.insert(e).second;
                std::printf("IB %u %u %d", e.v1(), e.v2(), (int) ins);
                pe(b);
            } else if (r < 65) {
                size_t er = a.erase(e);
                std::printf("EA %u %u %zu", e.v1(), e.v2(), er);
                pe(a);
            } else if (r < 70) {
                a = b;
                std::printf("AB");
                pe(a);
            } else if (r < 73) {
                b = a;
                std::printf("BA");
                pe(b);
            } else if (r < 88) {
                unsigned short &x = m[e];
                ++x;
                std::printf("M %u %u %u | %zu %zu", e.v1(), e.v2(), (unsigned) x, m.bucket_count(), m.size());
                for (auto &kv : m) std::printf(" %u %u %u", kv.first.v1(), kv.first.v2(), (unsigned) kv.second);
                std::printf("\n");
            } else if (r < 92) {
                size_t er = m.erase(e);
                std::printf("EM %u %u %zu | %zu %zu", e.v1(), e.v2(), er, m.bucket_count(), m.size());
                for (auto &kv : m) std::printf(" %u %u %u", kv.first.v1(), kv.first.v2(), (unsigned) kv.second);
                std::printf("\n");
            } else {
                uint32_t k = lcg() % (range * 3);
                bool ins = (lcg() % 4) ? u.insert(k).second : (u.erase(k) > 0);
                std::printf("U %u %d | %zu %zu", k, (int) ins, u.bucket_count(), u.size());
                for (auto x : u) std::printf(" %u", x);
                std::printf("\n");
            }
        }
    }
    return 0;
}
