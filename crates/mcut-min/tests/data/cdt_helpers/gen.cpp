// Native vectors for crates/mcut-min/tests/cdt_helpers_native_parity.rs: mcut's cdt.h helpers
// instantiated for double with the engine's compile line: find_duplicates /
// remove_duplicates_and_remap_edges (points repeated exactly, -0 and +0, NaN) and
// get_vertex_to_triangles_map. Printed as hex bits / integers.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and its link
// line, which links mcut/libmcut.a. Run: <binary> | gzip -9n > vectors.txt.gz
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "mcut/internal/math.h"
#include "mcut/internal/cdt/cdt.h"

static uint64_t g_state = 0xCD7E1BE5ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

int main() {
    for (int c = 0; c < 1500; ++c) {
        int n = 1 + lcg() % 40;
        std::vector<vec2> v;
        for (int k = 0; k < n; ++k) {
            double x = double(int(lcg() % 5)) - 2, y = double(int(lcg() % 3)) - 1;
            if (lcg() % 8 == 0) x = (lcg() % 2) ? 0.0 : -0.0;
            if (lcg() % 40 == 0) y = NAN;
            if (k > 0 && lcg() % 4 == 0) { const vec2 &q = v[lcg() % k]; x = q.x(); y = q.y(); }
            v.push_back(vec2(x, y));
        }
        int ne = lcg() % 12;
        std::vector<cdt::edge_t> e;
        for (int k = 0; k < ne; ++k) e.push_back(cdt::edge_t(lcg() % n, lcg() % n));
        std::printf("D %d", n);
        for (auto &p : v) std::printf(" %llx %llx", bits(p.x()), bits(p.y()));
        std::printf(" %d", ne);
        for (auto &x : e) std::printf(" %u %u", x.v1(), x.v2());
        cdt::duplicates_info_t di = cdt::remove_duplicates_and_remap_edges<double>(v, e);
        std::printf(" | %zu", di.mapping.size());
        for (auto m : di.mapping) std::printf(" %zu", m);
        std::printf(" %zu", di.duplicates.size());
        for (auto m : di.duplicates) std::printf(" %zu", m);
        std::printf(" %zu", v.size());
        for (auto &p : v) std::printf(" %llx %llx", bits(p.x()), bits(p.y()));
        for (auto &x : e) std::printf(" %u %u", x.v1(), x.v2());
        std::printf("\n");
    }
    for (int c = 0; c < 500; ++c) {
        uint32_t nv = 1 + lcg() % 12;
        int nt = lcg() % 15;
        std::vector<cdt::triangle_t> ts;
        for (int k = 0; k < nt; ++k) ts.push_back(cdt::triangle_t::make({ lcg() % nv, lcg() % nv, lcg() % nv }, { 0, 0, 0 }));
        auto m = cdt::get_vertex_to_triangles_map(ts, nv);
        std::printf("V %u %d", nv, nt);
        for (auto &t : ts) std::printf(" %u %u %u", t.vertices[0], t.vertices[1], t.vertices[2]);
        std::printf(" |");
        for (auto &l : m) {
            std::printf(" %zu", l.size());
            for (auto x : l) std::printf(" %u", x);
        }
        std::printf("\n");
    }
    return 0;
}
