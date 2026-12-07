// Native vectors for crates/libslic3r-rs/tests/triangulation_helpers_native_parity.rs: the pin's
// Triangulation.cpp helpers in `namespace priv` (38-66): has_bidirectional_constrained on sorted
// half-edge lists, is_unique on point sets with and without repeated points, and
// has_self_intersection on random edge sets over random points (crossing, touching, collinear,
// disjoint), the preconditions Triangulation::triangulate asserts (97-100).
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp> // Triangulation.cpp:3 includes it before CGAL too
#include "libslic3r/Triangulation.cpp"
#include <algorithm>
#include <cstdio>
#include <cstdint>
#include <vector>

using namespace Slic3r;

static uint64_t g_state = 0x7A1A6E1B2C3DULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }

int main() {
    for (int t = 0; t < 400; ++t) {
        int g = 3 + lcg() % 30, n = 1 + lcg() % 25;
        Points pts;
        for (int i = 0; i < n; ++i) {
            coord_t x = coord_t(lcg() % g) * (t % 3 == 0 ? 1000000 : 1), y = coord_t(lcg() % g) * (t % 3 == 0 ? 1000000 : 1);
            pts.emplace_back(x - (t % 5 == 0 ? 7 : 0), y);
        }
        Triangulation::HalfEdges he;
        int m = lcg() % 12;
        for (int i = 0; i < m && n > 1; ++i) {
            uint32_t a = lcg() % n, b = lcg() % n;
            if (a == b) continue;
            he.emplace_back(a, b);
            if (lcg() % 6 == 0) he.emplace_back(b, a); // a bidirectional pair
        }
        std::sort(he.begin(), he.end());
        he.erase(std::unique(he.begin(), he.end()), he.end());
        std::printf("p %zu", pts.size());
        for (const Point &p : pts) std::printf(" %lld %lld", (long long) p.x(), (long long) p.y());
        std::printf(" e %zu", he.size());
        for (const auto &e : he) std::printf(" %u %u", e.first, e.second);
        std::printf(" b %d u %d s %d\n", int(priv::has_bidirectional_constrained(he)), int(priv::is_unique(pts)),
                    int(priv::has_self_intersection(pts, he)));
    }
    return 0;
}
