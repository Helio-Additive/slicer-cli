// Native vectors for tests/closest_point_in_radius_native_parity.rs: ClosestPointInRadiusLookup
// (Point.hpp:378-509) over point indices: insert, erase (present and absent values), find and
// find_all (values and squared distances in the order the pin's unordered_multimap gives them).
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Point.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x94D049BB133111EBULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
struct Accessor {
    const Points *pts;
    const Point *operator()(const size_t &i) const { return (i % 11 == 10) ? nullptr : &(*pts)[i]; }
};
int main() {
    for (int c = 0; c < 200; ++c) {
        coord_t radius = coord_t(1 + xs() % 200000);
        int n = int(xs() % 300);
        int64_t span = int64_t(radius) * int64_t(1 + xs() % 8);
        Points pts;
        for (int i = 0; i < n; ++i) {
            if (i > 0 && xs() % 6 == 0) pts.push_back(pts[xs() % pts.size()]);  // duplicates
            else pts.emplace_back(rc(span), rc(span));
        }
        ClosestPointInRadiusLookup<size_t, Accessor> lookup(radius, Accessor{&pts});
        for (size_t i = 0; i < pts.size(); ++i) lookup.insert(i);
        std::printf("L %d %zu", int(radius), pts.size());
        for (auto &p : pts) std::printf(" %d %d", int(p.x()), int(p.y()));
        // erase: some present values, some twice (absent the second time); values with no point too
        std::printf(" ->");
        int ne = int(xs() % 20);
        for (int k = 0; k < ne && ! pts.empty(); ++k) {
            size_t v = xs() % pts.size();
            std::printf(" %zu:%d", v, int(lookup.erase(v)));
        }
        std::printf("\n");
        for (int q = 0; q < 30; ++q) {
            Point pt = (q % 3 == 0 && ! pts.empty()) ? pts[xs() % pts.size()] + Point(rc(radius), rc(radius)) : Point(rc(span), rc(span));
            auto f = lookup.find(pt);
            auto all = lookup.find_all(pt);
            std::printf("Q %d %d -> %" PRId64 " %016" PRIx64 " | %zu", int(pt.x()), int(pt.y()), f.first ? int64_t(*f.first) : int64_t(-1), bits(f.second), all.size());
            for (auto &a : all) std::printf(" %zu %016" PRIx64, *a.first, bits(a.second));
            std::printf("\n");
        }
    }
    return 0;
}
