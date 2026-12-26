// Native vectors for tests/point_small_helpers_native_parity.rs: the pin's Point.hpp helpers
// turn90_ccw (:272), has_duplicate_successive_points (:331-337), has_duplicate_successive_points_closed
// (:341-344) and both apply overloads (:603-619: a value and an std::optional, for double and int), compiled
// with slicer_cli's flags. Doubles as bit patterns (NaN, signed zeros, values on the limits).
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: D <n> <x y>* -> <dup> <dup_closed>
//         T <x> <y> -> <x> <y>
//         A <val bits> <min bits> <max bits> <has 0/1> -> <ret> <val bits> | <ret> <has> <val bits>   (double)
//         I <val> <min> <max> <has> -> <ret> <val> | <ret> <has> <val>                                 (int)
#include "libslic3r/Point.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <optional>

using namespace Slic3r;

static uint64_t g_state = 0x6A09E667F3BCC908ULL;
static uint64_t xs() { g_state ^= g_state << 13; g_state ^= g_state >> 7; g_state ^= g_state << 17; return g_state; }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static double rdv() {
    switch (xs() % 7) {
    case 0: return 0.0;
    case 1: return -0.0;
    case 2: return std::nan("");
    case 3: return double(int(xs() % 7) - 3);
    default: return (double(int64_t(xs() >> 11)) / double(1ull << 53) - 0.5) * 20.0;
    }
}

int main() {
    for (int c = 0; c < 3000; ++c) {
        Points pts;
        int n = int(xs() % 7);
        for (int i = 0; i < n; ++i) {
            if (!pts.empty() && xs() % 4 == 0) pts.push_back(pts.back());
            else if (!pts.empty() && xs() % 6 == 0) pts.push_back(pts.front());
            else pts.emplace_back(coord_t(int(xs() % 5) - 2), coord_t(int(xs() % 5) - 2));
        }
        std::printf("D %zu", pts.size());
        for (const Point &p : pts) std::printf(" %d %d", int(p.x()), int(p.y()));
        std::printf(" -> %d %d\n", int(has_duplicate_successive_points(pts)), int(has_duplicate_successive_points_closed(pts)));
    }
    for (int c = 0; c < 2000; ++c) {
        Point p(coord_t(int64_t(xs() % 4000000001ull) - 2000000000), coord_t(int64_t(xs() % 4000000001ull) - 2000000000));
        Point q = turn90_ccw(p);
        std::printf("T %d %d -> %d %d\n", int(p.x()), int(p.y()), int(q.x()), int(q.y()));
    }
    for (int c = 0; c < 4000; ++c) {
        double v = rdv(), a = rdv(), b = rdv();
        if (xs() % 5 == 0) v = a;
        if (xs() % 5 == 0) v = b;
        MinMax<double> lim{std::min(a, b), std::max(a, b)};
        if (xs() % 7 == 0) lim = MinMax<double>{a, b};  // also unordered limits
        bool has = (xs() % 4) != 0;
        double v1 = v;
        bool r1 = Slic3r::apply(v1, lim);
        std::optional<double> o = has ? std::optional<double>(v) : std::nullopt;
        bool r2 = Slic3r::apply(o, lim);
        std::printf("A %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %d -> %d %016" PRIx64 " | %d %d %016" PRIx64 "\n", bits(v), bits(lim.min), bits(lim.max), int(has),
                    int(r1), bits(v1), int(r2), int(o.has_value()), bits(o.has_value() ? *o : 0.0));
    }
    for (int c = 0; c < 3000; ++c) {
        int v = int(xs() % 21) - 10, a = int(xs() % 21) - 10, b = int(xs() % 21) - 10;
        MinMax<int> lim{std::min(a, b), std::max(a, b)};
        if (xs() % 7 == 0) lim = MinMax<int>{a, b};
        bool has = (xs() % 4) != 0;
        int v1 = v;
        bool r1 = Slic3r::apply(v1, lim);
        std::optional<int> o = has ? std::optional<int>(v) : std::nullopt;
        bool r2 = Slic3r::apply(o, lim);
        std::printf("I %d %d %d %d -> %d %d | %d %d %d\n", v, lim.min, lim.max, int(has), int(r1), v1, int(r2), int(o.has_value()), o.has_value() ? *o : 0);
    }
    return 0;
}
