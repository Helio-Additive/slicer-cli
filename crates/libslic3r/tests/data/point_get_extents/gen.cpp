// Vectors for tests/point_get_extents_native_parity.rs (R1044): Point.cpp 251-280 get_extents, the engine's compiled
// overloads: get_extents<false / true>(const Points &), get_extents<false / true>(const VecOfPoints &) and
// get_extents(const std::vector<Vec2d> &), on random point sets (empty, single points, duplicates, points on a line).
// A: a Points set and both boxes (defined, min, max); B: a VecOfPoints and both boxes; D: Vec2d points and the box.
#include "libslic3r/Point.hpp"
#include "libslic3r/BoundingBox.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x243F6A8885A308D3ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static Points rpts() {
    Points p;
    int n = int(xs() % 6);
    int mode = int(xs() % 4);
    coord_t base = coord_t(int64_t(xs() % 2000001) - 1000000);
    for (int i = 0; i < n; ++i) {
        coord_t x = coord_t(int64_t(xs() % 2000001) - 1000000), y = coord_t(int64_t(xs() % 2000001) - 1000000);
        if (mode == 1) y = base;          // horizontal
        else if (mode == 2) x = base;     // vertical
        else if (mode == 3 && i > 0) { x = p[0].x(); y = p[0].y(); } // duplicates
        p.emplace_back(x, y);
    }
    return p;
}
static void pbb(const BoundingBox &b) { std::printf(" %d %lld %lld %lld %lld", int(b.defined), (long long)b.min.x(), (long long)b.min.y(), (long long)b.max.x(), (long long)b.max.y()); }
static void ppts(const Points &p) { std::printf(" %zu", p.size()); for (auto &q : p) std::printf(" %lld %lld", (long long)q.x(), (long long)q.y()); }
int main()
{
    for (int c = 0; c < 2000; ++c) {
        Points p = rpts();
        std::printf("A"); ppts(p); std::printf(" ->"); pbb(get_extents<false>(p)); pbb(get_extents<true>(p)); std::printf("\n");
    }
    for (int c = 0; c < 1000; ++c) {
        VecOfPoints v;
        int n = int(xs() % 4);
        for (int k = 0; k < n; ++k) v.push_back(rpts());
        std::printf("B %d", n); for (auto &p : v) ppts(p);
        std::printf(" ->"); pbb(get_extents<false>(v)); pbb(get_extents<true>(v)); std::printf("\n");
    }
    for (int c = 0; c < 1000; ++c) {
        std::vector<Vec2d> v;
        int n = int(xs() % 6);
        for (int k = 0; k < n; ++k) v.emplace_back(double(int64_t(xs() % 2000001) - 1000000) / 7., double(int64_t(xs() % 2000001) - 1000000) / 3.);
        BoundingBoxf b = get_extents(v);
        std::printf("D %d", n); for (auto &q : v) { pd(q.x()); pd(q.y()); }
        std::printf(" -> %d", int(b.defined)); pd(b.min.x()); pd(b.min.y()); pd(b.max.x()); pd(b.max.y()); std::printf("\n");
    }
    return 0;
}
