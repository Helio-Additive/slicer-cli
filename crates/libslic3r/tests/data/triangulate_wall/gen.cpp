// Vectors for tests/triangulate_wall_native_parity.rs (R1041): TriangulateWall.hpp 116-140
// triangulate_wall<float, int> (the template the engine instantiates, compiled here with the engine's flags) on
// random polygon pairs: the same polygon twice (straight walls, as SLA/Pad.cpp 45-51), a polygon and a scaled /
// shifted copy, and two unrelated star polygons with different vertex counts.
#include "libslic3r/TriangulateWall.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static Polygon star(double cx, double cy, double r, int n)
{
    Polygon p;
    for (int i = 0; i < n; ++i) {
        double a = 2. * PI * (i + 0.3 * rd()) / n, rr = r * (0.6 + 0.4 * rd());
        p.points.emplace_back(scaled(cx + rr * std::cos(a)), scaled(cy + rr * std::sin(a)));
    }
    return p;
}
static void print_poly(const char *tag, const Polygon &p)
{
    std::printf("%s %zu", tag, p.size());
    for (const Point &q : p.points) std::printf(" %lld %lld", (long long)q.x(), (long long)q.y());
    std::printf("\n");
}
int main()
{
    for (int c = 0; c < 300; ++c) {
        double cx = (rd() - 0.5) * 100., cy = (rd() - 0.5) * 100., r = 1. + rd() * 40.;
        Polygon lower = star(cx, cy, r, 3 + int(xs() % 40)), upper;
        switch (c % 3) {
        case 0: upper = lower; break;
        case 1: {
            double k = 0.5 + rd();
            for (const Point &q : lower.points)
                upper.points.emplace_back(coord_t(std::round((q.x() - scaled(cx)) * k)) + scaled(cx + rd() - 0.5), coord_t(std::round((q.y() - scaled(cy)) * k)) + scaled(cy));
            break;
        }
        default: upper = star(cx + rd() - 0.5, cy + rd() - 0.5, r * (0.5 + rd()), 3 + int(xs() % 40));
        }
        if (c % 17 == 0) upper.points.resize(2); // fewer than 3 points: nothing
        double lz = (rd() - 0.5) * 10., uz = lz + rd() * 5.;
        print_poly("L", lower);
        print_poly("U", upper);
        std::printf("Z"); pd(lz); pd(uz); std::printf("\n");
        std::vector<Vec3f> pts;
        std::vector<Vec3i> ind;
        triangulate_wall(pts, ind, lower, upper, lz, uz);
        std::printf("P %zu", pts.size());
        for (auto &v : pts) { pf(v.x()); pf(v.y()); pf(v.z()); }
        std::printf("\nI %zu", ind.size());
        for (auto &f : ind) std::printf(" %d %d %d", f(0), f(1), f(2));
        std::printf("\n");
    }
    return 0;
}
