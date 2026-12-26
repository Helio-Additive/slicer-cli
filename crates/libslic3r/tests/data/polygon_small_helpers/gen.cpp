// Native vectors for tests/polygon_small_helpers_native_parity.rs: the pin's Polygon helpers
// polygons_rotate, polygons_reverse, count_points, to_polyline (Polygon.hpp:165-229), get_extents_vector
// (Polygon.cpp:443-450), Polygon::new_scale (Polygon.hpp:30-36), Polygon::convex_points / concave_points
// (Polygon.cpp:299-307, running filter_convex_concave_points_by_angle_threshold and
// filter_points_by_vectors, :263-297) and remove_sticks (Polygon.cpp:540-560, running is_stick :518-538),
// compiled with slicer_cli's flags.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: R <angle bits> <np> (<n> <x y>*)* -> <rotated polys> | <reversed polys> | <count> | <polyline pts> | <boxes>
//         S <n> (<x bits> <y bits>)* -> <n> <x y>*
//         C <angle bits> <n> <x y>* -> <convex pts> | <concave pts>
//         K <n> <x y>* -> <ret> <n> <x y>*
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Polyline.hpp"
#include "libslic3r/BoundingBox.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace Slic3r;

static uint64_t g_state = 0xBB67AE8584CAA73BULL;
static uint64_t xs() { g_state ^= g_state << 13; g_state ^= g_state >> 7; g_state ^= g_state << 17; return g_state; }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static coord_t rc(int64_t span) { return coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span); }

static Polygon rand_poly(int64_t span) {
    Polygon p;
    int n = 3 + int(xs() % 9);
    if (xs() % 2) {  // star-like (concave)
        for (int i = 0; i < n; ++i) {
            double a = 2. * M_PI * i / n, r = double(span) * ((i % 2) ? 0.4 : 1.0) * (0.5 + 0.5 * rd());
            p.points.emplace_back(coord_t(std::lround(r * std::cos(a))), coord_t(std::lround(r * std::sin(a))));
        }
    } else
        for (int i = 0; i < n; ++i) p.points.emplace_back(rc(span), rc(span));
    return p;
}
static void pp(const Points &pts) { std::printf(" %zu", pts.size()); for (const Point &q : pts) std::printf(" %d %d", int(q.x()), int(q.y())); }

int main() {
    for (int c = 0; c < 2000; ++c) {
        Polygons polys;
        int np = 1 + int(xs() % 3);
        int64_t span = (c % 2) ? 20000000 : 5000;
        for (int i = 0; i < np; ++i) polys.push_back(rand_poly(span));
        double angle = (c % 4 == 0) ? M_PI / 2 * double(xs() % 4) : (rd() - 0.5) * 7.0;
        std::printf("R %016" PRIx64 " %zu", bits(angle), polys.size());
        for (const Polygon &p : polys) pp(p.points);
        Polygons rot = polys, rev = polys;
        polygons_rotate(rot, angle);
        polygons_reverse(rev);
        std::printf(" ->");
        for (const Polygon &p : rot) pp(p.points);
        std::printf(" |");
        for (const Polygon &p : rev) pp(p.points);
        std::printf(" | %zu |", count_points(polys));
        pp(to_polyline(polys[0]).points);
        std::printf(" |");
        for (const BoundingBox &bb : get_extents_vector(polys)) std::printf(" %d %d %d %d %d", int(bb.defined), int(bb.min.x()), int(bb.min.y()), int(bb.max.x()), int(bb.max.y()));
        std::printf("\n");
    }
    for (int c = 0; c < 1500; ++c) {
        std::vector<Vec2d> v;
        int n = int(xs() % 6);
        for (int i = 0; i < n; ++i) v.emplace_back((rd() - 0.5) * 600.0, (rd() - 0.5) * 600.0);
        if (n > 0 && c % 3 == 0) v[0] = Vec2d(0.000005 * double(xs() % 5), -0.000015);
        Polygon p = Polygon::new_scale(v);
        std::printf("S %zu", v.size());
        for (const Vec2d &q : v) std::printf(" %016" PRIx64 " %016" PRIx64, bits(q.x()), bits(q.y()));
        std::printf(" ->");
        pp(p.points);
        std::printf("\n");
    }
    for (int c = 0; c < 2000; ++c) {
        Polygon p = rand_poly((c % 2) ? 20000000 : 5000);
        if (xs() % 4 == 0) p.points.insert(p.points.begin() + 1, p.points[1]);
        double angle = (c % 3 == 0) ? 0.0 : (c % 3 == 1 ? M_PI / 6 : rd() * M_PI);
        std::printf("C %016" PRIx64, bits(angle));
        pp(p.points);
        std::printf(" ->");
        pp(p.convex_points(angle));
        std::printf(" |");
        pp(p.concave_points(angle));
        std::printf("\n");
    }
    for (int c = 0; c < 2000; ++c) {
        Polygon p = rand_poly(3000);
        int ns = int(xs() % 3);
        for (int s = 0; s < ns && p.points.size() >= 2; ++s) {  // a stick: go out and come back
            size_t i = 1 + size_t(xs() % (p.points.size() - 1));
            Point a = p.points[i - 1], b = p.points[i];
            Point mid((a.x() + b.x()) / 2, (a.y() + b.y()) / 2);
            p.points.insert(p.points.begin() + i, {mid + Point(rc(800), rc(800)), mid});
        }
        std::printf("K");
        pp(p.points);
        bool r = remove_sticks(p);
        std::printf(" -> %d", int(r));
        pp(p.points);
        std::printf("\n");
    }
    return 0;
}
