// Native vectors for tests/bounding_box_rotate_native_parity.rs: the pin's BoundingBox::rotated (both overloads,
// BoundingBox.cpp:35-54), rotate (both, BoundingBox.hpp:205-206), scaled (BoundingBox.cpp:56-61), reset
// (BoundingBox.hpp:37) and BoundingBoxBase::scale for Point and Vec2d (BoundingBox.cpp:63-70), compiled with
// slicer_cli's flags.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: R <x0 y0 x1 y1> <angle bits> <cx cy> -> <rotated> | <rotated c> | <rotate> | <rotate c>   (boxes: def x0 y0 x1 y1)
//         S <x0 y0 x1 y1> <factor bits> -> <scaled> | <scale> | <reset>
//         F <x0 y0 x1 y1 bits> <factor bits> -> <scale bits>
#include "libslic3r/BoundingBox.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xF1357AEA2E62A9C5ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static void pb(const BoundingBox &b) { std::printf(" %d %d %d %d %d", int(b.defined), int(b.min.x()), int(b.min.y()), int(b.max.x()), int(b.max.y())); }
static BoundingBox rbox(int64_t s) {
    Point a(rc(s), rc(s)), b(rc(s), rc(s));
    return BoundingBox(Point(std::min(a.x(), b.x()), std::min(a.y(), b.y())), Point(std::max(a.x(), b.x()), std::max(a.y(), b.y())));
}
int main() {
    for (int c = 0; c < 4000; ++c) {
        int64_t s = (c % 2) ? 1000 : 30000000;
        BoundingBox b = rbox(s);
        double angle = (c % 4 == 0) ? M_PI / 2 * double(xs() % 4) : (rd() - 0.5) * 7.0;
        Point center(rc(s), rc(s));
        std::printf("R %d %d %d %d %016" PRIx64 " %d %d ->", int(b.min.x()), int(b.min.y()), int(b.max.x()), int(b.max.y()), bits(angle), int(center.x()), int(center.y()));
        pb(b.rotated(angle)); std::printf(" |");
        pb(b.rotated(angle, center)); std::printf(" |");
        BoundingBox r1 = b; r1.rotate(angle); pb(r1); std::printf(" |");
        BoundingBox r2 = b; r2.rotate(angle, center); pb(r2);
        std::printf("\n");
    }
    for (int c = 0; c < 3000; ++c) {
        int64_t s = (c % 2) ? 1000 : 20000000;
        BoundingBox b = rbox(s);
        double f = (c % 3 == 0) ? double(1 + xs() % 4) * 0.5 : rd() * 3.0;
        std::printf("S %d %d %d %d %016" PRIx64 " ->", int(b.min.x()), int(b.min.y()), int(b.max.x()), int(b.max.y()), bits(f));
        pb(b.scaled(f)); std::printf(" |");
        BoundingBox b2 = b; b2.scale(f); pb(b2); std::printf(" |");
        BoundingBox b3 = b; b3.reset(); pb(b3);
        std::printf("\n");
    }
    for (int c = 0; c < 2000; ++c) {
        Vec2d a((rd() - 0.5) * 400, (rd() - 0.5) * 400), b2((rd() - 0.5) * 400, (rd() - 0.5) * 400);
        BoundingBoxf bf(Vec2d(std::min(a.x(), b2.x()), std::min(a.y(), b2.y())), Vec2d(std::max(a.x(), b2.x()), std::max(a.y(), b2.y())));
        double f = rd() * 3.0;
        std::printf("F %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " ->", bits(bf.min.x()), bits(bf.min.y()), bits(bf.max.x()), bits(bf.max.y()), bits(f));
        bf.scale(f);
        std::printf(" %d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n", int(bf.defined), bits(bf.min.x()), bits(bf.min.y()), bits(bf.max.x()), bits(bf.max.y()));
    }
    return 0;
}
