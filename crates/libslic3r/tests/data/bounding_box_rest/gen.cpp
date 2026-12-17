// Native vectors for tests/bounding_box_rest_native_parity.rs: the pin's BoundingBoxBase / BoundingBox3Base merge
// (a point, a point set, another box; BoundingBox.cpp:73-160) and contains (a point, another box; BoundingBox.hpp
// 50-54, 150-154) on BoundingBox (Point) and BoundingBox3 (Vec3crd), from defined and undefined boxes, compiled
// with slicer_cli's flags. Point sets have one to four points: BoundingBoxBase(It, It) leaves the box of an
// empty range uninitialised (BoundingBox.hpp:26-34), undefined in the pin.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: B <op> <box: def x0 y0 x1 y1> <args> -> <result box or bool>   (2D; op 0 point, 1 points, 2 box, 3 contains point, 4 contains box)
//         C <op> <box: def x0 y0 z0 x1 y1 z1> <args> -> ...               (3D)
#include "libslic3r/BoundingBox.cpp"  // the template bodies (BoundingBox3Base<Vec3crd> is not instantiated in the library)
#include <cinttypes>
#include <cstdio>
using namespace Slic3r;
static uint64_t g = 0xC0FFEE1234ABCDEFULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static void pb(const BoundingBox &b) { std::printf(" %d %d %d %d %d", int(b.defined), int(b.min.x()), int(b.min.y()), int(b.max.x()), int(b.max.y())); }
static void pb3(const BoundingBox3 &b) { std::printf(" %d %d %d %d %d %d %d", int(b.defined), int(b.min.x()), int(b.min.y()), int(b.min.z()), int(b.max.x()), int(b.max.y()), int(b.max.z())); }
static BoundingBox rb(int64_t s) {
    if (xs() % 4 == 0) return BoundingBox();
    Point a(rc(s), rc(s)), b(rc(s), rc(s));
    return BoundingBox(Point(std::min(a.x(), b.x()), std::min(a.y(), b.y())), Point(std::max(a.x(), b.x()), std::max(a.y(), b.y())));
}
static BoundingBox3 rb3(int64_t s) {
    if (xs() % 4 == 0) return BoundingBox3();
    Points3 pts = {Vec3crd(rc(s), rc(s), rc(s)), Vec3crd(rc(s), rc(s), rc(s))};
    return BoundingBox3(pts);
}
int main() {
    for (int c = 0; c < 4000; ++c) {
        int64_t s = (c % 2) ? 20 : 30000000;
        int op = int(xs() % 5);
        BoundingBox b = rb(s);
        std::printf("B %d", op);
        pb(b);
        if (op == 0) { Point p(rc(s), rc(s)); std::printf(" %d %d ->", int(p.x()), int(p.y())); b.merge(p); pb(b); }
        else if (op == 1) { Points pts; for (int i = 0, n = 1 + int(xs() % 4); i < n; ++i) pts.emplace_back(rc(s), rc(s)); std::printf(" %zu", pts.size()); for (auto &q : pts) std::printf(" %d %d", int(q.x()), int(q.y())); std::printf(" ->"); b.merge(pts); pb(b); }
        else if (op == 2) { BoundingBox o = rb(s); pb(o); std::printf(" ->"); b.merge(o); pb(b); }
        else if (op == 3) { Point p(rc(s), rc(s)); std::printf(" %d %d -> %d", int(p.x()), int(p.y()), int(b.contains(p))); }
        else { BoundingBox o = rb(s); pb(o); std::printf(" -> %d", int(b.contains(o))); }
        std::printf("\n");
    }
    for (int c = 0; c < 4000; ++c) {
        int64_t s = (c % 2) ? 20 : 30000000;
        int op = int(xs() % 5);
        BoundingBox3 b = rb3(s);
        std::printf("C %d", op);
        pb3(b);
        if (op == 0) { Vec3crd p(rc(s), rc(s), rc(s)); std::printf(" %d %d %d ->", int(p.x()), int(p.y()), int(p.z())); b.merge(p); pb3(b); }
        else if (op == 1) { Points3 pts; for (int i = 0, n = 1 + int(xs() % 3); i < n; ++i) pts.emplace_back(rc(s), rc(s), rc(s)); std::printf(" %zu", pts.size()); for (auto &q : pts) std::printf(" %d %d %d", int(q.x()), int(q.y()), int(q.z())); std::printf(" ->"); b.merge(pts); pb3(b); }
        else if (op == 2) { BoundingBox3 o = rb3(s); pb3(o); std::printf(" ->"); b.merge(o); pb3(b); }
        else if (op == 3) { Vec3crd p(rc(s), rc(s), rc(s)); std::printf(" %d %d %d -> %d", int(p.x()), int(p.y()), int(p.z()), int(b.contains(p))); }
        else { BoundingBox3 o = rb3(s); pb3(o); std::printf(" -> %d", int(b.contains(o))); }
        std::printf("\n");
    }
    return 0;
}
