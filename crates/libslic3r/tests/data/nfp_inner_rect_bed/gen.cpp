// Native vectors for tests/nfp_inner_rect_bed_native_parity.rs: the pin's libnest2d
// nfp::leftmostDownVertex / rightmostUpVertex / leftmostBottomVertex / referenceVertex
// (geometry_traits_nfp.hpp:150-204), nfp::nfpInnerRectBed (geometry_traits_nfp.hpp:205-247) and both
// correctNfpPosition overloads (nfpplacer.hpp:358-405) on the NFP of nfpConvexOnly, with
// RawShape = Slic3r::ExPolygon and the arrangement's box bed (Arrange.cpp), compiled with slicer_cli's
// flags. Shapes: convex hulls of random points (some translated), rectangles, and raw point lists with
// repeated coordinates (ties of the vertex order). Beds: random boxes, some smaller than the shape, some
// one unit larger or smaller (the BBS eps check).
//
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line:
//   V <n> <x y>*n -> <ldv> <ruv> <lbv> <ref>                          (four points)
//   B <bx0 by0 bx1 by1> <n> <x y>*n -> <k> <x y>*k <rx ry>             (inner rect bed)
//   C <n> <x y>*n <m> <x y>*m <tx ty> -> <k> <x y>*k | <k> <x y>*k      (raw-shape overload | item overload,
//                                                                       stationary item translated by t)
#include "libslic3r/Arrange.cpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include <cinttypes>
#include <cstdio>

using namespace Slic3r;

static uint64_t g_state = 0x452821E638D01377ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static coord_t rc(int64_t span) { return coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span); }

static Polygon rand_convex(int c) {
    Polygon p;
    int kind = int(xs() % 3);
    int64_t span = (c % 2) ? 1000000 : 300;
    if (kind == 0) {
        coord_t x = rc(span), y = rc(span), w = 1 + coord_t(xs() % uint64_t(span)), h = 1 + coord_t(xs() % uint64_t(span));
        p.points = {Point(x, y), Point(x + w, y), Point(x + w, y + h), Point(x, y + h)};
        return p;
    }
    Points pts;
    for (int i = 0; i < 4 + int(xs() % 12); ++i) pts.emplace_back(rc(span), rc(span));
    p = Geometry::convex_hull(pts);
    return p;
}

static Polygon rand_raw(int c) {
    Polygon p;
    int64_t span = (c % 3) ? 20 : 100000; // small spans: many equal x and y
    for (int i = 0; i < 1 + int(xs() % 10); ++i) p.points.emplace_back(rc(span), rc(span));
    return p;
}

static void pp(const Points &pts) {
    std::printf(" %zu", pts.size());
    for (const Point &q : pts) std::printf(" %d %d", int(q.x()), int(q.y()));
}
static void pt(const Point &q) { std::printf(" %d %d", int(q.x()), int(q.y())); }

int main() {
    using namespace libnest2d;
    // vertex helpers
    for (int c = 0; c < 3000; ++c) {
        Polygon a = (c % 2) ? rand_raw(c) : rand_convex(c);
        if (a.points.empty()) continue;
        ExPolygon sh(a);
        std::printf("V");
        pp(a.points);
        std::printf(" ->");
        pt(nfp::leftmostDownVertex(sh));
        pt(nfp::rightmostUpVertex(sh));
        pt(nfp::leftmostBottomVertex(sh));
        pt(nfp::referenceVertex(sh));
        std::printf("\n");
    }
    // nfpInnerRectBed
    for (int c = 0; c < 3000; ++c) {
        Polygon a = (c % 4 == 3) ? rand_raw(c) : rand_convex(c);
        if (a.points.empty()) continue;
        ExPolygon sh(a);
        BoundingBox sbb(a.points);
        coord_t sw = sbb.max.x() - sbb.min.x(), shh = sbb.max.y() - sbb.min.y();
        coord_t bx = rc(2000000), by = rc(2000000), bw, bh;
        int kind = int(xs() % 4);
        if (kind == 0) { bw = sw + coord_t(xs() % 3) - 1; bh = shh + coord_t(xs() % 3) - 1; }   // within one unit
        else if (kind == 1) { bw = sw + coord_t(xs() % 3) - 3; bh = shh + coord_t(xs() % 5); }  // narrower
        else { bw = coord_t(xs() % 3000000); bh = coord_t(xs() % 3000000); }
        if (bw < 0) bw = 0;
        if (bh < 0) bh = 0;
        _Box<Point> bed(Point(bx, by), Point(bx + bw, by + bh));
        auto r = nfp::nfpInnerRectBed(bed, sh);
        std::printf("B %d %d %d %d", int(bx), int(by), int(bx + bw), int(by + bh));
        pp(a.points);
        std::printf(" ->");
        pp(r.first.contour.points);
        pt(r.second);
        std::printf("\n");
    }
    // correctNfpPosition, both overloads
    for (int c = 0; c < 3000; ++c) {
        Polygon a = rand_convex(c), b = rand_convex(c);
        if (a.points.size() < 3 || b.points.size() < 3) continue;
        ExPolygon sh(a), other(b);
        Point t(rc(500000), rc(500000));
        auto r1 = nfp::nfpConvexOnly<ExPolygon, boost::rational<LargeInt>>(sh, other);
        auto r2 = r1;
        _Item<ExPolygon> orb(other);
        placers::correctNfpPosition(r1, sh, orb);
        _Item<ExPolygon> st(sh);
        st.translation(t);
        placers::correctNfpPosition(r2, st, orb);
        std::printf("C");
        pp(a.points);
        pp(b.points);
        pt(t);
        std::printf(" ->");
        pp(r1.first.contour.points);
        std::printf(" |");
        pp(r2.first.contour.points);
        std::printf("\n");
    }
    return 0;
}
