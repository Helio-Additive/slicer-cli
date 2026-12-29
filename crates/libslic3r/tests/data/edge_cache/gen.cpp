// Native vectors for tests/edge_cache_native_parity.rs: libnest2d's placers::EdgeCache<ExPolygon>
// (nfpplacer.hpp:155-353: createCache, stride, fetchCorners / fetchHoleCorners, coords on the contour and on
// the holes, circumference, holeCount) as the arrangement's placer uses it on its NFPs, compiled with
// slicer_cli's flags. Shapes: NFPs of convex pairs (nfpConvexOnly), closed rectangles (the inner bed NFP),
// random contours with holes, repeated points and zero-length edges; accuracies as the float the placer's
// config holds (1, 0.65, 0.5, 0.1 and random).
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: S <acc bits> <ncontour> <x y>* <nholes> (<n> <x y>*)* -> <circ bits> <ncorners> <c bits>* <ncoords> (<rel bits> <x> <y>)*
//         then per hole: | <circ bits> <ncorners> <c bits>* <ncoords> (<rel bits> <x> <y>)*
#include "libslic3r/Arrange.cpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>

using namespace Slic3r;

static uint64_t g_state = 0xA4093822299F31D0ULL;
static uint64_t xs() { g_state ^= g_state << 13; g_state ^= g_state >> 7; g_state ^= g_state << 17; return g_state; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static coord_t rc(int64_t span) { return coord_t(int64_t(xs() % uint64_t(2 * span + 1)) - span); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }

static Polygon rand_hull(int64_t span, int k) {
    Points pts;
    for (int i = 0; i < k; ++i) pts.emplace_back(rc(span), rc(span));
    return Geometry::convex_hull(pts);
}

template<class EC> static void dump(const EC &ec, int hidx) {
    const std::vector<double> &cs = hidx < 0 ? ec.corners() : ec.corners(unsigned(hidx));
    double circ = hidx < 0 ? ec.circumference() : ec.circumference(unsigned(hidx));
    std::printf(" %016" PRIx64 " %zu", bits(circ), cs.size());
    for (double c : cs) std::printf(" %016" PRIx64, bits(c));
    std::vector<double> rel = {0.0, 1.0, 0.5};
    for (double c : cs) rel.push_back(c);
    for (int k = 0; k < 12; ++k) rel.push_back(rd());
    std::printf(" %zu", rel.size());
    for (double r : rel) {
        auto p = hidx < 0 ? ec.coords(r) : ec.coords(unsigned(hidx), r);
        std::printf(" %016" PRIx64 " %d %d", bits(r), int(p.x()), int(p.y()));
    }
}

int main() {
    using namespace libnest2d;
    const float accs[] = {1.f, 0.65f, 0.5f, 0.1f};
    for (int c = 0; c < 2500; ++c) {
        ExPolygon sh;
        int kind = int(xs() % 4);
        int64_t span = (c % 2) ? 20000000 : 3000;
        if (kind == 0) {
            Polygon a = rand_hull(span, 4 + int(xs() % 10)), b = rand_hull(span, 4 + int(xs() % 10));
            if (a.points.size() < 3 || b.points.size() < 3) continue;
            sh = nfp::nfpConvexOnly<ExPolygon, boost::rational<LargeInt>>(ExPolygon(a), ExPolygon(b)).first;
        } else if (kind == 1) {
            coord_t x = rc(span), y = rc(span), w = coord_t(xs() % uint64_t(span)), h = coord_t(xs() % uint64_t(span));
            sh.contour.points = {Point(x, y + h), Point(x + w, y + h), Point(x + w, y), Point(x, y), Point(x, y + h)};
        } else {
            Polygon a = rand_hull(span, 3 + int(xs() % 30));
            if (a.points.size() < 2) continue;
            sh.contour = a;
            if (kind == 3 && a.points.size() > 2) sh.contour.points.insert(sh.contour.points.begin() + 1, sh.contour.points[1]);
            int nh = int(xs() % 3);
            for (int h = 0; h < nh; ++h) {
                Polygon hp = rand_hull(span / 4, 3 + int(xs() % 8));
                if (hp.points.size() >= 2) sh.holes.push_back(hp);
            }
        }
        float acc = (c % 5 == 4) ? float(0.01 + 0.99 * rd()) : accs[c % 4];
        placers::EdgeCache<ExPolygon> ec(sh);
        ec.accuracy(acc);
        std::printf("S %016" PRIx64 " %zu", bits(double(acc)), sh.contour.points.size());
        for (const Point &q : sh.contour.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        std::printf(" %zu", sh.holes.size());
        for (const Polygon &h : sh.holes) {
            std::printf(" %zu", h.points.size());
            for (const Point &q : h.points) std::printf(" %d %d", int(q.x()), int(q.y()));
        }
        std::printf(" ->");
        dump(ec, -1);
        for (size_t h = 0; h < ec.holeCount(); ++h) { std::printf(" |"); dump(ec, int(h)); }
        std::printf("\n");
    }
    return 0;
}
