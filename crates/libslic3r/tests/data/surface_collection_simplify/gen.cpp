// R1036: SurfaceCollection::simplify (SurfaceCollection.cpp 9-22) from the pinned engine. Each line: the tolerance,
// the collection (type, thickness bits, thickness_layers, bridge_angle bits, extra_perimeters, expolygon), then after
// "->" the simplified collection in the same form. The rings are jittered circles (12 to 80 points) with holes
// inside, some self-touching or crossing, so Douglas-Peucker, SimplifyPolygons and the union all have work.
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "libslic3r/SurfaceCollection.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x1F83D9ABFB41BD6BULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static Polygon ring(coord_t cx, coord_t cy, double r, double jitter, bool cw) {
    Polygon p;
    size_t n = 12 + xs() % 69;
    for (size_t i = 0; i < n; ++i) {
        double a = 2. * M_PI * double(i) / double(n);
        double rr = r * (1. + jitter * (double(xs() % 2001) / 1000. - 1.));
        p.points.emplace_back(cx + coord_t(std::lround(rr * std::cos(a))), cy + coord_t(std::lround(rr * std::sin(a))));
    }
    if (cw) p.reverse();
    return p;
}
static void poly(const Polygon &p) { std::printf(" %zu", p.points.size()); for (const Point &q : p.points) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y())); }
static void expoly(const ExPolygon &e) { std::printf(" %zu", e.holes.size()); poly(e.contour); for (const Polygon &h : e.holes) poly(h); }
static void surfaces(const Surfaces &ss) {
    std::printf(" %zu", ss.size());
    for (const Surface &s : ss) { std::printf(" %d %016" PRIx64 " %d %016" PRIx64 " %d", int(s.surface_type), bits(s.thickness), int(s.thickness_layers), bits(s.bridge_angle), int(s.extra_perimeters)); expoly(s.expolygon); }
}

int main() {
    static const double tolerances[6] = {0., 10., 250., 1000., 5000., 20000.};
    for (int c = 0; c < 600; ++c) {
        double tol = tolerances[xs() % 6];
        SurfaceCollection coll;
        for (size_t i = xs() % 4; i > 0; --i) {
            coord_t cx = coord_t(xs() % 2000001) - 1000000, cy = coord_t(xs() % 2000001) - 1000000;
            double r = 50000. + double(xs() % 450000);
            ExPolygon e;
            e.contour = ring(cx, cy, r, double(xs() % 40) / 100., false);
            for (size_t h = xs() % 3; h > 0; --h) {
                double hr = r * (0.1 + double(xs() % 30) / 100.);
                coord_t ox = coord_t((double(xs() % 1001) / 1000. - 0.5) * r), oy = coord_t((double(xs() % 1001) / 1000. - 0.5) * r);
                e.holes.push_back(ring(cx + ox, cy + oy, hr, double(xs() % 30) / 100., true));
            }
            Surface s(SurfaceType(xs() % stCount), e);
            s.thickness = double(xs() % 5) / 10.;
            s.thickness_layers = (unsigned short)(1 + xs() % 3);
            s.bridge_angle = (xs() % 2) ? -1. : double(xs() % 314) / 100.;
            s.extra_perimeters = (unsigned short)(xs() % 3);
            coll.surfaces.push_back(s);
        }
        std::printf("%016" PRIx64, bits(tol));
        surfaces(coll.surfaces);
        coll.simplify(tol);
        std::printf(" ->");
        surfaces(coll.surfaces);
        std::printf("\n");
    }
    return 0;
}
