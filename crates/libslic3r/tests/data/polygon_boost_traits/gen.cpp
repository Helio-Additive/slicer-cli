// Native vectors for tests/polygon_boost_traits_native_parity.rs: the boost::polygon traits of Slic3r::Polygon,
// Polygons (Polygon.hpp 310-391), ExPolygon and ExPolygons (ExPolygon.hpp 498-590): the points from begin_points to
// end_points, size, winding, the holes from begin_holes to end_holes, size_holes, the elements from begin to end,
// clean, sorted, polygon_mutable_traits<Polygon>::set_points and polygon_set_mutable_traits<Polygons>::set.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Polygon.hpp"
#include "libslic3r/ExPolygon.hpp"
#include <cinttypes>
#include <cstdio>
using namespace Slic3r;
namespace bp = boost::polygon;
static uint64_t g = 0x2545F4914F6CDD1CULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static Polygon rpoly() { Polygon p; int n = int(xs() % 7); for (int i = 0; i < n; ++i) p.points.emplace_back(rc(1000000), rc(1000000)); return p; }
static void pp(const Points &ps) { std::printf(" %zu", ps.size()); for (auto &p : ps) std::printf(" %d %d", int(p.x()), int(p.y())); }
int main() {
    for (int c = 0; c < 2000; ++c) {
        Polygon a = rpoly();
        Polygons as;
        int n = int(xs() % 4);
        for (int i = 0; i < n; ++i) as.push_back(rpoly());
        ExPolygon e;
        e.contour = rpoly();
        int nh = int(xs() % 3);
        for (int i = 0; i < nh; ++i) e.holes.push_back(rpoly());
        ExPolygons es(xs() % 3, e);
        std::printf("I");
        pp(a.points);
        std::printf(" %zu", as.size()); for (auto &p : as) pp(p.points);
        pp(e.contour.points);
        std::printf(" %zu", e.holes.size()); for (auto &h : e.holes) pp(h.points);
        std::printf(" %zu ->", es.size());
        // Polygon traits
        Points it(bp::polygon_traits<Polygon>::begin_points(a), bp::polygon_traits<Polygon>::end_points(a));
        pp(it);
        std::printf(" %zu %d", bp::polygon_traits<Polygon>::size(a), int(bp::polygon_traits<Polygon>::winding(a)));
        // Polygons set traits
        std::printf(" %d %d %d", int(bp::polygon_set_traits<Polygons>::end(as) - bp::polygon_set_traits<Polygons>::begin(as)),
                    int(bp::polygon_set_traits<Polygons>::clean(as)), int(bp::polygon_set_traits<Polygons>::sorted(as)));
        // mutable traits: set_points from the first polygon of the set (or a), set from the set reversed
        Polygon dst = rpoly();
        const Points &src = as.empty() ? a.points : as[0].points;
        if (! src.empty())  // an empty range pops from an empty vector in the pin
            bp::polygon_mutable_traits<Polygon>::set_points(dst, src.begin(), src.end());
        pp(dst.points);
        Polygons dsts(xs() % 3);
        Polygons rev(as.rbegin(), as.rend());
        bp::polygon_set_mutable_traits<Polygons>::set(dsts, rev.begin(), rev.end());
        std::printf(" %zu", dsts.size()); for (auto &p : dsts) pp(p.points);
        // ExPolygon traits
        Points eit(bp::polygon_traits<ExPolygon>::begin_points(e), bp::polygon_traits<ExPolygon>::end_points(e));
        pp(eit);
        std::printf(" %zu %d", bp::polygon_traits<ExPolygon>::size(e), int(bp::polygon_traits<ExPolygon>::winding(e)));
        std::printf(" %d %u", int(bp::polygon_with_holes_traits<ExPolygon>::end_holes(e) - bp::polygon_with_holes_traits<ExPolygon>::begin_holes(e)),
                    unsigned(bp::polygon_with_holes_traits<ExPolygon>::size_holes(e)));
        std::printf(" %d %d %d\n", int(bp::polygon_set_traits<ExPolygons>::end(es) - bp::polygon_set_traits<ExPolygons>::begin(es)),
                    int(bp::polygon_set_traits<ExPolygons>::clean(es)), int(bp::polygon_set_traits<ExPolygons>::sorted(es)));
    }
    return 0;
}
