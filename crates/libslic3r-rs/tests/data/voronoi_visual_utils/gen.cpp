// Native vectors for tests/voronoi_visual_utils_native_parity.rs: Geometry/VoronoiVisualUtils.hpp of the pin
// (Slic3r::Voronoi::Internal color_exterior, clip_infinite_edge and through it retrieve_point) on the boost
// Voronoi diagram of the edges of random polygons (Geometry::VoronoiDiagram, construct_voronoi without repair).
// Per case: the segments, then the vertex and edge colors after color_exterior of every infinite edge, then for
// every infinite edge the clipped points (%016llx doubles). sample_curved_edge is left out: boost's discretize did not
// return on one of these diagrams (a curved edge whose point site is an end of its segment).
#include "libslic3r/Geometry/VoronoiVisualUtils.hpp"
#include <boost/log/core.hpp>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xC2B2AE3D27D4EB4FULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main() {
    boost::log::core::get()->set_logging_enabled(false);
    using namespace Slic3r::Voronoi::Internal;
    for (int c = 0; c < 300; ++c) {
        int n = 3 + int(xs() % 10);
        std::vector<double> ang;
        for (int i = 0; i < n; ++i) ang.push_back(rd() * 2 * M_PI);
        std::sort(ang.begin(), ang.end());
        Lines lines;
        Points pts;
        for (int i = 0; i < n; ++i) {
            double r = 100000 + rd() * 900000;
            pts.emplace_back(coord_t(std::lround(r * std::cos(ang[i]))), coord_t(std::lround(r * std::sin(ang[i]))));
        }
        for (int i = 0; i < n; ++i)
            if (pts[i] != pts[(i + 1) % n]) lines.emplace_back(pts[i], pts[(i + 1) % n]);
        Geometry::VoronoiDiagram vd;
        vd.construct_voronoi(lines.begin(), lines.end(), false);
        std::vector<segment_type> segments;
        for (const Line &l : lines)
            segments.emplace_back(point_type(double(l.a.x()), double(l.a.y())), point_type(double(l.b.x()), double(l.b.y())));
        Points no_points;
        std::printf("S %zu", lines.size());
        for (const Line &l : lines) std::printf(" %d %d %d %d", int(l.a.x()), int(l.a.y()), int(l.b.x()), int(l.b.y()));
        std::printf("\n");
        for (auto it = vd.edges().begin(); it != vd.edges().end(); ++it)
            if (it->is_infinite()) color_exterior(&(*it));
        std::printf("C %zu", vd.vertices().size());
        for (const auto &v : vd.vertices()) std::printf(" %zu", v.color());
        std::printf(" %zu", vd.edges().size());
        for (const auto &e : vd.edges()) std::printf(" %zu", e.color());
        std::printf("\n");
        for (size_t ei = 0; ei < vd.edges().size(); ++ei) {
            const auto &e = vd.edges()[ei];
            std::vector<point_type> out;
            char kind;
            if (e.is_infinite()) {
                clip_infinite_edge(no_points, segments, e, 2000000., &out);
                kind = 'I';
            } else
                continue;
            std::printf("%c %zu %zu", kind, ei, out.size());
            for (const auto &p : out) { pd(p.x()); pd(p.y()); }
            std::printf("\n");
        }
    }
    return 0;
}
