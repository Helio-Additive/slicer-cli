// Native vectors for tests/voronoi_visual_utils_native_parity.rs: Geometry/VoronoiVisualUtils.hpp of the pin
// (Slic3r::Voronoi::Internal color_exterior, clip_infinite_edge and through it retrieve_point) on the boost
// Voronoi diagram of the edges of random polygons (Geometry::VoronoiDiagram, construct_voronoi without repair).
// Per case: the segments, then the vertex and edge colors after color_exterior of every infinite edge, then for
// every infinite edge the clipped points (I), for every finite curved edge the points of sample_curved_edge (Q) with
// max_dist 400, or H when an end of the edge is a NaN vertex of the unrepaired diagram (or the point site lies on the
// segment's line): there the pin's discretize never returns (every distance is NaN), so the case is listed, not run
// (%016llx doubles).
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
            } else if (e.is_curved()) {
                // The point site and the segment of the parabola, as sample_curved_edge picks them.
                const auto *cell = e.cell();
                const auto *twin_cell = e.twin()->cell();
                point_type pt = cell->contains_point() ? retrieve_point(no_points, segments, *cell) : retrieve_point(no_points, segments, *twin_cell);
                segment_type sg = cell->contains_point() ? segments[twin_cell->source_index()] : segments[cell->source_index()];
                double sx = sg.high().x() - sg.low().x(), sy = sg.high().y() - sg.low().y();
                double px = pt.x() - sg.low().x(), py = pt.y() - sg.low().y();
                double rot_y = sx * py - sy * px;
                bool finite = std::isfinite(e.vertex0()->x()) && std::isfinite(e.vertex0()->y()) &&
                              std::isfinite(e.vertex1()->x()) && std::isfinite(e.vertex1()->y());
                if (rot_y == 0. || ! finite) {
                    // A vertex the unrepaired diagram left at NaN (boost's degenerate output), or the point site on
                    // the segment's line: every distance in discretize is NaN, `dist <= max_dist_transformed` never
                    // holds and discretize never returns (the pin hangs). Listed, not run.
                    std::printf("H %zu\n", ei);
                    continue;
                }
                out.emplace_back(e.vertex0()->x(), e.vertex0()->y());
                out.emplace_back(e.vertex1()->x(), e.vertex1()->y());
                sample_curved_edge(no_points, segments, e, out, 400.);
                kind = 'Q';
            } else
                continue;
            std::printf("%c %zu %zu", kind, ei, out.size());
            for (const auto &p : out) { pd(p.x()); pd(p.y()); }
            std::printf("\n");
        }
    }
    return 0;
}
