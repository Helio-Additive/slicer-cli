// Native vectors for crates/libslic3r-rs/tests/voronoi_planar_intersection_native_parity.rs: the
// pin's VoronoiUtilsCgal::is_voronoi_diagram_planar_intersection (VoronoiUtilsCgal.cpp 146-178:
// the finite linear edges of the diagram as Epeck segments, CGAL::compute_intersection_points) and
// is_voronoi_diagram_planar_angle (290-324, with the LinesIt instantiation: the edges around every
// vertex in counter-clockwise order, parabolic tangents through the filtered predicates) on
// Geometry::VoronoiDiagram built with construct_voronoi(lines, false) (no repair) from: random
// star polygons, polygons with spikes and nearly collinear vertices, and random segment soups that
// do not cross (a fan of chords from one point, parallel strips).
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include "libslic3r/Geometry/Voronoi.hpp"
#include "libslic3r/Geometry/VoronoiUtilsCgal.hpp"
#include "libslic3r/Line.hpp"
#include <boost/log/core.hpp>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

using namespace Slic3r;

static uint64_t g_state = 0x9E3779B97F4A7C15ULL;
static uint32_t xs() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rd() { return double(xs()) / 4294967296.0; }

int main() {
    boost::log::core::get()->set_logging_enabled(false);
    for (int c = 0; c < 300; ++c) {
        Lines lines;
        int kind = c % 3;
        if (kind < 2) { // a star polygon, with spikes and nearly collinear vertices for kind 1
            int n = 3 + int(xs() % 14);
            std::vector<double> ang;
            for (int i = 0; i < n; ++i) ang.push_back(rd() * 2 * M_PI);
            std::sort(ang.begin(), ang.end());
            Points pts;
            for (int i = 0; i < n; ++i) {
                double r = 100000 + rd() * 900000;
                if (kind == 1 && xs() % 3 == 0) r = 1000 + rd() * 5000;  // a deep notch
                pts.emplace_back(coord_t(std::lround(r * std::cos(ang[i]))), coord_t(std::lround(r * std::sin(ang[i]))));
                if (kind == 1 && xs() % 4 == 0) { // a nearly collinear extra vertex
                    double a2 = ang[i] + 1e-6;
                    pts.emplace_back(coord_t(std::lround((r + 1) * std::cos(a2))), coord_t(std::lround((r + 1) * std::sin(a2))));
                }
            }
            for (size_t i = 0; i < pts.size(); ++i)
                if (pts[i] != pts[(i + 1) % pts.size()]) lines.emplace_back(pts[i], pts[(i + 1) % pts.size()]);
        } else { // chords of a fan from the origin and parallel strips
            int n = 2 + int(xs() % 12);
            for (int i = 0; i < n; ++i) {
                double a = (i + rd() * 0.5) * M_PI / n;
                double r0 = 1000 + rd() * 1000, r1 = 200000 + rd() * 800000;
                lines.emplace_back(Point(coord_t(r0 * std::cos(a)), coord_t(r0 * std::sin(a))), Point(coord_t(r1 * std::cos(a)), coord_t(r1 * std::sin(a))));
            }
            int m = int(xs() % 4);
            for (int i = 0; i < m; ++i) {
                coord_t y = -100000 - i * 1000 - coord_t(xs() % 500);
                lines.emplace_back(Point(-500000 + coord_t(xs() % 1000), y), Point(500000, y + coord_t(xs() % 3)));
            }
        }
        Geometry::VoronoiDiagram vd;
        vd.construct_voronoi(lines.begin(), lines.end(), false);
        bool planar = Geometry::VoronoiUtilsCgal::is_voronoi_diagram_planar_intersection(vd);
        bool planar_angle = Geometry::VoronoiUtilsCgal::is_voronoi_diagram_planar_angle(vd, lines.begin(), lines.end());
        std::printf("S %zu", lines.size());
        for (const Line &l : lines) std::printf(" %d %d %d %d", int(l.a.x()), int(l.a.y()), int(l.b.x()), int(l.b.y()));
        std::printf(" r %d a %d\n", int(planar), int(planar_angle));
    }
    return 0;
}
