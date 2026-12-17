// Native vectors for crates/cgal-min/tests/repair_polygon_soup_native_parity.rs.
//
// CGAL 5.4's PMP::repair_polygon_soup(points, polygons) with the default named parameters, as
// TextureToColor/Repair.hpp:142 calls it (std::vector<Epick::Point_3>,
// std::vector<std::vector<std::size_t>>), on generated soups: points on a small grid (so many
// coincide), polygons of 1 to 8 vertices with repeated consecutive vertices, pinched polygons (a
// point visited twice), duplicated polygons (the same, rotated, reversed), and unused points.
// Per case it prints the input soup and the repaired one (points with %a, polygons as index lists).
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <cstdio>
#include <cstdint>
#include <vector>

using K  = CGAL::Exact_predicates_inexact_constructions_kernel;
using P3 = K::Point_3;
namespace PMP = CGAL::Polygon_mesh_processing;

static uint64_t g_state = 0x9E3779B97F4A7C15ull;
static uint64_t next_u64() { g_state = g_state * 6364136223846793005ull + 1442695040888963407ull; return g_state >> 11; }
static int irand(int n) { return int(next_u64() % uint64_t(n)); }

static void print_soup(const char *tag, const std::vector<P3> &pts, const std::vector<std::vector<std::size_t>> &polys)
{
    std::printf("%s %zu", tag, pts.size());
    for (const P3 &p : pts) std::printf(" %a %a %a", p.x(), p.y(), p.z());
    std::printf(" | %zu", polys.size());
    for (const auto &poly : polys) {
        std::printf(" %zu", poly.size());
        for (std::size_t v : poly) std::printf(" %zu", v);
    }
    std::printf("\n");
}

int main()
{
    for (int c = 0; c < 300; ++c) {
        int g = 2 + c % 4;
        int np = 4 + irand(c < 150 ? 12 : 60);
        std::vector<P3> pts;
        for (int i = 0; i < np; ++i)
            pts.emplace_back(double(irand(g)) * 0.5, double(irand(g)) * 0.25, double(irand(2)));
        std::vector<std::vector<std::size_t>> polys;
        int nf = 1 + irand(c < 150 ? 10 : 50);
        for (int f = 0; f < nf; ++f) {
            int kind = irand(10);
            if (kind < 2 && !polys.empty()) {
                // a duplicate of an earlier polygon: same, rotated or reversed
                std::vector<std::size_t> q = polys[irand(int(polys.size()))];
                int rot = q.empty() ? 0 : irand(int(q.size()));
                std::vector<std::size_t> r;
                for (std::size_t k = 0; k < q.size(); ++k) r.push_back(q[(k + rot) % q.size()]);
                if (irand(2)) std::reverse(r.begin(), r.end());
                polys.push_back(r);
                continue;
            }
            int sz = kind < 3 ? 1 + irand(2) : (kind < 7 ? 3 : 4 + irand(5));
            std::vector<std::size_t> poly;
            for (int k = 0; k < sz; ++k) {
                if (k > 0 && irand(6) == 0) poly.push_back(poly.back()); // repeated consecutive vertex
                else poly.push_back(std::size_t(irand(np)));
            }
            polys.push_back(poly);
        }
        print_soup("in", pts, polys);
        PMP::repair_polygon_soup(pts, polys);
        print_soup("out", pts, polys);
    }
    return 0;
}
