// Native vectors for crates/cgal-min/tests/orient_polygon_soup_native_parity.rs: CGAL 5.4's
// PMP::orient_polygon_soup(points, polygons), as MeshBoolean.cpp:148 and TextureToColor/Repair.hpp:156
// call it, on soups whose polygons are randomly reversed, with non-manifold edges (three or four
// polygons on one edge), non-manifold vertices (bowties, cones touching at an apex), duplicated
// polygons and isolated points, the polygons in shuffled order.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>. Run: <binary> > vectors.txt
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_mesh_processing/orient_polygon_soup.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include <array>
#include <cmath>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;

static uint64_t g_state = 0x8BADF00D12345677ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
template <class T> static void shuffle(std::vector<T> &v) { for (std::size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[lcg() % i]); }

static void print_soup(const char *tag, const std::vector<P3> &pts, const std::vector<Poly> &polys) {
    std::printf("%s %zu", tag, pts.size());
    for (const P3 &p : pts) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
    std::printf(" %zu", polys.size());
    for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
    std::printf("\n");
}

static void add_mesh(std::vector<P3> &pts, std::vector<Poly> &polys, int kind, double ox) {
    std::size_t b = pts.size();
    if (kind == 0) { // grid
        int nx = 1 + lcg() % 5, ny = 1 + lcg() % 5;
        for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) pts.emplace_back(ox + i, j, 0);
        for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
            std::size_t a = b + j * (nx + 1) + i, c = a + nx + 2;
            if (lcg() & 1) polys.push_back({a, a + 1, c, a + nx + 1}); else { polys.push_back({a, a + 1, c}); polys.push_back({a, c, a + nx + 1}); }
        }
    } else if (kind == 1) { // cube
        for (int i = 0; i < 8; ++i) pts.emplace_back(ox + (i & 1), (i >> 1) & 1, (i >> 2) & 1);
        for (Poly p : std::vector<Poly>{{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}}) { for (auto &j : p) j += b; polys.push_back(p); }
    } else { // cone (fan) with apex b, open or closed by a base polygon
        int n = 3 + lcg() % 6;
        pts.emplace_back(ox, 0, 1);
        for (int i = 0; i < n; ++i) pts.emplace_back(ox + std::cos(6.283185307179586 * i / n), std::sin(6.283185307179586 * i / n), 0);
        for (int i = 0; i < n; ++i) polys.push_back({b, b + 1 + i, b + 1 + (i + 1) % n});
        if (lcg() & 1) { Poly base; for (int i = n - 1; i >= 0; --i) base.push_back(b + 1 + i); polys.push_back(base); }
    }
}

int main() {
    for (int t = 0; t < 200; ++t) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int nmesh = 1 + lcg() % 2;
        for (int m = 0; m < nmesh; ++m) add_mesh(pts, polys, lcg() % 3, 3.0 * m);
        int special = lcg() % 6;
        if (special == 1 && !polys.empty()) { // a third and fourth polygon on an edge
            Poly p = polys[lcg() % polys.size()];
            pts.emplace_back(0.5, 0.5, 5.0); pts.emplace_back(0.5, -0.5, 5.0);
            polys.push_back({p[0], p[1], pts.size() - 2});
            if (lcg() & 1) polys.push_back({p[1], p[0], pts.size() - 1});
        } else if (special == 2 && nmesh == 2) { // glue the two meshes at one vertex (non-manifold vertex)
            std::size_t keep = 0, drop = pts.size() - 1;
            for (auto &poly : polys) for (auto &j : poly) if (j == drop) j = keep;
        } else if (special == 3 && !polys.empty()) { // a duplicated polygon
            polys.push_back(polys[lcg() % polys.size()]);
        } else if (special == 4) { // a bowtie
            std::size_t c = pts.size();
            pts.emplace_back(10, 0, 0); pts.emplace_back(11, 1, 0); pts.emplace_back(11, -1, 0); pts.emplace_back(9, 1, 0); pts.emplace_back(9, -1, 0);
            polys.push_back({c, c + 1, c + 2}); polys.push_back({c, c + 3, c + 4});
        } else if (special == 5) {
            pts.emplace_back(-7, -7, -7); // isolated point
        }
        for (auto &poly : polys) if (lcg() % 3 == 0) std::reverse(poly.begin(), poly.end());
        shuffle(polys);
        print_soup("soup", pts, polys);
        bool r = CGAL::Polygon_mesh_processing::orient_polygon_soup(pts, polys);
        std::printf("ret %d\n", int(r));
        print_soup("out", pts, polys);
    }
    return 0;
}
