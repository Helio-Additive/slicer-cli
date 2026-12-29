// Native vectors for crates/cgal-min/tests/manifoldness_native_parity.rs: CGAL 5.4's
// PMP::duplicate_non_manifold_vertices on a Surface_mesh<Epick::Point_3> built by
// PMP::polygon_soup_to_polygon_mesh (as TextureToColor/Repair.hpp builds and repairs it), on soups
// with non-manifold vertices: checkerboard grids (diagonal quads meeting at one vertex), bowties,
// open cones glued at their apex, and manifold soups; points and polygons shuffled.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>. Run: <binary> > vectors.txt
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/manifoldness.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;

static uint64_t g_state = 0x0123456789ABCDEFULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static long long ix(uint32_t i) { return i == uint32_t(-1) ? -1 : (long long) i; }
template <class T> static void shuffle(std::vector<T> &v) { for (std::size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[lcg() % i]); }

static void add_cone(std::vector<P3> &pts, std::vector<Poly> &polys, std::size_t apex, double ox, double oz) {
    int n = 3 + lcg() % 5, used = n - 1 - int(lcg() % 2); // open: at least one wedge missing
    std::size_t b = pts.size();
    for (int i = 0; i < n; ++i) pts.emplace_back(ox + std::cos(6.283185307179586 * i / n), std::sin(6.283185307179586 * i / n), oz);
    for (int i = 0; i < used; ++i) polys.push_back({apex, b + i, b + (i + 1) % n});
}

int main() {
    for (int t = 0; t < 150; ++t) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int kind = t % 4;
        if (kind == 0) { // checkerboard grid
            int nx = 2 + lcg() % 5, ny = 2 + lcg() % 5;
            for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) pts.emplace_back(i, j, 0);
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                if (((i + j) & 1) && lcg() % 4) continue;
                std::size_t a = j * (nx + 1) + i;
                if (lcg() & 1) polys.push_back({a, a + 1, a + nx + 2, a + nx + 1}); else { polys.push_back({a, a + 1, a + nx + 2}); polys.push_back({a, a + nx + 2, a + nx + 1}); }
            }
        } else if (kind == 1) { // bowties sharing a centre
            pts.emplace_back(0, 0, 0);
            int k = 2 + lcg() % 3;
            for (int i = 0; i < k; ++i) {
                double a = 6.283185307179586 * i / k;
                std::size_t b = pts.size();
                pts.emplace_back(std::cos(a), std::sin(a), 0); pts.emplace_back(std::cos(a + 0.5), std::sin(a + 0.5), 0);
                polys.push_back({0, b, b + 1});
            }
        } else if (kind == 2) { // open cones glued at their apex
            pts.emplace_back(0, 0, 0);
            int k = 2 + lcg() % 2;
            for (int i = 0; i < k; ++i) add_cone(pts, polys, 0, 0, i % 2 ? 1.0 : -1.0);
        } else { // a manifold grid
            int nx = 1 + lcg() % 4, ny = 1 + lcg() % 4;
            for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) pts.emplace_back(i, j, 0);
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) { std::size_t a = j * (nx + 1) + i; polys.push_back({a, a + 1, a + nx + 2, a + nx + 1}); }
        }
        // shuffle the points and the polygons
        std::vector<std::size_t> perm(pts.size());
        for (std::size_t i = 0; i < perm.size(); ++i) perm[i] = i;
        shuffle(perm);
        std::vector<P3> p2(pts.size());
        for (std::size_t i = 0; i < perm.size(); ++i) p2[perm[i]] = pts[i];
        for (auto &poly : polys) for (auto &j : poly) j = perm[j];
        shuffle(polys);
        std::printf("soup %zu", p2.size());
        for (const P3 &p : p2) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        std::printf(" %zu", polys.size());
        for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
        std::printf("\n");
        Mesh m;
        CGAL::Polygon_mesh_processing::polygon_soup_to_polygon_mesh(p2, polys, m);
        std::size_t n = CGAL::Polygon_mesh_processing::duplicate_non_manifold_vertices(m);
        std::printf("mesh %zu %zu", n, (std::size_t) m.number_of_vertices());
        for (auto v : m.vertices()) std::printf(" %lld %llx %llx %llx", ix(uint32_t(m.halfedge(v))), bits(m.point(v).x()), bits(m.point(v).y()), bits(m.point(v).z()));
        std::printf(" %zu", (std::size_t) m.number_of_halfedges());
        for (auto h : m.halfedges()) std::printf(" %lld %lld %lld %lld", ix(uint32_t(m.target(h))), ix(uint32_t(m.face(h))), ix(uint32_t(m.next(h))), ix(uint32_t(m.prev(h))));
        std::printf(" %zu", (std::size_t) m.number_of_faces());
        for (auto f : m.faces()) std::printf(" %lld", ix(uint32_t(m.halfedge(f))));
        std::printf("\n");
    }
    return 0;
}
