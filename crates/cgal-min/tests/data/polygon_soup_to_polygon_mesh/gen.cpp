// Native vectors for crates/cgal-min/tests/polygon_soup_to_polygon_mesh_native_parity.rs:
// CGAL 5.4's PMP::polygon_soup_to_polygon_mesh into a Surface_mesh<Epick::Point_3>, as
// MeshBoolean.cpp:149 and TextureToColor/Repair.hpp:171 call it, on polygon-mesh soups (grids of
// quads and triangles, closed cubes and octahedra, fans) with the points and the polygons in
// shuffled order, so that Euler::add_face meets every relinking case; and PMP::face_area of every
// triangle of the result (ColorUtils.cpp:1470).
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>. Run: <binary> > vectors.txt
// Doubles are printed as IEEE-754 bits in hex; a null index as -1.
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/measure.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include <array>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;

static uint64_t g_state = 0xD1B54A32D192ED03ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static long long ix(std::size_t i) { return i == std::size_t(Mesh::Vertex_index()) || uint32_t(i) == uint32_t(-1) ? -1 : (long long) i; }

template <class T> static void shuffle(std::vector<T> &v) { for (std::size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[lcg() % i]); }

static void emit(std::vector<P3> pts, std::vector<std::vector<std::size_t>> polys) {
    // shuffle the points (renumbering the polygons) and the polygons
    std::vector<std::size_t> perm(pts.size());
    for (std::size_t i = 0; i < perm.size(); ++i) perm[i] = i;
    shuffle(perm);
    std::vector<P3> p2(pts.size());
    for (std::size_t i = 0; i < perm.size(); ++i) p2[perm[i]] = pts[i];
    for (auto &poly : polys) for (auto &j : poly) j = perm[j];
    shuffle(polys);
    for (auto &poly : polys) std::rotate(poly.begin(), poly.begin() + lcg() % poly.size(), poly.end());
    std::printf("soup %zu", p2.size());
    for (const P3 &p : p2) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
    std::printf(" %zu", polys.size());
    for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
    std::printf("\n");
    Mesh m;
    CGAL::Polygon_mesh_processing::polygon_soup_to_polygon_mesh(p2, polys, m);
    std::printf("mesh %zu", (std::size_t) m.number_of_vertices());
    for (auto v : m.vertices()) std::printf(" %lld", ix(std::size_t(m.halfedge(v))));
    std::printf(" %zu", (std::size_t) m.number_of_halfedges());
    for (auto h : m.halfedges()) std::printf(" %lld %lld %lld %lld", ix(std::size_t(m.target(h))), ix(std::size_t(m.face(h))), ix(std::size_t(m.next(h))), ix(std::size_t(m.prev(h))));
    std::printf(" %zu", (std::size_t) m.number_of_faces());
    for (auto f : m.faces()) std::printf(" %lld", ix(std::size_t(m.halfedge(f))));
    std::printf("\n");
    // PMP::face_area of every triangle (ColorUtils.cpp:1470 calls it on triangle meshes)
    std::printf("area");
    for (auto f : m.faces())
        if (m.degree(f) == 3) std::printf(" %llx", bits(CGAL::Polygon_mesh_processing::face_area(f, m)));
    std::printf("\n");
}

int main() {
    for (int t = 0; t < 120; ++t) {
        int kind = t % 4;
        std::vector<P3> pts;
        std::vector<std::vector<std::size_t>> polys;
        if (kind == 0 || kind == 3) { // a grid of quads, some split into two triangles; kind 3 adds an isolated point
            int nx = 1 + lcg() % 6, ny = 1 + lcg() % 6;
            for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) pts.emplace_back(i + 0.25 * (lcg() % 3) + 1e-3 * (lcg() % 997), j + 1e-3 * (lcg() % 991), 0.1 * (lcg() % 5));
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                std::size_t a = j * (nx + 1) + i, b = a + 1, c = a + nx + 2, d = a + nx + 1;
                switch (lcg() % 3) {
                case 0: polys.push_back({a, b, c, d}); break;
                case 1: polys.push_back({a, b, c}); polys.push_back({a, c, d}); break;
                default: polys.push_back({a, b, d}); polys.push_back({b, c, d}); break;
                }
            }
            if (kind == 3) pts.emplace_back(-1., -1., -1.);
        } else if (kind == 1) { // closed cube (quads) or octahedron (triangles)
            if (lcg() & 1) {
                for (int i = 0; i < 8; ++i) pts.emplace_back(i & 1, (i >> 1) & 1, (i >> 2) & 1);
                polys = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
            } else {
                pts = {P3(1, 0, 0), P3(-1, 0, 0), P3(0, 1, 0), P3(0, -1, 0), P3(0, 0, 1), P3(0, 0, -1)};
                polys = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
            }
        } else { // a fan around a centre, open or closed
            int n = 3 + lcg() % 8;
            pts.emplace_back(0, 0, 0);
            for (int i = 0; i < n; ++i) pts.emplace_back(std::cos(6.283185307179586 * i / n), std::sin(6.283185307179586 * i / n), 0);
            bool closed = lcg() & 1;
            for (int i = 0; i < n - (closed ? 0 : 1); ++i) polys.push_back({0, std::size_t(1 + i), std::size_t(1 + (i + 1) % n)});
        }
        emit(pts, polys);
    }
    return 0;
}
