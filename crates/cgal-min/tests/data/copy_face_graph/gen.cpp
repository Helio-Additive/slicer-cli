// Native vectors for crates/cgal-min/tests/copy_face_graph_native_parity.rs: CGAL 5.4's
// CGAL::copy_face_graph(sm, tm, np1) (boost/graph/copy_face_graph.h) from a Surface_mesh<Epick::Point_3>
// into another, as MeshBoolean.cpp 334 copies a segment into an empty mesh: sources built by
// PMP::polygon_soup_to_polygon_mesh from grids with holes and separate components, half of them
// then PMP::stitch_borders-ed (patches carry their own copies of shared points, so the source holds
// removed vertices and edges that the copy skips), copied into an empty target or one that already
// holds a triangle. Each line prints the soup and the flags, then the target's whole state (per
// vertex its halfedge and point, per halfedge target, face, next, prev, per face its halfedge) and
// the vertex, halfedge and face maps in the order the output iterators receive them.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/boost/graph/copy_face_graph.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/stitch_borders.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include <utility>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;

static uint64_t g_state = 0xC0F7FACEULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static long long ix(uint32_t i) { return i == uint32_t(-1) ? -1 : (long long) i; }

int main() {
    int emitted = 0;
    while (emitted < 200) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int comps = 1 + lcg() % 2;
        for (int c = 0; c < comps; ++c) {
            int nx = 1 + lcg() % 5, ny = 1 + lcg() % 4, split = (lcg() % 2) ? int(lcg() % (nx + 1)) : nx + 1;
            std::size_t b = pts.size();
            for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) pts.emplace_back(i + 10.0 * c, j, 0.2 * rnd());
            std::size_t b2 = pts.size(); // copies of the points for the cells right of `split`
            for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) pts.push_back(pts[b + j * (nx + 1) + i]);
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                if (nx * ny > 2 && lcg() % 7 == 0) continue; // a hole
                std::size_t base = i >= split ? b2 : b;
                std::size_t a = base + j * (nx + 1) + i;
                polys.push_back({a, a + 1, a + nx + 2});
                polys.push_back({a, a + nx + 2, a + nx + 1});
            }
        }
        if (polys.empty()) continue;
        if (!CGAL::Polygon_mesh_processing::is_polygon_soup_a_polygon_mesh(polys)) continue;
        Mesh sm;
        CGAL::Polygon_mesh_processing::polygon_soup_to_polygon_mesh(pts, polys, sm);
        int stitch = emitted % 2;
        if (stitch) CGAL::Polygon_mesh_processing::stitch_borders(sm);
        int prefill = (emitted % 3) == 0;
        Mesh tm;
        if (prefill) { auto v0 = tm.add_vertex(P3(5, 5, 5)), v1 = tm.add_vertex(P3(6, 5, 5)), v2 = tm.add_vertex(P3(5, 6, 5)); tm.add_face(v0, v1, v2); }
        std::vector<std::pair<Mesh::Vertex_index, Mesh::Vertex_index>> v2v;
        std::vector<std::pair<Mesh::Halfedge_index, Mesh::Halfedge_index>> h2h;
        std::vector<std::pair<Mesh::Face_index, Mesh::Face_index>> f2f;
        CGAL::copy_face_graph(sm, tm, CGAL::parameters::vertex_to_vertex_output_iterator(std::back_inserter(v2v))
                                          .halfedge_to_halfedge_output_iterator(std::back_inserter(h2h))
                                          .face_to_face_output_iterator(std::back_inserter(f2f)));
        std::printf("soup %zu", pts.size());
        for (const P3 &p : pts) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        std::printf(" %zu", polys.size());
        for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
        std::printf(" flags %d %d\n", stitch, prefill);
        std::printf("tm %zu", (std::size_t) tm.num_vertices());
        for (std::size_t i = 0; i < tm.num_vertices(); ++i) {
            Mesh::Vertex_index v(i);
            std::printf(" %lld %llx %llx %llx", ix(uint32_t(tm.halfedge(v))), bits(tm.point(v).x()), bits(tm.point(v).y()), bits(tm.point(v).z()));
        }
        std::printf(" %zu", (std::size_t) tm.num_halfedges());
        for (std::size_t i = 0; i < tm.num_halfedges(); ++i) {
            Mesh::Halfedge_index h(i);
            std::printf(" %lld %lld %lld %lld", ix(uint32_t(tm.target(h))), ix(uint32_t(tm.face(h))), ix(uint32_t(tm.next(h))), ix(uint32_t(tm.prev(h))));
        }
        std::printf(" %zu", (std::size_t) tm.num_faces());
        for (std::size_t i = 0; i < tm.num_faces(); ++i) std::printf(" %lld", ix(uint32_t(tm.halfedge(Mesh::Face_index(i)))));
        std::printf(" maps %zu", v2v.size());
        for (auto &p : v2v) std::printf(" %u %u", uint32_t(p.first), uint32_t(p.second));
        std::printf(" %zu", h2h.size());
        for (auto &p : h2h) std::printf(" %u %u", uint32_t(p.first), uint32_t(p.second));
        std::printf(" %zu", f2f.size());
        for (auto &p : f2f) std::printf(" %u %u", uint32_t(p.first), uint32_t(p.second));
        std::printf("\n");
        ++emitted;
    }
    return 0;
}
