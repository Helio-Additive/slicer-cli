// Native vectors for crates/cgal-min/tests/face_filtered_graph_native_parity.rs: MeshBoolean.cpp
// 305-334's segment copy with CGAL 5.4: a Face_filtered_graph<Surface_mesh<Epick::Point_3>> of the
// whole mesh, then for every patch id `set_selected_faces(id, patch_map)` and
// CGAL::copy_face_graph(segment_mesh, out, np1) into an empty mesh. Sources built by
// PMP::polygon_soup_to_polygon_mesh from grids with holes and separate components, half of them
// PMP::stitch_borders-ed (removed elements), the patch ids random per face or in blocks (patches that
// touch only at a vertex, so the copy's non-manifold fix-up and the view's `next` / `prev` / `halfedge`
// rotations run). Each case prints the soup, the flags and the patch ids, then one line per patch:
// the copy's whole state and the vertex, halfedge and face maps in the output iterators' order.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/boost/graph/copy_face_graph.h>
#include <CGAL/boost/graph/Face_filtered_graph.h>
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

static uint64_t g_state = 0xFF6FACE5ULL;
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
        int blocks = (emitted / 2) % 2;
        std::size_t k = 1 + lcg() % 4;
        auto pid = sm.add_property_map<Mesh::Face_index, std::size_t>("f:sid", 0).first;
        for (auto f : sm.faces()) pid[f] = blocks ? (std::size_t(f.idx()) / 3) % k : lcg() % k;
        std::printf("soup %zu", pts.size());
        for (const P3 &p : pts) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        std::printf(" %zu", polys.size());
        for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
        std::printf(" flags %d %zu pids %zu", stitch, k, (std::size_t) sm.num_faces());
        for (std::size_t i = 0; i < sm.num_faces(); ++i) std::printf(" %zu", (std::size_t) pid[Mesh::Face_index(i)]);
        std::printf("\n");
        CGAL::Face_filtered_graph<Mesh> segment_mesh(sm);
        for (std::size_t id = 0; id < k; ++id) {
        segment_mesh.set_selected_faces(id, pid);
        Mesh tm;
        std::vector<std::pair<Mesh::Vertex_index, Mesh::Vertex_index>> v2v;
        std::vector<std::pair<Mesh::Halfedge_index, Mesh::Halfedge_index>> h2h;
        std::vector<std::pair<Mesh::Face_index, Mesh::Face_index>> f2f;
        CGAL::copy_face_graph(segment_mesh, tm, CGAL::parameters::vertex_to_vertex_output_iterator(std::back_inserter(v2v))
                                          .halfedge_to_halfedge_output_iterator(std::back_inserter(h2h))
                                          .face_to_face_output_iterator(std::back_inserter(f2f)));
        std::printf("seg %zu", (std::size_t) tm.num_vertices());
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
        }
        ++emitted;
    }
    return 0;
}
