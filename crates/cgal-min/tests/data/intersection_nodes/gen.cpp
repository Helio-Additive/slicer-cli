// Native vectors for crates/cgal-min/tests/intersection_nodes_native_parity.rs: CGAL 5.4's
// Polygon_mesh_processing::Corefinement::Intersection_nodes<Mesh, VPM, VPM, true, false> (the
// specialisation MeshBoolean's corefinement of Epick meshes instantiates) and Epeck: add_new_node(h_a,
// f_b, tm_a, tm_b, vpm_a, vpm_b) for every edge of tm_a's triangles against every face of tm_b
// (Epeck's Construct_plane_line_intersection_point_3, the exact point made at once when an
// approximate coordinate is not within To_double's relative precision), then Epeck's Orientation_3 on
// runs of four nodes and on three nodes with an input point (the exact stage refines the nodes'
// approximations), then the corefinement's predicates (predicates.h: sorted_around_edge,
// p_is_below_q, are_triangles_coplanar_same_side, Less_along_a_halfedge) and Epeck's
// Coplanar_orientation_3 and Collinear_are_strictly_ordered_along_line_3 on runs of nodes, then
// nodes[i] (Cartesian_converter<Epeck, Epick>). Families: random coordinates,
// small integers, large offsets, nearly parallel edges (the approximation throws: the exact point
// at once), the plane z = 0 with unit edges (den exactly 1), and coplanar nodes (one face, many
// edges). Each line prints the meshes, then per node the approximation's bounds after add_new_node,
// the orientations, then per node the bounds at the end and the converted doubles.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_nodes.h>
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/predicates.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using EK = CGAL::Exact_predicates_exact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using VPM = boost::property_map<Mesh, CGAL::vertex_point_t>::type;
using Nodes = CGAL::Polygon_mesh_processing::Corefinement::Intersection_nodes<Mesh, VPM, VPM, true, false>;

static uint64_t g_state = 0x1A7E5EC7ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static P3 point(int family) {
    switch (family) {
    case 0: return P3(rnd() * 20 - 10, rnd() * 20 - 10, rnd() * 20 - 10);
    case 1: return P3(int(lcg() % 7) - 3, int(lcg() % 7) - 3, int(lcg() % 7) - 3);
    case 2: return P3(1e6 + rnd(), -3e5 + rnd() * 0.5, 7e4 + rnd() * 0.25);
    default: return P3(rnd() * 4, rnd() * 4, rnd() * 4);
    }
}

// the faces' own three vertices in the order they were added (face i is vertices 3i, 3i+1, 3i+2)
static void print_mesh(const Mesh &m) {
    std::printf(" %u", (unsigned) m.number_of_faces());
    for (auto v : m.vertices()) {
        const P3 &p = m.point(v);
        std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
    }
}

static void add_triangle(Mesh &m, const P3 &a, const P3 &b, const P3 &c) {
    auto v0 = m.add_vertex(a), v1 = m.add_vertex(b), v2 = m.add_vertex(c);
    m.add_face(v0, v1, v2);
}

static void print_approx(const EK::Point_3 &p) {
    const auto &a = p.approx();
    std::printf(" %llx %llx %llx %llx %llx %llx", bits(a.x().inf()), bits(a.x().sup()), bits(a.y().inf()), bits(a.y().sup()), bits(a.z().inf()), bits(a.z().sup()));
}

int main() {
    const int cases = 400;
    for (int t = 0; t < cases; ++t) {
        int family = t % 6;
        Mesh tm_a, tm_b;
        int nb = 1 + (family == 5 ? 0 : int(lcg() % 2));
        int na = 1 + int(lcg() % 3);
        if (family == 4) { // the plane z = 0, edges with dz = 1 (den exactly 1) or other
            add_triangle(tm_b, P3(0, 0, 0), P3(1, 0, 0), P3(0, 1, 0));
            for (int i = 0; i < na; ++i) {
                double x = int(lcg() % 5) - 2, y = int(lcg() % 5) - 2, z = int(lcg() % 3) - 1;
                double dz = (lcg() % 2) ? 1.0 : 0.5 + rnd();
                add_triangle(tm_a, P3(x, y, z), P3(x + rnd(), y + rnd(), z + dz), P3(x + 1, y, z + 0.5));
            }
        } else {
            for (int i = 0; i < nb; ++i) { int f = family == 5 ? 0 : (family == 3 ? 0 : family); add_triangle(tm_b, point(f), point(f), point(f)); }
            for (int i = 0; i < na; ++i) {
                int f = family == 5 ? 0 : (family == 3 ? 0 : family);
                P3 a = point(f), b = point(f), c = point(f);
                if (family == 3) { // nearly parallel: b = a + an in-plane vector of the first face + a tiny normal part
                    auto h = tm_b.halfedge(*tm_b.faces().begin());
                    const P3 &q0 = tm_b.point(tm_b.source(h)), &q1 = tm_b.point(tm_b.target(h)), &q2 = tm_b.point(tm_b.target(tm_b.next(h)));
                    K::Vector_3 u = q1 - q0, w = q2 - q0, n = CGAL::cross_product(u, w);
                    double s = rnd(), e = (lcg() % 3 == 0) ? 0.0 : std::ldexp(1.0, -30 - int(lcg() % 25));
                    b = a + (u * s + w * (1 - s)) + n * e;
                }
                add_triangle(tm_a, a, b, c);
            }
        }
        // skip a case with a degenerate face
        bool degenerate = false;
        for (const Mesh *m : {&tm_a, &tm_b}) for (auto f : m->faces()) {
            auto h = m->halfedge(f);
            if (CGAL::collinear(m->point(m->source(h)), m->point(m->target(h)), m->point(m->target(m->next(h))))) degenerate = true;
        }
        if (degenerate) { --t; continue; }

        Nodes nodes(tm_a, tm_b, get(CGAL::vertex_point, tm_a), get(CGAL::vertex_point, tm_b));
        std::printf("case %d", t);
        print_mesh(tm_a);
        print_mesh(tm_b);
        std::vector<Mesh::Halfedge_index> node_edge; // the edge of tm_a each node lies on
        std::printf(" nodes");
        for (auto fa : tm_a.faces()) {
            auto h = tm_a.halfedge(fa);
            for (int k = 0; k < 3; ++k, h = tm_a.next(h)) {
                for (auto fb : tm_b.faces()) {
                    auto hb = tm_b.halfedge(fb);
                    // a line parallel to the plane is a precondition violation: skipped (decided exactly)
                    EK::Point_3 e1 = nodes.to_exact(tm_b.point(tm_b.source(hb))), e2 = nodes.to_exact(tm_b.point(tm_b.target(hb))), e3 = nodes.to_exact(tm_b.point(tm_b.target(tm_b.next(hb))));
                    EK::Point_3 l1 = nodes.to_exact(tm_a.point(tm_a.source(h))), l2 = nodes.to_exact(tm_a.point(tm_a.target(h)));
                    if (CGAL::orientation(e1, e2, e3, EK::Point_3(e1.x() + (l2.x() - l1.x()), e1.y() + (l2.y() - l1.y()), e1.z() + (l2.z() - l1.z()))) == CGAL::COPLANAR) continue;
                    nodes.add_new_node(h, fb, tm_a, tm_b, get(CGAL::vertex_point, tm_a), get(CGAL::vertex_point, tm_b));
                    node_edge.push_back(h);
                    std::printf(" %u %u %u", (unsigned) h.idx(), (unsigned) fb.idx(), (unsigned) nodes.size() - 1);
                    print_approx(nodes.exact_node(nodes.size() - 1));
                }
            }
        }
        std::size_t n = nodes.size();
        std::printf(" end orient");
        // at most six runs of each kind (an exact orientation of rationals is slow in a debug test)
        for (std::size_t i = 0; i + 3 < n && i < 6; ++i)
            std::printf(" %d", int(CGAL::orientation(nodes.exact_node(i), nodes.exact_node(i + 1), nodes.exact_node(i + 2), nodes.exact_node(i + 3))));
        P3 q = tm_a.point(*tm_a.vertices().begin());
        for (std::size_t i = 0; i + 2 < n && i < 6; ++i)
            std::printf(" %d", int(CGAL::orientation(nodes.exact_node(i), nodes.exact_node(i + 1), nodes.exact_node(i + 2), nodes.to_exact(q))));
        // the corefinement's predicates (predicates.h) on runs of nodes and the first input point
        namespace Cf = CGAL::Polygon_mesh_processing::Corefinement;
        auto en = [&](std::size_t i) { return nodes.exact_node(i); };
        EK::Point_3 eq = nodes.to_exact(q);
        std::printf(" pred");
        for (std::size_t i = 0; i + 4 < n && i < 4; ++i)
            std::printf(" %d", int(Cf::sorted_around_edge<EK>(en(i), en(i + 1), en(i + 2), en(i + 3), en(i + 4))));
        for (std::size_t i = 0; i + 2 < n && i < 4; ++i)
            std::printf(" %d", int(Cf::p_is_below_q<EK>(en(i), en(i + 1), en(i + 2), eq)));
        for (std::size_t i = 0; i + 3 < n && i < 4; ++i)
            std::printf(" %d %d", int(Cf::are_triangles_coplanar_same_side<EK>(en(i), en(i + 1), en(i + 2), en(i + 3))), int(CGAL::coplanar_orientation(en(i), en(i + 1), en(i + 2), en(i + 3))));
        for (std::size_t i = 0; i + 2 < n && i < 6; ++i)
            std::printf(" %d", int(CGAL::collinear_are_strictly_ordered_along_line(en(i), en(i + 1), en(i + 2))));
        VPM vpm_a = get(CGAL::vertex_point, tm_a); // Less_along_a_halfedge keeps a reference to it
        for (std::size_t i = 0; i + 1 < n && i < 6; ++i) {
            Cf::Less_along_a_halfedge<Mesh, VPM, Nodes> less(node_edge[i], tm_a, vpm_a, nodes);
            std::printf(" %d %d", int(less(i, i + 1)), int(less(i + 1, i)));
        }
        std::printf(" final");
        for (std::size_t i = 0; i < n; ++i) {
            P3 d = nodes[i];
            print_approx(nodes.exact_node(i));
            std::printf(" %llx %llx %llx", bits(d.x()), bits(d.y()), bits(d.z()));
        }
        std::printf("\n");
    }
    return 0;
}
