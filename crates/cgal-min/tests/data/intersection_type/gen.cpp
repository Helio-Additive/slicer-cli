// Native vectors for crates/cgal-min/tests/intersection_type_native_parity.rs: CGAL 5.4's
// Polygon_mesh_processing::Corefinement::intersection_type(h_1, f_2, tm1, tm2, vpm1, vpm2)
// (intersect_triangle_and_segment_3.h) on Surface_mesh<Epick::Point_3> pairs: every halfedge of tm1
// (border ones included) against every face of tm2. Coordinates on small integer lattices (so that
// segments pass through vertices and along edges, end in the plane or lie in it) and random ones.
// Each line prints both meshes (face i is vertices 3i, 3i+1, 3i+2) and per pair the type, the
// halfedge's index (or -1 for the null one) and the two flags.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/intersect_triangle_and_segment_3.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;

static uint64_t g_state = 0x17E5EC7ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static P3 point(int family) {
    if (family == 0) return P3(int(lcg() % 3), int(lcg() % 3), int(lcg() % 3));
    if (family == 1) return P3(int(lcg() % 3), int(lcg() % 3), 0); // one plane
    if (family == 2) return P3(int(lcg() % 5) * 0.5, int(lcg() % 5) * 0.5, int(lcg() % 2));
    return P3(rnd() * 4, rnd() * 4, rnd() * 4);
}

static void print_mesh(const Mesh &m) {
    std::printf(" %u", (unsigned) m.number_of_faces());
    for (auto v : m.vertices()) {
        const P3 &p = m.point(v);
        std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
    }
}

static bool add_triangle(Mesh &m, const P3 &a, const P3 &b, const P3 &c) {
    if (CGAL::collinear(a, b, c)) return false;
    auto v0 = m.add_vertex(a), v1 = m.add_vertex(b), v2 = m.add_vertex(c);
    m.add_face(v0, v1, v2);
    return true;
}

int main() {
    int emitted = 0;
    while (emitted < 500) {
        int family = emitted % 4;
        Mesh tm1, tm2;
        int n1 = 1 + lcg() % 3, n2 = 1 + lcg() % 3;
        for (int i = 0; i < n1; ++i) while (!add_triangle(tm1, point(family), point(family), point(family))) {}
        for (int i = 0; i < n2; ++i) while (!add_triangle(tm2, point(family), point(family), point(family))) {}
        std::printf("case %d", emitted);
        print_mesh(tm1);
        print_mesh(tm2);
        std::printf(" res");
        for (auto h : tm1.halfedges())
            for (auto f : tm2.faces()) {
                auto r = CGAL::Polygon_mesh_processing::Corefinement::intersection_type(h, f, tm1, tm2, get(CGAL::vertex_point, tm1), get(CGAL::vertex_point, tm2));
                auto hh = std::get<1>(r);
                std::printf(" %d %d %d %d", int(std::get<0>(r)), hh == Mesh::null_halfedge() ? -1 : int(hh.idx()), int(std::get<2>(r)), int(std::get<3>(r)));
            }
        std::printf("\n");
        ++emitted;
    }
    return 0;
}
