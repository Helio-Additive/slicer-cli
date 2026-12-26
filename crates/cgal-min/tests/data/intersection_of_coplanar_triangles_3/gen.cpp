// Native vectors for crates/cgal-min/tests/intersection_of_coplanar_triangles_3_native_parity.rs:
// CGAL 5.4's Polygon_mesh_processing::Corefinement::intersection_coplanar_faces(f1, f2, tm1, tm2,
// vpm1, vpm2, inter_pts) (intersection_of_coplanar_triangles_3.h) with Exact_kernel = Epeck, as the
// corefinement calls it for two coplanar faces of Surface_mesh<Epick::Point_3> meshes: the plane
// z = 0 with small integer and random coordinates (shared vertices, overlapping edges, vertices on
// edges, one triangle inside the other, identical triangles), the plane z = x/2 + y/4 with small
// integers and with coordinates near 2^26 (the interval stage of the line intersection throws, the
// exact points are made at once), and the vertical plane y = 0. Each line prints both triangles and
// the resulting points in list order: both types, both halfedges, the approximation's bounds and
// the point converted to Epick (Cartesian_converter<Epeck, Epick>).
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <CGAL/Cartesian_converter.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_of_coplanar_triangles_3.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <list>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using EK = CGAL::Exact_predicates_exact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using VPM = boost::property_map<Mesh, CGAL::vertex_point_t>::type;
using Info = CGAL::Polygon_mesh_processing::Corefinement::Coplanar_intersection<Mesh, EK>;

static uint64_t g_state = 0xC0B1A4E5ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static long long ix(uint32_t i) { return i == uint32_t(-1) ? -1 : (long long) i; }

static P3 point(int family) {
    switch (family) {
    case 0: return P3(int(lcg() % 5), int(lcg() % 5), 0);
    case 1: return P3(rnd() * 4, rnd() * 4, 0);
    case 2: { double x = int(lcg() % 5), y = int(lcg() % 5); return P3(x, y, x * 0.5 + y * 0.25); }
    case 3: { double x = 67108864.0 + int(lcg() % 9), y = 67108864.0 + int(lcg() % 9); return P3(x, y, x * 0.5 + y * 0.25); }
    default: return P3(int(lcg() % 5), 0, int(lcg() % 5));
    }
}

static void print_tri(const Mesh &m) {
    for (auto v : m.vertices()) { const P3 &p = m.point(v); std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z())); }
}

int main() {
    CGAL::Cartesian_converter<EK, K> to_double;
    int emitted = 0;
    while (emitted < 600) {
        int family = emitted % 5;
        P3 a = point(family), b = point(family), c = point(family);
        P3 d = point(family), e = point(family), f = point(family);
        int mode = lcg() % 6;
        if (mode == 0) { d = a; e = b; f = c; }               // identical
        else if (mode == 1) { d = b; e = a; }                 // a shared edge, opposite orientation
        else if (mode == 2) { d = a; }                        // a shared vertex
        if (CGAL::collinear(a, b, c) || CGAL::collinear(d, e, f)) continue;
        Mesh tm1, tm2;
        tm1.add_face(tm1.add_vertex(a), tm1.add_vertex(b), tm1.add_vertex(c));
        tm2.add_face(tm2.add_vertex(d), tm2.add_vertex(e), tm2.add_vertex(f));
        std::list<Info> inter_pts;
        CGAL::Polygon_mesh_processing::Corefinement::intersection_coplanar_faces(*tm1.faces().begin(), *tm2.faces().begin(), tm1, tm2,
            get(CGAL::vertex_point, tm1), get(CGAL::vertex_point, tm2), inter_pts);
        std::printf("case %d", emitted);
        print_tri(tm1);
        print_tri(tm2);
        std::printf(" pts %zu", inter_pts.size());
        for (const Info &ipt : inter_pts) {
            const auto &ap = ipt.point.approx();
            std::printf(" %d %d %lld %lld %llx %llx %llx %llx %llx %llx", int(ipt.type_1), int(ipt.type_2), ix(uint32_t(ipt.info_1)), ix(uint32_t(ipt.info_2)),
                        bits(ap.x().inf()), bits(ap.x().sup()), bits(ap.y().inf()), bits(ap.y().sup()), bits(ap.z().inf()), bits(ap.z().sup()));
            P3 q = to_double(ipt.point);
            std::printf(" %llx %llx %llx", bits(q.x()), bits(q.y()), bits(q.z()));
        }
        std::printf("\n");
        ++emitted;
    }
    return 0;
}
