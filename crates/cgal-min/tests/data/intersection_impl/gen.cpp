// Native vectors for crates/cgal-min/tests/intersection_impl_native_parity.rs: CGAL 5.4's face-box /
// edge-box filter of the corefinement, Intersection_of_triangle_meshes::filter_intersections
// (intersection_impl.h 230-325) in the manifold case with throw_on_self_intersection, composed here
// from CGAL's own pieces exactly as that member function composes them (Box_with_info_d with
// ID_FROM_BOX_ADDRESS, the cutoff 2*sqrt(n), Collect_face_bbox_per_edge_bbox_with_coplanar_handling
// wrapped in Callback_with_self_intersection_report, box_intersection_d, self_intersections_found),
// on pairs of Surface_mesh<Epick::Point_3> (cubes and octahedra on an integer lattice, so faces are
// coplanar and edges pass through vertices, and bumpy grids, some folded into themselves), both ways
// (tm_f = A, tm_e = B, then tm_f = B, tm_e = A). Each line prints both meshes, then per call the
// address comparison `&tm_e < &tm_f`, the edge-to-faces map, the coplanar face pairs, the collected
// faces of both meshes and the self-intersection answer.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/box_intersection_d.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_callbacks.h>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;
using VPM = boost::property_map<Mesh, CGAL::vertex_point_t>::type;
using HD = Mesh::Halfedge_index;
using FD = Mesh::Face_index;
using Edge_to_faces = std::map<Mesh::Edge_index, std::set<FD>>;
using Coplanar_face_set = std::set<std::pair<FD, FD>>;
using Box = CGAL::Box_intersection_d::Box_with_info_d<double, 3, HD, CGAL::Box_intersection_d::ID_FROM_BOX_ADDRESS>;
namespace Cf = CGAL::Polygon_mesh_processing::Corefinement;

static uint64_t g_state = 0x1F11E7EAULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static void shape(std::vector<P3> &pts, std::vector<Poly> &polys) {
    int kind = lcg() % 3;
    double ox = int(lcg() % 3), oy = int(lcg() % 3), oz = int(lcg() % 3), s = 1 + int(lcg() % 3);
    if (kind == 0) {
        pts = {P3(ox, oy, oz), P3(ox + s, oy, oz), P3(ox + s, oy + s, oz), P3(ox, oy + s, oz), P3(ox, oy, oz + s), P3(ox + s, oy, oz + s), P3(ox + s, oy + s, oz + s), P3(ox, oy + s, oz + s)};
        polys = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    } else if (kind == 1) {
        double cx = ox + 1, cy = oy + 1, cz = oz + 1;
        pts = {P3(cx + s, cy, cz), P3(cx - s, cy, cz), P3(cx, cy + s, cz), P3(cx, cy - s, cz), P3(cx, cy, cz + s), P3(cx, cy, cz - s)};
        polys = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
    } else {
        int n = 2 + lcg() % 5;
        for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i) pts.emplace_back(ox + i * 0.75, oy + j * 0.75, oz + 0.4 * std::sin(i * 1.1 + j) + 0.3 * rnd());
        for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) { std::size_t a = j * (n + 1) + i; polys.push_back({a, a + 1, a + n + 2}); polys.push_back({a, a + n + 2, a + n + 1}); }
        if (lcg() % 3 == 0) { std::size_t v = (n / 2) * (n + 1) + n / 2; pts[v] = P3(pts[v].x() + 1.2, pts[v].y() + 0.9, pts[v].z() - 0.5); } // folded
    }
}

static void print_mesh(const std::vector<P3> &pts, const std::vector<Poly> &polys) {
    std::printf(" %zu", pts.size());
    for (const P3 &p : pts) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
    std::printf(" %zu", polys.size());
    for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
}

// intersection_impl.h 230-325, manifold case, throw_on_self_intersection = true, run_check = true
static void filter(const Mesh &tm_f, const Mesh &tm_e) {
    std::vector<Box> face_boxes, edge_boxes;
    std::vector<Box*> face_boxes_ptr, edge_boxes_ptr;
    VPM vpm_f = get(CGAL::vertex_point, tm_f), vpm_e = get(CGAL::vertex_point, tm_e);
    face_boxes.reserve(num_faces(tm_f));
    face_boxes_ptr.reserve(num_faces(tm_f));
    for (FD fd : faces(tm_f)) {
        HD h = halfedge(fd, tm_f);
        face_boxes.push_back(Box(get(vpm_f, source(h, tm_f)).bbox() + get(vpm_f, target(h, tm_f)).bbox() + get(vpm_f, target(next(h, tm_f), tm_f)).bbox(), h));
        face_boxes_ptr.push_back(&face_boxes.back());
    }
    edge_boxes.reserve(num_edges(tm_e));
    edge_boxes_ptr.reserve(num_edges(tm_e));
    for (auto ed : edges(tm_e)) {
        HD h = halfedge(ed, tm_e);
        edge_boxes.push_back(Box(get(vpm_e, source(h, tm_e)).bbox() + get(vpm_e, target(h, tm_e)).bbox(), h));
        edge_boxes_ptr.push_back(&edge_boxes.back());
    }
    std::ptrdiff_t cutoff = 2 * std::ptrdiff_t(std::sqrt(face_boxes.size() + edge_boxes.size()));
    Edge_to_faces edge_to_faces;
    Coplanar_face_set coplanar_faces;
    std::set<FD> tm_f_faces, tm_e_faces;
    typedef Cf::Collect_face_bbox_per_edge_bbox_with_coplanar_handling<Mesh, VPM, VPM, Edge_to_faces, Coplanar_face_set> Callback;
    Callback callback(tm_f, tm_e, vpm_f, vpm_e, edge_to_faces, coplanar_faces);
    Cf::Callback_with_self_intersection_report<Mesh, Callback> callback_si(callback, tm_f_faces, tm_e_faces);
    CGAL::box_intersection_d(face_boxes_ptr.begin(), face_boxes_ptr.end(), edge_boxes_ptr.begin(), edge_boxes_ptr.end(), callback_si, cutoff);
    bool si = callback_si.self_intersections_found();
    std::printf(" call %d e2f %zu", int(&tm_e < &tm_f), edge_to_faces.size());
    for (auto &kv : edge_to_faces) { std::printf(" %u %zu", uint32_t(kv.first.idx()), kv.second.size()); for (FD f : kv.second) std::printf(" %u", uint32_t(f)); }
    std::printf(" cop %zu", coplanar_faces.size());
    for (auto &p : coplanar_faces) std::printf(" %u %u", uint32_t(p.first), uint32_t(p.second));
    std::printf(" ff %zu", tm_f_faces.size());
    for (FD f : tm_f_faces) std::printf(" %u", uint32_t(f));
    std::printf(" ef %zu", tm_e_faces.size());
    for (FD f : tm_e_faces) std::printf(" %u", uint32_t(f));
    std::printf(" si %d", int(si));
}

int main() {
    int emitted = 0;
    while (emitted < 300) {
        std::vector<P3> pa, pb;
        std::vector<Poly> qa, qb;
        shape(pa, qa);
        shape(pb, qb);
        Mesh tm[2];
        CGAL::Polygon_mesh_processing::polygon_soup_to_polygon_mesh(pa, qa, tm[0]);
        CGAL::Polygon_mesh_processing::polygon_soup_to_polygon_mesh(pb, qb, tm[1]);
        std::printf("case %d", emitted);
        print_mesh(pa, qa);
        print_mesh(pb, qb);
        filter(tm[0], tm[1]);
        filter(tm[1], tm[0]);
        std::printf("\n");
        ++emitted;
    }
    return 0;
}
