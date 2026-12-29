// Native vectors for crates/cgal-min/tests/intersection_of_triangle_meshes_native_parity.rs: CGAL
// 5.4's Polygon_mesh_processing::Corefinement::Intersection_of_triangle_meshes<Mesh, VPM, VPM, V>
// called as the corefinement calls it (corefinement.h 404-406: `functor(Emptyset_iterator(),
// throw_on_self_intersection, true)`), with a visitor V that records every call the class makes
// (V declares Predicates_on_constructions_needed = true as the corefinement's visitor does,
// Visitor.h 365, so the nodes are Intersection_nodes<.., true, false>): new_node_added (node id,
// type, both halfedges, which mesh each belongs to, the two coplanarity flags),
// set_number_of_intersection_points_from_coplanar_faces, input_have_coplanar_faces, annotate_graph
// (every node's degree and neighbours), start_new_polyline, add_node_to_polyline, and finalize (each
// node's approximation bounds, then nodes[i]). A self-intersecting input throws
// Self_intersection_exception ("si").
//
// The face boxes and the edge boxes of filter_intersections live in two std::vector<Box> whose
// heap addresses break ties in box_intersection_d (ID_FROM_BOX_ADDRESS); the generator replaces the
// global operator new to record the allocations and prints, per filter call, whether the face
// boxes' storage lies below the edge boxes' (found as the four reserves of intersection_impl.h
// 245-260 in a row: face boxes, their pointers, edge boxes, their pointers).
//
// Families: axis-aligned cubes on an integer grid (coplanar faces, shared edges and vertices),
// octahedra, height fields with folds, UV spheres and subdivided boxes moved by random rotations
// (many crossing edges, more than 53 edges in the edge-to-faces map, so Boost's group order shows),
// and boxes shifted by one coordinate only (edges through vertices and along edges).
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// and Boost 1.90 headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_impl.h>
#include <CGAL/iterator.h>
#include <array>
#include <cmath>
#include <cstdarg>
#include <map>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;
using VPM = boost::property_map<Mesh, CGAL::vertex_point_t>::type;
using HD = Mesh::Halfedge_index;
using FD = Mesh::Face_index;
using Box = CGAL::Box_intersection_d::Box_with_info_d<double, 3, HD, CGAL::Box_intersection_d::ID_FROM_BOX_ADDRESS>;
namespace Cf = CGAL::Polygon_mesh_processing::Corefinement;
namespace PMP = CGAL::Polygon_mesh_processing;

// the allocation log
static const std::size_t LOG_CAP = 1 << 20;
static std::size_t g_log_size[LOG_CAP];
static void *g_log_ptr[LOG_CAP];
static std::size_t g_log_n = 0;
static bool g_logging = false;

void *operator new(std::size_t n)
{
    void *p = std::malloc(n == 0 ? 1 : n);
    if (!p) throw std::bad_alloc();
    if (g_logging && g_log_n < LOG_CAP) { g_log_size[g_log_n] = n; g_log_ptr[g_log_n] = p; ++g_log_n; }
    return p;
}
void operator delete(void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }

static uint64_t g_state = 0xC0EF1E7ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static std::string g_out;
static void out(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void out(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    g_out += buf;
}

struct Rec_visitor {
    static const bool Predicates_on_constructions_needed = true;
    static const bool do_need_vertex_graph = true;
    const Mesh *tm1 = nullptr;
    void set_non_manifold_feature_map(const Mesh &, const PMP::Non_manifold_feature_map<Mesh> &) {}
    void new_node_added(std::size_t node_id, Cf::Intersection_type type, HD h1, HD h2, const Mesh &m1, const Mesh &m2, bool is_target_coplanar, bool is_source_coplanar)
    {
        out(" n %zu %d %u %u %d %d %d %d", node_id, int(type), uint32_t(h1), uint32_t(h2), &m1 == tm1 ? 0 : 1, &m2 == tm1 ? 0 : 1, int(is_target_coplanar), int(is_source_coplanar));
    }
    template <class Graph_node> void annotate_graph(std::vector<Graph_node> &graph)
    {
        out(" g %zu", graph.size());
        for (const Graph_node &n : graph) {
            out(" %u %zu", n.degree, n.neighbors.size());
            for (std::size_t j : n.neighbors) out(" %zu", j);
        }
    }
    void update_terminal_nodes(std::vector<bool> &) {}
    void set_number_of_intersection_points_from_coplanar_faces(std::size_t n) { out(" c %zu", n); }
    void start_new_polyline(std::size_t i, std::size_t j) { out(" s %zu %zu", i, j); }
    void add_node_to_polyline(std::size_t j) { out(" a %zu", j); }
    void input_have_coplanar_faces() { out(" h"); }
    template <class Nodes, class V1, class V2> void finalize(Nodes &nodes, const Mesh &, const Mesh &, const V1 &, const V2 &)
    {
        out(" f %zu", nodes.size());
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            auto e = nodes.exact_node(i);
            out(" %llx %llx %llx %llx %llx %llx", bits(e.approx().x().inf()), bits(e.approx().x().sup()), bits(e.approx().y().inf()), bits(e.approx().y().sup()), bits(e.approx().z().inf()), bits(e.approx().z().sup()));
        }
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            P3 p = nodes[i];
            out(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        }
    }
    void new_node_added_triple_face(std::size_t, FD, FD, FD, const Mesh &) {}
};

static P3 rot(const P3 &p, double a, double b, double c, const P3 &o)
{
    double x = p.x(), y = p.y(), z = p.z();
    double x1 = std::cos(a) * x - std::sin(a) * y, y1 = std::sin(a) * x + std::cos(a) * y;
    double y2 = std::cos(b) * y1 - std::sin(b) * z, z2 = std::sin(b) * y1 + std::cos(b) * z;
    double x3 = std::cos(c) * x1 + std::sin(c) * z2, z3 = -std::sin(c) * x1 + std::cos(c) * z2;
    return P3(x3 + o.x(), y2 + o.y(), z3 + o.z());
}

static void cube(std::vector<P3> &pts, std::vector<Poly> &polys, double ox, double oy, double oz, double sx, double sy, double sz)
{
    pts = {P3(ox, oy, oz), P3(ox + sx, oy, oz), P3(ox + sx, oy + sy, oz), P3(ox, oy + sy, oz), P3(ox, oy, oz + sz), P3(ox + sx, oy, oz + sz), P3(ox + sx, oy + sy, oz + sz), P3(ox, oy + sy, oz + sz)};
    polys = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
}

static void sphere(std::vector<P3> &pts, std::vector<Poly> &polys, int nu, int nv, double r)
{
    pts.push_back(P3(0, 0, r));
    for (int j = 1; j < nv; ++j)
        for (int i = 0; i < nu; ++i) {
            double th = M_PI * j / nv, ph = 2 * M_PI * i / nu;
            pts.push_back(P3(r * std::sin(th) * std::cos(ph), r * std::sin(th) * std::sin(ph), r * std::cos(th)));
        }
    pts.push_back(P3(0, 0, -r));
    std::size_t s = pts.size() - 1;
    for (int i = 0; i < nu; ++i) polys.push_back({0, std::size_t(1 + i), std::size_t(1 + (i + 1) % nu)});
    for (int j = 0; j + 2 < nv; ++j)
        for (int i = 0; i < nu; ++i) {
            std::size_t a = 1 + j * nu + i, b = 1 + j * nu + (i + 1) % nu, c = a + nu, d = b + nu;
            polys.push_back({a, c, d});
            polys.push_back({a, d, b});
        }
    for (int i = 0; i < nu; ++i) polys.push_back({s, std::size_t(1 + (nv - 2) * nu + (i + 1) % nu), std::size_t(1 + (nv - 2) * nu + i)});
}

// a box with each face split into n x n squares (two triangles each)
static void subdivided_box(std::vector<P3> &pts, std::vector<Poly> &polys, int n, double s)
{
    std::map<std::array<int, 3>, std::size_t> ids;
    auto vid = [&](int i, int j, int k) {
        std::array<int, 3> key{i, j, k};
        auto it = ids.find(key);
        if (it != ids.end()) return it->second;
        pts.push_back(P3(s * i / n, s * j / n, s * k / n));
        ids[key] = pts.size() - 1;
        return pts.size() - 1;
    };
    for (int axis = 0; axis < 3; ++axis)
        for (int side = 0; side < 2; ++side)
            for (int a = 0; a < n; ++a)
                for (int b = 0; b < n; ++b) {
                    auto P = [&](int u, int v) {
                        int c[3];
                        c[axis] = side * n;
                        c[(axis + 1) % 3] = u;
                        c[(axis + 2) % 3] = v;
                        return vid(c[0], c[1], c[2]);
                    };
                    std::size_t p0 = P(a, b), p1 = P(a + 1, b), p2 = P(a + 1, b + 1), p3 = P(a, b + 1);
                    if (side == 1) { polys.push_back({p0, p1, p2}); polys.push_back({p0, p2, p3}); }
                    else { polys.push_back({p0, p2, p1}); polys.push_back({p0, p3, p2}); }
                }
}

static void shape(int family, std::vector<P3> &pts, std::vector<Poly> &polys)
{
    pts.clear();
    polys.clear();
    if (family == 0) {
        double ox = int(lcg() % 3), oy = int(lcg() % 3), oz = int(lcg() % 3), s = 1 + int(lcg() % 3);
        cube(pts, polys, ox, oy, oz, s, s, s);
    } else if (family == 1) {
        double cx = 1 + int(lcg() % 3), cy = 1 + int(lcg() % 3), cz = 1 + int(lcg() % 3), s = 1 + int(lcg() % 3);
        pts = {P3(cx + s, cy, cz), P3(cx - s, cy, cz), P3(cx, cy + s, cz), P3(cx, cy - s, cz), P3(cx, cy, cz + s), P3(cx, cy, cz - s)};
        polys = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
    } else if (family == 2) {
        int n = 2 + lcg() % 6;
        double ox = int(lcg() % 3), oy = int(lcg() % 3), oz = 1 + int(lcg() % 2);
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i) pts.emplace_back(ox + i * 0.75, oy + j * 0.75, oz + 0.4 * std::sin(i * 1.1 + j) + 0.3 * rnd());
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                std::size_t a = j * (n + 1) + i;
                polys.push_back({a, a + 1, a + n + 2});
                polys.push_back({a, a + n + 2, a + n + 1});
            }
    } else if (family == 3) {
        int nu = 6 + lcg() % 14, nv = 4 + lcg() % 8;
        sphere(pts, polys, nu, nv, 1 + rnd());
        double a = rnd() * 6, b = rnd() * 6, c = rnd() * 6;
        P3 o(1.5 + rnd(), 1.5 + rnd(), 1.5 + rnd());
        for (P3 &p : pts) p = rot(p, a, b, c, o);
    } else if (family == 4) {
        int n = 1 + lcg() % 4;
        subdivided_box(pts, polys, n, 1.5 + int(lcg() % 2));
        double a = rnd() * 6, b = rnd() * 6, c = rnd() * 6;
        P3 o(1 + rnd(), 1 + rnd(), 1 + rnd());
        for (P3 &p : pts) p = rot(p, a, b, c, o);
    } else {
        // a box moved by whole or half units along one axis: edges through vertices and along edges
        int n = 1 + lcg() % 3;
        subdivided_box(pts, polys, n, 2);
        double d[3] = {0, 0, 0};
        d[lcg() % 3] = 0.5 * int(lcg() % 5);
        for (P3 &p : pts) p = P3(p.x() + d[0] + 1, p.y() + d[1] + 1, p.z() + d[2] + 1);
    }
}

static void print_mesh(const std::vector<P3> &pts, const std::vector<Poly> &polys)
{
    out(" %zu", pts.size());
    for (const P3 &p : pts) out(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
    out(" %zu", polys.size());
    for (const auto &poly : polys) {
        out(" %zu", poly.size());
        for (auto j : poly) out(" %zu", j);
    }
}

// the four reserves of one filter_intersections call in a row, from index `from`: whether the face
// boxes lie below the edge boxes, or -1
static int box_order(std::size_t nf, std::size_t ne, std::size_t &from)
{
    for (std::size_t i = from; i + 3 < g_log_n; ++i)
        if (g_log_size[i] == sizeof(Box) * nf && g_log_size[i + 1] == sizeof(Box *) * nf && g_log_size[i + 2] == sizeof(Box) * ne && g_log_size[i + 3] == sizeof(Box *) * ne) {
            from = i + 4;
            return g_log_ptr[i] < g_log_ptr[i + 2] ? 1 : 0;
        }
    return -1;
}

int main()
{
    const int families[][2] = {{0, 0}, {0, 1}, {1, 1}, {0, 2}, {2, 2}, {3, 3}, {3, 4}, {4, 4}, {0, 4}, {5, 5}, {5, 0}, {3, 2}};
    int emitted = 0;
    for (int rep = 0; rep < 40; ++rep)
        for (auto fam : families) {
            std::vector<P3> pts1, pts2;
            std::vector<Poly> polys1, polys2;
            shape(fam[0], pts1, polys1);
            shape(fam[1], pts2, polys2);
            // the meshes live in one array so that their address order is fixed: tm1 is meshes[k]
            Mesh meshes[2];
            int k = lcg() % 2;
            Mesh &tm1 = meshes[k], &tm2 = meshes[1 - k];
            PMP::polygon_soup_to_polygon_mesh(pts1, polys1, tm1);
            PMP::polygon_soup_to_polygon_mesh(pts2, polys2, tm2);
            if (!CGAL::is_triangle_mesh(tm1) || !CGAL::is_triangle_mesh(tm2)) continue;
            g_out.clear();
            out("case %d %d", emitted, int(&tm1 < &tm2));
            print_mesh(pts1, polys1);
            print_mesh(pts2, polys2);
            std::string head = g_out;
            g_out.clear();
            Rec_visitor v;
            v.tm1 = &tm1;
            VPM vpm1 = get(CGAL::vertex_point, tm1), vpm2 = get(CGAL::vertex_point, tm2);
            bool si = false;
            g_log_n = 0;
            g_logging = true;
            try {
                Cf::Intersection_of_triangle_meshes<Mesh, VPM, VPM, Rec_visitor> functor(tm1, tm2, vpm1, vpm2, v);
                functor(CGAL::Emptyset_iterator(), true, true);
            } catch (Cf::Self_intersection_exception &) {
                si = true;
            }
            g_logging = false;
            std::size_t from = 0;
            int o1 = box_order(num_faces(tm1), num_edges(tm2), from);
            int o2 = box_order(num_faces(tm2), num_edges(tm1), from);
            if (o1 < 0 || o2 < 0) { std::fprintf(stderr, "case %d: box allocations not found\n", emitted); return 1; }
            std::printf("%s boxes %d %d%s%s end\n", head.c_str(), o1, o2, g_out.c_str(), si ? " si" : "");
            ++emitted;
        }
    std::fprintf(stderr, "%d cases\n", emitted);
    return 0;
}
