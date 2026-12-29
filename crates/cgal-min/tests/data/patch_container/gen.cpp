// Native vectors for crates/cgal-min/tests/patch_container_native_parity.rs: after CGAL 5.4's
// PMP::corefine(tm1, tm2, edge_is_constrained_map(ecm1).throw_on_self_intersection(false),
// edge_is_constrained_map(ecm2)), each mesh is cut into patches as Face_graph_output_builder does it
// (Face_graph_output_builder.h: the intersection edges in a boost::unordered_set,
// PMP::connected_components with edge_is_constrained_map(Border_edge_map)) and every patch of a
// Corefinement::Patch_container (face_graph_utils.h 600-730) is printed: its faces, interior
// vertices, interior edges and shared edges; then next_marked_halfedge_around_target_vertex
// (807-824) from both halfedges of every intersection edge. Self-intersecting pairs are left out. The allocator's
// orders (box vectors, the corefinement CDTs' face blocks) are recorded as in
// tests/data/corefine/gen.cpp, whose mesh families this uses.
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
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/Visitor.h>
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/face_graph_utils.h>
#include <CGAL/Polygon_mesh_processing/corefinement.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <boost/unordered_set.hpp>
#include <boost/property_map/property_map.hpp>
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
// the corefinement's CDT (Visitor.h 392-396): its face blocks' addresses decide the order of
// Finite_edges_iterator (a face handle compares by address)
using CDT_traits = CGAL::Projection_traits_3<CGAL::Epeck>;
using CDT_Vb = CGAL::Triangulation_vertex_base_with_info_2<std::size_t, CDT_traits>;
using CDT_Fb = CGAL::Constrained_triangulation_face_base_2<CDT_traits>;
using CDT_TDS = CGAL::Triangulation_data_structure_2<CDT_Vb, CDT_Fb>;
using CDT_Face = CDT_TDS::Face;
static std::size_t g_cdt_mark = 0;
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

static uint64_t g_state = 0x9A7C4E5ULL;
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

static const Mesh *g_tm[2];
static std::size_t g_counts[2][3]; // vertices, halfedges, faces after the last edge split
static bool g_in_split = false, g_stopped = false;
// a set_vertex_id outside an edge split: from new_node_added, or the first call of the
// triangulation step (then followed by new_vertex_added outside a split, and dropped)
static std::string g_pending;
static void flush() { g_out += g_pending; g_pending.clear(); }
static int mesh_id(const Mesh &m) { return &m == g_tm[0] ? 0 : 1; }
static void record_counts()
{
    for (int m = 0; m < 2; ++m) {
        g_counts[m][0] = g_tm[m]->number_of_vertices() + g_tm[m]->number_of_removed_vertices();
        g_counts[m][1] = g_tm[m]->number_of_halfedges() + g_tm[m]->number_of_removed_halfedges();
        g_counts[m][2] = g_tm[m]->number_of_faces() + g_tm[m]->number_of_removed_faces();
    }
}
static void stop()
{
    if (g_stopped) return;
    flush();
    record_counts();
    g_stopped = true;
    for (int m = 0; m < 2; ++m) {
        const Mesh &tm = *g_tm[m];
        out(" mesh %zu %zu %zu", g_counts[m][0], g_counts[m][1], g_counts[m][2]);
        for (std::size_t i = 0; i < g_counts[m][1]; ++i) {
            HD h(i);
            out(" %u %u %u %u", uint32_t(tm.next(h)), uint32_t(tm.prev(h)), uint32_t(tm.target(h)), uint32_t(tm.face(h)));
        }
        for (std::size_t i = 0; i < g_counts[m][0]; ++i) {
            Mesh::Vertex_index v(i);
            const P3 &p = tm.point(v);
            out(" %u %llx %llx %llx", uint32_t(tm.halfedge(v)), bits(p.x()), bits(p.y()), bits(p.z()));
        }
        for (std::size_t i = 0; i < g_counts[m][2]; ++i) out(" %u", uint32_t(tm.halfedge(FD(i))));
    }
}

struct Rec_ob {
    template <class V> void set_vertex_id(V v, std::size_t node_id, const Mesh &tm)
    {
        if (g_stopped) return;
        flush();
        out(" sv %u %zu %d", uint32_t(v), node_id, mesh_id(tm));
    }
    void start_new_polyline(std::size_t i, std::size_t j) { flush(); if (!g_stopped) out(" sp %zu %zu", i, j); }
    void add_node_to_polyline(std::size_t i) { flush(); if (!g_stopped) out(" ap %zu", i); }
    template <class Pair> void set_edge_per_polyline(Mesh &tm, Pair p, HD h) { flush(); if (!g_stopped) out(" ep %d %zu %zu %u", mesh_id(tm), p.first, p.second, uint32_t(h)); }
    template <class A, class B, class C> void operator()(const A &, bool, const B &, const C &) { stop(); }
};

struct Rec_uv : public Cf::Default_visitor<Mesh> {
    void intersection_point_detected(std::size_t node_id, int sdim, HD h1, HD h2, const Mesh &m1, const Mesh &m2, bool tc, bool sc)
    {
        flush();
        if (!g_stopped) out(" ip %zu %d %u %u %d %d %d %d", node_id, sdim, uint32_t(h1), uint32_t(h2), mesh_id(m1), mesh_id(m2), int(tc), int(sc));
    }
    void before_edge_split(HD h, Mesh &tm) { flush(); g_in_split = true; if (!g_stopped) out(" bs %u %d", uint32_t(h), mesh_id(tm)); }
    void edge_split(HD h, Mesh &tm) { if (!g_stopped) out(" es %u %d", uint32_t(h), mesh_id(tm)); }
    void after_edge_split() { g_in_split = false; record_counts(); if (!g_stopped) out(" as"); }
    void new_vertex_added(std::size_t node_id, Mesh::Vertex_index v, const Mesh &tm)
    {
        if (!g_stopped) out(" nv %zu %u %d", node_id, uint32_t(v), mesh_id(tm));
    }
    void add_retriangulation_edge(HD h, Mesh &tm) { if (!g_stopped) out(" re %u %d", uint32_t(h), mesh_id(tm)); }
    void before_subface_creations(FD f, Mesh &tm)
    {
        if (g_stopped) return;
        out(" bc %u %d", uint32_t(f), mesh_id(tm));
        // the face blocks of this face's CDT (Compact_container: 14 + 2 elements, then 16 more
        // each time), allocated since the previous face's subfaces: their address ranks
        std::vector<void *> blocks;
        std::size_t want = 16;
        for (std::size_t i = g_cdt_mark; i < g_log_n; ++i)
            if (g_log_size[i] == want * sizeof(CDT_Face)) { blocks.push_back(g_log_ptr[i]); want += 16; }
        (void) blocks;
    }
    void before_subface_created(Mesh &tm) { if (!g_stopped) out(" bf %d", mesh_id(tm)); }
    void after_subface_created(FD f, Mesh &tm) { if (!g_stopped) out(" af %u %d", uint32_t(f), mesh_id(tm)); }
    void after_subface_creations(Mesh &tm) { g_cdt_mark = g_log_n; if (!g_stopped) out(" ac %d", mesh_id(tm)); }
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
    } else if (family == 6) {
        // two cubes crossing each other in one soup: a self-intersecting mesh
        std::vector<P3> p2;
        std::vector<Poly> q2;
        cube(pts, polys, 1, 1, 1, 2, 2, 2);
        cube(p2, q2, 1.5 + 0.25 * int(lcg() % 3), 1.5, 0.5, 2, 1, 3);
        std::size_t off = pts.size();
        for (const P3 &p : p2) pts.push_back(p);
        for (auto q : q2) { for (auto &i : q) i += off; polys.push_back(q); }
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

static void print_after(const Mesh &tm)
{
    std::size_t nv = tm.number_of_vertices() + tm.number_of_removed_vertices();
    std::size_t nh = tm.number_of_halfedges() + tm.number_of_removed_halfedges();
    std::size_t nf = tm.number_of_faces() + tm.number_of_removed_faces();
    out(" mesh %zu %zu %zu", nv, nh, nf);
    for (std::size_t i = 0; i < nh; ++i) {
        HD h(i);
        out(" %u %u %u %u", uint32_t(tm.next(h)), uint32_t(tm.prev(h)), uint32_t(tm.target(h)), uint32_t(tm.face(h)));
    }
    for (std::size_t i = 0; i < nv; ++i) {
        Mesh::Vertex_index v(i);
        const P3 &p = tm.point(v);
        out(" %u %llx %llx %llx", uint32_t(tm.halfedge(v)), bits(p.x()), bits(p.y()), bits(p.z()));
    }
    for (std::size_t i = 0; i < nf; ++i) out(" %u", uint32_t(tm.halfedge(FD(i))));
}

int main()
{
    const int families[][2] = {{0, 0}, {0, 1}, {1, 1}, {0, 2}, {2, 2}, {3, 3}, {3, 4}, {4, 4}, {0, 4}, {5, 5}, {5, 0}, {3, 2}, {6, 0}};
    int emitted = 0;
    typedef Mesh::Edge_index ED;
    for (int rep = 0; rep < 12; ++rep)
        for (auto fam : families) {
            std::vector<P3> pts1, pts2;
            std::vector<Poly> polys1, polys2;
            shape(fam[0], pts1, polys1);
            shape(fam[1], pts2, polys2);
            Mesh meshes[2];
            int k = lcg() % 2;
            Mesh &tm1 = meshes[k], &tm2 = meshes[1 - k];
            PMP::polygon_soup_to_polygon_mesh(pts1, polys1, tm1);
            PMP::polygon_soup_to_polygon_mesh(pts2, polys2, tm2);
            if (!CGAL::is_triangle_mesh(tm1) || !CGAL::is_triangle_mesh(tm2)) continue;
            bool self_int = PMP::does_self_intersect(tm1) || PMP::does_self_intersect(tm2);
            if (self_int) continue;
            g_out.clear();
            out("case %d %d", emitted, int(&tm1 < &tm2));
            print_mesh(pts1, polys1);
            print_mesh(pts2, polys2);
            std::string head = g_out;
            g_out.clear();
            g_tm[0] = &tm1;
            g_tm[1] = &tm2;
            std::size_t nf0[2] = {tm1.number_of_faces(), tm2.number_of_faces()};
            std::size_t ne0[2] = {tm1.number_of_edges(), tm2.number_of_edges()};
            auto ecm1 = tm1.add_property_map<ED, bool>("e:constrained", false).first;
            auto ecm2 = tm2.add_property_map<ED, bool>("e:constrained", false).first;
            g_log_n = 0;
            g_cdt_mark = 0;
            g_logging = true;
            PMP::corefine(tm1, tm2, CGAL::parameters::edge_is_constrained_map(ecm1).throw_on_self_intersection(false), CGAL::parameters::edge_is_constrained_map(ecm2));
            g_logging = false;
            std::size_t from = 0;
            int o1 = box_order(nf0[0], ne0[1], from);
            int o2 = box_order(nf0[1], ne0[0], from);
            if (o1 < 0 || o2 < 0) { std::fprintf(stderr, "case %d: box allocations not found\n", emitted); return 1; }
            // a triangulation allocates its first vertex block (the infinite vertex) before its
            // first face block: a block of 16 faces starts a group only after such a vertex block
            std::vector<std::vector<void *>> groups;
            bool vertex_block_seen = false;
            for (std::size_t i = 0; i < g_log_n; ++i) {
                if (g_log_size[i] == 16 * sizeof(CDT_TDS::Vertex)) vertex_block_seen = true;
                else if (g_log_size[i] == 16 * sizeof(CDT_Face) && vertex_block_seen) { groups.push_back({g_log_ptr[i]}); vertex_block_seen = false; }
                else if (!groups.empty() && g_log_size[i] == 16 * (groups.back().size() + 1) * sizeof(CDT_Face)) groups.back().push_back(g_log_ptr[i]);
            }
            std::string cb = " cb " + std::to_string(groups.size());
            for (auto &g : groups) {
                cb += " " + std::to_string(g.size());
                for (std::size_t a = 0; a < g.size(); ++a) {
                    std::size_t rank = 0;
                    for (std::size_t b = 0; b < g.size(); ++b) rank += g[b] < g[a];
                    cb += " " + std::to_string(rank);
                }
            }
            for (int m = 0; m < 2; ++m) {
                Mesh &tm = m == 0 ? tm1 : tm2;
                auto &ecm = m == 0 ? ecm1 : ecm2;
                boost::unordered_set<ED> intersection_edges;
                for (ED e : edges(tm))
                    if (get(ecm, e)) intersection_edges.insert(e);
                typedef boost::property_map<Mesh, CGAL::face_index_t>::type FIM;
                FIM fids = get(CGAL::face_index, tm);
                std::vector<std::size_t> patch_ids(num_faces(tm), std::size_t(-1));
                Cf::Border_edge_map<Mesh> is_marked(intersection_edges, tm);
                std::size_t nb = PMP::connected_components(tm, boost::make_iterator_property_map(patch_ids.begin(), fids), CGAL::parameters::edge_is_constrained_map(is_marked).face_index_map(fids));
                Cf::Patch_container<Mesh, FIM, boost::unordered_set<ED>> pc(tm, patch_ids, fids, intersection_edges, nb);
                out(" P %d %zu %zu", m, intersection_edges.size(), nb);
                for (std::size_t i = 0; i < nb; ++i) {
                    auto &p = pc[i];
                    out(" p %zu", p.faces.size());
                    for (FD f : p.faces) out(" %u", uint32_t(f));
                    out(" %zu", p.interior_vertices.size());
                    for (auto v : p.interior_vertices) out(" %u", uint32_t(v));
                    out(" %zu", p.interior_edges.size());
                    for (HD h : p.interior_edges) out(" %u", uint32_t(h));
                    out(" %zu", p.shared_edges.size());
                    for (HD h : p.shared_edges) out(" %u", uint32_t(h));
                }
                // Corefinement::next_marked_halfedge_around_target_vertex from both halfedges of
                // every intersection edge, in the order of the mesh's edges
                out(" N");
                for (ED e : edges(tm))
                    if (intersection_edges.count(e))
                        for (int j = 0; j < 2; ++j) out(" %u", uint32_t(Cf::next_marked_halfedge_around_target_vertex(tm.halfedge(e, (unsigned int) j), tm, intersection_edges)));
            }
            std::printf("%s boxes %d %d%s%s end\n", head.c_str(), o1, o2, cb.c_str(), g_out.c_str());
            ++emitted;
        }
    std::fprintf(stderr, "%d cases\n", emitted);
    return 0;
}
