// Native vectors for crates/libslic3r-rs/tests/mesh_boolean_cgal_native_parity.rs: the pin's
// MeshBoolean::cgal::minus / plus / intersect (MeshBoolean.cpp 406-458: the TriangleMesh and the
// indexed_triangle_set overloads, each through _mesh_boolean_do, triangle_mesh_to_cgal, _cgal_do
// with _cgal_diff / _cgal_union / _cgal_intersection, i.e. CGAL 5.4's corefine_and_compute_* with
// throw_on_self_intersection(true), and cgal_to_triangle_mesh / cgal_to_indexed_triangle_set) on
// float meshes: cubes on a grid, octahedra, rotated UV spheres, subdivided boxes, open grids, pairs
// that do not meet, and two crossing cubes in one mesh (self-intersecting: the operation fails).
// Each line prints the operation, the overload, both meshes, the allocator's orders of the call
// (the box vectors of both filter calls and each corefinement CDT's face block ranks, from the
// allocation log as tests/data/corefine/gen.cpp of crates/cgal-min finds them), then "fail" for
// RuntimeError("CGAL mesh boolean operation failed."), else the resulting mesh (vertex float bits,
// triangles).
//
// MeshBoolean.cpp is included (its TriangleMesh overloads are templates of the .cpp).
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include "libslic3r/MeshBoolean.cpp"
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_impl.h>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <vector>

using CDT_traits = CGAL::Projection_traits_3<CGAL::Epeck>;
using CDT_Vb = CGAL::Triangulation_vertex_base_with_info_2<std::size_t, CDT_traits>;
using CDT_Fb = CGAL::Constrained_triangulation_face_base_2<CDT_traits>;
using CDT_TDS = CGAL::Triangulation_data_structure_2<CDT_Vb, CDT_Fb>;
using CDT_Face = CDT_TDS::Face;
using EMesh = Slic3r::MeshBoolean::cgal::_EpicMesh;
using HD = EMesh::Halfedge_index;
using Box = CGAL::Box_intersection_d::Box_with_info_d<double, 3, HD, CGAL::Box_intersection_d::ID_FROM_BOX_ADDRESS>;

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

static uint64_t g_state = 0x3E5B001EULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static float rnd() { return float(lcg() % 1000000) / 1000000.f; }
static unsigned bitsf(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }

static void cube(indexed_triangle_set &its, float ox, float oy, float oz, float sx, float sy, float sz)
{
    int b = int(its.vertices.size());
    for (Slic3r::Vec3f p : {Slic3r::Vec3f(ox, oy, oz), Slic3r::Vec3f(ox + sx, oy, oz), Slic3r::Vec3f(ox + sx, oy + sy, oz), Slic3r::Vec3f(ox, oy + sy, oz), Slic3r::Vec3f(ox, oy, oz + sz), Slic3r::Vec3f(ox + sx, oy, oz + sz), Slic3r::Vec3f(ox + sx, oy + sy, oz + sz), Slic3r::Vec3f(ox, oy + sy, oz + sz)}) its.vertices.push_back(p);
    int f[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    for (auto &t : f) its.indices.emplace_back(b + t[0], b + t[1], b + t[2]);
}

static void shape(int family, indexed_triangle_set &its)
{
    its.clear();
    if (family == 0) {
        float o[3] = {float(lcg() % 3), float(lcg() % 3), float(lcg() % 3)}, s = float(1 + lcg() % 3);
        cube(its, o[0], o[1], o[2], s, s, s);
    } else if (family == 1) {
        float cx = float(1 + lcg() % 3), cy = float(1 + lcg() % 3), cz = float(1 + lcg() % 3), s = float(1 + lcg() % 3);
        for (Slic3r::Vec3f p : {Slic3r::Vec3f(cx + s, cy, cz), Slic3r::Vec3f(cx - s, cy, cz), Slic3r::Vec3f(cx, cy + s, cz), Slic3r::Vec3f(cx, cy - s, cz), Slic3r::Vec3f(cx, cy, cz + s), Slic3r::Vec3f(cx, cy, cz - s)}) its.vertices.push_back(p);
        int f[8][3] = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
        for (auto &t : f) its.indices.emplace_back(t[0], t[1], t[2]);
    } else if (family == 2) {
        int n = 2 + lcg() % 5;
        float ox = float(lcg() % 3), oy = float(lcg() % 3), oz = float(1 + lcg() % 2);
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i) its.vertices.emplace_back(ox + i * 0.75f, oy + j * 0.75f, oz + 0.4f * std::sin(i * 1.1f + j) + 0.3f * rnd());
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                int a = j * (n + 1) + i;
                its.indices.emplace_back(a, a + 1, a + n + 2);
                its.indices.emplace_back(a, a + n + 2, a + n + 1);
            }
    } else if (family == 3) {
        int nu = 6 + lcg() % 10, nv = 4 + lcg() % 6;
        float r = 1 + rnd(), ox = 1.5f + rnd(), oy = 1.5f + rnd(), oz = 1.5f + rnd(), a = rnd() * 6;
        auto P = [&](float x, float y, float z) { return Slic3r::Vec3f(ox + std::cos(a) * x - std::sin(a) * y, oy + std::sin(a) * x + std::cos(a) * y, oz + z); };
        its.vertices.push_back(P(0, 0, r));
        for (int j = 1; j < nv; ++j)
            for (int i = 0; i < nu; ++i) {
                float th = float(M_PI) * j / nv, ph = 2 * float(M_PI) * i / nu;
                its.vertices.push_back(P(r * std::sin(th) * std::cos(ph), r * std::sin(th) * std::sin(ph), r * std::cos(th)));
            }
        its.vertices.push_back(P(0, 0, -r));
        int s = int(its.vertices.size()) - 1;
        for (int i = 0; i < nu; ++i) its.indices.emplace_back(0, 1 + i, 1 + (i + 1) % nu);
        for (int j = 0; j + 2 < nv; ++j)
            for (int i = 0; i < nu; ++i) {
                int a2 = 1 + j * nu + i, b = 1 + j * nu + (i + 1) % nu, c = a2 + nu, d = b + nu;
                its.indices.emplace_back(a2, c, d);
                its.indices.emplace_back(a2, d, b);
            }
        for (int i = 0; i < nu; ++i) its.indices.emplace_back(s, 1 + (nv - 2) * nu + (i + 1) % nu, 1 + (nv - 2) * nu + i);
    } else if (family == 4) {
        // a box shifted by whole or half units: coplanar faces, edges through vertices and along edges
        float d[3] = {0, 0, 0};
        d[lcg() % 3] = 0.5f * float(lcg() % 5);
        cube(its, 1 + d[0], 1 + d[1], 1 + d[2], 2, 2, 2);
    } else if (family == 5) {
        // far away: the meshes do not meet
        cube(its, 10.f + float(lcg() % 3), 0, 0, 1, 1, 1);
    } else {
        // two crossing cubes in one mesh: self-intersecting
        cube(its, 1, 1, 1, 2, 2, 2);
        cube(its, 1.5f + 0.25f * float(lcg() % 3), 1.5f, 0.5f, 2, 1, 3);
    }
}

static void print_its(const indexed_triangle_set &its)
{
    std::printf(" %zu", its.vertices.size());
    for (auto &v : its.vertices) std::printf(" %x %x %x", bitsf(v.x()), bitsf(v.y()), bitsf(v.z()));
    std::printf(" %zu", its.indices.size());
    for (auto &f : its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
}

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
    const int families[][2] = {{0, 0}, {0, 1}, {1, 1}, {3, 3}, {3, 0}, {0, 4}, {4, 4}, {1, 3}, {0, 2}, {5, 0}, {3, 5}, {6, 0}};
    int emitted = 0;
    for (int rep = 0; rep < 6; ++rep)
        for (auto fam : families) {
            indexed_triangle_set a, b;
            shape(fam[0], a);
            shape(fam[1], b);
            for (int op = 0; op < 3; ++op)
                for (int ov = 0; ov < 2; ++ov) {
                    EMesh ma, mb;
                    Slic3r::MeshBoolean::cgal::triangle_mesh_to_cgal(a.vertices, a.indices, ma);
                    Slic3r::MeshBoolean::cgal::triangle_mesh_to_cgal(b.vertices, b.indices, mb);
                    std::size_t nf0[2] = {ma.number_of_faces(), mb.number_of_faces()};
                    std::size_t ne0[2] = {ma.number_of_edges(), mb.number_of_edges()};
                    std::printf("case %d %d %d", emitted, op, ov);
                    print_its(a);
                    print_its(b);
                    indexed_triangle_set ra = a;
                    Slic3r::TriangleMesh ta(a), tb(b);
                    bool fail = false;
                    g_log_n = 0;
                    g_logging = true;
                    try {
                        if (ov == 0) {
                            if (op == 0) Slic3r::MeshBoolean::cgal::minus(ta, tb);
                            else if (op == 1) Slic3r::MeshBoolean::cgal::plus(ta, tb);
                            else Slic3r::MeshBoolean::cgal::intersect(ta, tb);
                        } else {
                            if (op == 0) Slic3r::MeshBoolean::cgal::minus(ra, b);
                            else if (op == 1) Slic3r::MeshBoolean::cgal::plus(ra, b);
                            else Slic3r::MeshBoolean::cgal::intersect(ra, b);
                        }
                    } catch (Slic3r::RuntimeError &) {
                        fail = true;
                    }
                    g_logging = false;
                    std::size_t from = 0;
                    int o1 = box_order(nf0[0], ne0[1], from);
                    int o2 = box_order(nf0[1], ne0[0], from);
                    std::vector<std::vector<void *>> groups;
                    bool vertex_block_seen = false;
                    for (std::size_t i = 0; i < g_log_n; ++i) {
                        if (g_log_size[i] == 16 * sizeof(CDT_TDS::Vertex)) vertex_block_seen = true;
                        else if (g_log_size[i] == 16 * sizeof(CDT_Face) && vertex_block_seen) { groups.push_back({g_log_ptr[i]}); vertex_block_seen = false; }
                        else if (!groups.empty() && g_log_size[i] == 16 * (groups.back().size() + 1) * sizeof(CDT_Face)) groups.back().push_back(g_log_ptr[i]);
                    }
                    std::printf(" boxes %d %d cb %zu", o1 < 0 ? 1 : o1, o2 < 0 ? 1 : o2, groups.size());
                    for (auto &g : groups) {
                        std::printf(" %zu", g.size());
                        for (std::size_t x = 0; x < g.size(); ++x) {
                            std::size_t rank = 0;
                            for (std::size_t y = 0; y < g.size(); ++y) rank += g[y] < g[x];
                            std::printf(" %zu", rank);
                        }
                    }
                    if (fail) std::printf(" fail");
                    else {
                        std::printf(" res");
                        print_its(ov == 0 ? ta.its : ra);
                    }
                    std::printf(" end\n");
                    ++emitted;
                }
        }
    std::fprintf(stderr, "%d cases\n", emitted);
    return 0;
}
