// Vectors for tests/perform_csg_mesh_booleans_cgal_native_parity.rs (R1052): the CGAL arm of the
// pin's CSGMesh/PerformCSGMeshBooleans.hpp instantiated with csg::CSGPart (CSGMesh.hpp 69-84):
//   csg::get_cgalmesh(part) (20-42) of every part;
//   csg::check_csgmesh_booleans(range) (the CGAL arm: 263-320);
//   csg::perform_csgmesh_booleans(range) (363-369: perform_csgmesh_booleans_cgal 162-208 with
//   detail_cgal::get_cgalptrs 100-112 and detail_cgal::perform_csg 76-97, i.e.
//   MeshBoolean::cgal::plus / minus / intersect on CGALMesh, MeshBoolean.cpp 274-298).
// MeshBoolean.cpp is included (CGALMesh is defined there only), so the booleans are compiled here
// with the engine's flags, as tests/data/mesh_boolean_cgal/gen.cpp does. The header's three calls
// go through a hook (the names `plus`, `minus`, `intersect` are redefined while the header is
// read) that calls the pin's function and records, per call, what the corefinement reads from the
// allocator (MeshBoolean's FIDELITY-NOTE in mesh_boolean.rs): whether `A.m` lies below `B.m`,
// the box vectors' order of both filter calls and each corefinement CDT's face block ranks, from
// the allocation log as tests/data/mesh_boolean_cgal/gen.cpp finds them.
// A case is a list of one to four parts: cubes, spheres and cylinders with float vertices (every
// eighth part two crossing cubes in one mesh: self-intersecting, its boolean fails), each
// with a Transform3f (identity, a rotation with a translation and a scale, or a mirror), an
// operation and a stack operation (Continue, or a Push ... Pop group); some parts have no mesh or
// an empty one. The pin runs on one TBB thread (get_cgalptrs allocates from a parallel loop).
// Printed per case: "C case parts", per part "P op stackop has_mesh name", "T" with the twelve
// floats of the transform's affine rows (bits) and the mesh ("M nv nf", "V" float bits, "I"
// indices), then per part "G" with its CGAL mesh ("A vertices edges faces" and the points' double
// bits and the faces' vertices hashed, or "A null"), "L reason name", one "O op a_below_b boxes1
// boxes2 failed groups [n ranks...]" per boolean call in call order, "R" with the result's mesh
// or "R fail" for RuntimeError("CGAL mesh boolean operation failed."), "E case".
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include (MeshBoolean.cpp
// includes mcut's header) and its link line. Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include "libslic3r/MeshBoolean.cpp"
#include <CGAL/Polygon_mesh_processing/internal/Corefinement/intersection_impl.h>
#include "libslic3r/Point.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/CSGMesh/CSGMesh.hpp"
#include "libslic3r/Execution/ExecutionTBB.hpp"
#include "libslic3r/Log.hpp"
#include <boost/log/core.hpp>
#include <tbb/global_control.h>
#include <cinttypes>
#include <cstdarg>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <stack>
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

static std::string out;
static void pr(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void pr(const char *fmt, ...)
{
    char buf[4096];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    out += buf;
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

// one "O" line per boolean call, in call order
static std::string g_orders;
static int g_calls = 0;

namespace Slic3r { namespace MeshBoolean { namespace cgal {

static void hooked(int op, CGALMesh &a, CGALMesh &b)
{
    const std::size_t nf0[2] = {a.m.number_of_faces(), b.m.number_of_faces()};
    const std::size_t ne0[2] = {a.m.number_of_edges(), b.m.number_of_edges()};
    const bool a_below_b = &a.m < &b.m;
    bool fail = false;
    g_log_n = 0;
    g_logging = true;
    try {
        if (op == 0) plus(a, b);
        else if (op == 1) minus(a, b);
        else intersect(a, b);
    } catch (Slic3r::RuntimeError &) {
        fail = true;
    }
    g_logging = false;
    std::size_t from = 0;
    const int o1 = box_order(nf0[0], ne0[1], from);
    const int o2 = box_order(nf0[1], ne0[0], from);
    std::vector<std::vector<void *>> groups;
    bool vertex_block_seen = false;
    for (std::size_t i = 0; i < g_log_n; ++i) {
        if (g_log_size[i] == 16 * sizeof(CDT_TDS::Vertex)) vertex_block_seen = true;
        else if (g_log_size[i] == 16 * sizeof(CDT_Face) && vertex_block_seen) { groups.push_back({g_log_ptr[i]}); vertex_block_seen = false; }
        else if (!groups.empty() && g_log_size[i] == 16 * (groups.back().size() + 1) * sizeof(CDT_Face)) groups.back().push_back(g_log_ptr[i]);
    }
    char buf[64];
    snprintf(buf, sizeof(buf), "O %d %d %d %d %d %zu", op, int(a_below_b), o1 < 0 ? 1 : o1, o2 < 0 ? 1 : o2, int(fail), groups.size());
    g_orders += buf;
    for (auto &g : groups) {
        snprintf(buf, sizeof(buf), " %zu", g.size());
        g_orders += buf;
        for (std::size_t x = 0; x < g.size(); ++x) {
            std::size_t rank = 0;
            for (std::size_t y = 0; y < g.size(); ++y) rank += g[y] < g[x];
            snprintf(buf, sizeof(buf), " %zu", rank);
            g_orders += buf;
        }
    }
    g_orders += "\n";
    ++g_calls;
    if (fail) throw Slic3r::RuntimeError("CGAL mesh boolean operation failed.");
}

void hooked_plus(CGALMesh &a, CGALMesh &b) { hooked(0, a, b); }
void hooked_minus(CGALMesh &a, CGALMesh &b) { hooked(1, a, b); }
void hooked_intersect(CGALMesh &a, CGALMesh &b) { hooked(2, a, b); }

} } }

// PerformCSGMeshBooleans.hpp names the three booleans in detail_cgal::perform_csg only (88, 91, 94);
// every header it includes is read above.
#define plus hooked_plus
#define minus hooked_minus
#define intersect hooked_intersect
#include "libslic3r/CSGMesh/PerformCSGMeshBooleans.hpp"
#undef plus
#undef minus
#undef intersect

using namespace Slic3r;
using namespace Slic3r::MeshBoolean;

static uint64_t g = 0x52C6EF372FE94F83ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }

static uint32_t fb(float v) { uint32_t u; std::memcpy(&u, &v, 4); return u; }
static uint64_t db(double v) { uint64_t u; std::memcpy(&u, &v, 8); return u; }

// FNV-1a over a block's text, as the test computes it
struct Hashed {
    std::string text;
    void add(const char *fmt, ...) __attribute__((format(printf, 2, 3)))
    {
        char buf[256];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        text += buf;
    }
    void emit(const char *tag)
    {
        uint64_t h = 1469598103934665603ULL;
        size_t lines = 0;
        for (unsigned char c : text) { h = (h ^ c) * 1099511628211ULL; lines += c == '\n'; }
        pr("S# %s %016" PRIx64 " %zu\n", tag, h, lines);
    }
};

static void print_its(const indexed_triangle_set &its)
{
    pr("M %zu %zu\n", its.vertices.size(), its.indices.size());
    for (const Vec3f &v : its.vertices) pr("V %08x %08x %08x\n", fb(v.x()), fb(v.y()), fb(v.z()));
    for (const Vec3i &f : its.indices) pr("I %d %d %d\n", f[0], f[1], f[2]);
}

// the Surface_mesh as it is: every vertex with its point's doubles, every face with its vertices
static void hash_cgal(const cgal::CGALMesh *m)
{
    if (!m) { pr("A null\n"); return; }
    const EMesh &sm = m->m;
    pr("A %zu %zu %zu\n", size_t(sm.number_of_vertices()), size_t(sm.number_of_edges()), size_t(sm.number_of_faces()));
    Hashed h;
    for (auto v : sm.vertices()) {
        const auto &p = sm.point(v);
        h.add("v %u %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n", unsigned(v), db(p.x()), db(p.y()), db(p.z()));
    }
    for (auto f : sm.faces()) {
        h.add("f %u", unsigned(f));
        for (auto v : CGAL::vertices_around_face(sm.halfedge(f), sm)) h.add(" %u", unsigned(v));
        h.add("\n");
    }
    h.emit("cgal");
}

// a shape with float vertices about the origin
static indexed_triangle_set shape(int kind, double scale)
{
    indexed_triangle_set its;
    switch (kind) {
    case 0: its = its_make_cube(scale, scale * (0.6 + rd()), scale * (0.6 + rd())); break;
    case 1: its = its_make_sphere(scale * 0.6, 2 * PI / (6 + int(xs() % 5))); break;
    case 2: its = its_make_cylinder(scale * 0.5, scale * (0.8 + rd()), 2 * PI / (5 + int(xs() % 6))); break;
    default: {
        // two crossing cubes in one mesh: self-intersecting, the corefinement throws
        its = its_make_cube(scale, scale, scale);
        indexed_triangle_set second = its_make_cube(scale * 0.5, scale * 0.5, scale * 1.5);
        const int base = int(its.vertices.size());
        for (const Vec3f &v : second.vertices) its.vertices.emplace_back(float(v.x() + scale * 0.75), float(v.y() + scale * 0.25), float(v.z() - scale * 0.25));
        for (const Vec3i &f : second.indices) its.indices.emplace_back(f[0] + base, f[1] + base, f[2] + base);
        break;
    }
    }
    const double tx = -scale * 0.5 * rd(), ty = -scale * 0.5 * rd(), tz = -scale * 0.5 * rd();
    for (Vec3f &v : its.vertices) v = Vec3f(float(v.x() + tx), float(v.y() + ty), float(v.z() + tz));
    return its;
}

// identity, a turn with a move and a scale, or a mirror of one
static Transform3f trafo(int kind, double scale, double away)
{
    Transform3f t = Transform3f::Identity();
    if (kind == 0) return t;
    const double ax = rd() * 3, ay = rd() * 3, az = rd() * 3;
    const double s = 0.7 + rd() * 0.6;
    Eigen::Matrix3d r = (Eigen::AngleAxisd(az, Vec3d::UnitZ()) * Eigen::AngleAxisd(ay, Vec3d::UnitY()) * Eigen::AngleAxisd(ax, Vec3d::UnitX())).toRotationMatrix() * s;
    if (kind == 2) r.col(int(xs() % 3)) *= -1.; // left-handed
    Vec3d move((rd() - 0.5) * scale * 0.8 + away, (rd() - 0.5) * scale * 0.8, (rd() - 0.5) * scale * 0.8);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) t.matrix()(i, j) = float(r(i, j));
        t.matrix()(i, 3) = float(move(i));
    }
    return t;
}

int main(int argc, char **argv)
{
    static char obuf[1 << 22];
    std::setvbuf(stdout, obuf, _IOFBF, sizeof(obuf));
    tbb::global_control one_thread(tbb::global_control::max_allowed_parallelism, 1);
    // check_csgmesh_booleans and _cgal_do log with a time stamp: not compared
    boost::log::core::get()->set_logging_enabled(false);
    const int cases = argc > 1 ? std::atoi(argv[1]) : 120;
    int calls = 0, failed = 0;
    for (int c = 0; c < cases; ++c) {
        const double scale = 5 + rd() * 20;
        const int n = 1 + int(xs() % 4);
        std::vector<csg::CSGPart> parts;
        std::vector<indexed_triangle_set> meshes(n);
        // a Push ... Pop group over [push, pop] in a third of the cases with three parts or more
        int push = -1, pop = -1;
        if (n >= 3 && xs() % 3 == 0) {
            push = 1 + int(xs() % (n - 2));
            pop = push + 1 + int(xs() % (n - push - 1));
        }
        // one failing part at most: an empty mesh, or no mesh without a stack operation
        const int bad = xs() % 6 == 0 ? int(xs() % n) : -1;
        const int bad_kind = int(xs() % 2);
        const bool apart = xs() % 7 == 0;
        for (int i = 0; i < n; ++i) {
            const int op = i == 0 ? 0 : int(xs() % 3);
            const int stack = i == push ? 0 : i == pop ? 2 : 1; // CSGStackOp { Push, Continue, Pop }
            bool has_mesh = true;
            // every eighth part crosses itself
            meshes[i] = shape(xs() % 8 == 0 ? 3 : int(xs() % 3), scale * (i == 0 ? 1. : 0.5 + rd() * 0.4));
            if (i == bad) {
                if (bad_kind == 0) meshes[i] = indexed_triangle_set();
                else has_mesh = false;
            } else if (stack != 1 && xs() % 4 == 0) {
                has_mesh = false; // a stack push or pop without a mesh
            }
            csg::CSGPart part;
            if (has_mesh) part.its_ptr = &meshes[i];
            part.operation = csg::CSGType(op);
            part.stack_operation = csg::CSGStackOp(stack);
            part.trafo = trafo(int(xs() % 3), scale, apart && i > 0 ? scale * 5 * i : 0.);
            char name[32];
            snprintf(name, sizeof(name), "part_%d_%d", c, i);
            part.name = name;
            parts.push_back(std::move(part));
        }
        out.clear();
        pr("C %d %d\n", c, n);
        for (int i = 0; i < n; ++i) {
            const csg::CSGPart &p = parts[size_t(i)];
            pr("P %d %d %d %s\n", int(p.operation), int(p.stack_operation), int(p.its_ptr.get() != nullptr), p.name.c_str());
            pr("T");
            for (int r = 0; r < 3; ++r)
                for (int k = 0; k < 4; ++k) pr(" %08x", fb(p.trafo.matrix()(r, k)));
            pr("\n");
            print_its(p.its_ptr.get() ? *p.its_ptr.get() : indexed_triangle_set());
        }
        for (int i = 0; i < n; ++i) {
            cgal::CGALMeshPtr m = csg::get_cgalmesh(parts[size_t(i)]);
            pr("G %d\n", i);
            hash_cgal(m.get());
        }
        const Range range{parts.begin(), parts.end()};
        {
            auto [reason, name] = csg::check_csgmesh_booleans(range);
            pr("L %d %s\n", int(reason), name.empty() ? "-" : name.c_str());
        }
        g_orders.clear();
        g_calls = 0;
        cgal::CGALMeshPtr result;
        bool fail = false;
        try {
            result = csg::perform_csgmesh_booleans(range);
        } catch (Slic3r::RuntimeError &) {
            fail = true;
        }
        out += g_orders;
        calls += g_calls;
        failed += fail;
        if (fail) pr("R fail\n");
        else {
            pr("R\n");
            hash_cgal(result.get());
        }
        pr("E %d\n", c);
        std::fwrite(out.data(), 1, out.size(), stdout);
    }
    std::fflush(stdout);
    std::fprintf(stderr, "%d cases, %d boolean calls, %d failed cases\n", cases, calls, failed);
    return 0;
}
