// Native vectors for crates/libslic3r-rs/tests/mesh_boolean_bound_a_volume_native_parity.rs: the
// pin's MeshBoolean::cgal::triangle_mesh_to_cgal(const TriangleMesh&, _EpicMesh&) (MeshBoolean.cpp
// 131-159: the soup oriented, made a Surface_mesh, oriented to bound a volume, an open mesh throws)
// and MeshBoolean::cgal::does_bound_a_volume(const CGALMesh&) (486-492) on indexed triangle sets
// with float vertices: boxes nested around one centre and separate boxes and octahedra, each
// component's triangles listed outward or inward at random, and open grids (the throw). Each line
// prints the mesh, then "nw" for the throw, else the Surface_mesh after the conversion (every
// halfedge's next, prev, target, face; every vertex's halfedge and point; every face's halfedge) and
// the answer of does_bound_a_volume.
//
// MeshBoolean.cpp is included (the TriangleMesh overload is a template of the .cpp).
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include "libslic3r/MeshBoolean.cpp"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>

using namespace Slic3r;

static uint64_t g_state = 0xB00B7A11ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned bitsf(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static unsigned long long bitsd(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static void box(indexed_triangle_set &its, float c, float h, bool flip, float dx = 0)
{
    int b = int(its.vertices.size());
    for (Vec3f p : {Vec3f(c - h + dx, c - h, c - h), Vec3f(c + h + dx, c - h, c - h), Vec3f(c + h + dx, c + h, c - h), Vec3f(c - h + dx, c + h, c - h), Vec3f(c - h + dx, c - h, c + h), Vec3f(c + h + dx, c - h, c + h), Vec3f(c + h + dx, c + h, c + h), Vec3f(c - h + dx, c + h, c + h)}) its.vertices.push_back(p);
    int f[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    for (auto &t : f) its.indices.emplace_back(b + t[0], b + (flip ? t[2] : t[1]), b + (flip ? t[1] : t[2]));
}

static void octahedron(indexed_triangle_set &its, float cx, float s, bool flip)
{
    int b = int(its.vertices.size());
    for (Vec3f p : {Vec3f(cx + s, 0, 0), Vec3f(cx - s, 0, 0), Vec3f(cx, s, 0), Vec3f(cx, -s, 0), Vec3f(cx, 0, s), Vec3f(cx, 0, -s)}) its.vertices.push_back(p);
    int f[8][3] = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
    for (auto &t : f) its.indices.emplace_back(b + t[0], b + (flip ? t[2] : t[1]), b + (flip ? t[1] : t[2]));
}

int main()
{
    for (int t = 0; t < 240; ++t) {
        indexed_triangle_set its;
        int kind = t % 4;
        if (kind == 0) {
            int n = 1 + lcg() % 4;
            float h = 4.f;
            for (int k = 0; k < n; ++k) { box(its, 5.f, h, lcg() % 2); h *= 0.5f + 0.125f * float(lcg() % 3); }
        } else if (kind == 1) {
            int n = 1 + lcg() % 3;
            for (int k = 0; k < n; ++k) box(its, 2.f, 1.f + 0.25f * float(lcg() % 3), lcg() % 2, 6.f * k);
        } else if (kind == 2) {
            int n = 1 + lcg() % 3;
            for (int k = 0; k < n; ++k) octahedron(its, 5.f * k, 1.f + 0.5f * float(lcg() % 3), lcg() % 2);
            if (lcg() % 2) box(its, 0.f, 3.f, lcg() % 2);
        } else {
            int nx = 1 + lcg() % 3;
            for (int j = 0; j <= nx; ++j) for (int i = 0; i <= nx; ++i) its.vertices.emplace_back(float(i), float(j), 0.25f * float((i * j) % 3));
            for (int j = 0; j < nx; ++j) for (int i = 0; i < nx; ++i) { int a = j * (nx + 1) + i; its.indices.emplace_back(a, a + 1, a + nx + 2); its.indices.emplace_back(a, a + nx + 2, a + nx + 1); }
        }
        std::printf("v %zu", its.vertices.size());
        for (auto &v : its.vertices) std::printf(" %x %x %x", bitsf(v.x()), bitsf(v.y()), bitsf(v.z()));
        std::printf(" f %zu", its.indices.size());
        for (auto &f : its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
        MeshBoolean::cgal::_EpicMesh m;
        try {
            MeshBoolean::cgal::triangle_mesh_to_cgal(TriangleMesh(its), m);
        } catch (Slic3r::RuntimeError &) {
            std::printf(" nw\n");
            continue;
        }
        std::printf(" mesh %zu %zu %zu", (std::size_t) m.number_of_vertices(), (std::size_t) m.number_of_halfedges(), (std::size_t) m.number_of_faces());
        for (std::size_t i = 0; i < m.number_of_halfedges(); ++i) {
            CGAL::SM_Halfedge_index h(i);
            std::printf(" %u %u %u %u", uint32_t(m.next(h)), uint32_t(m.prev(h)), uint32_t(m.target(h)), uint32_t(m.face(h)));
        }
        for (std::size_t i = 0; i < m.number_of_vertices(); ++i) {
            CGAL::SM_Vertex_index v(i);
            auto p = m.point(v);
            std::printf(" %u %llx %llx %llx", uint32_t(m.halfedge(v)), bitsd(p.x()), bitsd(p.y()), bitsd(p.z()));
        }
        for (std::size_t i = 0; i < m.number_of_faces(); ++i) std::printf(" %u", uint32_t(m.halfedge(CGAL::SM_Face_index(i))));
        MeshBoolean::cgal::CGALMesh cm(m);
        std::printf(" dbv %d\n", int(MeshBoolean::cgal::does_bound_a_volume(cm)));
    }
    return 0;
}
