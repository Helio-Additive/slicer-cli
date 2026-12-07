// Native vectors for crates/libslic3r-rs/tests/mesh_boolean_self_intersect_native_parity.rs: the
// pin's MeshBoolean::cgal::does_self_intersect(const TriangleMesh&) (MeshBoolean.cpp 460-465: the
// mesh into a Surface_mesh by add_vertex / add_face, 163-180, then PMP::does_self_intersect) on
// indexed triangle sets with float vertices: height-field grids with a moved vertex, closed
// octahedra and cubes (some pushed through), two grids crossing or apart, fans with a folded wing,
// separate random lattice triangles and grids with a collinear face.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include "libslic3r/MeshBoolean.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>

using namespace Slic3r;

static uint64_t g_state = 0x3E5B001EA2ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned bitsf(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }

static void grid(indexed_triangle_set &its, int nx, int ny, float ox, float oy, float oz, bool vertical) {
    int b = int(its.vertices.size());
    for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i)
        its.vertices.emplace_back(vertical ? Vec3f(ox + i, oy, oz + j) : Vec3f(ox + i, oy + j, oz));
    for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
        int a = b + j * (nx + 1) + i;
        its.indices.emplace_back(a, a + 1, a + nx + 2);
        its.indices.emplace_back(a, a + nx + 2, a + nx + 1);
    }
}

int main() {
    for (int t = 0; t < 240; ++t) {
        indexed_triangle_set its;
        int kind = t % 6;
        if (kind == 0) {
            int nx = 2 + lcg() % 5, ny = 2 + lcg() % 5;
            grid(its, nx, ny, 0, 0, 0, false);
            int v = (1 + lcg() % (ny - 1)) * (nx + 1) + 1 + lcg() % (nx - 1);
            its.vertices[v] += Vec3f((int(lcg() % 5) - 2) * 0.75f, (int(lcg() % 5) - 2) * 0.75f, (lcg() % 3 == 0) ? 0.f : (int(lcg() % 3) - 1) * 0.5f);
        } else if (kind == 1) {
            float s = 1.f + (lcg() % 8) * 0.25f;
            its.vertices = {Vec3f(s, 0, 0), Vec3f(-s, 0, 0), Vec3f(0, s, 0), Vec3f(0, -s, 0), Vec3f(0, 0, s), Vec3f(0, 0, -s)};
            its.indices = {Vec3i(0, 2, 4), Vec3i(2, 1, 4), Vec3i(1, 3, 4), Vec3i(3, 0, 4), Vec3i(2, 0, 5), Vec3i(1, 2, 5), Vec3i(3, 1, 5), Vec3i(0, 3, 5)};
            if (lcg() % 3 == 0) its.vertices[4] = Vec3f(0, 0, -s * 0.5f);
        } else if (kind == 2) {
            int n = 1 + lcg() % 4;
            grid(its, n, n, 0, 0, 0, false);
            float off = (lcg() % 3 == 0) ? -0.5f : 0.5f;
            grid(its, n, n, 0.25f, off, -0.5f * n, true);
        } else if (kind == 3) {
            int k = 3 + lcg() % 5;
            its.vertices.emplace_back(0, 0, 0);
            for (int i = 0; i < k; ++i) its.vertices.emplace_back(float(i % 3) + 1.f, float(i), 0.f);
            for (int i = 0; i < k - 1; ++i) its.indices.emplace_back(0, 1 + i, 2 + i);
            int w = 1 + lcg() % k;
            if (lcg() & 1) its.vertices[w] = Vec3f(-its.vertices[w].x(), -its.vertices[w].y(), 0.f);
        } else if (kind == 4) {
            int n = 2 + lcg() % 5;
            for (int i = 0; i < n; ++i) {
                int b = int(its.vertices.size());
                for (int j = 0; j < 3; ++j) its.vertices.emplace_back(float(lcg() % 5), float(lcg() % 5), float(lcg() % 3));
                its.indices.emplace_back(b, b + 1, b + 2);
            }
        } else {
            grid(its, 1 + lcg() % 4, 1 + lcg() % 4, 0, 0, 0, false);
            if (lcg() % 2) { int b = int(its.vertices.size()); its.vertices.emplace_back(10, 0, 0); its.vertices.emplace_back(11, 0, 0); its.vertices.emplace_back(12, 0, 0); its.indices.emplace_back(b, b + 1, b + 2); }
        }
        TriangleMesh mesh(its);
        bool si = MeshBoolean::cgal::does_self_intersect(mesh);
        std::printf("v %zu", mesh.its.vertices.size());
        for (const Vec3f &v : mesh.its.vertices) std::printf(" %x %x %x", bitsf(v.x()), bitsf(v.y()), bitsf(v.z()));
        std::printf(" f %zu", mesh.its.indices.size());
        for (const Vec3i &f : mesh.its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
        std::printf(" si %d\n", int(si));
    }
    return 0;
}
