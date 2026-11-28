// Native vectors for tests/its_convex_hull_native_parity.rs: the pin's its_convex_hull
// (TriangleMesh.cpp:1737, qhull "Qt"), compiled with slicer_cli's flags, on the vertices of an STL
// given on the command line (the repository's tests/rust-engine/fixtures/3DBenchy.stl) and on
// deterministic point sets: random points in a box, points on a sphere, a grid on a cube's surface
// (many coplanar points), points with duplicates, a flat set and a collinear set.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> <path of 3DBenchy.stl> | gzip -9n > vectors.txt.gz
// Format, one case per line, floats as 8 hex digits:
//   B -> <faces> <k> (<x y z>)*k                    the STL's vertices (TriangleMesh::ReadSTLFile)
//   P <n> (<x y z>)*n -> <faces> <k> (<x y z>)*k    a generated set
// Lines that do not start with B or P (qhull's own messages) are not cases.
// <k> hull vertices listed in increasing (x, y, z) order (a set), <faces> the number of hull faces.
#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "libslic3r/TriangleMesh.hpp"

using namespace Slic3r;

static uint64_t g_state = 0xBB67AE8584CAA73BULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static float unitf() { return float(xs() >> 40) / float(1 << 24); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }

static void print_hull(const indexed_triangle_set &its) {
    std::vector<Vec3f> v = its.vertices;
    std::sort(v.begin(), v.end(), [](const Vec3f &a, const Vec3f &b) {
        return a.x() != b.x() ? a.x() < b.x() : a.y() != b.y() ? a.y() < b.y() : a.z() < b.z(); });
    std::printf(" -> %zu %zu", its.indices.size(), v.size());
    for (const Vec3f &p : v) { pf(p.x()); pf(p.y()); pf(p.z()); }
    std::printf("\n");
}

int main(int argc, char **argv) {
    if (argc > 1) {
        TriangleMesh mesh;
        if (mesh.ReadSTLFile(argv[1])) {
            std::printf("B");
            print_hull(its_convex_hull(mesh.its.vertices));
        }
    }
    for (int c = 0; c < 240; ++c) {
        std::vector<Vec3f> pts;
        int kind = c % 6;
        size_t n = 4 + xs() % 200;
        float s = (c % 12 < 6) ? 1.f : 150.f;
        for (size_t i = 0; i < n; ++i) {
            float x = (unitf() - 0.5f) * s, y = (unitf() - 0.5f) * s, z = (unitf() - 0.5f) * s;
            switch (kind) {
            case 1: { float r = std::sqrt(x * x + y * y + z * z); if (r > 0) { x = x / r * s; y = y / r * s; z = z / r * s; } break; }
            case 2: { int f = int(xs() % 6); float q = 0.5f * s * ((f & 1) ? 1.f : -1.f);
                      x = std::round(x * 4.f / s) * s / 4.f; y = std::round(y * 4.f / s) * s / 4.f; z = std::round(z * 4.f / s) * s / 4.f;
                      if (f < 2) x = q; else if (f < 4) y = q; else z = q; break; }
            case 3: if (i > 0 && xs() % 3 == 0) { x = pts[xs() % pts.size()].x(); y = pts.back().y(); z = pts.back().z(); } break;
            case 4: z = 0.25f * s; break;                       // flat
            case 5: y = 2.f * x; z = -x; break;                 // collinear
            default: break;
            }
            pts.emplace_back(x, y, z);
        }
        // The hull first: qhull writes a line of its own to stdout when it refuses a flat input.
        indexed_triangle_set hull = its_convex_hull(pts);
        std::fflush(stdout);
        std::printf("P %zu", pts.size());
        for (const Vec3f &p : pts) { pf(p.x()); pf(p.y()); pf(p.z()); }
        print_hull(hull);
    }
    return 0;
}
