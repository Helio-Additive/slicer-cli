// Native vectors for tests/aabb_tree_indirect_radius_float_native_parity.rs: is_any_triangle_in_radius over the
// float tree (AABBTreeIndirect::Tree3f) of an indexed_triangle_set with a Vec3f point and a float squared radius,
// as GlobalModelInfo::is_enforced / is_blocked ask it (SeamPlacer.cpp 287-299): the search runs in float.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/AABBTreeIndirect.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x8CB92BA72F3D8DD7ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static float rf() { return float(double(int64_t(xs() >> 11)) / double(1ull << 53)); }
static uint32_t fb(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
int main() {
    for (int m = 0; m < 80; ++m) {
        indexed_triangle_set its;
        int kind = m % 3;
        if (kind == 0) {  // a UV sphere in float
            int nu = 6 + int(xs() % 10), nv = 4 + int(xs() % 8);
            float r = 5 + rf() * 20;
            Vec3f c((rf() - 0.5f) * 20, (rf() - 0.5f) * 20, (rf() - 0.5f) * 20);
            for (int j = 0; j <= nv; ++j)
                for (int i = 0; i < nu; ++i) {
                    float th = float(M_PI * j / nv), ph = float(2 * M_PI * i / nu);
                    its.vertices.emplace_back(c + r * Vec3f(std::sin(th) * std::cos(ph), std::sin(th) * std::sin(ph), std::cos(th)));
                }
            for (int j = 0; j < nv; ++j)
                for (int i = 0; i < nu; ++i) {
                    int a = j * nu + i, b = j * nu + (i + 1) % nu, cc = (j + 1) * nu + i, d = (j + 1) * nu + (i + 1) % nu;
                    its.indices.emplace_back(a, cc, b);
                    its.indices.emplace_back(b, cc, d);
                }
        } else if (kind == 1) {  // random triangles, 0 to 120 of them
            int nt = int(xs() % 121);
            for (int t = 0; t < nt; ++t) {
                Vec3f base((rf() - 0.5f) * 40, (rf() - 0.5f) * 40, (rf() - 0.5f) * 40);
                for (int k = 0; k < 3; ++k) its.vertices.emplace_back(base + Vec3f((rf() - 0.5f) * 10, (rf() - 0.5f) * 10, (rf() - 0.5f) * 10));
                its.indices.emplace_back(3 * t, 3 * t + 1, 3 * t + 2);
            }
        } else {  // a flat grid on integer coordinates
            int nx = 1 + int(xs() % 9), ny = 1 + int(xs() % 9);
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i) its.vertices.emplace_back(float(i), float(j), 0.f);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i, b = a + 1, c = a + nx + 1, d = c + 1;
                    its.indices.emplace_back(a, b, d);
                    its.indices.emplace_back(a, d, c);
                }
        }
        auto tree = AABBTreeIndirect::build_aabb_tree_over_indexed_triangle_set(its.vertices, its.indices);
        std::printf("M %zu", its.vertices.size());
        for (auto &v : its.vertices) std::printf(" %08" PRIx32 " %08" PRIx32 " %08" PRIx32, fb(v.x()), fb(v.y()), fb(v.z()));
        std::printf(" %zu", its.indices.size());
        for (auto &f : its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
        std::printf("\n");
        for (int q = 0; q < 60; ++q) {
            // points near the surface (a vertex or a face's centroid moved by up to a few radii) and random ones
            Vec3f p;
            float radius = 0.05f + rf() * 4.f;
            if (! its.indices.empty() && q % 2 == 1) {
                // on the boundary: a face centroid moved along the face normal by the radius times 1 +- 1e-6
                const auto &f = its.indices[xs() % its.indices.size()];
                Vec3f a = its.vertices[f(0)], b = its.vertices[f(1)], cc = its.vertices[f(2)];
                Vec3f n = (b - a).cross(cc - a);
                if (n.norm() > 0.f) n.normalize(); else n = Vec3f(0.f, 0.f, 1.f);
                p = Vec3f((a + b + cc) / 3.f) + n * (radius * (1.f + (rf() - 0.5f) * 2e-6f));
            } else if (! its.indices.empty() && q % 3 != 2) {
                const auto &f = its.indices[xs() % its.indices.size()];
                Vec3f c = (q % 3 == 0) ? its.vertices[f(0)] : Vec3f((its.vertices[f(0)] + its.vertices[f(1)] + its.vertices[f(2)]) / 3.f);
                p = c + Vec3f(rf() - 0.5f, rf() - 0.5f, rf() - 0.5f) * (radius * 3.f);
            } else
                p = Vec3f((rf() - 0.5f) * 60, (rf() - 0.5f) * 60, (rf() - 0.5f) * 60);
            float radius_sqr = radius * radius;
            bool any = AABBTreeIndirect::is_any_triangle_in_radius(its.vertices, its.indices, tree, p, radius_sqr);
            std::printf("Q %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " -> %d\n", fb(p.x()), fb(p.y()), fb(p.z()), fb(radius_sqr), int(any));
        }
    }
    return 0;
}
