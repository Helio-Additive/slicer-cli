// Native vectors for tests/aabb_tree_indirect_queries_native_parity.rs: the pin's AABBTreeIndirect over an indexed
// triangle set with double vertices (build_aabb_tree_over_indexed_triangle_set, intersect_ray_first_hit,
// intersect_ray_all_hits, squared_distance_to_indexed_triangle_set, is_any_triangle_in_radius,
// all_triangles_in_radius; AABBTreeIndirect.hpp:691-900), compiled with slicer_cli's flags. igl::Hit keeps t as
// a float.
// Build: target/parity-tools/build.sh <this file> <output binary>; run: <binary> | gzip -9n > vectors.txt.gz
// Format: M <nv> (<x y z bits>)* <nf> (<i j k>)*
//         Q <o xyz bits> <d xyz bits> <p xyz bits> <r2 bits> -> <first ok> <id> <t fbits> | <nhits> (<id> <t fbits>)* | <d2 bits> <idx> <pt xyz bits> | <any> | <n> <idx>*
#include "libslic3r/AABBTreeIndirect.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x2545F4914F6CDD1DULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static uint32_t fbits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
int main() {
    for (int m = 0; m < 60; ++m) {
        std::vector<Vec3d> verts;
        std::vector<Vec3i> faces;
        if (m % 2) {  // a UV sphere
            int nu = 6 + int(xs() % 10), nv = 4 + int(xs() % 8);
            double r = 5 + rd() * 20;
            Vec3d c((rd() - 0.5) * 20, (rd() - 0.5) * 20, (rd() - 0.5) * 20);
            for (int j = 0; j <= nv; ++j)
                for (int i = 0; i < nu; ++i) {
                    double th = M_PI * j / nv, ph = 2 * M_PI * i / nu;
                    verts.emplace_back(c + r * Vec3d(std::sin(th) * std::cos(ph), std::sin(th) * std::sin(ph), std::cos(th)));
                }
            for (int j = 0; j < nv; ++j)
                for (int i = 0; i < nu; ++i) {
                    int a = j * nu + i, b = j * nu + (i + 1) % nu, cc = (j + 1) * nu + i, d = (j + 1) * nu + (i + 1) % nu;
                    faces.emplace_back(a, cc, b);
                    faces.emplace_back(b, cc, d);
                }
        } else {  // random triangles
            int nt = 1 + int(xs() % 80);
            for (int t = 0; t < nt; ++t) {
                Vec3d base((rd() - 0.5) * 40, (rd() - 0.5) * 40, (rd() - 0.5) * 40);
                for (int k = 0; k < 3; ++k) verts.emplace_back(base + Vec3d((rd() - 0.5) * 10, (rd() - 0.5) * 10, (rd() - 0.5) * 10));
                faces.emplace_back(3 * t, 3 * t + 1, 3 * t + 2);
            }
        }
        auto tree = AABBTreeIndirect::build_aabb_tree_over_indexed_triangle_set(verts, faces);
        std::printf("M %zu", verts.size());
        for (auto &v : verts) std::printf(" %016" PRIx64 " %016" PRIx64 " %016" PRIx64, bits(v.x()), bits(v.y()), bits(v.z()));
        std::printf(" %zu", faces.size());
        for (auto &f : faces) std::printf(" %d %d %d", f(0), f(1), f(2));
        std::printf("\n");
        for (int q = 0; q < 50; ++q) {
            Vec3d o((rd() - 0.5) * 80, (rd() - 0.5) * 80, (rd() - 0.5) * 80), d(rd() - 0.5, rd() - 0.5, rd() - 0.5), p((rd() - 0.5) * 60, (rd() - 0.5) * 60, (rd() - 0.5) * 60);
            if (q % 7 == 0) d = Vec3d(1, 0, 0);
            double r2 = rd() * 200;
            igl::Hit hit;
            bool ok = AABBTreeIndirect::intersect_ray_first_hit(verts, faces, tree, o, d, hit);
            std::vector<igl::Hit> hits;
            AABBTreeIndirect::intersect_ray_all_hits(verts, faces, tree, o, d, hits);
            size_t idx = 0;
            Vec3d hp;
            double d2 = AABBTreeIndirect::squared_distance_to_indexed_triangle_set(verts, faces, tree, p, idx, hp);
            bool any = AABBTreeIndirect::is_any_triangle_in_radius(verts, faces, tree, p, r2);
            auto inr = AABBTreeIndirect::all_triangles_in_radius(verts, faces, tree, p, r2);
            std::printf("Q");
            for (double v : {o.x(), o.y(), o.z(), d.x(), d.y(), d.z(), p.x(), p.y(), p.z(), r2}) std::printf(" %016" PRIx64, bits(v));
            std::printf(" -> %d %d %08" PRIx32 " | %zu", int(ok), ok ? hit.id : -1, fbits(ok ? hit.t : 0.f), hits.size());
            for (auto &h : hits) std::printf(" %d %08" PRIx32, h.id, fbits(h.t));
            std::printf(" | %016" PRIx64 " %zu %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " | %d | %zu", bits(d2), idx, bits(hp.x()), bits(hp.y()), bits(hp.z()), int(any), inr.size());
            for (size_t i : inr) std::printf(" %zu", i);
            std::printf("\n");
        }
    }
    return 0;
}
