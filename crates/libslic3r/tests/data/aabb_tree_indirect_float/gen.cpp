// Native vectors for tests/aabb_tree_indirect_float_native_parity.rs: the float tree
// (AABBTreeIndirect::Tree3f) over an indexed_triangle_set: every node of
// build_aabb_tree_over_indexed_triangle_set, squared_distance_to_indexed_triangle_set and
// traverse with the intersecting predicate (a callback that stops early included).
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/AABBTreeIndirect.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0xD1B54A32D192ED03ULL;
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
        std::printf("N %d %zu", int(tree.empty()), tree.nodes().size());
        for (const auto &n : tree.nodes()) {
            std::printf(" %" PRIu64, uint64_t(n.idx));
            if (n.is_valid())
                std::printf(" %d%d %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32, int(n.is_inner()), int(n.is_leaf()),
                            fb(n.bbox.min().x()), fb(n.bbox.min().y()), fb(n.bbox.min().z()), fb(n.bbox.max().x()), fb(n.bbox.max().y()), fb(n.bbox.max().z()));
        }
        std::printf("\n");
        for (int q = 0; q < 30; ++q) {
            Vec3f p = (q % 4 == 0 && ! its.vertices.empty()) ? its.vertices[xs() % its.vertices.size()] : Vec3f((rf() - 0.5f) * 60, (rf() - 0.5f) * 60, (rf() - 0.5f) * 60);
            Vec3f lo((rf() - 0.5f) * 50, (rf() - 0.5f) * 50, (rf() - 0.5f) * 50);
            Vec3f hi = lo + Vec3f(rf() * 30, rf() * 30, rf() * 30);
            Eigen::AlignedBox<float, 3> box(lo, hi);
            size_t stop = 1 + xs() % 6;
            size_t idx = 0;
            Vec3f hp(0.f, 0.f, 0.f);
            float d2 = AABBTreeIndirect::squared_distance_to_indexed_triangle_set(its.vertices, its.indices, tree, p, idx, hp);
            std::vector<size_t> hits_i, hits_s;
            AABBTreeIndirect::traverse(tree, AABBTreeIndirect::intersecting(box), [&](const auto &n) { hits_i.push_back(n.idx); return true; });
            AABBTreeIndirect::traverse(tree, AABBTreeIndirect::intersecting(box), [&](const auto &n) { hits_s.push_back(n.idx); return hits_s.size() < stop; });
            std::printf("Q %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %zu -> %08" PRIx32 " %zu %08" PRIx32 " %08" PRIx32 " %08" PRIx32,
                        fb(p.x()), fb(p.y()), fb(p.z()), fb(lo.x()), fb(lo.y()), fb(lo.z()), fb(hi.x()), fb(hi.y()), fb(hi.z()), stop,
                        fb(d2), d2 < 0 ? size_t(0) : idx, fb(hp.x()), fb(hp.y()), fb(hp.z()));
            for (auto *l : {&hits_i, &hits_s}) {
                std::printf(" | %zu", l->size());
                for (size_t i : *l) std::printf(" %zu", i);
            }
            std::printf("\n");
        }
    }
    return 0;
}
