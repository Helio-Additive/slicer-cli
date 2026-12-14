// Native vectors for tests/aabb_tree_indirect_build_native_parity.rs: the nodes of
// AABBTreeIndirect::build_aabb_tree_over_indexed_triangle_set (index and box of every valid node),
// get_candidate_idxs and traverse with the intersecting / within predicates of the pin.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/AABBTreeIndirect.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
int main() {
    for (int m = 0; m < 80; ++m) {
        std::vector<Vec3d> verts;
        std::vector<Vec3i> faces;
        int kind = m % 4;
        if (kind == 0) {  // a UV sphere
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
        } else if (kind == 1) {  // random triangles, 0 to 120 of them
            int nt = int(xs() % 121);
            for (int t = 0; t < nt; ++t) {
                Vec3d base((rd() - 0.5) * 40, (rd() - 0.5) * 40, (rd() - 0.5) * 40);
                for (int k = 0; k < 3; ++k) verts.emplace_back(base + Vec3d((rd() - 0.5) * 10, (rd() - 0.5) * 10, (rd() - 0.5) * 10));
                faces.emplace_back(3 * t, 3 * t + 1, 3 * t + 2);
            }
        } else if (kind == 2) {  // a flat grid on integer coordinates: equal centroids along the split axes
            int nx = 1 + int(xs() % 9), ny = 1 + int(xs() % 9);
            for (int j = 0; j <= ny; ++j)
                for (int i = 0; i <= nx; ++i) verts.emplace_back(double(i), double(j), 0.);
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    int a = j * (nx + 1) + i, b = a + 1, c = a + nx + 1, d = c + 1;
                    faces.emplace_back(a, b, d);
                    faces.emplace_back(a, d, c);
                }
        } else {  // repeated copies of one triangle, some shifted: identical boxes
            int nt = 1 + int(xs() % 40);
            Vec3d a(rd(), rd(), rd()), b(1 + rd(), rd(), rd()), c(rd(), 1 + rd(), rd());
            for (int t = 0; t < nt; ++t) {
                Vec3d s = (xs() % 3 == 0) ? Vec3d(double(xs() % 4), 0., double(xs() % 2)) : Vec3d::Zero();
                verts.emplace_back(a + s); verts.emplace_back(b + s); verts.emplace_back(c + s);
                faces.emplace_back(3 * t, 3 * t + 1, 3 * t + 2);
            }
        }
        auto tree = AABBTreeIndirect::build_aabb_tree_over_indexed_triangle_set(verts, faces);
        std::printf("M %zu", verts.size());
        for (auto &v : verts) std::printf(" %016" PRIx64 " %016" PRIx64 " %016" PRIx64, bits(v.x()), bits(v.y()), bits(v.z()));
        std::printf(" %zu", faces.size());
        for (auto &f : faces) std::printf(" %d %d %d", f(0), f(1), f(2));
        std::printf("\n");
        // N <empty> <node count> then per node: idx, and for a valid node its box.
        std::printf("N %d %zu", int(tree.empty()), tree.nodes().size());
        for (const auto &n : tree.nodes()) {
            std::printf(" %" PRIu64, uint64_t(n.idx));
            if (n.is_valid())
                std::printf(" %d%d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64, int(n.is_inner()), int(n.is_leaf()),
                            bits(n.bbox.min().x()), bits(n.bbox.min().y()), bits(n.bbox.min().z()),
                            bits(n.bbox.max().x()), bits(n.bbox.max().y()), bits(n.bbox.max().z()));
        }
        std::printf("\n");
        for (int q = 0; q < 25; ++q) {
            // a query point: random, or a vertex (on a box face) for every third one
            Vec3d p = (q % 3 == 0 && ! verts.empty()) ? verts[xs() % verts.size()] : Vec3d((rd() - 0.5) * 50, (rd() - 0.5) * 50, (rd() - 0.5) * 50);
            Vec3d lo((rd() - 0.5) * 50, (rd() - 0.5) * 50, (rd() - 0.5) * 50);
            Vec3d hi = lo + Vec3d(rd() * 30, rd() * 30, rd() * 30);
            Eigen::AlignedBox<double, 3> box(lo, hi);
            size_t stop = 1 + xs() % 6;
            std::vector<size_t> cand;
            AABBTreeIndirect::get_candidate_idxs(tree, p, cand);
            std::vector<size_t> hits_i, hits_w, hits_s;
            AABBTreeIndirect::traverse(tree, AABBTreeIndirect::intersecting(box), [&](const auto &n) { hits_i.push_back(n.idx); return true; });
            AABBTreeIndirect::traverse(tree, AABBTreeIndirect::within(box), [&](const auto &n) { hits_w.push_back(n.idx); return true; });
            AABBTreeIndirect::traverse(tree, AABBTreeIndirect::intersecting(box), [&](const auto &n) { hits_s.push_back(n.idx); return hits_s.size() < stop; });
            std::printf("Q %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %zu ->",
                        bits(p.x()), bits(p.y()), bits(p.z()), bits(lo.x()), bits(lo.y()), bits(lo.z()), bits(hi.x()), bits(hi.y()), bits(hi.z()), stop);
            for (auto *l : {&cand, &hits_i, &hits_w, &hits_s}) {
                std::printf(" | %zu", l->size());
                for (size_t i : *l) std::printf(" %zu", i);
            }
            std::printf("\n");
        }
    }
    return 0;
}
