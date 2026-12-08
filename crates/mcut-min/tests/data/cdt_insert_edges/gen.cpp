// Native vectors for crates/mcut-min/tests/cdt_insert_edges_native_parity.rs (insert_edges and
// conform_to_edges, IGNORE and RESOLVE strategies, with and without a minimum distance): mcut's
// cdt::triangulator_t<double> (cdt/triangulate.h, the engine's compile line, shewchuk from
// libmcut.a) built as frontend.cpp's triangulate_face builds it (AS_GIVEN, so the IGNORE strategy
// for intersecting constraints), then insert_vertices and insert_edges: the boundary of star-shaped
// and convex polygons, polygons with collinear runs (vertices on constraint edges), integer-grid
// polygons, sometimes with extra chords and a repeated edge. Printed: every triangle, every
// vertex's triangle list, the fixed edges, the overlap counts and the piece-to-originals map (in
// libc++'s iteration order, with the bucket counts), or the exception's text; then the same after erase_outer_triangles and after
// eraseSuperTriangle and after erase_outer_triangles_and_holes, each on a copy. Also nested
// rings (holes, islands in holes). With them: check_topology of each state, the cdt.h maps
// (edge_to_pieces_mapping, get_edge_to_split_vertices_map) of the first, and
// extract_edges_from_triangles after erase_outer_triangles.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and its link
// line, which links mcut/libmcut.a. Run: <binary> | gzip -9n > vectors.txt.gz
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <stack>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "mcut/internal/math.h"
#include "mcut/internal/cdt/cdt.h"

static uint64_t g_state = 0xED6E5C0DEULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static void dump(const char *tag, const cdt::triangulator_t<double> &tri) {
        std::printf("%s %zu %zu %zu\n", tag, tri.vertices.size(), tri.triangles.size(), tri.vertTris.size());
        for (auto &p : tri.vertices) std::printf("RV %llx %llx\n", bits(p.x()), bits(p.y()));
        for (auto &t : tri.triangles) std::printf("RT %u %u %u %u %u %u\n", t.vertices[0], t.vertices[1], t.vertices[2], t.neighbors[0], t.neighbors[1], t.neighbors[2]);
        for (auto &l : tri.vertTris) {
            std::printf("RA %zu", l.size());
            for (auto x : l) std::printf(" %u", x);
            std::printf("\n");
        }
        // the containers in libc++'s iteration order (frontend.cpp reads fixedEdges in this order)
        std::printf("RF %zu %zu", tri.fixedEdges.bucket_count(), tri.fixedEdges.size());
        for (auto &e : tri.fixedEdges) std::printf(" %u %u", e.v1(), e.v2());
        std::printf("\n");
        std::printf("RO %zu %zu", tri.overlapCount.bucket_count(), tri.overlapCount.size());
        for (auto &kv : tri.overlapCount) std::printf(" %u %u %u", kv.first.v1(), kv.first.v2(), (unsigned) kv.second);
        std::printf("\n");
        std::printf("RP %zu %zu", tri.pieceToOriginals.bucket_count(), tri.pieceToOriginals.size());
        for (auto &kv : tri.pieceToOriginals) {
            std::printf(" %u %u %zu", kv.first.v1(), kv.first.v2(), kv.second.size());
            for (auto &e : kv.second) std::printf(" %u %u", e.v1(), e.v2());
        }
        std::printf("\n");
}

int main() {
    for (int c = 0; c < 700; ++c) {
        int kind = lcg() % 5;
        int n = 3 + lcg() % 40;
        std::vector<vec2> pts;
        if (kind == 0) { // star-shaped
            for (int k = 0; k < n; ++k) {
                double a = 6.283185307179586 * (k + 0.3 * urand()) / n, r = 0.4 + urand();
                pts.push_back(vec2(r * std::cos(a), r * std::sin(a)));
            }
        } else if (kind == 1) { // convex (regular)
            for (int k = 0; k < n; ++k) {
                double a = 6.283185307179586 * k / n;
                pts.push_back(vec2(std::cos(a), std::sin(a)));
            }
        } else if (kind == 2) { // rectangle with collinear runs
            int m = 1 + lcg() % 5, q = 1 + lcg() % 5;
            for (int i = 0; i < m; ++i) pts.push_back(vec2(double(i), 0));
            for (int j = 0; j < q; ++j) pts.push_back(vec2(double(m), double(j)));
            for (int i = m; i > 0; --i) pts.push_back(vec2(double(i), double(q)));
            for (int j = q; j > 0; --j) pts.push_back(vec2(0, double(j)));
        } else { // integer star
            for (int k = 0; k < n; ++k) {
                double a = 6.283185307179586 * k / n, r = double(2 + lcg() % 4);
                pts.push_back(vec2(std::round(r * std::cos(a) * 2), std::round(r * std::sin(a) * 2)));
            }
            std::vector<vec2> u;
            for (auto &p : pts) {
                bool dup = false;
                for (auto &q : u) dup = dup || (q.x() == p.x() && q.y() == p.y());
                if (!dup) u.push_back(p);
            }
            pts = u;
            if (pts.size() < 3) continue;
        }
        std::vector<cdt::edge_t> edges;
        if (kind == 4) { // nested rings (holes, islands in holes)
            pts.clear();
            int rings = 2 + lcg() % 2;
            for (int r = 0; r < rings; ++r) {
                int m = 3 + lcg() % 12;
                uint32_t base = (uint32_t) pts.size();
                double rad = 2.0 - 0.6 * r;
                for (int k = 0; k < m; ++k) {
                    double a = 6.283185307179586 * (k + 0.25 * r) / m;
                    pts.push_back(vec2(rad * std::cos(a), rad * std::sin(a)));
                }
                for (int k = 0; k < m; ++k) edges.push_back(cdt::edge_t(base + k, base + (k + 1) % m));
            }
        }
        const uint32_t np = (uint32_t) pts.size();
        if (kind != 4)
            for (uint32_t i = 0; i < np; ++i) edges.push_back(cdt::edge_t(i, (i + 1) % np));
        // mode: 0 insert_edges IGNORE, 1 insert_edges RESOLVE, 2 conform_to_edges IGNORE,
        // 3 conform_to_edges RESOLVE; a minimum distance to constraint edges sometimes
        int mode = lcg() % 4;
        double mind = (lcg() % 3 == 0) ? ((lcg() % 2) ? 1e-6 : 1e-2) : 0.0;
        int extra = (lcg() % 3 == 0 || mode == 1 || mode == 3) ? 1 + lcg() % 4 : 0;
        for (int k = 0; k < extra; ++k) edges.push_back(cdt::edge_t(lcg() % np, lcg() % np));
        if (lcg() % 5 == 0) edges.push_back(edges[0]);
        std::printf("C %d %d %llx %u", c, mode, bits(mind), np);
        for (auto &p : pts) std::printf(" %llx %llx", bits(p.x()), bits(p.y()));
        std::printf(" %zu", edges.size());
        for (auto &e : edges) std::printf(" %u %u", e.v1(), e.v2());
        std::printf("\n");
        cdt::triangulator_t<double> tri(cdt::vertex_insertion_order_t::AS_GIVEN,
            (mode == 1 || mode == 3) ? cdt::action_on_intersecting_constraint_edges_t::RESOLVE : cdt::action_on_intersecting_constraint_edges_t::IGNORE, mind);
        try {
            tri.insert_vertices(pts);
            if (mode <= 1)
                tri.insert_edges(edges);
            else
                tri.conform_to_edges(edges);
        } catch (const std::runtime_error &ex) {
            std::printf("E %s\n", ex.what());
            continue;
        }
        dump("R", tri);
        std::printf("TP %d\n", (int) cdt::check_topology(tri));
        {
            auto e2p = cdt::edge_to_pieces_mapping(tri.pieceToOriginals);
            std::printf("EP %zu %zu", e2p.bucket_count(), e2p.size());
            for (auto &kv : e2p) {
                std::printf(" %u %u %zu", kv.first.v1(), kv.first.v2(), kv.second.size());
                for (auto &e : kv.second) std::printf(" %u %u", e.v1(), e.v2());
            }
            std::printf("\n");
            auto e2s = cdt::get_edge_to_split_vertices_map(e2p, tri.vertices);
            std::printf("ES %zu %zu", e2s.bucket_count(), e2s.size());
            for (auto &kv : e2s) {
                std::printf(" %u %u %zu", kv.first.v1(), kv.first.v2(), kv.second.size());
                for (auto v : kv.second) std::printf(" %u", v);
            }
            std::printf("\n");
        }
        cdt::triangulator_t<double> t2 = tri;
        t2.erase_outer_triangles();
        dump("X", t2);
        std::printf("TP %d\n", (int) cdt::check_topology(t2));
        {
            auto ex = cdt::extract_edges_from_triangles(t2.triangles);
            std::printf("EX %zu %zu", ex.bucket_count(), ex.size());
            for (auto &e : ex) std::printf(" %u %u", e.v1(), e.v2());
            std::printf("\n");
        }
        cdt::triangulator_t<double> t3 = tri;
        t3.eraseSuperTriangle();
        dump("Y", t3);
        std::printf("TP %d\n", (int) cdt::check_topology(t3));
        cdt::triangulator_t<double> t4 = tri;
        t4.erase_outer_triangles_and_holes();
        dump("Z", t4);
        std::printf("TP %d\n", (int) cdt::check_topology(t4));
    }
    return 0;
}
