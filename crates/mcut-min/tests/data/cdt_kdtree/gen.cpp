// Native vectors for crates/mcut-min/tests/cdt_kdtree_native_parity.rs: mcut's CDT utilities
// (cdt/utils.h) and k-d tree (cdt/kdtree.h), instantiated for double as frontend.cpp's
// triangulator_t<double> does, with the engine's compile line: locate_point_wrt_triangle,
// check_is_in_circumcircle (shewchuk's incircle from libmcut.a), the edge hash, edge_t, the index
// helpers with their throws, expand_with_points, the distances; and the k-d tree: a locator
// initialised over a point set, then grown by points outside its box (the tree extends), and a
// locator fed point by point from the unbounded default box (the root box is initialised when the
// first leaf fills, padded where flat), plus a kdtree_t_<double, 4, 2, 2> whose leaves split often
// and whose search stack grows; every nearest-point query and the whole tree (read through
// `private` made public). Printed as hex bits / integers.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and its link
// line, which links mcut/libmcut.a. Run: <binary> | gzip -9n > vectors.txt.gz
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>
#include <vector>
#include "mcut/internal/math.h"
#include "mcut/internal/cdt/utils.h"
#define private public
#include "mcut/internal/cdt/kdtree.h"
#undef private

static uint64_t g_state = 0xCD7CD7C0DEULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static vec2 rp(int mode) {
    switch (mode) {
    case 0: return vec2(urand() * 10 - 5, urand() * 10 - 5);
    case 1: return vec2(double(int(lcg() % 9)) - 4, double(int(lcg() % 9)) - 4);
    case 2: return vec2(urand(), 0.5); // collinear (flat in y)
    default: return vec2(std::round(urand() * 8) / 4, std::round(urand() * 8) / 4);
    }
}

template <typename Tree>
static void dump_tree(const char *tag, const Tree &t) {
    std::printf("%s %u %d %llx %llx %llx %llx %d %zu %zu\n", tag, t.m_root, (int) t.m_rootDir, bits(t.m_min.x()), bits(t.m_min.y()), bits(t.m_max.x()), bits(t.m_max.y()), (int) t.m_isRootBoxInitialized, t.m_nodes.size(), t.m_tasksStack.size());
    for (auto &n : t.m_nodes) {
        std::printf("TN %u %u %zu", n.children[0], n.children[1], n.data.size());
        for (auto d : n.data) std::printf(" %u", d);
        std::printf("\n");
    }
}

static void pv(const std::vector<vec2> &pts) {
    std::printf("P %zu", pts.size());
    for (auto &p : pts) std::printf(" %llx %llx", bits(p.x()), bits(p.y()));
    std::printf("\n");
}

int main() {
    // utils
    for (int c = 0; c < 3000; ++c) {
        int mode = lcg() % 4;
        vec2 p = rp(mode), a = rp(mode), b = rp(mode), d = rp(mode);
        if (lcg() % 4 == 0) p = (lcg() % 2) ? a : vec2((a.x() + b.x()) / 2, (a.y() + b.y()) / 2);
        int loc = cdt::locate_point_wrt_triangle(p, a, b, d);
        bool inc = cdt::check_is_in_circumcircle(p, a, b, d);
        double tol = (lcg() % 3 == 0) ? 1e-3 : 0.0;
        int cls = cdt::locate_point_wrt_line(p, a, b, tol);
        std::printf("U %llx %llx %llx %llx %llx %llx %llx %llx %llx %d %d %d %llx %llx\n", bits(p.x()), bits(p.y()), bits(a.x()), bits(a.y()), bits(b.x()), bits(b.y()), bits(d.x()), bits(d.y()), bits(tol), loc, (int) inc, cls, bits(cdt::get_square_distance(p, a)), bits(cdt::distance(p, b)));
    }
    for (int c = 0; c < 2000; ++c) {
        uint32_t v1 = lcg() % 50, v2 = lcg() % 50;
        if (lcg() % 5 == 0) v1 = lcg();
        cdt::edge_t e(v1, v2);
        std::printf("H %u %u %u %u %llu\n", v1, v2, e.v1(), e.v2(), (unsigned long long) std::hash<cdt::edge_t>()(e));
    }
    for (int c = 0; c < 2000; ++c) {
        cdt::triangle_t t = cdt::triangle_t::make({ lcg() % 6, lcg() % 6, lcg() % 6 }, { lcg() % 6, lcg() % 6, lcg() % 6 });
        uint32_t q = lcg() % 7, r = lcg() % 7;
        std::printf("T %u %u %u %u %u %u %u %u", t.vertices[0], t.vertices[1], t.vertices[2], t.neighbors[0], t.neighbors[1], t.neighbors[2], q, r);
        auto call = [](auto f) { try { std::printf(" %u", f()); } catch (const std::runtime_error &ex) { std::printf(" E"); } };
        call([&] { return cdt::get_opposite_neighbour_from_vertex(q); });
        call([&] { return cdt::opposite_vertex_from_neighbour(q); });
        call([&] { return cdt::opposite_triangle_index(t, q); });
        call([&] { return cdt::opposite_triangle_index(t, q, r); });
        call([&] { return cdt::get_opposite_vertex_index(t, q); });
        call([&] { return cdt::get_neighbour_index(t, q); });
        call([&] { return cdt::get_vertex_index(t, q); });
        call([&] { return cdt::get_opposite_triangle_index(t, q); });
        call([&] { return cdt::get_opposed_vertex_index(t, q); });
        std::printf(" %u %u %d %u\n", cdt::ccw(q), cdt::cw(q), (int) cdt::check_on_edge((cdt::point_to_triangle_location_t::Enum)(q % 5)), q % 5 >= 2 ? cdt::edge_neighbour((cdt::point_to_triangle_location_t::Enum)(q % 5)) : 99u);
    }
    for (int c = 0; c < 500; ++c) {
        std::vector<vec2> pts;
        int n = 1 + lcg() % 20, mode = lcg() % 4;
        for (int k = 0; k < n; ++k) pts.push_back(rp(mode));
        cdt::box2d_t<double> b = cdt::expand_with_points(pts);
        pv(pts);
        std::printf("B %llx %llx %llx %llx\n", bits(b.min.x()), bits(b.min.y()), bits(b.max.x()), bits(b.max.y()));
        std::vector<std::uint32_t> at, bt;
        for (int k = 0; k < (int) (lcg() % 5); ++k) at.push_back(lcg() % 10);
        for (int k = 0; k < (int) (lcg() % 5); ++k) bt.push_back(lcg() % 10);
        std::printf("S %zu", at.size());
        for (auto x : at) std::printf(" %u", x);
        std::printf(" %zu", bt.size());
        for (auto x : bt) std::printf(" %u", x);
        std::printf(" %d\n", (int) cdt::check_vertices_share_edge(at, bt));
    }
    // k-d trees
    for (int c = 0; c < 240; ++c) {
        int kind = c % 3, mode = lcg() % 4;
        int n0 = 1 + lcg() % 150, n1 = lcg() % 60;
        std::vector<vec2> pts;
        // no repeated point: the CDT removes duplicates before it builds the tree, and the
        // library's insert loops forever on more equal points than a leaf holds
        for (int k = 0, tries = 0; k < n0 + n1 && tries < 4000; ++tries) {
            vec2 p = rp(mode);
            if (k >= n0) p = vec2(p.x() * (1 + lcg() % 4), p.y() * (1 + lcg() % 4) + ((lcg() % 2) ? 20.0 : -20.0)); // outside the first box
            bool dup = false;
            for (auto &q : pts) dup = dup || (q.x() == p.x() && q.y() == p.y());
            if (dup) continue;
            pts.push_back(p);
            ++k;
        }
        n0 = std::min(n0, (int) pts.size());
        n1 = (int) pts.size() - n0;
        if (kind == 0) { // the library's extendTree loops forever on a box of zero width
            cdt::box2d_t<double> b0 = cdt::expand_with_points(std::vector<vec2>(pts.begin(), pts.begin() + n0));
            if (b0.min.x() == b0.max.x() || b0.min.y() == b0.max.y()) { pts.resize(n0); n1 = 0; }
        }
        std::printf("K %d %d %d\n", kind, n0, n1);
        pv(pts);
        std::vector<vec2> qs;
        for (int k = 0; k < 40; ++k) qs.push_back((lcg() % 4 == 0) ? pts[lcg() % pts.size()] : vec2(urand() * 60 - 30, urand() * 60 - 30));
        pv(qs);
        if (kind == 0) {
            cdt::locator_kdtree_t<double> loc;
            std::vector<vec2> first(pts.begin(), pts.begin() + n0);
            loc.initialize(first);
            for (int k = n0; k < n0 + n1; ++k) loc.add_point(k, pts);
            std::printf("Q");
            for (auto &q : qs) std::printf(" %u", loc.nearPoint(q, pts));
            std::printf("\n");
            dump_tree("KT", loc.m_tree);
        } else if (kind == 1) {
            cdt::locator_kdtree_t<double> loc;
            for (int k = 0; k < n0 + n1; ++k) loc.add_point(k, pts);
            std::printf("Q");
            for (auto &q : qs) std::printf(" %u", loc.nearPoint(q, pts));
            std::printf("\n");
            dump_tree("KT", loc.m_tree);
        } else {
            kdt::kdtree_t_<double, 4, 2, 2> t;
            for (int k = 0; k < n0 + n1; ++k) t.insert(k, pts);
            std::printf("Q");
            for (auto &q : qs) {
                auto r = t.nearest(q, pts);
                std::printf(" %u:%llx:%llx", r.second, bits(r.first.x()), bits(r.first.y()));
            }
            std::printf("\n");
            dump_tree("KT", t);
        }
    }
    return 0;
}
