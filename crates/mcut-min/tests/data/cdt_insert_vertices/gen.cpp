// Native vectors for crates/mcut-min/tests/cdt_insert_vertices_native_parity.rs: mcut's
// cdt::triangulator_t<double> (cdt/triangulate.h, instantiated with the engine's compile line;
// shewchuk's predicates from libmcut.a) inserting fixed-seed point sets with insert_vertices, in
// the AS_GIVEN order frontend.cpp's triangulate_face uses and in the RANDOM order, sometimes in
// two batches, and (the last 150 cases) after initialise_with_custom_supergeometry on a square: random points, integer grids (points on edges, cocircular quadruples), points on a
// circle, collinear runs, clusters. Points are unique, as after the CDT's find_duplicates. Printed:
// the vertices, every triangle (vertices and neighbours) and every vertex's triangle list, or the
// exception's text.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and its link
// line, which links mcut/libmcut.a. Run: <binary> | gzip -9n > vectors.txt.gz
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stack>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "mcut/internal/math.h"
#include "mcut/internal/cdt/cdt.h"

static uint64_t g_state = 0x1A5E87C0DEULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static vec2 pt(int mode, int k, int n) {
    switch (mode) {
    case 0: return vec2(urand() * 10 - 5, urand() * 10 - 5);
    case 1: return vec2(double(int(lcg() % 7)), double(int(lcg() % 7)));
    case 2: { double a = 6.283185307179586 * k / n; return vec2(std::cos(a), std::sin(a)); }
    case 3: return (lcg() % 2) ? vec2(double(int(lcg() % 20)) * 0.25, 1.0) : vec2(urand() * 5, urand() * 5);
    default: { double cx = double(lcg() % 3), cy = double(lcg() % 3); return vec2(cx + urand() * 1e-3, cy + urand() * 1e-3); }
    }
}

int main() {
    for (int c = 0; c < 600; ++c) {
        int mode = lcg() % 5;
        int n = 1 + lcg() % 120;
        std::vector<vec2> pts;
        for (int k = 0, tries = 0; k < n && tries < 2000; ++tries) {
            vec2 p = pt(mode, k, n);
            bool dup = false;
            for (auto &q : pts) dup = dup || (q.x() == p.x() && q.y() == p.y());
            if (dup) continue;
            pts.push_back(p);
            ++k;
        }
        bool random_order = lcg() % 3 == 0;
        bool custom = c >= 450; // the last cases on a custom super-geometry
        int split = (lcg() % 4 == 0 && pts.size() > 3) ? int(pts.size() / 2) : int(pts.size());
        std::printf("C %d %d %d %d %zu", c, (int) random_order, (int) custom, split, pts.size());
        for (auto &p : pts) std::printf(" %llx %llx", bits(p.x()), bits(p.y()));
        std::printf("\n");
        cdt::triangulator_t<double> tri(random_order ? cdt::vertex_insertion_order_t::RANDOM : cdt::vertex_insertion_order_t::AS_GIVEN);
        if (custom) { // a square of two triangles around the points as custom super-geometry
            tri.vertices = { vec2(-20, -20), vec2(20, -20), vec2(20, 20), vec2(-20, 20) };
            tri.triangles = { cdt::triangle_t::make({ 0, 1, 2 }, { cdt::null_neighbour, cdt::null_neighbour, 1 }), cdt::triangle_t::make({ 0, 2, 3 }, { 0, cdt::null_neighbour, cdt::null_neighbour }) };
            tri.vertTris = { { 0, 1 }, { 0 }, { 0, 1 }, { 1 } };
            tri.initialise_with_custom_supergeometry();
        }
        try {
            std::vector<vec2> a(pts.begin(), pts.begin() + split), b(pts.begin() + split, pts.end());
            tri.insert_vertices(a);
            if (!b.empty()) tri.insert_vertices(b);
        } catch (const std::runtime_error &ex) {
            std::printf("E %s\n", ex.what());
            continue;
        }
        std::printf("R %zu %zu\n", tri.vertices.size(), tri.triangles.size());
        for (auto &p : tri.vertices) std::printf("RV %llx %llx\n", bits(p.x()), bits(p.y()));
        for (auto &t : tri.triangles) std::printf("RT %u %u %u %u %u %u\n", t.vertices[0], t.vertices[1], t.vertices[2], t.neighbors[0], t.neighbors[1], t.neighbors[2]);
        for (auto &l : tri.vertTris) {
            std::printf("RA %zu", l.size());
            for (auto x : l) std::printf(" %u", x);
            std::printf("\n");
        }
    }
    return 0;
}
