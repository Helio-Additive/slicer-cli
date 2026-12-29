// Native vectors for crates/cgal-min/tests/orient_to_bound_a_volume_native_parity.rs: CGAL 5.4's
// Polygon_mesh_processing::does_bound_a_volume(tm), then orient_to_bound_a_volume(tm) and
// does_bound_a_volume again (orientation.h 1272-1295 and 1352-1415, with
// volume_connected_components' nesting through Side_of_triangle_mesh) on closed meshes of several
// components: nested boxes and spheres around one centre (several nesting levels; the vertical ray
// from an inner box's top vertex meets the outer boxes' face diagonals, so random rays are shot),
// separate components side by side, rotated spheres, each component outward or inward at random.
// Each line prints the soup, the first answer, the whole mesh after the orientation (every
// halfedge's next, prev, target, face; every vertex's halfedge) and the second answer.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;
using HD = Mesh::Halfedge_index;
using FD = Mesh::Face_index;
using VD = Mesh::Vertex_index;
namespace PMP = CGAL::Polygon_mesh_processing;

static uint64_t g_state = 0x0B0A7DULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static P3 rot(const P3 &p, double a, double b, double c, const P3 &o)
{
    double x = p.x(), y = p.y(), z = p.z();
    double x1 = std::cos(a) * x - std::sin(a) * y, y1 = std::sin(a) * x + std::cos(a) * y;
    double y2 = std::cos(b) * y1 - std::sin(b) * z, z2 = std::sin(b) * y1 + std::cos(b) * z;
    double x3 = std::cos(c) * x1 + std::sin(c) * z2, z3 = -std::sin(c) * x1 + std::cos(c) * z2;
    return P3(x3 + o.x(), y2 + o.y(), z3 + o.z());
}

static void add_component(int kind, std::vector<P3> &pts, std::vector<Poly> &polys)
{
    std::size_t b = pts.size();
    std::vector<Poly> local;
    if (kind == 0) {
        double ox = int(lcg() % 6), oy = int(lcg() % 6), oz = int(lcg() % 6), s = 1 + int(lcg() % 3);
        for (P3 p : {P3(ox, oy, oz), P3(ox + s, oy, oz), P3(ox + s, oy + s, oz), P3(ox, oy + s, oz), P3(ox, oy, oz + s), P3(ox + s, oy, oz + s), P3(ox + s, oy + s, oz + s), P3(ox, oy + s, oz + s)}) pts.push_back(p);
        local = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    } else if (kind == 1) {
        double cx = 1 + int(lcg() % 5), cy = 1 + int(lcg() % 5), cz = 1 + int(lcg() % 5), s = 0.5 + int(lcg() % 3);
        for (P3 p : {P3(cx + s, cy, cz), P3(cx - s, cy, cz), P3(cx, cy + s, cz), P3(cx, cy - s, cz), P3(cx, cy, cz + s), P3(cx, cy, cz - s)}) pts.push_back(p);
        local = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
    } else {
        int nu = 5 + lcg() % 10, nv = 3 + lcg() % 6;
        double r = 0.5 + rnd(), a = rnd() * 6, bb = rnd() * 6, c = rnd() * 6;
        P3 o(1 + 4 * rnd(), 1 + 4 * rnd(), 1 + 4 * rnd());
        pts.push_back(rot(P3(0, 0, r), a, bb, c, o));
        for (int j = 1; j < nv; ++j)
            for (int i = 0; i < nu; ++i) {
                double th = M_PI * j / nv, ph = 2 * M_PI * i / nu;
                pts.push_back(rot(P3(r * std::sin(th) * std::cos(ph), r * std::sin(th) * std::sin(ph), r * std::cos(th)), a, bb, c, o));
            }
        pts.push_back(rot(P3(0, 0, -r), a, bb, c, o));
        std::size_t s = pts.size() - 1 - b;
        for (int i = 0; i < nu; ++i) local.push_back({0, std::size_t(1 + i), std::size_t(1 + (i + 1) % nu)});
        for (int j = 0; j + 2 < nv; ++j)
            for (int i = 0; i < nu; ++i) {
                std::size_t p = 1 + j * nu + i, q = 1 + j * nu + (i + 1) % nu, rr = p + nu, d = q + nu;
                local.push_back({p, rr, d});
                local.push_back({p, d, q});
            }
        for (int i = 0; i < nu; ++i) local.push_back({s, std::size_t(1 + (nv - 2) * nu + (i + 1) % nu), std::size_t(1 + (nv - 2) * nu + i)});
    }
    bool flip = lcg() % 2;
    for (Poly poly : local) {
        if (flip) std::swap(poly[1], poly[2]);
        for (auto &j : poly) j += b;
        polys.push_back(poly);
    }
}

static void nested_box(std::vector<P3> &pts, std::vector<Poly> &polys, double c, double h, bool flip)
{
    std::size_t b = pts.size();
    for (P3 p : {P3(c - h, c - h, c - h), P3(c + h, c - h, c - h), P3(c + h, c + h, c - h), P3(c - h, c + h, c - h), P3(c - h, c - h, c + h), P3(c + h, c - h, c + h), P3(c + h, c + h, c + h), P3(c - h, c + h, c + h)}) pts.push_back(p);
    std::vector<Poly> local = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    for (Poly poly : local) {
        if (flip) std::swap(poly[1], poly[2]);
        for (auto &j : poly) j += b;
        polys.push_back(poly);
    }
}

static void nested_sphere(std::vector<P3> &pts, std::vector<Poly> &polys, double c, double r, bool flip)
{
    std::size_t b = pts.size();
    int nu = 6 + lcg() % 8, nv = 3 + lcg() % 5;
    double a = rnd() * 6, bb = rnd() * 6, cc = rnd() * 6;
    P3 o(c, c, c);
    pts.push_back(rot(P3(0, 0, r), a, bb, cc, o));
    for (int j = 1; j < nv; ++j)
        for (int i = 0; i < nu; ++i) {
            double th = M_PI * j / nv, ph = 2 * M_PI * i / nu;
            pts.push_back(rot(P3(r * std::sin(th) * std::cos(ph), r * std::sin(th) * std::sin(ph), r * std::cos(th)), a, bb, cc, o));
        }
    pts.push_back(rot(P3(0, 0, -r), a, bb, cc, o));
    std::size_t s = pts.size() - 1 - b;
    std::vector<Poly> local;
    for (int i = 0; i < nu; ++i) local.push_back({0, std::size_t(1 + i), std::size_t(1 + (i + 1) % nu)});
    for (int j = 0; j + 2 < nv; ++j)
        for (int i = 0; i < nu; ++i) {
            std::size_t p = 1 + j * nu + i, q = 1 + j * nu + (i + 1) % nu, rr = p + nu, d = q + nu;
            local.push_back({p, rr, d});
            local.push_back({p, d, q});
        }
    for (int i = 0; i < nu; ++i) local.push_back({s, std::size_t(1 + (nv - 2) * nu + (i + 1) % nu), std::size_t(1 + (nv - 2) * nu + i)});
    for (Poly poly : local) {
        if (flip) std::swap(poly[1], poly[2]);
        for (auto &j : poly) j += b;
        polys.push_back(poly);
    }
}

static void dump(const Mesh &tm)
{
    std::printf(" mesh %zu %zu", (std::size_t) tm.number_of_vertices(), (std::size_t) tm.number_of_halfedges());
    for (std::size_t i = 0; i < tm.number_of_halfedges(); ++i) {
        HD h(i);
        std::printf(" %u %u %u %u", uint32_t(tm.next(h)), uint32_t(tm.prev(h)), uint32_t(tm.target(h)), uint32_t(tm.face(h)));
    }
    for (std::size_t i = 0; i < tm.number_of_vertices(); ++i) std::printf(" %u", uint32_t(tm.halfedge(VD(i))));
}

int main()
{
    int emitted = 0;
    for (int rep = 0; rep < 300; ++rep) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int fam = rep % 4;
        if (fam == 0 || fam == 1) {
            // nested around one centre: sizes strictly decreasing, boxes or spheres
            int n = 1 + lcg() % 4;
            double c = 5.0, h = 4.0;
            for (int k = 0; k < n; ++k) {
                bool flip = lcg() % 2;
                if (fam == 0 || lcg() % 2) nested_box(pts, polys, c, h, flip);
                else nested_sphere(pts, polys, c, h * 0.95, flip);
                h *= 0.5 + 0.1 * (lcg() % 3);
            }
        } else if (fam == 2) {
            int ncc = 1 + lcg() % 4;
            for (int k = 0; k < ncc; ++k) add_component(int(lcg() % 3), pts, polys);
        } else {
            // two nests side by side
            for (int m = 0; m < 2; ++m) {
                double c = 3.0 + 7.0 * m, h = 2.5;
                int n = 1 + lcg() % 3;
                for (int k = 0; k < n; ++k) {
                    nested_box(pts, polys, c, h, lcg() % 2);
                    h *= 0.6;
                }
            }
        }
        Mesh tm;
        PMP::polygon_soup_to_polygon_mesh(pts, polys, tm);
        if (!CGAL::is_closed(tm)) continue;
        std::printf("case %d %zu", emitted, pts.size());
        for (const P3 &p : pts) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        std::printf(" %zu", polys.size());
        for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
        std::printf(" dbv %d", int(PMP::does_bound_a_volume(tm)));
        PMP::orient_to_bound_a_volume(tm);
        dump(tm);
        std::printf(" dbv %d", int(PMP::does_bound_a_volume(tm)));
        std::printf("\n");
        ++emitted;
    }
    std::fprintf(stderr, "%d cases\n", emitted);
    return 0;
}
