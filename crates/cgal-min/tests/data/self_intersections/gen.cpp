// Native vectors for crates/cgal-min/tests/self_intersections_native_parity.rs: CGAL 5.4's
// PMP::does_self_intersect(tmesh) on a Surface_mesh<Epick::Point_3> built by
// PMP::polygon_soup_to_polygon_mesh, as MeshBoolean.cpp and TextureToColor/ColorUtils.cpp call it:
// height-field grids (flat, bumpy, folded back over themselves by one moved vertex), closed boxes,
// two grids crossing, fans with a wing folded through its neighbour (the shared-edge and
// shared-vertex tests), small soups of separate random triangles, triangles touching in one point
// or along an edge, coordinates one ulp apart, and degenerate (collinear) faces; then 16 larger
// crumpled grids (above Box_intersection_d's cutoff of 2000) with crossing grids and folds. Each line
// also holds PMP::self_intersections(tmesh, out)'s pairs in the order CGAL writes them.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;

static uint64_t g_state = 0x5E1F1A7E2024ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
template <class T> static void shuffle(std::vector<T> &v) { for (std::size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[lcg() % i]); }

static void grid(std::vector<P3> &pts, std::vector<Poly> &polys, int nx, int ny, double ox, double oy, double oz, int mode, bool vertical) {
    std::size_t b = pts.size();
    for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) {
        double z = oz;
        if (mode == 1) z += 0.3 * std::sin(i * 1.3) * std::cos(j * 0.7);
        if (mode == 2) z += 0.25 * rnd();
        if (vertical) pts.emplace_back(ox + i, oy + z, oz + j); else pts.emplace_back(ox + i, oy + j, z);
    }
    for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
        std::size_t a = b + j * (nx + 1) + i;
        if (lcg() & 1) { polys.push_back({a, a + 1, a + nx + 2}); polys.push_back({a, a + nx + 2, a + nx + 1}); }
        else { polys.push_back({a, a + 1, a + nx + 1}); polys.push_back({a + 1, a + nx + 2, a + nx + 1}); }
    }
}

// one line: the soup, does_self_intersect, and PMP::self_intersections' pairs (face indices) in order
static void print_case(const std::vector<P3> &p2, const std::vector<Poly> &polys, const Mesh &m) {
    bool si = CGAL::Polygon_mesh_processing::does_self_intersect(m);
    std::vector<std::pair<Mesh::Face_index, Mesh::Face_index>> pairs;
    CGAL::Polygon_mesh_processing::self_intersections(m, std::back_inserter(pairs));
    std::printf("soup %zu", p2.size());
    for (const P3 &p : p2) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
    std::printf(" %zu", polys.size());
    for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
    std::printf(" si %d pairs %zu", int(si), pairs.size());
    for (auto &pr : pairs) std::printf(" %u %u", (unsigned) pr.first.idx(), (unsigned) pr.second.idx());
    std::printf("\n");
}

int main() {
    int emitted = 0;
    for (int t = 0; emitted < 400 && t < 2000; ++t) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int kind = t % 8;
        if (kind == 0) { // a height field, flat / bumpy / random
            grid(pts, polys, 1 + lcg() % 6, 1 + lcg() % 6, 0, 0, 0, lcg() % 3, false);
        } else if (kind == 1) { // a height field with one inner vertex moved (folds over or not)
            int nx = 2 + lcg() % 5, ny = 2 + lcg() % 5;
            grid(pts, polys, nx, ny, 0, 0, 0, lcg() % 2, false);
            std::size_t v = (1 + lcg() % (ny - 1)) * (nx + 1) + 1 + lcg() % (nx - 1);
            double dx = (int(lcg() % 5) - 2) * 0.75, dy = (int(lcg() % 5) - 2) * 0.75, dz = (lcg() % 3 == 0) ? 0.0 : (int(lcg() % 3) - 1) * 0.5;
            pts[v] = P3(pts[v].x() + dx, pts[v].y() + dy, pts[v].z() + dz);
        } else if (kind == 2) { // a closed box (octahedron or cube)
            if (lcg() & 1) {
                double s = 1 + rnd();
                pts = {P3(s, 0, 0), P3(-s, 0, 0), P3(0, s, 0), P3(0, -s, 0), P3(0, 0, s), P3(0, 0, -s)};
                polys = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
                if (lcg() % 3 == 0) pts[4] = P3(0, 0, -s * rnd()); // pushed through: intersects
            } else {
                pts = {P3(0, 0, 0), P3(1, 0, 0), P3(1, 1, 0), P3(0, 1, 0), P3(0, 0, 1), P3(1, 0, 1), P3(1, 1, 1), P3(0, 1, 1)};
                polys = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
                if (lcg() % 3 == 0) pts[6] = P3(0.5 * rnd(), 0.5 * rnd(), lcg() % 2 ? -0.5 : 0.5); // dented in
            }
        } else if (kind == 3) { // two grids crossing, touching, or apart
            int n = 1 + lcg() % 4;
            grid(pts, polys, n, n, 0, 0, 0, 0, false);
            int c = lcg() % 4;
            double off = c == 0 ? 0.5 : c == 1 ? 0.0 : c == 2 ? -std::nextafter(0.0, 1.0) * 0 - 1e-300 : -0.5;
            grid(pts, polys, n, n, 0.25, off, -0.5 * n, 0, true);
        } else if (kind == 4) { // a fan around a vertex with one wing folded
            int k = 3 + lcg() % 5;
            pts.emplace_back(0, 0, 0);
            for (int i = 0; i < k; ++i) { double a = 6.283185307179586 * i / k; pts.emplace_back(std::cos(a), std::sin(a), 0); }
            for (int i = 0; i < k - (lcg() % 2); ++i) polys.push_back({0, std::size_t(1 + i), std::size_t(1 + (i + 1) % k)});
            std::size_t w = 1 + lcg() % k;
            int m = lcg() % 4;
            if (m == 0) pts[w] = P3(-pts[w].x() * 0.5, -pts[w].y() * 0.5, 0); // folded flat over the other side
            else if (m == 1) pts[w] = P3(pts[w].x(), pts[w].y(), 0.5);
            else if (m == 2) pts[w] = P3(-pts[w].x(), -pts[w].y(), 0.0); // through the centre
        } else if (kind == 5) { // separate random triangles in a small box
            int n = 2 + lcg() % 5;
            for (int i = 0; i < n; ++i) {
                std::size_t b = pts.size();
                for (int j = 0; j < 3; ++j) pts.emplace_back(int(lcg() % 5), int(lcg() % 5), int(lcg() % 3));
                if (CGAL::collinear(pts[b], pts[b + 1], pts[b + 2])) pts[b + 2] = P3(pts[b + 2].x() + 0.5, pts[b + 2].y(), pts[b + 2].z() + 1);
                polys.push_back({b, b + 1, b + 2});
            }
        } else if (kind == 6) { // two triangles touching in a point / along an edge / one ulp apart
            pts = {P3(0, 0, 0), P3(2, 0, 0), P3(0, 2, 0)};
            polys = {{0, 1, 2}};
            int m = lcg() % 6;
            double e = lcg() % 2 ? 0.0 : (lcg() % 2 ? std::nextafter(0.0, 1.0) : -std::nextafter(0.0, 1.0));
            double u = lcg() % 2 ? 1.0 : std::nextafter(1.0, 2.0);
            if (m == 0) { pts.emplace_back(0.5, 0.5, e); pts.emplace_back(0.5, 0.5, 1); pts.emplace_back(1, 0.5, 1); } // a vertex on the face
            else if (m == 1) { pts.emplace_back(1, 0, e); pts.emplace_back(1, -1, 1); pts.emplace_back(1, 1, 1); } // an edge through the face's edge
            else if (m == 2) { pts.emplace_back(u, u, 0); pts.emplace_back(2, 2, 0); pts.emplace_back(2, u, 0); } // coplanar, touching the hypotenuse
            else if (m == 3) { pts.emplace_back(0.5, 0.25, e); pts.emplace_back(1.5, 0.25, e); pts.emplace_back(0.5, 1.25, 0); } // coplanar overlap
            else if (m == 4) { pts.emplace_back(-1, 0.5, e); pts.emplace_back(3, 0.5, e); pts.emplace_back(1, 0.5, 2); } // vertical through
            else { pts.emplace_back(2, 0, 0); pts.emplace_back(3, 1, 0); pts.emplace_back(2, 1, u - 1); } // shares a point by value only
        } else { // a degenerate face in a grid
            int nx = 1 + lcg() % 4, ny = 1 + lcg() % 4;
            grid(pts, polys, nx, ny, 0, 0, 0, 0, false);
            if (lcg() % 3) { std::size_t b = pts.size(); pts.emplace_back(10, 0, 0); pts.emplace_back(11, 0, 0); pts.emplace_back(12, 0, lcg() % 2 ? 0.0 : std::nextafter(0.0, 1.0)); polys.push_back({b, b + 1, b + 2}); }
        }
        std::vector<std::size_t> perm(pts.size());
        for (std::size_t i = 0; i < perm.size(); ++i) perm[i] = i;
        shuffle(perm);
        std::vector<P3> p2(pts.size());
        for (std::size_t i = 0; i < perm.size(); ++i) p2[perm[i]] = pts[i];
        for (auto &poly : polys) for (auto &j : poly) j = perm[j];
        shuffle(polys);
        if (!CGAL::Polygon_mesh_processing::is_polygon_soup_a_polygon_mesh(polys)) continue;
        Mesh m;
        CGAL::Polygon_mesh_processing::polygon_soup_to_polygon_mesh(p2, polys, m);
        print_case(p2, polys, m);
        ++emitted;
    }
    // larger meshes (above the cutoff of 2000 boxes: the segment tree splits): crumpled grids with
    // a crossing grid through them and folded vertices
    for (int t = 0; t < 16; ++t) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int nx = 30 + lcg() % 20, ny = 30 + lcg() % 15;
        grid(pts, polys, nx, ny, 0, 0, 0, 1 + lcg() % 2, false);
        int crossings = t % 4;
        for (int c = 0; c < crossings; ++c) {
            int n = 3 + lcg() % 8;
            grid(pts, polys, n, n, double(lcg() % nx), double(lcg() % ny), -0.5 * n, 0, true);
        }
        int folds = lcg() % 6;
        for (int f = 0; f < folds; ++f) {
            std::size_t v = (1 + lcg() % (ny - 1)) * (nx + 1) + 1 + lcg() % (nx - 1);
            pts[v] = P3(pts[v].x() + (int(lcg() % 5) - 2) * 0.75, pts[v].y() + (int(lcg() % 5) - 2) * 0.75, pts[v].z() + (int(lcg() % 3) - 1) * 0.5);
        }
        Mesh m;
        CGAL::Polygon_mesh_processing::polygon_soup_to_polygon_mesh(pts, polys, m);
        print_case(pts, polys, m);
    }
    return 0;
}
