// Native vectors for crates/cgal-min/tests/remove_degenerate_faces_native_parity.rs: CGAL 5.4's
// PMP::remove_degenerate_faces(tmesh) (repair_degeneracies.h, with the remove_degenerate_edges it
// calls) on a Surface_mesh<Epick::Point_3> built by PMP::polygon_soup_to_polygon_mesh, as
// TextureToColor/Repair.hpp 100 and 178 call it (default named parameters). The meshes: triangulated
// grids (open, or the six sides of a box sharing their points, closed) whose vertices are moved onto
// other vertices (edges of length zero), onto the line of an opposite edge (caps and needles, three
// collinear points) or whose rows are squashed onto a line (strips of degenerate faces, with and
// without coincident points); small closed polyhedra (tetrahedron, octahedron, boxes) and grids with
// holes, some with polygons removed or a point merged into one two edges away, whose points are
// snapped onto each other, onto the middle of an edge or onto any point;
// a triangle starred at its centre with flaps whose border edge is made of length zero; some meshes
// have no degenerate face, some only degenerate faces.
// Points and polygons are shuffled. Printed per case: the soup, then the returned bool and the whole
// state of the mesh after the call, removed elements included: per vertex index its removed flag,
// halfedge and point; per halfedge index its target, face, next and prev; per edge its removed flag;
// per face index its removed flag and halfedge.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/repair_degeneracies.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <map>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;

static uint64_t g_state = 0x3E6E7A7EFACE5ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static long long ix(uint32_t i) { return i == uint32_t(-1) ? -1 : (long long) i; }
template <class T> static void shuffle(std::vector<T> &v) { for (std::size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[lcg() % i]); }

struct Grid {
    int nx, ny;
    std::vector<double> u, v; // grid coordinates of each point
    std::vector<int> diag;    // per cell: which diagonal
    std::vector<bool> hole;
    int id(int i, int j) const { return j * (nx + 1) + i; }
};

static Grid make_grid(int nx, int ny, bool holes) {
    Grid g;
    g.nx = nx; g.ny = ny;
    for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) { g.u.push_back(i); g.v.push_back(j); }
    for (int c = 0; c < nx * ny; ++c) { g.diag.push_back(lcg() & 1); g.hole.push_back(holes && lcg() % 11 == 0); }
    return g;
}

// Moves grid points to make degenerate faces.
static void degenerate(Grid &g, int kind) {
    int npts = (g.nx + 1) * (g.ny + 1);
    int nmoves = 1 + lcg() % 4;
    for (int m = 0; m < nmoves; ++m) {
        int i = lcg() % (g.nx + 1), j = lcg() % (g.ny + 1);
        int p = g.id(i, j);
        int what = kind == 9 ? int(lcg() % 4) : kind;
        if (what == 0) { // onto a neighbour: an edge of length zero
            int di = int(lcg() % 3) - 1, dj = int(lcg() % 3) - 1;
            int i2 = std::min(std::max(i + di, 0), g.nx), j2 = std::min(std::max(j + dj, 0), g.ny);
            int q = g.id(i2, j2);
            g.u[p] = g.u[q]; g.v[p] = g.v[q];
        } else if (what == 1) { // onto the middle of a grid line next to it: caps
            if (lcg() & 1) { if (j > 0) g.v[p] = g.v[g.id(i, j - 1)]; else if (j < g.ny) g.v[p] = g.v[g.id(i, j + 1)]; g.u[p] += 0.5; }
            else { if (i > 0) g.u[p] = g.u[g.id(i - 1, j)]; else if (i < g.nx) g.u[p] = g.u[g.id(i + 1, j)]; g.v[p] += 0.5; }
        } else if (what == 2) { // a row squashed onto the row below over a range of columns
            if (j == 0) j = 1;
            int i0 = lcg() % (g.nx + 1), i1 = std::min(g.nx, i0 + 1 + int(lcg() % 4));
            double shift = (lcg() % 3 == 0) ? 0.0 : 0.5;
            for (int a = i0; a <= i1; ++a) { int q = g.id(a, j); g.v[q] = g.v[g.id(a, j - 1)]; g.u[q] += shift; }
        } else { // two points moved together
            int q = lcg() % npts;
            g.u[p] = g.u[q]; g.v[p] = g.v[q];
        }
    }
}

static void emit_grid(const Grid &g, std::vector<P3> &pts, std::vector<Poly> &polys, const std::vector<std::size_t> &pid) {
    for (int j = 0; j < g.ny; ++j) for (int i = 0; i < g.nx; ++i) {
        int c = j * g.nx + i;
        if (g.hole[c]) continue;
        std::size_t a = pid[g.id(i, j)], b = pid[g.id(i + 1, j)], cc = pid[g.id(i + 1, j + 1)], d = pid[g.id(i, j + 1)];
        if (g.diag[c]) { polys.push_back({a, b, cc}); polys.push_back({a, cc, d}); }
        else { polys.push_back({a, b, d}); polys.push_back({b, cc, d}); }
    }
}

int main() {
    int printed = 0;
    for (int t = 0; t < 1400 && printed < 900; ++t) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int kind = t % 11;
        bool soup_moves = false;
        if (kind == 10) { // a triangle p q k starred at m with a flap x on p k (and maybe y on q k): p and q
            // made to coincide give a border edge of length zero whose link condition fails away from a
            // triangle hole (remove_a_border_edge)
            auto R = [&]() { return double(int(lcg() % 9) - 4) / 2; };
            P3 p(R(), R(), 0), m(R() + 5, R() + 5, R()), k(R(), R() + 9, R()), x(R() - 6, R() + 4, R() + 1), y(R() + 7, R() + 11, R() - 1);
            int which = lcg() % 3;
            P3 q = which == 0 ? p : (which == 1 ? P3(R() + 9, R(), 0) : P3((p.x() + k.x()) / 2, (p.y() + k.y()) / 2, (p.z() + k.z()) / 2));
            pts = {p, q, k, m, x};
            polys = {{0, 1, 3}, {1, 2, 3}, {2, 0, 3}, {4, 0, 2}};
            if (lcg() & 1) { pts.push_back(y); polys.push_back({2, 1, 5}); }
            if (lcg() % 3 == 0) { pts.push_back(P3(R(), R() - 6, R())); polys.push_back({1, 0, std::size_t(pts.size() - 1)}); }
            if (which != 0 && (lcg() & 1)) pts[0] = pts[1];
        } else if (kind == 7 || kind == 9) { // a small closed polyhedron: tetrahedron, octahedron, or a box of n = 1 to 3
            int which = kind == 9 ? 2 + int(lcg() % 3) : int(lcg() % 4);
            if (which == 0) {
                pts = {P3(0, 0, 0), P3(2, 0, 0), P3(0, 2, 0), P3(0, 0, 2)};
                polys = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
            } else if (which == 1) {
                pts = {P3(2, 0, 0), P3(-2, 0, 0), P3(0, 2, 0), P3(0, -2, 0), P3(0, 0, 2), P3(0, 0, -2)};
                polys = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
            } else {
                int n = which - 1;
                std::map<std::tuple<long, long, long>, std::size_t> ids;
                for (int side = 0; side < 6; ++side) {
                    Grid g = make_grid(n, n, false);
                    std::vector<std::size_t> pid;
                    int ax = side / 2;
                    bool hi = side & 1;
                    for (std::size_t k = 0; k < g.u.size(); ++k) {
                        double c[3];
                        c[ax] = hi ? 2 * n : 0;
                        double uu = 2 * g.u[k], vv = 2 * g.v[k];
                        if (!hi) std::swap(uu, vv);
                        c[(ax + 1) % 3] = uu; c[(ax + 2) % 3] = vv;
                        auto key = std::make_tuple(long(c[0]), long(c[1]), long(c[2]));
                        auto it = ids.find(key);
                        if (it != ids.end()) pid.push_back(it->second);
                        else { pts.push_back(P3(c[0], c[1], c[2])); pid.push_back(pts.size() - 1); ids[key] = pts.size() - 1; }
                    }
                    emit_grid(g, pts, polys, pid);
                }
            }
            soup_moves = true;
        } else if (kind == 8) { // an open grid with holes, moved at the soup level
            int nx = 2 + lcg() % 5, ny = 2 + lcg() % 5;
            Grid g = make_grid(nx, ny, true);
            std::vector<std::size_t> pid;
            for (std::size_t k = 0; k < g.u.size(); ++k) { pts.push_back(P3(2 * g.u[k], 2 * g.v[k], 0)); pid.push_back(k); }
            emit_grid(g, pts, polys, pid);
            soup_moves = true;
        }
        std::size_t merged_b = std::size_t(-1), merged_c = std::size_t(-1);
        if (soup_moves && lcg() % 3 != 0) {
            // topological changes first: polygons removed (holes, some of three edges), and a point
            // merged into a point two edges away (pinched, non-manifold or separating cycles)
            int nrm = lcg() % 3;
            for (int r = 0; r < nrm && polys.size() > 2; ++r) polys.erase(polys.begin() + lcg() % polys.size());
            if (lcg() & 1) {
                std::size_t a = polys[lcg() % polys.size()][lcg() % 3];
                std::vector<std::size_t> nb;
                for (const Poly &f : polys) for (auto x : f) if (x == a) for (auto y : f) if (y != a) nb.push_back(y);
                std::size_t c = nb[lcg() % nb.size()];
                std::vector<std::size_t> nb2;
                for (const Poly &f : polys) for (auto x : f) if (x == c) for (auto y : f) if (y != a && y != c && std::find(nb.begin(), nb.end(), y) == nb.end()) nb2.push_back(y);
                if (!nb2.empty()) {
                    std::size_t b = nb2[lcg() % nb2.size()];
                    std::vector<Poly> q;
                    for (Poly f : polys) {
                        for (auto &x : f) if (x == a) x = b;
                        if (f[0] != f[1] && f[1] != f[2] && f[0] != f[2]) q.push_back(f);
                    }
                    polys = q;
                    merged_b = b; merged_c = c;
                }
            }
        }
        if (soup_moves && !polys.empty()) {
            // snaps of points of one polygon onto each other, onto the middle of the opposite edge, or
            // onto any point
            if (merged_b != std::size_t(-1) && lcg() % 3 != 0) { // the merged point and the one between: an edge of length zero
                if (lcg() & 1) pts[merged_c] = pts[merged_b]; else pts[merged_b] = pts[merged_c];
            }
            int nmoves = lcg() % 3;
            for (int m = 0; m < nmoves && !polys.empty(); ++m) {
                const Poly &f = polys[lcg() % polys.size()];
                std::size_t a = f[lcg() % 3], b = f[lcg() % 3], c = f[lcg() % 3];
                int what = lcg() % 4;
                if (what <= 1 && a != b) pts[a] = pts[b];
                else if (what == 2 && a != b && b != c && a != c) pts[c] = P3((pts[a].x() + pts[b].x()) / 2, (pts[a].y() + pts[b].y()) / 2, (pts[a].z() + pts[b].z()) / 2);
                else pts[a] = pts[lcg() % pts.size()];
            }
        } else if (kind <= 3) { // an open grid, z a plane or a fold
            int nx = 2 + lcg() % 6, ny = 2 + lcg() % 6;
            Grid g = make_grid(nx, ny, kind == 3);
            int dk = kind == 0 ? int(lcg() % 3) : 9;
            if (lcg() % 9 != 0) degenerate(g, dk);
            std::vector<std::size_t> pid;
            int fold = lcg() % 3;
            for (std::size_t k = 0; k < g.u.size(); ++k) {
                double z = fold == 0 ? 0.0 : (fold == 1 ? std::abs(g.u[k] - 2) : g.v[k] * 0.5);
                pts.push_back(P3(g.u[k], g.v[k], z));
                pid.push_back(k);
            }
            emit_grid(g, pts, polys, pid);
        } else if (kind <= 5) { // a closed box: six grids sharing their border points
            int n = 2 + lcg() % 3;
            std::map<std::tuple<long, long, long>, std::size_t> ids;
            int deg_side = lcg() % 6;
            for (int side = 0; side < 6; ++side) {
                Grid g = make_grid(n, n, false);
                // only interior points of one side move, so the sides keep sharing their borders
                if (side == deg_side && lcg() % 7 != 0) {
                    Grid h = g;
                    degenerate(h, kind == 4 ? int(lcg() % 3) : 9);
                    for (int j = 1; j < n; ++j) for (int i = 1; i < n; ++i) { int p = g.id(i, j); g.u[p] = h.u[p]; g.v[p] = h.v[p]; }
                }
                std::vector<std::size_t> pid;
                int ax = side / 2;
                bool hi = side & 1;
                for (std::size_t k = 0; k < g.u.size(); ++k) {
                    double c[3];
                    c[ax] = hi ? n : 0;
                    double uu = g.u[k], vv = g.v[k];
                    if (!hi) std::swap(uu, vv); // orientation outwards
                    c[(ax + 1) % 3] = uu; c[(ax + 2) % 3] = vv;
                    auto key = std::make_tuple(long(c[0] * 4), long(c[1] * 4), long(c[2] * 4));
                    bool border = (g.u[k] == 0 || g.u[k] == n || g.v[k] == 0 || g.v[k] == n);
                    auto it = border ? ids.find(key) : ids.end();
                    if (it != ids.end()) pid.push_back(it->second);
                    else {
                        pts.push_back(P3(c[0], c[1], c[2]));
                        pid.push_back(pts.size() - 1);
                        if (border) ids[key] = pts.size() - 1;
                    }
                }
                emit_grid(g, pts, polys, pid);
            }
        } else if (kind == 6) { // a strip of collinear faces only, or a fan with a degenerate rim
            if (lcg() & 1) {
                int n = 2 + lcg() % 5;
                for (int i = 0; i <= n; ++i) { pts.push_back(P3(i, 0, 0)); pts.push_back(P3(i + 0.5, 0, 0)); }
                for (int i = 0; i < n; ++i) { polys.push_back({std::size_t(2 * i), std::size_t(2 * i + 2), std::size_t(2 * i + 1)}); polys.push_back({std::size_t(2 * i + 1), std::size_t(2 * i + 2), std::size_t(2 * i + 3)}); }
            } else {
                int n = 4 + lcg() % 5;
                pts.push_back(P3(0, 0, 0));
                for (int i = 0; i < n; ++i) {
                    double a = 6.283185307179586 * i / n;
                    pts.push_back(P3(std::round(4 * std::cos(a)), std::round(4 * std::sin(a)), 0));
                }
                for (int i = 0; i < n; ++i) polys.push_back({0, std::size_t(1 + i), std::size_t(1 + (i + 1) % n)});
            }
        }
        // shuffle the points and the polygons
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
        if (!CGAL::is_valid_polygon_mesh(m)) continue;
        std::printf("soup %zu", p2.size());
        for (const P3 &p : p2) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        std::printf(" %zu", polys.size());
        for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
        std::printf("\n");
        std::fflush(stdout);
        bool all = CGAL::Polygon_mesh_processing::remove_degenerate_faces(m);
        std::printf("mesh %d %zu", int(all), (std::size_t) m.num_vertices());
        for (std::size_t i = 0; i < m.num_vertices(); ++i) {
            Mesh::Vertex_index v(i);
            std::printf(" %d %lld %llx %llx %llx", int(m.is_removed(v)), ix(uint32_t(m.halfedge(v))), bits(m.point(v).x()), bits(m.point(v).y()), bits(m.point(v).z()));
        }
        std::printf(" %zu", (std::size_t) m.num_halfedges());
        for (std::size_t i = 0; i < m.num_halfedges(); ++i) {
            Mesh::Halfedge_index h(i);
            std::printf(" %lld %lld %lld %lld", ix(uint32_t(m.target(h))), ix(uint32_t(m.face(h))), ix(uint32_t(m.next(h))), ix(uint32_t(m.prev(h))));
        }
        std::printf(" %zu", (std::size_t) m.num_edges());
        for (std::size_t i = 0; i < m.num_edges(); ++i) std::printf(" %d", int(m.is_removed(Mesh::Edge_index(i))));
        std::printf(" %zu", (std::size_t) m.num_faces());
        for (std::size_t i = 0; i < m.num_faces(); ++i) {
            Mesh::Face_index f(i);
            std::printf(" %d %lld", int(m.is_removed(f)), ix(uint32_t(m.halfedge(f))));
        }
        std::printf("\n");
        std::fflush(stdout);
        ++printed;
    }
    return 0;
}
