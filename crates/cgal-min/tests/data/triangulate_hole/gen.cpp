// Native vectors for crates/cgal-min/tests/triangulate_hole_native_parity.rs: CGAL 5.4's
// PMP::triangulate_hole(pmesh, h, out, PMP::parameters::use_delaunay_triangulation(false)) (the
// search over all triangles of the hole, which the default call falls back to) on every border
// cycle PMP::extract_boundary_cycles finds, in that order, as TextureToColor/Repair.hpp 93-98 loops
// over them, on Surface_mesh<Epick::Point_3> built by PMP::polygon_soup_to_polygon_mesh: grids with
// holes (planar, folded or a height field), boxes and UV spheres with faces removed, and planar or
// warped rings (holes with collinear points, existing edges across the hole, non-manifold boundary
// vertices). Printed per case: the soup, then per hole the faces appended to the output iterator,
// then the whole state of the mesh after all holes: per vertex index its removed flag, halfedge and
// point; per halfedge index its target, face, next and prev; per edge its removed flag; per face
// index its removed flag and halfedge.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/border.h>
#include <CGAL/Polygon_mesh_processing/triangulate_hole.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <map>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;
namespace PMP = CGAL::Polygon_mesh_processing;

static uint64_t g_state = 0x7E1A9B0E5EEDULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static long long ix(uint32_t i) { return i == uint32_t(-1) ? -1 : (long long) i; }
template <class T> static void shuffle(std::vector<T> &v) { for (std::size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[lcg() % i]); }

int main() {
    int printed = 0;
    for (int t = 0; t < 500 && printed < 360; ++t) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int kind = t % 5;
        if (kind <= 1) { // a grid with holes: planar, folded or a height field
            int nx = 3 + lcg() % 6, ny = 3 + lcg() % 6;
            int zk = lcg() % 3;
            for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) {
                double z = zk == 0 ? 0.0 : zk == 1 ? std::abs(i - nx / 2.0) : 0.3 * std::sin(1.3 * i) * std::cos(0.7 * j);
                pts.push_back(P3(i, j, z));
            }
            int nh = 1 + lcg() % 3;
            std::vector<bool> hole(nx * ny, false);
            for (int h = 0; h < nh; ++h) { // rectangular holes, some touching each other at a corner
                int w = 1 + lcg() % 3, hh = 1 + lcg() % 3, x0 = lcg() % nx, y0 = lcg() % ny;
                for (int j = y0; j < std::min(ny, y0 + hh); ++j) for (int i = x0; i < std::min(nx, x0 + w); ++i) hole[j * nx + i] = true;
            }
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                std::size_t a = j * (nx + 1) + i, b = a + 1, c = a + nx + 2, d = a + nx + 1;
                if (hole[j * nx + i]) { if (kind == 1 && (lcg() & 1)) polys.push_back({a, b, c}); continue; } // half a cell: a triangle stays
                if (lcg() & 1) { polys.push_back({a, b, c}); polys.push_back({a, c, d}); } else { polys.push_back({a, b, d}); polys.push_back({b, c, d}); }
            }
        } else if (kind == 2) { // a UV sphere with faces removed
            int nu = 5 + lcg() % 6, nv = 3 + lcg() % 4;
            double r = 1.0 + (lcg() % 5) * 0.25;
            pts.push_back(P3(0, 0, -r));
            for (int j = 1; j < nv; ++j) for (int i = 0; i < nu; ++i) {
                double th = 3.141592653589793 * j / nv, ph = 6.283185307179586 * i / nu;
                pts.push_back(P3(r * std::sin(th) * std::cos(ph), r * std::sin(th) * std::sin(ph), -r * std::cos(th)));
            }
            pts.push_back(P3(0, 0, r));
            auto V = [&](int j, int i) -> std::size_t { if (j == 0) return 0; if (j == nv) return pts.size() - 1; return 1 + (j - 1) * nu + ((i % nu) + nu) % nu; };
            std::vector<Poly> all;
            for (int i = 0; i < nu; ++i) all.push_back({V(0, 0), V(1, i + 1), V(1, i)});
            for (int j = 1; j < nv - 1; ++j) for (int i = 0; i < nu; ++i) { all.push_back({V(j, i), V(j, i + 1), V(j + 1, i + 1)}); all.push_back({V(j, i), V(j + 1, i + 1), V(j + 1, i)}); }
            for (int i = 0; i < nu; ++i) all.push_back({V(nv - 1, i), V(nv - 1, i + 1), V(nv, 0)});
            int nrm = 1 + lcg() % 4;
            std::vector<bool> rm(all.size(), false);
            for (int k = 0; k < nrm; ++k) { std::size_t f = lcg() % all.size(); rm[f] = true; if (lcg() & 1) rm[(f + 1) % all.size()] = true; }
            for (std::size_t f = 0; f < all.size(); ++f) if (!rm[f]) polys.push_back(all[f]);
        } else if (kind == 3) { // a box n x n x n with faces removed
            int n = 1 + lcg() % 3;
            std::map<std::tuple<int, int, int>, std::size_t> ids;
            auto id = [&](int x, int y, int z) { auto k = std::make_tuple(x, y, z); auto it = ids.find(k); if (it != ids.end()) return it->second; pts.push_back(P3(x, y, z)); ids[k] = pts.size() - 1; return pts.size() - 1; };
            std::vector<Poly> all;
            for (int side = 0; side < 6; ++side) {
                int ax = side / 2; bool hi = side & 1;
                for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) {
                    auto P = [&](int u, int v) { int c[3]; c[ax] = hi ? n : 0; if (!hi) std::swap(u, v); c[(ax + 1) % 3] = u; c[(ax + 2) % 3] = v; return id(c[0], c[1], c[2]); };
                    std::size_t a = P(i, j), b = P(i + 1, j), c = P(i + 1, j + 1), d = P(i, j + 1);
                    all.push_back({a, b, c}); all.push_back({a, c, d});
                }
            }
            int nrm = 1 + lcg() % 5;
            std::vector<bool> rm(all.size(), false);
            for (int k = 0; k < nrm; ++k) rm[lcg() % all.size()] = true;
            for (std::size_t f = 0; f < all.size(); ++f) if (!rm[f]) polys.push_back(all[f]);
        } else { // a ring: a polygonal hole of m points (some collinear) in a band of triangles, planar or warped
            int m = 4 + lcg() % 14;
            bool warp = lcg() & 1;
            for (int i = 0; i < m; ++i) {
                double a = 6.283185307179586 * i / m;
                double rr = (lcg() % 4 == 0) ? 1.0 : 1.0 + 0.25 * (lcg() % 3);
                double x = std::round(8 * rr * std::cos(a)) / 4, y = std::round(8 * rr * std::sin(a)) / 4;
                pts.push_back(P3(x, y, warp ? 0.2 * std::sin(3 * a) : 0.0));
                pts.push_back(P3(2 * x, 2 * y, warp ? 0.5 * std::cos(2 * a) : 0.0));
            }
            for (int i = 0; i < m; ++i) {
                std::size_t a = 2 * i, b = 2 * ((i + 1) % m), c = b + 1, d = a + 1;
                polys.push_back({a, d, c}); polys.push_back({a, c, b});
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
        if (polys.empty() || !PMP::is_polygon_soup_a_polygon_mesh(polys)) continue;
        Mesh m;
        PMP::polygon_soup_to_polygon_mesh(p2, polys, m);
        if (!CGAL::is_valid_polygon_mesh(m)) continue;
        std::vector<Mesh::Halfedge_index> border_cycles;
        PMP::extract_boundary_cycles(m, std::back_inserter(border_cycles));
        if (border_cycles.empty()) continue;
        std::printf("soup %zu", p2.size());
        for (const P3 &p : p2) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        std::printf(" %zu", polys.size());
        for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
        std::printf("\n");
        std::printf("holes %zu", border_cycles.size());
        for (Mesh::Halfedge_index h : border_cycles) {
            std::vector<Mesh::Face_index> patch;
            PMP::triangulate_hole(m, h, std::back_inserter(patch), PMP::parameters::use_delaunay_triangulation(false));
            std::printf(" %lld %zu", ix(uint32_t(h)), patch.size());
            for (auto f : patch) std::printf(" %lld", ix(uint32_t(f)));
        }
        std::printf("\n");
        std::printf("mesh %zu", (std::size_t) m.num_vertices());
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
