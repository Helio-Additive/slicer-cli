// Native vectors for crates/cgal-min/tests/triangulate_hole_default_native_parity.rs: CGAL 5.4's
// PMP::triangulate_hole(pmesh, h, out) with its default parameters, as MeshBoolean.cpp 347 and
// TextureToColor/Repair.hpp 97 call it: Triangulate_hole_polyline_DT over a Delaunay_triangulation_3
// of the hole's points, then the search over all triangles when that finds no valid patch; on every
// border cycle PMP::extract_boundary_cycles finds, in that order, as Repair.hpp 93-98 loops over
// them, on Surface_mesh<Epick::Point_3> built by PMP::polygon_soup_to_polygon_mesh: grids with holes
// (planar, folded or a height field), boxes and UV spheres with faces removed, and planar or warped
// rings, star-shaped holes whose border edges the Delaunay triangulation misses. Printed per case: the soup, then per hole the address ranks of the Delaunay
// triangulation's cell blocks (they decide the order of its finite edges, which a cell handle
// compares by address; found in a log of operator new: the cell container's first block is the
// 1152-byte allocation right after the vertex container's first, 768-byte, block in init_tds (or
// after it and the 16 bytes of the container's block list), block k is the next allocation of (16 + 16 k) * 72 bytes) and the faces appended to the output iterator,
// then the whole state of the mesh after all holes (as tests/data/triangulate_hole/gen.cpp prints it).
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
#include <algorithm>

#include <new>
#include <cstdlib>

static bool g_log = false;
static std::vector<std::pair<std::size_t, void *>> *g_alloc_log = nullptr;
void *operator new(std::size_t n) {
    void *p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    if (g_log && g_alloc_log) { g_log = false; g_alloc_log->push_back({n, p}); g_log = true; }
    return p;
}
void operator delete(void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;
namespace PMP = CGAL::Polygon_mesh_processing;

static uint64_t g_state = 0x5EED0DE1A7A1ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static long long ix(uint32_t i) { return i == uint32_t(-1) ? -1 : (long long) i; }
template <class T> static void shuffle(std::vector<T> &v) { for (std::size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[lcg() % i]); }

int main() {
    int printed = 0;
    for (int t = 0; t < 700 && printed < 400; ++t) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int kind = t % 7;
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
        } else if (kind >= 5) { // a star-shaped hole (its border edges miss the Delaunay triangulation) in a band, planar or warped
            int m = 6 + 2 * (lcg() % 10);
            double amp = kind == 6 ? 0.3 + 0.2 * (lcg() % 4) : 0.0;
            for (int i = 0; i < m; ++i) {
                double a = 6.283185307179586 * i / m;
                double rr = (i % 2) ? 0.5 + 0.125 * (lcg() % 3) : 2.0 + 0.25 * (lcg() % 3);
                pts.push_back(P3(rr * std::cos(a), rr * std::sin(a), amp * std::sin(2 * a + (i % 2))));
                pts.push_back(P3(3.5 * std::cos(a), 3.5 * std::sin(a), amp * std::cos(a)));
            }
            for (int i = 0; i < m; ++i) {
                std::size_t a = 2 * i, b = 2 * ((i + 1) % m), c = b + 1, d = a + 1;
                polys.push_back({a, d, c}); polys.push_back({a, c, b});
            }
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
            std::vector<std::pair<std::size_t, void *>> log;
            log.reserve(1 << 16);
            g_alloc_log = &log;
            g_log = true;
            PMP::triangulate_hole(m, h, std::back_inserter(patch));
            g_log = false;
            g_alloc_log = nullptr;
            std::vector<void *> blocks;
            for (std::size_t a = 2; a < log.size(); ++a)
                if (log[a].first == 1152 && (log[a - 1].first == 768 || (log[a - 1].first == 16 && log[a - 2].first == 768))) {
                    blocks.push_back(log[a].second);
                    for (std::size_t b = a + 1; b < log.size(); ++b)
                        if (log[b].first == 1152 * (blocks.size() + 1)) blocks.push_back(log[b].second);
                    break;
                }
            std::vector<void *> sorted = blocks;
            std::sort(sorted.begin(), sorted.end());
            std::printf(" %lld %zu", ix(uint32_t(h)), blocks.size());
            for (void *b : blocks) std::printf(" %d", int(std::lower_bound(sorted.begin(), sorted.end(), b) - sorted.begin()));
            std::printf(" %zu", patch.size());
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
