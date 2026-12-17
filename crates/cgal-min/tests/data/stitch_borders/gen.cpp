// Native vectors for crates/cgal-min/tests/stitch_borders_native_parity.rs: CGAL 5.4's
// PMP::stitch_borders(pmesh) on a Surface_mesh<Epick::Point_3> built by
// PMP::polygon_soup_to_polygon_mesh (as TextureToColor/Repair.hpp builds it before stitching), on
// soups whose patches carry their own copies of the points they share: grids cut into patches,
// boxes with one patch per side, grids with a slit (a boundary cycle that zips), fins (three
// patches on one edge), patches flipped or moved by one ulp (not stitchable), and grids whose
// patches touch at one vertex only; points and polygons shuffled. After stitching the whole state
// of the mesh is printed, removed elements included: per vertex index its removed flag, halfedge
// and point; per halfedge index its target, face, next and prev; per edge its removed flag; per
// face index its removed flag and halfedge.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/stitch_borders.h>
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

static uint64_t g_state = 0x5717C4B0DE125ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static long long ix(uint32_t i) { return i == uint32_t(-1) ? -1 : (long long) i; }
template <class T> static void shuffle(std::vector<T> &v) { for (std::size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[lcg() % i]); }

// A soup in which every patch has its own copy of each grid point it uses.
struct Soup {
    std::vector<P3> pts;
    std::vector<Poly> polys;
    std::map<std::pair<int, long long>, std::size_t> ids; // (patch, grid point) -> point id
    std::size_t id(int patch, long long key, const P3 &p) {
        auto it = ids.find({patch, key});
        if (it != ids.end()) return it->second;
        pts.push_back(p);
        ids[{patch, key}] = pts.size() - 1;
        return pts.size() - 1;
    }
};

static void quad(Soup &s, int patch, long long k0, long long k1, long long k2, long long k3, const P3 &p0, const P3 &p1, const P3 &p2, const P3 &p3, bool flip) {
    std::size_t a = s.id(patch, k0, p0), b = s.id(patch, k1, p1), c = s.id(patch, k2, p2), d = s.id(patch, k3, p3);
    if (flip) std::swap(b, d);
    int kind = lcg() % 3;
    if (kind == 0) s.polys.push_back({a, b, c, d});
    else if (kind == 1) { s.polys.push_back({a, b, c}); s.polys.push_back({a, c, d}); }
    else { s.polys.push_back({a, b, d}); s.polys.push_back({b, c, d}); }
}

int main() {
    for (int t = 0; t < 240; ++t) {
        Soup s;
        int kind = t % 6;
        if (kind == 0 || kind == 5) { // a grid cut into patches (kind 5: some patches flipped or moved)
            int nx = 2 + lcg() % 6, ny = 2 + lcg() % 6, cx = 1 + lcg() % nx, cy = 1 + lcg() % ny;
            int npatch_flip = kind == 5 ? int(lcg() % 4) : -1;
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                if (lcg() % 9 == 0) continue; // holes
                int patch = (i < cx ? 0 : 1) + (j < cy ? 0 : 2);
                if (lcg() % 7 == 0) patch = 4 + int(lcg() % 3); // stray patches
                double z = (kind == 5 && patch == npatch_flip) ? std::nextafter(0.0, 1.0) : 0.0;
                bool flip = kind == 5 && patch == (npatch_flip + 1) % 4;
                long long k = j * 100 + i;
                quad(s, patch, k, k + 1, k + 101, k + 100, P3(i, j, z), P3(i + 1, j, z), P3(i + 1, j + 1, z), P3(i, j + 1, z), flip);
            }
        } else if (kind == 1) { // a box, one patch per side (some sides missing)
            int n = 1 + lcg() % 3;
            for (int side = 0; side < 6; ++side) {
                if (lcg() % 8 == 0) continue;
                for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) {
                    auto P = [&](int a, int b) {
                        double u = a, v = b, w = (side & 1) ? n : 0;
                        int ax = side / 2;
                        double c[3];
                        c[ax] = w; c[(ax + 1) % 3] = u; c[(ax + 2) % 3] = v;
                        return P3(c[0], c[1], c[2]);
                    };
                    auto key = [&](int a, int b) { P3 p = P(a, b); return (long long) (p.x() * 10000 + p.y() * 100 + p.z()); };
                    bool flip = !(side & 1);
                    quad(s, side, key(i, j), key(i + 1, j), key(i + 1, j + 1), key(i, j + 1), P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1), flip);
                }
            }
        } else if (kind == 2) { // a grid with a slit from the bottom edge up to (sx, sy)
            int nx = 2 + lcg() % 6, ny = 2 + lcg() % 6, sx = 1 + lcg() % (nx - 1), sy = 1 + lcg() % ny;
            for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
                long long k = j * 100 + i;
                // the faces right of the slit use their own copies of the slit's points below its tip
                auto pid = [&](int a, int b, long long key) {
                    bool right = i >= sx;
                    int patch = (right && a == sx && b < sy) ? 1 : 0;
                    return s.id(patch, key, P3(a, b, 0));
                };
                std::size_t p0 = pid(i, j, k), p1 = pid(i + 1, j, k + 1), p2 = pid(i + 1, j + 1, k + 101), p3 = pid(i, j + 1, k + 100);
                if (lcg() & 1) s.polys.push_back({p0, p1, p2, p3}); else { s.polys.push_back({p0, p1, p2}); s.polys.push_back({p0, p2, p3}); }
            }
        } else if (kind == 3) { // fins: three patches on the edge x = 0
            int n = 1 + lcg() % 4, fins = 2 + lcg() % 3;
            for (int f = 0; f < fins; ++f) {
                double a = 6.283185307179586 * f / fins;
                for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) {
                    auto P = [&](int u, int v) { return P3(u * std::cos(a), u * std::sin(a), v); };
                    long long k = j * 100 + i;
                    long long k0 = i == 0 ? -1000 - j : k, k3 = i == 0 ? -1000 - j - 1 : k + 100;
                    quad(s, f, k0, k + 1, k + 101, k3, P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1), f % 2 == 1);
                }
            }
        } else { // patches touching at one vertex, and a closed grid strip (a cylinder) with a seam
            int n = 3 + lcg() % 6, h = 1 + lcg() % 3;
            for (int j = 0; j < h; ++j) for (int i = 0; i < n; ++i) {
                auto P = [&](int u, int v) { double a = 6.283185307179586 * (u % n) / n; return P3(std::cos(a), std::sin(a), v); };
                int patch = i == n - 1 ? 1 : 0;
                long long k = j * 100 + i, kn = j * 100 + (i + 1) % n;
                quad(s, patch, k, kn, kn + 100, k + 100, P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1), false);
            }
            if (lcg() & 1) { // a triangle touching the strip at one point
                std::size_t a = s.id(9, 1, P3(1, 0, 0)), b = s.id(9, 2, P3(2, 0, 0)), c = s.id(9, 3, P3(2, 1, 0));
                s.polys.push_back({a, b, c});
            }
        }
        // shuffle the points and the polygons
        std::vector<std::size_t> perm(s.pts.size());
        for (std::size_t i = 0; i < perm.size(); ++i) perm[i] = i;
        shuffle(perm);
        std::vector<P3> p2(s.pts.size());
        for (std::size_t i = 0; i < perm.size(); ++i) p2[perm[i]] = s.pts[i];
        for (auto &poly : s.polys) for (auto &j : poly) j = perm[j];
        shuffle(s.polys);
        if (!CGAL::Polygon_mesh_processing::is_polygon_soup_a_polygon_mesh(s.polys)) continue;
        std::printf("soup %zu", p2.size());
        for (const P3 &p : p2) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        std::printf(" %zu", s.polys.size());
        for (const auto &poly : s.polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }
        std::printf("\n");
        Mesh m;
        CGAL::Polygon_mesh_processing::polygon_soup_to_polygon_mesh(p2, s.polys, m);
        std::size_t n = CGAL::Polygon_mesh_processing::stitch_borders(m);
        std::printf("mesh %zu %zu", n, (std::size_t) m.num_vertices());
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
    }
    return 0;
}
