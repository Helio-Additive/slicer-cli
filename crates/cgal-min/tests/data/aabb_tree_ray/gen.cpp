// Native vectors for crates/cgal-min/tests/aabb_tree_ray_native_parity.rs: CGAL 5.4's
// AABB_tree<AABB_traits<Epick, AABB_face_graph_triangle_primitive<Surface_mesh<Epick::Point_3>>>>
// as CutSurface.cpp 2766-2769 and 2863-2901 use it: the tree over the faces of a mesh (insert,
// build) and number_of_intersected_primitives(Ray_3).
// Meshes: one, two and three triangles (the tree's small cases), boxes on whole coordinates,
// octahedra, wavy open grids, rotated UV spheres. Rays per mesh: between random points, through a
// vertex, from a vertex, through the middle of an edge, parallel to an axis through whole
// coordinates (the ray lies in the faces' planes and along the edges of a box), through a face's
// centroid, and far away from the mesh.
// Printed per mesh: "M nv nf", "V" with the three doubles' bits, "F" with three vertex indices,
// then "R" with the six doubles' bits of the ray's two points and the count.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/AABB_traits.h>
#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using P3 = K::Point_3;
using Mesh = CGAL::Surface_mesh<P3>;
using Primitive = CGAL::AABB_face_graph_triangle_primitive<Mesh>;
using Traits = CGAL::AABB_traits<K, Primitive>;
using Ray = K::Ray_3;
using Tree = CGAL::AABB_tree<Traits>;

static uint64_t g_state = 0xAABB7EE5ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.; }
static uint64_t db(double v) { uint64_t u; std::memcpy(&u, &v, 8); return u; }

struct Soup {
    std::vector<P3> v;
    std::vector<std::array<int, 3>> f;
};

static void box(Soup &s, double ox, double oy, double oz, double sx, double sy, double sz)
{
    int b = int(s.v.size());
    for (P3 p : {P3(ox, oy, oz), P3(ox + sx, oy, oz), P3(ox + sx, oy + sy, oz), P3(ox, oy + sy, oz), P3(ox, oy, oz + sz), P3(ox + sx, oy, oz + sz), P3(ox + sx, oy + sy, oz + sz), P3(ox, oy + sy, oz + sz)}) s.v.push_back(p);
    int f[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    for (auto &t : f) s.f.push_back({b + t[0], b + t[1], b + t[2]});
}

static Soup shape(int family)
{
    Soup s;
    if (family <= 2) {
        // one, two or three triangles
        for (int k = 0; k <= family; ++k) {
            int b = int(s.v.size());
            for (int i = 0; i < 3; ++i) s.v.push_back(P3(rnd() * 4 + k, rnd() * 4, rnd() * 4));
            s.f.push_back({b, b + 1, b + 2});
        }
    } else if (family == 3) {
        box(s, double(lcg() % 3), double(lcg() % 3), double(lcg() % 3), double(1 + lcg() % 3), double(1 + lcg() % 3), double(1 + lcg() % 3));
        if (lcg() % 2) box(s, 5 + double(lcg() % 2), double(lcg() % 3), double(lcg() % 3), 1, 2, 1);
    } else if (family == 4) {
        double cx = double(1 + lcg() % 3), cy = double(1 + lcg() % 3), cz = double(1 + lcg() % 3), r = double(1 + lcg() % 3);
        for (P3 p : {P3(cx + r, cy, cz), P3(cx - r, cy, cz), P3(cx, cy + r, cz), P3(cx, cy - r, cz), P3(cx, cy, cz + r), P3(cx, cy, cz - r)}) s.v.push_back(p);
        int f[8][3] = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
        for (auto &t : f) s.f.push_back({t[0], t[1], t[2]});
    } else if (family == 5) {
        int n = 2 + lcg() % 7;
        double ox = double(lcg() % 3), oy = double(lcg() % 3), oz = double(1 + lcg() % 2);
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i) s.v.push_back(P3(ox + i * 0.75, oy + j * 0.75, oz + 0.4 * std::sin(i * 1.1 + j) + 0.3 * rnd()));
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                int a = j * (n + 1) + i;
                s.f.push_back({a, a + 1, a + n + 2});
                s.f.push_back({a, a + n + 2, a + n + 1});
            }
    } else {
        int nu = 5 + lcg() % 12, nv = 3 + lcg() % 8;
        double r = 1 + rnd(), ox = 1.5 + rnd(), oy = 1.5 + rnd(), oz = 1.5 + rnd(), a = rnd() * 6;
        auto P = [&](double x, double y, double z) { return P3(ox + std::cos(a) * x - std::sin(a) * y, oy + std::sin(a) * x + std::cos(a) * y, oz + z); };
        s.v.push_back(P(0, 0, r));
        for (int j = 1; j < nv; ++j)
            for (int i = 0; i < nu; ++i) {
                double th = M_PI * j / nv, ph = 2 * M_PI * i / nu;
                s.v.push_back(P(r * std::sin(th) * std::cos(ph), r * std::sin(th) * std::sin(ph), r * std::cos(th)));
            }
        s.v.push_back(P(0, 0, -r));
        int last = int(s.v.size()) - 1;
        for (int i = 0; i < nu; ++i) s.f.push_back({0, 1 + i, 1 + (i + 1) % nu});
        for (int j = 0; j + 2 < nv; ++j)
            for (int i = 0; i < nu; ++i) {
                int a2 = 1 + j * nu + i, b = 1 + j * nu + (i + 1) % nu, c = a2 + nu, d = b + nu;
                s.f.push_back({a2, c, d});
                s.f.push_back({a2, d, b});
            }
        for (int i = 0; i < nu; ++i) s.f.push_back({last, 1 + (nv - 2) * nu + (i + 1) % nu, 1 + (nv - 2) * nu + i});
    }
    return s;
}

int main()
{
    int meshes = 0, rays = 0, hits = 0;
    for (int rep = 0; rep < 40; ++rep)
        for (int family = 0; family < 7; ++family) {
            Soup s = shape(family);
            Mesh m;
            std::vector<Mesh::Vertex_index> vi;
            for (const P3 &p : s.v) vi.push_back(m.add_vertex(p));
            bool ok = true;
            for (auto &t : s.f) ok = ok && m.add_face(vi[t[0]], vi[t[1]], vi[t[2]]) != Mesh::null_face();
            if (!ok) continue;
            std::printf("M %zu %zu\n", s.v.size(), s.f.size());
            for (const P3 &p : s.v) std::printf("V %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n", db(p.x()), db(p.y()), db(p.z()));
            for (auto &t : s.f) std::printf("F %d %d %d\n", t[0], t[1], t[2]);
            // CutSurface.cpp 2867-2869
            Tree tree;
            tree.insert(faces(m).first, faces(m).second, m);
            tree.build();
            ++meshes;
            auto any = [&]() { return P3(rnd() * 8 - 1, rnd() * 8 - 1, rnd() * 8 - 1); };
            auto vertex = [&]() { return s.v[lcg() % s.v.size()]; };
            for (int q = 0; q < 60; ++q) {
                P3 a = any(), b = any();
                switch (q % 10) {
                case 0: case 1: case 2: break;                                  // between random points
                case 3: b = vertex(); break;                                   // through a vertex
                case 4: a = vertex(); break;                                   // from a vertex
                case 5: {                                                      // through the middle of an edge
                    auto &t = s.f[lcg() % s.f.size()];
                    const P3 &u = s.v[t[0]], &w = s.v[t[1]];
                    b = P3((u.x() + w.x()) / 2, (u.y() + w.y()) / 2, (u.z() + w.z()) / 2);
                    break;
                }
                case 6: {                                                      // parallel to an axis, whole coordinates
                    double c[3] = {double(lcg() % 6), double(lcg() % 6), double(lcg() % 6)};
                    int axis = lcg() % 3;
                    a = P3(c[0], c[1], c[2]);
                    c[axis] += (lcg() % 2) ? 1. : -1.;
                    b = P3(c[0], c[1], c[2]);
                    c[axis] = -3.;
                    if (lcg() % 2) a = P3(c[0], c[1], c[2]);
                    break;
                }
                case 7: {                                                      // through a face's centroid
                    auto &t = s.f[lcg() % s.f.size()];
                    const P3 &u = s.v[t[0]], &w = s.v[t[1]], &x = s.v[t[2]];
                    b = P3((u.x() + w.x() + x.x()) / 3, (u.y() + w.y() + x.y()) / 3, (u.z() + w.z() + x.z()) / 3);
                    break;
                }
                case 8: a = P3(50 + rnd(), 50 + rnd(), 50 + rnd()); b = P3(60 + rnd(), 55 + rnd(), 70 + rnd()); break; // away
                default: {                                                     // from a vertex to another
                    a = vertex();
                    b = vertex();
                    break;
                }
                }
                if (a == b) continue;
                const size_t count = tree.number_of_intersected_primitives(Ray(a, b));
                std::printf("R %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %zu\n", db(a.x()), db(a.y()), db(a.z()), db(b.x()), db(b.y()), db(b.z()), count);
                ++rays;
                hits += count > 0;
            }
        }
    std::fprintf(stderr, "%d meshes, %d rays, %d with a hit\n", meshes, rays, hits);
    return 0;
}
