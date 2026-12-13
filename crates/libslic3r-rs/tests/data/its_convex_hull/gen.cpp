// Vectors for crates/libslic3r-rs/tests/its_convex_hull_native_parity.rs (R1050): TriangleMesh.cpp 1737-1818
// `its_convex_hull(const std::vector<Vec3f> &pts)` of the pin, linked as slicer_cli links it (qhull 2020.2,
// libqhullcpp + libqhullstatic_r, "Qt").
// Build: slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o (the round's build.sh recipe). Run: gen [mesh.stl ...] | gzip -9n > vectors.txt.gz
// Point sets: random boxes, spheres, grids on box faces (coplanar and collinear points, merges), lattices,
// cylinders, near-coplanar perturbations, duplicates, flat / collinear / tiny sets (qhull errors: empty result),
// and the vertices of each mesh given on the command line (TriangleMesh::ReadSTLFile, every k-th vertex so that at
// most 20,000 are kept).
// Lines not starting with "H " are the pin's log. Line: H <kind> <n> <x y z as float bits %08x>... = <nv> <vertex bits>... <nf> <i j k>...
#include "libslic3r/TriangleMesh.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>
using namespace Slic3r;
static uint64_t g = 0x2545F4914F6CDD1DULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(xs() >> 11) / double(1ull << 53); }
static uint32_t fb(float v) { uint32_t u; std::memcpy(&u, &v, 4); return u; }
static void emit(int kind, const std::vector<Vec3f> &pts)
{
    // its_convex_hull logs "Unable to create convex hull" to stdout (Boost.Log) on a qhull error: compute first,
    // the test reads only the lines that start with "H "
    indexed_triangle_set its = its_convex_hull(pts);
    std::fflush(stdout);
    std::printf("H %d %zu", kind, pts.size());
    for (const Vec3f &p : pts) std::printf(" %08x %08x %08x", fb(p.x()), fb(p.y()), fb(p.z()));
    std::printf(" = %zu", its.vertices.size());
    for (const Vec3f &p : its.vertices) std::printf(" %08x %08x %08x", fb(p.x()), fb(p.y()), fb(p.z()));
    std::printf(" %zu", its.indices.size());
    for (const Vec3i &f : its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
    std::printf("\n");
}
int main(int argc, char **argv)
{
    for (int c = 0; c < 1700; ++c) {
        int kind = int(xs() % 11);
        std::vector<Vec3f> pts;
        float s = float(1.0 + 99.0 * rd());
        Vec3f o(float(200.0 * rd() - 100.0), float(200.0 * rd() - 100.0), float(50.0 * rd()));
        switch (kind) {
        case 0: { // random in a box
            int n = 4 + int(xs() % 300);
            for (int i = 0; i < n; ++i) pts.emplace_back(o + s * Vec3f(float(rd()), float(rd()), float(rd())));
            break; }
        case 1: { // on a sphere
            int n = 4 + int(xs() % 300);
            for (int i = 0; i < n; ++i) {
                double u = 2.0 * rd() - 1.0, t = 6.283185307179586 * rd(), r = std::sqrt(1.0 - u * u);
                pts.emplace_back(o + s * Vec3f(float(r * std::cos(t)), float(r * std::sin(t)), float(u)));
            }
            break; }
        case 2: { // grids on the faces of a box (coplanar, collinear), interior points
            int m = 2 + int(xs() % 6);
            Vec3f d(s, float(s * (0.2 + rd())), float(s * (0.2 + rd())));
            for (int f = 0; f < 6; ++f)
                for (int i = 0; i <= m; ++i)
                    for (int j = 0; j <= m; ++j) {
                        float a = float(i) / m, b = float(j) / m, e = float(f & 1);
                        Vec3f q = f < 2 ? Vec3f(e, a, b) : f < 4 ? Vec3f(a, e, b) : Vec3f(a, b, e);
                        pts.emplace_back(o + Vec3f(q.x() * d.x(), q.y() * d.y(), q.z() * d.z()));
                    }
            int k = int(xs() % 20);
            for (int i = 0; i < k; ++i) pts.emplace_back(o + Vec3f(float(rd()) * d.x(), float(rd()) * d.y(), float(rd()) * d.z()));
            break; }
        case 3: { // a lattice
            int m = 2 + int(xs() % 5);
            for (int i = 0; i <= m; ++i) for (int j = 0; j <= m; ++j) for (int k = 0; k <= m; ++k)
                pts.emplace_back(o + s * Vec3f(float(i) / m, float(j) / m, float(k) / m));
            break; }
        case 4: { // a cylinder: two polygons and points on the wall
            int m = 3 + int(xs() % 60);
            double h = s * (0.1 + rd());
            for (int i = 0; i < m; ++i) {
                double t = 6.283185307179586 * i / m;
                pts.emplace_back(o + Vec3f(float(s * std::cos(t)), float(s * std::sin(t)), 0.f));
                pts.emplace_back(o + Vec3f(float(s * std::cos(t)), float(s * std::sin(t)), float(h)));
            }
            int k = int(xs() % 30);
            for (int i = 0; i < k; ++i) {
                double t = 6.283185307179586 * rd();
                pts.emplace_back(o + Vec3f(float(s * std::cos(t)), float(s * std::sin(t)), float(h * rd())));
            }
            break; }
        case 5: { // tiny sets
            int n = 1 + int(xs() % 4);
            for (int i = 0; i < n; ++i) pts.emplace_back(o + s * Vec3f(float(rd()), float(rd()), float(rd())));
            break; }
        case 6: { // flat: one z
            int n = 3 + int(xs() % 50);
            for (int i = 0; i < n; ++i) pts.emplace_back(o + s * Vec3f(float(rd()), float(rd()), 0.f));
            break; }
        case 7: { // box corners and face points perturbed by a few ulps or 1e-6 of the size
            int m = 2 + int(xs() % 5);
            double eps = (xs() % 2) ? 1e-6 : 1e-9;
            for (int f = 0; f < 6; ++f)
                for (int i = 0; i <= m; ++i)
                    for (int j = 0; j <= m; ++j) {
                        float a = float(i) / m, b = float(j) / m, e = float(f & 1);
                        Vec3f q = f < 2 ? Vec3f(e, a, b) : f < 4 ? Vec3f(a, e, b) : Vec3f(a, b, e);
                        Vec3f p = o + s * q;
                        p += float(s * eps) * Vec3f(float(rd() - 0.5), float(rd() - 0.5), float(rd() - 0.5));
                        pts.emplace_back(p);
                    }
            break; }
        case 8: { // duplicates
            int n = 4 + int(xs() % 40);
            for (int i = 0; i < n; ++i) pts.emplace_back(o + s * Vec3f(float(rd()), float(rd()), float(rd())));
            int k = int(xs() % 40);
            for (int i = 0; i < k; ++i) pts.push_back(pts[xs() % pts.size()]);
            break; }
        case 9: { // collinear
            int n = 3 + int(xs() % 20);
            Vec3f d{float(rd()), float(rd()), float(rd())};
            for (int i = 0; i < n; ++i) pts.emplace_back(o + float(s * rd()) * d);
            break; }
        default: { // a prism of a random polygon with many points on its side faces
            int m = 3 + int(xs() % 12);
            double h = s * (0.05 + rd());
            std::vector<Vec3f> ring;
            for (int i = 0; i < m; ++i) {
                double t = 6.283185307179586 * (i + 0.3 * rd()) / m;
                ring.emplace_back(o + Vec3f(float(s * std::cos(t)), float(s * std::sin(t)), 0.f));
            }
            for (int i = 0; i < m; ++i) {
                Vec3f a = ring[i], b = ring[(i + 1) % m];
                for (int k = 0; k < 4; ++k) {
                    float t = float(k) / 4.f;
                    Vec3f p = a + t * (b - a);
                    pts.push_back(p);
                    pts.emplace_back(p.x(), p.y(), float(p.z() + h));
                    pts.emplace_back(p.x(), p.y(), float(p.z() + h * rd()));
                }
            }
            break; }
        }
        emit(kind, pts);
    }
    for (int a = 1; a < argc; ++a) {
        TriangleMesh mesh;
        if (!mesh.ReadSTLFile(argv[a])) { std::fprintf(stderr, "cannot read %s\n", argv[a]); return 1; }
        const std::vector<Vec3f> &v = mesh.its.vertices;
        size_t k = (v.size() + 19999) / 20000;
        std::vector<Vec3f> pts;
        for (size_t i = 0; i < v.size(); i += k) pts.push_back(v[i]);
        emit(100 + a, pts);
    }
    return 0;
}
