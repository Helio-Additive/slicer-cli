// Vectors for crates/libslic3r-rs/tests/convex_hull_3d_native_parity.rs (R1051): TriangleMesh.cpp 560-566
// `TriangleMesh::convex_hull_3d()` and TriangleMesh.hpp 358 `its_convex_hull(const indexed_triangle_set &)` of the
// pin, linked as slicer_cli links it (qhull 2020.2, libqhullcpp + libqhullstatic_r, "Qt").
// Build: slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o (the round's build.sh recipe). Run: gen | grep '^C ' | gzip -9n > vectors.txt.gz
// Meshes: boxes, prisms, cylinders, cones, pyramids, spheres (each also turned by a random rotation and moved),
// two shapes merged into one mesh (a hull over two parts), random triangle soups, flat meshes and single triangles
// (qhull's error exit: an empty hull mesh), a mesh without vertices.
// Lines not starting with "C " are the pin's log (Boost.Log writes "Unable to create convex hull" to stdout): left out.
// Line: C <kind> <its of the mesh> = <stats of the hull mesh> | <its of the hull mesh> | <its of its_convex_hull(its)>
// <its> is the numbers of vertices and faces, every vertex (three floats as 8 hexadecimal digits), every face;
// <stats> is number_of_facets, max, min, size, volume, number_of_parts, open_edges, non_manifold_edges,
// non_manifold_vertices, has_reversed_faces and the five repaired_errors counters.
#include "libslic3r/TriangleMesh.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(xs() >> 11) / double(1ull << 53); }
static std::string hF(float v) { uint32_t u; std::memcpy(&u, &v, 4); char b[16]; std::snprintf(b, sizeof(b), "%08x", u); return b; }
static std::string N(long long v) { return std::to_string(v); }
static std::string V3f(const Vec3f &v) { return hF(v.x()) + " " + hF(v.y()) + " " + hF(v.z()); }
static std::string ITS(const indexed_triangle_set &its)
{
    std::string s = N(its.vertices.size()) + " " + N(its.indices.size());
    for (const Vec3f &v : its.vertices) s += " " + V3f(v);
    for (const Vec3i &f : its.indices) s += " " + N(f.x()) + " " + N(f.y()) + " " + N(f.z());
    return s;
}
static std::string ST(const TriangleMeshStats &s)
{
    return N(s.number_of_facets) + " " + V3f(s.max) + " " + V3f(s.min) + " " + V3f(s.size) + " " + hF(s.volume) + " " + N(s.number_of_parts) + " " +
           N(s.open_edges) + " " + N(s.non_manifold_edges) + " " + N(s.non_manifold_vertices) + " " + N(s.has_reversed_faces ? 1 : 0) + " " +
           N(s.repaired_errors.edges_fixed) + " " + N(s.repaired_errors.degenerate_facets) + " " + N(s.repaired_errors.facets_removed) + " " +
           N(s.repaired_errors.facets_reversed) + " " + N(s.repaired_errors.backwards_edges);
}
static indexed_triangle_set shape(int k)
{
    switch (k) {
    case 0: return its_make_cube(1.0 + 40.0 * rd(), 1.0 + 40.0 * rd(), 1.0 + 40.0 * rd());
    case 1: return its_make_prism(float(1.0 + 30.0 * rd()), float(1.0 + 30.0 * rd()), float(1.0 + 30.0 * rd()));
    case 2: return its_make_cylinder(1.0 + 20.0 * rd(), 1.0 + 30.0 * rd(), 2.0 * PI / double(5 + xs() % 40));
    case 3: return its_make_cone(1.0 + 20.0 * rd(), 1.0 + 30.0 * rd(), 2.0 * PI / double(5 + xs() % 40));
    case 4: return its_make_pyramid(float(1.0 + 30.0 * rd()), float(1.0 + 30.0 * rd()));
    default: return its_make_sphere(1.0 + 20.0 * rd(), 2.0 * PI / double(6 + xs() % 18));
    }
}
// a random rotation and a shift, applied in float as a mesh on the plate is
static void turn(indexed_triangle_set &its)
{
    double a = 2.0 * PI * rd(), b = 2.0 * PI * rd(), c = 2.0 * PI * rd();
    Eigen::Matrix3f m = (Eigen::AngleAxisd(a, Vec3d::UnitZ()) * Eigen::AngleAxisd(b, Vec3d::UnitY()) * Eigen::AngleAxisd(c, Vec3d::UnitX())).toRotationMatrix().cast<float>();
    Vec3f o(float(200.0 * rd() - 100.0), float(200.0 * rd() - 100.0), float(50.0 * rd()));
    for (Vec3f &v : its.vertices) v = m * v + o;
}
static void emit(int kind, const indexed_triangle_set &src)
{
    TriangleMesh mesh(src);
    TriangleMesh hull = mesh.convex_hull_3d();
    indexed_triangle_set h2 = its_convex_hull(src);
    std::fflush(stdout);
    std::printf("C %d %s = %s | %s | %s\n", kind, ITS(src).c_str(), ST(hull.stats()).c_str(), ITS(hull.its).c_str(), ITS(h2).c_str());
}
int main()
{
    for (int c = 0; c < 600; ++c) {
        int kind = int(xs() % 8);
        indexed_triangle_set its;
        switch (kind) {
        case 0: its = shape(int(xs() % 6)); break; // a shape as made (axis aligned: coplanar and collinear vertices)
        case 1: its = shape(int(xs() % 6)); turn(its); break; // turned and moved
        case 2: { // two shapes in one mesh
            its = shape(int(xs() % 6));
            indexed_triangle_set b = shape(int(xs() % 6));
            Vec3f o(float(60.0 * rd() - 30.0), float(60.0 * rd() - 30.0), float(30.0 * rd() - 15.0));
            if (xs() % 2) for (Vec3f &v : b.vertices) v += o;
            its_merge(its, b);
            if (xs() % 2) turn(its);
            break; }
        case 3: { // a triangle soup
            int n = 4 + int(xs() % 120), f = 1 + int(xs() % 60);
            float s = float(1.0 + 99.0 * rd());
            for (int i = 0; i < n; ++i) its.vertices.emplace_back(s * Vec3f(float(rd()), float(rd()), float(rd())));
            for (int i = 0; i < f; ++i) its.indices.emplace_back(int(xs() % n), int(xs() % n), int(xs() % n));
            break; }
        case 4: { // a flat mesh: qhull's error exit
            int n = 3 + int(xs() % 30);
            float z = float(10.0 * rd());
            for (int i = 0; i < n; ++i) its.vertices.emplace_back(float(50.0 * rd()), float(50.0 * rd()), z);
            for (int i = 0; i + 2 < n; ++i) its.indices.emplace_back(0, i + 1, i + 2);
            break; }
        case 5: { // a single triangle, or nothing
            if (xs() % 3) {
                for (int i = 0; i < 3; ++i) its.vertices.emplace_back(float(50.0 * rd()), float(50.0 * rd()), float(50.0 * rd()));
                its.indices.emplace_back(0, 1, 2);
            }
            break; }
        case 6: { // a shape on an integer lattice: a box with whole sizes, shifted by whole numbers
            its = its_make_cube(double(1 + xs() % 20), double(1 + xs() % 20), double(1 + xs() % 20));
            Vec3f o(float(int(xs() % 41) - 20), float(int(xs() % 41) - 20), float(int(xs() % 11)));
            for (Vec3f &v : its.vertices) v += o;
            if (xs() % 2) { indexed_triangle_set b = its_make_cube(double(1 + xs() % 20), double(1 + xs() % 20), double(1 + xs() % 20)); its_merge(its, b); }
            break; }
        default: { // a shape with a few vertices pushed slightly off (near-coplanar facets)
            its = shape(int(xs() % 6));
            for (Vec3f &v : its.vertices) if (xs() % 4 == 0) v += Vec3f(float((rd() - 0.5) * 1e-4), float((rd() - 0.5) * 1e-4), float((rd() - 0.5) * 1e-4));
            break; }
        }
        emit(kind, its);
    }
    return 0;
}
