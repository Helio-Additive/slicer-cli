// Vectors for tests/sla_pad_blueprint_native_parity.rs (R1041): SLA/Pad.cpp 475-514 sla::pad_blueprint (both
// overloads; the engine's compiled functions) on transformed cubes, cylinders and spheres (and pairs of them):
// the mesh (M), the height and layer height (H), the blueprint (B: contour and holes of each ExPolygon).
// Run with one TBB worker, as the one-worker slicer_cli build the fixtures are compared with.
#include "libslic3r/SLA/Pad.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/ExPolygon.hpp"
#include <tbb/global_control.h>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static indexed_triangle_set rand_shape()
{
    indexed_triangle_set its;
    switch (xs() % 3) {
    case 0: its = its_make_cube(1. + rd() * 20., 1. + rd() * 20., 1. + rd() * 20.); break;
    case 1: its = its_make_cylinder(0.5 + rd() * 10., 1. + rd() * 20., (5. + rd() * 20.) * PI / 180.); break;
    default: its = its_make_sphere(0.5 + rd() * 10., (5. + rd() * 20.) * PI / 180.);
    }
    Transform3d t = Transform3d::Identity();
    t.pretranslate(Vec3d((rd() - 0.5) * 40., (rd() - 0.5) * 40., (rd() - 0.2) * 5.));
    t.rotate(Eigen::AngleAxisd(rd() * 6.283185307179586, Eigen::Vector3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized()));
    its_transform(its, t);
    return its;
}
int main()
{
    // One worker: slice_mesh_ex appends each layer's lines from a parallel face loop (TriangleMeshSlicer.cpp
    // slice_make_lines, guarded by mutexes), so with several TBB workers the line order, and with it where
    // make_loops starts a loop and which facet's copy of an edge point it keeps, changes from run to run.
    tbb::global_control one_worker(tbb::global_control::max_allowed_parallelism, 1);
    for (int c = 0; c < 60; ++c) {
        indexed_triangle_set mesh = rand_shape();
        if (c % 3 == 2) its_merge(mesh, rand_shape());
        float h = float(0.5 + rd() * 10.), layerh = float(0.05 + rd() * 0.5);
        std::printf("M %zu %zu\n", mesh.vertices.size(), mesh.indices.size());
        for (auto &v : mesh.vertices) { std::printf("V"); pf(v.x()); pf(v.y()); pf(v.z()); std::printf("\n"); }
        for (auto &f : mesh.indices) std::printf("F %d %d %d\n", f(0), f(1), f(2));
        std::printf("H"); pf(h); pf(layerh); std::printf("\n");
        ExPolygons out;
        sla::pad_blueprint(mesh, out, h, layerh);
        std::printf("B %zu\n", out.size());
        for (const ExPolygon &e : out) {
            std::printf("E %zu", e.holes.size() + 1);
            for (const Polygon *p = &e.contour; p; ) {
                std::printf(" %zu", p->size());
                for (const Point &q : p->points) std::printf(" %lld %lld", (long long)q.x(), (long long)q.y());
                break;
            }
            for (const Polygon &p : e.holes) {
                std::printf(" %zu", p.size());
                for (const Point &q : p.points) std::printf(" %lld %lld", (long long)q.x(), (long long)q.y());
            }
            std::printf("\n");
        }
    }
    return 0;
}
