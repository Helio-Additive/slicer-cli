// Vectors for tests/sla_rotfinder_find_native_parity.rs (R1052): SLA/Rotfinder.cpp (the pin's translation unit
// compiled here with the engine's flags):
//   M  `find_best_misalignment_rotation(mo, params)` (327-353: RotfinderBoilerplate<1000>, opt::AlgBruteForce to_max
//      over [-PI, PI]^2 on get_misalginment_score; no NLopt entry)
//   Z  `find_min_z_height_rotation(mo, params)` (432-474: the 3D hull's faces turned down, find_min_score)
// The status callback counts its calls: `nstatus` / `sum` for a progress value, `nstop` for -1 (the stop question);
// it answers "stop" once `nstatus >= stop_after` (stop_after -1: never). Z uses -1 or 0 only (its loop is parallel).
// Build: slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o (the round's build.sh recipe). Run: gen | grep '^[MZ] ' | gzip -9n > vectors.txt.gz
// Lines (floats %08x, doubles %016llx):
//   M|Z <accuracy> <stop_after> <offset xyz> <rotation xyz> <scale xyz> <mirror xyz> <nv nf, vertices, faces>
//       = <rot x y> <nstatus> <nstop> [M only: <sum>]
#include "libslic3r/SLA/Rotfinder.cpp"
#include "libslic3r/Model.hpp"
#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x3C6EF372FE94F82BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(xs() >> 11) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
using namespace Slic3r;
using namespace Slic3r::sla;
static indexed_triangle_set shape(int k)
{
    switch (k) {
    case 0: return its_make_cube(1.0 + 40.0 * rd(), 1.0 + 40.0 * rd(), 1.0 + 40.0 * rd());
    case 1: return its_make_prism(float(1.0 + 30.0 * rd()), float(1.0 + 30.0 * rd()), float(1.0 + 30.0 * rd()));
    case 2: return its_make_cylinder(1.0 + 20.0 * rd(), 1.0 + 30.0 * rd(), 2.0 * PI / double(5 + xs() % 12));
    case 3: return its_make_cone(1.0 + 20.0 * rd(), 1.0 + 30.0 * rd(), 2.0 * PI / double(5 + xs() % 12));
    case 4: return its_make_pyramid(float(1.0 + 30.0 * rd()), float(1.0 + 30.0 * rd()));
    default: return its_make_sphere(1.0 + 20.0 * rd(), 2.0 * PI / double(6 + xs() % 6));
    }
}
static void turn(indexed_triangle_set &its)
{
    double a = 2.0 * PI * rd(), b = 2.0 * PI * rd(), c = 2.0 * PI * rd();
    Eigen::Matrix3f m = (Eigen::AngleAxisd(a, Vec3d::UnitZ()) * Eigen::AngleAxisd(b, Vec3d::UnitY()) * Eigen::AngleAxisd(c, Vec3d::UnitX())).toRotationMatrix().cast<float>();
    Vec3f o(float(200.0 * rd() - 100.0), float(200.0 * rd() - 100.0), float(50.0 * rd()));
    for (Vec3f &v : its.vertices) v = m * v + o;
}
static void one(char kind, int c)
{
    indexed_triangle_set its = shape(int(xs() % 6));
    if (xs() % 3) turn(its);
    static const float accs[] = {1.f, 0.3f, 0.05f, 0.0101f, 0.5f, 0.12f};
    float acc = kind == 'M' ? accs[c % 6] : accs[xs() % 6];
    long stop_after = -1;
    if (kind == 'M' && c % 5 == 4) stop_after = long(xs() % 40);
    if (kind == 'Z' && c % 7 == 6) stop_after = 0;
    Vec3d offset(100.0 * rd(), 100.0 * rd(), 10.0 * rd()), rotation(2.0 * PI * rd(), 2.0 * PI * rd(), 2.0 * PI * rd());
    Vec3d scale(1., 1., 1.), mirror(1., 1., 1.);
    if (xs() % 2) scale = Vec3d(0.5 + 1.5 * rd(), 0.5 + 1.5 * rd(), 0.5 + 1.5 * rd());
    if (xs() % 4 == 0) mirror(int(xs() % 3)) = -1.;
    Model model;
    ModelObject *o = model.add_object();
    o->add_volume(TriangleMesh(its));
    ModelInstance *i = o->add_instance();
    i->set_offset(offset);
    i->set_rotation(rotation);
    i->set_scaling_factor(scale);
    i->set_mirror(mirror);
    std::atomic<long> nstatus{0}, nstop{0}, sum{0};
    RotOptimizeParams params;
    params.accuracy(acc).statucb([&](int v) {
        if (v == -1) { ++nstop; return !(stop_after >= 0 && nstatus.load() >= stop_after); }
        ++nstatus; sum += v;
        return true;
    });
    Vec2d r = kind == 'M' ? find_best_misalignment_rotation(*o, params) : find_min_z_height_rotation(*o, params);
    std::printf("%c", kind); pf(acc); std::printf(" %ld", stop_after);
    for (int a = 0; a < 3; ++a) pd(offset(a));
    for (int a = 0; a < 3; ++a) pd(rotation(a));
    for (int a = 0; a < 3; ++a) pd(scale(a));
    for (int a = 0; a < 3; ++a) pd(mirror(a));
    std::printf(" %zu %zu", its.vertices.size(), its.indices.size());
    for (const Vec3f &v : its.vertices) { pf(v.x()); pf(v.y()); pf(v.z()); }
    for (const auto &f : its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
    std::printf(" ="); pd(r.x()); pd(r.y());
    std::printf(" %ld %ld", nstatus.load(), nstop.load());
    if (kind == 'M') std::printf(" %ld", sum.load());
    std::printf("\n");
}
int main()
{
    for (int c = 0; c < 60; ++c) one('M', c);
    for (int c = 0; c < 240; ++c) one('Z', c);
    return 0;
}
