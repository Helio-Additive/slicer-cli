// Vectors for tests/sla_rotfinder_find_native_parity.rs (R1052, R1053): SLA/Rotfinder.cpp (the pin's translation unit
// compiled here with the engine's flags):
//   M  `find_best_misalignment_rotation(mo, params)` (327-353: RotfinderBoilerplate<1000>, opt::AlgBruteForce to_max
//      over [-PI, PI]^2 on get_misalginment_score; no NLopt entry)
//   Z  `find_min_z_height_rotation(mo, params)` (432-474: the 3D hull's faces turned down, find_min_score)
// The status callback counts its calls: `nstatus` / `sum` for a progress value, `nstop` for -1 (the stop question);
// it answers "stop" once `nstatus >= stop_after` (stop_after -1: never). Z uses -1 or 0 only (its loop is parallel).
// Build: slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with this
// file in place of main.cpp.o (the round's build.sh recipe). Run: gen | grep '^[MZLFSUNB]' | gzip -9n > vectors.txt.gz
// Lines (floats %08x, doubles %016llx):
//   M|Z <accuracy> <stop_after> <offset xyz> <rotation xyz> <scale xyz> <mirror xyz> <nv nf, vertices, faces>
//       = <rot x y> <nstatus> <nstop> [M only: <sum>]
#include "libslic3r/SLA/Rotfinder.cpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"
#include <limits>
#include <vector>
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
// ---- R1053 rows -------------------------------------------------------------------------------------------------
//   L  `find_least_supports_rotation(mo, params)` (355-413) with a print configuration in the params (pk) and the
//      object's own configuration (ok); `= E` when the pin throws (a key SLAPrintObjectConfig has no member for).
//      pk: 0 none, 1 support_object_elevation, 2 pad_around_object, 3 elevation 0 and an FFF key (ignored),
//      4 elevation and pad_around_object false. ok: 0 empty, 1 elevation, 2 pad_around_object, 3 an FFF key
//      (throws), 4 layer_height (a member). Line: the M fields, then <pk> <elevation> <pad> <ok> <elevation> <pad>
//      = <is_on_floor> <rot x y> <nstatus> <nstop> <sum> (sum is compared off the floor only: on the floor the
//      objective runs in a parallel loop and `++status` is not atomic in the pin).
//   F  `is_on_floor(cfg)` (196-203): <elevation> <pad> = <0|1>
//   S  the scores of a mesh under `to_transform3f(rot)`: <threads> <rot x y> <nv nf, vertices, faces>
//      = get_misalginment_score, get_supportedness_score(mesh, tr), find_ground_level(mesh, tr, threads),
//        get_supportedness_onfloor_score, bounding_box_with_tr (defined, min, max), then for the first faces
//        get_transformed_triangle (9 floats), Facestats (normal, area) and get_supportedness_score(fc)
//   U  `sum_score<int_fast64_t>(accessfn, n, threads)`: <n> <threads> <seed> = <sum>
//   N  `find_min_score<2>(fn, from, to, stopfn)` over inputs {i, i / 2 - 3} with a table of scores:
//      <stop> <k> <scores> = <ret x y> <calls of fn> <calls of stopfn>
//   B1 / B2 / B3  `opt::Optimizer<opt::AlgBruteForce>` in 1, 2 and 3 dimensions on the objective
//      sum |x[d] - c[d]|: <to_min> <gridsz> <max_iterations> <abs_score_diff> <rel_score_diff> <stop_after>
//      <bounds min max ...> <c ...> = <calls of fn> <score> <optimum ...> (no optimum when fn was never called:
//      opt::Result has no initializer)
static void least(int c)
{
    indexed_triangle_set its = shape(int(xs() % 6));
    if (xs() % 3) turn(its);
    static const float accs[] = {1.f, 0.3f, 0.05f, 0.0101f, 0.5f, 0.12f};
    float acc = accs[c % 6];
    static const double elevs[] = {0., 5., 9.9e-5, 1e-4, 1e-3, 90., 2e-5};
    int pk = c % 5, ok = (c / 5) % 5;
    double pelev = elevs[xs() % 7], oelev = elevs[xs() % 7];
    int ppad = int(xs() % 2), opad = int(xs() % 2);
    if (pk == 3) pelev = 0.;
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
    DynamicPrintConfig pc;
    if (pk == 1 || pk == 3 || pk == 4) pc.set_key_value("support_object_elevation", new ConfigOptionFloat(pelev));
    if (pk == 2) pc.set_key_value("pad_around_object", new ConfigOptionBool(ppad != 0));
    if (pk == 4) pc.set_key_value("pad_around_object", new ConfigOptionBool(false));
    if (pk == 3) pc.set_key_value("wall_loops", new ConfigOptionInt(3));
    if (ok == 1) o->config.set_key_value("support_object_elevation", new ConfigOptionFloat(oelev));
    if (ok == 2) o->config.set_key_value("pad_around_object", new ConfigOptionBool(opad != 0));
    if (ok == 3) o->config.set_key_value("wall_loops", new ConfigOptionInt(2));
    if (ok == 4) o->config.set_key_value("layer_height", new ConfigOptionFloat(0.05));
    // the branch the pin will take, to choose a stop answer that is deterministic there
    int onfloor = -1;
    try {
        SLAPrintObjectConfig pocfg;
        if (pk) pocfg.apply(pc, true);
        pocfg.apply(o->config.get());
        onfloor = is_on_floor(pocfg) ? 1 : 0;
    } catch (const std::exception &) {}
    long stop_after = -1;
    if (c % 4 == 3) stop_after = onfloor == 1 ? 0 : long(xs() % 40);
    std::atomic<long> nstatus{0}, nstop{0}, sum{0};
    RotOptimizeParams params;
    params.accuracy(acc).statucb([&](int v) {
        if (v == -1) { ++nstop; return !(stop_after >= 0 && nstatus.load() >= stop_after); }
        ++nstatus; sum += v;
        return true;
    });
    if (pk) params.print_config(&pc);
    bool threw = false;
    Vec2d r(0., 0.);
    try { r = find_least_supports_rotation(*o, params); } catch (const std::exception &) { threw = true; }
    std::printf("L"); pf(acc); std::printf(" %ld", stop_after);
    for (int a = 0; a < 3; ++a) pd(offset(a));
    for (int a = 0; a < 3; ++a) pd(rotation(a));
    for (int a = 0; a < 3; ++a) pd(scale(a));
    for (int a = 0; a < 3; ++a) pd(mirror(a));
    std::printf(" %zu %zu", its.vertices.size(), its.indices.size());
    for (const Vec3f &v : its.vertices) { pf(v.x()); pf(v.y()); pf(v.z()); }
    for (const auto &f : its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
    std::printf(" %d", pk); pd(pelev); std::printf(" %d %d", ppad, ok); pd(oelev); std::printf(" %d", opad);
    if (threw) { std::printf(" = E\n"); return; }
    std::printf(" = %d", onfloor); pd(r.x()); pd(r.y());
    std::printf(" %ld %ld %ld\n", nstatus.load(), nstop.load(), sum.load());
}
static void floor_row(int c)
{
    static const double elevs[] = {0., 5., 9.9e-5, 1e-4, 1e-3, 90., 2e-5, -1., 1.0000000000000002e-4, 9.999999999999999e-5};
    SLAPrintObjectConfig cfg;
    double e = elevs[c % 10];
    int pad = (c / 10) % 2;
    cfg.support_object_elevation.value = e;
    cfg.pad_around_object.value = pad != 0;
    std::printf("F"); pd(e); std::printf(" %d = %d\n", pad, is_on_floor(cfg) ? 1 : 0);
}
static void scores(int c)
{
    indexed_triangle_set its;
    if (c % 23 != 22) { its = shape(int(xs() % 6)); if (xs() % 3) turn(its); }
    TriangleMesh mesh(its);
    XYRotation rot = {2.0 * PI * rd() - PI, 2.0 * PI * rd() - PI};
    if (c % 9 == 0) rot = {0., 0.};
    if (c % 9 == 1) rot[0] = 0.;
    size_t threads = 1 + size_t(xs() % 16);
    Transform3f tr = to_transform3f(rot);
    std::printf("S %zu", threads); pd(rot[0]); pd(rot[1]);
    std::printf(" %zu %zu", mesh.its.vertices.size(), mesh.its.indices.size());
    for (const Vec3f &v : mesh.its.vertices) { pf(v.x()); pf(v.y()); pf(v.z()); }
    for (const auto &f : mesh.its.indices) std::printf(" %d %d %d", f(0), f(1), f(2));
    std::printf(" =");
    pd(get_misalginment_score(mesh, tr));
    pd(get_supportedness_score(mesh, tr));
    pf(find_ground_level(mesh, tr, threads));
    pf(get_supportedness_onfloor_score(mesh, tr));
    BoundingBoxf3 bb = bounding_box_with_tr(mesh.its, tr);
    std::printf(" %d", bb.defined ? 1 : 0);
    for (int a = 0; a < 3; ++a) pd(bb.min(a));
    for (int a = 0; a < 3; ++a) pd(bb.max(a));
    size_t nf = std::min<size_t>(mesh.its.indices.size(), 6);
    for (size_t fi = 0; fi < nf; ++fi) {
        std::array<Vec3f, 3> tri = get_transformed_triangle(mesh, tr, fi);
        for (const Vec3f &v : tri) { pf(v.x()); pf(v.y()); pf(v.z()); }
        Facestats fc{tri};
        pf(fc.normal.x()); pf(fc.normal.y()); pf(fc.normal.z()); pd(fc.area);
        pd(get_supportedness_score(fc));
    }
    std::printf("\n");
}
static void sums(int c)
{
    size_t n = c % 7 == 0 ? size_t(xs() % 12) : size_t(xs() % 3000);
    size_t threads = 1 + size_t(xs() % 16);
    uint64_t seed = xs();
    auto accessfn = [seed](size_t i) { return int_fast64_t((seed ^ (uint64_t(i) * 0x9E3779B97F4A7C15ULL)) >> 34) - (int_fast64_t(1) << 28); };
    int_fast64_t s = sum_score<int_fast64_t>(accessfn, n, threads);
    std::printf("U %zu %zu %016" PRIx64 " = %lld\n", n, threads, seed, (long long) s);
}
static void mins(int c)
{
    size_t k = c % 11 == 0 ? 0 : 1 + size_t(xs() % 40);
    int stop = c % 6 == 5 ? 1 : 0;
    std::vector<double> pool;
    for (int j = 0; j < 5; ++j) pool.push_back(200.0 * rd() - 100.0);
    std::vector<double> table(k);
    for (double &t : table) {
        uint64_t w = xs() % 20;
        t = w == 0 ? std::nan("") : w == 1 ? std::numeric_limits<double>::max() : w == 2 ? -std::numeric_limits<double>::infinity()
            : w < 12 ? pool[xs() % 5] : 200.0 * rd() - 100.0;
    }
    std::vector<XYRotation> inputs(k);
    for (size_t j = 0; j < k; ++j) inputs[j] = {double(j), double(j) / 2. - 3.};
    std::atomic<long> ncalls{0}, nstop{0};
    XYRotation r = find_min_score<2>([&](const XYRotation &rot) { ++ncalls; return table[size_t(rot[0])]; },
                                     inputs.begin(), inputs.end(), [&] { ++nstop; return stop != 0; });
    std::printf("N %d %zu", stop, k);
    for (double t : table) pd(t);
    std::printf(" ="); pd(r[0]); pd(r[1]);
    std::printf(" %ld %ld\n", ncalls.load(), nstop.load());
}
template<size_t N> static void brute(int c)
{
    bool to_min = xs() & 1;
    size_t gridsz = 2 + size_t(xs() % (N == 3 ? 5 : N == 2 ? 11 : 30));
    static const double iters[] = {0., 0., 1., 7., 30., 1e6, 2.9};
    double max_iter = iters[xs() % 7];
    double absd = c % 5 == 1 ? 0.5 * rd() : std::nan("");
    double reld = c % 5 == 2 ? 0.05 * rd() : std::nan("");
    long stop_after = c % 4 == 3 ? long(xs() % 30) : -1;
    opt::Bounds<N> bounds;
    std::array<double, N> ctr;
    std::array<double, 2 * N> bb;
    for (size_t d = 0; d < N; ++d) {
        double lo = 20.0 * rd() - 10.0, hi = lo + 0.01 + 20.0 * rd();
        if (c % 13 == 12 && d == 0) hi = lo;   // an empty interval: step 0
        bounds[d] = opt::Bound(lo, hi);
        bb[2 * d] = lo; bb[2 * d + 1] = hi;
        ctr[d] = lo + (hi - lo) * rd();
    }
    long ncalls = 0;
    opt::StopCriteria stc;
    stc.max_iterations(max_iter).stop_condition([&] { return stop_after >= 0 && ncalls >= stop_after; });
    if (c % 5 == 1) stc.abs_score_diff(absd);
    if (c % 5 == 2) stc.rel_score_diff(reld);
    opt::Optimizer<opt::AlgBruteForce> solver(stc, gridsz);
    if (to_min) solver.to_min(); else solver.to_max();
    std::array<double, N> init = {};
    auto result = solver.optimize([&](const std::array<double, N> &x) {
        ++ncalls;
        double s = 0.;
        for (size_t d = 0; d < N; ++d) s += std::abs(x[d] - ctr[d]);
        return s;
    }, init, bounds);
    std::printf("B%zu %d %zu", N, to_min ? 1 : 0, gridsz); pd(max_iter); pd(absd); pd(reld); std::printf(" %ld", stop_after);
    for (double v : bb) pd(v);
    for (double v : ctr) pd(v);
    std::printf(" = %ld", ncalls); pd(result.score);
    if (ncalls > 0) for (double v : result.optimum) pd(v);
    std::printf("\n");
}
int main()
{
    for (int c = 0; c < 60; ++c) one('M', c);
    for (int c = 0; c < 240; ++c) one('Z', c);
    for (int c = 0; c < 150; ++c) least(c);
    for (int c = 0; c < 40; ++c) floor_row(c);
    for (int c = 0; c < 400; ++c) scores(c);
    for (int c = 0; c < 60; ++c) sums(c);
    for (int c = 0; c < 200; ++c) mins(c);
    for (int c = 0; c < 200; ++c) brute<1>(c);
    for (int c = 0; c < 300; ++c) brute<2>(c);
    for (int c = 0; c < 200; ++c) brute<3>(c);
    return 0;
}
