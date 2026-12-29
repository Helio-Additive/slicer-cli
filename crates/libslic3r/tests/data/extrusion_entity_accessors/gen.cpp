// Vectors for tests/extrusion_entity_accessors_native_parity.rs: the accessors of ExtrusionPath, ExtrusionMultiPath
// and ExtrusionLoop (ExtrusionEntity.hpp / ExtrusionEntity.cpp at the pin) on deterministic paths.
//
// Built with the engine's compile and link line (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o):
//   sh target/parity-tools/build.sh <abs path of this file> <abs path of the output binary>
// and run as `<binary> > vectors.txt`.
//
// Lines (doubles as 16 hex digits of their bits, floats as 8):
//   P <role> <mm3> <width> <height> <n> <x y>*  then on the same line `|` and
//     <size> <empty> <is_closed> <min_mm3_per_mm> <collect_polylines count> `|` <reversed points n x y ...> `|`
//     17 x get_overhang_degree() after set_overhang_degree(k), k = -3..13 `|` 17 x get_curve_degree() after
//     set_curve_degree(k) `|` 9 x can_merge(variant v) (v: 0 copy, 1 curve_degree + 1, 2 mm3 * 2, 3 width + 0.5,
//     4 height + 0.5, 5 other set_reverse(), 6 other role + 1 mod 22, 7 other no extrusion, 8 smooth_speed 5) `|`
//     <role> <can_reverse> <is_force_no_extrusion>, then after set_reverse(), set_force_no_extrusion(true) and
//     set_extrusion_role(role + 5 mod 22) the same three, then is_force_no_extrusion after set_force_no_extrusion(false)
//   M <count> (<role> <mm3> <width> <height> <n> <x y>*)* `|` <size> <empty> <role> <collect count>
//     (<n> <x y>*)* <is_loop> <can_reverse> <can_reverse after set_reverse>
//   L <loop_role> <count> (path)* `|` <role> <loop_role> <loop_role after set_loop_role(elrSkirt)> <collect count>
//     (<n> <x y>*)* <is_loop> <can_reverse>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polyline.hpp"
#include "libslic3r/ExtrusionEntity.hpp"

using namespace Slic3r;

static uint64_t g_state = 0x2545F4914F6CDD1Dull;
static uint32_t lcg()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}
static void pd(double v) { uint64_t b; std::memcpy(&b, &v, 8); std::printf(" %016llx", (unsigned long long)b); }
static void pf(float v) { uint32_t b; std::memcpy(&b, &v, 4); std::printf(" %08x", (unsigned)b); }
static void ppts(const Points &pts)
{
    std::printf(" %d", (int)pts.size());
    for (const Point &p : pts) std::printf(" %lld %lld", (long long)p.x(), (long long)p.y());
}
static Points rpts(Point start, int n, bool closed)
{
    Points pts;
    if (n == 0) return pts;
    pts.push_back(start);
    for (int i = 1; i < n; ++i)
        pts.emplace_back(pts.back().x() + coord_t(lcg() % 200001) - 100000, pts.back().y() + coord_t(lcg() % 200001) - 100000);
    if (closed && n > 1) pts.back() = pts.front();
    return pts;
}
static ExtrusionPath rpath(Point start, int n, bool closed)
{
    ExtrusionRole role = ExtrusionRole(lcg() % 22);
    double mm3 = double(lcg() % 100000) / 7919.0;
    float width = float(lcg() % 1000) / 997.f;
    float height = float(lcg() % 1000) / 991.f;
    ExtrusionPath p(0., 0, role, mm3, width, height);
    p.polyline.points = rpts(start, n, closed);
    return p;
}
static void ppath(const ExtrusionPath &p)
{
    std::printf(" %d", (int)p.role()); pd(p.mm3_per_mm); pf(p.width); pf(p.height); ppts(p.polyline.points);
}
static void ppolylines(const Polylines &pls)
{
    std::printf(" %d", (int)pls.size());
    for (const Polyline &pl : pls) ppts(pl.points);
}
static ExtrusionPaths rchain(int count)
{
    ExtrusionPaths paths;
    Point start(coord_t(lcg() % 2000000), coord_t(lcg() % 2000000));
    for (int i = 0; i < count; ++i) {
        ExtrusionPath p = rpath(start, 2 + int(lcg() % 5), false);
        start = p.polyline.points.back();
        paths.push_back(p);
    }
    return paths;
}

int main()
{
    for (int c = 0; c < 400; ++c) {
        int n = c < 20 ? c % 4 : 1 + int(lcg() % 9);
        bool closed = (lcg() % 3) == 0;
        ExtrusionPath p = rpath(Point(coord_t(lcg() % 2000000), coord_t(lcg() % 2000000)), n, closed);
        std::printf("P"); ppath(p); std::printf(" |");
        Polylines pls;
        p.collect_polylines(pls);
        std::printf(" %d %d %d", (int)p.size(), p.empty() ? 1 : 0, p.is_closed() ? 1 : 0); pd(p.min_mm3_per_mm());
        std::printf(" %d |", (int)pls.size());
        { ExtrusionPath r = p; r.reverse(); ppts(r.polyline.points); }
        std::printf(" |");
        for (int k = -3; k <= 13; ++k) { ExtrusionPath q = p; q.set_overhang_degree(k); std::printf(" %d", q.get_overhang_degree()); }
        std::printf(" |");
        for (int k = -3; k <= 13; ++k) { ExtrusionPath q = p; q.set_curve_degree(k); std::printf(" %d", q.get_curve_degree()); }
        std::printf(" |");
        for (int v = 0; v < 9; ++v) {
            ExtrusionPath o = p;
            switch (v) {
            case 1: o.curve_degree += 1; break;
            case 2: o.mm3_per_mm *= 2.; break;
            case 3: o.width += 0.5f; break;
            case 4: o.height += 0.5f; break;
            case 5: o.set_reverse(); break;
            case 6: o.set_extrusion_role(ExtrusionRole((int(p.role()) + 1) % 22)); break;
            case 7: o.set_force_no_extrusion(true); break;
            case 8: o.smooth_speed = 5.; break;
            default: break;
            }
            ExtrusionPath self = p;
            std::printf(" %d", self.can_merge(o) ? 1 : 0);
        }
        std::printf(" |");
        {
            ExtrusionPath q = p;
            std::printf(" %d %d %d", (int)q.role(), q.can_reverse() ? 1 : 0, q.is_force_no_extrusion() ? 1 : 0);
            q.set_reverse();
            q.set_force_no_extrusion(true);
            q.set_extrusion_role(ExtrusionRole((int(p.role()) + 5) % 22));
            std::printf(" %d %d %d", (int)q.role(), q.can_reverse() ? 1 : 0, q.is_force_no_extrusion() ? 1 : 0);
            q.set_force_no_extrusion(false);
            std::printf(" %d", q.is_force_no_extrusion() ? 1 : 0);
        }
        std::printf("\n");
    }
    for (int c = 0; c < 200; ++c) {
        ExtrusionMultiPath m(rchain(c < 5 ? c : 1 + int(lcg() % 5)));
        std::printf("M %d", (int)m.paths.size());
        for (const ExtrusionPath &p : m.paths) ppath(p);
        Polylines pls;
        m.collect_polylines(pls);
        std::printf(" | %d %d %d", (int)m.size(), m.empty() ? 1 : 0, (int)m.role());
        ppolylines(pls);
        std::printf(" %d %d", m.is_loop() ? 1 : 0, m.can_reverse() ? 1 : 0);
        m.set_reverse();
        std::printf(" %d\n", m.can_reverse() ? 1 : 0);
    }
    const ExtrusionLoopRole loop_roles[5] = { elrDefault, elrContourInternalPerimeter, elrSkirt, elrPerimeterHole, elrSecondPerimeter };
    for (int c = 0; c < 200; ++c) {
        ExtrusionPaths paths = rchain(1 + int(lcg() % 4));
        // close the loop: the last path ends where the first starts
        paths.back().polyline.points.push_back(paths.front().polyline.points.front());
        ExtrusionLoopRole lr = loop_roles[lcg() % 5];
        ExtrusionLoop l(paths, lr);
        std::printf("L %d %d", (int)lr, (int)l.paths.size());
        for (const ExtrusionPath &p : l.paths) ppath(p);
        Polylines pls;
        l.collect_polylines(pls);
        std::printf(" | %d %d", (int)l.role(), (int)l.loop_role());
        { ExtrusionLoop k = l; k.set_loop_role(elrSkirt); std::printf(" %d", (int)k.loop_role()); }
        ppolylines(pls);
        std::printf(" %d %d\n", l.is_loop() ? 1 : 0, l.can_reverse() ? 1 : 0);
    }
    return 0;
}
