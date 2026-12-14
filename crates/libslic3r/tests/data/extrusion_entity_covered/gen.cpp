// Native vectors for tests/extrusion_entity_covered_native_parity.rs: the pin's ExtrusionEntity.cpp /
// ExtrusionEntity.hpp members polygons_covered_by_width and polygons_covered_by_spacing (both
// overloads: the out-parameter ones of ExtrusionPath 55-68, ExtrusionMultiPath 97-107 and ExtrusionLoop
// 432-442, and the returning ones of ExtrusionEntity.hpp 183-186), collect_points (hpp 347, 480-484,
// 553-558) and as_polylines (hpp 192), compiled with slicer_cli's flags, on deterministic paths.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line, floats as 8 hex digits, coordinates decimal:
//   <kind P|M|L> <scaled_epsilon> <k> (<role 0..3> <width> <height> <n> <x y>*n)*k
//   -> W <polygons> S <polygons> w <polygons> s <polygons> C <points> A <polylines>
// W / S the out-parameter overloads (appending to an empty vector), w / s the returning ones with the
// same epsilon, C collect_points, A as_polylines; <polygons> is <count> (<n> <x y>*n)*count.
// Roles: 0 erPerimeter, 1 erExternalPerimeter, 2 erBridgeInfill (height = width), 3 erSolidInfill.
// After them, ExtrusionEntityCollection (ExtrusionEntityCollection.cpp:101-111, hpp 132-140):
//   C <scaled_epsilon> <tree> -> W <polygons> S <polygons> C <points> A <polylines>
// a tree being `c <m> <tree>*m` or `p|m|l <k> <paths>` (the paths as above); A is collect_polylines.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"

using namespace Slic3r;

static uint64_t g_state = 0xA0761D6478BD642FULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static float unitf() { return float(xs() >> 40) / float(1 << 24); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pts(const Points &p) {
    std::printf(" %zu", p.size());
    for (const Point &q : p) std::printf(" %" PRId64 " %" PRId64, int64_t(q.x()), int64_t(q.y()));
}
static void polys(const Polygons &pp) {
    std::printf(" %zu", pp.size());
    for (const Polygon &p : pp) pts(p.points);
}
static const ExtrusionRole roles[4] = {erPerimeter, erExternalPerimeter, erBridgeInfill, erSolidInfill};

static ExtrusionPath rand_path(int &role_idx, Point start, bool closed_end, const Point *end) {
    role_idx = int(xs() % 4);
    float w = 0.2f + unitf() * 0.8f;
    float h = (role_idx == 2) ? w : 0.08f + unitf() * 0.32f;
    ExtrusionPath path(roles[role_idx], 0.05, w, h);
    size_t n = 2 + xs() % 8;
    Point p = start;
    path.polyline.points.push_back(p);
    for (size_t i = 1; i < n; ++i) {
        p += Point(coord_t(xs() % 400001) - 200000, coord_t(xs() % 400001) - 200000);
        path.polyline.points.push_back(p);
    }
    if (closed_end && end) path.polyline.points.back() = *end;
    return path;
}

static void print_path(int role, const ExtrusionPath &p) {
    std::printf(" %d", role); pf(p.width); pf(p.height); pts(p.polyline.points);
}

static void emit_tree_paths(char tag, const std::vector<int> &roles_, const ExtrusionPaths &paths) {
    std::printf(" %c %zu", tag, paths.size());
    for (size_t i = 0; i < paths.size(); ++i) print_path(roles_[i], paths[i]);
}

static void rand_collection(ExtrusionEntityCollection &coll, int depth) {
    size_t m = xs() % 4;
    std::printf(" c %zu", m);
    for (size_t j = 0; j < m; ++j) {
        unsigned what = depth > 2 ? unsigned(xs() % 3) : unsigned(xs() % 4);
        if (what == 3) {
            ExtrusionEntityCollection sub;
            rand_collection(sub, depth + 1);
            coll.append(sub);
            continue;
        }
        Point start(coord_t(xs() % 2000001) - 1000000, coord_t(xs() % 2000001) - 1000000);
        size_t k = what == 0 ? 1 : 1 + xs() % 3;
        std::vector<int> ri(k);
        ExtrusionPaths paths;
        Point at = start;
        for (size_t i = 0; i < k; ++i) {
            bool last = what == 2 && i + 1 == k;
            paths.push_back(rand_path(ri[i], at, last, &start));
            at = paths.back().polyline.points.back();
        }
        emit_tree_paths("pml"[what], ri, paths);
        if (what == 0) coll.append(paths[0]);
        else if (what == 1) coll.append(ExtrusionMultiPath(paths));
        else coll.append(ExtrusionLoop(paths));
    }
}

int main() {
    for (int c = 0; c < 3000; ++c) {
        int kind = c % 3; // 0 path, 1 multipath, 2 loop
        float eps;
        switch (xs() % 4) { case 0: eps = 0.f; break; case 1: eps = 10.f; break; case 2: eps = float(SCALED_EPSILON); break; default: eps = unitf() * 50.f; }
        Point start(coord_t(xs() % 2000001) - 1000000, coord_t(xs() % 2000001) - 1000000);
        size_t k = kind == 0 ? 1 : 1 + xs() % 3;
        std::vector<int> role_idx(k);
        ExtrusionPaths paths;
        Point at = start;
        for (size_t i = 0; i < k; ++i) {
            bool last = kind == 2 && i + 1 == k;
            paths.push_back(rand_path(role_idx[i], at, last, &start));
            at = paths.back().polyline.points.back();
        }
        std::printf("%c", "PML"[kind]); pf(eps); std::printf(" %zu", k);
        for (size_t i = 0; i < k; ++i) print_path(role_idx[i], paths[i]);
        std::printf(" ->");
        auto emit = [&](const ExtrusionEntity &e) {
            Polygons W, S;
            e.polygons_covered_by_width(W, eps);
            e.polygons_covered_by_spacing(S, eps);
            std::printf(" W"); polys(W);
            std::printf(" S"); polys(S);
            std::printf(" w"); polys(e.polygons_covered_by_width(eps));
            std::printf(" s"); polys(e.polygons_covered_by_spacing(eps));
            Points C; e.collect_points(C);
            std::printf(" C"); pts(C);
            Polylines A = e.as_polylines();
            std::printf(" A %zu", A.size());
            for (const Polyline &pl : A) pts(pl.points);
        };
        if (kind == 0) emit(paths[0]);
        else if (kind == 1) emit(ExtrusionMultiPath(paths));
        else emit(ExtrusionLoop(paths));
        std::printf("\n");
    }
    for (int c = 0; c < 600; ++c) {
        float eps = (xs() % 2) ? 0.f : unitf() * 50.f;
        std::printf("C"); pf(eps);
        ExtrusionEntityCollection coll;
        rand_collection(coll, 0);
        Polygons W, S;
        coll.polygons_covered_by_width(W, eps);
        coll.polygons_covered_by_spacing(S, eps);
        std::printf(" -> W"); polys(W);
        std::printf(" S"); polys(S);
        Points C; coll.collect_points(C);
        std::printf(" C"); pts(C);
        Polylines A; coll.collect_polylines(A);
        std::printf(" A %zu", A.size());
        for (const Polyline &pl : A) pts(pl.points);
        std::printf("\n");
    }
    return 0;
}
