// Native vectors for tests/print_extents_native_parity.rs: the pin's static
// extrusionentity_extents overloads of GCode/PrintExtents.cpp (lines 31-99: ExtrusionPath,
// ExtrusionLoop, ExtrusionMultiPath, ExtrusionEntityCollection and the `const ExtrusionEntity *`
// dispatch, nullptr included), compiled with slicer_cli's flags, on deterministic extrusion trees.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line:
//   <kind> <tree> -> <defined> <min.x> <min.y> <max.x> <max.y>
// kind: P / L / M / C (the overload called on the top entity), E (the same tree through the
// `const ExtrusionEntity *` overload), N (a nullptr through it, no tree). A tree is written prefix:
//   p <width float as 8 hex digits> <n> <x y>*n   an ExtrusionPath
//   l <k> <path>*k                                an ExtrusionLoop
//   m <k> <path>*k                                an ExtrusionMultiPath
//   c <k> <tree>*k                                an ExtrusionEntityCollection
// coordinates are decimal integers, the result's doubles 16 hex digits each.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include "libslic3r/GCode/PrintExtents.cpp"

using namespace Slic3r;

static uint64_t g_state = 0x2545F4914F6CDD1DULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static uint64_t below(uint64_t n) { return xs() % n; }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }

static float rand_width() {
    switch (below(8)) {
    case 0: return 0.f;
    case 1: return float(below(1000)) * 1e-6f; // below a scaled unit's worth after halving
    case 2: return 0.42f;
    default: return float(below(1 << 20)) / float(1 << 20) * 1.5f;
    }
}

static coord_t rand_coord(coord_t span) { return coord_t(below(uint64_t(2 * span + 1))) - span; }

static ExtrusionPath rand_path() {
    float w = rand_width();
    ExtrusionPath path(erPerimeter, 0.05, w, 0.2f);
    size_t n = below(10) == 0 ? 0 : 1 + below(7);
    coord_t span = below(3) == 0 ? 50 : 20000000;
    coord_t cx = rand_coord(20000000), cy = rand_coord(20000000);
    Point first(cx + rand_coord(span), cy + rand_coord(span));
    for (size_t i = 0; i < n; ++i) {
        if (i > 0 && below(6) == 0)
            path.polyline.points.push_back(path.polyline.points.back()); // a repeated point
        else if (below(9) == 0)
            path.polyline.points.push_back(first); // degenerate: all at one point
        else
            path.polyline.points.emplace_back(cx + rand_coord(span), cy + rand_coord(span));
    }
    return path;
}

static void print_path(const ExtrusionPath &p) {
    std::printf(" p");
    pf(p.width);
    std::printf(" %zu", p.polyline.points.size());
    for (const Point &pt : p.polyline.points)
        std::printf(" %" PRId64 " %" PRId64, int64_t(pt.x()), int64_t(pt.y()));
}

static ExtrusionPaths rand_paths() {
    ExtrusionPaths paths;
    size_t k = below(5);
    for (size_t i = 0; i < k; ++i) paths.push_back(rand_path());
    return paths;
}

static void print_paths(char tag, const ExtrusionPaths &paths) {
    std::printf(" %c %zu", tag, paths.size());
    for (const ExtrusionPath &p : paths) print_path(p);
}

// A random entity, appended to `coll` (cloned by append) and printed.
static void rand_entity(ExtrusionEntityCollection &coll, int depth) {
    switch (depth > 2 ? below(3) : below(4)) {
    case 0: { ExtrusionPath p = rand_path(); print_path(p); coll.append(p); break; }
    case 1: { ExtrusionLoop l(rand_paths()); print_paths('l', l.paths); coll.append(l); break; }
    case 2: { ExtrusionMultiPath m(rand_paths()); print_paths('m', m.paths); coll.append(m); break; }
    default: {
        ExtrusionEntityCollection sub;
        size_t k = below(5);
        std::printf(" c %zu", k);
        for (size_t i = 0; i < k; ++i) rand_entity(sub, depth + 1);
        coll.append(sub);
        break;
    }
    }
}

static void print_result(const BoundingBoxf &b) {
    std::printf(" -> %d", int(b.defined));
    pd(b.min.x()); pd(b.min.y()); pd(b.max.x()); pd(b.max.y());
    std::printf("\n");
}

int main() {
    for (int i = 0; i < 1500; ++i) {
        ExtrusionPath p = rand_path();
        std::printf("P"); print_path(p); print_result(extrusionentity_extents(p));
        std::printf("E"); print_path(p); print_result(extrusionentity_extents(static_cast<const ExtrusionEntity *>(&p)));
    }
    for (int i = 0; i < 1500; ++i) {
        ExtrusionLoop l(rand_paths());
        std::printf("L"); print_paths('l', l.paths); print_result(extrusionentity_extents(l));
        std::printf("E"); print_paths('l', l.paths); print_result(extrusionentity_extents(static_cast<const ExtrusionEntity *>(&l)));
    }
    for (int i = 0; i < 1500; ++i) {
        ExtrusionMultiPath m(rand_paths());
        std::printf("M"); print_paths('m', m.paths); print_result(extrusionentity_extents(m));
        std::printf("E"); print_paths('m', m.paths); print_result(extrusionentity_extents(static_cast<const ExtrusionEntity *>(&m)));
    }
    for (int i = 0; i < 1500; ++i) {
        ExtrusionEntityCollection coll;
        size_t k = below(6);
        // Print the tree once into a buffer-free form: emit it, then the two results on two lines.
        // The tree text is produced while building, so build into `coll` and replay it for E.
        std::fflush(stdout);
        char *buf = nullptr; size_t len = 0;
        FILE *mem = open_memstream(&buf, &len);
        FILE *saved = stdout; stdout = mem;
        std::printf(" c %zu", k);
        for (size_t j = 0; j < k; ++j) rand_entity(coll, 1);
        std::fflush(mem); stdout = saved; std::fclose(mem);
        std::printf("C%s", buf); print_result(extrusionentity_extents(coll));
        std::printf("E%s", buf); print_result(extrusionentity_extents(static_cast<const ExtrusionEntity *>(&coll)));
        std::free(buf);
    }
    std::printf("N"); print_result(extrusionentity_extents(static_cast<const ExtrusionEntity *>(nullptr)));
    return 0;
}
