// Vectors for tests/perform_csg_mesh_booleans_native_parity.rs (R1051): the pin's
// CSGMesh/PerformCSGMeshBooleans.hpp instantiated with csg::CSGPart (CSGMesh.hpp 69-84), linking
// the engine's libslic3r (MeshBoolean.cpp's mcut and cgal namespaces) and the engine's
// mcut/libmcut.a:
//   csg::get_mcutmesh(part) (47-70) of every part;
//   csg::check_csgmesh_booleans(range, true) (323-360, the mcut arm) and
//   csg::check_csgmesh_booleans(range) (the CGAL arm: 263-320 with get_cgalmesh 20-42);
//   csg::perform_csgmesh_booleans_mcut(range) (372-378: 212-259 with detail_mcut::get_mcutptrs
//   144-156 and detail_mcut::perform_csg 120-141, i.e. MeshBoolean::mcut::do_boolean).
// A case is a list of one to six parts: cubes, spheres and cylinders with float vertices, each
// with a Transform3f (identity, a rotation with a translation and a scale, or a mirror: the
// left-handed arm of its_transform), an operation and a stack operation (Continue, or a Push ...
// Pop group); some parts have no mesh (with and without a stack operation) or an empty one. At
// most one part of a case fails check_csgmesh_booleans: the pin writes the reason and the name
// from a parallel loop without a lock. Each case runs in a forked child (the library can crash or
// hang: the parent prints "X <case>" after three hangs or a crash); the child prints its lines
// only when it ends normally.
// Printed per case: "C case parts", per part "P op stackop has_mesh name" and "T" with the twelve
// floats of the transform's affine rows (bits), the mesh ("M nv nf", "V" float bits, "I"
// indices), then per part "G" with its McutMesh ("A sizes" and the arrays hashed, or "A null"),
// "K reason name" (mcut arm), "L reason name" (CGAL arm), "R" with the result's McutMesh, "E case".
// With the argument "raw" the first parts' transformed vertices are printed in full instead
// ("W" lines), for reading the float arithmetic of its_transform.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (the engine's mcut flags) and its link line (which links
// mcut/libmcut.a). Run: <binary> | gzip -9n > vectors.txt.gz
#include "libslic3r/Point.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "libslic3r/MeshBoolean.hpp"
#include "libslic3r/CSGMesh/CSGMesh.hpp"
#include "libslic3r/CSGMesh/PerformCSGMeshBooleans.hpp"
#include <boost/log/core.hpp>
#include <cinttypes>
#include <cstdarg>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/wait.h>
#include <unistd.h>

namespace Slic3r { namespace MeshBoolean { namespace mcut {
// MeshBoolean.cpp 519-525, defined in the .cpp only (same members, same order).
struct McutMesh
{
    std::vector<uint32_t> faceSizesArray;
    std::vector<uint32_t> faceIndicesArray;
    std::vector<double>   vertexCoordsArray;
};
} } }
using namespace Slic3r;
using namespace Slic3r::MeshBoolean;

static uint64_t g = 0x3C6EF372FE94F82BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }

static std::string out;
static void pr(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void pr(const char *fmt, ...)
{
    char buf[4096];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    out += buf;
}
static uint32_t fb(float v) { uint32_t u; std::memcpy(&u, &v, 4); return u; }
static uint64_t db(double v) { uint64_t u; std::memcpy(&u, &v, 8); return u; }

// FNV-1a over a block's text, as the test computes it
struct Hashed {
    std::string text;
    void add(const char *fmt, ...) __attribute__((format(printf, 2, 3)))
    {
        char buf[256];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        text += buf;
    }
    void emit(const char *tag)
    {
        uint64_t h = 1469598103934665603ULL;
        size_t lines = 0;
        for (unsigned char c : text) { h = (h ^ c) * 1099511628211ULL; lines += c == '\n'; }
        pr("S# %s %016" PRIx64 " %zu\n", tag, h, lines);
    }
};

static void print_its(const indexed_triangle_set &its)
{
    pr("M %zu %zu\n", its.vertices.size(), its.indices.size());
    for (const Vec3f &v : its.vertices) pr("V %08x %08x %08x\n", fb(v.x()), fb(v.y()), fb(v.z()));
    for (const Vec3i &f : its.indices) pr("I %d %d %d\n", f[0], f[1], f[2]);
}

static void hash_mcut(const mcut::McutMesh *m, bool raw)
{
    if (!m) { pr("A null\n"); return; }
    pr("A %zu %zu %zu\n", m->vertexCoordsArray.size(), m->faceIndicesArray.size(), m->faceSizesArray.size());
    if (raw) {
        for (double d : m->vertexCoordsArray) pr("W %08x\n", fb(float(d)));
        return;
    }
    Hashed h;
    for (double d : m->vertexCoordsArray) h.add("%016" PRIx64 "\n", db(d));
    for (uint32_t i : m->faceIndicesArray) h.add("%u\n", i);
    for (uint32_t s : m->faceSizesArray) h.add("%u\n", s);
    h.emit("mcut");
}

// a shape with float vertices about the origin
static indexed_triangle_set shape(int kind, double scale)
{
    indexed_triangle_set its;
    switch (kind) {
    case 0: its = its_make_cube(scale, scale * (0.6 + rd()), scale * (0.6 + rd())); break;
    case 1: its = its_make_sphere(scale * 0.6, 2 * PI / (8 + int(xs() % 9))); break;
    default: its = its_make_cylinder(scale * 0.5, scale * (0.8 + rd()), 2 * PI / (6 + int(xs() % 11))); break;
    }
    const double tx = -scale * 0.5 * rd(), ty = -scale * 0.5 * rd(), tz = -scale * 0.5 * rd();
    for (Vec3f &v : its.vertices) v = Vec3f(float(v.x() + tx), float(v.y() + ty), float(v.z() + tz));
    return its;
}

// identity, a turn with a move and a scale, or a mirror of one
static Transform3f trafo(int kind, double scale, double away)
{
    Transform3f t = Transform3f::Identity();
    if (kind == 0) return t;
    const double ax = rd() * 3, ay = rd() * 3, az = rd() * 3;
    const double s = 0.7 + rd() * 0.6;
    Eigen::Matrix3d r = (Eigen::AngleAxisd(az, Vec3d::UnitZ()) * Eigen::AngleAxisd(ay, Vec3d::UnitY()) * Eigen::AngleAxisd(ax, Vec3d::UnitX())).toRotationMatrix() * s;
    if (kind == 2) r.col(int(xs() % 3)) *= -1.; // left-handed
    Vec3d move((rd() - 0.5) * scale * 0.8 + away, (rd() - 0.5) * scale * 0.8, (rd() - 0.5) * scale * 0.8);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) t.matrix()(i, j) = float(r(i, j));
        t.matrix()(i, 3) = float(move(i));
    }
    return t;
}

int main(int argc, char **argv)
{
    static char obuf[1 << 22];
    std::setvbuf(stdout, obuf, _IOFBF, sizeof(obuf));
    const bool raw = argc > 1 && std::string(argv[1]) == "raw";
    // check_csgmesh_booleans logs with a time stamp (284): not compared
    boost::log::core::get()->set_logging_enabled(false);
    const int cases = raw ? 6 : 140;
    for (int c = 0; c < cases; ++c) {
        // the inputs are drawn in the parent, so every case sees the same generator state
        const double scale = 5 + rd() * 20;
        const int n = 1 + int(xs() % 6);
        std::vector<csg::CSGPart> parts;
        std::vector<indexed_triangle_set> meshes(n);
        // a Push ... Pop group over [push, pop] in a third of the cases with three parts or more
        int push = -1, pop = -1;
        if (n >= 3 && xs() % 3 == 0) {
            push = 1 + int(xs() % (n - 2));
            pop = push + 1 + int(xs() % (n - push - 1));
        }
        // one failing part at most: an empty mesh, or no mesh without a stack operation
        const int bad = xs() % 5 == 0 ? int(xs() % n) : -1;
        const int bad_kind = int(xs() % 2);
        const bool apart = xs() % 7 == 0;
        for (int i = 0; i < n; ++i) {
            const int op = i == 0 ? 0 : int(xs() % 3);
            const int stack = i == push ? 0 : i == pop ? 2 : 1; // CSGStackOp { Push, Continue, Pop }
            bool has_mesh = true;
            meshes[i] = shape(int(xs() % 3), scale * (i == 0 ? 1. : 0.5 + rd() * 0.4));
            if (i == bad) {
                if (bad_kind == 0) meshes[i] = indexed_triangle_set();
                else has_mesh = false;
            } else if (stack != 1 && xs() % 4 == 0) {
                has_mesh = false; // a stack push or pop without a mesh
            }
            csg::CSGPart part;
            if (has_mesh) part.its_ptr = &meshes[i];
            part.operation = csg::CSGType(op);
            part.stack_operation = csg::CSGStackOp(stack);
            part.trafo = trafo(int(xs() % 3), scale, apart && i > 0 ? scale * 5 * i : 0.);
            char name[32];
            snprintf(name, sizeof(name), "part_%d_%d", c, i);
            part.name = name;
            parts.push_back(std::move(part));
        }
        for (int attempt = 0; attempt < 3; ++attempt) {
            std::fflush(stdout);
            pid_t pid = fork();
            if (pid == 0) {
                alarm(60);
                out.clear();
                pr("C %d %d\n", c, n);
                for (int i = 0; i < n; ++i) {
                    const csg::CSGPart &p = parts[size_t(i)];
                    pr("P %d %d %d %s\n", int(p.operation), int(p.stack_operation), int(p.its_ptr.get() != nullptr), p.name.c_str());
                    pr("T");
                    for (int r = 0; r < 3; ++r)
                        for (int k = 0; k < 4; ++k) pr(" %08x", fb(p.trafo.matrix()(r, k)));
                    pr("\n");
                    print_its(p.its_ptr.get() ? *p.its_ptr.get() : indexed_triangle_set());
                }
                for (int i = 0; i < n; ++i) {
                    mcut::McutMeshPtr m = csg::get_mcutmesh(parts[size_t(i)]);
                    pr("G %d\n", i);
                    hash_mcut(m.get(), raw);
                }
                const Range range{parts.begin(), parts.end()};
                {
                    auto [reason, name] = csg::check_csgmesh_booleans(range, true);
                    pr("K %d %s\n", int(reason), name.empty() ? "-" : name.c_str());
                }
                {
                    auto [reason, name] = csg::check_csgmesh_booleans(range);
                    pr("L %d %s\n", int(reason), name.empty() ? "-" : name.c_str());
                }
                if (!raw) {
                    mcut::McutMeshPtr result = csg::perform_csgmesh_booleans_mcut(range);
                    pr("R\n");
                    hash_mcut(result.get(), false);
                }
                pr("E %d\n", c);
                std::fwrite(out.data(), 1, out.size(), stdout);
                std::fflush(stdout);
                _exit(0);
            }
            int status = 0;
            waitpid(pid, &status, 0);
            if (WIFSIGNALED(status) && WTERMSIG(status) == SIGALRM && attempt < 2) continue; // hung: run it again
            if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) std::printf("X %d\n", c);
            break;
        }
    }
    return 0;
}
