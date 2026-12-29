// Vectors for tests/mesh_boolean_mcut_native_parity.rs (R1050): MeshBoolean.cpp's mcut namespace,
// the engine's own compiled functions (exported by libslic3r_core, built without
// SLIC3R_ENABLE_OPENMESHCRAFT_BOOLEAN, linking the engine's mcut/libmcut.a):
//   mode 0: mcut::make_boolean(src, cut, dst, op, nullptr, progress, failed) (949-988);
//   mode 1: mcut::do_boolean_single(src, cut, op, nullptr, progress) (652-851) on
//           triangle_mesh_to_mcut(its) of each mesh;
//   mode 2: mcut::do_boolean(src, cut, op, nullptr, progress, failed) (853-947);
//   mode 3: MeshBoolean::make_boolean(src, cut, dst, op, nullptr, progress, failed) (992-1001, the
//           backend-neutral dispatcher: mcut in this build);
//   mode 4: openmeshcraft::make_boolean (497-510, the build without OpenMeshCraft: only the failure
//           callback) and openmeshcraft::is_enabled (488-495), printed as "O <is_enabled>".
// Cases 0-149 cycle modes 0-2, cases 150-209 modes 3 and 4 (appended, so the first 150 cases'
// inputs and lines are those of the first version).
// The meshes are cubes, spheres and cylinders (its_make_*), turned and moved; some sources are two
// or three disjoint parts (do_boolean cuts each part), some pairs do not touch, some sources are
// empty. Each case runs in a forked child (the library can crash or hang: the parent prints
// "X <case>"); the child prints its lines only when it ends normally.
// Printed per case: "C case mode op", the two meshes ("M nv nf", "V" float bits, "I" indices),
// then "P n" with the progress values (float bits), "F n" the failed callback count, and
//   mode 0, 3, 4: "D n" meshes, each "M nv nf" with its vertices and indices hashed ("S# tag fnv lines");
//   mode 1/2: "R ret" and the McutMesh arrays hashed.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (the engine's mcut flags) and its link line (which links
// mcut/libmcut.a). Run: <binary> | gzip -9n > vectors.txt.gz
#include "libslic3r/MeshBoolean.hpp"
#include "libslic3r/TriangleMesh.hpp"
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

static uint64_t g = 0x6A09E667F3BCC909ULL;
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

static void hash_its(const indexed_triangle_set &its)
{
    pr("M %zu %zu\n", its.vertices.size(), its.indices.size());
    Hashed h;
    for (const Vec3f &v : its.vertices) h.add("%08x %08x %08x\n", fb(v.x()), fb(v.y()), fb(v.z()));
    for (const Vec3i &f : its.indices) h.add("%d %d %d\n", f[0], f[1], f[2]);
    h.emit("its");
}

static void hash_mcut(const mcut::McutMesh &m)
{
    pr("A %zu %zu %zu\n", m.vertexCoordsArray.size(), m.faceIndicesArray.size(), m.faceSizesArray.size());
    Hashed h;
    for (double d : m.vertexCoordsArray) h.add("%016" PRIx64 "\n", db(d));
    for (uint32_t i : m.faceIndicesArray) h.add("%u\n", i);
    for (uint32_t s : m.faceSizesArray) h.add("%u\n", s);
    h.emit("mcut");
}

// a shape turned about the three axes and moved (float vertices, as the engine keeps them)
static indexed_triangle_set shape(int kind, double scale)
{
    indexed_triangle_set its;
    switch (kind) {
    case 0: its = its_make_cube(scale, scale * (0.6 + rd()), scale * (0.6 + rd())); break;
    case 1: its = its_make_sphere(scale * 0.6, 2 * PI / (8 + int(xs() % 9))); break;
    default: its = its_make_cylinder(scale * 0.5, scale * (0.8 + rd()), 2 * PI / (6 + int(xs() % 11))); break;
    }
    const double ax = rd() * 3, ay = rd() * 3, az = rd() * 3;
    const double tx = rd() * scale - scale * 0.5, ty = rd() * scale - scale * 0.5, tz = rd() * scale - scale * 0.5;
    for (Vec3f &v : its.vertices) {
        double x = v.x(), y = v.y(), z = v.z();
        double y1 = std::cos(ax) * y - std::sin(ax) * z, z1 = std::sin(ax) * y + std::cos(ax) * z;
        double x2 = std::cos(ay) * x + std::sin(ay) * z1, z2 = -std::sin(ay) * x + std::cos(ay) * z1;
        double x3 = std::cos(az) * x2 - std::sin(az) * y1, y3 = std::sin(az) * x2 + std::cos(az) * y1;
        v = Vec3f(float(x3 + tx), float(y3 + ty), float(z2 + tz));
    }
    return its;
}

static void move(indexed_triangle_set &its, double dx, double dy, double dz)
{
    for (Vec3f &v : its.vertices) v = Vec3f(float(v.x() + dx), float(v.y() + dy), float(v.z() + dz));
}

int main()
{
    static char obuf[1 << 22];
    std::setvbuf(stdout, obuf, _IOFBF, sizeof(obuf));
    // openmeshcraft::make_boolean logs an error with a time stamp (MeshBoolean.cpp 508): not compared
    boost::log::core::get()->set_logging_enabled(false);
    static const char *ops[4] = { "UNION", "A_NOT_B", "INTERSECTION", "B_NOT_A" };
    const int cases = 210;
    for (int c = 0; c < cases; ++c) {
        // the inputs are drawn in the parent, so every case sees the same generator state
        const int mode = c < 150 ? c % 3 : 3 + c % 2;
        const char *op = ops[(c / 3) % 4];
        const double scale = 5 + rd() * 20;
        indexed_triangle_set a = shape(int(xs() % 3), scale);
        indexed_triangle_set b = shape(int(xs() % 3), scale);
        const int variant = int(xs() % 8);
        if (variant == 1 || variant == 2) {
            // a source of two (or three) disjoint parts
            indexed_triangle_set a2 = shape(int(xs() % 3), scale * 0.7);
            move(a2, scale * 3, 0, 0);
            its_merge(a, a2);
            if (variant == 2) {
                indexed_triangle_set a3 = shape(int(xs() % 3), scale * 0.5);
                move(a3, -scale * 3, scale, 0);
                its_merge(a, a3);
            }
        } else if (variant == 3) {
            // a cut mesh of two parts, one of them away from the source
            indexed_triangle_set b2 = shape(int(xs() % 3), scale * 0.6);
            move(b2, 0, scale * 4, 0);
            its_merge(b, b2);
        } else if (variant == 4) {
            move(b, scale * 6, 0, 0); // apart: nothing intersects
        } else if (variant == 5 && mode != 0) {
            a = indexed_triangle_set(); // an empty source
        }
        for (int attempt = 0; attempt < 3; ++attempt) {
            std::fflush(stdout);
            pid_t pid = fork();
            if (pid == 0) {
                alarm(30);
                out.clear();
                pr("C %d %d %s\n", c, mode, op);
                print_its(a);
                print_its(b);
                std::vector<float> progress;
                int failed = 0;
                auto progress_cb = [&progress](float p) { progress.push_back(p); };
                auto failed_cb = [&failed]() { ++failed; };
                std::string tail;
                if (mode == 0 || mode == 3 || mode == 4) {
                    std::vector<TriangleMesh> dst;
                    if (mode == 0)
                        mcut::make_boolean(TriangleMesh(a), TriangleMesh(b), dst, op, nullptr, progress_cb, failed_cb);
                    else if (mode == 3)
                        MeshBoolean::make_boolean(TriangleMesh(a), TriangleMesh(b), dst, op, nullptr, progress_cb, failed_cb);
                    else
                        openmeshcraft::make_boolean(TriangleMesh(a), TriangleMesh(b), dst, op, nullptr, progress_cb, failed_cb);
                    std::string keep = out;
                    out.clear();
                    if (mode == 4) pr("O %d\n", int(openmeshcraft::is_enabled()));
                    pr("D %zu\n", dst.size());
                    for (const TriangleMesh &m : dst) hash_its(m.its);
                    tail = out;
                    out = keep;
                } else {
                    mcut::McutMeshPtr src = mcut::triangle_mesh_to_mcut(a);
                    mcut::McutMeshPtr cut = mcut::triangle_mesh_to_mcut(b);
                    bool ret = mode == 1 ? mcut::do_boolean_single(*src, *cut, op, nullptr, progress_cb)
                                         : mcut::do_boolean(*src, *cut, op, nullptr, progress_cb, failed_cb);
                    std::string keep = out;
                    out.clear();
                    pr("R %d\n", int(ret));
                    hash_mcut(*src);
                    tail = out;
                    out = keep;
                }
                pr("P %zu", progress.size());
                for (float p : progress) pr(" %08x", fb(p));
                pr("\nF %d\n", failed);
                out += tail;
                pr("E %d\n", c);
                std::fwrite(out.data(), 1, out.size(), stdout);
                std::fflush(stdout);
                _exit(0);
            }
            int status = 0;
            waitpid(pid, &status, 0);
            if (WIFSIGNALED(status) && WTERMSIG(status) == SIGALRM) continue; // hung: run it again
            if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) std::printf("X %d\n", c);
            break;
        }
    }
    return 0;
}
