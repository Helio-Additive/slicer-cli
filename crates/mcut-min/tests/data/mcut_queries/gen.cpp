// Native vectors for crates/mcut-min/tests/mcut_queries_native_parity.rs (R1050): the connected-
// component queries of mcGetConnectedComponentData that tests/data/kernel_dispatch does not ask
// for (frontend.cpp 1797-3367: VERTEX_FLOAT, DISPATCH_PERTURBATION_VECTOR, FACE, FACE_SIZE,
// FACE_ADJACENT_FACE, FACE_ADJACENT_FACE_SIZE, EDGE, SEAM_VERTEX; and ORIGIN, FRAGMENT_SEAL_TYPE)
// and mcReleaseConnectedComponents (mcut.cpp 833-865, frontend.cpp 3431-3460), through the public
// API of the libmcut.a the engine links (MCUT_WITH_COMPUTE_HELPER_THREADPOOL=1, doubles).
//
// Each case dispatches two meshes (cubes, spheres and cylinders from its_make_*, turned and moved
// in doubles; every 8th pair apart) with MeshBoolean.cpp's flags (685-692) and one of the four
// operations (even cases) or with MC_DISPATCH_FILTER_ALL and the vertex / face maps (odd cases:
// patches, seams and input components too). For every component the queries run in an order that
// depends on the case and the component (the FACE_SIZE / FACE_ADJACENT_FACE_SIZE caches are filled
// either by the size query or by the recursive call of FACE / FACE_ADJACENT_FACE), size then data,
// into buffers pre-filled with 0xA5 bytes and printed whole as 32-bit words; with partial byte
// counts (the threadpool arms' break conditions) and invalid ones (out of bounds, not a multiple of
// the element). Then mcReleaseConnectedComponents: one component, a list with an unknown handle in
// the middle (the ones before it are released, then the throw), a list without a pointer, a
// pointer without a count, a query on a released component, and everything (0, NULL), with the
// component counts after each step.
//
// Lines: "C case flags", the two meshes ("AV n" + "V x y z" hex doubles, "AS n s..." face sizes,
// "AI n i..." indices), then "E result ncc", per component "K k handle-index type", "Z tag result
// nbytes" (a size query), "Q tag result" + "S# tag fnv lines" (a data query's buffer, FNV-1a of its
// words' text), "RL ..." the release steps, "D case" at the end; "X case" when the library crashed.
// Each case runs in a forked child (alarm(60), rerun on SIGALRM); a child prints only when it ends.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (the engine's mcut flags) and its link line (which links
// mcut/libmcut.a). Run: <binary> | gzip -9n > vectors.txt.gz
#include "libslic3r/TriangleMesh.hpp"
#include "mcut/mcut.h"
#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <sys/wait.h>
#include <unistd.h>

using namespace Slic3r;

static uint64_t g = 0xBB67AE8584CAA73BULL;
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
static uint64_t db(double v) { uint64_t u; std::memcpy(&u, &v, 8); return u; }

struct Mesh {
    std::vector<double> v;
    std::vector<uint32_t> sizes, idx;
};

static Mesh shape(int kind, double scale)
{
    indexed_triangle_set its;
    switch (kind) {
    case 0: its = its_make_cube(scale, scale * (0.6 + rd()), scale * (0.6 + rd())); break;
    case 1: its = its_make_sphere(scale * 0.6, 2 * PI / (8 + int(xs() % 7))); break;
    default: its = its_make_cylinder(scale * 0.5, scale * (0.8 + rd()), 2 * PI / (6 + int(xs() % 9))); break;
    }
    const double ax = rd() * 3, ay = rd() * 3, az = rd() * 3;
    const double tx = rd() * scale - scale * 0.5, ty = rd() * scale - scale * 0.5, tz = rd() * scale - scale * 0.5;
    Mesh m;
    for (const Vec3f &p : its.vertices) {
        double x = p.x(), y = p.y(), z = p.z();
        double y1 = std::cos(ax) * y - std::sin(ax) * z, z1 = std::sin(ax) * y + std::cos(ax) * z;
        double x2 = std::cos(ay) * x + std::sin(ay) * z1, z2 = -std::sin(ay) * x + std::cos(ay) * z1;
        double x3 = std::cos(az) * x2 - std::sin(az) * y1, y3 = std::sin(az) * x2 + std::cos(az) * y1;
        m.v.push_back(x3 + tx);
        m.v.push_back(y3 + ty);
        m.v.push_back(z2 + tz);
    }
    for (const Vec3i &f : its.indices) {
        m.sizes.push_back(3);
        for (int k = 0; k < 3; ++k) m.idx.push_back(uint32_t(f[k]));
    }
    return m;
}

static void print_mesh(const Mesh &m)
{
    pr("AV %zu\n", m.v.size() / 3);
    for (size_t i = 0; i < m.v.size(); i += 3) pr("V %" PRIx64 " %" PRIx64 " %" PRIx64 "\n", db(m.v[i]), db(m.v[i + 1]), db(m.v[i + 2]));
    pr("AS %zu", m.sizes.size());
    for (uint32_t s : m.sizes) pr(" %u", s);
    pr("\nAI %zu", m.idx.size());
    for (uint32_t i : m.idx) pr(" %u", i);
    pr("\n");
}

static McContext ctx;

static void hash_words(const char *tag, const std::vector<uint32_t> &w)
{
    uint64_t h = 1469598103934665603ULL;
    size_t lines = 0;
    char b[16];
    for (uint32_t x : w) {
        int n = snprintf(b, sizeof(b), "%08x\n", x);
        for (int k = 0; k < n; ++k) h = (h ^ (unsigned char)b[k]) * 1099511628211ULL;
        ++lines;
    }
    pr("S# %s %016" PRIx64 " %zu\n", tag, h, lines);
}

// a size query: "Z tag result nbytes"
static McSize qsize(const char *tag, McConnectedComponent cc, McFlags flag)
{
    McSize nb = 0;
    McResult r = mcGetConnectedComponentData(ctx, cc, flag, 0, NULL, &nb);
    pr("Z %s %d %zu\n", tag, int(r), size_t(nb));
    return r == MC_NO_ERROR ? nb : 0;
}

// a data query passing `bytes` into a buffer of `buf_bytes` bytes (at least one word, so the pointer
// is never null) pre-filled with 0xA5
static void qdata(const char *tag, McConnectedComponent cc, McFlags flag, McSize bytes, McSize buf_bytes)
{
    std::vector<uint32_t> w(std::max<size_t>(1, (buf_bytes + 3) / 4), 0xA5A5A5A5u);
    McResult r = mcGetConnectedComponentData(ctx, cc, flag, bytes, w.data(), NULL);
    pr("Q %s %d %zu %zu\n", tag, int(r), size_t(bytes), size_t(buf_bytes));
    hash_words(tag, w);
}

static void count_all(const char *tag)
{
    uint32_t n = 0;
    McResult r = mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, 0, NULL, &n);
    pr("RL %s %d %u\n", tag, int(r), n);
}

static void run_case(int c, McFlags flags, const Mesh &a, const Mesh &b)
{
    McResult err = mcCreateContext(&ctx, 0);
    if (err != MC_NO_ERROR) { pr("E ctx %d\n", int(err)); return; }
    err = mcDispatch(ctx, flags, a.v.data(), a.idx.data(), a.sizes.data(), uint32_t(a.v.size() / 3), uint32_t(a.sizes.size()),
                     b.v.data(), b.idx.data(), b.sizes.data(), uint32_t(b.v.size() / 3), uint32_t(b.sizes.size()));
    uint32_t ncc = 0;
    if (err == MC_NO_ERROR) mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, 0, NULL, &ncc);
    pr("E %d %u\n", int(err), ncc);
    std::vector<McConnectedComponent> ccs(ncc);
    if (ncc > 0) mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, ncc, ccs.data(), NULL);
    for (uint32_t k = 0; k < ncc; ++k) {
        McConnectedComponent cc = ccs[k];
        uint32_t ty = 0;
        mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_TYPE, 4, &ty, NULL);
        pr("K %u %u\n", k, ty);
        const int order = (c + int(k)) % 3;
        // vertices as floats: whole, the first n-1 vertices, an invalid count, out of bounds
        McSize nb = qsize("vf", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT);
        qdata("vf", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT, nb, nb);
        if (nb >= 24) qdata("vf_part", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT, nb - 12, nb);
        qdata("vf_odd", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT, 4, nb + 4);
        qdata("vf_oob", cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_FLOAT, nb + 12, nb + 12);
        // the perturbation vector
        nb = qsize("pv", cc, MC_CONNECTED_COMPONENT_DATA_DISPATCH_PERTURBATION_VECTOR);
        qdata("pv", cc, MC_CONNECTED_COMPONENT_DATA_DISPATCH_PERTURBATION_VECTOR, nb, nb);
        qdata("pv_odd", cc, MC_CONNECTED_COMPONENT_DATA_DISPATCH_PERTURBATION_VECTOR, 8, 24);
        // faces and their sizes, the cache filled by either query
        const McSize nfs = qsize("fs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE);
        const McSize nf = qsize("f", cc, MC_CONNECTED_COMPONENT_DATA_FACE);
        if (order == 0) {
            qdata("fs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE, nfs, nfs);
            qdata("f", cc, MC_CONNECTED_COMPONENT_DATA_FACE, nf, nf);
        } else {
            if (order == 2 && nf >= 8) qdata("f_part", cc, MC_CONNECTED_COMPONENT_DATA_FACE, nf / 2 / 4 * 4, nf);
            qdata("f", cc, MC_CONNECTED_COMPONENT_DATA_FACE, nf, nf);
            qdata("fs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE, nfs, nfs);
        }
        if (nfs >= 8) qdata("fs_part", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE, nfs - 4, nfs);
        qdata("fs_oob", cc, MC_CONNECTED_COMPONENT_DATA_FACE_SIZE, nfs + 4, nfs + 4);
        qdata("f_odd", cc, MC_CONNECTED_COMPONENT_DATA_FACE, 2, nf);
        // adjacent faces and their counts
        const McSize nas = qsize("afs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE);
        const McSize na = qsize("af", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE);
        if (order != 1) {
            qdata("afs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE, nas, nas);
            qdata("af", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE, na, na);
        } else {
            qdata("af", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE, na, na);
            qdata("afs", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE, nas, nas);
        }
        qdata("afs_oob", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE_SIZE, nas + 4, nas + 4);
        qdata("af_odd", cc, MC_CONNECTED_COMPONENT_DATA_FACE_ADJACENT_FACE, 6, na + 8);
        // edges
        nb = qsize("e", cc, MC_CONNECTED_COMPONENT_DATA_EDGE);
        qdata("e", cc, MC_CONNECTED_COMPONENT_DATA_EDGE, nb, nb);
        if (nb >= 16) qdata("e_part", cc, MC_CONNECTED_COMPONENT_DATA_EDGE, nb / 2 / 8 * 8, nb);
        qdata("e_odd", cc, MC_CONNECTED_COMPONENT_DATA_EDGE, 4, nb + 4);
        qdata("e_oob", cc, MC_CONNECTED_COMPONENT_DATA_EDGE, nb + 8, nb + 8);
        // seam vertices (refused for an input component)
        nb = qsize("sv", cc, MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX);
        qdata("sv", cc, MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX, nb, nb);
        if (nb >= 8) qdata("sv_part", cc, MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX, nb / 2 / 4 * 4, nb);
        qdata("sv_oob", cc, MC_CONNECTED_COMPONENT_DATA_SEAM_VERTEX, nb + 4, nb + 4);
        // origin (seams and inputs) and seal type (fragments): one value or the refusal
        qdata("or", cc, MC_CONNECTED_COMPONENT_DATA_ORIGIN, 4, 4);
        qdata("st", cc, MC_CONNECTED_COMPONENT_DATA_FRAGMENT_SEAL_TYPE, 4, 4);
        qdata("bad", cc, 0x7fffffff, 4, 4);
    }
    // the release calls
    if (ncc >= 1) {
        McResult r = mcReleaseConnectedComponents(ctx, 1, &ccs[0]);
        pr("RL one %d\n", int(r));
        count_all("after_one");
        qdata("released", ccs[0], MC_CONNECTED_COMPONENT_DATA_TYPE, 4, 4);
        r = mcReleaseConnectedComponents(ctx, 1, &ccs[0]);
        pr("RL again %d\n", int(r));
    }
    if (ncc >= 3) {
        McConnectedComponent list[3] = { ccs[1], ccs[0], ccs[2] }; // ccs[0] is released already
        McResult r = mcReleaseConnectedComponents(ctx, 3, list);
        pr("RL list %d\n", int(r));
        count_all("after_list");
        qdata("kept", ccs[2], MC_CONNECTED_COMPONENT_DATA_TYPE, 4, 4);
    }
    McResult r = mcReleaseConnectedComponents(ctx, 2, NULL);
    pr("RL nullptr %d\n", int(r));
    if (ncc >= 1) {
        r = mcReleaseConnectedComponents(ctx, 0, &ccs[0]);
        pr("RL nocount %d\n", int(r));
    }
    r = mcReleaseConnectedComponents(ctx, 0, NULL);
    pr("RL all %d\n", int(r));
    count_all("after_all");
    r = mcReleaseConnectedComponents(MC_NULL_HANDLE, 0, NULL);
    pr("RL nullctx %d\n", int(r));
    r = mcReleaseContext(ctx);
    pr("RL context %d\n", int(r));
    r = mcReleaseConnectedComponents(ctx, 0, NULL);
    pr("RL deadctx %d\n", int(r));
}

int main()
{
    static char obuf[1 << 22];
    std::setvbuf(stdout, obuf, _IOFBF, sizeof(obuf));
    static const McFlags ops[4] = { MC_DISPATCH_FILTER_FRAGMENT_SEALING_INSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_ABOVE,
                                    MC_DISPATCH_FILTER_FRAGMENT_SEALING_OUTSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_BELOW,
                                    MC_DISPATCH_FILTER_FRAGMENT_SEALING_INSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_BELOW,
                                    MC_DISPATCH_FILTER_FRAGMENT_SEALING_OUTSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_ABOVE };
    const int cases = 120;
    for (int c = 0; c < cases; ++c) {
        // the inputs are drawn in the parent, so every case sees the same generator state
        const double scale = 5 + rd() * 20;
        Mesh a = shape(int(xs() % 3), scale);
        Mesh b = shape(int(xs() % 3), scale);
        if (c % 8 == 7)
            for (size_t i = 0; i < b.v.size(); i += 3) b.v[i] += scale * 6; // apart
        McFlags flags = MC_DISPATCH_VERTEX_ARRAY_DOUBLE | MC_DISPATCH_ENFORCE_GENERAL_POSITION;
        if (c % 2 == 0)
            flags |= ops[(c / 2) % 4];
        else
            flags |= MC_DISPATCH_FILTER_ALL | MC_DISPATCH_INCLUDE_VERTEX_MAP | MC_DISPATCH_INCLUDE_FACE_MAP;
        for (int attempt = 0; attempt < 3; ++attempt) {
            std::fflush(stdout);
            pid_t pid = fork();
            if (pid == 0) {
                alarm(60);
                out.clear();
                pr("C %d %u\n", c, unsigned(flags));
                print_mesh(a);
                print_mesh(b);
                run_case(c, flags, a, b);
                pr("D %d\n", c);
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
