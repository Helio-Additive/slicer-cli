// Native vectors for crates/mcut-min/tests/debug_messages_native_parity.rs (R1051): mcut's debug
// calls, mcDebugMessageCallback (mcut.cpp 82-108, frontend.cpp 55-76), mcDebugMessageControl
// (mcut.cpp 149-190, frontend.cpp 176-239) and mcGetDebugMessageLog (mcut.cpp 110-147,
// frontend.cpp 78-134), with every message context_t::dbg_cb (frontend.h 803-843) passes on during
// mcDispatch and the FACE_TRIANGULATION query, through the public API of the libmcut.a the engine
// links (MCUT_WITH_COMPUTE_HELPER_THREADPOOL=1, doubles).
//
// Each case creates a context (flags 0, as MeshBoolean.cpp 656, or MC_DEBUG), sets the callback
// (or not: the messages then go to the context's internal log; or a null callback / a null
// context, which are refused), makes its mcDebugMessageControl calls (MeshBoolean.cpp's
// (ALL, ERROR, MEDIUM, true), everything, or up to three drawn ones: each source, type and
// severity value alone, invalid values, enabled or disabled), dispatches two meshes (boxes of
// triangles or quads, octahedra, tetrahedra, sheets, turned and moved; axis-aligned pairs sharing
// coordinates; pairs apart; arrays with a face of two vertices, an index out of range, an index
// twice in a face, a face added twice; a source of two components; a quad box with one corner
// moved off its faces' planes) with MeshBoolean.cpp's flags (685-692), with all filters, or
// without the general-position enforcement, asks every component for its triangulation and then
// reads the internal log in several ways (a null message buffer, everything, two messages, a
// buffer of 30 bytes, count 0, size 0, no numFetched, a null context, a released context).
//
// Lines. The plan, which the test reads: "C case context-flags dispatch-flags callback-mode
// user-param" (callback-mode 0 none, 1 set, 2 a null callback, 3 a null context), the two meshes
// ("AV n" + "V x y z" hex doubles, "AS n s..." face sizes, "AI n i..." indices), "PC source type
// severity enabled" for each control call, "B" at the end of the plan. The results, which the test
// compares: "CB result", "CT result" per control call, "M source type id severity length
// user-param message" for each call of the callback (in order between the other lines), "E result
// ncc" after the dispatch, "T k result nbytes fnv" per component's triangulation, "L tag result
// numFetched | sources | types | severities | lengths | text" per log read (the arrays' first
// numFetched + 1 entries, the text buffer up to its last written byte), "R result" for the
// context's release, "D case". "OFF name bytes fnv" lists the .off files the library's kernel
// writes into the working directory when the context has MC_DEBUG and bit 1 of the type bitfield
// (preproc.cpp 1312: kernel_input.verbose; kernel.cpp dump_mesh): the port does not write them,
// the test only counts these lines. "X case" when the library crashed.
// Each case runs in a forked child (alarm(60), rerun on SIGALRM); a child prints only when it ends.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (the engine's mcut flags) and its link line (which links
// mcut/libmcut.a). Run: <binary> <an empty scratch directory> | gzip -9n > vectors.txt.gz
// (the children work in that directory: the library's .off files land there and are removed).
#include "mcut/mcut.h"
#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <map>
#include <string>
#include <tuple>
#include <vector>
#include <sys/wait.h>
#include <unistd.h>

static uint64_t g_state = 0x44454247ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }

static std::string out;
static void pr(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void pr(const char *fmt, ...)
{
    char buf[8192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    out += buf;
}
static uint64_t db(double v) { uint64_t u; std::memcpy(&u, &v, 8); return u; }

struct Mesh {
    std::vector<double> v;
    std::vector<uint32_t> idx;
    std::vector<uint32_t> sizes;
};

// a box of n x n x n cells on each face (each cell two triangles, or one quad)
static void add_box(Mesh &m, int n, bool quads)
{
    std::map<std::tuple<int, int, int>, uint32_t> ids;
    const uint32_t base = uint32_t(m.v.size() / 3);
    auto vid = [&](int i, int j, int k) {
        auto key = std::make_tuple(i, j, k);
        auto it = ids.find(key);
        if (it != ids.end()) return it->second;
        uint32_t id = base + uint32_t(ids.size());
        m.v.push_back(double(i) / n * 2 - 1);
        m.v.push_back(double(j) / n * 2 - 1);
        m.v.push_back(double(k) / n * 2 - 1);
        ids[key] = id;
        return id;
    };
    for (int axis = 0; axis < 3; ++axis)
        for (int side = 0; side < 2; ++side)
            for (int a = 0; a < n; ++a)
                for (int b = 0; b < n; ++b) {
                    uint32_t q[4];
                    int c[4][2] = { { a, b }, { a + 1, b }, { a + 1, b + 1 }, { a, b + 1 } };
                    for (int t = 0; t < 4; ++t) {
                        int p[3];
                        p[axis] = side * n;
                        p[(axis + 1) % 3] = c[t][0];
                        p[(axis + 2) % 3] = c[t][1];
                        q[t] = vid(p[0], p[1], p[2]);
                    }
                    if (side == 0) std::swap(q[1], q[3]);
                    if (quads) {
                        m.idx.insert(m.idx.end(), q, q + 4);
                        m.sizes.push_back(4);
                    } else {
                        uint32_t t1[3] = { q[0], q[1], q[2] }, t2[3] = { q[0], q[2], q[3] };
                        m.idx.insert(m.idx.end(), t1, t1 + 3);
                        m.idx.insert(m.idx.end(), t2, t2 + 3);
                        m.sizes.push_back(3);
                        m.sizes.push_back(3);
                    }
                }
}

static void add_octahedron(Mesh &m)
{
    const double p[6][3] = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 } };
    for (auto &q : p) m.v.insert(m.v.end(), q, q + 3);
    const uint32_t f[8][3] = { { 0, 2, 4 }, { 2, 1, 4 }, { 1, 3, 4 }, { 3, 0, 4 }, { 2, 0, 5 }, { 1, 2, 5 }, { 3, 1, 5 }, { 0, 3, 5 } };
    for (auto &t : f) {
        m.idx.insert(m.idx.end(), t, t + 3);
        m.sizes.push_back(3);
    }
}

static void add_tetrahedron(Mesh &m)
{
    const double p[4][3] = { { 1, 1, 1 }, { 1, -1, -1 }, { -1, 1, -1 }, { -1, -1, 1 } };
    for (auto &q : p) m.v.insert(m.v.end(), q, q + 3);
    const uint32_t f[4][3] = { { 0, 1, 2 }, { 0, 3, 1 }, { 0, 2, 3 }, { 1, 3, 2 } };
    for (auto &t : f) {
        m.idx.insert(m.idx.end(), t, t + 3);
        m.sizes.push_back(3);
    }
}

// an open square sheet of n x n cells in the z = 0 plane
static void add_sheet(Mesh &m, int n)
{
    for (int j = 0; j <= n; ++j)
        for (int i = 0; i <= n; ++i) {
            m.v.push_back(double(i) / n * 2 - 1);
            m.v.push_back(double(j) / n * 2 - 1);
            m.v.push_back(0);
        }
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
            uint32_t a = j * (n + 1) + i, b = a + 1, c = a + n + 2, d = a + n + 1;
            uint32_t t1[3] = { a, b, c }, t2[3] = { a, c, d };
            m.idx.insert(m.idx.end(), t1, t1 + 3);
            m.idx.insert(m.idx.end(), t2, t2 + 3);
            m.sizes.push_back(3);
            m.sizes.push_back(3);
        }
}

static void transform(Mesh &m, size_t first, double sx, double sy, double sz, double ax, double ay, double az, double tx, double ty, double tz)
{
    for (size_t i = first * 3; i < m.v.size(); i += 3) {
        double x = m.v[i] * sx, y = m.v[i + 1] * sy, z = m.v[i + 2] * sz;
        double y1 = std::cos(ax) * y - std::sin(ax) * z, z1 = std::sin(ax) * y + std::cos(ax) * z;
        double x2 = std::cos(ay) * x + std::sin(ay) * z1, z2 = -std::sin(ay) * x + std::cos(ay) * z1;
        double x3 = std::cos(az) * x2 - std::sin(az) * y1, y3 = std::sin(az) * x2 + std::cos(az) * y1;
        m.v[i] = x3 + tx;
        m.v[i + 1] = y3 + ty;
        m.v[i + 2] = z2 + tz;
    }
}

static Mesh shape(int kind)
{
    Mesh m;
    switch (kind) {
    case 0: add_box(m, 1, false); break;
    case 1: add_box(m, 2, false); break;
    case 2: add_octahedron(m); break;
    case 3: add_tetrahedron(m); break;
    case 4: add_box(m, 1, true); break;
    case 5: add_box(m, 2, true); break;
    default: add_sheet(m, 1 + int(lcg() % 3)); break;
    }
    return m;
}

static void random_pose(Mesh &m)
{
    transform(m, 0, 0.5 + urand(), 0.5 + urand(), 0.5 + urand(), urand() * 3, urand() * 3, urand() * 3, urand() - 0.5, urand() - 0.5, urand() - 0.5);
}

// one of the array defects client_input_arrays_to_hmesh reports
static void damage(Mesh &m, int what)
{
    const size_t nf = m.sizes.size();
    const size_t f = lcg() % nf;
    size_t off = 0;
    for (size_t k = 0; k < f; ++k) off += m.sizes[k];
    switch (what) {
    case 0: // a face of two vertices
        m.idx.erase(m.idx.begin() + off + 2, m.idx.begin() + off + m.sizes[f]);
        m.sizes[f] = 2;
        break;
    case 1: // an index out of range
        m.idx[off + lcg() % m.sizes[f]] = uint32_t(m.v.size() / 3) + lcg() % 4;
        break;
    case 2: // an index twice in a face
        m.idx[off + 1] = m.idx[off];
        break;
    default: { // a face added twice
        std::vector<uint32_t> copy(m.idx.begin() + off, m.idx.begin() + off + m.sizes[f]);
        m.idx.insert(m.idx.end(), copy.begin(), copy.end());
        m.sizes.push_back(m.sizes[f]);
        break;
    }
    }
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

struct Control {
    McDebugSource source;
    McDebugType type;
    McDebugSeverity severity;
    bool enabled;
};

static void MCAPI_CALL debug_output(McDebugSource source, McDebugType type, unsigned int id, McDebugSeverity severity, size_t length, const char *message, const void *userParam)
{
    std::string text(message);
    for (char &ch : text)
        if (ch == '\n') ch = '~';
    pr("M %u %u %u %u %zu %zu %s\n", unsigned(source), unsigned(type), id, unsigned(severity), length, size_t(userParam), text.c_str());
}

static uint64_t fnv(const unsigned char *p, size_t n)
{
    uint64_t h = 1469598103934665603ULL;
    for (size_t k = 0; k < n; ++k) h = (h ^ p[k]) * 1099511628211ULL;
    return h;
}

static McContext ctx;

// one read of the internal log: "L tag result numFetched | sources | types | severities | lengths | text"
static void read_log(const char *tag, McContext c, McUint32 count, McSize buf_size, int arrays, bool with_text, bool with_fetched)
{
    const size_t n = std::max<size_t>(count, 1) + 1;
    std::vector<McDebugSource> sources(n, McDebugSource(0xA5A5A5A5u));
    std::vector<McDebugType> types(n, McDebugType(0xA5A5A5A5u));
    std::vector<McDebugSeverity> severities(n, McDebugSeverity(0xA5A5A5A5u));
    std::vector<McSize> lengths(n, McSize(0xA5A5));
    std::vector<McChar> text(buf_size + 64, '#');
    McUint32 fetched = 7777;
    McResult r = mcGetDebugMessageLog(c, count, buf_size, (arrays & 1) ? sources.data() : NULL, (arrays & 2) ? types.data() : NULL, (arrays & 4) ? severities.data() : NULL,
        (arrays & 8) ? lengths.data() : NULL, with_text ? text.data() : NULL, with_fetched ? &fetched : NULL);
    pr("L %s %d %u |", tag, int(r), unsigned(fetched));
    const size_t shown = std::min<size_t>(n, size_t(fetched == 7777 ? 0 : fetched) + 1);
    for (size_t k = 0; k < shown; ++k) pr(" %x", unsigned(sources[k]));
    pr(" |");
    for (size_t k = 0; k < shown; ++k) pr(" %x", unsigned(types[k]));
    pr(" |");
    for (size_t k = 0; k < shown; ++k) pr(" %x", unsigned(severities[k]));
    pr(" |");
    for (size_t k = 0; k < shown; ++k) pr(" %zx", size_t(lengths[k]));
    size_t end = text.size();
    while (end > 0 && text[end - 1] == '#') --end;
    std::string t((const char *)text.data(), end);
    for (char &ch : t)
        if (ch == '\n') ch = '~';
    pr(" | %s\n", t.c_str());
}

static void list_off_files(bool print)
{
    std::vector<std::string> names;
    if (DIR *d = opendir(".")) {
        while (dirent *e = readdir(d)) {
            std::string n = e->d_name;
            if (n.size() > 4 && n.compare(n.size() - 4, 4, ".off") == 0) names.push_back(n);
        }
        closedir(d);
    }
    std::sort(names.begin(), names.end());
    for (const std::string &n : names) {
        std::vector<unsigned char> bytes;
        if (FILE *f = std::fopen(n.c_str(), "rb")) {
            unsigned char b[4096];
            size_t k;
            while ((k = std::fread(b, 1, sizeof(b), f)) > 0) bytes.insert(bytes.end(), b, b + k);
            std::fclose(f);
        }
        if (print) pr("OFF %s %zu %016" PRIx64 "\n", n.c_str(), bytes.size(), fnv(bytes.data(), bytes.size()));
        std::remove(n.c_str());
    }
}

static void run_case(McFlags context_flags, McFlags dispatch_flags, int callback_mode, size_t user_param, const std::vector<Control> &controls, const Mesh &a, const Mesh &b)
{
    McResult err = mcCreateContext(&ctx, context_flags);
    if (err != MC_NO_ERROR) { pr("E ctx %d\n", int(err)); return; }
    if (callback_mode == 1) pr("CB %d\n", int(mcDebugMessageCallback(ctx, debug_output, (const McVoid *)user_param)));
    if (callback_mode == 2) pr("CB %d\n", int(mcDebugMessageCallback(ctx, NULL, (const McVoid *)user_param)));
    if (callback_mode == 3) pr("CB %d\n", int(mcDebugMessageCallback(MC_NULL_HANDLE, debug_output, (const McVoid *)user_param)));
    for (const Control &k : controls) pr("CT %d\n", int(mcDebugMessageControl(ctx, k.source, k.type, k.severity, k.enabled)));
    err = mcDispatch(ctx, dispatch_flags, a.v.data(), a.idx.data(), a.sizes.data(), uint32_t(a.v.size() / 3), uint32_t(a.sizes.size()),
                     b.v.data(), b.idx.data(), b.sizes.data(), uint32_t(b.v.size() / 3), uint32_t(b.sizes.size()));
    uint32_t ncc = 0;
    if (err == MC_NO_ERROR) mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, 0, NULL, &ncc);
    pr("E %d %u\n", int(err), ncc);
    list_off_files(true);
    std::vector<McConnectedComponent> ccs(ncc);
    if (ncc > 0) mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, ncc, ccs.data(), NULL);
    for (uint32_t k = 0; k < ncc; ++k) {
        McSize nb = 0;
        McResult r = mcGetConnectedComponentData(ctx, ccs[k], MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION, 0, NULL, &nb);
        std::vector<uint32_t> tri(std::max<size_t>(1, nb / 4), 0xA5A5A5A5u);
        if (r == MC_NO_ERROR) r = mcGetConnectedComponentData(ctx, ccs[k], MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION, nb, tri.data(), NULL);
        pr("T %u %d %zu %016" PRIx64 "\n", k, int(r), size_t(nb), fnv((const unsigned char *)tri.data(), tri.size() * 4));
    }
    // the internal log, read in several ways (the first read reports itself through dbg_cb)
    read_log("null", ctx, 4, 100, 15, false, true);
    read_log("all", ctx, 1000, 1 << 16, 15, true, true);
    read_log("two", ctx, 2, 1 << 16, 8, true, true);
    read_log("small", ctx, 1000, 30, 15, true, true);
    read_log("types", ctx, 3, 1 << 16, 2, true, true);
    read_log("zero", ctx, 0, 100, 15, true, true);
    read_log("nobuf", ctx, 4, 0, 15, true, true);
    read_log("nofetch", ctx, 4, 100, 15, true, false);
    read_log("nullctx", MC_NULL_HANDLE, 4, 100, 15, true, true);
    pr("R %d\n", int(mcReleaseContext(ctx)));
    read_log("deadctx", ctx, 4, 100, 15, true, true);
    pr("CT %d\n", int(mcDebugMessageControl(ctx, MC_DEBUG_SOURCE_ALL, MC_DEBUG_TYPE_ALL, MC_DEBUG_SEVERITY_ALL, true)));
    pr("CB %d\n", int(mcDebugMessageCallback(ctx, debug_output, NULL)));
}

int main(int argc, char **argv)
{
    if (argc < 2 || chdir(argv[1]) != 0) {
        std::fprintf(stderr, "usage: %s <an empty scratch directory>\n", argv[0]);
        return 2;
    }
    static char obuf[1 << 22];
    std::setvbuf(stdout, obuf, _IOFBF, sizeof(obuf));
    static const McFlags ops[4] = { MC_DISPATCH_FILTER_FRAGMENT_SEALING_INSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_ABOVE,
                                    MC_DISPATCH_FILTER_FRAGMENT_SEALING_OUTSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_BELOW,
                                    MC_DISPATCH_FILTER_FRAGMENT_SEALING_INSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_BELOW,
                                    MC_DISPATCH_FILTER_FRAGMENT_SEALING_OUTSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_ABOVE };
    static const McDebugSource sources[4] = { MC_DEBUG_SOURCE_ALL, MC_DEBUG_SOURCE_KERNEL, MC_DEBUG_SOURCE_API, McDebugSource(0) };
    static const McDebugType types[5] = { MC_DEBUG_TYPE_ALL, MC_DEBUG_TYPE_ERROR, MC_DEBUG_TYPE_DEPRECATED_BEHAVIOR, MC_DEBUG_TYPE_OTHER,
                                          McDebugType(MC_DEBUG_TYPE_ERROR | MC_DEBUG_TYPE_OTHER) };
    static const McDebugSeverity severities[6] = { MC_DEBUG_SEVERITY_ALL, MC_DEBUG_SEVERITY_HIGH, MC_DEBUG_SEVERITY_MEDIUM, MC_DEBUG_SEVERITY_LOW,
                                                   MC_DEBUG_SEVERITY_NOTIFICATION, McDebugSeverity(MC_DEBUG_SEVERITY_HIGH | MC_DEBUG_SEVERITY_LOW) };
    const int cases = 480;
    for (int c = 0; c < cases; ++c) {
        // the inputs are drawn in the parent, so every case sees the same generator state
        Mesh a = shape(int(lcg() % 6));
        Mesh b = shape(int(lcg() % 7));
        random_pose(a);
        const int family = int(lcg() % 12);
        if (family == 5) {
            // axis-aligned, sharing coordinates: general-position violations and perturbation
            a = shape(int(lcg() % 2));
            transform(b, 0, 1, 1, 1, 0, 0, 0, double(int(lcg() % 3)) * 0.5, double(int(lcg() % 3)) * 0.5, 0);
        } else {
            random_pose(b);
        }
        if (family == 6)
            for (size_t i = 0; i < b.v.size(); i += 3) b.v[i] += 9; // apart
        if (family == 7) damage(a, int(lcg() % 4));
        if (family == 8) damage(b, int(lcg() % 4));
        if (family == 9) {
            // a source (or cut mesh) of two components
            Mesh &m = (lcg() % 2) ? a : b;
            const size_t first = m.v.size() / 3;
            add_tetrahedron(m);
            for (size_t k = m.idx.size() - 12; k < m.idx.size(); ++k) m.idx[k] += uint32_t(first);
            transform(m, first, 0.3, 0.3, 0.3, 0, 0, 0, 5, 5, 5);
        }
        if (family == 10) {
            // a box of quads with one corner moved off its faces' planes
            Mesh &m = (lcg() % 2) ? a : b;
            m = shape(4 + int(lcg() % 2));
            m.v[0] += 0.25;
            m.v[1] -= 0.125;
            random_pose(m);
        }
        McFlags dispatch_flags = MC_DISPATCH_VERTEX_ARRAY_DOUBLE;
        if (c % 5 != 4) dispatch_flags |= MC_DISPATCH_ENFORCE_GENERAL_POSITION;
        if (c % 7 == 6)
            dispatch_flags |= MC_DISPATCH_FILTER_ALL;
        else
            dispatch_flags |= ops[lcg() % 4];
        // the context, the callback and the control calls
        McFlags context_flags = MC_DEBUG;
        int callback_mode = 1;
        std::vector<Control> controls;
        switch (c % 6) {
        case 0: // MeshBoolean.cpp 656-666
            context_flags = 0;
            controls.push_back({ MC_DEBUG_SOURCE_ALL, MC_DEBUG_TYPE_ERROR, MC_DEBUG_SEVERITY_MEDIUM, true });
            break;
        case 1: // MeshBoolean.cpp's calls on a debug context
            controls.push_back({ MC_DEBUG_SOURCE_ALL, MC_DEBUG_TYPE_ERROR, MC_DEBUG_SEVERITY_MEDIUM, true });
            break;
        case 2: // everything, to the callback
            controls.push_back({ MC_DEBUG_SOURCE_ALL, MC_DEBUG_TYPE_ALL, MC_DEBUG_SEVERITY_ALL, true });
            break;
        case 3: // everything, to the internal log
            callback_mode = (lcg() % 4 == 0) ? 2 + int(lcg() % 2) : 0;
            controls.push_back({ MC_DEBUG_SOURCE_ALL, MC_DEBUG_TYPE_ALL, MC_DEBUG_SEVERITY_ALL, true });
            break;
        default: { // drawn control calls; case 5 to the internal log
            if (c % 6 == 5) callback_mode = 0;
            if (lcg() % 8 == 0) context_flags = 0;
            const int n = int(lcg() % 4);
            for (int k = 0; k < n; ++k) {
                Control ct;
                // the valid values more often than the refused ones
                ct.source = sources[(lcg() % 5 == 0) ? 2 + lcg() % 2 : lcg() % 2];
                ct.type = types[(lcg() % 6 == 0) ? 4 : lcg() % 4];
                ct.severity = severities[(lcg() % 6 == 0) ? 5 : lcg() % 5];
                ct.enabled = (k == 0) || (lcg() % 3 != 0);
                controls.push_back(ct);
            }
            if (lcg() % 3 == 0) {
                // everything on, then some of it off
                controls.insert(controls.begin(), Control{ MC_DEBUG_SOURCE_ALL, MC_DEBUG_TYPE_ALL, MC_DEBUG_SEVERITY_ALL, true });
                controls.push_back({ sources[lcg() % 2], types[lcg() % 4], severities[lcg() % 5], false });
            }
            break;
        }
        }
        const size_t user_param = 0x1000 + size_t(c);
        for (int attempt = 0; attempt < 4; ++attempt) {
            std::fflush(stdout);
            pid_t pid = fork();
            if (pid == 0) {
                alarm(60);
                out.clear();
                // the library prints its own lines to stdout (a licence note per context, the
                // kernel's hole-filling notes): they go to /dev/null, the case's lines to the pipe
                const int out_fd = dup(1);
                if (!std::freopen("/dev/null", "w", stdout)) _exit(3);
                list_off_files(false); // what a crashed or stopped child left
                pr("C %d %u %u %d %zu\n", c, unsigned(context_flags), unsigned(dispatch_flags), callback_mode, user_param);
                print_mesh(a);
                print_mesh(b);
                for (const Control &k : controls) pr("PC %u %u %u %d\n", unsigned(k.source), unsigned(k.type), unsigned(k.severity), int(k.enabled));
                pr("B\n");
                run_case(context_flags, dispatch_flags, callback_mode, user_param, controls, a, b);
                pr("D %d\n", c);
                for (size_t done = 0; done < out.size();) {
                    const ssize_t k = write(out_fd, out.data() + done, out.size() - done);
                    if (k <= 0) _exit(4);
                    done += size_t(k);
                }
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
