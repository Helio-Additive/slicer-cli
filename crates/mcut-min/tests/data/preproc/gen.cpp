// Native vectors for crates/mcut-min/tests/preproc_native_parity.rs: mcut's
// client_input_arrays_to_hmesh, is_coplanar and check_input_mesh (preproc.cpp) and
// find_connected_components (kernel.cpp), from the libmcut.a the engine links, on fixed-seed input
// arrays: closed cubes (quads or triangles), tetrahedra, two disjoint cubes, open grids, triangle
// soups, float and double vertex arrays, face-size arrays or none (triangles), a perturbation,
// non-coplanar quads, and broken input (a face of two vertices, an index out of range, an index
// twice, a face on an edge already used on its side). The context comes from mcCreateContext with
// flags 0, as MeshBoolean.cpp's (its pool has no helper thread). Printed: the result, the box
// diagonal, the whole half-edge mesh (arrays read through `private` made public), and for a mesh
// that converted, check_input_mesh, is_coplanar of each face and find_connected_components.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (as libmcut.a is built), and its link line, which links
// mcut/libmcut.a. Run: <binary> | gzip -9n > vectors.txt.gz
#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#define private public
#include "mcut/internal/hmesh.h"
#undef private
#include "mcut/internal/frontend.h"
#include "mcut/internal/kernel.h"
#include "mcut/mcut.h"

bool client_input_arrays_to_hmesh(std::shared_ptr<context_t> &context_ptr, McFlags dispatchFlags, hmesh_t &halfedgeMesh, double &bboxDiagonal, const void *pVertices, const uint32_t *pFaceIndices, const uint32_t *pFaceSizes, const uint32_t numVertices, const uint32_t numFaces, const vec3 *perturbation);
bool is_coplanar(const hmesh_t &m, const fd_t &f, int &fv_count);
bool check_input_mesh(std::shared_ptr<context_t> &context_ptr, const hmesh_t &m);

static uint64_t g_state = 0x50524550524FULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static unsigned fbits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }

struct Input {
    std::vector<double> v;
    std::vector<uint32_t> idx;
    std::vector<uint32_t> sizes;
};

static void add_cube(Input &in, double ox, double oy, double oz, double s, bool tris, double twist) {
    uint32_t b = uint32_t(in.v.size() / 3);
    for (int k = 0; k < 8; ++k) {
        double x = ox + ((k & 1) ? s : 0), y = oy + ((k & 2) ? s : 0), z = oz + ((k & 4) ? s : 0);
        if (k == 7) z += twist;
        in.v.push_back(x);
        in.v.push_back(y);
        in.v.push_back(z);
    }
    const int q[6][4] = { { 0, 2, 3, 1 }, { 4, 5, 7, 6 }, { 0, 1, 5, 4 }, { 2, 6, 7, 3 }, { 0, 4, 6, 2 }, { 1, 3, 7, 5 } };
    for (auto &f : q) {
        if (tris) {
            uint32_t t1[3] = { b + f[0], b + f[1], b + f[2] }, t2[3] = { b + f[0], b + f[2], b + f[3] };
            in.idx.insert(in.idx.end(), t1, t1 + 3);
            in.idx.insert(in.idx.end(), t2, t2 + 3);
            in.sizes.push_back(3);
            in.sizes.push_back(3);
        } else {
            for (int k = 0; k < 4; ++k) in.idx.push_back(b + f[k]);
            in.sizes.push_back(4);
        }
    }
}

static void add_tetra(Input &in) {
    uint32_t b = uint32_t(in.v.size() / 3);
    for (int k = 0; k < 4; ++k) {
        in.v.push_back(urand() * 2 - 1);
        in.v.push_back(urand() * 2 - 1);
        in.v.push_back(urand() * 2 - 1);
    }
    const int t[4][3] = { { 0, 2, 1 }, { 0, 1, 3 }, { 1, 2, 3 }, { 0, 3, 2 } };
    for (auto &f : t) {
        for (int k = 0; k < 3; ++k) in.idx.push_back(b + f[k]);
        in.sizes.push_back(3);
    }
}

static void add_grid(Input &in) {
    uint32_t b = uint32_t(in.v.size() / 3);
    int nx = 1 + lcg() % 5, ny = 1 + lcg() % 5;
    for (int j = 0; j <= ny; ++j)
        for (int i = 0; i <= nx; ++i) {
            in.v.push_back(i * 0.5);
            in.v.push_back(j * 0.25);
            in.v.push_back((lcg() % 4 == 0) ? 0.01 * urand() : 0.0);
        }
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            uint32_t a = b + j * (nx + 1) + i;
            uint32_t f[4] = { a, a + 1, a + nx + 2, a + nx + 1 };
            in.idx.insert(in.idx.end(), f, f + 4);
            in.sizes.push_back(4);
        }
}

static void add_soup(Input &in) {
    int nt = 1 + lcg() % 6;
    for (int t = 0; t < nt; ++t) {
        uint32_t b = uint32_t(in.v.size() / 3);
        for (int k = 0; k < 9; ++k) in.v.push_back(urand() * 3);
        for (int k = 0; k < 3; ++k) in.idx.push_back(b + k);
        in.sizes.push_back(3);
    }
}

static void dump(const hmesh_t &m) {
    std::printf("S %zu %zu %zu %zu\n", m.m_vertices.size(), m.m_edges.size(), m.m_halfedges.size(), m.m_faces.size());
    for (auto &v : m.m_vertices) {
        std::printf("SV %llx %llx %llx %zu", bits(v.p.x()), bits(v.p.y()), bits(v.p.z()), v.m_halfedges.size());
        for (auto h : v.m_halfedges) std::printf(" %u", (unsigned) h);
        std::printf("\n");
    }
    for (auto &h : m.m_halfedges) std::printf("SH %u %u %u %u %u %u\n", (unsigned) h.t, (unsigned) h.f, (unsigned) h.o, (unsigned) h.n, (unsigned) h.p, (unsigned) h.e);
    for (auto &f : m.m_faces) {
        std::printf("SF %zu", f.m_halfedges.size());
        for (auto h : f.m_halfedges) std::printf(" %u", (unsigned) h);
        std::printf("\n");
    }
}

int main() {
    McContext ctx = MC_NULL_HANDLE;
    mcCreateContext(&ctx, 0);
    std::shared_ptr<context_t> cp = g_contexts.find_first_if([=](const std::shared_ptr<context_t> c) { return c->m_user_handle == ctx; });

    const int NCASES = 700;
    for (int c = 0; c < NCASES; ++c) {
        Input in;
        int kind = lcg() % 7;
        bool tris = lcg() % 2;
        if (kind == 0) add_cube(in, urand(), urand(), urand(), 0.5 + urand(), tris, 0.0);
        else if (kind == 1) add_tetra(in);
        else if (kind == 2) { add_cube(in, 0, 0, 0, 1, tris, 0.0); add_cube(in, 3, 0, 0, 1, tris, 0.0); }
        else if (kind == 3) add_grid(in);
        else if (kind == 4) add_soup(in);
        else if (kind == 5) add_cube(in, 0, 0, 0, 1, false, (lcg() % 2) ? 1e-3 : 1e-9); // non-coplanar quad
        else { add_cube(in, 0, 0, 0, 1, tris, 0.0); add_tetra(in); }
        // broken input
        int broken = (lcg() % 5 == 0) ? 1 + lcg() % 4 : 0;
        bool all_tris = std::all_of(in.sizes.begin(), in.sizes.end(), [](uint32_t s) { return s == 3; });
        if (broken == 1 && !in.sizes.empty()) { // a face of two vertices
            size_t f = lcg() % in.sizes.size();
            size_t off = 0;
            for (size_t k = 0; k < f; ++k) off += in.sizes[k];
            in.idx.erase(in.idx.begin() + off + in.sizes[f] - 1);
            in.sizes[f] -= 1;
            if (in.sizes[f] >= 3) in.sizes[f] = 2, in.idx.erase(in.idx.begin() + off + 2);
            all_tris = false;
        } else if (broken == 2) {
            in.idx[lcg() % in.idx.size()] = uint32_t(in.v.size() / 3) + lcg() % 3;
        } else if (broken == 3 && in.sizes[0] >= 3) {
            in.idx[1] = in.idx[0];
        } else if (broken == 4) { // the first face again, as a new last face
            uint32_t s0 = in.sizes[0];
            for (uint32_t k = 0; k < s0; ++k) in.idx.push_back(in.idx[k]);
            in.sizes.push_back(s0);
        }
        bool use_sizes = !(all_tris && lcg() % 2);
        bool use_float = lcg() % 3 == 0;
        bool perturb = lcg() % 3 == 0;
        vec3 pert(urand() * 1e-4, -urand() * 1e-4, urand() * 1e-4);
        std::vector<float> vf(in.v.begin(), in.v.end());
        const uint32_t nv = uint32_t(in.v.size() / 3), nf = uint32_t(in.sizes.size());
        std::printf("C %d %u %u %d %d %d\n", c, nv, nf, (int) use_sizes, (int) use_float, (int) perturb);
        std::printf("CV");
        if (use_float) for (float x : vf) std::printf(" %x", fbits(x));
        else for (double x : in.v) std::printf(" %llx", bits(x));
        std::printf("\nCI");
        for (auto x : in.idx) std::printf(" %u", x);
        std::printf("\nCS");
        for (auto x : in.sizes) std::printf(" %u", x);
        std::printf("\n");
        if (perturb) std::printf("CP %llx %llx %llx\n", bits(pert.x()), bits(pert.y()), bits(pert.z()));

        hmesh_t m;
        double diag = -1.0;
        McFlags flags = use_float ? MC_DISPATCH_VERTEX_ARRAY_FLOAT : MC_DISPATCH_VERTEX_ARRAY_DOUBLE;
        const void *vp = use_float ? (const void *) vf.data() : (const void *) in.v.data();
        bool ok = client_input_arrays_to_hmesh(cp, flags, m, diag, vp, in.idx.data(), use_sizes ? in.sizes.data() : nullptr, nv, nf, perturb ? &pert : nullptr);
        std::printf("R %d %llx\n", (int) ok, bits(diag));
        dump(m);
        if (ok) {
            bool chk = check_input_mesh(cp, m);
            std::printf("K %d", (int) chk);
            for (auto f = m.faces_begin(); f != m.faces_end(); ++f) {
                int fv = 0;
                bool cpl = is_coplanar(m, *f, fv);
                std::printf(" %d:%d", (int) cpl, fv);
            }
            std::printf("\n");
            std::vector<int> fccmap, vc, fc;
            int n = find_connected_components(cp->get_shared_compute_threadpool(), fccmap, m, vc, fc);
            std::printf("N %d |", n);
            for (int x : fccmap) std::printf(" %d", x);
            std::printf(" |");
            for (int x : vc) std::printf(" %d", x);
            std::printf(" |");
            for (int x : fc) std::printf(" %d", x);
            std::printf("\n");
        }
    }
    mcReleaseContext(ctx);
    return 0;
}
