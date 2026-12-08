// Native vectors for crates/mcut-min/tests/triangulate_face_native_parity.rs: frontend.cpp's
// triangulate_face from the libmcut.a the engine links, on every face of fixed-seed meshes built
// with hmesh_t: grids of quads with cells merged into concave polygons (planar and slightly warped),
// closed prisms (every face has neighbours: the winding-order test mesh and the seed edge), single
// polygons with a vertex repeated next to itself or across a slit (the two perturbation arms),
// a slit whose repeated vertex has collinear neighbours (the parallel arm),
// each mesh rotated at random so the projection axis and winding flip vary. The context comes from
// mcCreateContext with flags 0, as MeshBoolean.cpp's. Printed: the mesh (vertex bits, faces) and
// each face's triangulation (face-vertex indices) or the exception's text.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (as libmcut.a is built), and its link line, which links
// mcut/libmcut.a. Run: <binary> | gzip -9n > vectors.txt.gz
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>
#include "mcut/internal/frontend.h"
#include "mcut/internal/hmesh.h"
#include "mcut/mcut.h"

void triangulate_face(std::vector<uint32_t> &cc_face_triangulation, const std::shared_ptr<context_t> &context_uptr, const uint32_t cc_face_vcount, const std::vector<vertex_descriptor_t> &cc_face_vertices, const hmesh_t &cc, const fd_t cc_face_iter);

static uint64_t g_state = 0x7A1F4CE5ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

struct M {
    std::vector<vec3> v;
    std::vector<std::vector<int>> f;
};

static M grid() {
    M m;
    int nx = 2 + lcg() % 5, ny = 2 + lcg() % 5;
    double warp = (lcg() % 3 == 0) ? 1e-3 : 0.0;
    for (int j = 0; j <= ny; ++j)
        for (int i = 0; i <= nx; ++i) m.v.push_back(vec3(i, j, warp * ((i * 7 + j * 3) % 5)));
    auto id = [&](int i, int j) { return j * (nx + 1) + i; };
    std::vector<bool> used(nx * ny, false);
    // an L-shaped merged polygon of three cells sometimes
    if (nx >= 2 && ny >= 2 && lcg() % 2) {
        int i = lcg() % (nx - 1), j = lcg() % (ny - 1);
        used[j * nx + i] = used[j * nx + i + 1] = used[(j + 1) * nx + i] = true;
        m.f.push_back({ id(i, j), id(i + 1, j), id(i + 2, j), id(i + 2, j + 1), id(i + 1, j + 1), id(i + 1, j + 2), id(i, j + 2), id(i, j + 1) });
    }
    for (int j = 0; j < ny; ++j)
        for (int i = 0; i < nx; ++i) {
            if (used[j * nx + i]) continue;
            if (lcg() % 3 == 0) {
                m.f.push_back({ id(i, j), id(i + 1, j), id(i + 1, j + 1) });
                m.f.push_back({ id(i, j), id(i + 1, j + 1), id(i, j + 1) });
            } else
                m.f.push_back({ id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1) });
        }
    return m;
}

static M prism() {
    M m;
    int n = 3 + lcg() % 9;
    double h = 0.5 + urand();
    for (int k = 0; k < n; ++k) {
        double a = 6.283185307179586 * k / n;
        m.v.push_back(vec3(std::cos(a), std::sin(a), 0));
    }
    for (int k = 0; k < n; ++k) {
        double a = 6.283185307179586 * k / n;
        m.v.push_back(vec3(std::cos(a), std::sin(a), h));
    }
    std::vector<int> bot, top;
    for (int k = n - 1; k >= 0; --k) bot.push_back(k);
    for (int k = 0; k < n; ++k) top.push_back(n + k);
    m.f.push_back(bot);
    m.f.push_back(top);
    for (int k = 0; k < n; ++k) m.f.push_back({ k, (k + 1) % n, n + (k + 1) % n, n + k });
    return m;
}

static M slit(bool adjacent) {
    M m;
    if (adjacent) { // an n-gon with one vertex repeated right after itself
        int n = 4 + lcg() % 6;
        int d = lcg() % n;
        std::vector<int> face;
        for (int k = 0; k < n; ++k) {
            double a = 6.283185307179586 * k / n;
            m.v.push_back(vec3(std::cos(a), std::sin(a), 0));
            face.push_back(int(m.v.size()) - 1);
            if (k == d) {
                m.v.push_back(m.v.back());
                face.push_back(int(m.v.size()) - 1);
            }
        }
        m.f.push_back(face);
    } else { // a square with a slit: the slit's mouth vertex appears twice, apart
        double w = 2 + (lcg() % 3), s = 1 + (lcg() % 2) * 0.5;
        m.v = { vec3(0, 0, 0), vec3(w, 0, 0), vec3(w, w, 0), vec3(w / 2, w, 0), vec3(w / 2, w - s, 0), vec3(w / 2, w, 0), vec3(0, w, 0) };
        if (lcg() % 2) m.v[4] = vec3(w / 2 + 0.3, w - s, 0); // a bent slit
        m.f.push_back({ 0, 1, 2, 3, 4, 5, 6 });
    }
    return m;
}

static M random_polygon() { // a slit whose repeated mouth vertex has collinear neighbours (parallel arm)
    M m;
    double w = 2 + (lcg() % 3), s = 1 + (lcg() % 2) * 0.5, up = 1 + (lcg() % 3) * 0.5;
    m.v = { vec3(0, 0, 0), vec3(w, 0, 0), vec3(w, w, 0), vec3(w / 2, w, 0), vec3(w / 2, w - s, 0), vec3(w / 2, w, 0), vec3(w / 2, w + up, 0), vec3(0, w + up, 0) };
    m.f.push_back({ 0, 1, 2, 3, 4, 5, 6, 7 });
    return m;
}

int main() {
    McContext ctx = MC_NULL_HANDLE;
    mcCreateContext(&ctx, 0);
    std::shared_ptr<context_t> cp = g_contexts.find_first_if([=](const std::shared_ptr<context_t> c) { return c->m_user_handle == ctx; });
    for (int c = 0; c < 700; ++c) {
        int kind = lcg() % 5;
        M m = kind == 0 ? grid() : kind == 1 ? prism() : kind == 4 ? random_polygon() : slit(lcg() % 2);
        // a random rotation (axis-angle) and a scale
        double ax = urand() - 0.5, ay = urand() - 0.5, az = urand() - 0.5, an = urand() * 6.28;
        double l = std::sqrt(ax * ax + ay * ay + az * az);
        ax /= l; ay /= l; az /= l;
        double cs = std::cos(an), sn = std::sin(an), t = 1 - cs, sc = 0.5 + urand() * 10;
        if (lcg() % 4 == 0) { cs = 1; sn = 0; t = 0; } // axis-aligned sometimes
        for (auto &p : m.v) {
            double x = p.x(), y = p.y(), z = p.z();
            p = vec3(sc * ((t * ax * ax + cs) * x + (t * ax * ay - sn * az) * y + (t * ax * az + sn * ay) * z),
                     sc * ((t * ax * ay + sn * az) * x + (t * ay * ay + cs) * y + (t * ay * az - sn * ax) * z),
                     sc * ((t * ax * az - sn * ay) * x + (t * ay * az + sn * ax) * y + (t * az * az + cs) * z));
        }
        hmesh_t cc;
        for (auto &p : m.v) cc.add_vertex(p);
        std::printf("C %d %zu %zu\n", c, m.v.size(), m.f.size());
        for (auto &p : m.v) std::printf("V %llx %llx %llx\n", bits(p.x()), bits(p.y()), bits(p.z()));
        std::vector<fd_t> fds;
        for (auto &f : m.f) {
            std::vector<vd_t> vi;
            for (int x : f) vi.push_back(vd_t(x));
            fd_t fd = cc.add_face(vi);
            std::printf("F %zu", f.size());
            for (int x : f) std::printf(" %d", x);
            std::printf(" %u\n", (unsigned) fd);
            fds.push_back(fd);
        }
        for (fd_t fd : fds) {
            if (fd == hmesh_t::null_face()) continue;
            std::vector<vd_t> verts = cc.get_vertices_around_face(fd);
            std::vector<uint32_t> tri;
            try {
                triangulate_face(tri, cp, (uint32_t) verts.size(), verts, cc, fd);
            } catch (const std::runtime_error &ex) {
                std::printf("E %u %s\n", (unsigned) fd, ex.what());
                continue;
            }
            std::printf("T %u %zu", (unsigned) fd, tri.size());
            for (auto x : tri) std::printf(" %u", x);
            std::printf("\n");
        }
    }
    mcReleaseContext(ctx);
    return 0;
}
