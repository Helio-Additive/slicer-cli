// Native vectors for crates/mcut-min/tests/kernel_helpers_native_parity.rs: kernel.cpp's free
// helpers from the libmcut.a the engine links: linear_projection_sort (points on a line with
// repeated positions, so that libc++'s std::sort meets equal keys), have_same_coordinate,
// mesh_is_closed (closed and opened meshes, faces removed), ps_get_ivtx_registry_entry_faces,
// is_virtual_face, mark_seam_vertices. Printed as hex bits / integers.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1, and its link line, which links mcut/libmcut.a.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include "mcut/internal/hmesh.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <utility>
#include <vector>

std::vector<vd_t> linear_projection_sort(const std::vector<std::pair<vd_t, vec3>> &points);
bool have_same_coordinate(const std::vector<std::pair<vd_t, vec3>> &bin_vertices_sorted, const int coordinate_index);
bool mesh_is_closed(const hmesh_t &mesh);
std::vector<fd_t> ps_get_ivtx_registry_entry_faces(const hmesh_t &ps, const std::pair<ed_t, fd_t> &ivtx_registry_entry);
bool is_virtual_face(const fd_t &face);
void mark_seam_vertices(std::vector<bool> &mesh_seam_vertices, hmesh_t &mesh, const int ps_num_vertices, const int m1_num_vertices_after_srcmesh_partitioning);

static uint64_t g_state = 0x4B45524E454CULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

int main() {
    for (int c = 0; c < 1500; ++c) {
        int n = 2 + lcg() % 60;
        vec3 o(urand() * 4 - 2, urand() * 4 - 2, urand() * 4 - 2), d(urand() * 2 - 1, urand() * 2 - 1, urand() * 2 - 1);
        int distinct = 1 + lcg() % 8;
        std::vector<double> ts;
        for (int k = 0; k < distinct; ++k) ts.push_back((lcg() % 2) ? urand() * 3 - 1 : double(int(lcg() % 5)) - 2);
        std::vector<std::pair<vd_t, vec3>> pts;
        for (int k = 0; k < n; ++k) {
            double t = (k < 2) ? double(k) : ts[lcg() % distinct];
            vec3 p = o + d * t;
            if (lcg() % 5 == 0) p[lcg() % 3] += 1e-12 * (lcg() % 3);
            pts.push_back(std::make_pair(vd_t(lcg() % 1000), p));
        }
        std::printf("L %d", n);
        for (auto &p : pts) std::printf(" %u %llx %llx %llx", (unsigned) p.first, bits(p.second.x()), bits(p.second.y()), bits(p.second.z()));
        std::vector<vd_t> s = linear_projection_sort(pts);
        std::printf(" |");
        for (auto v : s) std::printf(" %u", (unsigned) v);
        std::printf(" | %d %d %d\n", (int) have_same_coordinate(pts, 0), (int) have_same_coordinate(pts, 1), (int) have_same_coordinate(pts, 2));
    }
    // meshes: a closed cube of quads, then faces removed one by one
    for (int c = 0; c < 60; ++c) {
        hmesh_t m;
        for (int k = 0; k < 8; ++k) m.add_vertex(double(k & 1), double((k >> 1) & 1), double((k >> 2) & 1));
        const int q[6][4] = { { 0, 2, 3, 1 }, { 4, 5, 7, 6 }, { 0, 1, 5, 4 }, { 2, 6, 7, 3 }, { 0, 4, 6, 2 }, { 1, 3, 7, 5 } };
        int nf = 6 - (c % 3 == 0 ? 1 + lcg() % 2 : 0);
        for (int f = 0; f < nf; ++f) m.add_face({ vd_t(q[f][0]), vd_t(q[f][1]), vd_t(q[f][2]), vd_t(q[f][3]) });
        std::printf("M %d %d", c, nf);
        int nrem = lcg() % 3;
        std::vector<int> removed;
        for (int r = 0; r < nrem; ++r) {
            int f = int(lcg() % nf);
            if (std::find(removed.begin(), removed.end(), f) != removed.end()) continue;
            removed.push_back(f);
            m.remove_face(fd_t(f));
        }
        std::printf(" %zu", removed.size());
        for (int f : removed) std::printf(" %d", f);
        std::printf(" %d\n", (int) mesh_is_closed(m));
        for (auto e = m.edges_begin(); e != m.edges_end(); ++e) {
            fd_t f(lcg() % 7);
            std::vector<fd_t> fs = ps_get_ivtx_registry_entry_faces(m, std::make_pair(ed_t(*e), f));
            std::printf("E %u %u %u %u %u %d %d\n", (unsigned) *e, (unsigned) f, (unsigned) fs[0], (unsigned) fs[1], (unsigned) fs[2], (int) is_virtual_face(fs[1]), (int) is_virtual_face(fs[2]));
        }
    }
    // mark_seam_vertices on meshes of isolated vertices, with a used flag vector to resize
    for (int c = 0; c < 300; ++c) {
        hmesh_t m;
        int nv = 1 + lcg() % 30;
        for (int k = 0; k < nv; ++k) m.add_vertex(double(k), 0.0, 0.0);
        std::vector<bool> flags(lcg() % 40);
        for (size_t k = 0; k < flags.size(); ++k) flags[k] = lcg() % 2;
        int ps = int(lcg() % 35) - 2, m1 = (lcg() % 3 == 0) ? 2147483647 : int(lcg() % 35);
        std::printf("S %d %zu", nv, flags.size());
        for (bool b : flags) std::printf(" %d", (int) b);
        std::printf(" %d %d |", ps, m1);
        mark_seam_vertices(flags, m, ps, m1);
        std::printf(" %zu", flags.size());
        for (bool b : flags) std::printf(" %d", (int) b);
        std::printf("\n");
    }
    return 0;
}
