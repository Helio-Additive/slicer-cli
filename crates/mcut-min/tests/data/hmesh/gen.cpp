// Native vectors for crates/mcut-min/tests/hmesh_native_parity.rs: mcut's hmesh_t (hmesh.cpp,
// from the libmcut.a the engine links) driven by fixed-seed random operation sequences: add_vertex,
// add_edge, add_face (including faces refused on a used halfedge, which leave their partial state),
// remove_face, remove_edge (with and without its halfedges), remove_halfedge, remove_vertex,
// remove_elements, reset, and the queries (halfedge / edge between two vertices, is_insertable,
// the vertices / faces around a face or vertex, is_border, the array iterators' ++ and +=,
// std::distance on edge iterators, count_removed_elements_in_range). Only calls that are defined
// behaviour in the library are made (no source() of a halfedge whose opposite was unlinked, no
// removal of an element twice, halfedges removed by pairs). Each operation is printed with its result; each case ends with the
// whole state (every array, read through `private` made public, and the free lists).
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (as libmcut.a is built), and its link line, which links
// mcut/libmcut.a. Run: <binary> | gzip -9n > vectors.txt.gz
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <vector>
#define private public
#include "mcut/internal/hmesh.h"
#undef private

static uint64_t g_state = 0x6D657368C0DEULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static unsigned u(unsigned x) { return x; }

static bool o_valid_around(const hmesh_t &m, vd_t v) {
    for (auto h : m.m_vertices[v].m_halfedges)
        if (m.m_halfedges[h].o == hmesh_t::null_halfedge()) return false;
    return true;
}

static std::vector<vd_t> live_vertices(const hmesh_t &m) {
    std::vector<vd_t> out;
    for (uint32_t i = 0; i < m.m_vertices.size(); ++i)
        if (!m.is_removed(vd_t(i))) out.push_back(vd_t(i));
    return out;
}

static void dump(const hmesh_t &m) {
    std::printf("S %zu %zu %zu %zu\n", m.m_vertices.size(), m.m_edges.size(), m.m_halfedges.size(), m.m_faces.size());
    for (auto &v : m.m_vertices) {
        std::printf("SV %llx %llx %llx %zu", bits(v.p.x()), bits(v.p.y()), bits(v.p.z()), v.m_halfedges.size());
        for (auto h : v.m_halfedges) std::printf(" %u", u(h));
        std::printf("\n");
    }
    for (auto &e : m.m_edges) std::printf("SE %u\n", u(e.h));
    for (auto &h : m.m_halfedges) std::printf("SH %u %u %u %u %u %u\n", u(h.t), u(h.f), u(h.o), u(h.n), u(h.p), u(h.e));
    for (auto &f : m.m_faces) {
        std::printf("SF %zu", f.m_halfedges.size());
        for (auto h : f.m_halfedges) std::printf(" %u", u(h));
        std::printf("\n");
    }
    std::printf("SR %zu %zu %zu %zu", m.m_vertices_removed.size(), m.m_edges_removed.size(), m.m_halfedges_removed.size(), m.m_faces_removed.size());
    for (auto x : m.m_vertices_removed) std::printf(" %u", u(x));
    for (auto x : m.m_edges_removed) std::printf(" %u", u(x));
    for (auto x : m.m_halfedges_removed) std::printf(" %u", u(x));
    for (auto x : m.m_faces_removed) std::printf(" %u", u(x));
    std::printf("\n");
    // counts
    std::printf("SN %d %d %d %d\n", m.number_of_vertices(), m.number_of_edges(), m.number_of_halfedges(), m.number_of_faces());
    // iterators
    std::printf("IV");
    for (auto i = m.vertices_begin(); i != m.vertices_end(); ++i) std::printf(" %u", u(*i));
    std::printf("\nIE");
    for (auto i = m.edges_begin(); i != m.edges_end(); ++i) std::printf(" %u", u(*i));
    std::printf("\nIH");
    for (auto i = m.halfedges_begin(); i != m.halfedges_end(); ++i) std::printf(" %u", u(*i));
    std::printf("\nIF");
    for (auto i = m.faces_begin(); i != m.faces_end(); ++i) std::printf(" %u", u(*i));
    std::printf("\n");
    std::printf("ID %ld %ld\n", (long) std::distance(m.edges_begin(), m.edges_end()), (long) std::distance(m.edges_begin(false), m.edges_end()));
    // += on the face and edge iterators from the raw beginning
    for (int n = 0; n <= (int) m.m_faces.size(); ++n) {
        auto it = m.faces_begin(false);
        it += n;
        std::printf("IA %d %ld\n", n, (long) (it - m.faces_begin(false)));
    }
    for (int n = 0; n <= (int) m.m_edges.size(); n += 3) {
        auto it = m.edges_begin(false);
        it += n;
        long cr = (long) m.count_removed_elements_in_range(m.edges_begin(false), it);
        std::printf("IB %d %ld %ld %ld\n", n, (long) (it - m.edges_begin(false)), cr, (long) std::distance(m.edges_begin(false), it));
    }
    // around-face / around-vertex queries
    for (auto i = m.faces_begin(); i != m.faces_end(); ++i) {
        fd_t f = *i;
        auto vs = m.get_vertices_around_face(f, 7);
        std::printf("QF %u %u %u", u(f), m.get_num_vertices_around_face(f), m.get_num_faces_around_face(f));
        for (auto v : vs) std::printf(" %u", u(v));
        auto fs = m.get_faces_around_face(f);
        std::printf(" |");
        for (auto x : fs) std::printf(" %u", u(x));
        std::printf("\n");
    }
    for (auto i = m.vertices_begin(); i != m.vertices_end(); ++i) {
        vd_t v = *i;
        if (!o_valid_around(m, v)) continue;
        auto vs = m.get_vertices_around_vertex(v);
        std::printf("QV %u", u(v));
        for (auto x : vs) std::printf(" %u", u(x));
        std::printf("\n");
    }
    for (auto i = m.edges_begin(); i != m.edges_end(); ++i) {
        ed_t e = *i;
        hmesh_t &mm = const_cast<hmesh_t &>(m);
        std::printf("QE %u %d %u %u %u %u\n", u(e), (int) mm.is_border(e), u(m.vertex(e, 0)), u(m.vertex(e, 1)), u(m.halfedge(e, 0)), u(m.halfedge(e, 1)));
    }
}

int main() {
    if (getenv("UNBUF")) std::setvbuf(stdout, nullptr, _IONBF, 0);
    const int NCASES = 400;
    for (int c = 0; c < NCASES; ++c) {
        hmesh_t m;
        const int nops = 20 + int(lcg() % 140);
        const int grid = 2 + int(lcg() % 6);
        std::printf("C %d %d\n", c, nops);
        // seed with a few vertices
        for (int op = 0; op < nops; ++op) {
            const uint32_t r = lcg() % 100;
            std::vector<vd_t> lv = live_vertices(m);
            if (r < 22 || lv.size() < 3) { // add_vertex
                double x = (int(lcg() % (2 * grid + 1)) - grid) * 0.5, y = (int(lcg() % (2 * grid + 1)) - grid) * 0.25, z = double(int(lcg() % 3));
                if (lcg() % 2) {
                    vd_t v = m.add_vertex(x, y, z);
                    std::printf("V %llx %llx %llx %u\n", bits(x), bits(y), bits(z), u(v));
                } else {
                    vd_t v = m.add_vertex(vec3(x, y, z));
                    std::printf("V %llx %llx %llx %u\n", bits(x), bits(y), bits(z), u(v));
                }
            } else if (r < 55) { // add_face
                int k = 3 + int(lcg() % 4);
                if ((int) lv.size() < k) k = (int) lv.size();
                std::vector<vd_t> vi;
                // contiguous-ish picks make shared edges likely
                uint32_t start = lcg() % lv.size();
                uint32_t step = 1 + lcg() % 3;
                for (int t = 0; t < k; ++t) {
                    vd_t v = lv[(start + t * step) % lv.size()];
                    if (std::find(vi.begin(), vi.end(), v) == vi.end()) vi.push_back(v);
                }
                if (vi.size() < 3) continue;
                if (lcg() % 3 == 0) std::reverse(vi.begin(), vi.end());
                bool ok = true;
                for (auto v : vi) ok = ok && o_valid_around(m, v);
                if (!ok) continue;
                bool ins = m.is_insertable(vi);
                fd_t f = m.add_face(vi);
                std::printf("F %zu", vi.size());
                for (auto v : vi) std::printf(" %u", u(v));
                std::printf(" %d %u\n", (int) ins, u(f));
            } else if (r < 62) { // add_edge
                vd_t a = lv[lcg() % lv.size()], b = lv[lcg() % lv.size()];
                if (a == b) continue;
                halfedge_descriptor_t h = m.add_edge(a, b);
                std::printf("E %u %u %u\n", u(a), u(b), u(h));
            } else if (r < 70) { // remove_face
                if (m.m_faces.empty()) continue;
                fd_t f(lcg() % m.m_faces.size());
                if (m.is_removed(f)) continue;
                m.remove_face(f);
                std::printf("RF %u\n", u(f));
            } else if (r < 76) { // remove_edge
                if (m.m_edges.empty()) continue;
                ed_t e(lcg() % m.m_edges.size());
                if (m.is_removed(e)) continue;
                hd_t h0 = m.m_edges[e].h;
                if (h0 == hmesh_t::null_halfedge()) continue;
                bool rh = lcg() % 2;
                if (rh && (m.is_removed(h0) || m.is_removed(m.opposite(h0)))) continue;
                m.remove_edge(e, rh);
                std::printf("RE %u %d\n", u(e), (int) rh);
            } else if (r < 80) { // remove_halfedge (of a removed edge)
                if (m.m_halfedges.empty()) continue;
                hd_t h(lcg() % m.m_halfedges.size());
                // both halfedges of the pair, so that the free list keeps pairs (2k, 2k+1) together:
                // the library's opposite() is h ^ 1, and a reused halfedge out of its pair makes a
                // later remove_edge() remove an unrelated halfedge (undefined behaviour)
                hd_t ho = m.opposite(h);
                if (m.is_removed(h) || m.m_halfedges[h].e != hmesh_t::null_edge()) continue;
                if (m.is_removed(ho) || m.m_halfedges[ho].e != hmesh_t::null_edge()) continue;
                m.remove_halfedge(h);
                std::printf("RH %u\n", u(h));
                m.remove_halfedge(ho);
                std::printf("RH %u\n", u(ho));
            } else if (r < 84) { // remove_vertex (isolated)
                vd_t v = lv[lcg() % lv.size()];
                if (!m.m_vertices[v].m_halfedges.empty()) continue;
                m.remove_vertex(v);
                std::printf("RV %u\n", u(v));
            } else if (r < 96) { // queries
                vd_t a = lv[lcg() % lv.size()], b = lv[lcg() % lv.size()];
                if (!o_valid_around(m, a)) continue;
                bool strict = lcg() % 2;
                hd_t h = m.halfedge(a, b, strict);
                ed_t e = m.edge(a, b, strict);
                std::printf("QH %u %u %d %u %u\n", u(a), u(b), (int) strict, u(h), u(e));
                if (h != hmesh_t::null_halfedge()) {
                    hmesh_t &mm = m;
                    std::printf("QB %u %d %u %u %u %u\n", u(h), (int) mm.is_border(h), u(m.target(h)), u(m.next(h)), u(m.prev(h)), u(m.face(h)));
                }
            } else if (r < 98) { // remove_elements
                // remove_halfedge (inside) needs every halfedge in its target's list: true unless a
                // halfedge was removed on its own, which then is skipped by the iterator anyway
                m.remove_elements();
                std::printf("RX\n");
            } else if (r < 99) {
                m.reserve_for_additional_elements(lcg() % 50);
                std::printf("RS\n");
            } else {
                m.reset();
                std::printf("RZ\n");
            }
        }
        dump(m);
    }
    return 0;
}
