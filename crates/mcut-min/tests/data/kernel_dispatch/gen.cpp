// Native vectors for crates/mcut-min/tests/kernel_dispatch_native_parity.rs: mcut's kernel
// `dispatch` (kernel.cpp 1558-10696) stage by stage, preproc's loop and the fragments MeshBoolean
// reads, as the engine builds libmcut.a (MCUT_WITH_COMPUTE_HELPER_THREADPOOL=1, USE_OIBVH,
// doubles). This file #includes kernel.cpp with TIMESTACK_PUSH / TIMESTACK_POP (empty in the
// engine's build, timer.h 80-81) redefined to expand to a hook chosen by the line they stand on:
// the hooks dump the state of `dispatch`'s locals at the end of each timed stage. `dispatch` itself
// is renamed and wrapped so the kernel's floating polygons, outputs and status are printed after
// it returns; the rest of libmcut.a (mcCreateContext, mcDispatch, preproc, ...) is the engine's own
// and calls the hooked kernel. 260 mesh pairs are driven through mcDispatch (cases 0-199 with the
// flags MeshBoolean.cpp 685-692 uses, cases 200-259 with every filter and the vertex / face maps),
// one forked child per case (its lines printed when it ends normally). Lines: "C" case header, "A*" the case's input arrays, "IN" a kernel
// call's input ("INX" / "X*" the raw state of a mesh with removed elements), "S" stage lines, "S#"
// a stage dump given as the FNV-1a hash of its text (KD_FULL=1 prints the text), "R" status ("T"
// when the kernel threw), "FR" / "FL" every connected component through mcGetConnectedComponents /
// mcGetConnectedComponentData (type, locations, vertices, triangulation), "E" mcDispatch's McResult, "X" a case where the library crashed.
// Built with slicer_cli's compile and link line plus -I <mcut>/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (as the engine compiles mcut). Run:
// <binary> | gzip -9n > vectors.txt.gz
#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <future>
#include <iterator>
#include <limits>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <queue>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <csignal>
#include <sys/wait.h>
#include <unistd.h>
// hmesh_t's element arrays and free lists are dumped for an input mesh with removed elements
#define private public
#include "mcut/internal/bvh.h"
#include "mcut/internal/hmesh.h"
#undef private
#include "mcut/internal/kernel.h"
#include "mcut/internal/math.h"
#include "mcut/internal/timer.h"
#include "mcut/internal/utils.h"
#include "mcut/mcut.h"

static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
// a stage dump can be printed as the FNV-1a hash of its text ("S# <tag> <hash> <lines>": the
// test hashes its own text the same way) to keep the vectors small; KD_FULL=1 in the
// environment prints every dump in full
static std::string *kd_capture = nullptr;
static void kd_printf(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    if (kd_capture) {
        char tmp[4096];
        va_list aq;
        va_copy(aq, ap);
        int n = std::vsnprintf(tmp, sizeof(tmp), fmt, aq);
        va_end(aq);
        if (n < (int)sizeof(tmp)) kd_capture->append(tmp, (size_t)n);
        else {
            std::vector<char> big((size_t)n + 1);
            std::vsnprintf(big.data(), big.size(), fmt, ap);
            kd_capture->append(big.data(), (size_t)n);
        }
    } else
        std::vfprintf(stdout, fmt, ap);
    va_end(ap);
}
static bool kd_full() { static int f = -1; if (f < 0) f = std::getenv("KD_FULL") != nullptr; return f == 1; }
#define KD_HASHED(tag, stmt) \
    do { \
        if (kd_full()) { stmt; break; } \
        std::string kd_text; \
        std::string *kd_outer = kd_capture; \
        kd_capture = &kd_text; \
        stmt; \
        kd_capture = kd_outer; \
        uint64_t kd_h = 1469598103934665603ULL; \
        size_t kd_lines = 0; \
        for (unsigned char kd_c : kd_text) { kd_h = (kd_h ^ kd_c) * 1099511628211ULL; kd_lines += kd_c == '\n'; } \
        kd_printf("S# %s %016llx %zu\n", tag, (unsigned long long)kd_h, kd_lines); \
    } while (0)
static unsigned U(uint32_t d) { return (unsigned) d; }

static void kd_dump_mesh(const char *tag, const hmesh_t &m) {
    kd_printf("%s %d %d %d %d %d %d %d %d\n", tag, m.number_of_vertices(), m.number_of_edges(), m.number_of_halfedges(), m.number_of_faces(),
        m.number_of_vertices_removed(), m.number_of_edges_removed(), m.number_of_halfedges_removed(), m.number_of_faces_removed());
    for (auto v = m.vertices_begin(); v != m.vertices_end(); ++v) {
        const vec3 &p = m.vertex(*v);
        kd_printf("V %u %llx %llx %llx", U(*v), bits(p[0]), bits(p[1]), bits(p[2]));
        const std::vector<hd_t> &hs = m.get_halfedges_around_vertex(*v);
        kd_printf(" %zu", hs.size());
        for (auto h : hs) kd_printf(" %u", U(h));
        kd_printf("\n");
    }
    for (auto h = m.halfedges_begin(); h != m.halfedges_end(); ++h)
        kd_printf("H %u %u %u %u %u %u\n", U(*h), U(m.target(*h)), U(m.next(*h)), U(m.prev(*h)), U(m.face(*h)), U(m.edge(*h)));
    for (auto f = m.faces_begin(); f != m.faces_end(); ++f) {
        const std::vector<hd_t> &hs = m.get_halfedges_around_face(*f);
        kd_printf("F %u %zu", U(*f), hs.size());
        for (auto h : hs) kd_printf(" %u", U(h));
        kd_printf("\n");
    }
}

template <typename T> static void kd_dump_vec(const char *tag, const std::vector<T> &v) {
    kd_printf("%s %zu", tag, v.size());
    for (auto x : v) kd_printf(" %u", U(x));
    kd_printf("\n");
}

static void kd_dump_input(const input_t &in) {
    kd_printf("IN %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\n", (int)in.verbose, (int)in.require_looped_cutpaths, (int)in.populate_vertex_maps,
        (int)in.populate_face_maps, (int)in.enforce_general_position, in.general_position_enforcement_count, (int)in.keep_srcmesh_seam, (int)in.keep_cutmesh_seam,
        (int)in.keep_unsealed_fragments, (int)in.keep_inside_patches, (int)in.keep_outside_patches, (int)in.keep_fragments_below_cutmesh,
        (int)in.keep_fragments_above_cutmesh, (int)in.keep_fragments_partially_cut, (int)in.keep_fragments_sealed_inside, (int)in.keep_fragments_sealed_outside,
        (int)in.keep_fragments_sealed_inside_exhaustive, (int)in.keep_fragments_sealed_outside_exhaustive, in.scheduler->get_num_threads());
    // the meshes as vertex coordinates and face vertex lists (the test rebuilds them with
    // add_vertex / add_face; the "S ps" state, a copy of the source mesh with the cut mesh added,
    // checks the rebuild) and their removed-element counts
    const hmesh_t *ms[2] = { in.src_mesh.get(), in.cut_mesh.get() };
    for (int k = 0; k < 2; ++k) {
        const hmesh_t &m = *ms[k];
        kd_printf("INM %d %d %d\n", k, m.number_of_vertices(), m.number_of_faces());
        for (auto v = m.vertices_begin(); v != m.vertices_end(); ++v) {
            const vec3 &p = m.vertex(*v);
            kd_printf("P %llx %llx %llx\n", bits(p[0]), bits(p[1]), bits(p[2]));
        }
        for (auto f = m.faces_begin(); f != m.faces_end(); ++f) {
            std::vector<vd_t> vs = m.get_vertices_around_face(*f);
            kd_dump_vec("Q", vs);
        }
        kd_printf("INR %d %d %d %d\n", m.number_of_vertices_removed(), m.number_of_edges_removed(), m.number_of_halfedges_removed(), m.number_of_faces_removed());
        if (m.number_of_vertices_removed() || m.number_of_edges_removed() || m.number_of_halfedges_removed() || m.number_of_faces_removed()) {
            // the raw state (the test rebuilds such a mesh from it)
            kd_printf("INX %zu %zu %zu %zu\n", m.m_vertices.size(), m.m_edges.size(), m.m_halfedges.size(), m.m_faces.size());
            for (auto &v : m.m_vertices) {
                kd_printf("XV %llx %llx %llx", bits(v.p[0]), bits(v.p[1]), bits(v.p[2]));
                kd_dump_vec("", v.m_halfedges);
            }
            for (auto &e : m.m_edges) kd_printf("XE %u\n", U(e.h));
            for (auto &h : m.m_halfedges) kd_printf("XH %u %u %u %u %u %u\n", U(h.t), U(h.f), U(h.o), U(h.n), U(h.p), U(h.e));
            for (auto &f : m.m_faces) kd_dump_vec("XF", f.m_halfedges);
            kd_dump_vec("XRF", m.m_faces_removed);
            kd_dump_vec("XRE", m.m_edges_removed);
            kd_dump_vec("XRH", m.m_halfedges_removed);
            kd_dump_vec("XRV", m.m_vertices_removed);
        }
    }
    const std::map<fd_t, std::vector<fd_t>> &mp = *in.ps_face_to_potentially_intersecting_others;
    kd_printf("INP %zu\n", mp.size());
    for (auto &kv : mp) {
        kd_printf("%u", U(kv.first));
        kd_dump_vec("", kv.second);
    }
    const std::vector<bounding_box_t<vec3>> *bs[2] = { in.source_hmesh_face_aabb_array_ptr, in.cut_hmesh_face_aabb_array_ptr };
    for (int k = 0; k < 2; ++k) {
        kd_printf("INB %d %zu\n", k, bs[k]->size());
        for (auto &b : *bs[k])
            kd_printf("B %llx %llx %llx %llx %llx %llx\n", bits(b.minimum()[0]), bits(b.minimum()[1]), bits(b.minimum()[2]), bits(b.maximum()[0]), bits(b.maximum()[1]), bits(b.maximum()[2]));
    }
}

static void kd_dump_create_ps(const hmesh_t &ps, const std::vector<vd_t> &a, const std::vector<fd_t> &b, const std::vector<vd_t> &c, const std::vector<fd_t> &d) {
    kd_dump_mesh("S ps", ps);
    kd_dump_vec("ps_to_sm_vtx", a);
    kd_dump_vec("ps_to_sm_face", b);
    kd_dump_vec("ps_to_cm_vtx", c);
    kd_dump_vec("ps_to_cm_face", d);
}

static void kd_dump_create_m0(const hmesh_t &m0, const std::vector<vd_t> &a, const std::vector<vd_t> &b) {
    kd_dump_mesh("S m0", m0);
    kd_dump_vec("m0_to_ps_vtx", a);
    kd_dump_vec("ps_to_m0_vtx", b);
}

static void kd_dump_pairs(const char *tag, const std::unordered_map<ed_t, std::vector<fd_t>> &m) {
    kd_printf("%s %zu %zu\n", tag, m.bucket_count(), m.size());
    for (auto &kv : m) {
        kd_printf("%u", U(kv.first));
        kd_dump_vec("", kv.second);
    }
}

static void kd_dump_bboxes(const std::unordered_map<ed_t, bounding_box_t<vec3>> &m) {
    kd_printf("S bboxes %zu %zu\n", m.bucket_count(), m.size());
    for (auto &kv : m)
        kd_printf("%u %llx %llx %llx %llx %llx %llx\n", U(kv.first), bits(kv.second.minimum()[0]), bits(kv.second.minimum()[1]), bits(kv.second.minimum()[2]),
            bits(kv.second.maximum()[0]), bits(kv.second.maximum()[1]), bits(kv.second.maximum()[2]));
}

static void kd_dump_face_properties(const std::unordered_map<fd_t, vec3> &n, const std::unordered_map<fd_t, double> &d, const std::unordered_map<fd_t, int> &c,
    const std::unordered_map<fd_t, std::vector<vec3>> &v) {
    kd_printf("S normals %zu %zu\n", n.bucket_count(), n.size());
    for (auto &kv : n) kd_printf("%u %llx %llx %llx\n", U(kv.first), bits(kv.second[0]), bits(kv.second[1]), bits(kv.second[2]));
    kd_printf("S dparams %zu %zu\n", d.bucket_count(), d.size());
    for (auto &kv : d) kd_printf("%u %llx\n", U(kv.first), bits(kv.second));
    kd_printf("S maxcomps %zu %zu\n", c.bucket_count(), c.size());
    for (auto &kv : c) kd_printf("%u %d\n", U(kv.first), kv.second);
    kd_printf("S fverts %zu %zu\n", v.bucket_count(), v.size());
    for (auto &kv : v) {
        kd_printf("%u %zu", U(kv.first), kv.second.size());
        for (auto &p : kv.second) kd_printf(" %llx %llx %llx", bits(p[0]), bits(p[1]), bits(p[2]));
        kd_printf("\n");
    }
}

template <typename K, typename V> static void kd_dump_vd_lists(const char *tag, const std::unordered_map<K, std::vector<V>> &m) {
    kd_printf("%s %zu %zu\n", tag, m.bucket_count(), m.size());
    for (auto &kv : m) {
        kd_printf("%u", U(kv.first));
        kd_dump_vec("", kv.second);
    }
}

static void kd_dump_intersection_points(const hmesh_t &m0, const std::vector<std::pair<ed_t, fd_t>> &reg, const std::vector<vd_t> &reentrant,
    const std::unordered_map<ed_t, std::vector<vd_t>> &iedges, const std::map<pair<fd_t>, std::vector<vd_t>> &cutpath,
    const std::unordered_map<fd_t, std::vector<vd_t>> &ifaces, bool partial_cut_detected) {
    KD_HASHED("ipoints_m0", kd_dump_mesh("S ipoints_m0", m0));
    kd_printf("S registry %zu", reg.size());
    for (auto &e : reg) kd_printf(" %u:%u", U(e.first), U(e.second));
    kd_printf("\n");
    kd_dump_vec("S reentrant", reentrant);
    kd_dump_vd_lists("S iedges", iedges);
    kd_printf("S cutpath_info %zu\n", cutpath.size());
    for (auto &kv : cutpath) {
        kd_printf("%u:%u", U(kv.first.first), U(kv.first.second));
        kd_dump_vec("", kv.second);
    }
    kd_dump_vd_lists("S ifaces", ifaces);
    kd_printf("S partial_cut %d\n", (int)partial_cut_detected);
}

static void kd_dump_cutpath_edges(const hmesh_t &m0, const std::vector<ed_t> &edges, const std::unordered_map<fd_t, std::vector<ed_t>> &iface_edges,
    const std::unordered_map<vd_t, std::vector<hd_t>> &incoming) {
    KD_HASHED("edges_m0", kd_dump_mesh("S edges_m0", m0));
    kd_dump_vec("S cutpath_edges", edges);
    kd_dump_vd_lists("S iface_edges", iface_edges);
    kd_dump_vd_lists("S incoming", incoming);
}

static void kd_dump_cut_paths(const std::unordered_map<vd_t, std::vector<ed_t>> &ivtx_edges, const std::vector<std::vector<ed_t>> &seqs,
    const std::unordered_map<vd_t, int> &ivtx_seq, const std::unordered_map<ed_t, int> &edge_seq) {
    kd_dump_vd_lists("S ivtx_cutpath_edges", ivtx_edges);
    kd_printf("S sequences %zu\n", seqs.size());
    for (auto &q : seqs) kd_dump_vec("", q);
    kd_printf("S ivtx_seq %zu %zu\n", ivtx_seq.bucket_count(), ivtx_seq.size());
    for (auto &kv : ivtx_seq) kd_printf("%u %d\n", U(kv.first), kv.second);
    kd_printf("S edge_seq %zu %zu\n", edge_seq.bucket_count(), edge_seq.size());
}

static void kd_dump_cutpath_info(const std::map<int, std::tuple<bool, bool, bool>> &props, int nlin, int ncirc, const std::vector<int> &holes, const std::vector<int> &severing) {
    kd_printf("S cutpath_props %zu", props.size());
    for (auto &kv : props) kd_printf(" %d:%d%d%d", kv.first, (int)std::get<0>(kv.second), (int)std::get<1>(kv.second), (int)std::get<2>(kv.second));
    kd_printf("\n");
    kd_printf("S cutpath_counts %d %d\n", nlin, ncirc);
    kd_dump_vec("S holes", holes);
    kd_dump_vec("S severing", severing);
}

static void kd_dump_after_floating(const std::map<int, std::tuple<bool, bool, bool>> &props, const std::unordered_map<vd_t, std::vector<ed_t>> &ivtx_edges) {
    kd_printf("S after_floating %zu %zu %zu\n", props.size(), ivtx_edges.bucket_count(), ivtx_edges.size());
}

static void kd_dump_exterior_many(const hmesh_t &m0, const std::unordered_map<ed_t, std::vector<std::pair<vd_t, vec3>>> &e2v,
    const std::unordered_map<ed_t, std::vector<vd_t>> &sorted, const std::map<ed_t, std::vector<ed_t>> &ps_to_m0_edges,
    const std::unordered_map<fd_t, std::vector<ed_t>> &iface_edges, const std::unordered_map<vd_t, std::vector<hd_t>> &incoming) {
    KD_HASHED("exterior_many_m0", kd_dump_mesh("S exterior_many_m0", m0));
    kd_printf("S edge_to_vertices %zu %zu\n", e2v.bucket_count(), e2v.size());
    for (auto &kv : e2v) {
        kd_printf("%u %zu", U(kv.first), kv.second.size());
        for (auto &p : kv.second) kd_printf(" %u:%llx:%llx:%llx", U(p.first), bits(p.second[0]), bits(p.second[1]), bits(p.second[2]));
        kd_printf("\n");
    }
    kd_dump_vd_lists("S sorted_on_edge", sorted);
    kd_printf("S ps_to_m0_edges %zu\n", ps_to_m0_edges.size());
    for (auto &kv : ps_to_m0_edges) {
        kd_printf("%u", U(kv.first));
        kd_dump_vec("", kv.second);
    }
    KD_HASHED("iface_edges_many", kd_dump_vd_lists("S iface_edges", iface_edges));
    KD_HASHED("incoming_many", kd_dump_vd_lists("S incoming", incoming));
}

static void kd_dump_exterior_few(const hmesh_t &m0, const std::unordered_map<ed_t, ed_t> &nonint, const std::unordered_map<fd_t, std::vector<ed_t>> &iface_edges,
    const std::unordered_map<vd_t, std::vector<hd_t>> &incoming) {
    KD_HASHED("exterior_few_m0", kd_dump_mesh("S exterior_few_m0", m0));
    KD_HASHED("nonintersecting", {
        kd_printf("S nonintersecting %zu %zu\n", nonint.bucket_count(), nonint.size());
        for (auto &kv : nonint) kd_printf("%u %u\n", U(kv.first), U(kv.second));
    });
    KD_HASHED("iface_edges_few", kd_dump_vd_lists("S iface_edges", iface_edges));
    KD_HASHED("incoming_few", kd_dump_vd_lists("S incoming", incoming));
}

static void kd_dump_clip(const std::vector<std::vector<hd_t>> &polys, const std::vector<int> &sm_adj, const std::vector<int> &cm_adj, int traced_sm,
    const std::unordered_map<int, fd_t> &m0_to_ps_face) {
    KD_HASHED("polygons", {
        kd_printf("S polygons %zu\n", polys.size());
        for (auto &p : polys) kd_dump_vec("", p);
    });
    kd_dump_vec("S sm_adjacent", sm_adj);
    kd_dump_vec("S cm_adjacent", cm_adj);
    kd_printf("S traced_sm %d\n", traced_sm);
    KD_HASHED("m0_to_ps_face", {
        kd_printf("S m0_to_ps_face %zu %zu\n", m0_to_ps_face.bucket_count(), m0_to_ps_face.size());
        for (auto &kv : m0_to_ps_face) kd_printf("%d %u\n", kv.first, U(kv.second));
    });
}

static void kd_dump_seam_flags(const std::vector<bool> &f) {
    kd_printf("S seam_flags %zu ", f.size());
    for (bool b : f) kd_printf("%d", (int)b);
    kd_printf("\n");
}

static void kd_dump_h_to_ply(const std::vector<std::vector<int>> &m) {
    KD_HASHED("h_to_ply", {
        kd_printf("S h_to_ply %zu\n", m.size());
        for (auto &v : m) kd_dump_vec("", v);
    });
}

static void kd_dump_exterior_cm(const std::unordered_map<int, int> &m, const std::unordered_map<vd_t, int> &ivtx_seq) {
    kd_printf("S exterior_cm %zu %zu", m.bucket_count(), m.size());
    for (auto &kv : m) kd_printf(" %d:%d", kv.first, kv.second);
    kd_printf("\n");
    kd_printf("S ivtx_seq_after %zu %zu\n", ivtx_seq.bucket_count(), ivtx_seq.size());
}

static void kd_dump_ihe_flags(const std::unordered_map<hd_t, bool> &m) {
    KD_HASHED("ihe_flags", {
        kd_printf("S ihe_flags %zu %zu\n", m.bucket_count(), m.size());
        for (auto &kv : m) kd_printf("%u %d\n", U(kv.first), (int)kv.second);
    });
}

static void kd_dump_m1(const hmesh_t &m1, const std::vector<vd_t> &a, const std::vector<vd_t> &b) {
    KD_HASHED("m1", {
        kd_dump_mesh("S m1", m1);
        kd_dump_vec("m0_to_m1_vtx", a);
        kd_dump_vec("m1_to_m0_ovtx", b);
    });
}

static void kd_dump_m0_to_m1_he(const hmesh_t &m1, const std::unordered_map<hd_t, hd_t> &m) {
    KD_HASHED("m1_edges", kd_dump_mesh("S m1_edges", m1));
    KD_HASHED("m0_to_m1_he", {
        kd_printf("S m0_to_m1_he %zu %zu\n", m.bucket_count(), m.size());
        for (auto &kv : m) kd_printf("%u %u\n", U(kv.first), U(kv.second));
    });
}

static void kd_dump_partitioning(const hmesh_t &m1, const std::unordered_map<hd_t, hd_t> &m0_to_m1_ihe,
    const std::unordered_map<vd_t, std::vector<std::pair<vd_t, hd_t>>> &m1_ivtx_to_h, const std::unordered_map<hd_t, bool> &flags) {
    KD_HASHED("m1_partitioned", kd_dump_mesh("S m1_partitioned", m1));
    KD_HASHED("m0_to_m1_ihe", {
        kd_printf("S m0_to_m1_ihe %zu %zu\n", m0_to_m1_ihe.bucket_count(), m0_to_m1_ihe.size());
        for (auto &kv : m0_to_m1_ihe) kd_printf("%u %u\n", U(kv.first), U(kv.second));
    });
    KD_HASHED("m1_ivtx_to_h", {
        kd_printf("S m1_ivtx_to_h %zu %zu\n", m1_ivtx_to_h.bucket_count(), m1_ivtx_to_h.size());
        for (auto &kv : m1_ivtx_to_h) {
            kd_printf("%u %zu", U(kv.first), kv.second.size());
            for (auto &p : kv.second) kd_printf(" %u:%u", U(p.first), U(p.second));
            kd_printf("\n");
        }
    });
    kd_dump_ihe_flags(flags);
}

static void kd_dump_m1_polygons(const std::vector<std::vector<hd_t>> &polys, const std::unordered_map<int, int> &a, const std::unordered_map<int, int> &b, int nv) {
    KD_HASHED("m1_polygons", {
        kd_printf("S m1_polygons %zu %d\n", polys.size(), nv);
        for (auto &p : polys) kd_dump_vec("", p);
        kd_printf("m0_to_m1_face %zu %zu", a.bucket_count(), a.size());
        for (auto &kv : a) kd_printf(" %d:%d", kv.first, kv.second);
        kd_printf("\nm1_to_m0_face %zu %zu", b.bucket_count(), b.size());
        for (auto &kv : b) kd_printf(" %d:%d", kv.first, kv.second);
        kd_printf("\n");
    });
}

static void kd_dump_seeds(const std::vector<std::pair<int, int>> &seeds) {
    kd_printf("S seeds %zu", seeds.size());
    for (auto &p : seeds) kd_printf(" %d:%d", p.first, p.second);
    kd_printf("\n");
}

static void kd_dump_patch_graphs(const std::map<int, std::vector<int>> &patches, const std::unordered_map<int, int> &poly_to_patch,
    const std::map<int, int> &seed_he, const std::map<int, int> &seed_poly, const std::map<char, hmesh_t> &color_to_m1,
    const std::map<char, std::vector<int>> &color_to_patch, int total_ccw, const std::unordered_map<int, std::vector<int>> &adj) {
    kd_printf("S patches %zu\n", patches.size());
    for (auto &kv : patches) {
        kd_printf("%d", kv.first);
        kd_dump_vec("", kv.second);
    }
    KD_HASHED("poly_to_patch", {
        kd_printf("S poly_to_patch %zu %zu\n", poly_to_patch.bucket_count(), poly_to_patch.size());
        for (auto &kv : poly_to_patch) kd_printf("%d %d\n", kv.first, kv.second);
    });
    kd_printf("S patch_seeds %zu", seed_he.size());
    for (auto &kv : seed_he) kd_printf(" %d:%d:%d", kv.first, kv.second, seed_poly.at(kv.first));
    kd_printf("\n");
    for (auto &kv : color_to_m1) {
        char tag[32];
        std::snprintf(tag, sizeof(tag), "color_m1_%c", kv.first);
        KD_HASHED(tag, kd_dump_mesh("S color_m1", kv.second));
    }
    for (auto &kv : color_to_patch) {
        kd_printf("S color_patches %c", kv.first);
        kd_dump_vec("", kv.second);
    }
    kd_printf("S total_ccw %d\n", total_ccw);
    kd_printf("S patch_adj %zu %zu\n", adj.bucket_count(), adj.size());
    for (auto &kv : adj) {
        kd_printf("%d", kv.first);
        kd_dump_vec("", kv.second);
    }
}

static void kd_dump_color_location(const std::map<char, cm_patch_location_t> &m, const std::unordered_map<int, int> &known) {
    kd_printf("S color_location %zu", m.size());
    for (auto &kv : m) kd_printf(" %c:%d", kv.first, (int)kv.second);
    kd_printf("\nS known_after %zu %zu\n", known.bucket_count(), known.size());
}

static void kd_dump_reversed(const std::vector<std::vector<hd_t>> &polys, const std::map<int, std::vector<int>> &patches, const std::map<char, std::vector<int>> &cw,
    const std::map<int, int> &opp, const std::unordered_map<int, int> &poly_to_patch, const std::unordered_map<int, fd_t> &m0_to_ps_face,
    const std::vector<std::vector<int>> &h_to_ply, int traced_polygon_count) {
    kd_printf("S traced_polygon_count %d\n", traced_polygon_count);
    KD_HASHED("reversed_polygons", {
        kd_printf("S polygons %zu\n", polys.size());
        for (auto &p : polys) kd_dump_vec("", p);
    });
    kd_printf("S all_patches %zu\n", patches.size());
    for (auto &kv : patches) {
        kd_printf("%d", kv.first);
        kd_dump_vec("", kv.second);
    }
    for (auto &kv : cw) {
        kd_printf("S cw_patches %c", kv.first);
        kd_dump_vec("", kv.second);
    }
    kd_printf("S patch_opposite %zu", opp.size());
    for (auto &kv : opp) kd_printf(" %d:%d", kv.first, kv.second);
    kd_printf("\n");
    KD_HASHED("poly_to_patch_reversed", {
        kd_printf("S poly_to_patch %zu %zu\n", poly_to_patch.bucket_count(), poly_to_patch.size());
        for (auto &kv : poly_to_patch) kd_printf("%d %d\n", kv.first, kv.second);
    });
    KD_HASHED("m0_to_ps_face_reversed", {
        kd_printf("S m0_to_ps_face %zu %zu\n", m0_to_ps_face.bucket_count(), m0_to_ps_face.size());
        for (auto &kv : m0_to_ps_face) kd_printf("%d %u\n", kv.first, U(kv.second));
    });
    kd_dump_h_to_ply(h_to_ply);
}

template <typename CC>
static void kd_dump_stitching(const std::map<char, hmesh_t> &color_to_m1, const std::map<char, std::vector<std::vector<hd_t>>> &color_to_m1_polygons,
    const std::map<char, std::unordered_map<hd_t, std::map<int, hd_t>>> &he_instances, const std::map<char, std::unordered_map<int, int>> &m0_to_m1_face,
    const std::map<char, std::unordered_map<int, int>> &m1_to_m0_face, const std::map<char, std::unordered_map<vd_t, vd_t>> &cm_ovtx,
    const std::map<char, std::vector<vd_t>> &sm_ovtx, const CC &separated, int counter) {
    char tag[64];
    for (auto &kv : color_to_m1) {
        std::snprintf(tag, sizeof(tag), "stitch_m1_%c", kv.first);
        KD_HASHED(tag, kd_dump_mesh("S stitch_m1", kv.second));
    }
    for (auto &kv : color_to_m1_polygons) {
        std::snprintf(tag, sizeof(tag), "stitch_polygons_%c", kv.first);
        KD_HASHED(tag, {
            kd_printf("S stitch_polygons %zu\n", kv.second.size());
            for (auto &p : kv.second) kd_dump_vec("", p);
        });
    }
    for (auto &kv : he_instances) {
        std::snprintf(tag, sizeof(tag), "he_instances_%c", kv.first);
        KD_HASHED(tag, {
            kd_printf("S he_instances %zu %zu\n", kv.second.bucket_count(), kv.second.size());
            for (auto &e : kv.second) {
                kd_printf("%u %zu", U(e.first), e.second.size());
                for (auto &q : e.second) kd_printf(" %d:%u", q.first, U(q.second));
                kd_printf("\n");
            }
        });
    }
    const std::map<char, std::unordered_map<int, int>> *faces[2] = { &m0_to_m1_face, &m1_to_m0_face };
    for (int k = 0; k < 2; ++k)
        for (auto &kv : *faces[k]) {
            std::snprintf(tag, sizeof(tag), "%s_%c", k == 0 ? "m0_to_m1_face" : "m1_to_m0_face", kv.first);
            KD_HASHED(tag, {
                kd_printf("S faces %zu %zu\n", kv.second.bucket_count(), kv.second.size());
                for (auto &e : kv.second) kd_printf("%d %d\n", e.first, e.second);
            });
        }
    for (auto &kv : cm_ovtx) {
        std::snprintf(tag, sizeof(tag), "cm_ovtx_%c", kv.first);
        KD_HASHED(tag, {
            kd_printf("S cm_ovtx %zu %zu\n", kv.second.bucket_count(), kv.second.size());
            for (auto &e : kv.second) kd_printf("%u %u\n", U(e.first), U(e.second));
        });
    }
    for (auto &kv : sm_ovtx) {
        std::snprintf(tag, sizeof(tag), "sm_ovtx_%c", kv.first);
        KD_HASHED(tag, kd_dump_vec("S sm_ovtx", kv.second));
    }
    kd_printf("S separated %zu", separated.size());
    for (auto &kv : separated) kd_printf(" %c:%zu", kv.first, kv.second.size());
    kd_printf("\nS stitch_counter %d\n", counter);
}

#undef TIMESTACK_PUSH
#undef TIMESTACK_POP
#define KD_CAT2(a, b) a##b
#define KD_CAT(a, b) KD_CAT2(a, b)
#define TIMESTACK_PUSH(name) KD_CAT(KD_PUSH_, __LINE__)
#define TIMESTACK_POP() KD_CAT(KD_POP_, __LINE__)
// one hook per TIMESTACK_PUSH / TIMESTACK_POP line of kernel.cpp at the pin (empty where no stage
// state is dumped)
#define KD_PUSH_429 
#define KD_POP_530 
#define KD_PUSH_555 
#define KD_POP_563 
#define KD_PUSH_574 
#define KD_POP_722 
#define KD_PUSH_757 
#define KD_POP_950 
#define KD_PUSH_959 
#define KD_POP_1122 
#define KD_PUSH_1562 kd_dump_input(input);
#define KD_PUSH_1586 
#define KD_POP_1593 kd_printf("S closed_sm %d\n", (int)sm_is_watertight);
#define KD_PUSH_1595 
#define KD_POP_1602 kd_printf("S closed_cm %d\n", (int)cm_is_watertight);
#define KD_PUSH_1608 
#define KD_POP_1747 KD_HASHED("ps", kd_dump_create_ps(ps, ps_to_sm_vtx, ps_to_sm_face, ps_to_cm_vtx, ps_to_cm_face));
#define KD_PUSH_1764 
#define KD_POP_1787 KD_HASHED("m0", kd_dump_create_m0(m0, m0_to_ps_vtx, ps_to_m0_vtx));
#define KD_PUSH_1796 
#define KD_POP_1998 KD_HASHED("pairs", kd_dump_pairs("S pairs", ps_edge_face_intersection_pairs));
#define KD_PUSH_2004 
#define KD_POP_2064 KD_HASHED("bboxes", kd_dump_bboxes(ps_edge_to_bbox));
#define KD_PUSH_2069 
#define KD_POP_2172 KD_HASHED("culled", kd_dump_pairs("S culled", ps_edge_face_intersection_pairs));
#define KD_PUSH_2179 
#define KD_POP_2345 KD_HASHED("face_properties", kd_dump_face_properties(ps_tested_face_to_plane_normal, ps_tested_face_to_plane_normal_d_param, ps_tested_face_to_plane_normal_max_comp, ps_tested_face_to_vertices));
#define KD_PUSH_2404 
#define KD_POP_3206 kd_dump_intersection_points(m0, m0_ivtx_to_intersection_registry_entry, cm_border_reentrant_ivtx_list, ps_intersecting_edges, cutpath_edge_creation_info, ps_iface_to_ivtx_list, partial_cut_detected);
#define KD_PUSH_3303 
#define KD_POP_3569 kd_dump_cutpath_edges(m0, m0_cutpath_edges, ps_iface_to_m0_edge_list, ivtx_to_incoming_hlist);
#define KD_PUSH_3585 
#define KD_POP_3787 kd_dump_cut_paths(m0_ivtx_to_cutpath_edges, m0_cutpath_sequences, m0_ivtx_to_cutpath_sequence, m0_edge_to_cutpath_sequence);
#define KD_PUSH_3801 
#define KD_POP_4008 kd_dump_cutpath_info(m0_cutpath_sequence_to_properties, num_explicit_linear_cutpaths, num_explicit_circular_cutpaths, explicit_cutpaths_making_holes, explicit_cutpaths_severing_srcmesh);
#define KD_PUSH_4030 
#define KD_POP_4240 kd_dump_after_floating(m0_cutpath_sequence_to_properties, m0_ivtx_to_cutpath_edges);
#define KD_PUSH_4246 
#define KD_POP_4440 kd_dump_exterior_many(m0, ps_edge_to_vertices, ps_edge_to_sorted_descriptors, ps_to_m0_edges, ps_iface_to_m0_edge_list, ivtx_to_incoming_hlist);
#define KD_PUSH_4442 
#define KD_POP_4860 kd_dump_exterior_few(m0, ps_to_m0_non_intersecting_edge, ps_iface_to_m0_edge_list, ivtx_to_incoming_hlist);
#define KD_PUSH_4872 
#define KD_POP_6208 kd_dump_clip(m0_polygons, m0_sm_cutpath_adjacent_polygons, m0_cm_cutpath_adjacent_polygons, traced_sm_polygon_count, m0_to_ps_face);
#define KD_PUSH_6239 
#define KD_POP_6243 kd_dump_seam_flags(m0_vertex_to_seam_flag);
#define KD_PUSH_6397 
#define KD_POP_6452 kd_dump_h_to_ply(m0_h_to_ply);
#define KD_PUSH_6456 
#define KD_POP_6643 kd_dump_exterior_cm(known_exterior_cm_polygons, m0_ivtx_to_cutpath_sequence);
#define KD_PUSH_6645 
#define KD_POP_6836 { kd_dump_vec("S sm_below", sm_polygons_below_cs); kd_dump_vec("S sm_above", sm_polygons_above_cs); }
#define KD_PUSH_6852 
#define KD_POP_6976 kd_dump_ihe_flags(m0_sm_ihe_to_flag);
#define KD_PUSH_6982 
#define KD_POP_7016 kd_dump_m1(m1, m0_to_m1_vtx, m1_to_m0_ovtx);
#define KD_PUSH_7018 
#define KD_POP_7061 kd_dump_m0_to_m1_he(m1, m0_to_m1_he);
#define KD_PUSH_7063 
#define KD_POP_7095 KD_HASHED("m0_next", kd_dump_mesh("S m0_next", m0));
#define KD_PUSH_7101 
#define KD_POP_7572 kd_dump_partitioning(m1, m0_to_m1_ihe, m1_ivtx_to_h, m0_sm_ihe_to_flag);
#define KD_PUSH_7600 
#define KD_POP_7670 kd_dump_m1_polygons(m1_polygons, m0_to_m1_face, m1_to_m0_face, m1_num_vertices_after_srcmesh_partitioning);
#define KD_PUSH_7676 
#define KD_POP_7685 KD_HASHED("m1_seam_flags", kd_dump_seam_flags(m1_vertex_to_seam_flag));
#define KD_PUSH_7809 
#define KD_POP_7868 kd_dump_seeds(patch_discovery_seeds);
#define KD_PUSH_7878 
#define KD_POP_8256 kd_dump_patch_graphs(patches, m0_cm_poly_to_patch_idx, patch_to_seed_interior_ihalfedge_idx, patch_to_seed_poly_idx, color_to_m1, color_to_patch, total_ccw_patch_count, graph_patch_to_adj_list);
#define KD_PUSH_8268 
#define KD_POP_8531 kd_dump_vec("S nondup", sm_interior_cs_border_vertices);
#define KD_PUSH_8553 
#define KD_POP_8690 kd_dump_color_location(patch_color_label_to_location, known_exterior_cm_polygons);
#define KD_PUSH_8696 
#define KD_POP_8899 kd_dump_reversed(m0_polygons, patches, color_to_cw_patch, patch_to_opposite, m0_cm_poly_to_patch_idx, m0_to_ps_face, m0_h_to_ply, traced_polygon_count);
#define KD_PUSH_8910 
#define KD_POP_8945 { for (auto &kv : color_to_patch) { kd_printf("S merged_patches %c", kv.first); kd_dump_vec("", kv.second); } }
#define KD_PUSH_8951 
#define KD_POP_9272 
#define KD_PUSH_9295 
#define KD_POP_9394 { kd_printf("S all_patch_seeds %zu", patch_to_seed_interior_ihalfedge_idx.size()); for (auto &kv : patch_to_seed_interior_ihalfedge_idx) kd_printf(" %d:%d:%d", kv.first, kv.second, patch_to_seed_poly_idx.at(kv.first)); kd_printf("\n"); }
#define KD_PUSH_9411 
#define KD_POP_10552 kd_dump_stitching(color_to_m1, color_to_m1_polygons, color_to_m0_to_m1_he_instances, color_to_m0_to_m1_face, color_to_m1_to_m0_face, colour_to_m1_to_m0_cm_ovtx, color_to_m1_to_m0_sm_ovtx, color_to_separated_connected_ccsponents, global_cm_poly_stitch_counter);
#define KD_POP_10693 

#define dispatch kd_dispatch_impl
#include "mcut/source/kernel.cpp"
#undef dispatch

void dispatch(output_t &output, const input_t &input)
{
    try {
        kd_dispatch_impl(output, input);
    } catch (...) {
        // preproc.cpp catches what the kernel throws
        kd_printf("T %d\n", (int)output.status.load());
        throw;
    }
    if (output.status.load() == status_t::DETECTED_FLOATING_POLYGON) {
        // the floating polygons the front end partitions with (kernel.cpp 4136-4150)
        kd_printf("S fp %zu\n", output.detected_floating_polygons.size());
        for (auto &kv : output.detected_floating_polygons) {
            kd_printf("%u %zu\n", U(kv.first), kv.second.size());
            for (auto &fpi : kv.second) {
                kd_printf("P %d %llx %llx %llx %zu", fpi.polygon_normal_largest_component, bits(fpi.polygon_normal[0]), bits(fpi.polygon_normal[1]), bits(fpi.polygon_normal[2]), fpi.polygon_vertices.size());
                for (auto &p : fpi.polygon_vertices) kd_printf(" %llx %llx %llx", bits(p[0]), bits(p[1]), bits(p[2]));
                kd_printf("\n");
            }
        }
    }
    if (output.status.load() == status_t::SUCCESS) {
        // the kernel's result: the connected components by location and patch location, the
        // unsealed fragments, the patches and the seamed meshes, each with its seam vertices and
        // data maps
        auto omi_dump = [](const std::shared_ptr<output_mesh_info_t> &omi) {
            KD_HASHED("cc_mesh", kd_dump_mesh("S cc_mesh", *omi->mesh));
            kd_dump_vec("seam", omi->seam_vertices);
            KD_HASHED("cc_maps", { kd_dump_vec("vmap", omi->data_maps.vertex_map); kd_dump_vec("fmap", omi->data_maps.face_map); });
        };
        kd_printf("S cc %zu\n", output.connected_components.size());
        for (auto &kv : output.connected_components) {
            kd_printf("L %d %zu\n", (int)kv.first, kv.second.size());
            for (auto &kv2 : kv.second) {
                kd_printf("PL %d %zu\n", (int)kv2.first, kv2.second.size());
                for (auto &omi : kv2.second) omi_dump(omi);
            }
        }
        kd_printf("S unsealed %zu\n", output.unsealed_cc.size());
        for (auto &kv : output.unsealed_cc) {
            kd_printf("L %d %zu\n", (int)kv.first, kv.second.size());
            for (auto &omi : kv.second) omi_dump(omi);
        }
        const std::map<cm_patch_winding_order_t, std::vector<std::shared_ptr<output_mesh_info_t>>> *ps[2] = { &output.inside_patches, &output.outside_patches };
        for (int k = 0; k < 2; ++k) {
            kd_printf("S patches_%d %zu\n", k, ps[k]->size());
            for (auto &kv : *ps[k]) {
                kd_printf("W %d %zu\n", (int)kv.first, kv.second.size());
                for (auto &omi : kv.second) omi_dump(omi);
            }
        }
        kd_printf("S seamed_src %d\n", (int)(output.seamed_src_mesh != nullptr));
        if (output.seamed_src_mesh) omi_dump(output.seamed_src_mesh);
        kd_printf("S seamed_cut %d\n", (int)(output.seamed_cut_mesh != nullptr));
        if (output.seamed_cut_mesh) omi_dump(output.seamed_cut_mesh);
    }
    kd_printf("R %d\n", (int)output.status.load());
}

// ---------------------------------------------------------------------------------------------
// mesh pairs
static uint64_t g_state = 0x4B45524E454CULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }

struct Mesh {
    std::vector<double> v;
    std::vector<uint32_t> idx;
    std::vector<uint32_t> sizes;
};

// a box of n x n x n cells on each face (each cell two triangles, or one quad)
static void add_box(Mesh &m, int n, bool quads) {
    std::map<std::tuple<int, int, int>, uint32_t> ids;
    auto vid = [&](int i, int j, int k) {
        auto key = std::make_tuple(i, j, k);
        auto it = ids.find(key);
        if (it != ids.end()) return it->second;
        uint32_t id = uint32_t(m.v.size() / 3);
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

static void add_octahedron(Mesh &m) {
    const double p[6][3] = { { 1, 0, 0 }, { -1, 0, 0 }, { 0, 1, 0 }, { 0, -1, 0 }, { 0, 0, 1 }, { 0, 0, -1 } };
    for (auto &q : p) m.v.insert(m.v.end(), q, q + 3);
    const uint32_t f[8][3] = { { 0, 2, 4 }, { 2, 1, 4 }, { 1, 3, 4 }, { 3, 0, 4 }, { 2, 0, 5 }, { 1, 2, 5 }, { 3, 1, 5 }, { 0, 3, 5 } };
    for (auto &t : f) {
        m.idx.insert(m.idx.end(), t, t + 3);
        m.sizes.push_back(3);
    }
}

static void add_tetrahedron(Mesh &m) {
    const double p[4][3] = { { 1, 1, 1 }, { 1, -1, -1 }, { -1, 1, -1 }, { -1, -1, 1 } };
    for (auto &q : p) m.v.insert(m.v.end(), q, q + 3);
    const uint32_t f[4][3] = { { 0, 1, 2 }, { 0, 3, 1 }, { 0, 2, 3 }, { 1, 3, 2 } };
    for (auto &t : f) {
        m.idx.insert(m.idx.end(), t, t + 3);
        m.sizes.push_back(3);
    }
}

// an open square sheet of n x n cells in the z = 0 plane
static void add_sheet(Mesh &m, int n) {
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

static void transform(Mesh &m, double sx, double sy, double sz, double ax, double ay, double az, double tx, double ty, double tz) {
    for (size_t i = 0; i < m.v.size(); i += 3) {
        double x = m.v[i] * sx, y = m.v[i + 1] * sy, z = m.v[i + 2] * sz;
        double y1 = std::cos(ax) * y - std::sin(ax) * z, z1 = std::sin(ax) * y + std::cos(ax) * z;
        double x2 = std::cos(ay) * x + std::sin(ay) * z1, z2 = -std::sin(ay) * x + std::cos(ay) * z1;
        double x3 = std::cos(az) * x2 - std::sin(az) * y1, y3 = std::sin(az) * x2 + std::cos(az) * y1;
        m.v[i] = x3 + tx;
        m.v[i + 1] = y3 + ty;
        m.v[i + 2] = z2 + tz;
    }
}

static Mesh shape(int kind) {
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

int main()
{
    static char buf[1 << 24];
    std::setvbuf(stdout, buf, _IOFBF, sizeof(buf));
    const McFlags ops[4] = {
        MC_DISPATCH_FILTER_FRAGMENT_SEALING_INSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_ABOVE,
        MC_DISPATCH_FILTER_FRAGMENT_SEALING_OUTSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_BELOW,
        MC_DISPATCH_FILTER_FRAGMENT_SEALING_OUTSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_ABOVE,
        MC_DISPATCH_FILTER_FRAGMENT_SEALING_INSIDE | MC_DISPATCH_FILTER_FRAGMENT_LOCATION_BELOW,
    };
    // cases 0-199 use MeshBoolean.cpp's flags; cases 200-259 ask for every output (all filters,
    // vertex and face maps) to reach the kernel's other arms
    const int cases = 260;
    for (int c = 0; c < cases; ++c) {
        Mesh a = shape(int(lcg() % 6));
        Mesh b = shape(int(lcg() % 7));
        transform(a, 0.5 + urand(), 0.5 + urand(), 0.5 + urand(), urand() * 3, urand() * 3, urand() * 3, urand() - 0.5, urand() - 0.5, urand() - 0.5);
        if (c % 8 == 7) {
            // axis-aligned, sharing coordinates: general-position violations and perturbation
            transform(b, 1, 1, 1, 0, 0, 0, double(int(lcg() % 3)) * 0.5, double(int(lcg() % 3)) * 0.5, 0);
            a = shape(0);
        } else {
            transform(b, 0.5 + urand(), 0.5 + urand(), 0.5 + urand(), urand() * 3, urand() * 3, urand() * 3, urand() - 0.5, urand() - 0.5, urand() - 0.5);
        }
        const McFlags op = c < 200 ? ops[c % 4] : (McFlags)(MC_DISPATCH_FILTER_ALL | MC_DISPATCH_INCLUDE_VERTEX_MAP | MC_DISPATCH_INCLUDE_FACE_MAP);
        // each case runs in a child process (the library crashes on some inputs: the parent then
        // prints "X c" and the child's buffered lines are lost, so a case is all or nothing). The
        // perturbation's thread_local random engine (preproc.cpp) thus starts afresh in each case;
        // the perturbed cut mesh is in the "IN" lines.
        // a child that hangs (seen once: mcut's API thread and the dispatch event never met) is
        // stopped by an alarm and the case is run again
        int status = 0;
        for (int attempt = 0; attempt < 4; ++attempt) {
        std::fflush(stdout);
        pid_t pid = fork();
        if (pid == 0) {
            alarm(60);
            // the child's lines are kept and printed only when it ends normally, so a child that
            // hangs or crashes leaves no partial case behind
            static std::string kd_child_text;
            kd_capture = &kd_child_text;
            kd_printf("C %d %u\n", c, (unsigned)op);
            // the arrays mcDispatch gets (for the test of preproc's loop)
            const Mesh *ms[2] = { &a, &b };
            for (int k = 0; k < 2; ++k) {
                kd_printf("AM %d %zu %zu %zu\n", k, ms[k]->v.size() / 3, ms[k]->sizes.size(), ms[k]->idx.size());
                for (size_t i = 0; i < ms[k]->v.size(); i += 3) kd_printf("AV %llx %llx %llx\n", bits(ms[k]->v[i]), bits(ms[k]->v[i + 1]), bits(ms[k]->v[i + 2]));
                kd_dump_vec("AS", ms[k]->sizes);
                kd_dump_vec("AI", ms[k]->idx);
            }
            McContext ctx = MC_NULL_HANDLE;
            McResult err = mcCreateContext(&ctx, 0);
            if (err != MC_NO_ERROR) _exit(1);
            err = mcDispatch(ctx, MC_DISPATCH_VERTEX_ARRAY_DOUBLE | MC_DISPATCH_ENFORCE_GENERAL_POSITION | op,
                a.v.data(), a.idx.data(), a.sizes.data(), uint32_t(a.v.size() / 3), uint32_t(a.sizes.size()),
                b.v.data(), b.idx.data(), b.sizes.data(), uint32_t(b.v.size() / 3), uint32_t(b.sizes.size()));
            uint32_t ncc = 0;
            if (err == MC_NO_ERROR) mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_FRAGMENT, 0, NULL, &ncc);
            uint32_t nall = 0;
            if (err == MC_NO_ERROR) mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, 0, NULL, &nall);
            if (err == MC_NO_ERROR && nall > 0) {
                // every connected component (MeshBoolean.cpp 722-801 reads the fragments among them)
                std::vector<McConnectedComponent> ccs(nall);
                mcGetConnectedComponents(ctx, MC_CONNECTED_COMPONENT_TYPE_ALL, nall, ccs.data(), NULL);
                kd_printf("FR %u\n", nall);
                for (McConnectedComponent cc : ccs) {
                    McSize nb = 0;
                    mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_DOUBLE, 0, NULL, &nb);
                    std::vector<double> vs(nb / sizeof(double));
                    mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_VERTEX_DOUBLE, nb, vs.data(), NULL);
                    mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION, 0, NULL, &nb);
                    std::vector<uint32_t> tris(nb / sizeof(uint32_t));
                    mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION, nb, tris.data(), NULL);
                    McConnectedComponentType ty = (McConnectedComponentType)0;
                    mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_TYPE, sizeof(McConnectedComponentType), &ty, NULL);
                    McPatchLocation pl = (McPatchLocation)0;
                    if (ty == MC_CONNECTED_COMPONENT_TYPE_FRAGMENT || ty == MC_CONNECTED_COMPONENT_TYPE_PATCH)
                        mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_PATCH_LOCATION, sizeof(McPatchLocation), &pl, NULL);
                    McFragmentLocation fl = (McFragmentLocation)0;
                    if (ty == MC_CONNECTED_COMPONENT_TYPE_FRAGMENT)
                        mcGetConnectedComponentData(ctx, cc, MC_CONNECTED_COMPONENT_DATA_FRAGMENT_LOCATION, sizeof(McFragmentLocation), &fl, NULL);
                    kd_printf("FL %u %u %u %zu %zu\n", (unsigned)ty, (unsigned)fl, (unsigned)pl, vs.size(), tris.size());
                    KD_HASHED("fr_vertices", { for (double d : vs) kd_printf("%llx\n", bits(d)); });
                    KD_HASHED("fr_triangles", kd_dump_vec("T", tris));
                    if (c >= 200) {
                        // the maps (cases 200-259 ask for them): McResult, then the buffers (zeroed first)
                        const McConnectedComponentData qs[3] = { MC_CONNECTED_COMPONENT_DATA_VERTEX_MAP, MC_CONNECTED_COMPONENT_DATA_FACE_MAP, MC_CONNECTED_COMPONENT_DATA_FACE_TRIANGULATION_MAP };
                        std::vector<uint32_t> maps[3];
                        int rs[3];
                        for (int q = 0; q < 3; ++q) {
                            McSize mb = 0;
                            McResult r = mcGetConnectedComponentData(ctx, cc, qs[q], 0, NULL, &mb);
                            if (r == MC_NO_ERROR) {
                                maps[q].assign(mb / sizeof(uint32_t), 0u);
                                r = mcGetConnectedComponentData(ctx, cc, qs[q], mb, maps[q].data(), NULL);
                            }
                            rs[q] = (int)r;
                        }
                        kd_printf("FM %d %d %d %zu %zu %zu\n", rs[0], rs[1], rs[2], maps[0].size(), maps[1].size(), maps[2].size());
                        KD_HASHED("fr_maps", { kd_dump_vec("VM", maps[0]); kd_dump_vec("FM", maps[1]); kd_dump_vec("TM", maps[2]); });
                    }
                }
            }
            kd_printf("E %d %d %u\n", c, (int)err, ncc);
            mcReleaseContext(ctx);
            kd_capture = nullptr;
            std::fwrite(kd_child_text.data(), 1, kd_child_text.size(), stdout);
            std::fflush(stdout);
            _exit(0);
        }
        waitpid(pid, &status, 0);
        if (!(WIFSIGNALED(status) && WTERMSIG(status) == SIGALRM)) break;
        }
        if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) kd_printf("X %d\n", c);
    }
    return 0;
}
