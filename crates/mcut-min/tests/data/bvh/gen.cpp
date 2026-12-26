// Native vectors for crates/mcut-min/tests/bvh_native_parity.rs: mcut's oriented-implicit BVH
// (bvh.cpp with USE_OIBVH, from the libmcut.a the engine links): the index helpers over ranges,
// morton3D on chosen floats, build_oibvh on fixed-seed meshes (triangle soups, quads and pentagons,
// grids, flat meshes, many faces with the same centre so that std::sort meets equal Morton codes,
// isolated and removed vertices, an enlargement eps, and a second build into the arrays of the
// first, as preproc.cpp does when it perturbs), and intersectOIBVHs on pairs of them. The thread
// pool has no helper thread, as mcCreateContext's (mcut.cpp 46-48).
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (as libmcut.a is built), and its link line, which links
// mcut/libmcut.a. Run: <binary> | gzip -9n > vectors.txt.gz
#include "mcut/internal/bvh.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

static uint64_t g_state = 0xB7B0B7B0C0DEULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static unsigned fbits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }

struct Mesh {
    std::vector<vec3> v;
    std::vector<int> removed_v; // vertices removed after building (isolated ones)
    std::vector<std::vector<int>> f;
};

static void print_box(const char *tag, const bounding_box_t<vec3> &b) {
    std::printf("%s %llx %llx %llx %llx %llx %llx\n", tag, bits(b.minimum().x()), bits(b.minimum().y()), bits(b.minimum().z()), bits(b.maximum().x()), bits(b.maximum().y()), bits(b.maximum().z()));
}

static Mesh make_mesh(int kind) {
    Mesh m;
    const double s = 0.5 + 10.0 * urand();
    if (kind == 0) { // triangle soup
        int nt = 1 + int(lcg() % 110);
        for (int t = 0; t < nt; ++t) {
            vec3 c(urand() * s, urand() * s, urand() * s);
            std::vector<int> face;
            for (int k = 0; k < 3; ++k) {
                m.v.push_back(vec3(c.x() + urand() - 0.5, c.y() + urand() - 0.5, c.z() + urand() - 0.5));
                face.push_back(int(m.v.size()) - 1);
            }
            m.f.push_back(face);
        }
    } else if (kind == 1) { // grid of quads / triangles, maybe flat
        int nx = 1 + int(lcg() % 11), ny = 1 + int(lcg() % 11);
        bool flat = lcg() % 2;
        for (int j = 0; j <= ny; ++j)
            for (int i = 0; i <= nx; ++i)
                m.v.push_back(vec3(i * s / nx, j * s / ny, flat ? 0.0 : 0.1 * std::sin(double(i + j))));
        bool tri = lcg() % 2;
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                int a = j * (nx + 1) + i, b = a + 1, c = a + nx + 2, d = a + nx + 1;
                if (tri) {
                    m.f.push_back({ a, b, c });
                    m.f.push_back({ a, c, d });
                } else
                    m.f.push_back({ a, b, c, d });
            }
    } else if (kind == 2) { // many copies of the same few triangles: equal Morton codes
        int ndistinct = 1 + int(lcg() % 4);
        int nt = 2 + int(lcg() % 90);
        std::vector<vec3> centres;
        for (int k = 0; k < ndistinct; ++k) centres.push_back(vec3(urand() * s, urand() * s, urand() * s));
        for (int t = 0; t < nt; ++t) {
            const vec3 &c = centres[lcg() % ndistinct];
            std::vector<int> face;
            m.v.push_back(vec3(c.x(), c.y(), c.z()));
            m.v.push_back(vec3(c.x() + 1.0, c.y(), c.z()));
            m.v.push_back(vec3(c.x(), c.y() + 1.0, c.z() + 0.5));
            int n = int(m.v.size());
            m.f.push_back({ n - 3, n - 2, n - 1 });
        }
    } else { // pentagon / quad fans on a closed-ish ring, integer coordinates
        int nf = 1 + int(lcg() % 40);
        for (int t = 0; t < nf; ++t) {
            int k = 3 + int(lcg() % 3);
            double cx = double(int(lcg() % 9)), cy = double(int(lcg() % 9)), cz = double(int(lcg() % 3));
            std::vector<int> face;
            for (int q = 0; q < k; ++q) {
                double a = 6.283185307179586 * q / k;
                m.v.push_back(vec3(cx + std::cos(a), cy + std::sin(a), cz));
                face.push_back(int(m.v.size()) - 1);
            }
            m.f.push_back(face);
        }
    }
    // isolated vertices (they widen the root box) and removed isolated ones (skipped)
    int iso = int(lcg() % 3);
    for (int k = 0; k < iso; ++k) m.v.push_back(vec3(urand() * 2 * s - s, urand() * 2 * s - s, urand() * 2 * s - s));
    if (lcg() % 3 == 0) {
        m.v.push_back(vec3(1e3, -1e3, 1e3));
        m.removed_v.push_back(int(m.v.size()) - 1);
    }
    return m;
}

static void build(hmesh_t &h, const Mesh &m) {
    for (auto &p : m.v) h.add_vertex(p);
    for (auto &f : m.f) {
        std::vector<vd_t> vi;
        for (int x : f) vi.push_back(vd_t(x));
        fd_t fd = h.add_face(vi);
        if (fd == hmesh_t::null_face()) { std::fprintf(stderr, "face refused\n"); std::exit(1); }
    }
    for (int x : m.removed_v) h.remove_vertex(vd_t(x));
}

static void print_mesh(const Mesh &m) {
    std::printf("M %zu %zu %zu\n", m.v.size(), m.f.size(), m.removed_v.size());
    for (auto &p : m.v) std::printf("MV %llx %llx %llx\n", bits(p.x()), bits(p.y()), bits(p.z()));
    for (auto &f : m.f) {
        std::printf("MF %zu", f.size());
        for (int x : f) std::printf(" %d", x);
        std::printf("\n");
    }
    for (int x : m.removed_v) std::printf("MR %d\n", x);
}

static void print_bvh(const std::vector<bounding_box_t<vec3>> &aabbs, const std::vector<fd_t> &leaves, const std::vector<bounding_box_t<vec3>> &fboxes) {
    std::printf("BA %zu\n", aabbs.size());
    for (auto &b : aabbs) print_box("BB", b);
    std::printf("BL %zu", leaves.size());
    for (auto f : leaves) std::printf(" %u", (unsigned) f);
    std::printf("\n");
    std::printf("BF %zu\n", fboxes.size());
    for (auto &b : fboxes) print_box("BB", b);
}

int main() {
    thread_pool pool(0, 1); // no helper thread (mcCreateContext)

    // helpers over ranges
    for (int t = 1; t <= 600; ++t) {
        int ll = get_leaf_level_from_real_leaf_count(t);
        int rl = get_rightmost_real_leaf(ll, t);
        std::printf("H %d %d %d %d %d %u %d %d %d %d\n", t, next_power_of_two(t), (int) is_power_of_two(t), ilog2((unsigned) t), get_level_from_implicit_idx(t), flp2((unsigned) t), get_ostensibly_implicit_bvh_size(t), ll, rl, get_level_leftmost_node(ll));
        for (int lev = 0; lev <= ll; ++lev) {
            int rr = get_level_rightmost_real_node(rl, ll, lev);
            int lm = get_level_leftmost_node(lev);
            std::printf("HL %d %d %d %d", t, lev, rr, lm);
            for (int node = lm; node <= rr + 1 && node <= lm + 8; ++node)
                std::printf(" %d:%d:%d:%d", node, (int) is_real_implicit_tree_node_id(node, t), get_node_ancestor(node, lev, lev > 0 ? lev - 1 : 0), get_node_mem_index(node, lm, 0, rr));
            std::printf("\n");
        }
    }
    // morton3D on chosen floats
    const float specials[] = { 0.0f, -0.0f, 1.0f, 0.5f, 0.999f, 1.0001f, -0.25f, 1e-7f, 0.123456f, 2.0f, INFINITY, -INFINITY, NAN };
    for (float a : specials)
        for (float b : specials) {
            float c = specials[lcg() % 13];
            std::printf("MO %x %x %x %u\n", fbits(a), fbits(b), fbits(c), morton3D(a, b, c));
        }
    for (int k = 0; k < 2000; ++k) {
        float a = float(urand() * 1.2 - 0.1), b = float(urand() * 1.2 - 0.1), c = float(urand() * 1.2 - 0.1);
        std::printf("MO %x %x %x %u\n", fbits(a), fbits(b), fbits(c), morton3D(a, b, c));
        unsigned v = lcg() % 1024;
        std::printf("EB %u %u\n", v, expandBits(v));
    }

    const int NCASES = 200;
    for (int c = 0; c < NCASES; ++c) {
        Mesh a = make_mesh(int(lcg() % 4));
        Mesh b = make_mesh(int(lcg() % 4));
        double eps = (lcg() % 4 == 0) ? 1e-3 * (1 + int(lcg() % 5)) : 0.0;
        bool rebuild = lcg() % 4 == 0;
        std::printf("C %d %llx %d\n", c, bits(eps), (int) rebuild);
        print_mesh(a);
        print_mesh(b);
        hmesh_t ha, hb;
        build(ha, a);
        build(hb, b);
        std::vector<bounding_box_t<vec3>> aabbA, fbA, aabbB, fbB;
        std::vector<fd_t> leafA, leafB;
        build_oibvh(pool, ha, aabbA, leafA, fbA);
        build_oibvh(pool, hb, aabbB, leafB, fbB, eps);
        print_bvh(aabbA, leafA, fbA);
        print_bvh(aabbB, leafB, fbB);
        std::map<fd_t, std::vector<fd_t>> pairs;
        intersectOIBVHs(pairs, aabbA, leafA, aabbB, leafB);
        std::printf("X %zu\n", pairs.size());
        for (auto &kv : pairs) {
            std::printf("XM %u %zu", (unsigned) kv.first, kv.second.size());
            for (auto f : kv.second) std::printf(" %u", (unsigned) f);
            std::printf("\n");
        }
        if (rebuild) { // the cut mesh's arrays built again for the source mesh (resize, not clear)
            build_oibvh(pool, ha, aabbB, leafB, fbB, eps);
            print_bvh(aabbB, leafB, fbB);
        }
    }
    return 0;
}
