// Native vectors for crates/cgal-min/tests/sdf_postprocessing_native_parity.rs: CGAL 5.4's
// sdf_values_postprocessing (mesh_segmentation.h: missing values filled, Bilateral_filtering with the
// window from the face count, linear normalisation) and the filters of
// Surface_mesh_segmentation/internal/Filters.h (Bilateral_filtering with the default parameters and
// with a range parameter, with a "spatial" parameter, Median_filtering on closed meshes) on
// Surface_mesh<Epick::Point_3> built face by face: closed octahedra and subdivided boxes, open
// grids (one of over 2000 faces, window 2), with random values, some missing (-1), some constant.
// Built with CGAL 5.4's headers and the engine's compile and link line (build.sh).
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp> // boost::prior, which CGAL 5.4 uses without including it
#include <map>
#include <array>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/mesh_segmentation.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

typedef CGAL::Exact_predicates_inexact_constructions_kernel K;
typedef CGAL::Surface_mesh<K::Point_3> Mesh;
typedef Mesh::Face_index F;

static uint64_t g_state = 0x5DF5DFC0DEULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

struct Soup { std::vector<K::Point_3> v; std::vector<std::array<int, 3>> f; bool closed; };

static Soup grid(int nx, int ny) {
    Soup s; s.closed = false;
    for (int j = 0; j <= ny; ++j) for (int i = 0; i <= nx; ++i) s.v.push_back(K::Point_3(i, j, 0.1 * ((i + j) % 3)));
    for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
        int a = j * (nx + 1) + i, b = a + 1, c = a + nx + 2, d = a + nx + 1;
        s.f.push_back({ a, b, c }); s.f.push_back({ a, c, d });
    }
    return s;
}

static Soup box(int n) { // a cube with each side an n x n grid of triangle pairs, shared vertices
    Soup s; s.closed = true;
    std::map<std::array<int, 3>, int> id;
    auto vid = [&](int x, int y, int z) { std::array<int, 3> k = { x, y, z }; auto it = id.find(k); if (it != id.end()) return it->second; int i = (int) s.v.size(); s.v.push_back(K::Point_3(x, y, z)); id[k] = i; return i; };
    for (int side = 0; side < 6; ++side) {
        int ax = side / 2, hi = side % 2;
        for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) {
            auto P = [&](int u, int w) { int c[3]; c[ax] = hi ? n : 0; c[(ax + 1) % 3] = u; c[(ax + 2) % 3] = w; return vid(c[0], c[1], c[2]); };
            int a = P(i, j), b = P(i + 1, j), c = P(i + 1, j + 1), d = P(i, j + 1);
            if (hi) { s.f.push_back({ a, b, c }); s.f.push_back({ a, c, d }); }
            else { s.f.push_back({ a, c, b }); s.f.push_back({ a, d, c }); }
        }
    }
    return s;
}

static void print_values(const char *tag, const Mesh &m, Mesh::Property_map<F, double> &pm) {
    std::printf("%s", tag);
    for (F f : m.faces()) std::printf(" %llx", bits(pm[f]));
    std::printf("\n");
}

int main() {
    for (int c = 0; c < 120; ++c) {
        Soup s = (c == 0) ? grid(36, 36) : (c % 3 == 0) ? box(1 + lcg() % 4) : (c % 3 == 1) ? grid(1 + lcg() % 8, 1 + lcg() % 8) : box(1);
        Mesh m;
        std::vector<Mesh::Vertex_index> vs;
        for (auto &p : s.v) vs.push_back(m.add_vertex(p));
        for (auto &f : s.f) m.add_face(vs[f[0]], vs[f[1]], vs[f[2]]);
        std::printf("C %d %zu %zu %d\n", c, s.v.size(), s.f.size(), (int) s.closed);
        for (auto &p : s.v) std::printf("V %llx %llx %llx\n", bits(p.x()), bits(p.y()), bits(p.z()));
        for (auto &f : s.f) std::printf("F %d %d %d\n", f[0], f[1], f[2]);
        auto pm = m.add_property_map<F, double>("f:sdf", 0.0).first;
        int mode = lcg() % 4;
        for (F f : m.faces()) {
            double v = urand();
            if (mode == 1 && lcg() % 4 == 0) v = -1.0;
            if (mode == 2) v = (lcg() % 3 == 0) ? -1.0 : 0.25;
            if (mode == 3 && lcg() % 2) v = -1.0;
            pm[f] = v;
        }
        print_values("I", m, pm);
        std::pair<double, double> mm = CGAL::sdf_values_postprocessing(m, pm);
        std::printf("P %llx %llx\n", bits(mm.first), bits(mm.second));
        print_values("O", m, pm);
        // the filters directly, on fresh values
        for (int w = 1; w <= 3; ++w) {
            for (F f : m.faces()) pm[f] = urand();
            print_values("I", m, pm);
            int fk = lcg() % 4;
            if (fk == 0) CGAL::internal::Bilateral_filtering<Mesh>()(m, w, pm);
            else if (fk == 1) CGAL::internal::Bilateral_filtering<Mesh>()(m, w, pm, boost::optional<double>(), boost::optional<double>(0.3));
            else if (fk == 2) CGAL::internal::Bilateral_filtering<Mesh>()(m, w, pm, boost::optional<double>(1.0), boost::optional<double>(0.4));
            else if (s.closed) CGAL::internal::Median_filtering<Mesh>()(m, w, pm);
            else CGAL::internal::Bilateral_filtering<Mesh>()(m, w, pm);
            std::printf("W %d %d\n", w, (fk == 3 && !s.closed) ? 0 : fk);
            print_values("O", m, pm);
        }
    }
    return 0;
}
