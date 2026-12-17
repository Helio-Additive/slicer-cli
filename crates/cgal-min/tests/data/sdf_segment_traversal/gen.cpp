// CGAL 5.4: AABB_tree::traversal of SDF_calculation's tree (AABB_traits_SDF, the fast box test)
// for segments, with traversal traits that enter a node as
// Listing_intersection_traits_ray_or_segment_triangle does and record every primitive reached.
// Output: per mesh `M nv nf <vertex bits> <face indices> nq`, then per segment
// `Q <source and target bits> count <face indices in the order of the traversal>`.
#include <boost/next_prior.hpp> // boost::prior, which CGAL 5.4 uses without including it
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <queue>
#include <vector>
#include <boost/optional.hpp>
#include <boost/tuple/tuple.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#define private public
#include <CGAL/Surface_mesh_segmentation/internal/SDF_calculation.h>
#undef private

typedef CGAL::Exact_predicates_inexact_constructions_kernel K;
typedef CGAL::Surface_mesh<K::Point_3> Mesh;
typedef boost::property_map<Mesh, CGAL::vertex_point_t>::type VPM;
typedef CGAL::internal::SDF_calculation<Mesh, VPM, K> Sdf;

template <class AABBTraits, class Query>
struct Recording_traits {
    typedef typename AABBTraits::Primitive Primitive;
    typedef ::CGAL::AABB_node<AABBTraits> Node;
    const AABBTraits& m_traits;
    std::vector<int>& ids;
    bool go_further() const { return true; }
    void intersection(const Query&, const Primitive& primitive) { ids.push_back(int(std::size_t(primitive.id()))); }
    bool do_intersect(const Query& query, const Node& node) const { return m_traits.do_intersect_object()(query, node.bbox()); }
};

static uint64_t g_state = 0x7EA5E6ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

int main() {
    for (int t = 0; t < 80; ++t) {
        // a height field of n x n cells, two triangles each; heights on a coarse grid in half of the meshes
        int n = 1 + lcg() % 9;
        bool coarse = lcg() % 2;
        std::vector<K::Point_3> pts;
        for (int j = 0; j <= n; ++j) for (int i = 0; i <= n; ++i)
            pts.push_back(K::Point_3(i, j, coarse ? double(lcg() % 3) : urand() * 3));
        std::vector<std::array<int, 3>> tris;
        for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) {
            int a = j * (n + 1) + i, b = a + 1, c = a + n + 1, d = c + 1;
            tris.push_back({a, b, d}); tris.push_back({a, d, c});
        }
        Mesh m;
        std::vector<Mesh::Vertex_index> vs;
        for (const auto& p : pts) vs.push_back(m.add_vertex(p));
        for (const auto& tr : tris) m.add_face(vs[tr[0]], vs[tr[1]], vs[tr[2]]);
        Sdf sdf(m, get(CGAL::vertex_point, m), false, true, K());
        const int nq = 40;
        std::printf("M %zu %zu", pts.size(), tris.size());
        for (const auto& p : pts) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        for (const auto& tr : tris) std::printf(" %d %d %d", tr[0], tr[1], tr[2]);
        std::printf(" %d\n", nq);
        for (int q = 0; q < nq; ++q) {
            double c[6];
            for (int k = 0; k < 6; ++k) {
                double span = (k % 3 == 2) ? 3.0 : double(n);
                c[k] = (coarse && lcg() % 2) ? double(lcg() % (int(span) + 2)) - 0.5 * (lcg() % 2) : (urand() * 1.4 - 0.2) * span;
            }
            K::Segment_3 seg(K::Point_3(c[0], c[1], c[2]), K::Point_3(c[3], c[4], c[5]));
            std::vector<int> ids;
            Recording_traits<Sdf::Tree::AABB_traits, K::Segment_3> traits{sdf.tree.traits(), ids};
            sdf.tree.traversal(seg, traits);
            std::printf("Q");
            for (int k = 0; k < 6; ++k) std::printf(" %llx", bits(c[k]));
            std::printf(" %zu", ids.size());
            for (int id : ids) std::printf(" %d", id);
            std::printf("\n");
        }
    }
    return 0;
}
