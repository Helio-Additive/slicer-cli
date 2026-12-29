// Native vectors for crates/cgal-min/tests/sdf_outliers_native_parity.rs: CGAL 5.4's
// SDF_calculation::remove_outliers_and_calculate_sdf_value (Surface_mesh_segmentation/internal/
// SDF_calculation.h, a private member: read through `private` made public) on fixed-seed (distance,
// weight) lists: random, with repeated distances and weights (ties for nth_element), outliers, all
// equal, lengths 0 to 40. Built with CGAL 5.4's headers and the engine's compile and link line
// (build.sh). Run: <binary> | gzip -9n > vectors.txt.gz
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

static uint64_t g_state = 0x5DF0071E5ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

int main() {
    Mesh m; // a tetrahedron, only to construct the class
    auto a = m.add_vertex(K::Point_3(0, 0, 0)), b = m.add_vertex(K::Point_3(1, 0, 0)), c = m.add_vertex(K::Point_3(0, 1, 0)), d = m.add_vertex(K::Point_3(0, 0, 1));
    m.add_face(a, c, b); m.add_face(a, b, d); m.add_face(b, c, d); m.add_face(a, d, c);
    CGAL::internal::SDF_calculation<Mesh, VPM, K> sdf(m, get(CGAL::vertex_point, m));
    for (int t = 0; t < 6000; ++t) {
        int n = lcg() % 41;
        int mode = lcg() % 4;
        std::vector<std::pair<double, double>> rd;
        for (int k = 0; k < n; ++k) {
            double dist = (mode == 0) ? urand() * 10 : (mode == 1) ? double(lcg() % 5) : (mode == 2) ? 3.0 : urand();
            if (mode == 3 && lcg() % 6 == 0) dist = 100 + urand() * 1000; // outliers
            double w = (lcg() % 3 == 0) ? 1.0 : double(1 + lcg() % 3) / 4.0;
            rd.push_back(std::make_pair(dist, w));
        }
        std::printf("R %d", n);
        for (auto &p : rd) std::printf(" %llx %llx", bits(p.first), bits(p.second));
        double r = sdf.remove_outliers_and_calculate_sdf_value(rd);
        std::printf(" | %llx\n", bits(r));
    }
    return 0;
}
