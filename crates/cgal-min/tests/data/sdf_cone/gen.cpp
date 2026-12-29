// CGAL 5.4's SDF_calculation::calculate_sdf_value_of_facet: the segments of every facet's cone.
// The class asks its traits' is_degenerate_3_object() about each segment before it casts it
// (SDF_calculation.h 320); the traits here record the segment there and answer as the kernel does.
// Output: per mesh `M nv nf <vertex bits> <face indices> cone_angle number_of_rays max_diagonal
// normal_multiplier disk_multiplier <the disk samples' x, y and weight bits>`,
// then per facet `F index count <source and target bits of each segment>`.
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

static std::vector<std::array<double, 6>> g_segments;

struct Hook_traits : public K {
    struct Is_degenerate_3 {
        typedef bool result_type;
        bool operator()(const K::Segment_3& s) const {
            g_segments.push_back({s.source().x(), s.source().y(), s.source().z(), s.target().x(), s.target().y(), s.target().z()});
            return K().is_degenerate_3_object()(s);
        }
        bool operator()(const K::Ray_3& r) const { return K().is_degenerate_3_object()(r); }
    };
    Is_degenerate_3 is_degenerate_3_object() const { return Is_degenerate_3(); }
};

static uint64_t g_state = 0x5DFC0E1ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static void run(const std::vector<K::Point_3>& pts, const std::vector<std::array<int, 3>>& tris, double cone_angle, std::size_t number_of_rays) {
    Mesh m;
    std::vector<Mesh::Vertex_index> vs;
    for (const auto& p : pts) vs.push_back(m.add_vertex(p));
    for (const auto& t : tris) m.add_face(vs[t[0]], vs[t[1]], vs[t[2]]);
    typedef CGAL::internal::SDF_calculation<Mesh, VPM, Hook_traits> Sdf;
    Sdf sdf(m, get(CGAL::vertex_point, m), false, true, Hook_traits());
    Sdf::Disk_samples_list disk_samples;
    Sdf::Default_sampler()(number_of_rays, std::back_inserter(disk_samples));
    std::printf("M %zu %zu", pts.size(), tris.size());
    for (const auto& p : pts) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
    for (const auto& t : tris) std::printf(" %d %d %d", t[0], t[1], t[2]);
    std::printf(" %llx %zu %llx", bits(cone_angle), number_of_rays, bits(sdf.max_diagonal));
    { // the two multipliers as SDF_calculation.h 281-295 computes them (this build makes one sincos call of the two)
        double a = cone_angle;
        if (a < 0.0 || a > CGAL_PI) a = (std::min)(CGAL_PI, (std::max)(0.0, a));
        const double normal_multiplier(cos(a / 2.0));
        const double disk_multiplier(sin(a / 2.0));
        std::printf(" %llx %llx", bits(normal_multiplier), bits(disk_multiplier));
    }
    for (const auto& d : disk_samples) std::printf(" %llx %llx %llx", bits(d.get<0>()), bits(d.get<1>()), bits(d.get<2>()));
    std::printf("\n");
    for (auto f : faces(m)) {
        g_segments.clear();
        boost::optional<double> v = sdf.calculate_sdf_value_of_facet(f, cone_angle, true, disk_samples);
        (void) v;
        std::printf("F %d %zu", int(f), g_segments.size());
        for (const auto& s : g_segments) for (double c : s) std::printf(" %llx", bits(c));
        std::printf("\n");
    }
}

int main() {
    const double default_angle = 2.0 / 3.0 * CGAL_PI; // mesh_segmentation.h's default cone_angle
    const std::vector<std::array<int, 3>> tet = {{0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2}};
    const std::vector<std::array<int, 3>> box = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    for (int t = 0; t < 400; ++t) {
        int mode = lcg() % 5;
        double angle = (lcg() % 3 == 0) ? urand() * CGAL_PI : default_angle;
        if (lcg() % 40 == 0) angle = (lcg() % 2) ? -0.5 : 4.0; // clamped
        std::size_t rays = (lcg() % 3 == 0) ? 1 + lcg() % 40 : 25;
        if (mode == 0) { // an axis-parallel box: normals with zero coordinates
            double x0 = urand() * 10 - 5, y0 = urand() * 10 - 5, z0 = urand() * 10 - 5, dx = 0.1 + urand() * 20, dy = 0.1 + urand() * 20, dz = 0.1 + urand() * 20;
            std::vector<K::Point_3> p = {{x0, y0, z0}, {x0 + dx, y0, z0}, {x0 + dx, y0 + dy, z0}, {x0, y0 + dy, z0}, {x0, y0, z0 + dz}, {x0 + dx, y0, z0 + dz}, {x0 + dx, y0 + dy, z0 + dz}, {x0, y0 + dy, z0 + dz}};
            run(p, box, angle, rays);
        } else {
            std::vector<K::Point_3> p;
            double s = (mode == 1) ? 1.0 : (mode == 2) ? 100.0 : 0.01;
            for (int k = 0; k < 4; ++k) p.push_back(K::Point_3((urand() - 0.5) * s, (urand() - 0.5) * s, (urand() - 0.5) * s));
            if (mode == 4) { // one face in a plane parallel to an axis, or three collinear vertices
                if (lcg() % 2) { // exactly collinear: eighths
                    double q[3], d[3];
                    for (int c = 0; c < 3; ++c) { q[c] = double(int(lcg() % 64) - 32) / 8; d[c] = double(1 + lcg() % 16) / 8; }
                    p[0] = K::Point_3(q[0], q[1], q[2]); p[1] = K::Point_3(q[0] + d[0], q[1] + d[1], q[2] + d[2]); p[2] = K::Point_3(q[0] + 2 * d[0], q[1] + 2 * d[1], q[2] + 2 * d[2]);
                }
                else { p[0] = K::Point_3(p[0].x(), p[0].y(), 0.25); p[1] = K::Point_3(p[1].x(), p[1].y(), 0.25); p[2] = K::Point_3(p[2].x(), p[2].y(), 0.25); }
            }
            run(p, tet, angle, rays);
        }
    }
    return 0;
}
