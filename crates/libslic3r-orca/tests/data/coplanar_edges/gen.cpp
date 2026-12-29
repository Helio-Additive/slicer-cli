// Vectors for tests/coplanar_edges.rs: coplanar_edges() of OrcaSlicer's TriangleMeshSlicer.cpp. The file is included,
// because the function is static. A case is a wavy or flat grid of triangles under a transformation:
//   mesh <vertices> <faces>, the 16 numbers of the transformation by rows, the vertices (bits of the floats), the faces,
//   the edges of the faces, and the flags of the edges as one string of 0 and 1.
#include "libslic3r/TriangleMeshSlicer.cpp"
#include <cstdio>
#include <cstring>
#include <random>

using namespace Slic3r;

static void bits(double v) { unsigned long long u; memcpy(&u, &v, 8); printf(" %016llx", u); }
static void bits(float v) { unsigned u; memcpy(&u, &v, 4); printf(" %08x", u); }

int main()
{
    std::mt19937_64 rng(7);
    std::uniform_real_distribution<double> unit(-1., 1.);
    const double waves[] = { 0., 1e-7, 1e-6, 3e-6, 1e-4 };
    for (int i = 0; i < 40; ++ i) {
        const double wave = waves[i % 5];
        Transform3d  place = Transform3d::Identity();
        place.rotate(Eigen::AngleAxisd(unit(rng) * 3., Vec3d(unit(rng), unit(rng), unit(rng)).normalized()));
        indexed_triangle_set its;
        const int n = 6;
        for (int y = 0; y <= n; ++ y)
            for (int x = 0; x <= n; ++ x)
                its.vertices.emplace_back((place * Vec3d(x * 7.3 + unit(rng), y * 5.1 + unit(rng), wave * unit(rng))).cast<float>());
        for (int y = 0; y < n; ++ y)
            for (int x = 0; x < n; ++ x) {
                const int a = y * (n + 1) + x;
                its.indices.emplace_back(a, a + 1, a + n + 2);
                its.indices.emplace_back(a, a + n + 2, a + n + 1);
            }
        Transform3d trafo = Transform3d::Identity();
        if (i % 3 != 0) {
            trafo.translate(Vec3d(unit(rng) * 1e-7, unit(rng) * 40., unit(rng) * 90.));
            if (i % 3 == 2) {
                trafo.rotate(Eigen::AngleAxisd(unit(rng) * 3., Vec3d(unit(rng), unit(rng), unit(rng)).normalized()));
                trafo.scale(Vec3d(1.1, 0.7, 1.3));
            }
        }
        const std::vector<Vec3i32> edges = its_face_edge_ids(its);
        const CoplanarEdges        flags = coplanar_edges(its, edges, trafo);
        printf("mesh %zu %zu\n", its.vertices.size(), its.indices.size());
        for (int r = 0; r < 4; ++ r)
            for (int c = 0; c < 4; ++ c)
                bits(trafo.matrix()(r, c));
        printf("\n");
        for (const Vec3f &v : its.vertices) { bits(v.x()); bits(v.y()); bits(v.z()); }
        printf("\n");
        for (const auto &f : its.indices) printf(" %d %d %d", f(0), f(1), f(2));
        printf("\n");
        for (const auto &f : edges) printf(" %d %d %d", f(0), f(1), f(2));
        printf("\n");
        for (bool flag : flags) printf("%d", int(flag));
        printf("\n");
    }
}
