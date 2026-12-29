// Vectors for tests/mesh_boolean_conversions_native_parity.rs (R1041): MeshBoolean.cpp's non-CGAL
// conversions, the engine's own compiled functions (exported by libslic3r_core):
//   E blocks: triangle_mesh_to_eigen (55-66) of a random TriangleMesh;
//   T blocks: eigen_to_triangle_mesh (38-53) of a random EigenMesh;
//   U blocks: mcut::triangle_mesh_to_mcut(TriangleMesh, McutMesh&, Transform3d) (529-553) with a random affine
//             transform, mcut::triangle_mesh_to_mcut(its) (555-561), mcut::empty (528),
//             mcut::mcut_to_triangle_mesh (563-593) and mcut::merge_mcut_meshes (595-602).
#include "libslic3r/MeshBoolean.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
namespace Slic3r { namespace MeshBoolean { namespace mcut {
// MeshBoolean.cpp 519-525, defined in the .cpp only (same members, same order).
struct McutMesh
{
    std::vector<uint32_t> faceSizesArray;
    std::vector<uint32_t> faceIndicesArray;
    std::vector<double>   vertexCoordsArray;
};
void triangle_mesh_to_mcut(const TriangleMesh &src_mesh, McutMesh &srcMesh, const Transform3d &src_nm);
void merge_mcut_meshes(McutMesh &src, const McutMesh &cut);
} } }
using namespace Slic3r;
using namespace Slic3r::MeshBoolean;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static indexed_triangle_set rand_its()
{
    indexed_triangle_set its;
    size_t nv = 3 + xs() % 30, nf = 1 + xs() % 40;
    double s = std::pow(10., int(xs() % 5) - 2);
    for (size_t i = 0; i < nv; ++i) its.vertices.emplace_back(float((rd() - 0.5) * s), float((rd() - 0.5) * s), float((rd() - 0.5) * s));
    for (size_t i = 0; i < nf; ++i) its.indices.emplace_back(int(xs() % nv), int(xs() % nv), int(xs() % nv));
    return its;
}
static void print_its(const char *tag, const indexed_triangle_set &its)
{
    std::printf("%s %zu %zu\n", tag, its.vertices.size(), its.indices.size());
    for (auto &v : its.vertices) { std::printf("V"); pf(v.x()); pf(v.y()); pf(v.z()); std::printf("\n"); }
    for (auto &f : its.indices) std::printf("F %d %d %d\n", f(0), f(1), f(2));
}
static void print_mcut(const char *tag, const mcut::McutMesh &m)
{
    std::printf("%s %zu %zu %zu %d\n", tag, m.faceSizesArray.size(), m.faceIndicesArray.size(), m.vertexCoordsArray.size(), int(mcut::empty(m)));
    std::printf("S"); for (auto v : m.faceSizesArray) std::printf(" %u", v); std::printf("\n");
    std::printf("X"); for (auto v : m.faceIndicesArray) std::printf(" %u", v); std::printf("\n");
    std::printf("D"); for (auto v : m.vertexCoordsArray) pd(v); std::printf("\n");
}
int main()
{
    for (int c = 0; c < 150; ++c) {
        indexed_triangle_set its = rand_its();
        print_its("E", its);
        EigenMesh em = triangle_mesh_to_eigen(TriangleMesh(its));
        std::printf("EV %d %d", int(em.first.rows()), int(em.first.cols()));
        for (Eigen::Index r = 0; r < em.first.rows(); ++r) for (Eigen::Index k = 0; k < 3; ++k) pd(em.first(r, k));
        std::printf("\nEF %d %d", int(em.second.rows()), int(em.second.cols()));
        for (Eigen::Index r = 0; r < em.second.rows(); ++r) for (Eigen::Index k = 0; k < 3; ++k) std::printf(" %d", em.second(r, k));
        std::printf("\n");
    }
    for (int c = 0; c < 150; ++c) {
        size_t nv = 3 + xs() % 30, nf = 1 + xs() % 40;
        double s = std::pow(10., int(xs() % 5) - 2);
        EigenMesh em;
        em.first.resize(Eigen::Index(nv), 3);
        em.second.resize(Eigen::Index(nf), 3);
        std::printf("T %zu %zu", nv, nf);
        for (size_t r = 0; r < nv; ++r) for (int k = 0; k < 3; ++k) { em.first(Eigen::Index(r), k) = (rd() - 0.5) * s; pd(em.first(Eigen::Index(r), k)); }
        for (size_t r = 0; r < nf; ++r) for (int k = 0; k < 3; ++k) { em.second(Eigen::Index(r), k) = int(xs() % nv); std::printf(" %d", em.second(Eigen::Index(r), k)); }
        std::printf("\n");
        print_its("TR", eigen_to_triangle_mesh(em).its);
    }
    for (int c = 0; c < 150; ++c) {
        indexed_triangle_set a = rand_its(), b = rand_its();
        Transform3d t = Transform3d::Identity();
        t.rotate(Eigen::AngleAxisd(rd() * 6.283185307179586, Eigen::Vector3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized()));
        t.pretranslate(Vec3d((rd() - 0.5) * 100., (rd() - 0.5) * 100., (rd() - 0.5) * 100.));
        if (c % 3 == 0) t.scale(Vec3d(0.5 + rd(), 0.5 + rd(), 0.5 + rd()));
        print_its("U", a);
        print_its("UB", b);
        std::printf("M");
        for (int r = 0; r < 3; ++r) for (int k = 0; k < 4; ++k) pd(t.matrix()(r, k));
        std::printf("\n");
        mcut::McutMesh ma;
        mcut::triangle_mesh_to_mcut(TriangleMesh(a), ma, t);
        print_mcut("MA", ma);
        mcut::McutMeshPtr mb = mcut::triangle_mesh_to_mcut(b);
        print_mcut("MB", *mb);
        print_its("MT", mcut::mcut_to_triangle_mesh(ma).its);
        mcut::merge_mcut_meshes(ma, *mb);
        print_mcut("MM", ma);
    }
    mcut::McutMesh empty_mesh;
    print_mcut("ME", empty_mesh);
    return 0;
}
