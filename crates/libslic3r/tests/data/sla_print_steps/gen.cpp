// Vectors for tests/sla_print_steps_native_parity.rs (R1041). SLAPrintSteps.cpp's helpers are in an anonymous
// namespace or static, so the pin's translation unit is compiled here with the engine's flags (the archive's
// SLAPrintSteps.o is then not linked in) and they are called directly:
//   L lines: OBJ_STEP_LABELS(0..6) and PRINT_STEP_LABELS(0..1) (SLAPrintSteps.cpp 41-73);
//   C lines: FaceHash::to_chars / hash (155-183) of random int64 triples;
//   (the engine's build has no SLA/Hollowing.cpp: four of its symbols get link-only definitions below)
//   M blocks: a random mesh (some vertices unused, some faces repeated), FaceHash::facekey of every face
//             (185-202), FaceHash(mesh).find of the faces of a second mesh that shares some triangles
//             (204-213), and remove_unconnected_vertices (304-331).
#include "SLAPrintSteps.cpp"
// The engine's build leaves SLA/Hollowing.cpp (OpenVDB) out; these four symbols are referenced by the
// translation unit's hollowing step only, which nothing here calls. Link-only definitions:
namespace Slic3r { namespace sla {
void InteriorDeleter::operator()(Interior *) {}
indexed_triangle_set &get_mesh(Interior &) { static indexed_triangle_set m; return m; }
InteriorPtr generate_interior(const TriangleMesh &, const HollowingConfig &, const JobController &) { return {}; }
bool DrainHole::operator==(const DrainHole &) const { return false; }
} }
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
int main()
{
    for (size_t i = 0; i < 7; ++i) std::printf("L O %zu %s\n", i, OBJ_STEP_LABELS(i).c_str());
    for (size_t i = 0; i < 2; ++i) std::printf("L P %zu %s\n", i, PRINT_STEP_LABELS(i).c_str());
    for (int i = 0; i < 2000; ++i) {
        Vec<3, int64_t> v;
        for (int k = 0; k < 3; ++k) {
            int sh = int(xs() % 59);
            int64_t m = int64_t(xs() >> (64 - sh - 1));
            v(k) = (xs() % 7 == 0) ? 0 : ((xs() & 1) ? -m : m);
        }
        std::printf("C %" PRId64 " %" PRId64 " %" PRId64 " %s\n", v(0), v(1), v(2), FaceHash::hash(v).c_str());
    }
    for (int m = 0; m < 200; ++m) {
        indexed_triangle_set a, b;
        size_t nv = 4 + xs() % 40, nf = 1 + xs() % 60;
        float s = float(std::pow(10., int(xs() % 3) - 2)); // coordinates up to 100 mm: the scaled cross product stays below 2^56
        for (size_t i = 0; i < nv; ++i)
            a.vertices.emplace_back(float((rd() - 0.5) * 200. * s), float((rd() - 0.5) * 200. * s), float(rd() * 100. * s));
        for (size_t i = 0; i < nf; ++i) {
            if (i > 0 && xs() % 9 == 0) { a.indices.push_back(a.indices[xs() % a.indices.size()]); continue; }
            // only the first 3/4 of the vertices are used, so some stay unconnected
            size_t used = std::max<size_t>(3, nv * 3 / 4);
            a.indices.emplace_back(int(xs() % used), int(xs() % used), int(xs() % used));
        }
        // b: half of a's faces (same coordinates, other vertex order in the array), plus random faces
        b.vertices = a.vertices;
        for (size_t i = 0; i < nv; ++i) b.vertices.emplace_back(float((rd() - 0.5) * 200. * s), float((rd() - 0.5) * 200. * s), float(rd() * 100. * s));
        for (size_t i = 0; i < nf; ++i)
            if (xs() & 1) b.indices.push_back(a.indices[i]);
            else b.indices.emplace_back(int(nv + xs() % nv), int(xs() % (2 * nv)), int(xs() % (2 * nv)));
        std::printf("M %zu %zu\n", a.vertices.size(), a.indices.size());
        for (auto &v : a.vertices) { std::printf("V"); pf(v.x()); pf(v.y()); pf(v.z()); std::printf("\n"); }
        for (auto &f : a.indices) std::printf("F %d %d %d %s\n", f(0), f(1), f(2), FaceHash::facekey(f, a.vertices).c_str());
        std::printf("N %zu %zu\n", b.vertices.size(), b.indices.size());
        for (auto &v : b.vertices) { std::printf("V"); pf(v.x()); pf(v.y()); pf(v.z()); std::printf("\n"); }
        FaceHash fh{a};
        for (auto &f : b.indices) std::printf("G %d %d %d %d\n", f(0), f(1), f(2), int(fh.find(FaceHash::facekey(f, b.vertices))));
        indexed_triangle_set r = remove_unconnected_vertices(a);
        std::printf("R %zu %zu\n", r.vertices.size(), r.indices.size());
        for (auto &v : r.vertices) { std::printf("V"); pf(v.x()); pf(v.y()); pf(v.z()); std::printf("\n"); }
        for (auto &f : r.indices) std::printf("I %d %d %d\n", f(0), f(1), f(2));
    }
    return 0;
}
