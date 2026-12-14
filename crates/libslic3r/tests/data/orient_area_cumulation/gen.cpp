// Vectors for tests/orient_area_cumulation_native_parity.rs (R1045): Orient.cpp AutoOrienter::area_cumulation
// (234-256) and area_cumulation_accurate (258-288), members of a class defined in the .cpp (the pin's translation
// unit is compiled here with the engine's flags, libc++'s std::unordered_map with VecHash and std::sort), on an
// orienter of a cube whose inputs are replaced by random normals drawn from small sets (repeated keys, keys that
// share a VecHash bucket, -0 and +0) and areas with ties.
// A lines: n, the n normals, the n areas, num_directions, then the orientations area_cumulation pushes.
// B lines: n, the n accurate normals, the n quantized normals, the n areas, num_directions, then the orientations
// area_cumulation_accurate pushes. Floats as %08x.
#include "Orient.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0x6A09E667F3BCC908ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }
static void pv(const std::vector<Slic3r::Vec3f> &vs) { std::printf(" %zu", vs.size()); for (auto &v : vs) { pf(v.x()); pf(v.y()); pf(v.z()); } }
static Slic3r::Vec3f rand_normal(const std::vector<Slic3r::Vec3f> &pool)
{
    using Slic3r::Vec3f;
    int kind = int(xs() % 8);
    if (kind < 4 && !pool.empty()) return pool[xs() % pool.size()];
    if (kind == 4) { float s = (xs() % 2) ? -0.f : 0.f; return Vec3f(s, (xs() % 2) ? -0.f : 0.f, (xs() % 2) ? 1.f : -1.f); }
    if (kind == 5) { int k = int(xs() % 3); Vec3f v(0.f, 0.f, 0.f); v(k) = (xs() % 2) ? 1.f : -1.f; return v; }
    Vec3f r(float(rd() - 0.5), float(rd() - 0.5), float(rd() - 0.5));
    return r.normalized();
}
int main()
{
    using namespace Slic3r;
    TriangleMesh cube(its_make_cube(10., 20., 30.));
    orientation::AutoOrienter ao(&cube);
    for (int c = 0; c < 800; ++c) {
        int n = int(xs() % 120);
        std::vector<Vec3f> pool;
        int np = 1 + int(xs() % 12);
        for (int k = 0; k < np; ++k) pool.push_back(rand_normal({}));
        // near keys: same VecHash bucket, different values
        for (int k = 0; k < np && k < 4; ++k) pool.push_back(pool[k] + Vec3f(float(rd() * 1e-3), 0.f, 0.f));
        Eigen::MatrixXf normals(n, 3);
        Eigen::VectorXf areas(n);
        for (int i = 0; i < n; ++i) {
            Vec3f v = rand_normal(pool);
            normals.row(i) = v;
            int ak = int(xs() % 4);
            areas(i) = ak == 0 ? float(1 + xs() % 5) : ak == 1 ? 0.5f : float(rd() * 100.);
        }
        int nd = (c % 3 == 0) ? 10 : 1 + int(xs() % 20);
        ao.orientations.clear();
        ao.area_cumulation(normals, areas, nd);
        std::printf("A %d", n);
        for (int i = 0; i < n; ++i) { pf(normals(i, 0)); pf(normals(i, 1)); pf(normals(i, 2)); }
        for (int i = 0; i < n; ++i) pf(areas(i));
        std::printf(" %d", nd);
        pv(ao.orientations);
        std::printf("\n");
    }
    for (int c = 0; c < 800; ++c) {
        int n = int(xs() % 120);
        std::vector<Vec3f> pool;
        int np = 1 + int(xs() % 12);
        for (int k = 0; k < np; ++k) pool.push_back(rand_normal({}));
        std::vector<Vec3f> acc(n);
        Eigen::MatrixXf quant(n, 3);
        Eigen::VectorXf areas(n);
        for (int i = 0; i < n; ++i) {
            Vec3f v = rand_normal(pool);
            // accurate normals near the pool's, quantized with the orienter's own quantize_vec3f
            Vec3f a = (v + Vec3f(float((rd() - 0.5) * 2e-3), float((rd() - 0.5) * 2e-3), 0.f));
            acc[i] = a;
            quant.row(i) = ao.quantize_vec3f(a);
            int ak = int(xs() % 4);
            areas(i) = ak == 0 ? float(1 + xs() % 5) : ak == 1 ? 0.5f : float(rd() * 100.);
        }
        int nd = (c % 3 == 0) ? 10 : 1 + int(xs() % 20);
        ao.orientations.clear();
        ao.area_cumulation_accurate(acc, quant, areas, nd);
        std::printf("B %d", n);
        for (int i = 0; i < n; ++i) { pf(acc[i].x()); pf(acc[i].y()); pf(acc[i].z()); }
        for (int i = 0; i < n; ++i) { pf(quant(i, 0)); pf(quant(i, 1)); pf(quant(i, 2)); }
        for (int i = 0; i < n; ++i) pf(areas(i));
        std::printf(" %d", nd);
        pv(ao.orientations);
        std::printf("\n");
    }
    return 0;
}
