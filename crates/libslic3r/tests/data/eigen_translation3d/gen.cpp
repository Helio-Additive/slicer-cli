// Generator of tests/data/eigen_translation3d/vectors.txt.gz: Eigen 5.0.1 compiled with the engine's flags, as
// CutUtils.cpp 85-86 writes it: `Transform3d dts = (*destination_to_source) * Eigen::Translation3d(mesh_offset)` (the
// pin's Transform3d, Eigen::DontAlign), on random affine transforms (rotations times scalings, general ones, signed
// zeros and identity rows among them) and offsets.
// Lines: <16: the transform, row major> <3: offset> | <16: the product, row major>, doubles %016llx.
#include "libslic3r/Point.hpp"
#include <Eigen/Geometry>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
static uint64_t g = 0x5A17C3E9D02B4F86ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
__attribute__((noinline)) Transform3d compose(const Transform3d &t, const Vec3d &v) { return t * Eigen::Translation3d(v); }
static double rv() { int k = int(xs() % 8); if (k == 0) return 0.0; if (k == 1) return -0.0; return (rd() - 0.5) * 20.; }
int main()
{
    for (int c = 0; c < 4000; ++c) {
        Transform3d t = Transform3d::Identity();
        if (xs() % 3 == 0) {
            t.rotate(Eigen::AngleAxisd(rd() * 6.3, Vec3d(rd() - 0.5, rd() - 0.5, rd() - 0.5).normalized()));
            t.scale(Vec3d(0.5 + rd() * 2, 0.5 + rd() * 2, 0.5 + rd() * 2));
            t.pretranslate(Vec3d(rv(), rv(), rv()));
        } else {
            for (int r = 0; r < 3; ++r) for (int k = 0; k < 4; ++k) t.matrix()(r, k) = rv();
        }
        Vec3d v(rv(), rv(), rv());
        Transform3d p = compose(t, v);
        for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) pd(t.matrix()(r, k));
        pd(v.x()); pd(v.y()); pd(v.z());
        for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) pd(p.matrix()(r, k));
        std::printf("\n");
    }
    return 0;
}
