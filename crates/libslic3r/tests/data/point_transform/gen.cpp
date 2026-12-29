// Vectors for tests/point_transform_native_parity.rs (R1045): Point.cpp's `transform(const Pointf3s&, const
// Transform3d&)` (29-46) compiled with the engine's flags, on 600 random affine transforms (the 3x4 part random,
// the last row 0 0 0 1) and 1 to 20 random points each.
// Lines: T n <12: the 3x4 part, row major> <the n points> <the n transformed points>, doubles as %016llx.
#include "Point.hpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
static uint64_t g = 0xA54FF53A5F1D36F1ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
int main()
{
    using namespace Slic3r;
    for (int c = 0; c < 600; ++c) {
        int n = 1 + int(xs() % 20);
        Transform3d t = Transform3d::Identity();
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 4; ++j) t.matrix()(i, j) = (rd() - 0.5) * 4.;
        Pointf3s pts(n);
        for (auto &p : pts) p = Vec3d((rd() - 0.5) * 200., (rd() - 0.5) * 200., (rd() - 0.5) * 200.);
        Pointf3s out = transform(pts, t);
        std::printf("T %d", n);
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 4; ++j) pd(t.matrix()(i, j));
        for (auto &p : pts) { pd(p.x()); pd(p.y()); pd(p.z()); }
        for (auto &p : out) { pd(p.x()); pd(p.y()); pd(p.z()); }
        std::printf("\n");
    }
    return 0;
}
