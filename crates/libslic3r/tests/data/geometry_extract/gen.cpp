// Native vectors for tests/geometry_extract_native_parity.rs: Geometry.cpp's extract_rotation (332-334) and its static
// helpers extract_rotation_matrix, extract_rotation_scale, extract_scale and contains_skew (347-396, reached by
// including Geometry.cpp), over assembled transforms (rotation, scale, mirror) and general matrices with skew.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Geometry.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
using namespace Slic3r::Geometry;
static uint64_t g = 0x4F1BBCDCBFA53E0BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static void pm(const Transform3d &t) { for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) std::printf(" %016" PRIx64, bits(t.matrix()(r, c))); }
int main() {
    for (int k = 0; k < 2000; ++k) {
        Transform3d t = Transform3d::Identity();
        int kind = k % 4;
        if (kind == 0 || kind == 1) {
            Vec3d tr((rd() - 0.5) * 200, (rd() - 0.5) * 200, (rd() - 0.5) * 200);
            Vec3d rot((rd() - 0.5) * 6.4, (rd() - 0.5) * 6.4, (rd() - 0.5) * 6.4);
            if (k % 8 == 0) rot = Vec3d(0., 0., (rd() - 0.5) * 6.4);
            Vec3d sc(0.2 + rd() * 3, 0.2 + rd() * 3, 0.2 + rd() * 3);
            if (k % 3 == 0) sc = Vec3d::Ones() * (0.5 + rd());
            Vec3d mir(1., 1., 1.);
            if (kind == 1) mir((xs() % 3)) = -1.;
            t = assemble_transform(tr, rot, sc, mir);
        } else {
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) t.matrix()(r, c) = (r == c ? 1.5 : 0.) + (rd() - 0.5) * (kind == 2 ? 0.6 : 2.0);
            for (int r = 0; r < 3; ++r) t.matrix()(r, 3) = (rd() - 0.5) * 100;
        }
        std::printf("T");
        pm(t);
        std::printf(" ->");
        pm(extract_rotation_matrix(t));
        auto rs = extract_rotation_scale(t);
        pm(rs.first);
        pm(rs.second);
        pm(extract_scale(t));
        Vec3d er = extract_rotation(t);
        std::printf(" %d %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n", int(contains_skew(t)), bits(er.x()), bits(er.y()), bits(er.z()));
    }
    return 0;
}
