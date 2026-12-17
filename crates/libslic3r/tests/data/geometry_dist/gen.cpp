// Native vectors for tests/geometry_dist_native_parity.rs: Geometry.cpp's dist (284-291) and
// project_point_to_segment (293-304), templates instantiated here for boost::polygon point_data<double> /
// segment_data<double> by including Geometry.cpp.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Geometry.cpp"
#include <cinttypes>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
using namespace Slic3r::Geometry;
static uint64_t g = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double rd() { return double(int64_t(xs() >> 11)) / double(1ull << 53); }
static uint64_t bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
int main() {
    using P = boost::polygon::point_data<double>;
    using S = boost::polygon::segment_data<double>;
    for (int c = 0; c < 5000; ++c) {
        double sc = (c % 3 == 0) ? 1. : (c % 3 == 1 ? 1e6 : 1e-3);
        P a((rd() - 0.5) * sc, (rd() - 0.5) * sc), b((rd() - 0.5) * sc, (rd() - 0.5) * sc);
        double t = rd();
        P q(a.x() + t * (b.x() - a.x()) + (rd() - 0.5) * sc * 0.1, a.y() + t * (b.y() - a.y()) + (rd() - 0.5) * sc * 0.1);
        S s(a, b);
        P f = project_point_to_segment(s, q);
        std::printf("%016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " %016" PRIx64 " -> %016" PRIx64 " %016" PRIx64 " %016" PRIx64 "\n",
                    bits(a.x()), bits(a.y()), bits(b.x()), bits(b.y()), bits(q.x()), bits(q.y()), bits(dist(a, b)), bits(f.x()), bits(f.y()));
    }
    return 0;
}
