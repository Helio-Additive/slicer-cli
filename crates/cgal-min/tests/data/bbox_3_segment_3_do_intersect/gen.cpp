// CGAL 5.4's Intersections::internal::do_intersect_bbox_segment_aux<double, bounded_0, bounded_1,
// false> (Bbox_3_Segment_3_do_intersect.h), the test AABB_traits_SDF runs for a segment or a ray
// and a box: per line the bits of p, q and the box, then the answers for a segment (bounded at
// both ends), a ray (bounded at p) and a line.
#include <boost/next_prior.hpp> // boost::prior, which CGAL 5.4 uses without including it
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Bbox_3.h>
#include <CGAL/Intersections_3/internal/Bbox_3_Segment_3_do_intersect.h>

static uint64_t g_state = 0xB0C5E6ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

int main() {
    for (int t = 0; t < 40000; ++t) {
        int mode = lcg() % 4;
        // mode 0, 1: a small grid (ties, points on the box's faces, axis-parallel and degenerate queries);
        // mode 2: sixteenths; mode 3: fine values whose products round
        auto val = [&]() -> double {
            if (mode <= 1) return double(int(lcg() % 9) - 4);
            if (mode == 2) return double(int(lcg() % 257) - 128) / 16;
            return double(int(lcg() % 2000001) - 1000000) / 1048576.0 * (1.0 + double(lcg() % 1024) / 1048576.0);
        };
        double p[3], q[3], lo[3], hi[3];
        for (int c = 0; c < 3; ++c) {
            p[c] = val(); q[c] = val();
            if (mode == 1 && lcg() % 3 == 0) q[c] = p[c];
            double a = val(), b = val();
            lo[c] = (std::min)(a, b); hi[c] = (std::max)(a, b);
        }
        CGAL::Bbox_3 box(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
        using CGAL::Intersections::internal::do_intersect_bbox_segment_aux;
        bool s = do_intersect_bbox_segment_aux<double, true, true, false>(p[0], p[1], p[2], q[0], q[1], q[2], box);
        bool r = do_intersect_bbox_segment_aux<double, true, false, false>(p[0], p[1], p[2], q[0], q[1], q[2], box);
        bool l = do_intersect_bbox_segment_aux<double, false, false, false>(p[0], p[1], p[2], q[0], q[1], q[2], box);
        for (int c = 0; c < 3; ++c) std::printf("%llx ", bits(p[c]));
        for (int c = 0; c < 3; ++c) std::printf("%llx ", bits(q[c]));
        for (int c = 0; c < 3; ++c) std::printf("%llx ", bits(lo[c]));
        for (int c = 0; c < 3; ++c) std::printf("%llx ", bits(hi[c]));
        std::printf("%d %d %d\n", int(s), int(r), int(l));
    }
    return 0;
}
