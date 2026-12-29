// Native vectors for tests/fill_base_collision_native_parity.rs: the pin's static
// line_rounded_thick_segment_collision of Fill/FillBase.cpp (lines 665-747, with its lambdas and
// Geometry::ray_circle_intersections_r2_lv2_c / liang_barsky_line_clipping_interval), compiled
// with slicer_cli's flags, on deterministic lines and thick segments in scaled coordinates as
// Fill::connect_infill hands them (FillBase.cpp:1013-1030, 1290-1360); and the contour distances
// closed_contour_distance_ccw / _cw, path_length_along_contour_ccw and path_lengths_along_contour
// (FillBase.cpp:299-338); and both overloads of take (FillBase.cpp:452-496).
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line, doubles as 16 hex digits:
//   <line_a.x line_a.y line_b.x line_b.y segment_a.x segment_a.y segment_b.x segment_b.y offset>
//   -> <intersects> <out.first> <out.second>     (out starts as (-7, -7); untouched when no hit)
// and, after them,
//   d <param1> <param2> <contour_length> -> <ccw> <cw> <path_length_along_contour_ccw>
//       <path_lengths_along_contour.first> <.second>
//   t <m> <contour x y>*m <idx_start> <idx_end> <clockwise> <a> <pl1 x y>*a <b> <pl2 x y>*b -> <n> <x y>*n
//       take(pl1, pl2, contour, idx_start, idx_end, clockwise): pl1 after
//   k <m> <contour x y>*m <q> (<point_idx> <not_taken_prev> <not_taken_next>)*q <start> <end> <clockwise>
//     <a> <pl1>*a <b> <pl2>*b -> <n> <x y>*n (<not_taken_prev> <not_taken_next> <consumed> <prev_trimmed>
//     <next_trimmed>)*q
//       take(pl1, pl2, contour, &cps[start], &cps[end], clockwise) over a ring of q T-joints
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "libslic3r/Fill/FillBase.cpp"

using namespace Slic3r;

static uint64_t g_state = 0x94D049BB133111EBULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static double unit() { return double(xs() >> 11) / 9007199254740992.0; }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }

static double coord(double span) {
    double v = (unit() * 2. - 1.) * span;
    return xs() % 3 ? double(int64_t(v)) : v; // mostly integer points, as cast from Point
}

int main() {
    for (int i = 0; i < 20000; ++i) {
        double span = (xs() % 4 == 0) ? 200. : 2.0e6;
        double cx = coord(5.0e6), cy = coord(5.0e6);
        Vec2d la(cx + coord(span), cy + coord(span));
        Vec2d lb = la;
        switch (xs() % 6) {
        case 0: lb = la + Vec2d(coord(6.), coord(6.)); break;          // shorter than SCALED_EPSILON
        case 1: break;                                                  // a point
        default: lb = Vec2d(cx + coord(span), cy + coord(span)); break;
        }
        Vec2d sa(cx + coord(span), cy + coord(span));
        Vec2d sb = sa;
        switch (xs() % 6) {
        case 0: sb = sa + Vec2d(coord(8.), coord(8.)); break;          // a degenerate segment
        case 1: sb = sa + (lb - la) * unit(); break;                   // parallel to the line
        default: sb = Vec2d(cx + coord(span), cy + coord(span)); break;
        }
        double offset = (xs() % 5 == 0) ? unit() * 30. : unit() * 60000.;
        std::pair<double, double> out(-7., -7.);
        bool hit = line_rounded_thick_segment_collision(la, lb, sa, sb, offset, out);
        pd(la.x()); pd(la.y()); pd(lb.x()); pd(lb.y()); pd(sa.x()); pd(sa.y()); pd(sb.x()); pd(sb.y()); pd(offset);
        std::printf(" -> %d", int(hit)); pd(out.first); pd(out.second); std::printf("\n");
    }
    for (int i = 0; i < 4000; ++i) {
        double len = (xs() % 5 == 0) ? unit() * 10. : unit() * 4.0e7;
        double p1 = (xs() % 7 == 0) ? 0. : (xs() % 7 == 0 ? len : unit() * len);
        double p2 = (xs() % 7 == 0) ? p1 : (xs() % 7 == 0 ? len : unit() * len);
        ContourIntersectionPoint cp1, cp2;
        cp1.contour_idx = cp2.contour_idx = 0;
        cp1.param = p1;
        cp2.param = p2;
        std::pair<double, double> both = path_lengths_along_contour(&cp1, &cp2, len);
        std::printf("d"); pd(p1); pd(p2); pd(len);
        std::printf(" ->"); pd(closed_contour_distance_ccw(p1, p2, len)); pd(closed_contour_distance_cw(p1, p2, len));
        pd(path_length_along_contour_ccw(&cp1, &cp2, len)); pd(both.first); pd(both.second); std::printf("\n");
    }
    auto print_pts = [](const Points &pts) {
        std::printf(" %zu", pts.size());
        for (const Point &p : pts) std::printf(" %" PRId64 " %" PRId64, int64_t(p.x()), int64_t(p.y()));
    };
    auto rand_pt = []() { return Point(coord_t(xs() % 2000001) - 1000000, coord_t(xs() % 2000001) - 1000000); };
    for (int i = 0; i < 6000; ++i) {
        bool joints = i >= 3000;
        size_t m = 3 + xs() % 18;
        Points contour;
        for (size_t j = 0; j < m; ++j) contour.push_back(rand_pt());
        std::vector<ContourIntersectionPoint> cps;
        size_t start, end;
        if (joints) {
            size_t q = 2 + xs() % std::min<size_t>(5, m - 1);
            std::vector<size_t> idx;
            for (size_t j = 0; j < m; ++j) idx.push_back(j);
            for (size_t j = 0; j < q; ++j) std::swap(idx[j], idx[j + xs() % (m - j)]);
            idx.resize(q);
            std::sort(idx.begin(), idx.end());
            cps.resize(q);
            for (size_t j = 0; j < q; ++j) {
                cps[j].contour_idx = 0;
                cps[j].point_idx = idx[j];
                cps[j].contour_not_taken_length_prev = (xs() % 3 == 0) ? std::numeric_limits<double>::max() : double(xs() % 100000);
                cps[j].contour_not_taken_length_next = (xs() % 3 == 0) ? std::numeric_limits<double>::max() : double(xs() % 100000);
                cps[j].prev_on_contour = &cps[(j + q - 1) % q];
                cps[j].next_on_contour = &cps[(j + 1) % q];
            }
            start = xs() % q;
            end = (start + 1 + xs() % (q - 1)) % q;
        } else {
            start = xs() % m;
            end = (start + 1 + xs() % (m - 1)) % m;
        }
        bool clockwise = xs() & 1;
        size_t pstart = joints ? cps[start].point_idx : start, pend = joints ? cps[end].point_idx : end;
        Polyline pl1, pl2;
        size_t a = 1 + xs() % 3, b = 1 + xs() % 3;
        for (size_t j = 0; j < a; ++j) pl1.points.push_back(rand_pt());
        pl1.points.push_back(contour[pstart]);
        pl2.points.push_back(contour[pend]);
        for (size_t j = 0; j < b; ++j) pl2.points.push_back(rand_pt());
        std::printf(joints ? "k" : "t"); print_pts(contour);
        if (joints) {
            std::printf(" %zu", cps.size());
            for (const ContourIntersectionPoint &cp : cps) { std::printf(" %zu", cp.point_idx); pd(cp.contour_not_taken_length_prev); pd(cp.contour_not_taken_length_next); }
        }
        std::printf(" %zu %zu %d", start, end, int(clockwise));
        print_pts(pl1.points); print_pts(pl2.points);
        if (joints)
            take(pl1, pl2, contour, &cps[start], &cps[end], clockwise);
        else
            take(pl1, pl2, contour, start, end, clockwise);
        std::printf(" ->"); print_pts(pl1.points);
        for (const ContourIntersectionPoint &cp : cps) {
            pd(cp.contour_not_taken_length_prev); pd(cp.contour_not_taken_length_next);
            std::printf(" %d %d %d", int(cp.consumed), int(cp.prev_trimmed), int(cp.next_trimmed));
        }
        std::printf("\n");
    }
    return 0;
}
