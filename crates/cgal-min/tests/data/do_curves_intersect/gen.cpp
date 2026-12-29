// Native vectors for crates/cgal-min/tests/do_curves_intersect_native_parity.rs.
//
// CGAL 5.4's do_curves_intersect (Surface_sweep_2_algorithms.h 190-214, the sweep with
// Do_interior_intersect_visitor, which stops at the first event where two curves meet in their
// interiors) over Arr_segment_traits_2<Exact_predicates_exact_constructions_kernel>::Curve_2, on the
// segment sets of tests/data/surface_sweep_2/gen.cpp (small integer grids with every degeneracy,
// random doubles, collinear runs, stars and fans that share endpoints only, coordinates one ulp
// apart) plus single pairs touching at an endpoint. Per case one line: the segments (bits of the
// doubles in hex) and the answer.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp> // VoronoiUtilsCgal.cpp:1 includes it before CGAL too
#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <CGAL/Arr_segment_traits_2.h>
#include <CGAL/Surface_sweep_2_algorithms.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

using K       = CGAL::Exact_predicates_exact_constructions_kernel;
using Point   = K::Point_2;
using Segment = CGAL::Arr_segment_traits_2<K>::Curve_2;

static uint64_t g_state = 0x2545F4914F6CDD1Dull;
static uint64_t next_u64() { g_state = g_state * 6364136223846793005ull + 1442695040888963407ull; return g_state >> 11; }
static double   uni() { return double(next_u64() >> 1) / double(1ull << 52); }
static int      irand(int n) { return int(next_u64() % uint64_t(n)); }

struct Seg { double x0, y0, x1, y1; };

static std::string ex(const K::FT &v)
{
    std::ostringstream os;
    os << CGAL::exact(v);
    return os.str();
}

static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static void run(const std::vector<Seg> &in)
{
    std::vector<Seg> segs;
    for (const Seg &s : in)
        if (!(s.x0 == s.x1 && s.y0 == s.y1)) segs.push_back(s); // no degenerate segment
    std::vector<Segment> curves;
    std::printf("c %zu", segs.size());
    for (const Seg &s : segs) {
        std::printf(" %llx %llx %llx %llx", bits(s.x0), bits(s.y0), bits(s.x1), bits(s.y1));
        curves.emplace_back(Point(s.x0, s.y0), Point(s.x1, s.y1));
    }
    std::printf(" r %d\n", int(CGAL::do_curves_intersect(curves.begin(), curves.end())));
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        // One case from a file of "x0 y0 x1 y1" lines (hex floats), for shrinking a difference.
        FILE *f = std::fopen(argv[1], "r");
        std::vector<Seg> v;
        Seg s;
        while (f && std::fscanf(f, "%la %la %la %la", &s.x0, &s.y0, &s.x1, &s.y1) == 4)
            v.push_back(s);
        if (f) std::fclose(f);
        run(v);
        return 0;
    }
    // 1. Small integer grids: every degeneracy.
    for (int c = 0; c < 120; ++c) {
        int g = 3 + c % 6, n = 2 + irand(c < 60 ? 8 : 40);
        std::vector<Seg> v;
        for (int i = 0; i < n; ++i)
            v.push_back({double(irand(g)), double(irand(g)), double(irand(g)), double(irand(g))});
        run(v);
    }
    // 2. Random doubles in general position.
    for (int c = 0; c < 40; ++c) {
        int n = 2 + irand(c < 30 ? 24 : 60);
        std::vector<Seg> v;
        for (int i = 0; i < n; ++i)
            v.push_back({uni() * 100. - 50., uni() * 100. - 50., uni() * 100. - 50., uni() * 100. - 50.});
        run(v);
    }
    // 3. Collinear runs with overlaps and duplicates, plus crossing lines.
    for (int c = 0; c < 40; ++c) {
        std::vector<Seg> v;
        int n = 2 + irand(8);
        double dx = (c % 3 == 0) ? 1. : (c % 3 == 1 ? 0. : 1.), dy = (c % 3 == 0) ? 0. : (c % 3 == 1 ? 1. : 0.5);
        for (int i = 0; i < n; ++i) {
            double a = irand(10), b = irand(10);
            v.push_back({a * dx, a * dy, b * dx, b * dy});
        }
        int m = irand(4);
        for (int i = 0; i < m; ++i)
            v.push_back({double(irand(10)), double(irand(10)) - 5., double(irand(10)), double(irand(10)) + 5.});
        run(v);
    }
    // 4. Stars around one point (a Voronoi vertex) and fans with shared endpoints only.
    for (int c = 0; c < 30; ++c) {
        std::vector<Seg> v;
        int n = 3 + irand(10);
        double cx = uni() * 10., cy = uni() * 10.;
        for (int i = 0; i < n; ++i) {
            double a = 2. * M_PI * double(i) / double(n);
            v.push_back({cx, cy, cx + 3. * std::cos(a), cy + 3. * std::sin(a)});
        }
        if (c % 2 == 1)
            for (int i = 0; i < n; ++i) {
                const Seg &s = v[i], &t = v[(i + 1) % n];
                v.push_back({s.x1, s.y1, t.x1, t.y1});
            }
        if (c % 3 == 2)
            v.push_back({cx - 4., cy, cx + 4., cy + 0.5});
        run(v);
    }
    // 5. Coordinates one ulp apart.
    for (int c = 0; c < 30; ++c) {
        std::vector<Seg> v;
        int n = 2 + irand(6);
        double base = 1. + uni();
        for (int i = 0; i < n; ++i) {
            double x0 = base, y0 = base, x1 = base, y1 = base;
            for (int k = irand(4); k > 0; --k) x0 = std::nextafter(x0, 10.);
            for (int k = irand(4); k > 0; --k) y0 = std::nextafter(y0, 10.);
            for (int k = irand(4); k > 0; --k) x1 = std::nextafter(x1, 0.);
            for (int k = irand(4); k > 0; --k) y1 = std::nextafter(y1, 0.);
            if (irand(2)) { x1 += 1.; y1 += irand(3) - 1.; } else { x0 -= 1.; y0 -= irand(3) - 1.; }
            v.push_back({x0, y0, x1, y1});
        }
        run(v);
    }
    // 6. Pairs and chains that touch at endpoints only, and T-junctions.
    for (int c = 0; c < 40; ++c) {
        std::vector<Seg> v;
        double x = irand(5), y = irand(5);
        v.push_back({x, y, x + 1 + irand(3), y + irand(3)});
        if (c % 4 == 0) v.push_back({x, y, x - 1, y + 2});                       // shared endpoint
        else if (c % 4 == 1) v.push_back({v[0].x1, v[0].y1, v[0].x1 + 1, v[0].y1 - 1}); // chain
        else if (c % 4 == 2) v.push_back({(v[0].x0 + v[0].x1) / 2, (v[0].y0 + v[0].y1) / 2, x, y + 3}); // T-junction
        else v.push_back({x + 0.5, y - 1, x + 0.5, y + 4});                     // a crossing
        run(v);
    }
    return 0;
}
