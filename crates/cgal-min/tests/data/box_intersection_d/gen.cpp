// Native vectors for crates/cgal-min/tests/box_intersection_d_native_parity.rs: CGAL 5.4's
// box_self_intersection_d and box_intersection_d (Box_intersection_d, Sequential_tag) on boxes
// `Box_with_info_d<double, D, int, ID_FROM_BOX_ADDRESS>` held in one std::vector and passed as
// `const Box*` ranges, as self_intersections.h and Corefinement/intersection_impl.h pass them, for
// D = 1, 2, 3, both topologies, both settings and cutoffs from 1 to 2000 (the segment tree, its
// spanning intervals, the random approximate median and both scans). Box families: integer grid
// boxes (many equal ends, ties broken by the ids), random boxes, identical boxes, points
// (zero-size boxes), nested boxes, and long thin boxes. Each line prints the boxes, the pairs in the
// order CGAL reports them (their indices) and the order the call leaves the caller's ranges in.
// A case with more than 30,000 pairs is generated but not printed.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <CGAL/box_intersection_d.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include <utility>
#include <cmath>

static uint64_t g_state = 0xB0C5B0C5ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

template <int D> using Box = CGAL::Box_intersection_d::Box_with_info_d<double, D, int, CGAL::Box_intersection_d::ID_FROM_BOX_ADDRESS>;

template <int D> static void make_box(std::vector<Box<D>> &boxes, int family, int i, int n) {
    double lo[D], hi[D];
    // the space grows with the number of boxes so that the number of pairs stays near linear
    const double ext = std::ceil(std::pow(double(n > 30 ? n : 30) / 30.0, 1.0 / D));
    for (int d = 0; d < D; ++d) {
        switch (family) {
        case 0: { // integer grid
            int g = int((4 + int(lcg() % 40)) * ext), s = int(lcg() % 4);
            lo[d] = double(lcg() % g); hi[d] = lo[d] + double(s); break; }
        case 1: { // random
            lo[d] = rnd() * 10.0 * ext; hi[d] = lo[d] + rnd() * rnd() * 2.0; break; }
        case 2: { // identical
            lo[d] = 1.0; hi[d] = 2.0; break; }
        case 3: { // points, duplicated
            lo[d] = double(lcg() % int(6 * ext)) * 0.5; hi[d] = lo[d]; break; }
        case 4: { // nested
            double c = 5.0, h = 5.0 * double(n - i) / double(n) + (lcg() % 3) * 0.25;
            lo[d] = c - h; hi[d] = c + h; break; }
        default: { // long thin: long in one dimension
            if (int(lcg() % D) == d || (i % 7 == 0)) { lo[d] = double(lcg() % 3); hi[d] = lo[d] + 20.0 + double(lcg() % 5); }
            else { lo[d] = double(lcg() % int(30 * ext * ext)); hi[d] = lo[d] + double(lcg() % 2); }
            break; }
        }
    }
    boxes.push_back(Box<D>(lo, hi, i));
}

template <int D> static bool run_case(int k, int family, int n1, int n2, bool self, bool closed, bool bipartite, std::ptrdiff_t cutoff) {
    std::vector<Box<D>> boxes;
    boxes.reserve(n1 + n2);
    // mixed families sometimes
    for (int i = 0; i < n1 + n2; ++i) {
        int f = family;
        if (family == 6) { f = int(lcg() % 6); if (f == 4 && i % 4 != 0) f = 1; }
        make_box<D>(boxes, f, i, n1 + n2);
    }
    std::vector<const Box<D>*> r1, r2;
    for (int i = 0; i < n1; ++i) r1.push_back(&boxes[i]);
    for (int i = n1; i < n1 + n2; ++i) r2.push_back(&boxes[i]);
    std::vector<std::pair<int, int>> pairs;
    auto cb = [&](const Box<D> *a, const Box<D> *b) { pairs.push_back(std::make_pair(a->info(), b->info())); };
    CGAL::Box_intersection_d::Topology topo = closed ? CGAL::Box_intersection_d::CLOSED : CGAL::Box_intersection_d::HALF_OPEN;
    CGAL::Box_intersection_d::Setting setting = bipartite ? CGAL::Box_intersection_d::BIPARTITE : CGAL::Box_intersection_d::COMPLETE;
    if (self)
        CGAL::box_self_intersection_d(r1.begin(), r1.end(), cb, cutoff, topo);
    else
        CGAL::box_intersection_d(r1.begin(), r1.end(), r2.begin(), r2.end(), cb, cutoff, topo, setting);
    // keep the vectors small: a case with more than 30,000 pairs is not printed
    if (pairs.size() > 30000)
        return false;
    std::printf("case %d %d %d %c %d %d %ld %d %d", k, family, D, self ? 's' : 'b', closed ? 1 : 0, bipartite ? 1 : 0, (long) cutoff, n1, n2);
    for (const Box<D> &b : boxes) {
        for (int d = 0; d < D; ++d) std::printf(" %llx", bits(b.min_coord(d)));
        for (int d = 0; d < D; ++d) std::printf(" %llx", bits(b.max_coord(d)));
    }
    std::printf(" pairs %zu", pairs.size());
    for (auto &p : pairs) std::printf(" %d %d", p.first, p.second);
    std::printf(" after");
    for (auto *b : r1) std::printf(" %d", b->info());
    for (auto *b : r2) std::printf(" %d", b->info());
    std::printf("\n");
    return true;
}

int main() {
    const int sizes[] = {0, 1, 2, 5, 12, 30, 90, 200, 600, 1500, 3000};
    const std::ptrdiff_t cutoffs[] = {1, 2, 3, 10, 50, 2000};
    int k = 0;
    for (int rep = 0; rep < 3; ++rep)
        for (int family = 0; family < 7; ++family)
            for (int si = 0; si < 11; ++si) {
                int n = sizes[si];
                if (family == 2 && n > 200) continue;   // identical boxes: n^2 pairs
                if (family == 4 && n > 200) continue;   // nested: n^2 pairs
                if (family == 3 && n > 600) continue;   // points on a small grid: many duplicates
                int D = 1 + int(lcg() % 3);
                if (D == 1 && n > 600) D = 2;
                std::ptrdiff_t cutoff = cutoffs[lcg() % 6];
                bool closed = (lcg() % 3) != 0;
                bool self = (lcg() % 2) == 0;
                bool bipartite = (lcg() % 3) != 0;
                int n1 = self ? n : int(lcg() % (n + 1));
                int n2 = self ? 0 : n - n1;
                bool printed;
                if (D == 1) printed = run_case<1>(k, family, n1, n2, self, closed, bipartite, cutoff);
                else if (D == 2) printed = run_case<2>(k, family, n1, n2, self, closed, bipartite, cutoff);
                else printed = run_case<3>(k, family, n1, n2, self, closed, bipartite, cutoff);
                if (printed) ++k;
            }
    return 0;
}
