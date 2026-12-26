// Native vectors for tests/clipper_minkowski_native_parity.rs: ClipperLib's Minkowski (clipper.cpp 4003-4044,
// sum and difference, open and closed paths), MinkowskiSum of a path and of paths (4047-4053, 4065-4081),
// TranslatePath (4056-4062) and MinkowskiDiff (4084-4090) of the pin's src/clipper (no CLIPPERLIB_USE_XYZ).
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "clipper.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
namespace Slic3r { namespace ClipperLib {
void Minkowski(const Path& poly, const Path& path, Paths& solution, bool isSum, bool isClosed);
void TranslatePath(const Path& input, Path& output, const IntPoint& delta);
} }
using namespace Slic3r::ClipperLib;
static uint64_t g = 0x60642E2A34326F15ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static cInt rc(int64_t s) { return cInt(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static Path rnd(int nmin, int nmax, int64_t r0) {
    Path p;
    int n = nmin + int(xs() % uint64_t(nmax - nmin + 1));
    double cx = double(rc(r0)), cy = double(rc(r0)), r = 1000 + double(xs() % uint64_t(r0));
    for (int k = 0; k < n; ++k) {
        double a = 2. * M_PI * k / n + 0.3 * (double(xs() % 1000) / 1000.), rr = r * ((k % 2 && xs() % 2) ? 0.5 : 1.0);
        p.push_back(IntPoint(cInt(std::lround(cx + rr * std::cos(a))), cInt(std::lround(cy + rr * std::sin(a)))));
    }
    if (xs() % 2) ReversePath(p);
    return p;
}
static void pr(const Paths &ps) { std::printf(" %zu", ps.size()); for (auto &p : ps) { std::printf(" %zu", p.size()); for (auto &q : p) std::printf(" %d %d", int(q.x()), int(q.y())); } }
int main() {
    for (int c = 0; c < 400; ++c) {
        Path pattern = rnd(3, 8, 20000), path = rnd(2, 10, 200000);
        Paths paths;
        int np = 1 + int(xs() % 3);
        for (int i = 0; i < np; ++i) paths.push_back(rnd(2, 8, 200000));
        bool closed = xs() % 2;
        Paths single = {pattern, path};
        std::printf("C %d", int(closed));
        pr(single);
        pr(paths);
        std::printf(" ->");
        Paths s1, s2, s3, s4, s5;
        Minkowski(pattern, path, s1, true, closed);
        Minkowski(pattern, path, s2, false, closed);
        MinkowskiSum(pattern, path, s3, closed);
        MinkowskiSum(pattern, paths, s4, closed);
        MinkowskiDiff(pattern, path, s5);
        Path t;
        TranslatePath(path, t, pattern[0]);
        for (auto *s : {&s1, &s2, &s3, &s4, &s5}) pr(*s);
        pr(Paths{t});
        std::printf("\n");
    }
    return 0;
}
