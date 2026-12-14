// Native vectors for tests/clipper2_scale_native_parity.rs (R1042): the pin's Clipper2 clipper.core.h templates
// ScaleRect (394-415, the four instantiations), ScalePath (512-544, both overloads), ScalePaths (546-578, both
// overloads, with the range check of an integral target) and TransformPath / TransformPaths (580-597), int64_t
// and double both ways, on random paths and scales (some zero: the scale error), compiled with the engine's flags.
// Format: a tag, the arguments, `->`, the result; integers in decimal, doubles as 16 hex digits; a path is its
// point count then x y pairs, paths their count then paths; ScalePath(s) also print the error code. The engine's
// Clipper2 throws on a scale error (DoError): each ScalePath(s) result is K and the result, or T for the throw.
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "clipper2/clipper.h"
using namespace Clipper2Lib;
static uint64_t g = 0x3C6EF372FE94F82BULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static double unit() { return double(xs() >> 11) / 9007199254740992.0; }
static void d(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }
static void i(int64_t v) { std::printf(" %" PRId64, v); }
static double rnd_coord() { double m = std::pow(10., int(xs() % 9)); return (unit() - 0.5) * 2. * m; }
static double rnd_scale() { return (xs() % 13 == 0) ? 0. : std::pow(10., int(xs() % 7) - 3) * (0.5 + unit()) * ((xs() & 1) ? 1 : -1); }
static PathD path_d() { PathD p; size_t n = xs() % 12; for (size_t k = 0; k < n; ++k) p.emplace_back(rnd_coord(), rnd_coord()); return p; }
static Path64 path_64() { Path64 p; size_t n = xs() % 12; for (size_t k = 0; k < n; ++k) p.emplace_back(int64_t(rnd_coord()), int64_t(rnd_coord())); return p; }
static void pd(const PathD &p) { i(int64_t(p.size())); for (auto &q : p) { d(q.x); d(q.y); } }
static void p64(const Path64 &p) { i(int64_t(p.size())); for (auto &q : p) { i(q.x); i(q.y); } }
int main()
{
    for (int c = 0; c < 2000; ++c) {
        RectD rd{rnd_coord(), rnd_coord(), rnd_coord(), rnd_coord()};
        Rect64 r64{int64_t(rnd_coord()), int64_t(rnd_coord()), int64_t(rnd_coord()), int64_t(rnd_coord())};
        double s = rnd_scale();
        std::printf("R"); d(rd.left); d(rd.top); d(rd.right); d(rd.bottom); i(r64.left); i(r64.top); i(r64.right); i(r64.bottom); d(s);
        Rect64 a = ScaleRect<int64_t, double>(rd, s);
        RectD b = ScaleRect<double, int64_t>(r64, s);
        Rect64 e = ScaleRect<int64_t, int64_t>(r64, s);
        RectD f = ScaleRect<double, double>(rd, s);
        std::printf(" ->"); i(a.left); i(a.top); i(a.right); i(a.bottom); d(b.left); d(b.top); d(b.right); d(b.bottom);
        i(e.left); i(e.top); i(e.right); i(e.bottom); d(f.left); d(f.top); d(f.right); d(f.bottom); std::printf("\n");
    }
    for (int c = 0; c < 1500; ++c) {
        PathD p = path_d();
        Path64 q = path_64();
        double sx = rnd_scale(), sy = (c % 2) ? sx : rnd_scale();
        int e1 = 0, e2 = 0;
        Path64 t = TransformPath<int64_t, double>(p);
        PathD u = TransformPath<double, int64_t>(q);
        std::printf("P"); pd(p); p64(q); d(sx); d(sy); std::printf(" ->");
        try { Path64 a = ScalePath<int64_t, double>(p, sx, sy, e1); std::printf(" K"); p64(a); i(e1); } catch (...) { std::printf(" T"); }
        try { PathD b = ScalePath<double, int64_t>(q, sx, e2); std::printf(" K"); pd(b); i(e2); } catch (...) { std::printf(" T"); }
        p64(t); pd(u); std::printf("\n");
    }
    for (int c = 0; c < 500; ++c) {
        PathsD ps; Paths64 qs;
        size_t n = xs() % 5;
        for (size_t k = 0; k < n; ++k) { ps.push_back(path_d()); qs.push_back(path_64()); }
        double sx = rnd_scale(), sy = (c % 2) ? sx : rnd_scale();
        if (c % 7 == 0) sx = 1e18; // the range error of an integral target
        int e1 = 0, e2 = 0;
        Paths64 t = TransformPaths<int64_t, double>(ps);
        std::printf("Q"); i(int64_t(ps.size())); for (auto &p : ps) pd(p); i(int64_t(qs.size())); for (auto &q : qs) p64(q); d(sx); d(sy);
        std::printf(" ->");
        try { Paths64 a = ScalePaths<int64_t, double>(ps, sx, sy, e1); std::printf(" K"); i(int64_t(a.size())); for (auto &p : a) p64(p); i(e1); } catch (...) { std::printf(" T"); }
        try { PathsD b = ScalePaths<double, int64_t>(qs, sx, e2); std::printf(" K"); i(int64_t(b.size())); for (auto &p : b) pd(p); i(e2); } catch (...) { std::printf(" T"); }
        i(int64_t(t.size())); for (auto &p : t) p64(p); std::printf("\n");
    }
    return 0;
}
