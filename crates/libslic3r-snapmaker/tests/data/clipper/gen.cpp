// Vectors for tests/clipper.rs: Snapmaker Orca's ClipperLib (deps_src/clipper, 6.4.2, cInt = int64_t), both builds
// of it, on deterministic random polygons that share edges, vertices and collinear runs:
//   paths    Clipper::Execute into Paths
//   tree     Clipper::Execute into a PolyTree, with open subject paths now and then
//   z        the same as `tree` with the ClipperLib_Z build and a ZFillFunction that mixes the four Z values
//   offset   ClipperOffset::Execute, every join type, closed polygons and open ends
//   simplify SimplifyPolygons
//
// Build: compile with the include paths, definitions and flags of the engine's libslic3r and link with its library.
// Run: <binary> | gzip -9 > vectors.txt.gz
// Format: one call per line: a tag, the arguments, `->`, the result. A path is its point count, then x y (z); paths are
// their count, then the paths; a tree node is whether it is open, its contour, then its children.
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include "libslic3r/clipper.hpp"
#include "libslic3r/ClipperZUtils.hpp"

namespace ClipperLib = Slic3r::ClipperLib;

static uint64_t g_state = 0x2545F4914F6CDD1DULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static int64_t between(int64_t lo, int64_t hi) { return lo + int64_t(xs() % uint64_t(hi - lo + 1)); }
static double unit() { return double(xs() >> 11) / 9007199254740992.0; }
static void pi(int64_t v) { std::printf(" %" PRId64, v); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }

struct P { int64_t x, y, z; };
typedef std::vector<P> Poly;

static int64_t snap(int64_t v, int64_t g) { return g > 1 ? (v >= 0 ? v / g : -((-v + g - 1) / g)) * g : v; }

static Poly rnd_path(int nmin, int nmax, int64_t m, int64_t grid) {
    int n = int(between(nmin, nmax));
    Poly p;
    uint64_t kind = xs() % 3;
    if (kind == 0) {
        int64_t cx = between(-m, m), cy = between(-m, m);
        double r0 = double(m) * (0.2 + unit());
        for (int k = 0; k < n; ++k) {
            double t = 6.283185307179586 * k / n, r = r0 * (0.3 + 0.7 * unit());
            p.push_back({snap(cx + int64_t(r * std::cos(t)), grid), snap(cy + int64_t(r * std::sin(t)), grid), 0});
        }
    } else if (kind == 1) {
        int64_t x = snap(between(-m, m), grid), y = snap(between(-m, m), grid);
        int64_t w = snap(between(1, m), grid) + grid, h = snap(between(1, m), grid) + grid;
        p = {{x, y, 0}, {x + w, y, 0}, {x + w, y + h, 0}, {x, y + h, 0}};
        if (xs() % 2) std::swap(p[1], p[3]);
    } else
        for (int k = 0; k < n; ++k) p.push_back({snap(between(-m, m), grid), snap(between(-m, m), grid), 0});
    if (p.size() > 2 && xs() % 4 == 0) p.insert(p.begin() + 1, p[1]);
    if (p.size() > 2 && xs() % 4 == 0) p.insert(p.begin() + 2, P{(p[1].x + p[2].x) / 2, (p[1].y + p[2].y) / 2, 0});
    if (p.size() > 2 && xs() % 6 == 0) p.push_back(p[0]);
    for (P &q : p) q.z = between(0, 1000);
    return p;
}
static std::vector<Poly> rnd_paths(int cnt, int nmin, int nmax, int64_t m, int64_t grid) {
    std::vector<Poly> ps;
    for (int n = int(between(1, cnt)); n > 0; --n) {
        ps.push_back(rnd_path(nmin, nmax, m, grid));
        if (xs() % 4 == 0) {
            Poly c = ps.back();
            int64_t dx = snap(between(-m, m), grid) * int64_t(xs() % 2), dy = snap(between(-m, m), grid) * int64_t(xs() % 2);
            for (P &q : c) { q.x += dx; q.y += dy; }
            ps.push_back(c);
        }
    }
    return ps;
}
static void pin(const std::vector<Poly> &ps) {
    pi(int64_t(ps.size()));
    for (const Poly &p : ps) { pi(int64_t(p.size())); for (const P &q : p) { pi(q.x); pi(q.y); pi(q.z); } }
}

static ClipperLib::IntPoint ip(const P &q) { return ClipperLib::IntPoint(q.x, q.y); }
static ClipperLib_Z::IntPoint ipz(const P &q) { return ClipperLib_Z::IntPoint(q.x, q.y, q.z); }
static ClipperLib::Paths xy(const std::vector<Poly> &ps) {
    ClipperLib::Paths out;
    for (const Poly &p : ps) { ClipperLib::Path q; for (const P &r : p) q.push_back(ip(r)); out.push_back(q); }
    return out;
}
static ClipperLib_Z::Paths xyz(const std::vector<Poly> &ps) {
    ClipperLib_Z::Paths out;
    for (const Poly &p : ps) { ClipperLib_Z::Path q; for (const P &r : p) q.push_back(ipz(r)); out.push_back(q); }
    return out;
}
static void ppath(const ClipperLib::Path &p) { pi(int64_t(p.size())); for (const auto &q : p) { pi(q.x()); pi(q.y()); } }
static void ppath(const ClipperLib_Z::Path &p) { pi(int64_t(p.size())); for (const auto &q : p) { pi(q.x()); pi(q.y()); pi(q.z()); } }
template<class PS> static void ppaths(const PS &ps) { pi(int64_t(ps.size())); for (const auto &p : ps) ppath(p); }
template<class N> static void pnode(const N &n) { pi(n.IsOpen()); ppath(n.Contour); pi(n.ChildCount()); for (const auto *c : n.Childs) pnode(*c); }

int main() {
    for (int i = 0; i < 2400; ++i) {
        int64_t m = i % 3 == 0 ? 12 : i % 3 == 1 ? 1000 : 200000000;
        int64_t grid = i % 4 == 0 ? 1 : i % 4 == 1 ? m / 4 : i % 4 == 2 ? m / 12 + 1 : 1;
        int cnt = i % 40 == 7 ? 24 : 4;
        std::vector<Poly> s = rnd_paths(cnt, 3, 10, m, grid), c = rnd_paths(cnt, 3, 10, m, grid);
        std::vector<Poly> o;
        if (xs() % 3 == 0) o = rnd_paths(2, 2, 6, m, grid);
        int ct = int(between(0, 3)), sf = int(between(0, 3)), cf = int(between(0, 3));
        int strict = xs() % 2, keep = xs() % 3 == 0, rev = xs() % 5 == 0;
        const char *tag = i % 2 == 0 ? "tree" : "paths";
        std::printf("%s", tag); pi(ct); pi(sf); pi(cf); pi(strict); pi(keep); pi(rev); pin(s); pin(c); pin(o); std::printf(" ->");
        {
            ClipperLib::Clipper cl;
            cl.StrictlySimple(strict); cl.PreserveCollinear(keep); cl.ReverseSolution(rev);
            cl.AddPaths(xy(s), ClipperLib::ptSubject, true);
            cl.AddPaths(xy(c), ClipperLib::ptClip, true);
            if (i % 2 == 0) {
                for (const ClipperLib::Path &p : xy(o)) cl.AddPath(p, ClipperLib::ptSubject, false);
                ClipperLib::PolyTree t;
                bool ok = cl.Execute(ClipperLib::ClipType(ct), t, ClipperLib::PolyFillType(sf), ClipperLib::PolyFillType(cf));
                pi(ok); pnode(t);
            } else {
                ClipperLib::Paths out;
                bool ok = cl.Execute(ClipperLib::ClipType(ct), out, ClipperLib::PolyFillType(sf), ClipperLib::PolyFillType(cf));
                pi(ok); ppaths(out);
            }
        }
        std::printf("\n");
        if (i % 2 == 0) {
            std::printf("z"); pi(ct); pi(sf); pi(cf); pi(strict); pi(keep); pi(rev); pin(s); pin(c); pin(o); std::printf(" ->");
            ClipperLib_Z::Clipper cl;
            cl.StrictlySimple(strict); cl.PreserveCollinear(keep); cl.ReverseSolution(rev);
            cl.ZFillFunction([](const ClipperLib_Z::IntPoint &a, const ClipperLib_Z::IntPoint &b, const ClipperLib_Z::IntPoint &d,
                                const ClipperLib_Z::IntPoint &e, ClipperLib_Z::IntPoint &pt) {
                pt.z() = 1000 + a.z() + 3 * b.z() + 5 * d.z() + 7 * e.z();
            });
            cl.AddPaths(xyz(s), ClipperLib_Z::ptSubject, true);
            cl.AddPaths(xyz(c), ClipperLib_Z::ptClip, true);
            for (const ClipperLib_Z::Path &p : xyz(o)) cl.AddPath(p, ClipperLib_Z::ptSubject, false);
            ClipperLib_Z::PolyTree t;
            bool ok = cl.Execute(ClipperLib_Z::ClipType(ct), t, ClipperLib_Z::PolyFillType(sf), ClipperLib_Z::PolyFillType(cf));
            pi(ok); pnode(t);
            std::printf("\n");
        }
        if (i % 2 == 1) {
            int jt = int(between(0, 2)), et = i % 8 == 1 ? int(between(1, 4)) : 0;
            double delta = (unit() * 2. - 1.) * double(m) * 0.3, miter = 2. + 2. * unit(), arc = m > 1000 ? 5000. : 0.25, shortest = xs() % 2 ? std::abs(delta) * 0.005 : 0.;
            if (et != 0) delta = std::abs(delta);
            std::printf("offset"); pi(jt); pi(et); pd(delta); pd(miter); pd(arc); pd(shortest); pin(s); std::printf(" ->");
            ClipperLib::ClipperOffset co(miter, arc, shortest);
            co.AddPaths(xy(s), ClipperLib::JoinType(jt), ClipperLib::EndType(et));
            ClipperLib::Paths out;
            co.Execute(out, delta);
            ppaths(out);
            std::printf("\n");
            std::printf("simplify"); pi(sf); pin(s); std::printf(" ->");
            ppaths(ClipperLib::SimplifyPolygons(xy(s), ClipperLib::PolyFillType(sf)));
            std::printf("\n");
        }
    }
    return 0;
}
