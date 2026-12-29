// Native vectors for tests/svg_draw_native_parity.rs: the text SVG writes (SVG.cpp) for every draw and
// draw_outline overload (SVG.hpp 45-75), draw_text, draw_legend, draw_grid, add_comment, open with a bounding
// box (default offset and flip, given offset, flipped or not, arrows on or off) and the static export_expolygons
// overloads. The geometry comes from an xorshift stream of integers that the Rust test regenerates the same way.
// Build against the slicer_cli build tree's flags; run with an output directory as the only argument, output
// (the SVG files' text, prefixed) on stdout.
#include "libslic3r/SVG.hpp"
#include "libslic3r/Surface.hpp"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
using namespace Slic3r;
static uint64_t g = 0x0123456789ABCDEFULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static Point rp() { return Point(rc(50000000), rc(50000000)); }
static Polygon rpoly(bool ccw) {
    Polygon p;
    int n = 3 + int(xs() % 6);
    for (int i = 0; i < n; ++i) p.points.push_back(rp());
    if (ccw != p.is_counter_clockwise()) p.reverse();
    return p;
}
static ExPolygon rex() { ExPolygon e; e.contour = rpoly(true); if (xs() % 2) e.holes.push_back(rpoly(false)); return e; }
static Polyline rpl() { Polyline p; int n = 2 + int(xs() % 5); for (int i = 0; i < n; ++i) p.points.push_back(rp()); return p; }
static double rw() { return (xs() % 3 == 0) ? 0. : double(xs() % 400000); }
static void dump(const std::string &path, int c) {
    std::ifstream in(path);
    std::string line;
    std::printf("C %d\n", c);
    while (std::getline(in, line)) std::printf("S %s\n", line.c_str());
}
int main(int argc, char **argv) {
    std::string dir = argc > 1 ? argv[1] : ".";
    for (int c = 0; c < 60; ++c) {
        std::string path = dir + "/svg_" + std::to_string(c) + ".svg";
        int kind = c % 4;
        if (kind == 3) {
            // the static export_expolygons overloads
            ExPolygons ex = {rex(), rex()};
            BoundingBox bb(Point(-60000000, -60000000), Point(60000000, 60000000));
            double w = rw();
            if (c % 8 == 3) SVG::export_expolygons(path, bb, ex, "red", "green", w);
            else if (c % 8 == 7) SVG::export_expolygons(path, ex, "black", "blue", w);
            dump(path, c);
            continue;
        }
        {
            Point mn = rp(), mx = mn + Point(coord_t(1000000 + xs() % 90000000), coord_t(1000000 + xs() % 90000000));
            coord_t off = coord_t(xs() % 3000000);
            bool flip = xs() % 2;
            // (SVG(filename) without a box leaves flipY and height uninitialized, so to_svg_y reads garbage in the pin:
            // not part of the test)
            SVG svg = (kind == 0) ? SVG(path, BoundingBox(mn, mx)) : SVG(path, BoundingBox(mn, mx), off, flip);
            svg.arrows = (kind == 2);
            Line l(rp(), rp());
            svg.draw(l, "black", rw());
            ThickLine tl(rp(), rp(), double(xs() % 500000), double(xs() % 500000));
            svg.draw(tl, "lime", "black", rw());
            Lines ls = {Line(rp(), rp()), Line(rp(), rp())};
            svg.draw(ls, "red", rw());
            ExPolygon e = rex();
            float op = float(xs() % 5) / 4.f;
            svg.draw(e, "grey", op);
            svg.draw_outline(e, "black", "blue", rw());
            ExPolygons es = {rex(), rex()};
            svg.draw(es, "yellow", op);
            svg.draw_outline(es, "black", "blue", rw());
            Surface s(stInternal, rex());
            svg.draw(s, "cyan", op);
            svg.draw_outline(s, "black", "blue", rw());
            Surfaces ss = {Surface(stTop, rex()), Surface(stBottom, rex())};
            svg.draw(ss, "magenta", op);
            svg.draw_outline(ss, "black", "blue", rw());
            SurfacesPtr sp = {&ss[1], &ss[0]};
            svg.draw(sp, "orange", op);
            svg.draw_outline(sp, "black", "blue", rw());
            Polygon pg = rpoly(true);
            svg.draw(pg, "grey");
            svg.draw_outline(pg, "black", rw());
            Polygons pgs = {rpoly(true), rpoly(false)};
            svg.draw(pgs, "grey");
            svg.draw_outline(pgs, "green", rw());
            Polyline pl = rpl();
            svg.draw(pl, "black", rw());
            Polylines pls = {rpl(), rpl()};
            svg.draw(pls, "blue", rw());
            ThickLines tls = {ThickLine(rp(), rp(), 100000., 200000.), ThickLine(rp(), rp(), 0., 300000.)};
            svg.draw(tls, "lime", "black", rw());
            ThickPolylines tps(2);
            for (auto &tp : tps) {
                tp.points = rpl().points;
                for (size_t i = 0; i + 1 < tp.points.size(); ++i) { tp.width.push_back(double(xs() % 400000)); tp.width.push_back(double(xs() % 400000)); }
            }
            svg.draw(tps, "black", rw());
            svg.draw(tps, "lime", "black", rw());
            Point p = rp();
            svg.draw(p, "black", coord_t(xs() % 2 ? 0 : xs() % 3000000));
            Points ps = {rp(), rp(), rp()};
            svg.draw(ps, "red", coord_t(xs() % 3000000));
            ClipperLib::Path cp;
            for (int i = 0; i < 4; ++i) { Point q = rp(); cp.emplace_back(q.x(), q.y()); }
            double sc = double(1 + xs() % 4) / 2.;
            svg.draw(cp, sc, "grey", rw());
            ClipperLib::Paths cps = {cp, cp};
            svg.draw(cps, sc, "black", rw());
            svg.draw_text(rp(), "text <&>", "red", int(10 + xs() % 20));
            svg.draw_legend(rp(), "legend", "blue");
            if (kind != 0) svg.draw_grid(BoundingBox(mn, mx), "gray", double(10000 + xs() % 100000), double(2000000 + xs() % 8000000));
            svg.add_comment("comment");
            svg.Close();
        }
        dump(path, c);
    }
    return 0;
}
