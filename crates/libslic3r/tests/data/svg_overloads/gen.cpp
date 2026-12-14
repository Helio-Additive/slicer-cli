// Native vectors for tests/svg_overloads_native_parity.rs (R1044): the text the pin's SVG writes (SVG.cpp) through
// the overloads the R1035 test does not reach: open (SVG.cpp 10-25 and 27-49, SVG.hpp 38-41: const char* and
// std::string, with and without a bounding box) on a default-constructed SVG, then add_comment / draw and Close; the
// static export_expolygons with a std::string path (SVG.hpp 97-102) and with ExPolygonAttributes (SVG.cpp 485-...,
// SVG.hpp 172-173), the attribute variants mixed (legends, outlines, points). Geometry from the same xorshift stream
// the Rust test regenerates. Run with an output directory as the only argument; the files' text on stdout.
#include "libslic3r/SVG.hpp"
#include <cstdio>
#include <fstream>
#include <string>
using namespace Slic3r;
static uint64_t g = 0x89ABCDEF01234567ULL;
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
static double rw() { return (xs() % 3 == 0) ? 0. : double(xs() % 400000); }
static void dump(const std::string &path, int c) {
    std::ifstream in(path);
    std::string line;
    std::printf("C %d\n", c);
    while (std::getline(in, line)) std::printf("S %s\n", line.c_str());
}
int main(int argc, char **argv) {
    std::string dir = argc > 1 ? argv[1] : ".";
    static const char *colors[] = { "red", "green", "blue", "gray", "black", "" };
    for (int c = 0; c < 72; ++c) {
        std::string path = dir + "/svgo_" + std::to_string(c) + ".svg";
        int kind = c % 6;
        if (kind <= 3) {
            SVG svg;
            svg.arrows = false;
            if (kind == 0) svg.open(path.c_str());
            else if (kind == 1) svg.open(path);
            else {
                Point mn = rp(), mx = mn + Point(coord_t(1000000 + xs() % 90000000), coord_t(1000000 + xs() % 90000000));
                coord_t off = coord_t(xs() % 3000000);
                bool flip = xs() % 2;
                if (kind == 2) svg.open(path.c_str(), BoundingBox(mn, mx), off, flip);
                else svg.open(path, BoundingBox(mn, mx), off, flip);
                ExPolygon e = rex();
                svg.draw(e, "grey", 0.5f);
                svg.draw_outline(e, "black", "blue", rw());
            }
            svg.add_comment("case " + std::to_string(c));
            svg.Close();
        } else if (kind == 4) {
            ExPolygons ex = {rex(), rex()};
            BoundingBox bb(Point(-60000000, -60000000), Point(60000000, 60000000));
            double w = rw();
            if (c % 12 == 4) SVG::export_expolygons(path, bb, ex, "red", "green", w);
            else SVG::export_expolygons(path, ex, "black", "blue", w);
        } else {
            std::vector<std::pair<ExPolygons, SVG::ExPolygonAttributes>> v;
            int n = 1 + int(xs() % 4);
            for (int k = 0; k < n; ++k) {
                ExPolygons ex = {rex()};
                if (xs() % 2) ex.push_back(rex());
                int a = int(xs() % 4);
                SVG::ExPolygonAttributes at;
                if (a == 0) at = SVG::ExPolygonAttributes();
                else if (a == 1) at = SVG::ExPolygonAttributes(colors[xs() % 5]);
                else if (a == 2) at = SVG::ExPolygonAttributes(colors[xs() % 6], colors[xs() % 6], colors[xs() % 6], coord_t(xs() % 200000), float(xs() % 5) / 4.f, colors[xs() % 5], coord_t(xs() % 3 == 0 ? 0 : xs() % 500000));
                else at = SVG::ExPolygonAttributes(std::string("legend ") + std::to_string(k), colors[xs() % 5], colors[xs() % 6], colors[xs() % 6], coord_t(xs() % 200000), float(xs() % 5) / 4.f, colors[xs() % 5], coord_t(xs() % 2 == 0 ? 0 : xs() % 500000));
                v.emplace_back(ex, at);
            }
            if (c % 12 == 5) SVG::export_expolygons(path.c_str(), v);
            else SVG::export_expolygons(path, v);
        }
        dump(path, c);
    }
    return 0;
}
