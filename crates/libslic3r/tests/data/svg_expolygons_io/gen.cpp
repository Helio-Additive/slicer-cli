// Native vectors for tests/svg_expolygons_io_native_parity.rs: SVG.cpp's dumpExPolygonToJson, dumpExPolygonsToJson,
// loadExPolygonsFromJson, dumpExPolygonsToTxt and loadExPolygonsFromTxt (617-760): the text each dump writes and
// what each load reads back, over sets of 0 to 3 ExPolygons with 0 to 2 holes.
// Build against the slicer_cli build tree's flags; run with an output directory as the only argument, output on stdout.
#include "libslic3r/SVG.hpp"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
using namespace Slic3r;
static uint64_t g = 0x5DEECE66DULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static coord_t rc(int64_t s) { return coord_t(int64_t(xs() % uint64_t(2 * s + 1)) - s); }
static Polygon rpoly() { Polygon p; int n = 3 + int(xs() % 4); for (int i = 0; i < n; ++i) p.points.emplace_back(rc(100000000), rc(100000000)); return p; }
static void dump_file(const char *tag, const std::string &path) {
    std::ifstream in(path);
    std::stringstream ss;
    ss << in.rdbuf();
    std::string all = ss.str();
    std::istringstream ls(all);
    std::string line;
    while (std::getline(ls, line)) std::printf("%s %s\n", tag, line.c_str());
    // whether the file ends with a newline
    std::printf("%sE %d\n", tag, int(! all.empty() && all.back() == '\n'));
}
static void pex(const char *tag, const ExPolygons &es) {
    std::printf("%s %zu", tag, es.size());
    for (auto &e : es) {
        std::printf(" %zu", e.contour.points.size()); for (auto &p : e.contour.points) std::printf(" %d %d", int(p.x()), int(p.y()));
        std::printf(" %zu", e.holes.size());
        for (auto &h : e.holes) { std::printf(" %zu", h.points.size()); for (auto &p : h.points) std::printf(" %d %d", int(p.x()), int(p.y())); }
    }
    std::printf("\n");
}
int main(int argc, char **argv) {
    std::string dir = argc > 1 ? argv[1] : ".";
    for (int c = 0; c < 200; ++c) {
        ExPolygons es(xs() % 4);
        for (auto &e : es) { e.contour = rpoly(); int nh = int(xs() % 3); for (int i = 0; i < nh; ++i) e.holes.push_back(rpoly()); }
        std::printf("C %d\n", c);
        pex("I", es);
        std::string j1 = dir + "/one.json", j2 = dir + "/all.json", t = dir + "/all.txt";
        if (! es.empty()) { dumpExPolygonToJson(es[0], j1); dump_file("J1", j1); }
        dumpExPolygonsToJson(es, j2);
        dump_file("J2", j2);
        dumpExPolygonsToTxt(es, t);
        dump_file("T", t);
        pex("LJ", loadExPolygonsFromJson(j2));
        pex("LT", loadExPolygonsFromTxt(t));
    }
    return 0;
}
