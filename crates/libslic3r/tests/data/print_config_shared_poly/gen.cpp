// The pin's PrintConfig.cpp 11450-11476 get_shared_poly (with to_points): the intersection of the extruders' printable
// areas, over fixed lists of areas (one, two overlapping as an H2D's, two apart, three, rotated quads, fractional mm,
// none). Each result's points as scaled integers.
#include <cstdio>
#include <vector>
#include "libslic3r/PrintConfig.hpp"
using namespace Slic3r;

int main() {
    auto quad = [](double x0, double y0, double x1, double y1) {
        return Pointfs{Vec2d(x0, y0), Vec2d(x1, y0), Vec2d(x1, y1), Vec2d(x0, y1)};
    };
    std::vector<std::vector<Pointfs>> cases = {
        {},
        {quad(0, 0, 256, 256)},
        {quad(0, 0, 325, 320), quad(25, 0, 350, 320)},
        {quad(0, 0, 100, 100), quad(150, 0, 250, 100)},
        {quad(0, 0, 200, 200), quad(50, 10, 250, 190), quad(20, 30, 180, 260)},
        {Pointfs{Vec2d(10, 0), Vec2d(20, 10), Vec2d(10, 20), Vec2d(0, 10)}, quad(5, 5, 15, 15)},
        {quad(0.123456, 0.987654, 100.5, 200.25), quad(-0.5, 1.5, 99.999999, 199.9999)},
        {quad(0, 0, 10, 10), quad(10, 0, 20, 10)},
    };
    for (size_t i = 0; i < cases.size(); ++i) {
        Polygon p = get_shared_poly(cases[i]);
        printf("case %zu %zu", i, p.points.size());
        for (const Point &q : p.points) printf(" %lld %lld", (long long)q.x(), (long long)q.y());
        printf("\n");
    }
    return 0;
}
