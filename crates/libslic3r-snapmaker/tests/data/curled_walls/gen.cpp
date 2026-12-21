// Vectors for tests/curled_walls.rs: how far a wall curls up (Support/SupportSpotsGenerator.cpp
// `estimate_curled_up_height`) and the line distancer over lines in single precision (AABBTreeLines.hpp `LinesDistancer`
// as SupportSpotsGenerator.cpp uses it), on deterministic random values.
//
// Build: compile with the include paths, definitions and flags of the engine's libslic3r and link with its library.
// Run: <binary> | grep -v '^\[' | gzip -9 > vectors.txt.gz
// Format: one call per line, floats as their bits in hexadecimal.
//   H <distance> <curvature> <layer height> <flow width> <previous height> -> <height>
//   L {<a> <b>}...                 the lines of the next calls
//   D <point> -> <distance> <line>
//   I <a> <b> -> {<point>}...      the intersections of the line a b, sorted from a on
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"
#include "libslic3r/AABBTreeLines.hpp"
#include "libslic3r/Support/SupportSpotsGenerator.hpp"

namespace Slic3r {
struct FloatLine {
    FloatLine() = default;
    FloatLine(const Vec2f &a, const Vec2f &b) : a(a), b(b) {}
    Vec2f a = Vec2f::Zero(), b = Vec2f::Zero();
    static const constexpr int Dim = 2;
    using Scalar = Vec2f::Scalar;
};
auto get_a(FloatLine &&l) { return l.a; }
auto get_b(FloatLine &&l) { return l.b; }
namespace SupportSpotsGenerator {
float estimate_curled_up_height(float distance, float curvature, float layer_height, float flow_width, float prev_line_curled_height, Params params);
}
} // namespace Slic3r
using namespace Slic3r;

static uint64_t g_state = 0x9E3779B97F4A7C15ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static double unit() { return double(xs() >> 11) / 9007199254740992.0; }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08" PRIx32, u); }
static void pv(const Vec2f &v) { pf(v.x()); pf(v.y()); }

int main() {
    const SupportSpotsGenerator::Params params({"PLA"}, 1000.f, 0, BrimType::btNoBrim, 0.f);
    for (int i = 0; i < 1000; ++i) {
        const float width = float(0.2 + unit() * 0.8), height = float(0.05 + unit() * 0.5);
        const float distance = float((unit() * 4 - 1) * width), previous = i % 3 ? float(unit() * 1.5) : 0.f;
        const float curvature = i % 4 ? float(unit() * 3 - 0.5) : float(unit() * 0.02);
        std::printf("H"); pf(distance); pf(curvature); pf(height); pf(width); pf(previous);
        std::printf(" ->"); pf(SupportSpotsGenerator::estimate_curled_up_height(distance, curvature, height, width, previous, params)); std::printf("\n");
    }
    for (int round = 0; round < 40; ++round) {
        // a chain of short lines, as a wall is, and some apart from it
        const size_t count = 1 + size_t(xs() % (round % 2 ? 12 : 90));
        std::vector<FloatLine> lines;
        Vec2f at(float(unit() * 40 - 20), float(unit() * 40 - 20));
        for (size_t i = 0; i < count; ++i) {
            const Vec2f next = at + Vec2f(float(unit() * 6 - 3), float(unit() * 6 - 3));
            lines.emplace_back(at, next);
            at = xs() % 9 ? next : Vec2f(float(unit() * 40 - 20), float(unit() * 40 - 20));
        }
        std::printf("L"); for (const FloatLine &l : lines) { pv(l.a); pv(l.b); } std::printf("\n");
        const AABBTreeLines::LinesDistancer<FloatLine> distancer(lines);
        for (int i = 0; i < 25; ++i) {
            const Vec2f p(float(unit() * 50 - 25), float(unit() * 50 - 25));
            auto [distance, line, nearest] = distancer.distance_from_lines_extra<false>(p);
            std::printf("D"); pv(p); std::printf(" ->"); pf(distance); std::printf(" %zu\n", line);
        }
        for (int i = 0; i < 15; ++i) {
            const FloatLine line(Vec2f(float(unit() * 50 - 25), float(unit() * 50 - 25)), Vec2f(float(unit() * 50 - 25), float(unit() * 50 - 25)));
            std::printf("I"); pv(line.a); pv(line.b); std::printf(" ->");
            for (const auto &hit : distancer.intersections_with_line<true>(line)) pv(hit.first);
            std::printf("\n");
        }
    }
    return 0;
}
