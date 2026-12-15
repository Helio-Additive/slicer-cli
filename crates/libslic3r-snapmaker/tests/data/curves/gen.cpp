// Vectors for tests/curves.rs: Snapmaker Orca's curve fit (Geometry/Curves.hpp `fit_cubic_bspline` and
// `PiecewiseFittedCurve::get_fitted_value`) and the float reductions of three values, built with the Eigen 3.3.7 of
// deps_src/eigen, on deterministic random seam strings.
//
// Build: compile with the include paths, definitions and flags of the engine's libslic3r and link with its library.
// Run: <binary> | gzip -9 > vectors.txt.gz
// Format: one call per line, floats as their bits in hexadecimal.
//   F <segments> <points> {<x> <y> <z> <weight>}... -> <parameters> {<coefficient x> <coefficient y>}... {<value x> <value y>}...
//   V <a> <b> -> <a.dot(b)> <a.squaredNorm()> <a.norm()> <a.normalized()>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"
#include "libslic3r/Geometry/Curves.hpp"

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

int main() {
    for (int round = 0; round < 260; ++round) {
        const size_t n = 2 + size_t(xs() % (round % 4 == 0 ? 12 : round % 4 == 1 ? 40 : 160));
        std::vector<Vec2f> observations;
        std::vector<float> points, weights;
        float x = float(unit() * 200 - 100), y = float(unit() * 200 - 100), z = float(0.2 + unit());
        const double step = unit() * 0.6, lean = unit() * 0.3 - 0.15;
        for (size_t i = 0; i < n; ++i) {
            observations.emplace_back(x, y);
            points.push_back(z);
            weights.push_back(float(0.1 + unit() * (xs() % 5 == 0 ? 4 : 1)));
            x += float(lean + (unit() - 0.5) * step);
            y += float(lean + (unit() - 0.5) * step);
            z += xs() % 6 == 0 ? 0.4f : 0.2f;
        }
        const size_t segments = std::max<size_t>(1, size_t(double(n) * (0.05 + unit() * 0.45)));
        auto curve = Geometry::fit_cubic_bspline(observations, points, weights, segments);
        std::printf("F %zu %zu", segments, n);
        for (size_t i = 0; i < n; ++i) { pf(observations[i].x()); pf(observations[i].y()); pf(points[i]); pf(weights[i]); }
        std::printf(" -> %d", int(curve.coefficients.cols()));
        for (int c = 0; c < curve.coefficients.cols(); ++c) { pf(curve.coefficients(0, c)); pf(curve.coefficients(1, c)); }
        for (size_t i = 0; i < n; ++i) { Vec2f v = curve.get_fitted_value(points[i]); pf(v.x()); pf(v.y()); }
        std::printf("\n");
    }
    for (int round = 0; round < 400; ++round) {
        auto r = [] { return float((unit() - 0.5) * std::pow(10., double(xs() % 5) - 2)); };
        Vec3f a(r(), r(), r()), b(r(), r(), r());
        std::printf("V");
        for (int i = 0; i < 3; ++i) pf(a[i]);
        for (int i = 0; i < 3; ++i) pf(b[i]);
        std::printf(" ->");
        pf(a.dot(b)); pf(a.squaredNorm()); pf(a.norm());
        Vec3f u = a.normalized();
        for (int i = 0; i < 3; ++i) pf(u[i]);
        std::printf("\n");
    }
}
