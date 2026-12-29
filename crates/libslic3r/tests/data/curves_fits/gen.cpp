// Native vectors for tests/curves_fits_native_parity.rs: Geometry/Curves.hpp's fit_polynomial (orders 1 to 3),
// fit_linear_spline and fit_catmul_rom_spline (fit_curve with LinearKernel / CubicCatmulRomKernel, endpoints level
// of freedom 0 and 1) on 2D float observations, and PolynomialCurve::get_fitted_value /
// PiecewiseFittedCurve::get_fitted_value at observation points; the coefficients and values as float bits.
// Build against the slicer_cli build tree's flags; run with no arguments, output on stdout.
#include "libslic3r/Geometry/Curves.hpp"
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace Slic3r;
using namespace Slic3r::Geometry;
static uint64_t g = 0xCAFEBABE12345678ULL;
static uint64_t xs() { g ^= g << 13; g ^= g >> 7; g ^= g << 17; return g; }
static float rf() { return float(double(int64_t(xs() >> 11)) / double(1ull << 53)); }
static uint32_t fb(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static void pm(const Eigen::MatrixXf &m) { std::printf(" %d %d", int(m.rows()), int(m.cols())); for (int r = 0; r < m.rows(); ++r) for (int c = 0; c < m.cols(); ++c) std::printf(" %08" PRIx32, fb(m(r, c))); }
int main() {
    for (int c = 0; c < 400; ++c) {
        int n = 8 + int(xs() % 30);
        std::vector<Vec2f> obs; std::vector<float> pts, w;
        float t = 0.f;
        for (int i = 0; i < n; ++i) {
            t += 0.1f + rf();
            pts.push_back(t);
            obs.emplace_back(std::sin(t) * 10.f + rf(), t * 0.5f + rf());
            w.push_back(0.5f + rf());
        }
        size_t order = 1 + xs() % 3, segs = 2 + xs() % 5, eflf = xs() % 2;
        std::printf("I %d %zu %zu %zu", n, order, segs, eflf);
        for (int i = 0; i < n; ++i) std::printf(" %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32, fb(obs[i].x()), fb(obs[i].y()), fb(pts[i]), fb(w[i]));
        std::printf(" ->");
        auto poly = fit_polynomial(obs, pts, w, order);
        pm(poly.coefficients);
        auto lin = fit_linear_spline(obs, pts, w, segs, eflf);
        pm(lin.coefficients); std::printf(" %08" PRIx32 " %08" PRIx32, fb(lin.start), fb(lin.segment_size));
        auto cr = fit_catmul_rom_spline(obs, pts, w, segs, eflf);
        pm(cr.coefficients); std::printf(" %08" PRIx32 " %08" PRIx32, fb(cr.start), fb(cr.segment_size));
        for (int k = 0; k < 5; ++k) {
            float q = pts[xs() % pts.size()] + (rf() - 0.5f) * 0.2f;
            Vec2f a = poly.get_fitted_value(q), b = lin.get_fitted_value(q), d = cr.get_fitted_value(q);
            std::printf(" %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32 " %08" PRIx32, fb(q), fb(a.x()), fb(a.y()), fb(b.x()), fb(b.y()), fb(d.x()), fb(d.y()));
        }
        std::printf("\n");
    }
    return 0;
}
