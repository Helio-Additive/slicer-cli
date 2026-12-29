// Native vectors for tests/fill_gyroid_native_parity.rs: the pin's static helpers of
// Fill/FillGyroid.cpp (make_one_period 65-103, make_wave 32-63, make_gyroid_waves 105-146),
// compiled with slicer_cli's flags, on deterministic parameters in the ranges
// FillGyroid::_fill_surface_single (FillGyroid.cpp:150-175) hands them.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz (optional arguments: the number of o/w pairs and of g
// cases, 400 and 150 by default)
// Format, one case per line, doubles as 16 hex digits:
//   o <width> <scaleFactor> <z_cos> <z_sin> <vertical> <flip> <tolerance> -> <n> <x y>*n
//       make_one_period's points
//   w <width> <height> <offset> <scaleFactor> <z_cos> <z_sin> <vertical> <flip> (one period of the
//       preceding 'o' line) -> <n> <X Y>*n                  make_wave's polyline, decimal integers
//   g <gridZ> <density_adjusted> <line_spacing> <width> <height> -> <k> (<n> <X Y>*n)*k
//       make_gyroid_waves' polylines
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "libslic3r/Fill/FillGyroid.cpp"

using namespace Slic3r;

static uint64_t g_state = 0xD1B54A32D192ED03ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static double unit() { return double(xs() >> 11) / 9007199254740992.0; }
static double range(double lo, double hi) { return lo + (hi - lo) * unit(); }
static void pd(double v) { uint64_t u; std::memcpy(&u, &v, 8); std::printf(" %016" PRIx64, u); }

static void print_points(const std::vector<Vec2d> &pts) {
    std::printf(" %zu", pts.size());
    for (const Vec2d &p : pts) { pd(p.x()); pd(p.y()); }
}
static void print_polyline(const Polyline &pl) {
    std::printf(" %zu", pl.points.size());
    for (const Point &p : pl.points) std::printf(" %" PRId64 " %" PRId64, int64_t(p.x()), int64_t(p.y()));
}

int main(int argc, char **argv) {
    int n_period = argc > 2 ? std::atoi(argv[1]) : 400;
    int n_waves = argc > 2 ? std::atoi(argv[2]) : 150;
    for (int i = 0; i < n_period; ++i) {
        // _fill_surface_single: gridZ = scale_(z), z the layer's print_z in mm.
        double z = range(0.1, 120.);
        double density_adjusted = std::max(0., range(0.02, 1.) * FillGyroid::DensityAdjust);
        double line_spacing = range(0.3, 0.8);
        const double scaleFactor = scale_(line_spacing) / density_adjusted;
        const double tolerance = std::min(line_spacing / 2, FillGyroid::PatternTolerance) / unscale<double>(scaleFactor);
        double zz = scale_(z) / scaleFactor;
        double z_sin = sin(zz), z_cos = cos(zz);
        bool vertical = std::abs(z_sin) <= std::abs(z_cos);
        bool flip = xs() & 1;
        double width = (xs() % 4 == 0) ? range(0.5, 2 * M_PI) : std::ceil(range(2., 80.)) + 1.;
        std::vector<Vec2d> one = make_one_period(width, scaleFactor, z_cos, z_sin, vertical, flip, tolerance);
        std::printf("o"); pd(width); pd(scaleFactor); pd(z_cos); pd(z_sin);
        std::printf(" %d %d", int(vertical), int(flip)); pd(tolerance);
        std::printf(" ->"); print_points(one); std::printf("\n");
        double height = std::ceil(range(2., 80.)) + 1.;
        double offset = range(-M_PI, height);
        Polyline wave = make_wave(one, width, height, offset, scaleFactor, z_cos, z_sin, vertical, flip);
        std::printf("w"); pd(width); pd(height); pd(offset); pd(scaleFactor); pd(z_cos); pd(z_sin);
        std::printf(" %d %d ->", int(vertical), int(flip)); print_polyline(wave); std::printf("\n");
    }
    for (int i = 0; i < n_waves; ++i) {
        double z = range(0.1, 120.);
        double gridZ = scale_(z);
        double density_adjusted = std::max(0., range(0.05, 1.) * FillGyroid::DensityAdjust);
        double line_spacing = range(0.3, 0.8);
        double width = std::ceil(range(2., 40.)) + 1.;
        double height = std::ceil(range(2., 40.)) + 1.;
        Polylines waves = make_gyroid_waves(gridZ, density_adjusted, line_spacing, width, height);
        std::printf("g"); pd(gridZ); pd(density_adjusted); pd(line_spacing); pd(width); pd(height);
        std::printf(" -> %zu", waves.size());
        for (const Polyline &pl : waves) print_polyline(pl);
        std::printf("\n");
    }
    return 0;
}
