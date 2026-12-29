// Native vectors for crates/mcut-min/tests/math_native_parity.rs: mcut's math.cpp leaf functions
// from the libmcut.a the engine links (cross_product, compute_polygon_plane_coefficients,
// compute_segment_plane_intersection, coplaner, collinear (both), Parallellnt,
// compute_segment_intersection) on fixed-seed inputs: random and grid points, planar polygons
// (convex fans, random), segments crossing, touching, parallel to and lying in the plane,
// collinear and overlapping 2D segments. Printed per line: a tag, the inputs and the outputs as
// hex bits (characters as integers).
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include (for
// mcut/internal/math.h) and its link line, which links mcut/libmcut.a.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include "mcut/internal/math.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>

static uint64_t g_state = 0x3A7C0DE5EEDULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static double coord(int mode) { return mode == 0 ? urand() * 4 - 2 : mode == 1 ? double(int(lcg() % 9) - 4) : (int(lcg() % 65) - 32) / 8.0; }
static vec3 rv3(int mode) { double x = coord(mode), y = coord(mode), z = coord(mode); return vec3(x, y, z); }
static vec2 rv2(int mode) { double x = coord(mode), y = coord(mode); return vec2(x, y); }
static void p3(const vec3 &v) { std::printf(" %llx %llx %llx", bits(v.x()), bits(v.y()), bits(v.z())); }
static void p2(const vec2 &v) { std::printf(" %llx %llx", bits(v.x()), bits(v.y())); }

int main() {
    for (int t = 0; t < 4000; ++t) {
        int mode = lcg() % 3;
        int what = t % 5;
        if (what == 0) {
            vec3 a = rv3(mode), b = rv3(mode);
            std::printf("cross"); p3(a); p3(b); p3(cross_product(a, b)); std::printf("\n");
        } else if (what == 1) { // polygon plane + segment plane intersection
            int n = 3 + lcg() % 6;
            std::vector<vec3> poly;
            vec3 o = rv3(mode), u = rv3(mode), w = rv3(mode);
            for (int i = 0; i < n; ++i) {
                double a = 6.283185307179586 * i / n, r = 1 + (lcg() % 3) * 0.5;
                if (mode == 0) poly.push_back(o + u * (r * std::cos(a)) + w * (r * std::sin(a)));
                else poly.push_back(rv3(mode));
            }
            vec3 normal; double d;
            int lc = compute_polygon_plane_coefficients(normal, d, poly.data(), n);
            int kind = lcg() % 4;
            vec3 q = rv3(mode), r = rv3(mode);
            if (kind == 1) q = poly[lcg() % n];
            if (kind == 2) { q = poly[0]; r = poly[1 % n]; }
            if (kind == 3) r = q + (poly[1 % n] - poly[0]);
            vec3 p(0.0);
            char c = compute_segment_plane_intersection(p, normal, d, q, r);
            std::printf("plane %d", n); for (auto &v : poly) p3(v); p3(q); p3(r);
            p3(normal); std::printf(" %llx %d %d", bits(d), lc, int(c)); p3(p); std::printf("\n");
        } else if (what == 2) {
            vec3 a = rv3(mode), b = rv3(mode), c = rv3(mode), d = rv3(mode);
            if (lcg() & 1) d = a + (b - a) * urand() + (c - a) * urand();
            std::printf("coplaner"); p3(a); p3(b); p3(c); p3(d); std::printf(" %d\n", int(coplaner(a, b, c, d)));
        } else if (what == 3) {
            vec2 a = rv2(mode), b = rv2(mode), c = rv2(mode);
            if (lcg() & 1) c = a + (b - a) * double(int(lcg() % 5) - 1);
            double pr = 0;
            bool r1 = collinear(a, b, c, pr);
            bool r2 = collinear(a, b, c);
            std::printf("collinear"); p2(a); p2(b); p2(c); std::printf(" %d %llx %d\n", int(r1), bits(pr), int(r2));
        } else { // segment intersection, including parallel and collinear overlapping ones
            vec2 a = rv2(mode), b = rv2(mode), c = rv2(mode), d = rv2(mode);
            int kind = lcg() % 4;
            if (kind == 1) { c = a + (b - a) * 0.5; } // c on ab
            if (kind == 2) { vec2 e = b - a; c = a + e * double(int(lcg() % 5) - 1); d = c + e; } // collinear
            if (kind == 3) { vec2 e = b - a; c = c; d = c + e; } // parallel
            vec2 p(0.0, 0.0); double s = 0, tt = 0;
            char code = compute_segment_intersection(a, b, c, d, p, s, tt);
            std::printf("segint"); p2(a); p2(b); p2(c); p2(d); std::printf(" %d", int(code)); p2(p);
            std::printf(" %llx %llx\n", bits(s), bits(tt));
        }
    }
    // R1050: exact zeros of the t numerator (math.cpp 861-863, one FNMADD in the pin's object
    // code), with signed-zero coordinates: c on the line ab, coordinates from a small set that
    // holds -0.0, so the inner sum and c0*(b1-a1) cancel or vanish with every sign pattern.
    static const double zc[] = {0.0, -0.0, 1.0, -1.0, 0.5, -0.5, 2.0, -2.0};
    for (int t = 0; t < 1200; ++t) {
        double v[8];
        for (int i = 0; i < 8; ++i) v[i] = zc[lcg() % 8];
        vec2 a(v[0], v[1]), b(v[2], v[3]), c(v[4], v[5]), d(v[6], v[7]);
        int kind = lcg() % 3;
        if (kind == 1) c = a + (b - a) * double(int(lcg() % 5) - 2) * 0.5; // c on the line ab
        if (kind == 2) { c = vec2(-0.0, v[5]); if (lcg() & 1) b = vec2(v[2], a.y()); } // c0 = -0, b1 = a1
        vec2 p(0.0, 0.0); double s = 0, tt = 0;
        char code = compute_segment_intersection(a, b, c, d, p, s, tt);
        std::printf("segint"); p2(a); p2(b); p2(c); p2(d); std::printf(" %d", int(code)); p2(p);
        std::printf(" %llx %llx\n", bits(s), bits(tt));
    }
    return 0;
}
