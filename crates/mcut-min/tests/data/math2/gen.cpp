// Native vectors for crates/mcut-min/tests/math2_native_parity.rs: the rest of mcut's math.cpp from
// the libmcut.a the engine links (calculate_projection_matrix, both project_to_2d,
// determine_three_noncollinear_vertices, compute_segment_plane_intersection_type,
// compute_segment_line_plane_intersection_type, compute_line_plane_intersection, both
// compute_point_in_polygon_test) on fixed-seed polygons: triangles, convex and star-shaped polygons
// in random planes and in axis planes (normals with tied largest components), polygons with
// collinear runs, integer grids; segments and lines through, beside, parallel to and in the plane;
// query points at vertices, on edges, inside and outside. Polygons for which the library would read
// an empty vector (no non-collinear triplet (0, 1, k)) are skipped. Printed as hex bits.
//
// Build with build.sh's compile line plus -I references/BambuStudio/src/mcut/include and its link
// line, which links mcut/libmcut.a. Run: <binary> | gzip -9n > vectors.txt.gz
#include "mcut/internal/math.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

// math.cpp's definitions as libmcut.a exports them (math.h declares several with other parameter
// lists or not at all)
matrix_t<double> calculate_projection_matrix(const vec3 &polygon_normal, const int polygon_normal_largest_component);
void project_to_2d(std::vector<vec2> &out, const std::vector<vec3> &polygon_vertices, const vec3 &polygon_normal);
void project_to_2d(std::vector<vec2> &out, const std::vector<vec3> &polygon_vertices, const vec3 &polygon_normal, const int polygon_normal_largest_component);
bool determine_three_noncollinear_vertices(int &i, int &j, int &k, const std::vector<vec3> &polygon_vertices, const vec3 &polygon_normal, const int polygon_normal_largest_component);
char compute_segment_plane_intersection_type(const vec3 &q, const vec3 &r, const std::vector<vec3> &polygon_vertices, const vec3 &polygon_normal, const int polygon_normal_largest_component);
char compute_segment_line_plane_intersection_type(const vec3 &q, const vec3 &r, const std::vector<vec3> &polygon_vertices, const int polygon_normal_max_comp, const vec3 &polygon_plane_normal);
char compute_line_plane_intersection(vec3 &p, const vec3 &q, const vec3 &r, const std::vector<vec3> &polygon_vertices, const int polygon_normal_max_comp, const vec3 &polygon_plane_normal, const double &polygon_plane_d_coeff);
char compute_point_in_polygon_test(const vec2 &q, const std::vector<vec2> &polygon_vertices);
char compute_point_in_polygon_test(const vec3 &p, const std::vector<vec3> &polygon_vertices, const vec3 &polygon_normal, const int polygon_normal_largest_component);

static uint64_t g_state = 0x4D41544832ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }
static void p3(const vec3 &v) { std::printf(" %llx %llx %llx", bits(v.x()), bits(v.y()), bits(v.z())); }
static void p2(const vec2 &v) { std::printf(" %llx %llx", bits(v.x()), bits(v.y())); }

// a polygon in the plane through o spanned by u, v
static std::vector<vec3> make_polygon(int kind) {
    int mode = lcg() % 4;
    vec3 o, u, v;
    if (mode == 0) { // random plane
        o = vec3(urand() * 4 - 2, urand() * 4 - 2, urand() * 4 - 2);
        u = vec3(urand() * 2 - 1, urand() * 2 - 1, urand() * 2 - 1);
        v = vec3(urand() * 2 - 1, urand() * 2 - 1, urand() * 2 - 1);
    } else if (mode == 1) { // axis plane
        int ax = lcg() % 3;
        o = vec3(double(int(lcg() % 5)) - 2, double(int(lcg() % 5)) - 2, double(int(lcg() % 5)) - 2);
        vec3 e0(0.0), e1(0.0);
        e0[(ax + 1) % 3] = 1.0;
        e1[(ax + 2) % 3] = (lcg() % 2) ? 1.0 : -1.0;
        u = e0;
        v = e1;
    } else if (mode == 2) { // diagonal plane: normal with tied components
        o = vec3(0.0, 0.0, 0.0);
        u = vec3(1.0, -1.0, 0.0);
        v = vec3((lcg() % 2) ? 1.0 : 0.0, 1.0, -1.0);
    } else { // integer plane
        o = vec3(double(int(lcg() % 7)) - 3, double(int(lcg() % 7)) - 3, double(int(lcg() % 7)) - 3);
        u = vec3(double(int(lcg() % 5)) - 2, double(int(lcg() % 5)) - 2, double(int(lcg() % 3)));
        v = vec3(double(int(lcg() % 3)), double(int(lcg() % 5)) - 2, double(int(lcg() % 5)) - 2);
    }
    std::vector<vec2> pts;
    if (kind == 0) { // triangle
        pts = { vec2(0, 0), vec2(1 + urand(), urand() * 0.3), vec2(urand(), 1 + urand()) };
    } else if (kind == 1) { // convex
        int n = 4 + lcg() % 6;
        for (int i = 0; i < n; ++i) {
            double a = 6.283185307179586 * i / n;
            pts.push_back(vec2(std::round(4 * std::cos(a)) / 2, std::round(4 * std::sin(a)) / 2));
        }
    } else if (kind == 2) { // star
        int n = 3 + lcg() % 5;
        for (int i = 0; i < 2 * n; ++i) {
            double a = 3.141592653589793 * i / n, r = (i % 2) ? 0.4 : 1.0;
            pts.push_back(vec2(r * std::cos(a), r * std::sin(a)));
        }
    } else { // square with collinear runs
        int m = 1 + lcg() % 3;
        for (int i = 0; i <= m; ++i) pts.push_back(vec2(double(i), 0));
        for (int i = 1; i <= m; ++i) pts.push_back(vec2(double(m), double(i)));
        for (int i = m - 1; i >= 0; --i) pts.push_back(vec2(double(i), double(m)));
        for (int i = m - 1; i >= 1; --i) pts.push_back(vec2(0, double(i)));
    }
    if (lcg() % 3 == 0) std::reverse(pts.begin(), pts.end());
    std::vector<vec3> out;
    for (auto &p : pts) out.push_back(o + u * p.x() + v * p.y());
    return out;
}

int main() {
    int t = 0, skipped = 0;
    while (t < 1500) {
        std::vector<vec3> poly = make_polygon(lcg() % 4);
        vec3 normal;
        double d;
        int lc = compute_polygon_plane_coefficients(normal, d, poly.data(), (int) poly.size());
        if (sign(normal[lc]) == ON_ORIENTED_BOUNDARY) { ++skipped; continue; }
        // the library would read an empty vector without a non-collinear (0, 1, k)
        std::vector<vec2> x;
        project_to_2d(x, poly, normal, lc);
        bool ok = false;
        for (size_t k = 2; k < x.size(); ++k) ok = ok || !collinear(x[0], x[1], x[k]);
        if (!ok) { ++skipped; continue; }
        ++t;
        std::printf("P %zu", poly.size());
        for (auto &p : poly) p3(p);
        p3(normal);
        std::printf(" %llx %d\n", bits(d), lc);
        matrix_t<double> P = calculate_projection_matrix(normal, lc);
        std::printf("PM");
        for (int r = 0; r < 2; ++r)
            for (int c = 0; c < 3; ++c) std::printf(" %llx", bits(P(r, c)));
        std::printf("\n");
        std::printf("PX");
        for (auto &q : x) p2(q);
        std::printf("\n");
        std::vector<vec2> y;
        project_to_2d(y, poly, normal);
        std::printf("PY");
        for (auto &q : y) p2(q);
        std::printf("\n");
        int i = -1, j = -1, k = -1;
        bool b = determine_three_noncollinear_vertices(i, j, k, poly, normal, lc);
        std::printf("D %d %d %d %d\n", (int) b, i, j, k);
        // segments / lines
        for (int s = 0; s < 6; ++s) {
            vec3 q, r;
            int sm = lcg() % 5;
            vec3 c = poly[lcg() % poly.size()];
            if (sm == 0) { q = c + normal * (urand() + 0.1); r = c - normal * (urand() + 0.1); }
            else if (sm == 1) { q = c + normal * 0.5; r = q + (poly[1] - poly[0]); } // parallel above
            else if (sm == 2) { q = poly[0]; r = poly[(lcg() % (poly.size() - 1)) + 1]; } // in plane
            else if (sm == 3) { q = c; r = c + normal * (urand() + 0.5); } // q on plane
            else { q = vec3(urand() * 4 - 2, urand() * 4 - 2, urand() * 4 - 2); r = vec3(urand() * 4 - 2, urand() * 4 - 2, urand() * 4 - 2); }
            char a1 = compute_segment_plane_intersection_type(q, r, poly, normal, lc);
            char a2 = compute_segment_line_plane_intersection_type(q, r, poly, lc, normal);
            vec3 p(7.0, 7.0, 7.0);
            char a3 = compute_line_plane_intersection(p, q, r, poly, lc, normal, d);
            std::printf("S");
            p3(q);
            p3(r);
            std::printf(" %d %d %d", a1, a2, a3);
            p3(p);
            std::printf("\n");
        }
        // point in polygon (3D and 2D)
        for (int s = 0; s < 8; ++s) {
            vec3 q;
            int pm = lcg() % 4;
            if (pm == 0) q = poly[lcg() % poly.size()];
            else if (pm == 1) { size_t e = lcg() % poly.size(); q = (poly[e] + poly[(e + 1) % poly.size()]) / 2.0; }
            else if (pm == 2) { q = vec3(0.0); for (auto &v : poly) q = q + v; q = q / double(poly.size()); }
            else q = poly[0] + (poly[1] - poly[0]) * (urand() * 3 - 1) + (poly[poly.size() - 1] - poly[0]) * (urand() * 3 - 1);
            char c3 = compute_point_in_polygon_test(q, poly, normal, lc);
            vec2 q2 = P * q;
            char c2 = compute_point_in_polygon_test(q2, x);
            std::printf("Q");
            p3(q);
            std::printf(" %d %d\n", c3, c2);
        }
    }
    std::fprintf(stderr, "skipped %d\n", skipped);
    return 0;
}
