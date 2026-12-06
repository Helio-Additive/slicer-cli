// Native vectors for crates/cgal-min/tests/constrained_delaunay_triangulation_2_native_parity.rs
// (mode "cdt") and crates/libslic3r-rs/tests/triangulation_native_parity.rs (mode "tri").
//
// "cdt": CGAL 5.4's Constrained_Delaunay_triangulation_2<Epick, Tds, Exact_predicates_tag> built
// exactly as Triangulation.cpp 102-134 builds it (spatial_sort of (point, index) pairs, insert with
// the previous vertex's face as hint, info = index, then insert_constraint of every half edge), on
// generated point and constraint sets (star polygons, polygons with holes, grids with collinear and
// cocircular points and constraints through grid vertices, collinear sets, tiny sets, duplicated
// points). Per case it prints the points and half edges, then every face of finite_face_handles()
// in iteration order: the three vertex infos and the three constraint flags.
//
// "tri": the pin's Slic3r::Triangulation::triangulate for each overload (Points + HalfEdges,
// Polygon, Polygons, ExPolygon, ExPolygons with shared vertices) and the index triples it returns.
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> cdt | gzip -9n > vectors.txt.gz ; <binary> tri | gzip -9n > <libslic3r-rs>/tests/data/triangulation/vectors.txt.gz
#include <boost/next_prior.hpp> // Triangulation.cpp:3 includes it before CGAL too
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Constrained_Delaunay_triangulation_2.h>
#include <CGAL/Triangulation_vertex_base_with_info_2.h>
#include <CGAL/spatial_sort.h>
#include "libslic3r/Triangulation.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/IntersectionPoints.hpp"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>
#include <algorithm>

using namespace Slic3r;

static uint64_t g_seed = 0x2545F4914F6CDD1DULL;
static uint32_t rnd() {
    g_seed = g_seed * 6364136223846793005ULL + 1442695040888963407ULL;
    return uint32_t(g_seed >> 33);
}
static int64_t rint_range(int64_t lo, int64_t hi) { return lo + int64_t(rnd() % uint64_t(hi - lo + 1)); }

// A star-shaped polygon around (cx, cy): angles sorted, radii in [rmin, rmax]; ccw.
static Polygon star(int n, int64_t cx, int64_t cy, int64_t rmin, int64_t rmax) {
    std::vector<double> ang(n);
    for (int i = 0; i < n; ++i) ang[i] = (rnd() % 1000000) * (2.0 * M_PI / 1000000.0);
    std::sort(ang.begin(), ang.end());
    ang.erase(std::unique(ang.begin(), ang.end()), ang.end());
    Polygon p;
    for (double a : ang) {
        int64_t r = rint_range(rmin, rmax);
        p.points.emplace_back(cx + int64_t(std::llround(r * std::cos(a))), cy + int64_t(std::llround(r * std::sin(a))));
    }
    p.points.erase(std::unique(p.points.begin(), p.points.end()), p.points.end());
    while (p.points.size() > 1 && p.points.front() == p.points.back()) p.points.pop_back();
    return p;
}

// A rectangle with k extra points on each side (collinear runs).
static Polygon rect_with_points(int64_t x0, int64_t y0, int64_t w, int64_t h, int k) {
    Polygon p;
    for (int i = 0; i <= k; ++i) p.points.emplace_back(x0 + w * i / (k + 1), y0);
    for (int i = 0; i <= k; ++i) p.points.emplace_back(x0 + w, y0 + h * i / (k + 1));
    for (int i = 0; i <= k; ++i) p.points.emplace_back(x0 + w - w * i / (k + 1), y0 + h);
    for (int i = 0; i <= k; ++i) p.points.emplace_back(x0, y0 + h - h * i / (k + 1));
    return p;
}

static void edges_of(const Polygon &poly, uint32_t offset, Triangulation::HalfEdges &edges) {
    uint32_t size = uint32_t(poly.points.size());
    uint32_t prev = offset + size - 1;
    for (uint32_t i = 0; i < size; ++i) {
        edges.push_back({prev, offset + i});
        prev = offset + i;
    }
}

using K   = CGAL::Exact_predicates_inexact_constructions_kernel;
using Vb  = CGAL::Triangulation_vertex_base_with_info_2<uint32_t, K>;
using Fb  = CGAL::Constrained_triangulation_face_base_2<K>;
using Tds = CGAL::Triangulation_data_structure_2<Vb, Fb>;
using CDT = CGAL::Constrained_Delaunay_triangulation_2<K, Tds, CGAL::Exact_predicates_tag>;

// Triangulation.cpp 108-134, then the faces.
static void run_cdt(const Points &points, const Triangulation::HalfEdges &edges) {
    printf("case %zu %zu\n", points.size(), edges.size());
    for (const Point &p : points) printf("p %lld %lld\n", (long long) p.x(), (long long) p.y());
    for (const auto &e : edges) printf("e %u %u\n", e.first, e.second);
    CDT cdt;
    std::vector<CDT::Vertex_handle> vertices_handle(points.size());
    using Point_with_ord = std::pair<CDT::Point, size_t>;
    using SearchTrait    = CGAL::Spatial_sort_traits_adapter_2<K, CGAL::First_of_pair_property_map<Point_with_ord>>;
    std::vector<Point_with_ord> cdt_points;
    cdt_points.reserve(points.size());
    size_t ord = 0;
    for (const auto &p : points) cdt_points.emplace_back(std::make_pair(CDT::Point{double(p.x()), double(p.y())}, ord++));
    SearchTrait st;
    CGAL::spatial_sort(cdt_points.begin(), cdt_points.end(), st);
    CDT::Face_handle f;
    for (const auto &p : cdt_points) {
        auto handle = cdt.insert(p.first, f);
        handle->info() = p.second;
        vertices_handle[p.second] = handle;
        f = handle->face();
    }
    for (const auto &edge : edges) cdt.insert_constraint(vertices_handle[edge.first], vertices_handle[edge.second]);
    // A constraint that crossed a constrained edge inserted its intersection point (the branch
    // cgal-min does not port): the case is marked and the test skips it.
    Points sorted = points;
    std::sort(sorted.begin(), sorted.end());
    sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());
    if (cdt.number_of_vertices() != sorted.size()) {
        // The vertices intersect() inserted have an uninitialised info: print the faces by their
        // vertices' points (bits of the doubles) instead.
        size_t n = 0;
        for (CDT::Face_handle fh : cdt.finite_face_handles()) { (void) fh; ++n; }
        printf("crossing %zu %d %zu\n", n, cdt.dimension(), cdt.number_of_vertices());
        auto bits = [](double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; };
        for (CDT::Face_handle fh : cdt.finite_face_handles()) {
            printf("g");
            for (int k = 0; k < 3; ++k) printf(" %016llx %016llx", bits(fh->vertex(k)->point().x()), bits(fh->vertex(k)->point().y()));
            printf(" %d %d %d\n", int(fh->is_constrained(0)), int(fh->is_constrained(1)), int(fh->is_constrained(2)));
        }
        return;
    }
    size_t n = 0;
    for (CDT::Face_handle fh : cdt.finite_face_handles()) { (void) fh; ++n; }
    printf("faces %zu %d\n", n, cdt.dimension());
    for (CDT::Face_handle fh : cdt.finite_face_handles())
        printf("f %u %u %u %d %d %d\n", fh->vertex(0)->info(), fh->vertex(1)->info(), fh->vertex(2)->info(), int(fh->is_constrained(0)), int(fh->is_constrained(1)), int(fh->is_constrained(2)));
}

static void print_indices(const Triangulation::Indices &ind) {
    printf("tri %zu\n", ind.size());
    for (const Vec3i32 &t : ind) printf("t %d %d %d\n", t[0], t[1], t[2]);
}

static void print_polygon(const char *tag, const Polygon &p) {
    printf("%s %zu", tag, p.points.size());
    for (const Point &q : p.points) printf(" %lld %lld", (long long) q.x(), (long long) q.y());
    printf("\n");
}

// The generated families; `emit` gets the points and the sorted half edges.
template <class Emit> static void families(Emit emit_, int scale) {
    // a constraint between two equal points breaks insert_constraint's precondition (vaa != vbb)
    auto emit = [&](const Points &pts, const Triangulation::HalfEdges &edges) {
        for (const auto &e : edges)
            if (pts[e.first] == pts[e.second]) return;
        emit_(pts, edges);
    };
    // star polygons
    for (int c = 0; c < 60 * scale; ++c) {
        int n = 3 + int(rnd() % 80);
        Polygon p = star(n, rint_range(-2000000, 2000000), rint_range(-2000000, 2000000), 200000, 1500000);
        if (p.points.size() < 3) continue;
        Triangulation::HalfEdges edges;
        edges_of(p, 0, edges);
        std::sort(edges.begin(), edges.end());
        emit(p.points, edges);
    }
    // a contour with a central hole and two small square holes
    for (int c = 0; c < 40 * scale; ++c) {
        int64_t R = rint_range(100000, 3000000);
        Polygon outer = star(8 + int(rnd() % 60), 0, 0, R * 6 / 10, R);
        Polygon hole = star(3 + int(rnd() % 30), 0, 0, R / 10, R * 3 / 10);
        std::reverse(hole.points.begin(), hole.points.end());
        Points pts = outer.points;
        Triangulation::HalfEdges edges;
        edges_of(outer, 0, edges);
        edges_of(hole, uint32_t(pts.size()), edges);
        pts.insert(pts.end(), hole.points.begin(), hole.points.end());
        if (c % 2 == 0) {
            int64_t s = R / 20;
            for (int64_t cx : {-R * 45 / 100, R * 45 / 100}) {
                Polygon sq;
                sq.points = {Point(cx, int64_t(0)), Point(cx, s), Point(cx + s, s), Point(cx + s, int64_t(0))}; // cw
                edges_of(sq, uint32_t(pts.size()), edges);
                pts.insert(pts.end(), sq.points.begin(), sq.points.end());
            }
        }
        std::sort(edges.begin(), edges.end());
        emit(pts, edges);
    }
    // rectangles with collinear points on their sides
    for (int c = 0; c < 30 * scale; ++c) {
        int k = int(rnd() % 12);
        Polygon r = rect_with_points(rint_range(-1000, 1000), rint_range(-1000, 1000), rint_range(10, 100000) * (k + 1), rint_range(10, 100000) * (k + 1), k);
        Triangulation::HalfEdges edges;
        edges_of(r, 0, edges);
        std::sort(edges.begin(), edges.end());
        emit(r.points, edges);
    }
    // grids (collinear and cocircular points) with constraints along grid lines through grid
    // vertices, horizontal and vertical
    for (int c = 0; c < 50 * scale; ++c) {
        int nx = 2 + int(rnd() % 9), ny = 2 + int(rnd() % 9);
        int64_t s = rint_range(1, 1000);
        Points pts;
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) pts.emplace_back(int64_t(i) * s, int64_t(j) * s);
        // random shuffle with the LCG so that the indices are not in grid order
        for (size_t i = pts.size(); i > 1; --i) std::swap(pts[i - 1], pts[rnd() % i]);
        auto index_of = [&](int i, int j) {
            for (size_t k = 0; k < pts.size(); ++k)
                if (pts[k] == Point(int64_t(i) * s, int64_t(j) * s)) return uint32_t(k);
            return uint32_t(0);
        };
        Triangulation::HalfEdges edges;
        int nh = int(rnd() % 4), nv = int(rnd() % 4);
        for (int h = 0; h < nh; ++h) {
            int j = int(rnd() % ny), i0 = int(rnd() % nx), i1 = int(rnd() % nx);
            if (i0 == i1) continue;
            edges.push_back({index_of(i0, j), index_of(i1, j)});
        }
        for (int v = 0; v < nv; ++v) {
            int i = int(rnd() % nx), j0 = int(rnd() % ny), j1 = int(rnd() % ny);
            if (j0 == j1) continue;
            edges.push_back({index_of(i, j0), index_of(i, j1)});
        }
        // a diagonal through grid vertices on a square grid
        if (nx == ny && rnd() % 2) edges.push_back({index_of(0, 0), index_of(nx - 1, ny - 1)});
        std::sort(edges.begin(), edges.end());
        edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
        // no bidirectional and no overlapping collinear duplicates: keep the first of a pair
        Triangulation::HalfEdges kept;
        for (auto e : edges) {
            bool ok = true;
            for (auto k : kept) if (k.first == e.second && k.second == e.first) ok = false;
            if (ok) kept.push_back(e);
        }
        if (kept.empty()) kept.push_back({index_of(0, 0), index_of(1, 0)});
        emit(pts, kept);
    }
    // collinear sets (dimension 1), tiny sets, duplicated points, one-unit coordinates
    for (int c = 0; c < 30 * scale; ++c) {
        Points pts;
        Triangulation::HalfEdges edges;
        int kind = c % 5;
        if (kind == 0) {
            int n = 2 + int(rnd() % 10);
            int64_t dx = rint_range(-5, 5), dy = rint_range(-5, 5);
            if (dx == 0 && dy == 0) dx = 1;
            for (int i = 0; i < n; ++i) pts.emplace_back(i * dx * 7, i * dy * 7);
            for (size_t i = pts.size(); i > 1; --i) std::swap(pts[i - 1], pts[rnd() % i]);
            edges.push_back({0, 1});
        } else if (kind == 1) {
            int n = 1 + int(rnd() % 3);
            for (int i = 0; i < n; ++i) pts.emplace_back(rint_range(-3, 3), rint_range(-3, 3));
            if (n >= 2 && pts[0] != pts[1]) edges.push_back({0, 1});
            else continue;
        } else if (kind == 2) {
            // a star with some points repeated
            Polygon p = star(5 + int(rnd() % 30), 0, 0, 1000, 5000);
            pts = p.points;
            edges_of(p, 0, edges);
            size_t nd = 1 + rnd() % 3;
            for (size_t d = 0; d < nd; ++d) pts.push_back(pts[rnd() % p.points.size()]);
        } else if (kind == 3) {
            // a small polygon with coordinates one unit apart
            Polygon p = star(3 + int(rnd() % 10), 0, 0, 2, 4);
            if (p.points.size() < 3) continue;
            pts = p.points;
            edges_of(p, 0, edges);
        } else {
            // points on a circle (cocircular) inside a square, constraints the square's sides
            pts = {Point(-100, -100), Point(100, -100), Point(100, 100), Point(-100, 100)};
            edges_of(Polygon(pts), 0, edges);
            for (Point q : {Point(50, 0), Point(0, 50), Point(-50, 0), Point(0, -50), Point(30, 40), Point(-40, 30), Point(-30, -40), Point(40, -30)})
                if (rnd() % 3) pts.push_back(q);
        }
        std::sort(edges.begin(), edges.end());
        emit(pts, edges);
    }
    // large inputs: a random cloud with a big star polygon as constraints (long constraints that
    // cross many faces), big grids (many cocircular quadruples: perturbed in-circle tests and long
    // flip cascades), points on vertical lines (collinear_between's x-equal arm)
    for (int c = 0; c < 6 * scale; ++c) {
        int64_t R = 1000000;
        Polygon p = star(20 + int(rnd() % 200), 0, 0, R * 7 / 10, R * 9 / 10);
        Points pts = p.points;
        Triangulation::HalfEdges edges;
        edges_of(p, 0, edges);
        int n = 200 + int(rnd() % 3000);
        for (int i = 0; i < n; ++i) pts.emplace_back(rint_range(-R, R), rint_range(-R, R));
        std::sort(edges.begin(), edges.end());
        emit(pts, edges);
    }
    for (int c = 0; c < 4 * scale; ++c) {
        int nx = 10 + int(rnd() % 40), ny = 10 + int(rnd() % 40);
        Points pts;
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) pts.emplace_back(int64_t(i) * 100, int64_t(j) * 100);
        for (size_t i = pts.size(); i > 1; --i) std::swap(pts[i - 1], pts[rnd() % i]);
        Triangulation::HalfEdges edges;
        // the grid's border as one constraint per side (through every border vertex)
        auto index_of = [&](int i, int j) {
            for (size_t k = 0; k < pts.size(); ++k)
                if (pts[k] == Point(int64_t(i) * 100, int64_t(j) * 100)) return uint32_t(k);
            return uint32_t(0);
        };
        edges.push_back({index_of(0, 0), index_of(nx - 1, 0)});
        edges.push_back({index_of(nx - 1, 0), index_of(nx - 1, ny - 1)});
        edges.push_back({index_of(nx - 1, ny - 1), index_of(0, ny - 1)});
        edges.push_back({index_of(0, ny - 1), index_of(0, 0)});
        std::sort(edges.begin(), edges.end());
        emit(pts, edges);
    }
    for (int c = 0; c < 6 * scale; ++c) {
        Points pts;
        int nl = 2 + int(rnd() % 5), per = 2 + int(rnd() % 30);
        for (int l = 0; l < nl; ++l)
            for (int k = 0; k < per; ++k) pts.emplace_back(int64_t(l) * 1000, rint_range(-100000, 100000));
        std::sort(pts.begin(), pts.end());
        pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
        for (size_t i = pts.size(); i > 1; --i) std::swap(pts[i - 1], pts[rnd() % i]);
        // constraints along the first vertical line, from its lowest to its highest point
        uint32_t lo = 0, hi = 0;
        for (uint32_t k = 0; k < pts.size(); ++k) {
            if (pts[k].x() != 0) continue;
            if (pts[lo].x() != 0 || pts[k].y() < pts[lo].y()) lo = k;
            if (pts[hi].x() != 0 || pts[k].y() > pts[hi].y()) hi = k;
        }
        if (lo == hi) continue;
        Triangulation::HalfEdges edges{{lo, hi}};
        emit(pts, edges);
    }
    // crossing constraints (CGAL's intersect with Exact_predicates_tag: the crossing point
    // computed, snapped to an endpoint within 4 ulps, the constrained edges split): random
    // segments between random points, on integer and on fractional coordinates
    for (int c = 0; c < 40 * scale; ++c) {
        int n = 6 + int(rnd() % 120);
        int64_t R = (c % 3 == 0) ? 20 : 1000000;
        Points pts;
        for (int i = 0; i < n; ++i) pts.emplace_back(rint_range(-R, R), rint_range(-R, R));
        std::sort(pts.begin(), pts.end());
        pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
        for (size_t i = pts.size(); i > 1; --i) std::swap(pts[i - 1], pts[rnd() % i]);
        Triangulation::HalfEdges edges;
        int ne = 2 + int(rnd() % 25);
        for (int k = 0; k < ne; ++k) {
            uint32_t a = uint32_t(rnd() % pts.size()), b = uint32_t(rnd() % pts.size());
            if (a == b) continue;
            edges.push_back({a, b});
        }
        std::sort(edges.begin(), edges.end());
        edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
        Triangulation::HalfEdges kept;
        for (auto e : edges) {
            bool ok = true;
            for (auto k : kept) if (k.first == e.second && k.second == e.first) ok = false;
            if (ok) kept.push_back(e);
        }
        if (kept.empty()) continue;
        emit(pts, kept);
    }
}

int main(int argc, char **argv) {
    if (argc < 2) return 1;
    if (strcmp(argv[1], "cdt") == 0) {
        families([](const Points &pts, const Triangulation::HalfEdges &edges) { run_cdt(pts, edges); }, 1);
        return 0;
    }
    // "tri": the pin's overloads. Points + HalfEdges only on unique points (Triangulation.cpp 99's
    // precondition), so the duplicated-point cases go through the ExPolygons overload instead.
    families([](const Points &pts, const Triangulation::HalfEdges &edges) {
        Points sorted = pts;
        std::sort(sorted.begin(), sorted.end());
        if (std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end()) return;
        // Triangulation.cpp 100's precondition: no self intersection of the constraints
        Lines lines;
        for (const auto &he : edges) lines.emplace_back(pts[he.first], pts[he.second]);
        if (!get_intersections(lines).empty()) return;
        printf("points %zu %zu\n", pts.size(), edges.size());
        for (const Point &p : pts) printf("p %lld %lld\n", (long long) p.x(), (long long) p.y());
        for (const auto &e : edges) printf("e %u %u\n", e.first, e.second);
        print_indices(Triangulation::triangulate(pts, edges));
    }, 1);
    for (int c = 0; c < 40; ++c) {
        Polygon p = star(3 + int(rnd() % 50), 0, 0, 1000, 900000);
        if (p.points.size() < 3) continue;
        if (!get_intersections(p).empty()) continue; // Triangulation.cpp 100's precondition
        print_polygon("polygon", p);
        print_indices(Triangulation::triangulate(p));
    }
    for (int c = 0; c < 30; ++c) {
        Polygons ps;
        int n = 1 + int(rnd() % 4);
        for (int k = 0; k < n; ++k) {
            Polygon p = star(3 + int(rnd() % 20), k * 3000000, 0, 1000, 1000000);
            if (p.points.size() >= 3) ps.push_back(p);
        }
        if (ps.empty()) continue;
        if (!get_intersections(ps).empty()) continue; // Triangulation.cpp 100's precondition
        printf("polygons %zu\n", ps.size());
        for (const Polygon &p : ps) print_polygon("poly", p);
        print_indices(Triangulation::triangulate(ps));
    }
    for (int c = 0; c < 60; ++c) {
        ExPolygons ex;
        int n = 1 + int(rnd() % 3);
        for (int k = 0; k < n; ++k) {
            int64_t R = rint_range(10000, 1000000);
            ExPolygon e;
            e.contour = star(6 + int(rnd() % 40), k * 2 * R, 0, R * 6 / 10, R);
            if (rnd() % 2) {
                Polygon h = star(3 + int(rnd() % 20), k * 2 * R, 0, R / 10, R * 3 / 10);
                std::reverse(h.points.begin(), h.points.end());
                if (h.points.size() >= 3) e.holes.push_back(h);
            }
            if (e.contour.points.size() >= 3) ex.push_back(e);
        }
        // two touching squares sharing a vertex (the collect_duplicates / create_changes path)
        if (c % 3 == 0) {
            ExPolygon a, b;
            a.contour.points = {Point(0, 0), Point(1000, 0), Point(1000, 1000), Point(0, 1000)};
            b.contour.points = {Point(1000, 1000), Point(2000, 1000), Point(2000, 2000), Point(1000, 2000)};
            ex.push_back(a);
            ex.push_back(b);
        }
        if (ex.empty()) continue;
        if (!get_intersections(ex).empty()) continue; // Triangulation.cpp 100's precondition
        bool single = ex.size() == 1 && c % 2 == 0;
        printf("%s %zu\n", single ? "expolygon" : "expolygons", ex.size());
        for (const ExPolygon &e : ex) {
            printf("ex %zu\n", e.holes.size());
            print_polygon("contour", e.contour);
            for (const Polygon &h : e.holes) print_polygon("hole", h);
        }
        print_indices(single ? Triangulation::triangulate(ex.front()) : Triangulation::triangulate(ex));
    }
    return 0;
}
