// Native vectors for crates/cgal-min/tests/delaunay_triangulation_3_native_parity.rs: CGAL 5.4's
// Delaunay_triangulation_3<Epick, Triangulation_data_structure_3<Triangulation_vertex_base_with_info_3<int,
// Epick>, Delaunay_triangulation_cell_base_3<Epick>>> as Triangulate_hole_polyline_DT builds it
// (Triangulate_hole_polyline.h 762-770, 940-942): the range insertion of (point, index) pairs, the
// infinite vertex's info set to -1. Inputs: hole-like polylines (planar regular polygons and
// rectangles with cocircular points, warped rings, zig-zags, collinear runs, repeated points),
// random integer points (many cospherical) and tiny sets (dimensions -1 to 3).
// Printed per case: the points; the dimension; per vertex in the container's order its info and the
// container position of its cell; per cell in the container's order its four vertices and four
// neighbors (container positions, -1 for none) and the rank of its address among the cells'; the
// finite edges in Finite_edges_iterator order (cell position, i, j), each in dimension 3 with the
// facets of its Facet_circulator for one turn (cell position, index).
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Delaunay_triangulation_3.h>
#include <CGAL/Delaunay_triangulation_cell_base_3.h>
#include <CGAL/Triangulation_vertex_base_with_info_3.h>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <map>
#include <algorithm>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using P3 = K::Point_3;
typedef CGAL::Triangulation_vertex_base_with_info_3<int, K> VB_with_id;
typedef CGAL::Delaunay_triangulation_cell_base_3<K> CB;
typedef CGAL::Triangulation_data_structure_3<VB_with_id, CB> TDS;
typedef CGAL::Delaunay_triangulation_3<K, TDS> Triangulation;

static uint64_t g_state = 0xD1A3E7B0C0FFEEULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double urand() { return (lcg() & 0xFFFFFF) / double(0x1000000); }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

int main() {
    const int N_CASES = 700;
    for (int t = 0; t < N_CASES; ++t) {
        std::vector<P3> pts;
        int kind = t % 10;
        if (kind == 0) { // regular polygon in a plane (cocircular), possibly tilted
            int n = 3 + lcg() % 14;
            double r = 1 + lcg() % 5, tilt = (lcg() % 3) * 0.37;
            for (int i = 0; i < n; ++i) {
                double a = 2 * M_PI * i / n;
                double x = r * std::cos(a), y = r * std::sin(a);
                pts.push_back(P3(x, y * std::cos(tilt), y * std::sin(tilt)));
            }
        } else if (kind == 1) { // axis-aligned rectangle ring on a grid (collinear runs, cocircular corners)
            int w = 1 + lcg() % 5, h = 1 + lcg() % 5;
            int plane = lcg() % 3;
            std::vector<std::pair<int, int>> ring;
            for (int i = 0; i < w; ++i) ring.push_back({i, 0});
            for (int j = 0; j < h; ++j) ring.push_back({w, j});
            for (int i = w; i > 0; --i) ring.push_back({i, h});
            for (int j = h; j > 0; --j) ring.push_back({0, j});
            for (auto &q : ring) pts.push_back(plane == 0 ? P3(q.first, q.second, 0) : plane == 1 ? P3(q.first, 0, q.second) : P3(0, q.first, q.second));
        } else if (kind == 2) { // warped ring
            int n = 4 + lcg() % 30;
            double amp = 0.1 + urand();
            for (int i = 0; i < n; ++i) {
                double a = 2 * M_PI * i / n;
                pts.push_back(P3(2 * std::cos(a), 2 * std::sin(a), amp * std::sin(3 * a + urand() * 0.2)));
            }
        } else if (kind == 3) { // random integer points (cospherical and coplanar subsets)
            int n = 1 + lcg() % 40;
            int m = 2 + lcg() % 4;
            for (int i = 0; i < n; ++i) pts.push_back(P3(int(lcg() % m), int(lcg() % m), int(lcg() % m)));
        } else if (kind == 4) { // tiny sets: 1 to 4 points, collinear or coplanar
            int n = 1 + lcg() % 4;
            int mode = lcg() % 3;
            for (int i = 0; i < n; ++i) {
                if (mode == 0) pts.push_back(P3(i, 2 * i, 3 * i));
                else if (mode == 1) pts.push_back(P3(i % 2, i / 2, 0));
                else pts.push_back(P3(urand(), urand(), urand()));
            }
        } else if (kind == 5) { // zig-zag ring (a hole between two offset rows)
            int n = 3 + lcg() % 12;
            for (int i = 0; i < n; ++i) pts.push_back(P3(i, 0, (i % 2) * 0.5));
            for (int i = n - 1; i >= 0; --i) pts.push_back(P3(i, 1, ((i + 1) % 2) * 0.5));
        } else if (kind == 6) { // random points on a sphere-ish shell (near-degenerate)
            int n = 4 + lcg() % 50;
            for (int i = 0; i < n; ++i) {
                double a = 2 * M_PI * urand(), b = M_PI * (urand() - 0.5);
                pts.push_back(P3(std::cos(a) * std::cos(b), std::sin(a) * std::cos(b), std::sin(b)));
            }
        } else if (kind == 7) { // a planar polygon with collinear points and a repeated point
            int n = 4 + lcg() % 10;
            for (int i = 0; i < n; ++i) pts.push_back(P3(i, 0, 0));
            for (int i = n; i >= 0; --i) pts.push_back(P3(i, 2 + (i % 3 == 0), 0));
            if (lcg() % 2) pts.push_back(pts[lcg() % pts.size()]);
        } else if (kind == 8) { // collinear then one point off the line, then one off the plane
            int n = 2 + lcg() % 6;
            for (int i = 0; i < n; ++i) pts.push_back(P3(i * 0.5, i * 0.25, 0));
            pts.push_back(P3(0.3, 1.7, 0));
            if (lcg() % 2) pts.push_back(P3(0.1, 0.2, 1.3));
        } else { // a larger random cloud (many cell blocks)
            int n = 30 + lcg() % 90;
            for (int i = 0; i < n; ++i) pts.push_back(P3(urand() * 10, urand() * 10, urand() * (lcg() % 2 ? 10 : 0.01)));
        }

        std::vector<std::pair<P3, int>> values;
        for (std::size_t i = 0; i < pts.size(); ++i) values.push_back({pts[i], int(i)});
        Triangulation tr;
        tr.insert(values.begin(), values.end());
        tr.infinite_vertex()->info() = -1;

        std::printf("case %d %zu\n", t, pts.size());
        for (auto &p : pts) std::printf("p %llx %llx %llx\n", bits(p.x()), bits(p.y()), bits(p.z()));
        std::printf("dim %d\n", tr.dimension());
        std::map<const void *, int> vpos, cpos;
        int k = 0;
        for (auto v = tr.tds().vertices().begin(); v != tr.tds().vertices().end(); ++v) vpos[&*v] = k++;
        k = 0;
        std::vector<const void *> caddr;
        for (auto c = tr.tds().cells().begin(); c != tr.tds().cells().end(); ++c) { cpos[&*c] = k++; caddr.push_back(&*c); }
        std::vector<const void *> sorted = caddr;
        std::sort(sorted.begin(), sorted.end());
        auto vp = [&](TDS::Vertex_handle v) { return v == TDS::Vertex_handle() ? -1 : vpos[&*v]; };
        auto cp = [&](TDS::Cell_handle c) { return c == TDS::Cell_handle() ? -1 : cpos[&*c]; };
        std::printf("nv %zu\n", tr.tds().vertices().size());
        for (auto v = tr.tds().vertices().begin(); v != tr.tds().vertices().end(); ++v)
            std::printf("v %d %d\n", v->info(), cp(v->cell()));
        std::printf("nc %zu\n", tr.tds().cells().size());
        for (auto c = tr.tds().cells().begin(); c != tr.tds().cells().end(); ++c) {
            int rank = int(std::lower_bound(sorted.begin(), sorted.end(), (const void *) &*c) - sorted.begin());
            std::printf("c %d %d %d %d %d %d %d %d %d\n", vp(c->vertex(0)), vp(c->vertex(1)), vp(c->vertex(2)), vp(c->vertex(3)),
                        cp(c->neighbor(0)), cp(c->neighbor(1)), cp(c->neighbor(2)), cp(c->neighbor(3)), rank);
        }
        int ne = 0;
        if (tr.dimension() >= 1)
            for (auto e = tr.finite_edges_begin(); e != tr.finite_edges_end(); ++e) ++ne;
        std::printf("ne %d\n", ne);
        if (tr.dimension() >= 1)
            for (auto e = tr.finite_edges_begin(); e != tr.finite_edges_end(); ++e) {
                std::printf("e %d %d %d", cp(e->first), e->second, e->third);
                if (tr.dimension() == 3) {
                    Triangulation::Facet_circulator fc = tr.incident_facets(*e), end = fc;
                    do { std::printf(" %d:%d", cp(fc->first), fc->second); } while (++fc != end);
                }
                std::printf("\n");
            }
    }
    return 0;
}
