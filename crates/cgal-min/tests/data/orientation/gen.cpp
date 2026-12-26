// Native vectors for crates/cgal-min/tests/orientation_native_parity.rs: CGAL 5.4's
// Polygon_mesh_processing::connected_components (no edge constraint),
// Polygon_mesh_processing::internal::is_outward_oriented at the vertex of maximal z of every
// component (found as volume_connected_components finds it, orientation.h 906-919),
// is_outward_oriented(tm), reverse_face_orientations(face_range, tm) on the faces of every other
// component, then reverse_face_orientations(tm). Families: several closed components in one mesh
// (cubes on an integer grid, octahedra, UV spheres turned by random rotations, nested boxes), each
// component outward or inward at random, and open height fields (border cycles). Each line prints
// the soup, the component labels and count, the answers, and the whole mesh after each reversal
// (every halfedge's next, prev, target, face; every vertex's halfedge).
//
// Build with the engine's compile and link line (slicer_cli's flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make, its link line in place of main.cpp.o; CGAL 5.4
// headers), e.g. target/parity-tools/build.sh <this file> <out binary>.
// Run: <binary> | gzip -9n > vectors.txt.gz
#include <boost/next_prior.hpp>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Mesh = CGAL::Surface_mesh<K::Point_3>;
using P3 = K::Point_3;
using Poly = std::vector<std::size_t>;
using HD = Mesh::Halfedge_index;
using FD = Mesh::Face_index;
using VD = Mesh::Vertex_index;
namespace PMP = CGAL::Polygon_mesh_processing;

static uint64_t g_state = 0x0E1E47ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double rnd() { return double(lcg() % 1000000) / 1000000.0; }
static unsigned long long bits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return (unsigned long long) u; }

static P3 rot(const P3 &p, double a, double b, double c, const P3 &o)
{
    double x = p.x(), y = p.y(), z = p.z();
    double x1 = std::cos(a) * x - std::sin(a) * y, y1 = std::sin(a) * x + std::cos(a) * y;
    double y2 = std::cos(b) * y1 - std::sin(b) * z, z2 = std::sin(b) * y1 + std::cos(b) * z;
    double x3 = std::cos(c) * x1 + std::sin(c) * z2, z3 = -std::sin(c) * x1 + std::cos(c) * z2;
    return P3(x3 + o.x(), y2 + o.y(), z3 + o.z());
}

static void add_component(int kind, std::vector<P3> &pts, std::vector<Poly> &polys)
{
    std::size_t b = pts.size();
    std::vector<Poly> local;
    if (kind == 0) {
        double ox = int(lcg() % 6), oy = int(lcg() % 6), oz = int(lcg() % 6), s = 1 + int(lcg() % 3);
        for (P3 p : {P3(ox, oy, oz), P3(ox + s, oy, oz), P3(ox + s, oy + s, oz), P3(ox, oy + s, oz), P3(ox, oy, oz + s), P3(ox + s, oy, oz + s), P3(ox + s, oy + s, oz + s), P3(ox, oy + s, oz + s)}) pts.push_back(p);
        local = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    } else if (kind == 1) {
        double cx = 1 + int(lcg() % 5), cy = 1 + int(lcg() % 5), cz = 1 + int(lcg() % 5), s = 0.5 + int(lcg() % 3);
        for (P3 p : {P3(cx + s, cy, cz), P3(cx - s, cy, cz), P3(cx, cy + s, cz), P3(cx, cy - s, cz), P3(cx, cy, cz + s), P3(cx, cy, cz - s)}) pts.push_back(p);
        local = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
    } else {
        int nu = 5 + lcg() % 10, nv = 3 + lcg() % 6;
        double r = 0.5 + rnd(), a = rnd() * 6, bb = rnd() * 6, c = rnd() * 6;
        P3 o(1 + 4 * rnd(), 1 + 4 * rnd(), 1 + 4 * rnd());
        pts.push_back(rot(P3(0, 0, r), a, bb, c, o));
        for (int j = 1; j < nv; ++j)
            for (int i = 0; i < nu; ++i) {
                double th = M_PI * j / nv, ph = 2 * M_PI * i / nu;
                pts.push_back(rot(P3(r * std::sin(th) * std::cos(ph), r * std::sin(th) * std::sin(ph), r * std::cos(th)), a, bb, c, o));
            }
        pts.push_back(rot(P3(0, 0, -r), a, bb, c, o));
        std::size_t s = pts.size() - 1 - b;
        for (int i = 0; i < nu; ++i) local.push_back({0, std::size_t(1 + i), std::size_t(1 + (i + 1) % nu)});
        for (int j = 0; j + 2 < nv; ++j)
            for (int i = 0; i < nu; ++i) {
                std::size_t p = 1 + j * nu + i, q = 1 + j * nu + (i + 1) % nu, rr = p + nu, d = q + nu;
                local.push_back({p, rr, d});
                local.push_back({p, d, q});
            }
        for (int i = 0; i < nu; ++i) local.push_back({s, std::size_t(1 + (nv - 2) * nu + (i + 1) % nu), std::size_t(1 + (nv - 2) * nu + i)});
    }
    bool flip = lcg() % 2;
    for (Poly poly : local) {
        if (flip) std::swap(poly[1], poly[2]);
        for (auto &j : poly) j += b;
        polys.push_back(poly);
    }
}

static void dump(const Mesh &tm)
{
    std::printf(" mesh %zu %zu", (std::size_t) tm.number_of_vertices(), (std::size_t) tm.number_of_halfedges());
    for (std::size_t i = 0; i < tm.number_of_halfedges(); ++i) {
        HD h(i);
        std::printf(" %u %u %u %u", uint32_t(tm.next(h)), uint32_t(tm.prev(h)), uint32_t(tm.target(h)), uint32_t(tm.face(h)));
    }
    for (std::size_t i = 0; i < tm.number_of_vertices(); ++i) std::printf(" %u", uint32_t(tm.halfedge(VD(i))));
}

int main()
{
    int emitted = 0;
    for (int rep = 0; rep < 300; ++rep) {
        std::vector<P3> pts;
        std::vector<Poly> polys;
        int fam = rep % 5;
        if (fam < 4) {
            int ncc = 1 + lcg() % 4;
            for (int k = 0; k < ncc; ++k) add_component(fam == 3 ? int(lcg() % 3) : fam, pts, polys);
        } else {
            int n = 2 + lcg() % 6;
            double ox = int(lcg() % 3), oy = int(lcg() % 3);
            for (int j = 0; j <= n; ++j)
                for (int i = 0; i <= n; ++i) pts.emplace_back(ox + i * 0.75, oy + j * 0.75, 0.4 * std::sin(i * 1.1 + j) + 0.3 * rnd());
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i) {
                    std::size_t a = j * (n + 1) + i;
                    polys.push_back({a, a + 1, a + n + 2});
                    polys.push_back({a, a + n + 2, a + n + 1});
                }
        }
        Mesh tm;
        PMP::polygon_soup_to_polygon_mesh(pts, polys, tm);
        std::printf("case %d %zu", emitted, pts.size());
        for (const P3 &p : pts) std::printf(" %llx %llx %llx", bits(p.x()), bits(p.y()), bits(p.z()));
        std::printf(" %zu", polys.size());
        for (const auto &poly : polys) { std::printf(" %zu", poly.size()); for (auto j : poly) std::printf(" %zu", j); }

        std::vector<std::size_t> face_cc(num_faces(tm), std::size_t(-1));
        auto fcm = CGAL::make_property_map(face_cc);
        std::size_t nb_cc = PMP::connected_components(tm, CGAL::bind_property_maps(get(CGAL::face_index, tm), fcm));
        std::printf(" cc %zu", nb_cc);
        for (std::size_t f : face_cc) std::printf(" %zu", f);

        // the vertex of maximal z of every component (orientation.h 906-919)
        std::vector<VD> xtrm(nb_cc, Mesh::null_vertex());
        for (VD vd : vertices(tm)) {
            HD h = halfedge(vd, tm);
            if (is_border(h, tm)) h = opposite(h, tm);
            std::size_t cc_id = face_cc[face(h, tm)];
            if (xtrm[cc_id] == Mesh::null_vertex()) xtrm[cc_id] = vd;
            else if (tm.point(vd).z() > tm.point(xtrm[cc_id]).z()) xtrm[cc_id] = vd;
        }
        std::printf(" out");
        for (std::size_t k = 0; k < nb_cc; ++k) std::printf(" %u %d", uint32_t(xtrm[k]), int(PMP::internal::is_outward_oriented(xtrm[k], tm, PMP::parameters::all_default())));
        std::printf(" all %d", int(PMP::is_outward_oriented(tm)));

        std::vector<FD> range;
        for (FD f : faces(tm)) if (face_cc[f] % 2 == 1) range.push_back(f);
        PMP::reverse_face_orientations(range, tm);
        dump(tm);
        PMP::reverse_face_orientations(tm);
        dump(tm);
        std::printf("\n");
        ++emitted;
    }
    std::fprintf(stderr, "%d cases\n", emitted);
    return 0;
}
