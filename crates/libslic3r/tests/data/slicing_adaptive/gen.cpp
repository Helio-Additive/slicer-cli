// Native vectors for tests/slicing_adaptive_native_parity.rs: SlicingAdaptive (SlicingAdaptive.cpp) and
// layer_height_profile_adaptive (Slicing.cpp 311-) of the pin on generated meshes.
//
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line in
// place of main.cpp.o (target/parity-tools/build.sh <this file> <binary>), then run as `<binary> vectors.txt`.
//
// Per case: the slicing parameters (P), the mesh (V vertices as float bits, T triangles), then
//   F  m_faces after prepare(): z_span.first, z_span.second, n_cos, n_sin (float bits), in order;
//   Q  the quality factor; N lines, one per next_layer_height call while walking print_z as
//      layer_height_profile_adaptive walks it: print_z, current_facet before, current_facet after, the height;
//   D  horizontal_facet_distance at generated z values: z, result;
//   R  layer_height_profile_adaptive(params, object, quality) (double bits).
// Meshes: random triangle soups on a coarse grid (many faces share a z span, so the order std::sort leaves equal
// spans in is observable), some with degenerate (zero-area) triangles, and closed prisms. The instance is the
// identity (prepare transforms the raw mesh by it).
#include "libslic3r/SlicingAdaptive.hpp"
#include "libslic3r/Slicing.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <cmath>
#include <vector>

using namespace Slic3r;

static uint64_t g_state = 0x9E3779B97F4A7C15ULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double uni(double a, double b) { return a + (b - a) * (lcg() / 2147483648.0); }
static unsigned long long bits(double v) { uint64_t u; std::memcpy(&u, &v, 8); return (unsigned long long)u; }
static unsigned fbits(float v) { uint32_t u; std::memcpy(&u, &v, 4); return u; }

struct Probe : SlicingAdaptive {
    const std::vector<FaceZ> &faces() const { return m_faces; }
};

static indexed_triangle_set make_soup(int n, double size, double height, double grid, bool degenerate) {
    indexed_triangle_set its;
    auto q = [grid](double v) { return grid > 0. ? std::round(v / grid) * grid : v; };
    for (int i = 0; i < n; ++i) {
        int base = int(its.vertices.size());
        for (int k = 0; k < 3; ++k)
            its.vertices.emplace_back(float(q(uni(0., size))), float(q(uni(0., size))), float(q(uni(0., height))));
        if (degenerate && lcg() % 5 == 0)
            its.vertices.back() = its.vertices[base];
        its.indices.emplace_back(base, base + 1, base + 2);
    }
    return its;
}

// A closed prism of `sides` sides with a top shrunk by `shrink` (a cone frustum for 0 < shrink < 1).
static indexed_triangle_set make_prism(int sides, double r, double height, double shrink) {
    indexed_triangle_set its;
    for (int ring = 0; ring < 2; ++ring)
        for (int i = 0; i < sides; ++i) {
            double a = 2. * M_PI * i / sides, rr = ring ? r * shrink : r;
            its.vertices.emplace_back(float(20. + rr * std::cos(a)), float(20. + rr * std::sin(a)), float(ring ? height : 0.));
        }
    int bc = int(its.vertices.size()); its.vertices.emplace_back(20.f, 20.f, 0.f);
    int tc = int(its.vertices.size()); its.vertices.emplace_back(20.f, 20.f, float(height));
    for (int i = 0; i < sides; ++i) {
        int j = (i + 1) % sides;
        its.indices.emplace_back(i, j, sides + j);
        its.indices.emplace_back(i, sides + j, sides + i);
        its.indices.emplace_back(bc, j, i);
        its.indices.emplace_back(tc, sides + i, sides + j);
    }
    return its;
}

int main(int argc, char **argv) {
    if (argc < 2) return 2;
    FILE *f = fopen(argv[1], "w");
    if (!f) return 1;
    for (int c = 0; c < 240; ++c) {
        indexed_triangle_set its;
        int kind = c % 4;
        double height = uni(2., 12.);
        if (kind == 3)
            its = make_prism(3 + int(lcg() % 40), uni(3., 15.), height, uni(0.05, 1.));
        else
            its = make_soup(20 + int(lcg() % 160), uni(5., 40.), height, kind == 0 ? 0. : (kind == 1 ? 0.5 : 0.25), kind == 2);
        float zmax = 0.f;
        for (const stl_vertex &v : its.vertices) zmax = std::max(zmax, v.z());

        SlicingParameters p;
        p.valid = true;
        p.layer_height = uni(0.08, 0.3);
        p.min_layer_height = uni(0.04, 0.08);
        p.max_layer_height = uni(0.3, 0.4);
        p.max_suport_layer_height = p.max_layer_height;
        p.first_print_layer_height = uni(0.1, 0.3);
        p.first_object_layer_height = p.first_print_layer_height;
        p.first_object_layer_bridging = false;
        p.object_print_z_min = 0.;
        p.object_print_z_max = double(zmax);
        fprintf(f, "P %llx %llx %llx %llx %llx\n", bits(p.layer_height), bits(p.min_layer_height), bits(p.max_layer_height),
            bits(p.first_object_layer_height), bits(p.object_print_z_max));
        fprintf(f, "V %zu", its.vertices.size());
        for (const stl_vertex &v : its.vertices) fprintf(f, " %x %x %x", fbits(v.x()), fbits(v.y()), fbits(v.z()));
        fprintf(f, "\nT %zu", its.indices.size());
        for (const stl_triangle_vertex_indices &t : its.indices) fprintf(f, " %d %d %d", t[0], t[1], t[2]);
        fprintf(f, "\n");

        Model model;
        ModelObject *object = model.add_object();
        // Not centred (add_volume's default centres the mesh and raw_mesh() moves it back in float).
        object->add_volume(TriangleMesh(its), ModelVolumeType::MODEL_PART, false);
        object->add_instance();

        Probe as;
        as.set_slicing_parameters(p);
        as.prepare(*object);
        fprintf(f, "F %zu", as.faces().size());
        for (const SlicingAdaptive::FaceZ &fz : as.faces())
            fprintf(f, " %x %x %x %x", fbits(fz.z_span.first), fbits(fz.z_span.second), fbits(fz.n_cos), fbits(fz.n_sin));
        fprintf(f, "\n");

        float quality = float(uni(0., 1.));
        fprintf(f, "Q %x\n", fbits(quality));
        // The walk of layer_height_profile_adaptive (Slicing.cpp 325-345) without its step limit.
        double print_z = p.first_object_layer_height;
        size_t current_facet = 0;
        int steps = 0;
        while (print_z + EPSILON < p.object_print_z_height() && steps < 400) {
            size_t before = current_facet;
            float h = as.next_layer_height(float(print_z), quality, current_facet);
            fprintf(f, "N %x %zu %zu %x\n", fbits(float(print_z)), before, current_facet, fbits(h));
            print_z += h;
            ++steps;
        }
        fprintf(f, "D");
        for (int k = 0; k < 8; ++k) {
            float z = float(uni(-0.5, double(zmax) + 0.5));
            fprintf(f, " %x %x", fbits(z), fbits(as.horizontal_facet_distance(z)));
        }
        fprintf(f, "\n");
        std::vector<double> profile = layer_height_profile_adaptive(p, *object, quality);
        fprintf(f, "R %zu", profile.size());
        for (double v : profile) fprintf(f, " %llx", bits(v));
        fprintf(f, "\n");
        fflush(f);
    }
    fclose(f);
    return 0;
}
