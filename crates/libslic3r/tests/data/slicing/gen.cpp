// Native vectors for tests/slicing_native_parity.rs: Slicing.cpp / Slicing.hpp of the pinned libslic3r
// (SlicingParameters::object_print_z_height / to_base_layer_height / to_layer_height_limit, equal_layering,
// smooth_height_profile, adjust_layer_height_profile, generate_object_layers,
// adjust_layer_series_to_align_object_height, check_object_layers_fixed, custom_layer_heights_within_limits).
// Build with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line
// with this file in place of main.cpp.o; run with the output file as the only argument.
// Doubles are written as the hexadecimal bit pattern of the IEEE value.
#include "libslic3r/Slicing.hpp"
#include "libslic3r/Model.hpp"
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <vector>
#include <algorithm>

namespace Slic3r {
// Slicing.cpp 702 (defined there with external linkage, not declared in Slicing.hpp).
bool adjust_layer_series_to_align_object_height(const SlicingParameters &slicing_params, std::vector<coordf_t> &layer_series);
}

using namespace Slic3r;

static uint64_t g_state = 0x2545F4914F6CDD1DULL;
static uint32_t lcg() { g_state = g_state * 6364136223846793005ULL + 1442695040888963407ULL; return uint32_t(g_state >> 33); }
static double uni(double a, double b) { return a + (b - a) * (lcg() / 2147483648.0); }
static unsigned long long bits(double v) { uint64_t u; std::memcpy(&u, &v, 8); return (unsigned long long)u; }

static void put_vec(FILE *f, const std::vector<double> &v) {
    fprintf(f, " %zu", v.size());
    for (double x : v) fprintf(f, " %llx", bits(x));
}

static void put_params(FILE *f, const SlicingParameters &p) {
    fprintf(f, "P %zu %zu %llx %llx %llx %llx %d %d %d %llx %llx %llx %llx %llx %d %d %llx %llx %llx %llx %llx %llx %llx %llx\n",
        p.base_raft_layers, p.interface_raft_layers, bits(p.base_raft_layer_height), bits(p.interface_raft_layer_height),
        bits(p.contact_raft_layer_height), bits(p.layer_height), p.layer_grid_subdivision, p.layer_grid_multiplier,
        int(p.single_diameter_layering), bits(p.min_layer_height), bits(p.max_layer_height), bits(p.max_suport_layer_height),
        bits(p.first_print_layer_height), bits(p.first_object_layer_height), int(p.first_object_layer_bridging),
        int(p.soluble_interface), bits(p.gap_raft_object), bits(p.gap_object_support), bits(p.gap_support_object),
        bits(p.raft_base_top_z), bits(p.raft_interface_top_z), bits(p.raft_contact_top_z), bits(p.object_print_z_min),
        bits(p.object_print_z_max));
}

static SlicingParameters make_params() {
    SlicingParameters p;
    p.valid = true;
    p.layer_height = uni(0.08, 0.3);
    p.min_layer_height = uni(0.04, 0.08);
    p.max_layer_height = uni(0.3, 0.4);
    p.max_suport_layer_height = p.max_layer_height;
    p.layer_grid_subdivision = 1 + int(lcg() % 3);
    p.layer_grid_multiplier = 1 + int(lcg() % 2);
    p.single_diameter_layering = (lcg() % 2) != 0;
    p.first_print_layer_height = uni(0.1, 0.3);
    p.first_object_layer_height = (lcg() % 2) ? p.first_print_layer_height : uni(0.1, 0.3);
    p.first_object_layer_bridging = (lcg() % 4) == 0;
    int raft = int(lcg() % 3);
    p.base_raft_layers = raft > 0 ? 1 : 0;
    p.interface_raft_layers = raft > 1 ? raft - 1 : 0;
    p.base_raft_layer_height = p.first_print_layer_height;
    p.interface_raft_layer_height = uni(0.1, 0.3);
    p.contact_raft_layer_height = uni(0.1, 0.3);
    p.gap_raft_object = uni(0., 0.3);
    p.gap_object_support = uni(0., 0.3);
    p.gap_support_object = uni(0., 0.3);
    p.raft_base_top_z = raft > 0 ? p.first_print_layer_height : 0.;
    p.raft_interface_top_z = p.raft_base_top_z + p.interface_raft_layers * p.interface_raft_layer_height;
    p.raft_contact_top_z = p.raft_interface_top_z;
    p.object_print_z_min = raft > 0 ? p.raft_contact_top_z + p.gap_raft_object : 0.;
    p.object_print_z_max = p.object_print_z_min + uni(2., 8.);
    return p;
}

// [0, h0, z1, h1, ..., H, hn], heights within [min, max], z increasing to the object height.
static std::vector<double> make_profile(const SlicingParameters &p, int points) {
    std::vector<double> v;
    double H = p.object_print_z_height();
    for (int i = 0; i < points; ++i) {
        double z = (i == 0) ? 0. : (i + 1 == points ? H : H * (i + uni(-0.3, 0.3)) / (points - 1));
        v.push_back(z);
        v.push_back(uni(p.min_layer_height, p.max_layer_height));
    }
    return v;
}

int main(int argc, char **argv) {
    if (argc < 2) return 2;
    FILE *f = fopen(argv[1], "w");
    if (!f) return 1;
    for (int c = 0; c < 400; ++c) {
        SlicingParameters p = make_params();
        put_params(f, p);
        double h = uni(0.02, 0.5);
        fprintf(f, "H %llx %llx %llx %llx\n", bits(h), bits(p.object_print_z_height()), bits(p.to_base_layer_height(h)),
            bits(p.to_layer_height_limit(h)));
        SlicingParameters q = p;
        if (lcg() % 2) q.layer_height += 0.01;
        if (lcg() % 3 == 0) q.gap_raft_object += 0.1; // outside the comparison (#if 0)
        put_params(f, q);
        fprintf(f, "E %d\n", int(equal_layering(p, q)));
        int points = 2 + int(lcg() % 7);
        std::vector<double> prof = make_profile(p, points);
        fprintf(f, "R");
        put_vec(f, prof);
        fprintf(f, "\n"); fflush(f);
        // smooth_height_profile
        HeightProfileSmoothingParams sp(1 + lcg() % 6, (lcg() % 2) != 0);
        std::vector<double> sm = smooth_height_profile(prof, p, sp);
        fprintf(f, "S %u %d", sp.radius, int(sp.keep_min));
        put_vec(f, sm);
        fprintf(f, "\n"); fflush(f);
        // adjust_layer_height_profile
        for (int a = 0; a < 4; ++a) {
            std::vector<double> lp = prof;
            // z - band / 2 stays above the profile's first z: with the band's low end at 0 (a raft, the first
            // layer not fixed) Slicing.cpp 577-580 steps idx below 0 and reads outside the profile.
            double band = uni(0.5, std::min(5., p.object_print_z_height()));
            double z = uni(0.5 * band + 0.001, p.object_print_z_height());
            double delta = uni(-0.05, 0.05);
            adjust_layer_height_profile(p, lp, z, delta, band, LayerHeightEditActionType(a));
            fprintf(f, "A %d %llx %llx %llx", a, bits(z), bits(delta), bits(band));
            put_vec(f, lp);
            fprintf(f, "\n"); fflush(f);
        }
        // generate_object_layers, then adjust_layer_series_to_align_object_height with a moved top
        std::vector<double> layers = generate_object_layers(p, prof, (lcg() % 2) != 0);
        fprintf(f, "G");
        put_vec(f, layers);
        fprintf(f, "\n"); fflush(f);
        SlicingParameters t = p;
        t.object_print_z_max += uni(-0.15, 0.15);
        std::vector<double> series = layers;
        bool ok = series.size() >= 2 ? adjust_layer_series_to_align_object_height(t, series) : false;
        fprintf(f, "L %llx %d", bits(t.object_print_z_max), int(ok));
        put_vec(f, series);
        fprintf(f, "\n"); fflush(f);
        // check_object_layers_fixed on a profile of 2 or 4 points (the fixed shapes) or of the generated one
        std::vector<double> fixed;
        int kind = int(lcg() % 3);
        if (kind == 0) fixed = { 0., p.first_object_layer_height, p.object_print_z_height(), (lcg() % 2) ? p.first_object_layer_height : p.layer_height };
        else if (kind == 1) fixed = { 0., p.first_object_layer_height, p.first_object_layer_height, (lcg() % 2) ? p.layer_height : p.first_object_layer_height,
                                      p.first_object_layer_height, p.layer_height, p.object_print_z_height(), p.layer_height };
        else fixed = prof.size() >= 4 ? prof : make_profile(p, 2);
        fprintf(f, "C %d", int(check_object_layers_fixed(p, fixed)));
        put_vec(f, fixed);
        fprintf(f, "\n"); fflush(f);
        // custom_layer_heights_within_limits: the profile, or (without one) one or two height ranges
        t_layer_config_ranges ranges;
        int nr = int(lcg() % 3);
        std::vector<double> rdesc;
        for (int r = 0; r < nr; ++r) {
            double lo = 1. + 3. * r, hi = lo + uni(0.5, 2.5);
            double lh = uni(0.02, 0.5);
            ModelConfig cfg;
            cfg.set_key_value("layer_height", new ConfigOptionFloat(lh));
            ranges[{lo, hi}] = cfg;
            rdesc.push_back(lo); rdesc.push_back(hi); rdesc.push_back(lh);
        }
        std::vector<double> use_prof = (lcg() % 2) ? prof : std::vector<double>();
        fprintf(f, "W %d", int(custom_layer_heights_within_limits(p, use_prof, ranges)));
        put_vec(f, use_prof);
        put_vec(f, rdesc);
        fprintf(f, "\n"); fflush(f);
    }
    fclose(f);
    return 0;
}
