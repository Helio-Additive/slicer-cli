// Vectors for tests/skeletal_trapezoidation_toolpaths_native_parity.rs: the pin's
// SkeletalTrapezoidation constructor and generateToolpaths (SkeletalTrapezoidation.cpp:374-601 and
// everything they call: the centrality marking, the bead counts, the transitions, the extra ribs,
// generateSegments with the beading propagation, generateJunctions, connectJunctions and
// generateLocalMaximaSingleBeads) on the Voronoi inputs of real WallToolPaths calls, made exactly as
// WallToolPaths::generate makes its wall maker (WallToolPaths.cpp:503-532).
//
// The cases file (argv[1]) holds, per case, the lines the port's ARA_CASE probe prints
// (arachne/wall_tool_paths.rs, `PA_L=<layer> ARA_CASE=1`), with or without their "ARAC " prefix:
//   case <layer>
//   params <bead_width_0> <bead_width_x> <wall_transition_length> <transitioning_angle: bits of the
//          double, hex> <print_thin_walls> <min_bead_width> <min_feature_size>
//          <wall_split_middle_threshold bits> <wall_add_middle_threshold bits> <max_bead_count>
//          <wall_0_inset> <wall_distribution_count> <discretization_step_size>
//          <transition_filter_dist> <allowed_filter_deviation> <apply_hole_compensation>
//          <hole index count> <hole indices...>
//   polys <n>
//   poly <points> x y x y ...                        one line per polygon of the prepared outline
// Output (stdout): the case's input lines again, then
//   lines <n>
//   l <inset_idx> <is_odd> <is_closed> <junctions> x y w perimeter_index ...   one line per ExtrusionLine,
//                                                    in the order of generated_toolpaths
// The output repeats the input, so the gunzipped vectors file is itself a cases file:
// `gen vectors.txt` writes the same bytes again.
// Build with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its
// link line with this file's object in place of main.cpp.o.
// Usage: gen <cases.txt> > vectors.txt
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "libslic3r/Polygon.hpp"
#include "libslic3r/Arachne/SkeletalTrapezoidation.hpp"
#include "libslic3r/Arachne/BeadingStrategy/BeadingStrategyFactory.hpp"
#include "libslic3r/Arachne/utils/ExtrusionLine.hpp"

using namespace Slic3r;
using namespace Slic3r::Arachne;

static double bits_to_double(const std::string &hex)
{
    uint64_t b = strtoull(hex.c_str(), nullptr, 16);
    double   d;
    memcpy(&d, &b, sizeof(d));
    return d;
}

struct Case
{
    std::string              head, params;
    std::vector<std::string> poly_lines;
    Polygons                 polys;
};

static void run(const Case &c)
{
    std::istringstream ps(c.params);
    std::string        tag, angle, split, add;
    long long          bw0, bwx, wtl, min_bead, min_feat, max_bead, wall0, step, filter_dist, allowed_dev;
    int                thin, dist_count, hole_comp;
    size_t             nholes;
    ps >> tag >> bw0 >> bwx >> wtl >> angle >> thin >> min_bead >> min_feat >> split >> add >> max_bead >> wall0 >> dist_count >> step >>
        filter_dist >> allowed_dev >> hole_comp >> nholes;
    std::vector<int> hole_indices(nholes);
    for (size_t i = 0; i < nholes; ++i) ps >> hole_indices[i];

    // WallToolPaths.cpp:503-517. makeStrategy takes the angle as a float (BeadingStrategyFactory.hpp:21);
    // WallToolPaths.cpp:455 holds the float deg2rad result in a double.
    const float transitioning_angle = float(bits_to_double(angle));
    const auto  beading_strat       = BeadingStrategyFactory::makeStrategy(coord_t(bw0), coord_t(bwx), coord_t(wtl), transitioning_angle, thin != 0,
                                                                            coord_t(min_bead), coord_t(min_feat), bits_to_double(split),
                                                                            bits_to_double(add), coord_t(max_bead), coord_t(wall0), dist_count);
    // WallToolPaths.cpp:520-532
    SkeletalTrapezoidation wall_maker(c.polys, *beading_strat, beading_strat->getTransitioningAngle(), coord_t(step), coord_t(filter_dist),
                                      coord_t(allowed_dev), coord_t(wtl), hole_comp != 0, hole_indices);
    std::vector<VariableWidthLines> toolpaths;
    wall_maker.generateToolpaths(toolpaths);

    printf("%s\n%s\npolys %zu\n", c.head.c_str(), c.params.c_str(), c.polys.size());
    for (const std::string &l : c.poly_lines) printf("%s\n", l.c_str());
    size_t n = 0;
    for (const VariableWidthLines &ls : toolpaths) n += ls.size();
    printf("lines %zu\n", n);
    for (const VariableWidthLines &ls : toolpaths)
        for (const ExtrusionLine &l : ls) {
            printf("l %zu %d %d %zu", l.inset_idx, int(l.is_odd), int(l.is_closed), l.junctions.size());
            for (const ExtrusionJunction &j : l.junctions)
                printf(" %lld %lld %lld %zu", (long long) j.p.x(), (long long) j.p.y(), (long long) j.w, j.perimeter_index);
            printf("\n");
        }
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: gen <cases.txt>\n");
        return 1;
    }
    std::ifstream     in(argv[1]);
    std::string       line;
    std::vector<Case> cases;
    while (std::getline(in, line)) {
        if (line.rfind("ARAC ", 0) == 0) line = line.substr(5);
        if (line.rfind("case ", 0) == 0) {
            cases.emplace_back();
            cases.back().head = line;
        } else if (line.rfind("params ", 0) == 0 && !cases.empty()) {
            cases.back().params = line;
        } else if (line.rfind("poly ", 0) == 0 && !cases.empty()) {
            cases.back().poly_lines.push_back(line);
            std::istringstream ls(line);
            std::string        tag;
            size_t             np;
            ls >> tag >> np;
            Polygon p;
            for (size_t i = 0; i < np; ++i) {
                long long x, y;
                ls >> x >> y;
                p.points.emplace_back(coord_t(x), coord_t(y));
            }
            cases.back().polys.push_back(std::move(p));
        }
    }
    for (const Case &c : cases) run(c);
    fprintf(stderr, "%zu cases\n", cases.size());
    return 0;
}
