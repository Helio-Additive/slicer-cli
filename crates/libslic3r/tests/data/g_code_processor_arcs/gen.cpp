// The pin's GCodeProcessor::process_G2_G3 arc interpolation (GCodeProcessor.cpp 4945-4967, called at 5001; the
// offsets of store_move_vertex 6164-6173): every move's interpolation points of a program of arcs (CW and CCW, a
// centre that sends the arc the long way round as a turned prime tower's do, a full circle, a radius under
// DRAW_ARC_TOLERANCE, a helix, R and P forms), on the full print config's defaults; with each move's
// is_arc_move_with_interpolation_points and volumetric_rate. Floats as their bits.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
using namespace Slic3r;

static uint32_t fb(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }

static const char *PROG =
    "G28\n"
    "M83\n"
    "G1 Z0.3 F600\n"
    "G1 X20 Y20 F12000\n"
    "; FEATURE: Inner wall\n"
    "G2 X40 Y20 I10 J0 E1.2 F3000\n"
    "G3 X20 Y20 I-10 J0 E1.2\n"
    "G2 X20 Y20 I5 J5 E2\n"
    "G1 X150 Y240 F12000\n"
    "; FEATURE: Prime tower\n"
    "G3  X168.669 Y222.374   I19.307 J15.530 E0.1712\n"
    "G3  X165.474 Y239.816   I-16.423 J18.639 E0.1732\n"
    "G2 X165.48 Y239.816 I0.004 J0 E0.01\n"
    "G3 X175.474 Y239.816 I5 J0 Z0.8 E1\n"
    "G2 X185 Y230 R10 E0.8\n"
    "G2 X185 Y230 I3 J4 P1 E1.5\n"
    "G2 X190 Y230 I3 J4 P2 E1.5\n"
    "G1 X100 Y100 F12000\n";

int main() {
    FullPrintConfig config;
    GCodeProcessor p;
    p.reset();
    p.apply_config(config);
    p.process_buffer(PROG);
    p.finalize(false);
    const auto &moves = p.get_result().moves;
    printf("moves %zu\n", moves.size());
    for (size_t i = 0; i < moves.size(); ++i) {
        const auto &mv = moves[i];
        printf("mv %zu %d %d %08x %zu", i, (int)mv.type, mv.is_arc_move_with_interpolation_points() ? 1 : 0, fb(mv.volumetric_rate()),
               mv.interpolation_points.size());
        for (const Vec3f &q : mv.interpolation_points) printf(" %08x %08x %08x", fb(q.x()), fb(q.y()), fb(q.z()));
        printf("\n");
    }
    return 0;
}
