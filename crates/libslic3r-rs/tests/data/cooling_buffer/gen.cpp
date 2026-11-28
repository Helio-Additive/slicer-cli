// Native vectors for the in-file test gcode::cooling::cooling_buffer::native_parity: the pin's static
// extruder_range_slow_down_proportional (lines 57-102) and extruder_range_slow_down_consistent_surface
// (lines 108-184) of GCode/CoolingBuffer.cpp over
// PerExtruderAdjustments of GCode/GCodeEditor.hpp, compiled with slicer_cli's flags, on deterministic
// layers of one to three extruders.
//
// Build: target/parity-tools/build.sh <this file> <output binary> (slicer_cli's compile flags from
// build-bambu/CMakeFiles/slicer_cli.dir/flags.make and its link line in place of main.cpp.o);
// run: <binary> | gzip -9n > vectors.txt.gz
// Format, one case per line, floats as 8 hex digits:
//   p <elapsed_time_total0> <elapsed_time_before_slowdown> <slow_down_layer_time> <k>
//     (<n> (<type> <length> <feedrate> <time> <time_max>)*n)*k
//   -> <returned total> (<time> <feedrate> <slowdown>)* over every line of every extruder
// and, after them,
//   s <time_stretch> <features> <k> (<slow_down_min_speed> <n> <n_lines_adjustable>
//     (<type> <feedrate> <adjustable_length> <adjustable_time> <adjustable_time_max> <non_adjustable_time>
//      <time>)*n)*k
//   -> <returned stretch> (<adjustable_time> <time> <feedrate> <slowdown>)* over every line
#include <cfloat>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "libslic3r/GCode/CoolingBuffer.cpp"

using namespace Slic3r;

static uint64_t g_state = 0xBF58476D1CE4E5B9ULL;
static uint64_t xs() {
    g_state ^= g_state << 13;
    g_state ^= g_state >> 7;
    g_state ^= g_state << 17;
    return g_state;
}
static float unitf() { return float(xs() >> 40) / float(1 << 24); }
static void pf(float v) { uint32_t u; std::memcpy(&u, &v, 4); std::printf(" %08x", u); }

int main() {
    for (int c = 0; c < 2000; ++c) {
        size_t k = 1 + xs() % 3;
        std::vector<PerExtruderAdjustments> adjs(k);
        float e0 = (xs() % 3 == 0) ? 0.f : unitf() * 5.f;
        float before = e0;
        for (PerExtruderAdjustments &adj : adjs) {
            size_t n = 1 + xs() % 12;
            for (size_t i = 0; i < n; ++i) {
                unsigned type = CoolingLine::TYPE_G1;
                if (xs() % 4 != 0) type |= CoolingLine::TYPE_ADJUSTABLE;
                if (xs() % 3 == 0) type |= CoolingLine::TYPE_EXTERNAL_PERIMETER;
                CoolingLine line(type, 0, 0);
                line.length = 0.1f + unitf() * 50.f;
                line.feedrate = 10.f + unitf() * 290.f;
                line.time = line.length / line.feedrate;
                line.time_max = (xs() % 25 == 0) ? FLT_MAX : line.time * (1.f + unitf() * 6.f);
                if (xs() % 10 == 0) line.time_max = line.time; // already at the minimum speed
                adj.lines.push_back(line);
            }
            before += adj.elapsed_time_total();
        }
        float target = before * (1.02f + unitf() * 2.f);
        std::printf("p"); pf(e0); pf(before); pf(target); std::printf(" %zu", k);
        for (const PerExtruderAdjustments &adj : adjs) {
            std::printf(" %zu", adj.lines.size());
            for (const CoolingLine &l : adj.lines) {
                std::printf(" %zu", l.type); pf(l.length); pf(l.feedrate); pf(l.time); pf(l.time_max);
            }
        }
        std::vector<PerExtruderAdjustments *> ptrs;
        for (PerExtruderAdjustments &adj : adjs) ptrs.push_back(&adj);
        float total = extruder_range_slow_down_proportional(ptrs.begin(), ptrs.end(), e0, before, target);
        std::printf(" ->"); pf(total);
        for (const PerExtruderAdjustments &adj : adjs)
            for (const CoolingLine &l : adj.lines) { pf(l.time); pf(l.feedrate); std::printf(" %d", int(l.slowdown)); }
        std::printf("\n");
    }
    for (int c = 0; c < 2000; ++c) {
        size_t k = 1 + xs() % 3;
        std::vector<PerExtruderAdjustments> adjs(k);
        float speeds[3] = {5.f + unitf() * 40.f, 0.f, 0.f};
        speeds[1] = (xs() % 3 == 0) ? speeds[0] : 5.f + unitf() * 40.f;
        speeds[2] = (xs() % 3 == 0) ? speeds[1] + 0.00005f : 5.f + unitf() * 40.f;
        float stretch = (xs() % 10 == 0) ? 0.f : unitf() * 20.f;
        unsigned features = unsigned(xs() % 4);
        for (size_t e = 0; e < k; ++e) {
            PerExtruderAdjustments &adj = adjs[e];
            adj.slow_down_min_speed = speeds[e];
            size_t n = 1 + xs() % 10;
            for (size_t i = 0; i < n; ++i) {
                unsigned type = CoolingLine::TYPE_G1;
                if (xs() % 5 != 0) type |= CoolingLine::TYPE_ADJUSTABLE;
                unsigned r = unsigned(xs() % 4);
                if (r == 0) type |= CoolingLine::TYPE_EXTERNAL_PERIMETER;
                else if (r == 1) type |= CoolingLine::TYPE_FIRST_INTERNAL_PERIMETER;
                CoolingLine line(type, 0, 0);
                line.feedrate = adj.slow_down_min_speed + unitf() * 250.f;
                line.adjustable_length = 0.1f + unitf() * 40.f;
                line.adjustable_time = line.adjustable_length / line.feedrate;
                line.adjustable_time_max = (xs() % 10 == 0) ? line.adjustable_time : line.adjustable_length / adj.slow_down_min_speed;
                line.non_adjustable_time = (xs() % 2) ? 0.f : unitf() * 0.5f;
                line.time = line.adjustable_time + line.non_adjustable_time;
                adj.lines.push_back(line);
            }
            adj.n_lines_adjustable = (xs() % 4 == 0) ? xs() % (n + 1) : n;
        }
        std::printf("s"); pf(stretch); std::printf(" %u %zu", features, k);
        for (const PerExtruderAdjustments &adj : adjs) {
            pf(adj.slow_down_min_speed); std::printf(" %zu %zu", adj.lines.size(), adj.n_lines_adjustable);
            for (const CoolingLine &l : adj.lines) {
                std::printf(" %zu", l.type); pf(l.feedrate); pf(l.adjustable_length); pf(l.adjustable_time);
                pf(l.adjustable_time_max); pf(l.non_adjustable_time); pf(l.time);
            }
        }
        std::vector<PerExtruderAdjustments *> ptrs;
        for (PerExtruderAdjustments &adj : adjs) ptrs.push_back(&adj);
        float rest = extruder_range_slow_down_consistent_surface(ptrs.begin(), ptrs.end(), stretch, AdjustableFeatureType(features));
        std::printf(" ->"); pf(rest);
        for (const PerExtruderAdjustments &adj : adjs)
            for (const CoolingLine &l : adj.lines) { pf(l.adjustable_time); pf(l.time); pf(l.feedrate); std::printf(" %d", int(l.slowdown)); }
        std::printf("\n");
    }
    return 0;
}
