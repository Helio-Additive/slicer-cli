// Generator of the vectors of tests/g_code_processor_accessors_native_parity.rs: GCodeProcessor's machine
// accessors and the time of a planner block, at the pin (references/BambuStudio/src/libslic3r/GCode):
// get_xyz_max_jerk (GCodeProcessor.cpp:6302-6307, through the file-static get_option_value of nullable floats, :115-119),
// get/set_retract_acceleration (:6309-6323), get/set_acceleration (:6325-6339), get/set_travel_acceleration
// (:6341-6355), get_filament_load_time (:6357-6361), get_filament_unload_time (:6363-6367),
// get_extruder_change_time (:6369-6373), get_hotend_change_time (:6375-6378), Trapezoid::deceleration_time
// (:256-259), TimeBlock::time (:283-288, after TimeBlock::calculate_trapezoid, :266-281), and the time getters
// get_time, get_prepare_time, get_custom_gcode_times, get_moves_time, get_roles_time, get_layers_time
// (:2888-2942, 2977-2982), get_extruder_id, get_filament_id, get_last_filament_id (:6565-6594), set_xy_offset,
// detect_layer_based_on_tag and is_helio_gcode (GCodeProcessor.hpp:546, 1336-1341), and TimeProcessor::reset
// (GCodeProcessor.cpp:554-569).
//
// The members are private, so the header is read with `private` defined as `public`; the program links the
// engine's libslic3r. Build with the compile and link line of a libslic3r source of a built tree of the
// Bambu Studio engine (docs/building.md, -DENGINE=bambu: its defines and include directories, the override
// layer libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG, the forced include of
// cgal_54_compat.hpp, then libslic3r_core and the libraries it links), then:
//   ./gen > vectors.txt
// The vectors were made on macOS arm64 with Apple clang (-ffp-contract=on).
//
// Every case starts from a new GCodeProcessor. Floats are the 8 hexadecimal digits of their bits.
//   acc <mode> <max_acceleration> <max_retract_acceleration> <max_travel_acceleration> <value>
//       -> <acceleration, retract, travel of mode 0> <the same of mode 1>
//       (the maxima set on machine <mode>, then set_acceleration(mode, value),
//        set_retract_acceleration(mode, value), set_travel_acceleration(mode, value); the getters of both modes)
//   jerk <n x> <x>... <n y> <y>... <n z> <z>... -> <x y z of mode 0> <x y z of mode 1>
//   times <extruder_unloaded> <load> <unload> <extruder change> <hotend change> <extruder id>
//       -> <get_filament_load_time> <get_filament_unload_time> <get_extruder_change_time> <get_hotend_change_time>
//   dec <accelerate_until> <decelerate_after> <cruise_feedrate> <distance> <acceleration> -> <deceleration_time>
//   block <distance> <acceleration> <entry> <cruise> <exit> -> <accelerate_until> <decelerate_after> <cruise_feedrate> <time>
//   tget <per machine: time prepare_time n (type t)... 11 moves_time 22 roles_time n layers_time...>
//        -> <per mode: get_time get_prepare_time, get_custom_gcode_times without and with the remaining time
//            (n (type t remaining)...), get_moves_time, get_roles_time (n (index t)...), get_layers_time (n t...)>
//   ids <m_extruder_id> <n> <m_filament_id x n> <m_last_filament_id x n> <x> <y> <tag> <helio>
//       -> <get_extruder_id get_filament_id get_last_filament_id, without then with force_initialize>
//          <m_x_offset m_y_offset as doubles> <m_detect_layer_based_on_tag> <is_helio_gcode>
//   tpreset <extruder_unloaded> <envelope> <17 machine limit lists: n v...> <load unload extruder hotend times>
//           <per machine: enabled acceleration time> -> the same after TimeProcessor::reset
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#define private public
#define protected public
#include "libslic3r/GCode/GCodeProcessor.hpp"
#undef private
#undef protected

using namespace Slic3r;
using ETimeMode = PrintEstimatedStatistics::ETimeMode;

static uint64_t s = 0x6C0DE1048ACCE55Full;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
static unsigned fb(float f) { unsigned u; memcpy(&u, &f, 4); return u; }

// A float from a small set of kinds: zero, small and large, negative, fractional (all exact in float).
static float rf()
{
    switch (rnd() % 6) {
    case 0: return 0.0f;
    case 1: return float(rnd() % 100);
    case 2: return float(rnd() % 40000) * 0.5f;
    case 3: return -float(rnd() % 1000) * 0.25f;
    case 4: return float(int(rnd() % 2000000)) / 1024.0f;
    default: return float(1 + rnd() % 30000);
    }
}

static float rpos() { float f = rf(); return f < 0.0f ? -f : f; }

int main()
{
    for (int k = 0; k < 300; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        size_t mode = rnd() % 2;
        GCodeProcessor::TimeMachine &m = p->m_time_processor.machines[mode];
        m.max_acceleration = rnd() % 3 == 0 ? 0.0f : rpos();
        m.max_retract_acceleration = rnd() % 3 == 0 ? 0.0f : rpos();
        m.max_travel_acceleration = rnd() % 3 == 0 ? 0.0f : rpos();
        float value = rf();
        p->set_acceleration(ETimeMode(mode), value);
        p->set_retract_acceleration(ETimeMode(mode), value);
        p->set_travel_acceleration(ETimeMode(mode), value);
        printf("acc %zu %08x %08x %08x %08x ->", mode, fb(m.max_acceleration), fb(m.max_retract_acceleration),
               fb(m.max_travel_acceleration), fb(value));
        for (size_t i = 0; i < 2; ++i)
            printf(" %08x %08x %08x", fb(p->get_acceleration(ETimeMode(i))), fb(p->get_retract_acceleration(ETimeMode(i))),
                   fb(p->get_travel_acceleration(ETimeMode(i))));
        printf("\n");
    }
    for (int k = 0; k < 200; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        MachineEnvelopeConfig &ml = p->m_time_processor.machine_limits;
        printf("jerk");
        for (ConfigOptionFloatsNullable *o : {&ml.machine_max_jerk_x, &ml.machine_max_jerk_y, &ml.machine_max_jerk_z}) {
            o->values.assign(rnd() % 4, 0.0);
            for (double &v : o->values) v = double(rf());
            printf(" %zu", o->values.size());
            for (double v : o->values) printf(" %08x", fb(float(v)));
        }
        printf(" ->");
        for (size_t i = 0; i < 2; ++i) {
            Vec3f j = p->get_xyz_max_jerk(ETimeMode(i));
            printf(" %08x %08x %08x", fb(j.x()), fb(j.y()), fb(j.z()));
        }
        printf("\n");
    }
    for (int k = 0; k < 100; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        GCodeProcessor::TimeProcessor &t = p->m_time_processor;
        t.extruder_unloaded = rnd() % 2;
        t.filament_load_times = rpos();
        t.filament_unload_times = rpos();
        t.extruder_change_times = rpos();
        t.hotend_change_times = rpos();
        size_t id = rnd() % 4;
        printf("times %d %08x %08x %08x %08x %zu -> %08x %08x %08x %08x\n", int(t.extruder_unloaded), fb(t.filament_load_times),
               fb(t.filament_unload_times), fb(t.extruder_change_times), fb(t.hotend_change_times), id,
               fb(p->get_filament_load_time(id)), fb(p->get_filament_unload_time(id)), fb(p->get_extruder_change_time(id)),
               fb(p->get_hotend_change_time()));
    }
    for (int k = 0; k < 400; ++k) {
        GCodeProcessor::Trapezoid tz;
        tz.accelerate_until = rpos();
        tz.decelerate_after = tz.accelerate_until + rpos();
        tz.cruise_feedrate = rpos();
        float distance = tz.decelerate_after + rpos(), acceleration = rnd() % 8 == 0 ? 0.0f : rpos();
        printf("dec %08x %08x %08x %08x %08x -> %08x\n", fb(tz.accelerate_until), fb(tz.decelerate_after), fb(tz.cruise_feedrate),
               fb(distance), fb(acceleration), fb(tz.deceleration_time(distance, acceleration)));
    }
    for (int k = 0; k < 400; ++k) {
        GCodeProcessor::TimeBlock b;
        b.distance = rpos();
        b.acceleration = 1.0f + rpos();
        b.feedrate_profile.cruise = 1.0f + rpos() * 0.01f;
        b.feedrate_profile.entry = std::min(b.feedrate_profile.cruise, rpos() * 0.01f);
        b.feedrate_profile.exit = std::min(b.feedrate_profile.cruise, rpos() * 0.01f);
        b.calculate_trapezoid();
        printf("block %08x %08x %08x %08x %08x -> %08x %08x %08x %08x\n", fb(b.distance), fb(b.acceleration), fb(b.feedrate_profile.entry),
               fb(b.feedrate_profile.cruise), fb(b.feedrate_profile.exit), fb(b.trapezoid.accelerate_until),
               fb(b.trapezoid.decelerate_after), fb(b.trapezoid.cruise_feedrate), fb(b.time()));
    }
    // get_time, get_prepare_time (:2888-2896), get_custom_gcode_times (:2903-2916), get_moves_time (:2918-2929),
    // get_roles_time (:2931-2942) and get_layers_time (:2977-2982) of both modes, over machines whose times are set.
    for (int k = 0; k < 200; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        printf("tget");
        for (size_t i = 0; i < 2; ++i) {
            GCodeProcessor::TimeMachine &m = p->m_time_processor.machines[i];
            m.time = rpos();
            m.prepare_time = rpos();
            m.gcode_time.times.assign(rnd() % 4, {CustomGCode::ColorChange, 0.f});
            for (auto &t : m.gcode_time.times) t = {CustomGCode::Type(rnd() % 6), rpos()};
            for (float &v : m.moves_time) v = rnd() % 3 ? 0.0f : rf();
            for (float &v : m.roles_time) v = rnd() % 3 ? 0.0f : rf();
            m.layers_time.assign(rnd() % 4, 0.f);
            for (float &v : m.layers_time) v = rf();
            printf(" %08x %08x %zu", fb(m.time), fb(m.prepare_time), m.gcode_time.times.size());
            for (auto &t : m.gcode_time.times) printf(" %d %08x", int(t.first), fb(t.second));
            for (float v : m.moves_time) printf(" %08x", fb(v));
            for (float v : m.roles_time) printf(" %08x", fb(v));
            printf(" %zu", m.layers_time.size());
            for (float v : m.layers_time) printf(" %08x", fb(v));
        }
        printf(" ->");
        for (size_t i = 0; i < 2; ++i) {
            ETimeMode mode = ETimeMode(i);
            printf(" %08x %08x", fb(p->get_time(mode)), fb(p->get_prepare_time(mode)));
            for (bool remaining : {false, true}) {
                auto c = p->get_custom_gcode_times(mode, remaining);
                printf(" %zu", c.size());
                for (auto &t : c) printf(" %d %08x %08x", int(t.first), fb(t.second.first), fb(t.second.second));
            }
            auto mv = p->get_moves_time(mode);
            printf(" %zu", mv.size());
            for (auto &t : mv) printf(" %d %08x", int(t.first), fb(t.second));
            auto rl = p->get_roles_time(mode);
            printf(" %zu", rl.size());
            for (auto &t : rl) printf(" %d %08x", int(t.first), fb(t.second));
            auto ly = p->get_layers_time(mode);
            printf(" %zu", ly.size());
            for (float v : ly) printf(" %08x", fb(v));
        }
        printf("\n");
    }
    // get_extruder_id, get_filament_id, get_last_filament_id (:6565-6594) with and without force_initialize,
    // over extruder ids (255 is unset) and per-extruder filament ids (255 is unset); set_xy_offset,
    // detect_layer_based_on_tag and is_helio_gcode (GCodeProcessor.hpp:546, 1336-1341).
    for (int k = 0; k < 200; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        size_t n = 1 + rnd() % 3;
        p->m_filament_id.assign(n, 0);
        p->m_last_filament_id.assign(n, 0);
        for (unsigned char &v : p->m_filament_id) v = rnd() % 3 ? (unsigned char) (rnd() % 8) : 255;
        for (unsigned char &v : p->m_last_filament_id) v = rnd() % 3 ? (unsigned char) (rnd() % 8) : 255;
        p->m_extruder_id = rnd() % 4 ? (unsigned char) (rnd() % n) : 255;
        double x = double(int(rnd() % 2001) - 1000) / 8.0, y = double(int(rnd() % 2001) - 1000) / 8.0;
        bool tag = rnd() % 2, helio = rnd() % 2;
        p->set_xy_offset(x, y);
        p->detect_layer_based_on_tag(tag);
        p->m_is_helio_gcode = helio;
        unsigned long long xb, yb;
        memcpy(&xb, &p->m_x_offset, 8);
        memcpy(&yb, &p->m_y_offset, 8);
        printf("ids %d %zu", int(p->m_extruder_id), n);
        for (unsigned char v : p->m_filament_id) printf(" %d", int(v));
        for (unsigned char v : p->m_last_filament_id) printf(" %d", int(v));
        unsigned long long xi, yi;
        memcpy(&xi, &x, 8);
        memcpy(&yi, &y, 8);
        printf(" %016llx %016llx %d %d ->", xi, yi, int(tag), int(helio));
        for (bool force : {false, true})
            printf(" %d %d %d", p->get_extruder_id(force), p->get_filament_id(force), p->get_last_filament_id(force));
        printf(" %016llx %016llx %d %d\n", xb, yb, int(p->m_detect_layer_based_on_tag), int(p->is_helio_gcode()));
    }
    // TimeProcessor::reset (GCodeProcessor.cpp:554-569): every member set, then reset; machine_limits returns to
    // MachineEnvelopeConfig's defaults (its 17 vector options compared, as floats) and only machine 0 is enabled.
    for (int k = 0; k < 40; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        GCodeProcessor::TimeProcessor &t = p->m_time_processor;
        MachineEnvelopeConfig &ml = t.machine_limits;
        std::vector<ConfigOptionFloatsNullable *> opts = {&ml.machine_max_acceleration_x, &ml.machine_max_acceleration_y,
            &ml.machine_max_acceleration_z, &ml.machine_max_acceleration_e, &ml.machine_max_acceleration_extruding,
            &ml.machine_max_acceleration_retracting, &ml.machine_max_acceleration_travel, &ml.machine_max_speed_x,
            &ml.machine_max_speed_y, &ml.machine_max_speed_z, &ml.machine_max_speed_e, &ml.machine_max_jerk_x,
            &ml.machine_max_jerk_y, &ml.machine_max_jerk_z, &ml.machine_max_jerk_e, &ml.machine_min_extruding_rate,
            &ml.machine_min_travel_rate};
        t.extruder_unloaded = rnd() % 2;
        t.machine_envelope_processing_enabled = rnd() % 2;
        for (auto *o : opts) { o->values.assign(rnd() % 3, 0.0); for (double &v : o->values) v = double(rf()); }
        t.filament_load_times = rpos(); t.filament_unload_times = rpos(); t.extruder_change_times = rpos(); t.hotend_change_times = rpos();
        for (auto &m : t.machines) { m.enabled = rnd() % 2; m.acceleration = rf(); m.time = rf(); }
        auto out = [&]() {
            printf(" %d %d", int(t.extruder_unloaded), int(t.machine_envelope_processing_enabled));
            for (auto *o : opts) { printf(" %zu", o->values.size()); for (double v : o->values) printf(" %08x", fb(float(v))); }
            printf(" %08x %08x %08x %08x", fb(t.filament_load_times), fb(t.filament_unload_times), fb(t.extruder_change_times), fb(t.hotend_change_times));
            for (auto &m : t.machines) printf(" %d %08x %08x", int(m.enabled), fb(m.acceleration), fb(m.time));
        };
        printf("tpreset"); out(); printf(" ->"); t.reset(); out(); printf("\n");
    }
    return 0;
}
