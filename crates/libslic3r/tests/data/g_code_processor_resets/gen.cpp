// Generator of the vectors of tests/g_code_processor_resets_native_parity.rs: what the reset() of six types of
// the pin's GCodeProcessor (references/BambuStudio/src/libslic3r/GCode) leaves: PrintEstimatedStatistics::Mode
// (GCodeProcessor.hpp:81-95), PrintEstimatedStatistics (:114-131; it resets copies of its modes, `for (auto m :
// modes)`, so the modes keep their values), GCodeProcessorResult::SettingsIds (:198-202),
// GCodeProcessor::CpColor (GCodeProcessor.cpp:240-244), GCodeProcessor::TimeMachine::State (:292-301) and
// GCodeProcessor::TimeMachine::CustomGCodeTime (:303-308), and GCodeProcessorResult (:1571-1615). Each case fills every member with values from an
// xorshift generator, prints them, calls reset() and prints them again.
//
// The members are private, so the header is read with `private` defined as `public`; the program links the
// engine's libslic3r. Build with the compile and link line of a libslic3r source of a built tree of the
// Bambu Studio engine (docs/building.md, -DENGINE=bambu: its defines and include directories, the override
// layer libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG, the forced include of
// cgal_54_compat.hpp, then libslic3r_core and the libraries it links), then:
//   ./gen > vectors.txt
//
// A float is the 8 hexadecimal digits of its bits, a double the 16 of its; strings hex (`-` when empty);
// lists `n` then the items; maps `n` then key value. One case per line, `<kind> <members> -> <members after>`:
//   mode   <time> <prepare_time> <custom_gcode_times: n (type t1 t2)> <moves_times: n (type t)>
//          <roles_times: n (role t)> <layers_times: n t> <preview_layers_times: n t>
//          (custom G-code types are 0, ColorChange, only)
//   stats  <volumes_per_color_change: n d> <model, wipe tower, support, total volumes per extruder, flush,
//          load time and unload time per filament: 7 maps n (k d)> <used_filaments_per_role: n (role d d)>
//          <for each of the two modes: time prepare_time layers_times(n t)> <total_flush_filament_changes>
//          <total_filament_changes>
//   ids    <print> <filament: n s> <printer>
//   cp     <counter> <current>
//   state  <feedrate> <safe_feedrate> <axis_feedrate 4 d> <abs_axis_feedrate 4 d> <enter_direction 3> <exit_direction 3>
//   cgt    <needed> <cache> <times: n (type t)>
//   result <GCodeProcessorResult members: list sizes, the three areas (doubles), flags, printable height, settings ids,
//          the four filament vectors, spiral vase layers, layer_filaments (sorted), filament_change_count_map, more
//          list sizes, and three members reset leaves (filament_vitrification_temperature, limit_filament_maps,
//          initial_layer_time)>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#define private public
#define protected public
#include "libslic3r/GCode/GCodeProcessor.hpp"
#undef private
#undef protected

using namespace Slic3r;

static uint64_t s = 0x2E5E71048ABCDEF1ull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
static float rf() { return float(int(rnd() % 20001) - 10000) / 64.0f; }
static double rd() { return double(int64_t(rnd() % 2000001) - 1000000) / 1024.0; }
static void pf(float f) { unsigned u; memcpy(&u, &f, 4); printf(" %08x", u); }
static void pd(double d) { unsigned long long u; memcpy(&u, &d, 8); printf(" %016llx", u); }
static void ps(const std::string &v)
{
    if (v.empty()) { printf(" -"); return; }
    printf(" ");
    for (unsigned char c : v) printf("%02x", c);
}
static size_t rn() { return rnd() % 4; }
static int ri() { return int(rnd() % 21) - 5; }

using Stats = PrintEstimatedStatistics;

static void fill(Stats::Mode &m, bool lists)
{
    m.time = rf();
    m.prepare_time = rf();
    m.layers_times.assign(rn(), 0.f);
    for (float &v : m.layers_times) v = rf();
    if (!lists) return;
    m.custom_gcode_times.assign(rn(), {CustomGCode::ColorChange, {0.f, 0.f}});
    for (auto &v : m.custom_gcode_times) v.second = {rf(), rf()};
    m.moves_times.assign(rn(), {EMoveType::Noop, 0.f});
    for (auto &v : m.moves_times) v = {EMoveType(rnd() % 11), rf()};
    m.roles_times.assign(rn(), {erNone, 0.f});
    for (auto &v : m.roles_times) v = {ExtrusionRole(rnd() % 21), rf()};
    m.preview_layers_times.assign(rn(), 0.f);
    for (float &v : m.preview_layers_times) v = rf();
}

static void print(const Stats::Mode &m)
{
    pf(m.time); pf(m.prepare_time);
    printf(" %zu", m.custom_gcode_times.size());
    for (const auto &v : m.custom_gcode_times) { printf(" %d", int(v.first)); pf(v.second.first); pf(v.second.second); }
    printf(" %zu", m.moves_times.size());
    for (const auto &v : m.moves_times) { printf(" %d", int(v.first)); pf(v.second); }
    printf(" %zu", m.roles_times.size());
    for (const auto &v : m.roles_times) { printf(" %d", int(v.first)); pf(v.second); }
    printf(" %zu", m.layers_times.size());
    for (float v : m.layers_times) pf(v);
    printf(" %zu", m.preview_layers_times.size());
    for (float v : m.preview_layers_times) pf(v);
}

static void print_map(const std::map<size_t, double> &m)
{
    printf(" %zu", m.size());
    for (const auto &kv : m) { printf(" %zu", kv.first); pd(kv.second); }
}

static void print(const Stats &st)
{
    printf(" %zu", st.volumes_per_color_change.size());
    for (double v : st.volumes_per_color_change) pd(v);
    for (const auto *m : {&st.model_volumes_per_extruder, &st.wipe_tower_volumes_per_extruder, &st.support_volumes_per_extruder,
                          &st.total_volumes_per_extruder, &st.flush_per_filament, &st.load_time_per_filament,
                          &st.unload_time_per_filament})
        print_map(*m);
    printf(" %zu", st.used_filaments_per_role.size());
    for (const auto &kv : st.used_filaments_per_role) { printf(" %d", int(kv.first)); pd(kv.second.first); pd(kv.second.second); }
    for (const auto &m : st.modes) {
        pf(m.time); pf(m.prepare_time);
        printf(" %zu", m.layers_times.size());
        for (float v : m.layers_times) pf(v);
    }
    printf(" %u %u", st.total_flush_filament_changes, st.total_filament_changes);
}

int main()
{
    for (int k = 0; k < 100; ++k) {
        Stats::Mode m;
        fill(m, true);
        printf("mode"); print(m); printf(" ->"); m.reset(); print(m); printf("\n");
    }
    for (int k = 0; k < 100; ++k) {
        Stats st;
        st.volumes_per_color_change.assign(rn(), 0.);
        for (double &v : st.volumes_per_color_change) v = rd();
        for (auto *m : {&st.model_volumes_per_extruder, &st.wipe_tower_volumes_per_extruder, &st.support_volumes_per_extruder,
                        &st.total_volumes_per_extruder, &st.flush_per_filament, &st.load_time_per_filament, &st.unload_time_per_filament})
            for (size_t i = 0, n = rn(); i < n; ++i) (*m)[rnd() % 6] = rd();
        for (size_t i = 0, n = rn(); i < n; ++i) st.used_filaments_per_role[ExtrusionRole(rnd() % 21)] = {rd(), rd()};
        for (auto &m : st.modes) fill(m, false);
        st.total_flush_filament_changes = unsigned(rnd() % 50);
        st.total_filament_changes = unsigned(rnd() % 50);
        printf("stats"); print(st); printf(" ->"); st.reset(); print(st); printf("\n");
    }
    for (int k = 0; k < 50; ++k) {
        GCodeProcessorResult::SettingsIds ids;
        ids.print = rnd() % 3 ? "GP" + std::to_string(rnd() % 100) : "";
        ids.filament.assign(rn(), "");
        for (std::string &f : ids.filament) f = "GF" + std::to_string(rnd() % 100);
        ids.printer = rnd() % 3 ? "GM" + std::to_string(rnd() % 100) : "";
        auto out = [&ids]() { ps(ids.print); printf(" %zu", ids.filament.size()); for (auto &f : ids.filament) ps(f); ps(ids.printer); };
        printf("ids"); out(); printf(" ->"); ids.reset(); out(); printf("\n");
    }
    for (int k = 0; k < 30; ++k) {
        GCodeProcessor::CpColor cp;
        cp.counter = (unsigned char) (rnd() % 256);
        cp.current = (unsigned char) (rnd() % 256);
        printf("cp %d %d ->", int(cp.counter), int(cp.current)); cp.reset(); printf(" %d %d\n", int(cp.counter), int(cp.current));
    }
    for (int k = 0; k < 50; ++k) {
        GCodeProcessor::TimeMachine::State st;
        st.feedrate = rf(); st.safe_feedrate = rf();
        for (double &v : st.axis_feedrate) v = rd();
        for (double &v : st.abs_axis_feedrate) v = rd();
        st.enter_direction = Vec3f(rf(), rf(), rf());
        st.exit_direction = Vec3f(rf(), rf(), rf());
        auto out = [&st]() {
            pf(st.feedrate); pf(st.safe_feedrate);
            for (double v : st.axis_feedrate) pd(v);
            for (double v : st.abs_axis_feedrate) pd(v);
            for (int i = 0; i < 3; ++i) pf(st.enter_direction[i]);
            for (int i = 0; i < 3; ++i) pf(st.exit_direction[i]);
        };
        printf("state"); out(); printf(" ->"); st.reset(); out(); printf("\n");
    }
    for (int k = 0; k < 50; ++k) {
        GCodeProcessor::TimeMachine::CustomGCodeTime t;
        t.needed = rnd() % 2;
        t.cache = rf();
        t.times.assign(rn(), {CustomGCode::ColorChange, 0.f});
        for (auto &v : t.times) v.second = rf();
        auto out = [&t]() { printf(" %d", int(t.needed)); pf(t.cache); printf(" %zu", t.times.size()); for (auto &v : t.times) { printf(" %d", int(v.first)); pf(v.second); } };
        printf("cgt"); out(); printf(" ->"); t.reset(); out(); printf("\n");
    }
    // GCodeProcessorResult::reset (GCodeProcessor.cpp:1571-1615): every member it touches filled, and three it
    // does not (filament_vitrification_temperature, limit_filament_maps, initial_layer_time), then reset.
    for (int k = 0; k < 60; ++k) {
        GCodeProcessorResult r;
        r.moves.assign(rn(), GCodeProcessorResult::MoveVertex());
        r.lines_ends.assign(rn(), size_t(7));
        for (auto *a : {&r.printable_area, &r.bed_exclude_area, &r.wrapping_exclude_area}) {
            a->clear();
            for (size_t i = 0, n = rn(); i < n; ++i) a->push_back(Vec2d(rd(), rd()));
        }
        r.toolpath_outside = rnd() % 2; r.is_helio_gcode = rnd() % 2; r.label_object_enabled = rnd() % 2;
        r.support_material_on_wipe_tower = rnd() % 2; r.long_retraction_when_cut = rnd() % 2;
        r.timelapse_warning_code = int(rnd() % 9); r.support_traditional_timelapse = rnd() % 2; r.printable_height = rf();
        r.settings_ids.print = "GP1"; r.settings_ids.filament = {"GF1"}; r.settings_ids.printer = "GM1";
        r.filaments_count = size_t(rnd() % 5);
        r.extruder_colors.assign(rn(), "#FF0000");
        r.filament_diameters.assign(rn(), rf()); r.required_nozzle_HRC.assign(rn(), ri());
        r.filament_densities.assign(rn(), rf()); r.filament_costs.assign(rn(), rf());
        r.custom_gcode_per_print_z.assign(rn(), CustomGCode::Item());
        r.spiral_vase_layers.clear();
        for (size_t i = 0, n = rn(); i < n; ++i) r.spiral_vase_layers.push_back({rf(), {size_t(rnd() % 9), size_t(rnd() % 9)}});
        r.layer_filaments.clear();
        for (size_t i = 0, n = rn(); i < n; ++i) r.layer_filaments[{unsigned(i), unsigned(rnd() % 4)}] = {{ri(), ri()}};
        r.filament_change_count_map.clear();
        for (size_t i = 0, n = rn(); i < n; ++i) r.filament_change_count_map[{ri(), ri()}] = ri();
        r.filament_change_sequence.assign(rn(), 3u); r.nozzle_change_sequence.assign(rn(), 1u); r.optimal_assignment.assign(rn(), 2);
        r.pause_printing.assign(rn(), GCodeProcessorResult::PausePrintInfo());
        r.skippable_part_time.clear();
        for (size_t i = 0, n = rn(); i < n; ++i) r.skippable_part_time[SkipType(i)] = rf();
        r.warnings.assign(rn(), GCodeProcessorResult::SliceWarning());
        r.used_mixed_filaments.assign(rn(), 4u); r.directly_used_filaments.assign(rn(), 5u);
        r.filament_vitrification_temperature.assign(rn(), 55); r.limit_filament_maps.assign(rn(), 1); r.initial_layer_time = rf();
        auto out = [&r]() {
            printf(" %zu %zu", r.moves.size(), r.lines_ends.size());
            for (auto *a : {&r.printable_area, &r.bed_exclude_area, &r.wrapping_exclude_area}) {
                printf(" %zu", a->size());
                for (const Vec2d &p : *a) { pd(p.x()); pd(p.y()); }
            }
            printf(" %d %d %d %d %d %d %d", int(r.toolpath_outside), int(r.is_helio_gcode), int(r.label_object_enabled),
                   int(r.support_material_on_wipe_tower), int(r.long_retraction_when_cut), r.timelapse_warning_code,
                   int(r.support_traditional_timelapse));
            pf(r.printable_height);
            ps(r.settings_ids.print); printf(" %zu", r.settings_ids.filament.size()); ps(r.settings_ids.printer);
            printf(" %zu %zu", r.filaments_count, r.extruder_colors.size());
            printf(" %zu", r.filament_diameters.size()); for (float v : r.filament_diameters) pf(v);
            printf(" %zu", r.required_nozzle_HRC.size()); for (int v : r.required_nozzle_HRC) printf(" %d", v);
            printf(" %zu", r.filament_densities.size()); for (float v : r.filament_densities) pf(v);
            printf(" %zu", r.filament_costs.size()); for (float v : r.filament_costs) pf(v);
            printf(" %zu %zu", r.custom_gcode_per_print_z.size(), r.spiral_vase_layers.size());
            for (const auto &v : r.spiral_vase_layers) { pf(v.first); printf(" %zu %zu", v.second.first, v.second.second); }
            std::vector<std::pair<std::vector<unsigned int>, std::vector<std::pair<int, int>>>> lf(r.layer_filaments.begin(), r.layer_filaments.end());
            std::sort(lf.begin(), lf.end());
            printf(" %zu", lf.size());
            for (const auto &kv : lf) {
                printf(" %zu", kv.first.size()); for (unsigned v : kv.first) printf(" %u", v);
                printf(" %zu", kv.second.size()); for (const auto &p : kv.second) printf(" %d %d", p.first, p.second);
            }
            printf(" %zu", r.filament_change_count_map.size());
            for (const auto &kv : r.filament_change_count_map) printf(" %d %d %d", kv.first.first, kv.first.second, kv.second);
            printf(" %zu %zu %zu %zu", r.filament_change_sequence.size(), r.nozzle_change_sequence.size(), r.optimal_assignment.size(),
                   r.pause_printing.size());
            printf(" %zu %zu %zu %zu", r.skippable_part_time.size(), r.warnings.size(), r.used_mixed_filaments.size(),
                   r.directly_used_filaments.size());
            printf(" %zu %zu", r.filament_vitrification_temperature.size(), r.limit_filament_maps.size());
            pf(r.initial_layer_time);
        };
        printf("result"); out(); printf(" ->"); r.reset(); out(); printf("\n");
    }
    return 0;
}
