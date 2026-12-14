// Generator of the vectors of tests/g_code_processor_commands_native_parity.rs: GCodeProcessor's handlers of
// M132, M140, M190, M191, M622, M623, M702 and SYNC at the pin (references/BambuStudio/src/libslic3r/GCode):
// process_M132 (GCodeProcessor.cpp:5544-5560), process_M140 (:5576-5581), process_M190 (:5583-5588),
// process_M191 (:5590-5597), process_M622 (:5776-5785), process_M623 (:5787-5791), process_M702 (:5874-5887)
// and process_SYNC (:5890-5906), each reached through process_buffer (:2785-2791); and
// enable_stealth_time_estimator (:2548-2551), is_stealth_time_estimator_enabled and
// enable_machine_envelope_processing (GCodeProcessor.hpp:1304-1307); and process_M106 (:5487-5508) and process_M107
// (:5510-5518) over fan programs; process_T (:5909-5917, 5960-5984), process_M1020 (:5919-5958) and
// process_filament_change (:6054-6125) over tool programs.
//
// The members are private, so the header is read with `private` defined as `public`; the program links the
// engine's libslic3r. Build with the compile and link line of a libslic3r source of a built tree of the
// Bambu Studio engine (docs/building.md, -DENGINE=bambu: its defines and include directories, the override
// layer libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG, the forced include of
// cgal_54_compat.hpp, then libslic3r_core and the libraries it links), then:
//   ./gen > vectors.txt
//
// Every case is a new GCodeProcessor: stealth estimation and envelope processing set, extruder_unloaded and
// the filament unload time set, then one process_buffer of 1-8 lines from a fixed pool. Floats are the 8
// hexadecimal digits of their bits, the origin's doubles the 16 of theirs. One case per line:
//   case <stealth> <envelope> <unloaded> <unload time> <hex program>
//     -> <is_stealth_time_estimator_enabled> <machine_envelope_processing_enabled> <m_highest_bed_temp>
//        <m_measure_g29_time> <m_origin x y z e> <extruder_unloaded>, then per machine the additional time
//        buffer: <n> <role> <time>...
//   fan <hex program> -> <m_fan_speed> <m_additional_fan_speed>
//   tool <filaments> <flavor> <n map> <map>... <hotend as extruder> <extruder_unloaded> <load> <unload> <extruder change>
//        <hex program> -> <m_extruder_id> <n> <m_filament_id>... <n> <m_last_filament_id>... <extruder_unloaded>
//        <load_time_per_filament: n (k d)...> <unload_time_per_filament> <total_filament_changes>
//        <total_flush_filament_changes> <per machine additional time buffer> <m_cp_color.current>
//        <moves: n (type extruder_id cp_color_id)...> <per machine blocks: n (move_id role move_type layer_id skippable)...>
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

#include <boost/log/core.hpp>

using namespace Slic3r;

static uint64_t s = 0x9C0DE1048C0FFEEDull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
static unsigned fb(float f) { unsigned u; memcpy(&u, &f, 4); return u; }
static unsigned long long db(double d) { unsigned long long u; memcpy(&u, &d, 8); return u; }

static std::string hex(const std::string &v)
{
    if (v.empty()) return "-";
    std::string r;
    char b[3];
    for (unsigned char c : v) { snprintf(b, sizeof(b), "%02x", c); r += b; }
    return r;
}

int main()
{
    // The invalid tool commands log errors on stdout; the vectors keep only the cases.
    boost::log::core::get()->set_logging_enabled(false);
    const char *pool[] = {
        "M140 S60", "M140 S59.9", "M140 S-5", "M140", "M140 S100.999", "M190 S70.5", "M190 S0", "M190 S65",
        "M622 J1", "M622 J0.5", "M622 J1.49", "M622 J0.49", "M622 J2", "M622", "M623",
        "G92 X10 Y20 Z5 E3", "G92 X-2.5", "G92 E0", "M132 X", "M132 Y Z", "M132 E", "M132 X Y Z E", "M132",
        "M191 S35", "M191 S41", "M191 S40", "M191", "SYNC T2.5", "SYNC T3 R0", "SYNC T1 R1", "SYNC R0", "SYNC T0.75 R2",
        "M702", "M702 C", "G1 X5 Y5 F3000", "G28",
    };
    const size_t n_pool = sizeof(pool) / sizeof(pool[0]);
    for (int k = 0; k < 600; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        bool stealth = rnd() % 2, envelope = rnd() % 2, unloaded = rnd() % 2;
        float unload_time = float(rnd() % 40) * 0.25f;
        p->enable_stealth_time_estimator(stealth);
        p->enable_machine_envelope_processing(envelope);
        p->m_time_processor.extruder_unloaded = unloaded;
        p->m_time_processor.filament_unload_times = unload_time;
        std::string program;
        for (size_t i = 0, n = 1 + rnd() % 8; i < n; ++i) program += std::string(pool[rnd() % n_pool]) + "\n";
        p->process_buffer(program);
        printf("case %d %d %d %08x %s -> %d %d %d %d %016llx %016llx %016llx %016llx %d", int(stealth), int(envelope), int(unloaded),
               fb(unload_time), hex(program).c_str(), int(p->is_stealth_time_estimator_enabled()),
               int(p->m_time_processor.machine_envelope_processing_enabled), p->m_highest_bed_temp, int(p->m_measure_g29_time),
               db(p->m_origin[0]), db(p->m_origin[1]), db(p->m_origin[2]), db(p->m_origin[3]),
               int(p->m_time_processor.extruder_unloaded));
        // With fewer than two planner blocks, simulate_st_synchronize keeps its time in the machine's
        // additional time buffer (TimeMachine::calculate_time, :444-452).
        for (size_t i = 0; i < 2; ++i) {
            const auto &buffer = p->m_time_processor.machines[i].m_additional_time_buffer;
            printf(" %zu", buffer.size());
            for (const auto &b : buffer) printf(" %d %08x", int(b.first), fb(b.second));
        }
        printf("\n");
    }
    // process_M106 (:5487-5508) and process_M107 (:5510-5518): `line.has('P')` finds a bare P; programs of 1-5 fan
    // lines, then the part and auxiliary fan speeds.
    const char *fans[] = {"M106", "M106 S128", "M106 P", "M106 P S100", "M106 P1 S200", "M106 P2 S50", "M106 P10 S10",
                          "M106 P3 S20", "M107", "M107 P", "M107 P1", "M107 P2", "M107 P10", "M106 P2", "M106 S77 ; P2",
                          "M106 PX S9", "M107 P3"};
    for (int k = 0; k < 300; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        std::string program;
        for (size_t i = 0, n = 1 + rnd() % 5; i < n; ++i) program += std::string(fans[rnd() % 17]) + "\n";
        p->process_buffer(program);
        printf("fan %s -> %08x %08x\n", hex(program).c_str(), fb(p->m_fan_speed), fb(p->m_additional_fan_speed));
    }
    // process_T (:5909-5917, :5960-5984), process_M1020 and process_filament_change (:6054-6125) on a processor
    // whose nozzle group comes from ensure_nozzle_group_result (:5993-6052), as for an imported G-code: 2-4
    // filaments, a filament map of 1s and 2s (or none), the change times, a flavor, extruder_unloaded and
    // m_handle_hotend_as_extruder set; programs of 1-6 tool commands. Flavors: 0 MarlinLegacy, 1 MarlinFirmware,
    // 2 RepRapFirmware, 3 RepRapSprinter.
    const GCodeFlavor flavors[] = {gcfMarlinLegacy, gcfMarlinFirmware, gcfRepRapFirmware, gcfRepRapSprinter};
    const char *tools[] = {"T0", "T1", "T2", "T3", "T255", "T1000", "Tx", "T-1", "T0 H1", "T1 H0", "M1020 S1", "M1020 S0",
                           "T9", "M1020 S2 H1", "T1 H5", "M1020", "T", "T2 H0"};
    for (int k = 0; k < 400; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        size_t n = 2 + rnd() % 3;
        int fl = int(rnd() % 4);
        p->m_result.filaments_count = n;
        p->m_filament_maps.clear();
        if (rnd() % 3) for (size_t i = 0; i < n; ++i) p->m_filament_maps.push_back(1 + int(rnd() % 2));
        p->m_flavor = flavors[fl];
        p->m_handle_hotend_as_extruder = rnd() % 2;
        p->m_time_processor.extruder_unloaded = rnd() % 2;
        p->m_time_processor.filament_load_times = float(rnd() % 40) * 0.25f;
        p->m_time_processor.filament_unload_times = float(rnd() % 40) * 0.25f;
        p->m_time_processor.extruder_change_times = float(rnd() % 40) * 0.25f;
        p->ensure_nozzle_group_result(int(n));
        std::string program;
        for (size_t i = 0, m = 1 + rnd() % 6; i < m; ++i) program += std::string(tools[rnd() % 18]) + "\n";
        printf("tool %zu %d %zu", n, fl, p->m_filament_maps.size());
        for (int v : p->m_filament_maps) printf(" %d", v);
        printf(" %d %d %08x %08x %08x %s ->", int(p->m_handle_hotend_as_extruder), int(p->m_time_processor.extruder_unloaded),
               fb(p->m_time_processor.filament_load_times), fb(p->m_time_processor.filament_unload_times),
               fb(p->m_time_processor.extruder_change_times), hex(program).c_str());
        p->process_buffer(program);
        const auto &st = p->m_result.print_statistics;
        printf(" %d %zu", int(p->m_extruder_id), p->m_filament_id.size());
        for (unsigned char v : p->m_filament_id) printf(" %d", int(v));
        printf(" %zu", p->m_last_filament_id.size());
        for (unsigned char v : p->m_last_filament_id) printf(" %d", int(v));
        printf(" %d", int(p->m_time_processor.extruder_unloaded));
        for (const auto *m : {&st.load_time_per_filament, &st.unload_time_per_filament}) {
            printf(" %zu", m->size());
            for (const auto &kv : *m) { unsigned long long u; memcpy(&u, &kv.second, 8); printf(" %zu %016llx", kv.first, u); }
        }
        printf(" %u %u", st.total_filament_changes, st.total_flush_filament_changes);
        for (size_t i = 0; i < 2; ++i) {
            const auto &buffer = p->m_time_processor.machines[i].m_additional_time_buffer;
            printf(" %zu", buffer.size());
            for (const auto &b : buffer) printf(" %d %08x", int(b.first), fb(b.second));
        }
        // the tool change moves and their time blocks (:6130-6160), and the current color
        printf(" %d %zu", int(p->m_cp_color.current), p->m_result.moves.size());
        for (const auto &mv : p->m_result.moves) printf(" %d %d %d", int(mv.type), int(mv.extruder_id), int(mv.cp_color_id));
        for (size_t i = 0; i < 2; ++i) {
            const auto &blocks = p->m_time_processor.machines[i].blocks;
            printf(" %zu", blocks.size());
            for (const auto &b : blocks) printf(" %u %d %d %u %d", b.move_id, int(b.role), int(b.move_type), b.layer_id, int(b.skippable_type));
        }
        printf("\n");
    }
    return 0;
}
