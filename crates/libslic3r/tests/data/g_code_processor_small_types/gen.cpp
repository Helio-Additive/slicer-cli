// Generator of the vectors of tests/g_code_processor_small_types_native_parity.rs: the small types of the pin's
// GCodeProcessor (references/BambuStudio/src/libslic3r/GCode): GCodeProcessor::SeamsDetector (activate,
// get_first_vertex, set_first_vertex, is_active, has_first_vertex; GCodeProcessor.hpp:1043-1063),
// ExtruderPreHeating::ExtruderUsageBlcok (initialize_step_1/2/3 and reset; :416-447), FilamentPrintableResult
// (has_value and reset; :163-174, GCodeProcessor.cpp:181-185) and
// GCodeProcessor::TimeMachine::merge_adjacent_addtional_time_blocks (GCodeProcessor.cpp:423-442),
// GCodeCheckResult::reset (GCodeProcessor.hpp:156-160), GCodeProcessor::set_skippable_type (GCodeProcessor.cpp:
// 6234-6246), GCodeProcessor::set_extrusion_role (:6223-6232) and FilamentVariantRows::value_at
// (GCodeProcessor.hpp:791-794), TimeMachine::handle_time_block (GCodeProcessor.cpp:416-421) and
// TimeMachine::reset (:312-336).
//
// The members are private, so the header is read with `private` defined as `public`; the program links the
// engine's libslic3r. Build with the compile and link line of a libslic3r source of a built tree of the
// Bambu Studio engine (docs/building.md, -DENGINE=bambu: its defines and include directories, the override
// layer libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG, the forced include of
// cgal_54_compat.hpp, then libslic3r_core and the libraries it links), then:
//   ./gen > vectors.txt
//
// Floats are the 8 hexadecimal digits of their bits. One case per line:
//   seam <ops> -> <state after each op>      ops: `a0`/`a1` activate(false/true), `s<x>,<y>,<z>` set_first_vertex;
//                                            state: <is_active><has_first_vertex>[,<x>,<y>,<z>]
//   usage <ops> -> <fields after each op>    ops: `1,<e>,<s>,<f>,<n>`, `2,<p>`, `3,<e>,<f>,<p>,<n>`, `r` (reset);
//                                            fields: extruder_id,start_id,end_id,start_filament,end_filament,
//                                            start_nozzle_id,end_nozzle_id,post_extrusion_start_id,post_extrusion_end_id,
//                                            ignore_cooling_before_tower
//   printable <n> <filament>... <hex plate name> -> <has_value> | after reset: <has_value> <n> <hex plate name>
//   merge <n> <role> <time>... -> <n> <role> <time>...
//   check <error_code> <area map> <height map> -> the same after reset   (maps: n (extruder n (filament object)...)...)
//   skip <m_skippable> <hex type> -> <m_skippable_type>
//   role <role>... -> <m_extrusion_role after each set_extrusion_role>
//   vat <row> <n> <int>... <n> <float>... -> <value_at<int>> <value_at<float>>
//   tblock (<skippable type> <move id> <distance> <acceleration> <entry> <cruise> <exit> <time> <machine>)...
//          -> <skippable part time of each of the 4 types, `-` when absent> <time[0] time[1] of each of the 4 moves>
//   tmreset <members> -> <members after reset>   (scalars, list sizes, curr.feedrate, prev.safe_feedrate,
//          gcode_time needed and cache, the 11 move and 22 role times)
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

static uint64_t s = 0x51DE1048BEEFF00Dull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
static unsigned fb(float f) { unsigned u; memcpy(&u, &f, 4); return u; }
static float rf() { return float(int(rnd() % 20001) - 10000) / 64.0f; }
static int ri() { return int(rnd() % 21) - 5; }
static float rpos_block() { return float(rnd() % 40000) * 0.5f; }

static std::string hex(const std::string &v)
{
    if (v.empty()) return "-";
    std::string r;
    char b[3];
    for (unsigned char c : v) { snprintf(b, sizeof(b), "%02x", c); r += b; }
    return r;
}

static void usage_fields(const ExtruderPreHeating::ExtruderUsageBlcok &u)
{
    printf("%d,%u,%u,%d,%d,%d,%d,%u,%u,%d", u.extruder_id, u.start_id, u.end_id, u.start_filament, u.end_filament,
           u.start_nozzle_id, u.end_nozzle_id, u.post_extrusion_start_id, u.post_extrusion_end_id, int(u.ignore_cooling_before_tower));
}

int main()
{
    for (int k = 0; k < 300; ++k) {
        GCodeProcessor::SeamsDetector d;
        std::string ops, states;
        for (size_t i = 0, n = 1 + rnd() % 8; i < n; ++i) {
            char buf[64];
            if (rnd() % 2) {
                bool a = rnd() % 2;
                d.activate(a);
                snprintf(buf, sizeof(buf), "a%d", int(a));
            } else {
                Vec3f v(rf(), rf(), rf());
                d.set_first_vertex(v);
                snprintf(buf, sizeof(buf), "s%08x,%08x,%08x", fb(v.x()), fb(v.y()), fb(v.z()));
            }
            ops += (ops.empty() ? "" : " ") + std::string(buf);
            std::optional<Vec3f> f = d.get_first_vertex();
            snprintf(buf, sizeof(buf), "%d%d", int(d.is_active()), int(d.has_first_vertex()));
            std::string st(buf);
            if (f) {
                snprintf(buf, sizeof(buf), ",%08x,%08x,%08x", fb(f->x()), fb(f->y()), fb(f->z()));
                st += buf;
            }
            states += (states.empty() ? "" : " ") + st;
        }
        printf("seam %s -> %s\n", ops.c_str(), states.c_str());
    }
    for (int k = 0; k < 300; ++k) {
        ExtruderPreHeating::ExtruderUsageBlcok u;
        u.ignore_cooling_before_tower = rnd() % 2;
        printf("usage %d", int(u.ignore_cooling_before_tower));
        std::vector<std::string> ops;
        std::vector<ExtruderPreHeating::ExtruderUsageBlcok> after;
        for (size_t i = 0, n = 1 + rnd() % 6; i < n; ++i) {
            char buf[96];
            switch (rnd() % 4) {
            case 0: { int a = ri(), b = ri(), c = ri(), d = ri(); u.initialize_step_1(a, b, c, d); snprintf(buf, sizeof(buf), "1,%d,%d,%d,%d", a, b, c, d); break; }
            case 1: { int a = ri(); u.initialize_step_2(a); snprintf(buf, sizeof(buf), "2,%d", a); break; }
            case 2: { int a = ri(), b = ri(), c = ri(), d = ri(); u.initialize_step_3(a, b, c, d); snprintf(buf, sizeof(buf), "3,%d,%d,%d,%d", a, b, c, d); break; }
            default: u.reset(); snprintf(buf, sizeof(buf), "r"); break;
            }
            ops.push_back(buf);
            after.push_back(u);
        }
        for (const std::string &o : ops) printf(" %s", o.c_str());
        printf(" ->");
        for (const auto &a : after) { printf(" "); usage_fields(a); }
        printf("\n");
    }
    for (int k = 0; k < 60; ++k) {
        FilamentPrintableResult r;
        r.conflict_filament.assign(rnd() % 4, 0);
        for (int &f : r.conflict_filament) f = ri();
        r.plate_name = rnd() % 3 ? "Plate " + std::to_string(rnd() % 9) : "";
        printf("printable %zu", r.conflict_filament.size());
        for (int f : r.conflict_filament) printf(" %d", f);
        printf(" %s -> %d |", hex(r.plate_name).c_str(), int(r.has_value()));
        r.reset();
        printf(" %d %zu %s\n", int(r.has_value()), r.conflict_filament.size(), hex(r.plate_name).c_str());
    }
    for (int k = 0; k < 300; ++k) {
        GCodeProcessor::TimeMachine::AdditionalBuffer buffer(rnd() % 7);
        for (auto &b : buffer) b = { ExtrusionRole(rnd() % 3 == 0 ? erFlush : (rnd() % 2 ? erNone : erPerimeter)), float(rnd() % 400) / 16.0f };
        printf("merge %zu", buffer.size());
        for (const auto &b : buffer) printf(" %d %08x", int(b.first), fb(b.second));
        GCodeProcessor::TimeMachine machine;
        GCodeProcessor::TimeMachine::AdditionalBuffer merged = machine.merge_adjacent_addtional_time_blocks(buffer);
        printf(" -> %zu", merged.size());
        for (const auto &b : merged) printf(" %d %08x", int(b.first), fb(b.second));
        printf("\n");
    }
    // GCodeCheckResult::reset (GCodeProcessor.hpp:156-160): the error code and both error maps filled, then reset.
    for (int k = 0; k < 60; ++k) {
        GCodeCheckResult r;
        r.error_code = int(rnd() % 4096);
        for (auto *m : {&r.print_area_error_infos, &r.print_height_error_infos})
            for (size_t i = 0, n = rnd() % 3; i < n; ++i) {
                auto &v = (*m)[int(rnd() % 3)];
                for (size_t j = 0, nj = 1 + rnd() % 3; j < nj; ++j) v.push_back({ri(), ri()});
            }
        auto out = [&r]() {
            printf(" %d", r.error_code);
            for (auto *m : {&r.print_area_error_infos, &r.print_height_error_infos}) {
                printf(" %zu", m->size());
                for (const auto &kv : *m) {
                    printf(" %d %zu", kv.first, kv.second.size());
                    for (const auto &p : kv.second) printf(" %d %d", p.first, p.second);
                }
            }
        };
        printf("check"); out(); printf(" ->"); r.reset(); out(); printf("\n");
    }
    // set_skippable_type (GCodeProcessor.cpp:6234-6246) with m_skippable on and off; set_extrusion_role
    // (:6223-6232) over runs of roles (floating vertical shell becomes solid infill).
    const char *skip_types[] = {"timelapse", "head_wrap_detect", "", "other", "Timelapse", "timelapse ", "head_wrap"};
    for (int k = 0; k < 100; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        bool skippable = rnd() % 2;
        const char *type = skip_types[rnd() % 7];
        p->m_skippable = skippable;
        p->set_skippable_type(type);
        printf("skip %d %s -> %d\n", int(skippable), hex(type).c_str(), int(p->m_skippable_type));
    }
    for (int k = 0; k < 100; ++k) {
        std::unique_ptr<GCodeProcessor> p(new GCodeProcessor());
        std::vector<int> roles(1 + rnd() % 6);
        for (int &r : roles) r = int(rnd() % 22);
        printf("role");
        for (int r : roles) printf(" %d", r);
        printf(" ->");
        for (int r : roles) {
            p->set_extrusion_role(ExtrusionRole(r));
            printf(" %d", int(p->m_extrusion_role));
        }
        printf("\n");
    }
    // FilamentVariantRows::value_at (GCodeProcessor.hpp:791-794) for int and float rows.
    for (int k = 0; k < 100; ++k) {
        std::vector<int> iv(rnd() % 4);
        for (int &v : iv) v = ri();
        std::vector<float> fv(rnd() % 4);
        for (float &v : fv) v = rf();
        int row = int(rnd() % 6) - 1;
        printf("vat %d %zu", row, iv.size());
        for (int v : iv) printf(" %d", v);
        printf(" %zu", fv.size());
        for (float v : fv) printf(" %08x", fb(v));
        printf(" -> %d %08x\n", GCodeProcessor::FilamentVariantRows::value_at<int>(iv, row),
               fb(GCodeProcessor::FilamentVariantRows::value_at<float>(fv, row)));
    }
    // TimeMachine::handle_time_block (GCodeProcessor.cpp:416-421): runs of 1-5 blocks (skippable type, move id,
    // distance, acceleration, feed rates; the trapezoid calculated) handled into a result of four moves, with a
    // time and a machine index; the skippable part times (by type) and every move's two times after the run.
    for (int k = 0; k < 150; ++k) {
        GCodeProcessorResult result;
        result.moves.assign(4, GCodeProcessorResult::MoveVertex());
        GCodeProcessor::TimeMachine machine;
        printf("tblock");
        for (size_t i = 0, n = 1 + rnd() % 5; i < n; ++i) {
            GCodeProcessor::TimeBlock b;
            b.skippable_type = SkipType(rnd() % 4);
            b.move_id = unsigned(rnd() % 4);
            b.distance = rpos_block();
            b.acceleration = 1.0f + rpos_block();
            b.feedrate_profile.cruise = 1.0f + rpos_block() * 0.01f;
            b.feedrate_profile.entry = std::min(b.feedrate_profile.cruise, rpos_block() * 0.01f);
            b.feedrate_profile.exit = std::min(b.feedrate_profile.cruise, rpos_block() * 0.01f);
            b.calculate_trapezoid();
            float time = rpos_block();
            int idx = int(rnd() % 2);
            printf(" %d %u %08x %08x %08x %08x %08x %08x %d", int(b.skippable_type), b.move_id, fb(b.distance), fb(b.acceleration),
                   fb(b.feedrate_profile.entry), fb(b.feedrate_profile.cruise), fb(b.feedrate_profile.exit), fb(time), idx);
            machine.handle_time_block(b, time, idx, result);
        }
        printf(" ->");
        for (int t = 0; t < 4; ++t) {
            auto it = result.skippable_part_time.find(SkipType(t));
            if (it == result.skippable_part_time.end()) printf(" -"); else printf(" %08x", fb(it->second));
        }
        for (const auto &m : result.moves) printf(" %08x %08x", fb(m.time[0]), fb(m.time[1]));
        printf("\n");
    }
    // TimeMachine::reset (GCodeProcessor.cpp:312-336): every member set, then reset.
    for (int k = 0; k < 60; ++k) {
        GCodeProcessor::TimeMachine m;
        m.enabled = rnd() % 2;
        m.acceleration = rf(); m.max_acceleration = rf(); m.retract_acceleration = rf(); m.max_retract_acceleration = rf();
        m.travel_acceleration = rf(); m.max_travel_acceleration = rf(); m.extrude_factor_override_percentage = rf();
        m.time = rf(); m.prepare_time = rf();
        m.stop_times.assign(rnd() % 3, {1u, 2.0f, 3u});
        m.pause_times.assign(rnd() % 3, {4u, 5.0f, 6u});
        m.curr.feedrate = rf(); m.prev.safe_feedrate = rf();
        m.gcode_time.needed = true; m.gcode_time.cache = rf();
        m.blocks.assign(rnd() % 3, GCodeProcessor::TimeBlock());
        m.g1_times_cache.assign(rnd() % 3, {7u, 8.0f});
        for (float &v : m.moves_time) v = rf();
        for (float &v : m.roles_time) v = rf();
        m.layers_time.assign(rnd() % 3, 1.5f);
        m.m_additional_time_buffer.assign(rnd() % 3, {erNone, 2.5f});
        auto out = [&m]() {
            printf(" %d %08x %08x %08x %08x %08x %08x %08x %08x %08x %zu %zu %08x %08x %d %08x %zu %zu", int(m.enabled), fb(m.acceleration),
                   fb(m.max_acceleration), fb(m.retract_acceleration), fb(m.max_retract_acceleration), fb(m.travel_acceleration),
                   fb(m.max_travel_acceleration), fb(m.extrude_factor_override_percentage), fb(m.time), fb(m.prepare_time),
                   m.stop_times.size(), m.pause_times.size(), fb(m.curr.feedrate), fb(m.prev.safe_feedrate), int(m.gcode_time.needed),
                   fb(m.gcode_time.cache), m.blocks.size(), m.g1_times_cache.size());
            for (float v : m.moves_time) printf(" %08x", fb(v));
            for (float v : m.roles_time) printf(" %08x", fb(v));
            printf(" %zu %zu", m.layers_time.size(), m.m_additional_time_buffer.size());
        };
        printf("tmreset"); out(); printf(" ->"); m.reset(); out(); printf("\n");
    }
    return 0;
}
