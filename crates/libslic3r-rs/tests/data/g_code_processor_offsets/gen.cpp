// Generator of the vectors of tests/g_code_processor_offsets_native_parity.rs: the pin's
// GCodeProcessor::TimeProcessor::handle_offsets_of_first_process (GCodeProcessor.cpp:1307-1365) and
// handle_offsets_of_second_process (:1367-1378), which move the moves' gcode ids and the pre-heating blocks' ids by
// the lines the two passes of TimeProcessor::post_process insert, and GCodeProcessor::CachedPosition::reset
// (:228-232). Inputs come from an xorshift generator: sorted or unsorted offsets and moves, ids near UINT_MAX (the
// unsigned additions wrap) and (unsigned)-1 (which get_offset_before_line_id leaves alone).
//
// The two TimeProcessor members are private, so the header is read with `private` defined as `public`; the program
// links the engine's libslic3r. Build with the compile and link line of a libslic3r source of a built tree of the
// Bambu Studio engine (docs/building.md, -DENGINE=bambu: its defines and include directories, the override layer
// libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG, the forced include of cgal_54_compat.hpp, then
// libslic3r_core and the libraries it links), then:
//   ./gen | gzip -9n > vectors.txt.gz
//
// One case per line, every number decimal (unsigned 32-bit for ids):
//   first <offsets: n (line count)> <moves: n id> <filament blocks: n (f e z lower upper)>
//         <extruder blocks: n (start end post_start post_end)> <skippable: n (a b)> <start_end> <end_start>
//         -> <moves: n id> <filament blocks: n (lower upper)> <extruder blocks: n (4 ids)> <skippable: n (a b)>
//            <start_end> <end_start>
//   second <inserted lines: n (line count)> <moves: n id> -> <moves: n id>
//   cached <position 4 doubles as 16 hex digits> <feedrate float as 8 hex digits>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#define private public
#define protected public
#include "libslic3r/GCode/GCodeProcessor.hpp"
#undef private
#undef protected

using namespace Slic3r;

static uint64_t s = 0x0FF5E7B1050C0DE5ull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }

static unsigned rid(unsigned span)
{
    switch (rnd() % 16) {
    case 0: return 0xFFFFFFFFu;
    case 1: return 0xFFFFFFFFu - unsigned(rnd() % 50);
    case 2: return 0;
    default: return unsigned(rnd() % span);
    }
}

int main()
{
    using TP = GCodeProcessor::TimeProcessor;
    TP tp;
    for (int c = 0; c < 1500; ++c) {
        const unsigned span = 10 + unsigned(rnd() % 400);
        std::vector<std::pair<unsigned, unsigned>> offsets(rnd() % 12);
        for (auto &o : offsets) {
            o.first = unsigned(rnd() % span);
            o.second = (rnd() % 10 == 0) ? 0xFFFFFFF0u + unsigned(rnd() % 16) : unsigned(rnd() % 6);
        }
        if (rnd() % 4 != 0)
            std::sort(offsets.begin(), offsets.end(), [](auto &a, auto &b) { return a.first < b.first; });
        std::vector<GCodeProcessorResult::MoveVertex> moves(rnd() % 20);
        for (auto &m : moves) m.gcode_id = rid(span);
        if (rnd() % 4 != 0)
            std::sort(moves.begin(), moves.end(), [](auto &a, auto &b) { return a.gcode_id < b.gcode_id; });
        std::vector<ExtruderPreHeating::FilamentUsageBlock> fblocks;
        for (size_t i = 0, n = rnd() % 6; i < n; ++i)
            fblocks.emplace_back(int(rnd() % 4), int(rnd() % 2), int(rnd() % 3), rid(span), rid(span));
        std::vector<ExtruderPreHeating::ExtruderUsageBlcok> eblocks(rnd() % 5);
        for (auto &b : eblocks) {
            b.start_id = rid(span); b.end_id = rid(span);
            b.post_extrusion_start_id = rid(span); b.post_extrusion_end_id = rid(span);
        }
        std::vector<std::pair<unsigned, unsigned>> skippable(rnd() % 5);
        for (auto &k : skippable) { k.first = rid(span); k.second = rid(span); }
        unsigned start_end = rid(span), end_start = rid(span);

        printf("first %zu", offsets.size());
        for (auto &o : offsets) printf(" %u %u", o.first, o.second);
        printf(" %zu", moves.size());
        for (auto &m : moves) printf(" %u", m.gcode_id);
        printf(" %zu", fblocks.size());
        for (auto &b : fblocks) printf(" %d %d %d %u %u", b.filament_id, b.extruder_id, b.nozzle_id, b.lower_gcode_id, b.upper_gcode_id);
        printf(" %zu", eblocks.size());
        for (auto &b : eblocks) printf(" %u %u %u %u", b.start_id, b.end_id, b.post_extrusion_start_id, b.post_extrusion_end_id);
        printf(" %zu", skippable.size());
        for (auto &k : skippable) printf(" %u %u", k.first, k.second);
        printf(" %u %u ->", start_end, end_start);
        tp.handle_offsets_of_first_process(offsets, moves, fblocks, eblocks, skippable, start_end, end_start);
        printf(" %zu", moves.size());
        for (auto &m : moves) printf(" %u", m.gcode_id);
        printf(" %zu", fblocks.size());
        for (auto &b : fblocks) printf(" %u %u", b.lower_gcode_id, b.upper_gcode_id);
        printf(" %zu", eblocks.size());
        for (auto &b : eblocks) printf(" %u %u %u %u", b.start_id, b.end_id, b.post_extrusion_start_id, b.post_extrusion_end_id);
        printf(" %zu", skippable.size());
        for (auto &k : skippable) printf(" %u %u", k.first, k.second);
        printf(" %u %u\n", start_end, end_start);

        TP::InsertedLinesMap inserted;
        for (size_t i = 0, n = rnd() % 10; i < n; ++i) {
            auto &v = inserted[unsigned(rnd() % span)];
            for (size_t j = 0, k = 1 + rnd() % 4; j < k; ++j)
                v.emplace_back("M104 S" + std::to_string(rnd() % 300), TP::InsertLineType::PreHeating);
        }
        std::vector<GCodeProcessorResult::MoveVertex> moves2(rnd() % 20);
        for (auto &m : moves2) m.gcode_id = rid(span);
        if (rnd() % 4 != 0)
            std::sort(moves2.begin(), moves2.end(), [](auto &a, auto &b) { return a.gcode_id < b.gcode_id; });
        printf("second %zu", inserted.size());
        for (auto &kv : inserted) printf(" %u %zu", kv.first, kv.second.size());
        printf(" %zu", moves2.size());
        for (auto &m : moves2) printf(" %u", m.gcode_id);
        tp.handle_offsets_of_second_process(inserted, moves2);
        printf(" -> %zu", moves2.size());
        for (auto &m : moves2) printf(" %u", m.gcode_id);
        printf("\n");
    }
    for (int c = 0; c < 20; ++c) {
        GCodeProcessor::CachedPosition cp;
        for (auto &v : cp.position) v = double(int64_t(rnd() % 200001) - 100000) / 7.0;
        cp.feedrate = float(rnd() % 10000) / 3.0f;
        cp.reset();
        printf("cached");
        for (double v : cp.position) { uint64_t u; memcpy(&u, &v, 8); printf(" %016llx", (unsigned long long)u); }
        uint32_t f; memcpy(&f, &cp.feedrate, 4);
        printf(" %08x\n", f);
    }
    return 0;
}
