// Generator of the vectors of tests/command_processor_native_parity.rs: the command trie of the pin's
// GCodeProcessor (references/BambuStudio/src/libslic3r/GCode): CommandProcessor::register_command
// (GCodeProcessor.cpp:192-212) and CommandProcessor::process_comand (:214-233), with early-quit nodes.
//
// The program links the engine's libslic3r. Build with the compile and link line of a libslic3r source of a
// built tree of the Bambu Studio engine (docs/building.md, -DENGINE=bambu: its defines and include directories,
// the override layer libslic3r/bambustudio before the pin, -std=c++17 -O3 -DNDEBUG, the forced include of
// cgal_54_compat.hpp, then libslic3r_core and the libraries it links), then:
//   ./gen > vectors.txt
//
// Each case registers a random subset of a command pool (each spelling once, handler = its index in the pool,
// early quit random), then asks for 12 commands; a query's result is the handler that ran, -1 when
// process_comand returned false. One case per line:
//   case <n> (<pool index> <early_quit>)... | <query> <handler>...       (queries as hex)
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "libslic3r/GCode/GCodeProcessor.hpp"

using namespace Slic3r;

static uint64_t s = 0xC0331048D00DFEEDull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }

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
    const std::vector<std::string> pool = {"G1", "G10", "G11", "M1", "M10", "M104", "M1040", "T", "SYNC", "M62", "M622", "M623", "G", "M", "G2", "G28"};
    const char alphabet[] = "GMT0124SYNC";
    GCodeReader::GCodeLine line;
    for (int k = 0; k < 400; ++k) {
        CommandProcessor cp;
        int fired = -1;
        printf("case");
        std::vector<std::pair<size_t, bool>> registered;
        for (size_t i = 0; i < pool.size(); ++i)
            if (rnd() % 2) registered.push_back({i, rnd() % 4 == 0});
        printf(" %zu", registered.size());
        for (const auto &[i, early] : registered) {
            printf(" %zu %d", i, int(early));
            cp.register_command(pool[i], [&fired, i = i](const GCodeReader::GCodeLine &) { fired = int(i); }, early);
        }
        printf(" |");
        for (int q = 0; q < 12; ++q) {
            std::string cmd;
            if (rnd() % 2)
                cmd = pool[rnd() % pool.size()] + (rnd() % 3 ? std::string() : std::string(1, alphabet[rnd() % 11]));
            else
                for (size_t j = 0, n = rnd() % 6; j < n; ++j) cmd += alphabet[rnd() % 11];
            fired = -1;
            bool done = cp.process_comand(cmd, line);
            printf(" %s %d", hex(cmd).c_str(), done ? fired : -1);
        }
        printf("\n");
    }
    return 0;
}
