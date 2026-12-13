// Vectors for tests/mesh_boolean_mc_debug_output_native_parity.rs (R1053): MeshBoolean.cpp's
// mcDebugOutput (604-649), the engine's own compiled function (exported by libslic3r_core): the
// callback MeshBoolean.cpp 658 registers with mcDebugMessageCallback. It writes the message and
// then its source, type and severity to the log, each as a record of severity debug; a value
// that is none of the cases of a switch writes nothing.
//
// The generator calls it with every combination of seven source values, seven type values and
// eight severity values (the enumerators of mcut.h 311-346, zero, sums of two enumerators, the
// IGNORE bits and the ALL wildcards), ids from a generator and messages that cycle through a list
// (empty, one character, mcut's own texts, per cent signs, a tab, two lines, UTF-8, a trailing
// blank, 300 characters), and catches the records in a boost.log sink of its own. The engine
// starts with the level "error" (Log.cpp 105-119), at which a debug record is not written at
// all: the generator sets the level "debug" first (set_logging_level(4), Log.cpp 64-67).
//
// Lines: "C source type id severity length message" (the message as hex bytes, "-" when empty),
// "G n" the number of records, then n lines "L level text" (the record's severity as
// boost::log::trivial numbers it, trace 0 to fatal 5, and its text as hex bytes).
//
// Build with the generator recipe (slicer_cli's compile flags and its link line in place of
// main.cpp.o) plus -I references/BambuStudio/src/mcut/include and
// -DMCUT_WITH_COMPUTE_HELPER_THREADPOOL=1 (the engine's mcut flags).
// Run: <binary> > vectors.txt
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include <boost/log/core.hpp>
#include <boost/log/sinks/basic_sink_backend.hpp>
#include <boost/log/sinks/sync_frontend.hpp>
#include <boost/log/trivial.hpp>
#include <boost/smart_ptr/make_shared.hpp>

#include "mcut/mcut.h"

namespace Slic3r { namespace MeshBoolean { namespace mcut {
MCAPI_ATTR void MCAPI_CALL mcDebugOutput(McDebugSource source, McDebugType type, unsigned int id, McDebugSeverity severity, size_t length, const char *message, const void *userParam);
}}} // namespace Slic3r::MeshBoolean::mcut
namespace Slic3r {
// Log.hpp 38
void set_logging_level(unsigned int level);
} // namespace Slic3r

static std::vector<std::pair<int, std::string>> g_records;

struct Capture : boost::log::sinks::basic_formatted_sink_backend<char, boost::log::sinks::synchronized_feeding>
{
    void consume(const boost::log::record_view &rec, const string_type &text)
    {
        auto level = rec[boost::log::trivial::severity];
        g_records.emplace_back(level.empty() ? -1 : int(level.get()), text);
    }
};

static void hex(const std::string &s)
{
    if (s.empty()) {
        std::printf("-");
        return;
    }
    for (unsigned char c : s) std::printf("%02x", c);
}

static uint64_t g_state = 0x9E3779B97F4A7C15ull;
static uint32_t xs()
{
    g_state = g_state * 6364136223846793005ull + 1442695040888963407ull;
    return uint32_t(g_state >> 33);
}

int main()
{
    boost::log::core::get()->add_sink(boost::make_shared<boost::log::sinks::synchronous_sink<Capture>>());
    Slic3r::set_logging_level(4);

    const uint32_t sources[7]    = { 0u, MC_DEBUG_SOURCE_API, MC_DEBUG_SOURCE_KERNEL, 3u, MC_DEBUG_SOURCE_FRONTEND, MC_DEBUG_SOURCE_IGNORE, MC_DEBUG_SOURCE_ALL };
    const uint32_t types[7]      = { 0u, MC_DEBUG_TYPE_ERROR, MC_DEBUG_TYPE_DEPRECATED_BEHAVIOR, 3u, MC_DEBUG_TYPE_OTHER, MC_DEBUG_TYPE_IGNORE, MC_DEBUG_TYPE_ALL };
    const uint32_t severities[8] = { 0u, MC_DEBUG_SEVERITY_HIGH, MC_DEBUG_SEVERITY_MEDIUM, 3u, MC_DEBUG_SEVERITY_LOW, MC_DEBUG_SEVERITY_NOTIFICATION, 16u, MC_DEBUG_SEVERITY_ALL };
    std::vector<std::string> messages = {
        "",
        "x",
        "Mesh BVHs do not overlap.",
        "invalid face-size for face - 7 (size = 2)",
        "100 % of %d faces, %s and %% and %1%",
        "a tab\tin the text",
        "two\nlines",
        "caf\xc3\xa9 \xe2\x82\xac 5",
        "a blank at the end ",
        std::string(300, 'm'),
    };
    const uint32_t ids[6] = { 0u, 1u, 7u, 2147483647u, 2147483648u, 4294967295u };

    int n = 0;
    for (uint32_t source : sources)
        for (uint32_t type : types)
            for (uint32_t severity : severities) {
                const std::string &message = messages[size_t(n) % messages.size()];
                const uint32_t     id      = n % 5 == 0 ? ids[size_t(n / 5) % 6] : xs();
                // the length is not read by the function: the message's, zero or any number
                const size_t length = n % 3 == 0 ? message.size() : n % 3 == 1 ? 0 : size_t(xs());
                g_records.clear();
                Slic3r::MeshBoolean::mcut::mcDebugOutput(McDebugSource(source), McDebugType(type), id, McDebugSeverity(severity), length, message.c_str(), nullptr);
                std::printf("C %u %u %u %u %zu ", source, type, id, severity, length);
                hex(message);
                std::printf("\nG %zu\n", g_records.size());
                for (const auto &r : g_records) {
                    std::printf("L %d ", r.first);
                    hex(r.second);
                    std::printf("\n");
                }
                ++n;
            }
    return 0;
}
