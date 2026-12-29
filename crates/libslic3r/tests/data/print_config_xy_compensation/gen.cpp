// R1051 OBJECT_CONFIG_XY_COMPENSATION_PIN / REGION_CONFIG_INFILL_COMBINATION: what the pin leaves in
// PrintObjectConfig::xy_hole_compensation, PrintObjectConfig::xy_contour_compensation (PrintConfig.hpp 1106-1107)
// and PrintRegionConfig::infill_combination (PrintConfig.hpp 1214) after a settings loader's calls:
// ConfigBase::set_deserialize_nothrow on a DynamicPrintConfig (Config.cpp 606-622; what load_from_json calls per
// key), then StaticPrintConfig::apply(dynamic, true) into fresh structs. One line per case:
//   C <n> {<key> <value as hex, "-" when empty>}*n | <outcome per step: T set, F refused, X threw> <hole %a>
//   <contour %a> <infill_combination 0|1>
// Built with slicer_cli's compile flags (build-bambu/CMakeFiles/slicer_cli.dir/flags.make) and its link line with
// this file in place of main.cpp.o, against the pinned libslic3r; run as `gen > vectors.txt`.
#include <cstdio>
#include <string>
#include <vector>

#include "libslic3r/PrintConfig.hpp"

using namespace Slic3r;

static std::string hex(const std::string &s)
{
    if (s.empty()) return "-";
    static const char *digits = "0123456789abcdef";
    std::string out;
    for (unsigned char c : s) { out += digits[c >> 4]; out += digits[c & 15]; }
    return out;
}

static void run(const std::vector<std::pair<std::string, std::string>> &steps)
{
    DynamicPrintConfig dynamic;
    ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Enable);
    std::string outcome;
    std::printf("C %zu", steps.size());
    for (const auto &step : steps) {
        std::printf(" %s %s", step.first.c_str(), hex(step.second).c_str());
        try {
            outcome += dynamic.set_deserialize_nothrow(step.first, step.second, substitutions, false) ? 'T' : 'F';
        } catch (const std::exception &) {
            outcome += 'X';
        }
    }
    PrintObjectConfig object;
    PrintRegionConfig region;
    object.apply(dynamic, true);
    region.apply(dynamic, true);
    std::printf(" | %s %a %a %d\n", outcome.c_str(), object.xy_hole_compensation.value,
                object.xy_contour_compensation.value, region.infill_combination.value ? 1 : 0);
}

int main()
{
    const std::vector<std::string> keys = {"xy_hole_compensation", "xy_contour_compensation", "xy_size_compensation",
                                           "infill_combination"};
    const std::vector<std::string> values = {
        "0", "1", "0.1", "-0.05", "+0.2", " 0.3", "0.3 ", "\t2", "2\n", "0.1mm", ".5", "5.", "-.5e1", "+.5", "1e-2",
        "1E2", "1e", "1e+", "0.1e-1x", "abc", "", " ", "-", "+", "- 1", "0x1p-3", "0X1.8p1", "0x10", "1,2", "0.1,0.2",
        "0.1%", "true", "false", "01", "10", "1.0", "0.0", "-0", "-0.0", "3.14159265358979323846", "1e400", "-1e400",
        "1e-400", "0.000000000000000000001", "123456789012345678901234567890", "1.2.3", "1..2", "..", "e5", "1d5",
        "1f", "0.30000000000000004", "0.1e1", "1e0", "00.25", "0.25;", "\"0.4\"", "0,4", "1 2", "2147483648", "1.",
        "on", "off", "yes", "no", "True", "1 ", " 1", "11", "00", "0 ", "1\n"};
    // Every key with every value, from the defaults.
    for (const std::string &key : keys)
        for (const std::string &value : values)
            run({{key, value}});
    // Two and three calls on one config: a later call starts from what the earlier one left.
    unsigned long long seed = 0x1051b;
    auto next = [&seed]() { seed = seed * 6364136223846793005ULL + 1442695040888963407ULL; return (unsigned)(seed >> 33); };
    for (int i = 0; i < 600; ++i) {
        std::vector<std::pair<std::string, std::string>> steps;
        const int n = 2 + int(next() % 2);
        for (int k = 0; k < n; ++k) {
            const std::string &key = keys[next() % keys.size()];
            steps.emplace_back(key, values[next() % values.size()]);
        }
        run(steps);
    }
    return 0;
}
