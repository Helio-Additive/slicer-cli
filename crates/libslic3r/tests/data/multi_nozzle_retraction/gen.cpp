// The pin's compute_filament_override_value for retraction_length (PrintConfig.cpp 10601-10635, with
// apply_multi_nozzle_retraction_length 10552-10571 in multi_nozzle_diameter_mode) over a few configurations: the
// machine's retraction_length rows, the filament rows (nil or set), filament_self_index and filament_diameter_map;
// prints the overridden retraction_length (or "unchanged").
// 7aff212 (PrintConfig.cpp 10993-11017, 11061-11083) takes the lengths from the rule set of the printer model in
// resources/info/multi_nozzle_rules.json, for the extruder type of each row's variant: there the configurations name the
// Bambu Lab H2D and a direct drive variant per row, and the argument is the resources folder. vectors_pin_56a57d0.txt is
// the output against the pin before (-DPIN_56A57D0).
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Utils.hpp"
#include <cstdio>
#include <string>
#include <vector>

using namespace Slic3r;

static void run(const char *name, bool mode, const std::string &machine, const std::string &filament,
                const std::string &self_index, const std::vector<std::string> &dia_map, const std::string &filament_map) {
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ConfigSubstitutionContext ctx(ForwardCompatibilitySubstitutionRule::Enable);
    config.set_deserialize("multi_nozzle_diameter_mode", mode ? "1" : "0", ctx);
    config.set_deserialize("filament_self_index", self_index, ctx);
    config.set_deserialize("filament_map", filament_map, ctx);
    config.option<ConfigOptionStrings>("filament_diameter_map", true)->values = dia_map;
    config.set_deserialize("retraction_length", machine, ctx);
#ifndef PIN_56A57D0
    config.option<ConfigOptionString>("printer_model", true)->value = "Bambu Lab H2D";
    config.option<ConfigOptionStrings>("filament_extruder_variant", true)->values =
        std::vector<std::string>(config.option<ConfigOptionInts>("filament_self_index")->values.size(), "Direct Drive Standard");
#endif
    ConfigOptionFloatsNullable old_machine;   // empty: differs from any result
    ConfigOptionFloatsNullable new_filament;
    new_filament.deserialize(filament);
    t_config_option_keys diff_keys;
    DynamicPrintConfig overrides;
    std::vector<int> f_map_indices;
    for (const std::string &m : std::vector<std::string>{}) (void)m;
    {
        const auto *fm = config.option<ConfigOptionInts>("filament_map");
        for (int v : fm->values) f_map_indices.push_back(v - 1);
    }
    compute_filament_override_value("retraction_length", &old_machine, config.option("retraction_length"), &new_filament,
                                    config, diff_keys, overrides, f_map_indices);
    const ConfigOption *out = overrides.option("retraction_length");
    printf("%s %s\n", name, out ? out->serialize().c_str() : "unchanged");
}

int main(int argc, char **argv) {
    if (argc > 1) set_resources_dir(argv[1]);
    run("off-nil", false, "0.8", "nil,nil", "1,2", {"0.4", "0.8"}, "1,1");
    run("d04-d08", true, "0.8", "nil,nil", "1,2", {"0.4", "0.8"}, "1,1");
    run("d02-d06", true, "0.8", "nil,nil", "1,2", {"0.2", "0.6"}, "1,1");
    run("d10", true, "0.8", "nil", "1", {"1.0"}, "1");
    run("listed", true, "0.8", "nil,nil", "1,2", {"0.4;0.6", "0.6"}, "1,1");
    run("empty", true, "0.8", "nil,nil", "1,2", {"", "0.8"}, "1,1");
    run("set-row", true, "0.8", "0.5,nil", "1,2", {"0.8", "0.8"}, "1,1");
    run("two-machines", true, "0.8,1.2", "nil,nil", "1,2", {"0.4", "0.6"}, "1,2");
    return 0;
}
