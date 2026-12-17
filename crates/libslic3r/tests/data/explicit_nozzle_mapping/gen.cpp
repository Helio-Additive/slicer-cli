// The pin's explicit nozzle-map derivation (main.cpp apply_explicit_nozzle_mapping, 1023-1107)
// over 120 typed map snapshots: writes derivation.jsonl. Compile with slicer_cli's compile flags
// (build-bambu/CMakeFiles/slicer_cli.dir/flags.make, plus -I<repository root>) and link with its
// link line in place of main.cpp.o.
// main.cpp 1023–1107. Query actual typed map application for each input.
#define main slicer_reference_main
#include "main.cpp"
#undef main

int main()
{
    using namespace Slic3r;
    struct Input { const char *map, *nozzle, *physical, *diameter, *capacity; };
    for (const Input &input : std::vector<Input>{
        {"1,1", "0,1", "0,1", "0.4,0.6", "1,1"},
        {"2,2", "1,0", "0,1", "0.4,0.6", "1,1"},
        {"1,2,2", "2,0,2", "2,0", "0.4,0.6", "2,1"},
        {"2,1", "1,0", "1,0", "0.4,0.6", "1,1"},
        {"1,1", "0,0", "0,1", "0.4,0.6", "1,1"},
        {"1", "1", "0,1", "0.4,0.6", "1,1"},
        {"1,2", "0,1", "0,1", "0.4", "2"},
        {"1,2", "0", "0,1", "0.4,0.6", "1,1"},
        {"1,2", "0,1", "0", "0.4,0.6", "1,1"},
        {"1,2", "0,1", "0,0", "0.4,0.6", "1,1"},
        {"1,2", "0,7", "0,1", "0.4,0.6", "1,1"},
        {nullptr, "0,1", "0,1", "0.4,0.6", "1,1"},
        {"1,1", nullptr, "0,1", "0.4,0.6", "1,1"},
        {"1,1", "0,1", nullptr, "0.4,0.6", "1,1"},
        {"1,1", "0,1", "0,1", nullptr, "1,1"}}) {
        for (bool explicit_map : {false, true}) {
            for (const char *mode : {"Manual", "Nozzle Manual", "Auto For Flush", "Auto For Quality"}) {
                DynamicPrintConfig cfg;
                cfg.set_deserialize_strict("filament_map_mode", mode);
                nlohmann::json initial, result;
                for (const auto &[key, value] : std::vector<std::pair<std::string, const char*>>{
                        {"filament_map",input.map}, {"filament_nozzle_map",input.nozzle},
                        {"physical_extruder_map",input.physical}, {"nozzle_diameter",input.diameter},
                        {"extruder_max_nozzle_count",input.capacity}, {"filament_map_2","9"}}) {
                    if (value) { initial[key] = value; cfg.set_deserialize_strict(key,value); }
                }
                const bool applied = apply_explicit_nozzle_mapping(cfg, explicit_map, false);
                for (const std::string key : {"filament_map_mode", "filament_map", "filament_map_2", "filament_nozzle_map"})
                    if (const ConfigOption *o = cfg.option(key)) result[key] = o->serialize();
                std::cout << nlohmann::json({{"input",initial},{"mode",mode},{"explicit",explicit_map},{"applied",applied},{"result",result}}).dump() << '\n';
            }
        }
    }
}
