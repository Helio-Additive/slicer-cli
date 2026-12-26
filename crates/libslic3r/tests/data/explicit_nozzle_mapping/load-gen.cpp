// The pin's settings-file reader for the nozzle-map keys over sample.json: writes loaded.jsonl.
// Build as gen.cpp; run as load-gen sample.json.
// main.cpp 656–675, 714–902. Capture accepted physical-nozzle maps from
// the actual settings-file loader before any vector normalization or grouping.
#define main slicer_reference_main
#include "main.cpp"
#undef main

int main(int argc, char **argv)
{
    if (argc != 2) return 1;
    using Slic3r::ConfigOptionInts;
    using Slic3r::DynamicPrintConfig;
    const std::string path = argv[1];
    for (const auto& raw : std::vector<std::string>{
        "{}", R"({"filament_nozzle_map":null})", R"({"filament_nozzle_map":true})",
        R"({"filament_nozzle_map":""})", R"({"filament_nozzle_map":"nil"})",
        R"({"filament_nozzle_map":"1"})", R"({"filament_nozzle_map":" 0, +1 "})",
        R"({"filament_nozzle_map":"00,01"})", R"({"filament_nozzle_map":"0,1,"})",
        R"({"filament_nozzle_map":","})", R"({"filament_nozzle_map":"0,,1"})",
        R"({"filament_nozzle_map":"0,1.0"})", R"({"filament_nozzle_map":"-1,0"})",
        R"({"filament_nozzle_map":"0,1mm"})", R"({"filament_nozzle_map":"2147483648"})",
        R"({"filament_nozzle_map":0})", R"({"filament_nozzle_map":1.0})",
        R"({"filament_nozzle_map":1.5})", R"({"filament_nozzle_map":[]})",
        R"({"filament_nozzle_map":[0,1]})", R"({"filament_nozzle_map":[1.0,0.0]})",
        R"({"filament_nozzle_map":["0","1"]})", R"({"filament_nozzle_map":[0,"1"]})",
        R"({"filament_nozzle_map":["0,1"]})", R"({"filament_nozzle_map":[0,""]})",
        R"({"filament_nozzle_map":[0,1.5]})", R"({"filament_nozzle_map":[0,true]})",
        R"({"filament_nozzle_map":[0,null]})", R"({"filament_nozzle_map":[["0","1"]]})",
        R"({"filament_nozzle_map":{"slot":1}})", R"({"filament_nozzle_map":[2,0,2]})"}) {
        const auto input = nlohmann::json::parse(raw);
        { boost::nowide::ofstream f(path); f << input.dump(); }
        bool supplied = false;
        DynamicPrintConfig cfg;
        cfg.set_deserialize_strict("filament_nozzle_map", "7,6");
        cfg.set_deserialize_strict("layer_height", "0.125");
        if (!load_json_config(path, cfg, false, {}, &supplied)) return 2;
        nlohmann::json result = {{"input", input}, {"supplied", supplied}};
        if (supplied) result["accepted"] = cfg.option<ConfigOptionInts>("filament_nozzle_map")->values;
        std::cout << result.dump() << '\n';
    }
}
