// Generator of the vectors of tests/config.rs: what libslic3r's Config.cpp and PrintConfig.cpp at the pin
// (references/SnapmakerOrca/src/libslic3r; the override layer has no copy of them) make of settings files.
//
// Build as tests/data/g_code_processor/gen.cpp says, then:
//
//   ./gen <an empty directory> vectors.txt && gzip -9 -n < vectors.txt > $DATA/config.txt.gz
//
// The vectors in this directory were made on macOS arm64 with Apple clang. The files are made from a fixed sequence of
// numbers: options of the engine's table and names it no longer has, with values and arrays that fit them and some that do
// not. Every case loads its file, calls one function and writes every option:
//
//   case <what> <numbers>    load               DynamicPrintConfig::load_from_json() alone
//                            normalize_fdm <used filaments>, normalize_fdm_1, normalize_fdm_2 <objects> <used filaments>
//                            set_num_extruders <n>, set_num_filaments <n>
//                            gcode              load_from_gcode_file() of a G-code file
//   in <text>                the file, as escape_string_cstyle() writes it
//   ret <n> <reason>         what load_from_json() returned
//   key <name> <value>       a value it handed back
//   unrecognized <name>
//   throw <what>
//   changed <names>          what normalize_fdm_2() returned
//   o <name> <value>         an option of the configuration, the value as escape_string_cstyle() writes it
//   end
//
// and, before the cases, the variables of the custom G-code (PrintConfig.cpp:8941-9317):
//
//   def <class> <key> <type> <label> <tooltip>
//   placeholders <custom G-code option> <keys>

#include "libslic3r/libslic3r.h"
#include "libslic3r/PrintConfig.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include <boost/log/core.hpp>

using namespace Slic3r;

struct Random
{
    uint64_t s;
    uint32_t next()
    {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return uint32_t(s >> 33);
    }
    uint32_t below(uint32_t n) { return next() % n; }
    template<class T> const T &of(const std::vector<T> &v) { return v[below(uint32_t(v.size()))]; }
};

static const std::vector<std::string> TEXTS = { "", "a", "PLA", "two words", "a;b", "say \"hi\"", "back\\slash", "line\nbreak", "tab\there", " blank ", "#FF0000",
                                                "{if layer_num > 1}G1 X0{endif}", "1", "nil", "caf\xC3\xA9" };

static std::string number(Random &r)
{
    static const std::vector<std::string> numbers = { "0", "1", "2", "0.2", "0.42", "12.5", "100", "-3", "1e-3", "0.00001", "220", "123456.75", "0.1", "1234567.5" };
    return r.of(numbers);
}

// A value of one item of the option.
static std::string item(Random &r, const ConfigOptionDef &def)
{
    switch (int(def.type) & ~int(coVectorType)) {
    case coFloat: return number(r);
    case coInt: return std::to_string(int(r.below(260)) - 10);
    case coPercent: return number(r) + (r.below(4) ? "%" : "");
    case coFloatOrPercent: return number(r) + (r.below(2) ? "%" : "");
    case coBool: return r.below(2) ? "1" : "0";
    case coPoint: return number(r) + (def.type == coPoint ? "," : "x") + number(r);
    case coPoint3: return number(r) + "," + number(r) + "," + number(r);
    case coEnum: return def.enum_values.empty() ? "0" : def.enum_values[r.below(uint32_t(def.enum_values.size()))];
    default: return r.of(TEXTS);
    }
}

static std::string json(const std::string &text)
{
    std::string out = "\"";
    for (char c : text) {
        if (c == '"' || c == '\\')
            (out += '\\') += c;
        else if (c == '\n')
            out += "\\n";
        else if (c == '\t')
            out += "\\t";
        else
            out += c;
    }
    return out + "\"";
}

static std::string json_value(Random &r, const ConfigOptionDef &def)
{
    const bool vector = (int(def.type) & int(coVectorType)) != 0;
    if (!vector && r.below(5))
        return json(item(r, def));
    // an array, for a scalar of one value, of several equal ones or of different ones
    const uint32_t    n     = vector ? (r.below(30) ? 1 + r.below(5) : 0) : 1 + r.below(3);
    const bool        equal = !vector && r.below(8) != 0;
    const std::string one   = item(r, def);
    std::string       out   = "[";
    for (uint32_t i = 0; i < n; ++i) {
        std::string value = equal ? one : item(r, def);
        if (vector && def.type != coStrings && def.type != coPoints && r.below(12) == 0)
            value = "nil";
        (i ? out += ", " : out) += json(value);
    }
    if (n > 0 && r.below(400) == 0)
        out += ", 3"; // not a string: the whole array is left out
    return out + "]";
}

static std::string make_json(Random &r, const std::vector<std::string> &wanted, size_t count)
{
    static const std::vector<std::string> keys = print_config_def.keys();
    std::map<std::string, std::string> values;
    for (const std::string &key : wanted)
        values[key] = json_value(r, *print_config_def.get(key));
    for (size_t i = 0; i < count; ++i) {
        const std::string &key = r.of(keys);
        if (key != "thumbnails")
            values[key] = json_value(r, *print_config_def.get(key));
    }
    if (r.below(3) == 0)
        values["thumbnails"] = json(r.of<std::string>({ "48x48/PNG, 300x300/PNG", "48x48,300x300/jpg", "", "16.5x16/qoi/PNG,", " 32x 32 /png", "1200x10/PNG",
                                                        "10", "x10", "5x", "64x64/BMP, 0x4, 7", "48x48/colpic,160x160/btt_tft" }));
    static const std::vector<std::pair<std::string, std::string>> names = {
        { "version", "1.2.3" }, { "name", "a name" }, { "name", "project_settings" }, { "from", "User" }, { "inherits", "parent" }, { "type", "machine" },
        { "setting_id", "GM1" }, { "instantiation", "true" }, { "is_custom_defined", "1" }, { "renamed_from", "x;y" }, { "include", "other" },
        { "description", "text" }, { "no_such_option", "5" }, { "support_type", "hybrid(auto)" }, { "support_type", "normal" },
        { "wall_infill_order", "infill/outer wall/inner wall" }, { "wall_infill_order", "inner-outer-inner wall/infill" }, { "bed_temperature", "60" },
        { "close_fan_the_first_x_layers", "2" }, { "reduce_infill_retraction", "0" }, { "different_settings_to_system", "wall_sequence;layer_height" },
        { "sparse_infill_anchor", "400%" }, { "thumbnail_size", "50x50" }, { "ensure_vertical_shell_thickness", "1" }, { "top_one_wall_type", "all top" },
    };
    for (uint32_t i = r.below(4); i > 0; --i) {
        const auto &name = r.of(names);
        // The C++ reads `filament_settings_id` without looking whether it is there.
        if (name.second == "project_settings" && values["filament_settings_id"].empty())
            values["filament_settings_id"] = "[\"a\", \"b\"]";
        values[name.first] = json(name.second);
    }
    std::string out = "{";
    for (const auto &[key, value] : values)
        (out += out.size() > 1 ? ",\n" : "\n") += json(key) + ": " + value;
    return out + "\n}\n";
}

static FILE *out;

static void write_options(const DynamicPrintConfig &config)
{
    for (const std::string &key : config.keys()) {
        std::string value;
        try {
            value = config.opt_serialize(key);
        } catch (const std::exception &e) {
            value = std::string("throws ") + e.what();
        }
        fprintf(out, "o %s %s\n", key.c_str(), escape_string_cstyle(value).c_str());
    }
}

template<class F> static void run_case(const std::string &what, const std::string &path, const std::string &text, F f)
{
    { std::ofstream(path, std::ios::binary) << text; }
    fprintf(out, "case %s\nin %s\n", what.c_str(), escape_string_cstyle(text).c_str());
    DynamicPrintConfig config;
    try {
        f(config);
    } catch (const std::exception &e) {
        fprintf(out, "throw %s\n", escape_string_cstyle(e.what()).c_str());
    }
    write_options(config);
    fprintf(out, "end\n");
}

static void load(DynamicPrintConfig &config, const std::string &path)
{
    ConfigSubstitutionContext          context(ForwardCompatibilitySubstitutionRule::EnableSilent);
    std::map<std::string, std::string> key_values;
    std::string                        reason;
    const int                          ret = config.load_from_json(path, context, false, key_values, reason);
    fprintf(out, "ret %d %s\n", ret, escape_string_cstyle(reason).c_str());
    for (const auto &[key, value] : key_values)
        fprintf(out, "key %s %s\n", key.c_str(), escape_string_cstyle(value).c_str());
    for (const std::string &key : context.unrecogized_keys)
        fprintf(out, "unrecognized %s\n", key.c_str());
}

static void write_definitions(const char *name, const ConfigDef &def)
{
    for (const auto &[key, option] : def.options)
        fprintf(out, "def %s %s %d %s %s\n", name, key.c_str(), int(option.type), escape_string_cstyle(option.label).c_str(),
                escape_string_cstyle(option.tooltip).c_str());
}

int main(int argc, char **argv)
{
    if (argc < 3)
        return 2;
    boost::log::core::get()->set_logging_enabled(false);
    const std::string dir = argv[1], json_path = dir + "/case.json", gcode_path = dir + "/case.gcode";
    out = fopen(argv[2], "wb");
    Random r{ 20260101 };

    write_definitions("read_only_slicing_states", ReadOnlySlicingStatesConfigDef());
    write_definitions("read_write_slicing_states", ReadWriteSlicingStatesConfigDef());
    write_definitions("other_slicing_states", OtherSlicingStatesConfigDef());
    write_definitions("print_statistics", PrintStatisticsConfigDef());
    write_definitions("objects_info", ObjectsInfoConfigDef());
    write_definitions("dimensions", DimensionsConfigDef());
    write_definitions("temperatures", TemperaturesConfigDef());
    write_definitions("timestamps", TimestampsConfigDef());
    write_definitions("other_presets", OtherPresetsConfigDef());
    write_definitions("custom_gcode_specific", custom_gcode_specific_config_def);
    for (const auto &[option, keys] : custom_gcode_specific_placeholders()) {
        fprintf(out, "placeholders %s", option.c_str());
        for (const std::string &key : keys)
            fprintf(out, " %s", key.c_str());
        fprintf(out, "\n");
    }

    for (int i = 0; i < 260; ++i)
        run_case("load", json_path, make_json(r, {}, 5 + r.below(60)), [&](DynamicPrintConfig &config) { load(config, json_path); });

    // What normalize_fdm reads without looking whether it is there.
    const std::vector<std::string> wanted = { "nozzle_diameter", "print_sequence", "enable_prime_tower" };
    for (int i = 0; i < 240; ++i) {
        std::vector<std::string> keys = wanted;
        for (const char *key : { "extruder", "sparse_infill_filament", "wall_filament", "solid_infill_filament", "wipe_tower_filament", "spiral_mode", "resolution",
                                 "timelapse_type", "independent_support_layer_height", "retract_when_changing_layer", "filament_retract_when_changing_layer", "wall_loops" })
            if (r.below(2))
                keys.emplace_back(key);
        const std::string text    = make_json(r, keys, r.below(10));
        const int         objects = int(r.below(3)), used = int(r.below(4));
        if (i % 3 == 0)
            run_case("normalize_fdm " + std::to_string(used), json_path, text, [&](DynamicPrintConfig &config) {
                load(config, json_path);
                config.normalize_fdm(used);
            });
        else if (i % 3 == 1)
            run_case("normalize_fdm_1", json_path, text, [&](DynamicPrintConfig &config) {
                load(config, json_path);
                config.normalize_fdm_1();
            });
        else
            run_case("normalize_fdm_2 " + std::to_string(objects) + " " + std::to_string(used), json_path, text, [&](DynamicPrintConfig &config) {
                load(config, json_path);
                std::string changed;
                for (const std::string &key : config.normalize_fdm_2(objects, used))
                    changed += " " + key;
                fprintf(out, "changed%s\n", changed.c_str());
            });
    }

    for (int i = 0; i < 40; ++i) {
        std::vector<std::string> keys = i % 2 ? print_config_def.filament_option_keys() : print_config_def.extruder_option_keys();
        keys.erase(std::remove_if(keys.begin(), keys.end(), [&r](const std::string &) { return r.below(3) == 0; }), keys.end());
        keys.erase(std::remove_if(keys.begin(), keys.end(), [](const std::string &key) { return print_config_def.get(key) == nullptr; }), keys.end());
        const std::string text = make_json(r, keys, 0);
        const unsigned    n    = 1 + r.below(6);
        run_case((i % 2 ? "set_num_filaments " : "set_num_extruders ") + std::to_string(n), json_path, text, [&](DynamicPrintConfig &config) {
            load(config, json_path);
            if (i % 2)
                config.set_num_filaments(n);
            else
                config.set_num_extruders(n);
        });
    }

    for (int i = 0; i < 30; ++i) {
        static const std::vector<std::string> headers = { "; generated by Snapmaker Orca 2.4.1", "; Snapmaker_Orca", "; generated by Snapmaker_Orca 1.0", "; generated by OrcaSlicer 2.3",
                                                          "N10 ; generated by Snapmaker Orca", "; generated by PrusaSlicer", "; BambuStudio 2.0" };
        std::string text = "G28\n";
        auto thumbnail = [&](int size) {
            text += "; THUMBNAIL_BLOCK_START\n\n;\n; thumbnail begin " + std::to_string(size) + "x" + std::to_string(size) + " 12\n; QUJD\n" +
                    (r.below(3) ? "; REVG\n" : ";REVG\n") + "; thumbnail end\n;\n; THUMBNAIL_BLOCK_END\n\n";
        };
        text += headers[i % headers.size()] + "\n";
        if (r.below(2))
            thumbnail(48);
        text += "; THUMBNAIL_BLOCK_START\n; none\n; THUMBNAIL_BLOCK_END\n";
        thumbnail(300);
        text += "G1 X1\n; CONFIG_BLOCK_START\n";
        const size_t count = i == 5 ? 40 : 90;
        size_t       n     = 0;
        for (const std::string &key : print_config_def.keys()) {
            const ConfigOptionDef *def = print_config_def.get(key);
            if (n == count)
                break;
            if (def->type != coFloat && def->type != coBool && def->type != coInt && def->type != coFloats)
                continue;
            text += "; " + key + " = " + item(r, *def) + "\n";
            ++n;
        }
        if (r.below(2))
            text += "; thumbnails = 48x48/png,300x300\n";
        text += std::string("; no_such_option = 1\n") + (r.below(8) ? "; CONFIG_BLOCK_END\n" : "");
        run_case("gcode", gcode_path, text, [&](DynamicPrintConfig &config) {
            config.load_from_gcode_file(gcode_path, ForwardCompatibilitySubstitutionRule::EnableSilent);
        });
    }
    fclose(out);
    return 0;
}
