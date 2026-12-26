// Generator of the vectors of tests/placeholder_parser.rs: libslic3r's PlaceholderParser.hpp and PlaceholderParser.cpp
// at the pin (references/SnapmakerOrca/src/libslic3r; the override layer has no copy of them).
//
// Build, with REPO = this repository, BUILD = a built tree of the Snapmaker Orca engine (docs/building.md,
// -DENGINE=snapmaker) and DATA = this directory: compile with the compile line the build uses for a libslic3r source,
// then link with the build's libslic3r_core and the libraries it links:
//
//   c++ <the build's defines, include directories and flags> -c $DATA/gen.cpp -o gen.o
//   c++ gen.o $BUILD/libslic3r_core.a <the libraries libslic3r_core links> -o gen
//   env -i ./gen $REPO/references/SnapmakerOrca/resources/profiles | gzip -9 -n > $DATA/placeholder_parser.txt.gz
//
// Run it with an empty environment (env -i): the parser reads the SLIC3R_* variables and USER. The vectors in this
// directory were made on macOS arm64 with Apple clang and libc++ (the distributions behind random() are those of
// libc++). GEN_TRACE=1 writes each case to stderr before it runs, to find a case that crashes. The cases avoid the
// inputs the C++ dereferences a null pointer on: a percentage variable without a definition, an interpolate_table()
// without points. placeholder_parser.rs documents them.
//
// Line format: tokens separated by one space; a text token is the hexadecimal of its bytes ("-" for the empty text).
// The first token names the line:
//
//   env <name>                         starts an environment; the lines up to "end" describe it
//   ext <key> <text>                   an option of the external configuration, a DynamicPrintConfig:
//                                      set_deserialize_strict(key, text)
//   ppv <key> <type> <text>            an option set into the parser (PlaceholderParser::set)
//   ovr <key> <type> <text>            an option of the override configuration (config_override)
//   out <key> <type> <text>            an option of the output configuration (config_outputs)
//   end
//   case <env> <mode> <extruder> <override 0|1> <template> <class> <text>
//                                      mode P: process(template, extruder, override);
//                                      mode R: the same with a fresh ContextData (default seed);
//                                      mode B: evaluate_boolean_expression(template, external, override).
//                                      class "ok" and the result ("true"/"false" for B), or the class of the
//                                      exception (PPE PlaceholderParserError, FEMV FlowErrorMissingVariable, RE
//                                      RuntimeError, CE ConfigurationError, EX another std::exception) and its what()
//   seq <env> <extruder> <templates> <classes> <texts> <outputs> <globals>
//                                      the templates, joined by commas, run one after the other with one ContextData
//                                      that holds global variables and one copy of the output configuration. The
//                                      classes and the texts are joined the same way. Outputs and globals are the two
//                                      configurations afterwards: key:type:text joined by commas, "-" when empty
//   api <name> <tokens...>             the PlaceholderParser methods, see gen_api()
//
// <type> of ppv, ovr and out: i int, f float, s string, b bool, p percent, fp float-or-percent, pt point,
// is ints, isn ints nullable, fs floats, fsn floats nullable, ss strings, bs bools, ps percents,
// fps floats-or-percents, pts points. The option is made empty and deserialize(text) fills it.

#include "libslic3r/PlaceholderParser.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Flow.hpp"
#include "libslic3r/Exception.hpp"
#include "libslic3r/libslic3r.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <boost/filesystem.hpp>

using namespace Slic3r;

static std::string hex(const std::string &s)
{
    if (s.empty())
        return "-";
    static const char *d = "0123456789abcdef";
    std::string o;
    for (unsigned char c : s) {
        o += d[c >> 4];
        o += d[c & 15];
    }
    return o;
}

static ConfigOption *make_opt(const std::string &type)
{
    if (type == "i") return new ConfigOptionInt();
    if (type == "f") return new ConfigOptionFloat();
    if (type == "s") return new ConfigOptionString();
    if (type == "b") return new ConfigOptionBool();
    if (type == "p") return new ConfigOptionPercent();
    if (type == "fp") return new ConfigOptionFloatOrPercent();
    if (type == "pt") return new ConfigOptionPoint();
    if (type == "is") return new ConfigOptionInts();
    if (type == "isn") return new ConfigOptionIntsNullable();
    if (type == "fs") return new ConfigOptionFloats();
    if (type == "fsn") return new ConfigOptionFloatsNullable();
    if (type == "ss") return new ConfigOptionStrings();
    if (type == "bs") return new ConfigOptionBools();
    if (type == "ps") return new ConfigOptionPercents();
    if (type == "fps") return new ConfigOptionFloatsOrPercents();
    if (type == "pts") return new ConfigOptionPoints();
    fprintf(stderr, "bad type %s\n", type.c_str());
    exit(1);
}

struct Var { std::string key, type, text; };

struct Env {
    std::string                        name;
    DynamicPrintConfig                 ext;
    std::unique_ptr<PlaceholderParser> pp;
    DynamicConfig                      override_cfg;
    DynamicConfig                      outputs;
};

static std::map<std::string, std::unique_ptr<Env>> g_envs;

// Writes the environment and rebuilds its configurations from the written texts, as the Rust test does.
static void define_env(const std::string &name, const DynamicPrintConfig &ext_in, const std::vector<Var> &ppv,
                       const std::vector<Var> &ovr, const std::vector<Var> &out)
{
    auto env = std::make_unique<Env>();
    env->name = name;
    printf("env %s\n", name.c_str());
    for (const std::string &key : ext_in.keys()) {
        if (getenv("GEN_TRACE"))
            fprintf(stderr, "ext %s\n", key.c_str());
        std::string text = ext_in.option(key)->serialize();
        printf("ext %s %s\n", key.c_str(), hex(text).c_str());
        env->ext.set_deserialize_strict(key, text);
    }
    auto option = [](const char *line, const Var &v) {
        ConfigOption *opt = make_opt(v.type);
        opt->deserialize(v.text);
        printf("%s %s %s %s\n", line, v.key.c_str(), v.type.c_str(), hex(v.text).c_str());
        return opt;
    };
    env->pp = std::make_unique<PlaceholderParser>(&env->ext);
    for (const Var &v : ppv)
        env->pp->set(v.key, option("ppv", v));
    for (const Var &v : ovr)
        env->override_cfg.set_key_value(v.key, option("ovr", v));
    for (const Var &v : out)
        env->outputs.set_key_value(v.key, option("out", v));
    printf("end\n");
    g_envs[name] = std::move(env);
}

template<class F> static std::pair<std::string, std::string> run(F f)
{
    try {
        return {"ok", f()};
    } catch (const PlaceholderParserError &e) {
        return {"PPE", e.what()};
    } catch (const FlowErrorMissingVariable &e) {
        return {"FEMV", e.what()};
    } catch (const Slic3r::RuntimeError &e) {
        return {"RE", e.what()};
    } catch (const ConfigurationError &e) {
        return {"CE", e.what()};
    } catch (const std::exception &e) {
        return {"EX", e.what()};
    }
}

static void run_case(const std::string &env_name, char mode, int extruder, bool use_override, const std::string &templ)
{
    Env &env = *g_envs.at(env_name);
    if (getenv("GEN_TRACE"))
        fprintf(stderr, "case %s %c %d %d %s\n", env_name.c_str(), mode, extruder, use_override ? 1 : 0, templ.c_str());
    const DynamicConfig *ovr = use_override ? &env.override_cfg : nullptr;
    auto [cls, text] = run([&]() -> std::string {
        if (mode == 'B')
            return PlaceholderParser::evaluate_boolean_expression(templ, env.ext, ovr) ? "true" : "false";
        PlaceholderParser::ContextData ctx;
        return env.pp->process(templ, (unsigned int)extruder, ovr, mode == 'R' ? &ctx : nullptr);
    });
    printf("case %s %c %d %d %s %s %s\n", env_name.c_str(), mode, extruder, use_override ? 1 : 0, hex(templ).c_str(), cls.c_str(), hex(text).c_str());
}

static std::string dump_variables(const DynamicConfig &c)
{
    std::string out;
    for (const std::string &k : c.keys()) {
        // A NaN that became a value cannot be serialized: the text is the exception's.
        auto [cls, text] = run([&]() { return c.option(k)->serialize(); });
        out += (out.empty() ? "" : ",") + hex(k) + ":" + std::to_string(int(c.option(k)->type())) + ":" + hex(text);
    }
    return out.empty() ? "-" : out;
}

static void run_seq(const std::string &env_name, int extruder, const std::vector<std::string> &templates)
{
    Env                            &env = *g_envs.at(env_name);
    DynamicConfig                   outputs = env.outputs;
    PlaceholderParser::ContextData  ctx;
    ctx.global_config = std::make_unique<DynamicConfig>();
    std::string t, c, x;
    for (const std::string &templ : templates) {
        if (getenv("GEN_TRACE"))
            fprintf(stderr, "seq %s %d %s\n", env_name.c_str(), extruder, templ.c_str());
        auto [cls, text] = run([&]() { return env.pp->process(templ, (unsigned int)extruder, &env.override_cfg, &outputs, &ctx); });
        const char *comma = t.empty() ? "" : ",";
        t += comma + hex(templ);
        c += comma + cls;
        x += comma + hex(text);
    }
    printf("seq %s %d %s %s %s %s %s\n", env_name.c_str(), extruder, t.c_str(), c.c_str(), x.c_str(), dump_variables(outputs).c_str(),
           dump_variables(*ctx.global_config).c_str());
}

static void run_seq(const std::string &env_name, const std::string &templ) { run_seq(env_name, 0, std::vector<std::string>{templ}); }

// ---------------------------------------------------------------------------------------------
// The profiles of the engine
// ---------------------------------------------------------------------------------------------

static nlohmann::json read_json(const std::string &path)
{
    std::ifstream ifs(path);
    if (!ifs) {
        fprintf(stderr, "cannot read %s\n", path.c_str());
        exit(1);
    }
    nlohmann::json j;
    ifs >> j;
    return j;
}

// The files of a preset from its root ancestor down to itself, by "inherits", then its "include"s.
static void load_chain(DynamicPrintConfig &cfg, const std::string &dir, const std::string &name)
{
    std::vector<std::string> files;
    std::vector<std::string> includes;
    std::string n = name;
    while (!n.empty()) {
        std::string path = dir + "/" + n + ".json";
        files.push_back(path);
        nlohmann::json j = read_json(path);
        if (j.contains("include")) {
            for (auto &inc : j["include"])
                includes.push_back(dir + "/" + inc.get<std::string>() + ".json");
        }
        n = j.contains("inherits") ? j["inherits"].get<std::string>() : std::string();
    }
    std::reverse(files.begin(), files.end());
    files.insert(files.end(), includes.begin(), includes.end());
    for (const std::string &f : files) {
        if (getenv("GEN_TRACE"))
            fprintf(stderr, "load %s\n", f.c_str());
        std::map<std::string, std::string> key_values;
        std::string                        reason;
        cfg.load_from_json(f, ForwardCompatibilitySubstitutionRule::Enable, key_values, reason);
    }
}

static DynamicPrintConfig profile_config(const std::string &dir, const std::string &machine, const std::string &process, const std::string &filament)
{
    // The defaults through the definitions (full_print_config() holds enum vectors without their key maps).
    std::unique_ptr<DynamicPrintConfig> defaults(DynamicPrintConfig::new_from_defaults_keys(FullPrintConfig::defaults().keys()));
    DynamicPrintConfig cfg = *defaults;
    load_chain(cfg, dir + "/machine", machine);
    load_chain(cfg, dir + "/process", process);
    load_chain(cfg, dir + "/filament", filament);
    return cfg;
}

// The variables GCode.cpp 2757-3142 sets before it expands the machine templates, with its types.
static std::vector<Var> gcode_placeholders()
{
    return {
        {"initial_tool", "i", "0"},
        {"initial_extruder", "i", "0"},
        {"initial_no_support_tool", "i", "0"},
        {"initial_no_support_extruder", "i", "0"},
        {"current_extruder", "i", "0"},
        {"retraction_distance_when_cut", "f", "18"},
        {"long_retraction_when_cut", "b", "0"},
        {"temperature", "is", "220,240,220,230"},
        {"nozzle_temperature", "is", "220,240,220,230"},
        {"total_layer_count", "i", "240"},
        {"current_object_idx", "i", "0"},
        {"has_wipe_tower", "b", "1"},
        {"has_single_extruder_multi_material_priming", "b", "0"},
        {"total_toolchanges", "i", "7"},
        {"num_extruders", "i", "4"},
        {"retract_length", "fs", "0.8,0.8,0.8,0.8"},
        {"is_extruder_used", "bs", "1,1,0,1"},
        {"print_bed_min", "fs", "0,0"},
        {"print_bed_max", "fs", "270,270"},
        {"print_bed_size", "fs", "270,270"},
        {"first_layer_print_convex_hull", "pts", "110.5x98.25,145.5x98.25,145.5x140.75,110.5x140.75"},
        {"first_layer_print_min", "fs", "110.5,98.25"},
        {"first_layer_print_max", "fs", "145.5,140.75"},
        {"first_layer_print_size", "fs", "35,42.5"},
        {"in_head_wrap_detect_zone", "b", "0"},
        {"adaptive_bed_mesh_min", "fs", "105.5,93.25"},
        {"adaptive_bed_mesh_max", "fs", "150.5,145.75"},
        {"bed_mesh_probe_count", "is", "3,4"},
        {"bed_mesh_algo", "s", "lagrange"},
        {"first_layer_center_no_wipe_tower", "fs", "128,119.5"},
        {"bbl_bed_temperature_gcode", "b", "0"},
        {"bed_temperature_initial_layer", "is", "60,70,60,65"},
        {"bed_temperature", "is", "55,65,55,60"},
        {"bed_temperature_initial_layer_single", "i", "60"},
        {"bed_temperature_initial_layer_vector", "s", ""},
        {"chamber_temperature", "is", "0,0,0,0"},
        {"overall_chamber_temperature", "i", "0"},
        {"first_layer_bed_temperature", "is", "60,70,60,65"},
        {"first_layer_temperature", "is", "225,245,225,235"},
        {"nozzle_temperature_initial_layer", "is", "225,245,225,235"},
        {"max_print_height", "i", "270"},
        {"z_offset", "f", "0"},
        {"model_name", "s", "cube"},
        {"plate_number", "s", "01"},
        {"plate_name", "s", ""},
        {"first_layer_height", "f", "0.25"},
        {"during_print_exhaust_fan_speed_num", "is", "0,0,0,0"},
        {"outer_wall_volumetric_speed", "f", "15.25"},
        {"scan_first_layer", "b", "0"},
        {"chamber_cooling_mode", "i", "0"},
        {"print_preset", "s", "0.20mm Standard @Snapmaker U1 (0.4 nozzle)"},
        {"filament_preset", "ss", "Snapmaker PLA;Snapmaker PETG;Snapmaker PLA;Snapmaker ABS"},
        {"printer_preset", "s", "Snapmaker U1 (0.4 nozzle)"},
    };
}

// The override configuration of the layer change, tool change and end templates.
static std::vector<Var> gcode_override()
{
    return {
        {"layer_num", "i", "12"},
        {"layer_z", "f", "2.6"},
        {"max_layer_z", "f", "48.2"},
        {"toolchange_z", "f", "2.8"},
        {"previous_extruder", "i", "0"},
        {"next_extruder", "i", "1"},
        {"filament_extruder_id", "i", "1"},
        {"relative_e_axis", "b", "1"},
        {"toolchange_count", "i", "3"},
        {"fan_speed", "i", "0"},
        {"old_retract_length", "f", "0.8"},
        {"new_retract_length", "f", "0.8"},
        {"old_retract_length_toolchange", "f", "2"},
        {"new_retract_length_toolchange", "f", "2"},
        {"old_filament_temp", "i", "220"},
        {"new_filament_temp", "i", "240"},
        {"x_after_toolchange", "f", "102.5"},
        {"y_after_toolchange", "f", "88"},
        {"z_after_toolchange", "f", "2.8"},
        {"first_flush_volume", "f", "76.25"},
        {"second_flush_volume", "f", "76.25"},
        {"old_filament_e_feedrate", "i", "120"},
        {"new_filament_e_feedrate", "i", "180"},
        {"travel_point_1_x", "f", "190"},
        {"travel_point_1_y", "f", "250"},
        {"travel_point_2_x", "f", "110"},
        {"travel_point_2_y", "f", "250"},
        {"travel_point_3_x", "f", "70"},
        {"travel_point_3_y", "f", "260"},
        {"flush_length", "f", "152.5"},
        {"flush_length_1", "f", "40"},
        {"flush_length_2", "f", "38.5"},
        {"flush_length_3", "f", "37"},
        {"flush_length_4", "f", "37"},
        {"color_change_extruder", "i", "1"},
    };
}

// The variables a template may write, GCode.cpp 1708-1760.
static std::vector<Var> gcode_outputs()
{
    return {
        {"position", "fs", "120.5,98.25,2.6"},
        {"e_position", "fs", "0,0,0,0"},
        {"e_retracted", "fs", "0.8,0,0,2"},
        {"e_restart_extra", "fs", "0,0,0,0"},
    };
}

// The custom G-code of the profiles below `dir`, each text once, in the order of the file names.
static std::vector<std::string> profile_templates(const std::string &dir, std::set<std::string> &seen)
{
    std::vector<std::string> files, out;
    for (boost::filesystem::recursive_directory_iterator it(dir), end; it != end; ++it)
        if (it->path().extension() == ".json")
            files.push_back(it->path().string());
    std::sort(files.begin(), files.end());
    for (const std::string &f : files) {
        nlohmann::json j;
        try {
            j = read_json(f);
        } catch (...) {
            continue;
        }
        if (!j.is_object())
            continue;
        for (auto it = j.begin(); it != j.end(); ++it) {
            const std::string &k = it.key();
            if (k.size() < 6 || k.substr(k.size() - 6) != "_gcode")
                continue;
            std::vector<nlohmann::json> values(1, it.value());
            if (it.value().is_array())
                values.assign(it.value().begin(), it.value().end());
            for (const nlohmann::json &v : values)
                if (v.is_string() && seen.insert(v.get<std::string>()).second)
                    out.push_back(v.get<std::string>());
        }
    }
    return out;
}

// ---------------------------------------------------------------------------------------------
// The synthetic environment
// ---------------------------------------------------------------------------------------------

static DynamicPrintConfig synthetic_config()
{
    DynamicPrintConfig c;
    const std::vector<std::pair<std::string, std::string>> kv = {
        {"layer_height", "0.2"},
        {"initial_layer_print_height", "0.25"},
        {"nozzle_diameter", "0.4,0.6"},
        {"filament_map", "1,2,1"},
        {"line_width", "0.42"},
        {"outer_wall_line_width", "0"},
        {"inner_wall_line_width", "0.45"},
        {"sparse_infill_line_width", "0"},
        {"top_surface_line_width", "0"},
        {"support_line_width", "0"},
        {"initial_layer_line_width", "0.5"},
        {"internal_solid_infill_line_width", "0"},
        {"wall_loops", "3"},
        {"sparse_infill_density", "15%"},
        {"sparse_infill_anchor", "400%"},
        {"sparse_infill_anchor_max", "20"},
        {"seam_slope_start_height", "10%"},
        {"seam_slope_gap", "15%"},
        {"spiral_mode_max_xy_smoothing", "1.5"},
        {"filament_scarf_height", "10%,0.3"},
        {"filament_scarf_gap", "0.5"},
        {"vertical_shell_speed", "80%,60"},
        {"filament_type", "PLA;PETG;TPU"},
        {"filament_settings_id", "\"Bambu PLA Basic @BBL X1C\";\"Generic PETG\";\"\""},
        {"nozzle_temperature", "220,240,230"},
        {"nozzle_temperature_initial_layer", "225,245,nil"},
        {"bed_exclude_area", "0x0,18x0,18x28,0x28"},
        {"printable_area", "0x0,256x0,256x256,0x256"},
        {"extruder_offset", "0x2"},
        {"spiral_mode", "1"},
        {"enable_prime_tower", "0"},
        {"printer_notes", "PRINTER_VENDOR_BBL\nPRINTER_MODEL_X1"},
        {"printer_model", "Bambu Lab X1 Carbon"},
        {"curr_bed_type", "Textured PEI Plate"},
        {"wall_generator", "arachne"},
        {"print_sequence", "by layer"},
        {"filament_diameter", "1.75,1.75,1.75"},
        {"retraction_length", "0.8,1.2"},
        {"wipe", "1,0"},
        {"z_hop_types", "Auto Lift,Spiral Lift"},
        {"default_acceleration", "10000,8000"},
        {"outer_wall_speed", "200,180"},
        {"internal_solid_infill_speed", "250,230"},
        {"machine_start_gcode", "G28 ; home\nM104 S[nozzle_temperature_0]"},
        {"timelapse_type", "0"},
        {"filament_flow_ratio", "0.98,1,0.95"},
        {"max_layer_height", "0.28,0.32"},
    };
    for (auto &p : kv)
        if (print_config_def.get(p.first) != nullptr)
            c.set_deserialize_strict(p.first, p.second);
    return c;
}

static std::vector<Var> synthetic_ppv()
{
    return {
        {"i0", "i", "0"},
        {"i1", "i", "1"},
        {"i2", "i", "2"},
        {"i7", "i", "7"},
        {"ineg", "i", "-3"},
        {"ibig", "i", "2147483647"},
        {"imin", "i", "-2147483648"},
        {"d0", "f", "0"},
        {"d1", "f", "1.5"},
        {"dpi", "f", "3.14159265358979"},
        {"dneg", "f", "-2.75"},
        {"dsmall", "f", "1e-07"},
        {"dlarge", "f", "123456789"},
        {"dhalf", "f", "2.5"},
        {"s0", "s", ""},
        {"s1", "s", "abc"},
        {"s10", "s", "10"},
        {"snl", "s", "line1\\nline2"},
        {"sutf", "s", "\xc3\xa9t\xc3\xa9"},
        {"btrue", "b", "1"},
        {"bfalse", "b", "0"},
        {"pc", "p", "35"},
        {"fop", "fp", "0.5"},
        {"fopp", "fp", "50%"},
        {"pt", "pt", "12.5x-3"},
        {"vi", "is", "4,5,6"},
        {"vin", "isn", "4,nil,6"},
        {"vi_empty", "is", ""},
        {"vf", "fs", "0.1,0.25,1e+20"},
        {"vf1", "fs", "7.5"},
        {"vfn", "fsn", "1.5,nil"},
        {"vs", "ss", "a;\"b c\";\"\""},
        {"vs_empty", "ss", ""},
        {"vb", "bs", "1,0,1"},
        {"vp", "ps", "10,20"},
        {"vfp", "fps", "1,2%"},
        {"vpts", "pts", "1x2,3.5x-4"},
        {"idx1", "i", "1"},
        {"idx5", "i", "5"},
        {"idxneg", "i", "-1"},
        {"idxs", "s", "1"},
        {"idxf", "f", "1"},
        {"a_", "i", "42"},
        {"vec_", "is", "9,8"},
        {"x_1", "i", "11"},
        {"under_score", "s", "u"},
        {"Upper", "i", "5"},
        {"elsifoo", "i", "3"},
        {"if_x", "i", "4"},
        {"notx", "i", "6"},
        {"orange", "s", "fruit"},
        {"andy", "s", "name"},
        {"truex", "i", "8"},
        {"internal_solid_infill_line_width", "f", "0.47"},
        {"skeleton_infill_line_width", "f", "0"},
        {"odd_line_width", "f", "0"},
        {"current_extruder", "i", "1"},
    };
}

static std::vector<Var> synthetic_ovr()
{
    return {
        {"i1", "i", "100"},
        {"ovonly", "s", "from override"},
        {"layer_height", "f", "0.12"},
        {"line_width", "f", "0"},
    };
}

static std::vector<Var> synthetic_out()
{
    return {
        {"oi", "i", "3"},
        {"of", "f", "1.5"},
        {"os", "s", "out"},
        {"ob", "b", "0"},
        {"op", "p", "40"},
        {"ofp", "fp", "0.5"},
        {"opt", "pt", "1x2"},
        {"ovi", "is", "1,2,3"},
        {"ovin", "isn", "1,nil,3"},
        {"ovf", "fs", "1.5,2.5"},
        {"ovs", "ss", "a;b;c"},
        {"ovb", "bs", "1,0"},
        {"ovp", "ps", "10,20"},
        {"ovpt", "pts", "1x2,3x4"},
        {"ove", "is", ""},
    };
}

// ---------------------------------------------------------------------------------------------
// The cases
// ---------------------------------------------------------------------------------------------

static const std::vector<std::string> &operand_set()
{
    static const std::vector<std::string> v = {
        "0", "1", "-2", "7", "2147483647", "0.0", "1.5", "-2.25", "1e-9", "3.0",
        "\"a\"", "\"10\"", "\"\"", "true", "false",
        "i0", "i7", "ineg", "ibig", "imin", "d0", "d1", "dneg", "dsmall", "s0", "s1", "s10", "btrue", "bfalse",
        "pc", "fop", "vi[1]", "vf[2]", "vs[0]", "vb[1]", "vp[0]", "pt", "vpts[1]",
        "filament_type[1]", "wall_loops", "layer_height", "nozzle_diameter[1]", "spiral_mode", "curr_bed_type",
    };
    return v;
}

static void gen_operators()
{
    const std::vector<std::string> binops = {"+", "-", "*", "/", "%", "==", "!=", "<>", "<", ">", "<=", ">=",
                                             "and", "or", "&&", "||"};
    const std::vector<std::string> &ops = operand_set();
    for (const std::string &op : binops)
        for (const std::string &a : ops)
            for (const std::string &b : ops)
                run_case("syn", 'P', 0, false, "{(" + a + " " + op + " " + b + ")}");
    // Without the parentheses: the macro takes an additive expression only.
    for (const std::string &op : binops)
        for (const std::string &a : {"1", "d1", "s1", "btrue"})
            for (const std::string &b : {"2", "dneg", "s10", "bfalse"})
                run_case("syn", 'P', 0, false, std::string("{") + a + " " + op + " " + b + "}");
    // Unary operators and functions over every operand.
    for (const std::string &a : ops) {
        for (const std::string &f : {"-%", "+%", "!%", "not %", "not(%)", "int(%)", "round(%)", "is_nil(%)",
                                     "min(%, 3)", "max(%, 3)", "min(2.5, %)", "max(-1, %)", "digits(%, 6)", "zdigits(%, 6)",
                                     "digits(%, 8, 3)", "zdigits(%, 8, 3)", "digits(%, 0, 0)", "digits(7, %)", "zdigits(1.25, 5, %)",
                                     "interpolate_table(%, (0, 1), (10, 2.5))", "interpolate_table(1, (0, %), (10, 2.5))",
                                     "interpolate_table(1, (%, 1), (10, 2.5))", "one_of(%, 1, 2)", "one_of(\"a\", %)", "one_of(%, \"a\", /1.*/)",
                                     "size(%)", "empty(%)", "(% ? 1 : 2)", "(true ? % : 0)", "(false ? 0 : %)", "%[0]", "[%]"}) {
            std::string t = f;
            t.replace(t.find('%'), 1, a);
            run_case("syn", 'P', 0, false, "{" + t + "}");
        }
    }
}

static void gen_handwritten()
{
    const std::vector<std::string> P = {
        // plain text, white space, braces
        "", " ", "   leading spaces", "\n\nleading newlines", "\t tab", "plain text", "text with ] and } inside",
        "trailing   ", "a\nb\r\nc", "{i7}", "{ i7 }", " { i7 } ", "x{i7}y{d1}z", "{s1}{s10}", "{snl}", "{sutf}",
        "\xc3\xa9t\xc3\xa9 {i7} \xe2\x82\xac", "{}", "{ }", "{{i7}}", "{i7", "{i7}}", "}", "{", "[", "]", "[]", "[ ]",
        // legacy expansion
        "[i7]", "[ i7 ]", "[d1]", "[s1]", "[snl]", "[btrue]", "[pc]", "[fop]", "[fopp]", "[pt]", "[curr_bed_type]",
        "[vi]", "[vi_0]", "[vi_1]", "[vi_2]", "[vi_3]", "[vi_99]", "[vi_]", "[vi_x]", "[vi_1x]", "[vi_-1]",
        "[vf]", "[vf_2]", "[vfn_1]", "[vin_1]", "[vs]", "[vs_1]", "[vs_2]", "[vb_1]", "[vp_1]", "[vfp_1]", "[vpts_1]",
        "[vi_empty]", "[vi_empty_0]", "[i7_1]", "[nonexistent]", "[nonexistent_1]", "[no_such_var_2]",
        "[vi[idx1]]", "[vi[idx5]]", "[vi[idxneg]]", "[vi[idxs]]", "[vi[idxf]]", "[vi[nonexistent]]", "[vi [ idx1 ] ]",
        "[vec_[idx1]]", "[i7[idx1]]", "[vi_empty[idx1]]", "[vi[1]]", "[vi idx1]", "[vi[idx1]",
        "[vi[idx1] ]", "[1]", "[if]", "[a_]", "[x_1]", "[Upper]", "[nozzle_temperature_0]", "[nozzle_temperature_2]",
        "[nozzle_temperature]", "[filament_type]", "[filament_type_2]", "[filament_settings_id_1]", "[spiral_mode]",
        "[nozzle_diameter_1]", "[layer_height]", "[ovonly]", "[i1]", "[SLIC3R_PP_TEST]", "[version]",
        // scalar and vector references in expressions
        "{vi[0]}", "{vi[1]}", "{vi[2]}", "{vi[3]}", "{vi[-1]}", "{vi[i2]}", "{vi[i1+1]}", "{vi[ 1 ]}", "{vi[1.5]}",
        "{vi[\"1\"]}", "{vi[btrue]}", "{vi[]}", "{vi[1}", "{vi}", "{vf}", "{vf1}", "{vfn}", "{vfn[1]}", "{vin[1]}",
        "{vs}", "{vs[1]}", "{vs[2]}", "{vb}", "{vb[0]}", "{vp}", "{vp[1]}", "{vfp[1]}", "{vpts[0]}",
        "{vi_empty[0]}", "{vs_empty[0]}", "{i7[0]}", "{s1[0]}", "{pt}", "{pc}", "{fop}", "{curr_bed_type}",
        "{wall_generator}", "{print_sequence}", "{timelapse_type}", "{z_hop_types[1]}", "{z_hop_types}",
        "{nozzle_diameter}", "{nozzle_diameter[0]}", "{nozzle_diameter[1]}", "{nozzle_temperature}",
        "{nozzle_temperature[2]}", "{nozzle_temperature_initial_layer[2]}", "{filament_flow_ratio}",
        "{filament_flow_ratio[2]}", "{retraction_length}", "{max_layer_height}", "{bed_exclude_area}",
        "{bed_exclude_area[2]}", "{printable_area[1]}", "{extruder_offset}", "{extruder_offset[0]}",
        "{filament_map}", "{filament_map[1]}", "{wipe[1]}", "{wipe}", "{spiral_mode}", "{enable_prime_tower}",
        "{printer_notes}", "{printer_model}", "{ovonly}", "{i1}", "{layer_height}", "{nonexistent}", "{Nonexistent + 1}",
        "{SLIC3R_PP_TEST}", "{version}",
        // line widths, percentages and their ratio_over chains
        "{line_width}", "{outer_wall_line_width}", "{inner_wall_line_width}", "{sparse_infill_line_width}",
        "{top_surface_line_width}", "{support_line_width}", "{initial_layer_line_width}",
        "{internal_solid_infill_line_width}", "{skeleton_infill_line_width}", "{odd_line_width}",
        "{sparse_infill_density}", "{sparse_infill_anchor}", "{sparse_infill_anchor_max}", "{seam_slope_start_height}",
        "{seam_slope_gap}", "{spiral_mode_max_xy_smoothing}", "{filament_scarf_height}", "{filament_scarf_height[0]}",
        "{filament_scarf_gap}", "{vertical_shell_speed[1]}",
        // numbers
        "{1}", "{007}", "{0}", "{-0}", "{2147483647}", "{2147483648}", "{-2147483648}", "{-2147483647 - 1}",
        "{99999999999}", "{1.}", "{.5}", "{1.5}", "{1e5}", "{1E5}", "{1e+5}", "{1e-5}", "{1.5e3}", "{1e}", "{1e+}",
        "{5e}", "{1.e2}", "{.5e1}", "{.}", "{1x}", "{0x10}", "{1.2.3}", "{1e309}", "{1e308}", "{1e-320}", "{4.9e-324}",
        "{1e-400}", "{123456789012345678901234567890}", "{123456789012345678901234567890.5}",
        "{0.1234567890123456789012345}", "{00000000000000000001234.5}", "{000000000000000000012345}",
        "{12345678901234567.5}", "{1234567890123456789.25}", "{0.30000000000000004}", "{1e-307}", "{1e-308}",
        "{2.5e-310}", "{18446744073709551615.5}", "{18446744073709551616.5}", "{0.000000000000000000001}",
        "{1e2147483647}", "{1e2147483648}", "{1/3}", "{1.0/3}", "{2/3.0*3}", "{10%3}", "{-10%3}", "{10.5%3}",
        "{-7/2}", "{7/-2}", "{1/0}", "{1%0}", "{1.0/0}", "{1/0.0}", "{1%0.0}", "{imin/-1}", "{imin%-1}",
        "{ibig+1}", "{ibig*2}", "{-imin}", "{0.1+0.2}", "{1e20*1e20}", "{1e300*1e300}", "{-1e300*1e300}",
        "{-(0.0)}", "{-d0}", "{dsmall}", "{dlarge}", "{dlarge*10}", "{1/7.0}", "{100000.0}", "{1000000.0}",
        "{999999.5}", "{0.0001}", "{0.00001}", "{123456.7}",
        // strings
        "{\"\"}", "{\"abc\"}", "{\"a\\\"b\"}", "{\"a\\\\b\"}", "{\"a\\nb\"}", "{\"{inner}\"}", "{\"[inner]\"}",
        "{\"abc}", "{\"abc\\", "{\"ab\" + \"cd\"}", "{\"ab\" + 1}", "{1 + \"ab\"}", "{\"ab\" + 1.5}", "{\"x\" + true}",
        "{\"x\" + vi[0] + vf[2]}", "{\"x\" - 1}", "{\"x\" * 2}", "{\"\xc3\xa9\"}", "{ \"spaced\" }",
        // if / elsif / else
        "{if true}yes{endif}", "{if false}yes{endif}", "{if true}yes{else}no{endif}", "{if false}yes{else}no{endif}",
        "{if i7 == 7}seven{elsif i7 == 8}eight{else}other{endif}", "{if i7 == 8}eight{elsif i7 == 7}seven{endif}",
        "{if i7 > 1}a{elsif i7 > 2}b{else}c{endif}", "{if false}a{elsif false}b{elsif true}c{else}d{endif}",
        "{if false}a{elsif false}b{endif}", "{if true}\n  G28\n{endif}\n", "  {if true} x {endif}  ",
        "{if i7}yes{endif}", "{if s1}yes{endif}", "{if 1}yes{endif}", "{if}yes{endif}", "{if true yes{endif}",
        "{if true}yes", "{if true}yes{", "{if true}yes{else}", "{if true}yes{else}no", "{if true}yes{endif",
        "{if true}yes{end}", "{if true}yes{endif }", "{ if true }yes{ endif }", "{if true}{if false}a{else}b{endif}{endif}",
        "{if true}a{else}b{else}c{endif}", "{if true}a{elsif}b{endif}", "{if true}a{elsif 1}b{endif}",
        "{if true}a{else}{nonexistent}{endif}", "{if false}{nonexistent}{else}b{endif}",
        "{if true}a{elsif nonexistent}b{endif}", "{if true}a{elsif 1/0 == 1}b{endif}", "{else}", "{endif}",
        "{elsif true}", "a{else}b", "{if true}[i7]{else}[nonexistent]{endif}", "{if true}{ }{endif}",
        "{if (i7 == 7) and (d1 > 1)}both{endif}", "{if i7 == 7 and d1 > 1}both{endif}", "{if not bfalse}nb{endif}",
        "{if !bfalse}nb{endif}", "{if filament_type[0] == \"PLA\"}pla{endif}", "{if filament_type[1] != \"PLA\"}np{endif}",
        "{if curr_bed_type == \"Textured PEI Plate\"}pei{endif}", "{if curr_bed_type==\"Cool Plate\"}cool{endif}",
        "{if spiral_mode}vase{endif}", "{if wipe[0]}w{endif}", "{if vi[1] == 5}v{endif}",
        "{if printer_notes =~ /.*X1.*/}x1{endif}", "{if s1 =~ /a.c/}m{endif}", "{if s1 !~ /a.c/}m{endif}",
        "line1\n{if true}line2\n{endif}line3\n{nonexistent}\nline5", "a\n\nb\n{1 +}\nc",
        // ternary
        "{(true ? 1 : 2)}", "{(false ? 1 : 2)}", "{(i7 > 3 ? \"big\" : \"small\")}", "{(true ? 1 : 1/0)}",
        "{(1 ? 1 : 2)}", "{(true ? 1)}", "{(true ? : 2)}", "{(true ? 1 : )}", "{(true ? false ? 1 : 2 : 3)}",
        "{(false ? 1 : true ? 2 : 3)}", "{true ? 1 : 2}",
        // logic
        "{(true and false)}", "{(true or false)}", "{(true && true)}", "{(false || false)}", "{(not true)}",
        "{(!true)}", "{(! true)}", "{(notx)}", "{(orange)}", "{(andy)}", "{(truex)}", "{(elsifoo)}", "{(if_x)}",
        "{(true and)}", "{(true or)}", "{(1 and true)}", "{(true or 1)}", "{(false and (1/0 == 1))}",
        "{(true andfalse)}", "{(true&&false)}", "{(true||false)}", "{(!= 1)}", "{(1 = 1)}", "{(1 == )}",
        "{(1 < )}", "{(1 <> 2)}", "{(1 << 2)}", "{(true == true)}", "{(true != false)}", "{(true < false)}",
        "{(true == 1)}", "{(\"a\" < \"b\")}", "{(\"b\" > \"a\")}", "{(\"10\" < \"9\")}", "{(10 < \"9\")}",
        "{(1.5 == \"1.5\")}", "{(1 == 1.000000001)}", "{(1 == 1.0000001)}", "{(0.1 + 0.2 == 0.3)}",
        // regex
        "{(s1 =~ /abc/)}", "{(s1 =~ /ab/)}", "{(s1 =~ /a.*/)}", "{(s1 =~ /^abc$/)}", "{(s1 =~ /[a-c]+/)}",
        "{(s1 =~ /[^x]{3}/)}", "{(s1 =~ /a(b|x)c/)}", "{(s1 =~ /(a)(b)\\2?c/)}", "{(s1 !~ /abc/)}",
        "{(s1 =~ /ABC/)}", "{(s10 =~ /\\d+/)}", "{(s10 =~ /\\d{2}/)}", "{(s10 =~ /\\d{3,}/)}", "{(s1 =~ /\\w+/)}",
        "{(snl =~ /.*/)}", "{(s0 =~ //)}", "{(s0 =~ /a?/)}", "{(s1 =~ /a\\/b/)}", "{(s1 =~ / abc/)}",
        "{(s1 =~ /(abc/)}", "{(s1 =~ /abc)/)}", "{(s1 =~ /[abc/)}", "{(s1 =~ /*abc/)}", "{(s1 =~ /a**/)}",
        "{(s1 =~ /a{2,1}/)}", "{(s1 =~ /a\\/)}", "{(s1 =~ /abc)}", "{(s1 =~ abc)}", "{(s1 =~ )}", "{(i7 =~ /7/)}",
        "{(d1 =~ /1.5/)}", "{(\"PRINTER_VENDOR_BBL\" =~ /.*BBL.*/)}", "{(s1 =~ /a|/)}", "{(s1 =~ /(?:a)bc/)}",
        "{(s1 =~ /a(?=b)bc/)}", "{(s1 =~ /a(?!x)bc/)}", "{(s1 =~ /a.+?c/)}", "{(s1 =~ /a*+abc/)}",
        "{(s1 =~ /[[:alpha:]]+/)}", "{(s1 =~ /\\Aabc\\z/)}", "{(s1 =~ /\\babc\\b/)}",
        // functions
        "{min(1, 2)}", "{max(1, 2)}", "{min(1.5, 2)}", "{max(-1, -1.5)}", "{min(\"a\", 1)}", "{min(1)}", "{min 1, 2}",
        "{min(1, 2}", "{min(1 2)}", "{min()}", "{max(ibig, imin)}", "{digits(5, 3)}", "{zdigits(5, 3)}",
        "{digits(-5, 4)}", "{zdigits(-5, 4)}", "{digits(3.14159, 7, 2)}", "{zdigits(3.14159, 7, 2)}",
        "{zdigits(-3.14159, 8, 3)}", "{digits(2.5, 3)}", "{digits(3.5, 3)}", "{digits(-2.5, 3)}", "{digits(1, 100)}",
        "{digits(1, -5)}", "{digits(1.5, 4, 100)}", "{digits(1.5, 4, -2)}", "{digits(1, 2.0)}", "{digits(1, 2, 1.0)}",
        "{digits(\"a\", 2)}", "{digits(1, 2, 3, 4)}", "{digits(1, 2 3)}", "{digits(1, \"2\")}", "{digits(1)}",
        "{digits(dpi, 0, 10)}", "{int(3.7)}", "{int(-3.7)}", "{int(3)}", "{int(\"3\")}",
        "{int(1e10)}", "{int(-1e10)}", "{round(2.5)}", "{round(-2.5)}", "{round(2.4999)}", "{round(1e10)}",
        "{floor(-0.5)}", "{ceil(-0.5)}", "{floor(2)}", "{ceil(2.000001)}", "{floor(true)}", "{ceil(\"a\")}",
        "{round(true)}", "{int}", "{int(}", "{int(1}", "{round 1}", "{random(1, 2)}", "{filament_change(2)}",
        "{filament_change(1)}{nozzle_diameter}", "{filament_change(2)}{nozzle_diameter}", "{filament_change(1.7)}[vi]",
        "{filament_change(2)}[nozzle_temperature]", "{filament_change(0)}{line_width}", "{filament_change()}",
        "{filament_change(1, 2)}",
        // parse errors at several lines and columns
        "line one\nline two {1 +} rest\nline three", "{1 + }", "{1 +    }", "{1 + \n}", "{(1}", "{(1 + 2}", "{(}",
        "{1 2}", "{-}", "{+}", "{!}", "{not}", "{*1}", "{1 * }", "{1 / }", "{1 % }", "{1 - }", "{ 1 +* 2}", "{vi[}",
        "{vi[1 2]}", "{i7 i7}", "{\"a\" \"b\"}", "{true false}", "{if 1 == 1}", "x\ny\nz{", "\xc3\xa9\xc3\xa9{1 +}",
        "[\xc3\xa9t\xc3\xa9]", "{\xc3\xa9t\xc3\xa9}", "{ab\xc3\xa9}", "{\xc2\xa0i7}", "{i7\xc2\xa0}",
    };
    for (const std::string &t : P)
        run_case("syn", 'P', 0, false, t);
    // The same with the override configuration and other current extruders.
    for (const std::string &t : P) {
        run_case("syn", 'P', 1, true, t);
    }
    // random() with and without a generator.
    for (const std::string &t : {"{random(1, 6)}", "{random(1, 6)} {random(1, 6)} {random(1, 6)}", "{random(0.0, 1.0)}",
                                 "{random(-5, 5.5)}", "{random(3, 3)}", "{random(5, 1)}", "{random(imin, ibig)}",
                                 "{random(0, 1000000)}", "{random(\"a\", 1)}", "{random(1)}", "{random(1.5, 1.5)}",
                                 "{random(1, 6) + random(1, 6) * 10}", "{digits(random(0.0, 100.0), 8, 4)}"}) {
        run_case("syn", 'R', 0, false, t);
        run_case("syn", 'P', 0, false, t);
    }
}

// Variables, assignments, the functions of vectors and tables, and the statements.
static void gen_variables()
{
    const std::vector<std::string> T = {
        // statements, semicolons and blocks
        "{;}", "{;;}", "{i7;}", "{i7;i1}", "{i7;i1;}", "{;i7}", "{;;i7;;d1;;}", "{i7 ; \n i1 }", "{i7 d1}", "{\"a\";\"b\"}", "{i7;nonexistent}",
        "{i7;;}", "{i7,i1}", "{i7:i1}", "{1;2;3}x{4;5}", "{i7;[i1]}", "{i7;{i1}}",
        "{if true then \"a\" endif}", "{if true then \"a\"; endif}", "{if false then \"a\"; else \"b\" endif}",
        "{if false then \"a\" elsif true then \"b\" else \"c\" endif}", "{if false then \"a\" elsif false then \"b\" else \"c\" endif}",
        "{if i7 == 7 then \"seven\"; \"!\" elsif i7 == 8 then \"eight\" endif; \"end\"}", "{if true then endif}", "{if true then ; endif}",
        "{if true then ;; endif}", "{if true then \"a\" \"b\" endif}", "{if true then else endif}", "{if false then else \"b\" endif}",
        "{if false then else \"b\";; endif}", "{if true then \"a\"}", "{if true then \"a\";}", "{if true then \"a\" else}", "{if true \"a\" endif}",
        "{if true then \"a\" else \"b\" else \"c\" endif}", "{if true then if false then \"a\" else \"b\" endif endif}",
        "{if true then if false then \"a\" else \"b\" endif; \"c\" endif}", "{if true}a{else \"b\" endif}", "{if true then \"a\" else}b{endif}",
        "{if false then \"a\" else}b{endif}", "{if false}a{elsif true then \"b\" endif}", "{if false then \"a\" elsif true}b{endif}",
        "{if true then \"a\" endif if false then \"b\" else \"c\" endif}", "{if true then \"a\" endif \"b\"}", "{\"a\"; if true then \"b\" endif; \"c\"}",
        "{\"a\" if true then \"b\" endif}", "{if 1 then \"a\" endif}", "{if then \"a\" endif}", "{if}", "{if true}", "{if true then}", "{then}", "{endif}", "{else}",
        "{if true then 1/0 endif}", "{if false then 1/0 endif}", "{if false then nonexistent endif}", "{if true then \"x\" else nonexistent endif}",
        "{if false then local a = nonexistent; endif}", "{if false then oi = \"a\"; endif; oi}", "{if false then oi = nonexistent + 1 endif}",
        "{if false then vi[100] endif}", "{if false then vi[-1] endif}", "{if false then vi[\"a\"] endif}", "{if false then vi[1 endif}",
        "{if false then s1 - 1 endif}", "{if false then -s1 endif}", "{if false then digits(s1, s1, s1) endif}", "{if false then interpolate_table(s1, (s1, s1)) endif}",
        "{if false then interpolate_table(1, (2, 1), (1, 2)) endif}", "{if false then one_of(1, 2) endif}", "{if false then s1 =~ /(/ endif}",
        "{if false then size(i7) endif}", "{if false then empty(i7) endif}", "{if false then is_nil(vi) endif}", "{if false then random(1, 2) endif}",
        "{if false then (1 ? 1 : 2) endif}", "{if false then oi = (1, \"a\", true) endif}", "{if false then oi = repeat(-1, 2) endif}", "{if false then true ? 1 : 2 endif}",
        "{if false then if true then \"a\" else \"b\" endif endif}", "{if false}{if true}a{else}b{endif}{else}c{endif}", "{if false}[nonexistent]{endif}",
        "{if false}[vi[nonexistent]]{endif}", "{if false}{elsif nonexistent}{endif}", "{if true}{elsif nonexistent}b{endif}", "{if true}a{elsif 1}b{endif}",
        "{if false}a{elsif 1}b{endif}", "{if true}a{elsif true}b{else}c{endif}", "{if true}a{elsif 1/0 == 1}b{else}c{endif}",
        "{if false}a{if true}b{endif}c{elsif true}d{endif}", "{if false then \"\\q\" endif}", "{\"\\q\"}", "{\"a\\tb\"}", "{\"a\\r\\n\"}",
        "{if true}\xc3\xa9{endif}", "{if true then \"\xc3\xa9\" endif}", "{if true then \xc3\xa9 endif}", "{\"\xc3\xa9\" + \"x\"}", "{i7 + \xc3\xa9}", "{i7} \xc3\xa9 {i7\xc3\xa9}",
        "\xc3\xa9 {if true}a{endif} \xc3\xa9 {endif}",
        // local variables
        "{local a = 1}{a}", "{local a = 1;}{a}", "{local a = 1; a}", "{local a = 1; a + 1}", "{local a = 1.5; a}", "{local a = \"x\"; a + a}", "{local a = true; a}",
        "{local a = 1; local b = a + 1; a; b}", "{local a = 1; a = 2; a}", "{local a = 1; a = 2.7; a}", "{local a = 1; a = \"x\"; a}", "{local a = 1.5; a = 2; a}",
        "{local a = \"x\"; a = 2; a}", "{local a = \"x\"; a = 2.5; a}", "{local a = \"x\"; a = true; a}", "{local a = true; a = 1}", "{local a = true; a = false; a}",
        "{local a = 1; local a = 2; a}", "{local a = 1; local a = 2.7; a}", "{local a = 1; local a = \"x\"}", "{local a = 1; local a = (1, 2)}", "{local a = (1, 2); local a = 3}",
        "{local a = (1, 2); local a = (3, 4, 5); a[2]}", "{local a = (1, 2); local a = (3.7, \"x\")}", "{local a = (1, 2); local a = (); size(a)}", "{local a = ()}",
        "{local a = (5); a}", "{local a = (5); a[0]}", "{local a = (5) + 1; a}", "{local a = (5 + 1) * 2; a}", "{local a = (1, 2); a[0]; a[1]; a[2]}", "{local a = (1, 2.5); a[0]; \" \"; a[1]}",
        "{local a = (1, \"x\"); a[0] + a[1]}", "{local a = (1, true)}", "{local a = (true, false); a[0]; a[1]}", "{local a = (\"x\", true, 1.5); a[0]; a[1]; a[2]}", "{local a = (1.5, true)}",
        "{local a = (1, )}", "{local a = (1 2)}", "{local a = (, 1)}", "{local a = (1, 2}", "{local a = (1}", "{local a = repeat(3, 1); a[0]; a[1]; a[2]; size(a)}", "{local a = repeat(3, \"x\"); a[2]}",
        "{local a = repeat(2, 1.5); a[1]}", "{local a = repeat(2, true); a[1]}", "{local a = repeat(0, 1); size(a)}", "{local a = repeat(0, 1); a[0]}", "{local a = repeat(-1, 1)}",
        "{local a = repeat(1.5, 1)}", "{local a = repeat(\"x\", 1)}", "{local a = repeat(3)}", "{local a = repeat 3, 1}", "{local a = repeat(3, 1}", "{local a = repeat(3 1)}", "{local a = repeat(, 1)}", "{local a = repeat(1, )}",
        "{local a = (1, 2); local a = repeat(3, 7); a[2]}", "{local a = (1, 2); local a = repeat(3, \"x\")}", "{local a = (1, 2); a = repeat(3, 7); a[2]}", "{local a = 1; a = repeat(3, 7)}",
        "{local a = 1; local a = repeat(3, 7)}", "{repeat(3, 7)}", "{local a = vi}", "{local a = vi[1]; a}", "{local a = (vi[0], vi[1]); a[1]}", "{local a = (vi)}",
        "{local a}", "{local}", "{local = 1}", "{local 1 = 1}", "{local a =}", "{local a = ;}", "{local a == 1}", "{locala = 1}", "{local a = 1", "{local if = 1}", "{local local = 1}", "{local then = 1; then}",
        "{local i7 = 1}", "{local layer_height = 1}", "{local oi = 1}", "{local ovonly = 1}", "{a = 1}", "{i7 = 1}", "{layer_height = 0.1}", "{vi[0] = 1}", "{vi = (1, 2)}", "{i7 = (1)}", "{vi = vi}", "{vi = repeat(1, 1)}",
        "{local a = 1; {a}}", "{local a = 1}[a]", "{local a = (1, 2)}[a_0]", "{local a = 1; local b = \"b\"; b + a}", "{if true then local a = 1; endif; a}", "{if true}{local a = 1}{endif}{a}", "{if false}{local a = 1}{endif}{a}",
        "{local a = 1; a = a + 1; a = a * 10; a}", "{local a = 0.1; a = a + 0.2; a}", "{local s = \"\"; s = s + \"x\"; s = s + 1; s}", "{local a = i7 > 3; a}", "{local a = i7 > 3 ? \"big\" : \"small\"; a}", "{local a = true ? (1) : 2; a}",
        "{local a = 1; a[0]}", "{local a = 1; a[0] = 2}", "{local a = 1; -a; a}", "{local a = 5 ; local a1 = 6; a; a1}", "{local a = 1 local b = 2}", "{local a = 1; a 2}",
        // elements and vectors
        "{local a = (1, 2, 3); a[1] = 7; a[0]; a[1]; a[2]}", "{local a = (1, 2, 3); a[1] = 7.9; a[1]}", "{local a = (1, 2, 3); a[3] = 7}", "{local a = (1, 2, 3); a[-1] = 7}", "{local a = (1, 2, 3); a[\"0\"] = 7}", "{local a = (1, 2, 3); a[1.0] = 7}",
        "{local a = (1, 2, 3); a[1] = \"x\"}", "{local a = (1, 2, 3); a[1] = true}", "{local a = (\"x\", \"y\"); a[1] = 1.5; a[1]}", "{local a = (true, false); a[1] = true; a[1]}", "{local a = (true, false); a[1] = 1}", "{local a = (1.5, 2.5); a[0] = 7; a[0]}",
        "{local a = (1, 2, 3); a = 7}", "{local a = (1, 2, 3); a = (7); a[0]; size(a)}", "{local a = (1, 2, 3); a = (7, 8); a[1]; size(a)}", "{local a = (1, 2, 3); a = (); size(a)}", "{local a = (1, 2, 3); a = (7, \"x\")}", "{local a = (1, 2, 3); a[0] = (7, 8)}",
        "{local a = (1, 2, 3); a[1] = (7); a[0]; size(a)}", "{local a = (1, 2, 3); a[1] = repeat(2, 9); a[1]; size(a)}", "{local a = (1, 2, 3); local b = (4, 5); a = b; a[1]; size(a)}", "{local a = (1, 2, 3); local b = (4.5, 5); a = b}", "{local a = (1.5, 2); local b = (4, 5); a = b}",
        "{local a = (\"x\"); local b = (4, 5); a = b}", "{local a = (true); local b = (4, 5); a = b}", "{local a = (1, 2, 3); a = i7}", "{local a = (1, 2, 3); a = vi; a[0]}", "{local a = (1, 2, 3); a = vi[1]}", "{local a = (1, 2, 3); a = vin}", "{local a = (1.5, 2); a = vf; a[1]}",
        "{local a = (1.5, 2); a = vfn}", "{local a = (1.5, 2); a = vp}", "{local a = (1, 2, 3); a = a; a[2]}", "{local a = (1, 2, 3); a = nonexistent}", "{local a = (1, 2, 3); a = vi + 1}", "{local a = (1, 2, 3); a = -1}", "{local a = (1, 2, 3); a = }", "{local a = (1, 2, 3); a[] = 1}",
        "{local a = (1, 2, 3); a [ 1 ] = 5 ; a[1]}", "{local a = (1, 2, 3); a[1 = 5}", "{local a = (1, 2, 3); a[a[0]] = a[2]; a[1]}", "{local a = (1, 2, 3); local i = 0; a[i + 1] = 9; a[1]}",
        // output variables
        "{oi}", "{oi = 5; oi}", "{oi = 5.9; oi}", "{oi = \"x\"}", "{oi = true}", "{of = 2; of}", "{of = 2.25; of}", "{of = \"x\"}", "{os = \"x\"; os}", "{os = 2.5; os}", "{os = true; os}", "{ob = true; ob}", "{ob = 1}", "{op = 12.5; op}", "{op = true}", "{op}",
        "{ofp = 1}", "{ofp}", "{opt = 1}", "{opt}", "{ovi[0] = 9; ovi[0]}", "{ovi[0] = 9.9; ovi[0]}", "{ovi[5] = 9}", "{ovi[-1] = 9}", "{ovi = 9}", "{ovi = (9, 8); ovi[1]}", "{ovi = (9.9, 8); ovi[0]}", "{ovi = repeat(4, 2); size(ovi)}", "{ovi = ovf}", "{ovi = vi; ovi[2]}", "{ovi = ()}", "{ovi}",
        "{ovf[1] = oi; ovf[1]}", "{ovf = (1, 2); ovf[0]}", "{ovf[1] = \"a\"}", "{ovf = repeat(2, true)}", "{ovs[1] = 1; ovs[1]}", "{ovs = (1, 2.5, true); ovs[1]}", "{ovs = repeat(2, 1.5)}", "{ovs = vs; ovs[1]}", "{ovs = vi}", "{ovb[1] = true; ovb[1]}", "{ovb[1] = 1}", "{ovb = (true, 1)}", "{ovb = repeat(3, true)}", "{ovb = repeat(3, 1)}", "{ovb = vi}",
        "{ovp[0] = 5; ovp[0]}", "{ovp = (1, 2); ovp[0]}", "{ovp = repeat(2, 1); ovp[0]}", "{ovp = vp; ovp[0]}", "{ovp = vf}", "{ovpt[0] = 1}", "{ovpt[0]}", "{ovpt = (1, 2)}", "{ove[0] = 1}", "{ove[0]}", "{ove = (1, 2); ove[1]}", "{ovin[1]}", "{ovin[1] = 5; ovin[1]}", "{ovin[0]}", "{ovin = vi}", "{ovin = vin}", "{oi[0]}", "{oi[0] = 1}",
        "[oi]", "[ovi_0]", "{if true then oi = 5; endif}{oi}", "{if false then oi = 5; endif}{oi}", "{oi = 5; nonexistent}", "{oi = oi + 1; oi = oi + 1; oi}", "{oi = (5)}{oi}", "{oi = (5, 6)}", "{oi = ()}", "{oi = (\"x\")}", "{os = (5); os}", "{ob = (true); ob}", "{ofp = (1)}", "{oi = vi}", "{oi = vi[0]; oi}", "{oi = repeat(1, 1)}",
        // functions of vectors
        "{size(vi)}", "{size(vi_empty)}", "{size(i7)}", "{size(vi[0])}", "{size(nonexistent)}", "{size(1)}", "{size()}", "{size vi}", "{size(vi}", "{size(filament_type)}", "{size(ovi)}", "{empty(vi)}", "{empty(vi_empty)}", "{empty(i7)}", "{empty(vs_empty)}", "{empty(vi[0])}", "{empty(1)}", "{size(vi) + 1}", "{1 + size(vi)}", "{size(vi) == 3}", "{not empty(vi)}",
        "{is_nil(vin[1])}", "{is_nil(vin[0])}", "{is_nil(vin[5])}", "{is_nil(vin)}", "{is_nil(vi[1])}", "{is_nil(i7)}", "{is_nil(vi_empty[0])}", "{is_nil(1)}", "{is_nil(nonexistent)}", "{is_nil(vfn[1]) ? 0 : vfn[1]}", "{is_nil(vfn[0]) ? 0 : vfn[0]}", "{is_nil(filament_retraction_length[0])}", "{filament_retraction_length[0]}", "{nozzle_temperature_initial_layer[2]}", "{is_nil vin[1]}", "{is_nil(vin[1]}",
        // one_of
        "{one_of(\"abc\", \"abc\")}", "{one_of(\"abc\", \"x\", \"abc\")}", "{one_of(\"abc\", \"x\", \"y\")}", "{one_of(\"abc\", /a.*/)}", "{one_of(\"abc\", ~\"a.*\")}", "{one_of(\"abc\", \"a.*\")}", "{one_of(\"abc\", /x/, ~\"b.*\", \"abc\")}", "{one_of(\"abc\")}", "{one_of(\"abc\",)}", "{one_of(\"abc\", \"x\",)}", "{one_of(\"abc\", \"x\" \"abc\")}", "{one_of(\"abc\" \"abc\")}", "{one_of()}", "{one_of(1, 2)}", "{one_of(\"1\", 1)}",
        "{one_of(\"abc\", /(/)}", "{one_of(\"abc\", ~\"(\")}", "{one_of(\"abc\", ~1)}", "{one_of(\"abc\", ~)}", "{one_of(s1, \"abc\")}", "{one_of(filament_type[0], \"PLA\", \"PETG\")}", "{one_of(filament_type[0], \"PLA\", nonexistent)}", "{if one_of(filament_type[0], \"PLA\", \"PETG\")}y{else}n{endif}", "{one_of(\"abc\", \"abc\", 1)}", "{one_of(\"abc\", 1, \"abc\")}", "{one_of(1, /1/)}", "{one_of(1)}", "{one_of(\"a\" + \"b\", \"ab\")}", "{one_of((\"a\" + \"b\"), \"ab\")}",
        "{one_of(\"abc\", \"abc\") and true}", "{one_of(\"abc\", \"abc\") + 1}", "{1 + one_of(\"abc\", \"abc\")}", "{one_of(\"abc\", \"abc\") == 1}", "{-one_of(\"abc\", \"abc\")}", "{not one_of(\"abc\", \"abc\")}", "{one_of(\"a/b\", /a\\/b/)}", "{one_of \"a\"}", "{one_of(\"abc\", \"abc\" ; 1)}",
        // interpolate_table
        "{interpolate_table(1, (0, 0), (2, 10))}", "{interpolate_table(0, (0, 0), (2, 10))}", "{interpolate_table(2, (0, 0), (2, 10))}", "{interpolate_table(1.5, (0, 0), (1, 10), (2, 5))}", "{interpolate_table(1, (0, 0), (1, 10), (2, 5))}", "{interpolate_table(3, (0, 0), (2, 10))}", "{interpolate_table(-1, (0, 0), (2, 10))}",
        "{interpolate_table(2.00005, (0, 0), (2, 10))}", "{interpolate_table(-0.00005, (0, 3), (2, 10))}", "{interpolate_table(2.0001, (0, 0), (2, 10))}", "{interpolate_table(-0.0001, (0, 3), (2, 10))}", "{interpolate_table(1, (1, 5))}", "{interpolate_table(1.00001, (1, 5))}", "{interpolate_table(2, (1, 5))}", "{interpolate_table(0.5, (0, 1), (0.00005, 2), (1, 3))}", "{interpolate_table(0.00002, (0, 1), (0.00005, 2), (1, 3))}",
        "{interpolate_table(1, (2, 0), (0, 10))}", "{interpolate_table(1, (0, 0), (2, 10), (1, 5))}", "{interpolate_table(1, (0, 0), (0, 10), (2, 5))}", "{interpolate_table(0, (0, 0), (0, 10), (2, 5))}", "{interpolate_table(\"a\", (0, 0), (2, 10))}", "{interpolate_table(1, (\"a\", 0), (2, 10))}", "{interpolate_table(1, (0, \"a\"), (2, 10))}", "{interpolate_table(1, (0, true), (2, 10))}",
        "{interpolate_table(1, (0, 0) (2, 10))}", "{interpolate_table(1, (0, 0), (2, 10),)}", "{interpolate_table(1, (0, 0), 2)}", "{interpolate_table(1)}", "{interpolate_table()}", "{interpolate_table 1}", "{interpolate_table(1, (0), (2, 10))}", "{interpolate_table(1, (0, 0, 0))}", "{interpolate_table(1, (0, 0), (2, 10)}", "{interpolate_table(1, (0 0))}", "{interpolate_table(1, (0, 0}",
        "{interpolate_table(i7, (0, 0), (10, 100))}", "{interpolate_table(layer_height, (0.1, 20), (0.2, 24), (0.3, 30))}", "{interpolate_table(0.25, (0.1, 20), (0.2, 24), (0.3, 30))}", "{interpolate_table((1 + 2), (0, 0), (10, 100))}", "{interpolate_table(1 + 2, (0, 0), (10, 100))}", "{interpolate_table(0.1, (0.0, 0.1), (0.3, 0.7))}", "{interpolate_table(0.7, (0.1, 1.1), (0.9, 3.3))}", "{int(interpolate_table(0.7, (0.1, 1.1), (0.9, 3.3)) * 1000)}",
        "{interpolate_table(1, (0, 0), (2, 10)) + 1}", "{interpolate_table(1, (0, 0), (2, 10)) + \"x\"}", "{interpolate_table(1, (0, 0), (2, 10)) - \"x\"}", "{interpolate_table(1, (0, 0), (2, 10)) and true}", "{interpolate_table(1, (-1, -(2)), (2, 10))}", "{local v = interpolate_table(outer_wall_speed[0], (0, 0), (300, 12)); round(v)}", "{interpolate_table(123.456, (0, 0.1), (200, 17.3))}",
        // the conditional operator
        "{true ? 1 : 2}", "{false ? 1 : 2}", "{true ? 1 : nonexistent}", "{false ? nonexistent : 2}", "{true ? nonexistent : 2}", "{i7 > 3 ? \"big\" : \"small\"}", "{true ? false ? 1 : 2 : 3}", "{true ? 1}", "{true ? 1 :}", "{true ? : 1}", "{1 ? 1 : 2}", "{true ? 1 : 2 + 5}", "{(true ? 1 : 2) + 5}", "{false ? 1 : true ? 2 : 3}", "{true ? 1/0 : 2}", "{false ? 1/0 : 2}",
        "{true ? vi[0] : vi[100]}", "{\"a\" + (true ? \"b\" : \"c\")}", "{true ? \"a\" : 1}; {false ? \"a\" : 1}", "{i7 == 7 and true ? \"y\" : \"n\"}", "{true ? 1 : 2 ? 3 : 4}", "{true ? \"a\" + 1 : \"b\" + 2}",
        // comparisons without parentheses, words that are no functions here
        "{1 == 1}", "{1 < 2 and 2 < 3}", "{s1 =~ /a.*/}", "{s1 !~ /a.*/ or true}", "{floor(1.5)}", "{ceil(1.5)}", "{filament_change(1)}", "{inf}", "{min(1, 2) + max(1, 2)}", "{round(1.5) + int(2.7)}", "{+ 5}", "{+\"a\"}", "{--5}", "{- -5}", "{!!true}", "{not not true}", "{!(i7 == 7)}", "{min(nonexistent, 1)}",
        "{random(1, 6)}", "{random(1, 6); random(1, 6); random(1, 6)}", "{random(0.0, 1.0)}", "{local r = random(1, 6); r == r}", "{digits(5, 3); zdigits(5, 3); digits(1.5, 6, 2)}", "{digits(true, 3)}", "{user}", "{version}",
        // global variables without other templates
        "{global g = 1; g}", "{global g = 1; local g = 2}", "{local g = 1; global g = 2}", "{global g = 1; global g = 2; g}", "{global g = (1, 2); global g = (3, 4); g[1]}", "{global g = (1, 2); g = (3, 4); g[1]}", "{global i7 = 1}", "{global oi = 1}", "{global g}", "{global g = repeat(2, 3); g[1] = 5; g[1]}", "{if false then global g = 1; endif; g}",
    };
    for (const std::string &t : T) {
        run_seq("syn", t);
        // Without output variables, and without a place for global variables.
        run_case("syn", 'P', 0, false, t);
    }
    // Global variables keep their value between the templates, local variables do not.
    const std::vector<std::vector<std::string>> S = {
        {"{global g = 1}", "{g}", "{g = g + 1; g}", "{g}"},
        {"{local a = 1}", "{a}"},
        {"{global g = 1}", "{local g = 2}", "{global g = 5; g}", "{g = \"x\"}", "{g}"},
        {"{global g = (1, 2, 3)}", "{g[1] = 7}", "{g[0]};{g[1]};{g[2]}", "{g = (4, 5)}", "{size(g)}", "{global g = 1}", "{global g = ()}", "{empty(g)}"},
        {"{oi = oi + 1}", "{oi = oi + 1}", "{oi}", "{ovi[0] = oi}", "{ovi[0] + ovi[1]}"},
        {"{global a = oi; global b = a * 2; oi = b}", "{oi}", "{a}{b}"},
        {"{global s = \"a\"}", "{s = s + 1; s = s + 2.5; s = s + true}", "{s}", "{s = vi[0]}", "{s}"},
        {"{global t = true}", "{if t}yes{else}no{endif}{t = not t}", "{if t}yes{else}no{endif}{t = not t}", "{if t}yes{else}no{endif}"},
        {"{if true then global g = 1; nonexistent endif}", "{g}"},
        {"{global x1 = 0.1; x1 = x1 + 0.2}", "{x1 == 0.3}", "{x1 * 1000000}"},
        {"{random(1, 100)}", "{random(1, 100)}", "{random(0.0, 1.0)}", "{random(1, 100)}"},
        {"{global g = (\"a\", \"b\")}", "[g_0]", "[g]", "{g[0] + g[1]}", "{g[0] = 1; g[0] + g[1]}"},
    };
    for (const std::vector<std::string> &s : S) {
        run_seq("syn", 0, s);
        run_seq("u1", 1, s);
    }
    // Every right side for every left side.
    const std::vector<std::string> left = {
        "oi", "of", "os", "ob", "op", "ofp", "opt", "ovi", "ovf", "ovs", "ovb", "ovp", "ovpt", "ove", "ovin", "ovi[1]", "ovf[1]", "ovs[1]", "ovb[1]", "ovp[1]", "ovpt[1]", "ove[0]", "ovin[1]", "ovi[7]", "oi[0]",
        "local n", "global n", "i7", "vi", "vi[0]",
    };
    const std::vector<std::string> values = {"1", "-2.75", "\"a\"", "true", "vi", "vf", "vs", "vb", "vin", "vi[1]", "vf[0]", "vs[0]", "vb[0]", "vin[1]", "pt", "pc", "i7", "d1", "s1", "btrue", "nonexistent", "1/0"};
    for (const std::string &l : left) {
        for (const std::string &v : values)
            for (const std::string &f : {"%", "(%)", "(%, 2)", "(%, \"b\")", "(%, false)", "repeat(2, %)", "(%) + 1", "true ? % : 5"}) {
                std::string t = f;
                t.replace(t.find('%'), 1, v);
                run_seq("syn", "{" + l + " = " + t + "}");
            }
        run_seq("syn", "{" + l + " = ()}");
        run_seq("syn", "{" + l + " = }");
    }
    // Assigning to variables that a template made.
    for (const std::string &first : {"1", "1.5", "\"a\"", "true", "(1, 2)", "(1.5, 2)", "(\"a\", \"b\")", "(true, false)"})
        for (const std::string &second : {"3", "2.75", "\"b\"", "false", "(3)", "(3, 4)", "(2.75)", "(\"b\")", "(false, true)", "repeat(3, 4)", "repeat(1, \"b\")", "vi", "vf", "vs", "vb", "vin", "vi[0]"})
            for (const std::string &how : {"", "local ", "global "})
                run_seq("syn", std::string("{local n = ") + first + "; " + how + "n = " + second + "}{n}{n[0]}");
}

static std::string utf8(unsigned int cp)
{
    std::string o;
    if (cp < 0x80) {
        o += char(cp);
    } else if (cp < 0x800) {
        o += char(0xc0 | (cp >> 6));
        o += char(0x80 | (cp & 0x3f));
    } else if (cp < 0x10000) {
        o += char(0xe0 | (cp >> 12));
        o += char(0x80 | ((cp >> 6) & 0x3f));
        o += char(0x80 | (cp & 0x3f));
    } else {
        o += char(0xf0 | (cp >> 18));
        o += char(0x80 | ((cp >> 12) & 0x3f));
        o += char(0x80 | ((cp >> 6) & 0x3f));
        o += char(0x80 | (cp & 0x3f));
    }
    return o;
}

// Characters outside ASCII are only allowed in text blocks and string literals.
static void gen_bytes()
{
    std::vector<unsigned int> cps = {0x7f, 0x80, 0xa0, 0xe9, 0x7ff, 0x800, 0x20ac, 0xffff, 0x10000, 0x1f600, 0x10ffff};
    for (unsigned int cp = 1; cp < 0x80; ++cp)
        cps.push_back(cp);
    for (unsigned int cp : cps) {
        std::string c = utf8(cp);
        run_case("syn", 'P', 0, false, "{" + c + "}");
        run_case("syn", 'P', 0, false, "{i7" + c + "}");
        run_case("syn", 'P', 0, false, "{i7 " + c + " i1}");
        run_case("syn", 'P', 0, false, "[" + c + "]");
        run_case("syn", 'P', 0, false, "[i7" + c + "]");
        run_case("syn", 'P', 0, false, "{\"" + c + "\"}");
        run_case("syn", 'P', 0, false, "{\"\\" + c + "\"}");
        run_case("syn", 'P', 0, false, c + "{i7}" + c);
    }
}

// Regular expressions: patterns over subjects through `=~` and `!~`.
static void gen_regex()
{
    const std::vector<std::string> subjects = {"", "abc", "aaa", "ABC", "a1b2", "PRINTER_VENDOR_BBL\nPRINTER_MODEL_X1",
                                               "line1\nline2", "a.b", "a/b", "tab\there", "x y", "abcabc", "aab"};
    const std::vector<std::string> patterns = {
        "abc", "a.c", ".*", ".+", "a*", "a+", "a?", "a{2}", "a{2,}", "a{1,2}", "a{ 1 , 2 }", "a{,2}", "a{x}", "a{2",
        "a{}", "[a-c]+", "[^a-c]+", "[abc]{3}", "[-a]+", "[a-]+", "[]a]+", "[^]a]+", "[a\\]]+", "[\\d]+", "[\\w.]+",
        "[[:alpha:]]+", "[[:digit:][:alpha:]]+", "[[:upper:]]+", "[[:space:]]", "(a|b|c)+", "a(bc)?", "(?:ab)+c?",
        "^abc$", "line1$\nline2", "line1\n^line2", ".*\\bline2\\b.*", "\\Aabc\\z", "\\d+", "\\D+", "\\w+",
        "\\W+", "\\s+", "\\S+", "a\\.b", "a\\/b", "\\x41BC", "tab\\there", "(a)\\1+", "(a+)b\\1", "a*?b", "a+?",
        "a*+a", "a*+", "(?=a)abc", "(?!b)abc", "a|", "|a", "()", "(a*)*", "(a|ab)(c|bcd)", ".*PRINTER_VENDOR_BBL.*",
        ".*X1.*", "PRINTER.*", "\\n", ".", "..", "x\\sy", "[a-c]{2}[a-c]", "a{0}abc", "(abc){2}", "(a|aa)+b",
        "[^\\n]*\\n.*", "\\.", "a\\Z", "[.]", "[$]", "a\\$", "\\(", "[(]", "x?y?z?", "", "a{1,1}?", "(?:)",
        // errors
        "(", "(abc", ")", "abc)", "a)b", "[", "[abc", "[^", "[a-", "[z-a]", "*a", "+a", "?a", "a**", "(*a)", "a|*b",
        "^*", "a{2,1}", "a{3,2}b", "\\", "abc\\", "[[:foo:]]", "(?", "\\1", "(a)\\2", "a{1}{2}", "[\\", "\\xZZ",
        "a??b", "a++b", "(a))", "((a)", "[a", "a[b-a]c", "0123456789abcdef(", "0123456789abcdef0123456789(",
    };
    for (const std::string &pat : patterns)
        for (const std::string &subj : subjects)
            run_case("syn", 'P', 0, false, "{(\"" + subj + "\" =~ /" + pat + "/)}");
    for (const std::string &pat : {"abc", "a.c", "(", "[a-c]+", "\\d"})
        for (const std::string &subj : subjects)
            run_case("syn", 'P', 0, false, "{(\"" + subj + "\" !~ /" + pat + "/)}");
}

static void gen_boolean()
{
    const std::vector<std::string> B = {
        "true", "false", "", " ", "1", "i7", "layer_height", "layer_height == 0.2", "layer_height==0.12",
        "nozzle_diameter[0]==0.4", "nozzle_diameter[0] == 0.4 and nozzle_diameter[1] == 0.6",
        "nozzle_diameter[0]==0.6", "printer_notes=~/.*PRINTER_VENDOR_BBL.*/", "printer_notes=~/.*X1.*/",
        "printer_notes!~/.*X1.*/", "printer_notes=~/PRINTER_VENDOR_BBL/", "printer_model==\"Bambu Lab X1 Carbon\"",
        "printer_model == \"Bambu Lab X1 Carbon\" or printer_model == \"Bambu Lab P1S\"",
        "wall_loops > 2 && spiral_mode", "not spiral_mode", "!enable_prime_tower", "(wall_loops >= 3) ? true : false",
        "wall_loops ? true : false", "curr_bed_type==\"Textured PEI Plate\"", "filament_type[0]==\"PLA\"",
        "filament_type[2]==\"TPU\" || filament_type[2]==\"PETG\"", "layer_height", "\"true\"", "true false", "true }",
        "{true}", "[layer_height]", "nonexistent", "nonexistent == 1", "layer_height ==", "(true", "true)",
        "1 + 1 == 2", "1 + 1", "min(layer_height, 0.1) < 0.15", "ovonly == \"from override\"", "i1 == 100", "i1 == 1",
        "layer_height == 0.12", "line_width == 0", "spiral_mode == 1", "  true  ", "\ttrue\n", "\n\nfalse",
        "true\nand false", "true and\n\n  nonexistent", "filament_map[1] == 2", "random(1, 2) == 1",
        "filament_change(1) == \"\"", "digits(1, 2) == \" 1\"", "sparse_infill_density == 15",
        "sparse_infill_anchor > 1",
    };
    for (const std::string &t : B) {
        run_case("syn", 'B', 0, false, t);
        run_case("syn", 'B', 0, true, t);
    }
    const std::vector<std::string> &ops = operand_set();
    for (const std::string &a : ops)
        for (const std::string &op : {"==", "!=", "<", ">=", "and", "or"})
            for (const std::string &b : {"1", "1.5", "\"a\"", "true", "i7", "d1", "s1", "btrue"})
                run_case("syn", 'B', 0, false, a + " " + op + " " + b);
}

static void gen_profiles(const std::string &profiles)
{
    std::set<std::string> seen;
    for (const std::string &t : profile_templates(profiles + "/Snapmaker", seen)) {
        run_case("u1", 'P', 0, false, t);
        run_case("u1", 'P', 1, true, t);
        run_seq("u1", 3, {t});
    }
    // The other makers' templates, for their language: a variable the U1 does not have is an error.
    for (const std::string &t : profile_templates(profiles, seen))
        run_seq("u1", 1, {t});
}

// ---------------------------------------------------------------------------------------------
// The PlaceholderParser methods
// ---------------------------------------------------------------------------------------------

static void dump_config(const char *name, const DynamicConfig &c)
{
    printf("api %s %zu", name, c.keys().size());
    for (const std::string &k : c.keys()) {
        // The clock: written by its type only.
        if (k == "timestamp" || k == "year" || k == "month" || k == "day" || k == "hour" || k == "minute" || k == "second") {
            printf(" %s %d CLOCK", hex(k).c_str(), int(c.option(k)->type()));
            continue;
        }
        printf(" %s %d %s", hex(k).c_str(), int(c.option(k)->type()), hex(c.option(k)->serialize()).c_str());
    }
    printf("\n");
}

static void dump_keys(const char *name, const std::vector<std::string> &keys)
{
    printf("api %s %zu", name, keys.size());
    for (const std::string &k : keys)
        printf(" %s", hex(k).c_str());
    printf("\n");
}

static void gen_api()
{
    PlaceholderParser pp;
    dump_config("ctor", pp.config());
    printf("api external %d\n", pp.external_config() == nullptr ? 0 : 1);
    pp.clear_config();
    dump_config("clear", pp.config());
    DynamicPrintConfig a;
    a.set_deserialize_strict("layer_height", "0.2");
    a.set_deserialize_strict("wall_loops", "3");
    a.set_deserialize_strict("filament_type", "PLA;PETG");
    a.set_deserialize_strict("nozzle_diameter", "0.4,0.6");
    dump_keys("diff1", pp.config_diff(a));
    printf("api apply1 %d\n", pp.apply_config(a) ? 1 : 0);
    dump_config("after_apply1", pp.config());
    dump_keys("diff2", pp.config_diff(a));
    printf("api apply2 %d\n", pp.apply_config(a) ? 1 : 0);
    DynamicPrintConfig b = a;
    b.set_deserialize_strict("layer_height", "0.3");
    b.set_deserialize_strict("wall_loops", "4");
    b.set_deserialize_strict("top_shell_layers", "5");
    dump_keys("diff3", pp.config_diff(b));
    pp.apply_only(b, {"layer_height", "top_shell_layers"});
    dump_config("after_apply_only", pp.config());
    pp.set("s", std::string("str"));
    pp.set("i", 5);
    pp.set("u", (unsigned int)7);
    pp.set("bo", true);
    pp.set("d", 2.5);
    pp.set("v", std::vector<std::string>{"x", "y z"});
    pp.set("o", new ConfigOptionPercent(12.5));
    dump_config("after_set", pp.config());
    DynamicPrintConfig c;
    c.set_deserialize_strict("z_hop", "0.4,0.6");
    c.set_deserialize_strict("wall_loops", "9");
    pp.apply_config(std::move(c));
    dump_config("after_apply_move", pp.config());
    printf("api option_i %s\n", pp.option("i") ? hex(pp.option("i")->serialize()).c_str() : "null");
    printf("api option_nope %s\n", pp.option("nope") ? hex(pp.option("nope")->serialize()).c_str() : "null");
    pp.update_timestamp();
    dump_config("after_timestamp", pp.config());
    const ConfigOptionString *ts = pp.config().option<ConfigOptionString>("timestamp");
    printf("api timestamp_len %zu\n", ts ? ts->value.size() : 0);
    DynamicConfig tc;
    PlaceholderParser::update_timestamp(tc);
    dump_config("static_timestamp", tc);
    printf("api env %s\n", pp.option("SLIC3R_PP_TEST") ? hex(pp.option("SLIC3R_PP_TEST")->serialize()).c_str() : "null");
    PlaceholderParser pp2;
    printf("api env2 %s\n", pp2.option("SLIC3R_PP_TEST") ? hex(pp2.option("SLIC3R_PP_TEST")->serialize()).c_str() : "null");
    printf("api env_empty %s\n", pp2.option("SLIC3R_PP_EMPTY") ? hex(pp2.option("SLIC3R_PP_EMPTY")->serialize()).c_str() : "null");
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: gen <references/SnapmakerOrca/resources/profiles>\n");
        return 1;
    }
    std::string profiles = argv[1];
    // apply_env_variables(): "SLIC3R_" variables, the value up to the first white space. update_user_name(): USER.
    setenv("SLIC3R_PP_TEST", "  hello world", 1);
    setenv("SLIC3R_PP_EMPTY", "", 1);
    setenv("USER", "someone", 1);

    define_env("syn", synthetic_config(), synthetic_ppv(), synthetic_ovr(), synthetic_out());
    define_env("u1", profile_config(profiles + "/Snapmaker", "Snapmaker U1 (0.4 nozzle)", "0.20mm Standard @Snapmaker U1 (0.4 nozzle)", "Snapmaker PLA"),
               gcode_placeholders(), gcode_override(), gcode_outputs());

    gen_api();
    gen_handwritten();
    gen_variables();
    gen_boolean();
    gen_bytes();
    gen_regex();
    gen_operators();
    gen_profiles(profiles);
    return 0;
}
