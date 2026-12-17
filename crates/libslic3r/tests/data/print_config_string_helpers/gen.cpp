// Generator of the vectors of tests/print_config_string_helpers_native_parity.rs: the helpers of
// PrintConfig.cpp at the pin (references/BambuStudio/src/libslic3r) that its anonymous namespace and its
// file-local templates hold: SplitStringAndRemoveDuplicateElement (PrintConfig.cpp:27-46), ReplaceString
// (:48-57), the template trim_option_values (:1494-1505, instantiated for Strings, Ints, Floats and Bools as
// DynamicPrintConfig::update_filament_config_values_for_multiple_extruders calls it, :10289-10317),
// is_filament_extruder_override_key (:95-99) over every key of print_config_def and a few that are not keys,
// enum_names_from_keys_map (:504-515), assign_printer_technology_to_unknown (:1487-1492) and
// DynamicPrintConfig::handle_legacy (PrintConfig.hpp:726-727).
//
// The program compiles PrintConfig.cpp into itself (so that the functions of its anonymous namespace and its
// templates can be called) and links the engine's libslic3r for the rest. Build with the compile and link
// line of a libslic3r source of a built tree of the Bambu Studio engine (docs/building.md, -DENGINE=bambu:
// its defines and include directories, the override layer libslic3r/bambustudio before the pin,
// -std=c++17 -O3 -DNDEBUG, the forced include of cgal_54_compat.hpp, then libslic3r_core and the libraries
// it links), then:
//   ./gen > vectors.txt
//
// Line format (strings as the hex of their bytes, `-` when empty):
//   split <hex str> <hex separator> <n> <hex element>...   (the set in its order)
//   repl <hex str> <hex old> <hex new> <hex result>
//   trim <type s|i|f|b> <n values> <value>... <n indices> <index>... -> <n> <value>...
//        (an f value is the 16 hexadecimal digits of the double's bits, an s value hex, i and b decimal)
//   key <hex key> <0|1>
//   enum <n> <hex key> <value>... -> <n names> <hex name>...
//   legacy <hex key> <hex value> -> <hex key> <hex value>   (DynamicPrintConfig::handle_legacy)
//   tech <technology> <n> <technology of each definition>... -> <technology of each definition after>
//        (technologies as PrinterTechnology's values: 0 ptFFF, 1 ptSLA, 2 ptUnknown, 3 ptAny)
// Fixed cases first, then cases made from an xorshift generator over a small alphabet.
#include "libslic3r/PrintConfig.cpp"

#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace Slic3r;

static uint64_t s = 0x5EED1048B0B0CAFEull;
static uint64_t rnd() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }

static std::string hex(const std::string &v)
{
    if (v.empty()) return "-";
    std::string r;
    char b[3];
    for (unsigned char c : v) { snprintf(b, sizeof(b), "%02x", c); r += b; }
    return r;
}

static std::string rnd_string(const char *alphabet, size_t max_len)
{
    size_t n = rnd() % (max_len + 1), a = strlen(alphabet);
    std::string r;
    for (size_t i = 0; i < n; ++i) r += alphabet[rnd() % a];
    return r;
}

static void split_case(const std::string &str, const std::string &sep)
{
    std::set<std::string> r = SplitStringAndRemoveDuplicateElement(str, sep);
    printf("split %s %s %zu", hex(str).c_str(), hex(sep).c_str(), r.size());
    for (const std::string &e : r) printf(" %s", hex(e).c_str());
    printf("\n");
}

static void repl_case(const std::string &str, const std::string &old_str, const std::string &new_str)
{
    std::string r = str;
    ReplaceString(r, old_str, new_str);
    printf("repl %s %s %s %s\n", hex(str).c_str(), hex(old_str).c_str(), hex(new_str).c_str(), hex(r).c_str());
}

static void print_indices(const std::vector<int> &idx)
{
    printf(" %zu", idx.size());
    for (int i : idx) printf(" %d", i);
}

static std::vector<int> rnd_indices(size_t n_values)
{
    std::vector<int> idx(rnd() % 5);
    for (int &i : idx) {
        uint64_t k = rnd() % 10;
        // mostly in range, sometimes past the end (get_at gives the first value) or negative (as size_t: past the end)
        i = k < 7 ? int(rnd() % n_values) : (k < 9 ? int(n_values + rnd() % 3) : -1 - int(rnd() % 2));
    }
    return idx;
}

static void trim_strings(const std::vector<std::string> &values, const std::vector<int> &idx)
{
    ConfigOptionStrings opt(values);
    printf("trim s %zu", values.size());
    for (const std::string &v : values) printf(" %s", hex(v).c_str());
    print_indices(idx);
    trim_option_values<ConfigOptionStrings, std::string>(&opt, idx);
    printf(" -> %zu", opt.values.size());
    for (const std::string &v : opt.values) printf(" %s", hex(v).c_str());
    printf("\n");
}

static void trim_ints(const std::vector<int> &values, const std::vector<int> &idx)
{
    ConfigOptionInts opt(values);
    printf("trim i %zu", values.size());
    for (int v : values) printf(" %d", v);
    print_indices(idx);
    trim_option_values<ConfigOptionInts, int>(&opt, idx);
    printf(" -> %zu", opt.values.size());
    for (int v : opt.values) printf(" %d", v);
    printf("\n");
}

static void trim_floats(const std::vector<double> &values, const std::vector<int> &idx)
{
    ConfigOptionFloats opt(values);
    uint64_t u;
    printf("trim f %zu", values.size());
    for (double v : values) { memcpy(&u, &v, 8); printf(" %016llx", (unsigned long long) u); }
    print_indices(idx);
    trim_option_values<ConfigOptionFloats, double>(&opt, idx);
    printf(" -> %zu", opt.values.size());
    for (double v : opt.values) { memcpy(&u, &v, 8); printf(" %016llx", (unsigned long long) u); }
    printf("\n");
}

static void trim_bools(const std::vector<unsigned char> &values, const std::vector<int> &idx)
{
    ConfigOptionBools opt;
    opt.values = values;
    printf("trim b %zu", values.size());
    for (unsigned char v : values) printf(" %d", int(v));
    print_indices(idx);
    trim_option_values<ConfigOptionBools, unsigned char>(&opt, idx);
    printf(" -> %zu", opt.values.size());
    for (unsigned char v : opt.values) printf(" %d", int(v));
    printf("\n");
}

int main()
{
    // SplitStringAndRemoveDuplicateElement: as DynamicPrintConfig's "unprintable" filament lists call it
    // (separator ","), and other separators; never an empty separator (the loop does not advance).
    const char *fixed_split[][2] = {
        {"", ","}, {"a", ","}, {"a,b", ","}, {"b,a,b", ","}, {",", ","}, {",,", ","}, {"a,", ","}, {",a", ","},
        {"1,2,3,2,1", ","}, {"PLA,PETG,PLA", ","}, {"a;;b;;a", ";;"}, {"a;;;b", ";;"}, {"abab", "ab"},
        {"aaa", "aa"}, {"x y  z", " "}, {"no separator", "#"},
    };
    for (auto &c : fixed_split) split_case(c[0], c[1]);
    for (int k = 0; k < 400; ++k) {
        std::string sep = rnd_string(",;ab", 2);
        if (sep.empty()) sep = ",";
        split_case(rnd_string("ab,;", 12), sep);
    }
    // ReplaceString: never an empty old string (the search would not advance past an empty replacement).
    const char *fixed_repl[][3] = {
        {"", "a", "b"}, {"a", "a", "b"}, {"aaa", "a", "aa"}, {"aaa", "aa", "a"}, {"abcabc", "bc", ""},
        {"abcabc", "abc", "abcabc"}, {"\\n\\n", "\\n", "\n"}, {"x", "y", "z"}, {"aXa", "a", "aa"},
    };
    for (auto &c : fixed_repl) repl_case(c[0], c[1], c[2]);
    for (int k = 0; k < 400; ++k) {
        std::string old_str = rnd_string("ab", 3);
        if (old_str.empty()) old_str = "a";
        repl_case(rnd_string("abc", 12), old_str, rnd_string("abc", 4));
    }
    // trim_option_values: values never empty (get_at of an empty vector throws).
    for (int k = 0; k < 120; ++k) {
        size_t n = 1 + rnd() % 4;
        std::vector<std::string> sv(n);
        std::vector<int> iv(n);
        std::vector<double> fv(n);
        std::vector<unsigned char> bv(n);
        for (size_t i = 0; i < n; ++i) {
            sv[i] = rnd_string("xyz;", 4);
            iv[i] = int(rnd() % 2001) - 1000;
            fv[i] = double(int64_t(rnd() % 2000001) - 1000000) / 997.0;
            bv[i] = (unsigned char) (rnd() % 2);
        }
        trim_strings(sv, rnd_indices(n));
        trim_ints(iv, rnd_indices(n));
        trim_floats(fv, rnd_indices(n));
        trim_bools(bv, rnd_indices(n));
    }
    // enum_names_from_keys_map: maps of 0-6 keys to values 0-7 (repeated values: the last key in map order wins).
    for (int k = 0; k < 150; ++k) {
        t_config_enum_values keys;
        for (size_t i = 0, n = rnd() % 7; i < n; ++i) keys[rnd_string("abc", 3) + "k"] = int(rnd() % 8);
        t_config_enum_names names = enum_names_from_keys_map(keys);
        printf("enum %zu", keys.size());
        for (const auto &kv : keys) printf(" %s %d", hex(kv.first).c_str(), kv.second);
        printf(" -> %zu", names.size());
        for (const std::string &n : names) printf(" %s", hex(n).c_str());
        printf("\n");
    }
    // assign_printer_technology_to_unknown: option maps of 0-5 definitions of random technologies.
    for (int k = 0; k < 100; ++k) {
        t_optiondef_map options;
        for (size_t i = 0, n = rnd() % 6; i < n; ++i)
            options["o" + std::to_string(i)].printer_technology = PrinterTechnology(rnd() % 4);
        PrinterTechnology tech = PrinterTechnology(rnd() % 4);
        printf("tech %d %zu", int(tech), options.size());
        for (const auto &kv : options) printf(" %d", int(kv.second.printer_technology));
        assign_printer_technology_to_unknown(options, tech);
        printf(" ->");
        for (const auto &kv : options) printf(" %d", int(kv.second.printer_technology));
        printf("\n");
    }
    // is_filament_extruder_override_key over every key of the definition, then some that are not keys.
    for (const auto &kv : print_config_def.options)
        printf("key %s %d\n", hex(kv.first).c_str(), int(is_filament_extruder_override_key(kv.first)));
    for (const char *k : {"filament_retract_length_nc", "filament_retraction_length_nc", "retraction_length",
                          "filament_retraction_lengt", "filament_retraction_length ", "xfilament_wipe"})
        printf("key %s %d\n", hex(k).c_str(), int(is_filament_extruder_override_key(k)));
    // DynamicPrintConfig::handle_legacy (PrintConfig.hpp:726-727, which calls PrintConfigDef::handle_legacy,
    // PrintConfig.cpp:8306-8494): every string literal of PrintConfigDef::handle_legacy as a key, with six values,
    // then every key of the definition with the value "1".
    static const char *legacy_words[] = {"%", "0", "1", "10%", "2", "5%", "acceleration", "adaptive_layer_height", "ams_filament_load_time", "ams_filament_unload_time", "apply_top_surface_compensation", "bed_size", "bed_temperature", "bed_temperature_difference", "bed_temperature_initial_layer", "bottom_solid_infill_flow_ratio", "bridge_fan_speed", "can_add_auxiliary_fan", "can_switch_nozzle_type", "chamber_temperature", "change_filament_gcode", "compatible_machine_expression_group", "compatible_printers_condition_cummulative", "compatible_prints_condition_cummulative", "compatible_process_expression_group", "cooling", "default_nozzle_volume_type", "different_settings_to_system", "duplicate", "duplicate_grid", "enable_prime_tower", "enable_wipe_tower", "enforce_support_layers", "ensure_vertical_shell_thickness", "extra_flush_volume", "extruder_type", "extruder_variant_list", "filament_extruder_variant", "filament_map_mode", "filament_prime_volume", "filament_type", "g0", "hollow", "infill_anchor", "infill_anchor_max", "infill_extruder", "inherits_cummulative", "inherits_group", "initial_layer_flow_ratio", "initial_layer_print_height", "initial_layer_speed", "inner-outer-inner wall", "internal_solid_infill_speed", "long_retraction_when_cut", "max_print_speed", "max_volumetric_extrusion_rate_slope_negative", "max_volumetric_extrusion_rate_slope_positive", "max_volumetric_speed", "none", "normal", "nozzle_hrc", "nozzle_type", "nozzle_volume_type", "only_one_wall_top", "outer_wall_speed", "overhang_fan_speed", "overhang_fan_threshold", "perimeter_extruder", "prime_tower_brim_width", "prime_tower_feedrate_factor_nozzle_0_2", "prime_tower_feedrate_factor_nozzle_0_4", "prime_tower_feedrate_factor_nozzle_0_6", "prime_tower_feedrate_factor_nozzle_0_8", "prime_tower_line_width_nozzle_0_2", "prime_tower_line_width_nozzle_0_4", "prime_tower_line_width_nozzle_0_6", "prime_tower_line_width_nozzle_0_8", "prime_tower_ramming_line_width_nozzle_0_2", "prime_tower_ramming_line_width_nozzle_0_4", "prime_tower_ramming_line_width_nozzle_0_6", "prime_tower_ramming_line_width_nozzle_0_8", "prime_tower_width", "prime_volume", "print_center", "print_extruder_variant", "printer_extruder_variant", "reduce_infill_retraction", "remove_bed_leveling", "remove_extrusion_calibration", "remove_freq_sweep", "retraction_distance_when_cut", "rotate", "scale", "slow_down_for_layer_cooling", "solid_infill_extruder", "solid_infill_filament", "spaghetti_detector", "sparse_infill_anchor", "sparse_infill_anchor_max", "sparse_infill_filament", "support_angle", "support_base_pattern", "support_closing_radius", "support_filament", "support_interface_filament", "support_interface_speed", "support_material_angle", "support_material_enforce_layers", "support_material_extruder", "support_material_interface_extruder", "support_object_xy_distance", "support_remove_small_overhangs", "support_sharp_tails", "support_transition_line_width", "support_transition_speed", "support_type", "support_with_sheath", "timelapse_no_toolhead", "timelapse_type", "tool_change_gcode", "top_surface_speed", "tree", "tree_support_brim_width", "tree_support_collision_resolution", "tree_support_with_infill", "wall_filament", "wall_infill_order", "wall_sequence", "wipe_tower_brim_width", "wipe_tower_per_color_wipe", "wipe_tower_width", "wiping_volume", "z_hop_type"};
    const char *legacy_values[] = {"", "0", "1", "10%", "none"};
    DynamicPrintConfig legacy_config;
    auto legacy = [&legacy_config](const std::string &key, const std::string &value) {
        t_config_option_key k = key;
        std::string v = value;
        legacy_config.handle_legacy(k, v);
        printf("legacy %s %s -> %s %s\n", hex(key).c_str(), hex(value).c_str(), hex(k).c_str(), hex(v).c_str());
    };
    const size_t n_words = sizeof(legacy_words) / sizeof(legacy_words[0]);
    for (const char *w : legacy_words) {
        for (const char *v : legacy_values) legacy(w, v);
        legacy(w, legacy_words[rnd() % n_words]);
    }
    for (const auto &kv : print_config_def.options) legacy(kv.first, "1");
    return 0;
}
