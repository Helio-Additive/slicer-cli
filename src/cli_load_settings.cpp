// cli_load_settings.cpp — see cli_load_settings.hpp.
//
// A line-by-line port. "B nnnn" cites BambuStudio.cpp at 5873b5f and
// "O nnnn" OrcaSlicer.cpp at 31f6803; ENGINE_ORCA blocks are where the two
// official CLIs differ.
#include "cli_load_settings.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>

#include <boost/algorithm/string/join.hpp>
#include <boost/algorithm/string/predicate.hpp>
#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
#include <nlohmann/json.hpp>

#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
#include "libslic3r/FilamentMixer.hpp"
#endif
#include "libslic3r/CustomGCode.hpp"
#include "libslic3r/FlushVolCalc.hpp"
#include "libslic3r/LocalesUtils.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/Utils.hpp"
#ifdef ENGINE_BAMBU
#include "CLIUtils.hpp"   // references/BambuStudio/src at 7aff212
#endif
#ifndef ENGINE_ORCA
#include "libslic3r/FilamentRemapper.hpp"
#include "libslic3r/FilamentMixer.hpp"
#endif

#include "cli_events.hpp"
#include "cli_nozzle_diameter.hpp"
#include "cli_project_load.hpp"
#include "desktop_presets.hpp"
#include "cli_user_presets.hpp"
#ifdef ENGINE_SNAPMAKER
#include "cli_snapmaker.hpp"
#endif

namespace slicer_cli {
namespace {

using namespace Slic3r;
using json = nlohmann::json;

#ifdef ENGINE_ORCA
using FloatsN = ConfigOptionFloats;   // OrcaSlicer's nozzle_diameter and friends are not nullable
using BoolsN  = ConfigOptionBools;
#else
using FloatsN = ConfigOptionFloatsNullable;
using BoolsN  = ConfigOptionBoolsNullable;
#endif

#ifdef ENGINE_SNAPMAKER
// Snapmaker Orca predates the OrcaSlicer 2.4 per-extruder variant tables: its
// tree has neither the *_options_with_variant option lists
// (Slic3r::printer_options_with_variant_1 and friends, Preset.hpp) nor
// ConfigOptionVectorBase::set_with_restore. The sets below therefore have the
// same content they would have for this engine — no option is a variant
// table — and are empty; the plain set_at() copies stay.
const std::set<std::string> printer_options_with_variant_1;
const std::set<std::string> printer_options_with_variant_2;
const std::set<std::string> print_options_with_variant;
const std::set<std::string> filament_options_with_variant;
const std::set<std::string> empty_options;

// The Snapmaker fork names the standard nozzle volume type nvtNormal
// (references/SnapmakerOrca/src/libslic3r/PrintConfig.hpp:348-352 at bac6fd5,
// 0); OrcaSlicer 2.4 calls it nvtStandard. Same value.
constexpr NozzleVolumeType nvtStandard = NozzleVolumeType::nvtNormal;

#endif

// B 682-683 / O 545-546.
const std::set<std::string> gcodes_key_set = {"filament_end_gcode", "filament_start_gcode", "change_filament_gcode",
    "layer_change_gcode", "machine_end_gcode", "machine_pause_gcode", "machine_start_gcode", "template_custom_gcode",
    "printing_by_object_gcode", "before_layer_change_gcode", "time_lapse_gcode", "wrapping_detection_gcode"};

/// load_default_gcodes_to_config (B 685-745; O 548-604): every G-code key
/// present, empty when the file has none.
void load_default_gcodes_to_config(DynamicPrintConfig& config, Preset::Type type) {
    if (config.size() == 0)
        return;
    if (type == Preset::TYPE_PRINTER) {
        for (const char* key : {"change_filament_gcode", "layer_change_gcode", "machine_end_gcode", "machine_pause_gcode",
                                "machine_start_gcode", "template_custom_gcode", "printing_by_object_gcode",
                                "before_layer_change_gcode", "time_lapse_gcode", "wrapping_detection_gcode"})
            config.option<ConfigOptionString>(key, true);
    } else if (type == Preset::TYPE_FILAMENT) {
        for (const char* key : {"filament_start_gcode", "filament_end_gcode"}) {
            std::vector<std::string>& values = config.option<ConfigOptionStrings>(key, true)->values;
            if (values.empty())
                values.resize(1, std::string());
        }
    }
}

/// load_key_values_from_json (B 646-680): the model_id and name of a JSON file.
void load_key_values_from_json(const std::string& file, std::map<std::string, std::string>& key_values) {
    try {
        CNumericLocalesSetter locales_setter;
        json j;
        boost::nowide::ifstream ifs(file);
        ifs >> j;
        for (auto it = j.begin(); it != j.end(); ++it) {
            if (boost::iequals(it.key(), BBL_JSON_KEY_MODEL_ID))
                key_values.emplace(BBL_JSON_KEY_MODEL_ID, it.value());
            else if (boost::iequals(it.key(), BBL_JSON_KEY_NAME))
                key_values.emplace(BBL_JSON_KEY_NAME, it.value());
        }
    } catch (...) {
    }
}

/// The lambda load_config_file (B 2248-2315; O 1880-1947): a settings file
/// with its type, name, filament id and origin; "system" or "User" only.
int load_config_file(const std::string& file, DynamicPrintConfig& config, std::string& config_type,
                     std::string& config_name, std::string& filament_id, std::string& config_from, std::string& why) {
    if (!boost::filesystem::exists(file)) {
        why = "cannot find the settings file " + file;
        return CLI_FILE_NOTFOUND;
    }
    try {
        std::map<std::string, std::string> key_values;
        std::string reason;
#ifdef ENGINE_SNAPMAKER
        // The flow-type words of Bambu Studio and OrcaSlicer, read as this
        // engine's (cli_snapmaker.hpp convert_flow_type_spelling).
        ConfigSubstitutionContext substitutions(ForwardCompatibilitySubstitutionRule::Enable);
        substitutions.substitutions =
            config.load_from_json(file, ForwardCompatibilitySubstitutionRule::Enable, key_values, reason);
        convert_flow_type_spelling(config, substitutions, file);
#else
        config.load_from_json(file, ForwardCompatibilitySubstitutionRule::Enable, key_values, reason);
#endif
        if (!reason.empty()) {
            why = "cannot load settings from " + file + ": " + reason;
            return CLI_CONFIG_FILE_ERROR;
        }
        config_name = key_values[BBL_JSON_KEY_NAME];
        if (auto from_iter = key_values.find(BBL_JSON_KEY_FROM); from_iter != key_values.end())
            config_from = from_iter->second;
        // "from" may be empty: the desktop's own "Export current configs"
        // writes it that way (PresetBundle.cpp 5965 at b0bfca52d), and the file
        // is then an ordinary settings file, a person's rather than a vendor
        // bundle's. Anything else it says is refused.
        if (!config_from.empty() && config_from != "system" && config_from != "User" && config_from != "user") {
            why = file + " says it is from '" + config_from + "'; a settings file must be from \"system\" or \"User\"";
            return CLI_CONFIG_FILE_ERROR;
        }
        if (auto type_iter = key_values.find(BBL_JSON_KEY_TYPE); type_iter != key_values.end())
            config_type = type_iter->second;
        // "type" may be missing too (a preset the desktop saved from the
        // panel: Config.cpp 1525-1527, Preset.cpp 690-696 at b0bfca52d write
        // version, name and from only). Which kind it is then comes from the
        // keys it states, and from the flag that read it - load_settings_file.
        if (config_type == "filament") {
            if (auto id_iter = key_values.find(BBL_JSON_KEY_FILAMENT_ID); id_iter != key_values.end())
                filament_id = id_iter->second;
        } else if (!config_type.empty() && config_type != "machine" && config_type != "process") {
            why = file + " is of type '" + config_type + "'; a settings file is a machine, process or filament";
            return CLI_CONFIG_FILE_ERROR;
        }
#ifdef ENGINE_SNAPMAKER
        // Snapmaker's normalize_fdm range-checks wipe_tower_filament against
        // nozzle_diameter without testing that the file has one
        // (references/SnapmakerOrca/src/libslic3r/PrintConfig.cpp:7892-7897 at
        // bac6fd5). A process file states the first and not the second (its
        // shipped "0.08mm Standard @Snapmaker U1 (0.4 nozzle)" does), and the
        // dereference crashes Snapmaker's own CLI too (Snapmaker_Orca.cpp:1743;
        // its AppRun --load-settings with that file exits 139). The check
        // cannot run without a nozzle count, so the value is held out of that
        // one call and put back unchanged.
        std::unique_ptr<ConfigOption> held_wipe_tower_filament;
        if (config.has("wipe_tower_filament") && !config.has("nozzle_diameter")) {
            held_wipe_tower_filament.reset(config.option("wipe_tower_filament")->clone());
            config.erase("wipe_tower_filament");
        }
        config.normalize_fdm();
        if (held_wipe_tower_filament)
            config.set_key_value("wipe_tower_filament", held_wipe_tower_filament.release());
#else
        config.normalize_fdm();
#endif
    } catch (const std::exception& ex) {
        why = "loading " + file + " failed: " + ex.what();
        return CLI_CONFIG_FILE_ERROR;
    }
    return 0;
}

std::string full_preset_path(const char* folder, const std::string& name) {
    return resources_dir() + "/profiles/BBL/" + folder + "/" + name + ".json";
}

/// Which kind a settings file is when it states no "type" of its own: the keys
/// only one kind of preset carries. A printer's file names its model or its
/// bed, a filament's names its material, a process's its layer height.
std::string config_type_from_keys(const DynamicPrintConfig& config) {
    for (const char* key : {"printer_model", "printer_settings_id", "printable_area", "nozzle_diameter",
                            "machine_start_gcode", "printer_variant"})
        if (config.has(key))
            return "machine";
    for (const char* key : {"filament_type", "filament_settings_id", "nozzle_temperature", "filament_diameter",
                            "filament_flow_ratio"})
        if (config.has(key))
            return "filament";
    for (const char* key : {"print_settings_id", "layer_height", "wall_loops", "sparse_infill_density"})
        if (config.has(key))
            return "process";
    return {};
}

/// load_config_file with the file's "inherits" chain resolved out of this
/// engine's bundled profiles: every settings-file flag reads its files through
/// this, so a shipped preset — a file that holds its differences from its
/// parents and nothing more — is read the way the desktop reads it. Read as
/// given, a machine preset's own 74 keys land on the project and every key its
/// parents define stays the old printer's, which slices as a hybrid of two
/// machines with no refusal at all.
///
/// A file that states neither "type" nor "from" — the desktop's own exports —
/// is taken as the kind its keys say, else as the kind `expected_type` names
/// (the flag that read it).
/// The settings a process file the caller hands over changes itself: its
/// different_settings_to_system list, and for a file that is not a system
/// preset every setting the file states (a user preset holds the settings it
/// changes over the preset it inherits). The maker's changes do not stay
/// over these.
static std::string process_file_own_changes(const std::string& file, const DynamicPrintConfig& config,
                                            const std::string& config_from) {
    std::vector<std::string> keys;
    if (const auto* own = config.option<ConfigOptionStrings>("different_settings_to_system"); own && !own->values.empty())
        unescape_strings_cstyle(own->values[0], keys);
    if (config_from != "system") {
        static const std::set<std::string> about_the_file = {
            "name", "inherits", "from", "type", "version", "setting_id", "instantiation", "is_custom_defined",
            "description", "print_settings_id", "different_settings_to_system", "compatible_printers",
            "compatible_printers_condition", "filament_id", "base_id", "renamed_from"};
        try {
            CNumericLocalesSetter locales_setter;
            json j;
            boost::nowide::ifstream ifs(file);
            ifs >> j;
            for (auto it = j.begin(); it != j.end(); ++it) {
                // A setting under an old name is read under its new one
                // (support_material_angle is support_angle), as the loader
                // reads it.
                std::string key = it.key(), value = it.value().is_string() ? it.value().get<std::string>() : it.value().dump();
                PrintConfigDef::handle_legacy(key, value);
                if (!key.empty() && !about_the_file.count(key) && config.has(key) &&
                    std::find(keys.begin(), keys.end(), key) == keys.end())
                    keys.push_back(key);
            }
        } catch (...) {
        }
    }
    keys.erase(std::remove(keys.begin(), keys.end(), std::string()), keys.end());
    return escape_strings_cstyle(keys);
}

int load_settings_file(const std::string& profiles_dir, const std::string& file, DynamicPrintConfig& config,
                       std::string& config_type, std::string& config_name, std::string& filament_id,
                       std::string& config_from, std::string& why, const char* expected_type = "") {
    if (int ret = load_config_file(file, config, config_type, config_name, filament_id, config_from, why); ret)
        return ret;
    if (config_from.empty())
        config_from = "User";
    if (config_type.empty()) {
        config_type = config_type_from_keys(config);
        if (config_type.empty() && expected_type != nullptr)
            config_type = expected_type;
        if (config_type.empty()) {
            why = file + " says no \"type\"; a settings file is a machine, process or filament. Add a \"type\" to "
                         "the file, or give it with the flag that matches it (--machine, --process, --filament, "
                         "--load-settings, --load-filaments)";
            return CLI_CONFIG_FILE_ERROR;
        }
    }
    std::string parent;
    const InheritsResolution resolved =
        apply_inherited_settings(profiles_dir, config_type, config_from, config, parent, file);
    if (resolved == InheritsResolution::NotBundled && config_from != "system") {
        // A user file whose parent is not in this engine's profiles: the
        // parent is one of the person's own presets (--user-presets), read
        // the way the engine's import loaded it, or the file is refused.
        // OrcaSlicer's command line resolves a user file's parent among the
        // system and the data folder's user presets and fails the run when
        // it is in neither (resolve_preset, OrcaSlicer.cpp 2143-2183 at
        // f92a7c0); slicing it with the parent's keys at the engine defaults
        // would print with settings nobody chose.
        DynamicPrintConfig full;
        if (!slicer_cli::preset_full_config(config_type, parent, full)) {
            why = slicer_cli::missing_parent_sentence(file, config_name, parent);
            return CLI_CONFIG_FILE_ERROR;
        }
        full.apply(config, /*ignore_nonexistent=*/true);
        config = std::move(full);
        return 0;
    }
    if (resolved == InheritsResolution::NotBundled && config_from == "system") {
        // A file that says it is a system preset of a parent this engine's
        // profiles tree does not hold cannot be completed: refuse before
        // slicing, and name the preset to pass by name instead.
        const std::string flag = config_type == "filament" ? "--filament-preset"
                                 : config_type == "process" ? "--process-preset"
                                                            : "--printer-preset";
        why = file + " is a partial preset that inherits '" + parent + "'; pass " + flag + " \"" + config_name +
              "\" instead";
        return CLI_CONFIG_FILE_ERROR;
    }
    return 0;
}

/// The printer model id of a machine file's printer_model, from
/// machine_full (B 2345-2359).
std::string printer_model_id_for(const std::string& printer_model) {
    if (printer_model.empty())
        return {};
    const std::string path = full_preset_path("machine_full", printer_model);
    if (!boost::filesystem::exists(path))
        return {};
    std::map<std::string, std::string> key_values;
    load_key_values_from_json(path, key_values);
    auto it = key_values.find(BBL_JSON_KEY_MODEL_ID);
    return it == key_values.end() ? std::string() : it->second;
}

/// The lambda compute_variant_index (B 3098-3138; O 2634-2675).
#ifndef ENGINE_SNAPMAKER
// Snapmaker Orca has no *_extruder_variant options (the OrcaSlicer 2.4 variant
// tables), so there is no variant index to compute; its callers pass an empty
// index with count_changed false, which is what this function returns for a
// settings file that states no variant.
void compute_variant_index(DynamicPrintConfig& full_config, const DynamicPrintConfig& new_config,
                           const std::string& id_name, const std::string& variant_name,
                           std::vector<int>& new_index, bool& count_changed) {
    auto curr_variant_opt = dynamic_cast<const ConfigOptionStrings*>(full_config.option(variant_name));
    auto new_variant_opt  = dynamic_cast<const ConfigOptionStrings*>(new_config.option(variant_name));
    auto curr_id_opt      = dynamic_cast<const ConfigOptionInts*>(full_config.option(id_name));
    auto new_id_opt       = dynamic_cast<const ConfigOptionInts*>(new_config.option(id_name));
    if (!new_variant_opt || !new_id_opt) {
        count_changed = false;
        return;
    }
    const int new_variant_count = int(new_variant_opt->size());
    // A settings file may state one extruder id for several variants: that
    // id is every variant's, as get_at reads it (none: no id matches).
    const auto new_id_at = [new_id_opt](int i) {
        return new_id_opt->values.empty() ? -1 : new_id_opt->get_at(size_t(i));
    };
    int curr_variant_count = 0;
    new_index.clear();
    new_index.resize(new_variant_count, -1);
    if (curr_variant_opt && curr_id_opt) {
        if (curr_variant_opt->size() != curr_id_opt->size()) {
            count_changed = false;
            return;
        }
        curr_variant_count = int(curr_variant_opt->size());
        count_changed = (curr_variant_count != new_variant_count);
    } else
        count_changed = (new_variant_count != 1);
    for (int i = 0; i < new_variant_count; i++) {
        if (curr_variant_count > 0) {
            for (int j = 0; j < curr_variant_count; j++)
                if (curr_variant_opt->values[j] == new_variant_opt->values[i] && curr_id_opt->values[j] == new_id_at(i)) {
                    new_index[i] = j;
                    break;
                }
        } else if (new_variant_opt->values[i] == "Direct Drive Standard" && new_id_at(i) == 1)
            new_index[i] = 0;
    }
}
#endif // ENGINE_SNAPMAKER

/// The lambda update_full_config (B 3141-3205; O 2677-2740).
int update_full_config(DynamicPrintConfig& full_config, const DynamicPrintConfig& config, std::set<std::string>& diff_key_sets,
                       bool variant_count_changed, const std::set<std::string>& key_set_1, const std::set<std::string>& key_set_2,
                       std::vector<int> variant_index, bool update_all = false, bool skip_gcodes = false) {
    for (const t_config_option_key& opt_key : config.keys()) {
        if (!update_all && !diff_key_sets.empty()) {
            auto iter = diff_key_sets.find(opt_key);
            if (iter != diff_key_sets.end()) {
                if (skip_gcodes && gcodes_key_set.count(opt_key)) {
                    diff_key_sets.erase(iter);
                } else {
#ifdef ENGINE_SNAPMAKER
                    // ConfigOptionVectorBase::set_with_restore is OrcaSlicer 2.4
                    // only, and this engine has no variant key sets, so
                    // variant_count_changed is always false here: the differing
                    // key keeps the project's value and is not copied, as the
                    // OrcaSlicer CLI skips it when no variant count changed.
                    (void) variant_count_changed;
                    (void) variant_index;
                    continue;
#else
                    if (variant_count_changed) {
                        int stride = 0;
                        if (key_set_1.count(opt_key) > 0)
                            stride = 1;
                        else if (key_set_2.count(opt_key) > 0)
                            stride = 2;
                        if (stride > 0) {
                            const ConfigOption* source_opt = config.option(opt_key);
                            ConfigOption* dest_opt = full_config.option(opt_key, true);
                            auto* opt_vec_src  = static_cast<const ConfigOptionVectorBase*>(source_opt);
                            auto* opt_vec_dest = static_cast<ConfigOptionVectorBase*>(dest_opt);
                            opt_vec_dest->set_with_restore(opt_vec_src, variant_index, stride);
#ifndef ENGINE_ORCA
                            continue;
#endif
                        } else
                            continue;
                    } else
                        continue;
#endif // ENGINE_SNAPMAKER
                }
            }
        }
        const ConfigOption* source_opt = config.option(opt_key);
        if (source_opt == nullptr)
            return CLI_CONFIG_FILE_ERROR;
        if (opt_key == "compatible_prints" || opt_key == "compatible_printers" || opt_key == "model_id" || opt_key == "inherits" ||
            opt_key == "dev_model_name" || opt_key == "name" || opt_key == "from" || opt_key == "type" || opt_key == "version" ||
            opt_key == "setting_id" || opt_key == "instantiation")
            continue;
        ConfigOption* dest_opt = full_config.option(opt_key, true);
        if (dest_opt == nullptr)
            return CLI_CONFIG_FILE_ERROR;
        dest_opt->set(source_opt);
    }
    return 0;
}

/// BitmapCache::parse_color4 (BambuStudio slic3r/GUI/BitmapCache.cpp
/// 555-569; the same at 31f6803): "#RRGGBB" or "#RRGGBBAA".
bool parse_color4(const std::string& scolor, unsigned char* rgba_out) {
    auto hex_digit = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        return -1;
    };
    rgba_out[0] = rgba_out[1] = rgba_out[2] = 0;
    rgba_out[3] = 255;
    if ((scolor.size() != 7 && scolor.size() != 9) || scolor.front() != '#')
        return false;
    const char* c = scolor.data() + 1;
    for (size_t i = 0; i < scolor.size() / 2; ++i) {
        const int d1 = hex_digit(*c++);
        const int d2 = hex_digit(*c++);
        if (d1 == -1 || d2 == -1)
            return false;
        rgba_out[i] = (unsigned char)(d1 * 16 + d2);
    }
    return true;
}

#ifdef ENGINE_SNAPMAKER
/// One loaded filament's flow-variant options, merged the way the desktop
/// builds them (references/SnapmakerOrca/src/libslic3r/PresetBundle.cpp:2673-2710
/// at bac6fd5): every flow-variant option holds one group per filament, as long
/// as that filament's filament_flow_support list (at least 1), and
/// filament_flow_step_size records the lengths. Filament `index` (0-based) gets
/// a group as long as the loaded preset's list; the keys in `copy` take the
/// preset's values (entry k, or its first past its end, as the desktop reads
/// them), the others keep the project's group, padded with its first value.
/// The groups after it move along. Snapmaker's own CLI writes each of these
/// options at index-1 like a one-value option (Snapmaker_Orca.cpp:2756), which
/// puts filament 2's values into filament 1's second variant once filament 1
/// has two.
static void merge_flow_variant_group(DynamicPrintConfig& project, const DynamicPrintConfig& filament, size_t index,
                                     size_t filament_count, const std::set<std::string>& copy) {
    std::vector<int> steps(filament_count, 1);
    if (const auto* sizes = project.option<ConfigOptionInts>("filament_flow_step_size"))
        for (size_t i = 0; i < filament_count && i < sizes->values.size(); ++i)
            steps[i] = std::max(1, sizes->values[i]);
    size_t start = 0;
    for (size_t i = 0; i < index; ++i)
        start += size_t(steps[i]);
    const size_t old_step = size_t(steps[index]);
    // The group is as long as the filament_flow_support the slot ends up with:
    // the loaded preset's, or the project's own when the project changed it and
    // keeps it, so the variants it keeps are not cut.
    size_t new_step = old_step;
    if (copy.count("filament_flow_support")) {
        new_step = 1;
        if (const auto* support = filament.option<ConfigOptionStrings>("filament_flow_support"); support && !support->values.empty())
            new_step = support->values.size();
    }
    for (const std::string& key : project.keys()) {
        if (!is_filament_flow_variant_option(key) && key != "filament_flow_support")
            continue;
        auto* dst = dynamic_cast<ConfigOptionVectorBase*>(project.option(key));
        if (dst == nullptr || dst->size() == 0)
            continue;
        const std::unique_ptr<ConfigOption> old_holder(dst->clone());
        const auto* old = static_cast<const ConfigOptionVectorBase*>(old_holder.get());
        const size_t old_size = old->size();
        const size_t tail = old_size > start + old_step ? old_size - start - old_step : 0;
        dst->resize(start + new_step + tail, old);
        const auto* src = copy.count(key) ? dynamic_cast<const ConfigOptionVectorBase*>(filament.option(key)) : nullptr;
        for (size_t k = 0; k < new_step; ++k) {
            if (src != nullptr && src->size() > 0)
                dst->set_at(src, start + k, k < src->size() ? k : 0);
            else if (start < old_size)
                dst->set_at(old, start + k, start + std::min(k, old_step - 1) < old_size ? start + std::min(k, old_step - 1) : start);
        }
        for (size_t j = 0; j < tail; ++j)
            dst->set_at(old, start + new_step + j, start + old_step + j);
    }
    auto* sizes = project.option<ConfigOptionInts>("filament_flow_step_size", true);
    sizes->values.resize(filament_count, 1);
    sizes->values[index] = int(new_step);
}
#endif

/// get_min_flush_volumes (BambuStudio slic3r/GUI/Plater.cpp 1121-1185;
/// OrcaSlicer slic3r/GUI/Plater.cpp 752-816): the nozzle volume less what a
/// long retraction when cutting already removed, per filament.
std::vector<int> get_min_flush_volumes(const DynamicPrintConfig& full_config, size_t nozzle_id, size_t filament_count) {
    std::vector<int> extra_flush_volumes;
#ifdef ENGINE_SNAPMAKER
    // Snapmaker Orca declares nozzle_volume one float (PrintConfig.cpp:4086 at
    // bac6fd5), not the per-nozzle nullable list the other engines have, and
    // reads it with getFloat (slic3r/GUI/Plater.cpp:1453-1454).
    const ConfigOption* nozzle_volume_opt = full_config.option("nozzle_volume");
    const int nozzle_volume_val = nozzle_volume_opt ? (int)nozzle_volume_opt->getFloat() : 0;
#else
    const auto* nozzle_volume_opt = full_config.option<ConfigOptionFloatsNullable>("nozzle_volume");
    const int nozzle_volume_val = nozzle_volume_opt ? (int)nozzle_volume_opt->get_at(nozzle_id) : 0;
#endif
    int machine_enabled_level = 0;
    if (const auto* opt = full_config.option<ConfigOptionInt>("enable_long_retraction_when_cut"))
        machine_enabled_level = opt->value;
    // The lists are read as the desktop reads them, one entry per filament
    // (and per nozzle); one a settings file states as a single value, or
    // leaves at its single default, is that value for every filament, as
    // ConfigOptionVector::get_at reads it, never a read past its end.
    const auto broadcast = [](auto& values, size_t count, auto fallback) {
        if (values.empty())
            values.assign(count, fallback);
        else if (values.size() < count)
            values.resize(count, values.front());
    };
    bool machine_activated = false;
    if (const auto* opt = full_config.option<BoolsN>("long_retractions_when_cut"); opt && !opt->values.empty())
        machine_activated = opt->get_at(nozzle_id) == 1;
    // One entry per filament the caller indexes (its colour count), also
    // when filament_diameter states a single value.
    const size_t filament_size =
        std::max(full_config.option<ConfigOptionFloats>("filament_diameter")->values.size(), filament_count);
    std::vector<double> filament_retraction_distance_when_cut(filament_size, 18.0f), printer_retraction_distance_when_cut(filament_size, 18.0f);
    std::vector<unsigned char> filament_long_retractions_when_cut(filament_size, 0);
    if (const auto* opt = full_config.option<FloatsN>("filament_retraction_distances_when_cut"))
        filament_retraction_distance_when_cut = opt->values;
    if (const auto* opt = full_config.option<FloatsN>("retraction_distances_when_cut"))
        printer_retraction_distance_when_cut = opt->values;
    if (const auto* opt = full_config.option<BoolsN>("filament_long_retractions_when_cut"))
        filament_long_retractions_when_cut = opt->values;
    broadcast(filament_retraction_distance_when_cut, filament_size, 18.0);
    broadcast(filament_long_retractions_when_cut, filament_size, (unsigned char)0);
    broadcast(printer_retraction_distance_when_cut, std::max(filament_size, nozzle_id + 1), 18.0);
    for (size_t idx = 0; idx < filament_size; ++idx) {
        int extra_flush_volume = nozzle_volume_val;
        int retract_length = machine_enabled_level && machine_activated ? printer_retraction_distance_when_cut[nozzle_id] : 0;
        const unsigned char filament_activated = filament_long_retractions_when_cut[idx];
        const double filament_retract_length = filament_retraction_distance_when_cut[idx];
        if (filament_activated == 0)
            retract_length = 0;
        else if (filament_activated == 1 && machine_enabled_level == LongRectrationLevel::EnableFilament) {
            if (!std::isnan(filament_retract_length))
                retract_length = (int)filament_retraction_distance_when_cut[idx];
            else
                retract_length = printer_retraction_distance_when_cut[nozzle_id];
        }
        extra_flush_volume -= PI * 1.75 * 1.75 / 4 * retract_length;
        extra_flush_volumes.emplace_back(extra_flush_volume);
    }
    return extra_flush_volumes;
}

#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
/// One flow type per nozzle (OrcaSlicer.cpp 485-498 at f92a7c0): the settings'
/// own types when they hold any, else the printer's defaults, as the app seeds
/// a project. A nozzle a short list leaves out takes its first entry, and
/// extra entries are dropped.
static std::vector<NozzleVolumeType> nozzle_volume_types_per_nozzle(const DynamicPrintConfig& config, int nozzle_count) {
    const auto* types = config.option<ConfigOptionEnumsGeneric>("nozzle_volume_type");
    if (types == nullptr || types->values.empty())
        types = config.option<ConfigOptionEnumsGeneric>("default_nozzle_volume_type");
    std::vector<NozzleVolumeType> result(std::max(0, nozzle_count), nvtStandard);
    if (types != nullptr && !types->values.empty())
        for (int index = 0; index < nozzle_count; index++)
            result[index] = static_cast<NozzleVolumeType>(types->get_at(index));
    return result;
}
#endif

StepResult fail(int code, const std::string& message) {
    StepResult r;
    r.code    = code;
    r.message = message;
    return r;
}

} // namespace

void read_project_facts(const DynamicPrintConfig& config, ProjectFacts& f) {
    f.is_bbl_3mf = true;
    f.current_printer_name  = config.option<ConfigOptionString>("printer_settings_id") ? config.opt_string("printer_settings_id") : "";
    f.current_process_name  = config.option<ConfigOptionString>("print_settings_id") ? config.opt_string("print_settings_id") : "";
    f.current_printer_model = config.has("printer_model") ? config.opt_string("printer_model") : "";
    if (const auto* fs = config.option<ConfigOptionStrings>("filament_settings_id"))
        f.current_filaments_name = fs->values;
    if (const auto* nd = config.option<FloatsN>("nozzle_diameter"))
        f.current_extruder_count = int(nd->values.size());
#ifndef ENGINE_SNAPMAKER
    if (const auto* v = config.option<ConfigOptionStrings>("printer_extruder_variant"))
        f.current_printer_variant_count = int(v->values.size());
    if (const auto* v = config.option<ConfigOptionStrings>("print_extruder_variant"))
        f.current_print_variant_count = int(v->values.size());
#else
    // Snapmaker Orca has no *_extruder_variant options and no ExtruderType
    // enum (references/SnapmakerOrca/src/libslic3r/PrintConfig.hpp:345-352 at
    // bac6fd5), so a file states no variant count or variant name.
#endif
    f.current_is_multi_extruder = f.current_extruder_count > 1;
    const auto* opt_extruder_type       = dynamic_cast<const ConfigOptionEnumsGeneric*>(config.option("extruder_type"));
    const auto* opt_nozzle_volume_type  = dynamic_cast<const ConfigOptionEnumsGeneric*>(config.option("nozzle_volume_type"));
    if (opt_nozzle_volume_type)
        f.current_nozzle_volume_type = opt_nozzle_volume_type->values;
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // OrcaSlicer from 2.5: one type per nozzle, by the rule the new types
    // follow, so types the project keeps compare equal (OrcaSlicer.cpp
    // 1862-1863 at f92a7c0).
    {
        const std::vector<NozzleVolumeType> types = nozzle_volume_types_per_nozzle(config, f.current_extruder_count);
        f.current_nozzle_volume_type.assign(types.begin(), types.end());
    }
#endif
    f.current_extruder_variants.assign(f.current_extruder_count, "");
#ifndef ENGINE_SNAPMAKER
    for (int e = 0; e < f.current_extruder_count; e++) {
        const ExtruderType extruder_type = opt_extruder_type ? (ExtruderType)(opt_extruder_type->get_at(e)) : etDirectDrive;
        const NozzleVolumeType nvt = opt_nozzle_volume_type ? (NozzleVolumeType)(opt_nozzle_volume_type->get_at(e)) : nvtStandard;
        f.current_extruder_variants[e] = get_extruder_variant_string(extruder_type, nvt);
    }
#else
    // The variant-name string (get_extruder_variant_string) and the
    // ExtruderType enum are OrcaSlicer 2.4 only; this engine names no variant.
    (void) opt_extruder_type;
#endif
    if (const auto* option_strings = config.option<ConfigOptionStrings>("inherits_group");
        option_strings && option_strings->values.size() >= 2) {
        f.current_inherits_group = option_strings->values;
        const size_t size = f.current_inherits_group.size();
        f.current_printer_system_name = f.current_inherits_group[size - 1].empty() ? f.current_printer_name : f.current_inherits_group[size - 1];
        f.current_process_system_name = f.current_inherits_group[0].empty() ? f.current_process_name : f.current_inherits_group[0];
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
        // OrcaSlicer from 2.5 (OrcaSlicer.cpp 1876-1909 at f92a7c0): one entry
        // for the process, one per filament and one for the printer. A group
        // of another length still has the process first and the printer
        // last, and a filament without an entry of its own counts as a
        // system preset; the official says so on stderr.
        if (size != f.current_filaments_name.size() + 2)
            std::cerr << "Warning: inherits_group has " << size << " entries, expected " << f.current_filaments_name.size() + 2
                      << " for " << f.current_filaments_name.size() << " filaments\n";
        f.current_filaments_system_name = f.current_filaments_name;
        for (size_t index = 1; index < size - 1 && index <= f.current_filaments_name.size(); index++)
            if (!f.current_inherits_group[index].empty())
                f.current_filaments_system_name[index - 1] = f.current_inherits_group[index];
#else
        f.current_filaments_system_name.resize(size - 2);
        for (size_t index = 1; index < size - 1; index++)
            f.current_filaments_system_name[index - 1] =
                f.current_inherits_group[index].empty() && index - 1 < f.current_filaments_name.size()
                    ? f.current_filaments_name[index - 1] : f.current_inherits_group[index];
#endif
    } else {
        f.current_printer_system_name   = f.current_printer_name;
        f.current_process_system_name   = f.current_process_name;
        f.current_filaments_system_name = f.current_filaments_name;
    }
    f.filament_count = int(f.current_filaments_name.size());
    f.converted_filaments_system_name = f.current_filaments_system_name;
#ifndef ENGINE_ORCA
    // B 2042-2046: the system filament names converted to the printer's naming.
    for (int i = 0; i < f.filament_count && i < int(f.converted_filaments_system_name.size()); i++) {
        std::string machine = f.current_printer_system_name;
        convert_filament_preset_name(machine, f.converted_filaments_system_name[i]);
    }
#endif
    if (const auto* v = config.option<ConfigOptionStrings>("upward_compatible_machine"))
        f.upward_compatible_printers = v->values;
    if (const auto* v = config.option<ConfigOptionStrings>("print_compatible_printers"))
        f.current_print_compatible_printers = v->values;
    if (const auto* v = config.option<ConfigOptionStrings>("different_settings_to_system"))
        f.current_different_settings = v->values;
    if (const auto* exclude = config.option<ConfigOptionPoints>("bed_exclude_area")) {
        f.old_exclude_area_empty = exclude->values.empty();
        f.old_exclude_area = exclude->values;
    }
    if (const auto* area = config.option<ConfigOptionPoints>("printable_area"); area && area->values.size() >= 4) {
        f.old_printable_width = printable_area_width(area->values);
        f.old_printable_depth = printable_area_depth(area->values);
    }
    if (config.has("printable_height"))
        f.old_printable_height = (int)config.opt_float("printable_height");
    if (config.option<ConfigOptionFloat>("extruder_clearance_height_to_rod"))
        f.old_height_to_rod = float(config.opt_float("extruder_clearance_height_to_rod"));
    if (config.option<ConfigOptionFloat>("extruder_clearance_height_to_lid"))
        f.old_height_to_lid = float(config.opt_float("extruder_clearance_height_to_lid"));
#ifdef ENGINE_ORCA
    if (config.option<ConfigOptionFloat>("extruder_clearance_radius"))
        f.old_max_radius = float(config.opt_float("extruder_clearance_radius"));
#else
    if (config.option<ConfigOptionFloat>("extruder_clearance_max_radius"))
        f.old_max_radius = float(config.opt_float("extruder_clearance_max_radius"));
    if (config.option<ConfigOptionFloat>("extruder_clearance_dist_to_rod"))
        f.old_distance_to_rod = float(config.opt_float("extruder_clearance_dist_to_rod"));
#endif
}

bool wants_settings_merge(const CliOptions& o) {
    auto has = [&](const char* key) { return o.given_flag(key); };
    return has("load_settings") || has("load_filaments") || has("uptodate") || has("uptodate_settings") ||
           has("uptodate_filaments") || has("load_defaultfila") || o.extra_config.has("filament_colour") ||
           // --printer-preset on a project 3MF: the merge carries the switch.
           o.preset_switch
#ifndef ENGINE_ORCA
           || (has("estimate_mode") && o.cli.opt_bool("estimate_mode"))
#endif
        ;
}

/// The refusal for --uptodate when this package ships none of the "full"
/// system presets the step reads. The official step takes the project's own
/// machine, process and filament presets from machine_full/, process_full/ and
/// filament_full/ (BambuStudio.cpp 2723-2786 at 5873b5f; OrcaSlicer.cpp
/// 2706-2776 at f92a7c0) and, when a file is not there, leaves those settings
/// alone: exit 0, nothing updated. Saying so beats letting a run believe the
/// project was brought up to date, and the flags that do the same thing by
/// hand are named.
static std::string uptodate_system_presets_missing() {
    return "--uptodate: this engine ships no machine_full, process_full or filament_full system presets ("
           + resources_dir() + "/profiles), so the project's own presets cannot be read and nothing is updated."
           " Give the presets instead: --uptodate-settings <the project's machine file>;<the project's process file>,"
           " and --uptodate-filaments <one file per filament, in the project's order>; or load other settings with"
           " --load-settings/--load-filaments.";
}

#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
/// OrcaSlicer from 2.5 (cli_different_settings, OrcaSlicer.cpp 2194-2228 at
/// f92a7c0): the keys a user preset changes against its system parent, for the
/// exported project's different_settings_to_system. With an empty column the
/// app shows changes nobody made when it opens the export, and can put
/// inherited values back to the system preset's. The parent is the shipped
/// preset over the kind's defaults, as the app's preset list holds it. ""
/// when the parent is not a shipped preset, as before.
static std::string different_settings_to_parent(const std::string& profiles_dir, const char* type,
                                                const DynamicPrintConfig& resolved, const std::string& parent_name) {
    if (parent_name.empty())
        return {};
    DynamicPrintConfig chain;
    if (!load_bundled_system_preset(profiles_dir, type, parent_name, chain, {}))
        return {};
    const std::string kind = type;
    DynamicPrintConfig parent;
    parent.apply_only(FullPrintConfig::defaults(),
                      kind == "machine" ? Preset::printer_options()
                      : kind == "process" ? Preset::print_options() : Preset::filament_options(),
                      /*ignore_nonexistent=*/true);
    parent.apply(chain, /*ignore_nonexistent=*/true);
    std::vector<std::string> keys = resolved.diff(parent);
    // Preset bookkeeping, not settings; the compatible_* keys have columns of their own.
    keys.erase(std::remove_if(keys.begin(), keys.end(), [](const std::string& k) {
                   return k == "inherits" || k == "compatible_printers" || k == "compatible_prints" ||
                          k == "compatible_printers_condition" || k == "compatible_prints_condition" ||
                          k == "print_settings_id" || k == "filament_settings_id" || k == "printer_settings_id";
               }),
               keys.end());
    return escape_strings_cstyle(keys);
}
#endif

struct LoadedSettingsPresets {
    std::string profiles_dir;   // where the parents of a user preset are read from
    std::string new_printer_name, new_printer_system_name, new_process_name, new_process_system_name, printer_model,
        printer_model_id, new_default_process_name, different_process_setting;
    // The settings the brought process file says it changed itself, read for
    // every input: the maker's changes do not stay over them. (The official
    // reads different_process_setting above for other apps' files only.)
    std::string brought_process_changes;
    bool new_printer_config_is_system = true, new_process_config_is_system = true;
    std::vector<std::string> new_print_compatible_printers;
    DynamicPrintConfig load_process_config, load_machine_config;
};

struct LoadedFilamentSettings {
    int load_filament_count;
    std::string profiles_dir;   // where the parents of a user preset are read from
    std::vector<int> load_filaments_index;
    std::set<std::string> load_filaments_set;
    bool disable_wipe_tower_after_mapping = false;
    std::vector<DynamicPrintConfig> load_filaments_config;
    std::vector<std::string> load_filaments_id, load_filaments_name, load_filaments_inherit;
    int current_index = 0;
#ifndef ENGINE_ORCA
    std::string machine_nozzle_diameter;
    bool cli_has_map = false;
#endif
};

struct MergedExtruders {
    int new_extruder_count = 1, new_printer_variant_count = 1;
    bool new_is_multi_extruder = false;
    std::vector<std::string> new_printer_extruder_variants;
};

struct PrinterCompatibility {
    std::vector<std::string> upward_compatible_printers, current_print_compatible_printers;
    bool fetch_compatible_values = false, fetch_upward_values = false;
    bool machine_upwards = false, machine_switch = false;
    // The run names a printer other than the project's (SettingsMerge).
    bool printer_changed = false;
    // The input is a project, so different_settings_to_system[0] names the
    // process settings its maker changed.
    bool project_settings = false;
    // The printer changed to one with another number of extruders: whether a
    // prime tower is needed is the new printer's question, not the maker's.
    bool tower_follows_printer = false;
    // --switch-process replaced the process (BambuStudio.cpp 1926 at 7aff212).
    bool process_switched = false;
    std::vector<std::string> maker_settings_kept, maker_settings_not_kept;
    std::map<std::string, std::string> maker_values_not_kept;
    // The project's own system printer and process, in full, when the shipped
    // profiles hold them: OrcaSlicer checks the compatibility condition on them.
    DynamicPrintConfig current_process_full_config, current_printer_full_config;
};

// The filaments the run has when the project names none: the ones the
// settings already carry (a model file with named presets, a settings
// file), as the largest per-filament list. Starts from the project's own
// count, not the load count that replaced a zero above: a replacement
// file over named presets keeps the other presets' slots.
static int retained_filament_count(const ProjectFacts& facts, DynamicPrintConfig& m_print_config,
        DynamicPrintConfig& m_extra_config) {
    int count = facts.filament_count;
    if (count == 0)
        for (const char* key : {"filament_colour", "filament_settings_id", "filament_ids",
                                "filament_type", "filament_diameter"})
            if (const auto* vec = dynamic_cast<const ConfigOptionVectorBase*>(m_print_config.option(key, false)))
                count = std::max(count, int(vec->size()));
    // --filament-colour names one filament per colour (B 2877 for an OBJ's colours).
    if (const auto* colours = m_extra_config.option<ConfigOptionStrings>("filament_colour"))
        count = std::max(count, int(colours->values.size()));
    return count;
}

static StepResult read_machine_and_process_files(LoadedSettingsPresets& presets,
        const std::string& profiles_dir, const std::vector<std::string>& load_configs, bool is_bbl_3mf,
        std::string& why) {
    // --load-settings: one machine and one process at most (B 2316-2406; O 1948-2023).
    for (const std::string& file : load_configs) {
        DynamicPrintConfig config;
        std::string config_type, config_name, filament_id, config_from;
        if (int ret = load_settings_file(profiles_dir, file, config, config_type, config_name, filament_id, config_from, why); ret)
            return fail(ret, why);
        if (config_type == "machine") {
            if (!presets.new_printer_name.empty())
                return fail(CLI_CONFIG_FILE_ERROR, "--load-settings names two machine files; " + file +
                                                       " is the second; give one machine file");
            presets.new_printer_name = config_name;
            if (config_from == "system") {
                presets.new_printer_system_name = presets.new_printer_name;
                presets.new_printer_config_is_system = true;
            } else {
                presets.new_printer_system_name = config.option<ConfigOptionString>("inherits", true)->value;
                presets.new_printer_config_is_system = false;
            }
            config.set("printer_settings_id", presets.new_printer_name, true);
            presets.printer_model = config.option<ConfigOptionString>("printer_model", true)->value;
            presets.printer_model_id = printer_model_id_for(presets.printer_model);
            if (config.option<ConfigOptionString>("default_print_profile"))
                presets.new_default_process_name = config.option<ConfigOptionString>("default_print_profile")->value;
            presets.load_machine_config = std::move(config);
        } else if (config_type == "process") {
            if (!presets.new_process_name.empty())
                return fail(CLI_CONFIG_FILE_ERROR, "--load-settings names two process files; " + file +
                                                       " is the second; give one process file");
            presets.new_process_name = config_name;
            if (config_from == "system") {
                presets.new_process_system_name = presets.new_process_name;
                presets.new_process_config_is_system = true;
            } else {
                presets.new_process_system_name = config.option<ConfigOptionString>("inherits", true)->value;
                presets.new_process_config_is_system = false;
            }
            config.set("print_settings_id", presets.new_process_name, true);
            presets.new_print_compatible_printers = config.option<ConfigOptionStrings>("compatible_printers", true)->values;
            presets.brought_process_changes = process_file_own_changes(file, config, config_from);
            if (!is_bbl_3mf && config.option<ConfigOptionStrings>("different_settings_to_system")) {
                const std::vector<std::string> diff_settings = config.option<ConfigOptionStrings>("different_settings_to_system")->values;
                if (!diff_settings.empty())
                    presets.different_process_setting = diff_settings[0];
#ifndef ENGINE_ORCA
                config.erase("different_settings_to_system");   // B 2390
#endif
            }
            presets.load_process_config = std::move(config);
        } else {
            return fail(CLI_CONFIG_FILE_ERROR, file + " is a filament file; give it with --load-filaments");
        }
    }
    return {};
}

static StepResult load_estimate_filaments(LoadedSettingsPresets& presets, ProjectFacts& facts,
        std::vector<std::string>& load_filaments, bool estimate_mode, bool& use_first_fila_as_default) {
#ifndef ENGINE_ORCA
    // --estimate-mode with no --load-filaments: each slot's filament for the
    // new machine from filament_full (B 2408-2444). Without that folder no
    // preset is found, so the step refuses as the official does.
    if (estimate_mode && load_filaments.empty()) {
        std::string new_machine_bbl_tag;
        if (auto* fp = presets.load_machine_config.option<ConfigOptionStrings>("default_filament_profile"); fp && !fp->values.empty()) {
            const std::string& def = fp->values[0];
            if (auto pos = def.find(" @BBL "); pos != std::string::npos)
                new_machine_bbl_tag = def.substr(pos + 6);
        }
        if (new_machine_bbl_tag.empty())
            return fail(CLI_INVALID_PARAMS, "--estimate-mode needs --load-settings with a Bambu Lab machine file that names its default filament");
        const std::string filament_full_dir = resources_dir() + "/profiles/BBL/filament_full/";
        for (size_t i = 0; i < facts.converted_filaments_system_name.size(); i++) {
            const std::string candidate = facts.converted_filaments_system_name[i];
            const std::string path = filament_full_dir + candidate + ".json";
            load_filaments.push_back(boost::filesystem::exists(path) ? path : std::string());
        }
        use_first_fila_as_default = true;
    }
#endif
    return {};
}

static StepResult read_filament_settings_files(LoadedSettingsPresets& presets,
        LoadedFilamentSettings& filaments, const CliOptions& o, const ProjectFacts& facts,
        const std::string& profiles_dir, DynamicPrintConfig& m_print_config,
        DynamicPrintConfig& m_extra_config, const std::vector<std::string>& load_filaments,
        bool use_first_fila_as_default, std::string& why) {
    std::string default_load_fila_name, default_load_fila_id, default_filament_file, default_filament_inherit;
    DynamicPrintConfig default_load_fila_config;
#ifndef ENGINE_ORCA
    // resolve_user_filament_config (CLIUtils.cpp 463-489 at 7aff212, called at
    // BambuStudio.cpp 2879 and 2941): a user filament's per-variant values are
    // extended from its system parent in filament_full, then its nil values
    // are filled from the parent, or from the option default without one.
    // The parent is read from this engine's profiles, as before.
    const auto resolve_user_filament = [&profiles_dir](DynamicPrintConfig& config, const std::string& inherits) {
        DynamicPrintConfig parent_config;
        bool has_parent = false;
        if (!inherits.empty()) {
            const std::string parent_path = full_preset_path("filament_full", inherits);
            if (boost::filesystem::exists(parent_path)) {
                std::string ptype, pname, pid, pfrom, pwhy;
                has_parent = !load_settings_file(profiles_dir, parent_path, parent_config, ptype, pname, pid, pfrom, pwhy) &&
                             ptype == "filament";
            }
            if (has_parent)
                for (const auto& opt_key : filament_options_with_variant) {
                    ConfigOption* opt = config.option(opt_key);
                    ConfigOption* parent_opt = parent_config.option(opt_key);
                    if (opt && parent_opt)
                        static_cast<ConfigOptionVectorBase*>(opt)->set_with_default(static_cast<const ConfigOptionVectorBase*>(parent_opt));
                }
        }
        fill_nil_filament_values(config, has_parent ? &parent_config : nullptr);
    };
    // filament_diameter_map (B 2673-2690 at v02.09.01.70): the nozzle
    // diameter each filament prints with. A map given on the command line
    // (--filament-diameter-map) wins; without one every loaded slot takes the
    // machine preset's diameter, --load-settings' machine before the project's,
    // which still describes the previous printer.
    filaments.cli_has_map = m_extra_config.has("filament_diameter_map");
    const bool machine_from_settings = !presets.new_printer_name.empty();
    const DynamicPrintConfig& machine_config = machine_from_settings ? presets.load_machine_config : m_print_config;
    const std::string machine_preset_name = machine_from_settings
        ? (presets.new_printer_system_name.empty() ? presets.new_printer_name : presets.new_printer_system_name)
        : (facts.current_printer_system_name.empty() ? facts.current_printer_name : facts.current_printer_system_name);
    filaments.machine_nozzle_diameter = default_filament_nozzle_diameter(machine_preset_name, machine_config);
    std::string default_filament_diameter;
    const bool preserve_slot_diameters = o.given_flag("estimate_mode") && o.cli.opt_bool("estimate_mode") &&
                                         supports_multi_nozzle_diameter_mode(presets.load_machine_config) &&
                                         multi_nozzle_diameter_mode_enabled(m_print_config);
#endif
    if (use_first_fila_as_default) {
        for (int index = 0; index < filaments.load_filament_count; index++) {
            const std::string& file = load_filaments[index];
            if (default_filament_file.empty() && !file.empty()) {
                DynamicPrintConfig config;
                std::string config_type, config_name, filament_id, config_from;
                if (int ret = load_settings_file(profiles_dir, file, config, config_type, config_name, filament_id, config_from, why); ret)
                    return fail(ret, why);
                if (config_type != "filament")
                    return fail(CLI_CONFIG_FILE_ERROR, file + " is not a filament file; give it with --load-filaments");
                if (config_from == "User" || config_from == "user") {
                    default_filament_inherit = config.option<ConfigOptionString>("inherits", true)->value;
#ifndef ENGINE_ORCA
                    resolve_user_filament(config, default_filament_inherit);   // B 2879 at 7aff212
#endif
                }
                default_filament_file    = file;
                default_load_fila_name   = config_name;
                default_load_fila_id     = filament_id;
                default_load_fila_config = std::move(config);
#ifndef ENGINE_ORCA
                // B 2723-2725: with a command-line map an empty slot takes the
                // default filament's own diameter, else the machine's.
                default_filament_diameter = filaments.cli_has_map
                    ? filament_preset_nozzle_diameter(default_load_fila_name, default_load_fila_config)
                    : filaments.machine_nozzle_diameter;
#endif
                break;
            }
        }
        if (filaments.load_filament_count > 0 && default_filament_file.empty()) {
            // The flags the user gave decide the sentence: --load-defaultfila
            // never was given when --estimate-mode filled this list itself
            // (BambuStudio.cpp 2408-2444 takes each slot from filament_full), so
            // blaming that flag would name a flag nobody gave. The cause there
            // is this package's missing filament_full folder.
            if (!o.given_flag("load_defaultfila")) {
                std::string machine;
                if (const auto* fp = presets.load_machine_config.option<ConfigOptionStrings>("default_filament_profile");
                    fp && !fp->values.empty())
                    machine = " (" + fp->values[0] + ")";
                return fail(CLI_CONFIG_FILE_ERROR,
                            "--estimate-mode: this engine ships no filament_full profiles for the machine's default"
                            " filament" + machine + ", so the temperatures cannot be estimated. Give the filaments"
                            " with --load-filaments.");
            }
            return fail(CLI_CONFIG_FILE_ERROR, "--load-defaultfila: none of the --load-filaments files could be loaded; "
                                               "check the paths given to --load-filaments");
        }
    }
#ifndef ENGINE_ORCA
    // B 2738-2746: the map the slots are filled into; a project map missing
    // or shorter than --load-filaments grows to one entry per loaded slot.
    ConfigOptionStrings* dia_map = filaments.cli_has_map
        ? m_extra_config.option<ConfigOptionStrings>("filament_diameter_map")
        : m_print_config.option<ConfigOptionStrings>("filament_diameter_map");
    if (!filaments.cli_has_map && !filaments.machine_nozzle_diameter.empty() && filaments.load_filament_count > 0) {
        dia_map = m_print_config.option<ConfigOptionStrings>("filament_diameter_map", true);
        if (dia_map->values.size() < static_cast<size_t>(filaments.load_filament_count))
            dia_map->values.resize(static_cast<size_t>(filaments.load_filament_count));
    }
#endif
    for (int index = 0; index < filaments.load_filament_count; index++) {
        const std::string& file = load_filaments[index];
        filaments.current_index++;
        if (!file.empty()) {
            DynamicPrintConfig config;
            std::string config_type, config_name, filament_id, config_from;
            if (int ret = load_settings_file(profiles_dir, file, config, config_type, config_name, filament_id, config_from, why); ret)
                return fail(ret, why);
            if (config_type != "filament")
                return fail(CLI_CONFIG_FILE_ERROR, file + " is not a filament file; give it with --load-filaments");
            std::string inherits;
            if (config_from == "User" || config_from == "user") {
                inherits = config.option<ConfigOptionString>("inherits", true)->value;
#ifndef ENGINE_ORCA
                resolve_user_filament(config, inherits);
#endif
            }
#ifndef ENGINE_ORCA
            // B 2802-2805: no command-line map, so the slot takes the machine's
            // diameter, unless --estimate-mode keeps a multi-diameter project's
            // slot diameter that the loaded preset still supports
            // (B 2768-2771, 2945-2955 at 7aff212).
            if (!filaments.cli_has_map && !filaments.machine_nozzle_diameter.empty() && dia_map != nullptr &&
                static_cast<size_t>(index) < dia_map->values.size()) {
                const std::string& raw = dia_map->values[index];
                bool keep = false;
                if (preserve_slot_diameters && !raw.empty() && raw.find(';') == std::string::npos && std::atof(raw.c_str()) > 0.)
                    if (const auto* compatible = config.option<ConfigOptionStrings>("compatible_printers"))
                        keep = filament_supported_diameters(compatible->values).count(format_diameter_to_str(std::atof(raw.c_str()))) > 0;
                if (!keep)
                    dia_map->values[index] = filaments.machine_nozzle_diameter;
            }
#endif
            filaments.load_filaments_inherit.push_back(inherits);
            filaments.load_filaments_id.push_back(filament_id);
            filaments.load_filaments_name.push_back(config_name);
            filaments.load_filaments_config.push_back(std::move(config));
            filaments.load_filaments_index.push_back(filaments.current_index);
            filaments.load_filaments_set.emplace(config_name);
        } else if (use_first_fila_as_default) {
            filaments.load_filaments_id.push_back(default_load_fila_id);
            filaments.load_filaments_name.push_back(default_load_fila_name);
            filaments.load_filaments_config.push_back(default_load_fila_config);
            filaments.load_filaments_index.push_back(filaments.current_index);
            filaments.load_filaments_inherit.push_back(default_filament_inherit);
            filaments.load_filaments_set.emplace(default_load_fila_name);
#ifndef ENGINE_ORCA
            // B 2828-2840: an empty slot takes the default filament's diameter;
            // with none known the slot stays empty.
            if (dia_map != nullptr && static_cast<size_t>(index) < dia_map->values.size() && !default_filament_diameter.empty())
                dia_map->values[index] = default_filament_diameter;
#endif
        }
    }
#ifndef ENGINE_ORCA
    // B 2846-2849: the filled command-line map replaces the project's, so the
    // multi-diameter checks below read it.
    if (const auto* cli_map = m_extra_config.option<ConfigOptionStrings>("filament_diameter_map"))
        m_print_config.option<ConfigOptionStrings>("filament_diameter_map", true)->values = cli_map->values;
#endif
    return {};
}

static StepResult extend_filaments_for_obj_colours(LoadedFilamentSettings& filaments,
        DynamicPrintConfig& m_extra_config, SettingsMerge& out) {
#ifndef ENGINE_ORCA
    // The colours of an assemble list's OBJ files (B 2573-2620): one filament
    // per colour, copies of the first loaded filament where too few were
    // given, each coloured as the OBJ is. OrcaSlicer's CLI leaves them out.
    if (!out.input_obj_colours.empty()) {
        const int input_color_count = int(out.input_obj_colours.size());
        if (filaments.load_filament_count == 0 || filaments.load_filaments_config.empty())
            return fail(CLI_INVALID_PARAMS, "The assemble list's OBJ files carry colours, which become filaments: "
                                            "give the filaments with --load-filaments.");
        if (m_extra_config.option<ConfigOptionStrings>("filament_colour"))
            return fail(CLI_INVALID_PARAMS, "The assemble list's OBJ files set the filament colours; "
                                            "--filament-colour cannot be given with them.");
        if (filaments.load_filament_count < input_color_count) {
            const int delta = input_color_count - filaments.load_filament_count;
            for (int index = 0; index < delta; index++) {
                filaments.load_filaments_id.push_back(filaments.load_filaments_id[0]);
                filaments.load_filaments_name.push_back(filaments.load_filaments_name[0]);
                filaments.load_filaments_config.push_back(filaments.load_filaments_config[0]);
                filaments.load_filaments_index.push_back(index + 1 + filaments.load_filament_count);
                filaments.load_filaments_inherit.push_back(filaments.load_filaments_inherit[0]);
            }
            filaments.load_filament_count = input_color_count;
        }
        std::vector<std::string>& filament_colors =
            m_extra_config.option<ConfigOptionStrings>("filament_colour", true)->values;
        filament_colors.resize(input_color_count);
        for (int index = 0; index < input_color_count; index++) {
            std::ostringstream stream;
            for (int c = 0; c < 4; c++)
                stream << std::hex << std::uppercase << std::setfill('0') << std::setw(2)
                       << std::clamp((int) (out.input_obj_colours[index][c] * 255.f), 0, 255);
            filament_colors[index] = "#" + stream.str();
        }
    }
#endif
    return {};
}

static StepResult update_project_presets(LoadedSettingsPresets& presets, LoadedFilamentSettings& filaments,
        PrinterCompatibility& compatibility, ProjectFacts& facts, const std::string& profiles_dir,
        const std::vector<std::string>& uptodate_configs, const std::vector<std::string>& uptodate_filaments,
        bool up_config_to_date, bool is_bbl_3mf, std::string& why, int& filament_count) {
    if (up_config_to_date && !is_bbl_3mf)
        // The official step is inside its own `is_bbl_3mf` test
        // (BambuStudio.cpp 2638 at 5873b5f, OrcaSlicer.cpp 2290 at 31f6803): it
        // updates a Bambu Studio project to this engine's own presets. On
        // anything else there is nothing to update, and saying so is the only
        // honest answer.
        return fail(CLI_INVALID_PARAMS,
                    "--uptodate updates a Bambu Studio project to this engine's own system presets, and this input is"
                    " not one. Give the settings to load instead: --load-settings and --load-filaments, or the"
                    " project's own presets with --uptodate-settings and --uptodate-filaments.");
    if (is_bbl_3mf && up_config_to_date) {
        // How many of the project's own system preset files this package has:
        // machine_full, process_full and filament_full. With none of them the
        // official step updates nothing at all (B 2723-2786; O 2350-2420) and
        // says nothing, and the refusal below says so instead.
        int system_files_read = 0;
        if (!uptodate_configs.empty()) {
            for (const std::string& file : uptodate_configs) {
                DynamicPrintConfig config;
                std::string config_type, config_name, filament_id, config_from;
                if (int ret = load_settings_file(profiles_dir, file, config, config_type, config_name, filament_id, config_from, why); ret)
                    return fail(ret, why);
                if (config_type == "machine") {
                    if (config_name != facts.current_printer_system_name)
                        return fail(CLI_CONFIG_FILE_ERROR, "--uptodate-settings: " + file + " is machine '" + config_name +
                                                           "', not the project's '" + facts.current_printer_system_name +
                                                           "'; give the project's own machine file");
                    compatibility.upward_compatible_printers = config.option<ConfigOptionStrings>("upward_compatible_machine", true)->values;
                    if (presets.new_printer_name.empty() && !facts.current_printer_system_name.empty()) {
                        config.set("printer_settings_id", config_name, true);
                        presets.printer_model = config.option<ConfigOptionString>("printer_model", true)->value;
                        presets.printer_model_id = printer_model_id_for(presets.printer_model);
                        int orig_w = 0, orig_d = 0, orig_h = 0;
                        const Pointfs orig_area = config.option<ConfigOptionPoints>("printable_area", true)->values;
                        if (orig_area.size() >= 4) {
                            orig_w = printable_area_width(orig_area);
                            orig_d = printable_area_depth(orig_area);
                        }
                        orig_h = config.has("printable_height") ? (int)config.opt_float("printable_height") : 0;
                        if (orig_w > 0 && orig_d > 0 && orig_h > 0 &&
                            (facts.old_printable_width > orig_w || facts.old_printable_depth > orig_d || facts.old_printable_height > orig_h))
                            return fail(CLI_MODIFIED_PARAMS_TO_PRINTER,
                                        "Printer Settings: the printable size {" + std::to_string(facts.old_printable_width) + ", " +
                                        std::to_string(facts.old_printable_depth) + ", " + std::to_string(facts.old_printable_height) +
                                        "} exceeds the default size.");
                        presets.load_machine_config = std::move(config);
                    }
                } else if (config_type == "process") {
                    if (config_name != facts.current_process_system_name)
                        return fail(CLI_CONFIG_FILE_ERROR, "--uptodate-settings: " + file + " is process '" + config_name +
                                                           "', not the project's '" + facts.current_process_system_name +
                                                           "'; give the project's own process file");
                    compatibility.current_print_compatible_printers = config.option<ConfigOptionStrings>("compatible_printers", true)->values;
                    if (presets.new_process_name.empty() && !facts.current_process_system_name.empty()) {
                        config.set("print_settings_id", config_name, true);
                        presets.load_process_config = std::move(config);
                    }
                } else
                    return fail(CLI_CONFIG_FILE_ERROR, "--uptodate-settings: " + file +
                                                           " is not a machine or process file; give a machine or process file");
            }
        } else {
            // The project's own system presets from machine_full / process_full
            // (B 2723-2786); missing folders keep the file's settings.
            if (presets.new_printer_name.empty() && !facts.current_printer_system_name.empty()) {
                const std::string path = full_preset_path("machine_full", facts.current_printer_system_name);
                if (boost::filesystem::exists(path)) {
                    DynamicPrintConfig config;
                    std::string config_type, config_name, filament_id, config_from;
                    if (int ret = load_settings_file(profiles_dir, path, config, config_type, config_name, filament_id, config_from, why); ret)
                        return fail(ret, why);
                    compatibility.upward_compatible_printers = config.option<ConfigOptionStrings>("upward_compatible_machine", true)->values;
                    config.set("printer_settings_id", config_name, true);
                    presets.printer_model = config.option<ConfigOptionString>("printer_model", true)->value;
                    presets.printer_model_id = printer_model_id_for(presets.printer_model);
                    presets.load_machine_config = std::move(config);
                    ++system_files_read;
                } else
                    emit({{"event", "preset_warning"}, {"tag", "SystemPresetFileMissing"}, {"path", path},
                          {"message", "--uptodate: no system file for printer '" + facts.current_printer_system_name +
                                      "'; the project's printer settings are kept"}});
            } else
                compatibility.fetch_upward_values = true;
            if (presets.new_process_name.empty() && !facts.current_process_system_name.empty()) {
                const std::string path = full_preset_path("process_full", facts.current_process_system_name);
                if (boost::filesystem::exists(path)) {
                    DynamicPrintConfig config;
                    std::string config_type, config_name, filament_id, config_from;
                    if (int ret = load_settings_file(profiles_dir, path, config, config_type, config_name, filament_id, config_from, why); ret)
                        return fail(ret, why);
                    compatibility.current_print_compatible_printers = config.option<ConfigOptionStrings>("compatible_printers", true)->values;
                    config.set("print_settings_id", config_name, true);
                    presets.load_process_config = std::move(config);
                    ++system_files_read;
                } else
                    emit({{"event", "preset_warning"}, {"tag", "SystemPresetFileMissing"}, {"path", path},
                          {"message", "--uptodate: no system file for process '" + facts.current_process_system_name +
                                      "'; the project's process settings are kept"}});
            } else
                compatibility.fetch_compatible_values = true;
        }
        if (filaments.load_filament_count == 0) {
            if (!uptodate_filaments.empty()) {
                if (uptodate_filaments.size() != (size_t)filament_count)
                    return fail(CLI_INVALID_PARAMS, "--uptodate-filaments gives " + std::to_string(uptodate_filaments.size()) +
                                                    " file(s) for " + std::to_string(filament_count) +
                                                    " filament(s); give one file per filament, in the project's order");
                for (int index = 0; index < filament_count; index++) {
                    const std::string& file = uptodate_filaments[index];
                    DynamicPrintConfig config;
                    std::string config_type, config_name, filament_id, config_from;
                    if (int ret = load_settings_file(profiles_dir, file, config, config_type, config_name, filament_id, config_from, why); ret)
                        return fail(ret, why);
                    if (config_type != "filament")
                        return fail(CLI_CONFIG_FILE_ERROR, file + " is not a filament file; give it with --load-filaments");
                    const bool matches = index < int(facts.current_filaments_system_name.size()) &&
                                         (config_name == facts.current_filaments_system_name[index]
#ifndef ENGINE_ORCA
                                          || config_name == facts.converted_filaments_system_name[index]
#endif
                                         );
                    if (!matches)
                        return fail(CLI_CONFIG_FILE_ERROR, "--uptodate-filaments: " + file + " is filament '" + config_name +
                                                           "', not the project's filament " + std::to_string(index + 1) +
                                                           "; give the project's own filament files, in the project's order");
                    filaments.load_filaments_id.push_back(filament_id);
                    filaments.load_filaments_name.push_back(config_name);
                    filaments.load_filaments_config.push_back(std::move(config));
                    filaments.load_filaments_index.push_back(index + 1);
                    filaments.load_filaments_inherit.push_back(config_name);
                }
            } else {
                filaments.current_index = 0;
#ifdef ENGINE_ORCA
                const std::vector<std::string>& names = facts.current_filaments_system_name;
#else
                const std::vector<std::string>& names = facts.converted_filaments_system_name;
#endif
                for (size_t index = 0; index < names.size(); index++) {
                    const std::string path = full_preset_path("filament_full", names[index]);
                    filaments.current_index++;
                    if (!boost::filesystem::exists(path))
                        continue;
                    DynamicPrintConfig config;
                    std::string config_type, config_name, filament_id, config_from;
                    if (int ret = load_settings_file(profiles_dir, path, config, config_type, config_name, filament_id, config_from, why); ret)
                        return fail(ret, why);
                    if (config_type != "filament")
                        return fail(CLI_CONFIG_FILE_ERROR, path + " is not a filament file; give it with --load-filaments");
                    filaments.load_filaments_id.push_back(filament_id);
                    filaments.load_filaments_name.push_back(config_name);
                    filaments.load_filaments_config.push_back(std::move(config));
                    filaments.load_filaments_index.push_back(filaments.current_index);
                    filaments.load_filaments_inherit.push_back(config_name);
                    ++system_files_read;
                }
            }
        }
        // Nothing at all could be read from the presets this package ships
        // (machine_full, process_full, filament_full), and no file was given
        // for the step to read: the official step then updates nothing and
        // exits 0, which reads as "the project is up to date". Say what is
        // missing and what to give instead. A run that named its own files
        // never gets here — the checks above refuse with their own sentences.
        if (uptodate_configs.empty() && uptodate_filaments.empty() && system_files_read == 0)
            return fail(CLI_INVALID_PARAMS, uptodate_system_presets_missing());
    } else if (is_bbl_3mf) {
        compatibility.fetch_upward_values = true;
        compatibility.fetch_compatible_values = true;
    }
    return {};
}

static StepResult read_preset_compatibility(PrinterCompatibility& compatibility, const ProjectFacts& facts,
        const std::string& profiles_dir, std::string& why) {
    // B 2872-2914; O 2422-2486.
    if (compatibility.fetch_upward_values && !facts.current_printer_system_name.empty()) {
        const std::string path = full_preset_path("machine_full", facts.current_printer_system_name);
        if (boost::filesystem::exists(path)) {
            DynamicPrintConfig config;
            std::string config_type, config_name, filament_id, config_from;
            if (int ret = load_settings_file(profiles_dir, path, config, config_type, config_name, filament_id, config_from, why); ret)
                return fail(ret, why);
            compatibility.upward_compatible_printers = config.option<ConfigOptionStrings>("upward_compatible_machine", true)->values;
            // Kept for the compatibility condition (OrcaSlicer.cpp 2863-2864 at f92a7c0).
            compatibility.current_printer_full_config = std::move(config);
        }
    }
    if (compatibility.fetch_compatible_values && !facts.current_process_system_name.empty()) {
        const std::string path = full_preset_path("process_full", facts.current_process_system_name);
        if (boost::filesystem::exists(path)) {
            DynamicPrintConfig config;
            std::string config_type, config_name, filament_id, config_from;
            if (int ret = load_settings_file(profiles_dir, path, config, config_type, config_name, filament_id, config_from, why); ret)
                return fail(ret, why);
            compatibility.current_print_compatible_printers = config.option<ConfigOptionStrings>("compatible_printers", true)->values;
            compatibility.current_process_full_config = std::move(config);   // OrcaSlicer.cpp 2887-2888 at f92a7c0
        }
    }
    return {};
}

static bool contains(const std::vector<std::string>& list, const std::string& name) {
    return std::find(list.begin(), list.end(), name) != list.end();
}

static StepResult check_process_compatibility(const LoadedSettingsPresets& presets,
        PrinterCompatibility& compatibility, const ProjectFacts& facts, const DynamicPrintConfig& m_print_config) {
    compatibility.printer_changed = !presets.new_printer_name.empty() && !facts.current_printer_name.empty() &&
                                    presets.new_printer_name != facts.current_printer_name;
    bool process_compatible = false;
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // OrcaSlicer from 2.5 (OrcaSlicer.cpp 2905-2994 at f92a7c0): the check the
    // app makes, is_compatible_with_printer, which reads the process's
    // compatible_printers_condition as well as its list. A process that states
    // its printers by condition only was refused (-17) by the name match.
    const auto check_compat = [](const DynamicPrintConfig& process_cfg, const DynamicPrintConfig& printer_cfg,
                                 const std::string& printer_name) {
        return is_compatible_with_printer(process_cfg, Preset::TYPE_PRINT, printer_cfg, printer_name);
    };
    // A project's settings hold the two keys under other names
    // (print_compatible_printers; the first entry of
    // compatible_machine_expression_group is the process's condition). The
    // keys' own values win when they hold something.
    const auto process_compat_config = [](const DynamicPrintConfig& project_cfg) {
        DynamicPrintConfig cfg = project_cfg;
        const auto* raw_list = project_cfg.option<ConfigOptionStrings>("compatible_printers");
        const auto* list     = project_cfg.option<ConfigOptionStrings>("print_compatible_printers");
        if ((raw_list == nullptr || raw_list->values.empty()) && list != nullptr && !list->values.empty())
            cfg.set_key_value("compatible_printers", new ConfigOptionStrings(list->values));
        const auto* raw_cond = project_cfg.option<ConfigOptionString>("compatible_printers_condition");
        const auto* group    = project_cfg.option<ConfigOptionStrings>("compatible_machine_expression_group");
        if ((raw_cond == nullptr || raw_cond->value.empty()) && group != nullptr && !group->values.empty() &&
            !group->values.front().empty())
            cfg.set_key_value("compatible_printers_condition", new ConfigOptionString(group->values.front()));
        return cfg;
    };
    if (!presets.new_printer_name.empty()) {
        if (!presets.new_process_name.empty())
            process_compatible = check_compat(presets.load_process_config, presets.load_machine_config, presets.new_printer_system_name);
        else
            process_compatible = check_compat(compatibility.current_process_full_config.empty()
                                                  ? process_compat_config(m_print_config)
                                                  : compatibility.current_process_full_config,
                                              presets.load_machine_config, presets.new_printer_system_name);
    } else if (!presets.new_process_name.empty()) {
        process_compatible = check_compat(presets.load_process_config,
                                          compatibility.current_printer_full_config.empty() ? m_print_config
                                                                                            : compatibility.current_printer_full_config,
                                          facts.current_printer_system_name);
    } else {
        if (!compatibility.current_process_full_config.empty() && !compatibility.current_printer_full_config.empty())
            process_compatible = check_compat(compatibility.current_process_full_config, compatibility.current_printer_full_config,
                                              facts.current_printer_system_name);
        else
            process_compatible = contains(compatibility.current_print_compatible_printers, facts.current_printer_system_name);
        if (!process_compatible && compatibility.current_print_compatible_printers.empty())
            process_compatible = true;   // an old 3MF lists no compatible printers
    }
#else
    (void)m_print_config;
    if (!presets.new_printer_name.empty()) {
        process_compatible = !presets.new_process_name.empty() ? contains(presets.new_print_compatible_printers, presets.new_printer_system_name)
                                                       : contains(compatibility.current_print_compatible_printers, presets.new_printer_system_name);
    } else if (!presets.new_process_name.empty()) {
        process_compatible = contains(presets.new_print_compatible_printers, facts.current_printer_system_name);
    } else {
        process_compatible = contains(compatibility.current_print_compatible_printers, facts.current_printer_system_name);
        if (!process_compatible && compatibility.current_print_compatible_printers.empty())
            process_compatible = true;   // an old 3MF lists no compatible printers
    }
#endif
    if (!process_compatible && !presets.new_printer_name.empty() && !facts.current_printer_name.empty() &&
        presets.new_printer_name != facts.current_printer_name) {
        if (presets.new_process_name.empty())
            process_compatible = true;
        compatibility.machine_switch = true;
        if (!compatibility.upward_compatible_printers.empty()) {
            if (contains(compatibility.upward_compatible_printers, presets.new_printer_system_name)) {
                process_compatible = true;
                compatibility.machine_upwards = true;
            }
            if (!process_compatible)
                return fail(CLI_3MF_NEW_MACHINE_NOT_SUPPORTED,
                            "The project cannot move to printer '" + presets.new_printer_name +
                                "'; give a process that printer suits (--load-settings or --process-preset), "
                                "or keep the project's own printer");
        }
    }
    if (!process_compatible)
        return fail(CLI_PROCESS_NOT_COMPATIBLE,
                    "The process does not suit the printer; give a process that printer suits "
                    "(--load-settings or --process-preset)");
    return {};
}

static StepResult check_mixed_nozzle_diameters(LoadedFilamentSettings& filaments,
        const LoadedSettingsPresets& presets, const ProjectFacts& facts, DynamicPrintConfig& m_print_config,
        DynamicPrintConfig& m_extra_config, int filament_count, bool& is_multi_nozzle_diameter_mode) {
    is_multi_nozzle_diameter_mode = false;
#ifndef ENGINE_ORCA
    // Mixed nozzle diameters (B 3456-3573 at 7aff212). The project's
    // multi_nozzle_diameter_mode decides, or the command line's, which wins
    // over the project's as every setting flag does and is written into the
    // run's settings here (3459-3466). A printer without multi-diameter rules
    // slices in single-diameter mode, as the app opens the project on it
    // (3467-3475). Off forces every map slot to the machine's diameter; on
    // needs each loaded filament's diameter among the ones its
    // compatible_printers name. Input that states no mode is left as it is.
    {
        auto* multi_mode = m_print_config.option<ConfigOptionBool>("multi_nozzle_diameter_mode");
        auto* cli_multi_mode = m_extra_config.option<ConfigOptionBool>("multi_nozzle_diameter_mode");
        if (cli_multi_mode != nullptr) {
            multi_mode        = m_print_config.option<ConfigOptionBool>("multi_nozzle_diameter_mode", true);
            multi_mode->value = cli_multi_mode->value;
        }
        const DynamicPrintConfig& machine_config = !presets.new_printer_name.empty() ? presets.load_machine_config : m_print_config;   // 2839-2840
        if (multi_mode != nullptr && multi_mode->value && !supports_multi_nozzle_diameter_mode(machine_config)) {
            multi_mode->value = false;
            if (cli_multi_mode != nullptr)
                cli_multi_mode->value = false;
            emit({{"event", "config_normalized"}, {"tag", "MultiNozzleDiameterModeOff"},
                  {"message", "The printer does not offer multi-diameter mode, so the project slices in "
                              "single-diameter mode, as Bambu Studio opens it on that printer"}});
        }
        is_multi_nozzle_diameter_mode = multi_mode != nullptr && multi_mode->value;
        const auto* file_multi_mode = multi_mode;
        const bool multi_nozzle_diameter_mode = is_multi_nozzle_diameter_mode;
        if (file_multi_mode != nullptr && !file_multi_mode->value) {
            if (!filaments.machine_nozzle_diameter.empty()) {
                auto* forced_map = m_print_config.option<ConfigOptionStrings>("filament_diameter_map", true);
                const size_t slot_count = std::max(forced_map->values.size(),
                                                   std::max(static_cast<size_t>(std::max(filament_count, 0)),
                                                            static_cast<size_t>(std::max(filaments.load_filament_count, 0))));
                forced_map->values.assign(slot_count, filaments.machine_nozzle_diameter);
            }
        } else if (multi_nozzle_diameter_mode) {
            // A map of one diameter is taken from 7aff212 on: upstream dropped
            // the refusal (1a0e2f59, B 3495-3498).
            // The official CLI always loads its filaments from files (3330-3338);
            // a project sliced as it is keeps the map the desktop wrote with
            // its own filaments, so only loaded files are checked against it,
            // each in the slot it replaces (load_filaments_index: a slot left
            // empty keeps the project's filament). A map given on the command
            // line needs one entry per filament of the run: the project's or
            // the named presets', plus any slot --load-filaments adds.
            const auto* map = m_print_config.option<ConfigOptionStrings>("filament_diameter_map");
            const size_t roster = static_cast<size_t>(std::max(retained_filament_count(facts, m_print_config, m_extra_config), filaments.load_filament_count));
            if (map != nullptr && filaments.cli_has_map && map->values.size() != roster)
                return fail(CLI_CONFIG_FILE_ERROR,
                            "filament_diameter_map has " + std::to_string(map->values.size()) + " entries; the run has " +
                                std::to_string(roster) + " filaments. Give one nozzle diameter per filament");
            if (map != nullptr) {
                for (size_t index = 0; index < filaments.load_filaments_config.size(); ++index) {
                    const size_t slot_index = index < filaments.load_filaments_index.size() && filaments.load_filaments_index[index] > 0
                                                  ? static_cast<size_t>(filaments.load_filaments_index[index] - 1) : index;
                    const std::string filament_name = index < filaments.load_filaments_name.size() ? filaments.load_filaments_name[index] : "";
                    const std::string slot = "filament " + std::to_string(slot_index + 1) + " (" + filament_name + ")";
                    if (slot_index >= map->values.size() || map->values[slot_index].empty())
                        return fail(CLI_CONFIG_FILE_ERROR, "filament_diameter_map names no nozzle diameter for " + slot +
                                                               " in multi-diameter mode");
                    const std::string& raw = map->values[slot_index];
                    const auto* compatible = filaments.load_filaments_config[index].option<ConfigOptionStrings>("compatible_printers");
                    if (compatible == nullptr || compatible->values.empty())
                        return fail(CLI_CONFIG_FILE_ERROR, "The preset of " + slot + " names no compatible_printers, so its"
                                                               " nozzle diameter '" + raw + "' cannot be checked");
                    const std::set<std::string> supported = filament_supported_diameters(compatible->values);
                    if (supported.empty())
                        return fail(CLI_CONFIG_FILE_ERROR, "The compatible_printers of " + slot + " name no nozzle"
                                                               " diameters, so its nozzle diameter '" + raw + "' cannot be checked");
                    const std::string selected = format_diameter_to_str(std::atof(raw.c_str()));
                    if (supported.count(selected) != 0)
                        continue;
                    return fail(CLI_CONFIG_FILE_ERROR, "The nozzle diameter " + selected + " of " + slot +
                                                           " is not one its preset supports [" +
                                                           boost::algorithm::join(supported, ",") + "]");
                }
            }
        }
    }
#endif
    return {};
}

static StepResult check_estimate_printer_switch(const LoadedSettingsPresets& presets,
        const ProjectFacts& facts, bool estimate_mode) {
#ifndef ENGINE_ORCA
    if (estimate_mode && (presets.new_printer_name.empty() || facts.current_printer_name.empty() || presets.new_printer_name == facts.current_printer_name))
        return fail(CLI_INVALID_PARAMS, "--estimate-mode needs --load-settings with a different printer");   // B 3041-3045
#endif
    return {};
}

static StepResult apply_project_printer_switch(LoadedSettingsPresets& presets,
        const PrinterCompatibility& compatibility, ProjectFacts& facts, DynamicPrintConfig& m_print_config,
        const std::vector<Preset*>& project_presets, SettingsMerge& out, bool is_bbl_3mf) {
    out.upward_machines = compatibility.upward_compatible_printers;

    // The "(auto)" process the exported project carries after a printer change
    // (B 3049-3095; O 2585-2632). Not after --switch-process replaced the
    // process (BambuStudio.cpp 3713-3715 at 7aff212).
    if (is_bbl_3mf && compatibility.machine_switch && !compatibility.process_switched) {
        const Preset* current_preset = nullptr;
        for (const Preset* p : project_presets)
            if (p && p->name == facts.current_process_name) {
                current_preset = p;
                break;
            }
        auto new_preset = std::make_shared<Preset>(Preset::TYPE_PRINT, facts.current_process_name);
        if (current_preset) {
            *new_preset = *current_preset;
            std::vector<std::string>& compatible = new_preset->config.option<ConfigOptionStrings>("compatible_printers", true)->values;
            if (!contains(compatible, presets.new_printer_system_name))
                compatible.push_back(presets.new_printer_system_name);
        } else {
            new_preset->config.apply_only(m_print_config, Preset::print_options());
            std::vector<std::string>& compatible = new_preset->config.option<ConfigOptionStrings>("compatible_printers", true)->values;
            compatible = compatibility.current_print_compatible_printers;
            compatible.push_back(presets.new_printer_system_name);
            if (facts.current_process_system_name != facts.current_process_name)
                new_preset->config.option<ConfigOptionString>("inherits", true)->value = facts.current_process_system_name;
            new_preset->is_project_embedded = true;
            new_preset->type = Preset::TYPE_PRINT;
        }
        new_preset->name += "(auto)";
        new_preset->config.set("print_settings_id", new_preset->name, true);
        m_print_config.set("print_settings_id", new_preset->name, true);
        out.new_preset = new_preset;
    }
    return {};
}

static StepResult merge_machine_preset_values(LoadedSettingsPresets& presets, ProjectFacts& facts,
        DynamicPrintConfig& m_print_config, bool up_config_to_date, bool skip_modified_gcodes,
        int inherits_count, std::vector<std::string>& different_settings,
        std::vector<std::string>& inherits_group, std::vector<int>& new_variant_index,
        bool& variant_count_changed) {
    // The machine into the print settings (B 3216-3338; O 2752-2870).
    if (!presets.new_printer_name.empty() || up_config_to_date) {
        std::vector<std::string> different_keys;
        if (presets.new_printer_name.empty()) {
            if (!different_settings.empty())
                unescape_strings_cstyle(different_settings[inherits_count + 1], different_keys);
        } else {
            different_settings[inherits_count + 1] = "";
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
            if (!presets.new_printer_config_is_system)   // OrcaSlicer.cpp 3249-3252 at f92a7c0
                different_settings[inherits_count + 1] = different_settings_to_parent(
                    presets.profiles_dir, "machine", presets.load_machine_config, presets.new_printer_system_name);
#endif
            inherits_group[inherits_count + 1] = presets.new_printer_config_is_system ? "" : presets.new_printer_system_name;
        }
        std::set<std::string> different_keys_set(different_keys.begin(), different_keys.end());
        int ret = 0;
        load_default_gcodes_to_config(presets.load_machine_config, Preset::TYPE_PRINTER);
        if (presets.new_printer_name.empty()) {
            const size_t diff_keys_size = different_keys_set.size();
#ifndef ENGINE_SNAPMAKER
            compute_variant_index(m_print_config, presets.load_machine_config, "printer_extruder_id", "printer_extruder_variant",
                                  new_variant_index, variant_count_changed);
#endif
            ret = update_full_config(m_print_config, presets.load_machine_config, different_keys_set, variant_count_changed,
                                     printer_options_with_variant_1, printer_options_with_variant_2, new_variant_index, false,
                                     skip_modified_gcodes);
            if (diff_keys_size != different_keys_set.size())
                different_settings[inherits_count + 1] =
                    escape_strings_cstyle(std::vector<std::string>(different_keys_set.begin(), different_keys_set.end()));
        } else {
            ret = update_full_config(m_print_config, presets.load_machine_config, different_keys_set, variant_count_changed,
                                     printer_options_with_variant_1, printer_options_with_variant_2, new_variant_index, true);
            if (presets.new_printer_name != facts.current_printer_name) {
                // The printer's safe machine limits from cli_config.json (B 3263-3331).
                const std::string cli_config_file = resources_dir() + "/profiles/BBL/cli_config.json";
                if (boost::filesystem::exists(cli_config_file)) {
                    try {
                        json root_json;
                        boost::nowide::ifstream ifs(cli_config_file);
                        ifs >> root_json;
                        if (root_json.contains("printer") && !presets.printer_model.empty() && root_json["printer"].contains(presets.printer_model) &&
                            root_json["printer"][presets.printer_model].contains("machine_limits")) {
                            const auto params = root_json["printer"][presets.printer_model]["machine_limits"].get<std::map<std::string, std::string>>();
                            for (const auto& [param, value] : params) {
                                std::string key = param;
                                key.replace(0, 8, "machine_max");
                                if (auto* option = m_print_config.option<ConfigOptionFloats>(key)) {
                                    ConfigOptionFloats new_option;
                                    new_option.deserialize(value);
                                    for (size_t i = 0; i < option->size(); i++)
                                        if (i < new_option.size() && new_option.values[i] != 0.f && new_option.values[i] < option->values[i])
                                            option->values[i] = new_option.values[i];
                                }
                            }
                        }
                    } catch (...) {
                    }
                }
            }
        }
        if (ret)
            return fail(ret, "Merging the machine settings failed.");
    }
    return {};
}

static void read_merged_extruder_count(MergedExtruders& merged_extruders, DynamicPrintConfig& m_print_config) {
#ifdef ENGINE_ORCA
    // O 995-1000 of the block: the extruder count from the merged nozzles.
    if (m_print_config.option<ConfigOptionFloats>("nozzle_diameter")) {
        merged_extruders.new_extruder_count = int(m_print_config.option<ConfigOptionFloats>("nozzle_diameter")->values.size());
        merged_extruders.new_is_multi_extruder = merged_extruders.new_extruder_count > 1;
#ifndef ENGINE_SNAPMAKER
        merged_extruders.new_printer_extruder_variants = m_print_config.option<ConfigOptionStrings>("printer_extruder_variant", true)->values;
        merged_extruders.new_printer_variant_count = int(merged_extruders.new_printer_extruder_variants.size());
#else
        // No printer_extruder_variant option at bac6fd5 (option(key, true)
        // returns null for a key the engine does not define): one variant,
        // as Snapmaker's CLI has no variant logic.
#endif
    }
#endif
}

/// The process settings a project's maker changed that stay when the run
/// brings another process, either the one the new printer takes or one the
/// caller names. `project_different` is the project's own
/// different_settings_to_system[0]; `brought_different` the same list of the
/// process brought, which is empty for a system preset.
///
/// The official merge keeps exactly these keys when it lays a process the
/// caller did not name over the project (update_full_config with update_all
/// false: BambuStudio.cpp 3531-3539 and 3762-3771 at 56a57d0; OrcaSlicer.cpp
/// the same lambda), and on a printer change it keeps the project's whole
/// process (3846-3863). It replaces every key only for a process file the
/// caller hands it (3784), whose own changes its caller wrote into that file.
/// This command line is given a process by name for any printer, so the
/// maker's changes ride on top of it. That is the desktop's "Transfer": when a
/// printer change makes the changed process unusable the app asks (Tab.cpp
/// 7040 at 56a57d0; OrcaSlicer 7669 at f92a7c0; Snapmaker Orca 6040 at
/// bac6fd5), and Transfer copies the changed settings onto the process
/// selected next (cache_config_diff and apply_config_from_cache: Tab.cpp
/// 2776-2780, 2869-2885, 7309; OrcaSlicer 2792, 2798, 7927; Snapmaker Orca
/// 2435, 2449, 6343). Two kinds of keys
/// do not stay: one the brought process file itself changes (the caller's own
/// choice), and enable_prime_tower across a change of extruder count.
static std::set<std::string> maker_keys_to_keep(const std::string& project_different, const std::string& brought_different,
                                                const DynamicPrintConfig& m_print_config, PrinterCompatibility& compatibility) {
    std::vector<std::string> maker, brought;
    unescape_strings_cstyle(project_different, maker);
    unescape_strings_cstyle(brought_different, brought);
    std::set<std::string> keep;
    for (const std::string& key : maker) {
        if (key.empty() || key == "compatible_printers" || !m_print_config.has(key))
            continue;
        const bool callers_own = std::find(brought.begin(), brought.end(), key) != brought.end();
        const bool printers_own = compatibility.tower_follows_printer && key == "enable_prime_tower";
        auto& list = (callers_own || printers_own) ? compatibility.maker_settings_not_kept : compatibility.maker_settings_kept;
        if (std::find(list.begin(), list.end(), key) == list.end())
            list.push_back(key);
        if (!callers_own && !printers_own)
            keep.insert(key);
        else
            compatibility.maker_values_not_kept[key] = m_print_config.opt_serialize(key);
    }
    return keep;
}

/// The process settings the project file lists as changed by its maker that the
/// load over the system presets took off the list, with their values. The load
/// lists again what differs from today's preset, as the desktop does
/// (PresetBundle::full_fff_config), so a maker's value that today's preset now
/// has too is no change any more. The desktop then has nothing to transfer to
/// another process, and neither has maker_keys_to_keep.
static DynamicPrintConfig maker_settings_off_the_list(const std::vector<std::string>& file_different,
                                                      const std::string& project_different,
                                                      const DynamicPrintConfig& m_print_config) {
    DynamicPrintConfig values;
    std::vector<std::string> file, project;
    if (!file_different.empty())
        unescape_strings_cstyle(file_different[0], file);
    unescape_strings_cstyle(project_different, project);
    for (const std::string& key : file)
        if (!key.empty() && key != "compatible_printers" && std::find(project.begin(), project.end(), key) == project.end())
            if (const ConfigOption* value = m_print_config.option(key))
                values.set_key_value(key, value->clone());
    return values;
}

/// different_settings_to_system[0] after the maker's kept keys joined the
/// list the brought process states.
static std::string with_maker_keys(const std::string& brought_different, const std::set<std::string>& kept) {
    std::vector<std::string> keys;
    unescape_strings_cstyle(brought_different, keys);
    for (const std::string& key : kept)
        if (std::find(keys.begin(), keys.end(), key) == keys.end())
            keys.push_back(key);
    keys.erase(std::remove(keys.begin(), keys.end(), std::string()), keys.end());
    return escape_strings_cstyle(keys);
}

static StepResult merge_process_preset_values(LoadedSettingsPresets& presets,
        PrinterCompatibility& compatibility, DynamicPrintConfig& m_print_config, bool up_config_to_date,
        bool skip_modified_gcodes, std::vector<std::string>& different_settings,
        std::vector<std::string>& inherits_group, std::vector<int>& new_variant_index,
        bool& variant_count_changed, int& current_print_variant_count,
        std::vector<std::string>& print_compatible_printers) {
    if (!presets.new_process_name.empty() || up_config_to_date) {
        std::vector<std::string> different_keys;
        if (presets.new_process_name.empty()) {
            if (!different_settings.empty()) {
                unescape_strings_cstyle(different_settings[0], different_keys);
                auto it = std::find(different_keys.begin(), different_keys.end(), "compatible_printers");
                if (it != different_keys.end()) {
                    *it = different_keys.back();
                    different_keys.pop_back();
                    different_settings[0] = escape_strings_cstyle(different_keys);
                }
            }
            print_compatible_printers = compatibility.current_print_compatible_printers;
        } else {
            // The maker's changed settings, read before the list below
            // becomes the brought process's own.
            std::set<std::string> maker_kept;
            if (compatibility.project_settings && !different_settings.empty())
                maker_kept = maker_keys_to_keep(different_settings[0], presets.brought_process_changes, m_print_config,
                                                compatibility);
            different_keys.assign(maker_kept.begin(), maker_kept.end());
#ifdef ENGINE_SNAPMAKER
            different_settings[0] = "";
#elif defined(ENGINE_ORCA)
            // OrcaSlicer from 2.5 (OrcaSlicer.cpp 3394-3401 at f92a7c0): the
            // value the loaded file states, else the keys it changes against
            // its system parent.
            if (!presets.different_process_setting.empty())
                different_settings[0] = presets.different_process_setting;
            else
                different_settings[0] = presets.new_process_config_is_system ? std::string()
                    : different_settings_to_parent(presets.profiles_dir, "process", presets.load_process_config,
                                                   presets.new_process_system_name);
#else
            different_settings[0] = presets.different_process_setting;
#endif
            if (!maker_kept.empty())
                different_settings[0] = with_maker_keys(different_settings[0], maker_kept);
            inherits_group[0] = presets.new_process_config_is_system ? "" : presets.new_process_system_name;
            print_compatible_printers = presets.new_print_compatible_printers;
        }
        std::set<std::string> different_keys_set(different_keys.begin(), different_keys.end());
        int ret = 0;
        load_default_gcodes_to_config(presets.load_process_config, Preset::TYPE_PRINT);
        if (presets.new_process_name.empty()) {
            const size_t diff_keys_size = different_keys_set.size();
#ifndef ENGINE_SNAPMAKER
            compute_variant_index(m_print_config, presets.load_process_config, "print_extruder_id", "print_extruder_variant",
                                  new_variant_index, variant_count_changed);
#endif
            ret = update_full_config(m_print_config, presets.load_process_config, different_keys_set, variant_count_changed,
                                     print_options_with_variant, empty_options, new_variant_index, false, skip_modified_gcodes);
            if (diff_keys_size != different_keys_set.size())
                different_settings[0] = escape_strings_cstyle(std::vector<std::string>(different_keys_set.begin(), different_keys_set.end()));
        } else {
            // Every key of the brought process, less the maker's kept ones.
            // With none kept this is the official call (update_all).
#ifndef ENGINE_SNAPMAKER
            if (!different_keys_set.empty())
                compute_variant_index(m_print_config, presets.load_process_config, "print_extruder_id", "print_extruder_variant",
                                      new_variant_index, variant_count_changed);
#endif
            ret = update_full_config(m_print_config, presets.load_process_config, different_keys_set, variant_count_changed,
                                     print_options_with_variant, empty_options, new_variant_index, different_keys_set.empty());
        }
#ifndef ENGINE_SNAPMAKER
        current_print_variant_count = int(m_print_config.option<ConfigOptionStrings>("print_extruder_variant", true)->values.size());
#endif
        if (ret)
            return fail(ret, "Merging the process settings failed.");
    }
    return {};
}

static void read_nozzle_volume_types(MergedExtruders& merged_extruders,
        const PrinterCompatibility& compatibility, const ProjectFacts& facts,
        DynamicPrintConfig& m_print_config, DynamicPrintConfig& m_extra_config,
        std::vector<NozzleVolumeType>& new_nozzle_volume_type) {
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // OrcaSlicer from 2.5 (OrcaSlicer.cpp 3442-3453 at f92a7c0): a value on the
    // command line wins, else the project's types or the printer's defaults.
    // The project then carries one type per nozzle, as the app writes it, so
    // an export opens again with the types it was sliced with; the command
    // line's value is laid over the project later, so it is sized as well.
    {
        (void)compatibility; (void)facts;
        auto* cli_nozzle_volume_type = m_extra_config.option<ConfigOptionEnumsGeneric>("nozzle_volume_type");
        const bool cli_has = cli_nozzle_volume_type != nullptr && !cli_nozzle_volume_type->values.empty();
        new_nozzle_volume_type =
            nozzle_volume_types_per_nozzle(cli_has ? m_extra_config : m_print_config, merged_extruders.new_extruder_count);
        std::vector<int>& project_types = m_print_config.option<ConfigOptionEnumsGeneric>("nozzle_volume_type", true)->values;
        project_types.assign(new_nozzle_volume_type.begin(), new_nozzle_volume_type.end());
        if (cli_nozzle_volume_type != nullptr)
            cli_nozzle_volume_type->values = project_types;
        return;
    }
#endif
#ifndef ENGINE_ORCA
    sync_nozzle_volume_type_to_extruder_count(m_print_config, m_extra_config.has("nozzle_volume_type"));
    const bool different_extruder = m_print_config.support_different_extruders(merged_extruders.new_extruder_count);
    (void)different_extruder;
    merged_extruders.new_is_multi_extruder = merged_extruders.new_extruder_count > 1;
    merged_extruders.new_printer_extruder_variants = m_print_config.option<ConfigOptionStrings>("printer_extruder_variant", true)->values;
    merged_extruders.new_printer_variant_count = int(merged_extruders.new_printer_extruder_variants.size());
#endif
    if (m_extra_config.has("nozzle_volume_type")) {
        if (auto* opt = dynamic_cast<const ConfigOptionEnumsGeneric*>(m_extra_config.option("nozzle_volume_type")))
            for (int v : opt->values)
                new_nozzle_volume_type.push_back(NozzleVolumeType(v));
    } else {
#ifndef ENGINE_ORCA
        auto* opt_print_nvt = dynamic_cast<const ConfigOptionEnumsGeneric*>(m_print_config.option("nozzle_volume_type"));
        if (opt_print_nvt && opt_print_nvt->values.size() >= size_t(merged_extruders.new_extruder_count)) {
            for (int i = 0; i < merged_extruders.new_extruder_count; i++)
                new_nozzle_volume_type.push_back(NozzleVolumeType(opt_print_nvt->values[i]));
        } else {
            if (!compatibility.machine_switch)
                for (int v : facts.current_nozzle_volume_type)
                    new_nozzle_volume_type.push_back(NozzleVolumeType(v));
            new_nozzle_volume_type.resize(merged_extruders.new_extruder_count, nvtStandard);
        }
#else
        new_nozzle_volume_type.resize(merged_extruders.new_extruder_count, nvtStandard);
#endif
    }
    new_nozzle_volume_type.resize(std::max<size_t>(new_nozzle_volume_type.size(), size_t(merged_extruders.new_extruder_count)), nvtStandard);
}

static void read_extruder_variant_names(const MergedExtruders& merged_extruders,
        DynamicPrintConfig& m_print_config, const std::vector<NozzleVolumeType>& new_nozzle_volume_type,
        std::vector<std::string>& new_extruder_variants) {
#ifndef ENGINE_SNAPMAKER
    const auto* opt_extruder_type = dynamic_cast<const ConfigOptionEnumsGeneric*>(m_print_config.option("extruder_type"));
    for (int e = 0; e < merged_extruders.new_extruder_count; e++) {
        const ExtruderType extruder_type = opt_extruder_type ? (ExtruderType)(opt_extruder_type->get_at(e)) : etDirectDrive;
        new_extruder_variants[e] = get_extruder_variant_string(extruder_type, new_nozzle_volume_type[e]);
    }
#else
    // No ExtruderType enum and no get_extruder_variant_string at bac6fd5, so
    // this engine names no extruder variant.
#endif
}

static void record_current_nozzle_variants(const ProjectFacts& facts, DynamicPrintConfig& m_print_config,
        SettingsMerge& out, std::vector<NozzleVolumeType>& current_nozzle_volume_type) {
    for (int v : facts.current_nozzle_volume_type)
        current_nozzle_volume_type.push_back(NozzleVolumeType(v));
    if (current_nozzle_volume_type.empty())
        current_nozzle_volume_type.resize(facts.current_extruder_count, nvtStandard);
#ifndef ENGINE_SNAPMAKER
    out.current_print_extruder_variants = m_print_config.option<ConfigOptionStrings>("print_extruder_variant", true)->values;
#else
    // No print_extruder_variant option at bac6fd5: no variant names to carry.
#endif
}

static StepResult switch_process_extruder_variants(LoadedSettingsPresets& presets,
        MergedExtruders& merged_extruders, PrinterCompatibility& compatibility, ProjectFacts& facts,
        const std::string& profiles_dir, DynamicPrintConfig& m_print_config, std::string& why,
        std::vector<std::string>& different_settings, int current_print_variant_count,
        std::vector<std::string>& print_compatible_printers, std::vector<std::string>& new_extruder_variants) {
    // Skipped after --switch-process: the new system process is the new
    // printer's already (BambuStudio.cpp 4124-4126 at 7aff212).
    if (compatibility.machine_switch && !compatibility.process_switched) {
        print_compatible_printers.push_back(presets.new_printer_system_name);
        const std::string old_setting = different_settings[0];
        if (old_setting.empty())
            different_settings[0] = "compatible_printers";
        else {
            std::vector<std::string> keys;
            unescape_strings_cstyle(old_setting, keys);
            if (std::find(keys.begin(), keys.end(), "compatible_printers") == keys.end())
                different_settings[0] = old_setting + ";compatible_printers";
        }
        // The process the new printer takes. The official CLI reads it from
        // the package's process_full folder (B 3480-3521; OrcaSlicer.cpp
        // 3003-3011: resources/orca/profiles/BBL/process_full/
        // <default_print_profile>.json), which the open-source package does not
        // ship: the official 2.4.2 build refuses the switch with "cannot find
        // the settings file" (-3) - and so did this port, with a sentence that
        // never said to give a process file. The desktop app switches printers
        // from the presets its package does ship: PresetBundle::update_compatible
        // keeps the current process while the new printer is one it suits and
        // otherwise selects the best compatible system preset, the printer's
        // default_print_profile first (PresetBundle.cpp 8826-8861, Preset.hpp
        // 834-857, Tab.cpp 7748-7758 at f92a7c0), whose settings then are the
        // process's (PresetBundle::full_config, PresetBundle.cpp 3858-3862).
        // Both engines run that rule; the process_full file is read only where
        // the desktop pick found nothing and the extruder count changed, which
        // is the case the official CLI's own branch is for.
        if (presets.new_process_name.empty()) {
            // The process list to search is the NEW printer's vendor's, not
            // the project's: the desktop tags every loaded preset with the
            // vendor bundle it came from (PresetBundle.cpp 4992) and a printer
            // model resolves to its vendor by that bundle's machine_list
            // (PresetBundle.cpp 617-622). A Snapmaker machine preset switched
            // into a BBL project therefore reads the Snapmaker process list
            // (PresetBundle::find_preset_vendor, OrcaSlicer PresetBundle.cpp
            // 244-318 at 31f6803). With no bundle naming the preset the
            // project's vendor list is searched, as before.
            std::string new_vendor = desktop_printer_vendor(profiles_dir, presets.new_printer_system_name);
            if (new_vendor.empty())
                new_vendor = "BBL";
            const DesktopProcessSwitch picked = desktop_printer_switch_process(
                profiles_dir, new_vendor, presets.new_printer_system_name, presets.new_default_process_name, m_print_config,
                compatibility.current_print_compatible_printers, facts.current_process_system_name);
            if (picked.replaced) {
                // The preset, less its bookkeeping key and less the settings
                // the project's maker changed, which stay (maker_keys_to_keep).
                // The whole preset was applied here before, which turned a
                // maker's supports off and reset their walls and infill
                // without a word.
                DynamicPrintConfig picked_config = picked.config;
                picked_config.erase("print_settings_id");
                std::set<std::string> maker_kept;
                if (compatibility.project_settings)
                    maker_kept = maker_keys_to_keep(different_settings[0], std::string(), m_print_config, compatibility);
                std::vector<int> picked_variant_index;
                bool picked_variant_count_changed = false;
#ifndef ENGINE_SNAPMAKER
                if (!maker_kept.empty())
                    compute_variant_index(m_print_config, picked_config, "print_extruder_id", "print_extruder_variant",
                                          picked_variant_index, picked_variant_count_changed);
#endif
                std::set<std::string> keep_set = maker_kept;
                if (update_full_config(m_print_config, picked_config, keep_set, picked_variant_count_changed,
                                       print_options_with_variant, empty_options, picked_variant_index, maker_kept.empty()))
                    return fail(CLI_CONFIG_FILE_ERROR, "Merging the new printer's process failed.");
                different_settings[0] = with_maker_keys("compatible_printers", maker_kept);
                // The process is now the selected preset: it names itself, as
                // the desktop's full config does (PresetBundle.cpp 4106).
                m_print_config.option<ConfigOptionString>("print_settings_id", true)->value = picked.name;
                // The pick, on the record.
                emit({{"event","presets_resolved"},
                      {"tag","ProcessSwitched"},
                      {"printer", presets.new_printer_system_name},
                      {"process", picked.name},
                      {"message","The printer '" + presets.new_printer_system_name + "' does not take the project's process; "
                                 "it takes '" + picked.name + "'"}});
            }
#ifdef ENGINE_BAMBU
            // The official branch reads the new printer's default process out
            // of the package's process_full folder (B 3480-3521). The
            // open-source package does not ship that folder, and the branch
            // used to run whenever the extruder or variant counts differed -
            // which a project that states no print_extruder_variant makes true
            // (0 against the printer's 1) - so a machine-only switch refused
            // with "cannot find the settings file .../process_full/...", a path
            // inside the package. With no such file the desktop rule stands:
            // the pick above found no compatible preset of its own, so the
            // project's process is kept.
            else if (!presets.new_default_process_name.empty() &&
                     boost::filesystem::exists(full_preset_path("process_full", presets.new_default_process_name)) &&
                     (facts.current_extruder_count != merged_extruders.new_extruder_count ||
                      current_print_variant_count != merged_extruders.new_printer_variant_count)) {
                // The official branch: the printer's own default process.
                const std::string file_path = full_preset_path("process_full", presets.new_default_process_name);
                DynamicPrintConfig config;
                std::string config_type, config_name, filament_id, config_from;
                if (int ret = load_settings_file(profiles_dir, file_path, config, config_type, config_name, filament_id, config_from, why); ret)
                    return fail(ret, why);
                if (config_type != "process" || config_from != "system")
                    return fail(CLI_CONFIG_FILE_ERROR, file_path + " is not a system process file; give a system "
                                                                   "process preset from the package's profiles");
                int ret = 0;
                std::set<std::string> keys = print_options_with_variant;
                if (!facts.current_is_multi_extruder && merged_extruders.new_is_multi_extruder && current_print_variant_count == 1)
                    ret = m_print_config.update_values_from_single_to_multi(config, keys, "print_extruder_id", "print_extruder_variant");
                else
                    ret = m_print_config.update_values_from_multi_to_multi(config, keys, "print_extruder_id", "print_extruder_variant",
                                                                           new_extruder_variants);
                if (ret)
                    return fail(CLI_CONFIG_FILE_ERROR, "Moving the process values to the new extruders failed.");
            }
#endif
            else {
                emit({{"event","presets_resolved"},
                      {"tag","ProcessKept"},
                      {"printer", presets.new_printer_system_name},
                      {"process", facts.current_process_system_name},
                      {"message","The printer '" + presets.new_printer_system_name + "' suits the project's process; "
                                 "it is kept"}});
            }
        }
    }
    return {};
}

static StepResult merge_filament_slot_values(LoadedFilamentSettings& filaments,
        DynamicPrintConfig& m_print_config, bool skip_modified_gcodes, int filament_count,
        std::vector<std::string>& different_settings, std::vector<std::string>& inherits_group,
        std::vector<int>& old_variant_counts, std::vector<int>& old_start_indice,
        std::vector<int>& new_variant_counts) {
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // OrcaSlicer from 2.5 (OrcaSlicer.cpp 3585-3592 at f92a7c0): the
    // per-variant options are laid out one value per variant of the current
    // filaments before each loaded filament replaces its own variants,
    // including an option only a loaded filament defines, which otherwise
    // starts as one default value and never reaches the others.
    for (const DynamicPrintConfig& loaded : filaments.load_filaments_config)
        for (const std::string& opt_key : filament_options_with_variant)
            if (opt_key != "filament_extruder_variant" && loaded.has(opt_key))
                m_print_config.option(opt_key, true);
    normalize_filament_values_to_variants(m_print_config);
#endif
    for (size_t index = 0; index < filaments.load_filaments_config.size(); index++) {
        DynamicPrintConfig& config = filaments.load_filaments_config[index];
        const int filament_index = filaments.load_filaments_index[index];
        if (filament_index < 1 || filament_index > filament_count)
            continue;
        std::vector<std::string> different_keys;
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
        // Before load_default_gcodes_to_config, which creates G-code keys the
        // file does not state and would list them as changed (OrcaSlicer.cpp
        // 3602-3610 at f92a7c0).
        const std::string filament_different_settings = filaments.load_filament_count > 0
            ? different_settings_to_parent(filaments.profiles_dir, "filament", config, filaments.load_filaments_inherit[index])
            : std::string();
#endif
        load_default_gcodes_to_config(config, Preset::TYPE_FILAMENT);
        if (filaments.load_filament_count > 0) {
            auto* opt_filament_settings = static_cast<ConfigOptionStrings*>(m_print_config.option("filament_settings_id", true));
            ConfigOptionString filament_name_setting(filaments.load_filaments_name[index]);
            if (int(opt_filament_settings->size()) < filament_count)
                opt_filament_settings->resize(filament_count, &filament_name_setting);
            opt_filament_settings->set_at(&filament_name_setting, filament_index - 1, 0);
            config.erase("filament_settings_id");
#ifdef ENGINE_SNAPMAKER
            different_settings[filament_index] = "";   // Snapmaker_Orca.cpp at bac6fd5
#elif defined(ENGINE_ORCA)
            different_settings[filament_index] = filament_different_settings;   // OrcaSlicer.cpp 3626-3630 at f92a7c0
#else
            if (config.option("different_settings_to_system")) {
                const std::vector<std::string> fds = config.option<ConfigOptionStrings>("different_settings_to_system", true)->values;
                different_settings[filament_index] = fds.empty() ? "" : fds[0];
                config.erase("different_settings_to_system");
            } else
                different_settings[filament_index] = "";
#endif
            inherits_group[filament_index] = filaments.load_filaments_inherit[index];
        } else if (!different_settings.empty()) {
            unescape_strings_cstyle(different_settings[filament_index], different_keys);
        }
        {
            auto* opt_filament_ids = static_cast<ConfigOptionStrings*>(m_print_config.option("filament_ids", true));
            ConfigOptionString filament_id_setting(filaments.load_filaments_id[index]);
            if (int(opt_filament_ids->size()) < filament_count)
                opt_filament_ids->resize(filament_count, &filament_id_setting);
            opt_filament_ids->set_at(&filament_id_setting, filament_index - 1, 0);
        }
#ifdef ENGINE_SNAPMAKER
        // No filament_extruder_variant option and no variant name at
        // bac6fd5: one slot per filament, so there is no variant index to
        // build and no variant stride for the bookkeeping below.
        const int new_variant_count = 1;
        const int old_variant_count = 1;
#else
        ConfigOptionStrings* curr_variant_opt = m_print_config.option<ConfigOptionStrings>("filament_extruder_variant");
        if (!curr_variant_opt) {
            curr_variant_opt = m_print_config.option<ConfigOptionStrings>("filament_extruder_variant", true);
            curr_variant_opt->values.resize(filament_count, get_extruder_variant_string(etDirectDrive, nvtStandard));
        }
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
        // One variant per filament for the filaments the project did not know
        // about (OrcaSlicer.cpp 3651-3654 at f92a7c0).
        if ((int)curr_variant_opt->values.size() < filament_count)
            curr_variant_opt->values.resize(filament_count, get_extruder_variant_string(etDirectDrive, nvtStandard));
#endif
        const auto* new_variant_opt = dynamic_cast<const ConfigOptionStrings*>(config.option("filament_extruder_variant", true));
        const int new_variant_count = int(new_variant_opt->size());
        const int old_variant_count = old_variant_counts[filament_index - 1];
        std::vector<int> new_variant_indice(new_variant_count, -1);
        for (int i = 0; i < new_variant_count; i++)
            for (int j = old_start_indice[filament_index - 1]; j < old_start_indice[filament_index - 1] + old_variant_count &&
                                                               j < int(curr_variant_opt->values.size()); j++)
                if (curr_variant_opt->values[j] == new_variant_opt->values[i]) {
                    new_variant_indice[i] = j;
                    break;
                }
#endif // ENGINE_SNAPMAKER
        std::set<std::string> different_keys_set(different_keys.begin(), different_keys.end());
#ifdef ENGINE_SNAPMAKER
        std::set<std::string> flow_variant_copy;   // merged by group below
#endif
        const size_t diff_keys_size = different_keys_set.size();
        for (const t_config_option_key& opt_key : config.keys()) {
            const ConfigOption* source_opt = config.option(opt_key);
            if (source_opt == nullptr)
                return fail(CLI_CONFIG_FILE_ERROR, "Filament " + std::to_string(filament_index) + " has no value for " + opt_key + ".");
            if (filaments.load_filament_count == 0 && !different_keys_set.empty()) {
                auto iter = different_keys_set.find(opt_key);
                if (iter != different_keys_set.end()) {
                    if (skip_modified_gcodes && gcodes_key_set.count(opt_key)) {
                        different_keys_set.erase(iter);
                    } else {
#ifndef ENGINE_SNAPMAKER
                        // ConfigOptionVectorBase::set_with_restore_2 is
                        // OrcaSlicer 2.4 only, and this engine has no
                        // variant tables, so this branch never runs; the
                        // key is copied by the plain path below.
                        if (filament_options_with_variant.count(opt_key)) {
                            ConfigOption* opt = m_print_config.option(opt_key);
                            if (opt == nullptr)
                                return fail(CLI_CONFIG_FILE_ERROR, "The project has no value for " + opt_key + ".");
                            auto* opt_vec_dst = static_cast<ConfigOptionVectorBase*>(opt);
                            auto* opt_vec_src = static_cast<const ConfigOptionVectorBase*>(source_opt);
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
                            // OrcaSlicer from 2.5 (OrcaSlicer.cpp 3717-3729 at
                            // f92a7c0): a project with fewer filaments than are
                            // loaded gets the destination grown to the
                            // filament's slot first, and a value that cannot be
                            // applied ends the run with a sentence, not an abort.
                            try {
                                if (opt_vec_src->size() > 0 &&
                                    opt_vec_dst->size() < size_t(old_start_indice[filament_index - 1] + old_variant_count))
                                    opt_vec_dst->resize(size_t(old_start_indice[filament_index - 1] + old_variant_count), opt_vec_src);
                                opt_vec_dst->set_with_restore_2(opt_vec_src, new_variant_indice, old_start_indice[filament_index - 1], old_variant_count);
                            } catch (const std::exception& ex) {
                                return fail(CLI_CONFIG_FILE_ERROR, "filament " + std::to_string(filament_index) + ": option " +
                                                                   opt_key + " could not be applied: " + ex.what());
                            }
#else
                            opt_vec_dst->set_with_restore_2(opt_key, opt_vec_src, new_variant_indice, old_start_indice[filament_index - 1], old_variant_count);
#endif
                        }
#endif // ENGINE_SNAPMAKER
                        continue;
                    }
                }
            }
            if (source_opt->is_scalar()) {
                if (opt_key == "compatible_printers_condition") {
                    auto* dst = static_cast<ConfigOptionStrings*>(m_print_config.option("compatible_machine_expression_group", true));
                    ConfigOptionString empty;
                    if (dst->size() == 0)
                        dst->resize(filament_count + 2, &empty);
                    dst->set_at(source_opt, filament_index, 0);
                } else if (opt_key == "compatible_prints_condition") {
                    auto* dst = static_cast<ConfigOptionStrings*>(m_print_config.option("compatible_process_expression_group", true));
                    ConfigOptionString empty;
                    if (dst->size() == 0)
                        dst->resize(filament_count, &empty);
                    dst->set_at(source_opt, filament_index - 1, 0);
                }
                continue;
            }
            if (opt_key == "compatible_prints" || opt_key == "compatible_printers" || opt_key == "model_id" ||
                opt_key == "dev_model_name" || opt_key == "filament_settings_id")
                continue;
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
            // Rebuilt from every filament after this loop (OrcaSlicer.cpp 3762-3764 at f92a7c0).
            if (filament_dev_options.find(opt_key) != filament_dev_options.end())
                continue;
#endif
            ConfigOption* opt = m_print_config.option(opt_key, true);
            if (opt == nullptr)
                return fail(CLI_CONFIG_FILE_ERROR, "Cannot take " + opt_key + " from filament " + std::to_string(filament_index) + ".");
            auto* opt_vec_dst = static_cast<ConfigOptionVectorBase*>(opt);
            auto* opt_vec_src = static_cast<const ConfigOptionVectorBase*>(source_opt);
#ifndef ENGINE_SNAPMAKER
            // No variant tables in this engine: every filament option is
            // copied straight to the filament's own slot, as below.
            if (filament_options_with_variant.count(opt_key)) {
                std::vector<int> temp_variant_indice(new_variant_count, -1);
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
                // As above (OrcaSlicer.cpp 3778-3787 at f92a7c0).
                try {
                    if (opt_vec_src->size() > 0 &&
                        opt_vec_dst->size() < size_t(old_start_indice[filament_index - 1] + old_variant_count))
                        opt_vec_dst->resize(size_t(old_start_indice[filament_index - 1] + old_variant_count), opt_vec_src);
                    opt_vec_dst->set_with_restore_2(opt_vec_src, temp_variant_indice, old_start_indice[filament_index - 1], old_variant_count, true);
                } catch (const std::exception& ex) {
                    return fail(CLI_CONFIG_FILE_ERROR, "filament " + std::to_string(filament_index) + ": option " + opt_key +
                                                       " could not be applied: " + ex.what());
                }
#else
                opt_vec_dst->set_with_restore_2(opt_key, opt_vec_src, temp_variant_indice, old_start_indice[filament_index - 1], old_variant_count, true);
#endif
                if (opt_key == "filament_extruder_variant")
                    new_variant_counts[filament_index - 1] = int(opt_vec_src->size());
            } else
#endif // ENGINE_SNAPMAKER
#ifdef ENGINE_SNAPMAKER
            if (is_filament_flow_variant_option(opt_key) || opt_key == "filament_flow_support")
                flow_variant_copy.insert(opt_key);
            else
#endif
                opt_vec_dst->set_at(opt_vec_src, filament_index - 1, 0);
        }
#ifdef ENGINE_SNAPMAKER
        merge_flow_variant_group(m_print_config, config, size_t(filament_index - 1), size_t(filament_count),
                                 flow_variant_copy);
#endif
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
        // OrcaSlicer from 2.5 (OrcaSlicer.cpp 3798-3814 at f92a7c0): a
        // per-variant option the loaded filament does not define keeps the
        // values of the variants the filament already had, and a variant new
        // to it takes its first one's.
        {
            const int old_start = old_start_indice[filament_index - 1];
            std::vector<int> kept_variant_indice = new_variant_indice;
            for (int& i : kept_variant_indice)
                if (i < 0)
                    i = old_start;
            for (const std::string& opt_key : filament_options_with_variant) {
                if (config.has(opt_key))
                    continue;
                auto* opt_vec_dst = dynamic_cast<ConfigOptionVectorBase*>(m_print_config.option(opt_key));
                if (opt_vec_dst == nullptr || opt_vec_dst->size() < size_t(old_start + old_variant_count))
                    continue;
                // set_with_restore_2() pads its source in place
                std::unique_ptr<ConfigOption> old_values(opt_vec_dst->clone());
                opt_vec_dst->set_with_restore_2(static_cast<ConfigOptionVectorBase*>(old_values.get()), kept_variant_indice,
                                                old_start, old_variant_count, true);
            }
        }
#endif
        if (old_variant_count != new_variant_count)
            for (int i = int(index) + 1; i < filament_count; i++)
                old_start_indice[i] += new_variant_count - old_variant_count;
        if (diff_keys_size != different_keys_set.size())
            different_settings[filament_index] =
                escape_strings_cstyle(std::vector<std::string>(different_keys_set.begin(), different_keys_set.end()));
    }
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // OrcaSlicer from 2.5 (OrcaSlicer.cpp 3837-3848 at f92a7c0): an option of
    // filament_dev_options holds several values per filament, so one
    // filament's values cannot be replaced in place. The stored values cannot
    // be told apart per filament either, so they are kept as they are unless
    // every slot has a loaded config; then each option is built again from
    // the filaments, one after another.
    if (!filaments.load_filaments_config.empty()) {
        std::vector<const DynamicPrintConfig*> filament_configs(std::max(filament_count, 0), nullptr);
        for (size_t index = 0; index < filaments.load_filaments_config.size(); index++)
            if (filaments.load_filaments_index[index] >= 1 && filaments.load_filaments_index[index] <= filament_count)
                filament_configs[filaments.load_filaments_index[index] - 1] = &filaments.load_filaments_config[index];
        if (std::find(filament_configs.begin(), filament_configs.end(), nullptr) == filament_configs.end())
            set_filament_dev_options(m_print_config, filament_configs);
    }
#endif
    return {};
}

static StepResult merge_filament_preset_values(LoadedFilamentSettings& filaments,
        DynamicPrintConfig& m_print_config, bool up_config_to_date, bool skip_modified_gcodes,
        int filament_count, std::vector<std::string>& different_settings,
        std::vector<std::string>& inherits_group) {
    // The filaments into the print settings (B 3524-3757; O 3041-3264).
    if (filaments.load_filament_count > 0 || up_config_to_date) {
        std::vector<int> old_start_indice(filament_count, 0);
        std::vector<int> old_variant_counts(filament_count, 1), new_variant_counts;
#ifdef ENGINE_SNAPMAKER
        // No filament_self_index option at bac6fd5 (option(key, true) is null
        // for it): one slot per filament, as Snapmaker's CLI keeps them.
        std::vector<int> old_self_indice(std::max(filament_count, 0));
        for (int i = 0; i < filament_count; i++)
            old_self_indice[i] = i + 1;
#else
        ConfigOptionInts* filament_self_index_opt = m_print_config.option<ConfigOptionInts>("filament_self_index");
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
        // OrcaSlicer from 2.5 (OrcaSlicer.cpp 3533-3554 at f92a7c0): a
        // filament_self_index carried over from a stale project can disagree
        // with the filament count; the tables below are sized to that count
        // and walked with these indices. An index above the count, one below
        // 1, or a list that covers fewer filaments than are loaded now makes
        // the list be built again.
        if (filament_self_index_opt) {
            int max_self_index = 0, min_self_index = 1;
            for (int v : filament_self_index_opt->values) {
                max_self_index = std::max(max_self_index, v);
                min_self_index = std::min(min_self_index, v);
            }
            if (max_self_index > filament_count || min_self_index < 1 || max_self_index < filament_count ||
                (int)filament_self_index_opt->values.size() < filament_count)
                filament_self_index_opt = nullptr;
        }
#endif
        if (!filament_self_index_opt) {
            filament_self_index_opt = m_print_config.option<ConfigOptionInts>("filament_self_index", true);
            std::vector<int>& indice = filament_self_index_opt->values;
            indice.resize(filament_count);
            for (int i = 0; i < filament_count; i++)
                indice[i] = i + 1;
        }
        const std::vector<int> old_self_indice = filament_self_index_opt->values;
#endif
        int k = -1, current_filament = 0;
        for (size_t i = 0; i < old_self_indice.size(); i++) {
            if (old_self_indice[i] > current_filament) {
                current_filament = old_self_indice[i];
                if (k + 1 < filament_count) {
                    old_start_indice[++k] = int(i);
                    old_variant_counts[k] = 1;
                }
            } else if (k >= 0)
                old_variant_counts[k] = old_variant_counts[k] + 1;
        }
        new_variant_counts = old_variant_counts;
        if (auto step = merge_filament_slot_values(filaments, m_print_config,
                skip_modified_gcodes, filament_count, different_settings, inherits_group,
                old_variant_counts, old_start_indice, new_variant_counts); step.code)
            return step;
#ifndef ENGINE_SNAPMAKER
        // filament_extruder_variant / filament_self_index are OrcaSlicer 2.4
        // only; without variant tables each filament is its own slot.
        if (m_print_config.option<ConfigOptionStrings>("filament_extruder_variant")) {
            std::vector<int>& indice = m_print_config.option<ConfigOptionInts>("filament_self_index", true)->values;
            const int index_size = int(m_print_config.option<ConfigOptionStrings>("filament_extruder_variant")->size());
            indice.resize(index_size, 1);
            int n = 0;
            for (int i = 0; i < filament_count; i++)
                for (int j = 0; j < new_variant_counts[i] && n < index_size; j++)
                    indice[n++] = i + 1;
        }
#endif // ENGINE_SNAPMAKER
    }
    return {};
}

static StepResult calculate_filament_flush_matrix(const MergedExtruders& merged_extruders,
        DynamicPrintConfig& m_print_config, DynamicPrintConfig& m_extra_config,
        const std::vector<std::string>& project_colors, size_t project_filament_count) {
    ConfigOptionBools* filament_is_support = m_print_config.option<ConfigOptionBools>("filament_is_support", true);
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // OrcaSlicer from 2.5 (OrcaSlicer.cpp 3947-3954 at f92a7c0): a filament
    // preset loaded on its own may leave these out; a missing diameter
    // follows the first filament, a missing support flag is off.
    {
        auto* filament_diameter = static_cast<ConfigOptionVectorBase*>(m_print_config.option("filament_diameter", true));
        if (filament_diameter->size() < project_filament_count)
            filament_diameter->resize(project_filament_count);
        if (filament_is_support->size() < project_filament_count)
            filament_is_support->values.resize(project_filament_count, false);
    }
    // A mixed slot never reaches a nozzle, so its row and column stay empty,
    // as in the app. The flags are not merged into the settings yet, so they
    // win here (4003-4010, 4021).
    const ConfigOptionBools* is_mixed_opt = m_extra_config.option<ConfigOptionBools>("filament_is_mixed");
    if (!is_mixed_opt)
        is_mixed_opt = m_print_config.option<ConfigOptionBools>("filament_is_mixed");
    const auto is_mixed_slot = [is_mixed_opt](size_t idx) {
        return is_mixed_opt && idx < is_mixed_opt->values.size() && is_mixed_opt->values[idx];
    };
#else
    const auto is_mixed_slot = [](size_t) { return false; };
#endif
    const std::vector<int> min_flush_volumes = get_min_flush_volumes(m_print_config, 0, project_filament_count);
    if (filament_is_support->size() != project_filament_count)
        return fail(CLI_CONFIG_FILE_ERROR, "filament_is_support has " + std::to_string(filament_is_support->size()) +
                                           " values for " + std::to_string(project_filament_count) + " filament colours.");
    std::vector<double>& flush_vol_matrix = m_print_config.option<ConfigOptionFloats>("flush_volumes_matrix", true)->values;
#ifdef ENGINE_SNAPMAKER
    // Snapmaker's CLI computes one filament-by-filament matrix with a
    // single flush_multiplier of 1 (a scalar there), and no per-nozzle
    // flush dataset, which the engine does not define
    // (references/SnapmakerOrca/src/Snapmaker_Orca.cpp:2839-2896 at bac6fd5).
    flush_vol_matrix.resize(project_filament_count * project_filament_count, 0.f);
    m_print_config.option<ConfigOptionFloat>("flush_multiplier", true)->value = 1.f;
    for (size_t from_idx = 0; from_idx < project_filament_count; from_idx++) {
        unsigned char from_rgb[4] = {};
        parse_color4(project_colors[from_idx], from_rgb);
        const bool is_from_support = filament_is_support->get_at(from_idx);
        for (size_t to_idx = 0; to_idx < project_filament_count; to_idx++) {
            const bool is_to_support = filament_is_support->get_at(to_idx);
            if (from_idx == to_idx) {
                flush_vol_matrix[project_filament_count * from_idx + to_idx] = 0.f;
                continue;
            }
            int flushing_volume = 0;
            if (is_to_support) {
                flushing_volume = g_flush_volume_to_support;
            } else {
                unsigned char to_rgb[4] = {};
                parse_color4(project_colors[to_idx], to_rgb);
                FlushVolCalculator calculator(min_flush_volumes[from_idx], g_max_flush_volume);
                flushing_volume = calculator.calc_flush_vol(from_rgb[3], from_rgb[0], from_rgb[1], from_rgb[2], to_rgb[3], to_rgb[0], to_rgb[1], to_rgb[2]);
                if (is_from_support)
                    flushing_volume = std::max(g_min_flush_volume_from_support, flushing_volume);
            }
            flush_vol_matrix[project_filament_count * from_idx + to_idx] = flushing_volume;
        }
    }
    (void)merged_extruders.new_extruder_count;
#else
    flush_vol_matrix.resize(project_filament_count * project_filament_count * merged_extruders.new_extruder_count, 0.f);
#ifndef ENGINE_ORCA
    const std::vector<std::string>& flush_filament_ids = m_print_config.option<ConfigOptionStrings>("filament_ids", true)->values;
    auto get_flush_filament_id = [&flush_filament_ids](int idx) -> std::string {
        return (idx >= 0 && idx < (int)flush_filament_ids.size()) ? flush_filament_ids[idx] : std::string();
    };
#endif
    m_print_config.option<ConfigOptionFloats>("flush_multiplier", true)->values.resize(merged_extruders.new_extruder_count, 1.f);
#ifndef ENGINE_ORCA
    m_print_config.option<ConfigOptionFloats>("flush_multiplier_fast", true)->values.resize(merged_extruders.new_extruder_count, 1.2f);
#endif
    std::vector<int> nozzle_flush_dataset(merged_extruders.new_extruder_count, 0);
    {
        std::vector<int> nozzle_flush_dataset_full = m_print_config.option<ConfigOptionIntsNullable>("nozzle_flush_dataset", true)->values;
        if (m_print_config.has("printer_extruder_variant"))
            nozzle_flush_dataset_full.resize(merged_extruders.new_printer_variant_count, 0);
        else
            nozzle_flush_dataset_full.resize(1, 0);
        std::vector<int> extruders;
        if (m_print_config.has("extruder_type"))
            extruders = m_print_config.option<ConfigOptionEnumsGeneric>("extruder_type")->values;
        else
            extruders.resize(1, int(ExtruderType::etDirectDrive));
        std::vector<int> volume_types;
        if (m_print_config.has("nozzle_volume_type"))
            volume_types = m_print_config.option<ConfigOptionEnumsGeneric>("nozzle_volume_type")->values;
        else
            volume_types.resize(1, int(NozzleVolumeType::nvtStandard));
        if (m_extra_config.has("nozzle_volume_type"))
            volume_types = m_extra_config.option<ConfigOptionEnumsGeneric>("nozzle_volume_type")->values;
        extruders.resize(std::max<size_t>(extruders.size(), size_t(merged_extruders.new_extruder_count)), extruders.empty() ? 0 : extruders.back());
        volume_types.resize(std::max<size_t>(volume_types.size(), size_t(merged_extruders.new_extruder_count)), volume_types.empty() ? 0 : volume_types.back());
        for (int eidx = 0; eidx < merged_extruders.new_extruder_count; ++eidx) {
            int idx = 0;
            if (m_print_config.has("printer_extruder_id") && m_print_config.has("printer_extruder_variant"))
                idx = m_print_config.get_index_for_extruder(eidx + 1, "printer_extruder_id", ExtruderType(extruders[eidx]),
                                                             NozzleVolumeType(volume_types[eidx]), "printer_extruder_variant");
            if (idx >= 0 && idx < int(nozzle_flush_dataset_full.size()))
                nozzle_flush_dataset[eidx] = nozzle_flush_dataset_full[idx];
        }
    }
    for (size_t nozzle_id = 0; nozzle_id < size_t(merged_extruders.new_extruder_count); ++nozzle_id) {
        std::vector<double> flush_vol_mtx = get_flush_volumes_matrix(flush_vol_matrix, nozzle_id, merged_extruders.new_extruder_count);
        for (size_t from_idx = 0; from_idx < project_filament_count; from_idx++) {
            unsigned char from_rgb[4] = {};
            parse_color4(project_colors[from_idx], from_rgb);
            const bool is_from_support = filament_is_support->get_at(from_idx);
            for (size_t to_idx = 0; to_idx < project_filament_count; to_idx++) {
                const bool is_to_support = filament_is_support->get_at(to_idx);
                if (from_idx == to_idx || is_mixed_slot(from_idx) || is_mixed_slot(to_idx)) {
                    flush_vol_mtx[project_filament_count * from_idx + to_idx] = 0.f;
                    continue;
                }
                int flushing_volume = 0;
                if (is_to_support) {
                    flushing_volume = g_flush_volume_to_support;
                } else {
                    unsigned char to_rgb[4] = {};
                    parse_color4(project_colors[to_idx], to_rgb);
                    FlushVolCalculator calculator(min_flush_volumes[from_idx], g_max_flush_volume, nozzle_flush_dataset[nozzle_id]);
#ifdef ENGINE_ORCA
                    flushing_volume = calculator.calc_flush_vol(from_rgb[3], from_rgb[0], from_rgb[1], from_rgb[2], to_rgb[3], to_rgb[0], to_rgb[1], to_rgb[2]);
#else
                    flushing_volume = calculator.calc_flush_vol(get_flush_filament_id(int(from_idx)), get_flush_filament_id(int(to_idx)),
                                                                from_rgb[3], from_rgb[0], from_rgb[1], from_rgb[2], to_rgb[3], to_rgb[0], to_rgb[1], to_rgb[2]);
#endif
                    if (is_from_support)
                        flushing_volume = std::max(g_min_flush_volume_from_support, flushing_volume);
                }
                flush_vol_mtx[project_filament_count * from_idx + to_idx] = flushing_volume;
            }
        }
        set_flush_volumes_matrix(flush_vol_matrix, flush_vol_mtx, nozzle_id, merged_extruders.new_extruder_count);
    }
#endif // ENGINE_SNAPMAKER
    return {};
}

#ifndef ENGINE_ORCA
/// Sidebar::auto_calc_flushing_volumes_internal (BambuStudio Plater.cpp
/// 10267-10383 at 7aff212) on the run's settings: the flush volumes from and
/// to one filament on one nozzle, from the filaments' colours and ids. A
/// mixed filament is never flushed, so its row and column stay. As there, a
/// flush from the filament into a support filament is left as it was.
static void auto_calc_flushing_volumes_internal(DynamicPrintConfig& config, int modify_id, int extruder_id) {
    const auto* is_mixed = config.option<ConfigOptionBools>("filament_is_mixed");
    const auto mixed = [is_mixed](int idx) {
        return is_mixed != nullptr && idx >= 0 && size_t(idx) < is_mixed->values.size() && is_mixed->values[idx];
    };
    if (mixed(modify_id))
        return;
    const auto* colour_opt = config.option<ConfigOptionStrings>("filament_colour");
    auto* matrix_opt       = config.option<ConfigOptionFloats>("flush_volumes_matrix");
    const auto* nozzles    = config.option<ConfigOptionFloats>("nozzle_diameter");
    if (colour_opt == nullptr || matrix_opt == nullptr || nozzles == nullptr)
        return;
    const size_t extruder_nums = nozzles->values.size();
    const auto* dataset_opt = config.option<ConfigOptionIntsNullable>("nozzle_flush_dataset");
    const int nozzle_flush_dataset =
        dataset_opt && extruder_id >= 0 && extruder_id < int(dataset_opt->values.size()) ? dataset_opt->values[extruder_id] : 0;
    const std::vector<double> init_matrix = get_flush_volumes_matrix(matrix_opt->values, extruder_id, extruder_nums);
    const std::vector<std::string>& colours = colour_opt->values;
    const std::vector<int> min_flush_volumes = get_min_flush_volumes(config, size_t(extruder_id), colours.size());
    std::vector<std::string> filament_ids;
    if (const auto* ids = config.option<ConfigOptionStrings>("filament_ids"))
        filament_ids = ids->values;
    const auto get_filament_id = [&filament_ids](int idx) {
        return idx >= 0 && idx < int(filament_ids.size()) ? filament_ids[idx] : std::string();
    };
    // is_support_filament (GUI_App.cpp 9498-9523): the filament preset's own
    // flag. Its PLA and PETG rule asks the plater's objects, which are none
    // while the app loads the file that adds these filaments.
    const auto* support_opt = config.option<ConfigOptionBools>("filament_is_support");
    const auto is_support = [support_opt](int idx) {
        return support_opt != nullptr && idx >= 0 && size_t(idx) < support_opt->values.size() && support_opt->values[idx];
    };
    std::vector<double> matrix = init_matrix;
    const unsigned int number_of_extruders = (unsigned int)(std::sqrt(init_matrix.size()) + 0.001);
    const int n = int(colours.size());
    if (modify_id < 0 || modify_id >= n)
        return;
    const auto volume = [&](int from, int to, int min_flush) {
        unsigned char a[4] = {}, b[4] = {};
        parse_color4(colours[from], a);
        parse_color4(colours[to], b);
        FlushVolCalculator calculator(min_flush, g_max_flush_volume, nozzle_flush_dataset);
        return calculator.calc_flush_vol(get_filament_id(from), get_filament_id(to), a[3], a[0], a[1], a[2], b[3], b[0], b[1], b[2]);
    };
    for (int i = 0; i < n; ++i) {
        if (mixed(i))
            continue;
        // from to modify
        if (i != modify_id) {
            const int min_flush_from = i < int(min_flush_volumes.size()) ? min_flush_volumes[i] : 0;
            int flushing_volume = 0;
            if (is_support(modify_id))
                flushing_volume = g_flush_volume_to_support;
            else {
                flushing_volume = std::max(0, volume(i, modify_id, min_flush_from));
                if (is_support(i))
                    flushing_volume = std::max(flushing_volume, g_min_flush_volume_from_support);
            }
            const size_t at = size_t(number_of_extruders) * i + modify_id;
            if (at < matrix.size())
                matrix[at] = flushing_volume;
        }
        // modify to to
        if (i != modify_id && !is_support(i)) {
            const int min_flush_mod = modify_id < int(min_flush_volumes.size()) ? min_flush_volumes[modify_id] : 0;
            int flushing_volume = std::max(0, volume(modify_id, i, min_flush_mod));
            if (is_support(modify_id))
                flushing_volume = std::max(flushing_volume, g_min_flush_volume_from_support);
            const size_t at = size_t(number_of_extruders) * modify_id + i;
            if (at < matrix.size())
                matrix[at] = flushing_volume;
        }
    }
    set_flush_volumes_matrix(matrix_opt->values, matrix, extruder_id, extruder_nums);
}

void auto_calc_flushing_volumes(DynamicPrintConfig& config, int filament_idx) {
    // Sidebar::auto_calc_flushing_volumes (Plater.cpp 10221-10254): every
    // nozzle of the printer.
    const auto* nozzles = config.option<ConfigOptionFloats>("nozzle_diameter");
    for (int eidx = 0; nozzles != nullptr && eidx < int(nozzles->values.size()); ++eidx)
        auto_calc_flushing_volumes_internal(config, filament_idx, eidx);
}
#endif

static StepResult merge_filament_colours_and_flush_volumes(LoadedSettingsPresets& presets,
        LoadedFilamentSettings& filaments, const MergedExtruders& merged_extruders,
        const ProjectFacts& facts, DynamicPrintConfig& m_print_config, DynamicPrintConfig& m_extra_config,
        SettingsMerge& out, int filament_count, std::vector<NozzleVolumeType>& new_nozzle_volume_type,
        std::vector<NozzleVolumeType>& current_nozzle_volume_type, bool& filament_color_changed) {
    // The flush volumes, when the colours, the nozzles or the matrix change
    // (B 3759-3941; O 3266-3420).
    ConfigOptionStrings* selected_colors_option = m_extra_config.option<ConfigOptionStrings>("filament_colour");
    // The project's colours are the loaded settings' own only: the engine
    // default this command line seeds first is not one the official
    // m_print_config holds here (see SettingsMerge::project_has_filament_colour).
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // OrcaSlicer from 2.5 (OrcaSlicer.cpp 3874-3886 at f92a7c0): filament
    // presets carry no colour, so loading filaments can leave the list
    // shorter than the filament count, or leave no list at all, and the tool
    // ordering sizes its tables from it (2.4 went on with one colour for
    // several filaments and crashed in automatic grouping). The list is
    // grown with white, and the flush matrix is then built again. A list
    // that holds only this command line's seed counts as no list: the
    // official one starts empty, so every entry is white.
    const bool colours_loaded = out.project_has_filament_colour;
    ConfigOptionStrings* project_colors_option =
        colours_loaded ? m_print_config.option<ConfigOptionStrings>("filament_colour") : nullptr;
    if ((!project_colors_option || project_colors_option->values.empty()) && selected_colors_option) {
        project_colors_option = m_print_config.option<ConfigOptionStrings>("filament_colour", true);
        project_colors_option->values.assign(filament_count, "#FFFFFF");
    }
    // Our own limit, not the official's: the count is the one the settings
    // state now (filament_settings_id). A settings file that carries a
    // filament list of its own has replaced the project's, and a colour list
    // longer than that list would give the slice more filaments than the
    // settings name (the official pads to the project's count there).
    const auto* stated_filaments = m_print_config.option<ConfigOptionStrings>("filament_settings_id");
    const size_t colour_count = stated_filaments != nullptr && !stated_filaments->values.empty()
                                    ? std::min<size_t>(stated_filaments->values.size(), size_t(std::max(filament_count, 0)))
                                    : size_t(std::max(filament_count, 0));
    const bool filament_colors_grown =
        colour_count > 0 && (!project_colors_option || project_colors_option->values.size() < colour_count);
    if (filament_colors_grown) {
        const bool seed_only = project_colors_option == nullptr;
        project_colors_option = m_print_config.option<ConfigOptionStrings>("filament_colour", true);
        if (seed_only)
            project_colors_option->values.clear();
        project_colors_option->values.resize(colour_count, "#FFFFFF");
    }
#else
    // Deliberate difference: with more than one filament and no colours from
    // anywhere (neither loaded nor given with --filament-colour), the
    // official CLI goes on with one colour for several filaments and crashes
    // in automatic grouping (SIGSEGV, OrcaSlicer 2.4.0-alpha and BambuStudio
    // CLIs, H2D with two settings-file filaments); here the seeded colour is
    // kept, and the check below refuses the run (CLI_CONFIG_FILE_ERROR) as
    // before.
    const bool colours_loaded =
        out.project_has_filament_colour || (filament_count > 1 && selected_colors_option == nullptr);
    ConfigOptionStrings* project_colors_option =
        colours_loaded ? m_print_config.option<ConfigOptionStrings>("filament_colour") : nullptr;
    if ((!project_colors_option || project_colors_option->values.empty()) && selected_colors_option) {
        project_colors_option = m_print_config.option<ConfigOptionStrings>("filament_colour", true);
        // Created empty, then sized (B 3765-3767; O 3272-3274).
        project_colors_option->values.assign(filament_count, "#FFFFFF");
    }
    const bool filament_colors_grown = false;
#endif

#ifdef ENGINE_SNAPMAKER
    // Switching to a Snapmaker U1 keeps the project's own flush matrix and
    // vector verbatim: the desktop saves them before the switch and puts them
    // back afterwards rather than recomputing for the new extruder count
    // (references/SnapmakerOrca/src/slic3r/GUI/Tab.cpp:6184-6189, 6200-6205 at
    // bac6fd5). Saved here, restored before this function returns.
    // The desktop only puts the old matrix back for the filaments it keeps, so
    // this holds when the project's filament count is the one the old matrix
    // describes; the fork's own CLI recomputes an N*N matrix from the project
    // (Snapmaker_Orca.cpp:2839-2845 at bac6fd5), which is what happens when the
    // count changed.
    const bool switched_to_u1 = presets.new_printer_name.find("Snapmaker U1") != std::string::npos;
    std::vector<double> kept_flush_matrix, kept_flush_vector;
    if (const auto* matrix = m_print_config.option<ConfigOptionFloats>("flush_volumes_matrix"))
        kept_flush_matrix = matrix->values;
    if (const auto* vector = m_print_config.option<ConfigOptionFloats>("flush_volumes_vector"))
        kept_flush_vector = vector->values;
    // The recompute below sets flush_multiplier to 1, as Snapmaker's CLI does
    // when it recomputes the matrix (Snapmaker_Orca.cpp:2846 at bac6fd5). Where
    // the desktop keeps the old matrix instead, it leaves the multiplier as the
    // project has it, so a kept matrix keeps its multiplier too.
    const auto* project_multiplier = m_print_config.option<ConfigOptionFloat>("flush_multiplier");
    const bool   has_flush_multiplier  = project_multiplier != nullptr;
    const double kept_flush_multiplier = has_flush_multiplier ? project_multiplier->value : 1.;
    const size_t project_filaments_now = project_colors_option ? project_colors_option->values.size() : 0;
    // ...and only when this merge did not change the colours: a --load-filaments
    // run that did keeps nothing, and the fork recomputes N*N from the project
    // (Snapmaker_Orca.cpp:2839-2845 at bac6fd5).
    // filament_color_changed is only known once the colours below are compared,
    // so the colour part of the test is made where the matrix is put back.
    const bool keep_switched_flush =
        switched_to_u1 && project_filaments_now > 0 &&
        kept_flush_matrix.size() == project_filaments_now * project_filaments_now;
#endif
    if (project_colors_option &&
        (filament_colors_grown || selected_colors_option || !m_print_config.option<ConfigOptionFloats>("flush_volumes_matrix") ||
         facts.current_extruder_count != merged_extruders.new_extruder_count || new_nozzle_volume_type != current_nozzle_volume_type)) {
        std::vector<std::string> selected_colors;
        if (selected_colors_option) {
            selected_colors = selected_colors_option->values;
            m_extra_config.erase("filament_colour");
            if (filaments.disable_wipe_tower_after_mapping) {
                std::set<std::string> color_set;
                for (const std::string& c : selected_colors)
                    if (!c.empty())
                        color_set.emplace(c);
                if (color_set.size() > 1)
                    filaments.disable_wipe_tower_after_mapping = false;
            }
        }
        std::vector<std::string>& project_colors = project_colors_option->values;
        const size_t project_filament_count = project_colors.size();
        if (project_filament_count > 0) {
            for (size_t index = 0; index < project_filament_count; index++) {
                if (selected_colors.size() > index && !selected_colors[index].empty()) {
                    unsigned char ori[4] = {}, neu[4] = {};
                    parse_color4(project_colors[index], ori);
                    parse_color4(selected_colors[index], neu);
                    if (ori[0] != neu[0] || ori[1] != neu[1] || ori[2] != neu[2] || ori[3] != neu[3])
                        filament_color_changed = true;
                    project_colors[index] = selected_colors[index];
                }
            }
            if (auto step = calculate_filament_flush_matrix(merged_extruders, m_print_config,
                    m_extra_config, project_colors, project_filament_count); step.code)
                return step;
        }
    }

#ifdef ENGINE_SNAPMAKER
    if (keep_switched_flush && !filament_color_changed) {
        if (!kept_flush_matrix.empty())
            if (auto* matrix = m_print_config.option<ConfigOptionFloats>("flush_volumes_matrix"))
                matrix->values = kept_flush_matrix;
        if (!kept_flush_vector.empty())
            if (auto* vector = m_print_config.option<ConfigOptionFloats>("flush_volumes_vector"))
                vector->values = kept_flush_vector;
        if (has_flush_multiplier)
            if (auto* multiplier = m_print_config.option<ConfigOptionFloat>("flush_multiplier"))
                multiplier->value = kept_flush_multiplier;
    }
#endif
    return {};
}

static void report_merged_settings(const LoadedSettingsPresets& presets,
        const LoadedFilamentSettings& filaments, const MergedExtruders& merged_extruders,
        const PrinterCompatibility& compatibility, SettingsMerge& out, int filament_count,
        bool filament_color_changed) {
    out.machine_switch                   = compatibility.machine_switch;
    out.machine_upwards                  = compatibility.machine_upwards;
    out.printer_changed                  = compatibility.printer_changed;
    out.maker_settings_kept              = compatibility.maker_settings_kept;
    out.maker_settings_not_kept          = compatibility.maker_settings_not_kept;
    out.maker_values_not_kept            = compatibility.maker_values_not_kept;
    std::sort(out.maker_settings_kept.begin(), out.maker_settings_kept.end());
    std::sort(out.maker_settings_not_kept.begin(), out.maker_settings_not_kept.end());
    out.disable_wipe_tower_after_mapping = filaments.disable_wipe_tower_after_mapping;
    out.filament_color_changed           = filament_color_changed;
    out.filament_count                   = filament_count;
    out.new_extruder_count               = merged_extruders.new_extruder_count;
    out.new_printer_variant_count        = merged_extruders.new_printer_variant_count;
    out.new_is_multi_extruder            = merged_extruders.new_is_multi_extruder;
    out.new_printer_name                 = presets.new_printer_name;
    out.new_printer_system_name          = presets.new_printer_system_name;
    out.new_process_name                 = presets.new_process_name;
    out.printer_model                    = presets.printer_model;
    out.printer_model_id                 = presets.printer_model_id;
    out.new_printer_extruder_variants    = merged_extruders.new_printer_extruder_variants;
    out.load_process_config              = presets.load_process_config;
    emit({{"event", "config_normalized"}, {"tag", "SettingsFilesMerged"},
          {"printer", presets.new_printer_name}, {"process", presets.new_process_name}, {"filaments", filaments.load_filaments_name},
          {"machine_switch", compatibility.machine_switch},
          {"message", "Merged the settings files into the project's settings" +
                          std::string(compatibility.machine_switch ? " (printer changed to " + presets.new_printer_name + ")" : "")}});
}

StepResult merge_loaded_settings(const CliOptions& o, const ProjectFacts& facts_in, const std::string& profiles_dir,
                                 DynamicPrintConfig& m_print_config, DynamicPrintConfig& m_extra_config,
                                 const std::vector<Preset*>& project_presets, SettingsMerge& out) {
    ProjectFacts facts = facts_in;
    const auto& cfg = o.cli;
    const std::vector<std::string>& load_configs       = cfg.option<ConfigOptionStrings>("load_settings")->values;
    const std::vector<std::string>& uptodate_configs   = cfg.option<ConfigOptionStrings>("uptodate_settings")->values;
    const std::vector<std::string>& uptodate_filaments = cfg.option<ConfigOptionStrings>("uptodate_filaments")->values;
    std::vector<std::string> load_filaments            = cfg.option<ConfigOptionStrings>("load_filaments")->values;
    const bool up_config_to_date        = o.given_flag("uptodate") && cfg.opt_bool("uptodate");
    bool use_first_fila_as_default      = o.given_flag("load_defaultfila") && cfg.opt_bool("load_defaultfila");
    const bool skip_modified_gcodes     = o.given_flag("skip_modified_gcodes") && cfg.opt_bool("skip_modified_gcodes");
#ifndef ENGINE_ORCA
    const bool estimate_mode            = o.given_flag("estimate_mode") && cfg.opt_bool("estimate_mode");
#else
    const bool estimate_mode            = false;
#endif
    const bool is_bbl_3mf = facts.is_bbl_3mf;
    std::string why;
    // The project's layer height, for --switch-process when the old system
    // process states none (BambuStudio.cpp 2319-2321 at 7aff212).
    double project_layer_height = 0.;
    if (const auto* layer_height_opt = m_print_config.option<ConfigOptionFloat>("layer_height"))
        project_layer_height = layer_height_opt->value;
    (void)project_layer_height;

    LoadedSettingsPresets presets;
    presets.profiles_dir = profiles_dir;
    PrinterCompatibility compatibility{facts.upward_compatible_printers, facts.current_print_compatible_printers};
    int filament_count = facts.filament_count;

    if (auto step = read_machine_and_process_files(presets, profiles_dir,
            load_configs, is_bbl_3mf, why); step.code)
        return step;

    if (auto step = load_estimate_filaments(presets, facts, load_filaments,
            estimate_mode, use_first_fila_as_default); step.code)
        return step;

    // --load-filaments (B 2446-2571; O 2024-2111).
    LoadedFilamentSettings filaments{int(load_filaments.size())};
    filaments.profiles_dir = profiles_dir;
    if (auto step = read_filament_settings_files(presets, filaments, o, facts,
            profiles_dir, m_print_config, m_extra_config, load_filaments,
            use_first_fila_as_default, why); step.code)
        return step;

    if (auto step = extend_filaments_for_obj_colours(filaments, m_extra_config, out); step.code)
        return step;
    if (filament_count == 0)
        filament_count = filaments.load_filament_count;

    if (is_bbl_3mf && filaments.load_filament_count > 0 && filaments.load_filaments_set.size() == 1 && !estimate_mode)
        filaments.disable_wipe_tower_after_mapping = true;   // B 2630-2634; O 2252-2256
    // A different colour is a different filament. The official turns the
    // tower back on only for colours given as --filament-colour (B 4163-4182
    // at 56a57d0), which its own caller sends with every slot. This command
    // line's callers name one preset per slot and leave the colours to the
    // project, so five colours of one preset read as one filament and a
    // single-nozzle printer changed colour hundreds of times with no tower.
    // With no colours given, the project's own count.
    if (filaments.disable_wipe_tower_after_mapping && !m_extra_config.has("filament_colour"))
        if (const auto* colours = m_print_config.option<ConfigOptionStrings>("filament_colour")) {
            std::set<std::string> distinct;
            for (std::string colour : colours->values) {
                std::transform(colour.begin(), colour.end(), colour.begin(), [](unsigned char c) { return std::toupper(c); });
                if (!colour.empty())
                    distinct.insert(colour);
            }
            if (distinct.size() > 1)
                filaments.disable_wipe_tower_after_mapping = false;
        }

    // --uptodate (B 2636-2870; O 2258-2420).

    if (auto step = update_project_presets(presets, filaments, compatibility, facts,
            profiles_dir, uptodate_configs, uptodate_filaments, up_config_to_date,
            is_bbl_3mf, why, filament_count); step.code)
        return step;
    if (auto step = read_preset_compatibility(compatibility, facts, profiles_dir, why); step.code)
        return step;

    // The process must suit the printer (B 2916-3010; O 2488-2584).

    if (auto step = check_process_compatibility(presets, compatibility, facts, m_print_config); step.code)
        return step;
    bool is_multi_nozzle_diameter_mode = false;
    if (auto step = check_mixed_nozzle_diameters(filaments, presets, facts, m_print_config,
            m_extra_config, filament_count, is_multi_nozzle_diameter_mode); step.code)
        return step;
#ifndef ENGINE_ORCA
    // A system process read in multi-diameter mode holds the multi-diameter
    // first-layer line widths, as the app's system process presets do there
    // (B 3576-3586 at 7aff212).
    const bool multi_nozzle_process_values = uses_multi_nozzle_initial_layer_line_width(
        !presets.new_printer_name.empty() ? presets.load_machine_config : m_print_config, is_multi_nozzle_diameter_mode);
    auto apply_multi_nozzle_process_values = [multi_nozzle_process_values](DynamicPrintConfig& system_process) {
        if (multi_nozzle_process_values)
            for (const char* opt_key : multi_nozzle_initial_layer_line_width_keys)
                system_process.option<ConfigOptionFloat>(opt_key, true)->value = multi_nozzle_initial_layer_line_width;
    };
    if (!presets.load_process_config.empty() && (presets.new_process_name.empty() || presets.new_process_config_is_system))
        apply_multi_nozzle_process_values(presets.load_process_config);
#endif
    if (auto step = check_estimate_printer_switch(presets, facts, estimate_mode); step.code)
        return step;
#ifndef ENGINE_ORCA
    // --switch-process (BambuStudio.cpp 3618-3710 at 7aff212): a project moved
    // to another printer takes that printer's system process of the same
    // layer height, and keeps the settings its maker changed. Anything that
    // fails keeps the project's process and the default printer switch.
    std::string matched_process_name;
    std::vector<std::string> orig_print_extruder_variants;
    out.process_switch_enabled = o.given_flag("switch_process") && cfg.opt_bool("switch_process");
    if (out.process_switch_enabled) {
        std::string switch_reason;
        if (!is_bbl_3mf)
            switch_reason = "not_bbl_3mf";
        else if (!presets.new_process_name.empty())
            switch_reason = "process_specified";
        else if (!compatibility.machine_switch)
            switch_reason = "no_machine_switch";
        else if (presets.load_process_config.empty())
            switch_reason = "no_system_process";
        out.process_switch_from = facts.current_process_system_name;
        if (switch_reason.empty()) {
            // The old system process's layer height; the project's may be the maker's.
            double target_layer_height = project_layer_height;
            if (const auto* layer_height_opt = presets.load_process_config.option<ConfigOptionFloat>("layer_height"))
                target_layer_height = layer_height_opt->value;
            const std::string process_full_dir = resources_dir() + "/profiles/BBL/process_full/";
            const ProcessMatchResult match_result = match_process_by_layer_height(process_full_dir, presets.new_printer_system_name,
                target_layer_height, facts.current_process_system_name, presets.new_default_process_name);
            switch_reason = match_result.reason;
            if (!match_result.name.empty()) {
                const std::string file_path = process_full_dir + match_result.name + ".json";
                DynamicPrintConfig config;
                std::string config_type, config_name, filament_id, config_from, load_why;
                const int ret = load_settings_file(profiles_dir, file_path, config, config_type, config_name, filament_id,
                                                   config_from, load_why);
                if (ret || config_type != "process" || config_from != "system") {
                    switch_reason = "load_failed";
                } else {
                    load_default_gcodes_to_config(config, Preset::TYPE_PRINT);
                    apply_multi_nozzle_process_values(config);
                    std::vector<std::string> print_extruder_variants;
                    if (const auto* variant_opt = m_print_config.option<ConfigOptionStrings>("print_extruder_variant"))
                        print_extruder_variants = variant_opt->values;
                    if (print_extruder_variants.empty())
                        print_extruder_variants.push_back("Direct Drive Standard");
                    const std::string process_different_settings =
                        facts.current_different_settings.empty() ? std::string() : facts.current_different_settings[0];
                    const std::set<std::string> keep_keys =
                        compute_process_switch_keep_keys(process_different_settings, skip_modified_gcodes, gcodes_key_set);
                    std::vector<std::string> kept_keys;
                    std::vector<int> variant_index;
                    if (merge_process_to_new_preset(m_print_config, &presets.load_process_config, config, keep_keys, kept_keys,
                                                    variant_index)) {
                        switch_reason = "merge_failed";
                    } else {
                        compatibility.process_switched = true;
                        matched_process_name = config_name;
                        presets.load_process_config = std::move(config);
                        orig_print_extruder_variants = std::move(print_extruder_variants);
                        out.process_variant_index = std::move(variant_index);
                        out.process_switch_to = matched_process_name;
                        out.process_switch_kept_keys = std::move(kept_keys);
                    }
                }
            }
        }
        out.process_switched = compatibility.process_switched;
        out.process_switch_reason = switch_reason;
        emit({{"event", "config_normalized"}, {"tag", out.process_switched ? "ProcessSwitched" : "ProcessNotSwitched"},
              {"from", out.process_switch_from}, {"to", out.process_switch_to}, {"reason", switch_reason},
              {"message", out.process_switched
                              ? "--switch-process: the process is now " + matched_process_name + ", the new printer's of the same layer height"
                              : "--switch-process: the project keeps its process (" + switch_reason + ")"}});
    }
#endif
    if (auto step = apply_project_printer_switch(presets, compatibility, facts,
            m_print_config, project_presets, out, is_bbl_3mf); step.code)
        return step;

    // The two lists carry one entry per preset in the project's order — process,
    // filament 1 .. filament N, printer (B 3208-3210). The desktop collects them
    // the same way and writes the key only when some entry is non-empty
    // (PresetBundle.cpp 3490-3523, add_if_some_non_empty).
    //
    // filament_count is the count the merge works from: the project 3MF's own
    // filaments, or the files --load-filaments brings (B 2627-2628). It stays 0
    // when the roster comes from the named presets (--filament-preset) and no
    // settings file names the filaments, which is this command line's whole
    // preset path: the lists were then sized (0 + 2) and carried two empty
    // entries. The official CLI reads them as N + 2 entries, sizes the filament
    // system names to size - 2 (B 2001-2040) and then reads
    // converted_filaments_system_name[f_index] for every filament (B 2043-2046):
    // a two-entry list is an out-of-bounds read, SIGSEGV (rc 139) on every
    // --slice N of the exported project. Size them from the roster the settings
    // already carry instead, exactly as the file-fed path already did.
    // The metadata lists hold one entry per filament the run ends with: the
    // retained roster, or the loaded files when there are more of them.
    const int inherits_count = std::max(retained_filament_count(facts, m_print_config, m_extra_config), filament_count);

    std::vector<std::string>& different_settings = m_print_config.option<ConfigOptionStrings>("different_settings_to_system", true)->values;
    std::vector<std::string>& inherits_group     = m_print_config.option<ConfigOptionStrings>("inherits_group", true)->values;
    inherits_group.resize(inherits_count + 2, std::string());
    different_settings.resize(inherits_count + 2, std::string());
    if (!is_bbl_3mf && !presets.different_process_setting.empty())
        different_settings[0] = presets.different_process_setting;

    std::vector<int> new_variant_index;
    bool variant_count_changed = false;
    if (auto step = merge_machine_preset_values(presets, facts, m_print_config,
            up_config_to_date, skip_modified_gcodes, inherits_count,
            different_settings, inherits_group, new_variant_index,
            variant_count_changed); step.code)
        return step;

    MergedExtruders merged_extruders;
    read_merged_extruder_count(merged_extruders, m_print_config);
    compatibility.project_settings      = is_bbl_3mf;
    // The new printer's extruder count, from the merged nozzles on every
    // build: the Bambu build fills merged_extruders only further down
    // (read_nozzle_volume_types), and the count read here was its default.
    const auto* merged_nozzles = m_print_config.option<ConfigOptionFloats>("nozzle_diameter");
    const int merged_extruder_count = merged_nozzles ? int(merged_nozzles->values.size())
                                                     : merged_extruders.new_extruder_count;
    compatibility.tower_follows_printer = compatibility.printer_changed &&
                                          facts.current_extruder_count != merged_extruder_count;
    out.project_extruder_count = is_bbl_3mf ? facts.current_extruder_count : 0;

    const DynamicPrintConfig maker_off_the_list = is_bbl_3mf
        ? maker_settings_off_the_list(facts.current_different_settings, different_settings[0], m_print_config)
        : DynamicPrintConfig();
    const auto maker_variant_index = variant_index_lists(m_print_config);

    // The process into the print settings (B 3340-3406; O 2881-2945).
    int current_print_variant_count = facts.current_print_variant_count;
    std::vector<std::string>& print_compatible_printers = m_print_config.option<ConfigOptionStrings>("print_compatible_printers", true)->values;
#ifndef ENGINE_ORCA
    if (compatibility.process_switched) {
        // The matched process is merged already; only the preset bookkeeping
        // is left (BambuStudio.cpp 3963-3998 at 7aff212).
        const std::vector<std::string>& kept_keys = out.process_switch_kept_keys;
        current_print_variant_count = int(m_print_config.option<ConfigOptionStrings>("print_extruder_variant", true)->values.size());
        print_compatible_printers = presets.load_process_config.option<ConfigOptionStrings>("compatible_printers", true)->values;
        if (kept_keys.empty()) {
            different_settings[0] = "";
            inherits_group[0] = "";
            m_print_config.set("print_settings_id", matched_process_name, true);
        } else {
            const std::string preset_name =
                ((facts.current_process_name == facts.current_process_system_name) ? matched_process_name : facts.current_process_name) + "(auto)";
            different_settings[0] = Slic3r::escape_strings_cstyle(kept_keys);
            inherits_group[0] = matched_process_name;
            m_print_config.set("print_settings_id", preset_name, true);
            // A project-embedded preset, so the app can load the process.
            auto switched_preset = std::make_shared<Preset>(Preset::TYPE_PRINT, preset_name);
            switched_preset->config.apply_only(m_print_config, Preset::print_options());
            switched_preset->config.option<ConfigOptionStrings>("compatible_printers", true)->values = print_compatible_printers;
            switched_preset->config.option<ConfigOptionString>("inherits", true)->value = matched_process_name;
            switched_preset->config.set("print_settings_id", preset_name, true);
            switched_preset->is_project_embedded = true;
            out.new_preset = switched_preset;
        }
    } else
#endif
    if (auto step = merge_process_preset_values(presets, compatibility,
            m_print_config, up_config_to_date, skip_modified_gcodes,
            different_settings, inherits_group, new_variant_index,
            variant_count_changed, current_print_variant_count,
            print_compatible_printers); step.code)
        return step;

    // Nozzle volume types of the new setup (B 3408-3458; O 2947-2972).
    std::vector<NozzleVolumeType> new_nozzle_volume_type;
    read_nozzle_volume_types(merged_extruders, compatibility, facts, m_print_config, m_extra_config,
            new_nozzle_volume_type);
    std::vector<std::string> new_extruder_variants(merged_extruders.new_extruder_count, "");
    read_extruder_variant_names(merged_extruders, m_print_config, new_nozzle_volume_type, new_extruder_variants);
    std::vector<NozzleVolumeType> current_nozzle_volume_type;
    record_current_nozzle_variants(facts, m_print_config, out, current_nozzle_volume_type);
#ifndef ENGINE_ORCA
    // After --switch-process the object settings map from the project's own
    // variants (BambuStudio.cpp 4116-4122 at 7aff212).
    if (compatibility.process_switched)
        out.current_print_extruder_variants = orig_print_extruder_variants;
#endif

    if (auto step = switch_process_extruder_variants(presets, merged_extruders,
            compatibility, facts, profiles_dir, m_print_config, why,
            different_settings, current_print_variant_count,
            print_compatible_printers, new_extruder_variants); step.code)
        return step;

#ifndef ENGINE_ORCA
    // --old-to-new-filament-map: the loaded presets are the new list, kept for
    // the remap, and the filament merge is skipped (BambuStudio.cpp 3064-3077,
    // 4190 at 7aff212).
    const auto* old_to_new_map_opt = cfg.option<ConfigOptionInts>("old_to_new_filament_map");
    const bool cli_filament_remap = o.given_flag("old_to_new_filament_map") && old_to_new_map_opt &&
                                    !old_to_new_map_opt->values.empty();
    if (cli_filament_remap && filaments.load_filament_count > 0) {
        out.remap_new_filament_presets = filaments.load_filaments_config;
        out.remap_new_filament_names   = filaments.load_filaments_name;
        out.remap_new_filament_ids     = filaments.load_filaments_id;
    }
#else
    const bool cli_filament_remap = false;
#endif
    if (!cli_filament_remap)
    if (auto step = merge_filament_preset_values(filaments, m_print_config,
            up_config_to_date, skip_modified_gcodes, filament_count,
            different_settings, inherits_group); step.code)
        return step;

    bool filament_color_changed = false;
    if (auto step = merge_filament_colours_and_flush_volumes(presets, filaments,
            merged_extruders, facts, m_print_config, m_extra_config, out,
            filament_count, new_nozzle_volume_type, current_nozzle_volume_type,
            filament_color_changed); step.code)
        return step;
    // One whose value the merge changed did not stay, and is reported with the others.
    for (const std::string& key : maker_off_the_list.keys()) {
        const ConfigOption* maker = maker_off_the_list.option(key);
        const ConfigOption* now   = m_print_config.option(key);
        if (now == nullptr || same_setting_value(key, *maker, *now, maker_variant_index, m_print_config))
            continue;
        compatibility.maker_settings_not_kept.push_back(key);
        compatibility.maker_values_not_kept[key] = maker->serialize();
    }
    report_merged_settings(presets, filaments, merged_extruders, compatibility, out, filament_count,
            filament_color_changed);
    return StepResult();
}

bool disable_tower_after_mapping(const CliOptions& o, const SettingsMerge& merge, DynamicPrintConfig& print_config,
                                 const DynamicPrintConfig& extra_config) {
    if (!merge.disable_wipe_tower_after_mapping)
        return false;
    // The settings as the official reads them here: the flags laid over.
    DynamicPrintConfig view = print_config;
    view.apply(extra_config, true);
    const auto* wrapping_opt = view.option<ConfigOptionBool>("enable_wrapping_detection");
    const bool enable_wrapping_detect = wrapping_opt && wrapping_opt->value;
    const auto* wrapping_area = view.option<ConfigOptionPoints>("wrapping_exclude_area");
    if (enable_wrapping_detect && wrapping_area && !wrapping_area->values.empty())
        return false;
    const bool enable_timelapse = o.given_flag("enable_timelapse") && o.cli.opt_bool("enable_timelapse");
    const ConfigOption* timelapse_type_opt = view.option("timelapse_type");
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    // OrcaSlicer from 2.5: a mixed filament changes between its components
    // every layer, so it needs the tower also when every loaded preset is the
    // same (OrcaSlicer.cpp 4328-4336 at f92a7c0; the official reads the
    // project's settings there, before the flags are laid over).
    if (const auto* is_mixed_opt = print_config.option<ConfigOptionBools>("filament_is_mixed");
        is_mixed_opt && has_any_mixed_filament(is_mixed_opt->values))
        return false;
#endif
    if (enable_timelapse && timelapse_type_opt && timelapse_type_opt->getInt() == TimelapseType::tlSmooth)
        return false;
    print_config.option<ConfigOptionBool>("enable_prime_tower", true)->value = false;
    // The process's list of settings that differ from its system preset
    // gains enable_prime_tower (different_settings_to_system[0]).
    std::vector<std::string>& different_settings =
        print_config.option<ConfigOptionStrings>("different_settings_to_system", true)->values;
    if (different_settings.empty())
        different_settings.resize(1);
    const std::string diff_settings = different_settings[0];
    if (diff_settings.empty())
        different_settings[0] = "enable_prime_tower";
    else {
        std::vector<std::string> different_keys;
        Slic3r::unescape_strings_cstyle(diff_settings, different_keys);
        if (std::find(different_keys.begin(), different_keys.end(), "enable_prime_tower") == different_keys.end())
            different_settings[0] = diff_settings + ";enable_prime_tower";
    }
    return true;
}

void update_object_configs_after_switch(const ProjectFacts& facts, const SettingsMerge& merge,
                                        const DynamicPrintConfig& print_config, Model& model) {
    if (!merge.machine_switch)
        return;
    const int current_print_variant_count = int(merge.current_print_extruder_variants.size());
    // After --switch-process the object settings follow the process's own
    // variant mapping, needed only when it is not the identity
    // (BambuStudio.cpp 4633-4643 at 7aff212).
    bool object_variants_changed = false;
    if (merge.process_switched) {
        object_variants_changed = merge.process_variant_index.size() != merge.current_print_extruder_variants.size();
        for (size_t i = 0; !object_variants_changed && i < merge.process_variant_index.size(); ++i)
            object_variants_changed = merge.process_variant_index[i] != int(i);
    } else
        object_variants_changed = facts.current_extruder_count != merge.new_extruder_count ||
                                  current_print_variant_count != merge.new_printer_variant_count;
    if (!object_variants_changed)
        return;
    auto update = [&](DynamicPrintConfig& c) {
#ifdef ENGINE_SNAPMAKER
        // update_values_from_multi_to_multi_2 is OrcaSlicer 2.4 only and this
        // engine has no variant tables to remap.
        (void) c;
#else
#ifdef ENGINE_BAMBU
        c.update_values_from_multi_to_multi_2(merge.current_print_extruder_variants, merge.new_printer_extruder_variants,
                                              print_config, print_options_with_variant, merge.process_variant_index);
#else
        c.update_values_from_multi_to_multi_2(merge.current_print_extruder_variants, merge.new_printer_extruder_variants,
                                              print_config, print_options_with_variant);
#endif
#endif
    };
    for (ModelObject* object : model.objects) {
        DynamicPrintConfig object_config = object->config.get();
        if (!object_config.empty()) {
            update(object_config);
            object->config.assign_config(std::move(object_config));
        }
        for (ModelVolume* v : object->volumes)
            if (v->is_model_part() || v->is_modifier()) {
                DynamicPrintConfig volume_config = v->config.get();
                if (!volume_config.empty()) {
                    update(volume_config);
                    v->config.assign_config(std::move(volume_config));
                }
            }
        for (auto& range : object->layer_config_ranges) {
            DynamicPrintConfig layer_config = range.second.get();
            if (!layer_config.empty()) {
                update(layer_config);
                range.second.assign_config(std::move(layer_config));
            }
        }
    }
}

StepResult apply_filament_remap(const CliOptions& o, const SettingsMerge* merge,
                                DynamicPrintConfig& print_config, Model& model) {
#ifndef ENGINE_ORCA
    const auto* old_to_new_map_opt = o.cli.option<ConfigOptionInts>("old_to_new_filament_map");
    if (!o.given_flag("old_to_new_filament_map") || !old_to_new_map_opt || old_to_new_map_opt->values.empty())
        return {};
    // BambuStudio.cpp 4819-4973 at 7aff212. The colours and the mixed layout
    // are the command line's (m_config there, the setting flags as given
    // here): the settings merge before this consumes filament_colour from
    // the run's working copy (merge_filament_colours_and_flush_volumes).
    const DynamicPrintConfig& extra = o.extra_config;
    auto read_strings = [&](const char* key) {
        const auto* opt = extra.option<ConfigOptionStrings>(key);
        return opt ? opt->values : std::vector<std::string>();
    };
    auto read_bools = [&](const char* key) {
        const auto* opt = extra.option<ConfigOptionBools>(key);
        return opt ? opt->values : std::vector<unsigned char>();
    };
    FilamentRemapInput remap_input;
    remap_input.colors           = read_strings("filament_colour");
    remap_input.mixed_components = read_strings("filament_mixed_components");
    remap_input.mixed_ratios     = read_strings("filament_mixed_sublayer_ratios");
    remap_input.is_mixed         = read_bools("filament_is_mixed");
    remap_input.mixed_gradient   = read_bools("filament_mixed_gradient");
    remap_input.old_to_new_map   = old_to_new_map_opt->values;
    const size_t n_new = remap_input.colors.size();
    if (n_new == 0 || remap_input.is_mixed.size() != n_new)
        return fail(CLI_INVALID_PARAMS, "--old-to-new-filament-map needs the new filament list: --filament-colour and "
                                        "--filament-is-mixed with one value per new filament (" +
                                            std::to_string(remap_input.colors.size()) + " colours, " +
                                            std::to_string(remap_input.is_mixed.size()) + " filament_is_mixed values given)");
    remap_input.types.assign(n_new, std::string());
    if (remap_input.mixed_components.size() < n_new) remap_input.mixed_components.resize(n_new);
    if (remap_input.mixed_ratios.size() < n_new) remap_input.mixed_ratios.resize(n_new);
    if (remap_input.mixed_gradient.size() < n_new) remap_input.mixed_gradient.resize(n_new, 0);
    remap_input.filament_presets.resize(n_new);
    remap_input.filament_preset_names.resize(n_new);
    remap_input.filament_ids.resize(n_new);
    static const std::vector<DynamicPrintConfig> no_presets;
    static const std::vector<std::string> no_names;
    const auto& presets = merge ? merge->remap_new_filament_presets : no_presets;
    const auto& names   = merge ? merge->remap_new_filament_names : no_names;
    const auto& ids     = merge ? merge->remap_new_filament_ids : no_names;
    if (presets.size() < n_new)
        return fail(CLI_INVALID_PARAMS, "--old-to-new-filament-map: --load-filaments gives " + std::to_string(presets.size()) +
                                            " filament presets for " + std::to_string(n_new) +
                                            " new filaments; give one per new filament, and --load-defaultfila to fill empty and mixed slots");
    // Physical slots take their preset's type; mixed ones copy their first
    // component's preset.
    for (size_t i = 0; i < n_new; ++i) {
        if (remap_input.is_mixed[i]) continue;
        remap_input.filament_presets[i]      = presets[i];
        remap_input.filament_preset_names[i] = i < names.size() ? names[i] : std::string();
        remap_input.filament_ids[i]          = i < ids.size() ? ids[i] : std::string();
        const auto* tp = remap_input.filament_presets[i].option<ConfigOptionStrings>("filament_type");
        remap_input.types[i] = (tp && !tp->values.empty()) ? tp->values.front() : std::string("PLA");
    }
    for (size_t i = 0; i < n_new; ++i) {
        if (!remap_input.is_mixed[i]) continue;
        const auto comps = parse_mixed_components(remap_input.mixed_components[i]);
        if (comps.empty() || comps[0] < 1 || comps[0] > n_new || remap_input.is_mixed[comps[0] - 1])
            return fail(CLI_INVALID_PARAMS, "--old-to-new-filament-map: mixed filament " + std::to_string(i + 1) +
                                                " names no physical filament as its first component (filament_mixed_components)");
        const size_t src = comps[0] - 1;
        remap_input.filament_presets[i]      = remap_input.filament_presets[src];
        remap_input.filament_preset_names[i] = remap_input.filament_preset_names[src];
        remap_input.filament_ids[i]          = remap_input.filament_ids[src];
        if (remap_input.types[i].empty()) remap_input.types[i] = remap_input.types[src];
    }
    if (model.objects.empty())
        return fail(CLI_INVALID_PARAMS, "--old-to-new-filament-map remaps a project's filaments; the run loaded no model");
    const FilamentRemapResult remap_ret = remap_project_filaments(model, print_config, remap_input);
    if (!remap_ret.success)
        return fail(CLI_INVALID_PARAMS, "--old-to-new-filament-map: the remap failed: " + remap_ret.error);
    // The routing lists the remap reset, back from the command line, one per
    // new filament.
    auto reapply_routing_ints = [&](const char* key, int fill) {
        const auto* src = extra.option<ConfigOptionInts>(key);
        if (!src) return;
        std::vector<int> vals = src->values;
        vals.resize(n_new, fill);
        print_config.option<ConfigOptionInts>(key, true)->values = std::move(vals);
    };
    reapply_routing_ints("filament_map", 1);
    reapply_routing_ints("filament_nozzle_map", 0);
    reapply_routing_ints("filament_volume_map", (int)NozzleVolumeType::nvtStandard);
    for (const char* k : {"filament_map_mode", "filament_mixed_gradient_range", "filament_mixed_gradient_curve"})
        if (const ConfigOption* src = extra.option(k))
            print_config.set_key_value(k, src->clone());
    // inherits_group / different_settings_to_system: process, the new
    // filaments, printer.
    {
        auto& inherits_group = print_config.option<ConfigOptionStrings>("inherits_group", true)->values;
        const std::string process_inherit = inherits_group.empty() ? std::string() : inherits_group.front();
        const std::string printer_inherit = inherits_group.size() >= 2 ? inherits_group.back() : std::string();
        inherits_group.assign(n_new + 2, std::string());
        inherits_group[0] = process_inherit;
        inherits_group[n_new + 1] = printer_inherit;
        auto& different_settings = print_config.option<ConfigOptionStrings>("different_settings_to_system", true)->values;
        const std::string process_diff = different_settings.empty() ? std::string() : different_settings.front();
        const std::string printer_diff = different_settings.size() >= 2 ? different_settings.back() : std::string();
        different_settings.assign(n_new + 2, std::string());
        different_settings[0] = process_diff;
        different_settings[n_new + 1] = printer_diff;
    }
    const std::map<std::string, std::string> validity = print_config.validate(true);
    if (!validity.empty()) {
        std::string list;
        for (const auto& [key, why] : validity)
            list += (list.empty() ? "" : "; ") + key + ": " + why;
        return fail(CLI_INVALID_VALUES_IN_3MF, "--old-to-new-filament-map: the remapped settings are not valid: " + list);
    }
    emit({{"event", "config_normalized"}, {"tag", "FilamentsRemapped"}, {"filament_count", (int)n_new},
          {"message", "The project's filaments were remapped to the " + std::to_string(n_new) + " filaments the command line gives"}});
#else
    (void)o; (void)merge; (void)print_config; (void)model;
#endif
    return {};
}

StepResult apply_custom_gcodes(const CliOptions& o, int plate_to_slice, Model& model) {
    if (o.given_flag("load_custom_gcodes")) {
        const std::string file = o.cli.opt_string("load_custom_gcodes");
        if (!boost::filesystem::exists(file))
            return fail(CLI_FILE_NOTFOUND, "--load-custom-gcodes: cannot find " + file + "; check the file's path");
        try {
            json jj;
            boost::nowide::ifstream ifs(file);
            ifs >> jj;
            const int plate_id = plate_to_slice == 0 ? 0 : plate_to_slice - 1;
            CustomGCode::Info info;
            info.from_json(jj);
            std::map<int, CustomGCode::Info> custom_gcodes_map;
            custom_gcodes_map.emplace(plate_id, info);
            model.plates_custom_gcodes = custom_gcodes_map;
        } catch (const std::exception& ex) {
            return fail(CLI_CONFIG_FILE_ERROR, "--load-custom-gcodes: reading " + file + " failed: " + ex.what());
        }
    }
    if (o.given_flag("skip_modified_gcodes") && o.cli.opt_bool("skip_modified_gcodes")) {
        for (auto& [plate, gcode_info] : model.plates_custom_gcodes) {
            (void)plate;
            auto it = gcode_info.gcodes.begin();
            while (it != gcode_info.gcodes.end())
                it = it->type == CustomGCode::Custom ? gcode_info.gcodes.erase(it) : std::next(it);
        }
    }
    return StepResult();
}

namespace {

// The shared area of a multi-extruder printer: the bed box cut by every
// extruder's printable area, and the lowest extruder height
// (BambuStudio.cpp 4728-4756, 4258-4280; OrcaSlicer.cpp 4067-4093).
bool shared_extruder_box(const DynamicPrintConfig& config, int width, int depth, double height,
                         double& shared_width, double& shared_depth, double& shared_height) {
#ifdef ENGINE_SNAPMAKER
    // Snapmaker Orca has no ConfigOptionPointsGroups (no per-nozzle
    // extruder_printable_area) at bac6fd5, so a printer states no shared box
    // narrower than its bed and this returns false, as for any printer that
    // states none.
    (void) config; (void) width; (void) depth; (void) height;
    (void) shared_width; (void) shared_depth; (void) shared_height;
    return false;
#else
    const auto* areas   = config.option<ConfigOptionPointsGroups>("extruder_printable_area");
    const auto* heights = config.option<ConfigOptionFloatsNullable>("extruder_printable_height");
    if (!areas || !heights || areas->values.empty() || heights->values.size() != areas->values.size())
        return false;
    BoundingBox current_bbox({0, 0}, {width, depth});
    double temp_extruder_height = height;
    for (size_t i = 0; i < areas->values.size(); i++) {
        BoundingBox temp_bbox;
        for (const Vec2d& pt : areas->values[i])
            temp_bbox.merge({pt.x(), pt.y()});
        if (current_bbox.min.x() < temp_bbox.min.x()) current_bbox.min.x() = temp_bbox.min.x();
        if (current_bbox.min.y() < temp_bbox.min.y()) current_bbox.min.y() = temp_bbox.min.y();
        if (current_bbox.max.x() > temp_bbox.max.x()) current_bbox.max.x() = temp_bbox.max.x();
        if (current_bbox.max.y() > temp_bbox.max.y()) current_bbox.max.y() = temp_bbox.max.y();
        if (temp_extruder_height > heights->values[i]) temp_extruder_height = heights->values[i];
    }
    shared_width  = current_bbox.size().x();
    shared_depth  = current_bbox.size().y();
    shared_height = temp_extruder_height;
    return true;
#endif // ENGINE_SNAPMAKER
}

// load_downward_settings_list_from_config (BambuStudio.cpp 1440-1488;
// OrcaSlicer.cpp 1119-1167): the printer's list in cli_config.json.
std::vector<std::string> downward_list_from_cli_config(const std::string& printer_name, const std::string& printer_model) {
    std::vector<std::string> list;
    const std::string file = resources_dir() + "/profiles/BBL/cli_config.json";
    if (!boost::filesystem::exists(file))
        return list;
    try {
        nlohmann::json root;
        boost::nowide::ifstream ifs(file);
        ifs >> root;
        if (root.contains("printer") && !printer_model.empty() && root["printer"].contains(printer_model)) {
            const nlohmann::json& model_json = root["printer"][printer_model];
            if (model_json.contains("downward_check") && model_json["downward_check"].contains(printer_name))
                list = model_json["downward_check"][printer_name].get<std::vector<std::string>>();
        }
    } catch (const std::exception&) {
        list.clear();
    }
    return list;
}

} // namespace

StepResult load_downward_printers(const CliOptions& o, const ProjectFacts& facts, const std::string& profiles_dir,
                                  std::vector<DownwardPrinter>& printers) {
    StepResult r;
    std::vector<std::string> files;
    if (const auto* given = o.cli.option<ConfigOptionStrings>("downward_settings"))
        files = given->values;
    const bool use_default = files.empty();
    if (use_default)
        files = downward_list_from_cli_config(facts.current_printer_system_name, facts.current_printer_model);
    for (const std::string& file : files) {
        const std::string path = use_default ? full_preset_path("machine_full", file) : file;
        if (use_default && !boost::filesystem::exists(path)) {
            emit({{"event", "preset_warning"}, {"tag", "SystemPresetFileMissing"}, {"path", path},
                  {"message", "--downward-check: no system file for printer '" + file + "'; it is left out of the check"}});
            continue;
        }
        DynamicPrintConfig config;
        std::string config_type, config_name, filament_id, config_from, why;
        if (int ret = load_settings_file(profiles_dir, path, config, config_type, config_name, filament_id, config_from, why); ret) {
            r.code    = ret;
            r.message = "--downward-settings: " + why;
            return r;
        }
        if (config_type != "machine" || config_from != "system") {
            r.code    = CLI_CONFIG_FILE_ERROR;
            r.message = "--downward-settings: " + path + " is not a system machine file; "
                                                       "give a system machine preset from the package's profiles";
            return r;
        }
        DownwardPrinter printer;
        printer.name = config_name;
#ifndef ENGINE_ORCA
        printer.max_nozzle_count = machine_max_nozzle_count(config);
        // BambuStudio.cpp 5605-5611 at 7aff212.
        if (const auto* nozzles = config.option<ConfigOptionFloatsNullable>("nozzle_diameter"))
            if (!nozzles->values.empty())
                printer.extruder_count = (int)nozzles->values.size();
        if (const auto* hotend_as_extruder = config.option<ConfigOptionBool>("handle_hotend_as_extruder"))
            printer.handle_hotend_as_extruder = hotend_as_extruder->value;
        // machine_supports_tpu285 (BambuStudio.cpp 1550-1566 at 7aff212).
        if (const auto* variants = config.option<ConfigOptionStrings>("printer_extruder_variant"))
            for (const std::string& variant : variants->values)
                if (variant.find("TPU285") != std::string::npos)
                    printer.supports_tpu285 = true;
#endif
        const Pointfs printable_area = config.option<ConfigOptionPoints>("printable_area", true)->values;
        const Pointfs exclude_area   = config.option<ConfigOptionPoints>("bed_exclude_area", true)->values;
#ifdef ENGINE_SNAPMAKER
        const Pointfs wrapping_area;   // no wrapping_exclude_area option at bac6fd5
#else
        const Pointfs wrapping_area  = config.option<ConfigOptionPoints>("wrapping_exclude_area", true)->values;
#endif
        // The points option's own default is a full rectangle, so the size
        // check above passes for a file that states no printable_area at all;
        // printable_height then is not in the config, and opt_float() has
        // nothing to read (that was a null dereference: --downward-settings
        // with the shipped partial machine files exited 139).
        if (printable_area.size() >= 4) {
            printer.printable_width  = (int)(printable_area[2].x() - printable_area[0].x());
            printer.printable_depth  = (int)(printable_area[2].y() - printable_area[0].y());
            if (config.has("printable_height"))
                printer.printable_height = (int)(config.opt_float("printable_height"));
        }
        if (exclude_area.size() >= 4) {
            printer.exclude_width = (int)(exclude_area[2].x() - exclude_area[0].x());
            printer.exclude_depth = (int)(exclude_area[2].y() - exclude_area[0].y());
        }
        if (wrapping_area.size() >= 4) {
            printer.wrapping_width = (int)(wrapping_area[2].x() - wrapping_area[0].x());
            printer.wrapping_depth = (int)(wrapping_area[2].y() - wrapping_area[0].y());
        }
        shared_extruder_box(config, printer.printable_width, printer.printable_depth, printer.printable_height,
                            printer.shared_width, printer.shared_depth, printer.shared_height);
#ifndef ENGINE_ORCA
        // The clearances, for print-by-object plates (BambuStudio.cpp 4765-4775).
        if (config.option<ConfigOptionFloat>("extruder_clearance_height_to_lid"))
            printer.height_to_lid = config.opt_float("extruder_clearance_height_to_lid");
        if (config.option<ConfigOptionFloat>("extruder_clearance_height_to_rod"))
            printer.height_to_rod = config.opt_float("extruder_clearance_height_to_rod");
        if (config.option<ConfigOptionFloat>("extruder_clearance_max_radius"))
            printer.cleareance_radius = config.opt_float("extruder_clearance_max_radius");
        if (config.option<ConfigOptionFloat>("extruder_clearance_dist_to_rod"))
            printer.distance_to_rod = config.opt_float("extruder_clearance_dist_to_rod");
#endif
        printers.push_back(std::move(printer));
    }
    return r;
}

std::vector<std::string> downward_failures(const std::vector<DownwardPrinter>& printers, const Vec3d& size,
                                           bool is_sequence, const DynamicPrintConfig& config,
                                           const ProjectFacts& facts, bool has_support) {
    std::vector<std::string> failed;
    const auto* wrapping_opt = config.option<ConfigOptionBool>("enable_wrapping_detection");
    const bool enable_wrapping_detect = wrapping_opt != nullptr && wrapping_opt->value;
#ifndef ENGINE_ORCA
    // This printer's clearances and shared area (BambuStudio.cpp 4227-4280).
    auto opt_or_zero = [&](const char* key) { return config.has(key) ? config.opt_float(key) : 0.; };
    const double height_to_lid     = opt_or_zero("extruder_clearance_height_to_lid");
    const double height_to_rod     = opt_or_zero("extruder_clearance_height_to_rod");
    const double cleareance_radius = opt_or_zero("extruder_clearance_max_radius");
    const double distance_to_rod   = opt_or_zero("extruder_clearance_dist_to_rod");
    int current_width = 0, current_depth = 0;
    if (const auto* area = config.option<ConfigOptionPoints>("printable_area"); area && area->values.size() >= 4) {
        current_width = printable_area_width(area->values);
        current_depth = printable_area_depth(area->values);
    }
    double shared_printable_width = 0., unused_depth = 0., unused_height = 0.;
    shared_extruder_box(config, current_width, current_depth, opt_or_zero("printable_height"),
                        shared_printable_width, unused_depth, unused_height);
    // The file's printable size, else this printer's (BambuStudio.cpp 4252-4255).
    const int old_printable_width = facts.old_printable_width > 0 ? facts.old_printable_width : current_width;
    const int old_printable_depth = facts.old_printable_depth > 0 ? facts.old_printable_depth : current_depth;
    constexpr int DOWNWARD_CHECK_MARGIN = 10;   // BambuStudio.hpp 20
#else
    (void)facts;
    (void)has_support;
    (void)is_sequence;
#endif
    for (const DownwardPrinter& plate_info : printers) {
#ifndef ENGINE_ORCA
        // BambuStudio.cpp 4819-4836.
        if (is_sequence) {
            if (plate_info.cleareance_radius > 0.f && plate_info.height_to_rod > 0.f &&
                plate_info.height_to_lid > 0.f && plate_info.distance_to_rod > 0.f) {
                if (cleareance_radius < plate_info.cleareance_radius || height_to_rod > plate_info.height_to_rod ||
                    height_to_lid > plate_info.height_to_lid || distance_to_rod < plate_info.distance_to_rod) {
                    failed.push_back(plate_info.name);
                    continue;
                }
            } else {
                failed.push_back(plate_info.name);
                continue;
            }
        }
#endif
        // BambuStudio.cpp 4830-4837; OrcaSlicer.cpp 4125-4134.
        if (size.z() > plate_info.printable_height || size.y() > plate_info.printable_depth ||
            size.x() > plate_info.printable_width) {
            failed.push_back(plate_info.name);
            continue;
        }
#ifndef ENGINE_ORCA
        // Single to multiple extruders (BambuStudio.cpp 4838-4847).
        if (shared_printable_width == 0 && plate_info.shared_width > 0 && plate_info.shared_depth > 0 &&
            plate_info.shared_height > 0 &&
            (size.z() > plate_info.shared_height || size.y() > plate_info.shared_depth || size.x() > plate_info.shared_width)) {
            failed.push_back(plate_info.name);
            continue;
        }
#endif
        if (plate_info.exclude_width > 0) {
            int real_width = plate_info.printable_width - plate_info.exclude_width;
            int real_depth = plate_info.printable_depth - plate_info.exclude_depth;
#ifndef ENGINE_ORCA
            // BambuStudio.cpp 4848-4862: either side over, with a margin for
            // a supported plate from a bigger bed without an excluded area.
            if (has_support && old_printable_width > real_width && old_printable_depth > real_depth &&
                facts.old_exclude_area_empty) {
                real_width -= DOWNWARD_CHECK_MARGIN;
                real_depth -= DOWNWARD_CHECK_MARGIN;
            }
            const bool over = size.x() > real_width || size.y() > real_depth;
#else
            // OrcaSlicer.cpp 4135-4145: both sides over.
            const bool over = size.x() > real_width && size.y() > real_depth;
#endif
            if (over) {
                failed.push_back(plate_info.name);
                continue;
            }
        }
        // BambuStudio.cpp 4863-4875; OrcaSlicer.cpp 4146-4157.
        if (enable_wrapping_detect && plate_info.wrapping_width > 0) {
            int real_depth = plate_info.printable_depth - plate_info.wrapping_depth;
            if (size.y() > real_depth) {
                failed.push_back(plate_info.name);
                continue;
            }
        }
    }
    return failed;
}

} // namespace slicer_cli

// libslic3r's FlushVolCalc.cpp calls RGB2HSV, which both apps define in
// their GUI library (slic3r/Utils/ColorSpaceConvert.cpp 113-140 in
// BambuStudio at 5873b5f and in OrcaSlicer at 31f6803, the same function in
// both; that file also needs wxWidgets). The function itself is plain
// arithmetic; this is that function, unchanged.
void RGB2HSV(float r, float g, float b, float* h, float* s, float* v)
{
    float Cmax = std::max(std::max(r, g), b);
    float Cmin = std::min(std::min(r, g), b);
    float delta = Cmax - Cmin;

    if (std::abs(delta) < 0.001) {
        *h = 0.f;
    }
    else if (Cmax == r) {
        *h = 60.f * fmod((g - b) / delta, 6.f);
    }
    else if (Cmax == g) {
        *h = 60.f * ((b - r) / delta + 2);
    }
    else {
        *h = 60.f * ((r - g) / delta + 4);
    }

    if (std::abs(Cmax) < 0.001) {
        *s = 0.f;
    }
    else {
        *s = delta / Cmax;
    }

    *v = Cmax;
}
