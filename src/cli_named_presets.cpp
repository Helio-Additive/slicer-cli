#include "cli_named_presets.hpp"
#include <boost/nowide/fstream.hpp>

#include "cli_run_context.hpp"
#include "cli_options.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/AppConfig.hpp"
#include "libslic3r/Utils.hpp"
#include <boost/filesystem.hpp>
#include <boost/filesystem/fstream.hpp>
#include <boost/algorithm/string.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <iostream>
#include "cli_events.hpp"
#include "cli_preset_staging.hpp"
#include "cli_project_archive.hpp"
#include "cli_model_load.hpp"
#include "cli_printer_catalog.hpp"
#include "cli_snapmaker.hpp"
#include "desktop_presets.hpp"
#include "cli_user_presets.hpp"
#include "cli_load_settings.hpp"
#ifdef ENGINE_BAMBU
#include <cctype>
#include <cstdio>
#include "libslic3r/FilamentMixer.hpp"
#include "libslic3r/Format/ExternalMixedFilament.hpp"
#endif

namespace slicer_cli {

using json = nlohmann::json;

// ── Presets by name (desktop-app inheritance) ────────────────────────────────
// The desktop app loads every vendor's system presets with
// PresetBundle::load_system_presets_from_json (BambuStudio PresetBundle.cpp
// 1594 at 5873b5f; OrcaSlicer PresetBundle.cpp 2163 at 31f6803), which
// flattens each preset over its "inherits" chain while it loads
// (load_vendor_configs_from_json), and builds the print's settings with
// PresetBundle::full_config(): defaults, then process, printer and filament
// presets. Neither official CLI does this for --load-settings files: they
// read the one file given and stop at its parent. This path is the desktop's.

/// This engine's profiles tree: Bambu's for the Bambu build, Orca's for Orca.
boost::filesystem::path this_engine_profiles_dir(const std::string& argv0) {
    const boost::filesystem::path exe_dir = engine_executable_dir(argv0.c_str());
#ifdef ENGINE_SNAPMAKER
    return slicer_cli::snapmaker_profiles_dir(exe_dir);
#elif defined(ENGINE_ORCA)
    return orca_profiles_dir(exe_dir);
#else
    return engine_profiles_dir(exe_dir);
#endif
}

/// --machine, --process, --filament and --config take any settings file,
/// including the presets this engine ships, which hold only their differences
/// from their parents (load_vendor_configs_from_json: `config = *default_config;
/// config.apply(config_src)`, OrcaSlicer PresetBundle.cpp 4894, BambuStudio
/// 5087). Read as given, such a file leaves every key its parents define at
/// the engine's default — a 74-key machine preset slices as a mixture of two
/// machines — so the chain is resolved out of this engine's bundled profiles
/// and applied over the file's own keys. A file whose parent this engine does
/// not ship keeps its own keys: these flags accept a person's own file, and
/// the desktop reads one over its system parent only when its tree holds it
/// (PresetCollection::load_external_preset, OrcaSlicer Preset.cpp 2445-2456).
/// The kind of a settings file: its own "type" first (a shipped preset says
/// which kind it is), then the flag's kind (--machine, --process,
/// --filament). --config's "bundle" is no kind: a file without "type" there
/// is the kind of the one id it holds of printer_settings_id,
/// print_settings_id, filament_settings_id, the key the engine's import reads
/// it by (import_json_presets, BambuStudio PresetBundle.cpp 1139-1146 at
/// 56a57d0); a whole settings file holds several and has no kind.
static std::string settings_file_kind(const json& j, const char* kind) {
    const std::string stated = j.value("type", std::string());
    if (stated == "machine" || stated == "process" || stated == "filament")
        return stated;
    if (const std::string given = kind; given != "bundle")
        return given == "machine" || given == "process" || given == "filament" ? given : std::string();
    std::string found;
    int ids = 0;
    for (const auto& [key, type] : {std::pair<const char*, const char*>{"printer_settings_id", "machine"},
                                    {"print_settings_id", "process"}, {"filament_settings_id", "filament"}})
        if (j.contains(key)) { found = type; ++ids; }
    return ids == 1 ? found : std::string();
}

void apply_file_inherits(const std::string& argv0, const std::string& file, const char* kind,
                                Slic3r::DynamicPrintConfig& config, bool verbose) {
    std::string from, parent, type;
    try {
        boost::nowide::ifstream f(file);
        if (!f.is_open())
            return;
        const json j = json::parse(f);
        from   = j.value("from", std::string());
        parent = j.value("inherits", std::string());
        type   = settings_file_kind(j, kind);
    } catch (...) {
        return;   // load_json_config reports a file that cannot be read
    }
    if (type.empty())
        return;
    if (parent.empty())
        return;
    Slic3r::DynamicPrintConfig own;
    std::map<std::string, std::string> key_values;
    std::string reason;
    try {
#ifdef ENGINE_SNAPMAKER
        // This file's own values are laid over `config` again below, so the
        // flow-type words its first read converted are converted here too:
        // the substitutions are recorded (EnableSilent records none,
        // Config.cpp 683-684 at bac6fd5) and nothing reports them.
        Slic3r::ConfigSubstitutionContext substitutions(Slic3r::ForwardCompatibilitySubstitutionRule::Enable);
        own.load_from_json(file, substitutions, /*load_inherits_in_config=*/false, key_values, reason);
        slicer_cli::convert_flow_type_spelling(own, substitutions, file, /*announce=*/false);
#else
        Slic3r::ConfigSubstitutionContext substitutions(Slic3r::ForwardCompatibilitySubstitutionRule::EnableSilent);
        own.load_from_json(file, substitutions, /*load_inherits_in_config=*/false, key_values, reason);
#endif
    } catch (...) {
        return;
    }
    if (!reason.empty())
        return;
    // load_from_json takes "inherits" into its key-values and not into the
    // config; the chain is resolved from the config's own key, so put the name
    // back (the CLI's loader keeps it: it reads the substitution-context form).
    own.set("inherits", parent, true);
    std::string resolved_parent;
    const slicer_cli::InheritsResolution resolved = slicer_cli::apply_inherited_settings(
        this_engine_profiles_dir(argv0).string(), type, from.empty() ? std::string("system") : from, own,
        resolved_parent, file);
    if (resolved == slicer_cli::InheritsResolution::NotBundled) {
        // A parent of the person's own, given with --user-presets, or a system
        // preset under a former name: its full settings as the engine loads
        // it, the file's keys over them.
        // A parent known nowhere is refused before the run gets here
        // (refuse_unknown_parent).
        Slic3r::DynamicPrintConfig full;
        if (!slicer_cli::preset_full_config(type, parent, full))
            return;
        full.apply(own, /*ignore_nonexistent=*/true);
        config.apply(full, /*ignore_nonexistent=*/true);
        if (verbose)
            std::cout << "Applied user preset " << parent << ", the preset " << file << " inherits\n";
        return;
    }
    if (resolved == slicer_cli::InheritsResolution::Resolved) {
        config.apply(own, /*ignore_nonexistent=*/true);
        if (verbose)
            std::cout << "Applied " << resolved_parent << ", the preset " << file << " inherits\n";
    }
}

std::string refuse_unknown_parent(const std::string& argv0, const std::string& file, const char* kind) {
    std::string name, parent, type;
    try {
        boost::nowide::ifstream f(file);
        if (!f.is_open())
            return {};
        const json j = json::parse(f);
        name   = j.value("name", std::string());
        parent = j.value("inherits", std::string());
        type   = settings_file_kind(j, kind);
    } catch (...) {
        return {};   // the loader reports a file that cannot be read
    }
    if (parent.empty() || type.empty())
        return {};
    Slic3r::DynamicPrintConfig ignored;
    if (slicer_cli::load_bundled_system_preset(this_engine_profiles_dir(argv0).string(), type, parent, ignored) ||
        slicer_cli::preset_full_config(type, parent, ignored))
        return {};
    return slicer_cli::missing_parent_sentence(file, name, parent);
}

/// A string setting of `config`, empty when the key is not there. The project's
/// preset ids are read this way: a 3MF that states none is not a project this
/// command line rebases. Bambu reads printer_variant the same way for the
/// nozzle statistics.
std::string config_id_text(const Slic3r::DynamicPrintConfig& config, const char* key) {
    const auto* opt = config.option<Slic3r::ConfigOptionString>(key);
    return opt != nullptr ? opt->value : std::string();
}

#ifdef ENGINE_ORCA
/// Any setting's value as the engine writes it (`serialize`), empty when the key
/// is not there: a coEnum such as support_type has no ConfigOptionString behind
/// it, so the text a decision reads is the serialized one. Takes the config
/// base, so an object's own settings (ModelConfigObject) read the same way as a
/// project's.
std::string config_value_text(const Slic3r::ConfigBase& config, const char* key) {
    const Slic3r::ConfigOption* opt = config.option(key);
    return opt != nullptr ? opt->serialize() : std::string();
}

#endif
/// True when this engine ships the system presets the project names. The
/// desktop loads the project over the preset it names and only warns when the
/// preset is missing (Preset.cpp 2446-2457 load_external_preset runs with
/// found = false); this command line keeps the flat file config for the whole
/// project instead, and says so in an event.
bool project_presets_shipped(Slic3r::PresetBundle& bundle, const std::string& printer, const std::string& process) {
#ifdef ENGINE_SNAPMAKER
    // A project saved under a preset's former name names that preset: the
    // fork's load_external_preset matches the original name against the
    // renamed_from map (Preset.cpp 2114-2120 at bac6fd5), though its
    // find_preset, unlike upstream's, does not (Preset.cpp 2776-2783).
    return !printer.empty() && !process.empty() && slicer_cli::preset_shipped_or_renamed(bundle.printers, printer) &&
           slicer_cli::preset_shipped_or_renamed(bundle.prints, process);
#else
    return !printer.empty() && !process.empty() &&
           bundle.printers.find_preset(printer, false) != nullptr &&
           bundle.prints.find_preset(process, false) != nullptr;
#endif
}

/// Loads this engine's system presets the way the desktop app does: the
/// profiles tree staged as <data_dir>/system, then
/// load_system_presets_from_json. `staging` is removed by the caller's guard.
bool load_system_presets(const std::string& argv0, Slic3r::PresetBundle& bundle,
                                const boost::filesystem::path& staging, std::string& error,
                                bool document_mode, bool with_user_presets) {
    const boost::filesystem::path profiles_dir = this_engine_profiles_dir(argv0);
    if (profiles_dir.empty()) {
        error = "No profiles tree was found beside this binary.";
        return false;
    }
    const boost::filesystem::path sysdir = staging / "system";
    boost::filesystem::create_directories(sysdir);
    for (auto& entry : boost::filesystem::directory_iterator(profiles_dir)) {
        const auto dst = sysdir / entry.path().filename();
        if (boost::filesystem::is_directory(entry.path()))
            stage_vendor_dir(entry.path(), dst);
        else if (entry.path().extension() == ".json" && entry.path().stem() != "blacklist")
            stage_file_copy(entry.path(), dst);
    }
    Slic3r::set_data_dir(staging.string());
    // The desktop app's own entry point (PresetBundle::load_presets, Bambu
    // PresetBundle.cpp 551 / Orca 513): system presets through
    // load_system_presets_from_json, then the (empty) user folder, then the
    // compatibility pass. A fresh AppConfig is what a first launch has. Since
    // Bambu Studio 2.9.1 the bundle keeps a pointer to it: load_presets ->
    // load_selections stores it as the nozzle inventory's history
    // (PresetBundle.cpp 580, 2382 at v02.09.01.70) and every later
    // select_printer reads it (NozzleInventory.cpp 478-494), so it must
    // outlive every bundle, as the desktop's one app config does.
    static Slic3r::AppConfig app_config;
#ifdef ENGINE_ORCA
    bundle.load_presets(app_config, Slic3r::ForwardCompatibilitySubstitutionRule::EnableSilent);
#else
    auto [substitutions, errors] =
        bundle.load_presets(app_config, Slic3r::ForwardCompatibilitySubstitutionRule::EnableSilent);
    (void)substitutions;
    if (!errors.empty()) {
        // --list-presets owns stdout as one JSON document: warnings go to stderr there.
        if (document_mode)
            std::cerr << "Warning: " << errors << "\n";
        else
            emit_event({{"event","preset_warning"}, {"tag","SystemPresetLoadErrors"}, {"message", errors}});
    }
#endif
    // --user-presets: the person's presets over the system ones, through the
    // engine's own import (cli_user_presets.cpp). The run checked them at
    // its start (check_user_presets), so a refusal here repeats that one.
    if (with_user_presets && slicer_cli::user_presets_given()) {
        slicer_cli::UserPresetReport report;
        int code = 0;
        if (!slicer_cli::import_user_presets(bundle, app_config, report, code, error))
            return false;
    }
    return true;
}

/// A preset a person can pick: a vendor preset, or one --user-presets gave
/// (the desktop lists a user's presets beside the system ones). Templates
/// (instantiation "false") never become presets at all
/// (load_vendor_configs_from_json keeps them only as parents), and the
/// built-in "Default" presets are neither. OrcaSlicer's is_user() leaves out a
/// bundle's presets (Preset.hpp 283 at f92a7c0), which --user-presets also
/// gives.
bool is_listed_preset(const Slic3r::Preset& preset) {
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    if (!preset.is_default && preset.is_from_bundle()) return true;
#endif
    return !preset.is_default && (preset.is_system || preset.is_user());
}

/// Names of presets similar `wanted` (same words), for a refusal that points on.
static std::string near_preset_names(const Slic3r::PresetCollection& collection, const std::string& wanted) {
    std::vector<std::string> words;
    boost::algorithm::split(words, wanted, boost::is_any_of(" @"), boost::token_compress_on);
    std::vector<std::pair<int, std::string>> scored;
    for (const Slic3r::Preset& preset : collection) {
        if (!is_listed_preset(preset)) continue;
        int score = 0;
        for (const std::string& w : words)
            if (!w.empty() && boost::algorithm::icontains(preset.name, w)) ++score;
        if (score > 0) scored.emplace_back(-score, preset.name);
    }
    std::sort(scored.begin(), scored.end());
    std::string out;
    for (size_t i = 0; i < scored.size() && i < 5; ++i)
        out += (i ? "; " : "") + scored[i].second;
    return out;
}

/// Selects the named presets (printer first, then its compatible process and
/// filaments; an omitted process or filament takes the printer's own
/// default_print_profile / default_filament_profile, as the desktop app does
/// when a printer is picked) and returns full_config(). Refuses an unknown
/// name with close matches, and a process or filament the printer cannot use
/// (official CLI_PROCESS_NOT_COMPATIBLE, BambuStudio.cpp at 5873b5f).
/// A preset of this name exists and suits the selected printer.
static bool preset_usable(const Slic3r::PresetCollection& collection, const std::string& name) {
    const Slic3r::Preset* p = name.empty() ? nullptr : collection.find_preset(name, false);
    return p && p->name == name && p->is_compatible;
}

/// The first compatible, listed preset with the highest match quality, the
/// desktop's PresetCollection::first_compatible_idx (Preset.hpp 630 at
/// 5873b5f, 686-709 at 31f6803): ties keep the earlier preset in collection
/// order. The desktop counts only visible presets; here a listed preset is
/// visible, as naming the printer installs its presets, the way the setup
/// wizard does.
template<class Quality>
static std::string first_compatible_name(const Slic3r::PresetCollection& collection, Quality quality) {
    std::string best;
    int best_quality = -1;
    for (const Slic3r::Preset& p : collection) {
        if (!is_listed_preset(p) || !p.is_compatible) continue;
        const int q = quality(p);
        if (q > best_quality) { best_quality = q; best = p.name; }
    }
    return best;
}

/// The process the desktop selects for a printer picked with no process
/// selected yet: PresetBundle::update_compatible re-selects through
/// first_compatible_idx with PreferedPrintProfileMatch(nullptr,
/// default_print_profile), which scores the printer's default name 3 and
/// any other visible preset 2 (PresetBundle.cpp 5617-5640 at 5873b5f,
/// 5215-5240 at 31f6803). A default this engine does not ship (the Orca
/// pin's Snapmaker U1 0.4 names "0.20mm Standard @Snapmaker") therefore
/// gives the first compatible process.
///
/// With no compatible process at all, first_compatible_idx returns index 0,
/// the built-in default process (Preset.hpp 834-857 at f92a7c0: "No
/// compatible preset found, return the default preset"; the same at
/// 5873b5f), and the desktop slices with that.

static std::string desktop_default_process(const Slic3r::PresetCollection& prints, const std::string& declared) {
#ifdef ENGINE_SNAPMAKER
    if (const std::string stated = slicer_cli::snapmaker_stated_default_process(prints, declared, is_listed_preset);
        !stated.empty())
        return stated;
#endif
    const std::string picked =
        first_compatible_name(prints, [&](const Slic3r::Preset& p) { return (p.name == declared ? 1 : 0) + 2; });
    return picked.empty() ? prints.default_preset().name : picked;
}

/// The filament the desktop selects for a printer picked on a fresh install
/// (PresetBundle::load_selections, PresetBundle.cpp 4069-4082 and 4186-4193
/// at f92a7c0): the printer's first default filament when it is a visible,
/// compatible preset, else the placeholder, which the last step replaces with
/// filaments.first_compatible() in every slot. With no installed-filaments
/// section every system filament is visible (Preset::set_visible_from_appconfig,
/// Preset.cpp 830-843), so the pick is the first compatible filament in
/// collection order: on the Snapmaker U1 "Generic ABS @System", as the
/// OrcaSlicer 2.4.2 app selects. (update_compatible's PLA preference sets
/// only the editor's preset, which this step overrides.)
///
/// Snapmaker Orca has no placeholder: its pick is the setup guide's filaments,
/// a PLA first (slicer_cli::snapmaker_guide_default_filament, cli_snapmaker.cpp).
static std::string desktop_default_filament(const Slic3r::PresetBundle& bundle,
                                            const std::vector<std::string>& declared) {
    const Slic3r::PresetCollection& filaments = bundle.filaments;
    if (!declared.empty() && preset_usable(filaments, declared.front()))
        return declared.front();
#ifdef ENGINE_SNAPMAKER
    if (const std::string material = slicer_cli::snapmaker_default_material(filaments, declared, is_listed_preset);
        !material.empty())
        return material;
    const std::string picked = slicer_cli::snapmaker_guide_default_filament(bundle, declared, is_listed_preset);
    if (!picked.empty())
        return picked;
#endif
    return first_compatible_name(filaments, [](const Slic3r::Preset&) { return 0; });
}

/// Why the desktop's pick is not the printer's first stated default, or
/// empty when it is.
static std::string default_replaced_note(const char* kind, const std::string& picked, const std::string& declared) {
    if (picked.empty() || picked == declared) return {};
#ifdef ENGINE_SNAPMAKER
    // A process the tree names without the "mm" its presets spell
    // (desktop_default_process) is the printer's own default, not a
    // replacement of it.
    if (picked == slicer_cli::declared_with_mm_unit(declared)) return {};
#endif
    std::string why;
    if (declared.empty())
        why = "the printer names no default";
    else
        why = "the printer's default '" + declared + "' is not available";
    return std::string(kind) + " '" + picked + "' (" + why + ")";
}


/// The named system preset of `collection`, made visible the way naming a
/// preset installs it — a fresh AppConfig has no printer models installed, so
/// system presets load invisible, and select_preset_by_name skips an invisible
/// preset (Preset.cpp 3206 at 5873b5f / 3493 at 31f6803) — or a refusal naming
/// the close matches. Only the presets --list-presets offers are taken, never
/// a built-in "- default -", which `allow_default` takes solely for the
/// desktop's own fallback pick.
static bool find_named_preset(Slic3r::PresetCollection& collection, const std::string& name, const char* kind,
                              bool allow_default, const std::string& app, int& code, std::string& error) {
    Slic3r::Preset* preset = name.empty() ? nullptr : collection.find_preset(name, false);
    if (preset && preset->name == name && (is_listed_preset(*preset) || (allow_default && preset->is_default))) {
        preset->is_visible = true;
        return true;
    }
    const std::string similar = near_preset_names(collection, name);
    error = app + " has no " + kind + " preset named '" + name + "'." +
            (similar.empty() ? std::string() : " Close names: " + similar + ".") +
            " See --list-presets; a preset of your own is given with --user-presets.";
    code = CLI_CONFIG_FILE_ERROR;
    return false;
}

/// One named system preset written out as a settings file the official merge
/// reads: its settings with every parent already applied (Preset::config holds
/// them — the vendor loader builds each preset over its parents,
/// load_vendor_configs_from_json), plus the keys that make it a system preset
/// of its own type. save_to_json is the engine's own writer, so the values
/// keep their encoding; it writes no "type", "instantiation" or "filament_id",
/// which load_config_file requires, so they are added after it.
static bool write_named_preset_file(const std::string& dir, const Slic3r::Preset& preset, const char* type,
                                    const std::string& stem, std::string& path, int& code, std::string& error) {
    path = dir + "/" + stem + ".json";
    try {
        // A user preset is written as one ("User"), its parents already applied.
        preset.config.save_to_json(path, preset.name, preset.is_system ? "system" : "User", preset.version.to_string());
        json j;
        {
            boost::nowide::ifstream in(path);
            in >> j;
        }
        j["type"]          = type;
        j["instantiation"] = "true";
        if (std::string(type) == "filament")
            j["filament_id"] = preset.filament_id;
        boost::nowide::ofstream out(path, std::ios::out | std::ios::trunc);
        out << j.dump(1, '\t') << std::endl;
        if (!out.good()) {
            error = "Writing the settings file for preset '" + preset.name + "' failed";
            code = CLI_ENVIRONMENT_ERROR;
            return false;
        }
    } catch (const std::exception& e) {
        error = "Writing the settings file for preset '" + preset.name + "' failed: " + e.what();
        code = CLI_ENVIRONMENT_ERROR;
        return false;
    }
    return true;
}

/// --printer-preset, with --process-preset / --filament-preset, on a project
/// 3MF: the desktop app's printer switch. Naming a printer is what the
/// desktop's printer list does — and what the shipped presets cannot do by
/// path, since each holds only its differences from its parents — so the named
/// presets are written out in full into `dir` and given to the same merge
/// --load-settings runs. The switch then goes through the desktop's own code:
/// the process the new printer takes (desktop_printer_switch_process), the
/// plate moved onto the new bed (MovedToNewBed) and the printer's own plate
/// (desktop_bed_type).
bool stage_named_presets_for_project(CliOptions& o, const std::string& dir, int& code, std::string& error) {
    namespace fs = boost::filesystem;
    if (o.printer_preset.empty()) {
        error = "--process-preset and --filament-preset need --printer-preset.";
        code = CLI_INVALID_PARAMS;
        return false;
    }
    struct Cleanup { fs::path dir; ~Cleanup() { remove_owned_temp_dir(dir); } } cleanup;
    Slic3r::PresetBundle bundle;
    try {
        const fs::path staging = make_owned_temp_dir("slicer_cli_named-");
        cleanup.dir = staging;
        if (!load_system_presets(o.argv0, bundle, staging, error)) { code = CLI_ENVIRONMENT_ERROR; return false; }
    } catch (const std::exception& e) {
        error = std::string("Loading the system presets failed: ") + e.what();
        code = CLI_ENVIRONMENT_ERROR;
        return false;
    }
#ifdef ENGINE_ORCA
    slicer_cli::apply_preset_renames(o.printer_preset, o.process_preset, o.filament_presets, bundle);
    slicer_cli::user_preset_canonical_names(bundle, o.printer_preset, o.process_preset, o.filament_presets);
    const std::string app = "OrcaSlicer";
#else
    const std::string app = "BambuStudio";
#endif
    const auto add_settings_file = [&o](const std::string& path) {
        o.cli.option<Slic3r::ConfigOptionStrings>("load_settings", true)->values.push_back(path);
    };
    std::string path;
    if (!find_named_preset(bundle.printers, o.printer_preset, "printer", /*allow_default=*/false, app, code, error))
        return false;
    if (!write_named_preset_file(dir, *bundle.printers.find_preset(o.printer_preset, false), "machine", "machine",
                                 path, code, error))
        return false;
    add_settings_file(path);
    // The process is named only when it is given: with none the merge takes
    // the one the desktop selects for the new printer, or keeps the project's
    // while that printer is one it suits.
    if (!o.process_preset.empty()) {
        if (!find_named_preset(bundle.prints, o.process_preset, "process", /*allow_default=*/false, app, code, error))
            return false;
        if (!write_named_preset_file(dir, *bundle.prints.find_preset(o.process_preset, false), "process", "process",
                                     path, code, error))
            return false;
        add_settings_file(path);
    }
    for (size_t i = 0; i < o.filament_presets.size(); ++i) {
        const std::string& name = o.filament_presets[i];
        if (!find_named_preset(bundle.filaments, name, "filament", /*allow_default=*/false, app, code, error))
            return false;
        if (!write_named_preset_file(dir, *bundle.filaments.find_preset(name, false), "filament",
                                     "filament" + std::to_string(i + 1), path, code, error))
            return false;
        o.cli.option<Slic3r::ConfigOptionStrings>("load_filaments", true)->values.push_back(path);
    }
    o.preset_switch = true;
    emit_event({{"event","presets_resolved"},
                {"tag","ProjectPrinterSwitch"},
                {"printer", o.printer_preset},
                {"process", o.process_preset},
                {"filaments", o.filament_presets},
                {"message","The project moves to printer '" + o.printer_preset +
                           "' by name, as the desktop app's printer list does; its presets are read from this "
                           "engine's own profiles, every parent applied"}});
    return true;
}

/// The plate type the desktop app selects when the printer preset
/// `printer_name` is picked, for a run whose printer comes from settings files
/// rather than from --printer-preset: the same rule the named-preset path
/// applies (desktop_bed_type). False when this engine ships no printer preset
/// of that name, and nothing is then changed.
bool desktop_plate_type_for_printer(const CliOptions& o, const std::string& printer_name,
                                           Slic3r::BedType& out, std::string& why) {
    if (printer_name.empty()) return false;
    namespace fs = boost::filesystem;
    struct Cleanup { fs::path dir; ~Cleanup() { remove_owned_temp_dir(dir); } } cleanup;
    Slic3r::PresetBundle bundle;
    std::string ignored;
    try {
        const fs::path staging = make_owned_temp_dir("slicer_cli_plate-");
        cleanup.dir = staging;
        if (!load_system_presets(o.argv0, bundle, staging, ignored)) return false;
    } catch (const std::exception&) {
        return false;
    }
    Slic3r::Preset* preset = bundle.printers.find_preset(printer_name, false);
    if (preset == nullptr || preset->name != printer_name || !is_listed_preset(*preset)) return false;
    preset->is_visible = true;
    if (!bundle.printers.select_preset_by_name(printer_name, true)) return false;
    if (bundle.printers.get_edited_preset().name != printer_name) return false;
    const slicer_cli::DesktopBedType bed = slicer_cli::desktop_bed_type(bundle);
    out = bed.type;
    why = bed.why;
    return true;
}

#ifdef ENGINE_BAMBU
/// A colour as wxColour::GetAsString(wxC2S_HTML_SYNTAX) writes what it
/// parsed: "#RRGGBB", upper case; one it cannot parse is white
/// (apply_external_mixed_filaments, Plater.cpp 9842-9847 at 7aff212).
// ponytail: "#RRGGBB" and "#RRGGBBAA" only; wxColour also reads colour
// names and rgb(), which no slicer writes into filament_colour.
static std::string app_html_colour(const std::string& colour) {
    const bool hex = (colour.size() == 7 || colour.size() == 9) && colour[0] == '#' &&
                     std::all_of(colour.begin() + 1, colour.end(), [](unsigned char c) { return std::isxdigit(c) != 0; });
    if (!hex)
        return "#FFFFFF";
    std::string out = colour.substr(0, 7);
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) { return char(std::toupper(c)); });
    return out;
}

/// The filament preset of a material for the selected printer, in the order
/// AMS sync substitutes an unknown tray: the printer's defaults, then the
/// generic preset, then any system preset of it (find_filament_preset_for_type,
/// Plater.cpp 9780-9803 at 7aff212).
static std::string filament_preset_for_type(const Slic3r::PresetBundle& bundle, const std::string& type) {
    if (type.empty())
        return {};
    const auto usable = [&type](const Slic3r::Preset* preset) {
        return preset != nullptr && preset->is_compatible && preset->config.opt_string("filament_type", 0u) == type;
    };
    if (const auto* defaults = bundle.printers.get_edited_preset().config.option<Slic3r::ConfigOptionStrings>("default_filament_profile"))
        for (const std::string& name : defaults->values)
            if (const Slic3r::Preset* preset = bundle.filaments.find_preset(name, false); usable(preset))
                return preset->name;
    const std::string generic = "Generic " + type;
    const Slic3r::Preset* any_match = nullptr;
    for (const Slic3r::Preset& preset : bundle.filaments.get_presets()) {
        if (!preset.is_system || !usable(&preset))
            continue;
        if (boost::algorithm::starts_with(preset.name, generic))
            return preset.name;
        if (any_match == nullptr)
            any_match = &preset;
    }
    return any_match != nullptr ? any_match->name : std::string();
}

/// Bambu Studio 2.9.2 opening another app's project with mixed filaments
/// (apply_external_mixed_filaments, Plater.cpp 9829-9931 at 7aff212): the
/// filament list becomes the project's physical filaments, in its colours,
/// each slot keeping the run's preset where that is the project's material
/// and else taking a preset of it, then the project's mixes after them, in
/// its order, so the model's filament numbers keep their meaning.
static void take_other_app_mixed_filaments(Slic3r::PresetBundle& bundle, const OtherAppMixedFilaments& src) {
    using namespace Slic3r;
    const size_t num_physical = src.colours.size();
    const std::vector<ExternalMixedSlot> slots = parse_external_mixed_definitions(src.definitions, num_physical);
    std::vector<std::string> colours;
    for (const std::string& colour : src.colours)
        colours.push_back(app_html_colour(colour));
    // Mixed slots sit after the physical ones, so truncating to at most
    // num_physical drops all of them (9853-9862).
    const size_t keep = std::min(bundle.filament_presets.size(), num_physical);
    bundle.set_num_filaments(unsigned(keep), std::string());
    // reset_dropped_feature_filaments (9805-9827): a feature filament past
    // the kept ones falls back to Default.
    {
        DynamicPrintConfig& print_config = bundle.prints.get_edited_preset().config;
        for (const char* key : {"support_filament", "support_interface_filament", "wall_filament",
                                "sparse_infill_filament", "solid_infill_filament"})
            if (print_config.has(key) && print_config.opt_int(key) > int(keep))
                print_config.set_key_value(key, new ConfigOptionInt(0));
    }
    // Sidebar::add_custom_filaments (Plater.cpp 7278-7372): the missing
    // physical slots, each a copy of the last physical slot's preset
    // (PresetBundle::set_num_filaments, PresetBundle.cpp 2691-2702).
    if (keep < num_physical)
        bundle.set_num_filaments(unsigned(num_physical), colours[keep]);
    DynamicPrintConfig& project_config = bundle.project_config;
    auto* colour_opt = project_config.option<ConfigOptionStrings>("filament_colour");
    auto* multi_opt  = project_config.option<ConfigOptionStrings>("filament_multi_colour");
    auto* type_opt   = project_config.option<ConfigOptionStrings>("filament_colour_type");
    for (size_t i = 0; i < num_physical; ++i) {
        if (colour_opt && i < colour_opt->values.size())
            colour_opt->values[i] = colours[i];
        if (multi_opt && i < multi_opt->values.size())
            multi_opt->values[i] = colours[i];
        if (type_opt && i < type_opt->values.size())
            type_opt->values[i] = "1";
        // A slot already of the project's material keeps its preset (9885-9895).
        const std::string type = i < src.types.size() ? src.types[i] : std::string();
        const Preset* current = bundle.filaments.find_preset(bundle.filament_presets[i], false);
        if (type.empty() || (current != nullptr && current->config.opt_string("filament_type", 0u) == type))
            continue;
        if (const std::string name = filament_preset_for_type(bundle, type); !name.empty())
            bundle.filament_presets[i] = name;
    }
    // create_mixed_filaments_from_results (Plater.cpp 9724-9776) with
    // write_mixed_filament_slot (9646-9721): one slot per mix with two or
    // more components, after the physical ones.
    std::vector<size_t> valid;
    for (size_t i = 0; i < slots.size(); ++i)
        if (slots[i].components.size() >= 2 && slots[i].ratios.size() >= 2)
            valid.push_back(i);
    const size_t total = bundle.filament_presets.size();
    const size_t m = std::min({valid.size(), MAX_MIXED_FILAMENT_COUNT - bundle.mixed_filament_count(), MAX_FILAMENT_COUNT - total});
    if (num_physical < 2 || m == 0)
        return;
    const auto blend = [&colours](const ExternalMixedSlot& slot) {
        std::vector<std::string> hex;
        for (unsigned int id : slot.components)
            hex.push_back(id >= 1 && id <= colours.size() ? colours[id - 1] : "#808080");
        return blend_color_multi(hex, slot.ratios);
    };
    bundle.set_num_filaments(unsigned(total + m), blend(slots[valid.front()]));
    // ensure_mixed_gradient_options (9634-9644).
    if (!project_config.option("filament_mixed_gradient"))
        project_config.set_key_value("filament_mixed_gradient", new ConfigOptionBools({false}));
    if (!project_config.option("filament_mixed_gradient_range"))
        project_config.set_key_value("filament_mixed_gradient_range", new ConfigOptionStrings({""}));
    if (!project_config.option("filament_mixed_gradient_curve"))
        project_config.set_key_value("filament_mixed_gradient_curve", new ConfigOptionStrings({""}));
    if (!project_config.option("filament_mixed_gradient_per_part"))
        project_config.set_key_value("filament_mixed_gradient_per_part", new ConfigOptionBools({false}));
    const auto set_string = [&project_config](const char* key, size_t idx, const std::string& value) {
        if (auto* opt = project_config.option<ConfigOptionStrings>(key)) {
            if (opt->values.size() <= idx) opt->values.resize(idx + 1);
            opt->values[idx] = value;
        }
    };
    const auto set_bool = [&project_config](const char* key, size_t idx, bool value) {
        if (auto* opt = project_config.option<ConfigOptionBools>(key)) {
            if (opt->values.size() <= idx) opt->values.resize(idx + 1, false);
            opt->values[idx] = value;
        }
    };
    for (size_t i = 0; i < m; ++i) {
        const ExternalMixedSlot& slot = slots[valid[i]];
        const size_t idx = total + i;
        const std::string mixed_colour = blend(slot);
        set_string("filament_colour", idx, mixed_colour);
        set_string("filament_multi_colour", idx, mixed_colour);
        set_bool("filament_is_mixed", idx, true);
        std::string components, ratios;
        int sum = 0;
        for (int r : slot.ratios) sum += r;
        if (sum <= 0) sum = 100;
        for (size_t c = 0; c < slot.components.size(); ++c)
            components += (c ? "," : "") + std::to_string(slot.components[c]);
        for (size_t c = 0; c < slot.ratios.size(); ++c) {
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%.4f", float(slot.ratios[c]) / sum);
            ratios += (c ? "," : "") + std::string(buf);
        }
        set_string("filament_mixed_components", idx, components);
        set_string("filament_mixed_sublayer_ratios", idx, ratios);
        // An imported mix is a static ratio: no gradient (9696-9719).
        set_bool("filament_mixed_gradient", idx, false);
        set_string("filament_mixed_gradient_range", idx, "");
        set_string("filament_mixed_gradient_curve", idx, "");
        set_bool("filament_mixed_gradient_per_part", idx, false);
        if (slot.components[0] >= 1 && slot.components[0] <= num_physical && idx < bundle.filament_presets.size())
            bundle.filament_presets[idx] = bundle.filament_presets[slot.components[0] - 1];
    }
    sync_mixed_filament_nozzle_diameters(project_config);
}
#endif

static bool apply_named_preset_selection(CliRunContext& context, const CliOptions& o,
        Slic3r::DynamicPrintConfig& out, Slic3r::PresetBundle& bundle, std::vector<std::string>& filaments,
        const std::vector<std::string>& substituted_defaults, const std::string& process,
        const std::string& app) {
    // The desktop adds each filament slot with PresetBundle::set_num_filaments
    // (Sidebar::add_custom_filament: BambuStudio Plater.cpp 4198, PresetBundle.cpp
    // 2343-2393; OrcaSlicer Plater.cpp 3243, PresetBundle.cpp 2993-3027),
    // which sizes the project's per-filament lists (filament_colour,
    // filament_multi_colour, filament_colour_type, filament_map, and on
    // BambuStudio the nozzle and volume maps) to the slot count, each new slot
    // taking the last slot's value. No colour is picked here, as no one picks
    // one on the command line.
    bundle.set_num_filaments(unsigned(filaments.size()), std::string());
    bundle.filament_presets = filaments;
    // The desktop app runs this whenever the filament list changes: it sizes
    // the project's flush_volumes_matrix to filaments x filaments per nozzle
    // and flush_multiplier to the nozzle count (PresetBundle.cpp at both
    // pins). Without it a two-nozzle printer (X2D, H2D) reads past the
    // matrix in ToolOrdering::reorder_extruders_for_minimum_flush_volume.
    bundle.update_multi_material_filament_presets();
#ifdef ENGINE_ORCA
    // OrcaSlicer's update_multi_material_filament_presets gives a printer that
    // runs with more filaments than were named the rest of them, as copies of
    // the last one: one per extruder, or one in all when the printer is
    // single_extruder_multi_material (min_filament_count, PresetBundle.cpp
    // 5419-5424 and 8603-8619 at f92a7c0; up to 2.4 it was one per extruder
    // whatever that setting, so a Bambu Lab H2D with no filament named now
    // starts with one filament where it had two).
    // It leaves the colour lists as they were. The desktop never keeps them apart: it sizes
    // filament_colour, filament_multi_colour and filament_colour_type to the
    // filament count when it loads the printer (PresetBundle::load_selections
    // 2780-2795, update_selections 2636-2651, new slots "#26A69A" and type
    // "1"), and the official CLI refuses a project where they differ (-5,
    // "filament_is_support's count ... not equal to filament_colour's size").
    // A slice with them apart reads past the shorter lists. BambuStudio's
    // update_multi_material_filament_presets adds no filament (PresetBundle.cpp
    // 5527-5538), so its lists already match.
    // set_num_filaments sizes the lists but gives the new slots no colour of
    // their own here (the filament count has already grown, so its
    // new-colour branch is skipped, and the lists fill from the first slot);
    // the new slots then take load_selections' "#26A69A" and type "1".
    if (const auto* colours = bundle.project_config.option<Slic3r::ConfigOptionStrings>("filament_colour");
        colours && colours->values.size() != bundle.filament_presets.size()) {
        const size_t old_count = colours->values.size();
        const size_t count = bundle.filament_presets.size();
        bundle.set_num_filaments(unsigned(count), std::string());
        auto& colour      = bundle.project_config.option<Slic3r::ConfigOptionStrings>("filament_colour")->values;
        auto& multi       = bundle.project_config.option<Slic3r::ConfigOptionStrings>("filament_multi_colour")->values;
        auto& colour_type = bundle.project_config.option<Slic3r::ConfigOptionStrings>("filament_colour_type")->values;
        for (size_t i = old_count; i < count; ++i) {
            if (i < colour.size()) colour[i] = "#26A69A";
            if (i < multi.size()) multi[i] = "#26A69A";
            if (i < colour_type.size()) colour_type[i] = "1";
        }
    }
#endif
#ifdef ENGINE_BAMBU
    if (!context.g_other_app_mixed.empty()) {
        take_other_app_mixed_filaments(bundle, context.g_other_app_mixed);
        // The app's on_filament_count_change sizes the flush lists as above.
        bundle.update_multi_material_filament_presets();
    }
#endif
    filaments = bundle.filament_presets;

    // What the desktop app sets in the project when the printer is picked:
    // the plate type (desktop_bed_type) and, on the BambuStudio build, the
    // nozzle statistics. Both are project settings full_config() applies
    // (construct_full_config: BambuStudio PresetBundle.cpp 97, OrcaSlicer 82).
    const slicer_cli::DesktopBedType bed = slicer_cli::desktop_bed_type(bundle);
    bundle.project_config.set_key_value("curr_bed_type", new Slic3r::ConfigOptionEnum<Slic3r::BedType>(bed.type));
    context.g_preset_printer_model_id = bundle.printers.get_edited_preset().get_printer_type(&bundle);
    slicer_cli::apply_printer_pick(bundle);
#ifdef ENGINE_ORCA
    // The settings the desktop slices with: full_config(false), every
    // filament's own values for each extruder variant with
    // filament_self_index (OrcaSlicer Plater.cpp 7959-7963), which the Print
    // maps onto the extruders. full_config(true) maps them already and
    // writes no filament_self_index (PresetBundle.cpp 4005-4060 at 31f6803),
    // so on a printer with several extruders the Print mapped every
    // filament to filament 1's values (H2D, 4 filaments: nozzle_temperature
    // 220,220,220,220 for 220,220,245,270). The official CLI's own merge of
    // --load-filaments files writes some of these lists differently (one
    // value, or the first filament's value followed by 0s); named presets
    // follow the desktop's full_fff_config, one value per filament from
    // each filament's own preset.
#ifdef ENGINE_SNAPMAKER
    // Item 3b: on a switch to a printer that is not a Snapmaker U1 the desktop
    // trims the filament count to the printer's extruder count, while a U1
    // keeps the count it had (references/SnapmakerOrca/src/slic3r/GUI/Tab.cpp:2247-2270
    // at bac6fd5; set_num_filaments is its own call, Tab.cpp:2270).
    if (!o.printer_preset.empty() && o.printer_preset.find("Snapmaker U1") == std::string::npos &&
        slicer_cli::trim_named_filaments_for_switch(bundle))
        context.g_filament_count_changed = true;
    // The remap the switch built, applied to the volumes once the model is loaded.
    context.g_filament_id_remap = bundle.consume_last_filament_id_remap();
#endif
#ifdef ENGINE_SNAPMAKER
    // Snapmaker Orca's PresetBundle::full_config() takes no argument and is
    // full_fff_config() for FFF (references/SnapmakerOrca/src/libslic3r/PresetBundle.cpp:2491-2496
    // at bac6fd5): the same settings OrcaSlicer's full_config(false) returns.
    out = bundle.full_config();
    // The filament total the switch's remap maps into.
    context.g_filament_id_total = slicer_cli::snapmaker_filament_id_total(out);
#else
    out = bundle.full_config(false);
#endif
#else
    // BambuStudio's full_config(true) keeps each filament's own values and
    // its filament_self_index (PresetBundle.cpp 3400-3460 at 5873b5f), and
    // the Print maps them as for full_config(false); false would also write
    // the AMS drying lists per variant, unlike a desktop project.
    out = bundle.full_config();
#endif
#ifdef ENGINE_SNAPMAKER
    // The desktop's rules for the filaments and process picked by name: the
    // volumetric-speed floor and the process's mixed and dithering keys.
    slicer_cli::apply_named_preset_rules(out, bundle);
#endif
    // full_config() writes each filament's own colour; a slot without one
    // keeps the engine default.
    emit_event({{"event","presets_resolved"},
                {"tag","NamedPresetsResolved"},
                {"printer", o.printer_preset},
                {"process", process},
                {"filaments", filaments},
                {"curr_bed_type", slicer_cli::bed_type_name(bed.type)},
                {"curr_bed_type_reason", bed.why},
                {"defaults_replaced", substituted_defaults},
                {"message","Settings built from " + app + " system presets with every parent applied" +
                           (substituted_defaults.empty() ? std::string() : "; used " + boost::algorithm::join(substituted_defaults, ", "))}});
    return true;
}

bool resolve_named_presets(CliRunContext& context, const CliOptions& o, Slic3r::DynamicPrintConfig& out,
                                  int& code, std::string& error) {
    namespace fs = boost::filesystem;
    // The temp folder lookup throws on a bad TMPDIR/TMP; it sits inside the
    // try so that is a refusal with a sentence, never an uncaught exception.
    struct Cleanup { fs::path dir; ~Cleanup() { remove_owned_temp_dir(dir); } } cleanup;
    Slic3r::PresetBundle bundle;
    try {
        const fs::path staging = make_owned_temp_dir("slicer_cli_named-");
        cleanup.dir = staging;
        if (!load_system_presets(o.argv0, bundle, staging, error)) { code = CLI_ENVIRONMENT_ERROR; return false; }
    } catch (const std::exception& e) {
        error = std::string("Loading the system presets failed: ") + e.what();
        code = CLI_ENVIRONMENT_ERROR;
        return false;
    }
#ifdef ENGINE_ORCA
    // main's options object is not const; the names are rewritten once here,
    // after the presets that know the renames have loaded.
    {
        CliOptions& named = const_cast<CliOptions&>(o);
        slicer_cli::apply_preset_renames(named.printer_preset, named.process_preset, named.filament_presets, bundle);
        slicer_cli::user_preset_canonical_names(bundle, named.printer_preset, named.process_preset, named.filament_presets);
    }
    const std::string app = "OrcaSlicer";
#else
    const std::string app = "BambuStudio";
#endif
    auto find = [&](Slic3r::PresetCollection& collection, const std::string& name, const char* kind) -> bool {
        // The built-in default process is taken only as the desktop's own
        // fallback, never by name on the command line.
        const bool desktop_fallback = kind == std::string("process") && o.process_preset.empty();
        if (find_named_preset(collection, name, kind, desktop_fallback, app, code, error))
            return true;
        // A printer preset the other engine of this package ships is refused
        // naming that binary, as the 3MF engine-fit refusal does
        // (engine_mismatch_sentence): the name exists, this binary has no such
        // printer, and the sibling does.
        if (kind == std::string("printer")) {
            const boost::filesystem::path exe_dir = engine_executable_dir(o.argv0.c_str());
#ifdef ENGINE_SNAPMAKER
            const boost::filesystem::path other_dir = orca_profiles_dir(exe_dir);
            const std::string other_app = "OrcaSlicer", other_binary = "slicer_cli-orcaslicer";
#elif defined(ENGINE_ORCA)
            const boost::filesystem::path other_dir = engine_profiles_dir(exe_dir);
            const std::string other_app = "BambuStudio", other_binary = "slicer_cli";
#else
            const boost::filesystem::path other_dir = orca_profiles_dir(exe_dir);
            const std::string other_app = "OrcaSlicer", other_binary = "slicer_cli-orcaslicer";
#endif
            if (!preset_printer_model(other_dir, name).empty())
                error += " This printer is in " + other_binary + " (" + other_app + "); use that binary.";
        }
        return false;
    };

    if (o.printer_preset.empty()) {
        error = "--process-preset and --filament-preset need --printer-preset.";
        code = CLI_INVALID_PARAMS;
        return false;
    }
    if (!find(bundle.printers, o.printer_preset, "printer")) return false;
    bundle.printers.select_preset_by_name(o.printer_preset, true);
    if (bundle.printers.get_edited_preset().name != o.printer_preset) {
        error = "Printer preset '" + o.printer_preset + "' could not be selected.";
        code = CLI_CONFIG_FILE_ERROR;
        return false;
    }
    // Compatibility flags against this printer, keeping the selections.
    bundle.update_compatible(Slic3r::PresetSelectCompatibleType::Never);
    const Slic3r::DynamicPrintConfig& printer = bundle.printers.get_edited_preset().config;

    // An omitted process or filament takes what the desktop selects when
    // the printer is picked: its default when this engine ships it, else
    // the desktop's own fallback (desktop_default_process/_filament).
    std::vector<std::string> substituted_defaults;
    std::string process = o.process_preset;
    if (process.empty()) {
        const std::string declared = printer.has("default_print_profile") ? printer.opt_string("default_print_profile") : std::string();
        process = desktop_default_process(bundle.prints, declared);
        const std::string note = default_replaced_note("process", process, declared);
        if (!note.empty()) substituted_defaults.push_back(note);
    }
    if (process.empty()) {
        error = "Printer preset '" + o.printer_preset + "' has no compatible process; give --process-preset.";
        code = CLI_INVALID_PARAMS;
        return false;
    }
    if (!find(bundle.prints, process, "process")) return false;
    if (!bundle.prints.find_preset(process, false)->is_compatible) {
        error = "Process preset '" + process + "' is not for printer '" + o.printer_preset +
                "'. See --list-presets --printer \"" + o.printer_preset + "\".";
        code = CLI_PROCESS_NOT_COMPATIBLE;
        return false;
    }
    bundle.prints.select_preset_by_name(process, true);
    if (bundle.prints.get_edited_preset().name != process) {
        error = "Process preset '" + process + "' could not be selected.";
        code = CLI_CONFIG_FILE_ERROR;
        return false;
    }

    std::vector<std::string> filaments = o.filament_presets;
    if (filaments.empty()) {
        std::vector<std::string> declared;
        if (const auto* d = printer.option<Slic3r::ConfigOptionStrings>("default_filament_profile"))
            declared = d->values;
        const std::string wanted = desktop_default_filament(bundle, declared);
        const std::string note = default_replaced_note("filament", wanted,
                                                       declared.empty() ? std::string() : declared.front());
        if (!note.empty()) substituted_defaults.push_back(note);
        if (!wanted.empty()) filaments.push_back(wanted);
    }
    if (filaments.empty()) {
        error = "Printer preset '" + o.printer_preset + "' has no compatible filament; give --filament-preset.";
        code = CLI_INVALID_PARAMS;
        return false;
    }
    for (const std::string& f : filaments) {
        if (!find(bundle.filaments, f, "filament")) return false;
        if (!bundle.filaments.find_preset(f, false)->is_compatible) {
            error = "Filament preset '" + f + "' is not for printer '" + o.printer_preset +
                    "'. See --list-presets --printer \"" + o.printer_preset + "\".";
            code = CLI_PROCESS_NOT_COMPATIBLE;
            return false;
        }
    }
    bundle.filaments.select_preset_by_name(filaments.front(), true);
    if (bundle.filaments.get_edited_preset().name != filaments.front()) {
        error = "Filament preset '" + filaments.front() + "' could not be selected.";
        code = CLI_CONFIG_FILE_ERROR;
        return false;
    }
    return apply_named_preset_selection(context, o, out, bundle, filaments, substituted_defaults, process, app);
}

/// --list-presets [--printer NAME]: the system presets of this engine, as one
/// JSON document. With a printer: the processes and filaments it can use,
/// and its defaults.
bool add_filaments_the_model_uses(CliRunContext& context, const CliOptions& o, const Slic3r::Model& model,
                                  const std::string& input_file, int& code, std::string& error) {
    if (!context.g_preset_config)
        return true;
    const auto* named = context.g_preset_config->option<Slic3r::ConfigOptionStrings>("filament_settings_id");
    const size_t have = named ? named->values.size() : 0;
    int highest = 0;
    for (const Slic3r::ModelObject* object : model.objects) {
        if (object->config.option("extruder"))
            highest = std::max(highest, object->config.extruder());
        for (const Slic3r::ModelVolume* volume : object->volumes) {
            if (volume->config.option("extruder"))
                highest = std::max(highest, volume->config.extruder());
#ifdef ENGINE_ORCA
            for (int filament : volume->get_extruders())
#else
            for (int filament : volume->get_extruders({}))
#endif
                highest = std::max(highest, filament);
        }
        // A height range may print in a filament of its own.
        for (const auto& range : object->layer_config_ranges)
            if (range.second.has("extruder"))
                highest = std::max(highest, range.second.option("extruder")->getInt());
    }
#ifdef ENGINE_BAMBU
    // Another app's project with mixed filaments, opened alone: the app takes
    // its filaments and mixes instead of adding missing filaments
    // (Plater.cpp 13410-13413 at 7aff212).
    if (const OtherAppMixedFilaments mixed = other_app_mixed_filaments(o, model, input_file); named != nullptr && !mixed.empty()) {
        CliOptions named_run = o;
        named_run.filament_presets = named->values;
        auto resolved = std::make_unique<Slic3r::DynamicPrintConfig>();
        context.g_other_app_mixed = mixed;
        const bool ok = resolve_named_presets(context, named_run, *resolved, code, error);
        context.g_other_app_mixed = {};
        if (!ok)
            return false;
        const auto* ids = resolved->option<Slic3r::ConfigOptionStrings>("filament_settings_id");
        const size_t now = ids ? ids->values.size() : 0;
        // The flush volumes of the physical filaments (Plater.cpp 9921-9930):
        // a new one always (add_custom_filaments, 7416-7422), one whose
        // colour or preset changed unless the app's "auto_calculate_flush" is
        // "disabled"; its default is "all" (AppConfig.cpp 344-345), and the
        // command line has no app settings.
        {
            std::vector<std::string> colours_before;
            if (const auto* c = context.g_preset_config->option<Slic3r::ConfigOptionStrings>("filament_colour"))
                colours_before = c->values;
            const std::vector<std::string>& presets_before = named->values;
            const auto* colours_now = resolved->option<Slic3r::ConfigOptionStrings>("filament_colour");
            for (size_t i = 0; i < mixed.colours.size() && i < now; ++i) {
                const bool is_new  = i >= colours_before.size() || i >= presets_before.size();
                const bool changed = !is_new && ((colours_now && i < colours_now->values.size() && colours_before[i] != colours_now->values[i]) ||
                                                 presets_before[i] != ids->values[i]);
                if (is_new || changed)
                    slicer_cli::auto_calc_flushing_volumes(*resolved, int(i));
            }
        }
        context.g_preset_config = std::move(resolved);
        emit_event({{"event","presets_resolved"}, {"tag","MixedFilamentsTakenFromProject"},
                    {"physical_filaments", mixed.colours.size()}, {"mixed_filaments", now - std::min(now, mixed.colours.size())},
                    {"filaments", now}, {"filament_presets", ids ? ids->values : std::vector<std::string>()},
                    {"message", "The project holds " + std::to_string(mixed.colours.size()) + " filaments and " +
                                std::to_string(mixed.mixes) + " mixed filament(s): as Bambu Studio does when it opens it, the "
                                "run takes their colours and materials (a preset of each material for this printer) and "
                                "makes the mixes, so each object keeps its filament number."}});
        return true;
    }
#endif
    // set_num_filaments stops at the engine's filament limit.
    const size_t wanted = size_t(std::min(highest, int(Slic3r::EnforcerBlockerType::ExtruderMax)));
    if (have == 0 || wanted <= have)
        return true;

    CliOptions more = o;
    more.filament_presets = named->values;
    more.filament_presets.resize(wanted, named->values.back());
    auto resolved = std::make_unique<Slic3r::DynamicPrintConfig>();
    if (!resolve_named_presets(context, more, *resolved, code, error))
        return false;
    auto* colours = resolved->option<Slic3r::ConfigOptionStrings>("filament_colour");
    if (colours == nullptr || colours->values.size() <= have) {
        // The printer does not take that many filaments (a switch that trims
        // them): the run keeps what the printer takes.
        context.g_preset_config = std::move(resolved);
        return true;
    }
    // Colours: the one the 3MF's own settings file states for a filament
    // (every filament it states, the named ones too, so the plate's colours
    // are the file's); else, for a new filament, the next of the app's list (get_next_color_for_filament,
    // Plater.cpp 11230-11252 at 56a57d0; OrcaSlicer 8533-8558 at f92a7c0, the
    // same list in Snapmaker Orca 11280 at bac6fd5). A copy with the last
    // filament's colour would be the same filament again, and the prime
    // tower goes off when every filament is the same.
#ifdef ENGINE_ORCA
    static const char* const app_colours[] = {"#00C1AE", "#F4E2C1", "#ED1C24", "#00FF7F", "#F26722", "#FFEB31",
                                              "#7841CE", "#115877", "#ED1E79", "#2EBDEF", "#345B2F", "#800080",
                                              "#FA8173", "#800000", "#F7B763", "#A4C41E"};
#else
    static const char* const app_colours[] = {"#FFFF00", "#FF0000", "#0000FF", "#00FFFF", "#C0C0C0", "#FFFFFF",
                                              "#000000", "#007FFF", "#8B00FF", "#66FF00", "#FFD700", "#002364",
                                              "#FF00FF", "#082567", "#7FFFD4", "#FFBF00"};
#endif
    // Another app's project on the Bambu Studio engine: the app does not read
    // its settings file (slicer_cli::other_app_project), so not its colours.
    std::vector<std::string> stated;
    if (std::string text; boost::algorithm::iends_with(input_file, ".3mf") && slicer_cli::other_app_project(input_file).empty() &&
                          slicer_cli::read_zip_member(input_file, "Metadata/project_settings.config", text)) {
        try {
            const nlohmann::json settings = nlohmann::json::parse(text);
            if (const auto it = settings.find("filament_colour"); it != settings.end() && it->is_array())
                for (const auto& value : *it)
                    stated.push_back(value.is_string() ? value.get<std::string>() : std::string());
        } catch (...) {
            // Not JSON: no colours stated.
        }
    }
    auto* multi = resolved->option<Slic3r::ConfigOptionStrings>("filament_multi_colour");
    for (size_t i = 0, next = 0; i < colours->values.size(); ++i) {
        const bool file_states = i < stated.size() && !stated[i].empty();
        if (i < have && !file_states)
            continue;   // a filament the run named, with its preset's colour
        const std::string colour = file_states ? stated[i] : app_colours[next++ % 16];
        colours->values[i] = colour;
        if (multi != nullptr && i < multi->values.size())
            multi->values[i] = colour;
    }
    const size_t now = colours->values.size();
#ifndef ENGINE_ORCA
    // Bambu Studio adds them with Sidebar::add_custom_filaments, which works
    // out the flush volumes of each new filament on every nozzle (Plater.cpp
    // 7416-7422 at 7aff212). OrcaSlicer and Snapmaker Orca add them with
    // set_num_filaments alone and work out none (OrcaSlicer Plater.cpp
    // 9374-9393 at 74449c7; Snapmaker Orca Plater.cpp 11888-11899 at e8f1aa0).
    for (size_t i = have; i < now; ++i)
        slicer_cli::auto_calc_flushing_volumes(*resolved, int(i));
#endif
    context.g_preset_config = std::move(resolved);
    emit_event({{"event","presets_resolved"}, {"tag","FilamentsAddedForModel"},
                {"filaments_named", have}, {"filaments", now}, {"highest_filament_used", highest},
                {"filament_added", more.filament_presets.back()},
                {"message","The model uses filament " + std::to_string(highest) + " and the run named " +
                           std::to_string(have) + (have == 1 ? " filament: " : " filaments: ") +
                           std::to_string(now - have) + " more of '" + more.filament_presets.back() +
                           "' were added, each with its own colour, as the desktop app adds them when it loads a "
                           "model. Name every filament with --filament-preset to choose them."}});
    return true;
}

PrinterPresetListing list_printer_presets(Slic3r::PresetBundle& bundle, const Slic3r::Preset& printer) {
    PrinterPresetListing out;
    const std::string printer_name = printer.name;
    const_cast<Slic3r::Preset&>(printer).is_visible = true;   // see resolve_named_presets
    bundle.printers.select_preset_by_name(printer_name, true);
    bundle.update_compatible(Slic3r::PresetSelectCompatibleType::Never);
    const Slic3r::DynamicPrintConfig& cfg = bundle.printers.get_edited_preset().config;
    // The process and filament a slice with only --printer-preset takes:
    // the desktop's pick (desktop_default_process/_filament), so a listed
    // default is always one --process-preset/--filament-preset accepts.
    const std::string declared_process = cfg.has("default_print_profile") ? cfg.opt_string("default_print_profile") : std::string();
    out.default_process = desktop_default_process(bundle.prints, declared_process);
    if (const std::string note = default_replaced_note("process", out.default_process, declared_process); !note.empty())
        out.defaults_replaced.push_back(note);
    std::vector<std::string> declared_filaments;
    if (const auto* d = cfg.option<Slic3r::ConfigOptionStrings>("default_filament_profile"))
        declared_filaments = d->values;
    const std::string filament = desktop_default_filament(bundle, declared_filaments);
    if (!filament.empty()) out.default_filaments.push_back(filament);
    if (const std::string note = default_replaced_note("filament", filament,
            declared_filaments.empty() ? std::string() : declared_filaments.front()); !note.empty())
        out.defaults_replaced.push_back(note);
    for (const Slic3r::Preset& p : bundle.prints)
        if (is_listed_preset(p) && p.is_compatible) out.processes.push_back(&p);
    for (const Slic3r::Preset& p : bundle.filaments)
        if (is_listed_preset(p) && p.is_compatible) out.filaments.push_back(&p);
    // The plate type a slice with this printer takes (desktop_bed_type).
    const slicer_cli::DesktopBedType bed = slicer_cli::desktop_bed_type(bundle);
    out.default_bed_type = slicer_cli::bed_type_name(bed.type);
    return out;
}

int run_list_presets(const CliOptions& o, const std::string& printer_name) {
    namespace fs = boost::filesystem;
    struct Cleanup { fs::path dir; ~Cleanup() { remove_owned_temp_dir(dir); } } cleanup;
    Slic3r::PresetBundle bundle;
    std::string error;
    json out;
#ifdef ENGINE_SNAPMAKER
    out["engine"] = "snapmaker";
#elif defined(ENGINE_ORCA)
    out["engine"] = "orcaslicer";
#else
    out["engine"] = "bambustudio";
#endif
    try {
        // Inside the try: the temp folder lookup throws on a bad TMPDIR/TMP.
        const fs::path staging = make_owned_temp_dir("slicer_cli_list-");
        cleanup.dir = staging;
        if (!load_system_presets(o.argv0, bundle, staging, error, /*document_mode=*/true)) {
            out["error"] = error;
            std::cout << out.dump(2) << std::endl;
            const int code = slicer_cli::last_user_preset_report().code;
            return code != 0 ? code : CLI_ENVIRONMENT_ERROR;
        }
    } catch (const std::exception& e) {
        out["error"] = std::string("Loading the system presets failed: ") + e.what();
        std::cout << out.dump(2) << std::endl;
        return CLI_ENVIRONMENT_ERROR;
    }
    // --user-presets: what the import loaded, and the names a system preset
    // kept (the lists below take the loaded ones as they take system presets).
    if (slicer_cli::user_presets_given()) {
        const slicer_cli::UserPresetReport& report = slicer_cli::last_user_preset_report();
        out["user_presets"] = report.loaded;
        if (!report.clashes.empty()) out["user_preset_clashes"] = report.clashes;
        if (!report.duplicates.empty()) out["user_preset_duplicates"] = report.duplicates;
    }
    if (printer_name.empty()) {
        json printers = json::array();
        for (const Slic3r::Preset& p : bundle.printers)
            if (is_listed_preset(p)) {
                json entry{{"name", p.name},
                           {"printer_model", p.config.has("printer_model") ? p.config.opt_string("printer_model") : std::string()}};
                if (!p.is_system) entry["user"] = true;
                printers.push_back(entry);
            }
        out["printers"] = printers;
    } else {
#ifdef ENGINE_ORCA
        // An old printer name lists its current preset (apply_preset_renames);
        // the name is main's own argument, so it is rewritten in place.
        if (const std::string old = slicer_cli::rename_to_current(bundle.printers, const_cast<std::string&>(printer_name),
                                                      "printer", /*announce=*/false);
            !old.empty())
            out["renamed_from"] = old;
#endif
        // A user printer by the name a slice takes (an OrcaSlicer bundle's
        // printer loads as "<_local>/<bundle id>/<name>"), as resolve_named_presets does.
        {
            std::string no_process;
            std::vector<std::string> no_filaments;
            slicer_cli::user_preset_canonical_names(bundle, const_cast<std::string&>(printer_name), no_process, no_filaments);
        }
        const Slic3r::Preset* printer = bundle.printers.find_preset(printer_name, false);
        if (!printer || printer->name != printer_name || !is_listed_preset(*printer)) {
            out["error"] = "No printer preset named '" + printer_name + "'.";
            const std::string similar = near_preset_names(bundle.printers, printer_name);
            if (!similar.empty()) out["close_names"] = similar;
            std::cout << out.dump(2) << std::endl;
            return CLI_CONFIG_FILE_ERROR;
        }
        const PrinterPresetListing listing = list_printer_presets(bundle, *printer);
        out["printer"] = printer_name;
        out["default_process"] = listing.default_process;
        out["default_filaments"] = listing.default_filaments;
        out["defaults_replaced"] = listing.defaults_replaced;
        json processes = json::array(), filaments = json::array();
        for (const Slic3r::Preset* p : listing.processes) processes.push_back(p->name);
        for (const Slic3r::Preset* p : listing.filaments) filaments.push_back(p->name);
        out["processes"] = processes;
        out["filaments"] = filaments;
        out["default_bed_type"] = listing.default_bed_type;
    }
    std::cout << out.dump(2, ' ', false, json::error_handler_t::replace) << std::endl;
    return 0;
}

} // namespace slicer_cli
