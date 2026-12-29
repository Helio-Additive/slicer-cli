// cli_command_line.cpp — see cli_command_line.hpp.
//
// The token walk is the official DynamicConfig::read_cli (Config.cpp 1660-1782
// at BambuStudio 5873b5f; 1591-1713 at OrcaSlicer 31f6803), done one token at
// a time so that a flag slicer-cli does not have refuses with its own name and
// the reason, instead of read_cli's bare "Invalid option". Every value is
// stored exactly the way read_cli stores it, into this engine's own
// DynamicPrintAndCLIConfig; CLI::setup's split into actions and transforms,
// its validate(true) and its defaults follow (BambuStudio.cpp 8338-8367,
// OrcaSlicer.cpp 7109-7138).
#include "cli_command_line.hpp"
#include "cli_user_presets.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#ifdef ENGINE_SNAPMAKER
#include <cstring>   // strcmp, for SNAPMAKER_ORCA_ALLOW_NEWER_FILE
#endif
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>

#include <boost/algorithm/string/predicate.hpp>

#include "libslic3r/Config.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Utils.hpp"

#include "cli_flag_support.hpp"
#include "cli_simplify.hpp"

namespace slicer_cli {
namespace {

// The engine this binary is built on, in the official app's own name.
#ifdef ENGINE_SNAPMAKER
const char* const kThisApp  = "Snapmaker Orca";
const char* const kOtherApp = "OrcaSlicer";
#elif defined(ENGINE_ORCA)
const char* const kThisApp  = "OrcaSlicer";
const char* const kOtherApp = "BambuStudio";
#else
const char* const kThisApp  = "BambuStudio";
const char* const kOtherApp = "OrcaSlicer";
#endif

// ── slicer-cli's own flags ───────────────────────────────────────────────
// Kept from before the official flags; an official flag of the same name
// takes precedence (the walk asks the official table first), so a legacy
// entry here only ever names a flag the official CLIs do not have.
enum class Legacy {
    Verbose, Output, Machine, Filament, Process, Config,
    Infill, Perimeters, Nozzle, Temp, BedTemp,
    Plate, Input, NoNormalizeLegacyGcode,
#ifdef ENGINE_SNAPMAKER
    AllowMixTemp,
#endif
    CalibMode, CalibStart, CalibEnd, CalibStep, CalibExtruderId, CalibNoNumbers,
    Layout, LayoutPlan, Progress,
    PrinterPreset, ProcessPreset, FilamentPreset, ListPresets, PresetsCatalog, ListSettings, Printer,
    AllowSubstitution, EngineInfo, LayerHeight, SingleInstance, ListFlags,
    Simplify, SimplifyRatio, SimplifyTriangles, SimplifyObjects, SimplifyKeepPaint,
    ProjectSettingsAsSaved, ReplaceFilament, UserPresets, NoPlatePictures,
};

struct LegacyFlag {
    const char* name;      // without leading dashes
    Legacy      id;
    bool        takes_value;
    const char* help_value;
    const char* help;
};

const std::vector<LegacyFlag>& legacy_flags() {
    static const std::vector<LegacyFlag> flags = {
        {"v",                         Legacy::Verbose,           false, "",        "Verbose engine log (same as --verbose)"},
        {"verbose",                   Legacy::Verbose,           false, "",        "Verbose engine log"},
        {"o",                         Legacy::Output,            true,  "FILE",    "Output G-code file for the default call (default: output.gcode)"},
        {"output",                    Legacy::Output,            true,  "FILE",    "Same as -o"},
        {"machine",                   Legacy::Machine,           true,  "FILE",    "Printer settings file (JSON)"},
        {"filament",                  Legacy::Filament,          true,  "FILE",    "Filament settings file (JSON)"},
        {"process",                   Legacy::Process,           true,  "FILE",    "Process settings file (JSON)"},
        {"config",                    Legacy::Config,            true,  "FILE",    "Settings bundle (JSON)"},
        {"layer-height",              Legacy::LayerHeight,       true,  "MM",      "Layer height (also the official setting flag of the same name)"},
        {"infill",                    Legacy::Infill,            true,  "PERCENT", "Sparse infill density 0-100 (sets sparse_infill_density)"},
        {"perimeters",                Legacy::Perimeters,        true,  "N",       "Wall count (sets wall_loops)"},
        {"nozzle",                    Legacy::Nozzle,            true,  "MM",      "Nozzle diameter (sets nozzle_diameter)"},
        {"temp",                      Legacy::Temp,              true,  "C",       "Nozzle temperature (sets nozzle_temperature)"},
        {"bed-temp",                  Legacy::BedTemp,           true,  "C",       "Bed temperature (sets bed_temperature)"},
        {"plate",                     Legacy::Plate,             true,  "N",       "Default call: slice only plate N of a 3MF (1-based)"},
        {"input",                     Legacy::Input,             true,  "FILE",    "Input file (layout modes; or the model file)"},
        {"no-normalize-legacy-gcode", Legacy::NoNormalizeLegacyGcode, false, "",   "Do not alias unbound legacy placeholders in custom G-code"},
        {"calib-mode",                Legacy::CalibMode,         true,  "MODE",    "Calibration test: temp_tower, retraction_tower, pressure_advance_line, pressure_advance_pattern, pressure_advance_tower"},
        {"calib-start",               Legacy::CalibStart,        true,  "N",       "Calibration sweep start"},
        {"calib-end",                 Legacy::CalibEnd,          true,  "N",       "Calibration sweep end"},
        {"calib-step",                Legacy::CalibStep,         true,  "N",       "Calibration sweep step (> 0)"},
        {"calib-extruder-id",         Legacy::CalibExtruderId,   true,  "N",       "Calibration extruder (default 0)"},
        {"calib-no-numbers",          Legacy::CalibNoNumbers,    false, "",        "No numeric labels (pressure_advance_line)"},
        {"layout",                    Legacy::Layout,            true,  "FILE",    "Headless arrange from an older JSON form"},
        {"layout-plan",               Legacy::LayoutPlan,        false, "",        "Headless arrange, versioned JSON contract (stdin or --input)"},
        {"progress",                  Legacy::Progress,          false, "",        "Progress events; on with --slice"},
        {"printer-preset",            Legacy::PrinterPreset,     true,  "NAME",    "Printer preset by name (system, or one --user-presets gives), every parent applied"},
        {"process-preset",            Legacy::ProcessPreset,     true,  "NAME",    "Process preset by name (system or user; default: the printer's)"},
        {"filament-preset",           Legacy::FilamentPreset,    true,  "NAME",    "Filament preset by name (system or user); repeat for more filaments"},
        {"user-presets",              Legacy::UserPresets,       true,  "PATH",    "User presets: a preset file, a desktop export archive or a folder of them; repeat for more. Picked by name with the *-preset flags"},
        {"list-presets",              Legacy::ListPresets,       false, "",        "This engine's system presets, and the --user-presets ones, as JSON"},
        {"presets-catalog",           Legacy::PresetsCatalog,    false, "",        "This engine's whole preset catalog as one JSON document: every printer, process and filament preset, and each printer's compatible presets and defaults"},
        {"list-settings",             Legacy::ListSettings,      false, "",        "This engine's settings as JSON"},
        {"list-flags",                Legacy::ListFlags,         false, "",        "This program's flags as JSON: what each does, what value it takes, which binaries take it"},
        {"printer",                   Legacy::Printer,           true,  "NAME",    "With --list-presets: only this printer's presets"},
        {"allow-substitution",        Legacy::AllowSubstitution, false, "",        "With --slice: slice a 3MF whose values this engine substitutes"},
        {"engine-info",               Legacy::EngineInfo,        true,  "FILE",    "What the file is and which engine binary fits it, as JSON"},
        {"single-instance",           Legacy::SingleInstance,    false, "",        "Accepted and ignored (the official app's one-window switch; commented out of its CLI)"},
        {"simplify",                  Legacy::Simplify,          true,  "LEVEL",   "Reduce every part's triangles like the desktop Simplify tool: extra-high, high, medium, low or extra-low detail"},
        {"simplify-ratio",            Legacy::SimplifyRatio,     true,  "PERCENT", "Simplify: remove this share of each part's triangles (0-100, exclusive), the tool's decimate ratio"},
        {"simplify-triangles",        Legacy::SimplifyTriangles, true,  "N",       "Simplify: reduce each part to about N triangles"},
        {"simplify-objects",          Legacy::SimplifyObjects,   true,  "IDS",     "Simplify only these objects, by the ids --engine-info lists (what --skip-objects takes); default: every object"},
        {"simplify-keep-paint",       Legacy::SimplifyKeepPaint, false, "",        "Simplify: carry painted colours, supports and seams onto the reduced mesh (slicer_cli, slicer_cli-orcaslicer)"},
        {"project-settings-as-saved", Legacy::ProjectSettingsAsSaved, false, "",   "Slice a project with the values saved in the file, as the official command line does; default: values the maker did not change come from this engine's presets, as the desktop app loads it"},
        {"replace-filament",          Legacy::ReplaceFilament,   true,  "FROM:TO", "Print the parts and paint of filament FROM with filament TO on every plate, as Bambu Studio's replace-filament does (numbers from 1); several as 5:2,6:3 or by repeating the flag"},
        {"no-plate-pictures",         Legacy::NoPlatePictures,   false, "",        "Draw no plate pictures: an exported project keeps only the pictures it came with that still show their plates, and the G-code has no thumbnail block (the official command lines always draw them)"},
#ifdef ENGINE_SNAPMAKER
        // Snapmaker Orca's engine has no allow_mix_temp setting (PrintConfig.cpp
        // at bac6fd5), so this build takes the desktop's temperature rule as its
        // own switch instead; the flag lifts it (desktop_pre_slice_blockers).
        {"allow-mix-temp",            Legacy::AllowMixTemp,      false, "",        "Slice a plate whose filaments mix high and low temperature materials"},
#endif
    };
    return flags;
}

const LegacyFlag* find_legacy(const std::string& name) {
    for (const LegacyFlag& f : legacy_flags())
        if (name == f.name)
            return &f;
    return nullptr;
}

// The official option table: CLI name -> key (read_cli's cache, Config.cpp 1663-1666).
const std::map<std::string, std::string>& official_names() {
    static const std::map<std::string, std::string> names = [] {
        std::map<std::string, std::string> out;
        Slic3r::DynamicPrintAndCLIConfig cfg;
        for (const auto& kv : cfg.def()->options)
            for (const std::string& t : kv.second.cli_args(kv.first))
                out[t] = kv.first;
#ifdef ENGINE_SNAPMAKER
        // The desktop's nozzle flow selector and its filament grouping dialog
        // write these two settings, and the engine keeps them off its own
        // command line (nocli, PrintConfig.cpp 4096-4122 at bac6fd5). Headless
        // they are the only way to say which nozzles are high flow and which
        // filaments use them (cli_snapmaker.cpp sync_filament_volume_types).
        out["nozzle-volume-type"]   = "nozzle_volume_type";
        out["filament-volume-type"] = "filament_volume_type";
#endif
        return out;
    }();
    return names;
}

bool is_cli_key(const std::string& key) {
    return Slic3r::cli_actions_config_def.has(key) || Slic3r::cli_transform_config_def.has(key) ||
           Slic3r::cli_misc_config_def.has(key);
}

std::string dashed(const std::string& key) {
    std::string out = key;
    std::replace(out.begin(), out.end(), '_', '-');
    return out;
}

bool parse_int_text(const std::string& text, int& out) {
    try {
        size_t pos = 0;
        const long v = std::stol(text, &pos);
        if (pos != text.size() || v < INT32_MIN || v > INT32_MAX)
            return false;
        out = int(v);
        return true;
    } catch (...) {
        return false;
    }
}

// Parse a numeric CLI argument, failing fast with usage instead of letting
// std::stod/std::stoi throw an uncaught exception (which would SIGABRT). Used by
// the --calib-* flags so a typo like `--calib-start abc` exits 1 cleanly.
bool parse_double_text(const std::string& text, double& out) {
    try {
        size_t pos = 0;
        out = std::stod(text, &pos);
        return pos == text.size();
    } catch (...) {
        return false;
    }
}

std::string join(const std::vector<std::string>& items, const char* sep) {
    std::string out;
    for (size_t i = 0; i < items.size(); ++i) {
        if (i) out += sep;
        out += items[i];
    }
    return out;
}

// Why a value did not take, in words a user can act on.
std::string bad_value_sentence(const std::string& flag, const Slic3r::ConfigOptionDef& def,
                               const std::string& value) {
    std::string s = "--" + flag + ": '" + value + "' is not a value " + kThisApp + " takes for this flag";
    if (!def.enum_values.empty())
        return s + "; use one of: " + join(def.enum_values, ", ");
    switch (def.type) {
    case Slic3r::coInt:
    case Slic3r::coInts:     return s + "; it takes a whole number" + (def.type == Slic3r::coInts ? "s, comma separated" : "");
    case Slic3r::coFloat:
    case Slic3r::coFloats:   return s + "; it takes a number" + std::string(def.type == Slic3r::coFloats ? "s, comma separated" : "");
    case Slic3r::coPercent:
    case Slic3r::coPercents: return s + "; it takes a percentage such as 15%";
    case Slic3r::coFloatOrPercent:
    case Slic3r::coFloatsOrPercents: return s + "; it takes a number or a percentage";
    case Slic3r::coBool:
    case Slic3r::coBools:    return s + "; it takes 1 or 0";
    case Slic3r::coPoint:
    case Slic3r::coPoints:   return s + "; it takes points as XxY";
    default:                 return s;
    }
}

// read_cli's store step (Config.cpp 1741-1779 at 5873b5f), returning false
// where read_cli would print "Invalid value" (and, stricter, where a vector
// or bool value does not parse, which read_cli would store half-read).
bool store_official(Slic3r::DynamicPrintAndCLIConfig& cfg, const std::string& opt_key,
                    const std::string& value, std::vector<std::string>& order) {
    const bool existing = cfg.has(opt_key);
    if (!existing)
        order.push_back(opt_key);
    Slic3r::ConfigOption* opt_base = cfg.option(opt_key, true);
    auto* opt_vector = opt_base->is_vector() ? static_cast<Slic3r::ConfigOptionVectorBase*>(opt_base) : nullptr;
    if (opt_vector) {
        if (!existing)
            opt_vector->clear();
        if (opt_base->type() == Slic3r::coBools && value.empty()) {
            static_cast<Slic3r::ConfigOptionBools*>(opt_base)->values.push_back(true);
            return true;
        }
        // Enum vectors need the key's map; set_deserialize_nothrow carries it.
        if (opt_base->type() == Slic3r::coEnums) {
            if (existing) {
                // Repeated enum-vector flag: append like read_cli.
                Slic3r::ConfigSubstitutionContext ctx(Slic3r::ForwardCompatibilitySubstitutionRule::Disable);
                return cfg.set_deserialize_nothrow(opt_key, value, ctx, true);
            }
            Slic3r::ConfigSubstitutionContext ctx(Slic3r::ForwardCompatibilitySubstitutionRule::Disable);
            return cfg.set_deserialize_nothrow(opt_key, value, ctx, false);
        }
        return opt_vector->deserialize(value, true);
    }
    if (opt_base->type() == Slic3r::coBool) {
        if (value.empty()) {
            static_cast<Slic3r::ConfigOptionBool*>(opt_base)->value = true;
            return true;
        }
        return opt_base->deserialize(value);
    }
    if (opt_base->type() == Slic3r::coString) {
        static_cast<Slic3r::ConfigOptionString*>(opt_base)->value = value;
        return true;
    }
    Slic3r::ConfigSubstitutionContext context(Slic3r::ForwardCompatibilitySubstitutionRule::Disable);
    return cfg.set_deserialize_nothrow(opt_key, value, context, false);
}

ParseRefusal refuse(const std::string& message) {
    ParseRefusal r;
    r.code    = CLI_INVALID_PARAMS;
    r.message = message;
    return r;
}

// The number refusals slicer-cli's own flags and --slice/--arrange have
// always given (sentence, usage, exit 1).
ParseRefusal refuse_number(const std::string& flag, const std::string& value, bool whole) {
    ParseRefusal r = refuse(flag + (whole ? " expects an integer, got '" : " expects a number, got '") + value + "'");
    r.with_usage = true;
    return r;
}

} // namespace

const std::vector<FileOption>& file_options() {
    // The official flags whose value is a file of the run's to read: the
    // settings it merges (Config.cpp load_settings/load_filaments, the
    // "uptodate" pair and downward_settings), the assemble list it builds the
    // plates from, and the per-layer custom G-codes it loads. The options
    // holding a list of files keep several.
    static const std::vector<FileOption> options = {
        {"load_settings", true}, {"load_filaments", true}, {"uptodate_settings", true},
        {"uptodate_filaments", true}, {"downward_settings", true},
        {"load_assemble_list", false}, {"load_custom_gcodes", false},
#ifndef ENGINE_ORCA
        // --import-positions (BambuStudio.cpp 1949 at 7aff212).
        {"import_positions", false},
#endif
    };
    return options;
}

namespace {

/// The file_options entry of the official flag `key`, or nullptr.
const FileOption* file_option(const std::string& key) {
    for (const FileOption& option : file_options())
        if (key == option.key)
            return &option;
    return nullptr;
}

/// How slicer-cli's own flag reads a file, for the walk below.
enum class FileRole { None, Model, Named };

FileRole legacy_file_role(Legacy id) {
    switch (id) {
    case Legacy::Input:      return FileRole::Model;   // a positional model file (or --layout-plan's JSON)
    case Legacy::Machine:
    case Legacy::Filament:
    case Legacy::Process:
    case Legacy::Config:
    case Legacy::Layout:
    case Legacy::UserPresets:
    case Legacy::EngineInfo: return FileRole::Named;
    default:                 return FileRole::None;
    }
}

} // namespace

CommandLineFiles command_line_files(const std::vector<std::string>& words) {
    CommandLineFiles out;
    Slic3r::DynamicPrintAndCLIConfig cfg;
    const auto& names = official_names();
    bool parse_options = true;
    for (size_t i = 0; i < words.size(); ++i) {
        const std::string& word = words[i];
        if (!parse_options || !boost::starts_with(word, "-") || word == "-") {
            out.models.push_back(word);
            continue;
        }
        if (word == "--") {
            parse_options = false;
            continue;
        }
        std::string token = word.substr(boost::starts_with(word, "--") ? 2 : 1);
        std::string value;
        bool inline_value = false;
        if (const size_t eq = token.find('='); eq != std::string::npos) {
            value = token.substr(eq + 1);
            token.erase(eq);
            inline_value = true;
        }
        FileRole role = FileRole::None;
        bool takes_value = false;
        bool file_list = false;
        bool user_presets = false;
        if (const auto it = names.find(token); it != names.end()) {
            const FileOption* option = file_option(it->second);
            role = option != nullptr ? FileRole::Named : FileRole::None;
            file_list = option != nullptr && option->vector;
            const Slic3r::ConfigOptionDef& def = cfg.def()->options.at(it->second);
            takes_value = def.type != Slic3r::coBool && def.type != Slic3r::coBools;
        } else if (const LegacyFlag* lf = find_legacy(token)) {
            role = legacy_file_role(lf->id);
            takes_value = lf->takes_value;
            user_presets = lf->id == Legacy::UserPresets;
        }
        if (!takes_value)
            continue;
        if (!inline_value) {
            if (i + 1 >= words.size())
                continue;
            value = words[++i];
        }
        if (value.empty())
            continue;
        if (role == FileRole::Model) {
            out.models.push_back(value);
        } else if (role == FileRole::Named && file_list) {
            // A list of files is split the way the option itself reads it
            // (ConfigOptionStrings::deserialize), so each file is named.
            Slic3r::ConfigOptionStrings files;
            files.deserialize(value);
            for (const std::string& file : files.values)
                if (!file.empty()) out.named.push_back(file);
        } else if (user_presets) {
            // A folder's preset files too: the run reads them.
            for (std::string& file : user_preset_files({value}))
                out.named.push_back(std::move(file));
        } else if (role == FileRole::Named) {
            out.named.push_back(value);
        }
    }
    return out;
}

bool gcode_timing_requested(int argc, char** argv) {
    Slic3r::DynamicPrintAndCLIConfig cfg;
    const auto& names = official_names();
    bool parse_options = true;
    for (int i = 1; i < argc; ++i) {
        std::string token = argv[i];
        if (!parse_options || !boost::starts_with(token, "-") || token == "-")
            continue;
        if (token == "--") {
            parse_options = false;
            continue;
        }
        token.erase(token.begin(), token.begin() + (boost::starts_with(token, "--") ? 2 : 1));
        bool inline_value = false;
        if (const size_t eq = token.find('='); eq != std::string::npos) {
            token.erase(eq);
            inline_value = true;
        }
        if (token == "gcode-timing")
            return true;

        bool takes_value = false;
        if (const auto it = names.find(token); it != names.end()) {
            const Slic3r::ConfigOptionDef& def = cfg.def()->options.at(it->second);
            takes_value = def.type != Slic3r::coBool && def.type != Slic3r::coBools;
        } else if (const LegacyFlag* lf = find_legacy(token)) {
            takes_value = lf->takes_value;
        }
        if (takes_value && !inline_value && i + 1 < argc)
            ++i;
    }
    return false;
}

static void read_refusal_output_options(int argc, char** argv, CliOptions& o,
        Slic3r::DynamicPrintAndCLIConfig& cfg, const std::map<std::string, std::string>& names) {
    // First pass for the two values a refusal needs: --slice (write
    // result.json) and --outputdir (where), read before any refusal. The
    // tokens are read as the parse below reads them: nothing after "--" is
    // a flag, and a flag that takes a value (an official non-bool option, a
    // slicer-cli flag with a value) consumes the next token unless it has an
    // inline =value, so a value spelled like a flag is never read as one.
    for (int i = 1; i < argc; ++i) {
        std::string t = argv[i];
        if (t == "--")
            break;
        if (!boost::starts_with(t, "-") || t == "-")
            continue;
        t.erase(t.begin(), t.begin() + (boost::starts_with(t, "--") ? 2 : 1));
        std::string v;
        bool inline_value = false;
        const size_t eq = t.find('=');
        if (eq != std::string::npos) { v = t.substr(eq + 1); t.erase(eq); inline_value = true; }
        std::string opt_key;
        bool takes_value = false;
        if (const auto it = names.find(t); it != names.end()) {
            opt_key = it->second;
            const Slic3r::ConfigOptionDef& def = cfg.def()->options.at(opt_key);
            takes_value = def.type != Slic3r::coBool && def.type != Slic3r::coBools;
        } else if (const LegacyFlag* lf = find_legacy(t)) {
            takes_value = lf->takes_value;
        }
        if (takes_value && !inline_value && i + 1 < argc)
            v = argv[++i];
        if (opt_key == "slice") {
            o.slice_given = true;
            int n = 0;
            if (parse_int_text(v, n)) { o.slice_mode = true; o.slice_plate = n; }
        } else if (opt_key == "outputdir") {
            o.outputdir = v;
        }
    }
}

static bool apply_legacy_flag(CliOptions& o, ModeArgs& m, ParseRefusal& refusal,
        std::vector<std::string>& positional, std::string& value, const LegacyFlag* lf,
        bool has_inline_value, const std::string& token) {
    switch (lf->id) {
    case Legacy::Verbose:   o.verbose = true; break;
    case Legacy::Output:    o.output_file = value; break;
    case Legacy::Machine:   o.machine_config = value; break;
    case Legacy::Filament:  o.filament_config = value; break;
    case Legacy::Process:   o.process_config = value; break;
    case Legacy::Config:    o.bundle_config = value; break;
    case Legacy::LayerHeight: o.overrides["layer_height"] = value; break;
    case Legacy::Infill:    o.overrides["fill_density"] = value; break;
    case Legacy::Perimeters: o.overrides["perimeters"] = value; break;
    case Legacy::Nozzle:    o.overrides["nozzle_diameter"] = value; break;
    case Legacy::Temp:      o.overrides["nozzle_temperature"] = value; break;
    case Legacy::BedTemp:   o.overrides["bed_temperature"] = value; break;
    case Legacy::Plate:
        if (!parse_int_text(value, o.plate_id) || o.plate_id < 0) {
            refusal = refuse("--plate: '" + value + "' is not a plate number; "
                             "give 0 for every plate, or a plate number");
            return false;
        }
        break;
    case Legacy::Input:     positional.insert(positional.begin(), value); break;
    case Legacy::NoNormalizeLegacyGcode: o.normalize_legacy_gcode = false; break;
#ifdef ENGINE_SNAPMAKER
    case Legacy::AllowMixTemp:
        // Read as the other builds read their own allow_mix_temp, a
        // bool option: bare or =1 lifts the refusal, =0 keeps it.
        if (!has_inline_value || value == "1")
            o.allow_mix_temp = true;
        else if (value == "0")
            o.allow_mix_temp = false;
        else {
            refusal = refuse("--allow-mix-temp takes =0 or =1, not '" + value + "'");
            return false;
        }
        break;
#endif
    case Legacy::CalibMode: m.calib.mode = value; break;
    case Legacy::CalibStart:
    case Legacy::CalibEnd:
    case Legacy::CalibStep: {
        double d = 0;
        if (!parse_double_text(value, d)) {
            refusal = refuse_number("--" + token, value, false);
            return false;
        }
        if (lf->id == Legacy::CalibStart) { m.calib.start = d; m.calib.has_start = true; }
        if (lf->id == Legacy::CalibEnd)   { m.calib.end = d;   m.calib.has_end = true; }
        if (lf->id == Legacy::CalibStep)  { m.calib.step = d;  m.calib.has_step = true; }
        break;
    }
    case Legacy::CalibExtruderId:
        if (!parse_int_text(value, m.calib.extruder_id)) {
            refusal = refuse_number("--calib-extruder-id", value, true);
            return false;
        }
        break;
    case Legacy::CalibNoNumbers: m.calib.print_numbers = false; break;
    case Legacy::Layout:     m.layout_json_file = value; break;
    case Legacy::LayoutPlan: m.layout_plan_mode = true; break;
    case Legacy::Progress:   o.progress = true; break;
    case Legacy::PrinterPreset:  o.printer_preset = value; break;
    case Legacy::ProcessPreset:  o.process_preset = value; break;
    case Legacy::FilamentPreset: o.filament_presets.push_back(value); break;
    case Legacy::UserPresets:    o.user_presets.push_back(value); break;
    case Legacy::ListPresets:    m.list_presets = true; break;
    case Legacy::PresetsCatalog: m.presets_catalog = true; break;
    case Legacy::ListSettings:   m.list_settings = true; break;
    case Legacy::ListFlags:      m.list_flags = true; break;
    case Legacy::Printer:        m.list_printer = value; break;
    case Legacy::AllowSubstitution: o.allow_substitution = true; break;
    case Legacy::EngineInfo:     m.engine_info_file = value; break;
    case Legacy::SingleInstance: break;
    case Legacy::Simplify: {
        // The dialog's five detail levels (GLGizmoSimplify.cpp 301-307 at 56a57d0).
        static const char* const levels[] = {"extra-high", "high", "medium", "low", "extra-low"};
        if (std::find(std::begin(levels), std::end(levels), value) == std::end(levels)) {
            refusal = refuse("--simplify expects one of extra-high, high, medium, low, extra-low, got '" +
                             value + "'");
            return false;
        }
        o.simplify.level = value;
        break;
    }
    case Legacy::SimplifyRatio: {
        double d = 0;
        if (!parse_double_text(value, d)) {
            refusal = refuse_number("--simplify-ratio", value, false);
            return false;
        }
        // 0 keeps every triangle and 100 keeps none (fix_count_by_ratio,
        // GLGizmoSimplify.cpp 859-867 at 56a57d0): neither is a reduction.
        // std::stod also reads "nan" and "inf": not percents either.
        if (!std::isfinite(d) || d <= 0. || d >= 100.) {
            refusal = refuse("--simplify-ratio expects a percent above 0 and below 100, got '" + value + "'");
            return false;
        }
        o.simplify.ratio = d;
        break;
    }
    case Legacy::SimplifyTriangles: {
        int n = 0;
        if (!parse_int_text(value, n)) {
            refusal = refuse_number("--simplify-triangles", value, true);
            return false;
        }
        if (n < 1) {
            refusal = refuse("--simplify-triangles expects a count of at least 1, got '" + value + "'");
            return false;
        }
        o.simplify.triangles = n;
        break;
    }
    case Legacy::SimplifyObjects: {
        // "3,5,10": the form --skip-objects takes.
        std::vector<int> ids;
        std::stringstream list(value);
        std::string item;
        bool ok = !value.empty();
        while (ok && std::getline(list, item, ',')) {
            int id = 0;
            ok = parse_int_text(item, id);
            if (ok)
                ids.push_back(id);
        }
        if (!ok) {
            refusal = refuse("--simplify-objects expects object ids separated by commas, like 3,5,10, got '" +
                             value + "'");
            return false;
        }
        o.simplify.objects       = ids;
        o.simplify.objects_given = true;
        break;
    }
    case Legacy::SimplifyKeepPaint: o.simplify.keep_paint = true; break;
    case Legacy::ProjectSettingsAsSaved: o.project_settings_as_saved = true; break;
    case Legacy::NoPlatePictures: o.no_plate_pictures = true; break;
    case Legacy::ReplaceFilament: {
        // "5:2" or "5:2,6:3".
        std::stringstream list(value);
        std::string item;
        bool ok = !value.empty();
        while (ok && std::getline(list, item, ',')) {
            const size_t colon = item.find(':');
            int from = 0, to = 0;
            ok = colon != std::string::npos && parse_int_text(item.substr(0, colon), from) &&
                 parse_int_text(item.substr(colon + 1), to) && from >= 1 && to >= 1 && from != to;
            if (ok)
                o.replace_filaments.emplace_back(from, to);
        }
        if (!ok) {
            refusal = refuse("--replace-filament expects two different filament numbers from 1 as FROM:TO, like 5:2 "
                             "(several: 5:2,6:3), got '" + value + "'");
            return false;
        }
        break;
    }
    }
    return true;
}

static bool parse_option_tokens(int argc, char** argv, CliOptions& o, ModeArgs& m, ParseRefusal& refusal,
        Slic3r::DynamicPrintAndCLIConfig& cfg, const std::map<std::string, std::string>& names,
        std::vector<std::string>& order, std::vector<std::string>& positional) {
    bool parse_options = true;
    for (int i = 1; i < argc; ++i) {
        std::string token = argv[i];
        if (!parse_options || !boost::starts_with(token, "-") || token == "-") {
            positional.push_back(token);
            continue;
        }
#ifdef __APPLE__
        if (boost::starts_with(token, "-psn_"))
            continue;   // read_cli, Config.cpp 1676-1681
#endif
        if (token == "--") {
            parse_options = false;
            continue;
        }
        const std::string as_typed = token;
        token.erase(token.begin(), token.begin() + (boost::starts_with(token, "--") ? 2 : 1));
        std::string value;
        bool has_inline_value = false;
        {
            const size_t eq = token.find('=');
            if (eq != std::string::npos) {
                value = token.substr(eq + 1);
                token.erase(eq);
                has_inline_value = true;
            }
        }

        // 1. An official flag of this binary.
        auto it = names.find(token);
        if (it != names.end()) {
            const std::string& opt_key = it->second;
            const Slic3r::ConfigOptionDef& def = cfg.def()->options.at(opt_key);
            if (!has_inline_value && def.type != Slic3r::coBool && def.type != Slic3r::coBools) {
                if (i == argc - 1) {
                    refusal = refuse("--" + token + " needs a value");
                    return false;
                }
                value = argv[++i];
            }
            const std::string why = official_flag_refusal(opt_key);
            if (!why.empty()) {
                refusal = refuse(why);
                return false;
            }
            int whole = 0;
            if ((opt_key == "slice" || opt_key == "arrange") && !parse_int_text(value, whole)) {
                refusal = refuse_number("--" + token, value, true);
                return false;
            }
            if (!store_official(cfg, opt_key, value, order)) {
                refusal = refuse(bad_value_sentence(token, def, value));
                return false;
            }
            // An enum value the engine's key map knows but does not list as a
            // choice ("Default Plate" for curr_bed_type, btDefault: a plate's
            // "same as the project" marker, PrintConfig.cpp 437-445 at 5873b5f,
            // 467-475 at 31f6803) is not a value for the setting itself; the
            // slice crashes on it. Only the listed values are taken.
            // filament_map_mode's "Auto For Quality" is a mode of its own
            // that the engine's list leaves out at v02.09.01.70 (PrintConfig.cpp
            // 918 against 3035-3039): Bambu Studio's "Quality Mode"
            // (FilamentMapDialog.cpp 99, 111), checked against the printer when
            // the plate is set up (cli_nozzle_options.cpp).
            if (def.type == Slic3r::coEnum && !def.enum_values.empty()) {
                const std::string stored = cfg.option(opt_key)->serialize();
                const bool quality_mode = opt_key == "filament_map_mode" && stored == "Auto For Quality";
                if (!quality_mode &&
                    std::find(def.enum_values.begin(), def.enum_values.end(), stored) == def.enum_values.end()) {
                    refusal = refuse(bad_value_sentence(token, def, value));
                    return false;
                }
            }
            continue;
        }

        // 2. slicer-cli's own flag.
        if (const LegacyFlag* lf = find_legacy(token)) {
            if (lf->takes_value && !has_inline_value) {
                if (i == argc - 1) {
                    refusal = refuse("--" + token + " needs a value");
                    return false;
                }
                value = argv[++i];
            }
            if (!apply_legacy_flag(o, m, refusal, positional, value, lf, has_inline_value, token))
                return false;
            continue;
        }

        // 3. Known names that are not flags of this binary: say which.
        const std::string why = foreign_flag_refusal(token);
        refusal = refuse(!why.empty() ? why
            : as_typed + " is not a flag of this binary and not a setting of its " + kThisApp +
              " engine; run --help for the flags");
        return false;
    }
    return true;
}

static bool finish_parsed_options(CliOptions& o, ModeArgs& m, ParseRefusal& refusal,
        Slic3r::DynamicPrintAndCLIConfig& cfg, const std::vector<std::string>& order,
        const std::vector<std::string>& positional) {
    // CLI::setup: actions and transforms in command-line order (BambuStudio.cpp 8346-8351).
    for (const std::string& key : order) {
        o.given.insert(key);
        if (Slic3r::cli_actions_config_def.has(key))
            o.actions.push_back(key);
        else if (Slic3r::cli_transform_config_def.has(key))
            o.transforms.push_back(key);
    }

    // CLI::setup validates the given values as a full print config (8354, 8362-8367).
    {
        std::map<std::string, std::string> validity = cfg.validate(true);
        if (!validity.empty()) {
            std::string msg = "Params in command line error:";
            for (const auto& kv : validity)
                msg += " " + kv.first + ": " + kv.second + ";";
            msg.pop_back();
            refusal = refuse(msg);
            return false;
        }
    }
    // ... then every CLI key at its default (8357-8359).
    for (const Slic3r::t_optiondef_map* options : {&Slic3r::cli_actions_config_def.options,
                                                   &Slic3r::cli_transform_config_def.options,
                                                   &Slic3r::cli_misc_config_def.options})
        for (const auto& optdef : *options)
            cfg.option(optdef.first, true);

    // m_extra_config: every print setting given (BambuStudio.cpp 1563-1564,
    // OrcaSlicer.cpp 1384-1385).
    o.extra_config.apply(cfg, true);
#ifdef ENGINE_SNAPMAKER
    // Snapmaker's normalize_fdm reads nozzle_diameter whenever
    // wipe_tower_filament is set (references/SnapmakerOrca/src/libslic3r/PrintConfig.cpp:7892-7897
    // at bac6fd5), so --wipe-tower-filament alone would crash; the value is
    // held out of that one call (see load_config_file, cli_load_settings.cpp).
    {
        std::unique_ptr<Slic3r::ConfigOption> held;
        if (o.extra_config.has("wipe_tower_filament") && !o.extra_config.has("nozzle_diameter")) {
            held.reset(o.extra_config.option("wipe_tower_filament")->clone());
            o.extra_config.erase("wipe_tower_filament");
        }
        o.extra_config.normalize_fdm();
        if (held)
            o.extra_config.set_key_value("wipe_tower_filament", held.release());
    }
#else
    o.extra_config.normalize_fdm();
#endif
    if (const std::string why = extra_config_refusal(o.extra_config); !why.empty()) {
        refusal = refuse(why);
        return false;
    }

    // The official flags slicer-cli keeps in its own fields.
    o.input_files = positional;
    o.input_file  = positional.empty() ? std::string() : positional.front();
    if (o.given_flag("slice")) {
        o.slice_mode  = true;
        o.slice_plate = cfg.opt_int("slice");
        if (o.slice_plate < 0) {
            refusal = refuse("--slice expects 0 (every plate) or a plate number");
            refusal.with_usage = true;
            return false;
        }
    } else {
        o.slice_mode = false;
    }
    // Only what was given: some CLI definitions carry a default value
    // (export_3mf's is "output.3mf") that means nothing until the flag is used.
    o.outputdir        = o.given_flag("outputdir") ? cfg.opt_string("outputdir") : std::string();
    o.export_3mf       = o.given_flag("export_3mf") ? cfg.opt_string("export_3mf") : std::string();
    o.allow_newer_file = o.given_flag("allow_newer_file") && cfg.opt_bool("allow_newer_file");
#ifdef ENGINE_SNAPMAKER
    // Snapmaker's CLI also takes the flag from the environment: any value but
    // empty or "0" turns it on, with this warning
    // (references/SnapmakerOrca/src/Snapmaker_Orca.cpp:1274-1279 at bac6fd5).
    if (const char* allow_newer_env = std::getenv("SNAPMAKER_ORCA_ALLOW_NEWER_FILE");
        allow_newer_env != nullptr && *allow_newer_env != '\0' && std::strcmp(allow_newer_env, "0") != 0) {
        std::cerr << "Forcing CLI newer-file compatibility from SNAPMAKER_ORCA_ALLOW_NEWER_FILE\n";
        o.allow_newer_file = true;
    }
#endif
    if (o.given_flag("arrange"))
        o.arrange = cfg.opt_int("arrange");
    if (o.given_flag("help"))
        m.help = true;
    if (o.given_flag("debug") && cfg.opt_int("debug") >= 4)
        o.verbose = true;

    // metadata_name and metadata_value pair up (BambuStudio.cpp 1691-1699).
    if (cfg.option<Slic3r::ConfigOptionStrings>("metadata_name")->values.size() !=
        cfg.option<Slic3r::ConfigOptionStrings>("metadata_value")->values.size()) {
        refusal = refuse("--metadata-name and --metadata-value must come in pairs");
        return false;
    }
    return true;
}

bool parse_command_line(int argc, char** argv, CliOptions& o, ModeArgs& m, ParseRefusal& refusal) {
    o.argv0 = argc > 0 ? argv[0] : "slicer_cli";
    Slic3r::DynamicPrintAndCLIConfig& cfg = o.cli;
    const auto& names = official_names();
    std::vector<std::string> order;
    std::vector<std::string> positional;

    read_refusal_output_options(argc, argv, o, cfg, names);

    if (!parse_option_tokens(argc, argv, o, m, refusal, cfg, names, order, positional))
        return false;

    return finish_parsed_options(o, m, refusal, cfg, order, positional);
}

namespace {
// One flag line: the flag in a 34-wide column, or on its own line when wider.
void help_row(std::ostream& out, const std::string& lhs, std::string text) {
    for (char& c : text)
        if (c == '\n') c = ' ';
    while (!text.empty() && text.back() == ' ')
        text.pop_back();
    if (lhs.size() < 34)
        out << "  " << std::left << std::setw(34) << lhs << text << "\n";
    else
        out << "  " << lhs << "\n" << std::string(36, ' ') << text << "\n";
}
} // namespace

void print_help(std::ostream& out, const char* prog) {
    out << "Usage: " << prog << " [OPTIONS] [model files: .3mf .stl .obj .amf .step .stp"
#ifndef ENGINE_ORCA
        << " .glb .gltf .fbx"
#else
        << " .svg"
#endif
        << " ...]\n"
        << "\nEngine of this binary: " << kThisApp << ". The other slicer-cli binary runs " << kOtherApp << ".\n"
        << "\nThe default call:\n"
        << "  " << prog << " model.3mf --plate 1 -o plate1.gcode\n"
        << "The official call:\n"
        << "  " << prog << " model.3mf --slice 1 --outputdir out\n";

    out << "\nFlags that share a name with Bambu Studio's or OrcaSlicer's own command line behave the same way.\n"
        << "\"Works in\" names the binaries that take the flag: slicer_cli runs the Bambu Studio engine,\n"
        << "slicer_cli-orcaslicer the OrcaSlicer engine.\n";
#ifdef ENGINE_SNAPMAKER
    out << "This binary, slicer_cli-snapmaker, runs the Snapmaker Orca engine.\n";
#endif

    out << "\n=== Files, presets and modes ===\n";
    help_row(out, "--gcode-timing ORIGINAL OPTIMIZED",
             "Import existing G-code files and report native normal-mode estimates as JSON; never slice or rewrite.");
#ifdef ENGINE_ORCA
    help_row(out, "--printer-vendor-bbl true|false",
             "Required with --gcode-timing: the original printer preset's BBL-vendor context.");
#endif
    for (const auto& f : legacy_flags()) {
        if (official_names().count(f.name)) continue;   // listed with the shared names below
        std::string lhs = (std::string(f.name).size() == 1 ? "-" : "--") + std::string(f.name);
        if (f.takes_value) lhs += std::string(" ") + f.help_value;
#ifdef ENGINE_SNAPMAKER
        // A flag only this build defines works in this build alone; the shared
        // ones work in slicer_cli as well.
        const std::string works_in_label = all_binaries_label();
        help_row(out, lhs, std::string(f.help) + "  [works in: " + works_in_label + "]");
#else
        help_row(out, lhs, std::string(f.help) + "  [works in: " + all_binaries_label() + "]");
#endif
    }

    out << "\n=== Slicing, transforms and exports ===\n";
    for (const Slic3r::ConfigDef* d : {static_cast<const Slic3r::ConfigDef*>(&Slic3r::cli_misc_config_def),
                                       static_cast<const Slic3r::ConfigDef*>(&Slic3r::cli_transform_config_def),
                                       static_cast<const Slic3r::ConfigDef*>(&Slic3r::cli_actions_config_def)}) {
        for (const auto& kv : d->options) {
            const auto& def = kv.second;
            std::vector<std::string> args = def.cli_args(kv.first);
            if (args.empty()) continue;
            std::string lhs;
            for (const auto& a : args) lhs += (lhs.empty() ? "" : "|") + std::string(a.size() == 1 ? "-" : "--") + a;
            if (!def.cli_params.empty()) lhs += " " + def.cli_params;
            const std::string why = official_flag_refusal(kv.first);
            std::string text = def.tooltip + "  [works in: " + works_in(kv.first) + "]";
            if (!why.empty())
                text += "  [not supported: refuses with the reason]";
            else if (kv.first == "datadir")
                text += "  [accepted; no effect: slicer-cli keeps no settings between runs]";
            help_row(out, lhs, text);
        }
    }
    for (const std::string& name : other_engine_only_flags())
        help_row(out, "--" + name, "[works in: slicer_cli only (Bambu Studio engine)]");
    {
        std::vector<std::string> shared;
        for (const auto& f : legacy_flags())
            if (official_names().count(f.name))
                shared.push_back(std::string("--") + f.name);
        if (!shared.empty())
            out << "  Also: " << join(shared, ", ") << " (a setting flag, see below).\n";
    }

    out << "\n=== Every print setting ===\n"
        << "  Any setting of this binary's engine is a flag: --<setting-key with dashes> VALUE,\n"
        << "  for example --curr-bed-type \"Textured PEI Plate\" or --sparse-infill-density 15%.\n"
        << "  These win over the file's and the presets' values, for every plate.\n";
    {
        const Slic3r::ConfigOptionDef* bed = Slic3r::print_config_def.get("curr_bed_type");
        if (bed)
            out << "  --curr-bed-type values: " << join(bed->enum_values, ", ") << "\n";
    }
#ifdef ENGINE_SNAPMAKER
    out << "  --nozzle-volume-type standard|high_flow[,...]: the flow type of each extruder's nozzle, as the\n"
        << "  desktop's nozzle selector sets it. --filament-volume-type standard|high_flow[,...]: with standard\n"
        << "  and high-flow nozzles mixed, the nozzle type each filament prints with (the desktop's filament\n"
        << "  grouping dialog). A filament that cannot print with a high-flow nozzle is refused.\n";
#endif
#ifndef ENGINE_SNAPMAKER
    out << "  --filament-map 1[,2...]: printers with a left and a right extruder (H2D, H2C, X2D): the one\n"
        << "  each filament prints with, one value per filament (1 = left, 2 = right); sets\n"
        << "  filament_map_mode to Manual. result.json reports each plate's filament_maps either way.\n"
        << "  --filament-map-mode, --nozzle-volume-type"
#ifndef ENGINE_ORCA
        << ", --filament-volume-map, --filament-nozzle-map and the\n"
        << "  nozzle rack (--extruder-nozzle-count, --extruder-nozzle-volume-type, --extruder-nozzle-diameter,\n"
        << "  --ams-nozzle-idx) are taken as the official command line takes them"
#else
        << " are taken as the official command line takes them"
#endif
        << "; docs/cli-reference.md,\n  \"Nozzles and filament grouping\".\n";
#endif
    out << "\nPrint settings priorities:\n"
        << "\t1) setting values from the command line (highest priority)\n"
        << "\t2) setting values loaded with --load-settings and --load-filaments\n"
        << "\t3) setting values loaded from 3mf (lowest priority)\n";
}


std::vector<OwnFlag> own_flags() {
    std::vector<OwnFlag> out;
    for (const LegacyFlag& f : legacy_flags()) {
        // Every own flag works in every binary but the one the Snapmaker
        // build refuses (cli_simplify.cpp: its engine cannot carry paint).
        const bool keep_paint = f.id == Legacy::SimplifyKeepPaint;
        const std::string works = keep_paint ? "slicer_cli and slicer_cli-orcaslicer" : all_binaries_label();
        out.push_back(OwnFlag{f.name, f.takes_value, f.help_value, f.help, works,
                              keep_paint ? simplify_keep_paint_refusal() : std::string()});
    }
    return out;
}

bool is_official_flag_name(const std::string& name) {
    return official_names().count(name) != 0;
}

} // namespace slicer_cli
