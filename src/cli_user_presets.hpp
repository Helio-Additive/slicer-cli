#pragma once

#include <string>
#include <vector>
#include <nlohmann/json.hpp>

namespace Slic3r { class PresetBundle; class AppConfig; class DynamicPrintConfig; }

namespace slicer_cli {

/// --user-presets PATH (repeatable): preset files, desktop export archives and
/// folders of them. Set once after the command line is read; `argv0` finds
/// this engine's profiles.
void set_user_preset_inputs(const std::string& argv0, const std::vector<std::string>& paths);
bool user_presets_given();

/// The files the --user-presets inputs name: each path, and the preset files
/// inside each folder, every input on its own (one that cannot be used does
/// not hide the next). The run reads them, so no output may be written over
/// one (named_input_files and command_line_files).
std::vector<std::string> user_preset_files(const std::vector<std::string>& paths);
std::vector<std::string> user_preset_files();

/// What an import found. `loaded` holds {name, type, inherits, source} for each
/// user preset the engine loaded; `clashes` the user presets a system preset of
/// the same name kept out (the engine's rule: the system preset wins);
/// `duplicates` a second user preset of a name an earlier input already gave.
struct UserPresetReport {
    nlohmann::json loaded     = nlohmann::json::array();
    nlohmann::json clashes    = nlohmann::json::array();
    nlohmann::json duplicates = nlohmann::json::array();
    int            code = 0;   // the refusal of a failed import, with its sentence
    std::string    error;
};

/// Imports the --user-presets inputs into `bundle`, whose system presets are
/// loaded and whose data_dir is the run's staging folder, with the engine's
/// own import (PresetBundle::import_presets). False with `code` and `error`
/// (a sentence naming the file, the preset and what to change) when an input
/// cannot be used: a path that does not exist, a file kind this engine does
/// not import, a preset whose parent is neither a system preset nor another
/// user preset, or one the engine does not load.
bool import_user_presets(Slic3r::PresetBundle& bundle, Slic3r::AppConfig& app_config, UserPresetReport& report,
                         int& code, std::string& error);

/// The report of the last import (for the --list-presets document).
const UserPresetReport& last_user_preset_report();

/// Startup check of the --user-presets inputs: imports them once over this
/// engine's system presets and emits the events of the report. False with
/// `code` and `error` when an input is refused.
bool check_user_presets(int& code, std::string& error);

/// The full settings of the preset `name` of `type` ("machine", "process",
/// "filament") as the engine loads it, every parent applied: a system preset
/// (on OrcaSlicer also by a former name, find_preset2) or one --user-presets
/// gave. False when the engine knows no such preset.
bool preset_full_config(const std::string& type, const std::string& name, Slic3r::DynamicPrintConfig& out);

/// The names a run gives (--printer-preset, --process-preset,
/// --filament-preset) as the user presets the import loaded: OrcaSlicer loads a
/// bundle's preset under "<_local>/<bundle id>/<name>" (get_preset_canonical_name,
/// Preset.cpp 134-145 at f92a7c0), and the name the file states picks it. A
/// name a preset has as it is stays.
void user_preset_canonical_names(Slic3r::PresetBundle& bundle, std::string& printer, std::string& process,
                                 std::vector<std::string>& filaments);

/// The refusal for a settings file whose "inherits" names `parent`, a preset
/// that is neither in this engine's profiles nor among the --user-presets.
std::string missing_parent_sentence(const std::string& file, const std::string& preset, const std::string& parent);

} // namespace slicer_cli
