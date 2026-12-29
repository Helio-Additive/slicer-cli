#pragma once

#include <string>
#include "libslic3r/PrintConfig.hpp"
#include <boost/filesystem/path.hpp>

struct CliOptions;
namespace Slic3r { class DynamicPrintConfig; class Model; }
namespace Slic3r { class PresetBundle; class Preset; class ConfigBase; }

#include "libslic3r/Model.hpp"

namespace slicer_cli {

struct CliRunContext;
boost::filesystem::path this_engine_profiles_dir(const std::string& argv0);
void apply_file_inherits(const std::string& argv0, const std::string& file, const char* kind,
                                Slic3r::DynamicPrintConfig& config, bool verbose);
/// The refusal for a settings file (--machine, --process, --filament,
/// --config) whose "inherits" names a preset neither this engine's profiles
/// nor --user-presets hold; empty when the parent is known or none is named.
std::string refuse_unknown_parent(const std::string& argv0, const std::string& file, const char* kind);
std::string config_id_text(const Slic3r::DynamicPrintConfig& config, const char* key);
#ifdef ENGINE_ORCA
std::string config_value_text(const Slic3r::ConfigBase& config, const char* key);
#endif
bool project_presets_shipped(Slic3r::PresetBundle& bundle, const std::string& printer, const std::string& process);
bool load_system_presets(const std::string& argv0, Slic3r::PresetBundle& bundle,
                                const boost::filesystem::path& staging, std::string& error,
                                bool document_mode = false, bool with_user_presets = true);
bool stage_named_presets_for_project(CliOptions& o, const std::string& dir, int& code, std::string& error);
bool desktop_plate_type_for_printer(const CliOptions& o, const std::string& printer_name,
                                           Slic3r::BedType& out, std::string& why);
bool resolve_named_presets(CliRunContext& context, const CliOptions& o, Slic3r::DynamicPrintConfig& out,
                                  int& code, std::string& error);
/// A loaded model that uses more filaments than the run named: the apps add
/// filaments up to the highest one its objects, parts or paint use, each a
/// copy of the last filament with the next colour of the app's list
/// (add_missing_filaments, Plater.cpp 11697-11720 and 11786 at 56a57d0;
/// OrcaSlicer Plater.cpp 9373-9392 at f92a7c0; Snapmaker Orca Plater.cpp
/// 11743 at bac6fd5). Resolves the named presets again with those filaments
/// into the run's preset settings. `input_file` is read for the colours a
/// 3MF's own settings file states. False with `code` and `error` when the
/// presets cannot be resolved.
bool add_filaments_the_model_uses(CliRunContext& context, const CliOptions& o, const Slic3r::Model& model,
                                  const std::string& input_file, int& code, std::string& error);
/// A preset --list-presets lists: a vendor preset, or one --user-presets gave;
/// never a template or a built-in "- default -".
bool is_listed_preset(const Slic3r::Preset& preset);
/// What --list-presets --printer NAME reports for one printer.
struct PrinterPresetListing {
    std::string                         default_process;
    std::vector<std::string>            default_filaments;
    std::vector<std::string>            defaults_replaced;
    std::vector<const Slic3r::Preset*>  processes;   ///< listed and compatible, in collection order
    std::vector<const Slic3r::Preset*>  filaments;   ///< listed and compatible, in collection order
    std::string                         default_bed_type;
};
/// Selects `printer` (a listed printer preset of `bundle`), updates the
/// compatibility of every process and filament for it, and returns what
/// --list-presets --printer reports for it. The selection stays changed and
/// the printer, and a default the Snapmaker Orca build picks, are made visible.
PrinterPresetListing list_printer_presets(Slic3r::PresetBundle& bundle, const Slic3r::Preset& printer);
int run_list_presets(const CliOptions& o, const std::string& printer_name);

} // namespace slicer_cli
