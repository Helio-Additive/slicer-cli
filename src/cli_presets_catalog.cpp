#include "cli_presets_catalog.hpp"

#include "cli_named_presets.hpp"
#include "cli_options.hpp"
#include "cli_preset_staging.hpp"
#include "cli_project_archive.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/Utils.hpp"

#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>
#include <nlohmann/json.hpp>

#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

namespace slicer_cli {

using json = nlohmann::json;
namespace fs = boost::filesystem;

namespace {

const char* engine_name() {
#ifdef ENGINE_SNAPMAKER
    return "snapmaker";
#elif defined(ENGINE_ORCA)
    return "orcaslicer";
#else
    return "bambustudio";
#endif
}

/// The preset's file relative to the profiles tree, with forward slashes;
/// empty for a preset that came from no file of the tree. A system preset's
/// file is <data_dir>/system/<vendor>/..., and load_system_presets staged the
/// tree as <staging>/system.
std::string tree_relative_file(const Slic3r::Preset& preset, const fs::path& sysdir) {
    if (preset.file.empty())
        return {};
    const fs::path rel = fs::path(preset.file).lexically_normal().lexically_relative(sysdir.lexically_normal());
    if (rel.empty() || rel.is_absolute())
        return {};
    std::string text = rel.generic_string();
    for (char& c : text)
        if (c == '\\') c = '/';
    if (text == "." || text.rfind("..", 0) == 0)
        return {};
    return text;
}

/// A string setting of the preset's settings, empty when it has none.
std::string config_text(const Slic3r::Preset& preset, const char* key) {
    const auto* opt = preset.config.option<Slic3r::ConfigOptionString>(key);
    return opt != nullptr ? opt->value : std::string();
}

/// The "inherits" the preset's own file states: the parent it names, before
/// the loader flattened the chain into its settings. Empty when the file
/// names none or cannot be read.
std::string file_inherits(const fs::path& file) {
    try {
        boost::nowide::ifstream in(file.string());
        if (!in.is_open())
            return {};
        const json j = json::parse(in);
        const auto it = j.find("inherits");
        return it != j.end() && it->is_string() ? it->get<std::string>() : std::string();
    } catch (...) {
        return {};
    }
}

/// The fields every preset entry carries.
json preset_entry(const Slic3r::Preset& preset, const fs::path& sysdir, const fs::path& profiles_dir) {
    json entry;
    entry["name"]        = preset.name;
    entry["vendor"]      = preset.vendor != nullptr ? preset.vendor->id : std::string();
    const std::string file = tree_relative_file(preset, sysdir);
    entry["file"]        = file;
    entry["inherits"]    = file.empty() ? std::string() : file_inherits(profiles_dir / fs::path(file));
    entry["setting_id"]  = preset.setting_id;
    entry["description"] = preset.description;
    return entry;
}

/// The visibility of every preset of the three collections: listing a
/// printer makes it (and on Snapmaker Orca the defaults it picks) visible,
/// so each printer of the catalog starts from the state a fresh
/// --list-presets --printer run has.
struct Visibility {
    std::vector<bool> printers, prints, filaments;
};

std::vector<bool> save_visibility(Slic3r::PresetCollection& collection) {
    std::vector<bool> out;
    for (const Slic3r::Preset& p : collection)
        out.push_back(p.is_visible);
    return out;
}

void restore_visibility(Slic3r::PresetCollection& collection, const std::vector<bool>& saved) {
    size_t i = 0;
    for (Slic3r::Preset& p : collection)
        if (i < saved.size())
            p.is_visible = saved[i++];
}

} // namespace

int run_presets_catalog(const CliOptions& o) {
    struct Cleanup { fs::path dir; ~Cleanup() { remove_owned_temp_dir(dir); } } cleanup;
    Slic3r::PresetBundle bundle;
    std::string error;
    json out;
    out["catalog_version"] = PRESETS_CATALOG_VERSION;
    out["engine"]          = engine_name();
    const auto fail = [&out](const std::string& why, int code) {
        out["error"] = why;
        std::cout << out.dump(-1, ' ', false, json::error_handler_t::replace) << std::endl;
        return code;
    };
    fs::path sysdir;
    try {
        // Inside the try: the temp folder lookup throws on a bad TMPDIR/TMP.
        const fs::path staging = make_owned_temp_dir("slicer_cli_catalog-");
        cleanup.dir = staging;
        sysdir      = staging / "system";
        if (!load_system_presets(o.argv0, bundle, staging, error, /*document_mode=*/true, /*with_user_presets=*/false))
            return fail(error, CLI_ENVIRONMENT_ERROR);
    } catch (const std::exception& e) {
        return fail(std::string("Loading the system presets failed: ") + e.what(), CLI_ENVIRONMENT_ERROR);
    }
    const fs::path profiles_dir = this_engine_profiles_dir(o.argv0);
    out["engine_version"] = engine_version_text();

    // Every listed process and filament once; a printer refers to them by
    // their place in these arrays, which keep the collections' order.
    std::unordered_map<const Slic3r::Preset*, size_t> process_index, filament_index;
    json processes = json::array(), filaments = json::array();
    for (const Slic3r::Preset& p : bundle.prints) {
        if (!is_listed_preset(p)) continue;
        process_index.emplace(&p, processes.size());
        processes.push_back(preset_entry(p, sysdir, profiles_dir));
    }
    for (const Slic3r::Preset& p : bundle.filaments) {
        if (!is_listed_preset(p)) continue;
        filament_index.emplace(&p, filaments.size());
        json entry = preset_entry(p, sysdir, profiles_dir);
        entry["filament_id"] = p.filament_id;
        filaments.push_back(std::move(entry));
    }

    std::vector<const Slic3r::Preset*> listed_printers;
    for (const Slic3r::Preset& p : bundle.printers)
        if (is_listed_preset(p)) listed_printers.push_back(&p);

    const Visibility fresh{save_visibility(bundle.printers), save_visibility(bundle.prints),
                           save_visibility(bundle.filaments)};
    json printers = json::array();
    for (const Slic3r::Preset* printer : listed_printers) {
        restore_visibility(bundle.printers, fresh.printers);
        restore_visibility(bundle.prints, fresh.prints);
        restore_visibility(bundle.filaments, fresh.filaments);
        json entry = preset_entry(*printer, sysdir, profiles_dir);
        entry["printer_model"]   = config_text(*printer, "printer_model");
        entry["printer_variant"] = config_text(*printer, "printer_variant");
        json nozzles = json::array();
        if (const auto* d = printer->config.option<Slic3r::ConfigOptionFloats>("nozzle_diameter"))
            for (double v : d->values) nozzles.push_back(v);
        entry["nozzle_diameter"] = nozzles;

        const PrinterPresetListing listing = list_printer_presets(bundle, *printer);
        entry["default_process"]   = listing.default_process;
        entry["default_filaments"] = listing.default_filaments;
        entry["defaults_replaced"] = listing.defaults_replaced;
        entry["default_bed_type"]  = listing.default_bed_type;
        json compatible_processes = json::array(), compatible_filaments = json::array();
        for (const Slic3r::Preset* p : listing.processes)
            compatible_processes.push_back(process_index.at(p));
        for (const Slic3r::Preset* p : listing.filaments)
            compatible_filaments.push_back(filament_index.at(p));
        entry["processes"] = compatible_processes;
        entry["filaments"] = compatible_filaments;
        printers.push_back(std::move(entry));
    }
    out["printers"]  = printers;
    out["processes"] = processes;
    out["filaments"] = filaments;
    std::cout << out.dump(-1, ' ', false, json::error_handler_t::replace) << std::endl;
    return 0;
}

} // namespace slicer_cli
