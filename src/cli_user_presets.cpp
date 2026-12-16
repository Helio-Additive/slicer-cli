#include "cli_user_presets.hpp"

#include <algorithm>
#include <functional>
#include <map>
#include <set>

#include <boost/algorithm/string.hpp>
#include <boost/filesystem.hpp>
#include <boost/nowide/fstream.hpp>

#include "libslic3r/AppConfig.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/Semver.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/miniz_extension.hpp"

#include "cli_events.hpp"
#include "cli_named_presets.hpp"
#include "cli_preset_staging.hpp"

namespace slicer_cli {

using json = nlohmann::json;
namespace fs = boost::filesystem;

namespace {

std::string              g_argv0;
std::vector<std::string> g_inputs;
UserPresetReport         g_last_report;

#ifdef ENGINE_SNAPMAKER
const char* const kApp = "Snapmaker Orca";
#elif defined(ENGINE_ORCA)
const char* const kApp = "OrcaSlicer";
#else
const char* const kApp = "BambuStudio";
#endif

/// The archives this engine's PresetBundle::import_presets opens: BambuStudio
/// PresetBundle.cpp 1037 at 56a57d0, OrcaSlicer 2374 at f92a7c0, Snapmaker
/// Orca 948 at bac6fd5. Any other file but a .json is not imported.
const std::vector<std::string>& archive_kinds() {
#ifdef ENGINE_SNAPMAKER
    static const std::vector<std::string> kinds{".orca_printer", ".orca_filament", ".zip"};
#elif defined(ENGINE_ORCA)
    static const std::vector<std::string> kinds{".orca_printer", ".orca_bundle", ".orca_filament", ".zip"};
#else
    static const std::vector<std::string> kinds{".bbscfg", ".bbsflmt", ".zip"};
#endif
    return kinds;
}

bool is_archive(const std::string& path) {
    for (const std::string& kind : archive_kinds())
        if (boost::iends_with(path, kind)) return true;
    return false;
}

bool is_json(const std::string& path) { return boost::iends_with(path, ".json"); }

std::string kinds_text() {
    std::string out = ".json";
    for (const std::string& kind : archive_kinds()) out += ", " + kind;
    return out;
}

/// One preset an input holds: a .json file, or a .json member of an archive.
struct Entry {
    std::string input;     // the file given (or found in a folder)
    std::string source;    // the file, or "archive!member"
    std::string name, inherits, type;
};

Slic3r::PresetCollection& collection_of(Slic3r::PresetBundle& bundle, const std::string& type) {
    if (type == "machine") return bundle.printers;
    if (type == "process") return bundle.prints;
    return bundle.filaments;
}

/// The parent lookup of this engine's import_json_presets: OrcaSlicer's
/// find_preset2 also takes a renamed preset's former name (PresetBundle.cpp
/// 2622 at f92a7c0); BambuStudio (1166 at 56a57d0) and Snapmaker Orca (1072 at
/// bac6fd5) look the name up as it is.
const Slic3r::Preset* engine_parent(Slic3r::PresetCollection& collection, const std::string& name) {
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
    return collection.find_preset2(name, true);
#else
    return collection.find_preset(name, false, true);
#endif
}

/// The user preset of `name` the import gave `collection`: the name itself, or
/// on OrcaSlicer a bundle's canonical "<_local>/<bundle id>/<name>"
/// (get_preset_canonical_name, Preset.cpp 134-145 at f92a7c0).
const Slic3r::Preset* loaded_user_preset(Slic3r::PresetCollection& collection, const std::string& name) {
    for (const Slic3r::Preset& p : collection) {
        if (p.is_system || p.is_default) continue;
        if (p.name == name || boost::ends_with(p.name, "/" + name)) return &p;
    }
    return nullptr;
}

/// Reads one preset document: its name, parent and kind, the way
/// import_json_presets reads them (BambuStudio PresetBundle.cpp 1124-1146 at
/// 56a57d0): a "version" Semver parses, and the kind from which of
/// printer_settings_id, print_settings_id, filament_settings_id it holds. The
/// engine skips a document that fails any of these without a word; here it is
/// a refusal naming what to add.
bool read_entry(const std::string& text, Entry& e, std::string& error) {
    json j;
    try {
        j = json::parse(text);
    } catch (const std::exception& ex) {
        error = e.source + " is not a preset file " + kApp + " reads: its JSON does not parse (" + ex.what() +
                "). Give a preset file the desktop app saved or exported.";
        return false;
    }
    if (!j.is_object()) {
        error = e.source + " is not a preset file: it holds no JSON object.";
        return false;
    }
    auto text_of = [&](const char* key) {
        const auto it = j.find(key);
        return it != j.end() && it->is_string() ? it->get<std::string>() : std::string();
    };
    e.name     = text_of("name");
    e.inherits = text_of("inherits");
    if (e.name.empty()) {
        error = e.source + " has no \"name\": a user preset is picked by its name. Add \"name\" to the file.";
        return false;
    }
    // The import saves the preset as "<name>.json" in the user folder
    // (path_from_name, BambuStudio Preset.cpp 3598-3607 at 56a57d0), so a
    // name with a path in it writes outside that folder. The desktop app
    // never saves such a name: its save dialog refuses these characters
    // (SavePresetDialog.cpp unusable_symbols: 192 at 56a57d0, 206 at
    // f92a7c0, 133 in Snapmaker Orca at bac6fd5).
    if (const size_t bad = e.name.find_first_of("<>[]:/\\|?*\""); bad != std::string::npos) {
        error = e.source + ": preset name '" + e.name + "' holds '" + e.name.substr(bad, 1) + "', which the desktop "
                "app does not allow in a preset name (none of <>[]:/\\|?*\" may appear). Rename the preset.";
        return false;
    }
    const std::string version = text_of("version");
    if (!Slic3r::Semver::parse(version)) {
        error = e.source + " (preset '" + e.name + "') has no \"version\" " + kApp + " reads" +
                (version.empty() ? std::string() : " ('" + version + "')") +
                ": the import skips such a preset. Add \"version\", for example \"2.0.0.0\".";
        return false;
    }
    if (j.contains("printer_settings_id")) e.type = "machine";
    else if (j.contains("print_settings_id")) e.type = "process";
    else if (j.contains("filament_settings_id")) e.type = "filament";
    else {
        error = e.source + " (preset '" + e.name + "') names none of printer_settings_id, print_settings_id, "
                "filament_settings_id, the key the import reads to tell a printer, process or filament preset. "
                "Add the one for its kind, set to the preset's name, as the desktop app saves it.";
        return false;
    }
    return true;
}

/// Every .json member of an archive, as import_presets extracts them (the path
/// inside the archive dropped, bundle_structure.json left out).
bool read_archive(const std::string& path, std::vector<Entry>& out, std::string& error) {
    mz_zip_archive zip;
    mz_zip_zero_struct(&zip);
    if (!Slic3r::open_zip_reader(&zip, path)) {
        error = path + " is not an archive " + kApp + " imports (it does not open as a zip). Give the file the "
                "desktop app's export wrote.";
        return false;
    }
    bool ok = true;
    const mz_uint count = mz_zip_reader_get_num_files(&zip);
    for (mz_uint i = 0; i < count && ok; ++i) {
        mz_zip_archive_file_stat stat;
        if (!mz_zip_reader_file_stat(&zip, i, &stat) || stat.m_is_directory) continue;
        std::string member = stat.m_filename;
        const std::string base = member.substr(member.find_last_of("/\\") == std::string::npos ? 0 : member.find_last_of("/\\") + 1);
        if (!is_json(base) || base == "bundle_structure.json") continue;
        std::string text(size_t(stat.m_uncomp_size), '\0');
        if (!mz_zip_reader_extract_to_mem(&zip, i, text.data(), text.size(), 0)) {
            error = path + ": member " + member + " cannot be read.";
            ok = false;
            break;
        }
        Entry e;
        e.input  = path;
        e.source = path + "!" + member;
        ok = read_entry(text, e, error);
        if (ok) out.push_back(std::move(e));
    }
    Slic3r::close_zip_reader(&zip);
    return ok;
}

/// The files of the inputs, in the order given; a folder's files sorted by path.
bool collect_files(std::vector<std::string>& files, int& code, std::string& error) {
    for (const std::string& input : g_inputs) {
        boost::system::error_code ec;
        if (!fs::exists(input, ec)) {
            error = "--user-presets: nothing at '" + input + "'. Give a preset file, a desktop export archive or a "
                    "folder of them.";
            code  = CLI_FILE_NOTFOUND;
            return false;
        }
        if (fs::is_directory(input, ec)) {
            std::vector<std::string> found;
            for (fs::recursive_directory_iterator it(input, ec), end; it != end && !ec; it.increment(ec)) {
                if (!fs::is_regular_file(it->path(), ec)) continue;
                const std::string p = it->path().string();
                if (is_json(p) || is_archive(p)) found.push_back(p);
            }
            std::sort(found.begin(), found.end());
            if (found.empty()) {
                error = "--user-presets: the folder '" + input + "' holds no preset file " + kApp + " imports (" +
                        kinds_text() + ").";
                code  = CLI_FILE_NOTFOUND;
                return false;
            }
            files.insert(files.end(), found.begin(), found.end());
        } else if (is_json(input) || is_archive(input)) {
            files.push_back(input);
        } else {
            error = "--user-presets: '" + input + "' is not a file kind " + kApp + " imports; it takes " + kinds_text() +
                    ", or a folder of them.";
            code  = CLI_CONFIG_FILE_ERROR;
            return false;
        }
    }
    return true;
}

} // namespace

void set_user_preset_inputs(const std::string& argv0, const std::vector<std::string>& paths) {
    g_argv0  = argv0;
    g_inputs.clear();
    for (const std::string& p : paths) {
        boost::system::error_code ec;
        const fs::path abs = fs::absolute(fs::path(p), ec);
        g_inputs.push_back(ec ? p : abs.string());
    }
}

bool user_presets_given() { return !g_inputs.empty(); }

std::vector<std::string> user_preset_files(const std::vector<std::string>& paths) {
    std::vector<std::string> files;
    for (const std::string& input : paths) {
        files.push_back(input);
        boost::system::error_code ec;
        if (!fs::is_directory(input, ec))
            continue;
        for (fs::recursive_directory_iterator it(input, ec), end; it != end && !ec; it.increment(ec)) {
            const std::string p = it->path().string();
            if (fs::is_regular_file(it->path(), ec) && (is_json(p) || is_archive(p)))
                files.push_back(p);
        }
    }
    return files;
}

std::vector<std::string> user_preset_files() { return user_preset_files(g_inputs); }

const UserPresetReport& last_user_preset_report() { return g_last_report; }

std::string missing_parent_sentence(const std::string& file, const std::string& preset, const std::string& parent) {
    return file + ": preset '" + preset + "' inherits '" + parent + "', which is neither a " + kApp +
           " system preset nor a preset given with --user-presets, so its parent's settings are unknown. Give the "
           "parent's preset file with --user-presets, or set \"inherits\" to a preset --list-presets shows.";
}

bool import_user_presets(Slic3r::PresetBundle& bundle, Slic3r::AppConfig& app_config, UserPresetReport& report,
                         int& code, std::string& error) {
    report = UserPresetReport();
    g_last_report = report;
    auto refuse = [&](int c, const std::string& why) {
        code = c;
        error = why;
        g_last_report.code  = c;
        g_last_report.error = why;
        return false;
    };
    std::vector<std::string> files;
    if (!collect_files(files, code, error)) return refuse(code, error);

    // What each input holds, read before the import so a preset the engine
    // would skip in silence is named.
    std::vector<Entry> entries;
    for (const std::string& file : files) {
        if (is_archive(file)) {
            if (!read_archive(file, entries, error)) return refuse(CLI_CONFIG_FILE_ERROR, error);
            continue;
        }
        std::string text;
        try {
            Slic3r::load_string_file(fs::path(file), text);
        } catch (const std::exception& ex) {
            return refuse(CLI_FILE_NOTFOUND, "--user-presets: " + file + " cannot be read (" + ex.what() + ").");
        }
        Entry e;
        e.input = e.source = file;
        if (!read_entry(text, e, error)) return refuse(CLI_CONFIG_FILE_ERROR, error);
        entries.push_back(std::move(e));
    }

    // The engine's rules before the import: a user preset of a system
    // preset's name is not loaded, the system preset stays (BambuStudio
    // PresetBundle.cpp 1147-1150 at 56a57d0, OrcaSlicer 2607-2610 at f92a7c0,
    // Snapmaker Orca 1053-1056 at bac6fd5); a name an earlier input gave is
    // not loaded again (override_confirm below answers "no").
    std::vector<const Entry*> wanted;
    std::map<std::string, const Entry*> by_name;   // type + '\n' + name
    for (const Entry& e : entries) {
        Slic3r::PresetCollection& c = collection_of(bundle, e.type);
        const Slic3r::Preset* existing = c.find_preset(e.name, false);
        if (existing != nullptr && (existing->is_system || existing->is_default)) {
            report.clashes.push_back({{"name", e.name}, {"type", e.type}, {"source", e.source}});
            continue;
        }
        const std::string key = e.type + '\n' + e.name;
        if (const auto it = by_name.find(key); it != by_name.end()) {
            report.duplicates.push_back({{"name", e.name}, {"type", e.type}, {"source", e.source},
                                         {"kept", it->second->source}});
            continue;
        }
        by_name.emplace(key, &e);
        wanted.push_back(&e);
    }
    // Every parent must be known: a system preset of this engine or another
    // user preset given here. OrcaSlicer's desktop refuses a user preset
    // whose parent it cannot find ("can not find parent", Preset.cpp
    // 1934-1938 at f92a7c0) and its command line reports it
    // (resolve_preset_config, OrcaSlicer.cpp 2143-2183); the import skips it
    // with a log line only (PresetBundle.cpp 2640-2645).
    for (const Entry* e : wanted) {
        if (e->inherits.empty()) continue;
        if (engine_parent(collection_of(bundle, e->type), e->inherits) != nullptr) continue;
        if (by_name.count(e->type + '\n' + e->inherits)) continue;
        return refuse(CLI_CONFIG_FILE_ERROR, missing_parent_sentence(e->source, e->name, e->inherits));
    }

    // An archive whose members are not all wanted (a clash or a duplicate
    // above) is imported from a copy without them: the engine imports an
    // archive whole, so a dropped duplicate would load while the preset kept
    // still waits for its parent, and replace it. The copy keeps every other
    // member (OrcaSlicer's bundle_structure.json and bed assets) as it is.
    {
        std::set<std::string> kept_sources;
        for (const Entry* e : wanted) kept_sources.insert(e->source);
        for (std::string& file : files) {
            if (!is_archive(file)) continue;
            const std::string prefix = file + "!";
            bool all_kept = true;
            for (const Entry& e : entries)
                if (e.input == file && !kept_sources.count(e.source)) all_kept = false;
            if (all_kept) continue;
            const fs::path dir = fs::path(Slic3r::data_dir()) / "user_preset_archives" / std::to_string(&file - files.data());
            boost::system::error_code ec;
            fs::create_directories(dir, ec);
            const std::string copy = (dir / fs::path(file).filename()).string();
            mz_zip_archive in, out;
            mz_zip_zero_struct(&in);
            mz_zip_zero_struct(&out);
            bool ok = Slic3r::open_zip_reader(&in, file);
            if (ok && !Slic3r::open_zip_writer(&out, copy)) {
                Slic3r::close_zip_reader(&in);
                ok = false;
            }
            if (ok) {
                const mz_uint count = mz_zip_reader_get_num_files(&in);
                for (mz_uint i = 0; i < count && ok; ++i) {
                    mz_zip_archive_file_stat stat;
                    if (!mz_zip_reader_file_stat(&in, i, &stat)) continue;
                    if (!stat.m_is_directory && !kept_sources.count(prefix + stat.m_filename) &&
                        std::any_of(entries.begin(), entries.end(),
                                    [&](const Entry& e) { return e.source == prefix + stat.m_filename; }))
                        continue;   // a preset the rules above dropped
                    ok = mz_zip_writer_add_from_zip_reader(&out, &in, i) != MZ_FALSE;
                }
                ok = mz_zip_writer_finalize_archive(&out) != MZ_FALSE && ok;
                Slic3r::close_zip_writer(&out);
                Slic3r::close_zip_reader(&in);
            }
            if (!ok)
                return refuse(CLI_ENVIRONMENT_ERROR, "--user-presets: a copy of " + file + " without its skipped "
                              "presets could not be written to " + copy + ". Check the free space of the temp folder, "
                              "or give the presets without the duplicates.");
            for (Entry& e : entries)
                if (e.input == file) e.input = copy;
            file = copy;
        }
    }

    // The import: the engine's own, a preset at a time over the presets loaded
    // so far, so a parent has to be in before its child (import_json_presets
    // finds the parent in the collection). Loose files go parents first; an
    // archive is imported again while it still holds a preset whose parent
    // came in after it. A name already loaded is declined (0: "no", this one).
    std::vector<std::string> order;
    {
        std::set<std::string> done;
        std::function<void(const Entry*, int)> visit = [&](const Entry* e, int depth) {
            if (depth > int(wanted.size()) || done.count(e->source)) return;
            if (!e->inherits.empty())
                if (const auto it = by_name.find(e->type + '\n' + e->inherits); it != by_name.end())
                    visit(it->second, depth + 1);
            if (done.insert(e->source).second && !is_archive(e->input)) order.push_back(e->input);
        };
        for (const Entry* e : wanted) visit(e, 0);
        for (const std::string& file : files)
            if (is_archive(file)) order.push_back(file);
    }
    const auto decline = [](const std::string&) { return 0; };
    const auto rule = Slic3r::ForwardCompatibilitySubstitutionRule::EnableSilent;
    auto is_loaded = [&](const Entry* e) { return loaded_user_preset(collection_of(bundle, e->type), e->name) != nullptr; };
    for (size_t pass = 0; pass <= wanted.size() && !order.empty(); ++pass) {
        size_t before = 0;
        for (const Entry* e : wanted) before += is_loaded(e);
        std::vector<std::string> batch = order;
        try {
#if defined(ENGINE_ORCA) && !defined(ENGINE_SNAPMAKER)
            bundle.import_presets(batch, decline, rule, app_config);
#else
            (void)app_config;
            bundle.import_presets(batch, decline, rule);
#endif
        } catch (const std::exception& ex) {
            return refuse(CLI_CONFIG_FILE_ERROR, std::string("--user-presets: the import failed: ") + ex.what());
        }
        size_t after = 0;
        for (const Entry* e : wanted) after += is_loaded(e);
        // Files whose presets are all in leave the next pass.
        order.erase(std::remove_if(order.begin(), order.end(), [&](const std::string& file) {
                        return std::all_of(wanted.begin(), wanted.end(),
                                           [&](const Entry* e) { return e->input != file || is_loaded(e); });
                    }), order.end());
        if (after == before) break;
    }
    for (const Entry* e : wanted) {
        const Slic3r::Preset* p = loaded_user_preset(collection_of(bundle, e->type), e->name);
        if (p == nullptr) {
            const bool parent_failed = !e->inherits.empty() && by_name.count(e->type + '\n' + e->inherits);
            return refuse(CLI_CONFIG_FILE_ERROR,
                          e->source + ": " + kApp + " did not load user preset '" + e->name + "'" +
                              (parent_failed ? " (its parent '" + e->inherits + "' did not load either: check that "
                                               "the presets do not inherit each other in a loop)"
                                             : "") +
                              ". Check the file against one the desktop app exports.");
        }
        report.loaded.push_back({{"name", p->name}, {"type", e->type}, {"inherits", e->inherits}, {"source", e->source}});
    }
    bundle.update_compatible(Slic3r::PresetSelectCompatibleType::Never);
    g_last_report = report;
    return true;
}

bool check_user_presets(int& code, std::string& error) {
    if (!user_presets_given()) return true;
    struct Cleanup { fs::path dir; ~Cleanup() { remove_owned_temp_dir(dir); } } cleanup;
    Slic3r::PresetBundle bundle;
    bool ok = false;
    try {
        cleanup.dir = make_owned_temp_dir("slicer_cli_user-");
        ok = load_system_presets(g_argv0, bundle, cleanup.dir, error);
    } catch (const std::exception& ex) {
        error = std::string("Loading the presets failed: ") + ex.what();
    }
    const UserPresetReport& r = g_last_report;
    if (!ok) {
        code = r.code != 0 ? r.code : CLI_ENVIRONMENT_ERROR;
        if (!r.error.empty()) error = r.error;
        return false;
    }
    for (const json& c : r.clashes)
        emit_event({{"event", "preset_warning"}, {"tag", "UserPresetNameClash"}, {"name", c["name"]},
                    {"type", c["type"]}, {"source", c["source"]},
                    {"message", "User preset '" + c["name"].get<std::string>() + "' (" + c["source"].get<std::string>() +
                                    ") has the name of a " + kApp + " system preset; the system preset '" +
                                    c["name"].get<std::string>() + "' is used, as the desktop app's import keeps it. "
                                    "Give the user preset another \"name\" to use it."}});
    for (const json& d : r.duplicates)
        emit_event({{"event", "preset_warning"}, {"tag", "UserPresetDuplicate"}, {"name", d["name"]},
                    {"type", d["type"]}, {"source", d["source"]}, {"kept", d["kept"]},
                    {"message", "User preset '" + d["name"].get<std::string>() + "' is given twice; the one in " +
                                    d["kept"].get<std::string>() + " is used and the one in " +
                                    d["source"].get<std::string>() + " is not."}});
    std::vector<std::string> names;
    for (const json& l : r.loaded) names.push_back(l["name"].get<std::string>());
    emit_event({{"event", "presets_resolved"}, {"tag", "UserPresetsLoaded"}, {"presets", r.loaded},
                {"message", std::to_string(names.size()) + " user preset" + (names.size() == 1 ? "" : "s") +
                                " loaded with " + kApp + "'s import: " + boost::algorithm::join(names, ", ") +
                                ". Pick them by name with --printer-preset, --process-preset, --filament-preset."}});
    return true;
}

bool preset_full_config(const std::string& type, const std::string& name, Slic3r::DynamicPrintConfig& out) {
    if (g_argv0.empty() || (type != "machine" && type != "process" && type != "filament")) return false;
    // The presets are loaded once per run, on the first lookup, and kept: a
    // run looks up a parent from its startup check and again when it applies
    // the file. Never freed, as its bundle points at the loader's app config
    // (load_system_presets), which lives to the program's end.
    static Slic3r::PresetBundle* bundle = nullptr;
    static bool tried = false;
    if (!tried) {
        tried = true;
        const std::string data_dir_before = Slic3r::data_dir();
        struct Cleanup {
            fs::path dir; std::string restore;
            ~Cleanup() { remove_owned_temp_dir(dir); Slic3r::set_data_dir(restore); }
        } cleanup;
        cleanup.restore = data_dir_before;
        auto* loaded = new Slic3r::PresetBundle();
        std::string error;
        try {
            cleanup.dir = make_owned_temp_dir("slicer_cli_user-");
            if (load_system_presets(g_argv0, *loaded, cleanup.dir, error)) bundle = loaded;
        } catch (const std::exception&) {
        }
        if (bundle == nullptr) delete loaded;
    }
    if (bundle == nullptr) return false;
    Slic3r::PresetCollection& collection = collection_of(*bundle, type);
    const Slic3r::Preset* p = engine_parent(collection, name);
    if (p == nullptr) p = loaded_user_preset(collection, name);   // an OrcaSlicer bundle's preset by its own name
    if (p == nullptr || p->is_default) return false;
    out = p->config;
    return true;
}

void user_preset_canonical_names(Slic3r::PresetBundle& bundle, std::string& printer, std::string& process,
                                 std::vector<std::string>& filaments) {
    const auto canonical = [](Slic3r::PresetCollection& collection, std::string& name) {
        if (name.empty()) return;
        if (const Slic3r::Preset* own = collection.find_preset(name, false); own != nullptr && own->name == name) return;
        if (const Slic3r::Preset* p = loaded_user_preset(collection, name)) name = p->name;
    };
    canonical(bundle.printers, printer);
    canonical(bundle.prints, process);
    for (std::string& name : filaments) canonical(bundle.filaments, name);
}

} // namespace slicer_cli
