// cli_model_load.cpp — see cli_model_load.hpp.
#include "cli_model_load.hpp"
#include "cli_failure_reason.hpp"
#include "cli_project_archive.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string_view>
#include <set>
#include <nlohmann/json.hpp>

#include <boost/algorithm/string/predicate.hpp>
#include <boost/filesystem.hpp>

#include "libslic3r/Format/3mf.hpp"
#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/Format/bbs_3mf.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/miniz_extension.hpp"
#include "libslic3r/Format/objparser.hpp"
#ifdef ENGINE_BAMBU
#include <boost/algorithm/string.hpp>
#include <cstring>

#include <expat.h>
#include <boost/locale.hpp>
#include <assimp/DefaultIOSystem.h>
#include <assimp/Importer.hpp>
#include <assimp/config.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include "libslic3r/Format/ResourcePathUtils.hpp"
#include "libslic3r/Format/ExternalMixedFilament.hpp"
#endif

#include "cli_events.hpp"

namespace slicer_cli {
namespace {

// MAX_CLONEABLE_SIZE (BambuStudio.cpp 105 at 5873b5f; OrcaSlicer.cpp 185 at f92a7c0).
constexpr int kMaxCloneableSize = 512;

struct Kind {
    const char* ext;
    bool        orca;
    bool        bambu;
};

// What each engine's loaders read. Model::read_from_file (BambuStudio
// Model.cpp 292-440: stl, obj, glb, gltf, fbx, amf, 3mf; OrcaSlicer
// Model.cpp 242-400: stl, obj, svg, drc, amf, 3mf) and Model::read_from_step
// for STEP, which both desktop apps call for .step/.stp (BambuStudio
// Plater.cpp 8865-8871, OrcaSlicer Plater.cpp 6537-6544). OrcaSlicer's .drc
// (Draco) reader is not part of this build (CMakeLists.txt leaves out
// Format/DRC.cpp), so .drc is not offered.
const std::vector<Kind>& kinds() {
    static const std::vector<Kind> k = {
        {".stl", true, true},  {".obj", true, true},   {".amf", true, true},  {".3mf", true, true},
        {".step", true, true}, {".stp", true, true},
        {".glb", false, true}, {".gltf", false, true}, {".fbx", false, true},
        {".svg", true, false},
    };
    return k;
}

bool is_step(const std::string& path) {
    return boost::algorithm::iends_with(path, ".step") || boost::algorithm::iends_with(path, ".stp");
}

Slic3r::BoundingBoxf bed_box(const Slic3r::DynamicPrintConfig& config) {
    Slic3r::BoundingBoxf box;
    if (const auto* area = config.option<Slic3r::ConfigOptionPoints>("printable_area"))
        for (const Slic3r::Vec2d& p : area->values)
            box.merge(p);
    if (!box.defined)
        box = Slic3r::BoundingBoxf(Slic3r::Vec2d(0, 0), Slic3r::Vec2d(200, 200));
    return box;
}

std::string file_name(const std::string& path) {
    return boost::filesystem::path(path).filename().string();
}

} // namespace

static void note_mesh_state(const Slic3r::ModelObject& object, const std::string& file);
static void note_other_app_project(const std::string& file, const std::string& app, const OtherAppMixedFilaments& mixed);
static std::set<std::string> triangle_colours(const std::string& file, size_t enough);
static void note_unread_colours(const std::string& file);

ThreeMfKind classify_3mf(const std::string& path) {
    if (!boost::algorithm::iends_with(path, ".3mf"))
        return ThreeMfKind::NotA3mf;
    mz_zip_archive zip;
    mz_zip_zero_struct(&zip);
    if (!Slic3r::open_zip_reader(&zip, path))
        return ThreeMfKind::Unreadable;   // missing, or not a readable archive
    const int idx = mz_zip_reader_locate_file(&zip, "Metadata/project_settings.config", nullptr, 0);
    Slic3r::close_zip_reader(&zip);
    if (idx < 0)
        return ThreeMfKind::GeometryOnly;
    // A settings file that names no printer carries no settings to slice
    // with: OrcaSlicer saves its own sample models that way (an empty object,
    // resources/handy_models/OrcaBadge.3mf at f92a7c0). Taken for a project,
    // the presets the run names were merged into nothing and the slice ran on
    // the engine's defaults, in one filament, with exit code 0. The desktop
    // opens such a file with the presets selected in the app, which here are
    // the ones the run names: geometry, with the objects' own settings.
    std::string text;
    if (read_zip_member(path, "Metadata/project_settings.config", text)) {
        try {
            const nlohmann::json settings = nlohmann::json::parse(text);
            const auto states = [&settings](const char* key) {
                const auto it = settings.find(key);
                if (it == settings.end())
                    return false;
                if (it->is_string())
                    return !it->get<std::string>().empty();
                return !it->is_null();
            };
            if (settings.is_object() && !states("printer_settings_id") && !states("printer_model"))
                return ThreeMfKind::GeometryOnly;
        } catch (...) {
            // Not JSON: the loader's to report.
        }
    }
    if (!other_app_project(path).empty())
        return ThreeMfKind::GeometryOnly;
    return ThreeMfKind::Project;
}

std::string other_app_project(const std::string& path) {
#ifdef ENGINE_BAMBU
    // Bambu Studio reads the settings of a 3MF only when its Application
    // starts "BambuStudio-" (m_is_bbl_3mf, bbs_3mf.cpp 4626-4631 at 7aff212;
    // without it the importer skips project_settings.config, 2270-2281 and
    // 2332-2334), and the app then loads "geometry data and color data only"
    // (Plater.cpp 12660-12670). A project another app saved is therefore
    // geometry here.
    if (!boost::algorithm::iends_with(path, ".3mf") || !zip_member_readable(path, "Metadata/project_settings.config"))
        return {};
    // Read <metadata name="Application"> with expat, the parser the engine's
    // importer uses: either quote, spaces, comments as XML has them. The model
    // streams out of the archive into the parser, which stops at the element's
    // end or at <resources>, so the size of the meshes does not matter.
    struct Scan {
        XML_Parser parser;
        bool in_application = false;
        std::string name;
    } scan{XML_ParserCreate(nullptr)};
    if (scan.parser == nullptr)
        return {};
    XML_SetUserData(scan.parser, &scan);
    XML_SetElementHandler(
        scan.parser,
        [](void* data, const XML_Char* element, const XML_Char** attributes) {
            auto& sc = *static_cast<Scan*>(data);
            if (std::strcmp(element, "resources") == 0) {
                XML_StopParser(sc.parser, XML_FALSE);
                return;
            }
            if (std::strcmp(element, "metadata") != 0)
                return;
            for (int i = 0; attributes[i] != nullptr; i += 2)
                if (std::strcmp(attributes[i], "name") == 0 && std::strcmp(attributes[i + 1], "Application") == 0)
                    sc.in_application = true;
        },
        [](void* data, const XML_Char*) {
            auto& sc = *static_cast<Scan*>(data);
            if (sc.in_application)
                XML_StopParser(sc.parser, XML_FALSE);
        });
    XML_SetCharacterDataHandler(scan.parser, [](void* data, const XML_Char* text, int length) {
        auto& sc = *static_cast<Scan*>(data);
        if (sc.in_application)
            sc.name.append(text, static_cast<size_t>(length));
    });
    mz_zip_archive zip;
    mz_zip_zero_struct(&zip);
    if (Slic3r::open_zip_reader(&zip, path)) {
        const mz_uint count = mz_zip_reader_get_num_files(&zip);
        for (mz_uint file_idx = 0; file_idx < count; ++file_idx) {
            mz_zip_archive_file_stat stat;
            if (!mz_zip_reader_file_stat(&zip, file_idx, &stat))
                continue;
            std::string member(stat.m_filename);
            std::replace(member.begin(), member.end(), '\\', '/');
            if (!boost::algorithm::iequals(member, "3D/3dmodel.model"))
                continue;
            // Returning less than n ends the extraction once the parser stops.
            auto feed = [](void* data, mz_uint64, const void* bytes, size_t n) -> size_t {
                const XML_Parser parser = static_cast<Scan*>(data)->parser;
                return XML_Parse(parser, static_cast<const char*>(bytes), static_cast<int>(n), 0) == XML_STATUS_OK ? n : 0;
            };
            mz_zip_reader_extract_to_callback(&zip, file_idx, feed, &scan, 0);
            break;
        }
        Slic3r::close_zip_reader(&zip);
    }
    XML_ParserFree(scan.parser);
    const std::string name = boost::algorithm::trim_copy(scan.name);
    if (boost::algorithm::starts_with(name, "BambuStudio-"))
        return {};
    return name.empty() ? std::string("an app that does not name itself") : name;
#else
    (void)path;
    return {};
#endif
}

OtherAppMixedFilaments other_app_mixed_filaments(const CliOptions& o, const Slic3r::Model& model, const std::string& file) {
#ifdef ENGINE_BAMBU
    // Plater.cpp 13385-13413 at 7aff212. Of another app's 3MF with objects
    // (En3mfType::From_Other) the app makes a colour preview of its 3MF colour
    // groups when no part is painted and a triangle has a colour
    // (standard_3mf_to_textured_meshes, ObjColorUtils.cpp 153-205); else it
    // takes the project's filaments when it opens the file as a project,
    // alone, into an empty scene (replace_filaments) and the project holds
    // mixed filaments. A command-line run opens its one file as a project
    // into an empty scene.
    if (o.input_files.size() != 1 || model.objects.empty() || other_app_project(file).empty())
        return {};
    bool painted = false;
    for (const Slic3r::ModelObject* object : model.objects)
        for (const Slic3r::ModelVolume* volume : object->volumes)
            painted = painted || (volume->is_model_part() && !volume->mmu_segmentation_facets.empty());
    // ponytail: any triangle with a colour group counts as the app's
    // "colored" part; the app also needs every triangle of that part read.
    if (!painted && !triangle_colours(file, 1).empty())
        return {};
    // The importer's _extract_external_mixed_from_archive (bbs_3mf.cpp
    // 3134-3162): the definitions, and the physical slots' colours and types.
    std::string text;
    if (!read_zip_member(file, "Metadata/project_settings.config", text))
        return {};
    nlohmann::json settings;
    try {
        settings = nlohmann::json::parse(text);
    } catch (...) {
        return {};
    }
    if (!settings.is_object())
        return {};
    const auto definitions = settings.find("mixed_filament_definitions");
    const auto colours     = settings.find("filament_colour");
    if (definitions == settings.end() || !definitions->is_string() || colours == settings.end() || !colours->is_array())
        return {};
    Slic3r::ExternalMixedFilamentInfo info;
    info.definitions = definitions->get<std::string>();
    for (const auto& colour : *colours)
        info.physical_colours.push_back(colour.is_string() ? colour.get<std::string>() : std::string());
    if (const auto types = settings.find("filament_type"); types != settings.end() && types->is_array())
        for (const auto& type : *types)
            info.physical_types.push_back(type.is_string() ? type.get<std::string>() : std::string());
    // apply_external_mixed_filaments (Plater.cpp 9829-9840): what refuses the
    // import before the filament list is touched.
    if (info.empty() || info.physical_colours.size() > Slic3r::MAX_PHYSICAL_FILAMENT_COUNT)
        return {};
    const size_t slots = Slic3r::parse_external_mixed_definitions(info.definitions, info.physical_colours.size()).size();
    if (slots == 0 || slots > Slic3r::MAX_MIXED_FILAMENT_COUNT ||
        info.physical_colours.size() + slots > Slic3r::MAX_FILAMENT_COUNT)
        return {};
    return {info.physical_colours, info.physical_types, info.definitions, slots};
#else
    (void)o;
    (void)model;
    (void)file;
    return {};
#endif
}

bool is_loadable_model_file(const std::string& path) {
    for (const Kind& k : kinds()) {
#ifdef ENGINE_ORCA
        if (!k.orca) continue;
#else
        if (!k.bambu) continue;
#endif
        if (boost::algorithm::iends_with(path, k.ext))
            return true;
    }
    return false;
}

std::string loadable_model_extensions() {
    std::string out;
    for (const Kind& k : kinds()) {
#ifdef ENGINE_ORCA
        if (!k.orca) continue;
#else
        if (!k.bambu) continue;
#endif
        out += (out.empty() ? "" : ", ") + std::string(k.ext + 1);
    }
    return out;
}

ModelLoadResult load_geometry_files(const CliOptions& o, const std::vector<std::string>& files,
                                    size_t first_index, Slic3r::Model& model) {
    ModelLoadResult r;
    const auto& loaded_filament_ids = o.cli.option<Slic3r::ConfigOptionInts>("load_filament_ids")->values;
    const auto& clone_objects       = o.cli.option<Slic3r::ConfigOptionInts>("clone_objects")->values;
    // The filaments this run has: the files --load-filaments brings, and the
    // presets --filament-preset names (the named-preset path selects one
    // filament per preset, resolve_named_presets -> set_num_filaments). The
    // official CLI counts m_load_filaments alone (BambuStudio.cpp 2078-2130 at
    // 5873b5f; OrcaSlicer.cpp 1952-2004 at f92a7c0): it has no preset path, and
    // on this command line the presets are filaments 1..N just as the files are.
    const size_t load_filaments     = o.cli.option<Slic3r::ConfigOptionStrings>("load_filaments")->values.size() +
                                      o.filament_presets.size();

    for (size_t n = 0; n < files.size(); ++n) {
        const std::string& file = files[n];
        const size_t input_index = first_index + n;
        if (!boost::filesystem::exists(file)) {
            r.code    = CLI_FILE_NOTFOUND;
            r.message = "No such file: " + file;
            return r;
        }
        if (!is_loadable_model_file(file)) {
            r.code    = CLI_DATA_FILE_ERROR;
            r.message = file_name(file) + " is not a model file this engine reads (it reads " +
                        loadable_model_extensions() + ")";
            return r;
        }
        Slic3r::Model loaded;
        try {
            // LoadModel only, as the desktop loads geometry (Plater.cpp
            // 19302-19304): objects come without instances, and either the
            // desktop placement or the official arrange gives them one.
            const auto strategy = Slic3r::LoadStrategy::LoadModel;
            if (is_step(file)) {
                // The desktop's STEP import with its default mesh settings:
                // linear deflection 0.003, angle 0.5, compounds kept whole
                // (AppConfig.cpp 483-490 at 5873b5f, 553-558 at 31f6803).
                loaded = Slic3r::Model::read_from_step(
                    file, strategy, nullptr, nullptr,
                    [](Slic3r::Step&, double& linear, double& angle, bool& split) -> int {
                        linear = 0.003;
                        angle  = 0.5;
                        split  = false;
                        return 1;
                    },
                    0.003, 0.5, false);
            } else {
                Slic3r::DynamicPrintConfig file_config;
                Slic3r::ConfigSubstitutionContext subst(Slic3r::ForwardCompatibilitySubstitutionRule::Enable);
                Slic3r::PlateDataPtrs plates;
                std::vector<Slic3r::Preset*> presets;
                bool is_bbl_3mf = false;
                // A PrusaSlicer project. The desktop reads it with the
                // PrusaSlicer reader, which keeps the paint and each part's
                // filament, and takes its geometry and colour data only
                // (Model::read_from_archive, Model.cpp 509-515 at 56a57d0,
                // 535 at f92a7c0, 373 at bac6fd5; "The 3mf is not from Bambu
                // Lab, load geometry data and color data only.", Plater.cpp
                // 11805-11811 at 56a57d0). The official command lines read
                // every 3MF with their own reader (read_from_file), which
                // reads neither, so such a project printed in one filament.
                if (boost::algorithm::iends_with(file, ".3mf") && Slic3r::PrusaFileParser().check_3mf_from_prusa(file)) {
                    if (!Slic3r::load_3mf(file.c_str(), file_config, subst, &loaded, true))
                        throw Slic3r::RuntimeError("Loading of a model file failed.");
                    for (Slic3r::ModelObject* object : loaded.objects)
                        object->input_file = file;
                    emit({{"event", "model_loaded"}, {"tag", "PrusaSlicerProjectRead"}, {"path", file},
                          {"message", "The 3MF is a PrusaSlicer project: its geometry, paint and each part's filament are"
                                      " read, as the desktop app reads them; its settings are not"}});
                } else
                loaded = Slic3r::Model::read_from_file(file, &file_config, &subst, strategy, &plates, &presets,
                                                       &is_bbl_3mf);
                if (const std::string app = other_app_project(file); !app.empty())
                    note_other_app_project(file, app, other_app_mixed_filaments(o, loaded, file));
                Slic3r::release_PlateData_list(plates);
                for (Slic3r::Preset* p : presets)
                    delete p;
                // A project 3MF goes first: one later in the list is refused
                // (CLI_FILELIST_INVALID_ORDER, BambuStudio.cpp 1890-1897;
                // OrcaSlicer.cpp 1790-1797), whatever came before it.
                if (is_bbl_3mf && input_index > 0) {
                    r.code    = CLI_FILELIST_INVALID_ORDER;
                    r.message = file_name(file) + " is a project 3MF; give it as the first file.";
                    return r;
                }
            }
        } catch (const std::exception& e) {
            r.code    = CLI_DATA_FILE_ERROR;
            r.message = file_name(file) + ": " + e.what();
            return r;
        }

        // The desktop removes objects whose volume is zero, with a notice
        // (BambuStudio Plater.cpp 8991, OrcaSlicer Plater.cpp 6662).
        if (const int removed = loaded.removed_objects_with_zero_volume(); removed > 0) {
            const std::string msg = std::to_string(removed) + " object(s) with zero volume removed from " + file_name(file);
            emit({{"event", "model_loaded"}, {"tag", "ZeroVolumeObjectsRemoved"}, {"path", file},
                  {"removed", removed}, {"message", msg}});
            r.notes.push_back(msg);
        }
        if (loaded.objects.empty()) {
            // The official CLI skips an empty file ("file is empty",
            // BambuStudio.cpp 2159-2162) and goes on with the others.
            emit({{"event", "model_loaded"}, {"tag", "EmptyModelFileSkipped"}, {"path", file},
                  {"message", "Skipped " + file_name(file) + ": it holds no object"}});
            continue;
        }
        for (const Slic3r::ModelObject* object : loaded.objects)
            note_mesh_state(*object, file);
        if (boost::algorithm::iends_with(file, ".3mf"))
            note_unread_colours(file);

        // The desktop asks whether a very small model is in meters or inches
        // (BambuStudio Plater.cpp 9001-9020, OrcaSlicer Plater.cpp 6665-6684).
        // A command line cannot ask: it says so, and --convert-unit converts.
        if (!o.given_flag("convert_unit")) {
            const char* unit = loaded.looks_like_saved_in_meters() ? "meters"
                             : loaded.looks_like_imperial_units()  ? "inches" : nullptr;
            // --scale applies after the load (cli_run_steps.cpp), so the test
            // above saw the file's size, and a model the run scales to a normal
            // size was still called very small. With --scale, the same test on
            // the size the run slices: an object's volume under 0.2^3 mm^3
            // reads as meters, under 2^3 mm^3 as inches (Model.cpp 979 and
            // 1026 at 56a57d0; the same numbers at f92a7c0 and bac6fd5).
            if (unit && o.given_flag("scale")) {
                const double ratio  = o.cli.opt_float("scale");
                const double factor = ratio > 0. ? ratio * ratio * ratio : 1.;
                bool meters = false, inches = false;
                for (const Slic3r::ModelObject* object : loaded.objects) {
                    const double volume = object->get_object_stl_stats().volume * factor;
                    meters = meters || volume < 0.008;
                    inches = inches || volume < 8.0;
                }
                unit = meters ? "meters" : inches ? "inches" : nullptr;
            }
            if (unit) {
                const std::string msg = "Warning: the object from " + file_name(file) +
                                        " is very small and may be in " + unit +
                                        "; add --convert-unit to scale it to millimeters";
                emit({{"event", "model_warning"}, {"tag", "ModelUnitsLookWrong"}, {"path", file},
                      {"looks_like", unit}, {"message", msg}});
                r.notes.push_back(msg);
                add_failure_reason(r.failure_reason, "The object from " + file_name(file) + " is very small and may be in " +
                                                         unit + "; add --convert-unit to scale it to millimeters.");
            }
        }

        // --load-filament-ids and --clone-objects, per input file
        // (BambuStudio.cpp 2078-2130; OrcaSlicer.cpp 1725-1777).
        int object_extruder_id = 0, clone_count = 1;
        if (loaded_filament_ids.size() > input_index && loaded_filament_ids[input_index] > 0) {
            if (size_t(loaded_filament_ids[input_index]) > load_filaments) {
                r.code    = CLI_INVALID_PARAMS;
                r.message = "--load-filament-ids: filament " + std::to_string(loaded_filament_ids[input_index]) +
                            " for file " + std::to_string(input_index + 1) + " is past the " +
                            std::to_string(load_filaments) + " filament(s) loaded; give --load-filaments with at least " +
                            std::to_string(loaded_filament_ids[input_index]) + " file(s)";
                return r;
            }
            object_extruder_id = loaded_filament_ids[input_index];
        }
        if (clone_objects.size() > input_index && clone_objects[input_index] > 0) {
            if (clone_objects[input_index] > kMaxCloneableSize) {
                r.code    = CLI_INVALID_PARAMS;
                r.message = "--clone-objects: " + std::to_string(clone_objects[input_index]) + " copies for file " +
                            std::to_string(input_index + 1) + " is more than " + std::to_string(kMaxCloneableSize) +
                            "; give " + std::to_string(kMaxCloneableSize) + " copies or fewer";
                return r;
            }
            clone_count = clone_objects[input_index];
        }
        if (clone_count > 1) {
            const size_t object_count = loaded.objects.size();
            for (size_t i = 0; i < object_count; ++i) {
                Slic3r::ModelObject* object = loaded.objects[i];
                for (int c = 1; c < clone_count; ++c) {
                    Slic3r::ModelObject* copy = loaded.add_object(*object);
                    copy->name = object->name + "_" + std::to_string(c + 1);
                }
                object->name = object->name + "_" + std::to_string(1);
            }
        }
        for (Slic3r::ModelObject* object : loaded.objects) {
            if (object_extruder_id != 0)
                object->config.set_key_value("extruder", new Slic3r::ConfigOptionInt(object_extruder_id));
            object->ensure_on_bed();
        }
        for (Slic3r::ModelObject* object : loaded.objects) {
            Slic3r::ModelObject* added = model.add_object(*object);
            added->input_file = file;
        }
        emit({{"event", "model_loaded"}, {"tag", "ModelFileLoaded"}, {"path", file},
              {"objects", loaded.objects.size()},
              {"message", "Loaded " + std::to_string(loaded.objects.size()) + " object(s) from " + file_name(file)}});
    }
    if (model.objects.empty()) {
        r.code    = CLI_NO_SUITABLE_OBJECTS;
        r.message = "The model files hold no object to print; give a file that holds printable objects";
    }
    return r;
}

void desktop_place_on_bed(Slic3r::Model& model, const Slic3r::DynamicPrintConfig& config,
                          std::vector<std::string>* notes) {
    const Slic3r::BoundingBoxf bed = bed_box(config);
    const Slic3r::Vec2d centre = bed.center();
    const Slic3r::Vec3d bed_size = Slic3r::to_3d(bed.size(), 1.0) - 2.0 * Slic3r::Vec3d::Ones();
    std::vector<Slic3r::Polygon> placed;
    for (Slic3r::ModelObject* object : model.objects) {
        // load_files: geometry other than 3MF and AMF is centred on its
        // origin (modifiers left out), and every object is set on the bed
        // (Plater.cpp 9151-9166).
        const bool project_kind = boost::algorithm::iends_with(object->input_file, ".3mf") ||
                                  boost::algorithm::iends_with(object->input_file, ".amf");
        if (!project_kind)
            object->center_around_origin(false);
        object->ensure_on_bed();
        const bool had_instances = !object->instances.empty();
        Slic3r::ModelInstance* new_instance = nullptr;
        if (!had_instances) {
            // load_model_objects: centred again, one instance (9550-9560).
            object->center_around_origin();
            new_instance = object->add_instance();
        }
        // An object far larger than the bed: the desktop scales it down with
        // no choice above 10000 times the bed and asks above 10 times
        // (9566-9590). The command line takes the first and reports the second.
        for (size_t i = 0; i < object->instances.size(); ++i) {
            const Slic3r::Vec3d size  = object->instance_bounding_box(i).size();
            const Slic3r::Vec3d ratio = size.cwiseQuotient(bed_size);
            const double max_ratio = std::max(ratio(0), ratio(1));
            if (max_ratio > 10000) {
                object->scale_mesh_after_creation(float(1. / max_ratio));
                object->origin_translation = Slic3r::Vec3d::Zero();
                object->center_around_origin();
                const std::string msg = "'" + object->name + "' was " + std::to_string(int(max_ratio)) +
                                        " times the bed and was scaled down to fit";
                emit({{"event", "model_loaded"}, {"tag", "ObjectScaledDownToBed"}, {"object", object->name},
                      {"message", msg}});
                if (notes) notes->push_back(msg);
                break;
            } else if (max_ratio > 10) {
                const std::string msg = "Warning: '" + object->name + "' is " + std::to_string(int(max_ratio)) +
                                        " times larger than the bed; --scale scales it";
                emit({{"event", "model_warning"}, {"tag", "ObjectLargerThanBed"}, {"object", object->name},
                      {"message", msg}});
                if (notes) notes->push_back(msg);
            }
        }
        object->ensure_on_bed();
        if (new_instance == nullptr) {
            // Instances the file placed stay where they are — but they are on
            // the plate, so the objects after this one must not land on top
            // of them. The desktop's plate-empty test is the whole model
            // (partplate_list.get_curr_plate()->empty(), Plater.cpp 9646),
            // and the cells it then reads are the ones outside EVERY object
            // of the model (get_empty_cells walks m_model->objects,
            // GLCanvas3D.cpp 6744-6778), the retained ones included. Skipping
            // the push left `placed` holding only the objects this function
            // gave an instance to, so a model file loaded after a project 3MF
            // was placed as if the plate were empty and landed on the
            // project's own geometry at the bed centre.
            for (const Slic3r::ModelInstance* inst : object->instances)
                placed.push_back(object->convex_hull_2d(inst->get_matrix()));
            continue;
        }
        // Auto-placement on load (9600-9625): the bed centre on an empty
        // plate, else the nearest 10 mm cell outside every object already
        // there (GLCanvas3D::get_empty_cells / get_nearest_empty_cell,
        // GLCanvas3D.cpp 6738-6800, step {10, 10} by GLCanvas3D.hpp 1218).
        Slic3r::Vec2d at = centre;
        if (!placed.empty()) {
            const double step = 10.0;
            const double min_x = centre.x() - step * int((centre.x() - bed.min.x()) / step);
            const double min_y = centre.y() - step * int((centre.y() - bed.min.y()) / step);
            std::vector<Slic3r::Vec2d> cells;
            for (double x = min_x; x < bed.max.x() - step / 2; x += step)
                for (double y = min_y; y < bed.max.y() - step / 2; y += step) {
                    const Slic3r::Point p(scale_(x), scale_(y));
                    bool inside = false;
                    for (const Slic3r::Polygon& hull : placed)
                        if (hull.contains(p)) { inside = true; break; }
                    if (!inside)
                        cells.emplace_back(x, y);
                }
            std::stable_sort(cells.begin(), cells.end(), [&](const Slic3r::Vec2d& a, const Slic3r::Vec2d& b) {
                return (a - centre).norm() < (b - centre).norm();
            });
            if (!cells.empty())
                at = cells.front();
            else {
                const double offset = 0.05 * std::max(bed.size().x(), bed.size().y());
                at = centre + Slic3r::Vec2d(offset, offset);
            }
        }
        new_instance->set_offset(Slic3r::Vec3d(at.x(), at.y(), new_instance->get_offset().z()));
        object->invalidate_bounding_box();
        for (const Slic3r::ModelInstance* inst : object->instances)
            placed.push_back(object->convex_hull_2d(inst->get_matrix()));
    }
}

// What another app's project loses on the Bambu Studio engine, which reads
// its geometry and colours as the app does (other_app_project): the
// settings file, with the printer, process and filaments it names, and the
// plates, which the app makes only from a project's settings (Plater.cpp
// 12699-12728 at 7aff212: without them it puts the objects on the plates it
// has, PartPlateList::reload_all_objects). Each object's own settings and
// filament stay (the importer reads Metadata/model_settings.config whatever
// made the file, bbs_3mf.cpp 2364-2371).
//
// From 2.9.2 the app makes one exception: a project it opens alone whose
// settings hold mixed filaments gives it the file's physical colours and
// materials and those mixes (other_app_mixed_filaments), which this run takes
// too (add_filaments_the_model_uses); the filament presets the file names
// are still not kept.
static void note_other_app_project(const std::string& file, const std::string& app, const OtherAppMixedFilaments& mixed) {
    nlohmann::json settings = nlohmann::json::object();
    if (std::string text; read_zip_member(file, "Metadata/project_settings.config", text)) {
        try {
            settings = nlohmann::json::parse(text);
        } catch (...) {
        }
    }
    const auto stated = [&settings](const char* key) {
        const auto it = settings.is_object() ? settings.find(key) : settings.end();
        return it != settings.end() ? *it : nlohmann::json(nullptr);
    };
    const int plates = count_3mf_plates(file);
    std::vector<std::string> parts;
    if (stated("printer_settings_id").is_string())
        parts.push_back("printer '" + stated("printer_settings_id").get<std::string>() + "'");
    if (stated("print_settings_id").is_string())
        parts.push_back("process '" + stated("print_settings_id").get<std::string>() + "'");
    if (stated("filament_settings_id").is_array() && !stated("filament_settings_id").empty())
        parts.push_back(std::to_string(stated("filament_settings_id").size()) +
                        (mixed.empty() ? " filament(s) and their colours"
                                       : " filament preset(s) (their colours and materials are kept, as are its " +
                                             std::to_string(mixed.mixes) + " mixed filament(s))"));
    if (plates > 1)
        parts.push_back(std::to_string(plates) + " plates (every object goes on one plate)");
    std::string dropped = parts.empty() ? std::string("its settings") : "its " + boost::algorithm::join(parts, ", ");
    emit({{"event", "model_loaded"}, {"tag", "ProjectSettingsNotRead"}, {"path", file}, {"application", app},
          {"printer_settings_id", stated("printer_settings_id")}, {"print_settings_id", stated("print_settings_id")},
          {"filament_settings_id", stated("filament_settings_id")}, {"plates", plates},
          {"mixed_filaments_taken", mixed.mixes},
          {"message", file_name(file) + " is a project saved by " + app + ". Bambu Studio reads only the geometry, colours "
                      "and each object's own settings and filament of another app's project" +
                      (mixed.empty() ? std::string() : ", and the colours, materials and mixed filaments of one it opens alone") +
                      ", so this run slices it with the presets the run names. Not kept: " + dropped + "."}});
}

void desktop_center_geometry_3mf(Slic3r::Model& model, const Slic3r::DynamicPrintConfig& config) {
    for (Slic3r::ModelObject* object : model.objects)
        object->ensure_on_bed();
    model.center_instances_around_point(bed_box(config).center());
}

std::vector<std::string> loader_side_files(const std::string& path, bool model_file) {
    namespace fs = boost::filesystem;
    std::vector<std::string> out;
    const fs::path dir = fs::path(path).parent_path();
    if (boost::algorithm::iends_with(path, ".obj")) {
        ObjParser::ObjData data;
        if (!ObjParser::objparse(path.c_str(), data))
            return out;
        for (const std::string& name : data.mtllibs) {
            if (name.empty())
                continue;
#ifdef ENGINE_BAMBU
            // load_obj (OBJ.cpp 49-76 at 5873b5f): a leading "./" dropped,
            // then resolved case-insensitively, beside the OBJ when relative.
            std::wstring wide = boost::locale::conv::to_utf<wchar_t>(name, "UTF-8");
            if (boost::istarts_with(wide, "./"))
                boost::replace_first(wide, "./", "");
            const fs::path requested(wide);
            const fs::path mtl = requested.is_absolute() ?
                Slic3r::resource_path::resolve_existing_path_case_insensitive(requested, "export check: mtllib") :
                Slic3r::resource_path::resolve_existing_relative_path_case_insensitive(dir, requested, "export check: mtllib");
            if (mtl.empty())
                continue;
            out.push_back(mtl.string());
            if (!model_file)
                continue;
            // obj_to_textured_mesh (OBJ.cpp 342-358): each map_Kd, resolved
            // the same way beside the OBJ (Model.cpp 336-339).
            ObjParser::MtlData mtl_data;
            if (!ObjParser::mtlparse(mtl.string().c_str(), mtl_data))
                continue;
            for (const auto& entry : mtl_data.new_mtl_unmap) {
                if (!entry.second || entry.second->map_Kd.empty())
                    continue;
                const fs::path tex_requested(entry.second->map_Kd);
                const fs::path tex = tex_requested.is_absolute() ?
                    Slic3r::resource_path::resolve_existing_path_case_insensitive(tex_requested, "export check: map_Kd") :
                    Slic3r::resource_path::resolve_existing_relative_path_case_insensitive(dir, tex_requested, "export check: map_Kd");
                if (!tex.empty())
                    out.push_back(tex.string());
            }
#else
            // load_obj (OBJ.cpp 37-66 at 31f6803): the name as given when that
            // exists, else the OBJ's folder + "/" + the name.
            const fs::path as_given(name);
            const fs::path beside(dir.string() + "/" + name);
            if (fs::exists(as_given))
                out.push_back(as_given.string());
            else if (fs::exists(beside))
                out.push_back(beside.string());
#endif
        }
        return out;
    }
#ifdef ENGINE_BAMBU
    if (model_file && (boost::algorithm::iends_with(path, ".glb") || boost::algorithm::iends_with(path, ".gltf") ||
                       boost::algorithm::iends_with(path, ".fbx"))) {
        // load_assimp_textured_model (AssimpImport.cpp 56-82, 154-166,
        // 225-247, 270-318): the same import, with every file Assimp opens
        // (a glTF's buffers, say) recorded, then each material's external
        // diffuse or base-colour texture as collect_materials resolves it.
        // DefaultIOSystem is final: wrap it and forward.
        struct Recorder : Assimp::IOSystem {
            Assimp::DefaultIOSystem   io;
            std::vector<std::string>* seen = nullptr;
            bool Exists(const char* file) const override { return io.Exists(file); }
            char getOsSeparator() const override { return io.getOsSeparator(); }
            bool ComparePaths(const char* one, const char* second) const override { return io.ComparePaths(one, second); }
            void Close(Assimp::IOStream* stream) override { io.Close(stream); }
            Assimp::IOStream* Open(const char* file, const char* mode = "rb") override {
                Assimp::IOStream* stream = io.Open(file, mode);
                if (stream)
                    seen->push_back(file);
                return stream;
            }
        };
        Assimp::Importer importer;
        auto* recorder = new Recorder;   // the importer owns it
        recorder->seen = &out;
        importer.SetIOHandler(recorder);
        unsigned int flags = aiProcess_Triangulate | aiProcess_GenNormals | aiProcess_PreTransformVertices |
                             aiProcess_SortByPType;
        if (boost::algorithm::iends_with(path, ".fbx") || boost::algorithm::iends_with(path, ".glb"))
            flags |= aiProcess_FlipUVs;
        importer.SetPropertyInteger(AI_CONFIG_PP_SBP_REMOVE, aiPrimitiveType_POINT | aiPrimitiveType_LINE);
        importer.SetPropertyBool(AI_CONFIG_PP_PTV_KEEP_HIERARCHY, true);
        if (boost::algorithm::iends_with(path, ".fbx")) {
            importer.SetPropertyBool(AI_CONFIG_IMPORT_FBX_READ_ALL_GEOMETRY_LAYERS, true);
            importer.SetPropertyBool(AI_CONFIG_IMPORT_FBX_READ_MATERIALS, true);
            importer.SetPropertyBool(AI_CONFIG_IMPORT_FBX_READ_TEXTURES, true);
            importer.SetPropertyBool(AI_CONFIG_IMPORT_FBX_READ_ANIMATIONS, false);
            importer.SetPropertyBool(AI_CONFIG_IMPORT_FBX_READ_LIGHTS, false);
            importer.SetPropertyBool(AI_CONFIG_IMPORT_FBX_READ_CAMERAS, false);
        }
        const aiScene* scene = importer.ReadFile(path, flags);
        if (!scene)
            return out;
        for (unsigned int i = 0; i < scene->mNumMaterials; ++i) {
            const aiMaterial* material = scene->mMaterials[i];
            if (!material)
                continue;
            aiString texture;
            const bool has = (material->GetTextureCount(aiTextureType_DIFFUSE) > 0 &&
                              material->GetTexture(aiTextureType_DIFFUSE, 0, &texture) == AI_SUCCESS) ||
                             (material->GetTextureCount(aiTextureType_BASE_COLOR) > 0 &&
                              material->GetTexture(aiTextureType_BASE_COLOR, 0, &texture) == AI_SUCCESS);
            if (!has || scene->GetEmbeddedTexture(texture.C_Str()))
                continue;
            const fs::path resolved =
                Slic3r::resource_path::resolve_external_resource_path(dir, texture.C_Str(), "export check: texture");
            if (!resolved.empty())
                out.push_back(resolved.string());
        }
    }
#endif
    return out;
}

nlohmann::json object_mesh_facts(const Slic3r::ModelObject& object, const std::string& file) {
    using json = nlohmann::json;
    Slic3r::TriangleMesh mesh = object.raw_mesh();   // volume() is not const in these engines
    const Slic3r::BoundingBoxf3 box = mesh.bounding_box();
    const Slic3r::Vec3d size = box.size();
    const double volume = mesh.volume();
    const auto& stats = mesh.stats();
    json out = {{"name", object.name},
                {"size_x", size.x()}, {"size_y", size.y()}, {"size_z", size.z()},
                {"min_x", box.min.x()}, {"min_y", box.min.y()}, {"min_z", box.min.z()},
                {"max_x", box.max.x()}, {"max_y", box.max.y()}, {"max_z", box.max.z()},
                {"number_of_facets", mesh.facets_count()},
                // Bambu Studio's manifold() leaves the open edges out, which it
                // counts apart (TriangleMesh.hpp 89-91 at 7aff212); the Orca
                // engines' is "no open edges".
                {"manifold", stats.manifold() && stats.open_edges == 0},
                {"open_edges", stats.open_edges},
                {"number_of_parts", stats.number_of_parts},
                {"volume", volume}};
#ifdef ENGINE_BAMBU
    out["non_manifold_edges"]    = stats.non_manifold_edges;
    out["non_manifold_vertices"] = stats.non_manifold_vertices;
#endif
    json repaired = json::object();
    const Slic3r::RepairedMeshErrors& fixed = stats.repaired_errors;
    if (fixed.degenerate_facets > 0) repaired["degenerate_facets"] = fixed.degenerate_facets;
    if (fixed.edges_fixed > 0)       repaired["edges_fixed"]       = fixed.edges_fixed;
    int removed = fixed.facets_removed;
    // The engines no longer keep what the STL import repairs (from_stl's counts
    // are compiled out, TriangleMesh.cpp 209-228 at 7aff212, 202-221 at 74449c7,
    // 186-205 at e8f1aa0). The import drops degenerate and unconnected
    // triangles, so what is gone is the file's own count less the mesh's.
    if (stl_file stl; removed == 0 && boost::algorithm::iends_with(file, ".stl") && stl_open(&stl, file.c_str()))
        removed = std::max(0, stl.stats.original_num_facets - int(mesh.facets_count()));
    if (removed > 0)                 repaired["facets_removed"]    = removed;
    if (fixed.facets_reversed > 0)   repaired["facets_reversed"]   = fixed.facets_reversed;
    if (fixed.backwards_edges > 0)   repaired["backwards_edges"]   = fixed.backwards_edges;
    out["repaired"] = repaired;
    out["looks_like"] = volume < 0.008 ? json("meters") : volume < 8.0 ? json("inches") : json(nullptr);
    return out;
}

/// What the load did to a mesh and what the slice will make of it: the
/// desktop shows the repairs on the object ("%1$d errors repaired",
/// GUI_ObjectList.cpp 549 at 56a57d0, 633 at f92a7c0, 618 at bac6fd5) and
/// the open edges beside it; a command line has only its events.
static void note_mesh_state(const Slic3r::ModelObject& object, const std::string& file) {
    const nlohmann::json facts = object_mesh_facts(object, file);
    const std::string name = file_name(file);
    if (!facts["repaired"].empty()) {
        std::string list;
        for (const auto& [what, count] : facts["repaired"].items())
            list += (list.empty() ? "" : ", ") + what + " " + std::to_string(count.get<int>());
        emit({{"event", "model_warning"}, {"tag", "MeshRepaired"}, {"path", file}, {"repaired", facts["repaired"]},
              {"number_of_facets", facts["number_of_facets"]},
              {"message", "The mesh from " + name + " was repaired when it was read (" + list +
                          "); the slice uses the repaired mesh of " + std::to_string(facts["number_of_facets"].get<size_t>()) +
                          " triangles."}});
    }
    if (facts["open_edges"].get<int>() > 0)
        emit({{"event", "model_warning"}, {"tag", "MeshNotClosed"}, {"path", file}, {"open_edges", facts["open_edges"]},
              {"message", "The mesh from " + name + " is not a closed solid (" +
                          std::to_string(facts["open_edges"].get<int>()) + " open edges); the slice may miss or fill in parts of it."}});
#ifdef ENGINE_BAMBU
    // A closed mesh can still be no solid body: an edge of more than two
    // triangles, or a point where surfaces touch. Only this engine counts them
    // (MeshDiagnostics.cpp 419 and 450 at 7aff212); the Orca engines count open
    // edges alone (TriangleMesh.hpp 89 at 74449c7, 83 at 4e2cec3).
    const int edges = facts["non_manifold_edges"].get<int>(), vertices = facts["non_manifold_vertices"].get<int>();
    if (edges > 0 || vertices > 0) {
        std::string what;
        if (edges > 0)
            what = std::to_string(edges) + " edge(s) shared by more than two triangles";
        if (vertices > 0)
            what += (what.empty() ? "" : " and ") + std::to_string(vertices) + " point(s) where surfaces touch";
        emit({{"event", "model_warning"}, {"tag", "MeshNotManifold"}, {"path", file},
              {"non_manifold_edges", edges}, {"non_manifold_vertices", vertices},
              {"message", "The mesh from " + name + " is non-manifold: it has " + what +
                          "; the slice may miss or fill in parts of it there."}});
    }
#endif
    if (object.volumes.size() == 1 && facts["number_of_parts"].get<int>() > 1)
        emit({{"event", "model_warning"}, {"tag", "ModelHasSeveralBodies"}, {"path", file},
              {"number_of_parts", facts["number_of_parts"]},
              {"message", name + " holds " + std::to_string(facts["number_of_parts"].get<int>()) +
                          " separate bodies; they are sliced as one object with one set of settings."}});
}

/// Colour data in a 3MF that no engine's command-line reader imports, said
/// rather than dropped in silence:
///  - a colour on single triangles (the 3MF colour groups: `pid`/`p1` on a
///    triangle). Bambu Studio parses them only for a dialog of its desktop
///    (bbs_3mf.cpp 4430, Plater.cpp 12561-12774 at 56a57d0); OrcaSlicer and
///    Snapmaker Orca read one colour per object and never the triangles'
///    (bbs_3mf.cpp 3947 at f92a7c0, 3616 at bac6fd5);
///  - PrusaSlicer's colour changes and pauses by height: the reader's own
///    code for them is switched off (Format/3mf.cpp 1374 at 56a57d0, 1420 at
///    f92a7c0, 1371 at bac6fd5), in the desktop apps too.
/// The colours of the 3MF colour groups on the triangles of `file`
/// (pid="G" p1="C"), up to `enough` of them.
static std::set<std::string> triangle_colours(const std::string& file, size_t enough) {
    std::set<std::string> colours;
    std::string xml;
    if (!read_zip_member(file, "3D/3dmodel.model", xml))
        return colours;
    const std::string_view text(xml);
    // The next search starts after the tag just read, so no byte is read
    // twice (a comment full of "<triangle " has no ">" until its end).
    size_t end = 0;
    for (size_t at = text.find("<triangle "); at != std::string_view::npos && colours.size() < enough;
         at = text.find("<triangle ", end + 1)) {
        end = text.find('>', at);
        if (end == std::string_view::npos)
            break;
        const std::string_view tag = text.substr(at, end - at);
        const size_t pid = tag.find(" pid=\"");
        if (pid == std::string_view::npos)
            continue;
        // The group and the colour in it: pid="G" p1="C".
        const size_t p1 = tag.find(" p1=\"");
        colours.insert(std::string(tag.substr(pid, tag.find('"', pid + 6) - pid)) + "/" +
                       (p1 == std::string_view::npos ? std::string() : std::string(tag.substr(p1, tag.find('"', p1 + 5) - p1))));
    }
    return colours;
}

static void note_unread_colours(const std::string& file) {
    {
        if (triangle_colours(file, 2).size() > 1)
            emit({{"event", "model_warning"}, {"tag", "ColoursNotImported"}, {"path", file}, {"what", "triangle_colours"},
                  {"message", file_name(file) + " colours single triangles (3MF colour groups). No engine's command line"
                              " imports a colour for a triangle, so those faces print in their object's filament; paint"
                              " the model in the slicer's desktop app, or give each colour its own part."}});
    }
    std::string changes;
    if (read_zip_member(file, "Metadata/Prusa_Slicer_custom_gcode_per_print_z.xml", changes)) {
        size_t count = 0;
        for (size_t at = changes.find("<code "); at != std::string::npos; at = changes.find("<code ", at + 6))
            ++count;
        if (count > 0)
            emit({{"event", "model_warning"}, {"tag", "ColoursNotImported"}, {"path", file}, {"what", "height_changes"},
                  {"count", count},
                  {"message", file_name(file) + " has " + std::to_string(count) + " PrusaSlicer colour change(s) or pause(s) by"
                              " height. They are not imported: the engines' PrusaSlicer reader does not read them."}});
    }
}

nlohmann::json model_file_facts(const std::string& path) {
    nlohmann::json out = nlohmann::json::array();
    // As model_file_has_objects: the loaders' own printing goes to stderr.
    struct StdoutToStderr {
        std::streambuf* out = std::cout.rdbuf(std::cerr.rdbuf());
        ~StdoutToStderr() { std::cout.rdbuf(out); }
    } quiet;
    try {
        Slic3r::Model m;
        if (is_step(path)) {
            m = Slic3r::Model::read_from_step(path, Slic3r::LoadStrategy::LoadModel, nullptr, nullptr,
                                              [](Slic3r::Step&, double& l, double& a, bool& s) -> int { l = 0.003; a = 0.5; s = false; return 1; },
                                              0.003, 0.5, false);
        } else {
            Slic3r::DynamicPrintConfig file_config;
            Slic3r::ConfigSubstitutionContext subst(Slic3r::ForwardCompatibilitySubstitutionRule::Enable);
            Slic3r::PlateDataPtrs plates;
            std::vector<Slic3r::Preset*> presets;
            bool is_bbl_3mf = false;
            m = Slic3r::Model::read_from_file(path, &file_config, &subst, Slic3r::LoadStrategy::LoadModel, &plates, &presets,
                                              &is_bbl_3mf);
            Slic3r::release_PlateData_list(plates);
            for (Slic3r::Preset* p : presets)
                delete p;
        }
        for (const Slic3r::ModelObject* object : m.objects)
            out.push_back(object_mesh_facts(*object, path));
    } catch (...) {
        return nlohmann::json::array();
    }
    return out;
}

bool model_file_has_objects(const std::string& path) {
    // The STEP loader's progress indicator prints "Progress: N%" lines to
    // std::cout (StepProgressIncdicator::Show, BambuStudio STEP.hpp 100-102
    // at 02.08.02.61, OrcaSlicer STEP.hpp 80-82 at 2.4.2): they go to stderr.
    struct StdoutToStderr {
        std::streambuf* out = std::cout.rdbuf(std::cerr.rdbuf());
        ~StdoutToStderr() { std::cout.rdbuf(out); }
    } quiet;
    try {
        Slic3r::Model m = is_step(path)
            ? Slic3r::Model::read_from_step(path, Slic3r::LoadStrategy::LoadModel, nullptr, nullptr,
                                            [](Slic3r::Step&, double& l, double& a, bool& s) -> int { l = 0.003; a = 0.5; s = false; return 1; },
                                            0.003, 0.5, false)
            : Slic3r::Model::read_from_file(path, nullptr, nullptr, Slic3r::LoadStrategy::LoadModel);
        return !m.objects.empty();
    } catch (...) {
        return false;
    }
}

} // namespace slicer_cli
