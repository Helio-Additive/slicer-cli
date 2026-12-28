// cli_model_load.hpp — model files other than a project 3MF.
//
// A project 3MF (one that carries Metadata/project_settings.config) loads in
// cli_load_slice_inputs.cpp. Every other model file loads here: STL, OBJ, AMF, a
// 3MF that holds only geometry, STEP, and on the BambuStudio build GLB, glTF
// and FBX; several of them in one call. Placement on the bed is the desktop
// app's (desktop_place_on_bed) unless --arrange 0 or 1 is given: then the
// file's own coordinates are kept (and 1 arranges them).
#pragma once

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"

#include "cli_options.hpp"
#include "cli_run_context.hpp"

namespace slicer_cli {

/// What a .3mf path is, before anything loads it. `Unreadable` is its own
/// answer, not "geometry only": the official CLI checks that every input
/// exists before it loads one (BambuStudio.cpp 1855-1860 at 5873b5f;
/// OrcaSlicer.cpp 1755-1760 at f92a7c0) and leaves a file it cannot open to
/// the loader, so a .3mf that cannot be read is neither a project (which
/// carries its own settings) nor geometry only.
enum class ThreeMfKind {
    NotA3mf,       // not a .3mf at all
    Project,       // holds Metadata/project_settings.config (is_bbl_3mf true)
    GeometryOnly,  // holds no project settings, as the official CLI treats it
                   // (is_bbl_3mf false; BambuStudio.cpp 2075-2131 at 5873b5f),
                   // or a settings file that names no printer, or (on the
                   // Bambu Studio engine) another app's project
    Unreadable,    // missing, or not a readable zip archive
};

/// Classify `path`. Only a .3mf is opened; every other path is NotA3mf.
ThreeMfKind classify_3mf(const std::string& path);

/// The app that saved a 3MF project when the Bambu Studio engine reads only
/// its geometry: a project 3MF whose Application is not Bambu Studio's.
/// Empty for any other file, and on the other engines.
std::string other_app_project(const std::string& path);

/// Another app's project whose filaments and mixed filaments the Bambu
/// Studio engine takes, as Bambu Studio 2.9.2 does: the project is the run's
/// only input, opened into an empty scene, its settings hold mixed
/// filaments for at least two physical ones, and its colours are not the 3MF
/// colour groups the app turns into a colour preview instead. Empty for any
/// other file, and on the other engines.
OtherAppMixedFilaments other_app_mixed_filaments(const CliOptions& o, const Slic3r::Model& model, const std::string& file);

/// A model file kind slicer-cli can load on this engine.
bool is_loadable_model_file(const std::string& path);

/// Both layout commands accept the same formats as the slice command.
Slic3r::Model load_layout_model(const std::string& path);

/// The model extensions this engine loads, for messages ("stl, obj, ...").
std::string loadable_model_extensions();

// The files a model loader opens beside the model itself, as that loader
// resolves them; files it would not find are left out. Both engines' load_obj
// reads an OBJ's mtllib files. For a model file (not an assemble-list part,
// which cli_assemble reads with the mesh-only load_obj) BambuStudio's
// Model::read_from_file also reads the map_Kd textures those name
// (obj_to_textured_mesh). The other loaders read only the file itself.
std::vector<std::string> loader_side_files(const std::string& path, bool model_file);

struct ModelLoadResult {
    int         code = 0;        // 0, or the official CLI_* code
    std::string message;         // why, when code != 0
    std::vector<std::string> notes;  // what changed on load, one sentence each
    std::string failure_reason;      // what can make the plate fail (a model that looks saved in meters or inches): result.json error_reason
};

/// Loads `files` (each a geometry file) into `model` the official CLI's way
/// (BambuStudio.cpp 1855-2163; OrcaSlicer.cpp 1537-1810): read_from_file
/// one file after the other, objects without instances as the desktop
/// loads them (the caller places them or adds default instances), with
/// --clone-objects and --load-filament-ids applied per file and each object
/// put on the bed. `first_index` is the input position of files[0], for
/// those two per-file lists. Emits the load events.
ModelLoadResult load_geometry_files(const CliOptions& o, const std::vector<std::string>& files,
                                    size_t first_index, Slic3r::Model& model);

/// True when the model file at `path` (not a project 3MF) reads with at
/// least one object, as --engine-info checks it. Nothing the loader prints
/// reaches stdout, which holds --engine-info's JSON only.
bool model_file_has_objects(const std::string& path, std::string& error);

/// What the official command lines print about an object for --info
/// (ModelObject::print_info, Model.cpp 3148-3190 at 56a57d0, 2564-2603 at
/// f92a7c0, 2550-2589 at bac6fd5), as JSON under the same names: size_*,
/// min_*, max_*, number_of_facets, manifold, open_edges, the repair counts
/// that are not zero, number_of_parts and volume. `looks_like` is "meters"
/// or "inches" when the volume is under the desktop's limit for that
/// question (Model.cpp 979 and 1026 at 56a57d0), else null. `file` is the file
/// the object was read from; an STL's own triangle count is read from it.
nlohmann::json object_mesh_facts(const Slic3r::ModelObject& object, const std::string& file);

/// object_mesh_facts of every object in the file at `path`, read with the
/// slice path's loader; an empty array when it does not read. Nothing the
/// loader prints reaches stdout.
nlohmann::json model_file_facts(const std::string& path);

/// The desktop app's placement of loaded geometry when nothing arranges it
/// (Plater::priv::load_files and load_model_objects, BambuStudio Plater.cpp
/// 9151-9166 and 9530-9660 at 5873b5f; OrcaSlicer Plater.cpp 6656-6839 and
/// 7020-7140 at 31f6803): each object centred on its own origin and dropped
/// onto the bed, the first at the bed's centre, every next one at the
/// nearest free 10 mm cell (GLCanvas3D::get_nearest_empty_cell). "Free" is
/// outside every object already on the plate, whether the file placed it or
/// this function did.
void desktop_place_on_bed(Slic3r::Model& model, const Slic3r::DynamicPrintConfig& config,
                          std::vector<std::string>* notes = nullptr);

/// The desktop's placement of a 3MF that holds only geometry: its objects
/// keep their layout, moved as one around the bed centre
/// (center_instances_around_point, BambuStudio Plater.cpp 9183-9185).
void desktop_center_geometry_3mf(Slic3r::Model& model, const Slic3r::DynamicPrintConfig& config);

} // namespace slicer_cli
