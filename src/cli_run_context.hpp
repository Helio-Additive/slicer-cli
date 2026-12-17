#pragma once

#include "cli_staging_folders.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

struct CliOptions;
namespace Slic3r { class DynamicPrintConfig; }

namespace slicer_cli {

struct AssembleList;
struct ModeArgs;

/// The official arrange switches given on the command line (cli_options.hpp).
struct ArrangeSwitches {
    bool enable_timelapse            = false;   // --enable-timelapse
    bool allow_rotations             = false;   // --allow-rotations (see below)
    bool allow_multicolor_oneplate   = true;    // --allow-multicolor-oneplate
    bool avoid_extrusion_cali_region = false;   // --avoid-extrusion-cali-region
    /// --align-to-y-axis, a flag of OrcaSlicer from 2.5: only when given does it
    /// replace the printer-structure default (OrcaSlicer.cpp 1631-1634 at f92a7c0).
    std::optional<bool> align_to_y_axis;
};

/// --downward-check's result: the official checks every plate once per run
/// (BambuStudio.cpp 4645-4658, 4779-4790), so a --slice 0 run checks on its
/// first pass and every later pass reports the same.
struct DownwardRun {
    bool done = false;
    std::vector<std::string> printers, failed;
    bool sequence_plate = false;
    bool multi_nozzle_diameters = false;
    std::vector<std::string> no_tpu285;
};

/// Another app's project whose physical filaments and mixed filaments the
/// Bambu Studio engine takes, as Bambu Studio 2.9.2 does when it opens such a
/// project alone (other_app_mixed_filaments, cli_model_load.hpp). Empty when
/// the app would not take them.
struct OtherAppMixedFilaments {
    std::vector<std::string> colours;   // filament_colour of the physical slots, as the file states them
    std::vector<std::string> types;     // filament_type of the physical slots; may be shorter
    std::string definitions;            // mixed_filament_definitions
    size_t mixes = 0;                   // the mixed filaments the app makes from them
    bool empty() const { return mixes == 0; }
};

struct CliRunContext {
    // The run arranged objects on a plate: the plate pictures a project came
    // with no longer show it (export_sliced_3mf).
    bool objects_arranged = false;

    // The plates of the exported project 3MF that have no picture
    // (export_sliced_3mf); result.json states them. Unset when no project
    // was exported.
    std::optional<std::vector<int>> plates_without_pictures;
    // The plates whose main picture this run drew (export_sliced_3mf).
    std::optional<std::vector<int>> plates_with_drawn_pictures;

    // The settings the named presets resolve to, computed once per run (loading a
    // profiles tree takes seconds) and applied to every plate.
    std::unique_ptr<Slic3r::DynamicPrintConfig> g_preset_config;
    // Set while the named presets are resolved again for another app's
    // project with mixed filaments (add_filaments_the_model_uses).
    OtherAppMixedFilaments g_other_app_mixed;

    // --load-assemble-list: the list's plates and objects, built once per run
    // before the plate loop (as BambuStudio.cpp 2165-2188 builds them before
    // its own); each plate's slice copies its objects out.
    std::unique_ptr<slicer_cli::AssembleList> g_assemble;

    /// The parts of an assemble list the run is building — the ones its loaders
    /// have read, in the order they read them — or, if the build turned the list
    /// down, those same parts: they were read while it was built, and a refusal
    /// then writes result.json too, from run_slice_mode or from its caller. Those
    /// parts and the files their loaders read beside them are the run's own inputs
    /// by then, so the write is held back for them as it is for a built list's. A
    /// part no loader opened is not here: nothing read it, and reading it beside
    /// the input list can hold the run (a part that is a pipe). Empty while no
    /// assemble list is in hand.
    std::vector<std::string> g_assemble_pending_sources;

    /// --skip-useless-pick (BambuStudio only), read where the export fills the plate.
    bool g_skip_useless_pick = false;

    /// The printer model id the desktop app stores per plate for presets picked
    /// by name (Preset::get_printer_type, Plater.cpp 22261 at 5873b5f).
    std::string g_preset_printer_model_id;

    /// The run's command line, for result.json never to write over a file it
    /// reads (set once parsing starts), and its words as typed: a refused command
    /// line may stop parsing before it reaches the flag that names the file.
    const CliOptions* g_result_json_options = nullptr;
    /// The modes' own files (--layout JSON, --engine-info FILE): named to the run
    /// to read like the settings files, and not held by CliOptions.
    const slicer_cli::ModeArgs* g_result_json_mode = nullptr;
    std::vector<std::string> g_command_line_words;
    bool g_command_line_parsed = false;   // the whole command line was read

    ArrangeSwitches g_arrange_switches;

    /// --export-statistics, a flag of OrcaSlicer from 2.5: each sliced plate's

    /// statistics as JSON, next to its G-code and inside an exported project.

    bool export_statistics = false;
    /// An arrange of this run ran without rotations (OrcaSlicer.cpp 5556, 6028
    /// at f92a7c0): the refusal of a plate with nothing inside names --allow-rotations.
    bool arranged_without_rotations = false;

    DownwardRun g_downward_run;

#ifdef ENGINE_SNAPMAKER
    /// The filament-id remap a printer switch leaves behind, and the filament total
    /// it maps into. The desktop applies it to every volume's painted facets when
    /// the filament count changes (references/SnapmakerOrca/src/slic3r/GUI/Plater.cpp:22180-22290
    /// at bac6fd5); the remap is built by
    /// PresetBundle::update_multi_material_filament_presets (PresetBundle.cpp:3983-4094).
    std::vector<unsigned int> g_filament_id_remap;
    size_t                    g_filament_id_total = 0;
    // The desktop remaps only when the filament count changes (on_filaments_change);
    // a run without a printer switch that changes it leaves the paint alone.
    bool                      g_filament_count_changed = false;

#endif

    /// Whether this file was made by BambuStudio, so BambuStudio's own meaning of a
    /// value applies to it and no one else's. Set from the maker check (on the
    /// Bambu Studio build: a Bambu project, which result.json's process_switch
    /// reason reads).
    bool g_file_made_by_bambustudio = false;
    RunStagingFolders run_staging;
};

} // namespace slicer_cli
