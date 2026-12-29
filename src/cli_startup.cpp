#include "cli_startup.hpp"
// Bambu 2.9.1 Log.hpp occupies boost/log/trivial.hpp's include guard, so boost's
// severity types must be declared before any engine header (as the engine's own Log.cpp does).
#include <boost/log/trivial.hpp>
#include "libslic3r/Utils.hpp"

#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <boost/filesystem.hpp>
#include <boost/algorithm/string/predicate.hpp>
// boost::nowide::nowide_filesystem: <boost/nowide/filesystem.hpp> since Boost
// 1.73 (OrcaSlicer.cpp 44); the older bundled Nowide calls the header
// integration/filesystem.hpp (BambuStudio.cpp 43).
#if __has_include(<boost/nowide/filesystem.hpp>)
#include <boost/nowide/filesystem.hpp>
#else
#include <boost/nowide/integration/filesystem.hpp>
#endif

#include "cli_gcode_timing.hpp"
#include "calib_args.hpp"
#include "layout_plan.hpp"
#include "cli_layout_command.hpp"
#include "cli_options.hpp"
#include "cli_command_line.hpp"
#include "cli_model_load.hpp"
#include "cli_run_steps.hpp"
#include "cli_simplify.hpp"
#include "cli_list_flags.hpp"
#include "cli_assemble.hpp"
#include "cli_file_info.hpp"
#include "cli_plate_plan.hpp"
#include "cli_named_presets.hpp"
#include "cli_run_cleanup.hpp"
#include "cli_result_json.hpp"
#include "cli_run_context.hpp"
#include "cli_preset_staging.hpp"
#include "cli_list_settings.hpp"
#include "cli_presets_catalog.hpp"
#include "cli_project_archive.hpp"
#include "cli_printer_catalog.hpp"
#include <nlohmann/json.hpp>
#include "cli_events.hpp"
#include "cli_user_presets.hpp"

namespace slicer_cli {

static void print_usage(const char* prog_name) {
    slicer_cli::print_help(std::cout, prog_name);
}

// A refusal before anything loads: under --slice it leaves result.json
// in --outputdir too, as every --slice run does (the official records the
// reason of an early exit the same way, record_exit_reson,
// BambuStudio.cpp 1697; OrcaSlicer.cpp 1387). Without --slice: exit 1.
static int refuse_run(CliRunContext& context, const CliOptions& o, int code, const std::string& sentence) {
    std::cerr << "Error: " << sentence << "\n";
    if (!o.slice_mode)
        return 1;
    const std::string dir = o.outputdir.empty() ? "." : o.outputdir;
    boost::system::error_code mk;
    boost::filesystem::create_directories(dir, mk);
    write_result_json(context, dir, code, o.slice_plate, cli_error_sentence(code) + " " + sentence, {}, 0, 0);
    return code;
}

std::optional<int> run_timing_or_initialize_logging(int argc, char** argv) {
    // Timing needs the same UTF-8 paths and the engine's resources root as the
    // other modes (an Orca-derived import reads info/nozzle_info.json through
    // Print::get_hrc_by_nozzle_type, Print.cpp 4630 at the Orca pin), but
    // returns before logging or any slicing path.  Quiet: its stdout and
    // stderr are the one JSON document and nothing.
    if (slicer_cli::gcode_timing_requested(argc, argv)) {
        try {
            // UTF-8 paths first: resource discovery converts the executable's
            // path with root.string(), which on Windows needs this locale for
            // a non-ASCII install directory (BambuStudio.cpp 1510-1523).
            boost::nowide::nowide_filesystem();
            configure_engine_resources(argv[0], /*quiet=*/true);
        } catch (...) {
            // Timing owns stdout: either step may throw before the command's
            // own boundary, so keep its one-document contract.
            return slicer_cli::write_gcode_timing_unavailable();
        }
        return slicer_cli::run_gcode_timing_command(argc, argv);
    }
    try {
        boost::nowide::nowide_filesystem();
    } catch (const std::runtime_error& ex) {
        std::cerr << "boost::nowide::nowide_filesystem failed; slicer-cli stops here.\n" << ex.what() << "\n";
        return CLI_ENVIRONMENT_ERROR;
    }
    // Initialize libslic3r
    Slic3r::set_logging_level(3); // Info level
    boost::log::core::get()->set_logging_enabled(true);
    return std::nullopt;
}

std::optional<int> parse_startup_options(CliRunContext& context, int argc, char** argv, CliOptions& o,
        ModeArgs& mode_args) {
    for (int i = 1; i < argc; ++i)
        context.g_command_line_words.emplace_back(argv[i]);

    // subcommand: slicer_cli layout capabilities --json
    if (argc >= 3 && std::string(argv[1]) == "layout" && std::string(argv[2]) == "capabilities") {
        if (argc != 4 || std::string(argv[3]) != "--json") {
            std::cerr << "Usage: " << argv[0] << " layout capabilities --json\n";
            // With --slice among the other words the refusal still leaves
            // result.json, as every refused --slice command line does (the
            // parse refusal below): the parser's own first pass finds --slice
            // and --outputdir in the words after the subcommand.
            // The subcommand's own --json is not a flag of the slice.
            std::vector<char*> rest{argv[0]};
            for (int i = 3; i < argc; ++i)
                if (!(i == 3 && std::string(argv[i]) == "--json"))
                    rest.push_back(argv[i]);
            CliOptions probe;
            slicer_cli::ModeArgs probe_mode;
            slicer_cli::ParseRefusal probe_refusal;
            (void) slicer_cli::parse_command_line((int)rest.size(), rest.data(), probe, probe_mode, probe_refusal);
            if (probe.slice_mode || probe.slice_given) {
                const std::string dir = probe.outputdir.empty() ? "." : probe.outputdir;
                boost::system::error_code mk;
                boost::filesystem::create_directories(dir, mk);
                context.g_result_json_options = &probe;
                context.g_result_json_mode = &probe_mode;
                write_result_json(context, dir, CLI_INVALID_PARAMS, probe.slice_mode ? std::max(0, probe.slice_plate) : 0,
                                  cli_error_sentence(CLI_INVALID_PARAMS) +
                                      " layout capabilities takes --json and nothing else; run the slice without it.",
                                  {}, 0, 0);
                return CLI_INVALID_PARAMS;
            }
            return 1;
        }
        layout_plan::install_cancellation_handler();  // ignore SIGPIPE so write failures surface as errors
        boost::log::core::get()->set_logging_enabled(false);
        return layout_plan::run_capabilities();
    }

    // A run that is killed cannot remove its staging folders, and each holds
    // up to the input's embedded G-code (the loader extracts
    // Metadata/plate_1.gcode into it: 175 MB on the OrcaSlicer build with the
    // corpus 44e597511c7d5abd.3mf). Bound a slice with `timeout` — SIGTERM —
    // or kill it, and on a tmpfs /tmp that is RAM left behind. The folders of
    // runs that are gone go now, before this run makes its own. No SIGTERM or
    // SIGHUP handler is installed to remove this run's: the run holds ~30
    // threads, and fork() in a handler (what an `rm -rf` child needs) runs
    // glibc's atfork handlers and takes the malloc arena locks, so a signal
    // that lands while any thread holds one blocks the handler on a futex for
    // ever — a plugin that ends a run with SIGTERM would then wait for ever.
    // The default action ends the run with 143/129, the rest of the corpus and
    // leakcheck's SIGTERM row leave the folder to the sweep above, and the
    // ownership marker's PID check reclaims it, exactly as after SIGKILL.
    sweep_stale_staging_folders();

    // Both engines read slice-time resources (info/, flush/, filament_mixing/)
    // relative to this root, which depends on no argument: resolve it once here
    // so the ENGINE_ORCA build gets it too, and so STL and calibration slices
    // stop falling back to the hardcoded tables.
    {
        // --layout-plan owns stderr as JSON documents, so the resources line
        // is left out there. Whether the command line asks for it is the
        // parser's own answer -- every spelling it takes (-layout-plan,
        // --layout-plan, an inline =value) -- from a dry parse; the parse the
        // run uses follows, and reports any refusal.
        CliOptions               probe;
        slicer_cli::ModeArgs     probe_mode;
        slicer_cli::ParseRefusal probe_refusal;
        (void) slicer_cli::parse_command_line(argc, argv, probe, probe_mode, probe_refusal);
        configure_engine_resources(argv[0], probe_mode.layout_plan_mode);
    }

    {
        slicer_cli::ParseRefusal refusal;
        context.g_result_json_options = &o;
        context.g_result_json_mode = &mode_args;
        if (!slicer_cli::parse_command_line(argc, argv, o, mode_args, refusal)) {
            std::cerr << "Error: " << refusal.message << "\n";
            if (refusal.with_usage) {
                std::cerr << "\n";
                print_usage(argv[0]);
            }
            // --slice always leaves result.json, also when its own value is
            // the one refused (--slice foo, --slice=-1): the official exits
            // with CLI_INVALID_PARAMS for a bad command line ("setup params
            // error", BambuStudio.cpp 1553-1558; OrcaSlicer.cpp 1361-1364),
            // and records an early exit's reason (BambuStudio.cpp 1697).
            if (o.slice_mode || o.slice_given) {
                const std::string dir = o.outputdir.empty() ? "." : o.outputdir;
                boost::system::error_code mk;
                boost::filesystem::create_directories(dir, mk);
                write_result_json(context, dir, refusal.code, o.slice_mode ? std::max(0, o.slice_plate) : 0,
                                  cli_error_sentence(refusal.code) + " " + refusal.message, {}, 0, 0);
                return refusal.code;
            }
            return 1;
        }
        context.g_command_line_parsed = true;
    }
    // --help: the flags. With --slice the run goes on: the official prints its
    // help as one action of its loop and runs the others, --slice among them
    // (BambuStudio.cpp 6337-6338; OrcaSlicer.cpp 5471-5472).
    if (mode_args.help) {
        print_usage(argv[0]);
        if (!o.slice_mode)
            return 0;
    }
    return std::nullopt;
}

void configure_command_logging(CliOptions& o) {
    if (o.verbose)
        Slic3r::set_logging_level(5);
    // --debug N: the engine's log level (BambuStudio.cpp 1661-1667; OrcaSlicer.cpp 1555-1562).
    if (o.given_flag("debug"))
        Slic3r::set_logging_level(o.cli.opt_int("debug"));
}

void read_arrange_switches(CliRunContext& context, const CliOptions& o) {
    // The arrange switches (read in arrange_on_bed).
    {
        auto flag = [&](const char* key, bool fallback) { return o.given_flag(key) ? o.cli.opt_bool(key) : fallback; };
        context.g_arrange_switches.enable_timelapse            = flag("enable_timelapse", false);
        context.g_arrange_switches.allow_rotations             = flag("allow_rotations", false);
        context.g_arrange_switches.allow_multicolor_oneplate   = flag("allow_multicolor_oneplate", true);
        context.g_arrange_switches.avoid_extrusion_cali_region = flag("avoid_extrusion_cali_region", false);
        if (o.given_flag("align_to_y_axis"))
            context.g_arrange_switches.align_to_y_axis = o.cli.opt_bool("align_to_y_axis");
        context.export_statistics = flag("export_statistics", false);
#ifdef ENGINE_BAMBU
        context.g_skip_useless_pick = flag("skip_useless_pick", false);
#endif
    }
}

std::optional<int> check_calibration_options(CliRunContext& context, const CliOptions& o, const CalibOptions& calib_opts,
        Slic3r::Calib_Params& calib_params, bool& calib_self_geometry) {
    try {
        calib_params = slicer_cli::build_calib_params(calib_opts);
    } catch (const std::exception& e) {
        return refuse_run(context, o, CLI_INVALID_PARAMS, e.what());
    }
    calib_self_geometry = slicer_cli::calib_mode_generates_geometry(calib_params.mode);
#ifdef ENGINE_ORCA
    // pressure_advance_pattern's geometry generator is ported only for the Bambu
    // engine (Orca's CalibPressureAdvancePattern API differs); reject it cleanly
    // here so the Orca binary fails fast instead of throwing from apply_pa_pattern.
    if (calib_params.mode == Slic3r::CalibMode::Calib_PA_Pattern)
        return refuse_run(context, o, CLI_INVALID_PARAMS, "pressure_advance_pattern is not yet supported on the OrcaSlicer "
                                              "engine; use a tower or pressure_advance_line calib mode instead.");
#endif
    return std::nullopt;
}

std::optional<int> run_information_commands(CliRunContext& context, const CliOptions& o, const ModeArgs& mode_args) {


    // --engine-info and --list-presets (slicer-cli's own, with no official
    // counterpart): one JSON document on stdout, nothing sliced. With --slice
    // they are refused, so a --slice run never ends without slicing or
    // result.json.
    if (o.slice_mode && !mode_args.engine_info_file.empty())
        return refuse_run(context, o, CLI_INVALID_PARAMS, "--engine-info describes a file and slices nothing; give it without --slice.");
    if (o.slice_mode && mode_args.list_presets)
        return refuse_run(context, o, CLI_INVALID_PARAMS, "--list-presets lists this engine's presets and slices nothing; give it "
                                              "without --slice.");
    if (o.slice_mode && mode_args.presets_catalog)
        return refuse_run(context, o, CLI_INVALID_PARAMS, "--presets-catalog lists this engine's presets and slices nothing; give "
                                              "it without --slice.");
    if (o.slice_mode && mode_args.list_settings)
        return refuse_run(context, o, CLI_INVALID_PARAMS, "--list-settings lists this engine's settings and slices nothing; give "
                                              "it without --slice.");
    if (o.slice_mode && mode_args.list_flags)
        return refuse_run(context, o, CLI_INVALID_PARAMS, "--list-flags lists this program's flags and slices nothing; give it "
                                              "without --slice.");
    if (!mode_args.engine_info_file.empty()) {
        boost::log::core::get()->set_logging_enabled(false);
        return run_info(o.argv0, mode_args.engine_info_file, o.printer_preset);
    }

    if (mode_args.presets_catalog) {
        // The catalog is this engine's system presets alone, every printer
        // of them: --list-presets takes --printer and --user-presets.
        if (mode_args.list_presets)
            return refuse_run(context, o, CLI_INVALID_PARAMS, "--presets-catalog already lists every printer's presets; give "
                                                  "--presets-catalog or --list-presets, not both.");
        if (!mode_args.list_printer.empty())
            return refuse_run(context, o, CLI_INVALID_PARAMS, "--presets-catalog lists every printer; give --printer with "
                                                  "--list-presets for one printer.");
        if (!o.user_presets.empty())
            return refuse_run(context, o, CLI_INVALID_PARAMS, "--presets-catalog lists this engine's system presets only; give "
                                                  "--user-presets with --list-presets to list your own presets.");
        boost::log::core::get()->set_logging_enabled(false);
        return run_presets_catalog(o);
    }
    if (mode_args.list_presets) {
        boost::log::core::get()->set_logging_enabled(false);
        return run_list_presets(o, mode_args.list_printer);
    }
    if (mode_args.list_settings) {
        boost::log::core::get()->set_logging_enabled(false);
        return run_list_settings();
    }
    if (mode_args.list_flags) {
        boost::log::core::get()->set_logging_enabled(false);
#ifdef ENGINE_SNAPMAKER
        const char* engine = "snapmaker";
#elif defined(ENGINE_ORCA)
        const char* engine = "orcaslicer";
#else
        const char* engine = "bambustudio";
#endif
        return slicer_cli::run_list_flags(engine, engine_version_text());
    }
    return std::nullopt;
}

std::optional<int> check_assemble_input(CliRunContext& context, CliOptions& o) {
    // --load-assemble-list builds the plates itself: no model files with it
    // (BambuStudio.cpp 1848-1853), and on OrcaSlicer no transforms either
    // (OrcaSlicer.cpp 1748-1753). It is the official plate loop's input, so
    // it runs with --slice; and as for any input that is not a Bambu-made
    // 3MF, every plate is sliced (plate_to_slice reset to 0,
    // BambuStudio.cpp 2192-2196; OrcaSlicer.cpp 2067-2071).
    if (!assemble_list_file(o).empty()) {
#ifdef ENGINE_ORCA
        if (!o.input_files.empty() || !o.transforms.empty())
            return refuse_run(context, o, CLI_INVALID_PARAMS, "--load-assemble-list builds the plates from its list; "
                                                  "give no model files and no transforms with it.");
#else
        if (!o.input_files.empty())
            return refuse_run(context, o, CLI_INVALID_PARAMS, "--load-assemble-list builds the plates from its list; "
                                                  "give no model files with it.");
#endif
        if (!o.slice_mode)
            return refuse_run(context, o, CLI_INVALID_PARAMS, "--load-assemble-list needs --slice: it slices the list's plates "
                                                  "into --outputdir.");
        if (o.slice_plate > 0) {
            emit_event({{"event","config_normalized"}, {"tag","AssembleListSlicesEveryPlate"},
                        {"requested_plate", o.slice_plate},
                        {"message","--load-assemble-list slices every plate of the list, as the official command "
                                   "line does for any input that is not a Bambu-made 3MF; --slice " +
                                   std::to_string(o.slice_plate) + " is taken as --slice 0"}});
            o.slice_plate = 0;
        }
    }
    // A project 3MF with model files after it (ProjectPlan): is_bbl_3mf ends
    // false, so the official slices every plate (plate_to_slice reset to 0,
    // BambuStudio.cpp 2192-2196; OrcaSlicer.cpp 2067-2071), after arranging
    // everything across the plates. --repetitions is then refused by its own
    // step, as for any --slice 0 (BambuStudio.cpp 4960-4964; OrcaSlicer.cpp
    // 4966-4970).
    if (assemble_list_file(o).empty() && trailing_models_port(o)) {
        if (o.slice_mode && o.slice_plate > 0) {
            emit_event({{"event","config_normalized"}, {"tag","ProjectWithModelsSlicesEveryPlate"},
                        {"requested_plate", o.slice_plate},
                        {"message","Model files after a project 3MF: every plate is sliced, as the official command "
                                   "line does once a file that is not a Bambu-made 3MF is loaded; --slice " +
                                   std::to_string(o.slice_plate) + " is taken as --slice 0"}});
            o.slice_plate = 0;
        }
    }
    return std::nullopt;
}

std::optional<int> prepare_input_presets(CliRunContext& context, CliOptions& o) {
    // --user-presets: every input imported once over this engine's system
    // presets before anything reads them; a file that cannot be used is
    // refused here, naming the file, the preset and what to change.
    if (slicer_cli::user_presets_given()) {
        int code = 0;
        std::string error;
        if (!slicer_cli::check_user_presets(code, error)) {
            emit_event({{"event","preset_error"}, {"tag","UserPresetRefused"}, {"message", error}});
            return refuse_run(context, o, code, error);
        }
    }
    // A settings file whose parent is known nowhere: refused before slicing,
    // as the --load-settings merge refuses it (load_settings_file).
    for (const auto& [file, kind] : {std::pair<std::string, const char*>{o.machine_config, "machine"},
                                     {o.process_config, "process"}, {o.filament_config, "filament"},
                                     {o.bundle_config, "bundle"}}) {
        if (file.empty()) continue;
        if (const std::string why = slicer_cli::refuse_unknown_parent(o.argv0, file, kind); !why.empty()) {
            emit_event({{"event","preset_error"}, {"tag","PresetParentUnknown"}, {"message", why}});
            return refuse_run(context, o, CLI_CONFIG_FILE_ERROR, why);
        }
    }
    const std::string& input_file = o.input_file;
    int& plate_id = o.plate_id;  // 0 = all plates (default); >0 = slice only that plate
    // What the input is, in one answer: only a .3mf that OPENS and carries
    // Metadata/project_settings.config is a project. A .3mf that cannot be
    // read (missing, or not an archive) is its own state, never a project:
    // upstream checks every input's existence before it loads one, and a
    // failed load is the loader's to report (BambuStudio.cpp 1855-1860 at
    // 5873b5f; OrcaSlicer.cpp 1755-1760 at f92a7c0). Calling it a project
    // here would refuse a named preset as CLI_INVALID_PARAMS ("a 3MF carries
    // its own settings") before the run could report CLI_FILE_NOTFOUND or
    // CLI_DATA_FILE_ERROR, as the same call does without a preset.
    const slicer_cli::ThreeMfKind input_3mf = slicer_cli::classify_3mf(input_file);
    const bool project_3mf_input = input_3mf == slicer_cli::ThreeMfKind::Project;
    // A 3MF with geometry only names no printer: the desktop asks for one,
    // the command line needs it named to slice. A run of model actions only
    // (--info, --export-stl, --export-stls, --export-settings without
    // --slice) needs none, as for an STL: the official runs those actions on
    // the loaded model (BambuStudio.cpp 6366-6401; OrcaSlicer.cpp 5499-5534).
    if (input_3mf == slicer_cli::ThreeMfKind::GeometryOnly && !o.uses_presets() &&
        !slicer_cli::model_actions_only(o) &&
        o.machine_config.empty() && o.bundle_config.empty() &&
        o.cli.option<Slic3r::ConfigOptionStrings>("load_settings")->values.empty()) {
        // Another app's project: this engine reads its geometry only, and the
        // binary that reads its settings is named when there is one.
        if (const std::string app = slicer_cli::other_app_project(input_file); !app.empty()) {
            std::string sentence = input_file + " is a project saved by " + app + ". This engine reads only its geometry, "
                                   "as Bambu Studio does: name the printer to slice it for with --printer-preset";
            std::string text, printer_model;
            if (slicer_cli::read_zip_member(input_file, "Metadata/project_settings.config", text)) {
                try {
                    const nlohmann::json settings = nlohmann::json::parse(text);
                    if (settings.is_object() && settings.contains("printer_model") && settings["printer_model"].is_string())
                        printer_model = settings["printer_model"].get<std::string>();
                } catch (...) {
                }
            }
            const slicer_cli::EngineFit fit = printer_model.empty() ? slicer_cli::EngineFit()
                                                                    : slicer_cli::engine_fit_for(o.argv0, printer_model);
            // The saving app's own engine first, then the other one that has
            // the project's printer.
            const bool snapmaker_made = boost::algorithm::starts_with(app, "Snapmaker_Orca-");
            if (snapmaker_made && fit.third_has)
                sentence += ", or slice it as saved with " + fit.third_binary;
            else if (fit.other_has)
                sentence += ", or slice it as saved with " + fit.other_binary;
            else if (fit.third_has)
                sentence += ", or slice it as saved with " + fit.third_binary;
            return refuse_run(context, o, CLI_INVALID_PARAMS, sentence + ".");
        }
        return refuse_run(context, o, CLI_INVALID_PARAMS,
            input_file + " holds geometry only, with no printer or print settings. Name the printer with "
            "--printer-preset (and optionally --process-preset and --filament-preset), or give settings "
            "files with --load-settings.");
    }
    if (o.uses_presets()) {
        int code = 0;
        std::string error;
        bool resolved = false;
        if (project_3mf_input) {
            // --printer-preset on a project 3MF: the desktop app's printer
            // switch (stage_named_presets_for_project). The presets named are
            // written out in full for the merge --load-settings already runs.
            const std::string dir = context.run_staging.add((boost::filesystem::temp_directory_path() /
                                                     boost::filesystem::unique_path("slicer_cli_preset-%%%%%%%%")).string());
            resolved = stage_named_presets_for_project(o, dir, code, error);
        } else {
            context.g_preset_config = std::make_unique<Slic3r::DynamicPrintConfig>();
            resolved = resolve_named_presets(context, o, *context.g_preset_config, code, error);
        }
        if (!resolved) {
            emit_event({{"event","preset_error"}, {"tag","NamedPresetRefused"}, {"message", error}});
            std::cerr << "Error: " << error << "\n";
            if (o.slice_mode) {
                boost::system::error_code mk;
                boost::filesystem::create_directories(o.outputdir.empty() ? "." : o.outputdir, mk);
                write_result_json(context, o.outputdir.empty() ? "." : o.outputdir, code, o.slice_plate,
                                  cli_error_sentence(code) + " " + error, {}, 0, 0);
                return code;
            }
            return 1;
        }
    }
    if (!o.export_3mf.empty() && !o.slice_mode) {
        std::cerr << "Error: --export-3mf needs --slice\n";
        return 1;
    }
    if (const std::string why = slicer_cli::simplify_flags_refusal(o); !why.empty())
        return refuse_run(context, o, CLI_INVALID_PARAMS, why);
    if (o.arrange_forced() && !o.slice_mode) {
        std::cerr << "Error: --arrange needs --slice (the official CLI arranges inside its plate loop)\n";
        return 1;
    }
    if (o.slice_mode)
        o.progress = true;   // --slice reports progress like the official --pipe
    if (o.slice_mode && plate_id > 0)
        return refuse_run(context, o, CLI_INVALID_PARAMS, "--plate and --slice are mutually exclusive; use --slice N for plate N");
    return std::nullopt;
}

std::optional<int> run_layout_commands(CliRunContext& context, char** argv, const CliOptions& o,
        const ModeArgs& mode_args) {
    const auto& input_file = o.input_file;
    const auto& layout_json_file = mode_args.layout_json_file;
    const bool layout_plan_mode = mode_args.layout_plan_mode;

    // Detect conflicting layout flags. Under --slice this refusal must still
    // leave result.json like every other early refusal (refuse_run); without
    // --slice it prints the same sentence and exits 1, unchanged. The owner
    // rule's "what to do" part goes on the result.json path alone: the
    // sentence the no---slice call prints is the one that was always there.
    if (layout_plan_mode && !layout_json_file.empty())
        return refuse_run(context, o, CLI_INVALID_PARAMS, o.slice_mode
                              ? "--layout-plan and --layout are mutually exclusive; give one of them"
                              : "--layout-plan and --layout are mutually exclusive");

    // Both layout modes arrange and return, before any slice: like
    // --engine-info and --list-presets they write no result.json, so with
    // --slice they are refused too, and a --slice run never ends without
    // slicing or result.json. Without --slice neither line below is reached.
    if (o.slice_mode && layout_plan_mode)
        return refuse_run(context, o, CLI_INVALID_PARAMS, "--layout-plan arranges the input's objects and slices nothing; give "
                                              "it without --slice.");
    if (o.slice_mode && !layout_json_file.empty())
        return refuse_run(context, o, CLI_INVALID_PARAMS, "--layout arranges the model files and slices nothing; give it "
                                              "without --slice.");

    // --layout-plan: versioned headless arrange contract
    if (layout_plan_mode)
        return slicer_cli::run_layout_plan_command(input_file);

    // --layout: headless arrange from the older JSON form
    if (!layout_json_file.empty())
        return slicer_cli::run_layout_command(layout_json_file, argv[0]);
    return std::nullopt;
}

std::optional<int> check_slice_input(CliRunContext& context, char** argv, const CliOptions& o,
        bool calib_self_geometry) {
    const auto& input_file = o.input_file;
    if (input_file.empty() && !calib_self_geometry && assemble_list_file(o).empty()) {
        if (o.slice_mode)
            return refuse_run(context, o, CLI_INVALID_PARAMS, "No input file specified");
        std::cerr << "Error: No input file specified\n\n";
        print_usage(argv[0]);
        return 1;
    }
    if (calib_self_geometry) {
        // pressure_advance_pattern DISCARDS the loaded model and generates its own
        // geometry, but it still needs a fully-resolved printer/filament/process
        // config AND the 3MF's per-plate custom-gcode scaffolding. Require a real
        // .3mf --input: a profile bundle alone is insufficient (its files load
        // later with only a warning on failure, and no plate metadata is set up,
        // so the pattern would silently slice the default/wrong printer). An STL
        // supplies only geometry, which the pattern throws away.
        //
        // The loader's own test (input_is_3mf: the final extension), so a
        // path like `part.3mf.stl` — which loads as STL — is NOT a 3MF here.
        if (!input_is_3mf(input_file)) {
            const std::string why = "pressure_advance_pattern requires a .3mf --input for its "
                                    "printer/filament config (it discards the model geometry but reads the "
                                    "embedded config + plate setup; a profile bundle or STL is not "
                                    "sufficient)";
            if (o.slice_mode)
                return refuse_run(context, o, CLI_INVALID_PARAMS, why);
            std::cerr << "Error: " << why << "\n\n";
            print_usage(argv[0]);
            return 1;
        }
    }
    return std::nullopt;
}

} // namespace slicer_cli
