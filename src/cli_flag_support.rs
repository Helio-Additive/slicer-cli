//! Which flags this program has, and why not when it does not (cli_flag_support.cpp).
//!
//! The sentences are those of the C++ program of the engine that runs ([`crate::engine_choice::current`]). A flag the C++
//! program takes and the Rust one does not carry out yet is in one list, [`NOT_CARRIED_OUT`].

use crate::engine_choice;
use crate::engine_cli::PROGRAM;

/// The flags that are read as the C++ programs read them and refused by name, since nothing carries them out yet: official
/// flags, slicer-cli's own and print settings the command line does more with than lay them over the job's, by their names
/// without dashes. Whoever ports what a flag does takes its name out of this list, and nothing else has to change:
/// the parser fills `CliOptions` with it, `--help` and `--list-flags` say that it is supported.
pub const NOT_CARRIED_OUT: &[&str] = &[
    // The run: cli_startup.cpp, cli_pipe.cpp, cli_file_info.cpp, cli_engine_info.cpp, cli_list_*.cpp
    "datadir", "debug", "estimate-mode", "export-settings", "info", "min-save",
    "mstpp", "mtcpp", "normative-check", "pipe", "progress", "strict",
    // Settings files, presets and projects
    "allow-mix-temp", "allow-newer-file", "allow-substitution", "check-preset", "downward-check", "downward-settings", "filament",
    "filament-preset", "list-presets", "load-custom-gcodes", "load-defaultfila", "load-filament-ids", "load-filaments",
    "load-settings", "machine", "old-to-new-filament-map", "printer", "printer-preset", "process", "process-preset",
    "skip-modified-gcodes", "switch-process", "uptodate", "uptodate-filaments", "uptodate-settings", "user-presets",
    // What is done to the model, the plates and their arrangement
    "align-to-y-axis", "allow-multicolor-oneplate", "arrange", "assemble", "avoid-extrusion-cali-region", "clone-objects",
    "convert-unit", "enable-timelapse", "ensure-on-bed", "ground-face-normal", "ground-face-point", "ground-largest-face",
    "import-positions", "layout", "layout-plan", "load-assemble-list", "orient", "plate", "repair", "repetitions",
    "replace-filament", "rotate", "rotate-x", "rotate-y", "scale", "simplify", "simplify-keep-paint", "simplify-objects",
    "simplify-ratio", "simplify-triangles", "skip-objects",
    // Calibration
    "calib-end", "calib-extruder-id", "calib-mode", "calib-no-numbers", "calib-start", "calib-step",
    // What a run writes
    "export-3mf", "export-slicedata", "export-statistics", "export-stl", "export-stls", "load-slicedata", "makerlab-name",
    "makerlab-version", "metadata-name", "metadata-value", "no-plate-pictures", "skip-useless-pick",
    // Print settings with a step of their own (cli_plate_settings.cpp, cli_nozzle_options.cpp, cli_load_settings.cpp)
    "ams-nozzle-idx", "extruder-nozzle-count", "extruder-nozzle-diameter", "extruder-nozzle-slot", "extruder-nozzle-volume-type",
    "filament-colour", "filament-map", "filament-map-mode", "filament-nozzle-map", "filament-volume-map", "filament-volume-type",
    "nozzle-volume-type",
];

/// The flags of each gate of the port that is on unless it is `=0`: then they are refused by name, as before their round.
const GATES: &[(&str, &[&str])] = &[
    ("CLI_GEOMETRY_OPTIONS", &["layer-height", "wall-loops", "sparse-infill-density", "perimeters", "infill"]),
    ("CLI_LEGACY_GCODE", &["no-normalize-legacy-gcode"]),
    ("CLI_NOZZLE_DIAMETER", &["nozzle-diameter"]),
    ("CLI_NOZZLE_OVERRIDE", &["nozzle"]),
    ("CLI_NO_CHECK_FLAG", &["no-check", "allow-rotations"]),
    ("CLI_OPTION_TOKENS", &["single-instance"]),
    ("CLI_SEVERAL_MODEL_FILES", &["slice", "outputdir"]),
    ("CLI_TEMPERATURE_OPTIONS", &["temp", "bed-temp"]),
];

/// The sentence a flag of the C++ program is refused with as long as nothing carries it out, `None` for one that works.
/// `name` is without dashes.
pub fn not_carried_out(name: &str) -> Option<String> {
    let gated = || GATES.iter().find(|(_, flags)| flags.contains(&name)).map(|(gate, _)| *gate);
    let off = || match gated() {
        Some(gate) => !libslic3r::faithful_gate(gate),
        None => !libslic3r::faithful_gate("CLI_SETTING_FLAGS") && is_setting(name),
    };
    (NOT_CARRIED_OUT.contains(&name) || off()).then(|| refusal(&dash(name)))
}

fn is_setting(name: &str) -> bool {
    libslic3r::print_config::config_def::print_config_def().has(&name.replace('-', "_"))
}

/// The sentence for a flag, as it is typed, that the Rust program does not carry out.
pub fn refusal(flag: &str) -> String {
    let engine = engine_choice::current();
    let maker = if engine.is_bambu() { "Bambu Studio" } else { engine.app };
    format!("{flag} is not a flag of {PROGRAM} yet: nothing in it carries the flag out. Use {} (the {maker} engine) for {flag}.", engine.cpp_program)
}

/// `-v`, `--verbose`
pub fn dash(name: &str) -> String {
    format!("{}{name}", if name.len() == 1 { "-" } else { "--" })
}

/// Lines 27-31: the flags of the official command lines only Bambu Studio has, in the order of a `std::set`.
const BAMBU_ONLY_KEYS: &[&str] =
    &["camera_view", "estimate_mode", "export_png", "import_positions", "old_to_new_filament_map", "skip_useless_pick", "switch_process"];

/// Lines 35-40: the flags only OrcaSlicer's command line defines.
const ORCA_ONLY_KEYS: &[&str] = &[
    "align_to_y_axis", "export_statistics", "ground_face_normal", "ground_face_point", "ground_largest_face", "inspect_mesh", "inspect_paint",
    "repair", "strict",
];

/// Lines 43-80 `not_supported`: the official flags the program has and slicer-cli does not run, with the reason.
fn not_supported(key: &str) -> Option<&'static str> {
    let engine = engine_choice::current();
    match key {
        "export_png" | "camera_view" => {
            Some("slicer-cli draws plate pictures into the sliced project only: slice with --export-3mf and read Metadata/plate_N.png from it")
        }
        "inspect_mesh" | "inspect_paint" if engine.is_orca() => Some("the report is made with app code that slicer-cli does not build"),
        "pipe" if !cfg!(target_os = "linux") => {
            Some("the official pipe exists on Linux only; slicer-cli reports progress on every OS as events on stdout (--progress)")
        }
        "downward_check" if engine.is_snapmaker() => Some(
            "Snapmaker Orca defines downward_check as an action that takes a list of machine files, so the on/off check has no value to read; \
             this build cannot run the downward check. Drop the flag to slice",
        ),
        "downward_settings" if engine.is_snapmaker() => {
            Some("it names the printers for --downward-check, which this build cannot run. Drop the flag to slice")
        }
        _ => None,
    }
}

/// Lines 84-97: names the official command lines define only inside comments. `repair` is a flag of OrcaSlicer.
fn commented_out(name: &str) -> bool {
    matches!(
        name,
        "export-obj" | "export-svg" | "export-sla" | "sla" | "export-amf" | "export-gcode" | "gcode" | "g" | "help-fff" | "help-sla" | "align-xy"
            | "cut" | "cut-grid" | "cut-x" | "cut-y" | "center" | "copy" | "duplicate-grid" | "split" | "scale-to-fit" | "ignore-nonexistent-config"
            | "config-compatibility" | "load" | "autosave" | "gcodeviewer" | "sw-renderer"
    ) || name == "repair" && !engine_choice::current().is_orca()
}

/// `curr_bed_type` as `curr-bed-type`.
pub fn dashed(key: &str) -> String {
    key.replace('_', "-")
}

/// Lines 107-124: empty when the official flag `key` works in this binary, else the sentence that says why not.
pub fn official_flag_refusal(key: &str) -> String {
    let Some(why) = not_supported(key) else { return String::new() };
    let whose = if engine_choice::current().is_snapmaker() {
        "Snapmaker Orca's"
    } else if BAMBU_ONLY_KEYS.contains(&key) {
        "Bambu Studio's"
    } else if ORCA_ONLY_KEYS.contains(&key) {
        "OrcaSlicer's"
    } else {
        "Bambu Studio's and OrcaSlicer's"
    };
    format!("--{} is a flag of {whose} own command line that slicer-cli does not support: {why}", dashed(key))
}

/// Lines 126-128: the label for a flag every C++ program takes.
pub fn all_binaries_label() -> &'static str {
    "slicer_cli, slicer_cli-orcaslicer and slicer_cli-snapmaker"
}

/// Lines 130-140: which C++ programs take the official flag `key`.
pub fn works_in(key: &str) -> &'static str {
    if BAMBU_ONLY_KEYS.contains(&key) {
        "slicer_cli only (Bambu Studio engine)"
    } else if ORCA_ONLY_KEYS.contains(&key) {
        "slicer_cli-orcaslicer only (OrcaSlicer engine)"
    } else if key == "downward_check" || key == "downward_settings" {
        "slicer_cli and slicer_cli-orcaslicer"
    } else {
        all_binaries_label()
    }
}

/// Lines 142-191: for a name that is no flag of this engine's program, a sentence when it is one of another engine's or one
/// the official command lines have commented out. Empty when nothing is known about it.
pub fn foreign_flag_refusal(cli_name: &str) -> String {
    let engine = engine_choice::current();
    if engine.is_snapmaker() && matches!(cli_name, "filament-map" | "filament-map-mode") {
        return format!(
            "--{cli_name} works in slicer_cli and slicer_cli-orcaslicer, for printers with a left and a right extruder; \
             slicer_cli-snapmaker runs the Snapmaker Orca engine, which keeps no filament map on a plate."
        );
    }
    let runs = if engine.is_snapmaker() {
        "slicer_cli-snapmaker runs the Snapmaker Orca engine, which has no such flag."
    } else if engine.is_orca() {
        "slicer_cli-orcaslicer runs the OrcaSlicer engine, which has no such flag."
    } else {
        "slicer_cli runs the Bambu Studio engine, which has no such flag."
    };
    if !engine.is_bambu() && BAMBU_ONLY_KEYS.iter().any(|key| dashed(key) == cli_name) {
        return format!("--{cli_name} works only in slicer_cli (the Bambu Studio engine); {runs}");
    }
    if !engine.is_orca() && ORCA_ONLY_KEYS.iter().any(|key| dashed(key) == cli_name) {
        return format!("--{cli_name} works only in slicer_cli-orcaslicer (the OrcaSlicer engine); {runs}");
    }
    if commented_out(cli_name) {
        return if engine.is_snapmaker() {
            format!("--{cli_name} is not a flag of slicer-cli: Snapmaker Orca's own command line does not have it either (it is commented out there)")
        } else {
            format!(
                "--{cli_name} is not a flag of slicer-cli: Bambu Studio's and OrcaSlicer's own command lines do not have it either \
                 (it is commented out in both)"
            )
        };
    }
    String::new()
}

/// Lines 193-204: the official flags only the other engines' command lines have, by their names with dashes.
pub fn other_engine_only_flags() -> Vec<String> {
    let engine = engine_choice::current();
    let bambu = BAMBU_ONLY_KEYS.iter().filter(|_| !engine.is_bambu());
    let orca = ORCA_ONLY_KEYS.iter().filter(|_| !engine.is_orca());
    bambu.chain(orca).map(|key| dashed(key)).collect()
}

/// Lines 206-261: why one print setting is not taken as a flag, empty when it is.
pub fn setting_flag_refusal(key: &str) -> String {
    let engine = engine_choice::current();
    if key == "post_process" {
        return "--post-process: slicer-cli does not run post-processing scripts, as the official command lines do not; run the script on the \
                G-code yourself."
            .into();
    }
    let derives = match key {
        "filament_volume_map" | "filament_nozzle_map" if engine.is_snapmaker() => "filament-to-nozzle grouping",
        "extruder_nozzle_count" | "extruder_nozzle_volume_type" | "extruder_nozzle_diameter" | "extruder_nozzle_slot" | "ams_nozzle_idx"
            if engine.is_orca() =>
        {
            "nozzle setup"
        }
        _ => return String::new(),
    };
    format!(
        "--{} is a {} setting that slicer-cli does not take on the command line yet: the official CLI re-derives the {derives} from it. Set it in \
         the 3MF or the presets instead.",
        dashed(key),
        engine.app
    )
}

/// Lines 263-268: the refusal of the first print setting given that is not taken as a flag, empty when all are.
pub fn extra_config_refusal(extra: &libslic3r::print_config::config_def::DynamicPrintConfig) -> String {
    use libslic3r::config::ConfigBase;
    ConfigBase::keys(extra).iter().map(|key| setting_flag_refusal(key)).find(|why| !why.is_empty()).unwrap_or_default()
}
