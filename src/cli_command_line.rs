//! The Bambu options used by the Rust front end, from cli_command_line.cpp.
use crate::engine_cli::{CLI_INVALID_PARAMS, PROGRAM};
use std::path::PathBuf;

pub(crate) fn native_tokens() -> bool {
    libslic3r::faithful_gate("CLI_OPTION_TOKENS")
}

#[derive(Debug, PartialEq, Eq)]
pub enum Request {
    Help,
    Slice(SliceRequest),
}

#[derive(Debug, PartialEq, Eq)]
pub struct SliceRequest {
    pub input: PathBuf,
    /// R1032 (gate CLI_SEVERAL_MODEL_FILES): the further model files of a `--slice` call.
    pub more_inputs: Vec<PathBuf>,
    /// R1032 (gate CLI_SEVERAL_MODEL_FILES): `--slice N` (cli_options.hpp; main.cpp 11181 arranges
    /// model files only with it).
    pub slice_plate: Option<i32>,
    /// R1034: `--outputdir DIR`, where the slice mode writes `plate_<N>.gcode` and `result.json` (main.cpp 12836:
    /// the current directory when not given).
    pub outputdir: Option<PathBuf>,
    pub config: Option<PathBuf>,
    pub output: PathBuf,
    pub verbose: bool,
    pub normalize_legacy_gcode: bool,
    pub geometry: GeometryOptions,
    /// R1047 CLI_NO_CHECK_FLAG: `--no-check` when given.
    pub no_check: Option<bool>,
    /// `--project-settings-as-saved` (cli_command_line.cpp 120).
    pub project_settings_as_saved: bool,
}

/// cli_command_line.cpp 496-563 keeps official settings and raw legacy
/// overrides separately. main.cpp 10676-10681 applies the latter last.
#[derive(Default, Debug, Eq, PartialEq)]
pub struct GeometryOptions {
    pub extra_config: std::collections::BTreeMap<String, String>,
    pub overrides: std::collections::BTreeMap<String, String>,
}

pub(crate) fn geometry_options_enabled() -> bool {
    native_tokens() && libslic3r::faithful_gate("CLI_GEOMETRY_OPTIONS")
}

pub(crate) fn nozzle_diameter_enabled() -> bool {
    native_tokens() && libslic3r::faithful_gate("CLI_NOZZLE_DIAMETER")
}

pub(crate) fn nozzle_override_enabled() -> bool {
    native_tokens() && libslic3r::faithful_gate("CLI_NOZZLE_OVERRIDE")
}

/// R1033/R1034 (gate CLI_SEVERAL_MODEL_FILES, faithful from R1034): `--slice N` and `--outputdir DIR` with one or
/// several model files: slicer_cli's G-code byte for byte in `<outputdir>/plate_1.gcode`, its result.json
/// (main.cpp 3301-3497, 5097-5190), the refusal of a plate past the one plate (13178-13195). `=0` refuses them.
pub(crate) fn several_model_files_enabled() -> bool {
    native_tokens() && libslic3r::faithful_gate("CLI_SEVERAL_MODEL_FILES")
}

/// Gate CLI_PROJECT_PLATES (faithful): `--slice N` and `--outputdir DIR` with one project 3MF, its plate N (0: every
/// plate) to `<outputdir>/plate_<N>.gcode` with result.json (src/cli_slice_run.cpp `run_slice_mode`). `=0` refuses
/// `--slice` with a 3MF as before.
pub(crate) fn project_plates_enabled() -> bool {
    several_model_files_enabled() && libslic3r::faithful_gate("CLI_PROJECT_PLATES")
}

/// R1050 (gate CLI_SEVERAL_MODEL_FILES_OUTPUT, faithful): several STL model files without `--slice`, sliced together
/// to `-o` and placed as the desktop places them on load, not arranged (main.cpp 11028-11036, 11180). `=0` refuses
/// them as before.
pub(crate) fn several_model_files_output_enabled() -> bool {
    native_tokens() && libslic3r::faithful_gate("CLI_SEVERAL_MODEL_FILES_OUTPUT")
}

pub(crate) fn temperature_options_enabled() -> bool {
    native_tokens() && libslic3r::faithful_gate("CLI_TEMPERATURE_OPTIONS")
}

/// R1047 CLI_NO_CHECK_FLAG: `--no-check` taken (main.cpp 11888-11894).
pub(crate) fn no_check_flag_enabled() -> bool {
    native_tokens() && libslic3r::faithful_gate("CLI_NO_CHECK_FLAG")
}

pub fn refusal(flag: &str) -> String {
    let engine = crate::engine_choice::current();
    let program = engine.cpp_program;
    let maker = match engine.name {
        "bambu" => "the Bambu Studio engine".to_owned(),
        _ => format!("the {} engine", engine.app),
    };
    let flags = if native_tokens() {
        "--config, -o/--output, -v/--verbose, --input, --engine and --single-instance"
    } else {
        "--config, -o/--output, -v/--verbose, --input and --engine"
    };
    let extra = if libslic3r::faithful_gate("CLI_LEGACY_GCODE") { ", plus --no-normalize-legacy-gcode" } else { "" };
    let geometry = if geometry_options_enabled() { ", --layer-height, --wall-loops, --sparse-infill-density, --perimeters and --infill" } else { "" };
    let diameter = if nozzle_diameter_enabled() { ", --nozzle-diameter" } else { "" };
    let nozzle = if nozzle_override_enabled() { ", --nozzle" } else { "" };
    let temperatures = if temperature_options_enabled() { ", --temp and --bed-temp" } else { "" };
    let timing = if libslic3r::faithful_gate("CLI_GCODE_TIMING") { ", and --gcode-timing" } else { "" };
    let slice = if project_plates_enabled() {
        ", --slice N (model files, the plates of a project)"
    } else if several_model_files_enabled() {
        ", --slice N (model files)"
    } else {
        ""
    };
    let slice = if no_check_flag_enabled() { format!("{slice}, --no-check, --project-settings-as-saved") } else { slice.to_owned() };
    format!(
        "{flag} is not a flag of {PROGRAM}: the Rust engine takes only {flags}{geometry}{diameter}{nozzle}{temperatures}{slice}{extra}{timing} so far. \
         Use {program} ({maker}) for {flag}."
    )
}

/// Parse the supported single-model calls. cli_command_line.cpp 465–571, 620,
/// 751–752 and 781–782. A parse refusal before slicing exits 1 (main.cpp
/// 13580–13617). Unsupported Rust flags retain their named refusal.
pub fn parse(args: &[String]) -> Result<Request, (String, i32)> {
    use libslic3r::config::{ConfigBase, ConfigOptionResolver};
    let mut official = libslic3r::print_config::config_def::DynamicPrintConfig::new();
    let mut geometry = GeometryOptions::default();
    let native = native_tokens();
    // cli_command_line.cpp 37-46 kThisApp.
    let app = crate::engine_choice::current().app;
    let mut inputs = Vec::new();
    let mut config = None;
    let mut output = None;
    let mut verbose = false;
    let mut normalize_legacy_gcode = true;
    let mut help = false;
    let mut slice_plate: Option<i32> = None;
    let mut outputdir: Option<PathBuf> = None;
    let mut no_check: Option<bool> = None;
    let mut project_settings_as_saved = false;
    let mut parse_options = true;
    let multiple_models = || {
        (
            format!("{PROGRAM} slices one model file per call; more than one was given."),
            CLI_INVALID_PARAMS,
        )
    };

    let mut words = args.iter().map(String::as_str);
    while let Some(word) = words.next() {
        let (spelling, inline) = match word.split_once('=') {
            Some((flag, value)) => (flag, Some(value)),
            None => (word, None),
        };
        if !parse_options || !word.starts_with('-') || word == "-" || (!native && spelling == "-") {
            inputs.push(PathBuf::from(word));
        } else if native && word == "--" {
            parse_options = false;
        } else if native && cfg!(target_vendor = "apple") && word.starts_with("-psn_") {
            // Config.cpp's macOS process serial number (cli_command_line.cpp 473–476).
            continue;
        } else {
            if !native
                && !matches!(
                    spelling,
                    "-h" | "--help"
                        | "-v"
                        | "--verbose"
                        | "-o"
                        | "--output"
                        | "--config"
                        | "--input"
                        | "--engine"
                        | "--no-normalize-legacy-gcode"
                )
            {
                return Err((refusal(spelling), CLI_INVALID_PARAMS));
            }
            let flag = spelling.strip_prefix("--").unwrap_or(&spelling[1..]);
            let mut value = || {
                inline
                    .or_else(|| words.next())
                    .map(PathBuf::from)
                    .ok_or_else(|| {
                        if native {
                            (format!("Error: --{flag} needs a value"), 1)
                        } else {
                            (
                                format!("{spelling} needs a file name after it."),
                                CLI_INVALID_PARAMS,
                            )
                        }
                    })
            };
            match flag {
                "help" | "h" => {
                    if !native {
                        return Ok(Request::Help);
                    }
                    // store_official validates the bool. given_flag("help") selects
                    // the action even for an explicit zero (cli_command_line.cpp 781).
                    if let Some(value) = inline.filter(|v| !matches!(*v, "" | "0" | "1")) {
                        return Err((format!("Error: --{flag}: '{value}' is not a value {app} takes for this flag; it takes 1 or 0"), 1));
                    }
                    help = true;
                }
                "v" | "verbose" => verbose = true,
                "config" => {
                    let path = value()?;
                    config = if native && path.as_os_str().is_empty() {
                        None
                    } else {
                        Some(path)
                    };
                }
                "o" | "output" => output = Some(value()?),
                "input" => inputs.push(value()?),
                // Read before this parse: engine_choice::chosen.
                "engine" => { value()?; }
                "layer-height" | "wall-loops" | "sparse-infill-density" if geometry_options_enabled() => {
                    let (key, kind) = match flag {
                        "layer-height" => ("layer_height", "a number"),
                        "wall-loops" => ("wall_loops", "a whole number"),
                        _ => ("sparse_infill_density", "a percentage such as 15%"),
                    };
                    let word = value()?;
                    let text = word.to_str().expect("arguments are UTF-8 strings");
                    official.set_deserialize_strict(key, text, false).map_err(|_| (
                        format!("Error: --{flag}: '{text}' is not a value {app} takes for this flag; it takes {kind}"), 1,
                    ))?;
                    // Keep the typed value through slicing. ConfigOption::serialize
                    // deliberately rounds floats to six significant digits for output.
                    let decoded = match key {
                        "wall_loops" => official.opt_int(key).to_string(),
                        _ => {
                            let value = official.option(key).and_then(|opt| opt.get_float().ok())
                                .ok_or_else(|| (format!("Error: missing numeric setting {key}"), 1))?;
                            if key == "layer_height" { value.to_string() } else { format!("{value}%") }
                        }
                    };
                    geometry.extra_config.insert(key.into(), decoded);
                }
                "nozzle-diameter" if nozzle_diameter_enabled() => {
                    // cli_command_line.cpp 227–252: clear defaults on the first
                    // occurrence, then append typed rows on each subsequent one.
                    let key = "nozzle_diameter";
                    let word = value()?;
                    let text = word.to_str().expect("arguments are UTF-8 strings");
                    let append = official.has(key);
                    official.set_deserialize_strict(key, text, append).map_err(|_| (
                        format!("Error: --{flag}: '{text}' is not a value {app} takes for this flag; it takes a numbers, comma separated"), 1,
                    ))?;
                    let rows = official.option(key).and_then(|opt| opt.vector_values_any()?.downcast_ref::<Vec<f64>>())
                        .expect("the nozzle diameters are a vector of floats in every engine");
                    // The profile loader needs each double before the config
                    // block rounds it to six significant digits for display.
                    let mut values = Vec::with_capacity(rows.len());
                    for &diameter in rows {
                        if diameter.is_infinite() {
                            return Err((format!("Error: --{flag}: Serializing invalid number"), 1));
                        }
                        values.push(if diameter.is_nan() { "nil".into() } else { diameter.to_string() });
                    }
                    geometry.extra_config.insert(key.into(), values.join(","));
                }
                "infill" | "perimeters" if geometry_options_enabled() => {
                    let key = if flag == "infill" { "fill_density" } else { "perimeters" };
                    geometry.overrides.insert(key.into(), value()?.to_string_lossy().into_owned());
                }
                "nozzle" if nozzle_override_enabled() => {
                    geometry.overrides.insert("nozzle_diameter".into(), value()?.to_string_lossy().into_owned());
                }
                "temp" | "bed-temp" if temperature_options_enabled() => {
                    let key = if flag == "temp" { "nozzle_temperature" } else { "bed_temperature" };
                    geometry.overrides.insert(key.into(), value()?.to_string_lossy().into_owned());
                }
                "single-instance" if native => {}
                // R1047 CLI_NO_CHECK_FLAG (faithful): the official `no_check` option, spelled `--no-check`
                // (ConfigOptionDef::cli_args, Config.cpp 252-270; PrintConfig.cpp 11057-11060, coBool): bare or `=` it
                // is true, `=1` / `=0` as ConfigOptionBool reads them (cli_command_line.cpp 253-258), anything else
                // refused with bad_value_sentence (202-222).
                "no-check" if no_check_flag_enabled() => {
                    no_check = Some(match inline {
                        None | Some("") | Some("1") => true,
                        Some("0") => false,
                        Some(other) => {
                            return Err((
                                format!("Error: --{flag}: '{other}' is not a value {app} takes for this flag; it takes 1 or 0"),
                                1,
                            ))
                        }
                    });
                }
                "project-settings-as-saved" => project_settings_as_saved = true,
                // R1032 (gate CLI_SEVERAL_MODEL_FILES): `--slice N` for model files (cli_options.hpp;
                // main.cpp 11181).
                // R1034: `--outputdir DIR` (cli_options.hpp), read by the slice mode.
                "outputdir" if several_model_files_enabled() => outputdir = Some(value()?),
                "slice" if several_model_files_enabled() => {
                    let word = value()?;
                    let text = word.to_str().expect("arguments are UTF-8 strings");
                    // cli_command_line.cpp 170-181 and 675-678: std::stol over the whole word; the usage follows.
                    slice_plate = Some(text.trim_start().parse::<i32>().map_err(|_| (
                        format!("Error: --{flag} expects an integer, got '{text}'\n"), 1,
                    ))?);
                }
                // cli_command_line.cpp 572, cli_options.hpp 29.
                "no-normalize-legacy-gcode" if libslic3r::faithful_gate("CLI_LEGACY_GCODE") => {
                    normalize_legacy_gcode = false;
                }
                _ => return Err((refusal(spelling), CLI_INVALID_PARAMS)),
            }
        }
        if !native && inputs.len() > 1 {
            return Err(multiple_models());
        }
    }
    // cli_command_line.cpp 705-716 validates the final values after repeats.
    if !geometry.extra_config.is_empty() {
        let findings = official.validate(true).map_err(|e| (e.to_string(), 1))?;
        if !findings.is_empty() {
            let message = findings.iter().map(|(key, why)| format!("{key}: {why}")).collect::<Vec<_>>().join("; ");
            return Err((format!("Error: Params in command line error: {message}"), 1));
        }
    }
    // cli_command_line.cpp 792-796
    if slice_plate.is_some_and(|plate| plate < 0) {
        return Err(("Error: --slice expects 0 (every plate) or a plate number\n".into(), 1));
    }
    if help {
        return Ok(Request::Help);
    }
    if inputs.len() > 1
        && slice_plate.is_none()
        && !(several_model_files_output_enabled()
            && inputs.iter().all(|p| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("stl"))))
    {
        return Err(multiple_models());
    }
    // R1032: `--slice` arranges model files; with one 3MF it slices the plates of a project (CLI_PROJECT_PLATES).
    let one_3mf = inputs.len() == 1 && inputs[0].extension().is_some_and(|e| e.eq_ignore_ascii_case("3mf"));
    if slice_plate.is_some()
        && inputs.iter().any(|p| !p.extension().is_some_and(|e| e.eq_ignore_ascii_case("stl")))
        && !(one_3mf && project_plates_enabled())
    {
        return Err((refusal("--slice"), CLI_INVALID_PARAMS));
    }
    if inputs.is_empty() {
        return Err((
            format!("No model file was given. Run {PROGRAM} --help for the call."),
            CLI_INVALID_PARAMS,
        ));
    }
    let input = inputs.remove(0);
    Ok(Request::Slice(SliceRequest {
        input,
        more_inputs: inputs,
        slice_plate,
        outputdir,
        config,
        output: output.unwrap_or_else(|| PathBuf::from("output.gcode")),
        verbose,
        normalize_legacy_gcode,
        geometry,
        no_check,
        project_settings_as_saved,
    }))
}

/// cli_command_line.cpp 75–126,137–155,388–422. A value-taking option
/// consumes the next word even when that word spells the timing flag.
pub(crate) fn gcode_timing_requested(args: &[String]) -> bool {
    option_requested(args, "gcode-timing")
}

/// main.cpp 13579-13590: whether the command line asks for `--layout-plan`, in any spelling the
/// parser takes (`-layout-plan`, `--layout-plan`, an inline `=value`), which keeps the
/// "Engine resources" line off stderr. FIDELITY-NOTE: main.cpp reads it from a dry
/// `parse_command_line`, which stops at the first refused word; this scan reads the words as
/// [`gcode_timing_requested`] does, past any word the parse would refuse. slicer_cli-rust refuses
/// `--layout-plan` by name either way, so only the presence of that one stderr line can differ,
/// on a command line that is refused before it.
pub(crate) fn layout_plan_requested(args: &[String]) -> bool {
    option_requested(args, "layout-plan")
}

/// cli_command_line.cpp 426-464 `read_refusal_output_options`: the two values a refused command line needs, the
/// plate of `--slice` (0 for a value that is no number, or a negative one) and `--outputdir`. `None` without `--slice`.
pub(crate) fn refusal_output_options(args: &[String]) -> Option<(i32, PathBuf)> {
    if !several_model_files_enabled() {
        return None;
    }
    let mut slice = None;
    let mut outputdir = PathBuf::from(".");
    let mut words = args.iter();
    while let Some(word) = words.next() {
        if word == "--" {
            break;
        }
        let Some(option) = word.strip_prefix("--").or_else(|| word.strip_prefix('-')).filter(|option| !option.is_empty()) else {
            continue;
        };
        let (name, mut value) = match option.split_once('=') {
            Some((name, value)) => (name, Some(value)),
            None => (option, None),
        };
        if value.is_none() && timing_option_takes_value(name) {
            value = words.next().map(String::as_str);
        }
        match name {
            "slice" => {
                let plate = value.and_then(|text| text.trim_start().parse::<i32>().ok());
                slice = Some(plate.or(slice).unwrap_or(0));
            }
            "outputdir" => outputdir = value.filter(|text| !text.is_empty()).map_or_else(|| PathBuf::from("."), PathBuf::from),
            _ => {}
        }
    }
    slice.map(|plate| (plate.max(0), outputdir))
}

/// cli_command_line.cpp 388–422, the scan `gcode_timing_requested` makes, for the option `flag`:
/// options until a bare `--`, a value-taking option consuming the next word.
fn option_requested(args: &[String], flag: &str) -> bool {
    fn split_option(word: &str) -> Option<(&str, bool)> {
        let option = word.strip_prefix("--").or_else(|| word.strip_prefix('-'))?;
        Some(option.split_once('=').map_or((option, false), |(name, _)| (name, true)))
    }
    if !args.iter().any(|word| matches!(split_option(word), Some((name, _)) if name == flag)) {
        return false;
    }
    let mut words = args.iter();
    while let Some(word) = words.next() {
        if word == "--" {
            break;
        }
        let Some((name, inline)) = split_option(word) else { continue };
        if name == flag {
            return true;
        }
        if !inline && timing_option_takes_value(name) {
            words.next();
        }
    }
    false
}

fn timing_option_takes_value(name: &str) -> bool {
    use libslic3r::config::ConfigOptionType::{CoBool, CoBools};
    use std::{collections::HashMap, sync::OnceLock};
    static PROFILE_OPTIONS: OnceLock<HashMap<String, bool>> = OnceLock::new();
    let profile = PROFILE_OPTIONS.get_or_init(|| {
        let mut names = HashMap::new();
        for (key, def) in &libslic3r::print_config::config_def::print_config_def().options {
            for alias in def.cli_args(key) {
                names.insert(alias, !matches!(def.r#type, CoBool | CoBools));
            }
        }
        names
    });
    if let Some(&takes_value) = profile.get(name) {
        return takes_value;
    }
    // CLIActionsConfigDef, CLITransformConfigDef and CLIMiscConfigDef
    // (BambuStudio PrintConfig.cpp 10935–11434), followed by legacy_flags().
    matches!(name,
        "export-3mf" | "export-slicedata" | "load-slicedata" | "export-stls" | "slice" | "export-png"
        | "mtcpp" | "mstpp" | "export-settings" | "pipe" | "arrange" | "repetitions" | "orient"
        | "rotate" | "rotate-x" | "rotate-y" | "scale" | "load-settings" | "load-filaments"
        | "skip-objects" | "clone-objects" | "uptodate-settings" | "uptodate-filaments"
        | "downward-settings" | "load-assemble-list" | "datadir" | "outputdir" | "debug"
        | "load-custom-gcodes" | "load-filament-ids" | "makerlab-name" | "makerlab-version"
        | "metadata-name" | "metadata-value" | "camera-view"
        | "o" | "output" | "machine" | "filament" | "process" | "config" | "layer-height" | "infill"
        | "perimeters" | "nozzle" | "temp" | "bed-temp" | "plate" | "input" | "calib-mode"
        | "calib-start" | "calib-end" | "calib-step" | "calib-extruder-id" | "layout"
        | "printer-preset" | "process-preset" | "filament-preset" | "printer" | "engine-info"
        | "simplify" | "simplify-ratio" | "simplify-triangles" | "simplify-objects")
        // PrintConfig.cpp 11698 and 11745 of 7aff212, and `--user-presets` of legacy_flags() (cli_command_line.cpp 107)
        || (libslic3r::faithful_gate("PIN_7AFF212_CLI")
            && matches!(name, "import-positions" | "old-to-new-filament-map" | "user-presets"))
}

#[cfg(test)]
mod timing_tests {
    use super::gcode_timing_requested;

    #[test]
    fn timing_scan_matches_each_native_option() {
        crate::engine_choice::install_default();
        let vectors = if libslic3r::faithful_gate("PIN_7AFF212_VERSION") {
            include_str!("../tests/rust-engine/data/cli_command_line/timing_options.txt")
        } else {
            include_str!("../tests/rust-engine/data/cli_command_line/timing_options_pin_56a57d0.txt")
        };
        for row in vectors.lines() {
            let (name, selected) = row.split_once(' ').unwrap();
            let args = [format!("--{name}"), "--gcode-timing".into()];
            assert_eq!(gcode_timing_requested(&args), selected == "1", "{row}");
        }
        assert!(vectors.lines().count() > 500);
    }
}
