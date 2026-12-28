//! The Bambu options used by the Rust front end, from cli_command_line.cpp.
use crate::engine_cli::{CLI_INVALID_PARAMS, PROGRAM};
use std::path::PathBuf;

pub(crate) fn native_tokens() -> bool {
    libslic3r::faithful_gate("CLI_OPTION_TOKENS")
}

#[derive(Debug, PartialEq)]
pub enum Request {
    Help,
    Slice(SliceRequest),
}

#[derive(Debug, Clone, PartialEq)]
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
    /// `--allow-rotations`: the arrangement may turn the objects.
    pub allow_rotations: bool,
    /// `--project-settings-as-saved` (cli_command_line.cpp 120).
    pub project_settings_as_saved: bool,
    /// What the run does with its models and plates before it slices.
    pub part_c: PartCOptions,
}

/// cli_command_line.cpp 496-563 keeps official settings and raw legacy
/// overrides separately. main.cpp 10676-10681 applies the latter last.
#[derive(Default, Debug, Clone, Eq, PartialEq)]
pub struct GeometryOptions {
    pub extra_config: std::collections::BTreeMap<String, String>,
    pub overrides: std::collections::BTreeMap<String, String>,
}

pub(crate) fn geometry_options_enabled() -> bool {
    native_tokens() && libslic3r::faithful_gate("CLI_GEOMETRY_OPTIONS")
}

/// Gate CLI_SETTING_FLAGS (faithful): every print setting of the engine is a flag, as it is of slicer_cli
/// (cli_command_line.cpp `official_names`), but for those the command line does more with than lay them over the job's
/// settings ([`needs_a_step_of_its_own`]). `=0` refuses them by name as before.
pub(crate) fn setting_flags_enabled() -> bool {
    native_tokens() && geometry_options_enabled() && libslic3r::faithful_gate("CLI_SETTING_FLAGS")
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
    let geometry = if setting_flags_enabled() { format!("{geometry}, the other print settings (such as --brim-width)") } else { geometry.to_owned() };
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
    let slice = if no_check_flag_enabled() { format!("{slice}, --no-check, --allow-rotations, --project-settings-as-saved") } else { slice.to_owned() };
    let slice = if model_step_flags_enabled() {
        format!("{slice}, the steps on the models (--scale, --rotate, --orient, --arrange, --repetitions, --simplify and their kind)")
    } else {
        slice
    };
    format!(
        "{flag} is not a flag of {PROGRAM}: the Rust engine takes only {flags}{geometry}{diameter}{nozzle}{temperatures}{slice}{extra}{timing} so far. \
         Use {program} ({maker}) for {flag}."
    )
}

/// The settings the command line does more with than lay them over the job's (cli_flag_support.cpp `setting_flag_refusal`,
/// cli_plate_settings.cpp `apply_filament_map_flag`, cli_nozzle_options.cpp, cli_load_settings.cpp). These steps are not
/// ported, so the flags are refused by name.
fn needs_a_step_of_its_own(key: &str) -> bool {
    matches!(
        key,
        "nozzle_volume_type" | "filament_map" | "filament_map_mode" | "filament_volume_map" | "filament_nozzle_map"
            | "extruder_nozzle_count" | "extruder_nozzle_volume_type" | "extruder_nozzle_diameter" | "extruder_nozzle_slot"
            | "ams_nozzle_idx" | "filament_volume_type" | "filament_colour"
    )
    // Its own arm of the parser takes it, unless its gate is off.
    || key == "nozzle_diameter"
}

/// cli_command_line.cpp 141-162 `official_names`, for the print settings: the setting a flag names in the engine of this run.
fn setting_of_flag(flag: &str) -> Option<&'static str> {
    use std::{collections::HashMap, sync::OnceLock};
    static NAMES: OnceLock<HashMap<String, &'static str>> = OnceLock::new();
    let names = NAMES.get_or_init(|| {
        let options = &libslic3r::print_config::config_def::print_config_def().options;
        options.iter().flat_map(|(key, def)| def.cli_args(key).into_iter().map(move |name| (name, key.as_str()))).collect()
    });
    names.get(flag).copied()
}

/// Whether the setting `flag` would name has no flag in the engine of this run (`ConfigOptionDef::nocli`).
fn kept_off_the_command_line(flag: &str) -> bool {
    let key = flag.replace('-', "_");
    let def = libslic3r::print_config::config_def::print_config_def().options.get(&key);
    !needs_a_step_of_its_own(&key) && !flag.contains('_') && def.is_some_and(|def| def.cli_args(&key).is_empty())
}

/// cli_command_line.cpp 202-229: why a value did not take, in words a user can act on.
fn bad_value_sentence(flag: &str, def: &libslic3r::config::ConfigOptionDef, value: &str) -> String {
    use libslic3r::config::ConfigOptionType::*;
    let app = crate::engine_choice::current().app;
    let takes = if !def.enum_values.is_empty() {
        format!("; use one of: {}", def.enum_values.join(", "))
    } else {
        match def.r#type {
            CoInt => "; it takes a whole number",
            CoInts => "; it takes a whole numbers, comma separated",
            CoFloat => "; it takes a number",
            CoFloats => "; it takes a numbers, comma separated",
            CoPercent | CoPercents => "; it takes a percentage such as 15%",
            CoFloatOrPercent | CoFloatsOrPercents => "; it takes a number or a percentage",
            CoBool | CoBools => "; it takes 1 or 0",
            CoPoint | CoPoints => "; it takes points as XxY",
            _ => "",
        }
        .to_owned()
    };
    format!("Error: --{flag}: '{value}' is not a value {app} takes for this flag{takes}")
}

/// cli_command_line.cpp 231-273 `store_official` and 706-717: `value` of the flag into `given`, and its text into `texts` for
/// the job's settings, where every digit of a number counts.
fn store_setting(
    given: &mut libslic3r::print_config::config_def::DynamicPrintConfig, texts: &mut std::collections::BTreeMap<String, String>, flag: &str,
    key: &str, value: &str,
) -> Result<(), String> {
    use libslic3r::config::{escape_string_cstyle, ConfigBase, ConfigOptionResolver, ConfigOptionType, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    let def = &libslic3r::print_config::config_def::print_config_def().options[key];
    let refused = || bad_value_sentence(flag, def, value);
    let existing = given.has(key);
    // `cfg.option(opt_key, true)`: a value the names of older versions leave out still leaves the default as given.
    given.option_mut(key, true).ok().flatten().ok_or_else(refused)?;
    // A flag without a value turns a yes-or-no setting on.
    let text = match def.r#type {
        ConfigOptionType::CoBool | ConfigOptionType::CoBools if value.is_empty() => "1".to_owned(),
        ConfigOptionType::CoString => escape_string_cstyle(value),
        _ => value.to_owned(),
    };
    let is_vector = def.r#type as i32 & ConfigOptionType::CoVectorType as i32 != 0;
    let stored = if is_vector && def.r#type != ConfigOptionType::CoEnums || matches!(def.r#type, ConfigOptionType::CoBool | ConfigOptionType::CoString) {
        // The option reads the value itself, without the names of older versions.
        let option = given.option_mut(key, true).ok().flatten().ok_or_else(refused)?;
        if let Some(rows) = option.as_vector_base_mut().filter(|_| !existing) {
            rows.clear();
        }
        option.deserialize(&text, is_vector)
    } else {
        let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
        given.set_deserialize_nothrow(key, &text, &mut context, existing && is_vector)
    };
    if !stored.unwrap_or(false) {
        return Err(refused());
    }
    // A value the engine knows but does not list as a choice is not one for the setting itself.
    if def.r#type == ConfigOptionType::CoEnum && !def.enum_values.is_empty() {
        let chosen = given.opt_serialize(key).unwrap_or_default();
        if !def.has_enum_value(&chosen) {
            return Err(refused());
        }
    }
    let separator = match def.r#type {
        ConfigOptionType::CoStrings => ';',
        ConfigOptionType::CoPointsGroups => '#',
        _ => ',',
    };
    match texts.get_mut(key).filter(|_| is_vector) {
        Some(rows) => {
            rows.push(separator);
            rows.push_str(&text);
        }
        // As the option holds it: the names of older versions can have changed the value.
        None if !is_vector => {
            texts.insert(key.to_owned(), given.option(key).map_or(text, scalar_text));
        }
        None => {
            texts.insert(key.to_owned(), text);
        }
    }
    Ok(())
}

/// The text of a single value with every digit of a number: `ConfigOption::serialize` rounds to six.
fn scalar_text(option: &dyn libslic3r::config::ConfigOption) -> String {
    use libslic3r::config::{ConfigOptionFloat, ConfigOptionFloatOrPercent, ConfigOptionPercent};
    let any = option.as_any();
    if let Some(percent) = any.downcast_ref::<ConfigOptionPercent>() {
        format!("{}%", percent.value)
    } else if let Some(number) = any.downcast_ref::<ConfigOptionFloat>() {
        number.value.to_string()
    } else if let Some(either) = any.downcast_ref::<ConfigOptionFloatOrPercent>() {
        format!("{}{}", either.value, if either.percent { "%" } else { "" })
    } else {
        option.serialize().unwrap_or_default()
    }
}

/// cli_command_line.cpp 776-795: `extra_config.normalize_fdm()`, what the engine makes of the settings given together (a vase
/// has one wall and no infill).
fn normalize_settings(
    given: &libslic3r::print_config::config_def::DynamicPrintConfig, texts: &mut std::collections::BTreeMap<String, String>,
) -> Result<(), String> {
    use libslic3r::config::{ConfigBase, ConfigOption, ConfigOptionResolver};
    let mut normalized = given.clone();
    // Snapmaker Orca's reads nozzle_diameter whenever wipe_tower_filament is set (its PrintConfig.cpp 7892-7897).
    if normalized.has("wipe_tower_filament") && !normalized.has("nozzle_diameter") {
        normalized.erase("wipe_tower_filament");
    }
    normalized.normalize_fdm().map_err(|e| format!("Error: {e}"))?;
    for key in ConfigBase::keys(&normalized) {
        let Some(option) = normalized.option(&key) else { continue };
        let same = given.option(&key).is_some_and(|before| before.operator_eq(option).unwrap_or(false));
        if !same {
            texts.insert(key.clone(), ConfigOption::serialize(option).map_err(|e| format!("Error: {e}"))?);
        }
    }
    Ok(())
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
    let mut allow_rotations = false;
    let mut project_settings_as_saved = false;
    // cli_startup.cpp 225: several filaments on one plate unless the flag says no.
    let mut part_c = PartCOptions { arrange: -1, allow_multicolor_oneplate: true, ..Default::default() };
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
                // `--allow-rotations` is one too (cli_startup.cpp 224).
                "no-check" | "allow-rotations" if no_check_flag_enabled() => {
                    let given = match inline {
                        None | Some("") | Some("1") => true,
                        Some("0") => false,
                        Some(other) => {
                            return Err((
                                format!("Error: --{flag}: '{other}' is not a value {app} takes for this flag; it takes 1 or 0"),
                                1,
                            ))
                        }
                    };
                    if flag == "no-check" {
                        no_check = Some(given);
                    } else {
                        allow_rotations = given;
                        part_c.allow_rotations_given = true;
                    }
                }
                "project-settings-as-saved" => project_settings_as_saved = true,
                // part C
                _ if model_step_flags_enabled() && PartCOptions::takes(flag) => {
                    let word = if PartCOptions::takes_value(flag) { value()? } else { PathBuf::from(inline.unwrap_or_default()) };
                    part_c.store(flag, word.to_str().expect("arguments are UTF-8 strings")).map_err(|why| (why, 1))?;
                }
                // end of part C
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
                // cli_command_line.cpp 677-737: a print setting of the engine.
                _ if setting_flags_enabled() && setting_of_flag(flag).is_some_and(|key| !needs_a_step_of_its_own(key)) => {
                    use libslic3r::config::ConfigOptionType::{CoBool, CoBools};
                    let key = setting_of_flag(flag).expect("the guard found it");
                    let def = &libslic3r::print_config::config_def::print_config_def().options[key];
                    let word = if matches!(def.r#type, CoBool | CoBools) { PathBuf::from(inline.unwrap_or_default()) } else { value()? };
                    let text = word.to_str().expect("arguments are UTF-8 strings");
                    // cli_flag_support.cpp 226-232.
                    if key == "post_process" {
                        return Err((
                            "Error: --post-process: slicer-cli does not run post-processing scripts, as the official command lines do not; \
                             run the script on the G-code yourself."
                                .into(),
                            1,
                        ));
                    }
                    store_setting(&mut official, &mut geometry.extra_config, flag, key, text).map_err(|why| (why, 1))?;
                }
                // cli_command_line.cpp 739-744: a setting the engine keeps off its own command line.
                _ if setting_flags_enabled() && kept_off_the_command_line(flag) => {
                    return Err((
                        format!("Error: {word} is not a flag of this binary and not a setting of its {app} engine; run --help for the flags"),
                        1,
                    ));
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
        if setting_flags_enabled() {
            normalize_settings(&official, &mut geometry.extra_config).map_err(|why| (why, 1))?;
        }
    }
    // cli_command_line.cpp 792-796
    if slice_plate.is_some_and(|plate| plate < 0) {
        return Err(("Error: --slice expects 0 (every plate) or a plate number\n".into(), 1));
    }
    if help {
        return Ok(Request::Help);
    }
    // Every list of files is loaded; model files after a project are laid out with it (cli_plate_plan.cpp `trailing_models_port`).
    let files_are_loaded = model_step_flags_enabled();
    if inputs.len() > 1
        && !files_are_loaded
        && slice_plate.is_none()
        && !(several_model_files_output_enabled()
            && inputs.iter().all(|p| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("stl"))))
    {
        return Err(multiple_models());
    }
    // R1032: `--slice` arranges model files; with one 3MF it slices the plates of a project (CLI_PROJECT_PLATES).
    let one_3mf = inputs.len() == 1 && inputs[0].extension().is_some_and(|e| e.eq_ignore_ascii_case("3mf"));
    if slice_plate.is_some()
        && !files_are_loaded
        && inputs.iter().any(|p| !p.extension().is_some_and(|e| e.eq_ignore_ascii_case("stl")))
        && !(one_3mf && project_plates_enabled())
    {
        return Err((refusal("--slice"), CLI_INVALID_PARAMS));
    }
    if inputs.is_empty() && part_c.load_assemble_list.is_empty() && !part_c.is_layout() {
        return Err((
            format!("No model file was given. Run {PROGRAM} --help for the call."),
            CLI_INVALID_PARAMS,
        ));
    }
    // The assemble list stands in for the model files.
    let input = if inputs.is_empty() { PathBuf::new() } else { inputs.remove(0) };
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
        allow_rotations,
        project_settings_as_saved,
        part_c,
    }))
}

// part C

/// Gate CLI_MODEL_STEP_FLAGS (faithful): the flags of what a run does with its models and plates before it slices. `=0` refuses
/// them by name as before.
pub(crate) fn model_step_flags_enabled() -> bool {
    native_tokens() && several_model_files_enabled() && libslic3r::faithful_gate("CLI_MODEL_STEP_FLAGS")
}

/// `CliOptions::Simplify` (cli_options.hpp 90-99).
#[derive(Default, Debug, Clone, PartialEq)]
pub struct SimplifyOptions {
    /// extra-high, high, medium, low, extra-low
    pub level: String,
    /// The percent of each part's triangles to remove, inside (0, 100).
    pub ratio: Option<f64>,
    /// The wanted triangle count of a part.
    pub triangles: Option<i32>,
    /// `--simplify-objects`: the ids of a project's objects; `None` for every object.
    pub objects: Option<Vec<i32>>,
    pub keep_paint: bool,
}

/// The options of `CLITransformConfigDef` and `CLIMiscConfigDef` that act on the models and the plates, and slicer-cli's own.
#[derive(Default, Debug, Clone, PartialEq)]
pub struct PartCOptions {
    /// `CliOptions::transforms`: the transforms given, in the order of the command line, each where it was given first.
    pub transforms: Vec<&'static str>,
    /// Every option given, by its key.
    pub given: std::collections::BTreeSet<&'static str>,
    /// `--arrange`: 0 off, 1 forced, any other number automatic; -1 when it was not given.
    pub arrange: i32,
    pub repetitions: i32,
    pub orient: i32,
    pub ensure_on_bed: bool,
    pub rotate: f64,
    pub rotate_x: f64,
    pub rotate_y: f64,
    pub scale: f64,
    pub enable_timelapse: bool,
    pub allow_multicolor_oneplate: bool,
    pub avoid_extrusion_cali_region: bool,
    pub align_to_y_axis: bool,
    pub skip_objects: Vec<i32>,
    pub clone_objects: Vec<i32>,
    /// `--plate`: 0 for every plate.
    pub plate_id: i32,
    pub simplify: SimplifyOptions,
    pub ground_largest_face: bool,
    /// The text of `--ground-face-normal`, read when the step runs.
    pub ground_face_normal: String,
    pub ground_face_point: String,
    /// `ModeArgs::calib`
    pub calib: crate::calib_args::CalibOptions,
    /// `--load-custom-gcodes`
    pub load_custom_gcodes: String,
    /// `--load-assemble-list`: the file whose list the run builds its plates from (`assemble_list_file`).
    pub load_assemble_list: String,
    /// `--import-positions`
    pub import_positions: String,
    /// `--allow-rotations` was given.
    pub allow_rotations_given: bool,
    /// `ModeArgs::layout_json_file`: `--layout`
    pub layout_json_file: String,
    /// `ModeArgs::layout_plan_mode`: `--layout-plan`
    pub layout_plan_mode: bool,
}

/// The flags of the engine's own definitions, by flag: the key, and whether it is a transform.
const MODEL_FLAGS: [(&str, &str, bool); 22] = [
    ("arrange", "arrange", true),
    ("repetitions", "repetitions", true),
    ("ensure-on-bed", "ensure_on_bed", true),
    ("assemble", "assemble", true),
    ("convert-unit", "convert_unit", true),
    ("orient", "orient", true),
    ("rotate", "rotate", true),
    ("rotate-x", "rotate_x", true),
    ("rotate-y", "rotate_y", true),
    ("scale", "scale", true),
    ("skip-objects", "skip_objects", false),
    ("clone-objects", "clone_objects", false),
    ("enable-timelapse", "enable_timelapse", false),
    ("allow-multicolor-oneplate", "allow_multicolor_oneplate", false),
    ("avoid-extrusion-cali-region", "avoid_extrusion_cali_region", false),
    ("load-custom-gcodes", "load_custom_gcodes", false),
    ("load-assemble-list", "load_assemble_list", false),
    // Only of Bambu Studio (BAMBU_ONLY_FLAGS).
    ("import-positions", "import_positions", false),
    // Only of OrcaSlicer (ORCA_ONLY_FLAGS).
    ("align-to-y-axis", "align_to_y_axis", false),
    ("ground-largest-face", "ground_largest_face", true),
    ("ground-face-normal", "ground_face_normal", true),
    ("ground-face-point", "ground_face_point", true),
];

/// cli_flag_support.cpp 27-31 `bambu_only_keys`, those of these steps.
const BAMBU_ONLY_FLAGS: [&str; 1] = ["import-positions"];

/// cli_flag_support.cpp 34-40 `orca_only_keys`, those of these steps.
const ORCA_ONLY_FLAGS: [&str; 5] = ["align-to-y-axis", "ground-largest-face", "ground-face-normal", "ground-face-point", "repair"];

/// slicer-cli's own flags (cli_command_line.cpp `legacy_flags`).
const OWN_MODEL_FLAGS: [&str; 14] = [
    "plate", "simplify", "simplify-ratio", "simplify-triangles", "simplify-objects", "simplify-keep-paint", "calib-mode", "calib-start",
    "calib-end", "calib-step", "calib-extruder-id", "calib-no-numbers", "layout", "layout-plan",
];

/// cli_command_line.cpp 170-181 `parse_int_text`: `std::stol` over the whole word.
fn parse_int_text(text: &str) -> Option<i32> {
    text.trim_start().parse().ok()
}

impl PartCOptions {
    pub fn given_flag(&self, key: &str) -> bool {
        self.given.contains(key)
    }

    /// Whether a flag of these steps was given.
    pub fn is_given(&self) -> bool {
        !self.given.is_empty() || self.plate_id != 0 || self.simplify != SimplifyOptions::default() || !self.calib.mode.is_empty()
    }

    /// Whether the call arranges a layout request and slices nothing (cli_startup.cpp 470-505).
    pub fn is_layout(&self) -> bool {
        self.layout_plan_mode || !self.layout_json_file.is_empty()
    }

    /// `CliOptions::arrange_forced`
    pub fn arrange_forced(&self) -> bool {
        self.given_flag("arrange") && self.arrange == 1
    }

    /// `CliOptions::arrange_auto`: neither 0 nor 1, or not given.
    pub fn arrange_auto(&self) -> bool {
        !self.given_flag("arrange") || !matches!(self.arrange, 0 | 1)
    }

    pub(crate) fn takes(flag: &str) -> bool {
        MODEL_FLAGS.iter().any(|(name, ..)| *name == flag) || OWN_MODEL_FLAGS.contains(&flag) || Self::foreign_flag_refusal(flag).is_some()
    }

    pub(crate) fn takes_value(flag: &str) -> bool {
        Self::takes(flag)
            && !matches!(
                flag,
                "ensure-on-bed" | "assemble" | "convert-unit" | "enable-timelapse" | "allow-multicolor-oneplate" | "avoid-extrusion-cali-region"
                    | "align-to-y-axis" | "simplify-keep-paint" | "ground-largest-face" | "repair" | "calib-no-numbers" | "layout-plan"
            )
    }

    /// cli_flag_support.cpp 135-161 `foreign_flag_refusal`: a flag only another engine's command line has.
    fn foreign_flag_refusal(flag: &str) -> Option<String> {
        let engine = crate::engine_choice::current();
        if BAMBU_ONLY_FLAGS.contains(&flag) && engine.name != "bambu" {
            let of = if engine.name == "orca" { "the OrcaSlicer engine" } else { "the Snapmaker Orca engine" };
            return Some(format!(
                "Error: --{flag} works only in slicer_cli (the Bambu Studio engine); {} runs {of}, which has no such flag.",
                engine.cpp_program
            ));
        }
        (ORCA_ONLY_FLAGS.contains(&flag) && engine.name != "orca").then(|| {
            let of = if engine.name == "bambu" { "the Bambu Studio engine" } else { "the Snapmaker Orca engine" };
            format!(
                "Error: --{flag} works only in slicer_cli-orcaslicer (the OrcaSlicer engine); {} runs {of}, which has no such flag.",
                engine.cpp_program
            )
        })
    }

    /// Takes one flag with its value, the empty text for a yes-or-no flag without one (cli_command_line.cpp 231-273, 544-640 and
    /// 677-737).
    fn store(&mut self, flag: &str, value: &str) -> Result<(), String> {
        use libslic3r::config::{ConfigOption, ConfigOptionFloat, ConfigOptionInt, ConfigOptionInts};
        if let Some(why) = Self::foreign_flag_refusal(flag) {
            return Err(why);
        }
        let Some(&(_, key, transform)) = MODEL_FLAGS.iter().find(|(name, ..)| *name == flag) else {
            return self.store_own(flag, value);
        };
        let refused = |takes: &str| {
            let app = crate::engine_choice::current().app;
            format!("Error: --{flag}: '{value}' is not a value {app} takes for this flag; it takes {takes}")
        };
        if key == "arrange" && parse_int_text(value).is_none() {
            return Err(format!("Error: --{flag} expects an integer, got '{value}'\n"));
        }
        let first = self.given.insert(key);
        if first && transform {
            self.transforms.push(key);
        }
        match key {
            "arrange" | "repetitions" | "orient" => {
                let mut option = ConfigOptionInt::with_value(0);
                option.deserialize(value, false).ok().filter(|read| *read).ok_or_else(|| refused("a whole number"))?;
                *match key {
                    "arrange" => &mut self.arrange,
                    "repetitions" => &mut self.repetitions,
                    _ => &mut self.orient,
                } = option.value;
            }
            "rotate" | "rotate_x" | "rotate_y" | "scale" => {
                let mut option = ConfigOptionFloat::with_value(0.);
                option.deserialize(value, false).ok().filter(|read| *read).ok_or_else(|| refused("a number"))?;
                *match key {
                    "rotate" => &mut self.rotate,
                    "rotate_x" => &mut self.rotate_x,
                    "rotate_y" => &mut self.rotate_y,
                    _ => &mut self.scale,
                } = option.value;
            }
            "ground_face_normal" => self.ground_face_normal = value.to_owned(),
            "ground_face_point" => self.ground_face_point = value.to_owned(),
            "load_custom_gcodes" => self.load_custom_gcodes = value.to_owned(),
            "load_assemble_list" => self.load_assemble_list = value.to_owned(),
            "import_positions" => self.import_positions = value.to_owned(),
            "skip_objects" | "clone_objects" => {
                let ids = if key == "skip_objects" { &mut self.skip_objects } else { &mut self.clone_objects };
                let mut option = ConfigOptionInts::from_values(std::mem::take(ids));
                let read = option.deserialize(value, true).unwrap_or(false);
                *ids = option.values;
                if !read {
                    return Err(refused("a whole numbers, comma separated"));
                }
            }
            _ => {
                let on = match value {
                    "" | "1" => true,
                    "0" => false,
                    _ => return Err(refused("1 or 0")),
                };
                match key {
                    "ensure_on_bed" => self.ensure_on_bed = on,
                    "enable_timelapse" => self.enable_timelapse = on,
                    "allow_multicolor_oneplate" => self.allow_multicolor_oneplate = on,
                    "avoid_extrusion_cali_region" => self.avoid_extrusion_cali_region = on,
                    "align_to_y_axis" => self.align_to_y_axis = on,
                    "ground_largest_face" => self.ground_largest_face = on,
                    // --assemble and --convert-unit run when they are given, whatever their value.
                    _ => {}
                }
            }
        }
        Ok(())
    }

    /// cli_command_line.cpp 480-640 `apply_legacy_flag`
    fn store_own(&mut self, flag: &str, value: &str) -> Result<(), String> {
        match flag {
            "plate" => {
                self.plate_id = parse_int_text(value)
                    .filter(|plate| *plate >= 0)
                    .ok_or_else(|| format!("Error: --plate: '{value}' is not a plate number; give 0 for every plate, or a plate number"))?;
            }
            "simplify" => {
                if !crate::cli_simplify::DETAIL_LEVELS.iter().any(|level| level.name == value) {
                    return Err(format!("Error: --simplify expects one of extra-high, high, medium, low, extra-low, got '{value}'"));
                }
                self.simplify.level = value.to_owned();
            }
            "simplify-ratio" => {
                let ratio: f64 = value.trim_start().parse().map_err(|_| format!("Error: --simplify-ratio expects a number, got '{value}'\n"))?;
                // 0 keeps every triangle and 100 keeps none (GLGizmoSimplify.cpp 859-867): neither is a reduction.
                if !ratio.is_finite() || ratio <= 0. || ratio >= 100. {
                    return Err(format!("Error: --simplify-ratio expects a percent above 0 and below 100, got '{value}'"));
                }
                self.simplify.ratio = Some(ratio);
            }
            "simplify-triangles" => {
                let count = parse_int_text(value).ok_or_else(|| format!("Error: --simplify-triangles expects an integer, got '{value}'\n"))?;
                if count < 1 {
                    return Err(format!("Error: --simplify-triangles expects a count of at least 1, got '{value}'"));
                }
                self.simplify.triangles = Some(count);
            }
            "simplify-objects" => {
                // `std::getline` gives no item after a comma that ends the list.
                let list = value.strip_suffix(',').unwrap_or(value);
                let ids: Option<Vec<i32>> = if value.is_empty() { None } else { list.split(',').map(parse_int_text).collect() };
                self.simplify.objects = Some(ids.ok_or_else(|| {
                    format!("Error: --simplify-objects expects object ids separated by commas, like 3,5,10, got '{value}'")
                })?);
            }
            "calib-mode" => self.calib.mode = value.to_owned(),
            "calib-start" | "calib-end" | "calib-step" => {
                let number: f64 = value.trim_start().parse().map_err(|_| format!("Error: --{flag} expects a number, got '{value}'\n"))?;
                *match flag {
                    "calib-start" => &mut self.calib.start,
                    "calib-end" => &mut self.calib.end,
                    _ => &mut self.calib.step,
                } = Some(number);
            }
            "calib-extruder-id" => {
                self.calib.extruder_id =
                    parse_int_text(value).ok_or_else(|| format!("Error: --calib-extruder-id expects an integer, got '{value}'\n"))?;
            }
            "calib-no-numbers" => self.calib.print_numbers = false,
            "layout" => self.layout_json_file = value.to_owned(),
            "layout-plan" => self.layout_plan_mode = true,
            _ => self.simplify.keep_paint = true,
        }
        Ok(())
    }
}

// end of part C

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
/// that command line either way, so only the presence of that one stderr line can differ.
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
