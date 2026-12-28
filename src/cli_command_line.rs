//! The Bambu options used by the Rust front end, from cli_command_line.cpp.
use crate::engine_cli::{CLI_INVALID_PARAMS, PROGRAM};
use std::path::PathBuf;

pub(crate) fn native_tokens() -> bool {
    libslic3r::faithful_gate("CLI_OPTION_TOKENS")
}

#[derive(Debug, PartialEq, Eq)]
pub enum Request {
    Help,
    /// `--list-presets`, with the printer of `--printer`.
    ListPresets { printer: String, user_presets: Vec<String> },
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
    /// `--allow-rotations`: the arrangement may turn the objects.
    pub allow_rotations: bool,
    /// `--project-settings-as-saved` (cli_command_line.cpp 120).
    pub project_settings_as_saved: bool,
    pub part_b: PartBOptions,
}

/// part B: where the settings of a run come from (cli_options.hpp `CliOptions`).
#[derive(Default, Debug, Clone, PartialEq, Eq)]
pub struct PartBOptions {
    /// `--printer-preset`, `--process-preset`, `--filament-preset`
    pub(crate) presets: crate::cli_named_presets::NamedPresets,
    /// `--list-presets`, and `--printer` with it
    pub(crate) list_presets: bool,
    pub(crate) list_printer: String,
    /// `--machine`, `--process`, `--filament`: settings files of one kind
    pub(crate) machine_config: Option<PathBuf>,
    pub(crate) process_config: Option<PathBuf>,
    pub(crate) filament_config: Option<PathBuf>,
    /// `--user-presets`, one for each time it is given
    pub(crate) user_presets: Vec<String>,
    /// `--load-settings`, `--load-filaments`, `--load-defaultfila`, `--uptodate` and its files, `--switch-process`
    pub(crate) merge: crate::cli_load_settings::MergeFlags,
    /// `--allow-newer-file` and `--allow-mix-temp`, the switch given, and `--allow-substitution`
    pub(crate) allow_newer_file: Option<bool>,
    pub(crate) allow_mix_temp: Option<bool>,
    pub(crate) allow_substitution: bool,
    /// `--check-preset`, which changes nothing in slicer_cli either
    pub(crate) check_preset: Option<bool>,
    /// `--replace-filament`, each filament and the one in its place
    pub(crate) replace_filaments: Vec<(i32, i32)>,
    /// `--load-filament-ids`, one filament for each model file
    pub(crate) load_filament_ids: Vec<i32>,
    /// `--downward-check` and `--downward-settings`
    pub(crate) downward_check: Option<bool>,
    pub(crate) downward_settings: Vec<String>,
}

/// cli_flag_support.cpp:62-75: the flags of Snapmaker Orca's own command line that this build refuses, with the reason.
fn refused_in_snapmaker(flag: &str) -> Option<&'static str> {
    crate::cli_named_presets::is_snapmaker().then_some(())?;
    match flag {
        "downward-check" => Some(
            "Snapmaker Orca defines downward_check as an action that takes a list of machine files, so the on/off check has no value to read; \
             this build cannot run the downward check. Drop the flag to slice",
        ),
        "downward-settings" => Some("it names the printers for --downward-check, which this build cannot run. Drop the flag to slice"),
        _ => None,
    }
}

impl PartBOptions {
    /// cli_command_line.cpp:231-273 `store_official`, for the options of the engine's own command line that part B reads.
    /// Whether `flag` is one of them.
    fn take(
        &mut self, flag: &str, inline: Option<&str>, value: &mut dyn FnMut() -> Result<PathBuf, (String, i32)>,
    ) -> Result<bool, (String, i32)> {
        use libslic3r::config::{ConfigOption, ConfigOptionStrings};
        let app = crate::engine_choice::current().app;
        let merge = &mut self.merge;
        if let Some(reason) = refused_in_snapmaker(flag) {
            value()?;
            return Err((format!("Error: --{flag} is a flag of Snapmaker Orca's own command line that slicer-cli does not support: {reason}"), 1));
        }
        // A list of files, each separated from the next by a semicolon; a repeated flag adds to it.
        let list = match flag {
            "load-settings" => Some(&mut merge.load_settings),
            "load-filaments" => Some(&mut merge.load_filaments),
            "uptodate-settings" => Some(&mut merge.uptodate_settings),
            "uptodate-filaments" => Some(&mut merge.uptodate_filaments),
            "downward-settings" => Some(&mut self.downward_settings),
            _ => None,
        };
        if let Some(list) = list {
            let word = value()?;
            let text = word.to_str().expect("arguments are UTF-8 strings");
            let mut files = ConfigOptionStrings::new();
            if !files.deserialize(text, false).unwrap_or(false) {
                return Err((format!("Error: --{flag}: '{text}' is not a value {app} takes for this flag"), 1));
            }
            list.extend(files.values);
            merge.given_lists |= flag != "downward-settings";
            return Ok(true);
        }
        // cli_flag_support.cpp:187-199: a flag of Bambu Studio's command line alone.
        if matches!(flag, "switch-process" | "old-to-new-filament-map") && crate::engine_choice::current().name != "bambu" {
            let engine = if crate::cli_named_presets::is_snapmaker() { "Snapmaker Orca" } else { "OrcaSlicer" };
            let program = crate::engine_choice::current().cpp_program;
            return Err((
                format!("Error: --{flag} works only in slicer_cli (the Bambu Studio engine); {program} runs the {engine} engine, which has no such flag."),
                1,
            ));
        }
        if matches!(flag, "old-to-new-filament-map" | "load-filament-ids") {
            let word = value()?;
            let text = word.to_str().expect("arguments are UTF-8 strings");
            let mut numbers = libslic3r::config::ConfigOptionInts::new();
            if !numbers.deserialize(text, false).unwrap_or(false) {
                return Err((format!("Error: --{flag}: '{text}' is not a value {app} takes for this flag; it takes a whole numbers, comma separated"), 1));
            }
            let list = if flag == "load-filament-ids" { &mut self.load_filament_ids } else { &mut merge.old_to_new_filament_map };
            list.extend(numbers.values);
            return Ok(true);
        }
        let switch = match flag {
            "uptodate" => &mut merge.uptodate,
            "load-defaultfila" => &mut merge.load_defaultfila,
            "switch-process" => &mut merge.switch_process,
            "allow-newer-file" => &mut self.allow_newer_file,
            "downward-check" => &mut self.downward_check,
            // Bambu Studio's own flag, which slicer_cli reads and then uses for nothing (no file of src/ reads `check_preset`).
            "check-preset" if crate::cli_named_presets::is_bambu() => &mut self.check_preset,
            // cli_command_line.cpp:505-517: a flag of slicer-cli in the Snapmaker Orca build, whose engine has no such setting.
            "allow-mix-temp" if crate::cli_named_presets::is_snapmaker() && !matches!(inline, None | Some("0" | "1")) => {
                let value = inline.unwrap_or_default();
                return Err((format!("Error: --allow-mix-temp takes =0 or =1, not '{value}'"), 1));
            }
            "allow-mix-temp" => &mut self.allow_mix_temp,
            "allow-substitution" => {
                self.allow_substitution = true;
                return Ok(true);
            }
            // cli_command_line.cpp:614-634: "5:2" or "5:2,6:3".
            "replace-filament" => {
                let word = value()?;
                let text = word.to_str().expect("arguments are UTF-8 strings");
                let number = |text: &str| text.trim_start().parse::<i32>().ok().filter(|number| *number >= 1);
                let pair = |item: &str| {
                    let (from, to) = item.split_once(':')?;
                    Some((number(from)?, number(to)?)).filter(|(from, to)| from != to)
                };
                // std::getline gives no last piece after a comma that ends the text.
                let pairs: Option<Vec<_>> = text.strip_suffix(',').unwrap_or(text).split(',').map(pair).collect();
                self.replace_filaments.extend(pairs.ok_or_else(|| {
                    (format!("Error: --replace-filament expects two different filament numbers from 1 as FROM:TO, like 5:2 (several: 5:2,6:3), got '{text}'"), 1)
                })?);
                return Ok(true);
            }
            _ => return Ok(false),
        };
        *switch = Some(match inline {
            None | Some("" | "1") => true,
            Some("0") => false,
            Some(other) => return Err((format!("Error: --{flag}: '{other}' is not a value {app} takes for this flag; it takes 1 or 0"), 1)),
        });
        Ok(true)
    }

    /// cli_command_line.cpp:820-830 and cli_run_steps.cpp:486-489, with what the engines are told of `--allow-mix-temp`
    /// (cli_slice_run.cpp:481-490, cli_plate_print.cpp:627-639).
    pub(crate) fn allows(&self) -> libslic3r::app_slice::Allows {
        let mut newer_file = self.allow_newer_file == Some(true);
        // Snapmaker's command line also takes the flag from the environment (Snapmaker_Orca.cpp:1274-1279): any value but empty
        // or "0" turns it on, with this warning.
        if crate::cli_named_presets::is_snapmaker() && std::env::var_os("SNAPMAKER_ORCA_ALLOW_NEWER_FILE").is_some_and(|value| !value.is_empty() && value != "0") {
            eprintln!("Forcing CLI newer-file compatibility from SNAPMAKER_ORCA_ALLOW_NEWER_FILE");
            newer_file = true;
        }
        if let Some(allow) = self.allow_mix_temp {
            match crate::engine_choice::current().name {
                "bambu" => libslic3r::app_slice::emit_event(&serde_json::json!({"event": "warning", "tag": "AllowMixTempIgnored",
                    "message": "--allow-mix-temp has no effect: Bambu Studio 2.9.1 has no plate-level temperature-mix check to lift"})),
                "orca" => libslic3r_orca::print::set_check_multi_filaments_compatibility(!allow),
                _ => {}
            }
        }
        libslic3r::app_slice::Allows { newer_file, substitution: self.allow_substitution, mix_temp: self.allow_mix_temp == Some(true) }
    }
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

/// Gate CLI_SETTING_FLAGS (faithful): every print setting of the engine is a flag, as it is of slicer_cli
/// (cli_command_line.cpp `official_names`), but for those of [`setting_flag_refusal`]. `=0` refuses them by name as before.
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
    format!(
        "{flag} is not a flag of {PROGRAM}: the Rust engine takes only {flags}{geometry}{diameter}{nozzle}{temperatures}{slice}{extra}{timing} so far. \
         Use {program} ({maker}) for {flag}."
    )
}

/// `--nozzle-diameter` has its own arm of the parser, unless its gate is off.
fn has_its_own_arm(key: &str) -> bool {
    key == "nozzle_diameter"
}

/// cli_flag_support.cpp:135-142 `foreign_flag_refusal`, its first arm: the engine keeps the filament map off its command line.
fn filament_map_refusal(flag: &str) -> Option<String> {
    (crate::cli_named_presets::is_snapmaker() && matches!(flag, "filament-map" | "filament-map-mode")).then(|| {
        format!(
            "--{flag} works in slicer_cli and slicer_cli-orcaslicer, for printers with a left and a right extruder; slicer_cli-snapmaker runs the \
             Snapmaker Orca engine, which keeps no filament map on a plate."
        )
    })
}

/// cli_flag_support.cpp:190-237 `setting_flag_refusal`: a setting the official command line does more with than lay it over the
/// loaded settings, in the engines whose command line does not do the same yet.
fn setting_flag_refusal(key: &str) -> Option<String> {
    let engine = crate::engine_choice::current();
    // Neither official command line runs post-processing scripts, so the setting would be taken and do nothing.
    if key == "post_process" {
        return Some(
            "--post-process: slicer-cli does not run post-processing scripts, as the official command lines do not; run the script on the \
             G-code yourself."
                .into(),
        );
    }
    let reason = match (engine.name, key) {
        ("snapmaker", "filament_volume_map" | "filament_nozzle_map") => "the official CLI re-derives the filament-to-nozzle grouping from it",
        ("orca", "extruder_nozzle_count" | "extruder_nozzle_volume_type" | "extruder_nozzle_diameter" | "extruder_nozzle_slot" | "ams_nozzle_idx") => {
            "the official CLI re-derives the nozzle setup from it"
        }
        _ => return None,
    };
    Some(format!(
        "--{} is a {} setting that slicer-cli does not take on the command line yet: {reason}. Set it in the 3MF or the presets instead.",
        key.replace('_', "-"),
        engine.app
    ))
}

/// cli_command_line.cpp 141-162 `official_names`, for the print settings: the setting a flag names in the engine of this run.
fn setting_of_flag(flag: &str) -> Option<&'static str> {
    // cli_command_line.cpp:148-156: Snapmaker Orca's nozzle flow and the filaments' use of it, which its engine keeps off its own
    // command line.
    if crate::cli_named_presets::is_snapmaker() {
        match flag {
            "nozzle-volume-type" => return Some("nozzle_volume_type"),
            "filament-volume-type" => return Some("filament_volume_type"),
            _ => {}
        }
    }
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
    !has_its_own_arm(&key) && !flag.contains('_') && def.is_some_and(|def| def.cli_args(&key).is_empty())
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
        // cli_command_line.cpp:704-712: "Auto For Quality" is a mode the engine's list leaves out.
        let quality_mode = key == "filament_map_mode" && chosen == "Auto For Quality";
        if !quality_mode && !def.has_enum_value(&chosen) {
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
    let mut part_b = PartBOptions::default();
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
                    }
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
                // part B
                "printer-preset" => part_b.presets.printer = value()?.to_string_lossy().into_owned(),
                "process-preset" => part_b.presets.process = value()?.to_string_lossy().into_owned(),
                "filament-preset" => part_b.presets.filaments.push(value()?.to_string_lossy().into_owned()),
                "list-presets" => part_b.list_presets = true,
                "user-presets" => part_b.user_presets.push(value()?.to_string_lossy().into_owned()),
                "printer" => part_b.list_printer = value()?.to_string_lossy().into_owned(),
                "machine" => part_b.machine_config = Some(value()?).filter(|path| !path.as_os_str().is_empty()),
                "process" => part_b.process_config = Some(value()?).filter(|path| !path.as_os_str().is_empty()),
                "filament" => part_b.filament_config = Some(value()?).filter(|path| !path.as_os_str().is_empty()),
                _ if native && part_b.take(flag, inline, &mut value)? => {}
                _ if native && filament_map_refusal(flag).is_some() => {
                    return Err((format!("Error: {}", filament_map_refusal(flag).expect("the guard found it")), 1));
                }
                // end of part B
                // cli_command_line.cpp 677-737: a print setting of the engine.
                _ if setting_flags_enabled() && setting_of_flag(flag).is_some_and(|key| !has_its_own_arm(key)) => {
                    use libslic3r::config::ConfigOptionType::{CoBool, CoBools};
                    let key = setting_of_flag(flag).expect("the guard found it");
                    let def = &libslic3r::print_config::config_def::print_config_def().options[key];
                    let word = if matches!(def.r#type, CoBool | CoBools) { PathBuf::from(inline.unwrap_or_default()) } else { value()? };
                    let text = word.to_str().expect("arguments are UTF-8 strings");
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
        // cli_command_line.cpp:797-800 `extra_config_refusal`
        if let Some(why) = geometry.extra_config.keys().find_map(|key| setting_flag_refusal(key)) {
            return Err((format!("Error: {why}"), 1));
        }
    }
    // cli_command_line.cpp 792-796
    if slice_plate.is_some_and(|plate| plate < 0) {
        return Err(("Error: --slice expects 0 (every plate) or a plate number\n".into(), 1));
    }
    if help {
        return Ok(Request::Help);
    }
    // part B: cli_startup.cpp 256-281, before the input is looked at.
    if part_b.list_presets {
        return match slice_plate {
            Some(_) => Err(("Error: --list-presets lists this engine's presets and slices nothing; give it without --slice.".into(), CLI_INVALID_PARAMS)),
            None => Ok(Request::ListPresets { printer: part_b.list_printer, user_presets: part_b.user_presets }),
        };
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
        allow_rotations,
        project_settings_as_saved,
        part_b,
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
