//! Reading the command line (cli_command_line.cpp, cli_command_line.hpp).
//!
//! Two families of flags, read in one pass: the official command lines' (their own options and every print setting, spelled
//! as the key with dashes) through the engine's option table, and slicer-cli's own from the table [`own_flag_defs`]. The
//! sentences are the ones of the C++ program of the engine that runs. A flag that is read and that nothing carries out yet
//! is refused later, by `cli_flag_support::not_carried_out`.

use crate::cli_simplify::simplify_keep_paint_refusal;
use crate::cli_flag_support::{
    all_binaries_label, dash, extra_config_refusal, foreign_flag_refusal, not_carried_out, official_flag_refusal, other_engine_only_flags, works_in,
};
use crate::cli_options::{CalibOptions, CliOptions, ModeArgs, PartBOptions, Simplify};
use crate::cli_slice_export::PartDOptions;
use crate::engine_choice;
use crate::engine_cli::CLI_INVALID_PARAMS;
use libslic3r::cli_config_def::{cli_config_defs, DynamicPrintAndCliConfig};
use libslic3r::config::{ConfigBase, ConfigOption, ConfigOptionDef, ConfigOptionInts, ConfigOptionResolver, ConfigOptionType};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::LazyLock;

/// A command line that cannot run (cli_command_line.hpp 41-47): the official result code and why.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParseRefusal {
    /// `CLI_INVALID_PARAMS`
    pub code: i32,
    /// The sentence, without the `Error: ` in front of it.
    pub message: String,
    /// The usage follows the sentence.
    pub with_usage: bool,
}

/// One of slicer-cli's own flags (lines 73-78 `LegacyFlag`).
pub(crate) struct OwnFlagDef {
    pub name: &'static str,
    /// What `--help` calls its value; empty for a flag without one.
    value: &'static str,
    pub help: &'static str,
}

impl OwnFlagDef {
    pub fn takes_value(&self) -> bool {
        !self.value.is_empty()
    }
}

/// Lines 80-142 `legacy_flags()`. An official flag of the same name is asked first.
const OWN_FLAGS: &[OwnFlagDef] = &[
    OwnFlagDef { name: "v", value: "", help: "Verbose engine log (same as --verbose)" },
    OwnFlagDef { name: "verbose", value: "", help: "Verbose engine log" },
    OwnFlagDef { name: "o", value: "FILE", help: "Output G-code file for the default call (default: output.gcode)" },
    OwnFlagDef { name: "output", value: "FILE", help: "Same as -o" },
    OwnFlagDef { name: "machine", value: "FILE", help: "Printer settings file (JSON)" },
    OwnFlagDef { name: "filament", value: "FILE", help: "Filament settings file (JSON)" },
    OwnFlagDef { name: "process", value: "FILE", help: "Process settings file (JSON)" },
    OwnFlagDef { name: "config", value: "FILE", help: "Settings bundle (JSON)" },
    OwnFlagDef { name: "layer-height", value: "MM", help: "Layer height (also the official setting flag of the same name)" },
    OwnFlagDef { name: "infill", value: "PERCENT", help: "Sparse infill density 0-100 (sets sparse_infill_density)" },
    OwnFlagDef { name: "perimeters", value: "N", help: "Wall count (sets wall_loops)" },
    OwnFlagDef { name: "nozzle", value: "MM", help: "Nozzle diameter (sets nozzle_diameter)" },
    OwnFlagDef { name: "temp", value: "C", help: "Nozzle temperature (sets nozzle_temperature)" },
    OwnFlagDef { name: "bed-temp", value: "C", help: "Bed temperature (sets bed_temperature)" },
    OwnFlagDef { name: "plate", value: "N", help: "Default call: slice only plate N of a 3MF (1-based)" },
    OwnFlagDef { name: "input", value: "FILE", help: "Input file (layout modes; or the model file)" },
    OwnFlagDef { name: "no-normalize-legacy-gcode", value: "", help: "Do not alias unbound legacy placeholders in custom G-code" },
    OwnFlagDef { name: "calib-mode", value: "MODE", help: "Calibration test: temp_tower, retraction_tower, pressure_advance_line, pressure_advance_pattern, pressure_advance_tower" },
    OwnFlagDef { name: "calib-start", value: "N", help: "Calibration sweep start" },
    OwnFlagDef { name: "calib-end", value: "N", help: "Calibration sweep end" },
    OwnFlagDef { name: "calib-step", value: "N", help: "Calibration sweep step (> 0)" },
    OwnFlagDef { name: "calib-extruder-id", value: "N", help: "Calibration extruder (default 0)" },
    OwnFlagDef { name: "calib-no-numbers", value: "", help: "No numeric labels (pressure_advance_line)" },
    OwnFlagDef { name: "layout", value: "FILE", help: "Headless arrange from an older JSON form" },
    OwnFlagDef { name: "layout-plan", value: "", help: "Headless arrange, versioned JSON contract (stdin or --input)" },
    OwnFlagDef { name: "progress", value: "", help: "Progress events; on with --slice" },
    OwnFlagDef { name: "printer-preset", value: "NAME", help: "Printer preset by name (system, or one --user-presets gives), every parent applied" },
    OwnFlagDef { name: "process-preset", value: "NAME", help: "Process preset by name (system or user; default: the printer's)" },
    OwnFlagDef { name: "filament-preset", value: "NAME", help: "Filament preset by name (system or user); repeat for more filaments" },
    OwnFlagDef { name: "user-presets", value: "PATH", help: "User presets: a preset file, a desktop export archive or a folder of them; repeat for more. Picked by name with the *-preset flags" },
    OwnFlagDef { name: "list-presets", value: "", help: "This engine's system presets, and the --user-presets ones, as JSON" },
    OwnFlagDef { name: "list-settings", value: "", help: "This engine's settings as JSON" },
    OwnFlagDef { name: "list-flags", value: "", help: "This program's flags as JSON: what each does, what value it takes, which binaries take it" },
    OwnFlagDef { name: "printer", value: "NAME", help: "With --list-presets: only this printer's presets" },
    OwnFlagDef { name: "allow-substitution", value: "", help: "With --slice: slice a 3MF whose values this engine substitutes" },
    OwnFlagDef { name: "engine-info", value: "FILE", help: "What the file is and which engine binary fits it, as JSON" },
    OwnFlagDef { name: "single-instance", value: "", help: "Accepted and ignored (the official app's one-window switch; commented out of its CLI)" },
    OwnFlagDef { name: "simplify", value: "LEVEL", help: "Reduce every part's triangles like the desktop Simplify tool: extra-high, high, medium, low or extra-low detail" },
    OwnFlagDef { name: "simplify-ratio", value: "PERCENT", help: "Simplify: remove this share of each part's triangles (0-100, exclusive), the tool's decimate ratio" },
    OwnFlagDef { name: "simplify-triangles", value: "N", help: "Simplify: reduce each part to about N triangles" },
    OwnFlagDef { name: "simplify-objects", value: "IDS", help: "Simplify only these objects, by the ids --engine-info lists (what --skip-objects takes); default: every object" },
    OwnFlagDef { name: "simplify-keep-paint", value: "", help: "Simplify: carry painted colours, supports and seams onto the reduced mesh (slicer_cli, slicer_cli-orcaslicer)" },
    OwnFlagDef { name: "project-settings-as-saved", value: "", help: "Slice a project with the values saved in the file, as the official command line does; default: values the maker did not change come from this engine's presets, as the desktop app loads it" },
    OwnFlagDef { name: "replace-filament", value: "FROM:TO", help: "Print the parts and paint of filament FROM with filament TO on every plate, as Bambu Studio's replace-filament does (numbers from 1); several as 5:2,6:3 or by repeating the flag" },
    OwnFlagDef { name: "no-plate-pictures", value: "", help: "Draw no plate pictures: an exported project keeps only the pictures it came with that still show their plates, and the G-code has no thumbnail block (the official command lines always draw them)" },
];

/// Snapmaker Orca's engine has no `allow_mix_temp` setting, so the program for it has a switch of its own.
const ALLOW_MIX_TEMP: OwnFlagDef =
    OwnFlagDef { name: "allow-mix-temp", value: "", help: "Slice a plate whose filaments mix high and low temperature materials" };

pub(crate) fn own_flag_defs() -> impl Iterator<Item = &'static OwnFlagDef> {
    OWN_FLAGS.iter().chain(engine_choice::current().is_snapmaker().then_some(&ALLOW_MIX_TEMP))
}

pub(crate) fn find_own_flag(name: &str) -> Option<&'static OwnFlagDef> {
    own_flag_defs().find(|flag| flag.name == name)
}

/// Lines 151-172 `official_names()`: the key each name of the command line stands for.
fn official_names() -> &'static BTreeMap<String, String> {
    static NAMES: LazyLock<BTreeMap<String, String>> = LazyLock::new(|| {
        let mut names = BTreeMap::new();
        for (key, def) in &DynamicPrintAndCliConfig::def().options {
            for name in def.cli_args(key) {
                names.insert(name, key.clone());
            }
        }
        if engine_choice::current().is_snapmaker() {
            // The desktop's nozzle selector and its filament grouping dialog write these two; the engine keeps them off its
            // own command line.
            names.insert("nozzle-volume-type".into(), "nozzle_volume_type".into());
            names.insert("filament-volume-type".into(), "filament_volume_type".into());
        }
        names
    });
    &NAMES
}

/// The key and the definition of an official flag.
pub(crate) fn official(name: &str) -> Option<(&'static str, &'static ConfigOptionDef)> {
    let key = official_names().get(name)?;
    Some((key, &DynamicPrintAndCliConfig::def().options[key]))
}

fn is_yes_or_no(def: &ConfigOptionDef) -> bool {
    matches!(def.r#type, ConfigOptionType::CoBool | ConfigOptionType::CoBools)
}

/// `--engine NAME`, a flag the C++ programs do not have: `engine_choice::chosen` read it before this parse.
const ENGINE_FLAG: &str = "engine";
/// `--config-schema`, the other one: the schema of the run files (`run_config.rs`).
const CONFIG_SCHEMA_FLAG: &str = "config-schema";

/// Whether the word after the flag is its value, when none is given with `=`.
pub(crate) fn takes_value(name: &str) -> bool {
    match official(name) {
        Some((_, def)) => !is_yes_or_no(def),
        None => name == ENGINE_FLAG || find_own_flag(name).is_some_and(OwnFlagDef::takes_value),
    }
}

/// Whether one of slicer-cli's own flags or one of an engine's command line options has a value, for a scan that is made
/// before an engine is chosen. A print setting answers no.
pub(crate) fn takes_value_in_every_engine(name: &str) -> bool {
    if let Some(flag) = OWN_FLAGS.iter().find(|flag| flag.name == name) {
        return flag.takes_value();
    }
    let mut kinds = Vec::new();
    for engine in &engine_choice::ENGINES {
        let defs = engine.engine.cli_config_defs();
        let of_name = [&defs.actions, &defs.transforms, &defs.misc].into_iter().flat_map(|def| &def.options).find(|(key, def)| def.cli_args(key).iter().any(|n| n == name));
        kinds.extend(of_name.map(|(_, def)| !is_yes_or_no(def)));
    }
    !kinds.is_empty() && kinds.iter().all(|takes| *takes)
}

/// The name of an option word without its dashes, and the value after `=`. `None` for a word that is no option.
pub(crate) fn split_option(word: &str) -> Option<(&str, Option<&str>)> {
    let option = word.strip_prefix("--").or_else(|| word.strip_prefix('-').filter(|rest| !rest.is_empty()))?;
    Some(option.split_once('=').map_or((option, None), |(name, value)| (name, Some(value))))
}

/// Lines 181-192: `std::stol` over the whole text, within `int`.
fn parse_int_text(text: &str) -> Option<i32> {
    text.trim_start_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']).parse().ok()
}

/// Lines 194-205: `std::stod` over the whole text.
fn parse_double_text(text: &str) -> Option<f64> {
    let read = libslic3r::config::strtod_c(text.as_bytes());
    (read.consumed > 0 && read.consumed == text.len() && !read.erange).then_some(read.value)
}

/// The items `std::getline(list, item, ',')` reads: nothing after a last comma.
fn comma_items(text: &str) -> impl Iterator<Item = &str> {
    text.strip_suffix(',').unwrap_or(text).split(',')
}

/// Lines 217-240: why a value did not take, in words a user can act on.
pub(crate) fn bad_value_sentence(flag: &str, def: &ConfigOptionDef, value: &str) -> String {
    use ConfigOptionType::*;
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
    format!("--{flag}: '{value}' is not a value {} takes for this flag{takes}", engine_choice::current().app)
}

/// Lines 245-289 `store_official`: false for a value the option does not read.
fn store_official(cfg: &mut DynamicPrintAndCliConfig, key: &str, value: &str, order: &mut Vec<String>) -> libslic3r::config::CfgResult<bool> {
    use libslic3r::config::{ConfigOptionBool, ConfigOptionBools, ConfigOptionString, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    let existing = cfg.has(key);
    if !existing {
        order.push(key.to_owned());
    }
    let Some(option) = cfg.option_mut(key, true)? else { return Ok(false) };
    let kind = option.r#type();
    let mut append = false;
    if option.is_vector() {
        if let Some(rows) = option.as_vector_base_mut().filter(|_| !existing) {
            rows.clear();
        }
        if kind == ConfigOptionType::CoBools && value.is_empty() {
            if let Some(bools) = option.as_any_mut().downcast_mut::<ConfigOptionBools>() {
                bools.values.push(1);
                return Ok(true);
            }
            return option.deserialize("1", true);
        }
        // A list of names needs the key's map, which set_deserialize_nothrow carries.
        if kind != ConfigOptionType::CoEnums {
            return option.deserialize(value, true);
        }
        append = existing;
    } else if kind == ConfigOptionType::CoBool {
        if value.is_empty() {
            option.as_any_mut().downcast_mut::<ConfigOptionBool>().expect("a yes-or-no option").value = true;
            return Ok(true);
        }
        return option.deserialize(value, false);
    } else if kind == ConfigOptionType::CoString {
        option.as_any_mut().downcast_mut::<ConfigOptionString>().expect("a text option").value = value.to_owned();
        return Ok(true);
    }
    let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Disable);
    cfg.set_deserialize_nothrow(key, value, &mut context, append)
}

pub(crate) fn refuse(message: String) -> ParseRefusal {
    ParseRefusal { code: CLI_INVALID_PARAMS, message, with_usage: false }
}

/// Lines 300-306: the number refusals slicer-cli's own flags, `--slice` and `--arrange` give.
fn refuse_number(flag: &str, value: &str, whole: bool) -> ParseRefusal {
    let what = if whole { "an integer" } else { "a number" };
    ParseRefusal { with_usage: true, ..refuse(format!("{flag} expects {what}, got '{value}'")) }
}

/// Lines 310-327 `file_options()`: the official flags whose value names files the run reads, and whether it is a list.
pub fn file_options() -> impl Iterator<Item = (&'static str, bool)> {
    const OPTIONS: &[(&str, bool)] = &[
        ("load_settings", true),
        ("load_filaments", true),
        ("uptodate_settings", true),
        ("uptodate_filaments", true),
        ("downward_settings", true),
        ("load_assemble_list", false),
        ("load_custom_gcodes", false),
        ("import_positions", false),
    ];
    OPTIONS.iter().copied().filter(|(key, _)| *key != "import_positions" || engine_choice::current().is_bambu())
}

/// The files a command line names (cli_command_line.hpp 68-71).
#[derive(Debug, Default, PartialEq, Eq)]
pub struct CommandLineFiles {
    /// Model files: positional words, `--input`.
    pub models: Vec<String>,
    /// The values of the flags that read a file.
    pub named: Vec<String>,
}

/// Lines 354-421 `command_line_files`: the files a command line that was refused before it was read in full names. A value
/// counts only when the flag in front of it reads a file. `user_preset_files` gives a folder's preset files.
pub fn command_line_files(words: &[String], user_preset_files: &dyn Fn(&str) -> Vec<String>) -> CommandLineFiles {
    let mut out = CommandLineFiles::default();
    let mut parse_options = true;
    let mut words = words.iter();
    while let Some(word) = words.next() {
        let Some((name, inline)) = split_option(word).filter(|_| parse_options) else {
            out.models.push(word.clone());
            continue;
        };
        if word == "--" {
            parse_options = false;
            continue;
        }
        if !takes_value(name) {
            continue;
        }
        let Some(value) = inline.or_else(|| words.next().map(String::as_str)).filter(|value| !value.is_empty()) else { continue };
        if let Some((key, _)) = official(name) {
            match file_options().find(|(option, _)| *option == key) {
                // A list of files is split the way the option itself reads it, so each file is named.
                Some((_, true)) => {
                    let mut files = Vec::new();
                    libslic3r::config::unescape_strings_cstyle(value, &mut files);
                    out.named.extend(files.into_iter().filter(|file| !file.is_empty()));
                }
                Some((_, false)) => out.named.push(value.to_owned()),
                None => {}
            }
            continue;
        }
        match name {
            "input" => out.models.push(value.to_owned()),
            "user-presets" => out.named.extend(user_preset_files(value)),
            "machine" | "filament" | "process" | "config" | "layout" | "engine-info" => out.named.push(value.to_owned()),
            _ => {}
        }
    }
    out
}

/// Lines 423-456: whether `--gcode-timing` is an option of the command line, and not another one's value or a word after
/// `--`.
pub(crate) fn gcode_timing_requested(args: &[String]) -> bool {
    // The table of the options is not read for a command line without the word.
    if !args.iter().any(|word| split_option(word).is_some_and(|(name, _)| name == "gcode-timing")) {
        return false;
    }
    let mut words = args.iter();
    while let Some(word) = words.next() {
        if word == "--" {
            return false;
        }
        let Some((name, inline)) = split_option(word) else { continue };
        if name == "gcode-timing" {
            return true;
        }
        if inline.is_none() && takes_value(name) {
            words.next();
        }
    }
    false
}

/// Lines 458-497: the two values a refusal needs, `--slice` (to write result.json) and `--outputdir` (where), read before
/// any refusal.
fn read_refusal_output_options(args: &[String], o: &mut CliOptions) {
    let mut words = args.iter();
    while let Some(word) = words.next() {
        if word == "--" {
            break;
        }
        let Some((name, inline)) = split_option(word) else { continue };
        let next = if inline.is_none() && takes_value(name) { words.next().map(String::as_str) } else { None };
        let value = inline.or(next).unwrap_or_default();
        match official(name).map(|(key, _)| key) {
            Some("slice") => {
                o.slice_given = true;
                if let Some(plate) = parse_int_text(value) {
                    o.slice_mode = true;
                    o.slice_plate = plate;
                }
            }
            Some("outputdir") => o.outputdir = value.to_owned(),
            _ => {}
        }
    }
}

/// Lines 499-671 `apply_legacy_flag`: one of slicer-cli's own flags. `inline` is the value after `=`.
pub(crate) fn apply_own_flag(
    o: &mut CliOptions, m: &mut ModeArgs, positional: &mut Vec<String>, name: &str, value: &str, inline: Option<&str>,
) -> Result<(), ParseRefusal> {
    let text = value.to_owned();
    match name {
        "v" | "verbose" => o.verbose = true,
        "o" | "output" => o.output_file = text,
        "machine" => o.machine_config = text,
        "filament" => o.filament_config = text,
        "process" => o.process_config = text,
        "config" => o.bundle_config = text,
        "layer-height" => drop(o.overrides.insert("layer_height".into(), text)),
        "infill" => drop(o.overrides.insert("fill_density".into(), text)),
        "perimeters" => drop(o.overrides.insert("perimeters".into(), text)),
        "nozzle" => drop(o.overrides.insert("nozzle_diameter".into(), text)),
        "temp" => drop(o.overrides.insert("nozzle_temperature".into(), text)),
        "bed-temp" => drop(o.overrides.insert("bed_temperature".into(), text)),
        "plate" => {
            o.plate_id = parse_int_text(value).filter(|plate| *plate >= 0).ok_or_else(|| {
                refuse(format!("--plate: '{value}' is not a plate number; give 0 for every plate, or a plate number"))
            })?;
        }
        "input" => positional.insert(0, text),
        "no-normalize-legacy-gcode" => o.normalize_legacy_gcode = false,
        "allow-mix-temp" => {
            o.allow_mix_temp = match inline {
                None | Some("1") => true,
                Some("0") => false,
                Some(other) => return Err(refuse(format!("--allow-mix-temp takes =0 or =1, not '{other}'"))),
            };
        }
        "calib-mode" => m.calib.mode = text,
        "calib-start" | "calib-end" | "calib-step" => {
            let number = parse_double_text(value).ok_or_else(|| refuse_number(&dash(name), value, false))?;
            let (field, has) = match name {
                "calib-start" => (&mut m.calib.start, &mut m.calib.has_start),
                "calib-end" => (&mut m.calib.end, &mut m.calib.has_end),
                _ => (&mut m.calib.step, &mut m.calib.has_step),
            };
            *field = number;
            *has = true;
        }
        "calib-extruder-id" => m.calib.extruder_id = parse_int_text(value).ok_or_else(|| refuse_number("--calib-extruder-id", value, true))?,
        "calib-no-numbers" => m.calib.print_numbers = false,
        "layout" => m.layout_json_file = text,
        "layout-plan" => m.layout_plan_mode = true,
        "progress" => o.progress = true,
        "printer-preset" => o.printer_preset = text,
        "process-preset" => o.process_preset = text,
        "filament-preset" => o.filament_presets.push(text),
        "user-presets" => o.user_presets.push(text),
        "list-presets" => m.list_presets = true,
        "list-settings" => m.list_settings = true,
        "list-flags" => m.list_flags = true,
        "printer" => m.list_printer = text,
        "allow-substitution" => o.allow_substitution = true,
        "engine-info" => m.engine_info_file = text,
        "single-instance" => {}
        "simplify" => {
            if !["extra-high", "high", "medium", "low", "extra-low"].contains(&value) {
                return Err(refuse(format!("--simplify expects one of extra-high, high, medium, low, extra-low, got '{value}'")));
            }
            o.simplify.level = text;
        }
        "simplify-ratio" => {
            let ratio = parse_double_text(value).ok_or_else(|| refuse_number("--simplify-ratio", value, false))?;
            // 0 keeps every triangle and 100 keeps none: neither is a reduction, and nan and inf are no percents.
            if !ratio.is_finite() || ratio <= 0. || ratio >= 100. {
                return Err(refuse(format!("--simplify-ratio expects a percent above 0 and below 100, got '{value}'")));
            }
            o.simplify.ratio = ratio;
        }
        "simplify-triangles" => {
            let count = parse_int_text(value).ok_or_else(|| refuse_number("--simplify-triangles", value, true))?;
            if count < 1 {
                return Err(refuse(format!("--simplify-triangles expects a count of at least 1, got '{value}'")));
            }
            o.simplify.triangles = count.into();
        }
        "simplify-objects" => {
            let ids: Option<Vec<i32>> = comma_items(value).map(parse_int_text).collect();
            o.simplify.objects = ids.ok_or_else(|| refuse(format!("--simplify-objects expects object ids separated by commas, like 3,5,10, got '{value}'")))?;
            o.simplify.objects_given = true;
        }
        "simplify-keep-paint" => o.simplify.keep_paint = true,
        "project-settings-as-saved" => o.project_settings_as_saved = true,
        "no-plate-pictures" => o.no_plate_pictures = true,
        "replace-filament" => {
            let pair = |item: &str| {
                let (from, to) = item.split_once(':')?;
                let (from, to) = (parse_int_text(from)?, parse_int_text(to)?);
                (from >= 1 && to >= 1 && from != to).then_some((from, to))
            };
            let pairs: Option<Vec<(i32, i32)>> = comma_items(value).map(pair).collect();
            o.replace_filaments.extend(pairs.ok_or_else(|| {
                refuse(format!(
                    "--replace-filament expects two different filament numbers from 1 as FROM:TO, like 5:2 (several: 5:2,6:3), got '{value}'"
                ))
            })?);
        }
        other => unreachable!("{other} is in the table of slicer-cli's own flags and nothing reads it"),
    }
    Ok(())
}

/// Lines 700-752: an official flag with its value, from the command line or from a run file.
pub(crate) fn take_official(o: &mut CliOptions, order: &mut Vec<String>, name: &str, value: &str) -> Result<(), ParseRefusal> {
    let (key, def) = official(name).expect("the caller asked for the name");
    let why = official_flag_refusal(key);
    if !why.is_empty() {
        return Err(refuse(why));
    }
    if matches!(key, "slice" | "arrange") && parse_int_text(value).is_none() {
        return Err(refuse_number(&format!("--{name}"), value, true));
    }
    // An enum value the engine's map knows and does not list as a choice is no value for the setting itself; the
    // filament map mode "Auto For Quality" is one that the engine's list leaves out.
    let listed = |o: &CliOptions| {
        def.r#type != ConfigOptionType::CoEnum || def.enum_values.is_empty() || {
            let stored = o.cli.option(key).and_then(|option| option.serialize().ok()).unwrap_or_default();
            key == "filament_map_mode" && stored == "Auto For Quality" || def.has_enum_value(&stored)
        }
    };
    if !store_official(&mut o.cli, key, value, order).unwrap_or(false) || !listed(o) {
        return Err(refuse(bad_value_sentence(name, def, value)));
    }
    Ok(())
}

/// Lines 673-781: the walk over the words.
fn parse_option_tokens(
    args: &[String], o: &mut CliOptions, m: &mut ModeArgs, order: &mut Vec<String>, positional: &mut Vec<String>,
) -> Result<(), ParseRefusal> {
    let mut parse_options = true;
    let mut words = args.iter();
    while let Some(word) = words.next() {
        let Some((name, inline)) = split_option(word).filter(|_| parse_options) else {
            positional.push(word.clone());
            continue;
        };
        // The process serial number macOS gives an app (Config.cpp 1676-1681).
        if cfg!(target_vendor = "apple") && word.starts_with("-psn_") {
            continue;
        }
        if word == "--" {
            parse_options = false;
            continue;
        }
        let value = if inline.is_none() && takes_value(name) {
            words.next().ok_or_else(|| refuse(format!("--{name} needs a value")))?
        } else {
            inline.unwrap_or_default()
        };
        if official(name).is_some() {
            // 1. An official flag of this engine.
            take_official(o, order, name, value)?;
        } else if name == ENGINE_FLAG {
            continue;
        } else if name == CONFIG_SCHEMA_FLAG {
            m.config_schema = true;
            continue;
        } else if find_own_flag(name).is_some() {
            // 2. slicer-cli's own flag. A run file is no settings bundle: its flags are in `o` already.
            if name == "config" && o.run_file.as_deref() == Some(value) {
                continue;
            }
            apply_own_flag(o, m, positional, name, value, inline)?;
        } else {
            // 3. Known names that are no flags of this engine's program: say which.
            let why = foreign_flag_refusal(name);
            return Err(refuse(if why.is_empty() {
                format!("{word} is not a flag of this binary and not a setting of its {} engine; run --help for the flags", engine_choice::current().app)
            } else {
                why
            }));
        }
        o.flags.push(name.to_owned());
    }
    Ok(())
}

/// Lines 783-889 `finish_parsed_options`.
fn finish_parsed_options(o: &mut CliOptions, m: &mut ModeArgs, order: &[String], positional: Vec<String>) -> Result<(), ParseRefusal> {
    // CLI::setup: actions and transforms in the order of the command line.
    for key in order {
        o.given.insert(key.clone());
        if cli_config_defs().actions.has(key) {
            o.actions.push(key.clone());
        } else if cli_config_defs().transforms.has(key) {
            o.transforms.push(key.clone());
        }
    }
    let thrown = |e: libslic3r::config::ConfigurationError| refuse(e.to_string());
    // CLI::setup validates the given values as a full print config ...
    let validity = o.cli.validate(true).map_err(thrown)?;
    if !validity.is_empty() {
        let findings: Vec<String> = validity.iter().map(|(key, why)| format!("{key}: {why}")).collect();
        let keys: Vec<&str> = validity.keys().map(String::as_str).collect();
        return Err(refuse(o.with_places(format!("Params in command line error: {}", findings.join("; ")), &keys)));
    }
    // ... then every option of the command line is there, at its default.
    o.cli.create_cli_defaults().map_err(thrown)?;

    // m_extra_config: every print setting given.
    o.extra_config.apply(&*o.cli, true).map_err(thrown)?;
    // Snapmaker Orca's normalize_fdm reads nozzle_diameter whenever wipe_tower_filament is set (its PrintConfig.cpp
    // 7892-7897), so the one without the other is held out of the call.
    let held = (engine_choice::current().is_snapmaker() && o.extra_config.has("wipe_tower_filament") && !o.extra_config.has("nozzle_diameter"))
        .then(|| o.extra_config.option("wipe_tower_filament").map(ConfigOption::clone))
        .flatten();
    if held.is_some() {
        o.extra_config.erase("wipe_tower_filament");
    }
    o.extra_config.normalize_fdm().map_err(thrown)?;
    if let Some(held) = held {
        o.extra_config.set_key_value("wipe_tower_filament", held);
    }
    let why = extra_config_refusal(&o.extra_config);
    if !why.is_empty() {
        let keys = ConfigBase::keys(&o.extra_config);
        let refused: Vec<&str> = keys.iter().map(String::as_str).filter(|key| !crate::cli_flag_support::setting_flag_refusal(key).is_empty()).take(1).collect();
        return Err(refuse(o.with_places(why, &refused)));
    }

    // The official flags slicer-cli keeps in its own fields.
    o.input_file = positional.first().cloned().unwrap_or_default();
    o.input_files = positional;
    o.slice_mode = o.given_flag("slice");
    if o.slice_mode {
        o.slice_plate = o.cli.opt_int("slice");
        if o.slice_plate < 0 {
            let sentence = o.with_places("--slice expects 0 (every plate) or a plate number".into(), &["slice"]);
            return Err(ParseRefusal { with_usage: true, ..refuse(sentence) });
        }
    }
    // Only what was given: some definitions carry a default value that means nothing until the flag is used.
    let text = |key: &str| if o.given_flag(key) { o.cli.opt_string(key).clone() } else { String::new() };
    (o.outputdir, o.export_3mf) = (text("outputdir"), text("export_3mf"));
    o.allow_newer_file = o.flag("allow_newer_file", false);
    // Snapmaker's command line also takes the flag from the environment: any value but none or "0".
    if engine_choice::current().is_snapmaker() && std::env::var_os("SNAPMAKER_ORCA_ALLOW_NEWER_FILE").is_some_and(|value| !value.is_empty() && value != "0") {
        eprintln!("Forcing CLI newer-file compatibility from SNAPMAKER_ORCA_ALLOW_NEWER_FILE");
        o.allow_newer_file = true;
    }
    if o.given_flag("arrange") {
        o.arrange = o.cli.opt_int("arrange");
    }
    m.help |= o.given_flag("help");
    if o.given_flag("debug") && o.cli.opt_int("debug") >= 4 {
        o.verbose = true;
    }
    // metadata_name and metadata_value pair up.
    if o.cli.strings("metadata_name").len() != o.cli.strings("metadata_value").len() {
        return Err(refuse(o.with_places("--metadata-name and --metadata-value must come in pairs".into(), &["metadata_name", "metadata_value"])));
    }
    Ok(())
}

/// Lines 891-906 `parse_command_line`: `args` are the words after the program's name `argv0`. A refusal leaves
/// `slice_mode`, `slice_given` and `outputdir` filled, for result.json.
pub fn parse_command_line(argv0: &str, args: &[String], o: &mut CliOptions, m: &mut ModeArgs) -> Result<(), ParseRefusal> {
    o.argv0 = argv0.to_owned();
    let (mut order, mut positional) = (Vec::new(), Vec::new());
    read_refusal_output_options(args, o);
    // Not in C++: the flags of a run file (`--config run.json`) that the command line does not give itself.
    let inputs = crate::run_config::take_run_file(args, o, m, &mut order)?;
    parse_option_tokens(args, o, m, &mut order, &mut positional)?;
    if positional.is_empty() {
        positional = inputs;
    }
    finish_parsed_options(o, m, &order, positional)
}

/// One flag line of `--help`: the flag in a 34-wide column, or on a line of its own when it is wider (lines 910-921).
fn help_row(out: &mut String, lhs: &str, text: &str) {
    let text = text.replace('\n', " ");
    let text = text.trim_end_matches(' ');
    if lhs.len() < 34 {
        out.push_str(&format!("  {lhs}{}{text}\n", " ".repeat(34 - lhs.len())));
    } else {
        out.push_str(&format!("  {lhs}\n{}{text}\n", " ".repeat(36)));
    }
}

/// Lines 924-1053 `print_help`: the C++ program's text of this engine, a flag nothing carries out yet marked as one that is
/// refused, and after it what only this program has.
pub fn help(prog: &str) -> String {
    let engine = engine_choice::current();
    let other = if engine.is_orca() { "BambuStudio" } else { "OrcaSlicer" };
    let refused = |name: &str| if not_carried_out(name).is_some() { "  [not supported: refuses with the reason]" } else { "" };
    let mut out = format!(
        "Usage: {prog} [OPTIONS] [model files: .3mf .stl .obj .amf .step .stp{} ...]\n\
         \nEngine of this binary: {}. The other slicer-cli binary runs {other}.\n\
         \nThe default call:\n  {prog} model.3mf --plate 1 -o plate1.gcode\n\
         The official call:\n  {prog} model.3mf --slice 1 --outputdir out\n\
         \nFlags that share a name with Bambu Studio's or OrcaSlicer's own command line behave the same way.\n\
         \"Works in\" names the binaries that take the flag: slicer_cli runs the Bambu Studio engine,\n\
         slicer_cli-orcaslicer the OrcaSlicer engine.\n",
        if engine.is_bambu() { " .glb .gltf .fbx" } else { " .svg" },
        engine.app,
    );
    if engine.is_snapmaker() {
        out += "This binary, slicer_cli-snapmaker, runs the Snapmaker Orca engine.\n";
    }

    out += "\n=== Files, presets and modes ===\n";
    help_row(
        &mut out,
        "--gcode-timing ORIGINAL OPTIMIZED",
        "Import existing G-code files and report native normal-mode estimates as JSON; never slice or rewrite.",
    );
    if !engine.is_bambu() {
        help_row(&mut out, "--printer-vendor-bbl true|false", "Required with --gcode-timing: the original printer preset's BBL-vendor context.");
    }
    for flag in own_flag_defs().filter(|flag| !is_official_flag_name(flag.name)) {
        let value = if flag.takes_value() { format!(" {}", flag.value) } else { String::new() };
        let text = format!("{}  [works in: {}]{}", flag.help, all_binaries_label(), refused(flag.name));
        help_row(&mut out, &format!("{}{value}", dash(flag.name)), &text);
    }

    out += "\n=== Slicing, transforms and exports ===\n";
    let defs = cli_config_defs();
    for def in [&defs.misc, &defs.transforms, &defs.actions] {
        for (key, def) in &def.options {
            let names = def.cli_args(key);
            let Some(first) = names.first() else { continue };
            let mut lhs = names.iter().map(|name| dash(name)).collect::<Vec<_>>().join("|");
            if !def.cli_params.is_empty() {
                lhs = format!("{lhs} {}", def.cli_params);
            }
            let mark = if !official_flag_refusal(key).is_empty() {
                "  [not supported: refuses with the reason]"
            } else if !refused(first).is_empty() {
                refused(first)
            } else if key == "datadir" {
                "  [accepted; no effect: slicer-cli keeps no settings between runs]"
            } else {
                ""
            };
            help_row(&mut out, &lhs, &format!("{}  [works in: {}]{mark}", def.tooltip, works_in(key)));
        }
    }
    for name in other_engine_only_flags() {
        help_row(&mut out, &format!("--{name}"), "[works in: slicer_cli only (Bambu Studio engine)]");
    }
    let shared: Vec<String> = own_flag_defs().filter(|flag| is_official_flag_name(flag.name)).map(|flag| format!("--{}", flag.name)).collect();
    if !shared.is_empty() {
        out += &format!("  Also: {} (a setting flag, see below).\n", shared.join(", "));
    }

    out += "\n=== Every print setting ===\n\
            \x20 Any setting of this binary's engine is a flag: --<setting-key with dashes> VALUE,\n\
            \x20 for example --curr-bed-type \"Textured PEI Plate\" or --sparse-infill-density 15%.\n\
            \x20 These win over the file's and the presets' values, for every plate.\n";
    if let Some(bed) = DynamicPrintAndCliConfig::def().get("curr_bed_type") {
        out += &format!("  --curr-bed-type values: {}\n", bed.enum_values.join(", "));
    }
    if engine.is_snapmaker() {
        out += "  --nozzle-volume-type standard|high_flow[,...]: the flow type of each extruder's nozzle, as the\n\
                \x20 desktop's nozzle selector sets it. --filament-volume-type standard|high_flow[,...]: with standard\n\
                \x20 and high-flow nozzles mixed, the nozzle type each filament prints with (the desktop's filament\n\
                \x20 grouping dialog). A filament that cannot print with a high-flow nozzle is refused.\n";
    } else {
        out += "  --filament-map 1[,2...]: printers with a left and a right extruder (H2D, H2C, X2D): the one\n\
                \x20 each filament prints with, one value per filament (1 = left, 2 = right); sets\n\
                \x20 filament_map_mode to Manual. result.json reports each plate's filament_maps either way.\n\
                \x20 --filament-map-mode, --nozzle-volume-type";
        out += if engine.is_bambu() {
            ", --filament-volume-map, --filament-nozzle-map and the\n\
             \x20 nozzle rack (--extruder-nozzle-count, --extruder-nozzle-volume-type, --extruder-nozzle-diameter,\n\
             \x20 --ams-nozzle-idx) are taken as the official command line takes them"
        } else {
            " are taken as the official command line takes them"
        };
        out += "; docs/cli-reference.md,\n  \"Nozzles and filament grouping\".\n";
    }
    out += "\nPrint settings priorities:\n\
            \t1) setting values from the command line (highest priority)\n\
            \t2) setting values loaded with --load-settings and --load-filaments\n\
            \t3) setting values loaded from 3mf (lowest priority)\n";

    out += "\n=== This program ===\n";
    help_row(
        &mut out,
        "--engine bambu|orca|snapmaker",
        "The engine to slice as, and whose flags these are (default: bambu). orca and snapmaker are refused until the port slices as they do.",
    );
    help_row(
        &mut out,
        "--config RUN_FILE",
        "A JSON file that sets a whole run: the engine, the input files, any of these flags and any print setting. It names its schema in \"$schema\"; a flag given on the command line wins over it.",
    );
    help_row(&mut out, "--config-schema", "The JSON Schema of the run files of this engine, on stdout.");
    let settings = &libslic3r::print_config::config_def::print_config_def().options;
    let waiting: Vec<String> = settings.keys().map(|key| key.replace('_', "-")).filter(|name| not_carried_out(name).is_some()).map(|name| dash(&name)).collect();
    if !waiting.is_empty() {
        out += &format!("  Print settings it refuses with the reason so far: {}.\n", waiting.join(", "));
    }
    out
}

/// One of slicer-cli's own flags, for `--list-flags` (cli_command_line.hpp 84-94).
pub struct OwnFlag {
    /// The name without dashes.
    pub name: &'static str,
    /// Whether it takes a value.
    pub takes_value: bool,
    /// What `--help` calls the value.
    pub value_name: &'static str,
    /// The line of `--help`.
    pub help: &'static str,
    /// The C++ programs that take it.
    pub works_in: &'static str,
    /// The sentence it is refused with, empty when it works.
    pub refusal: String,
}

/// Lines 1056-1069 `own_flags`.
pub fn own_flags() -> Vec<OwnFlag> {
    let of = |flag: &OwnFlagDef| {
        let keep_paint = flag.name == "simplify-keep-paint";
        let refusal = if keep_paint { simplify_keep_paint_refusal() } else { "" };
        OwnFlag {
            name: flag.name,
            takes_value: flag.takes_value(),
            value_name: flag.value,
            help: flag.help,
            works_in: if keep_paint { "slicer_cli and slicer_cli-orcaslicer" } else { all_binaries_label() },
            refusal: if refusal.is_empty() { not_carried_out(flag.name).unwrap_or_default() } else { refusal.to_owned() },
        }
    };
    own_flag_defs().map(of).collect()
}

/// Lines 1071-1073: whether the name is a flag of the engine's own definitions, which are asked first.
pub fn is_official_flag_name(name: &str) -> bool {
    official_names().contains_key(name)
}

/// What the slice of model files and projects takes so far of [`CliOptions`].
#[derive(Debug, PartialEq)]
pub struct SliceRequest {
    /// The first model file.
    pub input: PathBuf,
    /// The further model files.
    pub more_inputs: Vec<PathBuf>,
    /// `--slice N`
    pub slice_plate: Option<i32>,
    /// `--outputdir DIR`, where the slice mode writes `plate_<N>.gcode` and `result.json`: the current directory when it is
    /// not given.
    pub outputdir: Option<PathBuf>,
    /// `--config`
    pub config: Option<PathBuf>,
    /// `-o`
    pub output: PathBuf,
    /// `-v`
    pub verbose: bool,
    /// Off with `--no-normalize-legacy-gcode`.
    pub normalize_legacy_gcode: bool,
    /// The settings given.
    pub geometry: GeometryOptions,
    /// `--no-check` when it is given.
    pub no_check: Option<bool>,
    /// `--allow-rotations`: the arrangement may turn the objects.
    pub allow_rotations: bool,
    /// `--project-settings-as-saved`
    pub project_settings_as_saved: bool,
    /// Where the settings of the run come from.
    pub part_b: PartBOptions,
    /// The flags of the steps before the slice.
    pub part_c: PartCOptions,
    /// The files the run writes beside its G-code and result.json.
    pub part_d: PartDOptions,
}

/// The settings given as flags: the official ones as text with every digit, and slicer-cli's own short ones, which are
/// applied last.
#[derive(Default, Debug, Eq, PartialEq)]
pub struct GeometryOptions {
    /// `CliOptions::extra_config`
    pub extra_config: BTreeMap<String, String>,
    /// `CliOptions::overrides`
    pub overrides: BTreeMap<String, String>,
}

impl SliceRequest {
    /// The request of a command line that names a model file.
    pub fn of(o: &CliOptions, m: &ModeArgs) -> Self {
        let path = |text: &String| (!text.is_empty()).then(|| PathBuf::from(text));
        let keys = ConfigBase::keys(&o.extra_config);
        let settings = keys.into_iter().filter_map(|key| {
            let text = full_text(o.extra_config.option(&key)?);
            Some((key, text))
        });
        Self {
            input: o.input_file.clone().into(),
            more_inputs: o.input_files.iter().skip(1).map(PathBuf::from).collect(),
            slice_plate: o.slice_mode.then_some(o.slice_plate),
            outputdir: path(&o.outputdir),
            config: path(&o.bundle_config),
            output: o.output_file.clone().into(),
            verbose: o.verbose,
            normalize_legacy_gcode: o.normalize_legacy_gcode,
            geometry: GeometryOptions { extra_config: settings.collect(), overrides: o.overrides.clone() },
            no_check: o.given_flag("no_check").then(|| o.cli.opt_bool("no_check")),
            allow_rotations: o.flag("allow_rotations", false),
            project_settings_as_saved: o.project_settings_as_saved,
            part_b: PartBOptions::of(o),
            part_c: PartCOptions::of(o, m),
            part_d: PartDOptions::of(o),
        }
    }
}

/// The text of a value with every digit of a number: `ConfigOption::serialize` rounds to six.
fn full_text(option: &dyn ConfigOption) -> String {
    use libslic3r::config::{ConfigOptionFloat, ConfigOptionFloatOrPercent, ConfigOptionPercent, FloatOrPercent};
    let any = option.as_any();
    if let Some(percent) = any.downcast_ref::<ConfigOptionPercent>() {
        return format!("{}%", percent.value);
    } else if let Some(number) = any.downcast_ref::<ConfigOptionFloat>() {
        return number.value.to_string();
    } else if let Some(either) = any.downcast_ref::<ConfigOptionFloatOrPercent>() {
        return format!("{}{}", either.value, if either.percent { "%" } else { "" });
    }
    let number = |value: f64, unit: &str| if value.is_nan() { "nil".to_owned() } else { format!("{value}{unit}") };
    let rows = option.vector_values_any();
    if let Some(rows) = rows.and_then(|rows| rows.downcast_ref::<Vec<f64>>()) {
        let unit = if option.r#type() == ConfigOptionType::CoPercents { "%" } else { "" };
        return rows.iter().map(|value| number(*value, unit)).collect::<Vec<_>>().join(",");
    } else if let Some(rows) = rows.and_then(|rows| rows.downcast_ref::<Vec<FloatOrPercent>>()) {
        return rows.iter().map(|row| number(row.value, if row.percent { "%" } else { "" })).collect::<Vec<_>>().join(",");
    }
    option.serialize().unwrap_or_default()
}

// part C

/// Gate CLI_MODEL_STEP_FLAGS (faithful): the flags of what a run does with its models and plates before it slices. `=0` refuses
/// them by name as before (`cli_flag_support::GATES`).
pub(crate) fn model_step_flags_enabled() -> bool {
    libslic3r::faithful_gate("CLI_SEVERAL_MODEL_FILES") && libslic3r::faithful_gate("CLI_MODEL_STEP_FLAGS")
}

/// What the flags that act on the models and the plates before the slice say (`CLITransformConfigDef`, `CLIMiscConfigDef` and
/// slicer-cli's own), read out of [`CliOptions`] and [`ModeArgs`].
#[derive(Default, Debug, Clone, PartialEq)]
pub struct PartCOptions {
    /// `CliOptions::transforms`: the transforms given, in the order of the command line, each where it was given first.
    pub transforms: Vec<String>,
    /// The options given of these steps, by key.
    pub given: std::collections::BTreeSet<String>,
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
    pub simplify: Simplify,
    pub ground_largest_face: bool,
    /// The text of `--ground-face-normal`, read when the step runs.
    pub ground_face_normal: String,
    pub ground_face_point: String,
    /// `ModeArgs::calib`
    pub calib: CalibOptions,
    /// `--load-custom-gcodes`
    pub load_custom_gcodes: String,
    /// `--load-assemble-list`: the file whose list the run builds its plates from (`assemble_list_file`).
    pub load_assemble_list: String,
    /// `--import-positions`
    pub import_positions: String,
    /// `--allow-rotations` was given.
    pub allow_rotations_given: bool,
}

/// The options that make a run go through the steps before the slice.
const STEP_OPTIONS: &[&str] = &[
    "align_to_y_axis", "allow_multicolor_oneplate", "arrange", "assemble", "avoid_extrusion_cali_region", "clone_objects", "convert_unit",
    "enable_timelapse", "ensure_on_bed", "ground_face_normal", "ground_face_point", "ground_largest_face", "import_positions",
    "load_assemble_list", "load_custom_gcodes", "orient", "repetitions", "rotate", "rotate_x", "rotate_y", "scale", "skip_objects",
];

impl PartCOptions {
    pub fn of(o: &CliOptions, m: &ModeArgs) -> Self {
        let given = |key: &str| o.given_flag(key);
        let whole = |key: &str| if given(key) { o.cli.opt_int(key) } else { 0 };
        let number = |key: &str| if given(key) { *o.cli.opt_float(key) } else { 0. };
        let text = |key: &str| if given(key) { o.cli.opt_string(key).clone() } else { String::new() };
        let ids = |key: &str| match o.cli.option(key).filter(|_| given(key)).and_then(|option| option.as_any().downcast_ref::<ConfigOptionInts>()) {
            Some(option) => option.values.clone(),
            None => Vec::new(),
        };
        Self {
            transforms: o.transforms.clone(),
            given: STEP_OPTIONS.iter().filter(|key| given(key)).map(|key| (*key).to_owned()).collect(),
            arrange: o.arrange,
            repetitions: whole("repetitions"),
            orient: whole("orient"),
            ensure_on_bed: o.flag("ensure_on_bed", false),
            rotate: number("rotate"),
            rotate_x: number("rotate_x"),
            rotate_y: number("rotate_y"),
            scale: number("scale"),
            enable_timelapse: o.flag("enable_timelapse", false),
            allow_multicolor_oneplate: o.flag("allow_multicolor_oneplate", true),
            avoid_extrusion_cali_region: o.flag("avoid_extrusion_cali_region", false),
            align_to_y_axis: o.flag("align_to_y_axis", false),
            skip_objects: ids("skip_objects"),
            clone_objects: ids("clone_objects"),
            plate_id: o.plate_id,
            simplify: o.simplify.clone(),
            ground_largest_face: o.flag("ground_largest_face", false),
            ground_face_normal: text("ground_face_normal"),
            ground_face_point: text("ground_face_point"),
            calib: m.calib.clone(),
            load_custom_gcodes: text("load_custom_gcodes"),
            load_assemble_list: text("load_assemble_list"),
            import_positions: text("import_positions"),
            allow_rotations_given: given("allow_rotations"),
        }
    }

    pub fn given_flag(&self, key: &str) -> bool {
        self.given.contains(key)
    }

    /// Whether a flag of these steps was given.
    pub fn is_given(&self) -> bool {
        !self.given.is_empty() || self.plate_id != 0 || self.simplify != Simplify::default() || !self.calib.mode.is_empty()
    }

    /// `CliOptions::arrange_forced`
    pub fn arrange_forced(&self) -> bool {
        self.arrange == 1
    }

    /// `CliOptions::arrange_auto`: neither 0 nor 1, or not given.
    pub fn arrange_auto(&self) -> bool {
        !matches!(self.arrange, 0 | 1)
    }
}

// end of part C

#[cfg(test)]
mod tests {
    use super::*;

    fn words(list: &[&str]) -> Vec<String> {
        list.iter().map(|word| (*word).to_owned()).collect()
    }

    fn parsed(list: &[&str]) -> Result<(CliOptions, ModeArgs), ParseRefusal> {
        engine_choice::install_default();
        let (mut o, mut m) = (CliOptions::default(), ModeArgs::default());
        parse_command_line("slicer_cli", &words(list), &mut o, &mut m).map(|()| (o, m))
    }

    #[test]
    fn timing_scan_matches_each_native_option() {
        engine_choice::install_default();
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

    #[test]
    fn every_flag_nothing_carries_out_is_a_flag() {
        engine_choice::install_default();
        let known = |name: &str| engine_choice::ENGINES.iter().any(|engine| {
            let defs = engine.engine.cli_config_defs();
            let mut options = [&defs.actions, &defs.transforms, &defs.misc].into_iter().flat_map(|def| &def.options);
            let found = options.any(|(key, def)| def.cli_args(key).iter().any(|n| n == name));
            found
        });
        for name in crate::cli_flag_support::NOT_CARRIED_OUT {
            let own = OWN_FLAGS.iter().any(|flag| flag.name == *name);
            assert!(own || known(name) || takes_value(name) || matches!(*name, "filament-volume-type"), "{name}");
        }
    }

    #[test]
    fn actions_and_transforms_keep_the_order_of_the_command_line() {
        let (o, _) = parsed(&["--rotate-x", "90", "--info", "--scale=2", "--rotate", "5", "--export-stl", "m.stl"]).ok().unwrap();
        assert_eq!(o.transforms, ["rotate_x", "scale", "rotate"]);
        assert_eq!(o.actions, ["info", "export_stl"]);
        assert_eq!(o.cli.opt_int("mstpp"), 300);
        assert!(!o.given_flag("mstpp"));
    }

    #[test]
    fn a_refused_command_line_says_where_result_json_goes() {
        engine_choice::install_default();
        let (mut o, mut m) = (CliOptions::default(), ModeArgs::default());
        let args = words(&["-o", "--slice", "--slice", "foo", "--outputdir=out", "--no-such-flag"]);
        let refusal = parse_command_line("slicer_cli", &args, &mut o, &mut m).unwrap_err();
        assert!(refusal.with_usage);
        assert_eq!(refusal.message, "--slice expects an integer, got 'foo'");
        assert_eq!((o.slice_given, o.slice_mode, o.outputdir.as_str()), (true, false, "out"));
    }

    #[test]
    fn files_named_by_a_refused_command_line() {
        engine_choice::install_default();
        let args = words(&["m.stl", "-o", "x.gcode", "--load-settings", "a.json;b.json", "--machine=c.json", "--input", "d.stl", "--metadata-value", "e", "--", "-f"]);
        let files = command_line_files(&args, &|path| vec![path.to_owned()]);
        assert_eq!(files.models, ["m.stl", "d.stl", "-f"]);
        assert_eq!(files.named, ["a.json", "b.json", "c.json"]);
    }
}
