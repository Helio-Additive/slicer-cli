//! `--list-flags`: this program's flags as JSON (cli_list_flags.cpp).

use crate::cli_command_line::{is_official_flag_name, own_flags};
use crate::cli_flag_support::{all_binaries_label, dash, foreign_flag_refusal, not_carried_out, official_flag_refusal, other_engine_only_flags, works_in};
use crate::engine_choice;
use libslic3r::cli_config_def::cli_config_defs;
use libslic3r::config::{ConfigOptionDef, ConfigOptionType};
use serde_json::{json, Value};

/// Lines 18-35 `type_text`: the value type of an official flag, in the words `--list-settings` uses.
fn type_text(kind: ConfigOptionType) -> &'static str {
    use ConfigOptionType::*;
    match kind {
        CoFloat => "float",
        CoFloats => "floats",
        CoInt => "int",
        CoInts => "ints",
        CoString => "string",
        CoStrings => "strings",
        CoPercent => "percent",
        CoPoint => "point",
        CoPoints => "points",
        CoBool => "bool",
        CoBools => "bools",
        CoEnum => "enum",
        _ => "other",
    }
}

/// `supported` and, for a flag that is refused, the sentence.
fn say_support(entry: &mut Value, refusal: String) {
    entry["supported"] = refusal.is_empty().into();
    if !refusal.is_empty() {
        entry["refusal"] = refusal.into();
    }
}

/// Lines 41-68 `official_entry`: an official flag of this engine's definitions, as `--help` lists it. `names` are its names
/// on the command line.
fn official_entry(key: &str, def: &ConfigOptionDef, names: &[String]) -> Value {
    let mut entry = json!({
        "flag": dash(&names[0]),
        "source": "official",
        "key": key,
        "takes_value": def.r#type != ConfigOptionType::CoBool,
        "type": type_text(def.r#type),
        "help": def.tooltip,
        "works_in": works_in(key),
    });
    if names.len() > 1 {
        entry["aliases"] = names[1..].iter().map(|name| dash(name)).collect();
    }
    if !def.cli_params.is_empty() {
        entry["value"] = def.cli_params.clone().into();
    }
    if !def.enum_values.is_empty() {
        entry["values"] = def.enum_values.clone().into();
    }
    if let Some(Ok(default)) = def.default_value.as_ref().map(|default| default.serialize()) {
        entry["default"] = default.into();
    }
    let refusal = official_flag_refusal(key);
    say_support(&mut entry, if refusal.is_empty() { not_carried_out(&names[0]).unwrap_or_default() } else { refusal });
    if key == "datadir" {
        entry["note"] = "accepted; no effect: slicer-cli keeps no settings between runs; a person's presets are given with --user-presets".into();
    }
    entry
}

/// Lines 72-147 `run_list_flags`: the document.
fn document() -> Value {
    let engine = engine_choice::current();
    let mut flags: Vec<Value> = Vec::new();
    // The official definition of a name wins at parse time.
    for flag in own_flags().into_iter().filter(|flag| !is_official_flag_name(flag.name)) {
        let mut entry = json!({
            "flag": dash(flag.name), "source": "slicer-cli", "takes_value": flag.takes_value, "help": flag.help, "works_in": flag.works_in,
        });
        if flag.takes_value {
            entry["value"] = flag.value_name.into();
        }
        say_support(&mut entry, flag.refusal);
        flags.push(entry);
    }
    // The modes --help explains in prose rather than in its tables.
    flags.push(json!({
        "flag": "--help", "aliases": ["-h"], "source": "slicer-cli", "takes_value": false, "help": "The flags of this program",
        "works_in": all_binaries_label(), "supported": true,
    }));
    flags.push(json!({
        "flag": "--gcode-timing", "source": "slicer-cli", "takes_value": true, "value": "ORIGINAL OPTIMIZED",
        "help": "Import two existing G-code files with this binary's native processor and print their normal-mode estimates as one JSON \
                 document; never slices or rewrites either input",
        "works_in": all_binaries_label(), "supported": true,
    }));
    if !engine.is_bambu() {
        flags.push(json!({
            "flag": "--printer-vendor-bbl", "source": "slicer-cli", "takes_value": true, "value": "true|false",
            "help": "Required with --gcode-timing: whether the original printer preset belongs to the BBL vendor",
            "works_in": "slicer_cli-orcaslicer and slicer_cli-snapmaker", "supported": true,
        }));
    }
    let defs = cli_config_defs();
    for (key, def) in [&defs.misc, &defs.transforms, &defs.actions].into_iter().flat_map(|def| &def.options) {
        let names = def.cli_args(key);
        if names.is_empty() {
            continue;
        }
        let entry = official_entry(key, def, &names);
        // The Snapmaker engine defines downward_check in two of its tables; one flag, listed once.
        if !flags.iter().any(|flag| flag["flag"] == entry["flag"]) {
            flags.push(entry);
        }
    }
    // The flags only another engine's build defines, so a caller sees the whole package's from any one program.
    for name in other_engine_only_flags() {
        let key = name.replace('-', "_");
        flags.push(json!({
            "flag": dash(&name), "source": "official", "key": key, "takes_value": false, "help": "", "works_in": works_in(&key), "supported": false,
            "refusal": foreign_flag_refusal(&name),
        }));
    }
    flags.sort_by(|a, b| a["flag"].as_str().cmp(&b["flag"].as_str()));
    json!({"engine": engine.engine.front_end_names().engine, "engine_version": engine.engine.app_version(), "flags": flags})
}

/// The document on stdout.
pub fn run_list_flags() -> i32 {
    println!("{}", libslic3r::app_slice::json_dump_indented(&document(), 2));
    0
}
