//! `--list-settings`: this engine's settings as JSON (cli_list_settings.cpp).

use crate::cli_flag_support::{dashed, not_carried_out, setting_flag_refusal};
use crate::engine_choice;
use libslic3r::config::{ConfigOptionDef, ConfigOptionEnumGeneric, ConfigOptionEnumsGeneric, ConfigOptionEnumsGenericNullable, ConfigOptionMode, ConfigOptionType};
use libslic3r::print_config::config_def::print_config_def;
use serde_json::{json, Value};
use std::collections::BTreeMap;

/// Lines 14-39 `default_is_writable`: whether the engine's own writer can give this option's default. It writes an enum
/// through the map the option carries, which some of the engines' defaults do not have.
pub(crate) fn default_is_writable(def: &ConfigOptionDef) -> bool {
    let Some(option) = &def.default_value else { return false };
    let any = option.as_any();
    let map = if let Some(one) = any.downcast_ref::<ConfigOptionEnumGeneric>() {
        one.keys_map
    } else if let Some(many) = any.downcast_ref::<ConfigOptionEnumsGeneric>() {
        many.keys_map
    } else if let Some(nullable) = any.downcast_ref::<ConfigOptionEnumsGenericNullable>() {
        nullable.keys_map
    } else {
        return true;
    };
    map.zip(def.enum_keys_map).is_some_and(|(of_option, of_def)| std::ptr::eq(of_option, of_def))
}

/// The type's own name.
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
        CoPercents => "percents",
        CoFloatOrPercent => "float_or_percent",
        CoFloatsOrPercents => "floats_or_percents",
        CoPoint => "point",
        CoPoints => "points",
        CoPoint3 => "point3",
        CoBool => "bool",
        CoBools => "bools",
        CoEnum => "enum",
        CoEnums => "enums",
        CoPointsGroups => "points_groups",
        CoIntsGroups => "ints_groups",
        _ => "none",
    }
}

/// Lines 104-110: the preset that holds each setting. A key in several of them is reported as the process's.
fn scopes() -> BTreeMap<&'static str, &'static str> {
    use libslic3r::preset::Preset;
    let engine = engine_choice::current();
    let of_bambu = |keys: &'static Vec<String>| keys.iter().map(String::as_str).collect::<Vec<_>>();
    let [printer, filament, process] = if engine.is_orca() {
        use libslic3r_orca::preset::{filament_options, print_options, printer_options};
        [printer_options().collect(), filament_options().collect(), print_options().collect()]
    } else if engine.is_snapmaker() {
        use libslic3r_snapmaker::preset::{filament_options, print_options, printer_options};
        [printer_options().collect(), filament_options().collect(), print_options().collect()]
    } else {
        [of_bambu(Preset::printer_options()), of_bambu(Preset::filament_options()), of_bambu(Preset::print_options())]
    };
    let mut scopes = BTreeMap::new();
    for (keys, scope) in [(printer, "printer"), (filament, "filament"), (process, "process")] {
        scopes.extend(keys.into_iter().map(|key| (key, scope)));
    }
    scopes
}

/// Lines 111-159: the document.
fn document() -> Value {
    let engine = engine_choice::current();
    let scopes = scopes();
    let mut settings = Vec::new();
    for (key, def) in &print_config_def().options {
        let mut entry = json!({
            "key": key,
            "type": type_text(def.r#type),
            "vector": def.r#type as i32 & ConfigOptionType::CoVectorType as i32 != 0,
            "mode": match def.mode {
                ConfigOptionMode::ComSimple => "simple",
                ConfigOptionMode::ComAdvanced => "advanced",
                ConfigOptionMode::ComExpert => "expert",
                ConfigOptionMode::ComDevelop => "develop",
            },
        });
        let texts = [("label", &def.label), ("full_label", &def.full_label), ("category", &def.category), ("tooltip", &def.tooltip), ("unit", &def.sidetext)];
        for (name, text) in texts.into_iter().filter(|(_, text)| !text.is_empty()) {
            entry[name] = text.clone().into();
        }
        if default_is_writable(def) {
            if let Some(Ok(default)) = def.default_value.as_ref().map(|default| default.serialize()) {
                entry["default"] = default.into();
            }
        }
        // Only a real bound: the engines mark none with the largest number of their type.
        let none = if engine.is_bambu() { f64::MAX } else { f32::MAX.into() };
        if def.min > -none {
            entry["min"] = def.min.into();
        }
        if def.max < none {
            entry["max"] = def.max.into();
        }
        if let Some(scope) = scopes.get(key.as_str()) {
            entry["scope"] = (*scope).into();
        }
        if !def.enum_values.is_empty() {
            let values = def.enum_values.iter().enumerate().map(|(i, value)| {
                let label = def.enum_labels.get(i).filter(|label| !label.is_empty()).unwrap_or(value);
                json!({"value": value, "label": label})
            });
            entry["enum"] = values.collect();
        }
        // A setting this program refuses as a flag says so, with the sentence of the refusal.
        let refusal = setting_flag_refusal(key);
        let refusal = if refusal.is_empty() { not_carried_out(&dashed(key)).unwrap_or_default() } else { refusal };
        if !refusal.is_empty() {
            entry["refused_as_flag"] = refusal.into();
        }
        settings.push(entry);
    }
    json!({"engine": engine.engine.front_end_names().engine, "engine_version": engine.engine.app_version(), "settings": settings})
}

/// The document on stdout.
pub fn run_list_settings() -> i32 {
    println!("{}", libslic3r::app_slice::json_dump_indented(&document(), 2));
    0
}
