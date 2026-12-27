//! cli_plate_print.cpp:853-1041 `report_plate_validation_error`: the sentence result.json and the last line of stderr give
//! for a plate that `Print::validate()` refused. It is the engine's own, with what to give instead.

use crate::config::{ConfigOptionResolver, ConfigOptionStrings};
use crate::locales_utils::float_to_string_decimal_point;
use crate::print::{faithful, Print};
use crate::print_base::{StringExceptionType, StringObjectException};
use crate::print_config::config_def::{print_config_def, DynamicPrintConfig};

/// The sentence of `validation`, which refused `live`.
///
/// Gate CLI_VALIDATION_ADVICE (faithful); `=0`: the engine's sentence alone, as before.
pub(super) fn refusal_sentence(live: &Print, validation: &StringObjectException) -> String {
    let mut message = validation.string.clone();
    if !crate::faithful_gate("CLI_VALIDATION_ADVICE") {
        return message;
    }
    let config = live.raw_settings.as_ref().map(crate::print::full_print_config_from_settings).unwrap_or_default();
    let applied = || {
        let model = live.extruders_model()?;
        Some(crate::support::tree_support_3d::assemble_faithful_print_with_variants(model, &config, live.print_variant_index()))
    };

    if message.starts_with("Relative extruder addressing") && (!config.has("layer_change_gcode") || config.opt_string("layer_change_gcode").is_empty()) {
        message += " This run has no layer change G-code at all: the machine settings given state no layer_change_gcode, so the settings merge \
                    wrote it empty. Give a machine settings file that states its layer_change_gcode, or the printer preset (--printer-preset).";
    }
    if message.contains("Variable layer height is not supported with Organic supports") {
        trim_end(&mut message, &['\n', ' ']);
        message += " Pass --support-style tree_hybrid (or tree_slim, tree_strong), or --support-type \"normal(auto)\", to keep the supports \
                    and the layer heights.";
    }
    crate::engine::engine().add_validation_advice(validation, &config, &applied, &live.tower_misfit, &mut message);
    if validation.r#type == StringExceptionType::StringExceptFilamentNotMatchBedType {
        add_plates_to_pick(&config, &applied().map(|print| print.extruders(false)).unwrap_or_default(), &mut message);
    }
    if message.contains("Layer height cannot exceed nozzle diameter") {
        add_layer_height(&config, validation, &applied, &mut message);
    }
    if !validation.opt_key.is_empty() && !message.contains(&validation.opt_key) {
        message += &format!(" (setting: {})", validation.opt_key);
    }
    message
}

/// Takes the characters `of` off the end of the sentence, before more is put to it.
pub fn trim_end(message: &mut String, of: &[char]) {
    message.truncate(message.trim_end_matches(of).len());
}

/// cli_plate_print.cpp:966-1011: the plates whose temperature is not 0 for any filament the run prints with.
fn add_plates_to_pick(config: &DynamicPrintConfig, used: &[u32], message: &mut String) {
    let mut plates: Vec<&str> = Vec::new();
    if let Some(def) = print_config_def().get("curr_bed_type").filter(|_| !used.is_empty()) {
        for plate in &def.enum_values {
            let Some(&bed_type) = def.enum_keys_map.and_then(|names| names.get(plate)) else { continue };
            let key = crate::engine::engine().bed_temp_key(bed_type);
            let Some(temps) = config.option(&key).and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionInts>()) else { continue };
            if !temps.values.is_empty() && used.iter().all(|&filament| *temps.values.get(filament as usize).unwrap_or(&temps.values[0]) != 0) {
                plates.push(plate);
            }
        }
    }
    let Some((first, others)) = plates.split_first() else {
        *message += " No plate this engine knows gives every filament of this run a bed temperature: check the plate temperatures in the \
                     filament presets (--filament-preset).";
        return;
    };
    *message += &format!(" Pick a plate this filament supports: --curr-bed-type \"{first}\"");
    if !others.is_empty() {
        let others: Vec<String> = others.iter().map(|plate| format!("\"{plate}\"")).collect();
        *message += &format!(" (or {})", others.join(", "));
    }
    *message += ".";
}

/// cli_plate_print.cpp:1012-1042: the setting, its value and the nozzle.
fn add_layer_height(
    config: &DynamicPrintConfig, validation: &StringObjectException, applied: &dyn Fn() -> Option<faithful::Print>, message: &mut String,
) {
    // 0.12, 0.4, 1.2: up to 3 decimals, no trailing zeros
    let num = |v: f64| float_to_string_decimal_point(v, 3).trim_end_matches('0').trim_end_matches('.').to_owned();
    let key = if validation.opt_key.is_empty() { "layer_height" } else { validation.opt_key.as_str() };
    let mut value = if config.has(key) { *config.opt_float(key) } else { 0. };
    if let (true, Some(id)) = (key == "layer_height", validation.object) {
        let of_object = applied().and_then(|print| {
            let object = print.objects().iter().find(|object| object.id() == id || object.model_object(&print).id() == id)?;
            Some(*object.config().opt_float(key))
        });
        value = of_object.unwrap_or(value);
    }
    let nozzles = config
        .option("nozzle_diameter")
        .and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionFloats>())
        .map(|nozzles| nozzles.values.iter().map(|&v| num(v)).collect::<Vec<_>>().join(", "))
        .unwrap_or_default();
    trim_end(message, &['\n', ' ', '.']);
    let nozzles = if nozzles.is_empty() { "unknown".to_owned() } else { nozzles + " mm" };
    let flag = if key == "layer_height" { "--layer-height" } else { "--initial-layer-print-height" };
    *message += &format!(": {key} is {} mm and nozzle_diameter is {nozzles}. Set {key} to the nozzle diameter or less ({flag}).", num(value));
}

/// `filament N (its preset)`, as the sentences name a filament.
pub fn filament_label(config: &DynamicPrintConfig, filament: u32) -> String {
    let names = config.option("filament_settings_id").and_then(|o| o.as_any().downcast_ref::<ConfigOptionStrings>());
    let number = filament + 1;
    match names.and_then(|names| names.values.get(filament as usize)).filter(|name| !name.is_empty()) {
        Some(name) => format!("filament {number} ({name})"),
        None => format!("filament {number}"),
    }
}
