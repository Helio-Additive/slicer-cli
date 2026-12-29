//! src/cli_engine_events.cpp: what the engine says about a slice, as records on stdout.

use crate::config::ConfigSubstitutionContext;
use crate::gcode::g_code_processor::{NOT_GENERATE_TIMELAPSE, NOT_SUPPORT_TRADITIONAL_TIMELAPSE, NOZZLE_HRC_CHECKER, SMOOTH_TIMELAPSE_WITHOUT_PRIME_TOWER};
use crate::print::Print;
use serde_json::{json, Value};

/// `diagnostics::held_events` (src/diagnostic_output.hpp): the records of a step whose outcome decides whether they are said.
static HELD_EVENTS: std::sync::Mutex<Option<Vec<String>>> = std::sync::Mutex::new(None);

fn held_events() -> std::sync::MutexGuard<'static, Option<Vec<String>>> {
    HELD_EVENTS.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Hold the records from here on.
pub(super) fn hold_events() {
    *held_events() = Some(Vec::new());
}

/// Hold the records from here on, behind those of `held`.
pub(super) fn hold_events_behind(held: Vec<String>) {
    *held_events() = Some(held);
}

/// The records held since [`hold_events`]; the next ones are said again.
pub(super) fn take_held_events() -> Vec<String> {
    held_events().take().unwrap_or_default()
}

/// diagnostic_output.hpp `write_event`: a record on stdout, or among the held ones.
pub fn write_record(record: &str) {
    use std::io::Write;
    if let Some(held) = held_events().as_mut() {
        held.push(record.to_owned());
        return;
    }
    let mut out = std::io::stdout();
    let _ = out.write_all(record.as_bytes());
    let _ = out.flush();
}

/// A line for people on stdout, which is said at once while the records are held (cli_plate_print.cpp:1124 and 1131).
pub(super) fn write_line(line: &str) {
    use std::io::Write;
    let mut out = std::io::stdout();
    let _ = out.write_all(line.as_bytes());
    let _ = out.flush();
}

/// cli_events.hpp `emit_event`: one record on stdout.
pub fn emit_event(event: &Value) {
    write_record(&format!("\n[[SLICER_EVENT]] {}\n", super::nlohmann_to_chars::dump(event)));
}

/// src/cli_load_slice_inputs.cpp `announce_noted_warning`: the record of values out of range, and its sentence on stderr.
///
/// Gate CLI_NOTED_WARNINGS_OF_PLATES (faithful): the warning is kept for its plate's result, and held whole while the records
/// are. `=0`: result.json leaves it out, and the sentence of a held record is said at once.
pub(super) fn announce_noted_warning(event: &Value) {
    let mut said = said_ahead();
    if let Some(at) = said.iter().position(|said| said == event) {
        said.remove(at);
        return;
    }
    drop(said);
    emit_event(event);
    if crate::faithful_gate("CLI_NOTED_WARNINGS_OF_PLATES") {
        let plate_id = event["plate_id"].as_i64().unwrap_or(1);
        let warning = json!({"message": event["message"], "level": "warning", "tag": event["tag"]});
        noted_warnings().insert(plate_id, warning);
        if held_events().is_some() {
            return;
        }
    }
    eprintln!("Warning: {}", event["message"].as_str().unwrap_or_default());
}

/// The noted warnings of a project whose settings are checked before it moves to another bed: the plate's own check comes to them
/// once more.
static SAID_AHEAD: std::sync::Mutex<Vec<Value>> = std::sync::Mutex::new(Vec::new());

fn said_ahead() -> std::sync::MutexGuard<'static, Vec<Value>> {
    SAID_AHEAD.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Says the noted warnings among the `held` records.
pub(super) fn say_noted_warnings(held: Vec<String>) {
    for record in held {
        let event = record.trim().strip_prefix("[[SLICER_EVENT]] ").and_then(|event| serde_json::from_str::<Value>(event).ok());
        if let Some(event) = event.filter(|event| event["tag"] == "InvalidValuesNoted") {
            announce_noted_warning(&event);
            said_ahead().push(event);
        }
    }
}

/// `PlateWarnings::noted`: what the settings check noted of each plate.
static NOTED_WARNINGS: std::sync::Mutex<std::collections::BTreeMap<i64, Value>> = std::sync::Mutex::new(std::collections::BTreeMap::new());

fn noted_warnings() -> std::sync::MutexGuard<'static, std::collections::BTreeMap<i64, Value>> {
    NOTED_WARNINGS.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// src/cli_result_json.cpp:505-514 `take_noted_warnings`
pub(super) fn noted_warning_of_plate(plate_id: i32) -> Option<Value> {
    noted_warnings().get(&i64::from(plate_id.max(1))).cloned()
}

/// cli_engine_events.cpp:127-130 `recorded_config_substitutions`: the replaced settings, as result.json lists them.
static RECORDED_CONFIG_SUBSTITUTIONS: std::sync::Mutex<Vec<Value>> = std::sync::Mutex::new(Vec::new());

pub(super) fn recorded_config_substitutions() -> std::sync::MutexGuard<'static, Vec<Value>> {
    RECORDED_CONFIG_SUBSTITUTIONS.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// cli_result_json.hpp:78-84 `PlateOutcome::printer_preset`, `process_preset`, `filament_presets`: the presets picked by name,
/// from the engine's own.
pub(super) static NAMED_PRESETS: std::sync::Mutex<(String, String, Vec<String>)> = std::sync::Mutex::new((String::new(), String::new(), Vec::new()));

/// cli_load_slice_inputs.cpp:314-327: result.json of the run names them from here on.
pub fn record_named_presets(printer: String, process: String, filaments: Vec<String>) {
    *NAMED_PRESETS.lock().unwrap_or_else(|poisoned| poisoned.into_inner()) = (printer, process, filaments);
}

/// cli_result_json.cpp:327-345: what result.json says of `--switch-process`.
pub(super) static PROCESS_SWITCH: std::sync::Mutex<Option<serde_json::Value>> = std::sync::Mutex::new(None);

pub fn record_process_switch(switch: serde_json::Value) {
    *PROCESS_SWITCH.lock().unwrap_or_else(|poisoned| poisoned.into_inner()) = Some(switch);
}

/// cli_engine_events.cpp:132-170 `emit_config_substitutions`: one record for every substitution, then one with the unknown keys.
pub fn emit_config_substitutions(context: &ConfigSubstitutionContext, source: &str) {
    for sub in &context.substitutions {
        let opt_key = sub.opt_def.map(|d| d.opt_key.clone()).unwrap_or_default();
        let shown = sub.opt_def.map_or("<unknown>", |d| d.opt_key.as_str());
        let new_value = sub.new_value.as_ref().and_then(|v| v.serialize().ok()).unwrap_or_default();
        if crate::engine::engine().front_end_lists_classed_warnings() {
            eprintln!("warning: {source}: value \"{}\" for {opt_key} is not valid, using \"{new_value}\" instead", sub.old_value);
            recorded_config_substitutions().push(json!({"class": "config_value_substituted", "file": source, "key": opt_key,
                "old_value": sub.old_value, "new_value": new_value}));
        }
        emit_event(&json!({"event": "config_substituted", "tag": "ForwardCompatibilitySubstitution", "source": source,
            "opt_key": opt_key, "old_value": sub.old_value, "new_value": new_value,
            "message": format!("Setting '{shown}' had an unusable value '{}'; the engine substituted a default", sub.old_value)}));
    }
    let keys = &context.unrecogized_keys;
    if !keys.is_empty() {
        let count = keys.len();
        emit_event(&json!({"event": "config_unknown_keys", "tag": "UnrecognizedConfigKeys", "source": source, "count": count, "keys": keys,
            "message": format!("The engine did not recognize {count} configuration key(s) from {source}; they were ignored")}));
    }
}

/// cli_engine_events.cpp:318-347, the warnings of `emit_gcode_result_diagnostics`: one record for each warning of the
/// G-code the application shows, with its sentence.
pub(super) fn emit_slice_warnings(print: &Print) {
    let Some(warnings) = print.export_slice_warnings() else { return };
    let settings = print.raw_settings.as_ref().map(crate::print::full_print_config_from_settings).unwrap_or_default();
    let used_extruders: Vec<usize> = print.export_statistics().map(|(statistics, _)| statistics.total_volumes_per_extruder.into_keys().collect()).unwrap_or_default();
    for warning in warnings {
        if warning.msg == NOT_GENERATE_TIMELAPSE {
            continue; // the desktop shows nothing for this key
        }
        let mut level = match warning.level {
            0 => "tip",
            1 => "warning",
            2 => "error",
            // OrcaSlicer's bed temperature warning.
            3 => "warning",
            _ => "unknown",
        };
        let mut sentence = crate::engine::engine().slice_warning_sentence(&warning.msg, &settings, &used_extruders);
        // The engine raises it for every plate that does not suit the mode, asked for or not (`--enable-timelapse`).
        if warning.msg == NOT_SUPPORT_TRADITIONAL_TIMELAPSE && !print.timelapse_requested {
            level = "tip";
            sentence = format!("This plate does not suit traditional timelapse, should it be switched on when the print is sent. {sentence}");
        }
        let mut event = json!({"event": "slice_warning", "tag": warning.msg, "level": level, "error_code": warning.error_code,
            "message": warning.msg, "sentence": sentence});
        if !warning.params.is_empty() {
            event["params"] = warning.params.into();
        }
        emit_event(&event);
    }
}

/// cli_engine_events.cpp:248-264 `slice_warning_sentence`, Bambu Studio's words (Plater.cpp:11254-11270) with the
/// setting each one is about; a key the application has no sentence for is put in words (292-299).
pub fn slice_warning_sentence_bambu(key: &str) -> String {
    match key {
        NOZZLE_HRC_CHECKER => "The nozzle hardness required by the filament is higher than the default nozzle hardness of the printer. Please replace the hardened nozzle or filament, otherwise, the nozzle will be attrited or damaged. (The printer's nozzle_type against the filament's required_nozzle_HRC.)".to_owned(),
        NOT_SUPPORT_TRADITIONAL_TIMELAPSE => "Enabling instant timelapse photography may cause surface imperfections. It is recommended to change to smooth mode (timelapse_type = 1).".to_owned(),
        SMOOTH_TIMELAPSE_WITHOUT_PRIME_TOWER => "Smooth mode for timelapse is enabled, but the prime tower is off, which may cause print defects. Turn the prime tower on: enable_prime_tower = 1 (--enable-prime-tower=1).".to_owned(),
        _ => slice_warning_in_words(key),
    }
}

/// cli_engine_events.cpp:292-299: a key the application has no sentence for. It shows the bare key; this says it in
/// words and keeps the key.
pub fn slice_warning_in_words(key: &str) -> String {
    let mut words = key.replace('_', " ");
    if let Some(first) = words.get_mut(..1) {
        first.make_ascii_uppercase();
    }
    format!("The engine warns: {words} ({key}).")
}
