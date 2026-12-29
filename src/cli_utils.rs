//! BambuStudio/src/CLIUtils.cpp (7aff212): the process of the new printer for `--switch-process`, and the nil values of a
//! user's filament.

use crate::cli_load_settings::{unescaped, vals};
use crate::cli_named_presets::strings;
use libslic3r::config::{CfgResult, ConfigBase, ConfigOption, ConfigOptionResolver, ConfigOptionVectorBase};
use libslic3r::print_config::config_def::{
    self, compute_variant_index_by_name, has_multiple_extruder_ids, print_options_with_variant, DynamicPrintConfig,
};
use serde_json::Value;
use std::collections::BTreeSet;
use std::path::Path;

/// CLIUtils.cpp:25: as PresetBundle.cpp's PreferedPrintProfileMatch
const LAYER_HEIGHT_EPSILON: f64 = 0.0005;
/// CLIUtils.cpp:28: the variant the values of a project without print_extruder_variant belong to
const DEFAULT_EXTRUDER_VARIANT: &str = "Direct Drive Standard";

/// CLIUtils.cpp:32-48 `quality_fallbacks`: the qualities tried when the new printer has no process of the old one.
fn quality_fallbacks(quality: &str) -> &'static [&'static str] {
    match quality {
        "Balanced Quality" | "Draft" | "Extra Draft" | "Strength" => &["Standard"],
        "Optimal" => &["Standard", "High Quality"],
        "Fine" | "Extra Fine" => &["High Quality"],
        _ => &[],
    }
}

/// CLIUtils.cpp:60-76 `get_print_extruder_variants`: the process's variants, each with an id.
fn get_print_extruder_variants(config: &DynamicPrintConfig) -> (Vec<String>, Vec<i32>) {
    let mut variants = strings(config, "print_extruder_variant");
    if variants.is_empty() {
        variants.push(DEFAULT_EXTRUDER_VARIANT.to_owned());
    }
    let ids = vals::<i32>(config, "print_extruder_id").filter(|ids| ids.len() == variants.len());
    let ids = ids.cloned().unwrap_or_else(|| vec![1; variants.len()]);
    (variants, ids)
}

/// CLIUtils.cpp:94-104 `extract_process_quality_name`: "0.20mm Standard @BBL X1C" -> "Standard"
fn extract_process_quality_name(process_name: &str) -> &str {
    let Some((_, rest)) = process_name.split_once("mm ") else { return "" };
    rest.split_once(" @").map_or(rest, |(quality, _)| quality).trim()
}

/// `ProcessMatchResult`: the process's name, empty with the reason why there is none.
pub(crate) struct ProcessMatchResult {
    pub name: String,
    pub reason: String,
}

/// CLIUtils.cpp:106-220 `match_process_by_layer_height`: the new printer's system process of the same layer height.
pub(crate) fn match_process_by_layer_height(
    process_full_dir: &str, new_printer_system_name: &str, target_layer_height: f64, old_process_system_name: &str,
    new_default_process_name: &str,
) -> ProcessMatchResult {
    let result = |name: &str, reason: &str| ProcessMatchResult { name: name.to_owned(), reason: reason.to_owned() };
    if !Path::new(process_full_dir).is_dir() {
        return result("", "no_process_full");
    }
    let mut compatible_count = 0;
    let mut candidates = Vec::new();
    for path in std::fs::read_dir(process_full_dir).into_iter().flatten().flatten().map(|entry| entry.path()) {
        if !path.is_file() || path.extension().is_none_or(|e| e != "json") {
            continue;
        }
        let Some(doc) = std::fs::read(&path).ok().and_then(|text| serde_json::from_slice::<Value>(&text).ok()) else { continue };
        let stated = |key: &str| doc.get(key).and_then(Value::as_str).unwrap_or_default();
        // Only a system process that can be picked, not a base preset.
        if stated("type") != "process" || stated("from") != "system" || stated("instantiation") != "true" {
            continue;
        }
        let printers = doc.get("compatible_printers").and_then(Value::as_array);
        if !printers.is_some_and(|printers| printers.iter().any(|printer| printer.as_str() == Some(new_printer_system_name))) {
            continue;
        }
        compatible_count += 1;
        let layer_height = stated("layer_height");
        if layer_height.is_empty() || (crate::cli_nozzle_diameter::atof(layer_height) - target_layer_height).abs() >= LAYER_HEIGHT_EPSILON {
            continue;
        }
        candidates.extend(path.file_stem().map(|stem| stem.to_string_lossy().into_owned()));
    }
    candidates.sort();
    match candidates.as_slice() {
        [] => return result("", if compatible_count == 0 { "no_compatible_process" } else { "no_layer_height_match" }),
        [only] => return result(only, "unique"),
        _ => {}
    }
    let of_quality = |quality: &str| candidates.iter().find(|candidate| extract_process_quality_name(candidate) == quality);
    let old_quality = extract_process_quality_name(old_process_system_name);
    if !old_quality.is_empty() {
        if let Some(name) = std::iter::once(&old_quality).chain(quality_fallbacks(old_quality)).find_map(|quality| of_quality(quality)) {
            return result(name, "quality_match");
        }
    }
    if candidates.iter().any(|candidate| candidate == new_default_process_name) {
        return result(new_default_process_name, "default_profile");
    }
    match of_quality("Standard") {
        Some(name) => result(name, "standard"),
        None => result(&candidates[0], "alphabetical"),
    }
}

/// CLIUtils.cpp:266-292 `compute_process_switch_keep_keys`: the settings the maker changed, without the keys that manage the
/// preset and its variants, and always the prime tower's size, which the objects are placed around.
pub(crate) fn compute_process_switch_keep_keys(different_settings: &str, skip_modified_gcodes: bool, gcodes_keys: &[&str]) -> BTreeSet<String> {
    const NEVER_KEEP: [&str; 5] = ["compatible_printers", "print_settings_id", "inherits", "print_extruder_id", "print_extruder_variant"];
    let mut keep: BTreeSet<String> = unescaped(different_settings)
        .into_iter()
        .filter(|key| !key.is_empty() && !NEVER_KEEP.contains(&key.as_str()) && !(skip_modified_gcodes && gcodes_keys.contains(&key.as_str())))
        .collect();
    keep.extend(["prime_tower_width", "prime_tower_brim_width"].map(str::to_owned));
    keep
}

/// CLIUtils.cpp:294-429 `merge_process_to_new_preset`: the new system process into the settings, but for the keys to keep;
/// one with a value per variant keeps the variants the maker changed. Returns the keys that stayed and the variant each new
/// one was; nothing, with the settings as they were, when it fails.
pub(crate) fn merge_process_to_new_preset(
    full_config: &mut DynamicPrintConfig, old_system_config: Option<&DynamicPrintConfig>, new_system_config: &DynamicPrintConfig,
    keep_keys: &BTreeSet<String>,
) -> Option<(Vec<String>, Vec<i32>)> {
    let (merged, mut kept_keys, variant_index) = merged_process(full_config, old_system_config, new_system_config, keep_keys).ok().flatten()?;
    full_config.apply(&merged, false).ok()?;
    kept_keys.sort();
    Some((kept_keys, variant_index))
}

type MergedProcess = (DynamicPrintConfig, Vec<String>, Vec<i32>);

fn merged_process(
    full_config: &DynamicPrintConfig, old_system_config: Option<&DynamicPrintConfig>, new_system_config: &DynamicPrintConfig,
    keep_keys: &BTreeSet<String>,
) -> CfgResult<Option<MergedProcess>> {
    const SKIP: [&str; 11] = [
        "compatible_prints", "compatible_printers", "model_id", "inherits", "dev_model_name", "name", "from", "type", "version", "setting_id",
        "instantiation",
    ];
    let mut merged = DynamicPrintConfig::new();
    let mut kept_keys = Vec::new();
    let (full_variants, full_ids) = get_print_extruder_variants(full_config);
    let (new_variants, new_ids) = get_print_extruder_variants(new_system_config);
    let master = full_config.option("master_extruder_id").and_then(|opt| opt.get_int().ok()).unwrap_or(1);
    // The ids are compared only where both have several extruders; else the names alone.
    let match_id = has_multiple_extruder_ids(&full_ids) && has_multiple_extruder_ids(&new_ids);
    let variant_index = compute_variant_index_by_name(&full_variants, &full_ids, &new_variants, &new_ids, match_id, master);
    let mut old_system_index = Vec::new();
    if let Some(old) = old_system_config {
        let (old_variants, old_ids) = get_print_extruder_variants(old);
        let match_id = has_multiple_extruder_ids(&old_ids) && has_multiple_extruder_ids(&full_ids);
        old_system_index = compute_variant_index_by_name(&old_variants, &old_ids, &full_variants, &full_ids, match_id, master);
    }
    let vector = |opt: &dyn ConfigOption| opt.as_vector_base().map(|values| values.vserialize()).transpose();
    for key in new_system_config.keys() {
        let Some(new_opt) = new_system_config.option(&key).filter(|_| !SKIP.contains(&key.as_str())) else { continue };
        let Some(full_opt) = full_config.option(&key).filter(|_| keep_keys.contains(&key)) else {
            if !full_config.has(&key) && !config_def::print_config_def().options.contains_key(&key) {
                return Ok(None);
            }
            merged.set_key_value(&key, new_opt.clone());
            continue;
        };
        if !print_options_with_variant.contains(&key) || !full_opt.is_vector() || !new_opt.is_vector() {
            if full_opt.operator_ne(new_opt)? {
                kept_keys.push(key);
            }
            continue;
        }
        if new_opt.as_vector_base().map_or(0, |values| values.size()) != new_variants.len() {
            merged.set_key_value(&key, new_opt.clone());
            continue;
        }
        let full_values = vector(full_opt)?.unwrap_or_default();
        let old_values = old_system_config.and_then(|old| old.option(&key)).map(|opt| vector(opt)).transpose()?.flatten().unwrap_or_default();
        // The value of the project each new variant takes back: one the maker changed.
        let mut restore_index: Vec<i32> = variant_index
            .iter()
            .map(|&index| {
                let Some(value) = usize::try_from(index).ok().and_then(|index| full_values.get(index)) else { return -1 };
                let old = old_system_index.get(index as usize).and_then(|old| old_values.get(usize::try_from(*old).ok()?));
                if old == Some(value) { -1 } else { index }
            })
            .collect();
        let mut merged_opt = full_opt.clone();
        if let Some(values) = merged_opt.as_vector_base_mut() {
            values.set_with_restore(new_opt, &mut restore_index, 1)?;
        }
        if merged_opt.operator_ne(new_opt)? {
            kept_keys.push(key.clone());
        }
        merged.set_key_value(&key, merged_opt);
    }
    // A key to keep that the new process does not state stays as it is.
    kept_keys.extend(keep_keys.iter().filter(|key| !new_system_config.has(key) && full_config.has(key)).cloned());
    Ok(Some((merged, kept_keys, variant_index)))
}

/// CLIUtils.cpp:431-461 `fill_nil_filament_values`: a nil value takes the parent's, else the default of its definition.
pub(crate) fn fill_nil_filament_values(config: &mut DynamicPrintConfig, parent_config: Option<&DynamicPrintConfig>) -> CfgResult<()> {
    for key in config.keys() {
        if config_def::is_filament_extruder_override_key(&key) {
            continue;
        }
        let Some(option) = config.option_mut(&key, false)?.filter(|opt| opt.is_vector() && opt.nullable()) else { continue };
        let kind = option.r#type();
        let parent = parent_config.and_then(|parent| parent.option(&key)).filter(|opt| opt.r#type() == kind);
        let default = config_def::print_config_def().options.get(&key).and_then(|def| def.default_value.as_deref()).filter(|opt| opt.r#type() == kind);
        let Some(values) = option.as_vector_base_mut() else { continue };
        for i in 0..values.size() {
            if !values.is_nil_at(i) {
                continue;
            }
            let states = |parent: &&dyn ConfigOption| parent.as_vector_base().is_some_and(|parent: &dyn ConfigOptionVectorBase| i < parent.size() && !parent.is_nil_at(i));
            if let Some(parent) = parent.filter(states) {
                values.set_at(parent, i, i)?;
            } else if let Some(default) = default {
                values.set_at(default, i, 0)?;
            }
        }
    }
    Ok(())
}
