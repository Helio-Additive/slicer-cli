use super::DynamicPrintConfig;
use anyhow::Result;

/// main.cpp 10430–10518. A saved plate map is authoritative in a manual
/// mode. In an automatic mode ToolOrdering assigns the actual nozzle later.
/// `cli_mode_given`: the mode is the command line's and stays.
pub(super) fn apply_plate_filament_map(
    plate: &crate::format::bbs_3mf::PlateData,
    config: &mut DynamicPrintConfig,
    cli_mode_given: bool,
) -> Result<bool> {
    use crate::config::{ConfigOptionEnum, ConfigOptionInts, ConfigOptionResolver};
    use crate::print_config::enums::FilamentMapMode::*;
    let mut mode = crate::print_config::enums::FilamentMapMode::from_i32(
        crate::gcode::wipe_tower::cfg_enum(config, "filament_map_mode"),
    );
    if let Some(plate_mode) = plate.config.option("filament_map_mode").filter(|_| !cli_mode_given) {
        let plate_mode =
            crate::print_config::enums::FilamentMapMode::from_i32(plate_mode.get_int()?);
        if plate_mode != FmmDefault {
            mode = plate_mode;
            config.set_key_value(
                "filament_map_mode",
                Box::new(ConfigOptionEnum::with_value(mode)),
            );
        }
    }
    let explicit_plate = !plate.filament_maps.is_empty() && matches!(mode, FmmManual | FmmNozzleManual);
    if explicit_plate {
        let maps = &plate.filament_maps;
        config.set_key_value(
            "filament_map",
            Box::new(ConfigOptionInts::from_values(maps.clone())),
        );
        if let Some(volume) = plate.config.opt::<ConfigOptionInts>("filament_volume_map") {
            if volume.values.len() == maps.len() {
                config.set_key_value(
                    "filament_volume_map",
                    Box::new(ConfigOptionInts::from_values(volume.values.clone())),
                );
            }
        }
        let mirror = maps.iter().map(|id| id - 1).collect();
        config.set_key_value(
            "filament_map_2",
            Box::new(ConfigOptionInts::from_values(mirror)),
        );
        let rack = crate::gcode::wipe_tower::cfg_ints(config, "extruder_max_nozzle_count")
            .iter()
            .any(|&n| n > 1);
        if !cli_mode_given {
            mode = if rack { FmmNozzleManual } else { FmmManual };
            config.set_key_value(
                "filament_map_mode",
                Box::new(ConfigOptionEnum::with_value(mode)),
            );
        }
    }
    Ok(explicit_plate)
}

/// src/cli_plate_settings.cpp:297-302: `filament_map_2`, the 0-based mirror, follows the map.
pub(super) fn mirror_filament_map(config: &mut DynamicPrintConfig) {
    let mirror = crate::gcode::wipe_tower::cfg_ints(config, "filament_map").iter().map(|id| id - 1).collect();
    config.set_key_value("filament_map_2", Box::new(crate::config::ConfigOptionInts::from_values(mirror)));
}

pub(super) fn is_manual(config: &DynamicPrintConfig) -> bool {
    use crate::print_config::enums::FilamentMapMode::{self, FmmManual, FmmNozzleManual};
    matches!(FilamentMapMode::from_i32(crate::gcode::wipe_tower::cfg_enum(config, "filament_map_mode")), FmmManual | FmmNozzleManual)
}

/// src/cli_plate_settings.cpp:262-286 (PartPlate::on_extruder_count_changed and reset_default_filament_map_mode, PartPlate.cpp
/// 4358-4384): the plate on a printer with one extruder, every filament on it.
pub(super) fn without_maps(plate: &crate::format::bbs_3mf::PlateData, config: &mut DynamicPrintConfig) -> crate::format::bbs_3mf::PlateData {
    use crate::config::{ConfigOptionEnum, ConfigOptionInts};
    use crate::print_config::enums::FilamentMapMode;
    let mut plate = plate.clone();
    plate.filament_maps.clear();
    for key in ["filament_map", "filament_nozzle_map", "filament_volume_map"] {
        plate.config.base.erase(key);
    }
    let rack = crate::print_config::config_def::is_single_ext_multi_nozzle(&*config);
    let mode = if rack { FilamentMapMode::FmmAutoForMatch } else { FilamentMapMode::FmmAutoForFlush };
    plate.config.set_key_value("filament_map_mode", Box::new(ConfigOptionEnum::with_value(mode)));
    if let Some(map) = config.opt::<ConfigOptionInts>("filament_map").map(|map| map.values.len()) {
        config.set_key_value("filament_map", Box::new(ConfigOptionInts::from_values(vec![1; map])));
    }
    plate
}

pub(super) fn publish_maps(config: &DynamicPrintConfig, settings: &mut serde_json::Value) -> Result<()> {
    use crate::config::{ConfigBase, ConfigOptionInts};
    settings["filament_map_mode"] = config.opt_serialize("filament_map_mode")?.into();
    for key in [
        "filament_map",
        "filament_map_2",
        "filament_volume_map",
        "filament_nozzle_map",
    ] {
        if let Some(opt) = config.opt::<ConfigOptionInts>(key) {
            settings[key] = opt
                .values
                .iter()
                .map(i32::to_string)
                .collect::<Vec<_>>()
                .into();
        }
    }
    Ok(())
}

/// main.cpp 656–675, 784–879. Only a successfully loaded external integer
/// map carries provenance. The file's value may contain comma-separated
/// strings, integers, or JSON numbers representing exact integers.
pub fn external_nozzle_map(value: &serde_json::Value) -> Option<Vec<i32>> {
    use serde_json::Value;

    fn token(value: &Value) -> Option<String> {
        match value {
            Value::String(text) => Some(text.clone()),
            Value::Number(n) => {
                let number = n.as_f64()?;
                (number >= 0.0 && number <= f64::from(i32::MAX) && number.fract() == 0.0)
                    .then(|| (number as i32).to_string())
            }
            _ => None,
        }
    }
    let text = match value {
        Value::Array(rows) => rows.iter().map(token).collect::<Option<Vec<_>>>()?.join(","),
        _ => token(value)?,
    };
    let slots = text.split_terminator(',').map(|s| {
        let id: i32 = s.trim_matches(|c: char| c.is_ascii_whitespace()).parse().ok()?;
        (id >= 0).then_some(id)
    }).collect::<Option<Vec<_>>>()?;
    (!slots.is_empty()).then_some(slots)
}

/// main.cpp 1023–1107. Invert the distinct physical addresses, preserving
/// both map vectors and the mode until every filament has a valid address.
fn apply_explicit_nozzle_mapping(config: &mut DynamicPrintConfig, explicit: bool) -> bool {
    use crate::config::{ConfigOptionEnum, ConfigOptionInts, ConfigOptionResolver};
    use crate::print_config::enums::FilamentMapMode::{FmmManual, FmmNozzleManual};
    use std::collections::BTreeMap;
    if !explicit || config.option("filament_map_mode").and_then(|o| o.get_int().ok()) == Some(FmmNozzleManual as i32) {
        return false;
    }
    let (Some(map), Some(nozzles), Some(physical), Some(diameters)) = (
        config.opt::<ConfigOptionInts>("filament_map"),
        config.opt::<ConfigOptionInts>("filament_nozzle_map"),
        config.opt::<ConfigOptionInts>("physical_extruder_map"),
        config.option("nozzle_diameter").and_then(|o| o.as_vector_base()),
    ) else { return false; };
    let filaments = map.values.len();
    let extruders = diameters.size();
    if filaments < 2 || extruders < 2 || nozzles.values.len() < filaments || physical.values.len() < extruders {
        return false;
    }
    let logical: BTreeMap<i32, i32> = physical.values[..extruders].iter().enumerate()
        .map(|(index, &address)| (address, index as i32 + 1)).collect();
    if logical.len() != extruders { return false; }
    let Some(derived) = nozzles.values[..filaments].iter().map(|n| logical.get(n).copied())
        .collect::<Option<Vec<_>>>() else { return false; };
    if derived.iter().all(|id| *id == derived[0]) { return false; }
    let rack = config.option("extruder_max_nozzle_count")
        .and_then(|o| o.vector_values_any()?.downcast_ref::<Vec<i32>>())
        .is_some_and(|rows| rows.iter().any(|&count| count > 1));
    let mirror = derived.iter().map(|id| id - 1).collect();
    config.set_key_value("filament_map", Box::new(ConfigOptionInts::from_values(derived)));
    config.set_key_value("filament_map_2", Box::new(ConfigOptionInts::from_values(mirror)));
    config.set_key_value("filament_map_mode", Box::new(ConfigOptionEnum::with_value(if rack { FmmNozzleManual } else { FmmManual })));
    true
}

// main.cpp 10195–10197, 10493–10543. An explicit manual plate wins.
pub(super) fn finish_nozzle_mapping(
    config: &mut DynamicPrintConfig,
    supplied: bool,
    explicit_plate: bool,
    verbose: bool,
) -> Result<bool> {
    use crate::config::ConfigBase;
    if verbose {
        println!("Nozzle-map provenance: explicit config map={}", if supplied { "yes" } else { "no" });
    }
    let derived = !explicit_plate && apply_explicit_nozzle_mapping(config, supplied);
    if verbose {
        let mode = config.opt_serialize("filament_map_mode")?;
        if derived {
            println!("Nozzle-map derivation: filament_map=[{}] mode={mode}", config.opt_serialize("filament_map")?);
        } else {
            println!("Nozzle-map derivation: skipped mode={mode}");
        }
    }
    Ok(derived)
}

/// main.cpp 3767–3985. The model has been scoped to this plate.
pub fn arrange_plate_extruders(
    config: &DynamicPrintConfig,
    model: &crate::model::Model,
    plate_index: i32,
) -> Vec<i32> {
    let features = crate::model::GlobalFeatureFilaments::from_full_config(config);
    let mut used = Vec::new();
    for object in &model.objects {
        if !object.instances.iter().any(|instance| instance.printable) {
            continue;
        }
        for volume in &object.volumes {
            used.extend(volume.get_extruders(object, &features));
        }
        for range in object.layer_config_ranges.values() {
            used.extend(
                [
                    "extruder",
                    "wall_filament",
                    "sparse_infill_filament",
                    "solid_infill_filament",
                ]
                .iter()
                .filter_map(|key| range.option(key)?.get_int().ok())
                .filter(|&id| id > 0),
            );
        }
        let support = object
            .get_config_value(config, "enable_support")
            .and_then(|v| v.get_bool().ok())
            .unwrap_or(false);
        let raft = object
            .get_config_value(config, "raft_layers")
            .and_then(|v| v.get_int().ok())
            .unwrap_or(0);
        if support || raft > 0 {
            for key in ["support_interface_filament", "support_filament"] {
                let id = object
                    .config
                    .option(key)
                    .and_then(|v| v.get_int().ok())
                    .filter(|&id| id != 0)
                    .unwrap_or_else(|| config.opt_int(key));
                if id != 0 {
                    used.push(id);
                }
            }
        }
    }
    // src/cli_arrange_geometry.cpp 342-347 (the front end for 7aff212): tool changes do nothing in multi-diameter mode
    // (PartPlate.cpp 1386, CustomGCode::tool_changes_active).
    let tool_changes_active = !crate::faithful_gate("PIN_7AFF212_CLI") || crate::custom_g_code::tool_changes_active(config);
    if let Some(changes) = model.plates_custom_gcodes.get(&plate_index).filter(|_| tool_changes_active) {
        let count = crate::gcode::wipe_tower::cfg_strings(config, "filament_colour").len() as i32;
        used.extend(
            changes
                .gcodes
                .iter()
                .filter(|g| {
                    g.gcode_type == crate::custom_g_code::Type::ToolChange && g.extruder <= count
                })
                .map(|g| g.extruder),
        );
    }
    used.sort_unstable();
    used.dedup();
    // PartPlate.cpp 1414-1426 expands each mixed slot into its physical filaments.
    if let Some(mixed) = config.opt::<crate::config::ConfigOptionBools>("filament_is_mixed") {
        if crate::filament_mixer::has_any_mixed_filament(&mixed.values) {
            let components =
                crate::gcode::wipe_tower::cfg_strings(config, "filament_mixed_components");
            let slots: Vec<u32> = used
                .iter()
                .filter(|&&id| id >= 1)
                .map(|id| (id - 1) as u32)
                .collect();
            return crate::filament_mixer::expand_mixed_filaments(
                &slots,
                &mixed.values,
                &components,
            )
            .into_iter()
            .map(|slot| slot as i32 + 1)
            .collect();
        }
    }
    used
}

/// src/cli_plate_settings.cpp:154-177 `manual_map_extruders_fit` with cli_nozzle_options.cpp:353-428
/// `manual_map_extruder_refusal`: a manual map that puts a filament of the plate on an extruder it cannot print with.
pub(super) fn check_plate_extruders(config: &DynamicPrintConfig, model: &crate::model::Model, plate_index: i32) -> Result<()> {
    use crate::gcode::wipe_tower::{cfg_floats, cfg_ints, cfg_strings};
    use crate::utils::CLI_FILAMENTS_NOT_SUPPORTED_BY_EXTRUDER;
    let Some(rules) = crate::engine::engine().front_end_filament_map_rules() else { return Ok(()) };
    let refuse = |why: String, code: i32| Err(super::plate_checks::PlateRefusal { code, ..super::plate_checks::PlateRefusal::error(why) }.into());
    if let Some((why, code)) = (rules.plate_refusal)(config, model, plate_index) {
        return refuse(why, code);
    }
    if !is_manual(config) {
        return Ok(());
    }
    let heads = cfg_floats(config, "nozzle_diameter").len().max(1);
    if heads < 2 && !super::cli_nozzle_options::has_nozzle_rack(config, &rules) {
        return Ok(());
    }
    let maps = cfg_ints(config, "filament_map");
    let masks = cfg_ints(config, "filament_printable");
    let types = cfg_strings(config, "filament_type");
    for id in (rules.plate_filaments)(config, model, plate_index) {
        if id < 1 {
            continue;
        }
        let index = (id - 1) as usize;
        let Some(&mask) = masks.get(index) else { continue };
        let fits = |head: i32| head >= 1 && head as usize <= heads;
        let head = match maps.get(index) {
            Some(&head) if fits(head) => head,
            _ if rules.as_print_apply_reads => 1,
            _ => continue,
        };
        if mask.checked_shr((head - 1) as u32).unwrap_or_default() & 1 != 0 {
            continue;
        }
        let suffix = |name: &str| if name.is_empty() { String::new() } else { format!(" ({name})") };
        let kind = suffix(types.get(index).map_or("", String::as_str));
        let side = match (heads, head) {
            (2, 1) => " (left)",
            (2, 2) => " (right)",
            _ => "",
        };
        let printer = suffix(config.opt_string("printer_settings_id"));
        let why = format!("Filament {id}{kind} cannot print with extruder {head}{side} of this printer{printer}, which the filament map names for it. Give it another extruder in --filament-map, or an automatic --filament-map-mode.");
        return refuse(why, CLI_FILAMENTS_NOT_SUPPORTED_BY_EXTRUDER);
    }
    Ok(())
}

#[cfg(test)]
mod explicit_nozzle_mapping_tests {
    use super::*;
    use crate::config::{ConfigBase, ConfigOptionResolver};
    use serde_json::Value;

    #[test]
    fn external_json_map_acceptance_matches_the_native_loader() {
        for line in include_str!("../../tests/data/explicit_nozzle_mapping/loaded.jsonl").lines() {
            let row: Value = serde_json::from_str(line).unwrap();
            let accepted = row["input"].get("filament_nozzle_map").and_then(external_nozzle_map);
            assert_eq!(accepted.is_some(), row["supplied"].as_bool().unwrap(), "{line}");
            assert_eq!(serde_json::to_value(accepted).unwrap(), row["accepted"], "{line}");
        }
    }

    #[test]
    fn physical_nozzle_derivation_matches_the_native_front_end() {
        for line in include_str!("../../tests/data/explicit_nozzle_mapping/derivation.jsonl").lines() {
            let row: Value = serde_json::from_str(line).unwrap();
            let mut cfg = DynamicPrintConfig::new();
            cfg.set_deserialize_strict("filament_map_mode", row["mode"].as_str().unwrap(), false).unwrap();
            for (key, value) in row["input"].as_object().unwrap() {
                cfg.set_deserialize_strict(key, value.as_str().unwrap(), false).unwrap();
            }
            assert_eq!(apply_explicit_nozzle_mapping(&mut cfg, row["explicit"].as_bool().unwrap()),
                       row["applied"].as_bool().unwrap(), "{line}");
            let mut actual = serde_json::Map::new();
            for key in ["filament_map_mode", "filament_map", "filament_map_2", "filament_nozzle_map"] {
                if cfg.option(key).is_some() {
                    actual.insert(key.into(), cfg.opt_serialize(key).unwrap().into());
                }
            }
            assert_eq!(Value::Object(actual), row["result"], "{line}");
        }
    }
}
