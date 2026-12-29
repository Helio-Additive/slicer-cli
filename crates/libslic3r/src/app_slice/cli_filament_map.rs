//! `--filament-map`, `--filament-map-mode`, `--filament-volume-map` and `--filament-nozzle-map`: src/cli_filament_map.cpp, the
//! manual modes of src/cli_nozzle_options.cpp and what src/cli_plate_settings.cpp does with them. The engine's own arms are in
//! [`FilamentMapRules`].

use super::cli_nozzle_options::{has_nozzle_rack, values};
use super::plate_checks::PlateRefusal;
use super::run_exports::PlateMaps;
use super::{emit_event, DynamicPrintConfig, SliceOverrides};
use crate::config::{CfgResult, ConfigBase, ConfigOptionEnum, ConfigOptionInts, ConfigOptionResolver};
use crate::model::Model;
use crate::print_config::config_def;
use crate::print_config::enums::{FilamentMapMode, NozzleVolumeType};
use anyhow::Result;
use serde_json::json;

/// What an engine's command line does its own way with the filament map.
#[derive(Clone, Copy)]
pub struct FilamentMapRules {
    /// src/cli_filament_map.cpp:41-51: the engine groups the filaments on a Bambu Lab printer with several extruders only.
    pub bambu_lab_printers_only: bool,
    /// The command line describes the nozzle rack (src/cli_nozzle_options.cpp:61-262), and a manual map on a printer with one
    /// extruder and a rack is the grouping of the app's dialog.
    pub rack_from_flags: bool,
    /// The maps are read as Print::apply reads them: a nozzle the printer does not have is nozzle 1, an unset count is no rack,
    /// and a short list of flow types takes the printer's defaults (src/cli_nozzle_options.cpp:41-46, 304-331, 382-393).
    pub as_print_apply_reads: bool,
    /// The plate's own map applies in Manual mode, and the run says so (src/cli_plate_settings.cpp:460-498).
    pub plate_map_is_reported: bool,
    /// src/cli_arrange_geometry.cpp:369-402 `arrange_plate_extruders`, of the plate at an index
    pub plate_filaments: fn(&DynamicPrintConfig, &Model, i32) -> Vec<i32>,
    /// The engine's own refusals of the plate's filaments (src/cli_plate_settings.cpp:121-176), with their code
    pub plate_refusal: fn(&DynamicPrintConfig, &Model, i32) -> Option<(String, i32)>,
}

/// The settings of the step as the flags give them.
const FLAG_KEYS: [&str; 7] = [
    "filament_map_mode", "filament_map", "filament_volume_map", "filament_nozzle_map", "extruder_nozzle_count", "extruder_nozzle_volume_type",
    "extruder_nozzle_diameter",
];

/// Whether `--filament-map` or its mode settled the map (`FilamentMapFlag`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum FilamentMapFlag {
    NotGiven,
    Applied,
    /// The mode is set and the plate's own map still applies.
    ModeOnly,
}

/// src/cli_nozzle_options.cpp:19-27 `sanitized_filament_map`: -1, the official placeholder, takes the first other value.
pub(super) fn sanitized_filament_map(mut map: Vec<i32>) -> Vec<i32> {
    let default = map.iter().copied().find(|v| *v != -1).unwrap_or(1);
    for v in map.iter_mut().filter(|v| **v == -1) {
        *v = default;
    }
    map
}

/// " (name)" of the printer's preset, or nothing.
fn printer_name(config: &DynamicPrintConfig) -> String {
    let name = config.option("printer_settings_id").and_then(|opt| opt.single_value_any()?.downcast_ref::<String>().cloned()).unwrap_or_default();
    if name.is_empty() { name } else { format!(" ({name})") }
}

fn extruder_count(config: &DynamicPrintConfig) -> usize {
    config.option("nozzle_diameter").and_then(|opt| opt.as_vector_base()).map_or(1, |nozzles| nozzles.size().max(1))
}

fn plural(count: usize, word: &str) -> String {
    format!("{count} {word}{}", if count == 1 { "" } else { "s" })
}

/// src/cli_filament_map.cpp:15-85 `filament_map_flag_refusal`
fn filament_map_flag_refusal(map: &[i32], config: &DynamicPrintConfig, project_filaments: usize, rules: &FilamentMapRules) -> Option<String> {
    let extruders = extruder_count(config);
    let printer = printer_name(config);
    if rules.bambu_lab_printers_only && extruders >= 2 && !config.opt_string("printer_model").starts_with("Bambu Lab") {
        return Some(format!(
            "--filament-map chooses between a Bambu Lab printer's left and right extruder; on this printer{printer} every filament has its own \
             extruder (filament 1 prints with extruder 1, and so on), so there is nothing to choose. Drop the flag to slice."
        ));
    }
    let filaments = project_filaments.max(1);
    // `vserialize` and `std::atoi`: an unset count is the word nil, which is no number.
    let nozzle_rack = values::<i32>(config, "extruder_max_nozzle_count").iter().any(|&count| count > 1 && count != i32::MAX);
    let gives = || format!("--filament-map gives {} but the project has {}", plural(map.len(), "value"), plural(filaments, "filament"));
    if extruders < 2 && nozzle_rack {
        if map.iter().any(|extruder| *extruder != 1) {
            return Some(format!(
                "--filament-map with --filament-nozzle-map: this printer{printer} has one extruder, so every --filament-map value is 1 and \
                 --filament-nozzle-map names each filament's nozzle."
            ));
        }
        return (map.len() != filaments).then(|| format!("{}: give 1 for every filament, in filament order.", gives()));
    }
    if extruders < 2 {
        return Some(format!(
            "--filament-map chooses which nozzle each filament prints with on a two-nozzle printer (such as the H2D or H2C); this printer{printer} \
             has one nozzle. Drop the flag to slice."
        ));
    }
    if map.len() != filaments {
        return Some(format!(
            "{}: give one nozzle per filament, in filament order (1 = left, 2 = right), e.g. --filament-map {}.",
            gives(),
            if filaments == 1 { "1" } else { "1,2" }
        ));
    }
    let (i, extruder) = map.iter().enumerate().find(|(_, extruder)| **extruder < 1 || **extruder > extruders as i32)?;
    Some(format!(
        "--filament-map gives nozzle {extruder} for filament {}, but this printer{printer} has nozzles 1 to {extruders} (1 = left, 2 = right).",
        i + 1
    ))
}

/// src/cli_nozzle_options.cpp:203-212 `quality_mode_refusal`
fn quality_mode_refusal(config: &DynamicPrintConfig) -> Option<String> {
    let types = values::<i32>(config, "extruder_type");
    if types.iter().any(|kind| *kind != types[0]) {
        return None;
    }
    Some(format!(
        "--filament-map-mode \"Auto For Quality\" groups the filaments by the difference between a printer's extruders; this printer{} has no two \
         extruders of different types. Give \"Auto For Flush\" or \"Auto For Match\".",
        printer_name(config)
    ))
}

/// src/cli_nozzle_options.cpp:214-258 `rack_group_maps`: the grouping of the app's dialog on a printer with one extruder and a
/// nozzle rack, as each filament's nozzle; `map` becomes extruder 1 for every filament.
fn rack_group_maps(map: &mut [i32], config: &DynamicPrintConfig, project_filaments: usize) -> std::result::Result<Vec<i32>, String> {
    let printer = printer_name(config);
    let filaments = project_filaments.max(1);
    if map.len() != filaments {
        return Err(format!(
            "--filament-map gives {} but the project has {}: give one value per filament, in filament order.",
            plural(map.len(), "value"),
            plural(filaments, "filament")
        ));
    }
    if let Some((i, group)) = map.iter().enumerate().find(|(_, group)| !matches!(group, 1 | 2)) {
        return Err(format!(
            "--filament-map gives {group} for filament {}, but this printer{printer} has one extruder with a nozzle rack: give 1 for the nozzle the \
             AMS feeds or 2 for the fixed nozzles, as Bambu Studio's filament grouping does. The engine picks the fixed nozzle; --filament-map-mode \
             \"Nozzle Manual\" with --filament-nozzle-map names it.",
            i + 1
        ));
    }
    // The nozzle the AMS feeds, as the engine reads it: none without an AMS.
    let ams_idx = config_def::get_effective_ams_nozzle_idx(config);
    if ams_idx < 0 {
        if let Some(i) = map.iter().position(|group| *group == 1) {
            return Err(format!(
                "--filament-map gives 1 (the nozzle the AMS feeds) for filament {}, but the settings state no AMS on this printer{printer}: every \
                 nozzle is a fixed nozzle. Give --ams-nozzle-idx with the rack nozzle the AMS feeds (0 is the first), or 2 for every filament.",
                i + 1
            ));
        }
    }
    let total_nozzles = values::<i32>(config, "extruder_max_nozzle_count").first().copied().unwrap_or(0);
    let fixed = (0..total_nozzles).find(|nozzle| *nozzle != ams_idx).unwrap_or(0);
    let nozzle_map = map.iter().map(|group| if ams_idx < 0 { 0 } else if *group == 1 { ams_idx } else { fixed }).collect();
    map.fill(1);
    Ok(nozzle_map)
}

/// src/cli_nozzle_options.cpp:265-351 `manual_mode_nozzle_maps`: what a manual mode needs on a printer with a nozzle rack.
fn manual_mode_nozzle_maps(
    extra: &mut DynamicPrintConfig, config: &DynamicPrintConfig, mode: FilamentMapMode, filament_count: usize, one_plate: bool, rules: &FilamentMapRules,
) -> CfgResult<Option<String>> {
    let support_multi_nozzle = has_nozzle_rack(config, rules);
    if !support_multi_nozzle && mode == FilamentMapMode::FmmNozzleManual {
        return Ok(Some(format!(
            "--filament-map-mode \"Nozzle Manual\" names the nozzle of a nozzle rack for each filament; this printer{} has no nozzle rack. Give \
             \"Manual\" with --filament-map.",
            printer_name(config)
        )));
    }
    if !support_multi_nozzle || !one_plate {
        return Ok(None);
    }
    if mode == FilamentMapMode::FmmNozzleManual {
        let needed = ["filament_map", "filament_volume_map", "filament_nozzle_map", "extruder_nozzle_count", "extruder_nozzle_volume_type"];
        let needed = if rules.rack_from_flags { &needed[..] } else { &needed[..3] };
        let missing: Vec<String> = needed.iter().filter(|key| !extra.has(key)).map(|key| format!("--{}", key.replace('_', "-"))).collect();
        if !missing.is_empty() {
            return Ok(Some(format!(
                "--filament-map-mode \"Nozzle Manual\" needs the rack and every filament's place in it: {} {} not given.",
                missing.join(", "),
                if missing.len() == 1 { "is" } else { "are" }
            )));
        }
    }
    if mode == FilamentMapMode::FmmManual && extra.has("filament_map") {
        // Each filament prints with its extruder's flow type; an extruder whose rack mixes types leaves the filament's own value.
        let mut nozzle_volume_type = values::<i32>(config, "nozzle_volume_type");
        if rules.as_print_apply_reads {
            if nozzle_volume_type.is_empty() {
                nozzle_volume_type = values(config, "default_nozzle_volume_type");
            }
            if let Some(&first) = nozzle_volume_type.first() {
                nozzle_volume_type.resize(nozzle_volume_type.len().max(extruder_count(config)), first);
            }
        }
        let stats = config_def::get_extruder_nozzle_stats(&values::<String>(config, "extruder_nozzle_stats"));
        let mut volume_maps = values::<i32>(extra, "filament_volume_map");
        volume_maps.resize(filament_count, NozzleVolumeType::NvtStandard as i32);
        for (volume, extruder) in volume_maps.iter_mut().zip(values::<i32>(extra, "filament_map")) {
            let mut e = extruder - 1;
            if rules.as_print_apply_reads && (e < 0 || e as usize >= extruder_count(config)) {
                e = 0;
            }
            let Ok(e) = usize::try_from(e) else { continue };
            let hybrid = stats.get(e).is_some_and(|of_extruder| of_extruder.len() > 1);
            let kind = nozzle_volume_type.get(e).copied().unwrap_or(NozzleVolumeType::NvtStandard as i32);
            if !hybrid && kind != NozzleVolumeType::NvtHybrid as i32 {
                *volume = kind;
            }
        }
        extra.set_key_value("filament_volume_map", Box::new(ConfigOptionInts::from_values(volume_maps)));
    }
    Ok(None)
}

fn take_map(config: &mut DynamicPrintConfig, value: &mut serde_json::Value, key: &str, map: &[i32]) {
    config.set_key_value(key, Box::new(ConfigOptionInts::from_values(map.to_vec())));
    value[key] = map.iter().map(i32::to_string).collect::<Vec<_>>().into();
}

/// `FilamentMapFlagStep` (src/cli_filament_map.hpp)
pub(super) struct FilamentMapFlagStep {
    pub flag: FilamentMapFlag,
    /// What the exported project states of it.
    pub maps: PlateMaps,
    /// `--filament-map`, as the step normalised it.
    map: Option<Vec<i32>>,
    message: String,
}

impl FilamentMapFlagStep {
    /// The volume and nozzle maps of `extra` alone (src/cli_plate_settings.cpp:59-64).
    fn not_given(extra: &DynamicPrintConfig) -> Self {
        let of_flags = ["filament_volume_map", "filament_nozzle_map"].into_iter().filter(|key| extra.has(key)).map(|key| (key.to_owned(), values(extra, key))).collect();
        Self { flag: FilamentMapFlag::NotGiven, maps: PlateMaps { of_flags, ..Default::default() }, map: None, message: String::new() }
    }
}

/// src/cli_filament_map.cpp:88-177 `filament_map_flag_step`: the mode and the map of the command line win over the plate's and the
/// project's. A map without a mode means Manual. `one_plate`: the run is not `--slice 0`.
pub(super) fn filament_map_flag_step(overrides: Option<&SliceOverrides<'_>>, config: &DynamicPrintConfig, one_plate: bool) -> Result<FilamentMapFlagStep> {
    let mut extra = DynamicPrintConfig::new();
    let (Some(rules), Some(given)) = (crate::engine::engine().front_end_filament_map_rules(), overrides) else { return Ok(FilamentMapFlagStep::not_given(&extra)) };
    for key in FLAG_KEYS {
        if let Some(text) = given.values.get(key) {
            extra.set_deserialize_strict(key, text, false)?;
        }
    }
    if !extra.has("filament_map_mode") && !extra.has("filament_map") {
        return Ok(FilamentMapFlagStep::not_given(&extra));
    }
    let refuse = |why: String| -> Result<FilamentMapFlagStep> { Err(PlateRefusal::error(why).into()) };
    let project_filaments = crate::g_code::front_end_project_filament_count(config);
    let mode = extra.option("filament_map_mode").and_then(|opt| opt.get_int().ok()).map_or(FilamentMapMode::FmmManual, FilamentMapMode::from_i32);
    let manual = matches!(mode, FilamentMapMode::FmmManual | FilamentMapMode::FmmNozzleManual);
    if rules.rack_from_flags && mode == FilamentMapMode::FmmAutoForQuality {
        if let Some(why) = quality_mode_refusal(config) {
            return refuse(why);
        }
    }
    let mut map = extra.has("filament_map").then(|| sanitized_filament_map(values(&extra, "filament_map")));
    let mut rack_groups = false;
    if let Some(map) = &mut map {
        if rules.rack_from_flags && mode == FilamentMapMode::FmmManual && config_def::is_single_ext_multi_nozzle(config) && !extra.has("filament_nozzle_map") {
            match rack_group_maps(map, config, project_filaments) {
                Ok(nozzles) => extra.set_key_value("filament_nozzle_map", Box::new(ConfigOptionInts::from_values(nozzles))),
                Err(why) => return refuse(why),
            };
            rack_groups = true;
        } else if manual {
            if let Some(why) = filament_map_flag_refusal(map, config, project_filaments, &rules) {
                return refuse(why);
            }
        } else if map.iter().any(|extruder| *extruder < 1) {
            return refuse("--filament-map values start at 1 (1 = left, 2 = right); a value below 1 names no nozzle.".to_owned());
        }
        extra.set_key_value("filament_map", Box::new(ConfigOptionInts::from_values(map.clone())));
    }
    if manual {
        if let Some(why) = manual_mode_nozzle_maps(&mut extra, config, mode, project_filaments.max(1), one_plate, &rules)? {
            return refuse(why);
        }
    }
    extra.set_key_value("filament_map_mode", Box::new(ConfigOptionEnum::with_value(mode)));
    let mut step = FilamentMapFlagStep::not_given(&extra);
    step.maps.mode = extra.opt_serialize("filament_map_mode")?;
    let mode_name = &step.maps.mode;
    let Some(map) = map else {
        step.flag = FilamentMapFlag::ModeOnly;
        step.message = format!("--filament-map-mode sets the filament grouping mode to {mode_name}");
        return Ok(step);
    };
    step.flag = FilamentMapFlag::Applied;
    step.message = if rack_groups {
        "--filament-map sets each filament's nozzle group (1 = the nozzle the AMS feeds, 2 = the fixed nozzles) in Manual mode; filament_map itself \
         is 1 for every filament"
            .to_owned()
    } else if manual {
        format!("--filament-map sets each filament's nozzle (1 = left, 2 = right) in {mode_name} mode")
    } else {
        format!("--filament-map is given with the automatic mode {mode_name}: the engine groups the filaments itself")
    };
    if manual {
        step.maps.filament_map.clone_from(&map);
    }
    step.map = Some(map);
    Ok(step)
}

/// src/cli_plate_settings.cpp:52-116 `apply_filament_map_flag`: what the step decided goes into the settings of the plate. The flags
/// come over the plate's own settings once more, as the step left them.
pub(super) fn apply_filament_map_flag(
    overrides: Option<&SliceOverrides<'_>>, config: &mut DynamicPrintConfig, value: &mut serde_json::Value, one_plate: bool, plate_id: i32,
) -> Result<FilamentMapFlagStep> {
    let step = filament_map_flag_step(overrides, config, one_plate)?;
    if step.flag == FilamentMapFlag::NotGiven {
        return Ok(step);
    }
    let mode_name = &step.maps.mode;
    config.set_deserialize_strict("filament_map_mode", mode_name, false)?;
    value["filament_map_mode"] = mode_name.as_str().into();
    if let Some(map) = &step.map {
        take_map(config, value, "filament_map", map);
    }
    for (key, map) in &step.maps.of_flags {
        take_map(config, value, key, map);
    }
    let mut event = json!({"event": "config_normalized", "tag": "FilamentMapModeFromCommandLine", "plate_id": plate_id, "filament_map_mode": mode_name,
        "message": step.message});
    if let Some(map) = &step.map {
        event["tag"] = "FilamentMapFromCommandLine".into();
        event["filament_map"] = map.as_slice().into();
    }
    emit_event(&event);
    Ok(step)
}

/// src/cli_plate_settings.cpp:471-498: the map keys of the plate, in an engine whose print groups the filaments itself. `flag`:
/// what the command line gave.
pub(super) fn apply_reported_plate_map(
    plate: &crate::format::bbs_3mf::PlateData, plate_id: i32, flag: FilamentMapFlag, config: &mut DynamicPrintConfig, value: &mut serde_json::Value,
) -> Result<()> {
    if flag == FilamentMapFlag::Applied {
        return Ok(());
    }
    let mode_of = |config: &DynamicPrintConfig| config.option("filament_map_mode").and_then(|opt| opt.get_int().ok()).map(FilamentMapMode::from_i32);
    let mut real_mode = mode_of(config).unwrap_or(FilamentMapMode::FmmAutoForFlush);
    if let Some(plate_mode) = mode_of(&plate.config).filter(|mode| flag == FilamentMapFlag::NotGiven && *mode != FilamentMapMode::FmmDefault) {
        real_mode = plate_mode;
        config.set_key_value("filament_map_mode", Box::new(ConfigOptionEnum::with_value(real_mode)));
        value["filament_map_mode"] = config.opt_serialize("filament_map_mode")?.into();
    }
    if real_mode != FilamentMapMode::FmmManual || plate.filament_maps.is_empty() {
        return Ok(());
    }
    take_map(config, value, "filament_map", &plate.filament_maps);
    let volumes = values::<i32>(&plate.config, "filament_volume_map");
    if volumes.len() == plate.filament_maps.len() {
        take_map(config, value, "filament_volume_map", &volumes);
    }
    emit_event(&json!({"event": "config_normalized", "tag": "PlateFilamentMapApplied", "plate_id": plate_id, "filament_map": plate.filament_maps,
        "message": format!("Plate {plate_id} is in Manual mode: its own filament map applies")}));
    Ok(())
}
