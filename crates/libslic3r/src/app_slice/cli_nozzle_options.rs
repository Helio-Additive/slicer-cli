//! src/cli_nozzle_options.cpp: the nozzles the command line describes, and those of a project on another printer.

use super::DynamicPrintConfig;
use crate::config::{CfgResult, ConfigBase, ConfigOption, ConfigOptionResolver, ConfigOptionStrings};
use crate::preset_bundle::{per_slot_nozzle_options_consistent, sync_per_slot_nozzle_options_from_full_stat, ExtruderFullStat};
use crate::print_config::config_def::{get_default_nozzle_volume_type, get_nozzle_volume_type_string, multi_nozzle_diameter_mode_enabled, nozzle_variant_exists};
use crate::print_config::enums::{FilamentMapMode, NozzleVolumeType};
use crate::utils::format_diameter_to_str_default as format_diameter_to_str;
use std::collections::BTreeMap;

pub(super) fn values<T: Clone + 'static>(config: &DynamicPrintConfig, key: &str) -> Vec<T> {
    config.option(key).and_then(|opt| opt.vector_values_any()?.downcast_ref::<Vec<T>>().cloned()).unwrap_or_default()
}

/// src/cli_nozzle_options.cpp:39-51 `has_nozzle_rack`
pub(super) fn has_nozzle_rack(config: &DynamicPrintConfig, rules: &super::cli_filament_map::FilamentMapRules) -> bool {
    values::<i32>(config, "extruder_max_nozzle_count").iter().any(|&count| count > 1 && !(rules.as_print_apply_reads && count == i32::MAX))
}

/// The per-slot nozzle lists given as flags without describing a whole rack: the flags come over the plate's settings again after the
/// lists were made from the counts of the printer (src/cli_plate_settings.cpp `apply_plate_settings`).
pub(super) fn lay_slot_flags_again(overrides: Option<&super::SliceOverrides<'_>>, config: &mut DynamicPrintConfig, settings: &mut serde_json::Value) -> CfgResult<()> {
    let flags = overrides.map(|given| given.values);
    if CommandLineRack::of(flags, config).is_some() {
        return Ok(());
    }
    for key in ["extruder_nozzle_count", "extruder_nozzle_volume_type", "extruder_nozzle_diameter", "extruder_nozzle_slot"] {
        if let Some(text) = flags.and_then(|flags| flags.get(key)) {
            config.set_deserialize_strict(key, text, false)?;
            settings[key] = super::setting_of_flag(key, text);
        }
    }
    Ok(())
}

/// The nozzle rack of `--extruder-nozzle-count` and `--extruder-nozzle-volume-type`: the lists as the run takes them.
pub(super) struct CommandLineRack {
    counts: Vec<i32>,
    volume_types: Vec<i32>,
    diameters: Vec<f64>,
    slot_given: bool,
    ams_nozzle_given: bool,
}

impl CommandLineRack {
    /// The rack of a run without `--estimate-mode`, or whose flags have what it adds.
    pub(super) fn of(flags: Option<&BTreeMap<String, String>>, config: &DynamicPrintConfig) -> Option<Self> {
        Self::of_run(flags, config, false)
    }

    /// src/cli_nozzle_options.cpp:87-197 `command_line_nozzle_rack`; `config` has the flags over it.
    pub(super) fn of_run(flags: Option<&BTreeMap<String, String>>, config: &DynamicPrintConfig, estimate_mode: bool) -> Option<Self> {
        let given = |key: &str| flags.is_some_and(|flags| flags.contains_key(key));
        if !crate::engine::engine().front_end_filament_map_rules()?.rack_from_flags || !given("extruder_nozzle_count") || !given("extruder_nozzle_volume_type") {
            return None;
        }
        let mut of_flags = DynamicPrintConfig::new();
        for key in ["extruder_nozzle_count", "extruder_nozzle_volume_type", "extruder_nozzle_diameter"] {
            if let Some(text) = flags.and_then(|flags| flags.get(key)) {
                of_flags.set_deserialize_strict(key, text, false).ok()?;
            }
        }
        let mut counts = values::<i32>(&of_flags, "extruder_nozzle_count");
        let mut volume_types = values::<i32>(&of_flags, "extruder_nozzle_volume_type");
        // The nozzles' diameters: the command line's, else the printer's own on every slot (7107-7116).
        let mut diameters = if of_flags.has("extruder_nozzle_diameter") {
            values::<f64>(&of_flags, "extruder_nozzle_diameter")
        } else {
            vec![values::<f64>(config, "nozzle_diameter").first().copied().unwrap_or(0.4); volume_types.len()]
        };
        if estimate_mode && !of_flags.has("extruder_nozzle_diameter") && multi_nozzle_diameter_mode_enabled(config) {
            add_nozzles_of_filament_maps(config, &mut volume_types, &mut diameters);
        }
        // An extruder given 0 nozzles gets one Standard nozzle of a diameter the list does not hold yet (7117-7150).
        let extruders = values::<f64>(config, "nozzle_diameter").len().max(1);
        let mut insert_at = 0;
        for count in counts.iter_mut().take(extruders) {
            if *count > 0 {
                insert_at += *count as usize;
                continue;
            }
            *count = 1;
            let candidates = [0.2, 0.4, 0.6, 0.8];
            let unused = candidates.into_iter().find(|candidate| diameters.iter().all(|held| (held - candidate).abs() >= 1e-3));
            volume_types.insert(insert_at.min(volume_types.len()), NozzleVolumeType::NvtStandard as i32);
            diameters.insert(insert_at.min(diameters.len()), unused.unwrap_or(candidates[0]));
            insert_at += 1;
        }
        Some(Self { counts, volume_types, diameters, slot_given: given("extruder_nozzle_slot"), ams_nozzle_given: given("ams_nozzle_idx") })
    }

    /// How many nozzles of each flow type each extruder holds. A list shorter than the counts state ends the count.
    pub(super) fn stats(&self, extruders: usize) -> Vec<BTreeMap<NozzleVolumeType, i32>> {
        let mut stats = vec![BTreeMap::new(); extruders];
        let mut nozzles = self.volume_types.iter();
        for (of_extruder, count) in stats.iter_mut().zip(&self.counts) {
            for kind in nozzles.by_ref().take((*count).max(0) as usize) {
                *of_extruder.entry(NozzleVolumeType::from_i32(*kind)).or_insert(0) += 1;
            }
        }
        stats
    }

    /// The lists as flags: with `--estimate-mode` the plate's settings get them laid over once more (BambuStudio.cpp 7633-7638 at 7aff212).
    pub(super) fn as_flags(&self) -> [(String, Option<String>); 3] {
        let list = |values: Vec<String>| Some(values.join(","));
        [
            ("extruder_nozzle_count".to_owned(), list(self.counts.iter().map(i32::to_string).collect())),
            (
                "extruder_nozzle_volume_type".to_owned(),
                list(self.volume_types.iter().map(|kind| get_nozzle_volume_type_string(NozzleVolumeType::from_i32(*kind))).collect()),
            ),
            ("extruder_nozzle_diameter".to_owned(), list(self.diameters.iter().map(f64::to_string).collect())),
        ]
    }

    /// The lists in the settings, over the flags as typed. The input's slots go: the command line's types are slots 0 and on,
    /// the ones `ams_nozzle_idx` counts in, and no AMS nozzle is named unless the command line does (7164-7169).
    pub(super) fn lay(&self, config: &mut DynamicPrintConfig, settings: &mut serde_json::Value) -> CfgResult<()> {
        let mut lay = |key: &str, set: &dyn Fn(&mut dyn std::any::Any)| -> CfgResult<()> {
            let Some(option) = config.option_mut(key, true)? else { return Ok(()) };
            if let Some(list) = option.vector_values_any_mut() {
                set(list);
            }
            settings[key] = option.as_vector_base().map_or(Ok(Vec::new()), |list| list.vserialize())?.into();
            Ok(())
        };
        fn put<T: Clone + 'static>(values: &[T]) -> impl Fn(&mut dyn std::any::Any) + '_ {
            move |list| {
                if let Some(list) = list.downcast_mut::<Vec<T>>() {
                    *list = values.to_vec();
                }
            }
        }
        lay("extruder_nozzle_count", &put(&self.counts))?;
        lay("extruder_nozzle_volume_type", &put(&self.volume_types))?;
        lay("extruder_nozzle_diameter", &put(&self.diameters))?;
        if !self.slot_given {
            lay("extruder_nozzle_slot", &put::<i32>(&[]))?;
        }
        if !self.ams_nozzle_given {
            lay("ams_nozzle_idx", &put(&[-1]))?;
        }
        Ok(())
    }
}

/// src/cli_nozzle_options.cpp:103-140: `--estimate-mode` in multi-diameter mode: each diameter and flow type the filament maps select gets a
/// nozzle of its own, written from the end of the rack (BambuStudio.cpp 7541-7576 at 7aff212).
fn add_nozzles_of_filament_maps(config: &DynamicPrintConfig, volume_types: &mut [i32], diameters: &mut [f64]) {
    let volumes = values::<i32>(config, "filament_volume_map");
    let mut write_at = diameters.len();
    for (slot, raw) in values::<String>(config, "filament_diameter_map").iter().enumerate() {
        if raw.is_empty() || raw.contains(';') {
            continue;
        }
        let diameter = crate::geometry::geometry::c_atof(raw);
        if diameter <= 0. {
            continue;
        }
        let volume = volumes.get(slot).copied().filter(|&kind| kind >= 0 && kind != NozzleVolumeType::NvtHybrid as i32);
        let volume = volume.unwrap_or(NozzleVolumeType::NvtStandard as i32);
        let present = diameters.iter().zip(&*volume_types).any(|(held, kind)| (held - diameter).abs() < 1e-3 && *kind == volume);
        if present || write_at == 0 {
            continue;
        }
        write_at -= 1;
        diameters[write_at] = diameter;
        if let Some(kind) = volume_types.get_mut(write_at) {
            *kind = volume;
        }
    }
}

/// src/cli_nozzle_options.cpp:62-85 `estimate_mode_nozzle_settings`: `--estimate-mode` slices with the automatic grouping and a full Standard
/// rack (BambuStudio.cpp 4441-4474 at v02.09.01.70). The flags it adds to those of the run, or why the run is refused.
pub(super) fn estimate_mode_nozzle_settings(flags: Option<&BTreeMap<String, String>>, config: &DynamicPrintConfig) -> Result<BTreeMap<String, String>, String> {
    let extruders = values::<f64>(config, "nozzle_diameter").len().max(1);
    let max_counts = values::<i32>(config, "extruder_max_nozzle_count");
    let rack = max_counts.iter().any(|&count| count > 1);
    let several = extruders > 1 || rack;
    let mut added = BTreeMap::new();
    if let Some(mode) = flags.and_then(|flags| flags.get("filament_map_mode")) {
        let mut given = DynamicPrintConfig::new();
        let read = given.set_deserialize_strict("filament_map_mode", mode, false).is_ok();
        if !read || given.option("filament_map_mode").and_then(|mode| mode.get_int().ok()) != Some(FilamentMapMode::FmmAutoForFlush as i32) {
            return Err("--estimate-mode slices with the Auto For Flush filament grouping only; drop --filament-map-mode or give \"Auto For Flush\".".to_owned());
        }
    } else if several {
        added.insert("filament_map_mode".to_owned(), "Auto For Flush".to_owned());
    }
    let standard = |count: usize| vec!["Standard"; count].join(",");
    if several {
        added.insert("nozzle_volume_type".to_owned(), standard(extruders));
    }
    if rack {
        added.insert("extruder_nozzle_count".to_owned(), max_counts.iter().map(i32::to_string).collect::<Vec<_>>().join(","));
        let nozzles = max_counts.iter().map(|&count| count.max(1) as usize).sum();
        added.insert("extruder_nozzle_volume_type".to_owned(), standard(nozzles));
    }
    Ok(added)
}

/// src/cli_nozzle_options.cpp:200-216 `sync_ams_count_with_command_line`: `--estimate-mode` or an index below 0 gives no AMS, an index of a
/// nozzle one AMS of four slots; without the flags the input's count stands.
pub(super) fn sync_ams_count_with_command_line(
    flags: Option<&BTreeMap<String, String>>, config: &mut DynamicPrintConfig, settings: &mut serde_json::Value, estimate_mode: bool,
) {
    if !estimate_mode && !flags.is_some_and(|flags| flags.contains_key("ams_nozzle_idx")) || !crate::print_config::config_def::is_single_ext_multi_nozzle(&*config) {
        return;
    }
    let no_ams = estimate_mode || values::<i32>(config, "ams_nozzle_idx").first().copied().unwrap_or(-1) < 0;
    let count = vec![if no_ams { "1#0|4#0" } else { "1#0|4#1" }.to_owned(); values::<f64>(config, "nozzle_diameter").len().max(1)];
    settings["extruder_ams_count"] = count.clone().into();
    config.set_key_value("extruder_ams_count", Box::new(ConfigOptionStrings::from_values(count)));
}

/// src/cli_nozzle_options.cpp:408-507 `fit_project_nozzles_to_printer`: a project moved to another printer keeps its nozzles only
/// on the same printer model and where they hold the printer's diameter; the other extruders take the printer's default nozzles.
/// Whether something changed.
pub(super) fn fit_project_nozzles_to_printer(config: &mut DynamicPrintConfig, project_printer_model: &str) -> CfgResult<bool> {
    if !per_slot_nozzle_options_consistent(config) || !config.has("printer_variant") {
        return Ok(false);
    }
    let extruder_count = if config.has("nozzle_diameter") { values::<f64>(config, "nozzle_diameter").len() } else { 1 };
    // read_selected_printer: the diameter, each extruder's slot count and whether an extruder has a rack.
    let diameter = format_diameter_to_str(crate::locales_utils::string_to_double_decimal_point(&config.opt_string("printer_variant")).0);
    let max_counts = values::<i32>(config, "extruder_max_nozzle_count");
    // The nil of a nullable list of numbers is the largest one.
    let slot_count_of = |eid: usize| max_counts.get(eid).copied().filter(|&count| count > 0 && count != i32::MAX).unwrap_or(1) as usize;
    let slot_counts: Vec<usize> = (0..extruder_count).map(slot_count_of).collect();
    let has_rack = slot_counts.iter().any(|&count| count > 1);

    // The file's slots per extruder: extruder_nozzle_count nozzles each, in order, at the slot extruder_nozzle_slot names
    // (read_per_slot_keys, NozzleInventory.cpp 161-187). They count only on the printer model they were saved for, with its number
    // of extruders (top_layer, 461-471).
    let counts = values::<i32>(config, "extruder_nozzle_count");
    let types = values::<i32>(config, "extruder_nozzle_volume_type");
    let sizes = values::<f64>(config, "extruder_nozzle_diameter");
    let slots = values::<i32>(config, "extruder_nozzle_slot");
    let file_counts = (project_printer_model.is_empty() || project_printer_model == config.opt_string("printer_model")) && counts.len() == extruder_count;
    // Diameter and volume type; empty when there is no nozzle.
    type Slot = (String, String);
    let mut file: Vec<Vec<Slot>> = vec![Vec::new(); extruder_count];
    if file_counts {
        let (mut nozzle, mut offset) = (0, 0);
        for (eid, own) in file.iter_mut().enumerate() {
            let slot_count = counts[eid].max(slot_counts[eid] as i32);
            own.resize(slot_count as usize, Slot::default());
            for i in 0..counts[eid] {
                let mut at = slots[nozzle] - offset;
                if at < 0 || at >= slot_count {
                    at = i;
                }
                own[at as usize] = (format_diameter_to_str(sizes[nozzle]), get_nozzle_volume_type_string(NozzleVolumeType::from_i32(types[nozzle])));
                nozzle += 1;
            }
            offset += slot_count;
        }
    }

    // holds_selected_diameter, then resolve(): the file's slots cut or padded to the printer's (fit_slot_count), or the printer's
    // defaults (uniform_slots) with a type the diameter is not made in replaced by Standard (drop_unmade_volume_types).
    let mut changed = false;
    let mut full_stat = Vec::new();
    for (eid, own) in file.into_iter().enumerate() {
        let holds = if has_rack { own.iter().any(|slot| !slot.1.is_empty()) } else { own.iter().any(|slot| slot.0 == diameter) };
        let mut result = own;
        changed |= result.len() != slot_counts[eid];
        result.resize(slot_counts[eid], Slot::default());
        if !holds {
            changed = true;
            result = (0..slot_counts[eid])
                .map(|slot| {
                    let mut volume_type = get_default_nozzle_volume_type(config, eid as i32, slot as i32);
                    if !nozzle_variant_exists(&diameter, volume_type) {
                        volume_type = NozzleVolumeType::NvtStandard;
                    }
                    (diameter.clone(), get_nozzle_volume_type_string(volume_type))
                })
                .collect();
        }
        full_stat.push(result);
    }
    if changed {
        sync_per_slot_nozzle_options_from_full_stat(config, &ExtruderFullStat::new(full_stat))?;
    }
    Ok(changed)
}
