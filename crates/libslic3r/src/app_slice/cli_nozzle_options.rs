//! src/cli_nozzle_options.cpp: the nozzles of a project on another printer.

use super::DynamicPrintConfig;
use crate::config::{CfgResult, ConfigOption, ConfigOptionResolver};
use crate::preset_bundle::{per_slot_nozzle_options_consistent, sync_per_slot_nozzle_options_from_full_stat, ExtruderFullStat};
use crate::print_config::config_def::{get_default_nozzle_volume_type, get_nozzle_volume_type_string, nozzle_variant_exists};
use crate::print_config::enums::NozzleVolumeType;
use crate::utils::format_diameter_to_str_default as format_diameter_to_str;

fn values<T: Clone + 'static>(config: &DynamicPrintConfig, key: &str) -> Vec<T> {
    config.option(key).and_then(|opt| opt.vector_values_any()?.downcast_ref::<Vec<T>>().cloned()).unwrap_or_default()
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
