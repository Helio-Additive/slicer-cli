//! The filament colours of the settings merge and the flush volumes between them (cli_load_settings.cpp:455-606, 2398-2780).

use super::*;
use libslic3r::flush_vol_calc;

/// cli_load_settings.cpp:455-478 `parse_color4`: "#RRGGBB" or "#RRGGBBAA"; black for anything else.
fn parse_color4(colour: &str) -> [u8; 4] {
    let mut rgba = [0, 0, 0, 255];
    let Some(digits) = colour.strip_prefix('#').filter(|digits| digits.len() == 6 || digits.len() == 8) else { return rgba };
    let digit = |c: u8| (c as char).to_digit(16).map(|d| d as u8);
    for (out, pair) in rgba.iter_mut().zip(digits.as_bytes().chunks_exact(2)) {
        // A digit that is none ends the reading, with the ones before it taken.
        let (Some(high), Some(low)) = (digit(pair[0]), digit(pair[1])) else { return rgba };
        *out = high * 16 + low;
    }
    rgba
}

/// cli_load_settings.cpp:543-606 `get_min_flush_volumes`: the nozzle volume less what a long retraction when cutting already
/// removed, per filament.
fn get_min_flush_volumes(config: &DynamicPrintConfig, nozzle_id: usize, filament_count: usize) -> Vec<i32> {
    let nozzle_volume = if is_snapmaker() {
        config.option("nozzle_volume").and_then(|opt| opt.get_float().ok())
    } else {
        vals::<f64>(config, "nozzle_volume").and_then(|volumes| get_at(volumes, nozzle_id))
    };
    let nozzle_volume = nozzle_volume.unwrap_or(0.) as i32;
    let machine_enabled_level = config.option("enable_long_retraction_when_cut").and_then(|opt| opt.get_int().ok()).unwrap_or(0);
    let machine_activated = vals::<u8>(config, "long_retractions_when_cut").and_then(|on| get_at(on, nozzle_id)) == Some(1);
    let filament_size = vals::<f64>(config, "filament_diameter").map_or(0, Vec::len).max(filament_count);
    // One entry per filament; a list that states a single value holds it for every filament.
    fn broadcast<T: Copy + 'static>(config: &DynamicPrintConfig, key: &str, count: usize, fallback: T) -> Vec<T> {
        let mut values = vals::<T>(config, key).cloned().unwrap_or_default();
        let first = values.first().copied().unwrap_or(fallback);
        values.resize(values.len().max(count), first);
        values
    }
    let filament_distance = broadcast(config, "filament_retraction_distances_when_cut", filament_size, 18.0f64);
    let filament_long = broadcast(config, "filament_long_retractions_when_cut", filament_size, 0u8);
    let printer_distance = broadcast(config, "retraction_distances_when_cut", filament_size.max(nozzle_id + 1), 18.0f64);
    const ENABLE_FILAMENT: i32 = 2;
    (0..filament_size)
        .map(|idx| {
            let mut retract_length = if machine_enabled_level != 0 && machine_activated { printer_distance[nozzle_id] as i32 } else { 0 };
            if filament_long[idx] == 0 {
                retract_length = 0;
            } else if filament_long[idx] == 1 && machine_enabled_level == ENABLE_FILAMENT {
                let own = filament_distance[idx];
                retract_length = if own.is_nan() { printer_distance[nozzle_id] } else { own } as i32;
            }
            (-(std::f64::consts::PI * 1.75 * 1.75 / 4.)).mul_add(retract_length as f64, nozzle_volume as f64) as i32
        })
        .collect()
}

/// `FlushVolCalculator(min, g_max_flush_volume, dataset).calc_flush_vol(...)` of this engine, `from` and `to` as RGBA.
fn calc_flush_vol(min_flush: i32, dataset: i32, from: [u8; 4], to: [u8; 4], ids: (&str, &str)) -> i32 {
    let ([fr, fg, fb, fa], [tr, tg, tb, ta]) = (from, to);
    if is_snapmaker() {
        return libslic3r_snapmaker::flush_vol_calc::calc_flush_vol(min_flush, from, to);
    }
    let max = if is_bambu() { flush_vol_calc::G_MAX_FLUSH_VOLUME } else { libslic3r_orca::print_config::G_MAX_FLUSH_VOLUME };
    let calculator = flush_vol_calc::FlushVolCalculator::with_default_multiplier(min_flush, max, dataset);
    if is_bambu() {
        return calculator.calc_flush_vol_of_filaments(ids.0, ids.1, fa, fr, fg, fb, ta, tr, tg, tb);
    }
    calculator.calc_flush_vol(fa, fr, fg, fb, ta, tr, tg, tb)
}

fn min_flush_volume_from_support() -> i32 {
    if is_snapmaker() { libslic3r_snapmaker::flush_vol_calc::G_MIN_FLUSH_VOLUME_FROM_SUPPORT } else { flush_vol_calc::G_MIN_FLUSH_VOLUME_FROM_SUPPORT }
}

/// `get_index_for_extruder` of this engine, of the enums' numbers.
fn get_index_for_extruder(config: &DynamicPrintConfig, extruder: i32, extruder_type: i32, nozzle_volume_type: i32) -> i32 {
    use libslic3r::print_config::enums::{ExtruderType, NozzleVolumeType};
    let (id, variant) = ("printer_extruder_id", "printer_extruder_variant");
    if is_bambu() {
        let (extruder_type, nozzle_volume_type) = (ExtruderType::from_i32(extruder_type), NozzleVolumeType::from_i32(nozzle_volume_type));
        return config.get_index_for_extruder(extruder, id, extruder_type, nozzle_volume_type, variant, 1);
    }
    libslic3r_orca::print_config::get_index_for_extruder(config, extruder, id, extruder_type, nozzle_volume_type, variant, 1)
}

/// cli_load_settings.cpp:2478-2507: the flush dataset of each extruder's nozzle.
fn nozzle_flush_datasets(merged: &MergedExtruders, config: &mut DynamicPrintConfig, extra: &DynamicPrintConfig) -> CfgResult<Vec<i32>> {
    let has_variants = config.has("printer_extruder_variant");
    let mut full = vals_mut::<i32>(config, "nozzle_flush_dataset")?.clone();
    full.resize(if has_variants { merged.new_printer_variant_count } else { 1 }, 0);
    let count = merged.new_extruder_count;
    let stretched = |mut values: Vec<i32>| {
        let last = values.last().copied().unwrap_or(0);
        values.resize(values.len().max(count), last);
        values
    };
    let extruders = stretched(vals::<i32>(config, "extruder_type").cloned().unwrap_or_else(|| vec![0]));
    let volume_types = vals::<i32>(extra, "nozzle_volume_type").or_else(|| vals::<i32>(config, "nozzle_volume_type"));
    let volume_types = stretched(volume_types.cloned().unwrap_or_else(|| vec![0]));
    let has_index = has_variants && config.has("printer_extruder_id");
    Ok((0..count)
        .map(|e| {
            let index = if has_index { get_index_for_extruder(config, e as i32 + 1, extruders[e], volume_types[e]) } else { 0 };
            usize::try_from(index).ok().and_then(|index| full.get(index)).copied().unwrap_or(0)
        })
        .collect())
}

/// cli_load_settings.cpp:2398-2540 `calculate_filament_flush_matrix`
fn calculate_filament_flush_matrix(
    merged: &MergedExtruders, config: &mut DynamicPrintConfig, extra: &DynamicPrintConfig, colours: &[String],
) -> StepResult {
    let n = colours.len();
    vals_mut::<u8>(config, "filament_is_support")?;
    let mut is_mixed = Vec::new();
    if is_orca() {
        // A filament preset loaded on its own may leave these out (OrcaSlicer.cpp 3947-3954 at f92a7c0); a mixed slot never
        // reaches a nozzle, so its row and column stay empty.
        if let Some(diameters) = config.option_mut("filament_diameter", true)?.and_then(|opt| opt.as_vector_base_mut()).filter(|d| d.size() < n) {
            diameters.resize(n, None)?;
        }
        let supports = vals_mut::<u8>(config, "filament_is_support")?;
        supports.resize(supports.len().max(n), 0);
        is_mixed = vals::<u8>(extra, "filament_is_mixed").or_else(|| vals::<u8>(config, "filament_is_mixed")).cloned().unwrap_or_default();
    }
    let min_flush_volumes = get_min_flush_volumes(config, 0, n);
    let is_support = vals::<u8>(config, "filament_is_support").cloned().unwrap_or_default();
    if is_support.len() != n {
        return fail(CLI_CONFIG_FILE_ERROR, format!("filament_is_support has {} values for {n} filament colours.", is_support.len()));
    }
    let colours: Vec<[u8; 4]> = colours.iter().map(|colour| parse_color4(colour)).collect();
    let ids = if is_bambu() { vals_mut::<String>(config, "filament_ids")?.clone() } else { Vec::new() };
    let id = |i: usize| ids.get(i).map_or("", String::as_str);
    let mixed = |i: usize| is_mixed.get(i).is_some_and(|mixed| *mixed != 0);
    let matrix_of = |dataset: i32| {
        let mut matrix = vec![0.; n * n];
        for (from, row) in matrix.chunks_exact_mut(n).enumerate() {
            for (to, volume) in row.iter_mut().enumerate() {
                if from == to || mixed(from) || mixed(to) {
                    continue;
                }
                *volume = if is_support[to] != 0 {
                    flush_vol_calc::G_FLUSH_VOLUME_TO_SUPPORT
                } else {
                    let volume = calc_flush_vol(min_flush_volumes[from], dataset, colours[from], colours[to], (id(from), id(to)));
                    if is_support[from] != 0 { volume.max(min_flush_volume_from_support()) } else { volume }
                }
                .into();
            }
        }
        matrix
    };
    let matrix: Vec<f64> = if is_snapmaker() {
        // One matrix, with a single flush_multiplier of 1 (Snapmaker_Orca.cpp:2839-2896 at bac6fd5).
        config.set_key_value("flush_multiplier", Box::new(libslic3r::config::ConfigOptionFloat::with_value(1.)));
        matrix_of(0)
    } else {
        let count = merged.new_extruder_count;
        vals_mut::<f64>(config, "flush_multiplier")?.resize(count, 1.);
        if is_bambu() {
            vals_mut::<f64>(config, "flush_multiplier_fast")?.resize(count, 1.2f32.into());
        }
        nozzle_flush_datasets(merged, config, extra)?.into_iter().flat_map(matrix_of).collect()
    };
    // The project's own list keeps what lies past the new size on no engine: the C++ resizes it and writes every entry.
    *vals_mut::<f64>(config, "flush_volumes_matrix")? = matrix;
    Ok(())
}

/// cli_load_settings.cpp:2632-2780 `merge_filament_colours_and_flush_volumes`: the flush volumes, when the colours, the
/// nozzles or the matrix change (B 3759-3941; O 3266-3420). Whether a colour changed.
#[allow(clippy::too_many_arguments)]
pub(super) fn merge_filament_colours_and_flush_volumes(
    presets: &LoadedSettingsPresets, filaments: &mut LoadedFilamentSettings, merged: &MergedExtruders, facts: &ProjectFacts,
    config: &mut DynamicPrintConfig, extra: &mut DynamicPrintConfig, project_has_filament_colour: bool, filament_count: usize,
    new_types: &[i32], current_types: &[i32],
) -> Result<bool, StepError> {
    const COLOUR: &str = "filament_colour";
    const MATRIX: &str = "flush_volumes_matrix";
    const VECTOR: &str = "flush_volumes_vector";
    let white = || "#FFFFFF".to_owned();
    let selected = vals::<String>(extra, COLOUR).cloned();
    // The project's colours are the loaded settings' own only, not the engine default this command line seeds first. With
    // more than one filament and no colours from anywhere the seeded colour is kept on the Bambu Studio and Snapmaker Orca
    // engines, and the check of the matrix refuses the run.
    let colours_loaded = project_has_filament_colour || (!is_orca() && filament_count > 1 && selected.is_none());
    let mut colours = if colours_loaded { vals::<String>(config, COLOUR).cloned() } else { None };
    if colours.as_ref().is_none_or(Vec::is_empty) && selected.is_some() {
        colours = Some(vec![white(); filament_count]);
    }
    let mut grown = false;
    if is_orca() {
        // Filament presets carry no colour, so loading filaments can leave the list shorter than the filament count
        // (OrcaSlicer.cpp 3874-3886 at f92a7c0); never past the filaments the settings name now.
        let stated = strings(config, "filament_settings_id").len();
        let count = if stated > 0 { stated.min(filament_count) } else { filament_count };
        grown = count > 0 && colours.as_ref().is_none_or(|colours| colours.len() < count);
        if grown {
            colours.get_or_insert_default().resize(count, white());
        }
    }
    let Some(mut colours) = colours else { return Ok(false) };
    vals_mut::<String>(config, COLOUR)?.clone_from(&colours);

    // Switching to a Snapmaker U1 keeps the project's own flush matrix, vector and multiplier, as the desktop does
    // (Tab.cpp:6184-6189, 6200-6205 at bac6fd5), when it describes the filaments the project has now.
    let kept_matrix = vals::<f64>(config, MATRIX).cloned().unwrap_or_default();
    let kept_vector = vals::<f64>(config, VECTOR).cloned().unwrap_or_default();
    let kept_multiplier = float_value(config, "flush_multiplier");
    let keep_switched_flush = is_snapmaker()
        && presets.new_printer_name.contains("Snapmaker U1")
        && !colours.is_empty()
        && kept_matrix.len() == colours.len() * colours.len();

    let mut colour_changed = false;
    if grown
        || selected.is_some()
        || !config.has(MATRIX)
        || facts.current_extruder_count != merged.new_extruder_count
        || new_types != current_types
    {
        if let Some(selected) = &selected {
            extra.erase(COLOUR);
            let distinct: BTreeSet<&String> = selected.iter().filter(|colour| !colour.is_empty()).collect();
            if distinct.len() > 1 {
                filaments.disable_wipe_tower_after_mapping = false;
            }
            for (colour, selected) in colours.iter_mut().zip(selected).filter(|(_, selected)| !selected.is_empty()) {
                colour_changed |= parse_color4(colour) != parse_color4(selected);
                colour.clone_from(selected);
            }
        }
        if !colours.is_empty() {
            vals_mut::<String>(config, COLOUR)?.clone_from(&colours);
            calculate_filament_flush_matrix(merged, config, extra, &colours)?;
        }
    }
    if keep_switched_flush && !colour_changed {
        if config.has(MATRIX) {
            *vals_mut(config, MATRIX)? = kept_matrix;
        }
        if !kept_vector.is_empty() && config.has(VECTOR) {
            *vals_mut(config, VECTOR)? = kept_vector;
        }
        if let Some(multiplier) = kept_multiplier {
            config.set_key_value("flush_multiplier", Box::new(libslic3r::config::ConfigOptionFloat::with_value(multiplier)));
        }
    }
    Ok(colour_changed)
}

/// cli_load_settings.cpp:2623-2629 `auto_calc_flushing_volumes` (Bambu Studio): the flush volumes from and to one filament, as the
/// desktop works them out when a filament is added or changed, on every nozzle of the printer.
pub(crate) fn auto_calc_flushing_volumes(config: &mut DynamicPrintConfig, filament_idx: usize) -> CfgResult<()> {
    let nozzles = vals::<f64>(config, "nozzle_diameter").map_or(0, Vec::len);
    (0..nozzles).try_for_each(|nozzle| auto_calc_flushing_volumes_internal(config, filament_idx, nozzle, nozzles))
}

/// cli_load_settings.cpp:2547-2621 `auto_calc_flushing_volumes_internal`. A mixed filament is never flushed, so its row and column
/// stay; so does the flush from the filament into a support filament.
fn auto_calc_flushing_volumes_internal(config: &mut DynamicPrintConfig, modify: usize, nozzle: usize, nozzles: usize) -> CfgResult<()> {
    let flag = |key: &str, idx: usize| vals::<u8>(config, key).and_then(|flags| flags.get(idx)).is_some_and(|flag| *flag != 0);
    let mixed = |idx: usize| flag("filament_is_mixed", idx);
    let is_support = |idx: usize| flag("filament_is_support", idx);
    if mixed(modify) {
        return Ok(());
    }
    let (Some(colours), Some(all)) = (vals::<String>(config, "filament_colour"), vals::<f64>(config, "flush_volumes_matrix")) else { return Ok(()) };
    let n = colours.len();
    if modify >= n {
        return Ok(());
    }
    let dataset = vals::<i32>(config, "nozzle_flush_dataset").and_then(|datasets| datasets.get(nozzle)).copied().unwrap_or(0);
    // `get_flush_volumes_matrix`: the part of the matrix that is this nozzle's.
    let size = all.len() / nozzles;
    let offset = size * nozzle;
    let number_of_filaments = ((size as f64).sqrt() + 0.001) as usize;
    let min_flush_volumes = get_min_flush_volumes(config, nozzle, n);
    let min_flush = |idx: usize| min_flush_volumes.get(idx).copied().unwrap_or(0);
    let ids = strings(config, "filament_ids");
    let id = |idx: usize| ids.get(idx).map_or("", String::as_str);
    let volume = |from: usize, to: usize| {
        calc_flush_vol(min_flush(from), dataset, parse_color4(&colours[from]), parse_color4(&colours[to]), (id(from), id(to))).max(0)
    };
    let mut changed = Vec::new();
    for i in (0..n).filter(|&i| i != modify && !mixed(i)) {
        let from_support = |filament: usize, volume: i32| if is_support(filament) { volume.max(min_flush_volume_from_support()) } else { volume };
        let into = if is_support(modify) { flush_vol_calc::G_FLUSH_VOLUME_TO_SUPPORT } else { from_support(i, volume(i, modify)) };
        changed.push((number_of_filaments * i + modify, into));
        if !is_support(i) {
            changed.push((number_of_filaments * modify + i, from_support(modify, volume(modify, i))));
        }
    }
    let matrix = vals_mut::<f64>(config, "flush_volumes_matrix")?;
    for (at, volume) in changed.into_iter().filter(|(at, _)| *at < size) {
        matrix[offset + at] = volume.into();
    }
    Ok(())
}
