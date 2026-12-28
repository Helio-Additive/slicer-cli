//! FilamentRemapper.{hpp,cpp} (Bambu Studio, 7aff212): a project's filaments replaced by a new list, and every place of the model
//! that names one renumbered.

use crate::config::{CfgResult, ConfigBase, ConfigOptionInt, ConfigOptionResolver, ConfigurationError};
use crate::custom_g_code::{Info, Type};
use crate::filament_mixer::{check_mixed_filament_type_consistency, parse_mixed_components, parse_mixed_ratios, validate_mixed_filament_params};
use crate::flush_vol_calc::{FlushVolCalculator, G_FLUSH_VOLUME_TO_SUPPORT, G_MAX_FLUSH_VOLUME, G_MIN_FLUSH_VOLUME_FROM_SUPPORT};
use crate::model::{Model, ModelConfig};
use crate::preset::Preset;
use crate::print_config::config_def::{filament_dev_options, filament_options_with_variant, DynamicPrintConfig};

/// FilamentRemapper.cpp:22-29
const FILAMENT_INT_KEYS: [&str; 6] =
    ["extruder", "support_filament", "support_interface_filament", "sparse_infill_filament", "solid_infill_filament", "wall_filament"];

/// FilamentRemapper.hpp:17-34: the new filament list, one entry in each list per filament, and the new number (from 1) of
/// each filament the project has.
#[derive(Clone, Default)]
pub struct FilamentRemapInput {
    pub types: Vec<String>,
    pub colors: Vec<String>,
    pub is_mixed: Vec<u8>,
    /// "1,3", or empty for a physical filament
    pub mixed_components: Vec<String>,
    /// "0.7,0.3", or empty
    pub mixed_ratios: Vec<String>,
    pub mixed_gradient: Vec<u8>,
    pub old_to_new_map: Vec<i32>,
    /// A mixed slot carries a copy of its first component's preset.
    pub filament_presets: Vec<DynamicPrintConfig>,
    pub filament_preset_names: Vec<String>,
    pub filament_ids: Vec<String>,
}

/// `option<ConfigOptionVector<T>>(key)->values`
fn vals<'a, T: 'static>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a Vec<T>> {
    config.option(key)?.vector_values_any()?.downcast_ref()
}

/// `option<ConfigOptionVector<T>>(key, true)->values`
fn vals_mut<'a, T: 'static>(config: &'a mut DynamicPrintConfig, key: &str) -> CfgResult<&'a mut Vec<T>> {
    let values = config.option_mut(key, true)?.and_then(|opt| opt.vector_values_any_mut()?.downcast_mut());
    values.ok_or_else(|| ConfigurationError::new(format!("{key}: conversion to a wrong type")))
}

/// The new number of filament `old`; `None` for one the map does not know or takes away.
fn mapped(old: i32, old_to_new_1based: &[i32]) -> Option<i32> {
    old_to_new_1based.get(old as usize - 1).copied().filter(|new| *new > 0)
}

/// FilamentRemapper.cpp:39-64 `remap_int_option`, `remap_model_config`
fn remap_model_config(cfg: &mut ModelConfig, old_to_new_1based: &[i32]) {
    for key in FILAMENT_INT_KEYS {
        let Some(old) = cfg.option(key).and_then(|opt| opt.get_int().ok()).filter(|old| *old > 0) else { continue };
        match mapped(old, old_to_new_1based) {
            Some(new) => {
                cfg.set_key_value(key, Box::new(ConfigOptionInt::with_value(new)));
            }
            None => {
                cfg.erase(key);
            }
        }
    }
}

/// FilamentRemapper.cpp:66-80 `remap_custom_gcodes`
fn remap_custom_gcodes(info: &mut Info, old_to_new_1based: &[i32]) {
    for item in &mut info.gcodes {
        if matches!(item.gcode_type, Type::ToolChange | Type::ColorChange) && item.extruder > 0 {
            item.extruder = mapped(item.extruder, old_to_new_1based).unwrap_or(1);
        }
    }
}

/// `opt_vec->set_at(source, i, j)`, for a vector that may be empty: the C++ reads its first value then, which is not there.
fn set_at(config: &mut DynamicPrintConfig, key: &str, source: &dyn crate::config::ConfigOption, i: usize, j: usize) -> CfgResult<()> {
    let Some(dest) = config.option_mut(key, true)?.and_then(|opt| opt.as_vector_base_mut()) else { return Ok(()) };
    if dest.size() == 0 {
        dest.resize(1, Some(source))?;
    }
    dest.set_at(source, i, j)
}

/// FilamentRemapper.cpp:100-163 `apply_filament_preset_to_config`
fn apply_filament_preset_to_config(
    dest: &mut DynamicPrintConfig, preset: &DynamicPrintConfig, filament_idx: usize, variant_write_offset: usize, variant_count: usize,
) -> CfgResult<()> {
    for opt_key in preset.keys() {
        let Some(source) = preset.option(&opt_key) else { continue };
        if matches!(
            opt_key.as_str(),
            "compatible_prints" | "compatible_printers" | "model_id" | "dev_model_name" | "filament_settings_id" | "name" | "from" | "type"
                | "version" | "setting_id" | "instantiation" | "inherits" | "filament_id"
        ) {
            continue;
        }
        let Some(source_vec) = source.as_vector_base() else {
            // The machine conditions start with the process, the filaments follow; the process conditions are the filaments'.
            let (group, slot) = match opt_key.as_str() {
                "compatible_printers_condition" => ("compatible_machine_expression_group", filament_idx + 1),
                "compatible_prints_condition" => ("compatible_process_expression_group", filament_idx),
                _ => continue,
            };
            let values = vals_mut::<String>(dest, group)?;
            values.resize(values.len().max(slot + 1), String::new());
            set_at(dest, group, source, slot, 0)?;
            continue;
        };
        let size = source_vec.size();
        if size == 0 {
            continue;
        }
        if filament_options_with_variant.contains(&opt_key) {
            // Each variant's value into the strip of this filament.
            for v in 0..variant_count {
                set_at(dest, &opt_key, source, variant_write_offset + v, v.min(size - 1))?;
            }
        } else {
            set_at(dest, &opt_key, source, filament_idx, 0)?;
        }
    }
    Ok(())
}

/// FilamentRemapper.cpp:267-303 `parse_filament_color_rgba`: "#RRGGBB" or "#RRGGBBAA"; white for anything else.
pub fn parse_filament_color_rgba(color: &str) -> [u8; 4] {
    const WHITE: [u8; 4] = [255; 4];
    let text = color.trim_matches(|c: char| c.is_ascii_whitespace() || c == '\x0b');
    let digits = text.strip_prefix('#').unwrap_or(text).as_bytes();
    if !matches!(digits.len(), 6 | 8) {
        return WHITE;
    }
    let mut rgba = WHITE;
    for (out, pair) in rgba.iter_mut().zip(digits.chunks_exact(2)) {
        let nibble = |c: u8| (c as char).to_digit(16);
        let (Some(high), Some(low)) = (nibble(pair[0]), nibble(pair[1])) else { return WHITE };
        *out = (high << 4 | low) as u8;
    }
    rgba
}

/// FilamentRemapper.cpp:165-263 `rebuild_flush_matrix`
fn rebuild_flush_matrix(config: &mut DynamicPrintConfig, n_filaments: usize) -> CfgResult<()> {
    let mut nozzle_nums = 1;
    // Any `flush_multiplier` settles it, an empty one too.
    let of_nozzles = vals::<f64>(config, "flush_multiplier").or_else(|| vals::<f64>(config, "nozzle_diameter"));
    if let Some(values) = of_nozzles.filter(|values| !values.is_empty()) {
        nozzle_nums = values.len();
    }
    vals_mut::<f64>(config, "flush_multiplier")?.resize(nozzle_nums, 1.);
    vals_mut::<f64>(config, "flush_multiplier_fast")?.resize(nozzle_nums, 1.2f32.into());

    let flush_vec = vals_mut::<f64>(config, "flush_volumes_vector")?;
    while flush_vec.len() < 2 * n_filaments {
        for of_pair in 0..2 {
            flush_vec.push(if flush_vec.len() > 1 { flush_vec[of_pair] } else { 140. });
        }
    }
    while flush_vec.len() > 2 * n_filaments {
        flush_vec.truncate(flush_vec.len() - 2);
    }
    let flush_vec = flush_vec.clone();

    let is_support = vals_mut::<u8>(config, "filament_is_support")?;
    is_support.resize(is_support.len().max(n_filaments), 0);
    let is_support = is_support.clone();
    let colors: Vec<[u8; 4]> = {
        let colors = vals::<String>(config, "filament_colour");
        (0..n_filaments).map(|i| colors.and_then(|colors| colors.get(i)).map_or([255; 4], |color| parse_filament_color_rgba(color))).collect()
    };
    let ids = vals::<String>(config, "filament_ids").cloned().unwrap_or_default();
    let id = |i: usize| ids.get(i).map_or("", String::as_str);
    let datasets = vals::<i32>(config, "nozzle_flush_dataset").cloned().unwrap_or_default();
    let min_flush = vals::<f64>(config, "nozzle_volume").and_then(|volumes| volumes.first()).map_or(0, |volume| *volume as i32);

    let mut matrix = Vec::with_capacity(n_filaments * n_filaments * nozzle_nums);
    for nozzle_id in 0..nozzle_nums {
        let calculator = FlushVolCalculator::with_default_multiplier(min_flush, G_MAX_FLUSH_VOLUME, datasets.get(nozzle_id).copied().unwrap_or(0));
        for from in 0..n_filaments {
            for to in 0..n_filaments {
                if from == to {
                    matrix.push(0.);
                    continue;
                }
                let mut flushing_volume = if is_support[to] != 0 {
                    G_FLUSH_VOLUME_TO_SUPPORT
                } else {
                    let ([fr, fg, fb, fa], [tr, tg, tb, ta]) = (colors[from], colors[to]);
                    let volume = calculator.calc_flush_vol_of_filaments(id(from), id(to), fa, fr, fg, fb, ta, tr, tg, tb);
                    if is_support[from] != 0 { volume.max(G_MIN_FLUSH_VOLUME_FROM_SUPPORT) } else { volume }
                };
                if flushing_volume <= 0 {
                    flushing_volume = (flush_vec[2 * from] + flush_vec[2 * to + 1]) as i32;
                }
                matrix.push(flushing_volume.into());
            }
        }
    }
    *vals_mut(config, "flush_volumes_matrix")? = matrix;
    Ok(())
}

/// FilamentRemapper.cpp:305-420 `validate_filament_remap_input`: what is wrong with the new list.
pub fn validate_filament_remap_input(input: &FilamentRemapInput, n_old: usize) -> Result<(), String> {
    let n_new = input.types.len();
    if n_new == 0 {
        return Err("new filament list is empty".to_owned());
    }
    let sizes = [input.colors.len(), input.is_mixed.len(), input.mixed_components.len(), input.mixed_ratios.len(), input.mixed_gradient.len()];
    if sizes.into_iter().any(|size| size != n_new) {
        return Err("all --new_filament_* arrays must have the same length".to_owned());
    }
    if input.old_to_new_map.len() != n_old {
        return Err("old_to_new_filament_map length must equal old filament count".to_owned());
    }
    if [input.filament_presets.len(), input.filament_preset_names.len(), input.filament_ids.len()].into_iter().any(|size| size != n_new) {
        return Err("resolved filament presets size mismatch".to_owned());
    }
    if let Some(v) = input.old_to_new_map.iter().find(|v| **v < 1 || **v as usize > n_new) {
        return Err(format!("old_to_new_filament_map contains out-of-range new id {v}"));
    }

    // The physical filaments come first, the mixed ones after them.
    let mut seen_mixed = false;
    let mut num_physical = 0;
    for i in 0..n_new {
        let slot = i + 1;
        if input.types[i].is_empty() {
            return Err(format!("filament type for new slot {slot} is empty"));
        }
        if input.is_mixed[i] == 0 {
            if seen_mixed {
                return Err("physical filaments must occupy contiguous leading slots before mixed filaments".to_owned());
            }
            num_physical += 1;
            if !input.mixed_components[i].is_empty() || !input.mixed_ratios[i].is_empty() {
                return Err(format!("physical filament {slot} must not have mixed components/ratios"));
            }
            if input.mixed_gradient[i] != 0 {
                return Err(format!("physical filament {slot} cannot enable mixed gradient"));
            }
            continue;
        }
        seen_mixed = true;
        let comps = parse_mixed_components(&input.mixed_components[i]);
        if comps.len() < 2 {
            return Err(format!("mixed filament {slot} needs at least 2 components"));
        }
        for &c in &comps {
            if c < 1 || c > num_physical {
                return Err(format!("mixed filament {slot} has invalid component {c} (physical range is 1..{num_physical})"));
            }
            if input.is_mixed[c as usize - 1] != 0 {
                return Err(format!("mixed filament {slot} component {c} must be a physical filament"));
            }
        }
        let base_type = &input.types[comps[0] as usize - 1];
        if comps.iter().any(|&c| !input.types[c as usize - 1].eq_ignore_ascii_case(base_type)) {
            return Err(format!("mixed filament {slot} components have inconsistent filament_type"));
        }
        if parse_mixed_ratios(&input.mixed_ratios[i], comps.len()).len() != comps.len() {
            return Err(format!("mixed filament {slot} ratios count mismatch"));
        }
    }

    let gradient = |i: usize| input.is_mixed[i] != 0 && input.mixed_gradient[i] != 0;
    let ranges: Vec<String> = (0..n_new).map(|i| if gradient(i) { "0.10,0.90".to_owned() } else { String::new() }).collect();
    let integrity = validate_mixed_filament_params(
        &input.is_mixed, &input.mixed_components, &input.mixed_ratios, &input.mixed_gradient, &ranges, &vec![String::new(); n_new],
    );
    integrity.into_values().next().map_or(Ok(()), Err)
}

/// FilamentRemapper.cpp:422-630 `remap_project_filaments`. A refusal may leave the model and the settings half changed: the
/// caller stops then.
pub fn remap_project_filaments(model: &mut Model, config: &mut DynamicPrintConfig, input: &FilamentRemapInput) -> Result<(), String> {
    let size = |key: &str| vals::<String>(config, key).map_or(0, Vec::len);
    let n_old = match size("filament_colour") {
        0 => size("filament_type"),
        colours => colours,
    };
    validate_filament_remap_input(input, n_old)?;
    let n_new = input.types.len();
    let map = &input.old_to_new_map;

    // 1) the model's references
    for object in &mut model.objects {
        remap_model_config(&mut object.config, map);
        for volume in &mut object.volumes {
            remap_model_config(&mut volume.config, map);
            if !volume.mmu_segmentation_facets.is_empty() {
                let mesh = volume.mesh().clone();
                volume.mmu_segmentation_facets.remap_filament_ids(&mesh, crate::triangle_selector::EnforcerBlockerType(n_new as i8), map);
            }
        }
        for range in object.layer_config_ranges.values_mut() {
            remap_model_config(range, map);
        }
    }
    for info in model.plates_custom_gcodes.values_mut() {
        remap_custom_gcodes(info, map);
    }
    let written = remap_settings(config, input).map_err(|e| e.to_string())?;
    written?;
    rebuild_flush_matrix(config, n_new).map_err(|e| e.to_string())
}

/// The settings of `remap_project_filaments`; the inner refusal is that of the mixed filaments as written.
fn remap_settings(config: &mut DynamicPrintConfig, input: &FilamentRemapInput) -> CfgResult<Result<(), String>> {
    let n_new = input.types.len();
    for key in ["support_filament", "support_interface_filament"] {
        let Some(old) = config.option(key).and_then(|opt| opt.get_int().ok()).filter(|old| *old > 0) else { continue };
        match mapped(old, &input.old_to_new_map) {
            Some(new) => config.set_key_value(key, Box::new(ConfigOptionInt::with_value(new))),
            None => config.erase(key),
        };
    }

    // 2) the filament lists, from the presets
    let variant_counts: Vec<usize> =
        input.filament_presets.iter().map(|preset| vals::<String>(preset, "filament_extruder_variant").map_or(1, |variants| variants.len().max(1))).collect();
    let defaults = DynamicPrintConfig::full_print_config();
    // One value in each list by variant, for `set_at` to grow.
    for key in filament_options_with_variant.iter() {
        let of_preset = |preset: &DynamicPrintConfig| preset.option(key).filter(|opt| opt.as_vector_base().is_some_and(|values| values.size() > 0)).map(|opt| opt.clone());
        let first = input.filament_presets.iter().find_map(of_preset).or_else(|| defaults.option(key).map(|opt| opt.clone()));
        let Some(values) = config.option_mut(key, true)?.and_then(|opt| opt.as_vector_base_mut()) else { continue };
        values.clear();
        if let Some(first) = first {
            values.resize(1, Some(&*first))?;
        }
    }
    for (key, value) in [
        ("filament_colour", "#FFFFFF"), ("filament_multi_colour", "#FFFFFF"), ("filament_colour_type", "2"), ("filament_type", "PLA"),
        ("filament_ids", ""), ("filament_settings_id", ""), ("filament_mixed_components", ""), ("filament_mixed_sublayer_ratios", ""),
        ("filament_mixed_gradient_range", ""), ("filament_mixed_gradient_curve", ""),
    ] {
        *vals_mut(config, key)? = vec![value.to_owned(); n_new];
    }
    for key in ["filament_is_mixed", "filament_mixed_gradient", "filament_mixed_gradient_per_part"] {
        *vals_mut(config, key)? = vec![0u8; n_new];
    }
    for (key, value) in [("filament_map", 1), ("filament_map_2", 1), ("filament_nozzle_map", 0), ("filament_volume_map", 0)] {
        *vals_mut(config, key)? = vec![value; n_new];
    }

    let mut offset = 0;
    for i in 0..n_new {
        apply_filament_preset_to_config(config, &input.filament_presets[i], i, offset, variant_counts[i])?;
        offset += variant_counts[i];
        let mixed = input.is_mixed[i] != 0;
        let gradient = mixed && input.mixed_gradient[i] != 0;
        let (mut components, mut ratios) = (String::new(), String::new());
        if mixed {
            let comps = parse_mixed_components(&input.mixed_components[i]);
            let of_comps = parse_mixed_ratios(&input.mixed_ratios[i], comps.len());
            components = comps.iter().map(u32::to_string).collect::<Vec<_>>().join(",");
            ratios = of_comps.iter().map(|ratio| format!("{ratio:.4}")).collect::<Vec<_>>().join(",");
        }
        for (key, value) in [
            ("filament_colour", input.colors[i].as_str()), ("filament_multi_colour", &input.colors[i]), ("filament_colour_type", "2"),
            ("filament_type", &input.types[i]), ("filament_ids", &input.filament_ids[i]), ("filament_settings_id", &input.filament_preset_names[i]),
            ("filament_mixed_components", &components), ("filament_mixed_sublayer_ratios", &ratios),
            ("filament_mixed_gradient_range", if gradient { "0.10,0.90" } else { "" }), ("filament_mixed_gradient_curve", ""),
        ] {
            vals_mut::<String>(config, key)?[i] = value.to_owned();
        }
        for (key, value) in [("filament_is_mixed", mixed), ("filament_mixed_gradient", gradient), ("filament_mixed_gradient_per_part", false)] {
            vals_mut::<u8>(config, key)?[i] = value.into();
        }
    }

    // A shorter list than before: `set_at` never shrinks one, so the others are cut to the new count here.
    for key in Preset::filament_options() {
        if matches!(key.as_str(), "compatible_prints" | "compatible_printers") || filament_options_with_variant.contains(key) || filament_dev_options.contains(key) {
            continue;
        }
        if !config.has(key) {
            continue;
        }
        if let Some(values) = config.option_mut(key, false)?.and_then(|opt| opt.as_vector_base_mut()) {
            values.resize(n_new, defaults.option(key))?;
        }
    }
    for (key, most) in [("compatible_machine_expression_group", n_new + 1), ("compatible_process_expression_group", n_new)] {
        if config.has(key) {
            vals_mut::<String>(config, key)?.truncate(most);
        }
    }

    // The filament of each variant.
    let variants = vals_mut::<String>(config, "filament_extruder_variant")?;
    if variants.len() < offset {
        variants.clear();
        for preset in &input.filament_presets {
            match vals::<String>(preset, "filament_extruder_variant").filter(|of_preset| !of_preset.is_empty()) {
                Some(of_preset) => variants.extend_from_slice(of_preset),
                None => variants.push("Direct Drive Standard".to_owned()),
            }
        }
    }
    let mut self_index: Vec<i32> = variant_counts.iter().enumerate().flat_map(|(i, count)| std::iter::repeat_n(i as i32 + 1, *count)).collect();
    self_index.resize(variants.len(), 1);
    *vals_mut(config, "filament_self_index")? = self_index;

    // The mixed filaments as written.
    let texts = |key: &str| vals::<String>(config, key).cloned().unwrap_or_default();
    let flags = |key: &str| vals::<u8>(config, key).cloned().unwrap_or_default();
    let (is_mixed, comps) = (flags("filament_is_mixed"), texts("filament_mixed_components"));
    let errors = validate_mixed_filament_params(
        &is_mixed, &comps, &texts("filament_mixed_sublayer_ratios"), &flags("filament_mixed_gradient"), &texts("filament_mixed_gradient_range"),
        &texts("filament_mixed_gradient_curve"),
    );
    if let Some(error) = errors.into_values().next() {
        return Ok(Err(error));
    }
    if let Some(slot) = check_mixed_filament_type_consistency(&is_mixed, &comps, &texts("filament_type")).first() {
        return Ok(Err(format!("mixed filament type inconsistency at slot {}", slot + 1)));
    }
    Ok(Ok(()))
}
