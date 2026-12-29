//! The part of OrcaSlicer's `GCode/ToolOrdering.cpp` that groups the filaments on the nozzles of a Bambu Lab printer with
//! two extruders: the context of `FilamentGroup`, Orca's preference for the master extruder, the result for each mode, and
//! the plan of the filament selector, which chooses a nozzle for each filament on each layer.

use super::{collect_sorted_used_filaments, flush_volumes_rows, get_flush_volumes_matrix, get_other_layers_print_sequence, NVT_STANDARD, PVM_FAST};
use crate::print::{object_config, Print};
use crate::print_config::enums::FilamentMapMode;
use crate::print_config::get_extruder_nozzle_stats;
use libslic3r::extruder::NozzleVolumeType as SharedNozzleVolumeType;
use libslic3r::filament_group::{
    calc_filament_group_for_manual_multi_nozzle, calc_filament_group_for_match_multi_nozzle, select_best_group_for_ams, FGMode, FGStrategy, FilamentGroup,
    FilamentGroupContext, FilamentPlanRes,
};
use libslic3r::filament_group_utils::{
    build_extruder_nozzle_list, build_machine_filaments, calc_max_group_size, collect_unprintable_limits, remove_intersection, Color, FilamentInfo,
    FilamentUsageType,
};
use libslic3r::filament_mixer::expand_mixed_filaments;
use crate::multi_nozzle_utils::normalize_nozzle_map_per_layer;
use libslic3r::gcode::tool_order_utils::{reorder_filaments_for_multi_nozzle_extruder, FlushMatrix};
use libslic3r::gcode::tool_ordering::refine_groups_by_nozzle_state;
use libslic3r::multi_nozzle_utils::{
    build_nozzle_list, CreateFromLayerMaps, CreateFromNozzleCount, LayeredNozzleGroupResult, NozzleGroupInfo, NozzleInfo, NozzleStatusRecorder, UnorderedMapInt,
};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::ExtruderType;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::rc::Rc;

/// The filaments that an extruder or a nozzle cannot print, which the print gives to the grouping.
pub struct Unprintables {
    /// `Print::get_physical_unprintable_filaments`, one set for each extruder
    pub physical: Vec<BTreeSet<i32>>,
    /// `Print::get_geometric_unprintable_filaments` with the mixed slots replaced by their components
    pub geometric: Vec<BTreeSet<i32>>,
    /// `Print::get_filament_unprintable_flow`, the volume types that each filament cannot use
    pub volumes: BTreeMap<i32, BTreeSet<SharedNozzleVolumeType>>,
}

/// The volume type of a nozzle (PrintConfig.hpp:618-630) as the shared `MultiNozzleUtils` keeps it.
pub fn shared_nozzle_volume_type(volume_type: i32) -> Result<SharedNozzleVolumeType, String> {
    use SharedNozzleVolumeType as Shared;
    match volume_type {
        0 => Ok(Shared::NvtStandard),
        1 => Ok(Shared::NvtHighFlow),
        2 => Ok(Shared::NvtHybrid),
        3 => Ok(Shared::NvtTPUHighFlow),
        5 => Ok(Shared::NvtE3DHighFlow),
        6 => Ok(Shared::NvtExtraHighFlow),
        _ => Err(format!("{volume_type} is no volume type of a nozzle")),
    }
}

fn shared_nozzle_stats(print_config: &DynamicPrintConfig) -> Result<Vec<BTreeMap<SharedNozzleVolumeType, i32>>, String> {
    get_extruder_nozzle_stats(print_config.strings("extruder_nozzle_stats"))
        .into_iter()
        .map(|counts| counts.into_iter().map(|(volume_type, count)| Ok((shared_nozzle_volume_type(volume_type)?, count))).collect())
        .collect()
}

fn has_multiple_nozzle(print_config: &DynamicPrintConfig) -> bool {
    print_config.ints("extruder_max_nozzle_count").iter().any(|&v| v > 1)
}

/// ToolOrdering.cpp:1979-1996: one nozzle for each extruder
fn build_default_nozzle_list(print_config: &DynamicPrintConfig, extruder_nums: usize) -> Result<Vec<NozzleInfo>, String> {
    let volume_types = print_config.ints("nozzle_volume_type");
    let mut nozzle_list = Vec::with_capacity(extruder_nums);
    for idx in 0..extruder_nums {
        // nozzle_volume_type may be shorter than nozzle_diameter on some Orca profiles; default to Standard.
        let volume_type = volume_types.get(idx).copied().unwrap_or(NVT_STANDARD);
        nozzle_list.push(NozzleInfo {
            diameter: libslic3r::utils::format_diameter_to_str_default(print_config.floats("nozzle_diameter")[idx]),
            volume_type: shared_nozzle_volume_type(volume_type)?,
            extruder_id: idx as i32,
            group_id: idx as i32,
            installed: true,
        });
    }
    Ok(nozzle_list)
}

/// ToolOrdering.cpp:1519-1547. Prepare per-extruder flush matrices.
fn prepare_flush_matrices(print_config: &DynamicPrintConfig) -> Vec<FlushMatrix> {
    let extruder_nums = print_config.floats("nozzle_diameter").len();
    let filament_nums = print_config.strings("filament_colour").len();
    // Fast purge mode uses flush_multiplier_fast; Default is inert.
    let multiplier = if print_config.int("prime_volume_mode") == PVM_FAST { "flush_multiplier_fast" } else { "flush_multiplier" };
    let mut flush_multiplies = print_config.floats(multiplier).to_vec();
    flush_multiplies.resize(extruder_nums, 1.);

    (0..extruder_nums)
        .map(|nozzle_id| {
            let flush_matrix: Vec<f32> =
                get_flush_volumes_matrix(print_config.floats("flush_volumes_matrix"), nozzle_id, extruder_nums).iter().map(|&v| v as f32).collect();
            let mut rows = flush_volumes_rows(&flush_matrix, filament_nums);
            for volume in rows.iter_mut().flatten() {
                *volume = (*volume as f64 * flush_multiplies[nozzle_id]) as f32;
            }
            rows
        })
        .collect()
}

/// ToolOrdering.cpp:1549-1571. Per-extruder physical nozzle groups.
fn build_nozzle_groups(print_config: &DynamicPrintConfig, extruder_nums: usize) -> Result<Vec<NozzleGroupInfo>, String> {
    let mut nozzle_groups = Vec::new();
    let extruder_nozzle_counts = shared_nozzle_stats(print_config)?;
    let nozzle_volume_types = print_config.ints("nozzle_volume_type");
    let max_counts = print_config.ints("extruder_max_nozzle_count");
    for idx in 0..extruder_nums {
        let diameter = libslic3r::utils::format_diameter_to_str_default(print_config.floats("nozzle_diameter")[idx]);
        let vt = shared_nozzle_volume_type(nozzle_volume_types.get(idx).copied().unwrap_or(NVT_STANDARD))?;
        let max_count = max_counts.get(idx).copied().unwrap_or(1);
        match extruder_nozzle_counts.get(idx).filter(|counts| !counts.is_empty()) {
            None => nozzle_groups.push(NozzleGroupInfo::new(diameter, vt, idx as i32, max_count)),
            Some(counts) if vt == SharedNozzleVolumeType::NvtHybrid => {
                nozzle_groups.extend(counts.iter().map(|(&volume_type, &count)| NozzleGroupInfo::new(diameter.clone(), volume_type, idx as i32, count)));
            }
            Some(counts) => nozzle_groups.push(NozzleGroupInfo::new(diameter, vt, idx as i32, counts.get(&vt).copied().unwrap_or(0))),
        }
    }
    Ok(nozzle_groups)
}

/// ToolOrdering.cpp:1573-1597
fn get_filament_usage_types(print: &Print<'_>) -> Vec<FilamentUsageType> {
    // Grouping sees the physical filaments of a mixed slot, never the slot.
    let is_mixed = print.config().booleans("filament_is_mixed");
    let comp_strs = print.config().strings("filament_mixed_components");
    let mut model_filaments: BTreeSet<u32> = BTreeSet::new();
    let mut support_filaments: BTreeSet<u32> = BTreeSet::new();
    for (object_idx, object) in print.objects().iter().enumerate() {
        model_filaments.extend(expand_mixed_filaments(&print.object_extruders_of(object_idx), is_mixed, comp_strs));
        // FilamentMixer.cpp:540-558 `expand_mixed_filament_ids`: the filaments that are set, counted from one.
        let config = object_config(object);
        let set: Vec<u32> =
            [config.int("support_filament"), config.int("support_interface_filament")].into_iter().filter(|&id| id >= 1).map(|id| id as u32 - 1).collect();
        support_filaments.extend(expand_mixed_filaments(&set, is_mixed, comp_strs));
    }

    (0..print.config().strings("filament_colour").len() as u32)
        .map(|idx| match (model_filaments.contains(&idx), support_filaments.contains(&idx)) {
            (true, true) => FilamentUsageType::Hybrid,
            (false, true) => FilamentUsageType::SupportOnly,
            _ => FilamentUsageType::ModelOnly,
        })
        .collect()
}

/// ToolOrdering.cpp:1599-1743. Build the nozzle-centric FilamentGroupContext.
fn build_filament_group_context(
    print: &Print<'_>,
    layer_filaments: &[Vec<u32>],
    unprintables: &Unprintables,
    mode: i32,
    nozzle_status: &UnorderedMapInt<i32>,
) -> Result<FilamentGroupContext, String> {
    let mut context = FilamentGroupContext::default();

    let print_config = print.config();
    let filament_nums = print_config.strings("filament_colour").len();
    let extruder_nums = print_config.floats("nozzle_diameter").len();

    let mut ext_unprintable_filaments = Vec::new();
    collect_unprintable_limits(&unprintables.physical, &unprintables.geometric, &mut ext_unprintable_filaments);

    let ignore_ext_filament = false;
    let extruder_ams_counts = libslic3r::print_config::get_extruder_ams_count(print_config.strings("extruder_ams_count"));
    let mut group_size = calc_max_group_size(&extruder_ams_counts, ignore_ext_filament);

    // The GUI sets has_filament_switcher in the project config, which the static PrintConfig lacks.
    let has_filament_switcher = print.has_filament_switcher();
    // When a filament switcher is connected, disable the AMS capacity limit for grouping.
    if has_filament_switcher {
        for s in &mut group_size {
            *s = (*s).max(filament_nums as i32);
        }
    }

    let extruder_types = print_config.ints("extruder_type");
    let prefer_non_model_filament: Vec<bool> = (0..extruder_nums).map(|idx| extruder_types.get(idx) == Some(&(ExtruderType::EtBowden as i32))).collect();

    // `Print::get_extruder_filament_info()`: only the desktop app knows what is loaded in the printer.
    let machine_filament_info = build_machine_filaments(&[], &extruder_ams_counts, ignore_ext_filament);

    // The grouping code walks filament_ids and indexes filament_info by the same position.
    let mut filament_ids = print_config.strings("filament_ids").to_vec();
    filament_ids.truncate(filament_nums);

    context.model_info.flush_matrix = prepare_flush_matrices(print_config);
    context.model_info.layer_filaments = layer_filaments.to_vec();
    context.model_info.filament_ids = filament_ids;
    context.model_info.unprintable_volumes = unprintables.volumes.clone();

    // Consumers index filament_info by filament id, so it must span the filament count: a partial
    // or legacy config can leave any of these arrays short, and get_at clamps.
    let usage_types = get_filament_usage_types(print);
    context.model_info.filament_info = (0..filament_nums)
        .map(|idx| FilamentInfo {
            color: Color::from_hex_str(print_config.string_at("filament_colour", idx)),
            type_: print_config.string_at("filament_type", idx).to_string(),
            is_support: print_config.bool_at("filament_is_support", idx),
            usage_type: usage_types[idx],
            ..FilamentInfo::default()
        })
        .collect();

    // `group_algo_with_time` and `machine_switch_extruder_time` are no members of the PrintConfig that the C++ asks, so it
    // takes its defaults for them.
    let load_time = print_config.float("machine_load_filament_time");
    let unload_time = print_config.float("machine_unload_filament_time");
    context.speed_info.group_with_time = false;
    context.speed_info.filament_change_time = load_time + unload_time;
    context.speed_info.extruder_change_time = 0.0;
    context.speed_info.change_time_params.standard_load_time = load_time as f32;
    context.speed_info.change_time_params.standard_unload_time = unload_time as f32;
    context.speed_info.change_time_params.selector_load_time = (load_time / 2.) as f32;
    context.speed_info.change_time_params.selector_unload_time = (unload_time / 2.) as f32;

    context.machine_info.machine_filament_info = machine_filament_info;
    context.machine_info.max_group_size = group_size;
    context.machine_info.master_extruder_id = print_config.int("master_extruder_id") - 1;
    context.machine_info.prefer_non_model_filament = prefer_non_model_filament;

    context.group_info.total_filament_num = filament_nums as i32;
    context.group_info.max_gap_threshold = 0.01;
    context.group_info.strategy = FGStrategy::BestCost;
    context.group_info.mode = if mode == FilamentMapMode::FmmAutoForMatch as i32 { FGMode::MatchMode } else { FGMode::FlushMode };
    context.group_info.ignore_ext_filament = ignore_ext_filament;
    context.group_info.has_filament_switcher = has_filament_switcher;

    // hybrid flow means no special per-filament nozzle-volume request.
    // Orca: honour the config's per-filament volume map only when it is sized to the filament count.
    let volume_map = print_config.ints("filament_volume_map");
    context.group_info.filament_volume_map = if mode == FilamentMapMode::FmmManual as i32 && volume_map.len() == filament_nums {
        volume_map.to_vec()
    } else {
        vec![SharedNozzleVolumeType::NvtHybrid as i32; filament_nums]
    };

    context.nozzle_info.nozzle_list = build_nozzle_list(build_nozzle_groups(print_config, extruder_nums)?);
    context.nozzle_info.extruder_nozzle_list = build_extruder_nozzle_list(&context.nozzle_info.nozzle_list);
    if context.nozzle_info.nozzle_list.is_empty() {
        return Err("No valid nozzle found. Please check nozzle count.".to_string());
    }
    context.nozzle_info.nozzle_status = nozzle_status.clone();

    // add_volume_type_limits: only for single-nozzle-per-extruder machines (H2D and the like). A
    // filament whose forbidden nozzle-volume-type matches an extruder's (only) nozzle becomes
    // unprintable on that extruder; conflicts printable nowhere are dropped.
    if !has_multiple_nozzle(print_config) {
        let used_filaments = collect_sorted_used_filaments(layer_filaments);
        for nozzle in &context.nozzle_info.nozzle_list {
            for &fil_id in &used_filaments {
                let forbidden = unprintables.volumes.get(&(fil_id as i32)).is_some_and(|volumes| volumes.contains(&nozzle.volume_type));
                if let Some(limits) = usize::try_from(nozzle.extruder_id).ok().and_then(|id| ext_unprintable_filaments.get_mut(id)).filter(|_| forbidden) {
                    limits.insert(fil_id as i32);
                }
            }
        }
        for &fil_id in &used_filaments {
            let fil_id = fil_id as i32;
            if ext_unprintable_filaments[0].contains(&fil_id) && ext_unprintable_filaments[1].contains(&fil_id) {
                ext_unprintable_filaments[0].remove(&fil_id);
                ext_unprintable_filaments[1].remove(&fil_id);
            }
        }
    }
    context.model_info.unprintable_filaments = ext_unprintable_filaments;

    Ok(context)
}

/// ToolOrdering.cpp:1751-1782
fn can_swap_extruder_groups(extruder_id_0: usize, group_0: &BTreeSet<i32>, extruder_id_1: usize, group_1: &BTreeSet<i32>, ctx: &FilamentGroupContext) -> bool {
    let mut unprintable_filaments = ctx.model_info.unprintable_filaments.clone();
    if let [first, second, ..] = &mut unprintable_filaments[..] {
        remove_intersection(first, second);
    }
    let cannot_print = |extruder_id: usize, group: &BTreeSet<i32>| unprintable_filaments.get(extruder_id).is_some_and(|limits| !limits.is_disjoint(group));
    if cannot_print(extruder_id_1, group_0) || cannot_print(extruder_id_0, group_1) {
        return false;
    }
    let (len_0, len_1) = (group_0.len() as i32, group_1.len() as i32);
    match (ctx.machine_info.max_group_size.get(extruder_id_0), ctx.machine_info.max_group_size.get(extruder_id_1)) {
        (Some(&size_0), Some(&size_1)) => !(size_0 >= len_0 && size_1 >= len_1 && (size_0 < len_1 || size_1 < len_0)),
        _ => true,
    }
}

/// ToolOrdering.cpp:1745-1828. Balance a filament->nozzle map toward the master extruder (2-extruder machines only). If the
/// non-master extruder holds strictly more used filaments than the master and the swap is valid, move
/// each group's filaments onto nozzles of the opposite extruder.
fn apply_master_extruder_preference(ctx: &FilamentGroupContext, used_filaments: &[u32], mut nozzle_ret: Vec<i32>) -> Vec<i32> {
    let extruder_nozzle_list = &ctx.nozzle_info.extruder_nozzle_list;
    let master = ctx.machine_info.master_extruder_id;
    if extruder_nozzle_list.len() != 2 || !(0..=1).contains(&master) {
        return nozzle_ret;
    }
    let other = 1 - master;
    let (Some(master_nozzles), Some(other_nozzles)) = (extruder_nozzle_list.get(&master), extruder_nozzle_list.get(&other)) else {
        return nozzle_ret;
    };
    let mut group_master = BTreeSet::new();
    let mut group_other = BTreeSet::new();
    for &f in used_filaments {
        let Some(&nozzle_id) = nozzle_ret.get(f as usize) else { continue };
        let extruder_id = usize::try_from(nozzle_id).ok().and_then(|id| ctx.nozzle_info.nozzle_list.get(id)).map_or(-1, |nozzle| nozzle.extruder_id);
        if extruder_id == master {
            group_master.insert(f as i32);
        } else if extruder_id == other {
            group_other.insert(f as i32);
        }
    }
    // Never swaps a support-only filament off a Bowden extruder.
    let holds_preferred_support = |extruder_id: i32, group: &BTreeSet<i32>| {
        ctx.machine_info.prefer_non_model_filament.get(extruder_id as usize) == Some(&true)
            && group.iter().any(|&f| ctx.model_info.filament_info[f as usize].usage_type == FilamentUsageType::SupportOnly)
    };
    if group_other.len() > group_master.len()
        && !holds_preferred_support(master, &group_master)
        && !holds_preferred_support(other, &group_other)
        && can_swap_extruder_groups(other as usize, &group_other, master as usize, &group_master, ctx)
        && !master_nozzles.is_empty()
        && !other_nozzles.is_empty()
    {
        for (&f, &nozzle) in group_other.iter().zip(master_nozzles.iter().cycle()) {
            nozzle_ret[f as usize] = nozzle;
        }
        for (&f, &nozzle) in group_master.iter().zip(other_nozzles.iter().cycle()) {
            nozzle_ret[f as usize] = nozzle;
        }
    }
    nozzle_ret
}

/// `LayeredNozzleGroupResult::create(used_filaments, filament_map, filament_volume_map, filament_nozzle_map, ...)` of the maps
/// of the configuration, which are taken only when a producer sized them to the filament count.
pub(crate) fn create_from_config_maps(print_config: &DynamicPrintConfig, filament_map: &[i32], used_filaments: &[u32]) -> Result<Option<LayeredNozzleGroupResult>, String> {
    let filament_nums = print_config.strings("filament_colour").len();
    let volume_map = print_config.ints("filament_volume_map");
    let nozzle_map = print_config.ints("filament_nozzle_map");
    if volume_map.len() != filament_nums || nozzle_map.len() != filament_nums {
        return Ok(None);
    }
    let diameter = print_config.floats("nozzle_diameter").first().map_or(0.4, |&diameter| diameter as f32);
    let nozzle_count = shared_nozzle_stats(print_config)?;
    Ok(<LayeredNozzleGroupResult as CreateFromNozzleCount>::create(used_filaments, filament_map, volume_map, nozzle_map, &nozzle_count, diameter, false))
}

/// ToolOrdering.cpp:1830-1958. Nozzle-centric grouping. Dispatches by FilamentMapMode and returns a nozzle-aware
/// LayeredNozzleGroupResult. For single-extruder printers (X1/P1/A1/H2S) the grouping engine is not
/// invoked: the trivial all-master map is wrapped in a single-nozzle result. A group result without filaments is empty.
pub fn get_recommended_filament_maps(
    layer_filaments: &[Vec<u32>],
    print: &Print<'_>,
    mode: i32,
    unprintables: &Unprintables,
    nozzle_status: &UnorderedMapInt<i32>,
) -> Result<LayeredNozzleGroupResult, String> {
    if layer_filaments.is_empty() {
        return Ok(LayeredNozzleGroupResult::default());
    }

    let print_config = print.config();
    let filament_nums = print_config.strings("filament_colour").len();
    let extruder_nums = print_config.floats("nozzle_diameter").len();
    let used_filaments = collect_sorted_used_filaments(layer_filaments);
    let has_multiple_nozzle = has_multiple_nozzle(print_config);
    let has_multiple_extruder = extruder_nums > 1;
    let manual_filament_map = || print_config.ints("filament_map").iter().map(|v| v - 1).collect::<Vec<i32>>();

    let nozzle_list = build_default_nozzle_list(print_config, extruder_nums)?;

    // Manual mode: build directly from the user's filament->extruder map.
    if mode == FilamentMapMode::FmmManual as i32 && !has_multiple_nozzle {
        return Ok(LayeredNozzleGroupResult::create(&manual_filament_map(), &nozzle_list, &used_filaments).unwrap_or_default());
    }

    // Fully-manual mode: build the nozzle-granular result from the config nozzle map.
    if mode == FilamentMapMode::FmmNozzleManual as i32 {
        return Ok(create_from_config_maps(print_config, &manual_filament_map(), &used_filaments)?.unwrap_or_default());
    }

    let master_extruder_id = print_config.int("master_extruder_id") - 1;
    let mut ret = vec![master_extruder_id; filament_nums];

    // Non-BBL multi-extruder printers do not support filament grouping: filament id == extruder id.
    if has_multiple_extruder && !print.is_bbl_printer() {
        for (i, extruder) in ret.iter_mut().enumerate().take(extruder_nums) {
            *extruder = i as i32;
        }
        return Ok(LayeredNozzleGroupResult::create(&ret, &nozzle_list, &used_filaments).unwrap_or_default());
    }

    if has_multiple_extruder || has_multiple_nozzle {
        let context = build_filament_group_context(print, layer_filaments, unprintables, mode, nozzle_status)?;
        let total_filament_num = context.group_info.total_filament_num;
        let master_extruder_id = context.machine_info.master_extruder_id;

        if has_multiple_nozzle && mode == FilamentMapMode::FmmManual as i32 {
            ret = calc_filament_group_for_manual_multi_nozzle(&manual_filament_map(), &context).map_err(|e| e.to_string())?;
        } else if has_multiple_nozzle && mode == FilamentMapMode::FmmAutoForMatch as i32 {
            ret = calc_filament_group_for_match_multi_nozzle(&context).map_err(|e| e.to_string())?;
        } else {
            // TPU: keep the dedicated TPU split for single-nozzle-per-extruder printers.
            let is_tpu = |f: i32| used_filaments.contains(&(f as u32)) && print_config.string_at("filament_type", f as usize) == "TPU";
            if !has_multiple_nozzle && (0..total_filament_num).any(is_tpu) {
                ret = (0..total_filament_num).map(|f| if is_tpu(f) { master_extruder_id } else { 1 - master_extruder_id }).collect();
            } else {
                let mut fg = FilamentGroup::new(&context);
                if !has_multiple_nozzle {
                    // other_layers_seq custom-sequence lambda (1-based layer/extruder). Only threaded for the
                    // single-nozzle-per-extruder engine.
                    let other_layers_seqs =
                        get_other_layers_print_sequence(print_config.int("other_layers_print_sequence_nums"), print_config.ints("other_layers_print_sequence"));
                    fg.get_custom_seq = Some(Rc::new(move |layer_idx: i32, out_seq: &mut Vec<i32>| {
                        let of_layer = other_layers_seqs.iter().rev().find(|((first, last), _)| layer_idx + 1 >= *first && layer_idx + 1 <= *last);
                        if let Some((_, seq)) = of_layer {
                            *out_seq = seq.clone();
                        }
                        of_layer.is_some()
                    }));
                }
                ret = fg.calc_filament_group(None).map_err(|e| e.to_string())?;
                // Flush mode prefers the master extruder; match mode groups by the AMS colours alone.
                // select_best_group_for_ams keeps the first candidate on a tie and when the printer
                // reports no filaments, so the preferred grouping loses only to one that matches the
                // loaded filaments strictly better.
                if context.group_info.mode == FGMode::FlushMode {
                    let preferred = apply_master_extruder_preference(&context, &used_filaments, ret.clone());
                    let used_filament_info: Vec<FilamentInfo> =
                        used_filaments.iter().map(|&f| context.model_info.filament_info[f as usize].clone()).collect();
                    // The context's nozzle list, which the nozzle ids in ret index (one entry per
                    // physical nozzle), not the one-per-extruder nozzle_list above.
                    ret = select_best_group_for_ams(
                        &[preferred, ret],
                        &context.nozzle_info.nozzle_list,
                        &used_filaments,
                        &used_filament_info,
                        &context.machine_info.machine_filament_info,
                        context.group_info.has_filament_switcher,
                        20.0,
                    );
                }
            }
        }

        if has_multiple_nozzle {
            let Some(result) = LayeredNozzleGroupResult::create(&ret, &context.nozzle_info.nozzle_list, &used_filaments) else {
                return Ok(LayeredNozzleGroupResult::default());
            };
            if mode == FilamentMapMode::FmmManual as i32 {
                // Manual grouping must reproduce the user's filament->extruder map exactly; a
                // deviation means the requested assignment cannot be satisfied by the nozzle
                // inventory, which must surface as a slicing error instead of silently regrouping.
                let result_map = result.get_extruder_map(true, -1);
                let filament_map = manual_filament_map();
                if used_filaments.iter().any(|&fid| result_map[fid as usize] != filament_map[fid as usize]) {
                    return Err("Group error in manual mode. Please check nozzle count or regroup.".to_string());
                }
            }
            return Ok(result);
        }
    }

    Ok(LayeredNozzleGroupResult::create(&ret, &nozzle_list, &used_filaments).unwrap_or_default())
}

/// ToolOrdering.cpp:1996-2032. Build a LayeredNozzleGroupResult from an already-resolved 0-based
/// filament->extruder map. Used by the by-object (sequential) path, whose grouping is decided
/// earlier in Print.cpp.
pub fn build_group_result_from_map(
    print_config: &DynamicPrintConfig,
    filament_map_0based: &[i32],
    used_filaments: &[u32],
) -> Result<LayeredNozzleGroupResult, String> {
    if has_multiple_nozzle(print_config) {
        if let Some(group) = create_from_config_maps(print_config, filament_map_0based, used_filaments)? {
            return Ok(group);
        }
    }
    let nozzle_list = build_default_nozzle_list(print_config, print_config.floats("nozzle_diameter").len())?;
    Ok(LayeredNozzleGroupResult::create(filament_map_0based, &nozzle_list, used_filaments).unwrap_or_default())
}

/// ToolOrdering.cpp:2176-2295. The per-layer regroup engine. Layers are grouped into
/// contiguous runs sharing the same filament set ("combo ranges"); a NozzleStatusRecorder carries the
/// physical nozzle occupancy across ranges so the selector rewards keeping an already-loaded filament.
/// Per range: get_recommended_filament_maps -> refine_groups_by_Nozzle_State (nozzle re-match) ->
/// reorder_filaments_for_multi_nozzle_extruder (in-range ordering). Emits a per-layer
/// filament->nozzle match + filament order.
fn plan_filament_mapping_and_order_by_combo_ranges(
    print: &Print<'_>,
    ctx: &FilamentGroupContext,
    get_custom_seq: &dyn Fn(i32, &mut Vec<i32>) -> bool,
    unprintables: &Unprintables,
    tool_status: &mut NozzleStatusRecorder,
) -> Result<Vec<FilamentPlanRes>, String> {
    let layer_fils = &ctx.model_info.layer_filaments;
    let mut results = vec![FilamentPlanRes::default(); layer_fils.len()];

    // `range_filas_map`: the runs of layers with the same filaments, sorted and without repeats, from the bottom up.
    let mut range_filas_map: Vec<(std::ops::Range<usize>, Vec<u32>)> = Vec::new();
    for (layer_idx, layer) in layer_fils.iter().enumerate() {
        let combo: Vec<u32> = BTreeSet::from_iter(layer.iter().copied()).into_iter().collect();
        match range_filas_map.last_mut() {
            _ if combo.is_empty() => {}
            Some((range, last)) if range.end == layer_idx && *last == combo => range.end += 1,
            _ => range_filas_map.push((layer_idx..layer_idx + 1, combo)),
        }
    }

    let mut used_filaments: BTreeSet<u32> = BTreeSet::new();
    let mut fil_noz_map = vec![-1; ctx.group_info.total_filament_num as usize]; // global filament -> nozzle map
    let mut fil_first_nozzle_map: HashMap<usize, i32> = HashMap::new(); // filament -> first nozzle it used
    for (range, combo) in range_filas_map {
        // 1. layer_filaments for this range.
        let range_layer_fils = &layer_fils[range.clone()];
        used_filaments.extend(combo);

        // 2. group the range.
        let nozzle_filament_map = tool_status.get_nozzle_filament_map().clone();
        let group_result = get_recommended_filament_maps(range_layer_fils, print, FilamentMapMode::FmmAutoForFlush as i32, unprintables, &nozzle_filament_map)?;

        // 3. re-match logical nozzles to physical nozzles by the current nozzle state.
        let new_group_result = refine_groups_by_nozzle_state(ctx, &group_result, &nozzle_filament_map);

        let range_seq_function =
            |layer_idx: i32, out_seq: &mut Vec<i32>| (layer_idx as usize) < range.len() && get_custom_seq(range.start as i32 + layer_idx, out_seq);

        // 4. order the filaments within the range.
        let mut fils_sequences: Vec<Vec<u32>> = Vec::new();
        reorder_filaments_for_multi_nozzle_extruder(
            &range_layer_fils[0],
            &new_group_result,
            range_layer_fils,
            &ctx.model_info.flush_matrix,
            Some(&range_seq_function),
            Some(&mut fils_sequences),
            tool_status,
        );

        // 5. store the range result + advance the nozzle state.
        for &fil_id in fils_sequences.last().into_iter().flatten() {
            if let Some(noz) = new_group_result.get_nozzle_for_filament(fil_id as i32, -1) {
                fil_noz_map[fil_id as usize] = noz.group_id;
                fil_first_nozzle_map.entry(fil_id as usize).or_insert(noz.group_id);

                tool_status.set_current_extruder_id(noz.extruder_id);
                tool_status.set_nozzle_status(noz.group_id, fil_id as i32, noz.extruder_id);
            }
        }

        for (result, sequence) in results[range.clone()].iter_mut().zip(fils_sequences) {
            result.fil_nozzle_match = fil_noz_map.clone();
            result.fil_order = sequence.into_iter().map(|fil| fil as i32).collect();
        }
    }

    // Fill any never-assigned slot with the filament's first nozzle (or nozzle 0).
    for res in &mut results {
        for (fil_id, noz_id) in res.fil_nozzle_match.iter_mut().enumerate().filter(|(_, noz_id)| **noz_id == -1) {
            *noz_id = fil_first_nozzle_map.get(&fil_id).copied().filter(|_| used_filaments.contains(&(fil_id as u32))).unwrap_or(0);
        }
    }
    Ok(results)
}

/// ToolOrdering.cpp:3102-3124: the nozzles and the order of the filaments on each layer, planned from the state
/// `nozzle_status` of the nozzles, which it leaves as the last layer does.
pub fn plan_nozzles_of_each_layer(
    print: &Print<'_>,
    layer_filaments: &[Vec<u32>],
    unprintables: &Unprintables,
    get_custom_seq: &dyn Fn(i32, &mut Vec<i32>) -> bool,
    used_filaments: &[u32],
    nozzle_status: &mut NozzleStatusRecorder,
) -> Result<(LayeredNozzleGroupResult, Vec<Vec<u32>>), String> {
    // `group_with_time` is off in every context (see `build_filament_group_context`).
    let grouping_context =
        build_filament_group_context(print, layer_filaments, unprintables, FilamentMapMode::FmmAutoForFlush as i32, nozzle_status.get_nozzle_filament_map())?;
    let dynamic_plan_res = plan_filament_mapping_and_order_by_combo_ranges(print, &grouping_context, get_custom_seq, unprintables, nozzle_status)?;

    let (nozzle_map_per_layer, filament_sequences): (Vec<Vec<i32>>, Vec<Vec<u32>>) =
        dynamic_plan_res.into_iter().map(|res| (res.fil_nozzle_match, res.fil_order.into_iter().map(|fil| fil as u32).collect())).unzip();
    let result = <LayeredNozzleGroupResult as CreateFromLayerMaps>::create(
        &nozzle_map_per_layer,
        &grouping_context.nozzle_info.nozzle_list,
        used_filaments,
        &filament_sequences,
        false,
    );
    Ok((result.unwrap_or_default(), filament_sequences))
}

/// ToolOrdering.cpp:2297-2313 `ToolOrdering::build_sequential_group_result`: one result for a print by object, of the plans
/// of its objects one after the other.
pub fn build_sequential_group_result(
    print: &Print<'_>,
    mut nozzle_map_per_layer: Vec<Vec<i32>>,
    layer_filaments: &[Vec<u32>],
    used_filaments: &[u32],
    unprintables: &Unprintables,
) -> Result<LayeredNozzleGroupResult, String> {
    normalize_nozzle_map_per_layer(&mut nozzle_map_per_layer, layer_filaments);
    let context = build_filament_group_context(print, layer_filaments, unprintables, FilamentMapMode::FmmAutoForFlush as i32, &UnorderedMapInt::new())?;
    let result =
        <LayeredNozzleGroupResult as CreateFromLayerMaps>::create(&nozzle_map_per_layer, &context.nozzle_info.nozzle_list, used_filaments, layer_filaments, false);
    Ok(result.unwrap_or_default())
}

/// ToolOrdering.cpp:102-118
pub fn check_filament_printable_after_group(used_filaments: &[u32], filament_maps: &[i32], print_config: &DynamicPrintConfig) -> Result<(), String> {
    for &filament_id in used_filaments {
        let printable_status = print_config.int_at("filament_printable", filament_id as usize);
        let extruder_idx = filament_maps[filament_id as usize];
        if printable_status.wrapping_shr(extruder_idx as u32) & 1 == 0 {
            let filament_type = print_config.string_at("filament_type", filament_id as usize);
            let side = if extruder_idx == 0 { "left" } else { "right" };
            return Err(format!("Grouping error: {filament_type} cannot be placed in the {side} nozzle"));
        }
    }
    Ok(())
}
