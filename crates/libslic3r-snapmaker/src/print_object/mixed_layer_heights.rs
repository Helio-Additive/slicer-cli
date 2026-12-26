//! PrintObject.cpp:3399-3871 and 3878-3956: the layer heights that mixed filaments ask for. A zone painted with a mixed
//! filament gets layers as high as its components print (`mixed_filament_gradient_mode`), or layers of one fixed height
//! (`dithering_z_step_size`).
//!
//! The C++ has `coordf_t` (a double) and writes its constants as floats, so they are floats here too.

use crate::config_access::ConfigAccess;
use crate::mixed_filament::{mixed_filament_manager, MixedFilamentManager};
use libslic3r::config::{ConfigOptionFloat, ConfigOptionResolver};
use libslic3r::geometry::geometry::{eigen, Vec3d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::model::{ModelConfig, TLayerConfigRanges};
use libslic3r::print::faithful as pf;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::slicing::SlicingParams;
use libslic3r::triangle_selector::EnforcerBlockerType;

/// `t_layer_height_range`
type LayerHeightRange = (f64, f64);

/// `0.01f`, the smallest height and the height of a flat painted face
const THIN: f64 = 0.01f32 as f64;

/// PrintObject.cpp:3401-3405 `struct LayerHeightRangeOverride`
struct LayerHeightRangeOverride {
    lo: f64,
    hi: f64,
    height: f64,
}

/// PrintObject.cpp:3407-3410 `struct MixedStateZRanges`
struct MixedStateZRanges {
    state_id: usize,
    ranges: Vec<LayerHeightRange>,
}

/// PrintObject.cpp:3412-3417 `struct MixedStateCadence`
struct MixedStateCadence {
    height_a: f64,
    height_b: f64,
    ranges: Vec<LayerHeightRange>,
}

/// PrintObject.cpp:3419-3441 `sort_and_merge_layer_ranges`
fn sort_and_merge_layer_ranges(ranges: &mut Vec<LayerHeightRange>) {
    ranges.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));

    let mut merged: Vec<LayerHeightRange> = Vec::with_capacity(ranges.len());
    for &range in ranges.iter() {
        if range.1 <= range.0 + EPSILON {
            continue;
        }
        match merged.last_mut() {
            Some(back) if range.0 <= back.1 + EPSILON => back.1 = back.1.max(range.1),
            _ => merged.push(range),
        }
    }
    *ranges = merged;
}

/// PrintObject.cpp:3516-3590 `collect_mixed_painted_z_ranges_by_state`
fn collect_mixed_painted_z_ranges_by_state(print: &pf::Print, print_object: &pf::PrintObject, object_height: f64) -> Vec<MixedStateZRanges> {
    let mut out = Vec::new();
    if object_height <= EPSILON {
        return out;
    }

    let config = print.full_print_config();
    let num_physical = config.strings("filament_colour").len();
    let num_total = mixed_filament_manager(config).total_filaments(num_physical);
    if num_total <= num_physical {
        return out;
    }

    // `EnforcerBlockerType::ExtruderMax` is 255 in the C++, more than any list of filaments has.
    let max_state = num_total.min(EnforcerBlockerType::EXTRUDER_MAX_AT_PIN.0 as usize);
    let object_to_print = print_object.trafo_centered();

    for state_id in num_physical + 1..=max_state {
        let state = EnforcerBlockerType(state_id as i8);
        let mut ranges = Vec::new();
        for mv in &print_object.model_object(print).volumes {
            if !mv.is_model_part() || mv.mmu_segmentation_facets.is_empty() || !mv.mmu_segmentation_facets.has_facets(state) {
                continue;
            }
            let volume_to_print = eigen::transform_mul(&object_to_print, &mv.get_matrix(false, false, false, false));
            let facets = mv.mmu_segmentation_facets.get_facets_strict(mv.mesh(), state);
            for face in &facets.indices {
                let mut tri_z_min = f64::MAX;
                let mut tri_z_max = -f64::MAX;
                for i in 0..3 {
                    let Some(vertex) = facets.vertices.get(face[i] as usize) else { continue };
                    let p = eigen::transform_mul_vec(&volume_to_print, &Vec3d::new(vertex.x as f64, vertex.y as f64, vertex.z as f64));
                    tri_z_min = tri_z_min.min(p.z);
                    tri_z_max = tri_z_max.max(p.z);
                }
                if tri_z_min == f64::MAX || tri_z_max == -f64::MAX {
                    continue;
                }

                let mut lo = tri_z_min.max(0.);
                let mut hi = tri_z_max.min(object_height);
                if hi <= lo + EPSILON {
                    let center = lo.min(object_height).max(0.);
                    lo = (center - THIN * 0.5).max(0.);
                    hi = (center + THIN * 0.5).min(object_height);
                }
                if lo + EPSILON < hi {
                    ranges.push((lo, hi));
                }
            }
        }
        sort_and_merge_layer_ranges(&mut ranges);
        if !ranges.is_empty() {
            out.push(MixedStateZRanges { state_id, ranges });
        }
    }
    out
}

/// PrintObject.cpp:3443-3514 `collect_mixed_painted_z_ranges`, which repeats the function above and joins the states
fn collect_mixed_painted_z_ranges(print: &pf::Print, print_object: &pf::PrintObject, object_height: f64) -> Vec<LayerHeightRange> {
    let by_state = collect_mixed_painted_z_ranges_by_state(print, print_object, object_height);
    let mut mixed_ranges = by_state.into_iter().flat_map(|state| state.ranges).collect();
    sort_and_merge_layer_ranges(&mut mixed_ranges);
    mixed_ranges
}

/// PrintObject.cpp:3592-3612 `base_layer_height_overrides`
fn base_layer_height_overrides(ranges: &TLayerConfigRanges, object_height: f64) -> Vec<LayerHeightRangeOverride> {
    let mut out = Vec::with_capacity(ranges.len());
    let mut last_hi = 0.;
    for (range, config) in ranges {
        let lo = range.0 .0.max(last_hi);
        let hi = range.1 .0.min(object_height);
        if lo + EPSILON >= hi {
            continue;
        }
        let Some(height) = config.option("layer_height").and_then(|option| option.get_float().ok()) else { continue };
        out.push(LayerHeightRangeOverride { lo, hi, height });
        last_hi = hi;
    }
    out
}

/// PrintObject.cpp:3614-3623
fn contains_z(ranges: &[LayerHeightRange], z: f64) -> bool {
    ranges.iter().take_while(|range| z + EPSILON >= range.0).any(|range| z < range.1 - EPSILON)
}

/// PrintObject.cpp:3625-3636
fn get_override_height(ranges: &[LayerHeightRangeOverride], z: f64) -> Option<f64> {
    ranges.iter().take_while(|range| z + EPSILON >= range.lo).find(|range| z < range.hi - EPSILON).map(|range| range.height)
}

/// The end of both functions below: the ranges between the boundaries, each with the height that `height_at` gives for its
/// middle where that is not the one of the object, neighbours of one height joined.
fn ranges_between(mut boundaries: Vec<f64>, default_layer_height: f64, height_at: impl Fn(f64) -> f64) -> TLayerConfigRanges {
    boundaries.sort_by(f64::total_cmp);
    boundaries.dedup_by(|b, a| (*a - *b).abs() <= EPSILON);

    let mut merged_ranges: Vec<LayerHeightRangeOverride> = Vec::with_capacity(boundaries.len());
    for pair in boundaries.windows(2) {
        let (lo, hi) = (pair[0], pair[1]);
        if hi <= lo + EPSILON {
            continue;
        }
        let target_height = height_at(0.5 * (lo + hi));
        if (target_height - default_layer_height).abs() <= EPSILON {
            continue;
        }
        match merged_ranges.last_mut() {
            Some(back) if (back.height - target_height).abs() <= EPSILON && (back.hi - lo).abs() <= EPSILON => back.hi = hi,
            _ => merged_ranges.push(LayerHeightRangeOverride { lo, hi, height: target_height }),
        }
    }

    let mut out = TLayerConfigRanges::new();
    for range in merged_ranges {
        if range.hi <= range.lo + EPSILON {
            continue;
        }
        let mut config = ModelConfig::default();
        config.set_key_value("layer_height", Box::new(ConfigOptionFloat::with_value(range.height)));
        out.entry((range.lo.into(), range.hi.into())).or_insert(config);
    }
    out
}

/// The boundaries of the object and of its own height ranges.
fn base_boundaries(base_ranges: &[LayerHeightRangeOverride], object_height: f64) -> Vec<f64> {
    let mut boundaries = vec![0., object_height];
    boundaries.extend(base_ranges.iter().flat_map(|range| [range.lo, range.hi]));
    boundaries
}

/// PrintObject.cpp:3638-3707 `layer_ranges_with_dithering`
fn layer_ranges_with_dithering(
    base_ranges_map: &TLayerConfigRanges,
    object_height: f64,
    default_layer_height: f64,
    mixed_ranges: &[LayerHeightRange],
    dithering_step: f64,
) -> TLayerConfigRanges {
    if object_height <= EPSILON || mixed_ranges.is_empty() || dithering_step <= EPSILON {
        return base_ranges_map.clone();
    }
    let base_ranges = base_layer_height_overrides(base_ranges_map, object_height);
    let mut boundaries = base_boundaries(&base_ranges, object_height);
    boundaries.extend(mixed_ranges.iter().flat_map(|range| [range.0, range.1]));
    ranges_between(boundaries, default_layer_height, |z_mid| {
        if contains_z(mixed_ranges, z_mid) {
            dithering_step
        } else {
            get_override_height(&base_ranges, z_mid).unwrap_or(default_layer_height)
        }
    })
}

/// PrintObject.cpp:3709-3734 `mixed_state_heights`: the heights of the layers of component A and of component B.
///
/// The C++ takes the row of the list by the number of the filament, disabled rows counted, unlike
/// `mixed_index_from_filament_id`. Followed as it is.
fn mixed_state_heights(mixed_mgr: &MixedFilamentManager, num_physical: usize, state_id: usize, lower_bound: f64, upper_bound: f64) -> Option<(f64, f64)> {
    let mixed = mixed_mgr.mixed_filaments().get(state_id.checked_sub(num_physical + 1)?)?;
    let mix_b = mixed.mix_b_percent.clamp(0, 100);
    let pct_b = mix_b as f64 / 100.;
    let pct_a = 1. - pct_b;
    let lo = lower_bound.max(THIN);
    let hi = upper_bound.max(lo);
    Some((pct_a.mul_add(hi - lo, lo).max(THIN), pct_b.mul_add(hi - lo, lo).max(THIN)))
}

/// PrintObject.cpp:3736-3743
fn mixed_state_height_at_z(state: &MixedStateCadence, z: f64) -> f64 {
    let cycle = (state.height_a + state.height_b).max(THIN);
    let mut phase = z.max(0.) % cycle;
    if phase < 0. {
        phase += cycle;
    }
    if phase < state.height_a {
        state.height_a
    } else {
        state.height_b
    }
}

/// PrintObject.cpp:3745-3766
fn append_state_cadence_boundaries(boundaries: &mut Vec<f64>, range: LayerHeightRange, height_a: f64, height_b: f64) {
    let cycle = height_a + height_b;
    if cycle <= EPSILON || range.1 <= range.0 + EPSILON {
        return;
    }

    let k_start = (range.0 / cycle).floor() as i32 - 1;
    let mut boundary = k_start as f64 * cycle;
    let mut guard = 0;
    while boundary <= range.1 + cycle + EPSILON && guard < 200000 {
        guard += 1;
        if boundary > range.0 + EPSILON && boundary < range.1 - EPSILON {
            boundaries.push(boundary);
        }
        let split = boundary + height_a;
        if split > range.0 + EPSILON && split < range.1 - EPSILON {
            boundaries.push(split);
        }
        boundary += cycle;
    }
}

/// PrintObject.cpp:3768-3869 `layer_ranges_with_height_weighted_mixed`
#[allow(clippy::too_many_arguments)]
fn layer_ranges_with_height_weighted_mixed(
    base_ranges_map: &TLayerConfigRanges,
    object_height: f64,
    default_layer_height: f64,
    mixed_state_ranges: Vec<MixedStateZRanges>,
    mixed_mgr: &MixedFilamentManager,
    num_physical: usize,
    lower_bound: f64,
    upper_bound: f64,
) -> TLayerConfigRanges {
    if object_height <= EPSILON || mixed_state_ranges.is_empty() {
        return base_ranges_map.clone();
    }
    let base_ranges = base_layer_height_overrides(base_ranges_map, object_height);

    let states: Vec<MixedStateCadence> = mixed_state_ranges
        .into_iter()
        .filter_map(|state| {
            let (height_a, height_b) = mixed_state_heights(mixed_mgr, num_physical, state.state_id, lower_bound, upper_bound)?;
            Some(MixedStateCadence { height_a, height_b, ranges: state.ranges })
        })
        .collect();
    if states.is_empty() {
        return base_ranges_map.clone();
    }

    let mut boundaries = base_boundaries(&base_ranges, object_height);
    for state in &states {
        for &range in &state.ranges {
            boundaries.extend([range.0, range.1]);
            append_state_cadence_boundaries(&mut boundaries, range, state.height_a, state.height_b);
        }
    }
    ranges_between(boundaries, default_layer_height, |z_mid| {
        let mixed_heights = states.iter().filter(|state| contains_z(&state.ranges, z_mid)).map(|state| mixed_state_height_at_z(state, z_mid));
        mixed_heights.reduce(f64::min).unwrap_or_else(|| get_override_height(&base_ranges, z_mid).unwrap_or(default_layer_height))
    })
}

/// `!local_z_mode && dithering_step > EPSILON`: the painted zones, or the whole object, get layers of `dithering_z_step_size`.
fn dithering_step(config: &DynamicPrintConfig) -> Option<f64> {
    Some(config.float("dithering_z_step_size")).filter(|&step| !config.boolean("dithering_local_z_mode") && step > EPSILON)
}

/// Whether the settings may give an object other layers than its own settings do.
pub fn may_change_layer_heights(config: &DynamicPrintConfig) -> bool {
    config.boolean("mixed_filament_gradient_mode") || dithering_step(config).is_some()
}

/// PrintObject.cpp:3880-3956, the height ranges that replace those of the object, None where they stay.
pub(super) fn layer_config_ranges(print: &pf::Print, print_object: &pf::PrintObject, slicing_parameters: &SlicingParams) -> Option<TLayerConfigRanges> {
    let config = print.full_print_config();
    let own_ranges = &print_object.model_object(print).layer_config_ranges;
    let object_height = slicing_parameters.object_print_z_uncompensated_height();

    if config.boolean("mixed_filament_gradient_mode") {
        let mixed_lower = config.float("mixed_filament_height_lower_bound").max(THIN);
        let mixed_upper = config.float("mixed_filament_height_upper_bound").max(mixed_lower);
        let mixed_states = collect_mixed_painted_z_ranges_by_state(print, print_object, object_height);
        return (!mixed_states.is_empty()).then(|| {
            layer_ranges_with_height_weighted_mixed(
                own_ranges,
                object_height,
                slicing_parameters.layer_height,
                mixed_states,
                &mixed_filament_manager(config),
                config.strings("filament_colour").len(),
                mixed_lower,
                mixed_upper,
            )
        });
    }

    let dithering_step = dithering_step(config)?;
    let mixed_ranges = if config.boolean("dithering_step_painted_zones_only") {
        collect_mixed_painted_z_ranges(print, print_object, object_height)
    } else if object_height > EPSILON {
        vec![(0., object_height)]
    } else {
        Vec::new()
    };
    (!mixed_ranges.is_empty()).then(|| layer_ranges_with_dithering(own_ranges, object_height, slicing_parameters.layer_height, &mixed_ranges, dithering_step))
}
