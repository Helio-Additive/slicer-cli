//! PrintObjectSlice.cpp:935-1240 and 2566-2706: the areas of mixed filaments, moved inward or outward.

use crate::clipper_utils::{diff, diff_ex_safety, intersection_ex, offset_ex, to_polygons, union_ex, union_ex_polygons};
use crate::config_access::ConfigAccess;
use crate::libslic3r::scale_;
use crate::mixed_filament::{max_component_surface_offset_mm, mixed_filament_manager, MixedFilament, MixedFilamentManager};
use crate::print::region_config;
use libslic3r::geometry::ExPolygons;
use libslic3r::layer::Layer;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::surface::{to_expolygons, SurfaceType};
use libslic3r::Result;

/// `if (expolygons.size() > 1) expolygons = union_ex(expolygons);`
pub(super) fn merged(expolygons: ExPolygons) -> ExPolygons {
    if expolygons.len() > 1 {
        union_ex(&expolygons[..])
    } else {
        expolygons
    }
}

/// PrintObjectSlice.cpp:942-958 `static float mixed_filament_reference_nozzle_mm(const MixedFilament &mixed_row, const
/// ConfigOptionFloats &nozzle_diameters)`
fn mixed_filament_reference_nozzle_mm(mixed_row: &MixedFilament, nozzle_diameters: &[f64]) -> f32 {
    let samples: Vec<f32> = [mixed_row.component_a, mixed_row.component_b]
        .iter()
        .filter(|&&component_id| component_id >= 1 && component_id as usize <= nozzle_diameters.len())
        .map(|&component_id| (nozzle_diameters[component_id as usize - 1] as f32).max(0.05))
        .collect();
    if samples.is_empty() {
        return 0.4;
    }
    samples.iter().fold(0., |sum, sample| sum + sample) / samples.len() as f32
}

/// PrintObjectSlice.cpp:960-986 `static coordf_t clamped_mixed_component_surface_offset(...)`, with `force_height_weighted`
/// false. `layer` is the index of the layer in the object, its `print_z` and its height.
fn clamped_mixed_component_surface_offset(
    mixed_mgr: &MixedFilamentManager,
    print_cfg: &DynamicPrintConfig,
    filament_id: u32,
    num_physical: usize,
    layer: (usize, f64, f64),
) -> f64 {
    let Some(mixed_row) = mixed_mgr.mixed_filament_from_id(filament_id, num_physical) else { return 0. };
    let (layer_index, print_z, height) = layer;
    let offset_mm = mixed_mgr.component_surface_offset(filament_id, num_physical, layer_index as i32, print_z as f32, height as f32, false) as f64;
    if offset_mm.abs() <= EPSILON {
        return 0.;
    }

    let reference_nozzle = mixed_filament_reference_nozzle_mm(mixed_row, print_cfg.floats("nozzle_diameter"));
    let limit_mm = max_component_surface_offset_mm(reference_nozzle) as f64;
    offset_mm.clamp(-limit_mm, limit_mm)
}

/// PrintObjectSlice.cpp:988-1120 `static bool apply_mixed_surface_indentation(PrintObject &print_object,
/// std::vector<std::vector<ExPolygons>> &segmentation)`.
///
/// FIDELITY-NOTE: the state of a channel is `channel_idx + 1` here, although channel 0 is what is not painted: the function
/// changes the areas of the filament before each mixed one, and never those of the last. The text of the C++ is followed.
pub fn apply_mixed_surface_indentation(this: &PrintObject, segmentation: &mut [Vec<ExPolygons>]) {
    let print_cfg = this.print_config.engine_options.get();
    let indentation_mm = print_cfg.float("mixed_filament_surface_indentation").clamp(-2., 2.);
    if segmentation.is_empty() || indentation_mm.abs() <= EPSILON {
        return;
    }
    let num_physical = print_cfg.strings("filament_colour").len();
    let num_channels = segmentation[0].len();
    if num_channels <= num_physical {
        return;
    }

    let mixed_mgr = mixed_filament_manager(print_cfg);
    let expand_outward = indentation_mm < 0.;
    let delta_scaled = scale_(indentation_mm.abs()) as f32;
    let state_is_mixed = |channel_idx: usize| mixed_mgr.is_mixed(channel_idx as u32 + 1, num_physical);

    for layer_segmentation in segmentation.iter_mut().filter(|channels| channels.len() == num_channels) {
        let mut outside_trim_band = ExPolygons::new();
        let mut occupied = ExPolygons::new();
        if expand_outward {
            for (_, state_masks) in layer_segmentation.iter().enumerate().filter(|(channel_idx, _)| !state_is_mixed(*channel_idx)) {
                occupied.extend(state_masks.iter().cloned());
            }
            occupied = merged(occupied);
        } else {
            let layer_masks = merged(layer_segmentation.iter().flatten().cloned().collect());
            if !layer_masks.is_empty() {
                let layer_inner = merged(offset_ex(&layer_masks[..], -delta_scaled));
                outside_trim_band = merged(if layer_inner.is_empty() { layer_masks } else { diff_ex_safety(&layer_masks[..], &layer_inner[..]) });
            }
        }

        for channel_idx in (num_physical..num_channels).filter(|&channel_idx| state_is_mixed(channel_idx)) {
            let state_masks = &mut layer_segmentation[channel_idx];
            if state_masks.is_empty() {
                continue;
            }
            *state_masks = if expand_outward {
                let adjusted = merged(offset_ex(&state_masks[..], delta_scaled));
                if !adjusted.is_empty() && !occupied.is_empty() {
                    merged(diff_ex_safety(&adjusted[..], &occupied[..]))
                } else {
                    adjusted
                }
            } else {
                merged(if outside_trim_band.is_empty() { state_masks.clone() } else { diff_ex_safety(&state_masks[..], &outside_trim_band[..]) })
            };

            if expand_outward && !state_masks.is_empty() {
                occupied.extend(state_masks.iter().cloned());
                occupied = merged(occupied);
            }
        }
    }
}

/// Whether the steps that move the areas by the bias of a component (PrintObjectSlice.cpp:1122-1240 and 2576-2706) apply.
fn has_component_offsets(print_cfg: &DynamicPrintConfig, mixed_mgr: &MixedFilamentManager) -> bool {
    !print_cfg.boolean("dithering_local_z_mode")
        && print_cfg.boolean("mixed_filament_component_bias_enabled")
        && mixed_mgr.mixed_filaments().iter().any(|mf| {
            mf.enabled
                && !mf.deleted
                && ((mf.component_a_surface_offset as f64).abs() > EPSILON || (mf.component_b_surface_offset as f64).abs() > EPSILON)
        })
}

/// PrintObjectSlice.cpp:1122-1240 `static bool apply_mixed_component_surface_offsets(PrintObject &print_object,
/// std::vector<std::vector<ExPolygons>> &segmentation)`
pub fn apply_mixed_component_surface_offsets(this: &PrintObject, segmentation: &mut [Vec<ExPolygons>]) {
    let print_cfg = this.print_config.engine_options.get();
    let mixed_mgr = mixed_filament_manager(print_cfg);
    let num_physical = print_cfg.strings("filament_colour").len();
    let Some(num_channels) = segmentation.first().map(Vec::len) else { return };
    if num_channels <= num_physical + 1 || !has_component_offsets(print_cfg, &mixed_mgr) {
        return;
    }

    for (layer_id, layer_segmentation) in segmentation.iter_mut().enumerate().filter(|(_, channels)| channels.len() == num_channels) {
        let (print_z, height) = this.layers().get(layer_id).map_or((0., 0.), |layer| (layer.print_z, layer.height));
        for channel_idx in 1..num_channels {
            let state_id = channel_idx as u32;
            if layer_segmentation[channel_idx].is_empty() || !mixed_mgr.is_mixed(state_id, num_physical) {
                continue;
            }
            let offset_mm = clamped_mixed_component_surface_offset(&mixed_mgr, print_cfg, state_id, num_physical, (layer_id, print_z, height));
            if offset_mm.abs() <= EPSILON {
                continue;
            }

            let delta_scaled = scale_(offset_mm.abs()) as f32;
            let state_masks = &layer_segmentation[channel_idx];
            let mut adjusted = merged(offset_ex(&state_masks[..], if offset_mm > 0. { -delta_scaled } else { delta_scaled }));
            if offset_mm < 0. && !adjusted.is_empty() {
                let others = layer_segmentation.iter().enumerate().filter(|(other_idx, _)| *other_idx != channel_idx);
                let occupied_other = merged(others.flat_map(|(_, other)| other.iter().cloned()).collect());
                if !occupied_other.is_empty() {
                    adjusted = merged(diff_ex_safety(&adjusted[..], &occupied_other[..]));
                }
            }
            layer_segmentation[channel_idx] = adjusted;
        }
    }
}

/// PrintObjectSlice.cpp:2576-2706 `static bool apply_mixed_region_surface_offsets(PrintObject &print_object)`: the same for the
/// regions that print with a mixed filament.
pub fn apply_mixed_region_surface_offsets(this: &mut PrintObject) -> Result<()> {
    let print_cfg = this.print_config.engine_options.get().clone();
    let mixed_mgr = mixed_filament_manager(&print_cfg);
    let num_physical = print_cfg.floats("filament_diameter").len();
    if num_physical == 0 || !has_component_offsets(&print_cfg, &mixed_mgr) {
        return Ok(());
    }
    for (layer_id, layer) in this.layers_mut().iter_mut().enumerate() {
        offset_regions(layer, layer_id, &print_cfg, &mixed_mgr, num_physical);
    }
    Ok(())
}

/// The body of the loop of [`apply_mixed_region_surface_offsets`].
fn offset_regions(layer: &mut Layer, layer_id: usize, print_cfg: &DynamicPrintConfig, mixed_mgr: &MixedFilamentManager, num_physical: usize) {
    let place = (layer_id, layer.print_z, layer.height);
    let mut pending: Vec<(usize, f64, ExPolygons)> = Vec::new();
    for (region_id, layerm) in layer.regions().iter().enumerate().filter(|(_, layerm)| !layerm.slices.surfaces.is_empty()) {
        let filament_id = region_config(layerm.region()).int("wall_filament").max(0) as u32;
        if !mixed_mgr.is_mixed(filament_id, num_physical) {
            continue;
        }
        let offset_mm = clamped_mixed_component_surface_offset(mixed_mgr, print_cfg, filament_id, num_physical, place);
        if offset_mm.abs() <= EPSILON {
            continue;
        }
        let delta_scaled = scale_(offset_mm.abs()) as f32;
        let original = to_expolygons(&layerm.slices.surfaces);
        let adjusted = merged(offset_ex(&original[..], if offset_mm > 0. { -delta_scaled } else { delta_scaled }));
        pending.push((region_id, offset_mm, adjusted));
    }

    for (region_id, offset_mm, adjusted) in pending {
        if offset_mm < 0. && !adjusted.is_empty() {
            for (_, other) in layer.regions_mut().iter_mut().enumerate().filter(|(other_region_id, _)| *other_region_id != region_id) {
                if other.slices.surfaces.is_empty() {
                    continue;
                }
                let slices = to_expolygons(&other.slices.surfaces);
                if intersection_ex(&slices[..], &adjusted[..]).is_empty() {
                    continue;
                }
                let remaining = diff(&to_polygons(&slices)[..], &adjusted[..]);
                other.slices.set(&union_ex_polygons(&remaining), SurfaceType::Internal);
            }
        }
        layer.regions_mut()[region_id].slices.set(&adjusted, SurfaceType::Internal);
    }
}
