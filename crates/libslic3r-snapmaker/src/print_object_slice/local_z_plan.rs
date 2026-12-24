//! PrintObjectSlice.cpp:2213-2219 and 2771-4145: the Local-Z plan of an object. A layer that a mixed filament prints is divided
//! into passes of their own height, and each pass is printed with one physical filament per mixed filament.
//!
//! The C++ also gives a pass the areas painted with a physical filament (`fixed_painted_masks_by_extruder`) and what is left of
//! the layer (`base_masks`). The first are only ever filled for a layer that is not divided, the second is only written to the
//! debug files, and nothing that prints reads either of them, so they are not here.

use super::local_z_pass_heights::{
    build_local_z_alternating_pass_heights, build_local_z_direct_multicolor_pass_heights, build_local_z_direct_multicolor_sequence,
    build_local_z_pass_heights, build_local_z_two_pass_heights, build_uniform_local_z_pass_heights, choose_local_z_start_with_component_a,
    compute_local_z_gradient_component_heights, sanitize_local_z_pass_heights,
};
use super::local_z_sequence::{build_local_z_pair_cycle_for_row, local_z_direct_multicolor_row, LocalZActivePair};
use super::mixed_offsets::merged;
use super::mm_segmentation::local_z_eligible_mixed_row;
use crate::clipper_utils::diff_ex;
use crate::config_access::ConfigAccess;
use crate::libslic3r::std_sort;
use crate::mixed_filament::{mixed_filament_manager, MixedFilament, MixedFilamentManager};
use crate::print::region_config;
use libslic3r::geometry::{area_expolygons, ExPolygons};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_object::PrintObject;
use libslic3r::surface::to_expolygons;
use std::sync::Arc;

/// Print.hpp:76-89 `struct SubLayerPlan`: one pass of a divided layer
#[derive(Debug, Clone, PartialEq)]
pub struct SubLayerPlan {
    pub pass_index: usize,
    pub z_lo: f64,
    pub print_z: f64,
    pub flow_height: f64,
    /// Passes of one group are printed in the order of `dependency_order`.
    pub dependency_group: usize,
    pub dependency_order: usize,
    pub painted_masks_by_extruder: Vec<ExPolygons>,
}

/// `PrintObject::m_local_z_intervals` and `m_local_z_sublayer_plan`
#[derive(Debug, Default)]
pub struct LocalZPlan {
    /// The passes of each layer; none for a layer that is not divided.
    layers: Vec<Vec<SubLayerPlan>>,
}

impl LocalZPlan {
    /// The plan of an object that has one.
    pub fn of(object: &PrintObject) -> Option<&LocalZPlan> {
        object.engine_plan.as_ref()?.downcast_ref()
    }

    /// The passes of a layer, for the code that looks them up by the number of the layer: none unless there are at least two.
    /// The plan counts the layers of the object from 0, the number of a layer also counts those of the raft.
    pub fn passes<'o>(object: &'o PrintObject, layer: &Layer) -> &'o [SubLayerPlan] {
        let passes = LocalZPlan::of(object).and_then(|plan| plan.layers.get(layer.id()));
        passes.filter(|passes| passes.len() > 1).map_or(&[], |passes| &passes[..])
    }
}

/// PrintObjectSlice.cpp:2771-2829: the areas of the regions whose wall filament is a mixed one, `[layer][filament]`. Empty: there
/// are none.
fn whole_object_local_z_segmentation_by_mixed_wall(object: &PrintObject) -> Vec<Vec<ExPolygons>> {
    let print_cfg = object.print_config.engine_options.get();
    let mixed_mgr = mixed_filament_manager(print_cfg);
    let num_physical = print_cfg.strings("filament_colour").len();
    let num_total = mixed_mgr.total_filaments(num_physical);
    if num_total <= num_physical {
        return Vec::new();
    }

    let mut has_mixed_region = false;
    let mut segmentation = vec![vec![ExPolygons::new(); num_total + 1]; object.layers().len()];
    for (layer, channels) in object.layers().iter().zip(&mut segmentation) {
        for layerm in layer.regions().iter().filter(|layerm| !layerm.slices.surfaces.is_empty()) {
            let filament_id = region_config(layerm.region()).int("wall_filament").max(0) as usize;
            if mixed_mgr.is_mixed(filament_id as u32, num_physical) && filament_id < channels.len() {
                channels[filament_id].extend(to_expolygons(&layerm.slices.surfaces));
                has_mixed_region = true;
            }
        }
        merge_mixed_channels(channels, num_physical);
    }
    if has_mixed_region {
        segmentation
    } else {
        Vec::new()
    }
}

fn merge_mixed_channels(channels: &mut [ExPolygons], num_physical: usize) {
    for state_masks in channels.iter_mut().skip(num_physical + 1) {
        *state_masks = merged(std::mem::take(state_masks));
    }
}

/// PrintObjectSlice.cpp:2831-2912: the same, where the paint of the object comes before the filament of its regions
fn local_z_planner_segmentation_with_whole_object_mixed_wall(object: &PrintObject, paint_segmentation: &[Vec<ExPolygons>]) -> Vec<Vec<ExPolygons>> {
    let mut augmented = whole_object_local_z_segmentation_by_mixed_wall(object);
    if augmented.is_empty() {
        return paint_segmentation.to_vec();
    }
    let print_cfg = object.print_config.engine_options.get();
    let mixed_mgr = mixed_filament_manager(print_cfg);
    let num_physical = print_cfg.strings("filament_colour").len();

    for (channels, painted) in augmented.iter_mut().zip(paint_segmentation) {
        if channels.len() < painted.len() {
            channels.resize(painted.len(), ExPolygons::new());
        }

        let painted_overrides = merged(painted.iter().skip(1).flatten().cloned().collect());
        if !painted_overrides.is_empty() {
            for state_masks in channels.iter_mut().skip(num_physical + 1).filter(|state_masks| !state_masks.is_empty()) {
                *state_masks = diff_ex(&state_masks[..], &painted_overrides[..]);
            }
        }

        for (channel_idx, state_masks) in painted.iter().enumerate().skip(1) {
            if !state_masks.is_empty() && mixed_mgr.is_mixed(channel_idx as u32, num_physical) {
                channels[channel_idx].extend_from_slice(state_masks);
            }
        }
        merge_mixed_channels(channels, num_physical);
    }
    augmented
}

/// What the planner knows of one mixed filament ("row"), and where the row is in its cadence.
struct Row<'a> {
    mf: &'a MixedFilament,
    /// The filament id, the channel of the segmentation
    state_id: u32,
    /// The components and their weights, where the passes of a layer go through all of them and not through a pair
    direct: Option<(Vec<u32>, Vec<i32>)>,
    direct_error_mm: Vec<f64>,
    /// The pairs the row goes through, one per layer
    pair_cycle: Vec<LocalZActivePair>,
    /// The first and the last layer of a gradient that goes from one component to the other
    gradient_layers: Option<(usize, usize)>,
    /// The C++ has a counter for rows with a cycle of pairs, which counts layers, and one for the others, which counts passes.
    cadence_index: i32,
    active_prev_layer: bool,
}

impl Row<'_> {
    /// `effective_gradient_heights_for_row` (PrintObjectSlice.cpp:3231-3261): the heights of component a and b
    fn gradient_heights(&self, layer_id: usize, base_height: f64) -> Option<(f64, f64)> {
        let (first, last) = self.gradient_layers.filter(|_| base_height > EPSILON)?;
        if !(first..=last).contains(&layer_id) {
            return None;
        }
        let idx = (layer_id - first) as f64;
        let n = (last - first + 1) as f64;
        let t = (2.0 * idx + 1.0) / (2.0 * n);
        let start = self.mf.gradient_start as f64;
        let r_a = (self.mf.gradient_end as f64 - start).mul_add(t, start).min(0.99).max(0.01);
        Some((r_a * base_height, (1.0 - r_a) * base_height))
    }

    /// PrintObjectSlice.cpp:2191-2209 `derive_local_z_active_pair`
    fn active_pair(&self) -> LocalZActivePair {
        if self.pair_cycle.is_empty() {
            let mf = self.mf;
            LocalZActivePair { component_a: mf.component_a, component_b: mf.component_b, mix_b_percent: mf.mix_b_percent.clamp(0, 100) }
        } else {
            self.pair_cycle[self.cadence_index.rem_euclid(self.pair_cycle.len() as i32) as usize]
        }
    }

    fn uses_pair_cycle(&self) -> bool {
        !self.pair_cycle.is_empty()
    }
}

/// What a row does on one layer.
struct ActiveRow {
    row_idx: usize,
    /// The areas the row prints; empty for a row that the normal extrusion prints.
    state_masks: ExPolygons,
    pair: LocalZActivePair,
    /// The heights of the gradient of the row, if it has one
    gradient: Option<(f64, f64)>,
}

/// The values of `build_local_z_plan()` that stay the same for all layers.
struct Planner<'a> {
    mixed_mgr: &'a MixedFilamentManager,
    num_physical: usize,
    local_z_mode: bool,
    mixed_lower: f64,
    mixed_upper: f64,
    preferred_a: f64,
    preferred_b: f64,
}

/// A layer: `LocalZInterval` of Print.hpp:64-74
#[derive(Clone, Copy)]
struct Interval {
    z_lo: f64,
    z_hi: f64,
    base_height: f64,
}

impl Planner<'_> {
    fn has_preferred_heights(&self) -> bool {
        self.preferred_a > EPSILON || self.preferred_b > EPSILON
    }

    /// The heights of component a and b of a row that is no gradient
    fn component_heights(&self, mix_b_percent: i32) -> (f64, f64) {
        compute_local_z_gradient_component_heights(mix_b_percent, self.mixed_lower, self.mixed_upper)
    }

    fn mix_b_percent(&self, pair: &LocalZActivePair, mf: &MixedFilament) -> i32 {
        if pair.valid_pair(self.num_physical) {
            pair.mix_b_percent
        } else {
            mf.mix_b_percent
        }
    }

    /// `mixed_mgr.resolve(state_id, num_physical, cadence_index, print_z, flow_height, true, &print_object)`
    fn resolve(&self, row: &Row, cadence_index: i32, print_z: f64, flow_height: f64) -> u32 {
        self.mixed_mgr.resolve(row.state_id, self.num_physical, cadence_index, print_z as f32, flow_height as f32, true)
    }

    /// The pass heights that go with one row (PrintObjectSlice.cpp:3465-3511 and 3527-3579)
    fn pass_heights(&self, row: &Row, active: &ActiveRow, base_height: f64) -> Vec<f64> {
        let (lower, upper) = (self.mixed_lower, self.mixed_upper);
        let mut passes = if self.has_preferred_heights() {
            build_local_z_pass_heights(base_height, lower, upper, self.preferred_a, self.preferred_b)
        } else if let Some((ids, weights)) = &row.direct {
            build_local_z_direct_multicolor_pass_heights(row.mf, weights, base_height, lower, upper, ids.len())
        } else if let Some((h_a, h_b)) = active.gradient {
            // Gradient: fixed 2-sublayer B-first with swapped heights.
            build_local_z_two_pass_heights(base_height, lower, upper, h_b, h_a)
        } else {
            let (h_a, h_b) = self.component_heights(self.mix_b_percent(&active.pair, row.mf));
            if row.uses_pair_cycle() {
                build_local_z_two_pass_heights(base_height, lower, upper, h_a, h_b)
            } else {
                build_local_z_alternating_pass_heights(base_height, lower, upper, h_a, h_b, 0)
            }
        };
        if passes.is_empty() {
            passes.push(base_height);
        }
        if !sanitize_local_z_pass_heights(&mut passes, base_height, lower, upper) {
            passes = build_uniform_local_z_pass_heights(base_height, lower, upper, 0);
        }
        passes
    }

    /// Whether the first pass prints component a
    fn starts_with_a(&self, row: &Row, active: &ActiveRow, pass_heights: &[f64]) -> bool {
        if self.has_preferred_heights() || !active.pair.valid_pair(self.num_physical) {
            return true;
        }
        let (h_a, h_b) = self.component_heights(active.pair.mix_b_percent);
        active.gradient.is_none() && choose_local_z_start_with_component_a(pass_heights, h_a, h_b, row.cadence_index)
    }

    fn plan(&self, pass_index: usize, (z_lo, print_z): (f64, f64), flow_height: f64, dependency: (usize, usize)) -> SubLayerPlan {
        SubLayerPlan {
            pass_index,
            z_lo,
            print_z,
            flow_height,
            dependency_group: dependency.0,
            dependency_order: dependency.1,
            painted_masks_by_extruder: vec![ExPolygons::new(); self.num_physical],
        }
    }

    /// `append(plan.painted_masks_by_extruder[target_extruder - 1], state_masks)`, if there is such an extruder
    fn paint(&self, plan: &mut SubLayerPlan, target_extruder: u32, state_masks: &ExPolygons) -> bool {
        let physical = (1..=self.num_physical).contains(&(target_extruder as usize));
        if physical {
            plan.painted_masks_by_extruder[target_extruder as usize - 1].extend_from_slice(state_masks);
        }
        physical
    }

    /// Several mixed filaments on a layer, each with pass heights of its own (PrintObjectSlice.cpp:3631-3802)
    fn isolated_plans(&self, rows: &mut [Row], active_rows: &[ActiveRow], pass_heights: Vec<Vec<f64>>, interval: Interval) -> Vec<SubLayerPlan> {
        let mut plans: Vec<SubLayerPlan> = Vec::new();
        for (active, mut passes) in active_rows.iter().zip(pass_heights).filter(|(active, _)| !active.state_masks.is_empty()) {
            let row = &mut rows[active.row_idx];
            if passes.is_empty() {
                passes.push(interval.base_height);
            }
            let start_with_a = self.starts_with_a(row, active, &passes);
            let direct_sequence = row
                .direct
                .as_ref()
                .map(|(ids, weights)| build_local_z_direct_multicolor_sequence(ids, weights, &passes, &mut row.direct_error_mm));

            let mut z_cursor = interval.z_lo;
            let mut dependency_order = 0;
            for (pass_i, &nominal_height) in passes.iter().enumerate() {
                if z_cursor >= interval.z_hi - EPSILON {
                    break;
                }
                let pass_height = nominal_height.min(interval.z_hi - z_cursor);
                if pass_height <= EPSILON {
                    continue;
                }
                let z_next = interval.z_hi.min(z_cursor + pass_height);
                let mut plan = self.plan(plans.len(), (z_cursor, z_next), pass_height, (active.row_idx + 1, dependency_order));
                dependency_order += 1;

                let mut target_extruder = match &direct_sequence {
                    Some(sequence) => sequence.get(pass_i).copied().unwrap_or(0),
                    None => self.alternate(&active.pair, start_with_a, pass_i),
                };
                if target_extruder == 0 {
                    target_extruder = self.resolve(row, row.cadence_index, plan.print_z, plan.flow_height);
                }
                self.paint(&mut plan, target_extruder, &active.state_masks);
                merge_all(&mut plan.painted_masks_by_extruder);

                plans.push(plan);
                if direct_sequence.is_none() && !row.uses_pair_cycle() {
                    row.cadence_index += 1;
                }
                z_cursor = z_next;
            }
            if dependency_order > 0 && row.uses_pair_cycle() {
                row.cadence_index += 1;
            }
        }

        std_sort(&mut plans, |lhs, rhs| {
            if (lhs.print_z - rhs.print_z).abs() > EPSILON {
                return lhs.print_z < rhs.print_z;
            }
            if (lhs.z_lo - rhs.z_lo).abs() > EPSILON {
                return lhs.z_lo < rhs.z_lo;
            }
            lhs.pass_index < rhs.pass_index
        });
        for (idx, plan) in plans.iter_mut().enumerate() {
            plan.pass_index = idx;
            merge_all(&mut plan.painted_masks_by_extruder);
        }
        plans
    }

    /// The filament of a pass of a row that alternates between two; 0 if its pair is none
    fn alternate(&self, pair: &LocalZActivePair, start_with_a: bool, pass_idx: usize) -> u32 {
        if !pair.valid_pair(self.num_physical) {
            0
        } else if (pass_idx % 2 == 0) == start_with_a {
            pair.component_a
        } else {
            pair.component_b
        }
    }

    /// All mixed filaments of a layer with the same pass heights (PrintObjectSlice.cpp:3803-3999)
    fn shared_plans(
        &self,
        rows: &mut [Row],
        active_rows: &[ActiveRow],
        pass_heights: &[f64],
        interval: Interval,
        dominant_is_gradient: bool,
    ) -> Vec<SubLayerPlan> {
        /// What the loop over the passes keeps of a row
        struct PassRow {
            start_with_a: bool,
            is_gradient: bool,
            direct_sequence: Option<Vec<u32>>,
            /// On a layer whose main row is a gradient, a row that is none prints with one filament, and in one pass only.
            extruder: Option<u32>,
            done: bool,
        }
        // Derive per-row orientation against pass heights so each mixed row maps thicker/thinner subpasses to the intended component.
        let mut pass_rows: Vec<PassRow> = active_rows
            .iter()
            .map(|active| {
                let row = &mut rows[active.row_idx];
                let direct_sequence = row
                    .direct
                    .as_ref()
                    .map(|(ids, weights)| build_local_z_direct_multicolor_sequence(ids, weights, pass_heights, &mut row.direct_error_mm));
                let is_gradient = !self.has_preferred_heights() && row.direct.is_none() && active.gradient.is_some() && active.pair.valid_pair(self.num_physical);
                PassRow {
                    start_with_a: self.starts_with_a(row, active, pass_heights),
                    is_gradient,
                    direct_sequence,
                    // Pre-resolve non-gradient rows when gradient is dominant to get a consistent extruder across all sub-passes
                    // (gradient's swapped pass heights would cause height-weighted resolve to scatter).
                    extruder: (dominant_is_gradient && !is_gradient)
                        .then(|| {
                            let cadence_index = if row.uses_pair_cycle() { 0 } else { row.cadence_index };
                            self.resolve(row, cadence_index, interval.z_hi, interval.base_height)
                        })
                        .filter(|&extruder| extruder != 0),
                    done: false,
                }
            })
            .collect();

        let mut painting_rows = active_rows.iter().filter(|active| !active.state_masks.is_empty());
        let dependency_group = match (painting_rows.next(), painting_rows.next()) {
            (Some(active), None) => active.row_idx + 1,
            _ => 0,
        };

        let mut plans = Vec::new();
        let mut z_cursor = interval.z_lo;
        for &nominal_height in pass_heights {
            if z_cursor >= interval.z_hi - EPSILON {
                break;
            }
            let pass_idx = plans.len();
            let pass_height = nominal_height.min(interval.z_hi - z_cursor);
            let z_next = interval.z_hi.min(z_cursor + pass_height);
            let mut plan = self.plan(pass_idx, (z_cursor, z_next), pass_height, (dependency_group, pass_idx));

            for (active, pass_row) in active_rows.iter().zip(&mut pass_rows).filter(|(active, _)| !active.state_masks.is_empty()) {
                // Non-gradient rows on gradient-dominant layers: assign to first pass only (skip A/B alternation on swapped heights).
                let alternates = pass_row.is_gradient || !dominant_is_gradient;
                if !alternates && pass_row.done {
                    continue;
                }
                let row = &mut rows[active.row_idx];
                let mut target_extruder = match &pass_row.direct_sequence {
                    Some(sequence) => sequence.get(pass_idx).copied().unwrap_or(0),
                    None if alternates => self.alternate(&active.pair, pass_row.start_with_a, pass_idx),
                    None => 0,
                };
                if target_extruder == 0 {
                    target_extruder =
                        pass_row.extruder.unwrap_or_else(|| self.resolve(row, row.cadence_index, plan.print_z, plan.flow_height));
                }
                if self.paint(&mut plan, target_extruder, &active.state_masks) && !pass_row.is_gradient {
                    pass_row.done = true;
                }
                if alternates && !row.uses_pair_cycle() && row.direct.is_none() {
                    row.cadence_index += 1;
                }
            }
            merge_all(&mut plan.painted_masks_by_extruder);
            plans.push(plan);
            z_cursor = z_next;
        }

        for active in active_rows.iter().filter(|active| !active.state_masks.is_empty()) {
            let row = &mut rows[active.row_idx];
            if row.uses_pair_cycle() {
                row.cadence_index += 1;
            }
        }
        plans
    }

    /// The loop over the layers (PrintObjectSlice.cpp:3263-4112): the passes of a layer, none if it is not divided.
    fn plan_layer(&self, rows: &mut [Row], layer: &Layer, layer_id: usize, segmentation: &[ExPolygons]) -> Vec<SubLayerPlan> {
        let interval = Interval { z_lo: layer.print_z - layer.height, z_hi: layer.print_z, base_height: layer.height };

        let mut active_rows = Vec::new();
        let mut dominant: Option<(usize, f64)> = None;
        for (row_idx, row) in rows.iter_mut().enumerate() {
            let state_masks = segmentation.get(row.state_id as usize).filter(|state_masks| !state_masks.is_empty());
            let state_masks = state_masks.filter(|_| row.state_id != 0 && local_z_eligible_mixed_row(row.mf));
            if state_masks.is_some() && !row.active_prev_layer {
                row.direct_error_mm.fill(0.0);
                row.cadence_index = 0;
            }
            row.active_prev_layer = state_masks.is_some();
            let Some(state_masks) = state_masks else { continue };

            let mixed_area = area_expolygons(state_masks).abs();
            if dominant.is_none_or(|(_, dominant_area)| mixed_area > dominant_area) {
                dominant = Some((active_rows.len(), mixed_area));
            }
            let gradient = row.gradient_heights(layer_id, interval.base_height);
            active_rows.push(ActiveRow {
                row_idx,
                // Non-gradient rows pass through the normal extrusion path when Local-Z is off.
                state_masks: if gradient.is_some() || self.local_z_mode { merged(state_masks.clone()) } else { ExPolygons::new() },
                pair: row.active_pair(),
                gradient,
            });
        }
        let Some((dominant_idx, _)) = dominant else { return Vec::new() };

        // The first layer is not divided.
        if layer_id > 0 && active_rows.len() > 1 {
            let pass_heights: Vec<Vec<f64>> =
                active_rows.iter().map(|active| self.pass_heights(&rows[active.row_idx], active, interval.base_height)).collect();
            if pass_heights.iter().any(|passes| passes.len() > 1) {
                return self.isolated_plans(rows, &active_rows, pass_heights, interval);
            }
        }
        if layer_id > 0 {
            let dominant = &active_rows[dominant_idx];
            let dominant_is_gradient = rows[dominant.row_idx].direct.is_none() && dominant.gradient.is_some();
            let mut pass_heights = self.pass_heights(&rows[dominant.row_idx], dominant, interval.base_height);
            // Keep auto local-Z 2-pass cadence order stable across layers even if the dominant mixed row changes. Per-row phase
            // assignment still controls which filament gets pass-0 vs pass-1. Skip for gradient rows, whose pass[0]/pass[1]
            // assignment is intentional.
            // PrintObjectSlice.cpp:3576-3586. Ordinary two-color rows keep the planner's A/B order, just like isolated
            // rows. Sorting only single-row layers by height reverses their cadence
            // when a neighboring mixed region starts or ends.
            // Retain the existing height ordering for multicolor and pair-cycle rows.
            let uses_multicolor_order =
                !crate::pin_e8f1aa0!("LOCAL_Z") || rows[dominant.row_idx].direct.is_some() || rows[dominant.row_idx].uses_pair_cycle();
            if uses_multicolor_order && !dominant_is_gradient && !self.has_preferred_heights() && pass_heights.len() == 2 && pass_heights[0] > pass_heights[1] {
                pass_heights.swap(0, 1);
            }
            if pass_heights.len() > 1 {
                return self.shared_plans(rows, &active_rows, &pass_heights, interval, dominant_is_gradient);
            }
        }

        // The layer is printed as it is, and the rows go on in their cadence.
        for active in active_rows.iter().filter(|active| !active.state_masks.is_empty()) {
            let row = &mut rows[active.row_idx];
            if let Some((ids, weights)) = &row.direct {
                build_local_z_direct_multicolor_sequence(ids, weights, &[interval.base_height], &mut row.direct_error_mm);
            } else {
                row.cadence_index += 1;
            }
        }
        Vec::new()
    }
}

fn merge_all(masks_by_extruder: &mut [ExPolygons]) {
    for masks in masks_by_extruder {
        *masks = merged(std::mem::take(masks));
    }
}

/// PrintObjectSlice.cpp:3029-4145 `template<typename ThrowOnCancel> static void build_local_z_plan(PrintObject &print_object,
/// const std::vector<std::vector<ExPolygons>> &segmentation, ThrowOnCancel throw_on_cancel)`
fn build_local_z_plan(object: &PrintObject, segmentation: &[Vec<ExPolygons>]) -> Option<LocalZPlan> {
    if object.layers().is_empty() || segmentation.len() != object.layers().len() {
        return None;
    }
    let print_cfg = object.print_config.engine_options.get();
    let mixed_mgr = mixed_filament_manager(print_cfg);
    let local_z_mode = print_cfg.boolean("dithering_local_z_mode");
    let is_gradient_row = |mf: &MixedFilament| mf.gradient_enabled && mf.component_a != mf.component_b;
    // Gradient rows require Local-Z sublayer splitting even when the user-facing Local-Z toggle is off.
    if !local_z_mode && !mixed_mgr.mixed_filaments().iter().any(is_gradient_row) {
        return None;
    }
    let num_physical = print_cfg.strings("filament_colour").len();
    if num_physical == 0 {
        return None;
    }
    let mixed_lower = print_cfg.float("mixed_filament_height_lower_bound").max(0.01f32 as f64);
    let planner = Planner {
        mixed_mgr: &mixed_mgr,
        num_physical,
        local_z_mode,
        mixed_lower,
        mixed_upper: print_cfg.float("mixed_filament_height_upper_bound").max(mixed_lower),
        preferred_a: print_cfg.float("mixed_color_layer_height_a").max(0.),
        preferred_b: print_cfg.float("mixed_color_layer_height_b").max(0.),
    };
    let direct_multicolor = print_cfg.boolean("dithering_local_z_direct_multicolor") && !planner.has_preferred_heights();

    // The filament of each row. A row that is not enabled has none.
    let mut state_ids = vec![0; mixed_mgr.mixed_filaments().len()];
    for state_id in num_physical as u32 + 1..=mixed_mgr.total_filaments(num_physical) as u32 {
        if let Some(row_idx) = mixed_mgr.mixed_index_from_filament_id(state_id, num_physical) {
            state_ids[row_idx] = state_id;
        }
    }
    let mut rows: Vec<Row> = mixed_mgr
        .mixed_filaments()
        .iter()
        .zip(state_ids)
        .map(|(mf, state_id)| {
            let direct = direct_multicolor.then(|| local_z_direct_multicolor_row(mf, num_physical)).flatten();
            let is_active = |channels: &Vec<ExPolygons>| state_id != 0 && channels.get(state_id as usize).is_some_and(|state_masks| !state_masks.is_empty());
            let gradient_layers = is_gradient_row(mf)
                .then(|| Some((segmentation.iter().position(is_active)?, segmentation.iter().rposition(is_active)?)))
                .flatten();
            Row {
                mf,
                state_id,
                direct_error_mm: Vec::new(),
                pair_cycle: if direct.is_some() { Vec::new() } else { build_local_z_pair_cycle_for_row(mf, num_physical) },
                direct,
                gradient_layers,
                cadence_index: 0,
                active_prev_layer: false,
            }
        })
        .collect();

    let layers = object
        .layers()
        .iter()
        .zip(segmentation)
        .enumerate()
        .map(|(layer_id, (layer, channels))| planner.plan_layer(&mut rows, layer, layer_id, channels))
        .collect();
    Some(LocalZPlan { layers })
}

fn whole_objects(object: &PrintObject) -> bool {
    object.print_config.engine_options.get().boolean("dithering_local_z_whole_objects")
}

/// PrintObjectSlice.cpp:5297-5301: the plan of a painted object, from the areas of its filaments
pub fn plan_painted_object(object: &mut PrintObject, segmentation: &[Vec<ExPolygons>]) {
    let plan = if whole_objects(object) {
        build_local_z_plan(object, &local_z_planner_segmentation_with_whole_object_mixed_wall(object, segmentation))
    } else {
        build_local_z_plan(object, segmentation)
    };
    object.engine_plan = plan.map(|plan| Arc::new(plan) as _);
}

/// PrintObjectSlice.cpp:5307-5312: the plan of an object whose regions print with mixed filaments, if it has none from its paint
pub fn plan_whole_object(object: &mut PrintObject) {
    if !whole_objects(object) || LocalZPlan::of(object).is_some() {
        return;
    }
    let segmentation = whole_object_local_z_segmentation_by_mixed_wall(object);
    if !segmentation.is_empty() {
        object.engine_plan = build_local_z_plan(object, &segmentation).map(|plan| Arc::new(plan) as _);
    }
}
