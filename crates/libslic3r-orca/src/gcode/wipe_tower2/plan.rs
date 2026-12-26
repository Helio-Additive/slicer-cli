//! WipeTower2.cpp:2203-2650 and WipeTower.hpp:744-775: the plan of the prime tower's layers and tool changes, and the
//! generation of the whole tower.

use super::*;
use crate::gcode::tool_ordering::get_flush_volumes_matrix;
use crate::gcode::wipe_tower::combine_sparse_wipe_tower_layers;
use libslic3r::gcode::wipe_tower::align_ceil;

/// WipeTower2.hpp:414-424 `struct WipeTowerInfo::ToolChange`
#[derive(Debug, Clone, Copy)]
pub struct ToolChange {
    pub old_tool: usize,
    pub new_tool: usize,
    pub required_depth: f32,
    pub ramming_depth: f32,
    pub first_wipe_line: f32,
    pub wipe_volume: f32,
    pub wipe_volume_total: f32,
}

/// WipeTower2.hpp:413-436 `struct WipeTowerInfo`
#[derive(Debug, Clone)]
pub struct WipeTowerInfo {
    /// z position of the layer
    pub z: f32,
    /// layer height
    pub height: f32,
    /// depth of the layer based on all layers above
    pub depth: f32,
    /// Folded into a later, thicker layer, so this one prints nothing at all.
    pub combined_away: bool,
    pub tool_changes: Vec<ToolChange>,
}

impl WipeTowerInfo {
    pub fn toolchanges_depth(&self) -> f32 {
        self.tool_changes.iter().fold(0., |sum, a| sum + a.required_depth)
    }
}

/// WipeTower2.cpp:2203-2247: `wipe_volumes[from][to]` of the configuration.
pub fn extract_wipe_volumes(config: &DynamicPrintConfig) -> Vec<Vec<f32>> {
    // flush_volumes_matrix holds one filaments x filaments block per nozzle, so the filament count is sqrt(size / nozzles).
    // One tower serves every nozzle and the filament to nozzle assignment is only decided later by ToolOrdering, so fold the
    // blocks with std::max: the depth reserved here has to cover the worst nozzle. With a single nozzle the fold has one term.
    let raw_matrix = config.floats("flush_volumes_matrix");
    let mut nozzle_nums = config.floats("nozzle_diameter").len().max(1);
    let filaments_of = |size: usize| ((size as f64).sqrt() + EPSILON) as usize;
    let mut number_of_extruders = filaments_of(raw_matrix.len() / nozzle_nums);
    if number_of_extruders * number_of_extruders * nozzle_nums != raw_matrix.len() {
        // Saved for a different nozzle count (older project, or the printer was just switched): fall back to reading the whole
        // option as one block, as this did before.
        nozzle_nums = 1;
        number_of_extruders = filaments_of(raw_matrix.len());
    }

    // The values shall only be used when SEMM is enabled. The purging for other printers is determined by
    // filament_minimal_purge_on_wipe_tower.
    let purge = config.boolean("purge_in_prime_tower") && config.boolean("single_extruder_multi_material");

    // Extract purging volumes for each extruder pair, each nozzle's block scaled by its own multiplier:
    let mut wipe_volumes = vec![vec![0_f32; number_of_extruders]; number_of_extruders];
    if purge {
        for nozzle_id in 0..nozzle_nums {
            let block = get_flush_volumes_matrix(raw_matrix, nozzle_id, nozzle_nums);
            let scale = config.float_at("flush_multiplier", nozzle_id);
            for (i, row) in wipe_volumes.iter_mut().enumerate() {
                for (j, volume) in row.iter_mut().enumerate() {
                    *volume = cpp_max(*volume, (block[i * number_of_extruders + j] as f32 as f64 * scale) as f32);
                }
            }
        }
    }

    // Also include filament_minimal_purge_on_wipe_tower. This is needed for the preview.
    for row in &mut wipe_volumes {
        for (j, volume) in row.iter_mut().enumerate() {
            *volume = cpp_max(*volume, config.float_at("filament_minimal_purge_on_wipe_tower", j) as f32);
        }
    }
    wipe_volumes
}

/// WipeTower2.cpp:2263-2269
fn get_wipe_depth(volume: f32, layer_height: f32, perimeter_width: f32, extra_flow: f32, extra_spacing: f32, width: f32) -> f32 {
    let length_to_extrude = cpp_max(volume_to_length(volume, perimeter_width, layer_height) / extra_flow, 0.);
    ((length_to_extrude / width) as i32 + 1) as f32 * perimeter_width * extra_spacing
}

/// WipeTower2.cpp:2436-2454
fn merge_tcr(first: &ToolChangeResult, second: &ToolChangeResult) -> ToolChangeResult {
    let mut out = first.clone();
    out.is_contact = first.is_contact || second.is_contact;
    if first.end_pos != second.start_pos {
        out.gcode += &format!(
            "G1 X{} Y{} F7200\n",
            float_to_string_decimal_point(second.start_pos.x as f64, 3),
            float_to_string_decimal_point(second.start_pos.y as f64, 3)
        );
    }
    out.gcode += &second.gcode;
    out.extrusions.extend_from_slice(&second.extrusions);
    out.end_pos = second.end_pos;
    out.wipe_path = second.wipe_path.clone();
    out.new_tool = second.new_tool;
    out
}

impl WipeTower2 {
    /// WipeTower2.cpp:2272-2292: appends a toolchange into m_plan and calculates neccessary depth of the corresponding box
    pub fn plan_toolchange(&mut self, z_par: f32, layer_height_par: f32, old_tool: usize, new_tool: usize, wipe_volume: f32) {
        if self.m_plan.last().map_or(true, |layer| layer.z + WT_EPSILON < z_par) {
            // if we moved to a new layer, we'll add it to m_plan first
            self.m_plan.push(WipeTowerInfo { z: z_par, height: layer_height_par, depth: 0., combined_away: false, tool_changes: Vec::new() });
        }

        let layer = self.m_plan.len() - 1;
        if self.m_first_layer_idx.is_none() && (!self.m_sparse_layers_skipped || old_tool != new_tool || layer == 0) {
            self.m_first_layer_idx = Some(layer);
        }

        if old_tool == new_tool {
            // new layer without toolchanges - we are done
            return;
        }

        // this is an actual toolchange - let's calculate depth to reserve on the wipe tower
        let first_layer_plan = Some(layer) == self.m_first_layer_idx;
        let tool_change = self.set_toolchange(old_tool, new_tool, layer_height_par, wipe_volume, first_layer_plan);
        self.m_plan[layer].tool_changes.push(tool_change);
    }

    /// `m_wipe_tower_width - 3*m_perimeter_width`: the width we draw into
    fn drawn_width(&self) -> f32 {
        (-3_f32).mul_add(self.m_perimeter_width, self.m_wipe_tower_width)
    }

    /// The spacing of the rows that `toolchange_wipe` advances by, as a multiple of the width of a line: on the first layer
    /// without the extra spacing.
    fn planning_spacing(&self, first_layer_plan: bool) -> f32 {
        if first_layer_plan {
            self.m_extra_flow
        } else {
            self.m_extra_spacing_wipe
        }
    }

    /// WipeTower2.cpp:2294-2336: computes the depth reserved for a toolchange.
    fn set_toolchange(&self, old_tool: usize, new_tool: usize, layer_height: f32, wipe_volume: f32, first_layer_plan: bool) -> ToolChange {
        let pw = self.m_perimeter_width;
        let old = &self.m_filpar[old_tool];
        let width = self.drawn_width();
        let ramming_speed = old.ramming_speed.iter().fold(0_f32, |sum, speed| sum + speed);
        let length_to_extrude = volume_to_length(
            (if self.m_semm { 0.25 } else { old.multitool_ramming_time }) * ramming_speed,
            pw * old.ramming_line_width_multiplicator,
            layer_height,
        );
        // Orca: Reserve ramming depth only when toolchange_unload() will actually ram, otherwise the unprinted reservation
        // leaves blank bands between the purge boxes.
        let do_ramming = self.tool_ramming_enabled(old_tool);
        // Orca: with the gap wall on a multi-tool printer the ram band is quantized up to the whole reserved rows and the wipe
        // restarts at the left-edge boundary on a fresh row below it (BBL parity: the old-tool purge is whole rows and the
        // wipe always starts at the box corner, where the entry scrub runs).
        let boundary_wipe_start = self.boundary_wipe_start_enabled(old_tool);
        let full_lines = (length_to_extrude / width) as i32;
        let ramming_depth = if do_ramming {
            (full_lines + 1) as f32 * (pw * old.ramming_line_width_multiplicator * old.ramming_step_multiplicator) * self.m_extra_spacing_ramming
        } else {
            0.
        };
        // first_wipe_line rides for free on the last (partially used) ramming row, which is already covered by ramming_depth.
        // Without ramming that row does not exist (and with a boundary wipe start the ram band is quantized to whole rows), so
        // the whole wipe volume needs reserved wiping depth.
        let first_wipe_line = if do_ramming && !boundary_wipe_start {
            -width.mul_add(length_to_extrude / width - full_lines as f32, -width)
        } else {
            0.
        };

        let first_wipe_volume = length_to_volume(first_wipe_line, pw * self.m_extra_flow, layer_height);

        // ORCA: Keep wipe-depth planning consistent with toolchange_wipe(), so reserved depth matches consumed depth and
        // first-layer purge segments do not leave visible gaps.
        let wiping_depth =
            get_wipe_depth(wipe_volume - first_wipe_volume, layer_height, pw, self.m_extra_flow, self.planning_spacing(first_layer_plan), width);

        ToolChange {
            old_tool,
            new_tool,
            required_depth: ramming_depth + wiping_depth,
            ramming_depth,
            first_wipe_line,
            wipe_volume,
            wipe_volume_total: wipe_volume,
        }
    }

    /// WipeTower2.cpp:2340-2364: calculates the depth of all layers and propagates it downwards.
    fn plan_tower(&mut self) {
        let pw = self.m_perimeter_width;
        // Calculate m_wipe_tower_depth (maximum depth for all the layers) and propagate depths downwards
        self.m_wipe_tower_depth = 0.;
        for layer in &mut self.m_plan {
            layer.depth = 0.;
        }
        self.m_wipe_tower_height = self.m_plan.last().map_or(0., |layer| layer.z);
        self.m_current_height = 0.;

        for layer_index in (0..self.m_plan.len()).rev() {
            let this_layer_depth = cpp_max(self.m_plan[layer_index].depth, self.m_plan[layer_index].toolchanges_depth());
            self.m_plan[layer_index].depth = this_layer_depth;

            if this_layer_depth > self.m_wipe_tower_depth - pw {
                self.m_wipe_tower_depth = this_layer_depth + pw;
            }

            for layer in self.m_plan[..layer_index].iter_mut().rev() {
                if layer.depth - this_layer_depth < 2. * pw {
                    layer.depth = this_layer_depth;
                }
            }
        }
    }

    /// The function `recompute_toolchange` of `save_on_last_wipe` (WipeTower2.cpp:2383-2404)
    fn recompute_toolchange(&mut self, tool_change: usize, volume_to_save: f32) {
        let layer = self.layer_info();
        let height = layer.height;
        let mut toolchange = layer.tool_changes[tool_change];
        let minimal_purge = self.m_filpar[toolchange.new_tool].filament_minimal_purge_on_wipe_tower;
        let pw = self.m_perimeter_width;
        let volume_left_to_wipe = cpp_max(minimal_purge, toolchange.wipe_volume_total - volume_to_save);
        let volume_we_need_depth_for =
            cpp_max(0., volume_left_to_wipe - length_to_volume(toolchange.first_wipe_line, pw * self.m_extra_flow, height));

        // ORCA: Keep wipe-depth planning consistent with toolchange_wipe().
        let planning_spacing = self.planning_spacing(self.is_first_layer());
        let depth_to_wipe = get_wipe_depth(volume_we_need_depth_for, height, pw, self.m_extra_flow, planning_spacing, self.drawn_width());

        toolchange.required_depth = toolchange.ramming_depth + depth_to_wipe;
        toolchange.wipe_volume = volume_left_to_wipe;
        self.m_plan[self.m_layer_info].tool_changes[tool_change] = toolchange;
    }

    /// WipeTower2.cpp:2366-2423: goes through m_plan, calculates border and finish_layer extrusions and subtracts them from
    /// last wipe
    fn save_on_last_wipe(&mut self) -> Result<(), String> {
        for layer in 0..self.m_plan.len() {
            self.m_layer_info = layer;
            self.set_layer(self.m_plan[layer].z, self.m_plan[layer].height);
            if self.m_plan[layer].tool_changes.is_empty() {
                // we have no way to save anything on an empty layer
                continue;
            }

            // Which toolchange will finish_layer extrusions be subtracted from?
            let idx = self.first_toolchange_to_nonsoluble_nonsupport(&self.m_plan[layer].tool_changes);

            if idx.is_none() {
                // In this case, finish_layer will be called at the very beginning.
                self.finish_layer()?;
            }

            for i in 0..self.m_plan[layer].tool_changes.len() {
                let new_tool = self.m_plan[layer].tool_changes[i].new_tool;
                self.tool_change(Some(new_tool));

                if Some(i) == idx {
                    let length = self.finish_layer()?.total_extrusion_length_in_plane();
                    self.recompute_toolchange(i, length_to_volume(length, self.m_perimeter_width, self.m_plan[layer].height));
                } else if self.m_plan[layer].tool_changes[i].wipe_volume < self.m_filpar[new_tool].filament_minimal_purge_on_wipe_tower {
                    // Keep filament_minimal_purge_on_wipe_tower enforced for toolchanges that get no finish-layer saving, e.g. a
                    // support/soluble filament skipped as the finish filament above. Recomputing only when the clamp binds
                    // leaves all other toolchanges with their planned values bit-for-bit.
                    self.recompute_toolchange(i, 0.);
                }
            }
        }
        self.m_layer_info = self.m_plan.len();
        Ok(())
    }

    /// WipeTower2.cpp:2426-2434: the index of the toolchange whose new filament should print the layer's finish extrusions
    /// (sparse infill + wall + brim), or `None` to print them with the layer's incoming filament before any toolchange
    /// happens. Support and soluble filaments bond poorly to the material printed on top of them, so they must not print the
    /// tower's shell when another filament is available on the layer.
    fn first_toolchange_to_nonsoluble_nonsupport(&self, tool_changes: &[ToolChange]) -> Option<usize> {
        let first = tool_changes.first()?;

        // If a specific wipe tower filament is forced, use it to decide where to finish the layer.
        if self.m_wipe_tower_filament > 0 {
            return tool_changes.iter().position(|tch| !self.m_filpar[tch.new_tool].is_soluble);
        }

        let is_wall_filament = |tool: usize| !self.m_filpar[tool].is_soluble && !self.m_filpar[tool].is_support;
        let found = tool_changes.iter().position(|tch| is_wall_filament(tch.new_tool));
        if found.is_some() || is_wall_filament(first.old_tool) {
            return found;
        }
        // Only support/soluble filaments on this layer: keep the first toolchange so the finish-layer saving and the
        // minimal-purge clamp still apply to it (Orca depth and wipe volume accounting, see save_on_last_wipe()).
        Some(0)
    }

    /// WipeTower2.cpp:2462-2475: precomputes, for every plan layer, the wall openings ("skip points") at each toolchange's
    /// entry position. `toolchange_entry_pos` reproduces from the finalized plan where `tool_change` will start, so each gap
    /// coincides with the entry travel's target.
    fn compute_wall_skip_points(&mut self) {
        self.m_wall_skip_points = self
            .m_plan
            .iter()
            .enumerate()
            .map(|(layer_id, layer)| {
                let mut depth_traversed = 0.;
                let entry = |toolchange: &ToolChange| {
                    let pos = self.toolchange_entry_pos(depth_traversed, toolchange.ramming_depth, Some(layer_id) == self.m_first_layer_idx);
                    depth_traversed += toolchange.required_depth;
                    pos
                };
                layer.tool_changes.iter().map(entry).collect()
            })
            .collect();
    }

    /// WipeTower.hpp:746-774 `combine_sparse_wipe_tower_plan(m_plan, m_filpar, m_first_layer_idx, m_current_tool)`
    fn combine_sparse_wipe_tower_plan(&mut self) {
        // A layer with no toolchange prints with the filament the layer below left loaded.
        let mut tool = self.m_plan.iter().find_map(|layer| layer.tool_changes.first()).map_or(self.m_current_tool, |tch| tch.old_tool);
        let mut heights: Vec<f32> = self.m_plan.iter().map(|layer| layer.height).collect();
        let sparse: Vec<bool> = self.m_plan.iter().map(|layer| layer.tool_changes.is_empty()).collect();
        let mut caps = Vec::with_capacity(self.m_plan.len());
        for layer in &self.m_plan {
            caps.push(self.m_filpar.get(tool).map_or(0., |par| par.max_layer_height));
            if let Some(last) = layer.tool_changes.last() {
                tool = last.new_tool;
            }
        }

        let combined_away = combine_sparse_wipe_tower_layers(&mut heights, &sparse, &caps, self.m_first_layer_idx);
        for ((layer, height), combined_away) in self.m_plan.iter_mut().zip(heights).zip(combined_away) {
            layer.height = height;
            layer.combined_away = combined_away;
        }
    }

    /// WipeTower2.cpp:2479-2631: processes vector m_plan and calls respective functions to generate G-code for the wipe tower
    pub fn generate(&mut self) -> Result<Vec<Vec<ToolChangeResult>>, String> {
        let mut result = Vec::new();
        if self.m_plan.is_empty() {
            return Ok(result);
        }

        // Before planning: the layer heights this rewrites feed the extrusion flow of every later pass.
        if self.m_sparse_layers_combined {
            self.combine_sparse_wipe_tower_plan();
        }

        self.plan_tower();
        for _ in 0..5 {
            self.save_on_last_wipe()?;
            self.plan_tower();
        }

        if self.m_wall_type == WipeTowerWallType::WtwRib.to_int() {
            // Rib wall: force a square tower like WipeTower::plan_tower_new(), ignoring the configured prime_tower_width (the
            // GUI greys it out in rib mode). The planned depths already include the extra-spacing factors, so sqrt(depth *
            // width) preserves the purge area. Replan every toolchange for the new width, then re-derive the depths.
            let max_depth = self.m_plan.iter().fold(0., |max_depth, layer| cpp_max(max_depth, layer.depth));
            if max_depth as f64 > EPSILON {
                self.m_wipe_tower_width = align_ceil((max_depth * self.m_wipe_tower_width).sqrt(), self.m_perimeter_width);
                for idx in 0..self.m_plan.len() {
                    let layer = &self.m_plan[idx];
                    let first_layer_plan = Some(idx) == self.m_first_layer_idx;
                    let tool_changes = layer
                        .tool_changes
                        .iter()
                        .map(|tch| self.set_toolchange(tch.old_tool, tch.new_tool, layer.height, tch.wipe_volume, first_layer_plan))
                        .collect();
                    self.m_plan[idx].tool_changes = tool_changes;
                }
                self.plan_tower();
            }

            // Like WipeTower::plan_tower_new(): extend the ribs instead of the tower when the tower is smaller than the
            // height-based stability minimum.
            let min_depth = WipeTower::get_limit_depth_by_height(self.m_wipe_tower_height);
            if self.m_wipe_tower_depth as f64 + EPSILON < min_depth as f64 {
                self.m_rib_length = cpp_max(self.m_rib_length, min_depth * std::f32::consts::SQRT_2);
            }
        }

        let diagonal = writer::hypot_f(self.m_wipe_tower_depth, self.m_wipe_tower_width);
        self.m_rib_length = cpp_max(self.m_rib_length, diagonal);
        self.m_rib_length += self.m_extra_rib_length;
        // a negative extra length must not shrink the ribs below the diagonal
        self.m_rib_length = cpp_max(diagonal, self.m_rib_length);
        // Ensure that the rib wall of the wipetower are attached to the infill.
        self.m_rib_width = cpp_min(self.m_rib_width, cpp_min(self.m_wipe_tower_depth, self.m_wipe_tower_width) / 2.);

        if self.m_use_gap_wall {
            self.compute_wall_skip_points();
        }

        self.m_layer_info = 0;
        self.m_current_height = 0.;

        // we don't know which extruder to start with - we'll set it according to the first toolchange
        if let Some(first) = self.m_plan.iter().find_map(|layer| layer.tool_changes.first()) {
            self.m_current_tool = first.old_tool;
        }

        self.m_used_filament_length.fill(0.); // reset used filament stats
        self.m_used_filament_length_until_layer.push((0., self.m_used_filament_length.clone()));

        self.m_old_temperature = -1; // reset last temperature written in the gcode

        for layer_idx in 0..self.m_plan.len() {
            let layer = self.m_plan[layer_idx].clone();
            let mut layer_result: Vec<ToolChangeResult> = Vec::new();
            self.set_layer(layer.z, layer.height);
            self.m_internal_rotation += 180.;

            let layer_depth = self.layer_info().depth;
            if layer_depth < self.m_wipe_tower_depth - self.m_perimeter_width {
                self.m_y_shift = (self.m_wipe_tower_depth - layer_depth - self.m_perimeter_width) / 2.;
            }

            let idx = self.first_toolchange_to_nonsoluble_nonsupport(&layer.tool_changes);
            let mut finish_layer_tcr = ToolChangeResult::default();

            if idx.is_none() {
                // if there is no toolchange switching to non-soluble, finish layer will be called at the very beginning. That's
                // the last possibility where a nonsoluble tool can be.
                finish_layer_tcr = self.finish_layer()?;
            }

            for (i, tch) in layer.tool_changes.iter().enumerate() {
                layer_result.push(self.tool_change(Some(tch.new_tool)));
                if Some(i) == idx {
                    // finish_layer will be called after this toolchange
                    finish_layer_tcr = self.finish_layer()?;
                }
            }

            if layer_result.is_empty() {
                // there is nothing to merge finish_layer with
                layer_result.push(finish_layer_tcr);
            } else if let Some(idx) = idx {
                layer_result[idx] = merge_tcr(&layer_result[idx], &finish_layer_tcr);
            } else {
                layer_result[0] = merge_tcr(&finish_layer_tcr, &layer_result[0]);
                layer_result[0].force_travel = true;
            }

            if layer.combined_away {
                for tcr in &mut layer_result {
                    tcr.combined_away = true;
                }
            }

            result.push(layer_result);

            if self.m_used_filament_length_until_layer.last().map_or(true, |last| last.0 != layer.z) {
                self.m_used_filament_length_until_layer.push(Default::default());
            }
            if let Some(last) = self.m_used_filament_length_until_layer.last_mut() {
                *last = (layer.z, self.m_used_filament_length.clone());
            }
        }
        Ok(result)
    }

    /// WipeTower2.cpp:2635-2646
    pub fn get_z_and_depth_pairs(&self) -> Vec<(f32, f32)> {
        let mut out = vec![(0., self.m_wipe_tower_depth)];
        for wti in &self.m_plan {
            if wti.depth < out[out.len() - 1].1 - WT_EPSILON {
                out.push((wti.z, wti.depth));
            }
        }
        if out[out.len() - 1].0 < self.m_wipe_tower_height - WT_EPSILON {
            out.push((self.m_wipe_tower_height, 0.));
        }
        out
    }
}
