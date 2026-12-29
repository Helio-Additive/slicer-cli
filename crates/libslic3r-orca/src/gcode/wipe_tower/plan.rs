//! WipeTower.cpp:3107-3500 and 4425-5140: the plan of the tower of type 1. The filaments are sorted into blocks by how well they
//! stick to each other, and `generate_new` lets every layer print its tool changes, its walls and what they leave free.

use super::*;
use libslic3r::gcode::wipe_tower::{align_ceil, align_round, is_valid_gcode, LibcxxHashMapI32, WipeTower as TowerRules};
use std::collections::BTreeSet;

/// WipeTower.cpp:1693
const WRAPPING_WIPE_TOWER_DEPTH: f32 = 10.;

/// How many layers below an interface get the opening of its tool change too, WipeTower.cpp:3428
const PRE_ACCESS_LAYER: usize = 4;

/// WipeTower.hpp:437: contact layers should be solid and reduce the feedrate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum WipeTowerLayerType {
    Normal,
    Contact,
    Solid,
    ContactUp,
}

/// WipeTower.hpp:439-452 `struct WipeTowerBlock`
#[derive(Debug, Clone)]
pub(super) struct WipeTowerBlock {
    pub filament_adhesiveness_category: i32,
    pub layer_depths: Vec<f32>,
    /// the start pos of finish frame for every layer
    pub finish_depth: Vec<f32>,
    /// type of the layer, normal, Contact or Solid
    pub layers_type: Vec<WipeTowerLayerType>,
    pub depth: f32,
    pub start_depth: f32,
    pub cur_depth: f32,
    pub last_filament_change_id: Option<usize>,
    pub last_nozzle_change_id: Option<usize>,
}

/// WipeTower.hpp:679-697 `struct WipeTowerInfo::ToolChange`
#[derive(Debug, Clone, Copy)]
pub(super) struct ToolChange {
    pub old_tool: usize,
    pub new_tool: usize,
    pub required_depth: f32,
    pub wipe_volume: f32,
    pub wipe_length: f32,
    pub nozzle_change_depth: f32,
    pub nozzle_change_length: f32,
    pub purge_volume: f32,
}

/// WipeTower.hpp:678-711 `struct WipeTowerInfo`: a layer of the plan.
#[derive(Debug, Clone)]
pub(super) struct WipeTowerInfo {
    /// z position of the layer
    pub z: f32,
    /// layer height
    pub height: f32,
    /// depth of the layer based on all layers above
    pub depth: f32,
    pub extra_spacing: f32,
    pub extruder_fill: bool,
    /// Folded into a later, thicker layer, so this one prints nothing at all.
    pub combined_away: bool,
    pub tool_changes: Vec<ToolChange>,
}

impl WipeTowerInfo {
    pub fn toolchanges_depth(&self) -> f32 {
        self.tool_changes.iter().fold(0., |sum, a| sum + a.required_depth)
    }
}

/// `struct BlockInfo` of `calc_block_infill_gap`
#[derive(Debug, Clone, Copy, Default)]
struct BlockInfo {
    has_ramming: bool,
    has_reverse_travel: bool,
    depth: f32,
}

/// WipeTower.hpp:646-650
fn length_to_volume(length: f32, line_width: f32, layer_height: f32) -> f32 {
    cpp_max(0., length * (layer_height * (-layer_height).mul_add(SQUISH, line_width)))
}

/// `is_approx` of floats
fn is_approx(value: f32, test_value: f32) -> bool {
    (value as f64 - test_value as f64).abs() < (EPSILON as f32) as f64
}

impl WipeTower {
    /// WipeTower.cpp:3107-3132, with the spacing of the lines as `plan_toolchange` (3176-3189) and `set_toolchange` have it.
    fn plan_of_toolchange(&self, old_tool: usize, new_tool: usize, layer_height: f32, volumes: (f32, f32), layer_id: usize, gaps: (f32, f32), nozzle_change_width: f32) -> ToolChange {
        let (wipe_volume, purge_volume) = volumes;
        let width = self.m_wipe_tower_width - 2. * self.m_perimeter_width;
        let length_to_extrude = volume_to_length(wipe_volume, self.m_perimeter_width, layer_height);
        let mut depth = (length_to_extrude / width).ceil() * gaps.0;

        let mut nozzle_change_depth = 0.;
        let mut nozzle_change_length = 0.;
        if self.is_need_ramming(old_tool, new_tool, layer_id) {
            let lengths = if self.is_same_extruder(old_tool, new_tool, layer_id) { &self.m_filament_change_length_nc } else { &self.m_filament_change_length };
            let filament_change_length = at_or_front(lengths, old_tool) as f32;
            let length = filament_change_length as f64 / self.nozzle_change_extrusion_flow(layer_height) as f64;
            let nozzle_change_line_count = (length / nozzle_change_width as f64).ceil() as i32;
            nozzle_change_depth = nozzle_change_line_count as f32 * gaps.1;
            depth += nozzle_change_depth;
            nozzle_change_length = length as f32;
        }
        ToolChange {
            old_tool,
            new_tool,
            required_depth: depth,
            wipe_volume,
            wipe_length: length_to_extrude,
            nozzle_change_depth,
            nozzle_change_length,
            purge_volume,
        }
    }

    /// Plans every tool change again with the width of the tower and the gaps of the blocks as they are now: the calls of
    /// `set_toolchange` in 4836-4840 and 4866-4870.
    fn set_toolchanges(&mut self) {
        for idx in 0..self.m_plan.len() {
            let height = self.m_plan[idx].height;
            for i in 0..self.m_plan[idx].tool_changes.len() {
                let ToolChange { old_tool, new_tool, wipe_volume, purge_volume, .. } = self.m_plan[idx].tool_changes[i];
                let gaps = (self.get_block_gap_width(new_tool, false), self.get_block_gap_width(old_tool, true));
                let nozzle_change_width = self.m_wipe_tower_width - (self.m_nozzle_change_perimeter_width + self.m_perimeter_width);
                self.m_plan[idx].tool_changes[i] =
                    self.plan_of_toolchange(old_tool, new_tool, height, (wipe_volume, purge_volume), idx, gaps, nozzle_change_width);
            }
        }
    }

    /// WipeTower.cpp:3134-3196: appends a toolchange into m_plan and calculates neccessary depth of the corresponding box.
    #[allow(clippy::too_many_arguments)]
    pub fn plan_toolchange(&mut self, z_par: f32, layer_height_par: f32, old_tool: usize, new_tool: usize, wipe_volume_ec: f32, wipe_volume_nc: f32, purge_volume: f32) {
        // if we moved to a new layer, we'll add it to m_plan first
        if self.m_plan.last().is_none_or(|last| last.z + WT_EPSILON < z_par) {
            self.m_plan.push(WipeTowerInfo {
                z: z_par,
                height: layer_height_par,
                depth: 0.,
                extra_spacing: 1.,
                extruder_fill: true,
                combined_away: false,
                tool_changes: Vec::new(),
            });
        }
        let layer_id = self.m_plan.len() - 1;
        if self.m_first_layer_idx.is_none() && (!self.m_sparse_layers_skipped || old_tool != new_tool) {
            self.m_first_layer_idx = Some(layer_id);
        }

        // new layer without toolchanges - we are done
        // BBS: if the wipe tower width is too small, the depth will be infinity
        if old_tool == new_tool || (self.m_wipe_tower_width - 2. * self.m_perimeter_width) as f64 <= EPSILON {
            return;
        }

        // this is an actual toolchange - let's calculate depth to reserve on the wipe tower
        let nozzle_change = self.is_same_extruder(old_tool, new_tool, layer_id) && !self.is_same_nozzle(old_tool, new_tool, layer_id);
        let wipe_volume = if nozzle_change { wipe_volume_nc } else { wipe_volume_ec };
        let gaps = (self.m_perimeter_width, self.m_nozzle_change_perimeter_width);
        let nozzle_change_width = self.m_wipe_tower_width - 2. * self.m_nozzle_change_perimeter_width;
        let tool_change = self.plan_of_toolchange(old_tool, new_tool, layer_height_par, (wipe_volume, purge_volume), layer_id, gaps, nozzle_change_width);
        self.m_plan[layer_id].tool_changes.push(tool_change);
    }

    /// WipeTower.cpp:3360-3403
    fn merge_tcr(&self, first: &ToolChangeResult, second: &ToolChangeResult) -> ToolChangeResult {
        let mut out = first.clone();
        // The travel to a tool change is inserted in GCode.cpp.
        let starts_with_tool_change = second.is_tool_change
            && is_approx(second.start_pos.x, second.tool_change_start_pos.x)
            && is_approx(second.start_pos.y, second.tool_change_start_pos.y);
        if (first.end_pos - second.start_pos).norm() > EPSILON as f32 && !starts_with_tool_change {
            out.gcode += &format!(
                "G1 X{} Y{} F{}\n",
                float_to_string_decimal_point(second.start_pos.x as f64, 3),
                float_to_string_decimal_point(second.start_pos.y as f64, 3),
                float_to_string_decimal_point(self.m_max_speed as f64, 6)
            );
        }
        out.gcode += &second.gcode;
        out.extrusions.extend_from_slice(&second.extrusions);
        out.end_pos = second.end_pos;
        out.wipe_path = second.wipe_path.clone();
        out.new_tool = second.new_tool;
        out.is_contact = first.is_contact || second.is_contact;
        if first.nozzle_change_result.gcode.is_empty() && !second.nozzle_change_result.gcode.is_empty() {
            out.nozzle_change_result = second.nozzle_change_result.clone();
        }
        if !first.is_tool_change && second.is_tool_change {
            out.is_tool_change = true;
            out.tool_change_start_pos = second.tool_change_start_pos;
        }
        // BBS
        out.purge_volume += second.purge_volume;
        out
    }

    /// Where the wall of a layer is left open for a line that starts at `depth` into the tower; a layer that is printed from the
    /// back has its first line `last_line` further, WipeTower.cpp:3459-3467 and 3498-3504.
    fn wall_skip_point(&self, layer_id: usize, depth: f32, last_line: f32) -> Vec2f {
        match layer_id % 4 {
            0 => Vec2f::new(0., depth),
            1 => Vec2f::new(self.m_wipe_tower_width, last_line),
            2 => Vec2f::new(self.m_wipe_tower_width, depth),
            _ => Vec2f::new(0., last_line),
        }
    }

    /// The opening of an interface is there on the layers below it too, WipeTower.cpp:3473-3480 and 3506-3511. The layer
    /// itself gets it once more.
    fn skip_point_below(&mut self, layer_id: usize, point: Vec2f) {
        for points in self.m_wall_skip_points[..=layer_id].iter_mut().rev().take(PRE_ACCESS_LAYER) {
            points.push(point);
        }
    }

    /// WipeTower.cpp:3405-3500 `get_all_wall_skip_points` and `get_wall_skip_points`
    fn get_all_wall_skip_points(&mut self) {
        self.m_wall_skip_points = vec![Vec::new(); self.m_plan.len()];
        for layer_id in 0..self.m_plan.len() {
            self.get_wall_skip_points(layer_id);
        }
    }

    fn get_wall_skip_points(&mut self, layer_id: usize) {
        let layer = self.m_plan[layer_id].clone();
        let mut cur_block_depth: BTreeMap<i32, f32> = BTreeMap::new();
        for tool_change in &layer.tool_changes {
            let (old_filament, new_filament) = (tool_change.old_tool, tool_change.new_tool);
            let (old_category, new_category) = (self.m_filpar[old_filament].category, self.m_filpar[new_filament].category);
            let wipe_depth = tool_change.required_depth - tool_change.nozzle_change_depth;
            let nozzle_change_depth = if self.is_valid_last_layer(old_filament, layer_id, layer.z) { tool_change.nozzle_change_depth } else { 0. };
            let Some(block) = self.get_block_by_category(new_category) else { continue };
            let start_depth = self.m_wipe_tower_blocks[block].start_depth;
            let mut process_depth = *cur_block_depth.entry(new_category).or_insert(start_depth);
            if self.is_need_ramming(new_filament, old_filament, layer_id) {
                if self.get_filament_category(new_filament) == self.get_filament_category(old_filament) {
                    process_depth += nozzle_change_depth;
                } else {
                    if !cur_block_depth.contains_key(&old_category) {
                        let Some(old_block) = self.get_block_by_category(old_category) else { continue };
                        cur_block_depth.insert(old_category, self.m_wipe_tower_blocks[old_block].start_depth);
                    }
                    *cur_block_depth.entry(old_category).or_default() += nozzle_change_depth;
                }
            }

            let infill_gap_width = self.get_block_gap_width(new_filament, false);
            let last_line = (-layer.extra_spacing).mul_add(infill_gap_width, process_depth + wipe_depth);
            let res = self.wall_skip_point(layer_id, process_depth, last_line);
            self.m_wall_skip_points[layer_id].push(res);

            cur_block_depth.insert(new_category, process_depth + wipe_depth);

            let solid_toolchange = self.m_wipe_tower_blocks[block].layers_type[layer_id] == WipeTowerLayerType::Contact;
            if solid_toolchange && self.m_enable_tower_interface_features {
                self.skip_point_below(layer_id, res);
            }
        }
        if !self.m_enable_tower_interface_features {
            return;
        }
        let pw = self.m_perimeter_width;
        for i in 0..self.m_wipe_tower_blocks.len() {
            let block = &self.m_wipe_tower_blocks[i];
            let block_depth = cur_block_depth.get(&block.filament_adhesiveness_category).copied().unwrap_or(block.start_depth);
            let layer_depth = block.layer_depths[layer_id];
            let full = block_depth as f64 + EPSILON >= (block.start_depth + layer_depth - pw) as f64;
            let untouched = ((block_depth - block.start_depth).abs() as f64) < EPSILON;
            if full || block.layers_type[layer_id] != WipeTowerLayerType::Contact || !untouched {
                continue;
            }
            let dy_skip = layer_depth - pw;
            let n_skip = (0.25_f32.mul_add(pw, dy_skip) / pw + 1.) as i32;
            let gird_depth = pw * (n_skip - 1) as f32; // in sync with finish_block_solid
            let res = self.wall_skip_point(layer_id, block_depth, block_depth + gird_depth);
            self.m_wall_skip_points[layer_id].push(res);
            self.skip_point_below(layer_id, res);
        }
    }

    /// WipeTower.cpp:4443-4463 `get_block_by_category`, without the creation of a block.
    pub(super) fn get_block_by_category(&self, filament_adhesiveness_category: i32) -> Option<usize> {
        self.m_wipe_tower_blocks.iter().position(|block| block.filament_adhesiveness_category == filament_adhesiveness_category)
    }

    /// WipeTower.cpp:4491-4496
    fn get_filament_category(&self, filament_id: usize) -> i32 {
        self.m_filament_categories.get(filament_id).copied().unwrap_or(0)
    }

    /// WipeTower.cpp:4498-4505
    fn reset_block_status(&mut self) {
        for block in &mut self.m_wipe_tower_blocks {
            block.cur_depth = block.start_depth;
            block.last_filament_change_id = None;
            block.last_nozzle_change_id = None;
        }
    }

    /// WipeTower.cpp:4506-4519
    fn set_nozzle_last_layer_id(&mut self) {
        for idx in 0..self.m_plan.len() {
            for i in 0..self.m_plan[idx].tool_changes.len() {
                let tool_change = self.m_plan[idx].tool_changes[i];
                for tool in [tool_change.old_tool, tool_change.new_tool] {
                    let extruder = usize::try_from(self.get_extruder_id(tool, idx)).ok();
                    if let Some(last_layer_id) = extruder.and_then(|extruder| self.m_last_layer_id.get_mut(extruder)) {
                        *last_layer_id = idx as i32;
                    }
                }
            }
        }
    }

    /// WipeTower.cpp:4545-4577
    fn update_all_layer_depth(&mut self, wipe_tower_depth: f32) {
        self.m_wipe_tower_depth = 0.;
        let start_offset = self.m_perimeter_width;
        let mut start_depth = start_offset;
        for block in &mut self.m_wipe_tower_blocks {
            block.depth *= self.m_extra_spacing;
            block.start_depth = start_depth;
            start_depth += block.depth;
            self.m_wipe_tower_depth += block.depth;
            for layer_depth in &mut block.layer_depths {
                *layer_depth *= self.m_extra_spacing;
            }
            // The C++ scales the layers once for each block.
            for plan_info in &mut self.m_plan {
                plan_info.depth *= self.m_extra_spacing;
            }
        }
        if self.m_wipe_tower_depth > 0. {
            self.m_wipe_tower_depth += start_offset;
        }

        if self.m_enable_wrapping_detection || self.m_enable_timelapse_print {
            if is_approx(self.m_wipe_tower_depth, 0.) {
                self.m_wipe_tower_depth = wipe_tower_depth;
            }
            for plan_info in &mut self.m_plan {
                plan_info.depth = self.m_wipe_tower_depth;
            }
        }
    }

    /// The first two steps of `generate_wipe_tower_blocks` (4581-4611), with `add_depth_to_block` (4465-4489): the depth that
    /// each category of filaments needs on each layer. The order of the C++ hash maps is the order of the blocks.
    fn category_depths(&self) -> Vec<LibcxxHashMapI32<f32>> {
        let depths_of = |(layer_id, info): (usize, &WipeTowerInfo)| {
            let mut layer_depth: Vec<(i32, f32)> = Vec::new();
            let mut add_depth_to_block = |filament_id: usize, depth: f32| {
                let category = self.get_filament_category(filament_id);
                match layer_depth.iter_mut().find(|item| item.0 == category) {
                    Some(item) => item.1 += depth,
                    None => layer_depth.push((category, depth)),
                }
            };
            for tool_change in &info.tool_changes {
                if self.is_need_ramming(tool_change.old_tool, tool_change.new_tool, layer_id) {
                    add_depth_to_block(tool_change.old_tool, tool_change.nozzle_change_depth);
                    add_depth_to_block(tool_change.new_tool, tool_change.required_depth - tool_change.nozzle_change_depth);
                } else {
                    add_depth_to_block(tool_change.new_tool, tool_change.required_depth);
                }
            }
            let mut category_to_depth = LibcxxHashMapI32::new();
            for (category, depth) in layer_depth {
                *category_to_depth.entry(category) = depth;
            }
            category_to_depth
        };
        self.m_plan.iter().enumerate().map(depths_of).collect()
    }

    /// WipeTower.cpp:4579-4734
    fn generate_wipe_tower_blocks(&mut self, add_solid_flag: bool) {
        let all_layer_category_to_depth = self.category_depths();
        self.m_cur_layer_id = self.m_plan.len();

        // 3. generate wipe tower block
        let layers = self.m_plan.len();
        self.m_wipe_tower_blocks.clear();
        for (layer_id, layer_category_depths) in all_layer_category_to_depth.iter().enumerate() {
            for (category, depth) in layer_category_depths.items() {
                let index = self.get_block_by_category(category).unwrap_or_else(|| {
                    self.m_wipe_tower_blocks.push(WipeTowerBlock {
                        filament_adhesiveness_category: category,
                        layer_depths: vec![0.; layers],
                        finish_depth: vec![0.; layers],
                        layers_type: vec![WipeTowerLayerType::Normal; layers],
                        depth: 0.,
                        start_depth: 0.,
                        cur_depth: 0.,
                        last_filament_change_id: None,
                        last_nozzle_change_id: None,
                    });
                    self.m_wipe_tower_blocks.len() - 1
                });
                let block = &mut self.m_wipe_tower_blocks[index];
                block.depth = cpp_max(block.depth, depth);
                block.layer_depths[layer_id] = depth;
            }
        }

        // 4. get real depth for every layer
        for layer_id in (0..layers).rev() {
            self.m_plan[layer_id].depth = 0.;
            for block in &mut self.m_wipe_tower_blocks {
                if layer_id + 1 < layers {
                    block.layer_depths[layer_id] = cpp_max(block.layer_depths[layer_id], block.layer_depths[layer_id + 1]);
                }
                self.m_plan[layer_id].depth += block.layer_depths[layer_id];
            }
        }

        if self.m_tower_framework {
            for layer_id in 1..layers {
                self.m_plan[layer_id].depth = 0.;
                for block in &mut self.m_wipe_tower_blocks {
                    block.layer_depths[layer_id] = block.layer_depths[0];
                    self.m_plan[layer_id].depth += block.layer_depths[layer_id];
                }
            }
        }

        // add solid infill flag
        if add_solid_flag {
            self.flag_solid_layers(&all_layer_category_to_depth);
        }
    }

    /// WipeTower.cpp:4662-4730: the types of the layers of each block.
    fn flag_solid_layers(&mut self, all_layer_category_to_depth: &[LibcxxHashMapI32<f32>]) {
        const SOLID_INFILL_LAYER_LOW: usize = 4;
        let first_tool = self.m_plan.iter().find_map(|layer| layer.tool_changes.first()).map(|tool_change| tool_change.old_tool);
        // `get_filament_category(-1)`: the number is compared as an unsigned one, so it is past the end.
        let category_of = |tool: Option<usize>| tool.map_or(0, |tool| self.get_filament_category(tool));
        let mut loaded = first_tool;
        let mut layers_used_tools: Vec<BTreeSet<i32>> = Vec::with_capacity(self.m_plan.len());
        for info in &self.m_plan {
            let mut used_tools: BTreeSet<i32> = info.tool_changes.iter().flat_map(|tch| [tch.old_tool, tch.new_tool]).map(|tool| category_of(Some(tool))).collect();
            match info.tool_changes.last() {
                Some(last) => loaded = Some(last.new_tool),
                None => {
                    used_tools.insert(category_of(loaded));
                }
            }
            layers_used_tools.push(used_tools);
        }

        for block in &mut self.m_wipe_tower_blocks {
            let category = block.filament_adhesiveness_category;
            let has_block_category = |layer_id: usize| layers_used_tools[layer_id].contains(&category);
            for (layer_id, category_to_depth) in all_layer_category_to_depth.iter().enumerate() {
                let node = category_to_depth.find_node(category);
                let depth = if category_to_depth.count(category) != 0 { category_to_depth.vals[node] } else { 0. };
                let cur_has_block_category = has_block_category(layer_id);
                if depth < block.layer_depths[layer_id] - self.m_perimeter_width {
                    let above = (layer_id + 1..all_layer_category_to_depth.len()).take(SOLID_INFILL_LAYER_LOW);
                    if above.into_iter().any(|above| has_block_category(above) != cur_has_block_category) {
                        block.layers_type[layer_id] = WipeTowerLayerType::Solid;
                    }
                }
                if layer_id > 0 {
                    if cur_has_block_category != has_block_category(layer_id - 1) {
                        block.layers_type[layer_id] = WipeTowerLayerType::Contact;
                    } else if block.layers_type[layer_id - 1] == WipeTowerLayerType::Contact {
                        block.layers_type[layer_id] = WipeTowerLayerType::ContactUp;
                    }
                }
            }
        }
    }

    /// The first step of `calc_block_infill_gap`, WipeTower.cpp:4738-4778. The floats are summed in the order of the C++ map.
    fn calc_block_infos(&self) -> LibcxxHashMapI32<BlockInfo> {
        let mut block_info: LibcxxHashMapI32<BlockInfo> = LibcxxHashMapI32::new();
        let mut high_block_info: LibcxxHashMapI32<BlockInfo> = LibcxxHashMapI32::new();
        for (i, layer) in self.m_plan.iter().enumerate().rev() {
            for toolchange in &layer.tool_changes {
                let (new_tool, old_tool) = (toolchange.new_tool, toolchange.old_tool);
                if self.is_need_ramming(old_tool, new_tool, i) {
                    let extruder_change = !self.is_same_extruder(new_tool, old_tool, i);
                    let info = block_info.entry(self.m_filpar[old_tool].category);
                    info.has_ramming = true;
                    info.has_reverse_travel |= self.is_need_reverse_travel(old_tool, extruder_change);
                    info.depth += toolchange.nozzle_change_depth;
                }
                block_info.entry(self.m_filpar[new_tool].category).depth += toolchange.required_depth - toolchange.nozzle_change_depth;
            }
            for node in block_info.nodes_in_order() {
                let key = block_info.keys[node];
                if high_block_info.count(key) != 0 {
                    let high = high_block_info.vals[high_block_info.find_node(key)].depth;
                    if high > block_info.vals[node].depth {
                        block_info.vals[node].depth = high;
                    }
                }
            }
            high_block_info.assign_from(&block_info);
            for node in block_info.nodes_in_order() {
                block_info.vals[node].depth = 0.;
            }
            if i == 0 {
                block_info.assign_from(&high_block_info);
            }
        }
        block_info
    }

    /// WipeTower.cpp:4735-4843
    fn calc_block_infill_gap(&mut self) {
        // 1.calc block infill gap width
        let block_info = self.calc_block_infos().items();
        let max_depth = block_info.iter().fold(0., |value: f32, (_, block)| value + block.depth);
        let height_to_depth = TowerRules::get_limit_depth_by_height(self.m_wipe_tower_height);
        let height_to_spacing = if max_depth > height_to_depth { 1. } else { height_to_depth / max_depth };

        let (pw, ncw) = (self.m_perimeter_width, self.m_nozzle_change_perimeter_width);
        let extra_width = (self.m_extra_spacing - 1.) * pw;
        let line_gap_tol = 2. * ncw; // If the block's line_gap is greater than it, the block should be aligned.
        for (category, info) in block_info {
            let gap = if !info.has_ramming {
                // case1: no ramming, it can always align
                (extra_width + pw, extra_width + pw)
            } else {
                // case2: has ramming, but no reverse travel
                // case 3: has ramming and reverse travel
                let extra_tpu_fix_spacing = (self.m_tpu_fixed_spacing - 1.) * pw;
                let nozzle_change_gap = ncw + if info.has_reverse_travel { cpp_max(extra_tpu_fix_spacing, extra_width) } else { extra_width };
                let line_gap = if self.m_use_rib_wall { nozzle_change_gap } else { nozzle_change_gap * height_to_spacing };
                (if line_gap < line_gap_tol { pw + extra_width } else { nozzle_change_gap }, nozzle_change_gap)
            };
            self.m_block_infill_gap_width.insert(category, gap);
        }

        // 2. recalculate toolchange depth
        self.set_toolchanges();
        self.m_extra_spacing = 1.;
    }

    /// WipeTower.cpp:4854-4968
    fn plan_tower_new(&mut self) {
        if self.m_wipe_tower_brim_width < 0. {
            self.m_wipe_tower_brim_width = TowerRules::get_auto_brim_by_height(self.m_wipe_tower_height);
        }
        self.calc_block_infill_gap();
        let blocks_depth = |tower: &Self| tower.m_wipe_tower_blocks.iter().fold(0., |a: f32, block| a + block.depth);
        if self.m_use_rib_wall {
            // recalculate wipe_tower_with and layer's depth
            self.generate_wipe_tower_blocks(false);
            let max_depth = blocks_depth(self) + self.m_perimeter_width;
            self.m_wipe_tower_width = align_ceil((max_depth * self.m_wipe_tower_width * self.m_extra_spacing).sqrt(), self.m_perimeter_width);
            self.set_toolchanges();
        }

        self.generate_wipe_tower_blocks(true);

        let mut max_depth = blocks_depth(self);
        let min_wipe_tower_depth = TowerRules::get_limit_depth_by_height(self.m_wipe_tower_height);

        // only for get m_extra_spacing
        for (needs_every_layer, depth) in
            [(self.m_enable_wrapping_detection, WRAPPING_WIPE_TOWER_DEPTH), (self.m_enable_timelapse_print, min_wipe_tower_depth)]
        {
            if needs_every_layer && (max_depth as f64) < EPSILON {
                max_depth = depth;
                if self.m_use_rib_wall {
                    self.m_wipe_tower_width = max_depth;
                }
            }
        }

        if (max_depth as f64) + EPSILON < min_wipe_tower_depth as f64 {
            // if enable rib_wall, there is no need to set extra_spacing
            if self.m_use_rib_wall {
                self.m_rib_length = cpp_max(self.m_rib_length, min_wipe_tower_depth * std::f64::consts::SQRT_2 as f32);
            } else {
                self.m_extra_spacing = cpp_max(min_wipe_tower_depth / max_depth, self.m_extra_spacing);
            }
        }
        self.space_toolchanges();

        self.update_all_layer_depth(max_depth);
        self.set_nozzle_last_layer_id();
        if self.m_use_gap_wall {
            self.get_all_wall_skip_points();
        }
        let (width, depth) = (self.m_wipe_tower_width, self.m_wipe_tower_depth);
        let diagonal = depth.mul_add(depth, width * width).sqrt();
        self.m_rib_length = cpp_max(self.m_rib_length, diagonal);
        self.m_rib_length += self.m_extra_rib_length;
        self.m_rib_length = cpp_max(diagonal, self.m_rib_length);
        // Ensure that the rib wall of the wipetower are attached to the infill.
        self.m_rib_width = cpp_min(self.m_rib_width, cpp_min(depth, width) / 2.);
    }

    /// WipeTower.cpp:4920-4952: the tool changes take the extra spacing.
    fn space_toolchanges(&mut self) {
        let (pw, ncw, spacing) = (self.m_perimeter_width, self.m_nozzle_change_perimeter_width, self.m_extra_spacing);
        for (idx, info) in self.m_plan.iter_mut().enumerate() {
            // apply solid fill for the first layer
            info.extra_spacing = if idx == 0 { 1. } else { spacing };
            for toolchange in &mut info.tool_changes {
                if idx == 0 {
                    let line_len = self.m_wipe_tower_width - 2. * pw;
                    let wipe_depth = (toolchange.required_depth - toolchange.nozzle_change_depth) * spacing;
                    let wipe_line_count = wipe_depth / pw;
                    let nozzle_change_line_count = (toolchange.nozzle_change_depth.mul_add(spacing, WT_EPSILON) / ncw) as i32;
                    toolchange.nozzle_change_depth *= spacing;
                    toolchange.required_depth = wipe_depth + toolchange.nozzle_change_depth;
                    toolchange.wipe_length = wipe_line_count * line_len;
                    toolchange.wipe_volume = length_to_volume(toolchange.wipe_length, pw, info.height);
                    toolchange.nozzle_change_length = nozzle_change_line_count as f32 * (self.m_wipe_tower_width - (ncw + pw));
                } else {
                    toolchange.required_depth *= spacing;
                    toolchange.nozzle_change_depth *= spacing;
                    toolchange.wipe_length = volume_to_length(toolchange.wipe_volume, pw, info.height);
                }
            }
        }
    }

    /// WipeTower.cpp:4970-5037: the filament that visits the most layers, of the category that does.
    fn get_wall_filament_for_all_layer(&self) -> Option<usize> {
        let mut category_counts: BTreeMap<i32, i32> = BTreeMap::new();
        let mut filament_counts: BTreeMap<usize, i32> = BTreeMap::new();
        let mut current_tool = self.m_current_tool;
        for layer in &self.m_plan {
            let mut used_tools: BTreeSet<usize> = layer.tool_changes.iter().map(|tool_change| tool_change.new_tool).collect();
            used_tools.insert(layer.tool_changes.first().map_or(current_tool, |first| first.old_tool));
            let used_category: BTreeSet<i32> = used_tools.iter().map(|&tool| self.get_filament_category(tool)).collect();
            for tool in used_tools {
                *filament_counts.entry(tool).or_default() += 1;
            }
            for category in used_category {
                *category_counts.entry(category).or_default() += 1;
            }
            current_tool = layer.tool_changes.last().map_or(current_tool, |last| last.new_tool);
        }

        // The first of those with the highest count.
        let mut selected_category = (-1, 0);
        for (category, count) in category_counts {
            if count > selected_category.1 {
                selected_category = (category, count);
            }
        }
        let mut filament = (None, 0);
        for (filament_id, count) in filament_counts {
            if self.get_filament_category(filament_id) == selected_category.0 && count > filament.1 {
                filament = (Some(filament_id), count);
            }
        }
        filament.0
    }

    /// `get_wall_filament_for_this_layer` of `generate_new`, WipeTower.cpp:5082-5111. None for a layer without a tool change.
    fn get_wall_filament_for_this_layer(&self, layer: &WipeTowerInfo, wall_filament: Option<usize>) -> Option<usize> {
        let first = layer.tool_changes.first()?;
        let Some(wall_filament) = wall_filament else { return Some(first.new_tool) };
        let same_category = |tool: usize| self.m_filpar[tool].category == self.m_filpar[wall_filament].category;

        let mut candidate_id = None;
        if self.is_valid_last_layer(first.old_tool, self.m_cur_layer_id, layer.z) {
            if first.old_tool == wall_filament {
                return Some(wall_filament);
            }
            candidate_id = Some(first.old_tool).filter(|&tool| same_category(tool));
        }
        for tool_change in &layer.tool_changes {
            if tool_change.new_tool == wall_filament {
                return Some(wall_filament);
            }
            candidate_id = candidate_id.or(Some(tool_change.new_tool).filter(|&tool| same_category(tool)));
        }
        candidate_id.or(Some(first.new_tool))
    }

    /// WipeTower.cpp:5039-5245
    pub fn generate_new(&mut self) -> Vec<Vec<ToolChangeResult>> {
        let mut result = Vec::with_capacity(self.m_plan.len());
        if self.m_plan.is_empty() {
            return result;
        }
        // Before planning: the layer heights this rewrites feed the extrusion flow of every later pass.
        if self.m_sparse_layers_combined {
            let mut heights: Vec<f32> = self.m_plan.iter().map(|layer| layer.height).collect();
            let tools: Vec<_> = self.m_plan.iter().map(|layer| Some((layer.tool_changes.first()?.old_tool, layer.tool_changes.last()?.new_tool))).collect();
            let cap = |tool: usize| self.m_filpar.get(tool).map_or(0., |par| par.max_layer_height);
            let combined_away = combine_sparse_wipe_tower_plan(&mut heights, &tools, cap, self.m_first_layer_idx, self.m_current_tool);
            for ((layer, height), combined_away) in self.m_plan.iter_mut().zip(heights).zip(combined_away) {
                layer.height = height;
                layer.combined_away = combined_away;
            }
        }
        self.m_wipe_tower_height = self.m_plan[self.m_plan.len() - 1].z; // real wipe_tower_height
        self.plan_tower_new();
        self.m_layer_info = 0;

        if let Some(first) = self.m_plan.iter().find_map(|layer| layer.tool_changes.first()) {
            self.m_current_tool = first.old_tool;
        }

        let wall_filament = self.get_wall_filament_for_all_layer();

        for index in 0..self.m_plan.len() {
            let layer = self.m_plan[index].clone();
            self.reset_block_status();
            self.m_cur_layer_id = index;
            self.set_layer(layer.z, layer.height);
            if self.layer_info().depth < self.m_perimeter_width {
                continue;
            }
            if self.m_wipe_tower_blocks.len() == 1 && self.layer_info().depth < self.m_wipe_tower_depth - self.m_perimeter_width {
                // align y shift to perimeter width
                let dy = self.m_extra_spacing * self.m_perimeter_width;
                self.m_y_shift = align_round((self.m_wipe_tower_depth - self.layer_info().depth) / 2., dy);
            }

            let mut layer_result = self.generate_layer(&layer, wall_filament);
            for tcr in &mut layer_result {
                tcr.combined_away = layer.combined_away;
            }
            result.push(layer_result);
        }
        result
    }

    /// WipeTower.cpp:5078-5241: the results of one layer.
    fn generate_layer(&mut self, layer: &WipeTowerInfo, wall_filament: Option<usize>) -> Vec<ToolChangeResult> {
        let layer_id = self.m_cur_layer_id;
        let mut layer_result: Vec<ToolChangeResult> = Vec::new();
        let mut finish_layer_tcr = ToolChangeResult::default();
        let mut timelapse_wall = ToolChangeResult::default();
        let mut wall_idx = self.get_wall_filament_for_this_layer(layer, wall_filament);

        let only_generate_wall = self.m_enable_timelapse_print || (self.m_enable_wrapping_detection && self.m_slice_used_filaments <= 1);
        // this layer has no tool_change
        if wall_idx.is_none() {
            if self.m_wipe_tower_blocks.iter().any(|block| block.layers_type[layer_id] != WipeTowerLayerType::Normal) {
                // It needs solid infill.
                wall_idx = Some(self.m_current_tool);
            } else {
                if only_generate_wall {
                    timelapse_wall = self.only_generate_out_wall();
                }
                finish_layer_tcr = self.finish_layer_new(!only_generate_wall, layer.extruder_fill, true);
                for block in &mut self.m_wipe_tower_blocks {
                    block.finish_depth[layer_id] = block.start_depth;
                }
            }
        }

        // generate tool change
        let mut insert_finish_layer_idx = None;
        if wall_idx.is_some() && only_generate_wall {
            timelapse_wall = self.only_generate_out_wall();
        }
        for (i, tool_change) in layer.tool_changes.iter().enumerate() {
            let old_prints_wall = i == 0 && Some(tool_change.old_tool) == wall_idx;
            if old_prints_wall {
                finish_layer_tcr = self.finish_layer_new(!only_generate_wall, false, false);
            }
            let is_contact = |tower: &Self, tool: usize| {
                let block = tower.get_block_by_category(tower.m_filpar[tool].category);
                block.is_some_and(|block| tower.m_wipe_tower_blocks[block].layers_type[layer_id] == WipeTowerLayerType::Contact)
            };
            let (solid_toolchange, solid_nozzlechange) = (is_contact(self, tool_change.new_tool), is_contact(self, tool_change.old_tool));
            layer_result.push(self.tool_change_new(tool_change.new_tool, solid_toolchange, solid_nozzlechange));

            if !old_prints_wall && Some(tool_change.new_tool) == wall_idx {
                finish_layer_tcr = self.finish_layer_new(!only_generate_wall, false, false);
                insert_finish_layer_idx = Some(i);
            }
        }

        // insert finish block
        if let Some(wall_idx) = wall_idx {
            if layer.tool_changes.is_empty() {
                finish_layer_tcr = self.finish_layer_new(!only_generate_wall, false, false);
            }
            for i in 0..self.m_wipe_tower_blocks.len() {
                self.finish_block_of_layer(i, layer, wall_idx, &mut layer_result, &mut finish_layer_tcr);
            }
        }

        // record the contact layers of different categories
        if layer_result.is_empty() {
            // there is nothing to merge finish_layer with
            layer_result.push(finish_layer_tcr);
        } else if is_valid_gcode(&finish_layer_tcr.gcode) {
            match insert_finish_layer_idx {
                None => layer_result[0] = self.merge_tcr(&finish_layer_tcr, &layer_result[0]),
                Some(idx) => layer_result[idx] = self.merge_tcr(&layer_result[idx], &finish_layer_tcr),
            }
        }

        if only_generate_wall && !timelapse_wall.gcode.is_empty() {
            layer_result.insert(0, timelapse_wall);
        }
        layer_result
    }

    /// WipeTower.cpp:5170-5222: fills what the tool changes leave free of a block, and adds it to the tool change of the
    /// filament it is printed with.
    fn finish_block_of_layer(&mut self, i: usize, layer: &WipeTowerInfo, wall_idx: usize, layer_result: &mut [ToolChangeResult], finish_layer_tcr: &mut ToolChangeResult) {
        let layer_id = self.m_cur_layer_id;
        let block = &mut self.m_wipe_tower_blocks[i];
        block.finish_depth[layer_id] = block.start_depth + block.depth;
        if block.cur_depth as f64 + EPSILON >= (block.start_depth + block.layer_depths[layer_id] - self.m_perimeter_width) as f64 {
            return;
        }
        let layer_type = block.layers_type[layer_id];
        let last_filament_change_id = block.last_filament_change_id;
        let last_change = last_filament_change_id.or(block.last_nozzle_change_id);
        // The filament that the layer begins with, when the block is its own.
        let first_filament = || {
            let old_tool = layer.tool_changes.first()?.old_tool;
            (self.get_block_by_category(self.get_filament_category(old_tool)) == Some(i)).then_some(old_tool)
        };
        let finish_layer_filament = last_change.or_else(first_filament).unwrap_or(wall_idx);

        // Cancel the block of the last layer
        if !self.is_valid_last_layer(finish_layer_filament, layer_id, layer.z) {
            return;
        }
        let finish_block_tcr = if layer_type == WipeTowerLayerType::Normal {
            let tcr = self.finish_block(i, finish_layer_filament, layer.extruder_fill);
            let block = &mut self.m_wipe_tower_blocks[i];
            block.finish_depth[layer_id] = block.cur_depth;
            tcr
        } else {
            self.finish_block_solid(i, finish_layer_filament, layer_type)
        };

        let filament = finish_layer_filament as i32;
        if let Some(fc) = layer_result.iter_mut().find(|item| item.new_tool == filament) {
            *fc = self.merge_tcr(fc, &finish_block_tcr);
            return;
        }
        if last_filament_change_id.is_none() {
            if let Some(nc) = layer_result.iter_mut().find(|item| item.initial_tool == filament) {
                *nc = self.merge_tcr(&finish_block_tcr, nc);
                return;
            }
        }
        if !finish_block_tcr.gcode.is_empty() {
            *finish_layer_tcr = self.merge_tcr(finish_layer_tcr, &finish_block_tcr);
        }
    }
}
