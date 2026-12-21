//! WipeTower2.cpp:3032-3516 and 4076-4293: the plan of the prime tower's layers, the blocks of the filaments that stick to
//! each other, and the gaps in the wall where a tool change begins.

use super::*;
use libslic3r::gcode::wipe_tower::{align_ceil, LibcxxHashMapI32};
use libslic3r::geometry::BoundingBox;
use std::collections::BTreeSet;

/// WipeTower2.hpp:197-203. A contact layer should be solid and reduce the feed rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WipeTowerLayerType {
    Normal,
    Contact,
    Solid,
    ContactUp,
}

/// WipeTower2.hpp:205-217
#[derive(Debug, Clone)]
pub struct WipeTowerBlock {
    pub block_id: i32,
    pub filament_adhesiveness_category: i32,
    /// depth of each layer
    pub layer_depths: Vec<f32>,
    /// finish start position of each layer
    pub finish_depth: Vec<f32>,
    /// type of each layer
    pub layers_type: Vec<WipeTowerLayerType>,
    /// total depth
    pub depth: f32,
    /// Y start position in the wipe tower
    pub start_depth: f32,
    /// current printing Y position
    pub cur_depth: f32,
    pub last_filament_change_id: i32,
    pub last_nozzle_change_id: i32,
}

/// WipeTower2.hpp:219-224
#[derive(Debug, Clone)]
pub struct BlockDepthInfo {
    pub category: i32,
    pub depth: f32,
    pub ramming_depth: f32,
}

/// WipeTower2.hpp:371-385
#[derive(Debug, Clone, Copy, Default)]
pub struct ToolChange {
    pub old_tool: usize,
    pub new_tool: usize,
    pub required_depth: f32,
    pub ramming_depth: f32,
    pub ramming_length: f32,
    pub first_wipe_line: f32,
    pub wipe_volume: f32,
    pub wipe_length: f32,
    pub wipe_volume_total: f32,
}

/// WipeTower2.hpp:370-403
#[derive(Debug, Clone)]
pub struct WipeTowerInfo {
    /// z position of the layer
    pub z: f32,
    /// layer height
    pub height: f32,
    /// depth of the layer based on all layers above
    pub depth: f32,
    pub extruder_fill: bool,
    pub local_z_reserve_slot_depth: f32,
    pub local_z_reserve_slot_count: usize,
    pub tool_changes: Vec<ToolChange>,
    pub local_z_tool_changes: Vec<ToolChange>,
}

impl WipeTowerInfo {
    fn new(z: f32, height: f32) -> Self {
        Self {
            z,
            height,
            depth: 0.,
            extruder_fill: true,
            local_z_reserve_slot_depth: 0.,
            local_z_reserve_slot_count: 0,
            tool_changes: Vec::new(),
            local_z_tool_changes: Vec::new(),
        }
    }

    pub fn toolchanges_depth(&self) -> f32 {
        let sum = |changes: &[ToolChange]| changes.iter().fold(0_f32, |sum, a| sum + a.required_depth);
        sum(&self.tool_changes) + sum(&self.local_z_tool_changes)
    }

    pub fn local_z_reserve_depth(&self) -> f32 {
        self.local_z_reserve_slot_depth * self.local_z_reserve_slot_count as f32
    }
}

/// `get_extents(const Polylines &)`
pub(super) fn polylines_extents(polylines: &[Polyline]) -> BoundingBox {
    let points: Vec<Point> = polylines.iter().flat_map(|pl| pl.points.iter().copied()).collect();
    BoundingBox::from_points(&points)
}

/// WipeTower2.cpp:3032-3046: the radius and the scaling in x of the base of the stabilizing cone.
pub fn get_wipe_tower_cone_base(width: f64, height: f64, depth: f64, angle_deg: f64) -> (f64, f64) {
    let r = (PI * (angle_deg / 2.) / 180.).tan() * height;
    let fake_width = 0.66 * width;
    let diag = (fake_width / 2.).hypot(depth / 2.);
    let mut support_scale = 1.;
    if r > diag {
        let w = fake_width;
        let sin = 0.5 * depth / diag;
        let tan = depth / w;
        let t = (r - diag) * sin;
        support_scale = t.mul_add(tan, w / 2. + t / tan) / (w / 2.);
    }
    (r, support_scale)
}

/// WipeTower2.cpp:3049-3073: `wipe_volumes[from][to]` of the configuration.
pub fn extract_wipe_volumes(config: &DynamicPrintConfig) -> Vec<Vec<f32>> {
    let matrix = config.floats("flush_volumes_matrix");
    let scale = config.float("flush_multiplier");
    // The values shall only be used when SEMM is enabled. The purging for other printers is determined by
    // filament_minimal_purge_on_wipe_tower.
    let used = config.boolean("purge_in_prime_tower") && config.boolean("single_extruder_multi_material");
    let number_of_extruders = ((matrix.len() as f64).sqrt() + EPSILON) as usize;
    (0..number_of_extruders)
        .map(|i| {
            (0..number_of_extruders)
                .map(|j| {
                    let volume = if used { matrix[i * number_of_extruders + j] as f32 } else { 0. };
                    let minimal = config.flow_float("filament_minimal_purge_on_wipe_tower", ConfigFlowDomain::Filament, j as u32);
                    cpp_max((volume as f64 * scale) as f32, minimal as f32)
                })
                .collect()
        })
        .collect()
}

/// WipeTower2.cpp:3075-3081
fn get_wipe_depth(volume: f32, layer_height: f32, perimeter_width: f32, extra_flow: f32, extra_spacing: f32, width: f32) -> f32 {
    let length_to_extrude = cpp_max(volume_to_length(volume, perimeter_width, layer_height) / extra_flow, 0.);
    ((length_to_extrude / width) as i32 + 1) as f32 * perimeter_width * extra_spacing
}

impl WipeTower2 {
    /// WipeTower2.cpp:3088-3092: the layer at `z_par`, added where it is a new one.
    fn plan_layer(&mut self, z_par: f32, layer_height_par: f32, changes_tool: bool) {
        if self.m_plan.last().map_or(true, |last| last.z + WT_EPSILON < z_par) {
            self.m_plan.push(WipeTowerInfo::new(z_par, layer_height_par));
        }
        if self.m_first_layer_idx.is_none() && (!self.m_no_sparse_layers || changes_tool || self.m_plan.len() == 1) {
            self.m_first_layer_idx = Some(self.m_plan.len() - 1);
        }
    }

    /// WipeTower2.cpp:3084-3098: appends a toolchange into m_plan and calculates neccessary depth of the corresponding box.
    pub fn plan_toolchange(&mut self, z_par: f32, layer_height_par: f32, old_tool: usize, new_tool: usize, wipe_volume: f32) {
        self.plan_layer(z_par, layer_height_par, old_tool != new_tool);
        if old_tool == new_tool {
            // new layer without toolchanges - we are done
            return;
        }
        let change = self.set_toolchange(old_tool, new_tool, layer_height_par, wipe_volume);
        self.m_plan.last_mut().expect("plan_layer added one").tool_changes.push(change);
    }

    /// WipeTower2.cpp:3100-3114
    pub fn plan_local_z_toolchange(&mut self, z_par: f32, layer_height_par: f32, old_tool: usize, new_tool: usize, wipe_volume: f32) {
        self.plan_layer(z_par, layer_height_par, old_tool != new_tool);
        if old_tool == new_tool {
            return;
        }
        let change = self.set_toolchange(old_tool, new_tool, layer_height_par, wipe_volume);
        self.m_plan.last_mut().expect("plan_layer added one").local_z_tool_changes.push(change);
    }

    /// WipeTower2.cpp:3116-3164
    pub fn plan_local_z_reserve(&mut self, z_par: f32, layer_height_par: f32, reserve_slot_count: usize, wipe_volume: f32) {
        if reserve_slot_count == 0 {
            return;
        }

        if self.m_plan.last().map_or(true, |last| last.z + WT_EPSILON < z_par) {
            self.m_plan.push(WipeTowerInfo::new(z_par, layer_height_par));
        }

        let pw = self.m_perimeter_width;
        let mini_wipe_depth = self.m_local_z_wipe_tower_purge_lines * pw * self.m_extra_spacing_wipe;
        let wipe_width = cpp_max(0., (-3_f32).mul_add(pw, self.m_wipe_tower_width));
        let mut wiping_depth = 0.;
        let mut max_ramming_depth = 0.;
        if wipe_width > WT_EPSILON {
            wiping_depth = get_wipe_depth(
                cpp_max(0., wipe_volume),
                layer_height_par,
                pw,
                self.m_extra_flow,
                self.m_extra_spacing_wipe,
                wipe_width,
            );
            for filament in &self.m_filpar {
                let do_ramming = (self.m_semm && self.m_enable_filament_ramming) || filament.multitool_ramming;
                if !do_ramming || filament.ramming_speed.is_empty() {
                    continue;
                }

                let line_width = pw * filament.ramming_line_width_multiplicator;
                let line_step = (pw * filament.ramming_line_width_multiplicator * filament.ramming_step_multiplicator) * self.m_extra_spacing_ramming;
                if line_width <= WT_EPSILON || line_step <= WT_EPSILON {
                    continue;
                }

                let length_to_extrude = volume_to_length(self.ramming_volume(filament), line_width, layer_height_par);
                let ramming_depth = cpp_max(1., (length_to_extrude / wipe_width).ceil()) * line_step;
                max_ramming_depth = cpp_max(max_ramming_depth, ramming_depth);
            }
        }

        let full_toolchange_depth = max_ramming_depth + wiping_depth;
        let slot_depth = cpp_max(2.5 * pw, cpp_max(mini_wipe_depth + pw, full_toolchange_depth + pw));

        let layer = self.m_plan.last_mut().expect("a layer was added");
        layer.local_z_reserve_slot_depth = cpp_max(layer.local_z_reserve_slot_depth, slot_depth);
        layer.local_z_reserve_slot_count += reserve_slot_count;
    }

    /// WipeTower2.cpp:3147-3149 and 3853-3855
    fn ramming_volume(&self, filament: &FilamentParameters) -> f32 {
        if self.m_semm {
            0.25 * filament.ramming_speed.iter().fold(0_f32, |sum, speed| sum + speed)
        } else {
            filament.multitool_ramming_volume
        }
    }

    /// WipeTower2.cpp:3851-3874
    fn set_toolchange(&self, old_tool: usize, new_tool: usize, layer_height: f32, wipe_volume: f32) -> ToolChange {
        let pw = self.m_perimeter_width;
        let old = &self.m_filpar[old_tool];
        let line_width = pw * old.ramming_line_width_multiplicator;
        let width = self.m_wipe_tower_width - pw - line_width;
        if (width.abs() as f64) < EPSILON {
            return ToolChange { old_tool, new_tool, ..Default::default() };
        }
        let length_to_extrude = volume_to_length(self.ramming_volume(old), line_width, layer_height);

        let has_ramming = self.m_enable_filament_ramming || old.multitool_ramming;
        let num_lines = if has_ramming { cpp_max(1., (length_to_extrude / width).ceil()) } else { 0. };
        let ramming_depth = num_lines * self.get_block_gap_width(old_tool, true);

        let wiping_depth = get_wipe_depth(wipe_volume, layer_height, pw, self.m_extra_flow, self.m_extra_spacing_wipe, width);
        ToolChange {
            old_tool,
            new_tool,
            required_depth: ramming_depth + wiping_depth,
            ramming_depth,
            ramming_length: num_lines * width,
            first_wipe_line: 0.,
            wipe_volume,
            wipe_length: volume_to_length(wipe_volume, pw, layer_height) / self.m_extra_flow,
            wipe_volume_total: wipe_volume,
        }
    }

    /// WipeTower2.cpp:3166-3234: calculates the depth of all layers and propagates it downwards.
    pub(super) fn plan_tower_new(&mut self) {
        let pw = self.m_perimeter_width;
        if self.m_use_rib_wall {
            // recalculate wipe_tower_with and layer's depth
            self.generate_wipe_tower_blocks(false);
            let max_depth = self.m_wipe_tower_blocks.iter().fold(0_f32, |a, t| a + t.depth) + pw;
            self.m_wipe_tower_width = align_ceil((max_depth * self.m_wipe_tower_width).abs().sqrt(), pw);

            for idx in 0..self.m_plan.len() {
                let height = self.m_plan[idx].height;
                let renew = |tower: &Self, changes: &[ToolChange]| -> Vec<ToolChange> {
                    changes.iter().map(|c| tower.set_toolchange(c.old_tool, c.new_tool, height, c.wipe_volume)).collect()
                };
                let tool_changes = renew(self, &self.m_plan[idx].tool_changes);
                let local_z_tool_changes = renew(self, &self.m_plan[idx].local_z_tool_changes);
                self.m_plan[idx].tool_changes = tool_changes;
                self.m_plan[idx].local_z_tool_changes = local_z_tool_changes;
            }
        }
        self.generate_wipe_tower_blocks(true);

        // special for first layer
        if !self.m_plan.is_empty() {
            let mut info = self.m_plan[0].clone();
            let height = info.height;
            for tc in info.tool_changes.iter_mut().chain(info.local_z_tool_changes.iter_mut()) {
                let first_ramming_width = self.get_block_gap_width(tc.old_tool, true) / self.m_extra_spacing_ramming;
                tc.ramming_depth /= self.m_extra_spacing_ramming; // 100% fill
                let line_len = self.m_wipe_tower_width - 2. * pw;
                let wipe_depth = tc.required_depth - tc.ramming_depth;
                let wipe_line_count = (wipe_depth / (pw * self.m_extra_flow)).ceil();
                let nozzle_change_line_count = (tc.ramming_depth / first_ramming_width) as i32;

                tc.required_depth = wipe_depth + tc.ramming_depth;
                tc.wipe_length = wipe_line_count * line_len;
                tc.wipe_volume = length_to_volume(tc.wipe_length, pw, height);
                tc.ramming_length = nozzle_change_line_count as f32 * line_len;
            }
            self.m_plan[0] = info;
        }

        self.update_all_layer_depth();
        if self.m_use_gap_wall {
            self.get_all_wall_skip_points();
        }

        let diagonal = writer::hypot_f(self.m_wipe_tower_depth, self.m_wipe_tower_width);
        self.m_rib_length = cpp_max(self.m_rib_length, diagonal);
        self.m_rib_length += self.m_extra_rib_length;
        self.m_rib_length = cpp_max(diagonal, self.m_rib_length);
        // Ensure that the rib wall of the wipetower are attached to the infill.
        self.m_rib_width = cpp_min(self.m_rib_width, cpp_min(self.m_wipe_tower_depth, self.m_wipe_tower_width) / 2.);
    }

    /// WipeTower2.cpp:3298-3316, for a nominal tool change of the current layer
    pub(super) fn cumulative_toolchange_depth_before(&self, tool_change: usize) -> f32 {
        let layer = self.layer_info();
        layer.local_z_tool_changes.iter().chain(&layer.tool_changes[..tool_change]).fold(0_f32, |depth, entry| depth + entry.required_depth)
    }

    /// WipeTower2.cpp:3370-3377
    fn get_all_wall_skip_points(&mut self) {
        self.m_wall_skip_points = vec![Vec::new(); self.m_plan.len()];
        for i in 0..self.m_plan.len() {
            self.get_wall_skip_points(i);
        }
    }

    /// WipeTower2.cpp:3379-3492
    fn get_wall_skip_points(&mut self, layer_id: usize) {
        const PRE_ACCESS_LAYER: usize = 4;
        let pw = self.m_perimeter_width;
        let width = self.m_wipe_tower_width;
        // The layer and up to three below it.
        let push_before = |points: &mut Vec<Vec<Vec2f>>, res: Vec2f| {
            for j in 0..PRE_ACCESS_LAYER.min(layer_id + 1) {
                points[layer_id - j].push(res);
            }
        };
        let mut cur_block_depth: BTreeMap<i32, f32> = BTreeMap::new();
        for tool_change in self.m_plan[layer_id].tool_changes.clone() {
            let old_filament = tool_change.old_tool;
            let new_filament = tool_change.new_tool;
            let old_category = self.m_filpar[old_filament].category;
            let new_category = self.m_filpar[new_filament].category;
            let nozzle_change_depth = tool_change.ramming_depth;
            let wipe_depth = tool_change.required_depth - nozzle_change_depth;

            let Some(block) = self.get_block_by_category(new_category) else {
                continue;
            };
            let mut process_depth = *cur_block_depth.entry(new_category).or_insert(self.m_wipe_tower_blocks[block].start_depth);
            if new_filament != old_filament {
                // The C++ reads past the end for the number of a mixed filament, where no category is.
                if self.m_filament_categories.get(new_filament) == self.m_filament_categories.get(old_filament) {
                    process_depth += nozzle_change_depth;
                } else {
                    if !cur_block_depth.contains_key(&old_category) {
                        let Some(old_block) = self.get_block_by_category(old_category) else {
                            continue;
                        };
                        cur_block_depth.insert(old_category, self.m_wipe_tower_blocks[old_block].start_depth);
                    }
                    *cur_block_depth.get_mut(&old_category).expect("inserted above") += nozzle_change_depth;
                }
            }

            let infill_gap_width = self.get_block_gap_width(new_filament, false);
            let res = match layer_id % 4 {
                0 => Vec2f::new(0., process_depth),
                1 => Vec2f::new(width, process_depth + wipe_depth - infill_gap_width),
                2 => Vec2f::new(width, process_depth),
                _ => Vec2f::new(0., process_depth + wipe_depth - infill_gap_width),
            };

            self.m_wall_skip_points[layer_id].push(res);
            cur_block_depth.insert(new_category, process_depth + wipe_depth);

            let solid_toolchange = self.m_wipe_tower_blocks[block].layers_type[layer_id] == WipeTowerLayerType::Contact;
            if solid_toolchange && self.m_enable_tower_interface_features {
                push_before(&mut self.m_wall_skip_points, res);
            }
        }
        if self.m_enable_tower_interface_features {
            for block in &self.m_wipe_tower_blocks {
                let block_depth = cur_block_depth.get(&block.filament_adhesiveness_category).copied().unwrap_or(block.start_depth);
                if block_depth as f64 + EPSILON >= (block.start_depth + block.layer_depths[layer_id] - pw) as f64 {
                    continue;
                }
                let block_solid = block.layers_type[layer_id] == WipeTowerLayerType::Contact;
                if block_solid && ((block_depth - block.start_depth).abs() as f64) < EPSILON {
                    let dy_skip = block.layer_depths[layer_id] - pw;
                    let n_skip = ((dy_skip + 0.25 * pw) / pw + 1.) as i32;
                    let gird_depth = pw * (n_skip - 1) as f32; // in sync with finish_block_solid
                    let res = match layer_id % 4 {
                        0 => Vec2f::new(0., block_depth),
                        1 => Vec2f::new(width, block_depth + gird_depth),
                        2 => Vec2f::new(width, block_depth),
                        _ => Vec2f::new(0., block_depth + gird_depth),
                    };
                    self.m_wall_skip_points[layer_id].push(res);
                    push_before(&mut self.m_wall_skip_points, res);
                }
            }
        }
    }

    /// WipeTower2.cpp:3502-3514: the 0-based filament that prints the wall of the layer, or -1.
    pub(super) fn get_wall_filament_for_layer(&self, layer: &WipeTowerInfo) -> i32 {
        match layer.tool_changes.first() {
            None => -1,
            Some(_) if self.m_wall_filament > 0 => self.m_wall_filament - 1,
            Some(first) => first.new_tool as i32,
        }
    }

    /// WipeTower2.cpp:3746-3757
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

    /// WipeTower2.cpp:3759-3769
    fn rotate_local_z_reserve_point(&self, pt: Vec2f, y_shift: f32, internal_angle_deg: f32) -> Vec2f {
        let (width, depth) = (self.m_wipe_tower_width, self.m_wipe_tower_depth);
        let x = (pt.x - width / 2.) as f64;
        let y = (pt.y + (y_shift - depth / 2.)) as f64;
        let (s, c) = writer::sincos(internal_angle_deg as f64 * (PI / 180.));
        Vec2f::new(x.mul_add(c, -(y * s)) as f32 + width / 2., x.mul_add(s, y * c) as f32 + depth / 2.)
    }

    /// WipeTower2.cpp:3771-3815
    pub fn get_local_z_reserve_boxes(&self) -> Vec<Vec<BoxCoordinates>> {
        let pw = self.m_perimeter_width;
        let mut out = Vec::with_capacity(self.m_plan.len());
        for (layer_idx, layer) in self.m_plan.iter().enumerate() {
            let mut layer_boxes = Vec::new();
            if layer.local_z_reserve_slot_count > 0 && layer.local_z_reserve_slot_depth > WT_EPSILON {
                let y_shift =
                    if layer.depth < self.m_wipe_tower_depth - pw { (self.m_wipe_tower_depth - layer.depth - pw) / 2. } else { 0. };
                let internal_angle = if layer_idx % 2 == 0 { 180. } else { 0. };

                for slot_idx in 0..layer.local_z_reserve_slot_count {
                    let slot_start = (slot_idx as f32).mul_add(layer.local_z_reserve_slot_depth, layer.toolchanges_depth());
                    let width = cpp_max(0., self.m_wipe_tower_width - 2. * pw);
                    let height = cpp_max(0., layer.local_z_reserve_slot_depth - pw);
                    if width <= WT_EPSILON || height <= WT_EPSILON {
                        continue;
                    }

                    let ld = Vec2f::new(pw, slot_start + pw);
                    let corners = [ld, ld + Vec2f::new(width, 0.), ld + Vec2f::new(width, height), ld + Vec2f::new(0., height)]
                        .map(|corner| self.rotate_local_z_reserve_point(corner, y_shift, internal_angle));
                    let min_x = corners.iter().fold(f32::INFINITY, |a, p| a.min(p.x));
                    let max_x = corners.iter().fold(f32::NEG_INFINITY, |a, p| a.max(p.x));
                    let min_y = corners.iter().fold(f32::INFINITY, |a, p| a.min(p.y));
                    let max_y = corners.iter().fold(f32::NEG_INFINITY, |a, p| a.max(p.y));
                    layer_boxes.push(BoxCoordinates::from_pos(Vec2f::new(min_x, min_y), max_x - min_x, max_y - min_y));
                }
            }
            out.push(layer_boxes);
        }
        out
    }

    /// WipeTower2.cpp:4076-4096 without `create`: the index of the block of the category.
    pub(super) fn get_block_by_category(&self, filament_adhesiveness_category: i32) -> Option<usize> {
        self.m_wipe_tower_blocks.iter().position(|item| item.filament_adhesiveness_category == filament_adhesiveness_category)
    }

    /// WipeTower2.cpp:4098-4118
    fn add_depth_to_block(&mut self, filament_adhesiveness_category: i32, depth: f32, is_ramming: bool) {
        let layer_depth = &mut self.m_all_layers_depth[self.m_cur_layer_id];
        let ramming_depth = if is_ramming { depth } else { 0. };
        match layer_depth.iter_mut().find(|item| item.category == filament_adhesiveness_category) {
            Some(item) => {
                item.depth += depth;
                item.ramming_depth += ramming_depth;
            }
            None => layer_depth.push(BlockDepthInfo { category: filament_adhesiveness_category, depth, ramming_depth }),
        }
    }

    /// WipeTower2.cpp:4120-4125. A filament of -1 has the category 0, for the C++ compares it as an unsigned number.
    pub(super) fn get_filament_category(&self, filament_id: i32) -> i32 {
        usize::try_from(filament_id).ok().and_then(|i| self.m_filament_categories.get(i)).copied().unwrap_or(0)
    }

    /// WipeTower2.cpp:4127-4134
    pub(super) fn reset_block_status(&mut self) {
        for block in &mut self.m_wipe_tower_blocks {
            block.cur_depth = block.start_depth;
            block.last_filament_change_id = -1;
            block.last_nozzle_change_id = -1;
        }
    }

    /// WipeTower2.cpp:4136-4144
    pub(super) fn get_block_gap_width(&self, tool: usize, is_ramming: bool) -> f32 {
        if is_ramming {
            let par = &self.m_filpar[tool];
            let line_width = self.m_perimeter_width * par.ramming_line_width_multiplicator;
            return line_width * par.ramming_step_multiplicator * self.m_extra_spacing_ramming;
        }
        self.m_extra_spacing_wipe * self.m_perimeter_width
    }

    /// WipeTower2.cpp:4146-4279
    fn generate_wipe_tower_blocks(&mut self, add_solid_flag: bool) {
        let layer_count = self.m_plan.len();

        // 1. generate all layer depth
        self.m_all_layers_depth = vec![Vec::new(); layer_count];
        for layer_id in 0..layer_count {
            self.m_cur_layer_id = layer_id;
            let info = &self.m_plan[layer_id];
            let changes: Vec<ToolChange> = info.tool_changes.iter().chain(&info.local_z_tool_changes).copied().collect();
            for tool_change in changes {
                if tool_change.old_tool != tool_change.new_tool {
                    let old_filament_category = self.get_filament_category(tool_change.old_tool as i32);
                    self.add_depth_to_block(old_filament_category, tool_change.ramming_depth, true);
                    let new_filament_category = self.get_filament_category(tool_change.new_tool as i32);
                    self.add_depth_to_block(new_filament_category, tool_change.required_depth - tool_change.ramming_depth, false);
                }
            }
        }
        self.m_cur_layer_id = layer_count;

        // 2. generate all layer depth. The blocks are made in the order in which the C++ goes over its hash map.
        let mut all_layer_category_to_depth: Vec<LibcxxHashMapI32<f32>> = Vec::with_capacity(layer_count);
        for layer_blocks in &self.m_all_layers_depth {
            let mut category_to_depth = LibcxxHashMapI32::new();
            for block in layer_blocks {
                *category_to_depth.entry(block.category) = block.depth;
            }
            all_layer_category_to_depth.push(category_to_depth);
        }

        // 3. generate wipe tower block
        self.m_wipe_tower_blocks.clear();
        for (layer_id, layer_category_depths) in all_layer_category_to_depth.iter().enumerate() {
            for (category, depth) in layer_category_depths.items() {
                let block_idx = self.get_block_by_category(category).unwrap_or_else(|| {
                    self.m_wipe_tower_blocks.push(WipeTowerBlock {
                        block_id: self.m_wipe_tower_blocks.len() as i32,
                        filament_adhesiveness_category: category,
                        layer_depths: vec![0.; layer_count],
                        finish_depth: vec![0.; layer_count],
                        layers_type: vec![WipeTowerLayerType::Normal; layer_count],
                        depth: 0.,
                        start_depth: 0.,
                        cur_depth: 0.,
                        last_filament_change_id: -1,
                        last_nozzle_change_id: -1,
                    });
                    self.m_wipe_tower_blocks.len() - 1
                });
                let block = &mut self.m_wipe_tower_blocks[block_idx];
                block.depth = cpp_max(block.depth, depth);
                block.layer_depths[layer_id] = depth;
            }
        }

        // 4. get real depth for every layer
        for layer_id in (0..layer_count).rev() {
            self.m_plan[layer_id].depth = 0.;
            for block in &mut self.m_wipe_tower_blocks {
                if layer_id + 1 < layer_count {
                    block.layer_depths[layer_id] = cpp_max(block.layer_depths[layer_id], block.layer_depths[layer_id + 1]);
                }
                self.m_plan[layer_id].depth += block.layer_depths[layer_id];
            }
        }

        if self.m_tower_framework {
            for layer_id in 1..layer_count {
                self.m_plan[layer_id].depth = 0.;
                for block in &mut self.m_wipe_tower_blocks {
                    block.layer_depths[layer_id] = block.layer_depths[0];
                    self.m_plan[layer_id].depth += block.layer_depths[layer_id];
                }
            }
        }

        if add_solid_flag {
            self.mark_solid_layers(&all_layer_category_to_depth);
        }
    }

    /// WipeTower2.cpp:4217-4278
    fn mark_solid_layers(&mut self, all_layer_category_to_depth: &[LibcxxHashMapI32<f32>]) {
        const SOLID_INFILL_LAYER_LOW: usize = 4;
        let layer_count = self.m_plan.len();

        let mut first_tool = self.m_plan.iter().find_map(|layer| layer.tool_changes.first()).map_or(-1, |tc| tc.old_tool as i32);
        let mut layers_used_tools: Vec<BTreeSet<i32>> = Vec::with_capacity(layer_count);
        for info in &self.m_plan {
            let mut used_tools = BTreeSet::new();
            match info.tool_changes.last() {
                None => {
                    used_tools.insert(self.get_filament_category(first_tool));
                }
                Some(last) => {
                    for tool_change in &info.tool_changes {
                        used_tools.insert(self.get_filament_category(tool_change.old_tool as i32));
                        used_tools.insert(self.get_filament_category(tool_change.new_tool as i32));
                    }
                    first_tool = last.new_tool as i32;
                }
            }
            layers_used_tools.push(used_tools);
        }

        for block in &mut self.m_wipe_tower_blocks {
            let category = block.filament_adhesiveness_category;
            for layer_id in 0..layer_count {
                let cur_has_block_category = layers_used_tools[layer_id].contains(&category);
                let depth = all_layer_category_to_depth[layer_id].items().into_iter().find(|(c, _)| *c == category).map_or(0., |(_, d)| d);
                if depth < block.layer_depths[layer_id] - self.m_perimeter_width {
                    let changes_above = (1..=SOLID_INFILL_LAYER_LOW)
                        .filter_map(|n| layers_used_tools.get(layer_id + n))
                        .any(|up| up.contains(&category) != cur_has_block_category);
                    if changes_above {
                        block.layers_type[layer_id] = WipeTowerLayerType::Solid;
                    }
                }
                if layer_id > 0 {
                    let pre_has_block_category = layers_used_tools[layer_id - 1].contains(&category);
                    if cur_has_block_category != pre_has_block_category {
                        block.layers_type[layer_id] = WipeTowerLayerType::Contact;
                        if self.m_first_contact_layer_id < 0 {
                            self.m_first_contact_layer_id = layer_id as i32;
                        }
                    }
                    if block.layers_type[layer_id - 1] == WipeTowerLayerType::Contact
                        && block.layers_type[layer_id] != WipeTowerLayerType::Contact
                    {
                        block.layers_type[layer_id] = WipeTowerLayerType::ContactUp;
                    }
                }
            }
        }
    }

    /// WipeTower2.cpp:4281-4293
    fn update_all_layer_depth(&mut self) {
        self.m_wipe_tower_depth = 0.;
        let start_offset = self.m_perimeter_width;
        let mut start_depth = start_offset;
        for block in &mut self.m_wipe_tower_blocks {
            block.start_depth = start_depth;
            start_depth += block.depth;
            self.m_wipe_tower_depth += block.depth;
        }
        if self.m_wipe_tower_depth > 0. {
            self.m_wipe_tower_depth += start_offset;
        }
    }
}
