//! WipeTower.cpp:3821-4228 and 5247-5389: what a layer of the tower of type 1 prints besides its tool changes: the walls with the
//! brim, and the fill of what the tool changes leave free.

use super::plan::WipeTowerLayerType;
use super::writer::{next_corner, tag};
use super::*;
use crate::clipper_utils::{offset, union_};
use crate::gcode::g_code_processor::ETags;
use crate::gcode::wipe_tower2::wall::{to_polyline, RibTower};
use crate::gcode::wipe_tower2::writer::unscaled_f;
use libslic3r::gcode::wipe_tower::{align_ceil, align_floor, contrust_gap_for_skip_points, generate_rectange_polygon, WipeTower as TowerRules};
use libslic3r_snapmaker::libslic3r::scaled_coord_of_float;

impl WipeTower {
    /// WipeTower.cpp:2905-2924
    fn align_perimeter(&self, perimeter_box: &BoxCoordinates) -> BoxCoordinates {
        let pw = self.m_perimeter_width;
        let spacing = self.m_extra_spacing * pw;
        let up = ((perimeter_box.lu.y - pw) as f64 - EPSILON) as f32;
        let up = cpp_min(align_ceil(up, spacing) + pw, self.m_wipe_tower_depth);
        let down = ((perimeter_box.ld.y - pw) as f64 + EPSILON) as f32;
        let down = cpp_max(align_floor(down, spacing) + pw, -self.m_y_shift);

        let mut aligned_box = *perimeter_box;
        (aligned_box.lu.y, aligned_box.ru.y) = (up, up);
        (aligned_box.ld.y, aligned_box.rd.y) = (down, down);
        aligned_box
    }

    /// Slow down on the 1st layer. BBS: speed up perimeter speed to 90mm/s for non-first layer
    fn layer_feedrate(&self, filament_id: usize) -> f32 {
        let speed = if self.is_first_layer() { self.m_first_layer_speed * 60. } else { 60. * self.m_filpar[filament_id].max_e_speed / self.m_extrusion_flow };
        cpp_min(speed, self.m_max_speed)
    }

    /// Adds to `m_outer_wall[m_z_pos]`.
    fn record_outer_wall(&mut self, wall: Polyline) {
        match self.m_outer_wall.last_mut() {
            Some((z, walls)) if *z == self.m_z_pos => walls.push(wall),
            _ => self.m_outer_wall.push((self.m_z_pos, vec![wall])),
        }
    }

    /// The infill that supports the material to be printed above, WipeTower.cpp:3879-3927 and 4014-4066.
    fn extrude_empty_grid(&self, writer: &mut WipeTowerWriter, fill_box: &BoxCoordinates, feedrate: f32, finish_rect_wipe_path: &mut Vec<Vec2f>) {
        let pw = self.m_perimeter_width;
        let dy = fill_box.lu.y - fill_box.ld.y - pw;
        let mut left = fill_box.lu.x + 2. * pw;
        let mut right = fill_box.ru.x - 2. * pw;
        if dy <= pw {
            return;
        }
        writer
            .travel_to(fill_box.ld + Vec2f::new(pw * 2., 0.), 0.)
            .append(";--------------------\n; CP EMPTY GRID START\n")
            .comment_with_value(" layer #", self.m_num_layer_changes + 1);

        // Is there a soluble filament wiped/rammed at the next layer?
        // If so, the infill should not be sparse.
        let first_layer = self.is_first_layer();
        let soluble_above = self.m_plan.get(self.m_layer_info + 1).is_some_and(|layer| {
            layer.tool_changes.iter().any(|tch| self.m_filpar[tch.new_tool].is_soluble || self.m_filpar[tch.old_tool].is_soluble)
        });
        if soluble_above || (first_layer && self.m_adhesion) {
            let mut sparse_factor = 1.5; // 1=solid, 2=every other line, etc.
            if first_layer {
                // the infill should touch perimeters
                left -= pw;
                right += pw;
                sparse_factor = 1.;
            }
            let mut y = fill_box.ld.y + pw;
            let n = (dy / (pw * sparse_factor)) as i32;
            let spacing = (dy - pw) / (n - 1) as f32;
            for i in 0..n {
                writer.extrude(writer.x(), y, feedrate).extrude(if i % 2 != 0 { left } else { right }, y, 0.);
                y += spacing;
            }
            writer.extrude(writer.x(), fill_box.lu.y, 0.);
        } else {
            // Extrude an inverse U at the left of the region and the sparse infill.
            writer.extrude_to(fill_box.lu + Vec2f::new(pw * 2., 0.), feedrate);

            let n = 1 + ((right - left) / self.m_bridging) as i32;
            let dx = (right - left) / n as f32;
            for i in 1..=n {
                let x = dx.mul_add(i as f32, left);
                writer.travel(x, writer.y(), 0.);
                writer.extrude(x, if i % 2 != 0 { fill_box.rd.y } else { fill_box.ru.y }, 0.);
            }

            // BBS: add wipe_path for this case: only with finish rectangle
            let back = Vec2f::new(dx.mul_add(n as f32, left), if n % 2 != 0 { fill_box.ru.y } else { fill_box.rd.y });
            *finish_rect_wipe_path = vec![writer.pos(), back];
        }

        writer.append("; CP EMPTY GRID END\n;------------------\n\n\n\n\n\n\n");
    }

    /// The boxes that `finish_layer_new` fills: one for each block, else one for the whole tower (3843-3868).
    fn fill_boxes(&self, multi_block_fill: bool) -> Vec<BoxCoordinates> {
        let pw = self.m_perimeter_width;
        let fill_box = |start_depth: f32, height: f32| BoxCoordinates::from_pos(Vec2f::new(pw, start_depth), self.m_wipe_tower_width - 2. * pw, height);
        let mut fill_boxes = Vec::new();
        if multi_block_fill {
            for block in &self.m_wipe_tower_blocks {
                let block_fill_height = block.layer_depths[self.m_cur_layer_id] - 2. * pw;
                if block_fill_height > WT_EPSILON {
                    fill_boxes.push(fill_box(block.start_depth + pw, block_fill_height));
                }
            }
        }
        if fill_boxes.is_empty() {
            let depth = if self.m_wipe_tower_blocks.len() == 1 { self.layer_info().depth } else { self.m_wipe_tower_depth };
            fill_boxes.push(fill_box(pw, depth - 2. * pw));
        }
        fill_boxes
    }

    /// WipeTower.cpp:3821-3989
    pub(super) fn finish_layer_new(&mut self, extrude_perimeter: bool, extrude_fill: bool, extrude_fill_wall: bool) -> ToolChangeResult {
        self.m_current_layer_finished = true;
        let pw = self.m_perimeter_width;

        let mut writer = self.new_writer(self.m_layer_height, pw, self.m_extrusion_flow, self.m_current_tool);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        let feedrate = self.layer_feedrate(self.m_current_tool);
        let mut finish_rect_wipe_path = Vec::new();
        let fill_boxes = self.fill_boxes(self.m_wipe_tower_blocks.len() > 1 && (extrude_fill_wall || extrude_fill));
        let start = |fill_box: &BoxCoordinates| if self.m_left_to_right { fill_box.ru } else { fill_box.lu };
        writer.set_initial_position(start(&fill_boxes[0]), self.m_wipe_tower_width, self.m_wipe_tower_depth, 0.);

        for (i, fill_box) in fill_boxes.iter().enumerate() {
            if i > 0 {
                writer.travel_to(start(fill_box), 0.);
            }
            if extrude_fill_wall && fill_box.ru.y - fill_box.rd.y > WT_EPSILON {
                writer.rectangle_fill_box(self, fill_box, &mut finish_rect_wipe_path, feedrate);
            }
            // Extrude infill to support the material to be printed above.
            if extrude_fill {
                self.extrude_empty_grid(&mut writer, fill_box, feedrate, &mut finish_rect_wipe_path);
            }
        }

        // outer perimeter (always):
        // BBS
        let layer_depth = self.layer_info().depth;
        let wipe_tower_depth = if self.m_wipe_tower_blocks.len() == 1 { layer_depth + pw } else { self.m_wipe_tower_depth };
        let wt_box = self.align_perimeter(&BoxCoordinates::from_pos(Vec2f::zero(), self.m_wipe_tower_width, wipe_tower_depth));
        let mut outer_wall = self.generate_support_wall_new(&mut writer, &wt_box, feedrate, extrude_perimeter);
        if extrude_perimeter {
            let mut shift_polyline = to_polyline(&outer_wall);
            let shift = scaled_coord_of_float(self.m_y_shift);
            for point in &mut shift_polyline.points {
                point.y += shift;
            }
            self.record_outer_wall(shift_polyline);
        }

        // brim chamfer
        let first_layer = self.is_first_layer();
        let spacing = (-self.m_layer_height).mul_add((1. - std::f64::consts::FRAC_PI_4) as f32, pw);
        // How many perimeters shall the brim have?
        let mut loops_num = ((self.m_wipe_tower_brim_width + spacing / 2.) / spacing) as i32;
        if !first_layer {
            // stop print chamfer if depth changes
            if layer_depth != self.m_plan[0].depth {
                loops_num = 0;
            } else {
                // limit max chamfer width to 3 mm
                let chamfer_loops_num = (3. / spacing) as i32;
                // No first layer is `size_t(-1)`.
                let dist_to_1st = self.m_layer_info as i32 - self.m_first_layer_idx.map_or(-1, |first| first as i32);
                loops_num = loops_num.min(chamfer_loops_num) - dist_to_1st;
            }
        }

        for _ in 0..loops_num {
            outer_wall = offset(&outer_wall, scaled_coord_of_float(spacing) as f32).swap_remove(0);
            writer.polygon(&outer_wall, feedrate);
            self.record_outer_wall(to_polyline(&outer_wall));
        }
        if first_layer && loops_num > 0 {
            // Save actual brim width to be later passed to the Print object, which will use it
            // for skirt calculation and pass it to GLCanvas for precise preview box
            self.m_wipe_tower_brim_width_real = (loops_num as f32).mul_add(spacing, spacing / 2.);
        }

        if extrude_perimeter || loops_num > 0 {
            writer.add_wipe_path(&outer_wall, self.current_filament().wipe_dist as f64);
        } else {
            add_finish_wipe(&mut writer, &wt_box, &finish_rect_wipe_path);
        }
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        self.m_nozzle_change_result.gcode.clear();
        self.construct_tcr(writer, self.m_current_tool, true, false, 0., false)
    }

    /// The part of a block that its tool changes leave free, 4005-4006 and 4122-4124.
    fn free_box(&self, block: &WipeTowerBlock) -> BoxCoordinates {
        let pw = self.m_perimeter_width;
        let height = block.start_depth + block.layer_depths[self.m_cur_layer_id] - block.cur_depth - pw;
        BoxCoordinates::from_pos(Vec2f::new(pw, block.cur_depth), self.m_wipe_tower_width - 2. * pw, height)
    }

    /// WipeTower.cpp:3991-4096
    pub(super) fn finish_block(&self, block: usize, filament_id: usize, extrude_fill: bool) -> ToolChangeResult {
        let mut writer = self.new_writer(self.m_layer_height, self.m_perimeter_width, self.m_extrusion_flow, filament_id);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        let feedrate = self.layer_feedrate(filament_id);
        let fill_box = self.free_box(&self.m_wipe_tower_blocks[block]);
        writer.set_initial_position(if self.m_left_to_right { fill_box.ru } else { fill_box.lu }, self.m_wipe_tower_width, self.m_wipe_tower_depth, 0.);

        let mut finish_rect_wipe_path = Vec::new();
        // inner perimeter of the sparse section, if there is space for it:
        if fill_box.ru.y - fill_box.rd.y > WT_EPSILON {
            writer.rectangle_fill_box(self, &fill_box, &mut finish_rect_wipe_path, feedrate);
        }
        // Extrude infill to support the material to be printed above.
        if extrude_fill {
            self.extrude_empty_grid(&mut writer, &fill_box, feedrate, &mut finish_rect_wipe_path);
        }

        // outer perimeter (always):
        // BBS
        let wt_box = BoxCoordinates::from_pos(Vec2f::zero(), self.m_wipe_tower_width, self.layer_info().depth + self.m_perimeter_width);
        add_finish_wipe(&mut writer, &self.align_perimeter(&wt_box), &finish_rect_wipe_path);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));
        self.construct_block_tcr(writer, filament_id, true, 0.)
    }

    /// WipeTower.cpp:4098-4228
    pub(super) fn finish_block_solid(&mut self, block: usize, filament_id: usize, layer_type: WipeTowerLayerType) -> ToolChangeResult {
        let block = &self.m_wipe_tower_blocks[block];
        let pw = self.m_perimeter_width;
        let layer_id = self.m_cur_layer_id;
        let bridge_flow = self.extrusion_flow(0.2);
        let (layer_height, e_flow) = if layer_id > 1 && block.layers_type[layer_id - 1] == WipeTowerLayerType::Normal && self.m_extrusion_flow < bridge_flow {
            (0.2, bridge_flow)
        } else {
            (self.m_layer_height, self.m_extrusion_flow)
        };

        let mut writer = self.new_writer(layer_height, pw, e_flow, filament_id);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        let is_contact = layer_type == WipeTowerLayerType::Contact;
        let feedrate = if is_contact || layer_type == WipeTowerLayerType::ContactUp { 20. * 60. } else { self.layer_feedrate(filament_id) };
        let fill_box = self.free_box(block);
        let dy = fill_box.lu.y - fill_box.ld.y;
        let n = (0.25_f64.mul_add(pw as f64, dy as f64) / pw as f64 + 1.) as i32;
        let gird_depth = pw * (n - 1) as f32;
        let (left, right) = (fill_box.lu.x, fill_box.ru.x);
        let mut left_to_right = matches!(layer_id % 4, 0 | 3);
        let up_to_down = layer_id % 2 == 1;
        let mut initial_pos =
            Vec2f::new(if left_to_right { left } else { right }, if up_to_down { fill_box.ld.y + gird_depth } else { fill_box.ld.y });

        // Extrude infill to support the material to be printed above.
        writer.append(";--------------------\n; CP EMPTY GRID START\n").comment_with_value(" layer #", self.m_num_layer_changes + 1);
        let par = self.current_filament();
        let extruder_id = self.get_extruder_id(self.m_current_tool, layer_id);
        let is_interface = is_contact && self.m_enable_tower_interface_features;
        let has_interface_temp = par.filament_tower_interface_print_temp != par.nozzle_temperature as f32;
        let is_full_block = ((block.cur_depth - block.start_depth).abs() as f64) < EPSILON;
        if is_full_block && is_interface {
            initial_pos = self.pre_extrusion_pos(initial_pos, par.filament_tower_interface_pre_extrusion_dist);
            if has_interface_temp {
                writer.format_line_m109(par.filament_tower_interface_print_temp as i32, extruder_id);
            }
            writer.retract(-par.filament_tower_interface_pre_extrusion_length - 2., 100.);
        }
        writer.set_initial_position(initial_pos, self.m_wipe_tower_width, self.m_wipe_tower_depth, 0.);

        for i in 0..n {
            writer.extrude(if left_to_right { right } else { left }, writer.y(), feedrate);
            if i == n - 1 {
                let end = writer.pos();
                writer.add_wipe_point(end).add_wipe_point(Vec2f::new(if left_to_right { left } else { right }, end.y));
                break;
            }
            left_to_right = !left_to_right;
            writer.extrude(writer.x(), if up_to_down { writer.y() - pw } else { writer.y() + pw }, feedrate);
        }
        if is_interface && has_interface_temp {
            writer.format_line_m104(par.nozzle_temperature, extruder_id);
        }
        writer.append("; CP EMPTY GRID END\n;------------------\n\n\n\n\n\n\n");
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        self.m_left_to_right = left_to_right;
        self.construct_block_tcr(writer, filament_id, true, 0.)
    }

    /// WipeTower.cpp:5247-5302 `only_generate_out_wall(true)`: the wall that a timelapse or the detection of wrapping needs on
    /// every layer.
    pub(super) fn only_generate_out_wall(&mut self) -> ToolChangeResult {
        let pw = self.m_perimeter_width;
        let mut writer = self.new_writer(self.m_layer_height, pw, self.m_extrusion_flow, self.m_current_tool);

        let feedrate = self.layer_feedrate(self.m_current_tool);
        let layer = self.layer_info();
        let fill_box_y = layer.toolchanges_depth() + pw;
        let fill_box = BoxCoordinates::from_pos(Vec2f::new(pw, fill_box_y), self.m_wipe_tower_width - 2. * pw, layer.depth - fill_box_y);
        writer.set_initial_position(
            if self.m_left_to_right { fill_box.ru } else { fill_box.lu }, // so there is never a diagonal travel
            self.m_wipe_tower_width,
            self.m_wipe_tower_depth,
            0.,
        );
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        // outer perimeter (always):
        // BBS
        let wt_box = self.align_perimeter(&BoxCoordinates::from_pos(Vec2f::zero(), self.m_wipe_tower_width, self.m_wipe_tower_depth));
        let outer_wall = self.generate_support_wall_new(&mut writer, &wt_box, feedrate, true);
        self.record_outer_wall(to_polyline(&outer_wall));

        writer.add_wipe_path(&outer_wall, self.current_filament().wipe_dist as f64);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));
        self.construct_tcr(writer, self.m_current_tool, true, false, 0., false)
    }

    /// WipeTower.cpp:5340-5389
    fn generate_support_wall_new(&mut self, writer: &mut WipeTowerWriter, wt_box: &BoxCoordinates, feedrate: f32, extrude_perimeter: bool) -> Polygon {
        let wt_box_polygon = generate_rectange_polygon(wt_box.ld, wt_box.ru);
        let mut wall_polygon = if self.m_use_rib_wall {
            let tower = RibTower {
                width: self.m_wipe_tower_width,
                depth: self.m_wipe_tower_depth,
                height: self.m_wipe_tower_height,
                rib_width: self.m_rib_width,
                rib_length: self.m_rib_length,
            };
            tower.generate_rib_polygon(wt_box, self.m_z_pos, self.m_y_shift)
        } else {
            wt_box_polygon.clone()
        };
        // A shifted rectangle is left as it is, because the fillet will cause it to be suspended.
        if self.m_used_fillet && (self.m_use_rib_wall || self.m_y_shift as f64 <= EPSILON) {
            if self.m_use_rib_wall {
                wall_polygon = TowerRules::rounding_polygon(&wall_polygon, 2., 30. / 180. * PI);
            }
            wall_polygon = union_([wall_polygon, wt_box_polygon].as_slice()).swap_remove(0);
        }
        if !extrude_perimeter {
            return wall_polygon;
        }

        let (mut result_wall, insert_skip_polygon) = if self.m_use_gap_wall {
            let gap_length = (2.5 * self.m_perimeter_width as f64) as f32;
            contrust_gap_for_skip_points(&wall_polygon, &self.m_wall_skip_points[self.m_cur_layer_id], self.m_wipe_tower_width, gap_length as f64)
        } else {
            (vec![to_polyline(&wall_polygon)], wall_polygon)
        };
        let par = self.current_filament();
        writer.generate_path(&mut result_wall, feedrate, par.retract_length, par.retract_speed * 60.);
        if self.m_cur_layer_id == 0 {
            self.m_rib_offset = -unscaled_f(&extents(&result_wall).min);
        }
        insert_skip_polygon
    }
}

/// Now prepare future wipe. box contains rectangle that was extruded last (ccw). WipeTower.cpp:3966-3974 and 4076-4083
fn add_finish_wipe(writer: &mut WipeTowerWriter, wt_box: &BoxCoordinates, finish_rect_wipe_path: &[Vec2f]) {
    let target = match finish_rect_wipe_path {
        // BBS: add wipe_path for this case: only with finish rectangle
        [from, target] if *from == writer.pos() => *target,
        _ => next_corner(writer.pos(), wt_box),
    };
    writer.add_wipe_point(writer.pos()).add_wipe_point(target);
}
