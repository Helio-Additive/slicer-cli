//! WipeTower2.cpp:370-474, 2824-3029, 3318-3368, 3516-3744 and 3817-4691: the walls of the prime tower, the fill of what
//! the tool changes leave free, and the generation of all layers.

use super::plan::polylines_extents;
use super::writer::{scaled_f, to_polyline, unscaled_f};
use super::*;
use crate::clipper_utils::{diff_ex, offset, offset_ex, union_};
use crate::fill_base::{Fill, FillParams};
use crate::infill_pattern::InfillPattern;
use crate::libslic3r::{scale_, scaled_coord_of_float, std_sort, unscale_};
use libslic3r::gcode::wipe_tower::{
    align_ceil, align_floor, align_round, generate_rectange, generate_rectange_polygon, insert_points, is_valid_gcode, move_point_along_polygon,
    ray_intersetion_line, IntersectionInfo, PointWithFlag, WipeTower,
};
use libslic3r::geometry::{ExPolygon, Line};
use libslic3r::surface::{Surface, SurfaceType};

/// `Point::new_scale(Vec2f)`: a division of doubles, truncated.
fn new_scale(v: Vec2f) -> Point {
    Point::new(scale_(v.x as f64) as i64, scale_(v.y as f64) as i64)
}

/// `unscale(Point).cast<float>()`
fn unscale_cast_f(p: &Point) -> Vec2f {
    Vec2f::new(unscale_(p.x as f64) as f32, unscale_(p.y as f64) as f32)
}

/// WipeTower2.cpp:370-459. The second value is the outline with the ends of the gaps in it.
fn remove_points_from_polygon(polygon: &Polygon, skip_points: &[Vec2f], range: f64, is_left: bool) -> (Vec<Polyline>, Polygon) {
    let ray = if is_left { Vec2f::new(-1., 0.) } else { Vec2f::new(1., 0.) };
    let polygon_box = polygon.bounding_box();
    let anchor_point = if is_left { Point::new(polygon_box.max.x, polygon_box.min.y) } else { polygon_box.min };
    let mut points: Vec<Vec2f> =
        polygon.split_at_index(polygon.closest_point_index(&anchor_point)).points.iter().map(unscale_cast_f).collect();
    points.pop();

    let mut inter_info: Vec<IntersectionInfo> = Vec::new();
    for (i, skip_point) in skip_points.iter().enumerate() {
        for j in 0..points.len() {
            let next = points[(j + 1) % points.len()];
            if let Some(inter_pos) = ray_intersetion_line(*skip_point, ray, points[j], next) {
                let mut forward = move_point_along_polygon(&points, inter_pos, j, range as f32, true, i as i32);
                let mut backward = move_point_along_polygon(&points, inter_pos, j, range as f32, false, i as i32);
                backward.is_forward = false;
                forward.is_forward = true;
                inter_info.push(backward);
                inter_info.push(forward);
                break;
            }
        }
    }

    // insert point to new_pl
    let mut new_pl: Vec<PointWithFlag> = points.iter().map(|p| PointWithFlag { pos: *p, pair_idx: -1, is_forward: false }).collect();
    std_sort(&mut inter_info, |lhs, rhs| if rhs.idx == lhs.idx { lhs.dis_from_idx < rhs.dis_from_idx } else { lhs.idx < rhs.idx });
    for info in inter_info.iter().rev() {
        insert_points(&mut new_pl, info.idx as usize, info.pos, info.pair_idx, info.is_forward);
    }

    // set insert_pg for wipe_path
    let mut insert_skip_pg = Polygon::new();
    insert_skip_pg.points_mut().extend(new_pl.iter().map(|p| scaled_f(p.pos)));

    let mut result = Vec::new();
    let beg = 0;
    let mut skip = true;
    let mut i = beg;
    let mut pl = Polyline::new();

    loop {
        if skip || new_pl[i].pair_idx == -1 {
            pl.points.push(scaled_f(new_pl[i].pos));
            i = (i + 1) % new_pl.len();
            skip = false;
        } else {
            if !pl.points.is_empty() {
                pl.points.push(scaled_f(new_pl[i].pos));
                result.push(std::mem::replace(&mut pl, Polyline::new()));
            }
            let mut left = new_pl[i].pair_idx;
            let mut j = (i + 1) % new_pl.len();
            while j != beg && new_pl[j].pair_idx != left {
                if new_pl[j].pair_idx != -1 && !new_pl[j].is_forward {
                    left = new_pl[j].pair_idx;
                }
                j = (j + 1) % new_pl.len();
            }
            i = j;
            skip = true;
        }
        if i == beg {
            break;
        }
    }

    if !pl.points.is_empty() {
        if new_pl[i].pair_idx == -1 {
            pl.points.push(scaled_f(new_pl[i].pos));
        }
        result.push(pl);
    }
    (result, insert_skip_pg)
}

/// WipeTower2.cpp:461-474
fn contrust_gap_for_skip_points(polygon: &Polygon, skip_points: &[Vec2f], wt_width: f32, gap_length: f32) -> (Vec<Polyline>, Polygon) {
    let Some(pt) = skip_points.first() else {
        return (vec![to_polyline(polygon)], polygon.clone());
    };
    let is_left = pt.x.abs() < wt_width / 2.;
    remove_points_from_polygon(polygon, skip_points, gap_length as f64, is_left)
}

/// WipeTower2.cpp:3323-3387
fn merge_tcr(first: &ToolChangeResult, second: &ToolChangeResult) -> ToolChangeResult {
    let mut out = first.clone();
    if first.new_tool != second.initial_tool {
        return out;
    }
    if crate::pin_4e2cec3!("WIPE_TOWER") {
        // A missing tower block produces a bookkeeping-only result. Its positions do not describe a move, so do not connect
        // them to the other result.
        let is_bookkeeping = |tcr: &ToolChangeResult| tcr.gcode.is_empty() && tcr.extrusions.is_empty() && tcr.nozzle_change_result.gcode.is_empty();
        if is_bookkeeping(first) {
            out = second.clone();
            out.initial_tool = first.initial_tool;
            out.is_contact = first.is_contact || second.is_contact;
            return out;
        }
        if is_bookkeeping(second) {
            out.new_tool = second.new_tool;
            out.is_contact = first.is_contact || second.is_contact;
            return out;
        }
    }
    if (first.end_pos - second.start_pos).norm() > EPSILON as f32 {
        let is_approx = |a: f32, b: f32| (a as f64 - b as f64).abs() < EPSILON as f32 as f64;
        // Where the second part is a tool change that begins at its own start, GCode.cpp will insert the travel.
        let travel_comes_later = second.is_tool_change
            && is_approx(second.start_pos.x, second.tool_change_start_pos.x)
            && is_approx(second.start_pos.y, second.tool_change_start_pos.y);
        if !travel_comes_later {
            out.gcode += &format!(
                "G1 X{} Y{} F7200\n",
                float_to_string_decimal_point(second.start_pos.x as f64, 3),
                float_to_string_decimal_point(second.start_pos.y as f64, 3)
            );
        }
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

    out.purge_volume += second.purge_volume;
    out
}

impl WipeTower2 {
    /// `m_outer_wall[m_z_pos].push_back(...)`
    fn add_outer_wall(&mut self, wall: Polyline) {
        self.m_outer_wall.entry(self.m_z_pos.to_bits()).or_default().push(wall);
    }

    /// `m_layer_info + 1`, where there is one
    fn next_layer_info(&self) -> Option<&WipeTowerInfo> {
        self.m_layer_info.and_then(|i| self.m_plan.get(i + 1))
    }

    /// WipeTower2.cpp:2882-2885 and 4494-4500: is there a soluble filament wiped/rammed at the next layer? If so, the
    /// infill should not be sparse.
    fn fill_is_solid(&self, first_layer: bool) -> bool {
        let soluble_above = self.next_layer_info().map_or(false, |layer| {
            layer.tool_changes.iter().any(|tch| self.m_filpar[tch.new_tool].is_soluble || self.m_filpar[tch.old_tool].is_soluble)
        });
        soluble_above || (first_layer && self.m_adhesion)
    }

    /// WipeTower2.cpp:2895-2942 and 4485-4538: the infill that supports the material to be printed above.
    fn extrude_empty_grid(
        &self,
        writer: &mut WipeTowerWriter2,
        fill_box: &BoxCoordinates,
        first_layer: bool,
        solid_infill: bool,
        feedrate: f32,
        finish_rect_wipe_path: &mut Vec<Vec2f>,
    ) {
        let pw = self.m_perimeter_width;
        let dy = fill_box.lu.y - fill_box.ld.y - pw;
        let mut left = fill_box.lu.x + 2. * pw;
        let mut right = fill_box.ru.x - 2. * pw;
        if dy <= pw || dy.is_nan() {
            return;
        }

        writer
            .travel_to(fill_box.ld + Vec2f::new(pw * 2., 0.), 0.)
            .append(";--------------------\n; CP EMPTY GRID START\n")
            .comment_with_value(" layer #", self.m_num_layer_changes as i32 + 1);

        if solid_infill {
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

            finish_rect_wipe_path.clear();
            // BBS: add wipe_path for this case: only with finish rectangle
            finish_rect_wipe_path.push(writer.pos());
            finish_rect_wipe_path
                .push(Vec2f::new(dx.mul_add(n as f32, left), if n % 2 != 0 { fill_box.ru.y } else { fill_box.rd.y }));
        }

        writer.append("; CP EMPTY GRID END\n;------------------\n\n\n\n\n\n\n");
    }

    /// WipeTower2.cpp:3009-3016 and 4545-4552: prepares the future wipe. The box contains the rectangle that was extruded
    /// last (ccw).
    fn add_wipe_to_next_corner(writer: &mut WipeTowerWriter2, wt_box: &BoxCoordinates, finish_rect_wipe_path: &[Vec2f]) {
        let pos = writer.pos();
        let mut target = if pos == wt_box.ld {
            wt_box.rd
        } else if pos == wt_box.rd {
            wt_box.ru
        } else if pos == wt_box.ru {
            wt_box.lu
        } else {
            wt_box.ld
        };
        // BBS: add wipe_path for this case: only with finish rectangle
        if finish_rect_wipe_path.len() == 2 && finish_rect_wipe_path[0] == pos {
            target = finish_rect_wipe_path[1];
        }
        writer.add_wipe_point(pos).add_wipe_point(target);
    }

    /// WipeTower2.cpp:3019-3025 and 4683-4689. Skip this in case the layer is sparse and config option to not print sparse
    /// layers is enabled.
    fn count_finished_layer(&mut self, writer: &mut WipeTowerWriter2, tool: usize, first_layer: bool) {
        if !self.m_no_sparse_layers || self.layer_info().toolchanges_depth() > WT_EPSILON || first_layer {
            self.count_used_filament(tool, writer);
            self.m_current_height += self.layer_info().height; // Necessary for m_no_sparse_layers
        }
    }

    /// WipeTower2.cpp:2824-3029
    fn finish_layer_new(&mut self, extrude_perimeter: bool, extrude_fill: bool, extrude_fill_wall: bool) -> Result<ToolChangeResult, String> {
        self.m_current_layer_finished = true;

        let pw = self.m_perimeter_width;
        let (width, depth) = (self.m_wipe_tower_width, self.m_wipe_tower_depth);
        let layer_idx = self.m_layer_info.expect("the prime tower has a current layer");
        let layer_depth = self.layer_info().depth;

        let mut writer = self.new_writer(self.m_layer_height, pw, self.m_extrusion_flow, self.m_current_tool);
        writer.set_y_shift(self.m_y_shift);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        // Slow down on the 1st layer.
        let first_layer = self.is_first_layer() || (self.m_num_tool_changes <= 1 && self.m_no_sparse_layers);
        let feedrate = self.wipe_target_speed();
        let current_depth = cpp_max(0., layer_depth - self.layer_info().toolchanges_depth() - self.layer_info().local_z_reserve_depth());
        let fill_depth = cpp_max(0., current_depth - pw);

        let mut finish_rect_wipe_path: Vec<Vec2f> = Vec::new();

        // Build list of fill boxes: one per block when there are several, else one for whole tower.
        let mut fill_boxes: Vec<BoxCoordinates> = Vec::new();
        if self.m_wipe_tower_blocks.len() > 1 && (extrude_fill_wall || extrude_fill) {
            for block in &self.m_wipe_tower_blocks {
                let block_fill_height = block.layer_depths.get(self.m_cur_layer_id).copied().unwrap_or(block.depth) - 2. * pw;
                if block_fill_height <= WT_EPSILON {
                    continue;
                }
                fill_boxes.push(BoxCoordinates::from_pos(Vec2f::new(pw, block.start_depth + pw), width - 2. * pw, block_fill_height));
            }
        }
        if fill_boxes.is_empty() {
            let mut block = self.get_block_by_category(self.m_filpar[self.m_current_tool].category);
            if block.is_none() && self.m_wipe_tower_blocks.len() == 1 {
                block = Some(0);
            }
            let fill_start_y = block.map_or(pw, |b| self.m_wipe_tower_blocks[b].cur_depth);
            fill_boxes.push(BoxCoordinates::from_pos(Vec2f::new(pw, fill_start_y), width - 2. * pw, fill_depth));
        }

        let first_corner = if self.m_left_to_right { fill_boxes[0].ru } else { fill_boxes[0].lu };
        writer.set_initial_position(first_corner, width, depth, self.m_internal_rotation);

        let solid_infill = self.fill_is_solid(first_layer);

        for (i, fill_box) in fill_boxes.iter().enumerate() {
            if i > 0 {
                writer.travel_to(if self.m_left_to_right { fill_box.ru } else { fill_box.lu }, 0.);
            }

            if extrude_fill_wall && fill_box.ru.y - fill_box.rd.y > WT_EPSILON {
                writer.rectangle_fill_box(self, fill_box, &mut finish_rect_wipe_path, feedrate);
            }
            if extrude_fill {
                self.extrude_empty_grid(&mut writer, fill_box, first_layer, solid_infill, feedrate, &mut finish_rect_wipe_path);
            }
        }

        // outer perimeter (always):
        let wipe_tower_depth = if self.m_wipe_tower_blocks.len() == 1 { layer_depth + pw } else { depth };
        let wt_box = self.align_perimeter(&BoxCoordinates::from_pos(Vec2f::zero(), width, wipe_tower_depth));

        // brim chamfer
        let spacing = (-self.m_layer_height).mul_add((1. - PI / 4.) as f32, pw);
        let mut outer_wall = if self.m_wall_type == WipeTowerWallType::WtwCone as i32 {
            let infill_cone = first_layer && width > 2. * spacing && depth > 2. * spacing;
            let skip_points = self.m_wall_skip_points.get(self.m_cur_layer_id).cloned().unwrap_or_default();
            self.generate_support_cone_wall(&mut writer, &wt_box, feedrate, infill_cone, spacing, &skip_points)?
        } else {
            self.generate_support_wall_new(&mut writer, &wt_box, feedrate, self.m_use_rib_wall, extrude_perimeter, self.m_use_gap_wall)
        };
        if extrude_perimeter {
            let mut shift_polyline = to_polyline(&outer_wall);
            shift_polyline.translate(Point::new(0, scaled_coord_of_float(self.m_y_shift)));
            self.add_outer_wall(shift_polyline);
        }

        // How many perimeters shall the brim have?
        let mut loops_num = ((self.m_wipe_tower_brim_width + spacing / 2.) / spacing) as i32;
        if !first_layer {
            if layer_depth != self.m_plan[0].depth {
                // stop print chamfer if depth changes
                loops_num = 0;
            } else {
                // limit max chamfer width to 3 mm
                let chamfer_loops_num = (3. / spacing) as i32;
                let dist_to_1st = layer_idx.wrapping_sub(self.m_first_layer_idx.unwrap_or(usize::MAX)) as i32;
                loops_num = loops_num.min(chamfer_loops_num) - dist_to_1st;
            }
        }

        if loops_num > 0 {
            for _ in 0..loops_num {
                outer_wall = offset(&outer_wall, scaled_coord_of_float(spacing) as f32).swap_remove(0);
                writer.polygon(&outer_wall, feedrate);
                self.add_outer_wall(to_polyline(&outer_wall));
            }

            if first_layer {
                // Save actual brim width to be later passed to the Print object, which will use it for skirt calculation
                self.m_wipe_tower_brim_width_real = (loops_num as f32).mul_add(spacing, spacing / 2.);
            }
        }

        if extrude_perimeter || loops_num > 0 {
            writer.add_wipe_path(&outer_wall, self.m_filpar[self.m_current_tool].wipe_dist as f64);
        } else {
            Self::add_wipe_to_next_corner(&mut writer, &wt_box, &finish_rect_wipe_path);
        }
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        self.count_finished_layer(&mut writer, self.m_current_tool, first_layer);

        self.m_nozzle_change_result.gcode.clear();
        Ok(self.construct_tcr_new(&writer, self.m_current_tool, true, false, false))
    }

    /// WipeTower2.cpp:3516-3744: the results of the nominal tool changes of each layer, and those of the mixed layers.
    pub fn generate_new(&mut self) -> Result<(Vec<Vec<ToolChangeResult>>, Vec<Vec<ToolChangeResult>>), String> {
        let mut result = Vec::new();
        let mut local_z_result = Vec::new();
        if self.m_plan.is_empty() {
            return Ok((result, local_z_result));
        }

        self.m_wipe_tower_height = self.m_plan[self.m_plan.len() - 1].z;
        self.plan_tower_new();

        self.m_layer_info = Some(0);
        self.m_current_height = 0.;

        // We don't know which extruder to start with, so take the first actual toolchange on the tower.
        if let Some(first) = self.m_plan.iter().find_map(|layer| layer.local_z_tool_changes.first().or(layer.tool_changes.first())) {
            self.m_current_tool = first.old_tool;
        }

        self.m_used_filament_length.fill(0.); // reset used filament stats
        self.m_used_filament_length_until_layer.push((0., self.m_used_filament_length.clone()));

        self.m_old_temperature = -1; // reset last temperature written in the gcode
        for layer_id in 0..self.m_plan.len() {
            let layer = self.m_plan[layer_id].clone();
            self.reset_block_status();
            self.m_cur_layer_id = layer_id;
            self.set_layer(layer.z, layer.height);
            // A layer shallower than one perimeter width can only occur in a plan without any real tool change. Skipping such
            // layers therefore drops no results: for a fully degenerate tower the tool changes stay empty and the G-code side
            // guards the missing entries.
            if self.layer_info().depth < self.m_perimeter_width {
                continue;
            }
            if self.m_wipe_tower_blocks.len() == 1 && self.layer_info().depth < self.m_wipe_tower_depth - self.m_perimeter_width {
                // align y shift to perimeter width
                self.m_y_shift = align_round((self.m_wipe_tower_depth - self.layer_info().depth) / 2., self.m_perimeter_width);
            }

            let (layer_result, local_z_layer_result) = self.generate_layer(&layer)?;
            result.push(layer_result);
            local_z_result.push(local_z_layer_result);

            let used = (layer.z, self.m_used_filament_length.clone());
            match self.m_used_filament_length_until_layer.last_mut().filter(|last| last.0 == layer.z) {
                Some(last) => *last = used,
                None => self.m_used_filament_length_until_layer.push(used),
            }
        }
        Ok((result, local_z_result))
    }

    /// Whether the block of a filament is a contact layer here, WipeTower2.cpp:3583-3591.
    fn is_contact_block(&self, filament: usize) -> bool {
        self.get_block_by_category(self.m_filpar[filament].category)
            .map_or(false, |b| self.m_wipe_tower_blocks[b].layers_type[self.m_cur_layer_id] == WipeTowerLayerType::Contact)
    }

    fn emit_layer_tool_change(&mut self, change: &ToolChange) -> ToolChangeResult {
        let solid_toolchange = self.is_contact_block(change.new_tool);
        let solid_nozzlechange = self.is_contact_block(change.old_tool);
        self.tool_change_new(change, solid_toolchange, solid_nozzlechange)
    }

    /// The body of the loop of `generate_new`, WipeTower2.cpp:3579-3738
    fn generate_layer(&mut self, layer: &WipeTowerInfo) -> Result<(Vec<ToolChangeResult>, Vec<ToolChangeResult>), String> {
        // FIDELITY-NOTE: where the filament of the wall (`wipe_tower_filament`) takes no part in the layer's tool changes the
        // C++ reads this result before it is set. Its tools have no value there and are zero here.
        let mut finish_layer_tcr = ToolChangeResult::default();
        let mut wall_idx = self.get_wall_filament_for_layer(layer);

        let mut local_z_layer_result: Vec<ToolChangeResult> =
            layer.local_z_tool_changes.iter().map(|change| self.emit_layer_tool_change(change)).collect();

        if wall_idx == -1 {
            let need_insert_solid_infill =
                self.m_wipe_tower_blocks.iter().any(|block| block.layers_type[self.m_cur_layer_id] != WipeTowerLayerType::Normal);
            if need_insert_solid_infill {
                wall_idx = self.m_current_tool as i32;
            } else {
                finish_layer_tcr = self.finish_layer_new(true, layer.extruder_fill, true)?;
                for block in &mut self.m_wipe_tower_blocks {
                    block.finish_depth[self.m_cur_layer_id] = block.start_depth;
                }
            }
        }

        let mut insert_finish_layer_idx = None;
        let mut layer_result: Vec<ToolChangeResult> = Vec::new();
        for (i, change) in layer.tool_changes.iter().enumerate() {
            let starts_with_wall = i == 0 && change.old_tool as i32 == wall_idx;
            if starts_with_wall {
                finish_layer_tcr = self.finish_layer_new(true, false, false)?;
            }
            layer_result.push(self.emit_layer_tool_change(change));
            if !starts_with_wall && change.new_tool as i32 == wall_idx {
                finish_layer_tcr = self.finish_layer_new(true, false, false)?;
                insert_finish_layer_idx = Some(i);
            }
        }

        if wall_idx != -1 {
            if layer.tool_changes.is_empty() {
                finish_layer_tcr = self.finish_layer_new(true, false, false)?;
            }
            for block in 0..self.m_wipe_tower_blocks.len() {
                self.emit_finish_block(layer, block, wall_idx, &mut finish_layer_tcr, &mut layer_result, &mut local_z_layer_result);
            }
        }

        if layer_result.is_empty() {
            layer_result.push(finish_layer_tcr);
        } else if is_valid_gcode(&finish_layer_tcr.gcode) {
            match insert_finish_layer_idx {
                None => {
                    layer_result[0] = merge_tcr(&finish_layer_tcr, &layer_result[0]);
                    layer_result[0].force_travel = true;
                }
                Some(i) => layer_result[i] = merge_tcr(&layer_result[i], &finish_layer_tcr),
            }
        }
        Ok((layer_result, local_z_layer_result))
    }

    /// The loop body of `emit_finish_blocks_for_wall`, WipeTower2.cpp:3645-3717: what the tool changes of the layer leave
    /// free in a block is filled, right after the last tool change into the filament that fills it.
    fn emit_finish_block(
        &mut self,
        layer: &WipeTowerInfo,
        block_idx: usize,
        effective_wall_idx: i32,
        finish_layer_tcr: &mut ToolChangeResult,
        layer_result: &mut [ToolChangeResult],
        local_z_layer_result: &mut [ToolChangeResult],
    ) {
        let cur_layer = self.m_cur_layer_id;
        let pw = self.m_perimeter_width;
        let block = &mut self.m_wipe_tower_blocks[block_idx];
        block.finish_depth[cur_layer] = block.start_depth + block.depth;
        if block.cur_depth as f64 + EPSILON >= (block.start_depth + block.layer_depths[cur_layer] - pw) as f64 {
            return;
        }
        let block = block.clone();
        let layer_type = block.layers_type[cur_layer];
        let mut finish_layer_filament = -1;
        if block.last_filament_change_id != -1 {
            finish_layer_filament = block.last_filament_change_id;
        } else if block.last_nozzle_change_id != -1 {
            finish_layer_filament = block.last_nozzle_change_id;
        }

        if let Some(first) = layer.tool_changes.first() {
            let last_layer_finish_block = self.get_block_by_category(self.get_filament_category(first.old_tool as i32));
            if last_layer_finish_block == Some(block_idx) && finish_layer_filament == -1 {
                finish_layer_filament = first.old_tool as i32;
            }
        }

        if finish_layer_filament == -1 {
            finish_layer_filament = effective_wall_idx;
        }

        let finish_block_tcr = if layer_type != WipeTowerLayerType::Normal {
            let tcr = self.finish_block_solid(&block, finish_layer_filament, layer_type);
            self.m_wipe_tower_blocks[block_idx].finish_depth[cur_layer] = block.start_depth + block.depth;
            tcr
        } else {
            let tcr = self.finish_block(&block, finish_layer_filament, layer.extruder_fill);
            self.m_wipe_tower_blocks[block_idx].finish_depth[cur_layer] = block.cur_depth;
            tcr
        };

        if let Some(item) = layer_result.iter_mut().find(|item| item.new_tool == finish_layer_filament) {
            *item = merge_tcr(item, &finish_block_tcr);
            return;
        }

        if block.last_filament_change_id == -1 {
            if let Some(item) = layer_result.iter_mut().find(|item| item.initial_tool == finish_layer_filament) {
                *item = merge_tcr(&finish_block_tcr, item);
                return;
            }
        }

        if finish_block_tcr.gcode.is_empty() {
            // nothing to insert
        } else if finish_layer_tcr.new_tool != finish_block_tcr.initial_tool && !local_z_layer_result.is_empty() {
            if let Some(item) = local_z_layer_result.iter_mut().find(|item| item.new_tool == finish_block_tcr.initial_tool) {
                *item = merge_tcr(item, &finish_block_tcr);
            }
        } else {
            *finish_layer_tcr = merge_tcr(finish_layer_tcr, &finish_block_tcr);
        }
    }

    /// WipeTower2.cpp:3817-3849
    fn generate_rib_polygon(&self, wt_box: &BoxCoordinates) -> Polygon {
        let diagonal_width = scaled_coord_of_float(self.m_rib_width) / 2;
        let (a, b) = (self.m_wipe_tower_width, self.m_wipe_tower_depth);
        let mut line_1 = Line::new(new_scale(Vec2f::zero()), new_scale(Vec2f::new(a, b)));
        let mut line_2 = Line::new(new_scale(Vec2f::new(a, 0.)), new_scale(Vec2f::new(0., b)));
        let diagonal_extra_length = cpp_max(0., self.m_rib_length - unscale_(line_1.length()) as f32) / 2.;
        // `get_current_layer_rib_len`
        let max_height = self.m_wipe_tower_height;
        let rib_len = (max_height - self.m_z_pos).abs() / max_height * diagonal_extra_length;
        let diagonal_extra_length = scaled_coord_of_float(rib_len) as f32;
        let y_shift = Point::new(0, scaled_coord_of_float(self.m_y_shift));

        line_1.extend(diagonal_extra_length as f64);
        line_2.extend(diagonal_extra_length as f64);
        let (line_1, line_2) = (line_1.translate(-y_shift), line_2.translate(-y_shift));

        let mut poly = Polygon::new();
        poly.points_mut().extend([wt_box.ld, wt_box.rd, wt_box.ru, wt_box.lu].map(new_scale));

        let polygons = [generate_rectange(&line_1, diagonal_width), generate_rectange(&line_2, diagonal_width), poly];
        union_(polygons.as_slice()).swap_remove(0)
    }

    /// `m_rib_offset` from the lowest wall, WipeTower2.cpp:3924-3927 and 4069-4072
    fn set_rib_offset(&mut self, result_wall: &[Polyline]) {
        if self.m_cur_layer_id == 0 {
            self.m_rib_offset = -unscaled_f(&polylines_extents(result_wall).min);
        }
    }

    /// WipeTower2.cpp:3876-3929
    fn generate_support_wall_new(
        &mut self,
        writer: &mut WipeTowerWriter2,
        wt_box: &BoxCoordinates,
        feedrate: f32,
        rib_wall: bool,
        extrude_perimeter: bool,
        skip_points: bool,
    ) -> Polygon {
        let par = &self.m_filpar[self.m_current_tool];
        let (retract_length, retract_speed) = (par.retract_length, par.retract_speed * 60.);
        let wt_box_polygon = generate_rectange_polygon(wt_box.ld, wt_box.ru);
        let mut wall_polygon = if rib_wall { self.generate_rib_polygon(wt_box) } else { wt_box_polygon.clone() };
        // A shifted rectangle is left as it is, because the fillet will cause it to be suspended.
        if self.m_used_fillet && (rib_wall || self.m_y_shift as f64 <= EPSILON) {
            if rib_wall {
                wall_polygon = WipeTower::rounding_polygon(&wall_polygon, 2., 30. / 180. * PI);
            }
            wall_polygon = union_([wall_polygon, wt_box_polygon].as_slice()).swap_remove(0);
        }
        if !extrude_perimeter {
            return wall_polygon;
        }

        let (result_wall, insert_skip_polygon) = if skip_points {
            let gap_length = (2.5 * self.m_perimeter_width as f64) as f32;
            contrust_gap_for_skip_points(&wall_polygon, &self.m_wall_skip_points[self.m_cur_layer_id], self.m_wipe_tower_width, gap_length)
        } else {
            (vec![to_polyline(&wall_polygon)], wall_polygon)
        };
        writer.generate_path(&result_wall, feedrate, retract_length, retract_speed);
        self.set_rib_offset(&result_wall);
        insert_skip_polygon
    }

    /// WipeTower2.cpp:3974-4074: the wall with the stabilization cone.
    fn generate_support_cone_wall(
        &mut self,
        writer: &mut WipeTowerWriter2,
        wt_box: &BoxCoordinates,
        feedrate: f32,
        infill_cone: bool,
        spacing: f32,
        skip_points: &[Vec2f],
    ) -> Result<Polygon, String> {
        let (width, depth) = (self.m_wipe_tower_width, self.m_wipe_tower_depth);
        let (_, support_scale) =
            plan::get_wipe_tower_cone_base(width as f64, self.m_wipe_tower_height as f64, depth as f64, self.m_wipe_tower_cone_angle as f64);

        // the former should actually work in both cases, but let's stay on the safe side (the 2.6.0 is close)
        let z = if self.m_no_sparse_layers { self.m_current_height + self.layer_info().height } else { self.layer_info().z } as f64;

        // `Geometry::deg2rad` of a float, and the tangent of one.
        let half_angle = PI as f32 * (self.m_wipe_tower_cone_angle / 2.) / 180_f64 as f32;
        let r = half_angle.tan() as f64 * (self.m_wipe_tower_height as f64 - z);
        let center = wt_box.lu + wt_box.rd;
        let center = Vec2f::new(center.x / 2., center.y / 2.);
        let w = (wt_box.lu.y - wt_box.ld.y) as f64;

        // First generate vector of points which form the boundary.
        let mut pts = vec![wt_box.ru];
        let alpha_start = ((0.5 * w) / r).asin();
        if !alpha_start.is_nan() && r > 0.5 * w + 0.01 {
            let mut alpha = alpha_start;
            while alpha < PI - alpha_start + 0.001 {
                let (sin, cos) = writer::sincos(alpha);
                pts.push(Vec2f::new((center.x as f64 + r * cos / support_scale) as f32, r.mul_add(sin, center.y as f64) as f32));
                alpha += (PI - 2. * alpha_start) / 40.;
            }
        }
        pts.push(wt_box.lu);
        pts.push(wt_box.ld);
        for i in (1..=pts.len() - 3).rev() {
            pts.push(Vec2f::new(pts[i].x, 2. * center.y - pts[i].y));
        }
        pts.push(wt_box.rd);

        // Create a Polygon from the points.
        let mut poly = Polygon::new();
        poly.points_mut().extend(pts.into_iter().map(new_scale));

        // Prepare polygons to be filled by infill.
        let mut polylines: Vec<Polyline> = Vec::new();
        if infill_cone && width > 2. * spacing && depth > 2. * spacing {
            let mut wt_rectangle = Polygon::new();
            wt_rectangle.points_mut().extend([wt_box.ld, wt_box.rd, wt_box.ru, wt_box.lu].map(new_scale));
            let delta = scale_(-spacing as f64 / 2.) as f32;
            let wt_rectangle = offset(&wt_rectangle, delta).swap_remove(0);
            let wt_contour = offset_ex(&ExPolygon::new(poly.clone()), delta).swap_remove(0);
            let mut infill_areas = diff_ex(&wt_contour, &wt_rectangle);
            if infill_areas.len() == 2 {
                let first_is_bottom = infill_areas[0].contour.points()[0].y < infill_areas[1].contour.points()[0].y;
                let bottom_expoly = infill_areas.swap_remove(if first_is_bottom { 0 } else { 1 });
                let mut filler = Fill::new_from_type(InfillPattern::MonotonicLine);
                filler.base.angle = PI as f32 * 45. / 180.;
                filler.base.spacing = spacing as f64;
                filler.base.bounding_box = bottom_expoly.bounding_box();
                let params = FillParams { density: 1., ..Default::default() };
                let surface = Surface::new(SurfaceType::Bottom, bottom_expoly);
                polylines = filler.fill_surface(&surface, &params).map_err(|e| format!("{e:?}"))?;
                if let (Some(first), Some(last)) = (polylines.first(), polylines.last()) {
                    if first.points[0].x > last.points[last.points.len() - 1].x {
                        polylines.reverse();
                        for p in &mut polylines {
                            p.reverse();
                        }
                    }
                }
            }
        }

        // Build result polylines: wall (with gap if requested) + infill
        let (mut result_wall, insert_skip_polygon) = if !skip_points.is_empty() {
            contrust_gap_for_skip_points(&poly, skip_points, width, (2.5 * self.m_perimeter_width as f64) as f32)
        } else {
            (vec![to_polyline(&poly)], poly)
        };

        // First layer cone infill (direct + mirrored = same behavior as two extrusions in original code)
        let mirrored: Vec<Polyline> = polylines
            .iter()
            .map(|line| {
                let mut mirrored = Polyline::new();
                mirrored.points.extend(line.points.iter().map(|p| new_scale(center - (unscale_cast_f(p) - center))));
                mirrored
            })
            .collect();
        result_wall.extend(polylines);
        result_wall.extend(mirrored);

        let par = &self.m_filpar[self.m_current_tool];
        writer.generate_path(&result_wall, feedrate, par.retract_length, par.retract_speed * 60.);
        self.set_rib_offset(&result_wall);
        Ok(insert_skip_polygon)
    }

    /// The printer's bed in the tower's frame limits where the interface filament is primed, WipeTower2.cpp:4328-4348 and
    /// 4638-4656.
    fn interface_start(&self, pos: Vec2f, pre_extrusion_dist: f32) -> Vec2f {
        let bed = self.m_shared_print_bed.bounding_box();
        let shift = (-self.m_wipe_tower_pos - self.m_rib_offset).x as f64; // first layer never be contact
        let (min_x, max_x) = (unscale_(bed.min.x as f64) + shift, unscale_(bed.max.x as f64) + shift);
        let mut stop_x = if pos.x < self.m_wipe_tower_width / 2. { pos.x - pre_extrusion_dist } else { pos.x + pre_extrusion_dist };
        if (stop_x as f64) < min_x {
            stop_x = min_x as f32;
        }
        if stop_x as f64 > max_x {
            stop_x = max_x as f32;
        }
        Vec2f::new(stop_x, pos.y)
    }

    /// WipeTower2.cpp:4295-4351
    pub(super) fn get_next_pos(&mut self, cleaning_box: &BoxCoordinates, wipe_length: f32, solid_toolchange: bool) -> Vec2f {
        let line_count = (wipe_length / (cleaning_box.rd.x - cleaning_box.ld.x)) as i32;

        let mut dy = self.get_block_gap_width(self.m_current_tool, false);
        if self.m_cur_layer_id == 0 {
            dy /= self.m_extra_spacing_wipe;
        }
        let y_offset = line_count as f32 * dy;
        let pos_offset = Vec2f::new(0., self.m_depth_traversed);

        let res = match self.m_cur_layer_id % 4 {
            0 => cleaning_box.ld + pos_offset,
            1 => cleaning_box.rd + pos_offset + Vec2f::new(0., y_offset),
            2 => cleaning_box.rd + pos_offset,
            _ => cleaning_box.ld + pos_offset + Vec2f::new(0., y_offset),
        };
        if !(solid_toolchange && self.m_enable_tower_interface_features) {
            return res;
        }

        let mut pre_extrusion_dist = 0.;
        if self.m_use_gap_wall {
            pre_extrusion_dist = self.m_filpar[self.m_current_tool].filament_tower_interface_pre_extrusion_dist;
        }
        if self.m_no_sparse_layers && self.m_first_contact_layer_id >= 0 {
            pre_extrusion_dist = 0.;
            self.m_first_contact_layer_id = -1;
        }
        self.interface_start(res, pre_extrusion_dist)
    }

    /// WipeTower2.cpp:4404-4424
    fn align_perimeter(&self, perimeter_box: &BoxCoordinates) -> BoxCoordinates {
        let pw = self.m_perimeter_width;
        let mut aligned_box = *perimeter_box;

        let up = ((perimeter_box.lu.y - pw) as f64 - EPSILON) as f32;
        let up = cpp_min(align_ceil(up, pw) + pw, self.m_wipe_tower_depth);

        let down = ((perimeter_box.ld.y - pw) as f64 + EPSILON) as f32;
        let down = cpp_max(align_floor(down, pw) + pw, -self.m_y_shift);

        aligned_box.lu.y = up;
        aligned_box.ru.y = up;
        aligned_box.ld.y = down;
        aligned_box.rd.y = down;
        aligned_box
    }

    /// WipeTower2.cpp:4426-4437: where the current block has nothing below it, from and to which y.
    fn get_floating_area(&self) -> Option<(f32, f32)> {
        if self.m_layer_info? <= 1 {
            return None;
        }
        let block = &self.m_wipe_tower_blocks[self.m_cur_block?];
        Some((block.finish_depth[self.m_cur_layer_id - 1], block.start_depth + block.depth - self.m_perimeter_width))
    }

    /// WipeTower2.cpp:4439-4449
    pub(super) fn need_thick_bridge_flow(&self, pos_y: f32) -> bool {
        if self.m_layer_height as f64 >= 0.2 {
            return false;
        }
        self.get_floating_area().map_or(false, |(y_min, y_max)| pos_y > y_min && pos_y < y_max)
    }

    /// The free part of a block on this layer, WipeTower2.cpp:4470-4472 and 4593-4594.
    fn free_block_box(&self, block: &WipeTowerBlock) -> BoxCoordinates {
        let pw = self.m_perimeter_width;
        BoxCoordinates::from_pos(
            Vec2f::new(pw, block.cur_depth),
            self.m_wipe_tower_width - 2. * pw,
            block.start_depth + block.layer_depths[self.m_cur_layer_id] - block.cur_depth - pw,
        )
    }

    /// WipeTower2.cpp:4451-4565
    fn finish_block(&mut self, block: &WipeTowerBlock, filament_id: i32, extrude_fill: bool) -> ToolChangeResult {
        let pw = self.m_perimeter_width;
        let mut writer = self.new_writer(self.m_layer_height, pw, self.m_extrusion_flow, filament_id as usize);
        writer.set_y_shift(self.m_y_shift);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        // Slow down on the 1st layer.
        let first_layer = self.is_first_layer();
        let feedrate = if first_layer {
            self.m_first_layer_speed * 60.
        } else {
            cpp_min(self.m_wipe_tower_max_purge_speed * 60., self.m_infill_speed * 60.)
        };

        let fill_box = self.free_block_box(block);
        writer.set_initial_position(
            if self.m_left_to_right { fill_box.ru } else { fill_box.lu },
            self.m_wipe_tower_width,
            self.m_wipe_tower_depth,
            self.m_internal_rotation,
        );

        let mut finish_rect_wipe_path: Vec<Vec2f> = Vec::new();
        // inner perimeter of the sparse section, if there is space for it:
        if fill_box.ru.y - fill_box.rd.y > WT_EPSILON {
            writer.rectangle_fill_box(self, &fill_box, &mut finish_rect_wipe_path, feedrate);
        }
        if extrude_fill {
            let solid_infill = self.fill_is_solid(first_layer);
            self.extrude_empty_grid(&mut writer, &fill_box, first_layer, solid_infill, feedrate, &mut finish_rect_wipe_path);
        }

        // outer perimeter (always):
        let wt_box = self.align_perimeter(&BoxCoordinates::from_pos(Vec2f::zero(), self.m_wipe_tower_width, self.layer_info().depth + pw));
        Self::add_wipe_to_next_corner(&mut writer, &wt_box, &finish_rect_wipe_path);

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        self.count_finished_layer(&mut writer, filament_id as usize, first_layer);
        self.construct_block_tcr(&writer, filament_id, true)
    }

    /// WipeTower2.cpp:4567-4691
    fn finish_block_solid(&mut self, block: &WipeTowerBlock, filament_id: i32, layer_type: WipeTowerLayerType) -> ToolChangeResult {
        let pw = self.m_perimeter_width;
        let mut layer_height = self.m_layer_height;
        let mut e_flow = self.m_extrusion_flow;
        if self.m_cur_layer_id > 1
            && block.layers_type[self.m_cur_layer_id - 1] == WipeTowerLayerType::Normal
            && self.m_extrusion_flow < self.extrusion_flow(0.2)
        {
            layer_height = 0.2;
            e_flow = self.extrusion_flow(0.2);
        }

        let mut writer = self.new_writer(layer_height, pw, e_flow, filament_id as usize);
        writer.set_y_shift(self.m_y_shift);
        writer.append(&format!(";{}\n", tag(ETags::WipeTowerStart)));

        // Slow down on the 1st layer.
        let first_layer = self.is_first_layer();
        let feedrate = if matches!(layer_type, WipeTowerLayerType::Contact | WipeTowerLayerType::ContactUp) {
            20. * 60.
        } else {
            let speed = if first_layer { self.m_first_layer_speed } else { self.m_infill_speed };
            cpp_min(speed * 60., self.m_wipe_tower_max_purge_speed * 60.)
        };
        let fill_box = self.free_block_box(block);
        let dy = fill_box.lu.y - fill_box.ld.y;
        let n = ((dy as f64 + 0.25 * pw as f64) / pw as f64 + 1.) as i32;
        let gird_depth = pw * (n - 1) as f32;
        let (mut initial_pos, left_to_right, up_to_down) = match self.m_cur_layer_id % 4 {
            0 => (fill_box.ld, true, false),
            1 => (Vec2f::new(fill_box.rd.x, fill_box.rd.y + gird_depth), false, true),
            2 => (fill_box.rd, false, false),
            _ => (Vec2f::new(fill_box.ld.x, gird_depth + fill_box.ld.y), true, true),
        };
        self.m_left_to_right = left_to_right;

        // Extrude infill to support the material to be printed above.
        let left = fill_box.lu.x;
        let right = fill_box.ru.x;
        writer
            .append(";--------------------\n; CP EMPTY GRID START\n")
            .comment_with_value(" layer #", self.m_num_layer_changes as i32 + 1);
        let par = &self.m_filpar[self.m_current_tool];
        let is_interface = layer_type == WipeTowerLayerType::Contact && self.m_enable_tower_interface_features;
        let interface_temp_differs = is_interface && par.filament_tower_interface_print_temp != par.temperature;
        let is_full_block = ((block.cur_depth - block.start_depth).abs() as f64) < EPSILON;
        if is_full_block && is_interface {
            let pre_extrusion_dist = if self.m_use_gap_wall { par.filament_tower_interface_pre_extrusion_dist } else { 0. };
            initial_pos = self.interface_start(initial_pos, pre_extrusion_dist);
            if interface_temp_differs {
                writer.format_line_m109(par.filament_tower_interface_print_temp, self.m_current_tool as i32, "");
            }
            writer.retract(-par.filament_tower_interface_pre_extrusion_length - 2., 100.);
        }
        writer.set_initial_position(initial_pos, self.m_wipe_tower_width, self.m_wipe_tower_depth, self.m_internal_rotation);

        for i in 0..n {
            writer.extrude(if self.m_left_to_right { right } else { left }, writer.y(), feedrate);
            if i == n - 1 {
                writer.add_wipe_point(writer.pos());
                writer.add_wipe_point(Vec2f::new(if self.m_left_to_right { left } else { right }, writer.y()));
                break;
            }
            self.m_left_to_right = !self.m_left_to_right;
            writer.extrude(writer.x(), if up_to_down { writer.y() - pw } else { writer.y() + pw }, feedrate);
        }
        if interface_temp_differs {
            writer.format_line_m104(par.temperature, self.m_current_tool as i32, true, "");
        }
        writer.append("; CP EMPTY GRID END\n;------------------\n\n\n\n\n\n\n");

        writer.append(&format!(";{}\n", tag(ETags::WipeTowerEnd)));

        self.count_finished_layer(&mut writer, filament_id as usize, first_layer);
        self.construct_block_tcr(&writer, filament_id, true)
    }
}
