//! `class WipeTowerIntegration` (GCode.hpp:73-174, GCode.cpp:302-1711): the prime tower's G-code among the print's.
//!
//! Dead C++ functions are left out: `generate_path_to_wipe_tower` (GCode.cpp:1106-1224) has no caller, and nothing calls
//! `WipeTower2::plan_local_z_reserve`, so that the tower never has a reserve for the tool changes of the Local-Z passes
//! (1413-1592).

use super::travel::{check_add_eol, custom_gcode_changes_tool};
use super::{ExportResult, GCode, GCodeOutputStream, LayerToPrint, Thrown};
use crate::config_access::ConfigAccess;
use crate::g_code_writer::{gcode_flavor, is_approx, GCodeWriter, LiftType};
use crate::gcode::print_extents;
use crate::gcode::wipe_tower::{ToolChangeResult, Vec2f};
use crate::gcode::wipe_tower2::never_skip_tag;
use crate::libslic3r::scale_;
use crate::print::{Print, WipeTowerData, TL_SMOOTH};
use crate::print_config::enums::GCodeFlavor;
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::bounding_box::{BoundingBox, BoundingBoxf};
use libslic3r::config::{ConfigOptionBool, ConfigOptionFloat, ConfigOptionInt, ConfigOptionString, DynamicConfig};
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::geometry::{cross2f, Point, Vec2d, Vec3d};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::print_base::{SlicingNotificationType, StepWarning, WarningLevel};
use libslic3r::placeholder_parser::PlaceholderParser;

/// GCode.cpp:92-94
const G_MIN_PURGE_VOLUME: f32 = 100.;
const G_PURGE_VOLUME_ONE_TIME: f32 = 135.;
const G_MAX_FLUSH_COUNT: i32 = 4;

/// `Eigen::Rotation2Df(angle)`
#[derive(Clone, Copy)]
struct Rotation2Df {
    sin: f32,
    cos: f32,
}

impl Rotation2Df {
    /// Out of line, so that the sine and the cosine are folded into one call as they are in the C++.
    #[inline(never)]
    fn new(angle: f32) -> Self {
        Rotation2Df { sin: angle.sin(), cos: angle.cos() }
    }

    /// `rotation * p`: Eigen's product of a matrix and a vector, which adds two products that are functions of their own.
    fn rotate(self, p: Vec2f) -> Vec2f {
        Vec2f::new(self.cos * p.x + -self.sin * p.y, self.sin * p.x + self.cos * p.y)
    }
}

/// `std::getline` and the parsing of a G1 line in `transform_gcode` (GCode.cpp:302-352) and
/// `post_process_wipe_tower_moves` (1224-1307).
struct MoveLine {
    /// The line without its X and Y.
    rest: String,
    never_skip: bool,
}

/// Takes the X and Y of `line` into `pos`.
fn take_position(mut line: String, pos: &mut Vec2f) -> MoveLine {
    let tag = never_skip_tag();
    let mut never_skip = false;
    if let Some(it) = line.find(tag) {
        // remove the tag and remember we saw it
        never_skip = true;
        // `line.erase(it, it + tag.size())`: the second argument is a count, so more than the tag can go.
        let end = line.len().min(it + it + tag.len());
        line.replace_range(it..end, "");
    }
    let mut rest = String::with_capacity(line.len());
    let mut left = line.as_str();
    while let Some(ch) = left.chars().next() {
        left = &left[ch.len_utf8()..];
        if ch != 'X' && ch != 'Y' {
            rest.push(ch);
            continue;
        }
        let len = left.find(|c: char| !(c.is_ascii_digit() || matches!(c, '+' | '-' | '.' | 'e' | 'E'))).unwrap_or(left.len());
        // The stream fails on a text that is no number, and the rest of the line is lost.
        let Ok(value) = left[..len].parse::<f32>() else { break };
        if ch == 'X' {
            pos.x = value;
        } else {
            pos.y = value;
        }
        left = &left[len..];
    }
    MoveLine { rest, never_skip }
}

/// The lines of `while (stream) { std::getline(stream, line); ... }`: one more than there are, empty after a line end.
/// Without a line end at the end of the text the last `line` is worked on again as it was left.
fn for_each_line(gcode: &str, mut work: impl FnMut(&mut String)) {
    let mut line = String::new();
    let mut left = gcode;
    loop {
        match left.find('\n') {
            Some(eol) => {
                line = left[..eol].to_string();
                left = &left[eol + 1..];
                work(&mut line);
            }
            None if left.is_empty() => {
                line.clear();
                work(&mut line);
                return;
            }
            None => {
                line = left.to_string();
                work(&mut line);
                work(&mut line);
                return;
            }
        }
    }
}

/// The X and Y of a move at its place on the bed, where they differ from the last ones or `never_skip` is set.
fn moved_line(start: &str, moved: &MoveLine, transformed_pos: Vec2f, old_pos: &mut Vec2f, extruder_offset: Vec2f) -> String {
    if transformed_pos == *old_pos && !moved.never_skip {
        return moved.rest.clone();
    }
    let mut words = start.to_string();
    if transformed_pos.x != old_pos.x || moved.never_skip {
        words += &format!(" X{:.3}", transformed_pos.x - extruder_offset.x);
    }
    if transformed_pos.y != old_pos.y || moved.never_skip {
        words += &format!(" Y{:.3}", transformed_pos.y - extruder_offset.y);
    }
    words.push(' ');
    *old_pos = transformed_pos;
    moved.rest.replacen(start, &words, 1)
}

/// GCode.cpp:302-352
fn transform_gcode(gcode: &str, mut pos: Vec2f, translation: Vec2f, angle: f32) -> String {
    let rotation = Rotation2Df::new(angle);
    let mut gcode_out = String::new();
    let mut old_pos = Vec2f::new(-1000.1, -1000.1);
    for_each_line(gcode, |line| {
        if line.starts_with("G1 ") {
            let moved = take_position(std::mem::take(line), &mut pos);
            let transformed_pos = rotation.rotate(pos) + translation;
            *line = moved_line("G1 ", &moved, transformed_pos, &mut old_pos, Vec2f::new(0., 0.));
        }
        gcode_out += line;
        gcode_out.push('\n');
    });
    gcode_out
}

/// GCode.cpp:354-366. Park X just outside the tower's X extent (right-pref, offset clearance, clamped to bed). gcode coords.
fn get_wipe_avoid_pos_x(wt_min: Vec2f, wt_max: Vec2f, offset: f32, bed_min_x: f32, bed_max_x: f32) -> f32 {
    let tower_max_x = wt_max.x;
    let tower_min_x = wt_min.x;
    let right = if bed_max_x < tower_max_x + offset { bed_max_x } else { tower_max_x + offset };
    let left = if tower_min_x - offset < bed_min_x { bed_min_x } else { tower_min_x - offset };
    if right > tower_max_x {
        return right;
    }
    if left < tower_min_x {
        return left;
    }
    0.5 * (bed_min_x + bed_max_x)
}

/// `scaled(Vec2d)`, which truncates
fn scaled(v: Vec2d) -> Point {
    Point::new(scale_(v.x) as i64, scale_(v.y) as i64)
}

/// `unscale(p).cast<double>()`
fn unscale(p: Point) -> Vec2d {
    super::unscale_point(p)
}

/// Line.hpp:123-148 `line_alg::intersection` of `Linef(a1, b1)` and `Linef(a2, b2)`
fn intersection(a1: Vec2d, b1: Vec2d, a2: Vec2d, b2: Vec2d) -> Option<Vec2d> {
    let v1 = b1 - a1;
    let v2 = b2 - a2;
    let denom = cross2f(v1, v2);
    if denom.abs() < EPSILON {
        return None;
    }
    let v12 = a1 - a2;
    let nume_a = cross2f(v2, v12);
    let nume_b = cross2f(v1, v12);
    let t1 = nume_a / denom;
    let t2 = nume_b / denom;
    // Get the intersection point.
    ((0. ..=1.).contains(&t1) && (0. ..=1.).contains(&t2)).then(|| Vec2d::new(a1.x + t1 * v1.x, a1.y + t1 * v1.y))
}

/// The function `ray_line_isect` of `detour_around_wipe_tower` (GCode.cpp:1029-1040)
fn ray_line_isect(ro: Vec2d, rd: Vec2d, a: Vec2d, b: Vec2d) -> Option<Vec2d> {
    let sd = b - a;
    let denom = cross2f(rd, sd);
    if denom.abs() < 1e-9 {
        return None;
    }
    let delta = ro - a;
    let t = cross2f(sd, delta) / denom;
    let u = cross2f(rd, delta) / denom;
    (t >= 0. && (0. ..=1.).contains(&u)).then(|| Vec2d::new(ro.x + t * rd.x, ro.y + t * rd.y))
}

/// GCode.cpp:1011-1104 `WipeTowerIntegration::detour_around_wipe_tower`.
/// Compute a detour path around the wipe tower bounding box.
/// Returns a polyline whose last point is target_pos, with intermediate waypoints that route around the tower rectangle to
/// avoid crossing through the tower body.
pub fn detour_around_wipe_tower(start_pos: Point, target_pos: Point, avoid_bbx_in: &BoundingBox) -> Vec<Point> {
    // The caller has already built the bbox in object coordinates from the actual outer wall geometry (includes
    // brim/rib/fillet). Apply a small safety margin (2 mm, matching BambuStudio).
    let mut avoid_bbx = *avoid_bbx_in;
    avoid_bbx.offset((2.0 / scaling_factor()) as i64 as f64);

    if start_pos == target_pos {
        return vec![target_pos];
    }

    let bbox_ctr = unscale(avoid_bbx.center());
    let target_u = unscale(target_pos);
    let start_u = unscale(start_pos);

    // Ray direction: from target toward the nearest bbox edge horizontally.
    let v = Vec2d::new(if target_u.x < bbox_ctr.x { -1. } else { 1. }, 0.);

    // First intersection: ray from target along v with the bbox edges.
    let bbox_pts = avoid_bbx.polygon().points;
    let n = bbox_pts.len();
    let edge = |i: usize| (unscale(bbox_pts[i]), unscale(bbox_pts[(i + 1) % n]));
    let first = (0..n).find_map(|i| {
        let (a, b) = edge(i);
        ray_line_isect(target_u, v, a, b).map(|isect| (i, isect))
    });
    let Some((idx1, pt1)) = first else { return vec![target_pos] };

    // Second intersection: line from start to pt1 with the remaining bbox edges.
    let second = (0..n).filter(|&i| i != idx1).find_map(|i| {
        let (a, b) = edge(i);
        intersection(start_u, pt1, a, b).map(|isect| (i, isect))
    });

    let mut result = match second {
        None => vec![scaled(pt1)],
        Some((idx2, pt2)) => {
            // Walk the shorter perimeter path between the two intersection points.
            let walk = |fwd: bool| {
                let mut p = vec![scaled(pt2)];
                let mut i = idx2;
                while i != idx1 {
                    i = if fwd { (i + 1) % n } else { (i + n - 1) % n };
                    p.push(bbox_pts[i]);
                }
                p.push(scaled(pt1));
                p
            };
            let length = |p: &[Point]| {
                p.windows(2).fold(0., |len, pair| {
                    let d = unscale(pair[1]) - unscale(pair[0]);
                    len + (d.x * d.x + d.y * d.y).sqrt()
                })
            };
            let (pf, pr) = (walk(true), walk(false));
            if length(&pf) <= length(&pr) {
                pf
            } else {
                pr
            }
        }
    };
    result.push(target_pos);
    result
}

/// GCode.hpp:73-174
pub struct WipeTowerIntegration<'a> {
    m_wipe_tower_pos: Vec2f,
    m_wipe_tower_rotation: f32,
    m_extruder_offsets: Vec<Vec2d>,
    /// Reference to cached values at the Printer class.
    m_data: &'a WipeTowerData,
    /// Current layer index.
    m_layer_idx: i32,
    m_tool_change_idx: usize,
    /// The next one of the layer's tool changes for Local-Z passes.
    m_local_z_tool_change_idx: usize,
    m_last_wipe_tower_print_z: f64,
    // BBS
    m_plate_origin: Vec3d,
    m_single_extruder_multi_material: bool,
    m_enable_timelapse_print: bool,
    m_is_first_print: bool,
    m_wipe_tower_bbx: BoundingBoxf,
    m_rib_offset: Vec2f,
}

impl<'a> WipeTowerIntegration<'a> {
    pub fn new(print: &'a Print<'_>) -> Self {
        let config = print.config();
        let plate_idx = print.get_plate_index();
        let data = print.wipe_tower_data();
        WipeTowerIntegration {
            m_wipe_tower_pos: Vec2f::new(config.float_at("wipe_tower_x", plate_idx) as f32, config.float_at("wipe_tower_y", plate_idx) as f32),
            m_wipe_tower_rotation: config.float("wipe_tower_rotation_angle") as f32,
            m_extruder_offsets: config.points("extruder_offset").to_vec(),
            m_data: data,
            m_layer_idx: -1,
            m_tool_change_idx: 0,
            m_local_z_tool_change_idx: 0,
            m_last_wipe_tower_print_z: 0.,
            m_plate_origin: print.get_plate_origin(),
            m_single_extruder_multi_material: config.boolean("single_extruder_multi_material"),
            m_enable_timelapse_print: config.int("timelapse_type") == TL_SMOOTH,
            m_is_first_print: true,
            m_wipe_tower_bbx: data.bbx,
            m_rib_offset: data.rib_offset,
        }
    }

    pub fn next_layer(&mut self) {
        self.m_layer_idx += 1;
        self.m_tool_change_idx = 0;
        self.m_local_z_tool_change_idx = 0;
    }

    pub fn enable_timelapse_print(&self) -> bool {
        self.m_enable_timelapse_print
    }

    pub fn set_is_first_print(&mut self, is: bool) {
        self.m_is_first_print = is;
    }

    /// The tool changes of the current layer; `None` above the tower.
    fn layer_tool_changes(&self) -> Option<&'a [ToolChangeResult]> {
        self.m_data.tool_changes.get(self.m_layer_idx as usize).map(Vec::as_slice)
    }

    fn rotation(&self) -> f32 {
        self.m_wipe_tower_rotation / 180. * std::f64::consts::PI as f32
    }

    /// GCode.cpp:1313-1324
    fn extruder_offset_at(&self, extruder_id: usize) -> Vec2f {
        // If the extruder_id is out of range, we return the offset of the first extruder.
        let offset = match self.m_extruder_offsets.get(extruder_id) {
            Some(offset) if !self.m_single_extruder_multi_material => offset,
            _ => &self.m_extruder_offsets[0],
        };
        Vec2f::new(offset.x as f32, offset.y as f32)
    }

    /// GCode.cpp:1228-1311. This function postprocesses gcode_original, rotates and moves all G1 extrusions and returns
    /// resulting gcode. Starting position has to be supplied explicitely (otherwise it would fail in case first G1 command
    /// only contained one coordinate)
    fn post_process_wipe_tower_moves(&self, tcr: &ToolChangeResult, translation: Vec2f, angle: f32) -> String {
        let initial_offset = self.extruder_offset_at(tcr.initial_tool as usize);
        let mut extruder_offset = initial_offset;
        let rotation = Rotation2Df::new(angle);

        let mut gcode_out = String::new();
        let mut pos = tcr.start_pos;
        let trans_pos = |p: Vec2f| rotation.rotate(p) + translation;
        let mut transformed_pos = trans_pos(pos);
        let mut old_pos = Vec2f::new(-1000.1, -1000.1);

        for_each_line(&tcr.gcode, |line| {
            // All G1 commands should be translated and rotated. X and Y coords are
            // only pushed to the output when they differ from last time.
            // WT generator can override this by appending the never_skip_tag
            if let Some(start) = ["G1 ", "G2 ", "G3 "].into_iter().find(|start| line.starts_with(start)) {
                let moved = take_position(std::mem::take(line), &mut pos);
                transformed_pos = trans_pos(pos);
                *line = moved_line(start, &moved, transformed_pos, &mut old_pos, extruder_offset);
            }

            gcode_out += line;
            gcode_out.push('\n');

            // If this was a toolchange command, we should change current extruder offset
            // BBS
            if line == "[change_filament_gcode]" && !self.m_single_extruder_multi_material {
                extruder_offset = self.extruder_offset_at(tcr.new_tool as usize);

                // If the extruder offset changed, add an extra move so everything is continuous
                if extruder_offset != initial_offset {
                    gcode_out += &format!("G1 X{:.3} Y{:.3}\n", transformed_pos.x - extruder_offset.x, transformed_pos.y - extruder_offset.y);
                }
            }
        });
        gcode_out
    }

    fn check_new_tool(&self, function: &str, tcr: &ToolChangeResult, new_extruder_id: i32) -> ExportResult<()> {
        if new_extruder_id != -1 && new_extruder_id != tcr.new_tool {
            return Err(Thrown::invalid_argument(format!(
                "Error: WipeTowerIntegration::{function} unexpected toolchange: layer_idx={} tool_change_idx={} requested={new_extruder_id} expected={} initial={}",
                self.m_layer_idx, self.m_tool_change_idx, tcr.new_tool, tcr.initial_tool
            )));
        }
        Ok(())
    }

    /// GCode.cpp:508-768, for a Bambu Lab printer
    fn append_tcr(&self, gcodegen: &mut GCode<'_>, tcr: &ToolChangeResult, new_extruder_id: i32, z: f64) -> ExportResult<String> {
        self.check_new_tool("append_tcr", tcr, new_extruder_id)?;
        let filament = ConfigFlowDomain::Filament;
        let new_id = new_extruder_id as u32;

        let mut gcode = String::new();

        // Toolchangeresult.gcode assumes the wipe tower corner is at the origin (except for priming lines)
        // We want to rotate and shift all extrusions (gcode postprocessing) and starting and ending position
        let alpha = self.rotation();
        let rotation = Rotation2Df::new(alpha);
        let transform_wt_pt = |pt: Vec2f| rotation.rotate(pt) + self.m_wipe_tower_pos;

        let mut start_pos = tcr.start_pos;
        let mut end_pos = tcr.end_pos;
        if !tcr.priming {
            start_pos = transform_wt_pt(start_pos);
            end_pos = transform_wt_pt(end_pos);
        }

        let wipe_tower_offset = if tcr.priming { Vec2f::new(0., 0.) } else { self.m_wipe_tower_pos };
        let wipe_tower_rotation = if tcr.priming { 0. } else { alpha };

        let tcr_rotated_gcode = self.post_process_wipe_tower_moves(tcr, wipe_tower_offset, wipe_tower_rotation);

        // BBS: add partplate logic
        let plate_origin_2d = self.plate_origin_2d();

        // BBS: toolchange gcode will move to start_pos,
        // so only perform movement when printing sparse partition to support upper layer.
        // start_pos is the position in plate coordinate.
        if !tcr.priming && tcr.is_finish_first {
            // Move over the wipe tower.
            gcode += &gcodegen.retract_default();
            gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
            let point = gcodegen.wipe_tower_point_to_object_point(start_pos + plate_origin_2d);
            gcode += &gcodegen.travel_to(point, ExtrusionRole::Mixed, "Travel to a Wipe Tower", None);
            gcode += &gcodegen.unretract(0.);
        }

        // BBS: if needed, write the gcode_label_objects_end then priming tower, if the retract, didn't did it.
        gcodegen.m_writer.add_object_end_labels(&mut gcode);

        let current_z = gcodegen.m_writer.get_position().z;
        let z = if z == -1. { current_z } else { z }; // in case no specific z was provided, print at current_z pos
        if !is_approx(z, current_z) {
            gcode += &gcodegen.travel_to_tower_z(z, "Travel down to the last wipe tower layer.");
        }

        // Process the end filament gcode.
        let mut end_filament_gcode_str = String::new();
        let old_extruder_id = gcodegen.m_writer.extruder().map(|extruder| extruder.id());
        if let Some(old_extruder_id) = old_extruder_id {
            // Process the custom filament_end_gcode in case of single_extruder_multi_material.
            let filament_end_gcode = gcodegen.m_config.string_at("filament_end_gcode", old_extruder_id as usize).to_string();
            if !filament_end_gcode.is_empty() {
                end_filament_gcode_str = gcodegen.placeholder_parser_process("filament_end_gcode", &filament_end_gcode, old_extruder_id, None);
                check_add_eol(&mut end_filament_gcode_str);
            }
        }
        // BBS: increase toolchange count
        gcodegen.m_toolchange_count += 1;

        // BBS: should be placed before toolchange parsing
        let mut toolchange_retract_str = gcodegen.retract(true, false, LiftType::NormalLift, ExtrusionRole::None);
        check_add_eol(&mut toolchange_retract_str);

        // Process the custom change_filament_gcode. If it is empty, provide a simple Tn command to change the filament.
        // Otherwise, leave control to the user completely.
        let mut toolchange_gcode_str = String::new();
        let change_filament_gcode = gcodegen.m_config.string("change_filament_gcode").to_string();
        if !change_filament_gcode.is_empty() {
            let config = gcodegen.change_filament_config(tcr, old_extruder_id, new_id, z, start_pos);
            toolchange_gcode_str = gcodegen.placeholder_parser_process("change_filament_gcode", &change_filament_gcode, new_id, Some(&config));
            check_add_eol(&mut toolchange_gcode_str);

            // retract before toolchange
            toolchange_gcode_str = toolchange_retract_str + &toolchange_gcode_str;
            // BBS
            {
                // BBS: current position and fan_speed is unclear after interting change_filament_gcode
                check_add_eol(&mut toolchange_gcode_str);
                toolchange_gcode_str += ";_FORCE_RESUME_FAN_SPEED\n";
                gcodegen.m_writer.set_current_position_clear(false);
                // BBS: check whether custom gcode changes the z position. Update if changed
                gcodegen.update_z_from_gcode(&toolchange_gcode_str);
            }

            // move to start_pos for wiping after toolchange
            let point = gcodegen.wipe_tower_point_to_object_point(start_pos + plate_origin_2d);
            let mut start_pos_str = gcodegen.travel_to(point, ExtrusionRole::Mixed, "Move to start pos", None);
            check_add_eol(&mut start_pos_str);
            toolchange_gcode_str += &start_pos_str;

            // unretract before wiping
            toolchange_gcode_str += &gcodegen.unretract(0.);
            check_add_eol(&mut toolchange_gcode_str);
        }

        let mut toolchange_command = String::new();
        if tcr.priming || (new_extruder_id >= 0 && gcodegen.m_writer.need_toolchange(new_id)) {
            toolchange_command = gcodegen.m_writer.toolchange(new_id);
        }
        if !custom_gcode_changes_tool(&toolchange_gcode_str, &gcodegen.m_writer.toolchange_prefix(), new_id) {
            toolchange_gcode_str += &toolchange_command;
        } else {
            // We have informed the m_writer about the current extruder_id, we can ignore the generated G-code.
        }

        let idx = new_id as usize;
        let parser: &mut PlaceholderParser = &mut gcodegen.m_placeholder_parser_integration.parser;
        parser.set("current_extruder", new_extruder_id);
        parser.set("retraction_distance_when_cut", gcodegen.m_config.float_at("retraction_distances_when_cut", idx));
        parser.set("long_retraction_when_cut", gcodegen.m_config.bool_at("long_retractions_when_cut", idx));

        // Process the start filament gcode.
        let mut start_filament_gcode_str = String::new();
        let filament_start_gcode = gcodegen.m_config.string_at("filament_start_gcode", idx).to_string();
        if !filament_start_gcode.is_empty() {
            // Process the filament_start_gcode for the active filament only.
            let mut config = DynamicConfig::default();
            config.set_key_value("filament_extruder_id", Box::new(ConfigOptionInt::with_value(new_extruder_id)));
            start_filament_gcode_str = gcodegen.placeholder_parser_process("filament_start_gcode", &filament_start_gcode, new_id, Some(&config));
            check_add_eol(&mut start_filament_gcode_str);
        }

        // Insert the end filament, toolchange, and start filament gcode into the generated gcode.
        let mut config = DynamicConfig::default();
        config.set_key_value("filament_end_gcode", Box::new(ConfigOptionString::with_value(end_filament_gcode_str)));
        config.set_key_value("change_filament_gcode", Box::new(ConfigOptionString::with_value(toolchange_gcode_str)));
        config.set_key_value("filament_start_gcode", Box::new(ConfigOptionString::with_value(start_filament_gcode_str)));
        gcode += &gcodegen.process_tcr_gcode(&tcr_rotated_gcode, new_id, &config);

        // SoftFever: set new PA for new filament
        if gcodegen.m_config.flow_bool("enable_pressure_advance", filament, new_id) {
            gcode += &gcodegen.set_pressure_advance_of(new_id);
        }

        // A phony move to the end position at the wipe tower.
        let end = end_pos + plate_origin_2d;
        gcodegen.m_writer.travel_to_xy(Vec2d::new(end.x as f64, end.y as f64), "");
        let last_pos = gcodegen.wipe_tower_point_to_object_point(end);
        gcodegen.set_last_pos(last_pos);
        if !is_approx(z, current_z) {
            gcode += &gcodegen.travel_to_tower_z(current_z, "Travel back up to the topmost object layer.");
        } else {
            // Prepare a future wipe.
            gcodegen.m_wipe.reset_path();
            for &wipe_pt in &tcr.wipe_path {
                let point = gcodegen.wipe_tower_point_to_object_point(transform_wt_pt(wipe_pt));
                gcodegen.m_wipe.path.points.push(point);
            }
        }

        // Let the planner know we are traveling between objects.
        gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
        Ok(gcode)
    }

    fn plate_origin_2d(&self) -> Vec2f {
        Vec2f::new(self.m_plate_origin.x as f32, self.m_plate_origin.y as f32)
    }

    /// GCode.cpp:853-1096
    fn append_tcr2(&self, gcodegen: &mut GCode<'_>, tcr: &ToolChangeResult, new_extruder_id: i32, z: f64) -> ExportResult<String> {
        self.check_new_tool("append_tcr2", tcr, new_extruder_id)?;
        let filament = ConfigFlowDomain::Filament;
        let new_id = new_extruder_id as u32;

        let mut gcode = String::new();

        // Toolchangeresult.gcode assumes the wipe tower corner is at the origin (except for priming lines)
        // We want to rotate and shift all extrusions (gcode postprocessing) and starting and ending position
        let alpha = self.rotation();
        let rotation = Rotation2Df::new(alpha);
        let transform_wt_pt = |pt: Vec2f| rotation.rotate(pt) + (self.m_wipe_tower_pos + self.m_rib_offset);

        let mut start_pos = tcr.start_pos;
        let mut end_pos = tcr.end_pos;
        let mut tool_change_start_pos = if tcr.is_tool_change { tcr.tool_change_start_pos } else { start_pos };
        if !tcr.priming {
            start_pos = transform_wt_pt(start_pos);
            end_pos = transform_wt_pt(end_pos);
            tool_change_start_pos = transform_wt_pt(tool_change_start_pos);
        }

        let wipe_tower_offset = (if tcr.priming { Vec2f::new(0., 0.) } else { self.m_wipe_tower_pos }) + self.m_rib_offset;
        let wipe_tower_rotation = if tcr.priming { 0. } else { alpha };

        // For Snapmaker Artision
        gcodegen.m_next_wipe = Rotation2Df::new(wipe_tower_rotation).rotate(tcr.start_pos) + wipe_tower_offset;

        let tcr_rotated_gcode = self.post_process_wipe_tower_moves(tcr, wipe_tower_offset, wipe_tower_rotation);

        let plate_origin_2d = self.plate_origin_2d();

        let current_z = gcodegen.m_writer.get_position().z;
        let z = if z == -1. { current_z } else { z }; // in case no specific z was provided, print at current_z pos

        let will_go_down = !is_approx(z, current_z);
        if !tcr.priming && (tcr.is_finish_first || will_go_down) {
            // Move over the wipe tower.
            gcode += &gcodegen.retract_default();
            gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
            let move_pos = gcodegen.wipe_tower_point_to_object_point(start_pos + plate_origin_2d);
            gcode += &gcodegen.travel_to(move_pos, ExtrusionRole::Mixed, "Travel to a Wipe Tower", None);
            gcode += &gcodegen.unretract(0.);
        }

        if will_go_down {
            gcode += &gcodegen.travel_to_tower_z(z, "Travel down to the last wipe tower layer.");
        }

        let needs_toolchange = gcodegen.m_writer.need_toolchange(new_id);
        let will_detour = gcodegen.m_config.boolean("wipe_tower_wall_gap") && !tcr.priming && needs_toolchange;

        let is_ramming = gcodegen.m_config.boolean("single_extruder_multi_material")
            || gcodegen.m_config.flow_bool("filament_multitool_ramming", filament, tcr.initial_tool as u32);

        // Check whether this TCR carries a separate nozzle change (ramming) result.
        let has_nozzle_change = !tcr.nozzle_change_result.gcode.is_empty() && gcodegen.m_config.floats("nozzle_diameter").len() > 1;

        let auto_lift_type = gcodegen.tower_lift_type();
        let mut toolchange_retract_str = gcodegen.retract(tcr.is_tool_change && !has_nozzle_change, false, auto_lift_type, ExtrusionRole::None);
        check_add_eol(&mut toolchange_retract_str);

        let mut end_filament_gcode_str = String::new();
        if has_nozzle_change {
            let nozzle_change = &tcr.nozzle_change_result;
            // move to start_pos before nozzle change
            let start_pos = gcodegen.wipe_tower_point_to_object_point(transform_wt_pt(nozzle_change.start_pos) + plate_origin_2d);
            let mut start_pos_str = if will_go_down {
                let point = gcodegen.point_to_gcode(start_pos);
                gcodegen.m_writer.travel_to_xy(point, "Move to nozzle change start pos")
            } else {
                gcodegen.travel_to(start_pos, ExtrusionRole::Mixed, "Move to nozzle change start pos", None)
            };
            check_add_eol(&mut start_pos_str);
            let mut nozzle_change_gcode_trans = start_pos_str;
            nozzle_change_gcode_trans += &gcodegen.unretract(0.);
            nozzle_change_gcode_trans += &transform_gcode(&nozzle_change.gcode, nozzle_change.start_pos, wipe_tower_offset, wipe_tower_rotation);
            let last_pos = gcodegen.wipe_tower_point_to_object_point(transform_wt_pt(nozzle_change.end_pos) + plate_origin_2d);
            gcodegen.set_last_pos(last_pos);
            gcodegen.m_wipe.reset_path();
            for &wipe_pt in &nozzle_change.wipe_path {
                let point = gcodegen.wipe_tower_point_to_object_point(transform_wt_pt(wipe_pt) + plate_origin_2d);
                gcodegen.m_wipe.path.points.push(point);
            }
            nozzle_change_gcode_trans += &gcodegen.retract(tcr.is_tool_change, false, LiftType::NormalLift, ExtrusionRole::None);
            end_filament_gcode_str = nozzle_change_gcode_trans;
        }

        let mut toolchange_gcode_str = toolchange_retract_str + &end_filament_gcode_str;

        // Build wipe tower bounding box in object coordinates
        let mut tower_bbx = None;
        if will_detour {
            let bbox = BoundingBox::new_from_points(scaled(self.m_wipe_tower_bbx.min), scaled(self.m_wipe_tower_bbx.max));
            let mut points = bbox.polygon().points;
            for p in &mut points {
                let unscaled = unscale(*p);
                let pt = transform_wt_pt(Vec2f::new(unscaled.x as f32, unscaled.y as f32));
                *p = gcodegen.wipe_tower_point_to_object_point(pt + plate_origin_2d);
            }
            tower_bbx = Some(BoundingBox::new_from_points_slice(&points));

            // safe_x = tower-edge park (right-pref, 3mm, bed-clamped); gcode coord — don't re-add plate_origin to X below.
            // wt_min/wt_max are world coords (include plate origin), so the bed window must be shifted to the current plate too.
            let bed_bbx = self.bed_bbx(gcodegen, plate_origin_2d);
            let corner = |p: Vec2d| transform_wt_pt(Vec2f::new(p.x as f32, p.y as f32)) + plate_origin_2d;
            let wt_min = corner(self.m_wipe_tower_bbx.min);
            let wt_max = corner(self.m_wipe_tower_bbx.max);
            let safe_x = get_wipe_avoid_pos_x(wt_min, wt_max, 3., bed_bbx.min.x as f32, bed_bbx.max.x as f32);
            let safe_obj = gcodegen.wipe_tower_point_to_object_point(if tcr.is_contact {
                tool_change_start_pos + plate_origin_2d
            } else {
                Vec2f::new(safe_x, tool_change_start_pos.y + plate_origin_2d.y)
            });
            let point = gcodegen.point_to_gcode(safe_obj);
            toolchange_gcode_str += &gcodegen.m_writer.travel_to_xy(point, "");
            gcodegen.set_last_pos(safe_obj);
        }

        if tcr.priming || (new_extruder_id >= 0 && needs_toolchange) {
            if is_ramming {
                gcodegen.m_wipe.reset_path();
            }
            toolchange_gcode_str += &gcodegen.set_extruder(new_id, tcr.print_z as f64, false);
        }

        if crate::pin_4e2cec3!("WIPE_TOWER") && !gcodegen.m_config.boolean("wipe_tower_wall_gap") && !tcr.priming && needs_toolchange {
            let target_obj = gcodegen.wipe_tower_point_to_object_point(tool_change_start_pos + plate_origin_2d);
            let point = gcodegen.point_to_gcode(target_obj);
            toolchange_gcode_str += &gcodegen.m_writer.travel_to_xy(point, "Travel to wipe tower");
            gcodegen.set_last_pos(target_obj);
        }

        // Return detour: route back from the safe position to the wipe tower, avoiding the tower body
        if let Some(tower_bbx) = tower_bbx {
            let start_obj = gcodegen.last_pos();
            let target_obj = gcodegen.wipe_tower_point_to_object_point(tool_change_start_pos + plate_origin_2d);

            let detour = detour_around_wipe_tower(start_obj, target_obj, &tower_bbx);

            // Detour points are in gcode/world coords (include plate origin), so shift the bed window to the current plate.
            let bed_bbx = self.bed_bbx(gcodegen, plate_origin_2d);
            let use_avoid = detour.iter().all(|&point| bed_bbx.contains_point(gcodegen.point_to_gcode(point)));
            if use_avoid {
                for point in detour {
                    gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
                    let point = gcodegen.point_to_gcode(point);
                    toolchange_gcode_str += &gcodegen.m_writer.travel_to_xy(point, "Return to wipe tower");
                }
            } else if crate::pin_4e2cec3!("WIPE_TOWER") {
                gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
                let point = gcodegen.point_to_gcode(target_obj);
                toolchange_gcode_str += &gcodegen.m_writer.travel_to_xy(point, "Return to wipe tower");
            }
            gcodegen.set_last_pos(target_obj);
        }

        if gcodegen.m_config.boolean("enable_prime_tower") {
            let mut extra_unretract = 0.;
            if tcr.is_contact && gcodegen.m_config.boolean("enable_tower_interface_features") {
                extra_unretract = gcodegen.m_config.float_at("filament_tower_interface_pre_extrusion_length", tcr.new_tool as usize) as f32;
            }
            toolchange_gcode_str += &gcodegen.retract_default();
            toolchange_gcode_str += &gcodegen.m_writer.travel_to_z(z, "Force restore layer Z", true);
            toolchange_gcode_str += &gcodegen.unretract(extra_unretract);
        }

        let mut config = DynamicConfig::default();
        config.set_key_value("change_filament_gcode", Box::new(ConfigOptionString::with_value(toolchange_gcode_str)));
        config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(gcodegen.m_layer_index)));
        config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(tcr.print_z as f64)));
        config.set_key_value("toolchange_z", Box::new(ConfigOptionFloat::with_value(z)));

        gcode += &gcodegen.process_tcr_gcode(&tcr_rotated_gcode, new_id, &config);

        // SoftFever: set new PA for new filament
        if new_extruder_id != -1 && gcodegen.m_config.flow_bool("enable_pressure_advance", filament, new_id) {
            gcode += &gcodegen.set_pressure_advance_of(new_id);
        }

        // A phony move to the end position at the wipe tower.
        let end = end_pos + plate_origin_2d;
        gcodegen.m_writer.travel_to_xy(Vec2d::new(end.x as f64, end.y as f64), "");
        let last_pos = gcodegen.wipe_tower_point_to_object_point(end);
        gcodegen.set_last_pos(last_pos);
        if !is_approx(z, current_z) {
            gcode += &gcodegen.travel_to_tower_z(current_z, "Travel back up to the topmost object layer.");
        } else {
            // Prepare a future wipe.
            gcodegen.m_wipe.reset_path();
            for &wipe_pt in &tcr.wipe_path {
                let point = gcodegen.wipe_tower_point_to_object_point(transform_wt_pt(wipe_pt) + plate_origin_2d);
                gcodegen.m_wipe.path.points.push(point);
            }
            gcode += &gcodegen.retract_default();
        }

        // Let the planner know we are traveling between objects.
        gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
        Ok(gcode)
    }

    /// `BoundingBoxf bed_bbx(printable_area)` at the plate
    fn bed_bbx(&self, gcodegen: &GCode<'_>, plate_origin_2d: Vec2f) -> BoundingBoxf {
        let mut bed_bbx = BoundingBoxf::new_from_points_slice(gcodegen.m_config.points("printable_area"));
        bed_bbx.translate(plate_origin_2d.x as f64, plate_origin_2d.y as f64);
        bed_bbx
    }

    /// GCode.cpp:1326-1336
    fn prime(&self, gcodegen: &mut GCode<'_>) -> ExportResult<String> {
        let mut gcode = String::new();
        if !gcodegen.is_bbl_printer() {
            for tcr in self.m_data.priming.iter().filter(|tcr| !tcr.extrusions.is_empty()) {
                gcode += &self.append_tcr2(gcodegen, tcr, tcr.new_tool, -1.)?;
            }
        }
        Ok(gcode)
    }

    /// The function `realign_nominal_toolchange_idx` of `tool_change` (GCode.cpp:1342-1374)
    fn realign_nominal_toolchange_idx(&mut self, toolchanges: &[ToolChangeResult], requested_extruder_id: i32) {
        if requested_extruder_id < 0 || toolchanges.get(self.m_tool_change_idx).is_some_and(|tcr| tcr.new_tool == requested_extruder_id) {
            return;
        }
        let matches = |tcr: &ToolChangeResult| tcr.new_tool == requested_extruder_id;
        let start = self.m_tool_change_idx.min(toolchanges.len());
        let after = toolchanges[start..].iter().position(matches).map(|idx| start + idx);
        if let Some(matched_idx) = after.or_else(|| toolchanges.iter().position(matches)) {
            // Wipe tower nominal toolchange state mismatch, realigning
            self.m_tool_change_idx = matched_idx;
        }
    }

    /// GCode.cpp:1606-1609, 1669-1674: the change to a tool the tower has no change to, made without the tower.
    fn unplanned_tool_change(gcodegen: &mut GCode<'_>, extruder_id: i32) -> String {
        if !crate::pin_e8f1aa0!("GCODE") || extruder_id < 0 || !gcodegen.m_writer.need_toolchange(extruder_id as u32) {
            return String::new();
        }
        let print_z = gcodegen.m_writer.get_position().z - gcodegen.m_config.float("z_offset");
        gcodegen.set_extruder(extruder_id as u32, print_z, false)
    }

    /// GCode.cpp:1338-1676
    fn tool_change(&mut self, gcodegen: &mut GCode<'_>, extruder_id: i32, finish_layer: bool) -> ExportResult<String> {
        const FAILED: &str = "Wipe tower generation failed, possibly due to empty first layer.";
        let mut gcode = String::new();
        // Local-Z passes may leave a different tool active after the last
        // planned tower layer. The remaining object still needs its assigned
        // filament even though there is no tower G-code left to emit.
        let Some(toolchanges) = self.layer_tool_changes() else { return Ok(Self::unplanned_tool_change(gcodegen, extruder_id)) };
        let is_bbl_printer = gcodegen.is_bbl_printer();

        let wanted = gcodegen.m_writer.need_toolchange(extruder_id as u32) || finish_layer;
        if !is_bbl_printer {
            if !wanted {
                return Ok(gcode);
            }
            if self.m_tool_change_idx >= toolchanges.len() {
                return Err(FAILED.into());
            }
        }

        // Calculate where the wipe tower layer will be printed. -1 means that print z will not change,
        // resulting in a wipe tower with sparse layers.
        let mut wipe_tower_z = -1.;
        let mut ignore_sparse = false;
        if gcodegen.m_config.boolean("wipe_tower_no_sparse_layers") {
            wipe_tower_z = self.m_last_wipe_tower_print_z;
            ignore_sparse = toolchanges.len() == 1 && toolchanges[0].initial_tool == toolchanges[0].new_tool && (is_bbl_printer || self.m_layer_idx != 0);
            if self.m_tool_change_idx == 0 && !ignore_sparse {
                wipe_tower_z = self.m_last_wipe_tower_print_z + toolchanges[0].layer_height as f64;
            }
        }

        if is_bbl_printer {
            if self.m_enable_timelapse_print && self.m_is_first_print {
                gcode += &self.append_tcr(gcodegen, &toolchanges[0], toolchanges[0].new_tool, wipe_tower_z)?;
                self.m_tool_change_idx += 1;
                self.m_is_first_print = false;
            }
            if !(gcodegen.m_writer.need_toolchange(extruder_id as u32) || finish_layer) {
                return Ok(gcode);
            }
            if self.m_tool_change_idx >= toolchanges.len() {
                return Err(FAILED.into());
            }
        }

        if !ignore_sparse {
            self.realign_nominal_toolchange_idx(toolchanges, extruder_id);
            let tcr = &toolchanges[self.m_tool_change_idx];
            self.m_tool_change_idx += 1;
            gcode += &if is_bbl_printer {
                self.append_tcr(gcodegen, tcr, extruder_id, wipe_tower_z)?
            } else {
                self.append_tcr2(gcodegen, tcr, extruder_id, wipe_tower_z)?
            };
            self.m_last_wipe_tower_print_z = wipe_tower_z;
        }

        // Sparse tower layers may also omit a transition assumed unnecessary by
        // the preplan. Never let that suppress an actual runtime tool change.
        gcode += &Self::unplanned_tool_change(gcodegen, extruder_id);
        Ok(gcode)
    }

    /// GCode.cpp:1376-1431, the tool change of a Local-Z pass (`local_z_unplanned`): the next one the tower has planned for
    /// the passes of the layer if it is the one asked for, else one beside the tower.
    fn local_z_tool_change(&mut self, gcodegen: &mut GCode<'_>, extruder_id: u32, tower_z: f64) -> ExportResult<String> {
        if !gcodegen.m_writer.need_toolchange(extruder_id) {
            return Ok(String::new());
        }
        let planned = self.m_data.local_z_tool_changes.get(self.m_layer_idx as usize).and_then(|planned| planned.get(self.m_local_z_tool_change_idx));
        let current_tool = gcodegen.m_writer.extruder().map(|extruder| extruder.id() as i32);
        let is_next = |tcr: &&ToolChangeResult| tcr.new_tool == extruder_id as i32 && current_tool.is_none_or(|tool| tcr.initial_tool == tool);
        let Some(tcr) = planned.filter(is_next) else {
            return Ok(gcodegen.set_extruder(extruder_id, tower_z - gcodegen.m_config.float("z_offset"), false));
        };
        self.m_local_z_tool_change_idx += 1;
        if gcodegen.is_bbl_printer() {
            self.append_tcr(gcodegen, tcr, extruder_id as i32, tower_z)
        } else {
            self.append_tcr2(gcodegen, tcr, extruder_id as i32, tower_z)
        }
    }

    /// GCode.cpp:1677-1706
    fn is_empty_wipe_tower_gcode(&self, gcodegen: &GCode<'_>, extruder_id: i32, finish_layer: bool) -> ExportResult<bool> {
        if crate::pin_e8f1aa0!("GCODE") && extruder_id >= 0 && gcodegen.m_writer.need_toolchange(extruder_id as u32) {
            return Ok(false);
        }
        let Some(toolchanges) = self.layer_tool_changes() else { return Ok(true) };

        let ignore_sparse = gcodegen.m_config.boolean("wipe_tower_no_sparse_layers")
            && toolchanges.len() == 1
            && toolchanges[0].initial_tool == toolchanges[0].new_tool;

        if self.m_enable_timelapse_print && self.m_is_first_print {
            return Ok(false);
        }

        if gcodegen.m_writer.need_toolchange(extruder_id as u32) || finish_layer {
            if self.m_tool_change_idx >= toolchanges.len() {
                return Err("Wipe tower generation failed, possibly due to empty first layer.".into());
            }

            if !ignore_sparse {
                return Ok(false);
            }
        }

        Ok(true)
    }

    /// GCode.cpp:1708-1712, which writes nothing; in 2.4.1 (1687-1702): print is finished. Now it remains to unload the
    /// filament safely with ramming over the wipe tower.
    fn finalize(&self, gcodegen: &mut GCode<'_>) -> ExportResult<String> {
        let mut gcode = String::new();
        if crate::pin_e8f1aa0!("GCODE") {
            return Ok(gcode);
        }
        // The trailing unload (final purge) is only meaningful for a tower that performed
        // at least one real tool change. For a degenerate tower that never changed tools
        // (e.g. a single raft layer resolving to the object's extruder) m_final_purge is
        // an empty shell, and emitting it would append a phantom "CP TOOLCHANGE" unload
        // block after the print, so it is skipped in that case.
        if gcodegen.is_bbl_printer() || self.m_data.tool_changes.is_empty() {
            return Ok(gcode);
        }
        let final_purge = self.m_data.final_purge.as_ref().ok_or("the prime tower has no final purge")?;
        if (gcodegen.m_writer.get_position().z - final_purge.print_z as f64).abs() > EPSILON {
            gcode += &gcodegen.change_layer(final_purge.print_z as f64);
        }
        gcode += &self.append_tcr2(gcodegen, final_purge, -1, -1.)?;
        Ok(gcode)
    }
}

impl<'a> GCode<'a> {
    /// `m_wipe_tower`, which gets the G-code generator as an argument in the C++.
    fn with_wipe_tower<T>(&mut self, work: impl FnOnce(&mut WipeTowerIntegration<'a>, &mut Self) -> ExportResult<T>) -> ExportResult<T> {
        let mut wipe_tower = self.m_wipe_tower.take().ok_or("the print has no prime tower")?;
        let result = work(&mut wipe_tower, self);
        self.m_wipe_tower = Some(wipe_tower);
        result
    }

    pub(super) fn is_empty_wipe_tower_gcode(&mut self, extruder_id: i32, finish_layer: bool) -> ExportResult<bool> {
        self.with_wipe_tower(|wipe_tower, gcodegen| wipe_tower.is_empty_wipe_tower_gcode(gcodegen, extruder_id, finish_layer))
    }

    pub(super) fn wipe_tower_tool_change(&mut self, extruder_id: i32, finish_layer: bool) -> ExportResult<String> {
        self.with_wipe_tower(|wipe_tower, gcodegen| wipe_tower.tool_change(gcodegen, extruder_id, finish_layer))
    }

    pub(super) fn wipe_tower_local_z_tool_change(&mut self, extruder_id: u32, tower_z: f64) -> ExportResult<String> {
        self.with_wipe_tower(|wipe_tower, gcodegen| wipe_tower.local_z_tool_change(gcodegen, extruder_id, tower_z))
    }

    pub(super) fn wipe_tower_finalize(&mut self) -> ExportResult<String> {
        self.with_wipe_tower(|wipe_tower, gcodegen| wipe_tower.finalize(gcodegen))
    }

    /// GCode.cpp:3385-3419, the priming of `_do_export`
    pub(super) fn prime_extruders(&mut self, file: &mut GCodeOutputStream, layers_to_print: &[(f64, Vec<LayerToPrint<'a>>)]) -> ExportResult<()> {
        let primed = self.with_wipe_tower(|wipe_tower, gcodegen| wipe_tower.prime(gcodegen))?;
        file.write(&primed);

        // Verify, whether the print overaps the priming extrusions.
        let print = self.print;
        let mut bbox_print = print_extents::get_print_extrusions_extents(print);
        let two_layers = if layers_to_print.len() == 1 { layers_to_print[0].0 } else { layers_to_print[1].0 };
        let twolayers_printz = two_layers + EPSILON;
        for object_idx in 0..print.objects().len() {
            bbox_print.merge_bb(&print_extents::get_print_object_extrusions_extents(print, object_idx, twolayers_printz));
        }
        bbox_print.merge_bb(&print_extents::get_wipe_tower_extrusions_extents(print, twolayers_printz));
        let mut bbox_prime = print_extents::get_wipe_tower_priming_extrusions_extents(print);
        bbox_prime.offset(0.5);
        let overlap = bbox_prime.overlap(&bbox_print);

        if !matches!(gcode_flavor(print.config()), GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware) {
            // This is not Marlin, M1 command is probably not supported.
            if overlap {
                print.live.step_warnings.add(StepWarning {
                    message: "Your print is very close to the priming regions. Make sure there is no collision.".to_string(),
                    message_type: SlicingNotificationType::SlicingDefaultNotification,
                    warning_level: WarningLevel::Critical,
                    step: print.active_step(),
                    object: None,
                });
            }
            return Ok(());
        }

        file.write(&self.retract_default());
        file.write("M300 S800 P500\n"); // Beep for 500ms, tone 800Hz.
        if overlap {
            // Wait for the user to remove the priming extrusions.
            file.write("M1 Remove priming towers and click button.\n");
        } else {
            // Just wait for a bit to let the user check, that the priming succeeded.
            file.write("M1 S10\n");
        }
        Ok(())
    }

    /// GCode.cpp:500-503; `Point(double, double)` rounds halves away from zero (Point.hpp:186).
    fn wipe_tower_point_to_object_point(&self, wipe_tower_pt: Vec2f) -> Point {
        let origin = self.origin();
        Point::new(
            scale_(wipe_tower_pt.x as f64 - origin.x).round() as i64,
            scale_(wipe_tower_pt.y as f64 - origin.y).round() as i64,
        )
    }

    /// A retracted move to the Z of the tower's layer, or back from it.
    fn travel_to_tower_z(&mut self, z: f64, comment: &str) -> String {
        let writer: &mut GCodeWriter = &mut self.m_writer;
        let mut gcode = writer.retract(false, 0.);
        gcode += &writer.travel_to_z(z, comment, false);
        gcode += &writer.unretract(0.);
        gcode
    }

    /// The tool change's code put into the tower's, whose own text is escaped (GCode.cpp:731-734, 973-976).
    fn process_tcr_gcode(&mut self, tcr_rotated_gcode: &str, new_extruder_id: u32, config: &DynamicConfig) -> String {
        let tcr_escaped_gcode = self.placeholder_parser_process("tcr_rotated_gcode", tcr_rotated_gcode, new_extruder_id, Some(config));
        let mut tcr_gcode = String::new();
        libslic3r::config::unescape_string_cstyle(&tcr_escaped_gcode, &mut tcr_gcode);
        tcr_gcode
    }

    /// The pressure advance of a new filament (GCode.cpp:739-742, 980-983).
    fn set_pressure_advance_of(&mut self, extruder_id: u32) -> String {
        let pressure_advance = self.m_config.flow_float("pressure_advance", ConfigFlowDomain::Filament, extruder_id);
        // Orca: Adaptive PA
        // Reset Adaptive PA processor last PA value
        if let Some(pa_processor) = &mut self.m_pa_processor {
            pa_processor.reset_previous_pa(pressure_advance);
        }
        self.m_writer.set_pressure_advance(pressure_advance)
    }

    /// The values `change_filament_gcode` is processed with on a Bambu Lab printer (GCode.cpp:590-671).
    fn change_filament_config(&self, tcr: &ToolChangeResult, previous: Option<u32>, next: u32, z: f64, start_pos: Vec2f) -> DynamicConfig {
        let filament = ConfigFlowDomain::Filament;
        let full_config = &self.m_config;
        let length = |key: &str, id: u32| full_config.flow_float(key, filament, id) as f32;
        let temperature = |id: u32| {
            let key = if self.on_first_layer() { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" };
            full_config.flow_int(key, filament, id)
        };
        let nozzle_pos = self.m_writer.get_position();

        let purge_volume = if (tcr.purge_volume as f64) < EPSILON { 0. } else { tcr.purge_volume.max(G_MIN_PURGE_VOLUME) };
        let filament_area = (std::f64::consts::PI / 4. * full_config.float_at("filament_diameter", next as usize).powi(2)) as f32;
        let purge_length = purge_volume / filament_area;
        let e_feedrate = |id: u32| {
            let rate = (60. * full_config.flow_float("filament_max_volumetric_speed", filament, id) / filament_area as f64) as i32;
            if rate == 0 {
                100
            } else {
                rate
            }
        };

        let mut config = DynamicConfig::default();
        config.set_key_value("relative_e_axis", Box::new(ConfigOptionBool::with_value(full_config.boolean("use_relative_e_distances"))));
        {
            let mut int = |key: &str, value: i32| config.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
            int("previous_extruder", previous.map_or(-1, |id| id as i32));
            int("next_extruder", next as i32);
            int("layer_num", self.m_layer_index);
            int("toolchange_count", self.m_toolchange_count as i32);
            // BBS: fan speed is useless placeholer now, but we don't remove it to avoid
            // slicing error in old change_filament_gcode in old 3MF
            int("fan_speed", 0);
            int("old_filament_temp", previous.map_or(210, temperature));
            int("new_filament_temp", temperature(next));
            int("old_filament_e_feedrate", previous.map_or(200, e_feedrate));
            int("new_filament_e_feedrate", e_feedrate(next));
        }
        let mut float = |key: &str, value: f64| config.set_key_value(key, Box::new(ConfigOptionFloat::with_value(value)));
        float("layer_z", tcr.print_z as f64);
        float("toolchange_z", z);
        float("max_layer_z", self.m_max_layer_z as f64);
        float("old_retract_length", previous.map_or(0., |id| length("retraction_length", id)) as f64);
        float("new_retract_length", length("retraction_length", next) as f64);
        float("old_retract_length_toolchange", previous.map_or(0., |id| length("retract_length_toolchange", id)) as f64);
        float("new_retract_length_toolchange", length("retract_length_toolchange", next) as f64);
        float("x_after_toolchange", start_pos.x as f64);
        float("y_after_toolchange", start_pos.y as f64);
        float("z_after_toolchange", nozzle_pos.z);
        float("first_flush_volume", (purge_length / 2.) as f64);
        float("second_flush_volume", (purge_length / 2.) as f64);
        for (i, point) in self.m_travel_points.iter().enumerate() {
            float(&format!("travel_point_{}_x", i + 1), point.x as f32 as f64);
            float(&format!("travel_point_{}_y", i + 1), point.y as f32 as f64);
        }
        float("flush_length", purge_length as f64);

        let flush_count = G_MAX_FLUSH_COUNT.min((purge_volume / G_PURGE_VOLUME_ONE_TIME).round() as i32);
        let flush_unit = purge_length / flush_count as f32;
        for flush_idx in 0..G_MAX_FLUSH_COUNT {
            float(&format!("flush_length_{}", flush_idx + 1), if flush_idx < flush_count { flush_unit as f64 } else { 0. });
        }
        config
    }
}
