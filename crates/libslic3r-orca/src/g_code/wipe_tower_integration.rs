//! `class WipeTowerIntegration` (GCode.hpp:103-226, GCode.cpp:878-2198): the prime tower's G-code among the print's.
//!
//! PARTIAL: `capture_toolchange_position` (8435-8444) has nothing to capture without the travel around the exclusion volumes of
//! a bed, which the export refuses.

mod append_tcr;

use super::travel::check_add_eol;
use super::{ExportResult, GCode, GCodeOutputStream, LayerToPrint, Thrown};
use crate::g_code_writer::{gcode_flavor, is_approx, LiftType};
use crate::gcode::g_code_processor::{reserved_tag, ETags};
use crate::gcode::print_extents;
use crate::gcode::wipe_tower::{
    compute_compacted_wipe_tower_z, flush_planner_queue_command, wipe_tower_layer_is_combined_away, wipe_tower_layer_is_sparse,
    wipe_tower_sparse_layers_combined, wipe_tower_sparse_layers_skipped, ToolChangeResult, Vec2f,
};
use crate::gcode::wipe_tower2::{never_skip_tag, use_gap_wall, wait_for_temp_enabled, wait_for_temp_tag};
use crate::imex_helpers::imex_physical_heater_for;
use crate::print::{Print, WipeTowerData, TL_SMOOTH};
use crate::print_config::enums::{GCodeFlavor, WipeTowerWallType};
use crate::print_config::get_extruder_index;
use libslic3r::bounding_box::BoundingBox;
use libslic3r::config::{ConfigEnum, ConfigOptionFloat, ConfigOptionInt, ConfigOptionString, DynamicConfig};
use libslic3r::extrusion_entity::ExtrusionRole;
use libslic3r::g_code_writer::format_g;
use libslic3r::geometry::polygon::contains_polygons;
use libslic3r::geometry::{cross2f, get_extents_polygons, Point, Polygon, Vec2d, Vec3d};
use libslic3r::print_base::{SlicingNotificationType, WarningLevel};
use libslic3r::libslic3r::EPSILON;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::{scale_, scaled_coord_of_float};

/// GCode.cpp:878-881. Clearance the tower-approach router keeps around the tower: the avoid box is inflated by this much
/// before routing, and the inflated corners must stay on the bed for a route to be generated at all.
const WIPE_TOWER_ROUTING_CLEARANCE: f32 = 2.;

const GENERATION_FAILED: &str = "Wipe tower generation failed, possibly due to empty first layer.";

/// `Eigen::Rotation2Df(angle)`
#[derive(Clone, Copy)]
pub(crate) struct Rotation2Df {
    sin: f32,
    cos: f32,
}

impl Rotation2Df {
    /// Out of line, so that the sine and the cosine are folded into one call as they are in the C++.
    #[inline(never)]
    pub(crate) fn new(angle: f32) -> Self {
        Rotation2Df { sin: angle.sin(), cos: angle.cos() }
    }

    /// `rotation * p`: Eigen 5 multiplies a matrix by a vector of two floats column by column, the second one fused to the first.
    pub(crate) fn rotate(self, p: Vec2f) -> Vec2f {
        Vec2f::new(p.y.mul_add(-self.sin, self.cos * p.x), p.y.mul_add(self.cos, self.sin * p.x))
    }
}

/// The parsing of a move in `post_process_wipe_tower_moves` (GCode.cpp:2025-2046) and in `transform_gcode` (619-637).
struct MoveLine {
    /// The line without its tag.
    line: String,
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
    MoveLine { line, rest, never_skip }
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

/// The function `ray_intersetion_line` of `generate_path_to_wipe_tower` (GCode.cpp:907-925)
fn ray_intersection_line(a: Vec2d, v1: Vec2d, b: Vec2d, c: Vec2d) -> Option<Point> {
    let v2 = c - b;
    let denom = cross2f(v1, v2);
    if denom.abs() < EPSILON {
        return None;
    }
    let v12 = a - b;
    let nume_a = cross2f(v2, v12);
    let nume_b = cross2f(v1, v12);
    let t1 = nume_a / denom;
    let t2 = nume_b / denom;
    // Get the intersection point.
    (t1 >= 0. && (0. ..=1.).contains(&t2)).then(|| scaled(Vec2d::new(a.x + t1 * v1.x, a.y + t1 * v1.y)))
}

/// GCode.cpp:883-1000 `WipeTowerIntegration::generate_path_to_wipe_tower`.
/// start_pos refers to the last position before the wipe_tower.
/// end_pos refers to the wipe tower's start_pos.
/// using the print coordinate system
fn generate_path_to_wipe_tower(start_pos: Point, end_pos: Point, avoid_polygon: &BoundingBox, bed_polygons: &[Polygon]) -> Vec<Point> {
    let mut avoid_polygon_inner = *avoid_polygon;
    avoid_polygon_inner.offset(scaled_coord_of_float(WIPE_TOWER_ROUTING_CLEARANCE) as f64); // offset distance
    let width = avoid_polygon_inner.max.x - avoid_polygon_inner.min.x;
    // the first print direction of end_pos: judge whether the wipe tower's infill goes to the left or right.
    let v = Vec2d::new(if (end_pos.x - avoid_polygon_inner.min.x).abs() < width / 2 { -1. } else { 1. }, 0.);
    // Judge whether the avoid_polygon_inner is outside the bed. The real printable
    // outline is tested (not its bounding box), so on circular/custom beds corners
    // hanging off the bed are rejected.
    // If so, do nothing and just go directly to the end_pos.
    let avoid_points = avoid_polygon_inner.polygon().points;
    if !avoid_points.iter().all(|pt| contains_polygons(bed_polygons, pt, false)) {
        return vec![end_pos];
    }
    let n = avoid_points.len();
    let edge = |i: usize| (unscale(avoid_points[i]), unscale(avoid_points[(i + 1) % n]));

    // calculate the intersection point of end_pos along vector v with the avoid_polygon.
    // represent this intersection by 'p'.
    let inter_p = (0..n).find_map(|i| {
        let (a, b) = edge(i);
        ray_intersection_line(unscale(end_pos), v, a, b).map(|p| (i, p))
    });
    let Some((p_idx, p)) = inter_p else { return vec![end_pos] };

    // calculate the other intersection of start_to_p with the avoid_polygon.
    // represent this intersection by 'p_'.
    let inter_p2 = (0..n).filter(|&i| i != p_idx).find_map(|i| {
        let (a, b) = edge(i);
        intersection(unscale(start_pos), unscale(p), a, b).map(|p| (i, scaled(p)))
    });

    // if p_ does not exist, go directly to p.
    // else p travels along the shorter path on the wipe_tower_offset_polygon to p_
    let mut res = match inter_p2 {
        None => vec![p],
        Some((p2_idx, p2)) => {
            let calc_path_len = |is_add: bool| {
                let end = if is_add { p_idx } else { (p_idx + 1) % n };
                let mut i = if is_add { (p2_idx + 1) % n } else { p2_idx };
                let mut path = vec![p2, avoid_points[i]];
                while i != end {
                    i = if is_add { i + 1 } else { i + n - 1 } % n;
                    path.push(avoid_points[i]);
                }
                path.push(p);
                let len = path.windows(2).fold(0., |len, pair| {
                    let d = unscale(pair[0]) - unscale(pair[1]);
                    len + (d.x * d.x + d.y * d.y)
                });
                (path, len)
            };
            let (path1, len1) = calc_path_len(true);
            let (path2, len2) = calc_path_len(false);
            if len1 < len2 {
                path1
            } else {
                path2
            }
        }
    };
    res.push(end_pos);
    res
}

/// GCodeProcessor.cpp:4407-4494 `GCodeProcessor::get_last_position_from_gcode`: the X and Y after the moves of `gcode_str`,
/// where one of them has an axis. A number is read as far as eight characters.
fn get_last_position_from_gcode(gcode_str: &str, pos: &mut Vec2f) -> bool {
    let axis_value = |line: &str, axis: &str| {
        let value = &line.as_bytes()[line.find(axis)? + axis.len()..];
        let window = &value[..value.len().min(8)];
        let len = (1..=window.len()).rev().find(|&len| !window.starts_with(b"+") && std::str::from_utf8(&window[..len]).is_ok_and(|text| text.parse::<f32>().is_ok()))?;
        // is_end_of_word
        if value.get(len).is_some_and(|c| !b" \t\r\n;".contains(c)) {
            return None;
        }
        std::str::from_utf8(&window[..len]).ok()?.parse::<f32>().ok()
    };
    let mut is_changed = false;
    // A last line without its end is not read.
    let lines = gcode_str.rfind('\n').map_or("", |end| &gcode_str[..end]);
    for line in lines.split('\n') {
        let line = line.trim_start_matches(' ').trim_end_matches(';').trim_end_matches(' ');
        if line.len() <= 5 || !["G0 ", "G1 ", "G2 ", "G3 "].iter().any(|command| line.starts_with(command)) {
            continue;
        }
        if let Some(x) = axis_value(line, " X") {
            pos.x = x;
            is_changed = true;
        }
        if let Some(y) = axis_value(line, " Y") {
            pos.y = y;
            is_changed = true;
        }
        is_changed |= axis_value(line, " Z").is_some();
    }
    is_changed
}

/// The number that follows the first `letter` of a line.
fn number_after(line: &str, letter: char) -> Option<i32> {
    let digits = &line[line.find(letter)? + 1..];
    let len = digits.find(|c: char| !c.is_ascii_digit()).unwrap_or(digits.len());
    digits[..len].parse().ok()
}

/// The two passes of `append_tcr2` over the lines of a G-code (GCode.cpp:1822-1930): the waits for `temperature` that
/// `is_wait` takes are left out, each with `sync` when that ends what is before it.
fn without_waits(gcode: &str, temperature: i32, sync: &str, is_wait: impl Fn(&str) -> bool) -> String {
    let mut out = String::with_capacity(gcode.len());
    for line in gcode.split_inclusive('\n') {
        let trimmed = line.trim_end_matches('\n').trim_start_matches([' ', '\t']);
        if trimmed.starts_with("M109") && is_wait(trimmed) && number_after(trimmed, 'S') == Some(temperature) {
            if out.ends_with(sync) {
                out.truncate(out.len() - sync.len());
            }
        } else {
            out += line;
        }
    }
    out
}

/// GCode.hpp:103-226
pub struct WipeTowerIntegration<'a> {
    /// Right edge of the wipe tower, for the planning of wipe moves.
    m_right: f32,
    m_wipe_tower_pos: Vec2f,
    m_wipe_tower_rotation: f32,
    /// The offset of the extruder of each filament.
    m_extruder_offsets: Vec<Vec2f>,
    /// Reference to cached values at the Printer class.
    m_data: &'a WipeTowerData,
    /// Current layer index.
    m_layer_idx: i32,
    m_tool_change_idx: usize,
    m_last_wipe_tower_print_z: f64,
    m_layer_joined: bool,
    // BBS
    m_plate_origin: Vec3d,
    m_single_extruder_multi_material: bool,
    m_enable_timelapse_print: bool,
    m_enable_wrapping_detection: bool,
    m_is_first_print: bool,
    m_z_offset: f64,
    /// wipe_tower_no_sparse_layers, as answered by the shared compaction rule rather than by the raw
    /// option: smooth timelapse and wrapping detection keep a tower on every layer regardless.
    m_sparse_layers_skipped: bool,
    /// Combined tower layers are thicker than the object layer they sit on, the only case where the tower's height needs a tag.
    m_sparse_layers_combined: bool,
    /// Print z of the compacted tower per planned layer. Empty when the tower is not compacted.
    m_compacted_tower_z: Vec<f32>,
}

impl<'a> WipeTowerIntegration<'a> {
    pub fn new(print: &'a Print<'_>) -> Self {
        let config = print.config();
        let plate_idx = print.get_plate_index();
        let data = print.wipe_tower_data();
        let z_offset = config.float("z_offset");
        let sparse_layers_skipped = wipe_tower_sparse_layers_skipped(config);
        let extruder_offset = |filament_map: &i32| {
            let offset = config.point_at("extruder_offset", (filament_map - 1) as usize);
            Vec2f::new(offset.x as f32, offset.y as f32)
        };
        WipeTowerIntegration {
            m_right: config.float("prime_tower_width") as f32,
            m_wipe_tower_pos: Vec2f::new(config.float_at("wipe_tower_x", plate_idx) as f32, config.float_at("wipe_tower_y", plate_idx) as f32),
            m_wipe_tower_rotation: config.float("wipe_tower_rotation_angle") as f32,
            m_extruder_offsets: config.ints("filament_map").iter().map(extruder_offset).collect(),
            m_data: data,
            m_layer_idx: -1,
            m_tool_change_idx: 0,
            m_last_wipe_tower_print_z: z_offset,
            m_layer_joined: false,
            m_plate_origin: print.get_plate_origin(),
            m_single_extruder_multi_material: config.boolean("single_extruder_multi_material"),
            m_enable_timelapse_print: config.int("timelapse_type") == TL_SMOOTH,
            m_enable_wrapping_detection: config.boolean("enable_wrapping_detection")
                && config.points("wrapping_exclude_area").len() > 2
                && print.get_slice_used_filaments(false).len() <= 1,
            m_is_first_print: true,
            m_z_offset: z_offset,
            m_sparse_layers_skipped: sparse_layers_skipped,
            m_sparse_layers_combined: wipe_tower_sparse_layers_combined(config),
            m_compacted_tower_z: if sparse_layers_skipped { compute_compacted_wipe_tower_z(&data.tool_changes, z_offset as f32) } else { Vec::new() },
        }
    }

    pub fn next_layer(&mut self) {
        self.m_layer_idx += 1;
        self.m_tool_change_idx = 0;
        self.m_layer_joined = false;
    }

    /// GCode.hpp:146. The next object layer joined the current tower layer, so its purges print down at that layer's z.
    pub fn join_layer(&mut self) {
        self.m_layer_joined = true;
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

    /// The offset of the extruder that `filament_id` is printed with.
    fn extruder_offset_at(&self, filament_id: i32) -> Vec2f {
        self.m_extruder_offsets[if self.m_single_extruder_multi_material { 0 } else { filament_id as usize }]
    }

    /// GCode.cpp:2001-2084. This function postprocesses gcode_original, rotates and moves all G1 extrusions and returns
    /// resulting gcode. Starting position has to be supplied explicitely (otherwise it would fail in case first G1 command
    /// only contained one coordinate)
    fn post_process_wipe_tower_moves(&self, tcr: &ToolChangeResult, translation: Vec2f, angle: f32) -> String {
        let initial_offset = self.extruder_offset_at(tcr.initial_tool as i32);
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
            if line == "[change_filament_gcode]" {
                extruder_offset = self.extruder_offset_at(tcr.new_tool as i32);

                // If the extruder offset changed, add an extra move so everything is continuous
                if extruder_offset != initial_offset {
                    gcode_out += &format!("G1 X{:.3} Y{:.3}\n", transformed_pos.x - extruder_offset.x, transformed_pos.y - extruder_offset.y);
                }
                old_pos = Vec2f::new(-1000.1, -1000.1);
                pos = tcr.tool_change_start_pos;
                transformed_pos = trans_pos(pos);
            }
        });
        gcode_out
    }

    /// GCode.cpp:1001-1007. Type2 tower-local point -> bed frame. The rib-wall offset is tower-local, so it rotates with the
    /// tower (unlike the BBL tower in append_tcr, which never rotates).
    fn transform_wt2_pt(&self, pt: Vec2f) -> Vec2f {
        Rotation2Df::new(self.rotation()).rotate(pt + self.m_data.rib_offset) + self.m_wipe_tower_pos
    }

    /// GCode.cpp:1009-1020. Bed outline the tower-approach router plans against, in object coordinates. The real
    /// outline is returned, not its bounding box, so the router's containment tests fail off
    /// the bed on circular/custom shapes; the multi-nozzle narrowing lives in the accessor.
    fn shared_printable_area(&self, gcodegen: &GCode<'_>) -> Vec<Polygon> {
        // The frame change is a pure translation, so transform the origin once.
        let offset = gcodegen.wipe_tower_point_to_object_point(self.plate_origin_2d());
        let mut bed_polygons = gcodegen.print.get_extruder_shared_printable_polygon();
        for poly in &mut bed_polygons {
            poly.translate(offset);
        }
        bed_polygons
    }

    /// The corners of a box of the tower in object coordinates, `transform` being that of the points of a tool change.
    fn tower_polygon(&self, gcodegen: &GCode<'_>, min: Vec2d, max: Vec2d, transform: impl Fn(Vec2f) -> Vec2f) -> Polygon {
        let mut poly = BoundingBox::new_from_points(scaled(min), scaled(max)).polygon();
        for p in &mut poly.points {
            let corner = unscale(*p);
            let corner = transform(Vec2f::new(corner.x as f32, corner.y as f32));
            *p = gcodegen.wipe_tower_point_to_object_point(corner + self.plate_origin_2d());
        }
        poly
    }

    /// GCode.cpp:1022-1069. With skip points enabled the Type2 tower wall has an opening at each toolchange's
    /// entry (tcr.start_pos): route the approach around the tower's bounding box so the
    /// nozzle enters through that opening instead of dragging across the printed wall
    /// (append_tcr parity). Emits only the waypoints leading up to the opening — the
    /// caller still travels to start_wipe_pos itself. Returns an empty string when the
    /// gap wall is off (option off or cone wall) or the approach already starts inside
    /// the tower: such hops never cross the wall and must stay direct.
    fn travel_to_tower_gap(&self, gcodegen: &mut GCode<'_>, route_start: Point, start_wipe_pos: Point) -> String {
        let mut gcode = String::new();
        if !use_gap_wall(&gcodegen.m_config) {
            return gcode;
        }
        // Transform tower-local corners exactly like the tcr points; a rotated tower gets a
        // conservative axis-aligned envelope from the result.
        let tower_polygon = |gcodegen: &GCode<'_>, min: Vec2d, max: Vec2d| self.tower_polygon(gcodegen, min, max, |pt| self.transform_wt2_pt(pt));
        // The avoid envelope covers the first-layer brim (and rib flare), which a travel may
        // cross freely: early-out only when the approach already starts over the tower body
        // itself, so a start between the wall and the brim edge still gets routed in through
        // the wall opening. Test the rotated polygon, not its bounding box — at angles off the
        // axes the box's corner triangles cover most of the brim ring.
        let depth = self.m_data.depth;
        let is_rib_wall = gcodegen.m_config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwRib.to_int();
        let body_width = if is_rib_wall { depth } else { self.m_right };
        if tower_polygon(gcodegen, Vec2d::new(0., 0.), Vec2d::new(body_width as f64, depth as f64)).contains(&route_start) {
            return gcode;
        }

        let bed = self.shared_printable_area(gcodegen);
        let mut avoid_bbx = BoundingBox::new_from_points_slice(&tower_polygon(gcodegen, self.m_data.bbx.min, self.m_data.bbx.max).points);
        // The inflated corners must stay on the bed for the router to generate a route at all:
        // clamp the box against the bed shrunk by the clearance the router adds, so a tower
        // parked near the bed edge is still routed along the clamped side instead of always
        // travelling straight across the tower.
        let mut clamp_bbx = get_extents_polygons(&bed);
        clamp_bbx.offset(-(scaled_coord_of_float(WIPE_TOWER_ROUTING_CLEARANCE) as f64 + scale_(EPSILON)));
        avoid_bbx.min = Point::new(avoid_bbx.min.x.max(clamp_bbx.min.x), avoid_bbx.min.y.max(clamp_bbx.min.y));
        avoid_bbx.max = Point::new(avoid_bbx.max.x.min(clamp_bbx.max.x), avoid_bbx.max.y.min(clamp_bbx.max.y));
        if avoid_bbx.min.x >= avoid_bbx.max.x || avoid_bbx.min.y >= avoid_bbx.max.y {
            return gcode;
        }

        let travel_polyline = generate_path_to_wipe_tower(route_start, start_wipe_pos, &avoid_bbx, &bed);
        // The polyline's last point is start_wipe_pos itself — emitted by the caller.
        for &point in &travel_polyline[..travel_polyline.len() - 1] {
            gcode += &gcodegen.travel_to(point, ExtrusionRole::Mixed, "Travel to a Wipe Tower", None);
        }
        gcode
    }

    /// GCode.cpp:1071-1091. A folded tower layer is thicker than the object layer it sits on, so the height process_layer
    /// emitted is not the tower's. Declare it here, where the printer is known, unless the tower already wrote the right tag.
    /// _extrude puts the object's height back on the next object path, since process_layer forces the role to erWipeTower on
    /// any layer with a tower.
    fn tower_height_tag(&self, gcodegen: &mut GCode<'_>, tcr: &ToolChangeResult, tcr_gcode: &str) -> String {
        let tag = format!(";{}", reserved_tag(ETags::Height, gcodegen.is_bbl_printer()));
        if !self.m_sparse_layers_combined || (gcodegen.m_last_height - tcr.layer_height).abs() as f64 <= EPSILON || tcr_gcode.contains(&tag) {
            return String::new();
        }
        // Keep m_last_height what the G-code last declared, so a second visit does not repeat it.
        gcodegen.m_last_height = tcr.layer_height;
        format!("{tag}{}\n", format_g(tcr.layer_height as f64, 6))
    }

    fn plate_origin_2d(&self) -> Vec2f {
        Vec2f::new(self.m_plate_origin.x as f32, self.m_plate_origin.y as f32)
    }

    /// GCode.cpp:1683-1998. `z` is -1 to print at the current height.
    fn append_tcr2(&self, gcodegen: &mut GCode<'_>, tcr: &ToolChangeResult, new_extruder_id: i32, z: f64) -> ExportResult<String> {
        if new_extruder_id != -1 && new_extruder_id != tcr.new_tool as i32 {
            return Err(Thrown::invalid_argument("Error: WipeTowerIntegration::append_tcr was asked to do a toolchange it didn't expect.".to_string()));
        }
        let new_id = new_extruder_id as u32;
        let position_before_toolchange = gcodegen.capture_toolchange_position();

        let mut gcode = String::new();

        // Toolchangeresult.gcode assumes the wipe tower corner is at the origin (except for priming lines)
        // We want to rotate and shift all extrusions (gcode postprocessing) and starting and ending position
        let alpha = self.rotation();

        // Priming lines are absolute bed moves; everything else is tower-local
        // (transform_wt2_pt).
        let mut start_pos = tcr.start_pos;
        let mut end_pos = tcr.end_pos;
        let mut wipe_tower_offset = Vec2f::new(0., 0.);
        let mut wipe_tower_rotation = 0.;
        if !tcr.priming {
            start_pos = self.transform_wt2_pt(start_pos);
            end_pos = self.transform_wt2_pt(end_pos);
            wipe_tower_offset = self.m_wipe_tower_pos + Rotation2Df::new(alpha).rotate(self.m_data.rib_offset);
            wipe_tower_rotation = alpha;
        }
        let plate_origin_2d = self.plate_origin_2d();

        let mut tcr_rotated_gcode = self.post_process_wipe_tower_moves(tcr, wipe_tower_offset, wipe_tower_rotation);

        gcode += &gcodegen.m_writer.unlift(); // Make sure there is no z-hop (in most cases, there isn't).

        let current_z = gcodegen.m_writer.get_position().z;
        let z = if z == -1. { current_z } else { z }; // in case no specific z was provided, print at current_z pos

        let needs_toolchange = gcodegen.m_writer.need_toolchange(new_id);
        let will_go_down = !is_approx(z, current_z);
        let is_ramming = gcodegen.m_config.boolean("single_extruder_multi_material")
            || gcodegen.m_config.bool_at("filament_multitool_ramming", gcodegen.get_filament_config_index(tcr.initial_tool as i32));
        // Orca: user-facing override (Printer Settings > Wipe tower > "Tool change on wipe tower").
        // Forces the toolhead to travel over the wipe tower before issuing Tx even on multi-toolhead
        // printers without ramming, where Orca would otherwise emit Tx in place (potentially over the part).
        let tool_change_on_wipe_tower = gcodegen.m_config.boolean("tool_change_on_wipe_tower");
        let should_travel_to_tower = !tcr.priming
            && (tcr.force_travel     // wipe tower says so
                || !needs_toolchange // this is just finishing the tower with no toolchange
                || will_go_down      // Make sure to move to prime tower before moving down
                || is_ramming
                || tool_change_on_wipe_tower);

        let start_wipe_pos = gcodegen.wipe_tower_point_to_object_point(start_pos + plate_origin_2d);
        let travel_to_tower_now = should_travel_to_tower || gcodegen.m_need_change_layer_lift_z;
        if travel_to_tower_now {
            // Orca: pass the configured lift type, as append_tcr does above. lazy_lift() keeps
            // the first type it is given, so the NormalLift default would pin this hop to a
            // standing move. Slope and spiral both need a known head position.
            let lift_type = if gcodegen.m_writer.filament().is_some() && gcodegen.m_writer.is_current_position_clear() {
                gcodegen.layer_change_lift_type()
            } else {
                LiftType::NormalLift
            };
            gcode += &gcodegen.retract(false, false, lift_type, false, ExtrusionRole::None);
            gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
            if !tcr.priming && gcodegen.last_pos_defined() {
                let last_pos = gcodegen.last_pos();
                gcode += &self.travel_to_tower_gap(gcodegen, last_pos, start_wipe_pos);
            }
            gcode += &gcodegen.travel_to(start_wipe_pos, ExtrusionRole::Mixed, "Travel to a Wipe Tower", None);
            gcode += &gcodegen.unretract(0.);
        } else {
            // When this is multiextruder printer without any ramming, we can just change
            // the tool without travelling to the tower. The tower entry travel then lives
            // inside the tcr gcode; with skip points on it is rerouted below, once the
            // toolchange gcode (and the head position it ends at) is known.
        }

        if will_go_down {
            gcode += &gcodegen.travel_to_tower_z(z, "Travel down to the last wipe tower layer.");
        }

        let mut toolchange_gcode_str = String::new();
        let mut deretraction_str = String::new();
        let mut restore_layer_z_str = String::new();
        let mut toolchange_temp_override = -1;
        if tcr.priming || (new_extruder_id >= 0 && needs_toolchange) {
            if is_ramming {
                gcodegen.m_wipe.reset_path(); // We don't want wiping on the ramming lines.
            }
            if gcodegen.m_config.boolean("enable_tower_interface_features") && tcr.is_contact {
                toolchange_temp_override = gcodegen.m_config.int_at("filament_tower_interface_print_temp", new_id as usize);
                if toolchange_temp_override == -1 {
                    let fi = gcodegen.get_filament_config_index(new_extruder_id);
                    toolchange_temp_override = gcodegen.m_config.int_at("nozzle_temperature_range_high", fi);
                }
            }
            let enable_prime_tower = gcodegen.m_config.boolean("enable_prime_tower");
            // Lift to the layer Z so the toolchange can't hit taller printed parts. Only a custom macro
            // or a switch to another physical extruder (whose firmware Tn may dock) can travel.
            let new_extruder_index = get_extruder_index(gcodegen.print.config(), new_id);
            let tool_may_travel = !gcodegen.m_config.string("change_filament_gcode").is_empty()
                || gcodegen.m_writer.filament().is_some_and(|filament| filament.extruder_id() != new_extruder_index);
            if will_go_down && tool_may_travel && enable_prime_tower {
                restore_layer_z_str += &gcodegen.m_writer.travel_to_z(current_z, "Restore layer Z before toolchange", false);
                check_add_eol(&mut restore_layer_z_str);
            }
            let defer_temp_wait = wait_for_temp_enabled(&gcodegen.m_config);
            toolchange_gcode_str = gcodegen.set_extruder(new_id, tcr.print_z as f64, false, toolchange_temp_override, defer_temp_wait)?;
            if !travel_to_tower_now && !tcr.priming && use_gap_wall(&gcodegen.m_config) {
                // The tool changed in place (multi-tool printer without ramming), so the
                // tower entry is the tcr's own positioning move — a straight line across
                // the printed wall. Route it around the tower and in through the wall
                // opening instead, riding at the end of the change_filament_gcode
                // substitution so the generator's positioning move degrades to a
                // zero-length one (append_tcr parity: travel after the filament change,
                // retracted, with the new filament).
                let position = gcodegen.m_writer.get_position();
                let mut last_gcode_pos = Vec2f::new(position.x as f32, position.y as f32);
                let route_start = if get_last_position_from_gcode(&toolchange_gcode_str, &mut last_gcode_pos) {
                    // A custom change_filament_gcode may have moved the head (tool docks
                    // etc.); recover the real position from the emitted gcode.
                    Some(gcodegen.gcode_to_point(Vec2d::new(
                        last_gcode_pos.x as f64 + plate_origin_2d.x as f64,
                        last_gcode_pos.y as f64 + plate_origin_2d.y as f64,
                    )))
                } else {
                    gcodegen.last_pos_defined().then(|| gcodegen.last_pos())
                };
                if let Some(route_start) = route_start {
                    gcodegen.set_last_pos(route_start);
                    gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
                    let mut travel = self.travel_to_tower_gap(gcodegen, route_start, start_wipe_pos);
                    travel += &gcodegen.travel_to(start_wipe_pos, ExtrusionRole::Mixed, "Travel to a Wipe Tower", None);
                    check_add_eol(&mut travel);
                    toolchange_gcode_str += &travel;
                    gcodegen.set_last_pos(start_wipe_pos);
                }
            }
            if enable_prime_tower {
                deretraction_str += &gcodegen.m_writer.travel_to_z(z, "Force restore layer Z", true);
                let position = gcodegen.m_writer.get_position();
                gcodegen.m_writer.set_position(Vec3d::new(position.x, position.y, z));
                deretraction_str += &gcodegen.unretract(0.);
            }
        }

        if toolchange_temp_override > 0 {
            // new_extruder_id is the incoming filament id; resolve its per-variant config column.
            let new_fi = gcodegen.get_filament_config_index(new_extruder_id);
            let is_first_layer = gcodegen.on_first_layer() || (tcr.print_z.abs() as f64) < EPSILON;
            let base_temp = gcodegen.m_config.int_at(if is_first_layer { "nozzle_temperature_initial_layer" } else { "nozzle_temperature" }, new_fi);
            // This pass strips the M109 that OozePrevention::post_toolchange just emitted into
            // toolchange_gcode_str, so it must look for the tool index that emission actually
            // wrote -- physical, translated by GCodeWriter::set_temperature -- not the logical
            // id the temperature lookups above use.
            let config = &gcodegen.m_config;
            let heater_id = imex_physical_heater_for(config.boolean("is_imex"), config.ints("physical_extruder_map"), new_extruder_id);
            let t_token = format!(" T{heater_id}");
            toolchange_gcode_str = without_waits(&toolchange_gcode_str, base_temp, "", |line| {
                line.contains(&t_token) || number_after(line, 'T') == Some(heater_id)
            });

            // Also drop the planner sync WipeTower2 put right before the stripped M109.
            let sync = flush_planner_queue_command(gcode_flavor(config));
            let t_token = format!(" T{new_extruder_id}");
            tcr_rotated_gcode = without_waits(&tcr_rotated_gcode, toolchange_temp_override, sync, |line| {
                !line.contains(wait_for_temp_tag()) && (!line.contains('T') || line.contains(&t_token))
            });
        }

        // Insert the toolchange and deretraction gcode into the generated gcode.
        let mut config = DynamicConfig::default();
        config.set_key_value("change_filament_gcode", Box::new(ConfigOptionString::with_value(toolchange_gcode_str)));
        config.set_key_value("deretraction_from_wipe_tower_generator", Box::new(ConfigOptionString::with_value(deretraction_str)));
        config.set_key_value("restore_layer_z_before_toolchange", Box::new(ConfigOptionString::with_value(restore_layer_z_str)));
        config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(gcodegen.m_layer_index)));
        config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(tcr.print_z as f64)));
        config.set_key_value("toolchange_z", Box::new(ConfigOptionFloat::with_value(z)));

        let tcr_gcode = gcodegen.process_tcr_gcode(&tcr_rotated_gcode, new_id, &config);
        gcode += &self.tower_height_tag(gcodegen, tcr, &tcr_gcode);
        gcode += &tcr_gcode;

        // SoftFever: set new PA for new filament
        if new_extruder_id != -1 {
            gcode += &gcodegen.set_filament_pressure_advance(new_id);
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
                let point = gcodegen.wipe_tower_point_to_object_point(self.transform_wt2_pt(wipe_pt) + plate_origin_2d);
                gcodegen.m_wipe.path.points.push(point);
            }
        }

        // Let the planner know we are traveling between objects.
        gcodegen.m_avoid_crossing_perimeters.use_external_mp_once();
        gcodegen.synchronize_toolchange_position(position_before_toolchange, &gcode);
        Ok(gcode)
    }

    /// GCode.cpp:2086-2096. Only a tower of type 2 primes the filaments.
    fn prime(&self, gcodegen: &mut GCode<'_>) -> ExportResult<String> {
        let mut gcode = String::new();
        for tcr in self.m_data.priming.iter().filter(|tcr| !tcr.extrusions.is_empty()) {
            gcode += &self.append_tcr2(gcodegen, tcr, tcr.new_tool as i32, -1.)?;
        }
        Ok(gcode)
    }

    /// GCode.hpp:170. The current tower layer's z in the G-code frame, where a joined layer prints its purges.
    fn joined_tower_z(&self, tool_changes: &[ToolChangeResult]) -> f64 {
        tool_changes[0].print_z as f64 + self.m_z_offset
    }

    /// GCode.cpp:2098-2158
    fn tool_change(&mut self, gcodegen: &mut GCode<'_>, extruder_id: i32, finish_layer: bool) -> ExportResult<String> {
        let mut gcode = String::new();
        let Some(tool_changes) = self.layer_tool_changes() else { return Ok(gcode) };
        if gcodegen.print.wipe_tower_type_is_type1() {
            // Calculate where the wipe tower layer will be printed. -1 means that print z will not change,
            // resulting in a wipe tower with sparse layers.
            let mut wipe_tower_z = -1.;
            // Folded into a later, thicker layer that prints at its own z: nothing to emit.
            let mut ignore_sparse = wipe_tower_layer_is_combined_away(tool_changes);
            if self.m_sparse_layers_skipped {
                ignore_sparse = wipe_tower_layer_is_sparse(tool_changes);
                wipe_tower_z = self.m_compacted_tower_z[self.m_layer_idx as usize] as f64;
            } else if self.m_layer_joined {
                wipe_tower_z = self.joined_tower_z(tool_changes);
            }

            if (self.m_enable_timelapse_print || self.m_enable_wrapping_detection) && self.m_is_first_print {
                let first = tool_changes.first().ok_or(GENERATION_FAILED)?;
                gcode += &self.append_tcr(gcodegen, first, first.new_tool, wipe_tower_z)?;
                self.m_tool_change_idx += 1;
                self.m_is_first_print = false;
            }

            if gcodegen.m_writer.need_toolchange(extruder_id as u32) || finish_layer {
                let tcr = tool_changes.get(self.m_tool_change_idx).ok_or(GENERATION_FAILED)?;
                if !ignore_sparse {
                    gcode += &self.append_tcr(gcodegen, tcr, extruder_id, wipe_tower_z)?;
                    self.m_tool_change_idx += 1;
                }
            }
            return Ok(gcode);
        }
        if !gcodegen.m_writer.need_toolchange(extruder_id as u32) && !finish_layer {
            return Ok(gcode);
        }
        let tcr = tool_changes.get(self.m_tool_change_idx).ok_or(GENERATION_FAILED)?;

        // Calculate where the wipe tower layer will be printed. -1 means that print z will not change,
        // resulting in a wipe tower with sparse layers.
        let mut wipe_tower_z = -1.;
        // Folded into a later, thicker layer that prints at its own z: nothing to emit.
        let mut ignore_sparse = wipe_tower_layer_is_combined_away(tool_changes);
        if self.m_sparse_layers_skipped {
            wipe_tower_z = self.m_last_wipe_tower_print_z;
            ignore_sparse = wipe_tower_layer_is_sparse(tool_changes) && self.m_layer_idx != 0;
            if self.m_tool_change_idx == 0 && !ignore_sparse {
                wipe_tower_z = self.m_last_wipe_tower_print_z + tool_changes[0].layer_height as f64;
            }
        } else if self.m_layer_joined {
            wipe_tower_z = self.joined_tower_z(tool_changes);
        }

        if !ignore_sparse {
            self.m_tool_change_idx += 1;
            gcode += &self.append_tcr2(gcodegen, tcr, extruder_id, wipe_tower_z)?;
            self.m_last_wipe_tower_print_z = wipe_tower_z;
        }
        Ok(gcode)
    }

    /// GCode.cpp:2160-2185
    fn is_empty_wipe_tower_gcode(&self, gcodegen: &GCode<'_>, extruder_id: i32, finish_layer: bool) -> ExportResult<bool> {
        let Some(tool_changes) = self.layer_tool_changes() else { return Ok(true) };

        let ignore_sparse =
            if self.m_sparse_layers_skipped { wipe_tower_layer_is_sparse(tool_changes) } else { wipe_tower_layer_is_combined_away(tool_changes) };

        if (self.m_enable_timelapse_print || self.m_enable_wrapping_detection) && self.m_is_first_print {
            return Ok(false);
        }

        if gcodegen.m_writer.need_toolchange(extruder_id as u32) || finish_layer {
            if self.m_tool_change_idx >= tool_changes.len() {
                return Err(GENERATION_FAILED.into());
            }

            if !ignore_sparse {
                return Ok(false);
            }
        }

        Ok(true)
    }

    /// GCode.cpp:2187-2198. Print is finished. Now it remains to unload the filament safely with ramming over the wipe tower,
    /// which one of type 1 leaves to the end G-code.
    fn finalize(&self, gcodegen: &mut GCode<'_>) -> ExportResult<String> {
        let mut gcode = String::new();
        if let Some(final_purge) = self.m_data.final_purge.as_ref().filter(|purge| !gcodegen.print.wipe_tower_type_is_type1() && !purge.gcode.is_empty()) {
            if (gcodegen.m_writer.get_position().z - final_purge.print_z as f64).abs() > EPSILON {
                gcode += &gcodegen.change_layer(final_purge.print_z as f64);
            }
            gcode += &self.append_tcr2(gcodegen, final_purge, -1, -1.)?;
        }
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

    pub(super) fn wipe_tower_finalize(&mut self) -> ExportResult<String> {
        self.with_wipe_tower(|wipe_tower, gcodegen| wipe_tower.finalize(gcodegen))
    }

    /// GCode.cpp:4783-4816, the priming of `_do_export`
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
                print.active_step_add_warning(
                    WarningLevel::Critical,
                    "Your print is very close to the priming regions. Make sure there is no collision.".to_string(),
                    SlicingNotificationType::SlicingDefaultNotification,
                );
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

    /// GCode.cpp:751-754
    fn wipe_tower_point_to_object_point(&self, wipe_tower_pt: Vec2f) -> Point {
        let origin = self.origin();
        Point::new(
            scale_(wipe_tower_pt.x as f64 - origin.x).round() as i64,
            scale_(wipe_tower_pt.y as f64 - origin.y).round() as i64,
        )
    }

    /// A retracted move to the Z of the tower's layer, or back from it.
    fn travel_to_tower_z(&mut self, z: f64, comment: &str) -> String {
        let writer = &mut self.m_writer;
        let mut gcode = writer.retract(false, 0.);
        gcode += &writer.travel_to_z(z, comment, false);
        gcode += &writer.unretract(0.);
        gcode
    }

    /// The tool change's code put into the tower's, whose own text is escaped (GCode.cpp:1955-1957).
    fn process_tcr_gcode(&mut self, tcr_rotated_gcode: &str, new_extruder_id: u32, config: &DynamicConfig) -> String {
        let tcr_escaped_gcode = self.placeholder_parser_process("tcr_rotated_gcode", tcr_rotated_gcode, new_extruder_id, Some(config));
        let mut tcr_gcode = String::new();
        libslic3r::config::unescape_string_cstyle(&tcr_escaped_gcode, &mut tcr_gcode);
        tcr_gcode
    }
}
