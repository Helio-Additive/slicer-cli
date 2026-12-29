//! The parts of GCode.cpp for a belt printer: the brim on the tilted belt (6060-6100, 6179-6321) and what is the first layer
//! above the belt (GCode.hpp:995-1051, GCode.cpp:9264-9345 and 11614-11685).

use super::{ETags, ExportResult, GCode, LayerResult, LayerToPrint};
use crate::belt_brim::{belt_brim, belt_brim_filament, has_belt_brim, BeltBrimBand};
use crate::extruder::cpp_max;
use crate::g_code_writer::GCodeWriter;
use crate::gcode::tool_ordering::LayerTools;
use crate::print::{object_config, Print, PrintInstance};
use libslic3r::config::{ConfigBase, ConfigOptionFloat, ConfigOptionInt, DynamicConfig};
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionPath, ExtrusionRole};
use libslic3r::g_code_writer::format_g;
use libslic3r::geometry::{BoundingBox, Coord, Point, Polyline, Vec2d, Vec3d};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{unscale, EPSILON};
use libslic3r::print_object::PrintObject;
use libslic3r::slicing::BeltFloorParams;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::cell::Cell;
use std::rc::Rc;

/// What the first-layer test of the writer reads from the exporter (GCode.cpp:3501-3515), which the C++ gives it by reference.
pub(super) struct BeltPointTest {
    /// `m_origin`
    origin: Cell<Vec2d>,
    /// The belt under the object whose extrusions are written.
    floor: Cell<Option<BeltFloorParams>>,
    /// `on_first_layer()`, for a print whose belt is not known.
    on_first_layer: Cell<bool>,
    /// `m_belt_travel_target`: whether the path a travel leads to is a brim, and its width.
    travel_target: Cell<Option<(bool, f64)>>,
    initial_layer_print_height: f64,
    extruder_offset: Vec<Vec2d>,
}

impl BeltPointTest {
    /// Writer points carry the G-code origin and extruder offset that point_to_gcode() added; the belt surface is described in
    /// the object's own frame.
    fn on_first_layer(&self, point_logical: Vec3d, writer: &GCodeWriter) -> bool {
        let extruder_offset = writer.filament().map_or(Vec2d::new(0., 0.), |filament| {
            self.extruder_offset.get(filament.extruder_id()).or(self.extruder_offset.first()).copied().unwrap_or(Vec2d::new(0., 0.))
        });
        // Undo what point_to_gcode() added (m_origin, minus the extruder offset) and
        // what the writer then took off (its XY offset, the plate origin).
        let (plate_x, plate_y) = writer.get_xy_offset();
        // Judged like the path the travel leads to (see belt_path_height()).
        let target = self.travel_target.get();
        if target.is_some_and(|(is_brim, _)| is_brim) {
            return true;
        }
        let origin = self.origin.get();
        let point = Vec3d::new(
            point_logical.x - (origin.x - plate_x as f64) + extruder_offset.x,
            point_logical.y - (origin.y - plate_y as f64) + extruder_offset.y,
            point_logical.z,
        );
        match self.floor.get().and_then(|floor| belt_height_above_floor(&floor, point, target.map_or(0., |(_, width)| width))) {
            Some(h) => h <= self.initial_layer_print_height + EPSILON,
            None => self.on_first_layer.get(),
        }
    }
}

/// GCode.cpp:11659-11685, for the belt of an object: the height of a point over the belt, `None` without a tilted belt. With a
/// `width` the point is the nozzle over an extrusion that wide, and the height is taken above the highest belt under the bead.
fn belt_height_above_floor(floor: &BeltFloorParams, point_slicing_mm: Vec3d, width: f64) -> Option<f64> {
    if floor.shear_factor.abs() < EPSILON {
        return None;
    }
    let u = if floor.from_axis == 0 { point_slicing_mm.x } else { point_slicing_mm.y };
    let floor_z = floor.shear_factor.mul_add(u, floor.z_shift);
    // Measured along the slicing Z, not perpendicular to the belt: layers are
    // horizontal slabs in the sliced frame, so the slab holding the material that
    // rests on the belt at this point is the one within one layer height of it.
    Some((-(0.5 * width)).mul_add(floor.shear_factor.abs(), point_slicing_mm.z - floor_z))
}

/// GCode.cpp:2319-2330: whether an object layer writes anything, its own extrusions or a belt brim band riding on it.
pub(super) fn belt_object_layer_prints_something(object: &PrintObject, layer: &Layer) -> bool {
    layer.has_extrusions() || belt_brim(object).is_some_and(|brim| brim.by_layer.get(layer.id()).is_some_and(|band| !band.entities.is_empty()))
}

/// `Print::has_belt_brim()`
pub(super) fn print_has_belt_brim(print: &Print<'_>) -> bool {
    print.objects().iter().any(|object| has_belt_brim(print.config(), object_config(object)))
}

/// One piece of a path that was cut at the edges of the bands above the belt, with the lengths of the uncut lines its lines
/// come from, so that small-area flow compensation sees the line as it was.
pub(super) type BeltPiece = (ExtrusionPath, Vec<f64>);

impl<'a> GCode<'a> {
    /// `config.belt_printer`
    pub(crate) fn is_belt(&self) -> bool {
        self.m_belt_point_test.is_some()
    }

    /// GCode.cpp:3501-3516: the writer judges a travel against the belt surface exactly like the path it leads to.
    pub(super) fn set_belt_point_test(&mut self) {
        let config = self.print.config();
        let test = Rc::new(BeltPointTest {
            origin: Cell::new(self.m_origin),
            floor: Cell::new(None),
            on_first_layer: Cell::new(false),
            travel_target: Cell::new(None),
            initial_layer_print_height: config.float("initial_layer_print_height"),
            extruder_offset: config.points("extruder_offset").to_vec(),
        });
        self.m_belt_point_test = Some(test.clone());
        self.m_writer.set_first_layer_point_test(Box::new(move |point, writer| test.on_first_layer(point, writer)));
    }

    /// To be called after a change of the origin, the layer or the owner of the belt.
    pub(super) fn sync_belt_point_test(&self) {
        if let Some(test) = &self.m_belt_point_test {
            test.origin.set(self.m_origin);
            test.floor.set(self.belt_floor());
            test.on_first_layer.set(self.on_first_layer());
        }
    }

    /// `m_belt_travel_target = &path`, or null.
    pub(super) fn set_belt_travel_target(&self, path: Option<&ExtrusionPath>) {
        if let Some(test) = &self.m_belt_point_test {
            test.travel_target.set(path.map(|path| (path.role == ExtrusionRole::Brim, path.width as f32 as f64)));
        }
    }

    /// `m_layer`, with the place of its object in `Print::objects()`.
    pub(super) fn set_layer(&mut self, layer: Option<&'a Layer>, object_idx: usize) {
        self.m_layer = layer;
        self.m_layer_object_idx = object_idx;
        self.sync_belt_point_test();
    }

    /// `BeltFloorObjectGuard`: brim and coincident apron bands are written before m_layer is switched to their object.
    fn set_belt_floor_object(&mut self, object_idx: Option<usize>) {
        self.m_belt_floor_object = object_idx;
        self.sync_belt_point_test();
    }

    /// GCode.cpp:11661-11676: the belt under the object that is written.
    fn belt_floor(&self) -> Option<BeltFloorParams> {
        if !self.is_belt() {
            return None;
        }
        let object_idx = self.m_belt_floor_object.or(self.m_layer.map(|_| self.m_layer_object_idx))?;
        Some(self.print.objects()[object_idx].belt_floor)
    }

    /// GCode.hpp:1025-1028: one first layer height, so "the first N layers" means the same height above the belt as on a flat bed.
    fn first_layer_band_mm(&self) -> f64 {
        let band = self.m_config.float("initial_layer_print_height");
        if band > 0. { band } else { 0.2 }
    }

    /// GCode.hpp:1020-1022: the effective layer index of a height above the belt.
    pub(super) fn belt_band_index(&self, height_mm: f64) -> i32 {
        if height_mm <= 0. { 0 } else { (height_mm / self.first_layer_band_mm()).floor() as i32 }
    }

    /// GCode.cpp:11644-11657: the height above the belt of a point of a path, `z` its own height in a contoured path.
    pub(super) fn belt_path_height(&self, path: &ExtrusionPath, p: Point, z: Coord) -> Option<f64> {
        let floor = self.belt_floor()?;
        // A belt brim apron band has no Layer of its own, so it publishes its Z through m_belt_brim_z.
        let layer_z = self.m_layer.map_or(self.m_belt_brim_z.unwrap_or(0.), |layer| layer.print_z);
        let point_z = if path.polyline.has_heights() { layer_z + unscale(z) } else { layer_z };
        let height = belt_height_above_floor(&floor, Vec3d::new(unscale(p.x), unscale(p.y), point_z), path.width as f32 as f64)?;
        // The brim's lines are as wide as the bands are far apart, not as the bead they lay.
        Some(if path.role == ExtrusionRole::Brim { 0. } else { height })
    }

    /// GCode.cpp:11619-11642. Whether an object layer lies entirely past the first-layer band above the belt; `None` when the
    /// belt surface is not known for it.
    pub(super) fn belt_layer_past_first_layer_band(&self, object_layer: Option<&Layer>) -> Option<bool> {
        let object_layer = object_layer?;
        let floor = self.belt_floor()?;
        // The belt surface is linear in the sliced XY, so a bbox's lowest point above
        // it is at one of its corners.
        let mut min_height: Option<f64> = None;
        for expoly in &object_layer.lslices {
            let bb = BoundingBox::from_points(&expoly.contour.points);
            for x in [unscale(bb.min.x), unscale(bb.max.x)] {
                for y in [unscale(bb.min.y), unscale(bb.max.y)] {
                    let h = belt_height_above_floor(&floor, Vec3d::new(x, y, object_layer.print_z), 0.)?;
                    min_height = Some(min_height.map_or(h, |min| if h < min { h } else { min }));
                }
            }
        }
        min_height.map(|min| min >= self.first_layer_band_mm() - EPSILON)
    }

    /// GCode.cpp:9365-9381: whether a path is on the first layer, and its step of the slow_down_layers ramp. On a belt a path is
    /// judged by how high above the belt all of it is.
    pub(super) fn first_layer_and_step_of(&self, path: &ExtrusionPath) -> (bool, i32) {
        if self.is_belt() {
            let mut range: Option<(f64, f64)> = None;
            for (i, &p) in path.polyline.points.iter().enumerate() {
                if let Some(h) = self.belt_path_height(path, p, path.polyline.height(i)) {
                    range = Some(range.map_or((h, h), |(lo, hi)| (if h < lo { h } else { lo }, if hi < h { h } else { hi })));
                }
            }
            if let Some((lo, hi)) = range {
                let on_first_layer = hi <= self.m_config.float("initial_layer_print_height") + EPSILON;
                return (on_first_layer, if on_first_layer { 0 } else { self.belt_band_index(0.5 * (lo + hi)).max(1) });
            }
        }
        let on_first_layer = self.on_first_layer();
        (on_first_layer, if on_first_layer { 0 } else { self.layer_id() })
    }

    /// GCode.cpp:9279-9345. A wall loop runs from the belt up the part, so a path is cut where it crosses the edge of the
    /// first-layer band above the belt or of a band of the slow_down_layers ramp, and each piece is judged on its own. Gives no
    /// pieces when the path stays in one band.
    pub(super) fn belt_cut_at_band_edges(&self, path: &ExtrusionPath, sloped: bool) -> Vec<BeltPiece> {
        let mut pieces: Vec<BeltPiece> = Vec::new();
        // A sloped seam carries its slope along it, and a contoured path scales each line's extrusion by the Z offset at the
        // line's end, which a cut would move; both are judged whole.
        if !self.is_belt() || path.polyline.has_heights() || sloped {
            return pieces;
        }
        // Band 0 is the first layer as on_first_layer() has it, band k > 0 the heights the ramp gives step k, the last one
        // everything above it.
        let first = self.m_config.float("initial_layer_print_height");
        let band = self.first_layer_band_mm();
        let last = self.m_config.int("slow_down_layers").max(1);
        let band_of = |h: f64| if h <= first + EPSILON { 0 } else { self.belt_band_index(h).clamp(1, last) };
        let band_top = |k: i32| if k == 0 { first } else { (k + 1) as f64 * band };
        let points = &path.polyline.points;
        if points.len() < 2 {
            return pieces;
        }
        let Some(mut h_prev) = self.belt_path_height(path, points[0], 0) else { return pieces };
        let mut band_prev = band_of(h_prev);
        let mut current = vec![points[0]];
        let mut current_lengths: Vec<f64> = Vec::new();
        let extend = |current: &mut Vec<Point>, lengths: &mut Vec<f64>, p: Point, uncut_length: f64| {
            if current.last() != Some(&p) {
                current.push(p);
                lengths.push(uncut_length);
            }
        };
        let piece = |points: Vec<Point>, lengths: Vec<f64>| {
            let mut piece = path.clone();
            piece.polyline = Polyline::from_points(points);
            (piece, lengths)
        };
        for pair in points.windows(2) {
            let (from, to) = (pair[0], pair[1]);
            let h = self.belt_path_height(path, to, 0).unwrap_or(h_prev);
            let band_i = band_of(h);
            let (dx, dy) = ((to.x - from.x) as f64, (to.y - from.y) as f64);
            let length = (dx * dx + dy * dy).sqrt() * libslic3r::libslic3r::scaling_factor();
            // Cut at each edge the segment crosses. The belt is a plane, so the height is linear along the segment.
            let rising = band_i > band_prev;
            let mut k = band_prev;
            while k != band_i {
                let edge = band_top(if rising { k } else { k - 1 });
                let t = ((edge - h_prev) / (h - h_prev)).clamp(0., 1.);
                let cut_point = Point::new((from.x as f64 + t * dx).round() as i64, (from.y as f64 + t * dy).round() as i64);
                extend(&mut current, &mut current_lengths, cut_point, length);
                let lengths = std::mem::take(&mut current_lengths);
                let cut = std::mem::replace(&mut current, vec![cut_point]);
                if cut.len() > 1 {
                    pieces.push(piece(cut, lengths));
                }
                k += if rising { 1 } else { -1 };
            }
            extend(&mut current, &mut current_lengths, to, length);
            h_prev = h;
            band_prev = band_i;
        }
        if !pieces.is_empty() && current.len() > 1 {
            pieces.push(piece(current, current_lengths));
        }
        pieces
    }

    /// GCode.cpp:9620-9635, the lambda `tag_belt_band`. A tilted layer runs from the belt to the top of the part, so the "first
    /// layers" the fan stays off for are a band along the belt. Marks where the extrusion enters and leaves it, for the cooling
    /// buffer.
    pub(super) fn tag_belt_band(&mut self, gcode: &mut String, path: &ExtrusionPath, a: (Point, Coord), b: (Point, Coord)) {
        if !self.m_enable_cooling_markers || !self.is_belt() {
            return;
        }
        let belt_band_layers = self.m_config.int_at("close_fan_the_first_x_layers", self.filament_id() as usize);
        let middle = Point::new((a.0.x + b.0.x) / 2, (a.0.y + b.0.y) / 2);
        let layer = match self.belt_path_height(path, middle, (a.1 + b.1) / 2) {
            Some(h) => self.belt_band_index(h),
            None if self.on_first_layer() => 0,
            None => self.layer_id(),
        };
        let in_band = layer < belt_band_layers;
        if in_band != self.m_belt_in_band {
            *gcode += if in_band { ";_BELT_BAND_START\n" } else { ";_BELT_BAND_END\n" };
            self.m_belt_in_band = in_band;
        }
    }

    /// The paths of a brim on the belt for one instance of its object. They are in the object's local slicing frame, exactly
    /// like its perimeters, so they need the origin of the instance.
    fn extrude_belt_brim(&mut self, instance: &PrintInstance<'a>, brim: &'a ExtrusionEntityCollection) -> ExportResult<String> {
        let mut gcode = String::new();
        self.set_origin_to(instance.shift);
        self.on_set_origin();
        self.m_avoid_crossing_perimeters.use_external_mp(true);
        for ee in &brim.entities {
            let speed = self.nozzle_float("support_speed");
            gcode += &self.extrude_entity(ee, "brim", speed, &[], None, None)?;
        }
        self.m_avoid_crossing_perimeters.use_external_mp(false);
        self.m_avoid_crossing_perimeters.disable_once();
        Ok(gcode)
    }

    /// The settings of an object, whose belt judges what comes next.
    fn start_belt_brim_of(&mut self, object_idx: usize) -> ExportResult<()> {
        let print = self.print;
        self.m_config.apply(print.default_region_config(), true).map_err(|e| e.to_string())?;
        self.m_config.apply(object_config(&print.objects()[object_idx]), true).map_err(|e| e.to_string())?;
        self.set_belt_floor_object(Some(object_idx));
        Ok(())
    }

    /// GCode.cpp:6061-6096, the part of `generate_object_brim` for a belt: the band that coincides with an object layer.
    pub(super) fn generate_belt_object_brim(&mut self, instance: &PrintInstance<'a>, object_layer: Option<&Layer>) -> ExportResult<String> {
        let object: &'a PrintObject = instance.print_object;
        let band = object_layer.and_then(|layer| belt_brim(object)?.by_layer.get(layer.id())).filter(|band| !band.entities.is_empty());
        let Some(band) = band else { return Ok(String::new()) };
        self.start_belt_brim_of(instance.object_idx)?;
        let gcode = self.extrude_belt_brim(instance, band);
        self.set_belt_floor_object(None);
        gcode
    }

    /// The instances of an object that are printed now.
    fn printed_instances_of(&self, object_idx: usize, single_object_instance_idx: Option<usize>) -> &'a [PrintInstance<'a>] {
        let instances = self.print.instances_of(object_idx);
        match single_object_instance_idx {
            Some(idx) => instances.get(idx..idx + 1).unwrap_or(&[]),
            None => instances,
        }
    }

    /// GCode.cpp:6282-6321: every apron band carried by this set of layers whose filament is `extruder_id`.
    pub(super) fn emit_belt_brim_bands(&mut self, layers: &[LayerToPrint<'a>], single_object_instance_idx: Option<usize>, extruder_id: u32) -> ExportResult<String> {
        let print = self.print;
        let mut gcode = String::new();
        for ltp in layers {
            let Some(band) = ltp.belt_brim_band.filter(|band| !band.fills.entities.is_empty()) else { continue };
            let object = &print.objects()[ltp.object_idx];
            // belt_brim_filament() is 1-based.
            if !has_belt_brim(print.config(), object_config(object)) || belt_brim_filament(object) - 1 != extruder_id {
                continue;
            }
            // Speeds, flow and retraction all read m_config. Apron bands have no Layer at all, so the owner of the belt has to
            // be named the same way the object brim names it.
            self.start_belt_brim_of(ltp.object_idx)?;
            for instance in self.printed_instances_of(ltp.object_idx, single_object_instance_idx) {
                gcode += &self.extrude_belt_brim(instance, &band.fills)?;
            }
            self.set_belt_floor_object(None);
        }
        Ok(gcode)
    }

    /// GCode.cpp:8167-8193. A band can lie on an object layer that prints nothing itself, so no visit of an instance wrote it.
    /// `emitted` has the place in `layers` and the instance of each band that is written already.
    pub(super) fn emit_orphan_belt_brims(
        &mut self,
        gcode: &mut String,
        layers: &[LayerToPrint<'a>],
        single_object_instance_idx: Option<usize>,
        print_z: f64,
        emitted: &mut std::collections::BTreeSet<(usize, usize)>,
    ) -> ExportResult<()> {
        let print = self.print;
        let saved_origin = self.m_origin;
        for (ltp_idx, ltp) in layers.iter().enumerate() {
            if ltp.object_layer.is_none() {
                continue;
            }
            let object = &print.objects()[ltp.object_idx];
            if !has_belt_brim(print.config(), object_config(object)) {
                continue;
            }
            let brim_filament = belt_brim_filament(object) - 1;
            for instance in self.printed_instances_of(ltp.object_idx, single_object_instance_idx) {
                if !emitted.insert((ltp_idx, instance.id)) {
                    continue;
                }
                *gcode += &self.set_extruder_if_other(brim_filament, print_z)?;
                *gcode += &self.generate_belt_object_brim(instance, ltp.object_layer)?;
            }
        }
        self.set_origin(saved_origin);
        Ok(())
    }

    /// `set_extruder` when the filament is not the one that prints.
    fn set_extruder_if_other(&mut self, extruder_id: u32, print_z: f64) -> ExportResult<String> {
        if self.m_writer.filament().is_some_and(|filament| filament.id() == extruder_id) {
            return Ok(String::new());
        }
        self.set_extruder(extruder_id, print_z, false, -1, false)
    }

    /// GCode.cpp:6179-6279: a layer that is nothing but brim. On a tilted belt the brim ahead of the part lands below the
    /// object's first layer, because layer 0 of the object is its leading contact with the belt.
    ///
    /// A short path rather than a variant of process_layer(): a band has no Layer, and correct first-layer treatment comes from
    /// the height above the belt, which is evaluated per point.
    pub(super) fn process_belt_brim_layer(
        &mut self,
        layers: &[LayerToPrint<'a>],
        layer_tools: &LayerTools,
        single_object_instance_idx: Option<usize>,
        most_used_extruder: usize,
    ) -> ExportResult<LayerResult> {
        // layer_id 0 is deliberate: CoolingBuffer reads it for the initial_layer_fan_speed override and the
        // close_fan_the_first_x_layers gate, and every apron band lies on the belt itself.
        let mut result = LayerResult { layer_id: 0, cooling_buffer_flush: true, ..Default::default() };
        let Some(&extruder_id) = layer_tools.extruders.first() else {
            // Nothing to extrude.
            return Ok(result);
        };
        let (print_z, height) = layers.iter().find_map(|ltp| ltp.belt_brim_band).map_or((0., 0.), |band: &BeltBrimBand| (band.print_z, band.height));

        // Apron bands precede object layer 0 and have no layer id of their own; they take the
        // filament and nozzle assignment in effect at the first object layer.
        self.m_cur_layer_idx = 0;
        self.m_belt_brim_z = Some(print_z);
        self.set_layer(None, 0);
        let gcode = self.belt_brim_layer_gcode(layers, layer_tools, single_object_instance_idx, most_used_extruder, extruder_id, print_z, height);
        self.m_belt_brim_z = None;
        result.gcode = gcode?;
        Ok(result)
    }

    /// GCode.cpp:6232-6276
    #[allow(clippy::too_many_arguments)]
    fn belt_brim_layer_gcode(
        &mut self,
        layers: &[LayerToPrint<'a>],
        layer_tools: &LayerTools,
        single_object_instance_idx: Option<usize>,
        most_used_extruder: usize,
        extruder_id: u32,
        print_z: f64,
        height: f64,
    ) -> ExportResult<String> {
        let print_config = self.print.config();
        let mut gcode = self.set_extruder_if_other(extruder_id, print_z)?;

        // An apron band is a real printed layer: it is counted in m_layer_count, it advances
        // m_layer_index through change_layer(), and the G-code viewer needs its Z/height tags.
        gcode += &self.tag_line(ETags::LayerChange, "");
        gcode += &format!(";Z:{}\n", format_g(print_z, 6));
        let band_height = height as f32;
        gcode += &self.tag_line(ETags::Height, &format_g(band_height as f64, 6));
        self.m_last_layer_z = print_z as f32;
        self.m_max_layer_z = cpp_max(self.m_max_layer_z, self.m_last_layer_z);
        self.m_last_height = band_height;

        if !self.m_config.string("before_layer_change_gcode").is_empty() {
            let mut config = DynamicConfig::default();
            config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index + 1)));
            config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(print_z)));
            config.set_key_value("max_layer_z", Box::new(ConfigOptionFloat::with_value(self.m_max_layer_z as f64)));
            let filament_id = self.filament_id();
            gcode += &self.placeholder_parser_process("before_layer_change_gcode", print_config.string("before_layer_change_gcode"), filament_id, Some(&config));
            gcode.push('\n');
        }

        gcode += &self.change_layer(print_z);

        if !self.m_config.string("layer_change_gcode").is_empty() {
            let has_wipe_tower = layer_tools.has_wipe_tower && self.m_wipe_tower.is_some();
            gcode += &self.process_layer_change_gcode(print_z, most_used_extruder, has_wipe_tower);
        }

        // Objects sharing this apron Z may use different brim filaments; print each in its own tool.
        for &brim_extruder in &layer_tools.extruders {
            gcode += &self.set_extruder_if_other(brim_extruder, print_z)?;
            gcode += &self.emit_belt_brim_bands(layers, single_object_instance_idx, brim_extruder)?;
        }
        Ok(gcode)
    }
}
