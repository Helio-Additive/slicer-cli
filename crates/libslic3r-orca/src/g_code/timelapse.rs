//! GCode.cpp:6360-6612 and 10008-10034: the place a time-lapse photo is taken at.

use super::{ExportResult, GCode, LayerToPrint};
use crate::gcode::timelapse_pos_picker::PosPickCtx;
use crate::print::region_config;
use libslic3r::config::{ConfigOptionBool, ConfigOptionFloat, ConfigOptionInt, DynamicConfig};
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionPath, ExtrusionRole};
use libslic3r::arc_fitter::EMovePathType;
use libslic3r::gcode::timelapse_pos_picker::DEFAULT_TIMELAPSE_POS;
use libslic3r::geometry::{Point, Vec2d};
use libslic3r::libslic3r::{scaling_factor, PointRound};
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::collections::BTreeSet;

/// PrintConfig.hpp `PrintSequence::ByObject`
const BY_OBJECT: i32 = 1;

/// `std::map<std::pair<const SupportLayer *, ExtrusionRole>, unsigned int>`: the filament of each kind of support, by the place
/// of the support layer in the layers printed together.
pub(super) type SupportFilaments = Vec<(usize, ExtrusionRole, u32)>;

/// GCode.hpp:790-813 `struct FarthestPointTimelapseContext`. Corexy-only refinement layered on top of the existing timelapse.
#[derive(Default)]
pub(crate) struct FarthestPointTimelapseContext {
    /// Whether farthest-point timelapse is active for this layer
    pub enabled: bool,
    /// The farthest extrusion point from camera (0,0) in global scaled coordinates (includes plate origin + inst.shift)
    pub farthest_point: Point,
    /// farthest_point converted to mm (gcode coordinate space, includes plate origin)
    pub farthest_gcode_pos: Vec2d,
    /// Extruder index (0-based) that prints the farthest point
    pub farthest_extruder_id: usize,
    /// Whether the farthest point is printed by the photo head (most_used_extruder)
    pub farthest_is_photo_head: bool,
    pub most_used_extruder: usize,
    pub inserted_this_layer: bool,
    pub layer_object_label_ids: BTreeSet<usize>,
}

/// The farthest point of some paths: `max_dist_sq`, the point and the extruder that prints it.
struct Farthest {
    max_dist_sq: i64,
    point: Point,
    extruder_id: usize,
}

impl Farthest {
    fn new() -> Self {
        Farthest { max_dist_sq: -1, point: Point::new(0, 0), extruder_id: 0 }
    }

    /// 6413-6423 `update_max`
    fn update_max(&mut self, p: Point, shift: Point, extruder_id: usize) {
        let global = p + shift;
        let dsq = global.x * global.x + global.y * global.y;
        if dsq > self.max_dist_sq {
            *self = Farthest { max_dist_sq: dsq, point: global, extruder_id };
        }
    }

    /// 6425-6452 `collect_from_path`: candidate endpoints from one ExtrusionPath, handling arc fitting.
    fn collect_from_path(&mut self, path: &ExtrusionPath, shift: Point, extruder_id: usize) {
        let poly = &path.polyline;
        let Some(first) = poly.fitting_result.first() else {
            for &pt in &poly.points {
                self.update_max(pt, shift, extruder_id);
            }
            return;
        };
        if let Some(&pt) = poly.points.get(first.start_point_index) {
            self.update_max(pt, shift, extruder_id);
        }
        for seg in &poly.fitting_result {
            match seg.path_type {
                EMovePathType::LinearMove => {
                    for &pt in poly.points.iter().take(seg.end_point_index + 1).skip(seg.start_point_index) {
                        self.update_max(pt, shift, extruder_id);
                    }
                }
                EMovePathType::ArcMoveCw | EMovePathType::ArcMoveCcw => self.update_max(seg.arc_data.end_point, shift, extruder_id),
                EMovePathType::NoopMove => {}
            }
        }
    }
}

/// 6384-6398 `for_each_path`
fn for_each_path(entity: &ExtrusionEntityType, visit: &mut dyn FnMut(&ExtrusionPath)) {
    match entity {
        ExtrusionEntityType::Collection(collection) => collection.entities.iter().for_each(|child| for_each_path(child, visit)),
        ExtrusionEntityType::Loop(extrusion_loop) => extrusion_loop.paths.iter().for_each(visit),
        ExtrusionEntityType::MultiPath(multi_path) => multi_path.paths.iter().for_each(visit),
        ExtrusionEntityType::Path(path) => visit(path),
    }
}

impl GCode<'_> {
    /// 6360-6519. Farthest-point timelapse. Scan every extrusion path on this layer and record the point farthest from the camera
    /// (bed origin 0,0), plus which extruder prints it and whether that extruder is the photo head (most_used_extruder).
    pub(super) fn compute_farthest_point(&mut self, layers: &[LayerToPrint<'_>], most_used_extruder: usize, support_filaments: &SupportFilaments) {
        let print = self.print;
        // Track farthest point for external perimeters and fallback (infill/support) separately
        let mut ext = Farthest::new();
        let mut fallback = Farthest::new();
        let extruder_of = |filament: i32| print.get_extruder_id((filament - 1) as u32);

        // Single pass: scan all paths, collecting ext-perimeter and fallback candidates.
        for (place, ltp) in layers.iter().enumerate() {
            for instance in print.instances_of(ltp.object_idx) {
                let shift = instance.shift;
                for region in ltp.object_layer.iter().flat_map(|layer| layer.regions()) {
                    let rcfg = region_config(region.region());
                    for entity in &print.perimeters(region).entities {
                        for_each_path(entity, &mut |path| {
                            if path.role == ExtrusionRole::ExternalPerimeter {
                                ext.collect_from_path(path, shift, extruder_of(rcfg.int("outer_wall_filament_id")));
                            }
                        });
                    }
                    for entity in &region.fills.entities {
                        for_each_path(entity, &mut |path| {
                            let filament = match path.role {
                                ExtrusionRole::InternalInfill => "sparse_infill_filament_id",
                                ExtrusionRole::SolidInfill | ExtrusionRole::TopSolidInfill => "internal_solid_filament_id",
                                _ => return,
                            };
                            fallback.collect_from_path(path, shift, extruder_of(rcfg.int(filament)));
                        });
                    }
                }
                for entity in ltp.support_layer.and_then(|layer| layer.support_fills.as_ref()).iter().flat_map(|fills| &fills.entities) {
                    for_each_path(entity, &mut |path| {
                        // Only the candidate roles, erSupportMaterial, erSupportMaterialInterface and erSupportTransition, have a filament.
                        if let Some((_, _, filament)) = support_filaments.iter().find(|(layer, role, _)| *layer == place && *role == path.role) {
                            fallback.collect_from_path(path, shift, print.get_extruder_id(*filament));
                        }
                    });
                }
            }
        }

        // Prefer external perimeter result; fall back to infill/support
        let farthest = if ext.max_dist_sq > 0 { ext } else { fallback };
        // Single nozzle with AMS: all virtual extruders share one physical nozzle,
        // so the nozzle is always the photo head regardless of which filament is used.
        let single_nozzle = self.m_config.floats("nozzle_diameter").len() <= 1;
        let context = &mut self.m_farthest_point_timelapse;
        context.farthest_point = farthest.point;
        context.farthest_extruder_id = farthest.extruder_id;
        let found = farthest.max_dist_sq > 0;
        context.farthest_gcode_pos = if found { super::unscale_point(farthest.point) } else { Vec2d::new(0.0, 0.0) };
        context.farthest_is_photo_head = found && (single_nozzle || farthest.extruder_id == most_used_extruder);
    }

    /// 6572-6612
    fn timelapse_gcode_config(&mut self, print_z: f64, most_used_extruder: usize, skip_pos_pick: bool) -> DynamicConfig {
        let position = self.m_writer.get_position();
        let scaled = |value: f64| (value / scaling_factor()) as i64;
        let curr_extruder_id = self.m_writer.filament().expect("a filament is active").extruder_id();
        let ctx = PosPickCtx {
            curr_pos: Point::new(scaled(position.x), scaled(position.y)),
            print_z: self.m_layer.map_or(0.0, |layer| layer.print_z),
            layer_object: self.m_layer_object_idx,
            picture_extruder_id: most_used_extruder,
            curr_extruder_id,
            printed_objects: (self.m_config.int("print_sequence") == BY_OBJECT).then(|| self.m_printed_objects.clone()),
            // farthest_point is stored in the global print frame (includes plate origin); the picker works in
            // the plate-relative frame, so subtract the plate origin here.
            farthest_point: self.m_farthest_point_timelapse.enabled.then(|| {
                let po = self.print.get_plate_origin();
                let scaled = |value: f64| (value / scaling_factor()).point_round() as i64;
                self.m_farthest_point_timelapse.farthest_point - Point::new(scaled(po.x), scaled(po.y))
            }),
        };
        let picker = self.m_timelapse_pos_picker.as_mut().expect("_do_export makes the picker");
        let timelapse_pos = if skip_pos_pick || !self.m_timelapse_uses_pos { DEFAULT_TIMELAPSE_POS } else { picker.pick_pos(&ctx) };
        let clear_to_x0 = self.m_timelapse_uses_clear_to_x0 && picker.get_is_clear_to_x0(&ctx);

        let mut config = DynamicConfig::default();
        let mut int = |key: &str, value: i32| config.set_key_value(key, Box::new(ConfigOptionInt::with_value(value)));
        int("layer_num", self.m_layer_index);
        int("most_used_physical_extruder_id", self.physical_extruder(most_used_extruder));
        int("curr_physical_extruder_id", self.physical_extruder(curr_extruder_id));
        int("timelapse_pos_x", timelapse_pos.x as i32);
        int("timelapse_pos_y", timelapse_pos.y as i32);
        config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(print_z)));
        config.set_key_value("max_layer_z", Box::new(ConfigOptionFloat::with_value(self.m_max_layer_z as f64)));
        let mut boolean = |key: &str, value: bool| config.set_key_value(key, Box::new(ConfigOptionBool::with_value(value)));
        boolean("has_timelapse_safe_pos", timelapse_pos != DEFAULT_TIMELAPSE_POS);
        boolean("timelapse_inline_photo", skip_pos_pick);
        boolean("farthest_point_timelapse_enabled", self.m_farthest_point_timelapse.enabled);
        boolean("clear_to_x0", clear_to_x0);
        config
    }

    /// The parsed `time_lapse_gcode`
    pub(super) fn time_lapse_gcode(&mut self, print_z: f64, most_used_extruder: usize, skip_pos_pick: bool) -> String {
        let config = self.timelapse_gcode_config(print_z, most_used_extruder, skip_pos_pick);
        let filament_id = self.filament_id();
        self.placeholder_parser_process("time_lapse_gcode", self.print.config().string("time_lapse_gcode"), filament_id, Some(&config)) + "\n"
    }

    /// 10008-10034, the lambda `check_and_insert_timelapse`. When the photo head reaches (within 0.5 mm of) the farthest-from-camera
    /// point while extruding, take the snapshot in place (skip_pos_pick → M971 inline photo, no travel).
    pub(super) fn check_and_insert_timelapse(&mut self, gcode: &mut String, endpoint_scaled: Point) -> ExportResult<()> {
        let context = &self.m_farthest_point_timelapse;
        if !context.enabled || !context.farthest_is_photo_head || context.inserted_this_layer {
            return Ok(());
        }
        let most_used_extruder = context.most_used_extruder;
        // Inline M971 only when current extruder is the photo head; other nozzles may pass through nearby
        // coordinates but their physical position differs.
        if !self.m_writer.filament().is_some_and(|filament| self.get_extruder_id(filament.id()) == most_used_extruder) {
            return Ok(());
        }
        // Compare in the global print frame to match farthest_gcode_pos, which is unscale(farthest_point)
        // without the per-extruder nozzle offset.
        let endpoint = super::unscale_point(endpoint_scaled);
        let (x, y) = (endpoint.x + self.m_origin.x - context.farthest_gcode_pos.x, endpoint.y + self.m_origin.y - context.farthest_gcode_pos.y);
        if (x * x + y * y).sqrt() >= 0.5 {
            return Ok(());
        }
        let Some(layer) = self.m_layer else { return Ok(()) };
        let ids = context.layer_object_label_ids.clone();
        let timelapse_gcode = self.generate_timelapse_gcode(layer.print_z, most_used_extruder, &ids, true)?;
        if !timelapse_gcode.is_empty() {
            *gcode += &timelapse_gcode;
            self.m_farthest_point_timelapse.inserted_this_layer = true;
        }
        Ok(())
    }
}
