//! The timelapse photo of a layer and the first-layer phase of a filament (GCode.cpp:4582-4917).

use std::collections::{BTreeMap, BTreeSet};

use super::gcode_class::{infer_timelapse_final_plate_pos, GCode, LayerToPrint};
use super::placeholder_parser_integration::{ExportResult, SetOption};
use crate::arc_fitter::EMovePathType;
use crate::config::DynamicConfig;
use crate::config_access::ConfigAccess;
use crate::extrusion_entity::{ExtrusionEntityType, ExtrusionPath, ExtrusionRole};
use crate::filament_mixer::parse_mixed_components;
use crate::flow::FlowRole;
use crate::gcode::g_code_processor::get_last_z_from_gcode;
use crate::gcode::timelapse_pos_picker::{PosPickCtx, DEFAULT_TIMELAPSE_POS};
use crate::geometry::{Point, Vec2d};
use crate::libslic3r::{scaling_factor, EPSILON};
use crate::print_config::enums::PrintSequence;

/// `g_max_label_object` (GCode.cpp:142): the objects a plate can have for a skippable label each.
pub(super) const G_MAX_LABEL_OBJECT: usize = 64;

/// GCode.hpp:584-594 `struct FarthestPointTimelapseContext`
#[derive(Default)]
pub struct FarthestPointTimelapseContext {
    pub enabled: bool,
    /// scaled, in world coordinates
    pub farthest_point: Point,
    pub farthest_gcode_pos: Vec2d,
    pub farthest_extruder_id: i32,
    pub farthest_is_photo_head: bool,
    pub inserted_this_layer: bool,
    pub most_used_extruder: i32,
    pub layer_object_label_ids: BTreeSet<usize>,
}

/// GCode.hpp `struct TimelapseGCodeResult`
#[derive(Default)]
pub struct TimelapseGCodeResult {
    pub gcode: String,
    pub safe_pos: Option<Point>,
    pub final_pos: Option<Point>,
}

/// The filaments of a layer's supports by support layer and role: the layer is the index of its object and its print z.
pub type SupportFilaments = BTreeMap<(usize, u64, ExtrusionRoleKey), u32>;
/// An [`ExtrusionRole`] as a key of a map.
pub type ExtrusionRoleKey = u8;

/// The farthest point so far with its squared distance from the origin and the extruder that prints it.
struct Farthest {
    max_dist_sq: i64,
    point: Point,
    extruder_id: i32,
}

impl Farthest {
    fn new() -> Self {
        Farthest { max_dist_sq: -1, point: Point::new(0, 0), extruder_id: 0 }
    }

    /// `update_max` (GCode.cpp:4628-4637)
    fn update(&mut self, p: Point, shift: Point, extruder_id: i32) {
        let global = p + shift;
        let dsq = global.x * global.x + global.y * global.y;
        if dsq > self.max_dist_sq {
            *self = Farthest { max_dist_sq: dsq, point: global, extruder_id };
        }
    }

    /// `collect_from_path` (GCode.cpp:4640-4665): the end points of a path, with its arcs.
    fn collect_from_path(&mut self, path: &ExtrusionPath, shift: Point, extruder_id: i32) {
        let poly = &path.polyline;
        if poly.points.is_empty() {
            return;
        }
        let Some(first) = poly.fitting_result.first() else {
            for &p in &poly.points {
                self.update(p, shift, extruder_id);
            }
            return;
        };
        if let Some(&p) = poly.points.get(first.start_point_index) {
            self.update(p, shift, extruder_id);
        }
        for seg in &poly.fitting_result {
            match seg.path_type {
                EMovePathType::LinearMove => {
                    let mut i = seg.start_point_index;
                    while i <= seg.end_point_index && i < poly.points.len() {
                        self.update(poly.points[i], shift, extruder_id);
                        i += 1;
                    }
                }
                EMovePathType::ArcMoveCw | EMovePathType::ArcMoveCcw => self.update(seg.arc_data.end_point, shift, extruder_id),
                _ => {}
            }
        }
    }
}

/// `for_each_path` (GCode.cpp:4600-4613)
fn for_each_path(entity: &ExtrusionEntityType, f: &mut dyn FnMut(&ExtrusionPath)) {
    match entity {
        ExtrusionEntityType::Collection(collection) => collection.entities.iter().for_each(|child| for_each_path(child, f)),
        ExtrusionEntityType::Loop(r#loop) => r#loop.paths.iter().for_each(f),
        ExtrusionEntityType::MultiPath(multi_path) => multi_path.paths.iter().for_each(f),
        ExtrusionEntityType::Path(path) => f(path),
    }
}

impl<'a> GCode<'a> {
    /// GCode.cpp:4582-4733 `void GCode::compute_farthest_point(const std::vector<LayerToPrint> &layers, int
    /// most_used_extruder, const std::map<std::pair<const SupportLayer *, ExtrusionRole>, unsigned int>
    /// &support_filaments)`
    pub fn compute_farthest_point(&mut self, layers: &[LayerToPrint<'a>], most_used_extruder: i32, support_filaments: &SupportFilaments) {
        let mut ext = Farthest::new();
        let mut fallback = Farthest::new();
        let extruder_of = |filament_1based: i32| -> i32 { self.get_extruder_id((filament_1based - 1) as u32) as i32 };
        let print = self.print();

        for ltp in layers {
            let Some(original_object) = ltp.original_object else { continue };
            for inst in print.m_objects[original_object].instances() {
                let shift = inst.shift;
                if let Some(object_layer) = ltp.object_layer {
                    for (region_id, region) in object_layer.regions().iter().enumerate() {
                        let print_region = print.m_objects[original_object].printing_region(region_id);
                        let print_region = print_region.borrow();
                        let rcfg = print_region.config();
                        let wall = extruder_of(rcfg.int("wall_filament"));
                        let sparse = extruder_of(rcfg.int("sparse_infill_filament"));
                        let solid = extruder_of(rcfg.int("solid_infill_filament"));
                        for entity in &region.perimeters.entities {
                            for_each_path(entity, &mut |path| {
                                if path.role == ExtrusionRole::ExternalPerimeter {
                                    ext.collect_from_path(path, shift, wall);
                                }
                            });
                        }
                        for entity in &region.fills.entities {
                            for_each_path(entity, &mut |path| match path.role {
                                ExtrusionRole::InternalInfill => fallback.collect_from_path(path, shift, sparse),
                                ExtrusionRole::SolidInfill | ExtrusionRole::TopSolidInfill => fallback.collect_from_path(path, shift, solid),
                                _ => {}
                            });
                        }
                    }
                }
                if let Some(support_layer) = ltp.support_layer {
                    for entity in &support_layer.support_fills.entities {
                        for_each_path(entity, &mut |path| {
                            if !matches!(
                                path.role,
                                ExtrusionRole::SupportMaterial | ExtrusionRole::SupportMaterialInterface | ExtrusionRole::SupportTransition
                            ) {
                                return;
                            }
                            let key = (original_object, support_layer.layer.print_z.to_bits(), path.role as ExtrusionRoleKey);
                            if let Some(&filament) = support_filaments.get(&key) {
                                fallback.collect_from_path(path, shift, self.get_extruder_id(filament) as i32);
                            }
                        });
                    }
                }
            }
        }

        // Prefer external perimeter result; fall back to infill/support
        let farthest = if ext.max_dist_sq > 0 { ext } else { fallback };
        let context = &mut self.m_farthest_point_timelapse;
        context.farthest_point = farthest.point;
        context.farthest_extruder_id = farthest.extruder_id;
        context.farthest_gcode_pos = Vec2d::new(0., 0.);
        context.farthest_is_photo_head = false;
        if farthest.max_dist_sq > 0 {
            context.farthest_gcode_pos = Vec2d::new(farthest.point.x as f64 * scaling_factor(), farthest.point.y as f64 * scaling_factor());
            // Single nozzle and hotend-as-extruder machines always use the photo head
            // regardless of which filament is used.
            let single_nozzle = self.m_config.floats("nozzle_diameter").len() <= 1 || self.m_config.boolean("handle_hotend_as_extruder");
            context.farthest_is_photo_head = single_nozzle || farthest.extruder_id == most_used_extruder;
        }
    }

    /// GCode.cpp:4735-4842 `GCode::TimelapseGCodeResult GCode::generate_timelapse_gcode(const Print &print, coordf_t
    /// print_z, int most_used_extruder, const std::set<size_t> *layer_object_label_ids, const std::vector<const
    /// PrintObject*> *printed_objects, bool skip_pos_pick)`
    pub fn generate_timelapse_gcode(
        &mut self,
        print_z: f64,
        most_used_extruder: i32,
        layer_object_label_ids: Option<&BTreeSet<usize>>,
        printed_objects: Option<&[usize]>,
        skip_pos_pick: bool,
    ) -> ExportResult<TimelapseGCodeResult> {
        let mut result = TimelapseGCodeResult::default();
        let Some((current_filament, curr_extruder_id)) = self.m_writer.filament().map(|filament| (filament.id(), filament.extruder_id() as i32)) else {
            return Ok(result);
        };
        let print = self.print();
        let scale_ = |val: f64| val / scaling_factor();
        let plate_origin = print.get_plate_origin();

        let position = self.m_writer.get_position();
        let mut ctx = PosPickCtx {
            curr_pos: Point::new(scale_(position.x) as i64, scale_(position.y) as i64),
            curr_layer: self.m_layer.expect("generate_timelapse_gcode: no layer"),
            curr_extruder_id,
            picture_extruder_id: most_used_extruder,
            printed_objects: None,
            farthest_point: None,
        };
        if self.m_farthest_point_timelapse.enabled {
            // `Point(double, double)` rounds (Point.hpp:133)
            let origin = Point::new(scale_(plate_origin[0]).round_ties_even() as i64, scale_(plate_origin[1]).round_ties_even() as i64);
            ctx.farthest_point = Some(self.m_farthest_point_timelapse.farthest_point - origin);
        }
        if self.m_config.int("print_sequence") == PrintSequence::ByObject as i32 && print.objects().len() > 1 {
            ctx.printed_objects = printed_objects.map(<[usize]>::to_vec);
        }

        let timelapse_pos = if skip_pos_pick { DEFAULT_TIMELAPSE_POS } else { self.m_timelapse_pos_picker.pick_pos(&ctx) };
        result.safe_pos = Some(timelapse_pos);
        let is_clear_to_x0 = self.m_timelapse_pos_picker.get_is_clear_to_x0(&ctx);

        let mut timelapse_gcode = String::new();
        let template = print.config().string("time_lapse_gcode");
        if !template.is_empty() {
            let physical_extruder_map = self.m_config.ints("physical_extruder_map");
            let physical = |extruder: i32| super::pp_get_at(physical_extruder_map, extruder as usize);
            let mut config = DynamicConfig::new();
            config.set_integer("layer_num", self.m_layer_index);
            config.set_float("layer_z", print_z);
            config.set_float("max_layer_z", self.m_max_layer_z as f64);
            config.set_integer("most_used_physical_extruder_id", physical(most_used_extruder));
            config.set_integer("curr_physical_extruder_id", physical(curr_extruder_id));
            config.set_integer("timelapse_pos_x", timelapse_pos.x as i32);
            config.set_integer("timelapse_pos_y", timelapse_pos.y as i32);
            config.set_bool("has_timelapse_safe_pos", timelapse_pos != DEFAULT_TIMELAPSE_POS);
            config.set_bool("timelapse_inline_photo", skip_pos_pick);
            config.set_bool("farthest_point_timelapse_enabled", self.m_farthest_point_timelapse.enabled);
            config.set_bool("clear_to_x0", is_clear_to_x0);
            timelapse_gcode = self.placeholder_parser_process("timelapse_gcode", template, current_filament, Some(&config)) + "\n";
        }

        let z_before_timelapse = self.m_writer.get_position().z;
        // Only the safe-pos branch relocates the head. The inline photo branch just triggers the shutter where the
        // head already is, so the tracked position stays valid.
        if !skip_pos_pick {
            self.m_writer.set_current_position_clear(false);
        }

        if let Some(z) = get_last_z_from_gcode(&timelapse_gcode) {
            if (z - z_before_timelapse).abs() > EPSILON {
                // Timelapse template changed Z externally. Append raw G1 Z to restore; skip set_position to keep
                // m_lifted intact so the subsequent layer-change lift logic works normally.
                timelapse_gcode += &format!("G1 Z{z_before_timelapse:.3}\n");
            } else {
                let mut pos = self.m_writer.get_position();
                pos.z = z;
                self.m_writer.set_position(pos);
            }
        }

        if timelapse_pos != DEFAULT_TIMELAPSE_POS {
            let final_plate_pos = infer_timelapse_final_plate_pos(&timelapse_gcode, &timelapse_pos, z_before_timelapse as f32)
                .unwrap_or([timelapse_pos.x as f32, timelapse_pos.y as f32, z_before_timelapse as f32]);
            let final_gcode_pos = Vec2d::new(final_plate_pos[0] as f64 + plate_origin[0], final_plate_pos[1] as f64 + plate_origin[1]);
            result.final_pos = Some(self.gcode_to_point(&final_gcode_pos));
        }

        // (layer_object_label_ids->size() < 64) this restriction comes from _encode_label_ids_to_base64()
        let instances = print.num_object_instances() as usize;
        if let Some(ids) = layer_object_label_ids {
            if print.is_BBL_Printer()
                && instances <= G_MAX_LABEL_OBJECT // Don't support too many objects on one plate
                && instances > 1 // Don't support skipping single object
                && !ids.is_empty()
                && self.calib_mode_is_none()
            {
                let list = ids.iter().map(usize::to_string).collect::<Vec<_>>().join(",");
                let label = self._encode_label_ids_to_base64(&ids.iter().copied().collect::<Vec<_>>())?;
                let layer = self.m_layer_index + 1;
                timelapse_gcode = format!(
                    "; object ids of layer {layer} start: {list}\nM624 {label}\n{timelapse_gcode}; object ids of this layer{layer} end: {list}\nM625\n"
                );
            }
        }

        result.gcode = timelapse_gcode;
        Ok(result)
    }

    /// `print.calib_params().mode == CalibMode::Calib_None`: a print without calibration parameters has none.
    pub(super) fn calib_mode_is_none(&self) -> bool {
        self.print().m_calib_params.as_ref().is_none_or(|params| params.mode == crate::calib::CalibMode::None)
    }

    /// GCode.cpp:4844-4917 `bool GCode::filament_in_first_layer_phase(unsigned int filament_id) const`
    pub fn filament_in_first_layer_phase(&self, filament_id: u32) -> bool {
        let Some(layer) = self.m_layer else { return false };
        if self.m_print.is_none() {
            return false;
        }
        let last_contact_z = *self.m_last_contact_z.borrow_mut().entry(filament_id).or_insert_with(|| self.last_contact_z(filament_id));
        if last_contact_z <= EPSILON {
            return self.on_first_layer();
        }
        layer.print_z <= last_contact_z + EPSILON
    }

    /// GCode.cpp:4849-4908: the highest print z of what a filament prints on the bed, which is the same through the
    /// export.
    fn last_contact_z(&self, filament_id: u32) -> f64 {
        let print = self.print();
        // Regions and supports are configured with mixed slots, while filament_id is a physical component.
        let print_config = print.config();
        let mixed_components = print_config.strings("filament_mixed_components");
        let mixed_slot_prints_filament: Vec<bool> = print_config
            .booleans("filament_is_mixed")
            .iter()
            .enumerate()
            .map(|(slot, &is_mixed)| {
                is_mixed != 0 && mixed_components.get(slot).is_some_and(|components| parse_mixed_components(components).contains(&(filament_id + 1)))
            })
            .collect();
        let slot_prints_filament =
            |slot: u32| slot == filament_id || mixed_slot_prints_filament.get(slot as usize).copied().unwrap_or(false);

        let mut last_contact_z = 0.0_f64;
        for object in print.objects() {
            if object.layers().first().is_none_or(|first| first.bottom_z().abs() > EPSILON) {
                continue;
            }
            let regions = object.all_regions();
            for layer in object.layers() {
                for (region, print_region) in layer.regions().iter().zip(&regions) {
                    let print_region = print_region.borrow();
                    let wall_filament = print_region.config().int("wall_filament").max(1) as u32 - 1;
                    if slot_prints_filament(wall_filament)
                        && region.adaptive_merge_patches.iter().any(|patch| patch.group_top && patch.bottom_idx == 0)
                    {
                        last_contact_z = last_contact_z.max(layer.print_z);
                    }
                    for surface in &region.fill_surfaces.surfaces {
                        let height = if surface.thickness == -1. { layer.height } else { surface.thickness };
                        if layer.print_z - height > EPSILON {
                            continue;
                        }
                        let role = if surface.is_top() {
                            FlowRole::TopSolidInfill
                        } else if surface.is_solid() {
                            FlowRole::SolidInfill
                        } else {
                            FlowRole::Infill
                        };
                        if slot_prints_filament(print_region.extruder(role).max(1) - 1) {
                            last_contact_z = last_contact_z.max(layer.print_z);
                        }
                    }
                }
            }
        }
        // A support may be the only material reaching the bed even when its object starts above it, so inspect
        // support independently of the object-layer contact test above.
        for object in print.objects() {
            for support_layer in object.support_layers() {
                if support_layer.layer.print_z - support_layer.effective_print_height() > EPSILON {
                    continue;
                }
                for filament_1based in [
                    object.config().int("support_filament"),
                    support_layer.planned_filament_id,
                    object.config().int("support_interface_filament"),
                    support_layer.planned_interface_filament_id,
                ] {
                    if filament_1based > 0 && slot_prints_filament(filament_1based as u32 - 1) {
                        last_contact_z = last_contact_z.max(support_layer.layer.print_z);
                    }
                }
            }
        }
        last_contact_z
    }
}
