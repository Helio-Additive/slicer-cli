//! The extrusion of loops, paths, infill and support (GCode.cpp:6664-7085, 7587-8102).

use super::gcode_class::{ExtrusionEntityRef, GCode, Region};
use super::placeholder_parser_integration::ExportResult;
use super::thrown::Thrown;
use crate::arc_fitter::EMovePathType;
use crate::calib::CalibMode;
use crate::circle::ArcDirection;
use crate::config::{ConfigBase, ConfigOptionFloat};
use crate::config_access::ConfigAccess;
use crate::extrusion_entity::{
    is_bridge, is_infill, is_perimeter, is_top_surface, role_to_string, CustomizeFlag, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop,
    ExtrusionLoopRole, ExtrusionLoopSloped, ExtrusionMultiPath, ExtrusionPath, ExtrusionPathSloped, ExtrusionRole,
};
use crate::g_code_writer::{format_g, FULL_GCODE_COMMENT};
use crate::gcode::g_code_processor::{reserved_tag, ETags};
use crate::geometry::{Line, Point, Polyline, Vec2d, Vec3d};
use crate::libslic3r::{cpp_min, lerp, scaled_epsilon, scaling_factor, EPSILON};
use crate::print_config::enums::{OverhangFanThreshold, SeamScarfType, SupportType, WallSequence};
use crate::shortest_path::{chain_and_reorder_extrusion_entities, ChainedEntity, ReversedEntities};

/// `scale_(val)`: a double.
fn scale_(val: f64) -> f64 {
    val / scaling_factor()
}

/// `ExtrusionEntity::role()`
pub(super) fn entity_role(entity: &ExtrusionEntityType) -> ExtrusionRole {
    match entity {
        ExtrusionEntityType::Path(path) => path.role,
        ExtrusionEntityType::MultiPath(multi_path) => multi_path.role(),
        ExtrusionEntityType::Loop(r#loop) => r#loop.role(),
        ExtrusionEntityType::Collection(collection) => collection.role(),
    }
}

/// `ExtrusionEntity::get_cooling_node()`: the node of a wall is kept on its first path (see
/// `LayerRegion::entity_cooling_nodes`, which the export writes there).
fn entity_cooling_node(entity: &ExtrusionEntityType) -> i32 {
    match entity {
        ExtrusionEntityType::Path(path) => path.cooling_node,
        ExtrusionEntityType::MultiPath(multi_path) => multi_path.paths.first().map_or(-1, |path| path.cooling_node),
        ExtrusionEntityType::Loop(r#loop) => r#loop.paths.first().map_or(-1, |path| path.cooling_node),
        ExtrusionEntityType::Collection(_) => -1,
    }
}

/// The distance of two points, `(a - b).cast<double>().norm()`.
fn distance(a: Point, b: Point) -> f64 {
    let (dx, dy) = ((a.x - b.x) as f64, (a.y - b.y) as f64);
    (dx * dx + dy * dy).sqrt()
}

impl<'a> GCode<'a> {
    /// `EXTRUDER_CONFIG(OPT)` of a number: `m_config.OPT.get_at(m_writer.filament()->extruder_id())`
    fn extruder_float(&self, key: &str) -> f64 {
        self.m_config.float_at(key, self.current_extruder_id())
    }

    /// The reset of the acceleration behind a path that is not on the bed (GCode.cpp:6856-6862, 6904-6910, 6950-6956):
    /// during first layer, acceleration is always same value.
    fn reset_acceleration(&mut self) -> String {
        self.m_writer.set_acceleration((self.nozzle_float("default_acceleration") + 0.5).floor() as u32);
        if self.is_bbl_printer() {
            return String::new();
        }
        let default_jerk = self.m_config.float("default_jerk");
        self.m_writer.set_jerk_xy(default_jerk)
    }

    /// `m_wipe.path = ...` at the end of `extrude_loop` and `extrude_multi_path` (GCode.cpp:6866-6876, 6892-6900).
    fn set_wipe_path(&mut self, paths: &[ExtrusionPath]) {
        let mut wipe_path = Polyline::new();
        for path in paths {
            // BBS: Don't need to save duplicated point into wipe path
            if !wipe_path.empty() && !path.empty() && wipe_path.last_point() == path.first_point() {
                wipe_path.append_iter(&path.polyline.points[1..]);
            } else {
                wipe_path.append(&path.polyline);
            }
        }
        self.m_wipe.path = wipe_path;
    }

    /// `m_seam_placer.place_seam(m_layer, loop, is_outer_wall_first, this->last_pos(),
    /// satisfy_scarf_seam_angle_threshold)` (SeamPlacer.cpp:1563-1628)
    fn place_seam(&self, r#loop: &mut ExtrusionLoop, satisfy_angle_threshold: &mut bool) -> ExportResult<()> {
        let layer = self.m_layer.ok_or("place_seam: no layer")?;
        let raft_layers = self.print().m_objects[self.m_layer_object].slicing_parameters().raft_layers();
        let placer = self.m_seam_placers.get(self.m_layer_object).ok_or("place_seam: the object has no seams")?;
        let (seam_point, enable_scarf_seam) =
            placer.seam_point(layer.id() - raft_layers, r#loop, r#loop.first_point(), self.m_last_pos).ok_or("place_seam: the layer has no seams")?;
        *satisfy_angle_threshold = enable_scarf_seam;

        // Because the G-code export has 1um resolution, don't generate segments shorter than 1.5 microns,
        // thus empty path segments will not be produced by G-code export.
        if !r#loop.split_at_vertex(&seam_point, 0.0015 / scaling_factor()) {
            // The point is not in the original loop. Insert it.
            r#loop.split_at(&seam_point, true, scaled_epsilon());
        }
        Ok(())
    }

    /// GCode.cpp:6543-6550, 7499-7511: the speeds of neighbouring wall paths drawn together.
    fn smooth_speed_discontinuity_area(&mut self, paths: &mut Vec<ExtrusionPath>) {
        // set smoothing_cof
        self.set_smooth_coff(self.filament_float("filament_velocity_adaptation_factor") as f32);
        super::smooth_speed_discontinuity_area(self.m_smooth_coefficient as f64, paths, |path| self.get_path_speed(path));
    }

    /// GCode.cpp:6664-6882 `std::string GCode::extrude_loop(ExtrusionLoop loop, std::string description, double speed)`
    pub fn extrude_loop(&mut self, mut r#loop: ExtrusionLoop, description: &str, speed: f64) -> ExportResult<String> {
        // extrude all loops ccw or cw according to config
        if self.m_config.boolean("print_in_clockwise") {
            r#loop.make_clockwise();
        } else {
            r#loop.make_counter_clockwise();
        }
        let is_hole = r#loop.loop_role().0 & ExtrusionLoopRole::PERIMETER_HOLE.0 != 0;
        // find the point of the loop that is closest to the current extruder position
        // or randomize if requested
        let mut satisfy_scarf_seam_angle_threshold = false;
        let spiral_mode = self.m_config.boolean("spiral_mode");
        if !spiral_mode && description == "perimeter" {
            self.place_seam(&mut r#loop, &mut satisfy_scarf_seam_angle_threshold)?;
        } else {
            r#loop.split_at(&self.m_last_pos.clone(), false, scaled_epsilon());
        }

        // BBS: not apply on fist layer, too small E has stick issue with hotend plate
        let filament_idx = self.get_filament_config_index(self.current_filament_id() as i32);
        let override_filament_scarf_seam_setting = self.m_config.boolean("override_filament_scarf_seam_setting");
        let filament_scarf_type = if override_filament_scarf_seam_setting {
            self.m_config.int("seam_slope_type")
        } else {
            self.m_config.int_at("filament_scarf_seam_type", filament_idx)
        };
        let mut enable_seam_slope = ((filament_scarf_type == SeamScarfType::External as i32 && !is_hole)
            || filament_scarf_type == SeamScarfType::All as i32)
            && !spiral_mode
            && (r#loop.role() == ExtrusionRole::ExternalPerimeter
                || (r#loop.role() == ExtrusionRole::Perimeter && self.m_config.boolean("seam_slope_inner_walls")))
            && !(self.on_first_layer() || r#loop.paths.first().is_some_and(|path| self.path_touches_bed(path)));

        let seam_slope_conditional = self.m_config.boolean("seam_slope_conditional");
        if enable_seam_slope && seam_slope_conditional {
            // BBS: the seam has been decide, only check the seam position angle
            enable_seam_slope = satisfy_scarf_seam_angle_threshold;
        }

        // clip the path to avoid the extruder to get exactly on the first point of the loop;
        // if polyline was shorter than the clipping distance we'd get a null polyline, so
        // we discard it in that case
        let nozzle_diameter = scale_(self.extruder_float("nozzle_diameter"));
        let seam_gap = nozzle_diameter * (self.m_config.float("seam_gap") / 100.);
        let clip_length = if self.m_enable_loop_clipping && !enable_seam_slope { seam_gap } else { 0. };
        // get paths
        let mut paths: Vec<ExtrusionPath> = Vec::new();
        let set_holes_and_compensation_speed = r#loop.customize_flag == CustomizeFlag::CircleCompensation && !r#loop.has_overhang_paths();
        if set_holes_and_compensation_speed && self.m_config.boolean("apply_scarf_seam_on_circles") {
            enable_seam_slope = true;
        }
        r#loop.clip_end(clip_length, &mut paths);
        if paths.is_empty() {
            return Ok(String::new());
        }

        // apply the small perimeter speed
        let nozzle_idx = self.get_nozzle_config_index(self.current_filament_id() as i32);
        let mut small_peri_speed = -1.;
        if r#loop.length() <= (self.m_config.float_at("small_perimeter_threshold", nozzle_idx) / scaling_factor()) * 2. * std::f64::consts::PI {
            let small = self.m_config.float_or_percent_at("small_perimeter_speed", nozzle_idx);
            small_peri_speed = small.get_abs_value(self.m_config.float_at("outer_wall_speed", nozzle_idx));
        }

        // extrude along the path
        let mut gcode = String::new();

        let speed_for_path = |path: &ExtrusionPath| -> f64 {
            // don't apply small perimeter setting for bridge/non-perimeters
            let is_small_peri = is_perimeter(path.role) && !is_bridge(path.role) && small_peri_speed > 0.;
            if !is_small_peri {
                speed
            } else if speed == -1. {
                small_peri_speed
            } else {
                cpp_min(small_peri_speed, speed)
            }
        };
        let smooth_speeds = self.m_config.boolean("detect_overhang_wall")
            && self.m_config.boolean("smooth_speed_discontinuity_area")
            && r#loop.is_set_speed_discontinuity_area();

        // BBS: avoid overhang on conditional scarf mode
        let mut slope_has_overhang = false;
        // update scarf seam
        if enable_seam_slope {
            // Create seam slope
            let start_height = if override_filament_scarf_seam_setting {
                let height = self.m_config.float_or_percent("seam_slope_start_height");
                (height.value, height.percent)
            } else {
                let height = self.m_config.float_or_percent_at("filament_scarf_height", filament_idx);
                (height.value, height.percent)
            };
            let start_slope_ratio = match start_height {
                (value, true) => value / 100.,
                (value, false) => value / paths[0].height as f32 as f64,
            };

            let slope_gap = if override_filament_scarf_seam_setting {
                self.m_config.float_or_percent("seam_slope_gap").get_abs_value(nozzle_diameter)
            } else {
                self.m_config.float_or_percent_at("filament_scarf_gap", filament_idx).get_abs_value(nozzle_diameter)
            } as f32;
            let scarf_seam_length = if override_filament_scarf_seam_setting {
                self.m_config.float("seam_slope_min_length")
            } else {
                self.m_config.float_at("filament_scarf_length", filament_idx)
            };

            let mut loop_length = 0.;
            for path in &paths {
                loop_length = path.length().mul_add(scaling_factor(), loop_length); // the C++ compiles the sum fused
            }
            let slope_min_length =
                if self.m_config.boolean("seam_slope_entire_loop") { loop_length } else { cpp_min(scarf_seam_length, loop_length) };
            let slope_steps = self.m_config.int("seam_slope_steps");
            let slope_max_segment_length = scale_(slope_min_length / slope_steps as f64);
            // BBS: check if has overhang on slope path
            if seam_slope_conditional {
                slope_has_overhang = super::gcode_class::has_overhang_path_on_slope(
                    &ExtrusionLoop::new(r#loop.paths.clone(), ExtrusionLoopRole::default()),
                    slope_min_length,
                );
            }
            if !slope_has_overhang {
                // Calculate the sloped loop
                // BBS: should has smaller e at start to get better seam
                let mut new_loop =
                    ExtrusionLoopSloped::new(&mut paths, seam_gap, slope_min_length, slope_max_segment_length, start_slope_ratio, r#loop.loop_role());

                // BBS: clip end and start to get better seam
                new_loop.clip_slope(slope_gap as f64, false);
                // BBS: smooth speed of discontinuity areas
                if smooth_speeds {
                    self.smooth_speed_discontinuity_area(&mut new_loop.base.paths);
                }
                // Then extrude it
                self.set_scarf_seam_start_flag(true);
                let starts = new_loop.starts.iter().map(|p| (&p.path, Some(p)));
                let middle = new_loop.base.paths.iter().map(|p| (p, None));
                let ends = new_loop.ends.iter().map(|p| (&p.path, Some(p)));
                for (path, sloped) in starts.chain(middle).chain(ends) {
                    gcode += &self._extrude(path, sloped, description, speed_for_path(path), set_holes_and_compensation_speed)?;
                    self.set_scarf_seam_start_flag(false);
                }
                self.set_last_scarf_seam_flag(true);
                self.set_scarf_seam_start_flag(false);
                // Fix path for wipe
                if !new_loop.ends.is_empty() {
                    // The start slope part is ignored as it overlaps with the end part
                    paths = new_loop.base.paths;
                    paths.extend(new_loop.ends.into_iter().map(|p| p.path));
                }
            } else {
                paths.clear();
                r#loop.clip_end(clip_length, &mut paths);
                if paths.is_empty() {
                    return Ok(String::new());
                }
            }
        }

        if !enable_seam_slope || slope_has_overhang {
            // BBS: smooth speed of discontinuity areas
            if smooth_speeds {
                self.smooth_speed_discontinuity_area(&mut paths);
            }
            for path in &paths {
                gcode += &self._extrude(path, None, description, speed_for_path(path), set_holes_and_compensation_speed)?;
            }
            self.set_last_scarf_seam_flag(false);
        }

        // BBS: don't reset acceleration when printing first layer.
        if paths.first().is_none_or(|path| !self.path_touches_bed(path)) {
            gcode += &self.reset_acceleration();
        }

        // BBS
        if self.m_wipe.enable && self.filament_bool("wipe") {
            self.set_wipe_path(&paths);
        }

        Ok(gcode)
    }

    /// GCode.cpp:6884-6912 `std::string GCode::extrude_multi_path(ExtrusionMultiPath multipath, std::string
    /// description, double speed)`
    pub fn extrude_multi_path(&mut self, multipath: &ExtrusionMultiPath, description: &str, speed: f64) -> ExportResult<String> {
        // extrude along the path
        let mut gcode = String::new();
        for path in &multipath.paths {
            gcode += &self._extrude(path, None, description, speed, false)?;
        }

        // BBS
        if self.m_wipe.enable && self.filament_bool("wipe") {
            self.set_wipe_path(&multipath.paths);
            self.m_wipe.path.reverse();
        }
        // BBS: don't reset acceleration when printing first layer.
        if multipath.paths.first().is_none_or(|path| !self.path_touches_bed(path)) {
            gcode += &self.reset_acceleration();
        }
        Ok(gcode)
    }

    /// GCode.cpp:6914-6925 `std::string GCode::extrude_entity(const ExtrusionEntity &entity, std::string description,
    /// double speed)`
    pub fn extrude_entity(&mut self, entity: &ExtrusionEntityType, description: &str, speed: f64) -> ExportResult<String> {
        match entity {
            ExtrusionEntityType::Path(path) => self.extrude_path(path, description, speed),
            ExtrusionEntityType::MultiPath(multipath) => self.extrude_multi_path(multipath, description, speed),
            ExtrusionEntityType::Loop(r#loop) => self.extrude_loop(r#loop.clone(), description, speed),
            ExtrusionEntityType::Collection(_) => Err(Thrown::invalid_argument("Invalid argument supplied to extrude()".to_owned())),
        }
    }

    /// GCode.cpp:6927-6957 `std::string GCode::extrude_path(ExtrusionPath path, std::string description, double speed)`
    pub fn extrude_path(&mut self, path: &ExtrusionPath, description: &str, speed: f64) -> ExportResult<String> {
        let flag = path.customize_flag == CustomizeFlag::FloatingVerticalShell;
        let mut gcode = self._extrude(path, None, description, speed, flag)?;
        if self.m_wipe.enable && self.filament_bool("wipe") {
            self.m_wipe.path = path.polyline.clone();
            let support_type = self.m_config.int("support_type");
            let is_tree = support_type == SupportType::StTreeAuto as i32 || support_type == SupportType::StTree as i32;
            let is_support =
                matches!(path.role, ExtrusionRole::SupportMaterial | ExtrusionRole::SupportMaterialInterface | ExtrusionRole::SupportTransition);
            if is_tree && is_support {
                let threshold = scale_(0.2);
                let points = &path.polyline.points;
                let last = path.last_point();
                if distance(self.m_wipe.path.first_point(), last) > threshold {
                    let mut min_dist = threshold;
                    let mut i = 0;
                    while i < points.len() {
                        let dist = distance(points[i], last);
                        if dist < min_dist {
                            min_dist = dist;
                        }
                        if min_dist < threshold && dist > min_dist {
                            break;
                        }
                        i += 1;
                    }
                    self.m_wipe.path = Polyline::from_points(points[i - 1..].to_vec());
                }
            } else {
                self.m_wipe.path.reverse();
            }
        }
        // BBS: don't reset acceleration when printing first layer.
        if !self.path_touches_bed(path) {
            gcode += &self.reset_acceleration();
        }
        Ok(gcode)
    }

    /// `m_config.apply(print.get_print_region(region_id).config())`
    fn apply_region_config(&mut self, region_id: usize) {
        let region = self.print().get_print_region(region_id);
        self.m_config.apply(region.borrow().config(), false);
    }

    /// GCode.cpp:6959-6981 `std::string GCode::extrude_perimeters(const Print &print, const
    /// std::vector<ObjectByExtruder::Island::Region> &by_region)`
    pub fn extrude_perimeters(&mut self, by_region: &[Region<'_>]) -> ExportResult<String> {
        let mut gcode = String::new();
        for (region_id, region) in by_region.iter().enumerate() {
            if region.perimeters.is_empty() {
                continue;
            }
            self.apply_region_config(region_id);

            for ee in &region.perimeters {
                let ExtrusionEntityRef::Entity(ee) = ee else { return Err(Thrown::invalid_argument("Invalid argument supplied to extrude()".to_owned())) };
                // BBS: output merged node id
                let ee_node_id = entity_cooling_node(ee);
                if ee_node_id != -1 {
                    gcode += &format!("; COOLING_NODE: {ee_node_id}\n");
                }
                gcode += &self.extrude_entity(ee, "perimeter", -1.)?;
            }
        }
        Ok(gcode)
    }

    /// GCode.cpp:6984-7009 `std::string GCode::extrude_infill(const Print &print, const
    /// std::vector<ObjectByExtruder::Island::Region> &by_region, bool ironing)`: chain the paths hierarchically by a
    /// greedy algorithm to minimize a travel distance.
    pub fn extrude_infill(&mut self, by_region: &[Region<'_>], ironing: bool) -> ExportResult<String> {
        let mut gcode = String::new();
        let extrusion_name = if ironing { "ironing" } else { "infill" };
        for (region_id, region) in by_region.iter().enumerate() {
            let mut extrusions: Vec<(u64, ExtrusionEntityType)> = Vec::new();
            for ee in &region.infills {
                let role = match ee {
                    ExtrusionEntityRef::Entity(entity) => entity_role(entity),
                    ExtrusionEntityRef::Collection(collection) => collection.role(),
                };
                if (role == ExtrusionRole::Ironing) == ironing {
                    extrusions.push(match ee {
                        ExtrusionEntityRef::Entity(entity) => (ReversedEntities::key(*entity), (*entity).clone()),
                        ExtrusionEntityRef::Collection(collection) => {
                            (ReversedEntities::key(*collection), ExtrusionEntityType::Collection(Box::new((*collection).clone())))
                        }
                    });
                }
            }
            if extrusions.is_empty() {
                continue;
            }
            self.apply_region_config(region_id);
            for ChainedEntity { entity: fill, .. } in &self.m_reversed.chain_and_reorder(extrusions.into_iter(), false, &self.m_last_pos) {
                if let ExtrusionEntityType::Collection(eec) = fill {
                    for ee in &eec.chained_path_from_self(&self.m_last_pos, ExtrusionRole::Mixed).entities {
                        gcode += &self.extrude_entity(ee, extrusion_name, -1.)?;
                    }
                } else {
                    gcode += &self.extrude_entity(fill, extrusion_name, -1.)?;
                }
            }
        }
        Ok(gcode)
    }

    /// GCode.cpp:7011-7085 `std::string GCode::extrude_support(const ExtrusionEntityCollection &support_fills)`
    pub fn extrude_support(&mut self, support_fills: &ExtrusionEntityCollection) -> ExportResult<String> {
        let mut gcode = String::new();
        let (mut ironing_extrusions, mut extrusions): (Vec<ExtrusionEntityType>, Vec<ExtrusionEntityType>) =
            support_fills.entities.iter().cloned().partition(|ee| entity_role(ee) == ExtrusionRole::SupportIroning);
        if extrusions.is_empty() && ironing_extrusions.is_empty() {
            return Ok(gcode);
        }
        if self.m_config.boolean("enable_support_ironing") && !ironing_extrusions.is_empty() {
            chain_and_reorder_extrusion_entities(&mut ironing_extrusions, Some(&self.m_last_pos));
        } else {
            ironing_extrusions.clear();
        }
        // Respect no_sort: collections flagged no_sort (e.g. interface walls-before-infill)
        // carry a deliberate order that greedy nearest-point chaining would destroy.
        if !support_fills.no_sort {
            chain_and_reorder_extrusion_entities(&mut extrusions, Some(&self.m_last_pos));
        }

        // make sure the ironing was after the support extrusions
        for ee in extrusions.iter().chain(&ironing_extrusions) {
            let label = match entity_role(ee) {
                ExtrusionRole::SupportMaterial => "support material",
                ExtrusionRole::SupportMaterialInterface => "support material interface",
                ExtrusionRole::SupportIroning => "support ironing",
                _ => "support transition",
            };
            gcode += &match ee {
                ExtrusionEntityType::Collection(collection) => self.extrude_support(collection)?,
                _ => self.extrude_entity(ee, label, -1.)?,
            };
        }
        Ok(gcode)
    }

    /// The acceleration of a path (GCode.cpp:7636-7663) where `default_acceleration` is set.
    fn path_acceleration(&self, path: &ExtrusionPath, idx: usize) -> f64 {
        let nozzle = |key: &str| self.m_config.float_at(key, idx);
        if self.path_touches_bed(path) && nozzle("initial_layer_acceleration") > 0. {
            return nozzle("initial_layer_acceleration");
        }
        // BBS: FIXME, in fact,we only need to set acceleration for outer wall. But we don't know
        // whether the overhang perimeter is outer or not. So using specific acceleration together.
        if matches!(path.role, ExtrusionRole::ExternalPerimeter | ExtrusionRole::OverhangPerimeter) && nozzle("outer_wall_acceleration") > 0. {
            return nozzle("outer_wall_acceleration");
        }
        if is_top_surface(path.role) && nozzle("top_surface_acceleration") > 0. {
            return nozzle("top_surface_acceleration");
        }
        if path.role == ExtrusionRole::Perimeter && nozzle("inner_wall_acceleration") > 0. {
            return nozzle("inner_wall_acceleration");
        }
        if path.role == ExtrusionRole::InternalInfill {
            let sparse = self.m_config.get_abs_value_at("sparse_infill_acceleration", idx).unwrap_or(0.);
            if sparse > 0. {
                return sparse;
            }
        }
        nozzle("default_acceleration")
    }

    /// The jerk of a path on a printer that is not a Bambu one (GCode.cpp:7665-7685).
    fn path_jerk(&self, path: &ExtrusionPath) -> f64 {
        let jerk = |key: &str| self.m_config.float(key);
        let role = path.role;
        if self.path_touches_bed(path) && jerk("initial_layer_jerk") > 0. {
            jerk("initial_layer_jerk")
        } else if jerk("outer_wall_jerk") > 0. && role == ExtrusionRole::ExternalPerimeter {
            jerk("outer_wall_jerk")
        } else if jerk("inner_wall_jerk") > 0. && role == ExtrusionRole::Perimeter {
            jerk("inner_wall_jerk")
        } else if jerk("infill_jerk") > 0. && is_infill(role) {
            jerk("infill_jerk")
        } else if jerk("top_surface_jerk") > 0. && is_top_surface(role) {
            jerk("top_surface_jerk")
        } else {
            jerk("default_jerk")
        }
    }

    /// `calc_speed_by_role` of `_extrude` (GCode.cpp:7702-7795).
    fn speed_by_role(&self, path: &ExtrusionPath, use_seperate_speed: bool, nozzle_idx: usize, filament_idx: usize) -> ExportResult<f64> {
        let nozzle = |key: &str| self.m_config.float_at(key, nozzle_idx);
        let filament = |key: &str| self.m_config.float_at(key, filament_idx);
        let overridden = |filament_key: &str, nozzle_key: &str| {
            if self.m_config.bool_at("override_process_overhang_speed", filament_idx) {
                filament(filament_key)
            } else {
                nozzle(nozzle_key)
            }
        };
        let bridge_speed = || overridden("filament_bridge_speed", "bridge_speed");
        Ok(match path.role {
            ExtrusionRole::Perimeter | ExtrusionRole::ExternalPerimeter => {
                // reset speed by auto compensation speed
                if use_seperate_speed {
                    return Ok(nozzle("circle_compensation_speed"));
                }
                if self.m_config.boolean("detect_overhang_wall") && self.m_config.boolean("smooth_speed_discontinuity_area") && path.smooth_speed != 0. {
                    return Ok(path.smooth_speed);
                }
                let speed = nozzle(if path.role == ExtrusionRole::Perimeter { "inner_wall_speed" } else { "outer_wall_speed" });
                if self.is_enable_overhang_speed() {
                    let new_speed = self.get_overhang_degree_corr_speed(speed as f32, path.overhang_degree);
                    if new_speed != 0. {
                        return Ok(new_speed);
                    }
                }
                speed
            }
            ExtrusionRole::OverhangPerimeter if path.overhang_degree == 5. && self.is_enable_overhang_speed() => {
                overridden("filament_overhang_totally_speed", "overhang_totally_speed")
            }
            ExtrusionRole::OverhangPerimeter | ExtrusionRole::BridgeInfill | ExtrusionRole::SupportTransition => bridge_speed(),
            ExtrusionRole::InternalInfill => nozzle("sparse_infill_speed"),
            ExtrusionRole::SolidInfill => nozzle("internal_solid_infill_speed"),
            ExtrusionRole::FloatingVerticalShell if use_seperate_speed => bridge_speed(),
            ExtrusionRole::FloatingVerticalShell => {
                self.m_config.float_or_percent_at("vertical_shell_speed", nozzle_idx).get_abs_value(nozzle("internal_solid_infill_speed"))
            }
            ExtrusionRole::TopSolidInfill => nozzle("top_surface_speed"),
            ExtrusionRole::Ironing => self.m_config.float("ironing_speed"),
            ExtrusionRole::SupportIroning => self.m_config.float("support_ironing_speed"),
            ExtrusionRole::BottomSurface => {
                // A bottom on a layer that is not on the bed prints either over the air gap of a raft, at bridge
                // speed, or on solid below without a gap, at regular solid infill speed.
                if self.path_touches_bed(path) {
                    nozzle("initial_layer_infill_speed")
                } else if self.path_starts_at_object_base(path) && self.print().m_objects[self.m_layer_object].slicing_parameters().gap_raft_object > 0. {
                    bridge_speed()
                } else {
                    nozzle("internal_solid_infill_speed")
                }
            }
            ExtrusionRole::GapFill => nozzle("gap_infill_speed"),
            ExtrusionRole::SupportMaterial => nozzle("support_speed"),
            ExtrusionRole::SupportMaterialInterface => nozzle("support_interface_speed"),
            _ => return Err(Thrown::invalid_argument("Invalid speed".to_owned())),
        })
    }

    /// Whether the overhang fan runs for a path (GCode.cpp:7902-7911, 8078-8086).
    fn overhang_fan_runs(&self, path: &ExtrusionPath, filament_idx: usize) -> bool {
        if !self.m_config.bool_at("enable_overhang_bridge_fan", filament_idx) {
            return false;
        }
        // BBS: Overhang_threshold_none means Overhang_threshold_1_4 and forcing cooling for all external perimeter
        let none = OverhangFanThreshold::Overhang_threshold_none as i32;
        let fan_threshold = self.m_config.int_at("overhang_fan_threshold", filament_idx);
        let overhang_threshold = if fan_threshold == none { none } else { fan_threshold - 1 };
        (fan_threshold == none && path.role == ExtrusionRole::ExternalPerimeter)
            || path.get_overhang_degree() > overhang_threshold
            || is_bridge(path.role)
    }

    /// `check_and_insert_timelapse` of `_extrude` (GCode.cpp:7944-7981): the photo at the farthest point.
    fn check_and_insert_timelapse(&mut self, gcode: &mut String, endpoint_scaled: Point) -> ExportResult<()> {
        let context = &self.m_farthest_point_timelapse;
        if !context.enabled || !context.farthest_is_photo_head || context.inserted_this_layer {
            return Ok(());
        }
        // Inline M971 only when current extruder is the photo head; other nozzles
        // may pass through nearby coordinates but their physical position differs.
        let Some(filament_id) = self.m_writer.filament().map(|filament| filament.id()) else { return Ok(()) };
        if self.get_extruder_id(filament_id) as i32 != context.most_used_extruder {
            return Ok(());
        }
        // Compare in the global print frame to match farthest_gcode_pos, which is
        // unscale(farthest_point) without the per-extruder nozzle offset.
        let dx = (endpoint_scaled.x as f64 * scaling_factor() + self.m_origin.x) - context.farthest_gcode_pos.x;
        let dy = (endpoint_scaled.y as f64 * scaling_factor() + self.m_origin.y) - context.farthest_gcode_pos.y;
        if (dx * dx + dy * dy).sqrt() >= 0.5 {
            return Ok(());
        }
        let Some(layer) = self.m_layer else { return Ok(()) };

        let most_used_extruder = context.most_used_extruder;
        let layer_object_label_ids = context.layer_object_label_ids.clone();
        let printed_objects = self.m_printed_objects.clone();
        let timelapse_result =
            self.generate_timelapse_gcode(layer.print_z, most_used_extruder, Some(&layer_object_label_ids), Some(&printed_objects), true)?;
        if !timelapse_result.gcode.is_empty() {
            *gcode += &timelapse_result.gcode;
            self.m_farthest_point_timelapse.inserted_this_layer = true;
        }
        Ok(())
    }

    /// GCode.cpp:7587-8102 `std::string GCode::_extrude(const ExtrusionPath &path, std::string description, double
    /// speed, bool use_seperate_speed, bool is_first_slope)`: `sloped` is `path` as an `ExtrusionPathSloped`.
    pub fn _extrude(
        &mut self,
        path: &ExtrusionPath,
        sloped: Option<&ExtrusionPathSloped>,
        description: &str,
        mut speed: f64,
        use_seperate_speed: bool,
    ) -> ExportResult<String> {
        let mut gcode = String::new();
        let height = path.height as f32;
        let width = path.width as f32;
        let nominal_z = self.m_nominal_z;
        let get_sloped_z = |z_ratio: f64| lerp(&(nominal_z - height as f64), &nominal_z, z_ratio);

        // slowDownByHeight() changes the travel speed and acceleration for the travel move below only.
        let filament_id = self.current_filament_id();
        let nozzle_idx = self.get_nozzle_config_index(filament_id as i32);
        let filament_idx = self.get_filament_config_index(filament_id as i32);
        let saved = self.m_config.bool_at("enable_height_slowdown", nozzle_idx).then(|| {
            let writer_config = self.m_writer.config();
            let speeds = (writer_config.travel_speed.clone(), writer_config.travel_speed_z.clone());
            (speeds, self.m_config.float("travel_jerk"), self.m_writer.get_travel_acceleration().clone())
        });
        let (mut desired_max_speed, mut desired_max_acc) = (0., 0.);
        let do_slowdown_by_height = self.slow_down_by_height(&mut desired_max_speed, &mut desired_max_acc, path);

        // go to first point of extrusion path
        // BBS: path.first_point is 2D point. But in lazy raise case, lift z is done in travel_to function.
        // Add m_need_change_layer_lift_z when change_layer in case of no lift if m_last_pos is equal to
        // path.first_point() by chance
        if !self.m_last_pos_defined
            || self.m_last_pos != path.first_point()
            || self.m_need_change_layer_lift_z
            || sloped.is_some_and(|sloped| !sloped.is_flat())
        {
            let comment = if FULL_GCODE_COMMENT { format!("move to first {description} point") } else { String::new() };
            let z = sloped.map_or(f64::MAX, |sloped| get_sloped_z(sloped.slope_begin.z_ratio));
            gcode += &self.travel_to(&path.first_point(), path.role, &comment, z);
            self.m_need_change_layer_lift_z = false;
        }

        // restore travel speed and acceleration
        if let Some(((travel_speed, travel_speed_z), travel_jerk, travel_acceleration)) = saved.filter(|_| do_slowdown_by_height) {
            self.m_writer.update_config(|config| {
                config.travel_speed = travel_speed;
                config.travel_speed_z = travel_speed_z;
            });
            self.m_writer.set_travel_acceleration(&travel_acceleration);
            if !self.is_bbl_printer() {
                self.m_config.set_key_value("travel_jerk", Box::new(ConfigOptionFloat::with_value(travel_jerk)));
            }
        }

        // if needed, write the gcode_label_objects_end then gcode_label_objects_start
        // should be already done by travel_to, but just in case
        self.m_writer.add_object_change_labels(&mut gcode);

        // compensate retraction
        gcode += &self.unretract(0., true);
        if !self.m_calib_config.empty() {
            self.m_config.apply(&self.m_calib_config, false);
        }

        // adjust acceleration
        if self.m_config.float_at("default_acceleration", nozzle_idx) > 0. {
            let mut acceleration = self.path_acceleration(path, nozzle_idx);
            if do_slowdown_by_height {
                acceleration = cpp_min(acceleration, desired_max_acc);
            }
            self.m_writer.set_acceleration((acceleration + 0.5).floor() as u32);

            // GCode.cpp 7568-7572 (pin 7aff212). Below 10000 mm/s^2 these sparse infill patterns stay quiet enough.
            if crate::pin_7aff212!("GCODE") && path.role == ExtrusionRole::InternalInfill && acceleration >= 10000.0 - EPSILON {
                let pattern = self.m_config.int("sparse_infill_pattern");
                use crate::print_config::enums::InfillPattern;
                if pattern == InfillPattern::Ip3DHoneycomb as i32 || pattern == InfillPattern::IpHoneycomb as i32 || pattern == InfillPattern::IpGyroid as i32
                {
                    self.m_has_high_accel_noise_infill = true;
                }
            }
        }

        if self.m_config.float("default_jerk") > 0. && !self.is_bbl_printer() {
            let mut jerk = self.path_jerk(path);
            if do_slowdown_by_height {
                jerk = cpp_min(jerk, desired_max_speed);
            }
            gcode += &self.m_writer.set_jerk_xy(jerk);
        }
        // calculate extrusion length per distance unit
        let print_flow_ratio = self.m_config.float("print_flow_ratio");
        let mut mm3_per_mm = path.mm3_per_mm * print_flow_ratio;
        if path.role == ExtrusionRole::TopSolidInfill {
            mm3_per_mm *= self.m_config.float_at("top_solid_infill_flow_ratio", nozzle_idx);
        } else if self.path_touches_bed(path) {
            mm3_per_mm *= self.m_config.float("initial_layer_flow_ratio");
        }

        let mut effective_height = height;
        if self.m_sub_layer_flow_ratio > 0. {
            mm3_per_mm *= self.m_sub_layer_flow_ratio;
            effective_height = self.m_sub_layer_height as f32;
        }

        let e_per_mm = self.m_writer.filament().ok_or("_extrude: no filament")?.e_per_mm3() * mm3_per_mm;

        // set speed
        if speed == -1. {
            // not set speed, calc it
            speed = self.speed_by_role(path, use_seperate_speed, nozzle_idx, filament_idx)?;
        } else if speed > EPSILON && is_perimeter(path.role) {
            // for perimeter, use the min speed of small_perimeter_speed and path_role speed
            speed = cpp_min(speed, self.speed_by_role(path, use_seperate_speed, nozzle_idx, filament_idx)?);
        } // otherwise, keep previous speed in other conditions

        // BBS: if not set the speed, then use the filament_max_volumetric_speed directly
        let mut filament_max_volumetric_speed = self.m_config.float_at("filament_max_volumetric_speed", filament_idx);
        if self.m_config.bool_at("filament_adaptive_volumetric_speed", filament_idx) {
            let coefficients = self.m_config.string_at("volumetric_speed_coefficients", filament_idx);
            let fitted_value = self.calc_max_volumetric_speed(height as f64, width as f64, coefficients);
            filament_max_volumetric_speed = cpp_min(filament_max_volumetric_speed, fitted_value);
        }

        // In flow rate calibration mode, exclude only print_flow_ratio from the volumetric speed cap so that speed
        // stays constant across calibration objects, while keeping other flow corrections effective for speed limiting.
        let is_flow_calib = self.print().m_calib_params.as_ref().is_some_and(|params| params.mode == CalibMode::FlowRate);
        let mm3_per_mm_for_speed = if is_flow_calib && print_flow_ratio > 0. { mm3_per_mm / print_flow_ratio } else { mm3_per_mm };

        if speed == 0. {
            speed = filament_max_volumetric_speed / if mm3_per_mm_for_speed > 0. { mm3_per_mm_for_speed } else { path.mm3_per_mm };
        }
        // BBS: for solid infill of initial layer, speed can be higher as long as wall lines have be attached
        if self.path_touches_bed(path) && path.role != ExtrusionRole::BottomSurface {
            speed = self.m_config.float_at("initial_layer_speed", nozzle_idx);
        }
        if filament_max_volumetric_speed > 0. {
            // cap speed with max_volumetric_speed anyway (even if user is not using autospeed)
            speed = cpp_min(speed, filament_max_volumetric_speed / mm3_per_mm_for_speed);
        }
        // GCode.cpp 7754-7765 (pin 7aff212). Several nozzle diameters: a support layer lower than the least layer
        // height of the nozzle that prints it is slowed down by its height over the nozzle's default layer height,
        // to 10 mm/s at the least.
        if crate::extrusion_entity::is_support(path.role)
            && path.role != ExtrusionRole::SupportIroning
            && (filament_id as usize) < self.m_multi_diameter_nozzles.len()
        {
            let nozzle = self.m_multi_diameter_nozzles[filament_id as usize];
            if path.height < crate::adaptive_layer_merge::adaptive_layer_height_range(nozzle).min_height - EPSILON {
                let base_speed = if path.role == ExtrusionRole::SupportMaterial {
                    self.m_config.float_at("support_speed", nozzle_idx)
                } else if path.role == ExtrusionRole::SupportMaterialInterface {
                    self.m_config.float_at("support_interface_speed", nozzle_idx)
                } else if self.m_config.bool_at("override_process_overhang_speed", filament_idx) {
                    self.m_config.float_at("filament_bridge_speed", filament_idx)
                } else {
                    self.m_config.float_at("bridge_speed", nozzle_idx)
                };
                speed = cpp_min(speed, crate::libslic3r::cpp_max(10., base_speed * path.height / (0.5 * nozzle)));
            }
        }

        if do_slowdown_by_height {
            speed = cpp_min(speed, desired_max_speed);
        }
        let f = speed * 60.; // convert mm/sec to mm/min

        // extrude arc or line
        if self.m_enable_extrusion_role_markers && path.role != self.m_last_extrusion_role {
            self.m_last_extrusion_role = path.role;
            gcode += &format!(";_EXTRUSION_ROLE:{}\n", self.m_last_extrusion_role as i32);
        }

        // adds processor tags and updates processor tracking data
        // PrusaMultiMaterial::Writer may generate GCodeProcessor::Height_Tag lines without updating m_last_height
        // so, if the last role was erWipeTower we force export of GCodeProcessor::Height_Tag lines
        let last_was_wipe_tower = self.m_last_processor_extrusion_role == ExtrusionRole::WipeTower;

        if use_seperate_speed {
            gcode += "; Slow Down Start\n";
        }

        // Ironing extrusions mark and command
        let is_ironing = path.role == ExtrusionRole::SupportIroning || path.role == ExtrusionRole::Ironing;
        if is_ironing {
            gcode += "M1031 S1 ;IRONING_EXTRUSIONS_START\n";
        }

        if path.role != self.m_last_processor_extrusion_role {
            self.m_last_processor_extrusion_role = path.role;
            gcode += &format!(";{}{}\n", reserved_tag(ETags::Role), role_to_string(path.role));
        }

        if last_was_wipe_tower || self.m_last_width != width {
            self.m_last_width = width;
            gcode += &format!(";{}{}\n", reserved_tag(ETags::Width), format_g(width as f64, 6));
        }

        if last_was_wipe_tower || ((self.m_last_height - effective_height).abs() as f64) > EPSILON {
            self.m_last_height = effective_height;
            gcode += &format!(";{}{}\n", reserved_tag(ETags::Height), format_g(effective_height as f64, 6));
        }

        let mut comment = String::new();
        let mut cooling_extrude = false;
        let overhang_fan = self.m_enable_cooling_markers && self.overhang_fan_runs(path, filament_idx);
        if self.m_enable_cooling_markers {
            // Ironing fan: end marker when switching away from ironing
            if path.role != ExtrusionRole::Ironing && self.m_is_ironing_fan_on {
                gcode += ";_IRONING_FAN_END\n";
                self.m_is_ironing_fan_on = false;
            }
            if overhang_fan {
                gcode += ";_OVERHANG_FAN_START\n";
            }
            // Ironing fan speed control: output marker when entering ironing and ironing_fan_speed is enabled
            let extruder_id = self.current_extruder_id();
            if path.role == ExtrusionRole::Ironing && self.m_config.int_at("ironing_fan_speed", extruder_id) >= 0 && !self.m_is_ironing_fan_on {
                gcode += ";_IRONING_FAN_START\n";
                self.m_is_ironing_fan_on = true;
            }

            let overhang_boundary_for_cooling = self.m_config.int_at("overhang_threshold_participating_cooling", extruder_id);
            if !is_bridge(path.role) && path.get_overhang_degree() <= overhang_boundary_for_cooling {
                cooling_extrude = true;
                comment += ";_EXTRUDE_SET_SPEED";
            }

            if path.role == ExtrusionRole::ExternalPerimeter {
                comment += ";_EXTERNAL_PERIMETER";
            }
        }

        // F is mm per minute.
        gcode += &self.m_writer.set_speed(f, "", &comment);

        {
            let comment = if FULL_GCODE_COMMENT { description } else { "" };
            let no_extrusion = path.is_force_no_extrusion();
            // BBS: use G1 if not enable arc fitting or has no arc fitting result or in spiral_mode mode
            // Attention: G2 and G3 is not supported in spiral_mode mode
            // GCode.cpp 7900-7901 (pin 7aff212): a support path is written with its arcs whether or not
            // enable_arc_fitting is set.
            if (!self.m_config.boolean("enable_arc_fitting") && !(crate::pin_7aff212!("GCODE") && crate::extrusion_entity::is_support(path.role)))
                || path.polyline.fitting_result.is_empty()
                || self.m_config.boolean("spiral_mode")
                || sloped.is_some()
            {
                let mut path_length = 0.;
                let total_length = if sloped.is_none() { 0. } else { path.polyline.length() * scaling_factor() };
                for points in path.polyline.points.windows(2) {
                    let line = Line::new(points[0], points[1]);
                    let line_length = line.length() * scaling_factor();
                    // BBS: extursion cmd should E0 on cmd line
                    if line_length < EPSILON {
                        continue;
                    }
                    path_length += line_length;
                    let dest2d = self.point_to_gcode(&line.b);
                    let d_e = e_per_mm * line_length;
                    if let Some(sloped) = sloped {
                        // Sloped extrusion
                        let slope = sloped.interpolate(path_length / total_length);
                        let dest3d = Vec3d::new(dest2d.x, dest2d.y, get_sloped_z(slope.z_ratio));
                        // BBS: todo, should use small e at start to get good seam
                        gcode += &self.m_writer.extrude_to_xyz(dest3d, d_e * slope.e_ratio, "", false);
                    } else {
                        gcode += &self.m_writer.extrude_to_xy(dest2d, d_e, comment, no_extrusion);
                    }
                    self.check_and_insert_timelapse(&mut gcode, line.b)?;
                }
            } else {
                // BBS: start to generate gcode from arc fitting data which includes line and arc
                for fitting in &path.polyline.fitting_result {
                    match fitting.path_type {
                        EMovePathType::LinearMove => {
                            for point_index in fitting.start_point_index + 1..fitting.end_point_index + 1 {
                                let line = Line::new(path.polyline.points[point_index - 1], path.polyline.points[point_index]);
                                let line_length = line.length() * scaling_factor();
                                // BBS: extursion cmd should E0 on cmd line
                                if line_length < EPSILON {
                                    continue;
                                }
                                let dest = self.point_to_gcode(&line.b);
                                gcode += &self.m_writer.extrude_to_xy(dest, e_per_mm * line_length, comment, no_extrusion);
                                self.check_and_insert_timelapse(&mut gcode, line.b)?;
                            }
                        }
                        EMovePathType::ArcMoveCw | EMovePathType::ArcMoveCcw => {
                            let arc = &fitting.arc_data;
                            let arc_length = arc.length * scaling_factor();
                            // BBS: extursion cmd should E0 on cmd line
                            if arc_length < EPSILON {
                                continue;
                            }
                            let (center, start) = (self.point_to_gcode(&arc.circle.center), self.point_to_gcode(&arc.start_point));
                            let center_offset = Vec2d::new(center.x - start.x, center.y - start.y);
                            let end = self.point_to_gcode(&arc.end_point);
                            let is_ccw = arc.direction == ArcDirection::CounterClockwise;
                            gcode += &self.m_writer.extrude_arc_to_xy(end, center_offset, e_per_mm * arc_length, is_ccw, comment, no_extrusion);
                            self.check_and_insert_timelapse(&mut gcode, arc.end_point)?;
                        }
                        // BBS: should never happen that a empty path_type has been stored
                        _ => {}
                    }
                }
            }
        }
        // Ironing extrusions mark and command
        if is_ironing {
            gcode += "M1031 S0 ;IRONING_EXTRUSIONS_END\n";
        }

        if self.m_enable_cooling_markers {
            if cooling_extrude {
                gcode += ";_EXTRUDE_END\n";
            }
            // Ironing fan speed control: output end marker when leaving ironing
            if path.role == ExtrusionRole::Ironing && self.m_is_ironing_fan_on {
                gcode += ";_IRONING_FAN_END\n";
                self.m_is_ironing_fan_on = false;
            }
            if overhang_fan {
                gcode += ";_OVERHANG_FAN_END\n";
            }
        }

        if use_seperate_speed {
            gcode += "; Slow Down End\n";
        }

        self.set_last_pos(path.last_point());
        Ok(gcode)
    }
}
