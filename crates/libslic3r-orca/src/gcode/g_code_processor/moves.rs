//! The moves of the G-code (GCodeProcessor.cpp:5281-6490): what a line extrudes, the blocks the planner gets for it, and an
//! arc as the chords the firmware splits it into.

use super::kinematics::{max_allowable_speed, State, TimeBlock, TimeMachine, PLANNER_QUEUE_SIZE, PLANNER_REFRESH_THRESHOLD};
use super::limits::{dot4, Limits};
use super::*;
use crate::g_code_writer::arc_discretization_steps;
use crate::gcode::exclusion_volume_path_check::{ExclusionVolumeMotionType, MotionEnd, MotionSource};
use libslic3r::fill::fill_rectilinear::sin_cos_f32;

/// `enum class G1DiscretizationOrigin`: whether a move is a line's own or a chord of an arc.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum G1DiscretizationOrigin {
    G1,
    G2G3,
}

/// Orca: Bambu Lab firmware runs a G2/G3 as one smooth arc. While process_G2_G3() times such an arc as
/// chords, this describes it, so the chords take the arc's own speed limit and neither meet each other
/// nor the moves around the arc at jerk limited corners.
#[derive(Clone, Copy)]
pub(super) struct SmoothArc {
    /// mm
    radius: f32,
    start_tangent: [f32; 3],
    end_tangent: [f32; 3],
    first_chord: bool,
    last_chord: bool,
}

/// What the time estimate reads of a move.
struct PlannedMove {
    move_type: EMoveType,
    delta_pos: AxisCoords,
    /// The place of the stored move, 0 for a virtual one (`VG1`), which is not stored.
    move_id: usize,
    remaining_internal_g1_lines: u32,
    /// Whether the move is a virtual one: it is planned as Marlin does it on every firmware.
    is_virtual: bool,
}

impl PlannedMove {
    fn is_extrusion_only_move(&self) -> bool {
        self.delta_pos[X] == 0.0 && self.delta_pos[Y] == 0.0 && self.delta_pos[Z] == 0.0 && self.delta_pos[E] != 0.0
    }
}

/// `x² + y² + z²` of a move, in doubles
fn squared_xyz_length(delta_pos: &AxisCoords) -> f64 {
    sqr_f64(delta_pos[X]) + sqr_f64(delta_pos[Y]) + sqr_f64(delta_pos[Z])
}

/// The function `move_length` of `process_G1` and `process_VG1`
fn move_length(delta_pos: &AxisCoords) -> f32 {
    let sq_xyz_length = squared_xyz_length(delta_pos) as f32;
    if sq_xyz_length > 0.0 {
        sq_xyz_length.sqrt()
    } else {
        delta_pos[E].abs() as f32
    }
}

impl GCodeProcessor {
    /// The first lines of `process_G1`, `process_VG1` and the tag of the external purge.
    pub(super) fn area_filament_cross_section(&self) -> f32 {
        PI as f32 * sqr(self.filament_radius())
    }

    fn filament_radius(&self) -> f32 {
        let diameters = &self.m_result.filament_diameters;
        0.5 * diameters.get(self.filament_id()).or(diameters.last()).copied().unwrap_or_default()
    }

    /// The function `move_type` of `process_G1` and `process_VG1`
    fn move_type(&self, delta_pos: &AxisCoords) -> EMoveType {
        let has_xy = delta_pos[X] != 0.0 || delta_pos[Y] != 0.0;
        let has_z = delta_pos[Z] != 0.0;
        if self.m_wiping {
            EMoveType::Wipe
        } else if delta_pos[E] < 0.0 {
            if has_xy || has_z {
                EMoveType::Travel
            } else {
                EMoveType::Retract
            }
        } else if delta_pos[E] > 0.0 {
            if has_xy {
                EMoveType::Extrude
            } else if has_z {
                EMoveType::Travel
            } else {
                EMoveType::Unretract
            }
        } else if has_xy || has_z {
            EMoveType::Travel
        } else {
            EMoveType::Noop
        }
    }

    /// `extract_absolute_position_on_axis` (GCodeProcessor.cpp:5329-5343 and 8418-8434)
    fn extract_absolute_position_on_axis(&self, a: usize, value: Option<f64>) -> f64 {
        let Some(value) = value else { return self.m_start_position[a] };
        let mut is_relative = self.m_global_positioning_type == EPositioningType::Relative;
        if a == E {
            is_relative |= self.m_e_local_positioning_type == EPositioningType::Relative;
        }
        let ret = value * self.lengths_scale_factor() as f64;
        if is_relative {
            self.m_start_position[a] + ret
        } else {
            self.m_origin[a] + ret
        }
    }

    pub(super) fn lengths_scale_factor(&self) -> f32 {
        if self.m_units == EUnits::Inches {
            INCHES_TO_MM
        } else {
            1.0
        }
    }

    /// GCodeProcessor.cpp:5282-5301
    pub(super) fn process_g1(&mut self, line: &GCodeLine) {
        // Preserve decimal coordinates for short segments without parsing twice.
        let klipper = self.m_flavor == GCodeFlavor::GcfKlipper;
        let value = |axis: Axis| line.has(axis).then(|| if klipper { line.precise_value(axis) } else { line.value(axis) as f64 });
        self.process_g1_axes(AXES.map(value), value(Axis::F), G1DiscretizationOrigin::G1, None);
    }

    /// GCodeProcessor.cpp:5258-5280 `update_position_known_from_move`: an absolute move tells where the axes are that it names.
    fn update_position_known_from_move(&mut self, has_axis: [bool; 3]) {
        if self.m_global_positioning_type != EPositioningType::Absolute {
            return;
        }
        for axis in (X..=Z).filter(|&axis| has_axis[axis]) {
            self.m_axis_position_known[axis] = self.m_axis_origin_known[axis];
        }
    }

    /// GCodeProcessor.cpp:5377-5411: whether the move goes through a volume that a nozzle must not enter.
    fn check_exclusion_volumes(&mut self, move_type: EMoveType, start_axis_known: [bool; 3]) {
        if self.m_processing_homing_move {
            return;
        }
        let motion_type = match move_type {
            EMoveType::Travel => ExclusionVolumeMotionType::Travel,
            EMoveType::Extrude | EMoveType::Wipe => ExclusionVolumeMotionType::Extrude,
            EMoveType::Retract | EMoveType::Unretract => ExclusionVolumeMotionType::Other,
            _ => return,
        };
        let end = |position: &AxisCoords, known: [bool; 3]| MotionEnd {
            position: Vec3d::new(position[X], position[Y], position[Z]),
            xy_known: known[X] && known[Y],
            z_known: known[Z],
        };
        self.m_exclusion_volume_path_checker.check_motion(
            end(&self.m_start_position, start_axis_known),
            end(&self.m_end_position, self.m_axis_position_known),
            MotionSource {
                extruder_id: self.m_extruder_id.map_or(-1, i32::from),
                motion_type,
                move_type,
                gcode_id: self.m_line_id,
                move_id: self.m_result.moves.len(),
            },
        );
    }

    /// GCodeProcessor.cpp:5303-5844
    pub(super) fn process_g1_axes(
        &mut self,
        axes: [Option<f64>; 4],
        feedrate: Option<f64>,
        origin: G1DiscretizationOrigin,
        remaining_internal_g1_lines: Option<u32>,
    ) {
        let start_axis_known = self.m_axis_position_known;
        self.m_g1_line_id = self.m_g1_line_id.wrapping_add(1);

        // enable processing of lines M201/M203/M204/M205
        self.m_time_processor.machine_envelope_processing_enabled = true;

        // updates axes positions from line
        for (a, value) in axes.into_iter().enumerate() {
            self.m_end_position[a] = self.extract_absolute_position_on_axis(a, value);
        }
        if origin == G1DiscretizationOrigin::G1 {
            self.update_position_known_from_move([axes[X], axes[Y], axes[Z]].map(|value| value.is_some()));
        }

        // updates feedrate from line, if present
        if let Some(feedrate) = feedrate {
            self.m_feedrate = (feedrate * MMMIN_TO_MMSEC as f64) as f32;
        }

        // calculates movement deltas; no displacement, return
        let Some(delta_pos) = self.delta_pos() else { return };

        let move_type = self.move_type(&delta_pos);
        self.check_exclusion_volumes(move_type, start_axis_known);
        self.process_volume(move_type, delta_pos[E]);
        if move_type == EMoveType::Extrude {
            let delta_xyz = squared_xyz_length(&delta_pos).sqrt() as f32;
            self.process_extrusion(delta_pos[E], delta_xyz, origin);
        } else if move_type == EMoveType::Unretract && self.m_flushing {
            self.process_flush(delta_pos[E]);
        }

        // time estimate section
        self.plan_move(&PlannedMove {
            move_type,
            delta_pos,
            move_id: self.m_result.moves.len(),
            remaining_internal_g1_lines: remaining_internal_g1_lines.unwrap_or(0),
            is_virtual: false,
        });
        let machine = &self.m_time_processor.machines[NORMAL];
        let refresh = if self.m_flavor == GCodeFlavor::GcfKlipper {
            machine.klipper_junction_flush <= 0.0
        } else {
            machine.blocks.len() > PLANNER_REFRESH_THRESHOLD
        };
        if refresh {
            self.calculate_time(PLANNER_QUEUE_SIZE, 0.0, EMoveType::Noop, false);
        }

        self.process_seams(move_type);

        if move_type == EMoveType::Extrude {
            let volume = (self.area_filament_cross_section() as f64 * delta_pos[E]) as f32;
            self.add_object_mass(volume);
        } else if move_type == EMoveType::Travel {
            // GCodeProcessor.cpp:7745-7748
            self.m_result.total_travel_distance += squared_xyz_length(&delta_pos).sqrt() as f32;
        }

        // store move
        self.store_move_vertex(move_type);
    }

    /// The movement of the line just read, none when there is none.
    fn delta_pos(&self) -> Option<AxisCoords> {
        let delta_pos: AxisCoords = std::array::from_fn(|a| self.m_end_position[a] - self.m_start_position[a]);
        delta_pos.iter().any(|delta| delta.abs() as f32 > 0.0).then_some(delta_pos)
    }

    /// GCodeProcessor.cpp:5419-5442: the volume the line takes from the filament.
    fn process_volume(&mut self, move_type: EMoveType, delta_e: f64) {
        let area_filament_cross_section = self.area_filament_cross_section() as f64;
        let volume_extruded_filament = area_filament_cross_section * delta_e;
        let accounted_volume = if self.m_track_retracted_filament {
            if self.m_flushing || delta_e == 0.0 {
                0.0
            } else {
                let filament_id = self.filament_id();
                self.m_used_filaments.apply_retraction_tracking(
                    volume_extruded_filament,
                    filament_id,
                    area_filament_cross_section * self.m_parking_position as f64,
                    area_filament_cross_section * self.m_extra_loading_move as f64,
                )
            }
        } else if move_type == EMoveType::Extrude {
            volume_extruded_filament
        } else {
            0.0
        };

        if accounted_volume > 0.0 {
            use ExtrusionRole::{SupportMaterial, SupportMaterialInterface, SupportTransition, WipeTower};
            match self.m_extrusion_role {
                SupportMaterial | SupportMaterialInterface | SupportTransition => self.m_used_filaments.increase_support_caches(accounted_volume),
                WipeTower => self.m_used_filaments.increase_wipe_tower_caches(accounted_volume),
                _ => self.m_used_filaments.increase_model_caches(accounted_volume),
            }
        }
    }

    /// GCodeProcessor.cpp:5444-5498: the cross section of an extrusion of the length `delta_xyz`.
    fn process_extrusion(&mut self, delta_e: f64, delta_xyz: f32, origin: G1DiscretizationOrigin) {
        use ExtrusionRole::{BridgeInfill, ExternalPerimeter, InternalBridgeInfill, None};
        // volume extruded filament / tool displacement = area toolpath cross section
        self.m_mm3_per_mm = (self.area_filament_cross_section() as f64 * delta_e) as f32 / delta_xyz;

        let z = self.m_end_position[Z];
        if self.m_forced_height > 0.0 {
            self.m_height = self.m_forced_height;
        } else if origin == G1DiscretizationOrigin::G1 && z > self.m_extruded_last_z as f64 + EPSILON {
            self.m_height = (z - self.m_extruded_last_z as f64) as f32;
        }

        if self.m_height == 0.0 {
            self.m_height = DEFAULT_TOOLPATH_HEIGHT;
        }

        if self.m_end_position[Z] == 0.0 {
            self.m_end_position[Z] = self.m_height as f64;
        }

        if origin == G1DiscretizationOrigin::G1 {
            self.m_extruded_last_z = self.m_end_position[Z] as f32;
        }
        // The queued blocks of the moves after the erased one follow them down the list.
        if let Some(erased) = self.m_options_z_corrector.update(&mut self.m_result, self.m_height) {
            let blocks = self.m_time_processor.machines.iter_mut().flat_map(|machine| &mut machine.blocks);
            for block in blocks.filter(|block| block.move_id > erased) {
                block.move_id -= 1;
            }
        }

        let filament_radius = self.filament_radius();
        let rectangle = (delta_xyz * self.m_height) as f64;
        self.m_width = if self.m_forced_width > 0.0 {
            self.m_forced_width
        } else if self.m_extrusion_role == ExternalPerimeter {
            // cross section: rectangle
            (delta_e * ((PI * sqr(1.05 * filament_radius) as f64) as f32) as f64 / rectangle) as f32
        } else if matches!(self.m_extrusion_role, BridgeInfill | InternalBridgeInfill | None) {
            // cross section: circle
            let filament_diameter = self.m_result.filament_diameters[self.filament_id()];
            (filament_diameter as f64 * (delta_e / delta_xyz as f64).sqrt()) as f32
        } else {
            // cross section: rectangle + 2 semicircles
            (delta_e * ((PI * sqr(filament_radius) as f64) as f32) as f64 / rectangle + ((1.0 - 0.25 * PI) as f32 * self.m_height) as f64) as f32
        };

        if self.m_width == 0.0 {
            self.m_width = DEFAULT_TOOLPATH_WIDTH;
        }

        // clamp width to avoid artifacts which may arise from wrong values of m_height
        self.m_width = self.m_width.min((4.0 * self.m_height).max(2.0));
    }

    /// GCodeProcessor.cpp:5499-5513 and 5913-5927: what the filament before leaves in the nozzle goes first.
    fn process_flush(&mut self, delta_e: f64) {
        let volume_flushed_filament = (self.area_filament_cross_section() as f64 * delta_e) as f32;
        let (filament_id, last_filament_id) = (self.filament_id(), self.last_filament_id());
        let extruder_id = self.extruder_id();
        let remaining_volume = &mut self.m_remaining_volume[extruder_id];
        if *remaining_volume > volume_flushed_filament {
            self.m_used_filaments.update_flush_per_filament(last_filament_id, volume_flushed_filament);
            *remaining_volume -= volume_flushed_filament;
        } else {
            self.m_used_filaments.update_flush_per_filament(last_filament_id, *remaining_volume);
            self.m_used_filaments.update_flush_per_filament(filament_id, volume_flushed_filament - *remaining_volume);
            *remaining_volume = 0.0;
        }
    }

    /// GCodeProcessor.cpp:5846-6174: a move of the printer's own that no line of the G-code makes; it is not stored.
    pub(super) fn process_vg1(&mut self, line: &GCodeLine) {
        self.m_g1_line_id = self.m_g1_line_id.wrapping_add(1);

        // enable processing of lines M201/M203/M204/M205
        self.m_time_processor.machine_envelope_processing_enabled = true;

        // updates axes positions from line; these are products of floats
        let lengths_scale_factor = self.lengths_scale_factor();
        for (a, axis) in AXES.into_iter().enumerate() {
            let is_relative = self.m_global_positioning_type == EPositioningType::Relative
                || a == E && self.m_e_local_positioning_type == EPositioningType::Relative;
            self.m_end_position[a] = if line.has(axis) {
                let ret = (line.value(axis) * lengths_scale_factor) as f64;
                ret + if is_relative { self.m_start_position[a] } else { self.m_origin[a] }
            } else {
                self.m_start_position[a]
            };
        }

        // updates feedrate from line, if present
        if line.has_f() {
            self.m_feedrate = line.f() * MMMIN_TO_MMSEC;
        }

        // calculates movement deltas; no displacement, return
        let Some(delta_pos) = self.delta_pos() else { return };

        let move_type = self.move_type(&delta_pos);
        // BBS: now we only support virtual flush
        if move_type == EMoveType::Unretract && self.m_virtual_flushing {
            self.process_flush(delta_pos[E]);
        }

        // time estimate section; do not save the move
        self.plan_move(&PlannedMove { move_type, delta_pos, move_id: 0, remaining_internal_g1_lines: 0, is_virtual: true });
    }

    /// The time estimate section of `process_G1` (GCodeProcessor.cpp:5516-5788) and `process_VG1` (5932-6170).
    fn plan_move(&mut self, planned: &PlannedMove) {
        let PlannedMove { move_type, delta_pos, .. } = *planned;
        let distance = move_length(&delta_pos);
        let inv_distance = 1.0 / distance;
        let is_extrusion_only_move = planned.is_extrusion_only_move();
        let klipper = self.m_flavor == GCodeFlavor::GcfKlipper && !planned.is_virtual;
        let smooth_arc = self.m_smooth_arc.filter(|_| !planned.is_virtual);
        let direction = [delta_pos[X] as f32, delta_pos[Y] as f32, delta_pos[Z] as f32];

        for mode in 0..ETimeMode::COUNT {
            let TimeProcessor { machine_limits, machine_max_junction_deviation, machines, .. } = &mut self.m_time_processor;
            let machine = &mut machines[mode];
            if !machine.enabled {
                continue;
            }
            let limits = Limits {
                machine_limits,
                junction_deviation: machine_max_junction_deviation,
                flavor: self.m_flavor,
                mode,
                machine_idx: self.m_machine_config_idx,
                acceleration: machine.acceleration,
            };

            let curr = &mut machine.curr;
            let prev = &machine.prev;

            curr.feedrate =
                if delta_pos[E] == 0.0 { limits.minimum_travel_feedrate(self.m_feedrate) } else { limits.minimum_feedrate(self.m_feedrate) };

            // BBS: calculeta enter and exit direction
            curr.enter_direction = direction;
            if !is_extrusion_only_move {
                let length = norm(direction);
                curr.enter_direction = direction.map(|v| v / length);
            }
            curr.exit_direction = curr.enter_direction;
            // Orca: a smooth arc meets the moves around it along its tangents, not along its end chords.
            if let Some(arc) = smooth_arc {
                if arc.first_chord {
                    curr.enter_direction = arc.start_tangent;
                }
                if arc.last_chord {
                    curr.exit_direction = arc.end_tangent;
                }
            }
            curr.jd_unit_vec = normalized4(delta_pos.map(|delta| delta as f32));

            let mut block = TimeBlock {
                move_type,
                skippable_type: self.m_skippable_type,
                // BBS: don't calculate travel time into extrusion path, except travel inside start and end gcode.
                role: if move_type != EMoveType::Travel || self.m_extrusion_role == ExtrusionRole::Custom {
                    self.m_extrusion_role
                } else {
                    ExtrusionRole::None
                },
                distance,
                g1_line_id: self.m_g1_line_id,
                move_id: planned.move_id,
                remaining_internal_g1_lines: planned.remaining_internal_g1_lines,
                layer_id: self.m_layer_id.max(1),
                prepare_stage: self.m_processing_start_custom_gcode,
                ..Default::default()
            };

            // BBS: limite the cruise according to centripetal acceleration
            // Orca: a smooth arc takes its own radius. The estimate below would read the turn from the previous
            // move into the arc's first chord as its curvature.
            if let Some(arc) = smooth_arc {
                curr.feedrate = curr.feedrate.min((machine.acceleration * arc.radius).sqrt());
            } else if !klipper {
                if let Some(max_feedrate) = max_centripetal_feedrate(prev, curr, &delta_pos, machine.acceleration) {
                    curr.feedrate = curr.feedrate.min(max_feedrate);
                }
            }

            if klipper && !is_extrusion_only_move {
                let max_velocity = limits.axis_max_feedrate(X);
                if max_velocity > 0.0 {
                    curr.feedrate = curr.feedrate.min(max_velocity);
                }
            }
            // Klipper applies E limits to retractions and moves without XY motion,
            // not to positive extrusion along a printing path.
            let limit_extruder = !klipper || delta_pos[E] < 0.0 || (delta_pos[X] == 0.0 && delta_pos[Y] == 0.0);
            // calculates block cruise feedrate
            let mut min_feedrate_factor = 1.0f32;
            for a in X..=E {
                curr.axis_feedrate[a] = curr.feedrate as f64 * delta_pos[a] * inv_distance as f64;
                if a == E {
                    curr.axis_feedrate[a] *= machine.extrude_factor_override_percentage as f64;
                }

                curr.abs_axis_feedrate[a] = curr.axis_feedrate[a].abs();
                if curr.abs_axis_feedrate[a] != 0.0 && (a != E || limit_extruder) && (!klipper || a == Z || a == E) {
                    let axis_max_feedrate = limits.axis_max_feedrate(a);
                    if axis_max_feedrate != 0.0 {
                        min_feedrate_factor = min_feedrate_factor.min((axis_max_feedrate as f64 / curr.abs_axis_feedrate[a]) as f32);
                    }
                }
            }
            // BBS: update curr.feedrate
            curr.feedrate *= min_feedrate_factor;
            block.feedrate_profile.cruise = curr.feedrate;

            if min_feedrate_factor < 1.0 {
                for a in X..=E {
                    curr.axis_feedrate[a] *= min_feedrate_factor as f64;
                    curr.abs_axis_feedrate[a] *= min_feedrate_factor as f64;
                }
            }

            // calculates block acceleration
            let mut acceleration = if klipper {
                // Klipper's max_extrude_only_accel. machine_max_acceleration_e is optional and some
                // shipped profiles leave it at 0, so keep the non-zero retract fallback.
                match limits.axis_max_acceleration(E) {
                    _ if !is_extrusion_only_move => machine.acceleration,
                    max if max <= 0.0 => machine.retract_acceleration,
                    max => max,
                }
            } else if move_type == EMoveType::Travel {
                machine.travel_acceleration
            } else if is_extrusion_only_move {
                machine.retract_acceleration
            } else {
                machine.acceleration
            };

            // BBS
            for a in X..=E {
                if (a == E && !limit_extruder) || (klipper && (a == X || a == Y)) {
                    continue;
                }
                let axis_max_acceleration = limits.axis_max_acceleration(a) as f64;
                // An unset (0) limit means "no limit", as in the feedrate loop above. Only the Klipper
                // planner divides by the block acceleration, so leave the Marlin path as it was.
                if klipper && axis_max_acceleration <= 0.0 {
                    continue;
                }
                if acceleration as f64 * delta_pos[a].abs() * inv_distance as f64 > axis_max_acceleration {
                    acceleration = (axis_max_acceleration / (delta_pos[a].abs() * inv_distance as f64)) as f32;
                }
            }

            block.acceleration = acceleration;
            if klipper {
                block.junction_deviation = limits.get_junction_deviation();
                let cruise_acceleration = if machine.requested_accel_to_decel >= 0.0 {
                    machine.acceleration.min(machine.requested_accel_to_decel)
                } else {
                    machine.acceleration * (1.0 - machine.minimum_cruise_ratio)
                };
                block.mcr_delta_v2 = 2.0 * distance * acceleration.min(cruise_acceleration);
            }

            plan_block(machine, &limits, block, smooth_arc.is_some_and(|arc| !arc.first_chord), klipper);
        }
    }

    /// GCodeProcessor.cpp:5790-5836: where the outer walls begin and end.
    fn process_seams(&mut self, move_type: EMoveType) {
        // BBS: m_result.moves.back().position has plate offset, must minus plate offset before calculate the real seam position
        let new_pos = |this: &Self| {
            let plate_offset = [this.m_x_offset as f32, this.m_y_offset as f32, 0.0];
            let position = this.m_result.moves.last().map_or([0.0; 3], |m| m.position);
            sub(sub(position, this.m_extruder_offsets[this.filament_id()]), plate_offset)
        };
        let extrudes_outer_wall = move_type == EMoveType::Extrude && self.m_extrusion_role == ExtrusionRole::ExternalPerimeter;

        if self.m_seams_detector.is_active() {
            let first_vertex = self.m_seams_detector.get_first_vertex();
            // check for seam starting vertex
            if extrudes_outer_wall {
                let new_pos = new_pos(self);
                match first_vertex {
                    None => self.m_seams_detector.set_first_vertex(new_pos),
                    // We may have sloped loop, drop any previous start pos if we have z increment
                    Some(first_vertex) if self.m_detect_layer_based_on_tag && new_pos[2] > first_vertex[2] => {
                        self.m_seams_detector.set_first_vertex(new_pos)
                    }
                    Some(_) => {}
                }
            }
            // check for seam ending vertex and store the resulting move
            else if let Some(first_vertex) = first_vertex {
                if move_type == EMoveType::Extrude && self.m_extrusion_role == ExtrusionRole::OverhangPerimeter {
                    return;
                }
                let curr_pos = [self.m_end_position[X] as f32, self.m_end_position[Y] as f32, self.m_end_position[Z] as f32];
                let new_pos = new_pos(self);

                // the threshold value = 0.0625f == 0.25 * 0.25 is arbitrary, we may find some smarter condition later
                if squared_norm(sub(new_pos, first_vertex)) < 0.0625 {
                    let middle = add(new_pos, first_vertex).map(|v| 0.5 * v);
                    self.set_end_position([middle[0], middle[1], middle[2] + self.m_z_offset]);
                    self.store_move_vertex(EMoveType::Seam);
                    self.set_end_position(curr_pos);
                }

                self.m_seams_detector.activate(false);
            }
        } else if extrudes_outer_wall {
            self.m_seams_detector.activate(true);
            let new_pos = new_pos(self);
            self.m_seams_detector.set_first_vertex(new_pos);
        }
    }

    fn set_end_position(&mut self, pos: [f32; 3]) {
        for (position, value) in self.m_end_position.iter_mut().zip(pos) {
            *position = value as f64;
        }
    }

    /// GCodeProcessor.cpp:6176-6490: an arc is timed as the chords the firmware makes of it.
    pub(super) fn process_g2_g3(&mut self, line: &GCodeLine, clockwise: bool) {
        // Its value is the center of the arc from its start, or its radius.
        let has_radius = line.has_char(b'R');
        let (has_i, has_j) = (line.has_char(b'I'), line.has_char(b'J'));
        if !has_radius && !has_i && !has_j {
            return;
        }

        let start_position = self.m_start_position;
        let end_position: AxisCoords =
            std::array::from_fn(|a| self.extract_absolute_position_on_axis(a, line.has(AXES[a]).then(|| line.precise_value(AXES[a]))));

        // relative center
        let mut rel_center = [0.0f32; 2];
        if has_radius {
            let Some(r) = line.has_value(b'R').filter(|r| *r != 0.0) else { return };
            let c = arc_center(
                [start_position[X] as f32, start_position[Y] as f32],
                [end_position[X] as f32, end_position[Y] as f32],
                r,
                !clockwise,
            );
            rel_center = [(c[0] as f64 - start_position[X]) as f32, (c[1] as f64 - start_position[Y]) as f32];
        } else {
            for (value, (has, axis)) in rel_center.iter_mut().zip([(has_i, b'I'), (has_j, b'J')]) {
                if has {
                    let Some(center) = line.has_value(axis) else { return };
                    *value = center;
                }
            }
        }

        // scale center, if needed
        if self.m_units == EUnits::Inches {
            rel_center = rel_center.map(|v| v * INCHES_TO_MM);
        }

        // arc center
        let center = [start_position[X] + rel_center[0] as f64, start_position[Y] + rel_center[1] as f64];

        // updates feedrate from line
        let feedrate = line.has_f().then(|| line.f() * MMMIN_TO_MMSEC);

        // updates extrusion from line
        let extrusion = line.has_e().then(|| (end_position[E] - start_position[E]) as f32);

        // relative arc endpoints
        let rel_arc_start = [start_position[X] - center[0], start_position[Y] - center[1]];
        let rel_arc_end = [end_position[X] - center[0], end_position[Y] - center[1]];
        // The Z of the center is that of the start.
        let start_radius = (rel_arc_start[0] * rel_arc_start[0] + rel_arc_start[1] * rel_arc_start[1]).sqrt();
        let delta_z = end_position[Z] - start_position[Z];

        // arc angle
        let is_full_circle = (end_position[X] - start_position[X]).abs() < EPSILON && (end_position[Y] - start_position[Y]).abs() < EPSILON;
        let angle = if is_full_circle {
            2.0 * PI
        } else {
            let ([sx, sy], [ex, ey]) = (rel_arc_start, rel_arc_end);
            let mut angle = sx.mul_add(ey, -(sy * ex)).atan2(sx.mul_add(ex, sy * ey));
            if angle < 0.0 {
                angle += 2.0 * PI;
            }
            if clockwise {
                angle -= 2.0 * PI;
            }
            angle
        };

        let travel_length = (sqr_f64(angle * start_radius) + sqr_f64(delta_z)).sqrt();
        if travel_length < 0.001 {
            return;
        }

        // Orca: see m_smooth_arc. Other firmware splits an arc into segments it plans like any other moves.
        if self.s_is_bbl_printer && self.m_flavor != GCodeFlavor::GcfKlipper {
            let tangent = |[x, y]: [f64; 2]| normalized(if clockwise { [y as f32, -x as f32, 0.0] } else { [-y as f32, x as f32, 0.0] });
            self.m_smooth_arc = Some(SmoothArc {
                radius: start_radius as f32,
                start_tangent: tangent(rel_arc_start),
                end_tangent: tangent(rel_arc_end),
                first_chord: true,
                last_chord: false,
            });
        }

        let mut prev_target = start_position;
        let segments;
        if self.m_flavor == GCodeFlavor::GcfMarlinFirmware {
            // calculate arc segments
            // reference:
            // Prusa-Firmware-Buddy\lib\Marlin\Marlin\src\gcode\motion\G2_G3.cpp - plan_arc()
            // https://github.com/prusa3d/Prusa-Firmware-Buddy-Private/blob/private/lib/Marlin/Marlin/src/gcode/motion/G2_G3.cpp
            const MAX_ARC_DEVIATION: f32 = 0.02;
            const MIN_ARC_SEGMENTS_PER_SEC: f32 = 50.0;
            const MIN_ARC_SEGMENT_MM: f32 = 0.1;
            const MAX_ARC_SEGMENT_MM: f32 = 2.0;
            let feedrate_mm_s = feedrate.unwrap_or(self.m_feedrate);
            let radius_mm = norm([rel_center[0], rel_center[1], 0.0]);
            let segment_mm = (8.0 * radius_mm * MAX_ARC_DEVIATION)
                .sqrt()
                .min(feedrate_mm_s * (1.0 / MIN_ARC_SEGMENTS_PER_SEC))
                .clamp(MIN_ARC_SEGMENT_MM, MAX_ARC_SEGMENT_MM);
            let flat_mm = (radius_mm as f64 * angle.abs()) as f32;
            segments = ((flat_mm / segment_mm + 0.8) as usize).max(1);

            if segments > 1 {
                let inv_segments = 1.0 / segments as f32;
                let theta_per_segment = angle as f32 * inv_segments;
                let (sin_t, cos_t) = sin_cos_f32(theta_per_segment);
                let z_per_segment = (delta_z * inv_segments as f64) as f32;
                let extruder_per_segment = extrusion.map_or(0.0, |extrusion| extrusion * inv_segments);

                const N_ARC_CORRECTION: usize = 25;
                let mut arc_recalc_count = N_ARC_CORRECTION;

                let mut rvec = rel_center.map(|v| -v);
                let mut arc_target = [0.0, 0.0, start_position[Z], start_position[E]];
                for i in 1..segments {
                    arc_recalc_count -= 1;
                    if arc_recalc_count != 0 {
                        // Apply vector rotation matrix to previous rvec.a / 1
                        rvec = [rvec[0].mul_add(cos_t, -(rvec[1] * sin_t)), rvec[0].mul_add(sin_t, rvec[1] * cos_t)];
                    } else {
                        arc_recalc_count = N_ARC_CORRECTION;
                        // Arc correction to radius vector. Computed only every N_ARC_CORRECTION increments.
                        // Compute exact location by applying transformation matrix from initial radius vector(=-offset).
                        let (sin_ti, cos_ti) = sin_cos_f32(i as f32 * theta_per_segment);
                        let [x, y] = rel_center;
                        rvec = [(-x).mul_add(cos_ti, y * sin_ti), (-x).mul_add(sin_ti, -(y * cos_ti))];
                    }

                    // Update arc_target location
                    arc_target[X] = center[0] + rvec[0] as f64;
                    arc_target[Y] = center[1] + rvec[1] as f64;
                    arc_target[Z] += z_per_segment as f64;
                    arc_target[E] += extruder_per_segment as f64;

                    let chord_feedrate = feedrate.filter(|_| i == 1);
                    let target = self.adjust_target(&arc_target, &prev_target);
                    self.internal_only_g1_line(target, z_per_segment != 0.0, chord_feedrate, extrusion, Some((segments - i) as u32));
                    prev_target = arc_target;
                }
            }
        } else {
            // calculate arc segments
            // reference:
            // Prusa-Firmware\Firmware\motion_control.cpp - mc_arc()
            // https://github.com/prusa3d/Prusa-Firmware/blob/MK3/Firmware/motion_control.cpp
            const GCODE_ARC_TOLERANCE: f64 = 0.0125;
            segments = arc_discretization_steps(start_radius, angle.abs(), GCODE_ARC_TOLERANCE);

            let inv_segment = 1.0 / segments as f64;
            let theta_per_segment = angle * inv_segment;
            let z_per_segment = delta_z * inv_segment;
            let extruder_per_segment = extrusion.map_or(0.0, |extrusion| extrusion as f64 * inv_segment);
            let sq_theta_per_segment = sqr_f64(theta_per_segment);
            let cos_t = (-0.5f64).mul_add(sq_theta_per_segment, 1.0);
            let sin_t = theta_per_segment - sq_theta_per_segment * theta_per_segment / 6.0;

            // Initialize the linear axis and the extruder axis
            let mut arc_target = [0.0, 0.0, start_position[Z], start_position[E]];

            const N_ARC_CORRECTION: usize = 25;
            let mut curr_rel_arc_start = rel_arc_start;
            let mut count = N_ARC_CORRECTION;

            for i in 1..segments {
                if count == 0 {
                    // clang makes the sine and the cosine of one argument one call
                    let (sin_ti, cos_ti) = (i as f64 * theta_per_segment).sin_cos();
                    let [x, y] = rel_center.map(f64::from);
                    curr_rel_arc_start = [(-x).mul_add(cos_ti, y * sin_ti), (-x).mul_add(sin_ti, -(y * cos_ti))];
                    count = N_ARC_CORRECTION;
                } else {
                    count -= 1;
                    let [x, y] = curr_rel_arc_start;
                    let r_axisi = x.mul_add(sin_t, y * cos_t) as f32;
                    curr_rel_arc_start = [x.mul_add(cos_t, -(y * sin_t)), r_axisi as f64];
                }

                // Update arc_target location
                arc_target[X] = center[0] + curr_rel_arc_start[0];
                arc_target[Y] = center[1] + curr_rel_arc_start[1];
                arc_target[Z] += z_per_segment;
                arc_target[E] += extruder_per_segment;

                let chord_feedrate = feedrate.filter(|_| i == 1);
                let target = self.adjust_target(&arc_target, &prev_target);
                self.internal_only_g1_line(target, z_per_segment != 0.0, chord_feedrate, extrusion, Some((segments - i) as u32));
                prev_target = arc_target;
            }
        }

        // Ensure last segment arrives at target location.
        let target = self.adjust_target(&end_position, &prev_target);
        self.internal_only_g1_line(target, delta_z != 0.0, feedrate.filter(|_| segments == 1), extrusion, None);

        self.m_smooth_arc = None;

        // Internal linearized arc segments inherit the arc's starting certainty.
        // Only the original absolute command may establish a newly known endpoint.
        self.update_position_known_from_move([Axis::X, Axis::Y, Axis::Z].map(|axis| line.has(axis)));
    }

    /// The function `adjust_target` of `process_G2_G3`: the target as a line of the G-code would write it.
    fn adjust_target(&self, target: &AxisCoords, prev_position: &AxisCoords) -> AxisCoords {
        let mut ret = *target;
        if self.m_global_positioning_type == EPositioningType::Relative {
            for a in X..=E {
                ret[a] -= prev_position[a];
            }
        } else if self.m_e_local_positioning_type == EPositioningType::Relative {
            ret[E] -= prev_position[E];
        }
        ret.map(|v| v / self.lengths_scale_factor() as f64)
    }

    /// The function `internal_only_g1_line` of `process_G2_G3`
    fn internal_only_g1_line(
        &mut self,
        target: AxisCoords,
        has_z: bool,
        feedrate: Option<f32>,
        extrusion: Option<f32>,
        remaining_internal_g1_lines: Option<u32>,
    ) {
        self.m_start_position = self.m_end_position; // this is required because we are skipping the call to process_gcode_line()
        let axes = [Some(target[X]), Some(target[Y]), has_z.then_some(target[Z]), extrusion.map(|_| target[E])];
        let feedrate = feedrate.map(|feedrate| feedrate as f64 / MMMIN_TO_MMSEC as f64);
        if let Some(arc) = &mut self.m_smooth_arc {
            arc.last_chord = remaining_internal_g1_lines.is_none();
        }
        self.process_g1_axes(axes, feedrate, G1DiscretizationOrigin::G2G3, remaining_internal_g1_lines);
        if let Some(arc) = &mut self.m_smooth_arc {
            arc.first_chord = false;
        }
    }
}

/// Geometry/ArcWelder.hpp:22-44 `arc_center`: calculate center point (center of a circle) of an arc given two points and a
/// radius. Positive radius: take shorter arc, negative radius: take longer arc.
fn arc_center(start_pos: [f32; 2], end_pos: [f32; 2], radius: f32, is_ccw: bool) -> [f32; 2] {
    let v = [end_pos[0] - start_pos[0], end_pos[1] - start_pos[1]];
    let q2 = v[0] * v[0] + v[1] * v[1];
    let t2 = sqr(radius) / q2 - 0.25;
    // If the start_pos and end_pos are nearly antipodal, t2 may become slightly negative.
    // In that case return a centroid of start_point & end_point.
    let t = if t2 > 0.0 { t2.sqrt() } else { 0.0 };
    let mid = [0.5 * (start_pos[0] + end_pos[0]), 0.5 * (start_pos[1] + end_pos[1])];
    let vp = [-v[1] * t, v[0] * t];
    if (radius > 0.0) == is_ccw {
        [mid[0] + vp[0], mid[1] + vp[1]]
    } else {
        [mid[0] - vp[0], mid[1] - vp[1]]
    }
}

/// `Vec4f::normalized()`
fn normalized4(v: [f32; 4]) -> [f32; 4] {
    let z = dot4(v, v);
    if z > 0.0 {
        let n = z.sqrt();
        v.map(|v| v / n)
    } else {
        v
    }
}

/// GCodeProcessor.cpp:5583-5612 and 5981-6009: the feedrate at which the turn from the last move to this one takes the
/// acceleration of the printer.
fn max_centripetal_feedrate(prev: &State, curr: &State, delta_pos: &AxisCoords, acceleration: f32) -> Option<f32> {
    // Only need to handle when both prev and curr segment has movement in x-y plane
    let [px, py, _] = prev.exit_direction;
    let [cx, cy, _] = curr.enter_direction;
    if (px == 0.0 && py == 0.0) || (cx == 0.0 && cy == 0.0) {
        return None;
    }
    let v1 = normalized([px, py, 0.0]);
    let v2 = normalized([cx, cy, 0.0]);
    let norm_diff = norm(sub(v2, v1));
    // BBS: don't need to consider limitation of centripetal acceleration
    // when angle changing is larger than 28.96 degree or two lines are almost collinear.
    // Attention!!! these two value must be same with MC side.
    if !(norm_diff < 0.5 && norm_diff > 0.00001) {
        return None;
    }
    // BBS: calculate angle
    let dot = v1[0].mul_add(v2[0], v1[1] * v2[1]);
    let cross = v1[0].mul_add(v2[1], -(v1[1] * v2[0]));
    let angle = (cross as f64).atan2(dot as f64) as f32;
    let sin_theta_2 = ((1.0 - angle.cos()) * 0.5).sqrt();
    let r = ((sqr_f64(delta_pos[X]) + sqr_f64(delta_pos[Y])).sqrt() * 0.5 / sin_theta_2 as f64) as f32;
    Some((acceleration * r).sqrt())
}

/// GCodeProcessor.cpp:5672-5780 and 6058-6168: the speeds at the two ends of the block, from its junction deviation or its
/// jerk limits and from the move before it, then the block joins the planner.
fn plan_block(machine: &mut TimeMachine, limits: &Limits, mut block: TimeBlock, inside_smooth_arc: bool, klipper: bool) {
    const PREVIOUS_FEEDRATE_THRESHOLD: f32 = 0.0001;

    let curr = &mut machine.curr;
    let prev = &machine.prev;
    let previous = machine.blocks.last().filter(|_| prev.feedrate > PREVIOUS_FEEDRATE_THRESHOLD);
    let cruise = block.feedrate_profile.cruise;

    // Orca: junction deviation where the firmware uses it (Klipper always, Marlin 2 with M205 J).
    // Negative leaves the classic jerk path below unchanged.
    let vmax_junction_jd = limits.calc_vmax_junction_deviation(&block, prev, curr, previous);
    let use_junction_deviation = vmax_junction_jd >= 0.0;

    // calculates block exit feedrate. Junction deviation has no per axis jerk floor, so a move is
    // free to start from rest.
    curr.safe_feedrate = if use_junction_deviation { 0.0 } else { cruise };

    if !use_junction_deviation {
        for a in X..=E {
            let axis_max_jerk = limits.axis_max_jerk(a);
            if curr.abs_axis_feedrate[a] > axis_max_jerk as f64 {
                curr.safe_feedrate = curr.safe_feedrate.min(axis_max_jerk);
            }
        }
    }

    block.feedrate_profile.exit = curr.safe_feedrate;

    // calculates block entry feedrate
    let vmax_junction = if use_junction_deviation {
        vmax_junction_jd
    } else if previous.is_none() {
        curr.safe_feedrate
    } else if inside_smooth_arc {
        // Orca: the chords of a smooth arc do not meet at jerk limited corners.
        prev.feedrate.min(cruise)
    } else {
        vmax_junction_by_jerk(prev, curr, cruise, limits)
    };

    let v_allowable = max_allowable_speed(-block.acceleration, curr.safe_feedrate, block.distance);
    block.feedrate_profile.entry = vmax_junction.min(v_allowable);

    block.max_entry_speed = vmax_junction;
    if let Some(previous) = previous.filter(|_| klipper) {
        let reachable = (2.0 * previous.distance).mul_add(previous.acceleration, sqr(previous.max_entry_speed)).sqrt();
        block.max_entry_speed = block.max_entry_speed.min(reachable);
        block.max_mcr_entry_speed_sqr = sqr(block.max_entry_speed).min(previous.max_mcr_entry_speed_sqr + previous.mcr_delta_v2);
    }
    block.nominal_length = cruise <= v_allowable;
    block.recalculate = true;
    block.safe_feedrate = curr.safe_feedrate;

    // calculates block trapezoid
    block.calculate_trapezoid();

    // updates previous
    machine.prev = machine.curr;

    let distance = block.distance;
    machine.blocks.push(block);
    if klipper && machine.blocks.len() > 1 {
        machine.klipper_junction_flush -= distance / machine.curr.feedrate;
    }
}

/// GCodeProcessor.cpp:5700-5764 and 6081-6148: the speed at the junction of two moves by the classic jerk.
fn vmax_junction_by_jerk(prev: &State, curr: &State, cruise: f32, limits: &Limits) -> f32 {
    let prev_speed_larger = prev.feedrate > cruise;
    let smaller_speed_factor = if prev_speed_larger { cruise / prev.feedrate } else { prev.feedrate / cruise };
    // Pick the smaller of the nominal speeds. Higher speed shall not be achieved at the junction during coasting.
    let mut vmax_junction = if prev_speed_larger { cruise } else { prev.feedrate };

    let mut v_factor = 1.0f32;
    let mut limited = false;

    // Limit an axis. We have to differentiate coasting from the reversal of an axis movement, or a full stop.
    // X, Y and Z together:
    let mut exit_v = prev.exit_direction.map(|v| prev.feedrate * v);
    if prev_speed_larger {
        exit_v = exit_v.map(|v| v * smaller_speed_factor);
    }
    let entry_v = curr.enter_direction.map(|v| cruise * v);
    let mut jerk_v = sub(entry_v, exit_v).map(f32::abs);
    let max_xyz_jerk_v = limits.xyz_max_jerk();
    for i in 0..3 {
        if jerk_v[i] > max_xyz_jerk_v[i] {
            v_factor *= max_xyz_jerk_v[i] / jerk_v[i];
            jerk_v = jerk_v.map(|v| v * v_factor);
            limited = true;
        }
    }

    // E:
    let mut v_exit = prev.axis_feedrate[E] as f32;
    let mut v_entry = curr.axis_feedrate[E] as f32;

    if prev_speed_larger {
        v_exit *= smaller_speed_factor;
    }

    if limited {
        v_exit *= v_factor;
        v_entry *= v_factor;
    }

    // Calculate the jerk depending on whether the axis is coasting in the same direction or reversing a direction.
    let jerk = if v_exit > v_entry {
        if v_entry > 0.0 || v_exit < 0.0 {
            // coasting
            v_exit - v_entry
        } else {
            // axis reversal
            v_exit.max(-v_entry)
        }
    } else if v_entry < 0.0 || v_exit > 0.0 {
        // coasting
        v_entry - v_exit
    } else {
        // axis reversal
        (-v_exit).max(v_entry)
    };

    let axis_max_jerk = limits.axis_max_jerk(E);
    if jerk > axis_max_jerk {
        v_factor *= axis_max_jerk / jerk;
        limited = true;
    }

    if limited {
        vmax_junction *= v_factor;
    }

    // Now the transition velocity is known, which maximizes the shared exit / entry velocity while
    // respecting the jerk factors, it may be possible, that applying separate safe exit / entry velocities will achieve
    // faster prints.
    let vmax_junction_threshold = vmax_junction * 0.99;

    // Not coasting. The machine will stop and start the movements anyway, better to start the segment from start.
    if prev.safe_feedrate > vmax_junction_threshold && curr.safe_feedrate > vmax_junction_threshold {
        curr.safe_feedrate
    } else {
        vmax_junction
    }
}
