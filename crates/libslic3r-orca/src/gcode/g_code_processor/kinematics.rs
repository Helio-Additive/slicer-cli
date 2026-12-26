//! The planner of the time estimate (GCodeProcessor.cpp:204-243, 315-790, GCodeProcessor.hpp:640-860): blocks with the
//! speeds at their two ends, and the machine that adds up their times, as Marlin plans them or as Klipper does.
//!
//! A product is contracted into the sum it stands in, as the compiler does it for arm64. `sqr()` is a function, so its
//! product is not.

use super::{sqr, sqr_f64, ExtrusionRole, NORMAL};
use libslic3r::custom_g_code::Type as CustomGCodeType;
use libslic3r::gcode::g_code_processor::{AxisCoords, CustomGCodeTime, EMoveType, GCodeProcessorResult, MoveVertex, SkipType};
use libslic3r::libslic3r::EPSILON;

pub use libslic3r::gcode::g_code_processor::StopTime;

/// GCodeProcessor.hpp:478-485 `TimeProcessor::Planner`. Size of the firmware planner queue. The old 8-bit Marlins usually
/// just managed 16 trapezoidal blocks. Let's be conservative and plan for newer boards with more memory.
pub const PLANNER_QUEUE_SIZE: usize = 64;
/// The firmware recalculates last planner_queue_size trapezoidal blocks each time a new block is added.
/// We are not simulating the firmware exactly, we calculate a sequence of blocks once a reasonable number of blocks
/// accumulate.
pub const PLANNER_REFRESH_THRESHOLD: usize = PLANNER_QUEUE_SIZE * 4;

/// GCodeProcessor.cpp:218-221
fn estimated_acceleration_distance(initial_rate: f32, target_rate: f32, acceleration: f32) -> f32 {
    if acceleration == 0.0 {
        0.0
    } else {
        (sqr(target_rate) - sqr(initial_rate)) / (2.0 * acceleration)
    }
}

/// GCodeProcessor.cpp:223-226
fn intersection_distance(initial_rate: f32, final_rate: f32, acceleration: f32, distance: f32) -> f32 {
    if acceleration == 0.0 {
        0.0
    } else {
        ((2.0 * acceleration).mul_add(distance, -sqr(initial_rate)) + sqr(final_rate)) / (4.0 * acceleration)
    }
}

/// GCodeProcessor.cpp:228-233
fn speed_from_distance(initial_feedrate: f32, distance: f32, acceleration: f32) -> f32 {
    // to avoid invalid negative numbers due to numerical errors
    (2.0 * acceleration).mul_add(distance, sqr(initial_feedrate)).max(0.0).sqrt()
}

/// GCodeProcessor.cpp:235-243. Calculates the maximum allowable speed at this point when you must be able to reach
/// target_velocity using the acceleration within the allotted distance.
pub fn max_allowable_speed(acceleration: f32, target_velocity: f32, distance: f32) -> f32 {
    // to avoid invalid negative numbers due to numerical errors
    (-(2.0 * acceleration)).mul_add(distance, sqr(target_velocity)).max(0.0).sqrt()
}

/// GCodeProcessor.cpp:245-248
fn acceleration_time_from_distance(initial_feedrate: f32, distance: f32, acceleration: f32) -> f32 {
    if acceleration != 0.0 {
        (speed_from_distance(initial_feedrate, distance, acceleration) - initial_feedrate) / acceleration
    } else {
        0.0
    }
}

/// GCodeProcessor.hpp:339-344
#[derive(Clone, Copy, Default, Debug)]
pub struct FeedrateProfile {
    pub entry: f32,
    pub cruise: f32,
    pub exit: f32,
}

/// GCodeProcessor.hpp:346-356
#[derive(Clone, Copy, Default, Debug)]
pub struct Trapezoid {
    pub accelerate_until: f32,
    pub decelerate_after: f32,
    pub cruise_feedrate: f32,
}

impl Trapezoid {
    // GCodeProcessor.cpp:315-332
    fn acceleration_time(&self, entry_feedrate: f32, acceleration: f32) -> f32 {
        acceleration_time_from_distance(entry_feedrate, self.accelerate_until, acceleration)
    }

    fn cruise_time(&self) -> f32 {
        if self.cruise_feedrate != 0.0 {
            (self.decelerate_after - self.accelerate_until) / self.cruise_feedrate
        } else {
            0.0
        }
    }

    fn deceleration_time(&self, distance: f32, acceleration: f32) -> f32 {
        acceleration_time_from_distance(self.cruise_feedrate, distance - self.decelerate_after, -acceleration)
    }
}

/// `TimeMachine::ActualSpeedMove`, all of one block: where in the move of the block it begins to cruise and to brake.
pub struct ActualSpeedMoves {
    pub move_id: usize,
    pub positions: [Option<[f32; 3]>; 2],
}

impl ActualSpeedMoves {
    /// GCodeProcessor.cpp:657-749. None for a move that does not travel.
    fn new(block: &TimeBlock, moves: &[MoveVertex]) -> Option<Self> {
        let curr_move = moves.get(block.move_id)?;
        if !matches!(curr_move.move_type, EMoveType::Extrude | EMoveType::Travel | EMoveType::Wipe) {
            return None;
        }
        let (curr, prev) = (curr_move.position, moves[block.move_id - 1].position);
        let position_at = |distance: f32| {
            let t = distance / block.distance;
            let position: [f32; 3] = std::array::from_fn(|i| (1.0 - t) * prev[i] + t * curr[i]);
            let is_away_from = |other: [f32; 3]| {
                let [x, y, z]: [f32; 3] = std::array::from_fn(|i| position[i] - other[i]);
                ((x * x + y * y) + z * z).sqrt() as f64 > EPSILON
            };
            (is_away_from(prev) && is_away_from(curr)).then_some(position)
        };
        let Trapezoid { accelerate_until, decelerate_after, .. } = block.trapezoid;
        let distance = block.distance as f64;
        let accelerates = EPSILON < accelerate_until as f64 && (accelerate_until as f64) < distance - EPSILON;
        let has_deceleration = (block.distance - decelerate_after) as f64 > EPSILON;
        let decelerates = has_deceleration && decelerate_after as f64 > accelerate_until as f64 + EPSILON;
        Some(ActualSpeedMoves {
            move_id: block.move_id,
            positions: [
                accelerates.then(|| position_at(accelerate_until)).flatten(),
                decelerates.then(|| position_at(decelerate_after)).flatten(),
            ],
        })
    }
}

/// `struct TimeMachine::State`
#[derive(Clone, Copy, Default, Debug)]
pub struct State {
    /// mm/s
    pub feedrate: f32,
    /// mm/s
    pub safe_feedrate: f32,
    /// mm/s
    pub axis_feedrate: AxisCoords,
    /// mm/s
    pub abs_axis_feedrate: AxisCoords,
    // BBS: unit vector of enter speed and exit speed in x-y-z space.
    // For line move, there are same. For arc move, there are different.
    pub enter_direction: [f32; 3],
    pub exit_direction: [f32; 3],
    /// Orca: the unit vector over X, Y, Z and E, for the junction deviation
    pub jd_unit_vec: [f32; 4],
}

/// `struct TimeBlock`
#[derive(Clone, Debug)]
pub struct TimeBlock {
    pub move_type: EMoveType,
    pub skippable_type: SkipType,
    pub role: ExtrusionRole,
    /// The place of its move in the result, 0 for a virtual one.
    pub move_id: usize,
    pub g1_line_id: u32,
    pub remaining_internal_g1_lines: u32,
    pub layer_id: u32,
    /// mm
    pub distance: f32,
    /// mm/s^2
    pub acceleration: f32,
    /// mm
    pub junction_deviation: f32,
    /// mm/s
    pub max_entry_speed: f32,
    pub safe_feedrate: f32,
    // What Klipper's look-ahead plans with, in mm^2/s^2
    pub max_mcr_entry_speed_sqr: f32,
    pub mcr_delta_v2: f32,
    pub peak_cruise_v2: f32,
    // Flags
    pub recalculate: bool,
    pub nominal_length: bool,
    pub prepare_stage: bool,
    pub feedrate_profile: FeedrateProfile,
    pub trapezoid: Trapezoid,
}

impl Default for TimeBlock {
    fn default() -> Self {
        TimeBlock {
            move_type: EMoveType::Noop,
            skippable_type: SkipType::StNone,
            role: ExtrusionRole::None,
            move_id: 0,
            g1_line_id: 0,
            remaining_internal_g1_lines: 0,
            layer_id: 0,
            distance: 0.0,
            acceleration: 0.0,
            junction_deviation: 0.0,
            max_entry_speed: 0.0,
            safe_feedrate: 0.0,
            max_mcr_entry_speed_sqr: 0.0,
            mcr_delta_v2: 0.0,
            peak_cruise_v2: 0.0,
            recalculate: false,
            nominal_length: false,
            prepare_stage: false,
            feedrate_profile: FeedrateProfile::default(),
            trapezoid: Trapezoid::default(),
        }
    }
}

impl TimeBlock {
    /// GCodeProcessor.cpp:334-354
    pub fn calculate_trapezoid(&mut self) {
        let FeedrateProfile { entry, cruise, exit } = self.feedrate_profile;
        let mut cruise_feedrate = cruise;

        let mut accelerate_distance = estimated_acceleration_distance(entry, cruise, self.acceleration).max(0.0);
        let decelerate_distance = estimated_acceleration_distance(cruise, exit, -self.acceleration).max(0.0);
        let mut cruise_distance = self.distance - accelerate_distance - decelerate_distance;

        // Not enough space to reach the nominal feedrate.
        // This means no cruising, and we'll have to use intersection_distance() to calculate when to abort acceleration
        // and start braking in order to reach the exit_feedrate exactly at the end of this block.
        if cruise_distance < 0.0 {
            accelerate_distance = intersection_distance(entry, exit, self.acceleration, self.distance).clamp(0.0, self.distance);
            cruise_distance = 0.0;
            cruise_feedrate = speed_from_distance(entry, accelerate_distance, self.acceleration);
        }

        self.trapezoid =
            Trapezoid { accelerate_until: accelerate_distance, decelerate_after: accelerate_distance + cruise_distance, cruise_feedrate };
    }

    /// `TimeBlock::time()`
    fn time(&self) -> f32 {
        self.trapezoid.acceleration_time(self.feedrate_profile.entry, self.acceleration)
            + self.trapezoid.cruise_time()
            + self.trapezoid.deceleration_time(self.distance, self.acceleration)
    }
}

/// GCodeProcessor.cpp:398-419
fn planner_forward_pass_kernel(prev: &TimeBlock, curr: &mut TimeBlock) {
    // If the previous block is an acceleration block, too short to complete the full speed
    // change, adjust the entry speed accordingly. Entry speeds have already been reset,
    // maximized, and reverse-planned. If nominal length is set, max junction speed is
    // guaranteed to be reached. No need to recheck.
    if !prev.nominal_length && prev.feedrate_profile.entry < curr.feedrate_profile.entry {
        // Compute the maximum allowable speed
        let new_entry_speed = max_allowable_speed(-prev.acceleration, prev.feedrate_profile.entry, prev.distance);
        // If true, current block is full-acceleration and we can move the planned pointer forward.
        if new_entry_speed < curr.feedrate_profile.entry {
            // Always <= max_entry_speed_sqr. Backward pass sets this.
            curr.feedrate_profile.entry = new_entry_speed;
            curr.recalculate = true;
        }
    }
}

/// GCodeProcessor.cpp:421-453
fn planner_reverse_pass_kernel(curr: &mut TimeBlock, next: &TimeBlock) {
    // If entry speed is already at the maximum entry speed, and there was no change of speed
    // in the next block, there is no need to recheck. Block is cruising and there is no need to
    // compute anything for this block,
    // If not, block entry speed needs to be recalculated to ensure maximum possible planned speed.
    let max_entry_speed = curr.max_entry_speed;
    // Compute maximum entry speed decelerating over the current block from its exit speed.
    // If not at the maximum entry speed, or the previous block entry speed changed
    if curr.feedrate_profile.entry != max_entry_speed || next.recalculate {
        // If nominal length true, max junction speed is guaranteed to be reached.
        let new_entry_speed = if curr.nominal_length {
            max_entry_speed
        } else {
            max_entry_speed.min(max_allowable_speed(-curr.acceleration, next.feedrate_profile.entry, curr.distance))
        };
        if curr.feedrate_profile.entry != new_entry_speed {
            // Just Set the new entry speed.
            curr.feedrate_profile.entry = new_entry_speed;
            curr.recalculate = true;
        }
    }
}

/// GCodeProcessor.cpp:455-485
fn recalculate_trapezoids(blocks: &mut [TimeBlock]) {
    for i in 1..blocks.len() {
        let (head, tail) = blocks.split_at_mut(i);
        let (curr, next) = (&mut head[i - 1], &tail[0]);
        // Recalculate if current block entry or exit junction speed has changed.
        if curr.recalculate || next.recalculate {
            // NOTE: Entry and exit factors always > 0 by all previous logic operations.
            curr.feedrate_profile.exit = next.feedrate_profile.entry;
            curr.calculate_trapezoid();
            curr.recalculate = false; // Reset current only to ensure next trapezoid is computed
        }
    }

    // Last/newest block in buffer. Always recalculated.
    if let Some(next) = blocks.last_mut() {
        next.feedrate_profile.exit = next.safe_feedrate;
        next.calculate_trapezoid();
        next.recalculate = false;
    }
}

/// `TimeMachine::AdditionalBuffer`: extra times, each for the next block of a type of move (`Noop` for any).
type AdditionalBuffer = Vec<(EMoveType, f32)>;

/// GCodeProcessor.cpp:487-505
fn merge_adjacent_additional_time_blocks(buffer: AdditionalBuffer) -> AdditionalBuffer {
    let mut merged: AdditionalBuffer = Vec::with_capacity(buffer.len());
    for (move_type, time) in buffer {
        match merged.last_mut() {
            Some(current) if current.0 == move_type => current.1 += time,
            _ => merged.push((move_type, time)),
        }
    }
    merged
}

/// `TimeMachine::G1LinesCacheItem`
#[derive(Clone, Copy, Debug)]
pub struct G1LinesCacheItem {
    pub id: u32,
    pub remaining_internal_g1_lines: u32,
    pub elapsed_time: f32,
}

/// `struct TimeMachine`
pub struct TimeMachine {
    pub enabled: bool,
    /// mm/s^2
    pub acceleration: f32,
    /// hard limit for the acceleration, to which the firmware will clamp.
    pub max_acceleration: f32,
    pub retract_acceleration: f32,
    pub max_retract_acceleration: f32,
    pub travel_acceleration: f32,
    pub max_travel_acceleration: f32,
    pub extrude_factor_override_percentage: f32,
    /// Whether Klipper's look-ahead plans the blocks.
    pub klipper: bool,
    pub minimum_cruise_ratio: f32,
    /// `ACCEL_TO_DECEL`, negative while the ratio counts
    pub requested_accel_to_decel: f32,
    /// s, the time of moves left until Klipper flushes its queue
    pub klipper_junction_flush: f32,
    pub klipper_queue_priming: bool,
    /// s
    pub time: f64,
    pub stop_times: Vec<StopTime>,
    pub curr: State,
    pub prev: State,
    pub gcode_time: CustomGCodeTime,
    pub blocks: Vec<TimeBlock>,
    pub g1_times_cache: Vec<G1LinesCacheItem>,
    pub first_layer_time: f32,
    /// BBS: prepare stage time before print model, including start gcode time and mostly same with start gcode time
    pub prepare_time: f32,
    m_additional_time_buffer: AdditionalBuffer,
}

impl Default for TimeMachine {
    /// GCodeProcessor.cpp:375-396 `TimeMachine::reset()`
    fn default() -> Self {
        TimeMachine {
            enabled: false,
            acceleration: 0.0,
            max_acceleration: 0.0,
            retract_acceleration: 0.0,
            max_retract_acceleration: 0.0,
            travel_acceleration: 0.0,
            max_travel_acceleration: 0.0,
            extrude_factor_override_percentage: 1.0,
            klipper: false,
            minimum_cruise_ratio: 0.5,
            requested_accel_to_decel: -1.0,
            klipper_junction_flush: 1.0,
            klipper_queue_priming: true,
            time: 0.0,
            stop_times: Vec::new(),
            curr: State::default(),
            prev: State::default(),
            gcode_time: CustomGCodeTime::default(),
            blocks: Vec::new(),
            g1_times_cache: Vec::new(),
            first_layer_time: 0.0,
            prepare_time: 0.0,
            m_additional_time_buffer: Vec::new(),
        }
    }
}

impl TimeMachine {
    /// GCodeProcessor.cpp:507-576. Klipper toolhead.py LookAheadQueue.flush: the pseudo-acceleration pass
    /// reserves cruising distance across a sequence, not separately in each segment.
    fn plan_klipper(&mut self, lazy: bool) -> usize {
        self.klipper_junction_flush = if self.requested_accel_to_decel >= 0.0 { 0.250 } else { 0.150 };
        self.klipper_queue_priming = false;
        let mut flush_count = self.blocks.len();
        let mut update_flush_count = lazy;
        let mut next_start_v2 = 0.0f32;
        let mut next_mcr_start_v2 = 0.0f32;
        let mut peak_cruise_v2 = 0.0f32;
        let mut pending = 0;
        for (i, block) in self.blocks.iter_mut().enumerate().rev() {
            let delta_v2 = 2.0 * block.distance * block.acceleration;
            let reachable_start_v2 = next_start_v2 + delta_v2;
            let start_v2 = sqr(block.max_entry_speed).min(reachable_start_v2);
            let reachable_mcr_v2 = next_mcr_start_v2 + block.mcr_delta_v2;
            let mcr_start_v2 = block.max_mcr_entry_speed_sqr.min(reachable_mcr_v2);
            let mut cruise_v2 = -1.0f32;
            pending += 1;
            if mcr_start_v2 < reachable_mcr_v2 {
                if mcr_start_v2 + block.mcr_delta_v2 > next_mcr_start_v2 || pending > 1 {
                    // Stop at this block, not past it: the blocks above still have a cruise speed
                    // that depends on moves not yet seen, so only [0, i) may be committed.
                    if update_flush_count && peak_cruise_v2 > 0.0 {
                        flush_count = i;
                        update_flush_count = false;
                    }
                    peak_cruise_v2 = sqr(block.feedrate_profile.cruise).min(0.5 * (mcr_start_v2 + reachable_mcr_v2));
                }
                cruise_v2 = (0.5 * (start_v2 + reachable_start_v2)).min(sqr(block.feedrate_profile.cruise)).min(peak_cruise_v2);
                pending = 0;
            }
            // Until the forward pass, these fields hold v^2, not speeds; -1 marks
            // an unassigned cruise speed. A lazy return leaves them in this state.
            block.feedrate_profile.entry = start_v2;
            block.feedrate_profile.exit = next_start_v2;
            block.trapezoid.cruise_feedrate = cruise_v2;
            block.peak_cruise_v2 = peak_cruise_v2;
            next_start_v2 = start_v2;
            next_mcr_start_v2 = mcr_start_v2;
        }
        if update_flush_count {
            return 0;
        }
        // A run of blocks that cannot accelerate is resolved here, once the peak cruise speed of the
        // accelerating block that precedes it is known. Each one takes a running minimum with its own
        // entry speed, seeded from that peak rather than from the setter's own clamped cruise speed.
        let mut prev_cruise_v2 = 0.0f32;
        for block in &mut self.blocks[..flush_count] {
            let mut cruise_v2 = block.trapezoid.cruise_feedrate;
            if cruise_v2 < 0.0 {
                cruise_v2 = prev_cruise_v2.min(block.feedrate_profile.entry);
                prev_cruise_v2 = cruise_v2;
            } else {
                prev_cruise_v2 = block.peak_cruise_v2;
            }
            let start_v2 = block.feedrate_profile.entry.min(cruise_v2);
            let end_v2 = block.feedrate_profile.exit.min(cruise_v2);
            // A zero acceleration would put an infinity in the ramp distances; the Marlin helpers guard
            // their divides the same way and fall back to a pure cruise.
            let inv_two_accel = if block.acceleration > 0.0 { 0.5 / block.acceleration } else { 0.0 };
            block.feedrate_profile.entry = start_v2.sqrt();
            block.feedrate_profile.exit = end_v2.sqrt();
            block.trapezoid.cruise_feedrate = cruise_v2.sqrt();
            block.trapezoid.accelerate_until = (cruise_v2 - start_v2) * inv_two_accel;
            block.trapezoid.decelerate_after = (-(cruise_v2 - end_v2)).mul_add(inv_two_accel, block.distance);
        }
        flush_count
    }

    /// GCodeProcessor.cpp:578-790: returns the moves to add where the actual speed changes, for the first mode. The actual speed
    /// itself is left out: only the preview reads it.
    pub fn calculate_time(
        &mut self,
        result: &mut GCodeProcessorResult,
        mode: usize,
        keep_last_n_blocks: usize,
        additional_time: f32,
        target_move_type: EMoveType,
        is_final: bool,
    ) -> Vec<ActualSpeedMoves> {
        let mut actual_speed_moves = Vec::new();
        if !self.enabled {
            return actual_speed_moves;
        }
        // Drain buffered delays on the final pass, even with no motion left.
        // A trailing filament change has no later move to receive its time.
        let drain_final = is_final && !self.m_additional_time_buffer.is_empty();
        if self.blocks.len() < if self.klipper { 1 } else { 2 } && !drain_final {
            // Not enough blocks to attribute the extra time to yet; buffer it so it is
            // applied on a later pass instead of being dropped.
            if additional_time > 0.0 {
                self.m_additional_time_buffer.push((target_move_type, additional_time));
            }
            return actual_speed_moves;
        }

        // Merge any previously buffered extra time with this call's extra time. Each
        // entry is applied, in order, to the first block matching its target move type
        // (EMoveType::Noop matches any block).
        let mut additional_buffer = std::mem::take(&mut self.m_additional_time_buffer);
        if additional_time > 0.0 {
            additional_buffer.push((target_move_type, additional_time));
        }
        let mut additional_buffer = merge_adjacent_additional_time_blocks(additional_buffer).into_iter().peekable();

        let n_blocks_process = if self.klipper {
            self.plan_klipper(keep_last_n_blocks != 0)
        } else {
            for i in (1..self.blocks.len()).rev() {
                let (curr, next) = self.blocks.split_at_mut(i);
                planner_reverse_pass_kernel(&mut curr[i - 1], &next[0]);
            }
            for i in 1..self.blocks.len() {
                let (prev, curr) = self.blocks.split_at_mut(i);
                planner_forward_pass_kernel(&prev[i - 1], &mut curr[0]);
            }
            recalculate_trapezoids(&mut self.blocks);
            self.blocks.len() - keep_last_n_blocks
        };

        for block in self.blocks.drain(..n_blocks_process) {
            let motion_time = if self.klipper && block.trapezoid.cruise_feedrate > 0.0 {
                // Integrate using the planned speeds. Reconstructing the exit speed
                // from rounded deceleration distance loses precision near a stop.
                let cruise = block.trapezoid.cruise_feedrate as f64;
                let mut motion_time = block.distance as f64 / cruise;
                if block.acceleration > 0.0 {
                    let accel_delta = cruise - block.feedrate_profile.entry as f64;
                    let decel_delta = cruise - block.feedrate_profile.exit as f64;
                    motion_time += (sqr_f64(accel_delta) + sqr_f64(decel_delta)) / (2.0 * block.acceleration as f64 * cruise);
                }
                motion_time
            } else {
                block.time() as f64
            };
            let mut block_time = motion_time;
            if let Some((_, extra_time)) = additional_buffer.next_if(|(ty, _)| matches!(ty, EMoveType::Noop) || *ty == block.move_type) {
                block_time += extra_time as f64;
            }

            self.time += block_time;
            // Orca: accumulate per-SkipType time spent inside SKIPPABLE regions, folded into this single
            // calculate_time write site.
            if block.skippable_type != SkipType::StNone {
                let time = result.skippable_part_time.entry(block.skippable_type).or_insert(0.0);
                *time = (*time as f64 + motion_time) as f32;
            }
            if let Some(curr_move) = result.moves.get_mut(block.move_id) {
                curr_move.time[mode] = block_time as f32;
            }
            let add = |time: &mut f32| *time = (*time as f64 + block_time) as f32;
            add(&mut self.gcode_time.cache);
            // BBS
            if block.prepare_stage {
                add(&mut self.prepare_time);
            }
            if block.layer_id == 1 {
                add(&mut self.first_layer_time);
            }

            // detect actual speed moves required to render toolpaths using actual speed
            if mode == NORMAL {
                match ActualSpeedMoves::new(&block, &result.moves) {
                    Some(moves) => actual_speed_moves.push(moves),
                    // The C++ goes on with the next block, and has no more to do for this one.
                    None => continue,
                }
            }

            self.g1_times_cache.push(G1LinesCacheItem {
                id: block.g1_line_id,
                remaining_internal_g1_lines: block.remaining_internal_g1_lines,
                elapsed_time: self.time as f32,
            });
            // update times for remaining time to printer stop placeholders
            let stop = self.stop_times.partition_point(|t| t.g1_line_id < block.g1_line_id);
            if let Some(stop_time) = self.stop_times.get_mut(stop).filter(|t| t.g1_line_id == block.g1_line_id) {
                stop_time.elapsed_time = self.time as f32;
            }
        }

        // Carry forward any extra time that found no matching block this pass, so it
        // is retried against the blocks of a later pass.
        if additional_buffer.peek().is_some() {
            if is_final {
                // Orca EOF hardening: no later pass remains to attribute this remainder,
                // so add it to the machine total (and the custom-gcode cache) instead of
                // dropping it.
                let leftover = additional_buffer.fold(0.0f32, |leftover, (_, time)| leftover + time);
                self.time += leftover as f64;
                self.gcode_time.cache += leftover;
            } else {
                self.m_additional_time_buffer = additional_buffer.collect();
            }
        }

        // Preserve the boundary speed in the Marlin planner. Klipper only flushes
        // moves whose cruise speed is already independent of future moves.
        if !self.klipper {
            if let Some(first_block) = self.blocks.first_mut() {
                first_block.max_entry_speed = first_block.feedrate_profile.entry;
            }
        }
        actual_speed_moves
    }

    /// The times of `gcode_time` up to now belong to `code` (`process_custom_gcode_time`).
    pub fn close_custom_gcode_time(&mut self, code: CustomGCodeType) {
        if self.gcode_time.cache != 0.0 {
            self.gcode_time.times.push((code, self.gcode_time.cache));
            self.gcode_time.cache = 0.0;
        }
    }

    // GCodeProcessor.cpp:8187-8260: the acceleration is clamped with the maximum.
    pub fn set_acceleration(&mut self, value: f32) {
        self.acceleration = clamped(value, self.max_acceleration);
    }

    pub fn set_retract_acceleration(&mut self, value: f32) {
        self.retract_acceleration = clamped(value, self.max_retract_acceleration);
    }

    pub fn set_travel_acceleration(&mut self, value: f32) {
        self.travel_acceleration = clamped(value, self.max_travel_acceleration);
    }
}

fn clamped(value: f32, max: f32) -> f32 {
    if max == 0.0 {
        value
    } else {
        value.min(max)
    }
}
