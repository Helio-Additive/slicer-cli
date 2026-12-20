//! The planner of the time estimate (GCodeProcessor.cpp:122-400, GCodeProcessor.hpp:327-487): blocks with the speeds at
//! their two ends, and the machine that adds up their times.
//!
//! A product is contracted into the sum it stands in, as the compiler does it for arm64. `sqr()` is a function, so its
//! product is not.

use super::{sqr, ExtrusionRole};
use libslic3r::custom_g_code::Type as CustomGCodeType;
use libslic3r::gcode::g_code_processor::{CustomGCodeTime, EMoveType, G1LinesCacheItem, State};

pub use libslic3r::gcode::g_code_processor::StopTime;

/// GCodeProcessor.hpp:478-485 `TimeProcessor::Planner`. Size of the firmware planner queue. The old 8-bit Marlins usually
/// just managed 16 trapezoidal blocks. Let's be conservative and plan for newer boards with more memory.
pub const PLANNER_QUEUE_SIZE: usize = 64;
/// The firmware recalculates last planner_queue_size trapezoidal blocks each time a new block is added.
/// We are not simulating the firmware exactly, we calculate a sequence of blocks once a reasonable number of blocks
/// accumulate.
pub const PLANNER_REFRESH_THRESHOLD: usize = PLANNER_QUEUE_SIZE * 4;

/// GCodeProcessor.cpp:127-130
fn estimated_acceleration_distance(initial_rate: f32, target_rate: f32, acceleration: f32) -> f32 {
    if acceleration == 0.0 {
        0.0
    } else {
        (sqr(target_rate) - sqr(initial_rate)) / (2.0 * acceleration)
    }
}

/// GCodeProcessor.cpp:132-135
fn intersection_distance(initial_rate: f32, final_rate: f32, acceleration: f32, distance: f32) -> f32 {
    if acceleration == 0.0 {
        0.0
    } else {
        ((2.0 * acceleration).mul_add(distance, -sqr(initial_rate)) + sqr(final_rate)) / (4.0 * acceleration)
    }
}

/// GCodeProcessor.cpp:137-142
fn speed_from_distance(initial_feedrate: f32, distance: f32, acceleration: f32) -> f32 {
    // to avoid invalid negative numbers due to numerical errors
    (2.0 * acceleration).mul_add(distance, sqr(initial_feedrate)).max(0.0).sqrt()
}

/// GCodeProcessor.cpp:144-151. Calculates the maximum allowable speed at this point when you must be able to reach
/// target_velocity using the acceleration within the allotted distance.
pub fn max_allowable_speed(acceleration: f32, target_velocity: f32, distance: f32) -> f32 {
    // to avoid invalid negative numbers due to numerical errors
    (-(2.0 * acceleration)).mul_add(distance, sqr(target_velocity)).max(0.0).sqrt()
}

/// GCodeProcessor.cpp:153-156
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
    // GCodeProcessor.cpp:170-188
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

/// GCodeProcessor.hpp:358-388. Its `remaining_internal_g1_lines` is left out: no call of `process_G1` gives any.
#[derive(Clone, Debug)]
pub struct TimeBlock {
    pub move_type: EMoveType,
    pub role: ExtrusionRole,
    pub g1_line_id: u32,
    pub layer_id: u32,
    /// mm
    pub distance: f32,
    /// mm/s^2
    pub acceleration: f32,
    /// mm/s
    pub max_entry_speed: f32,
    pub safe_feedrate: f32,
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
            role: ExtrusionRole::None,
            g1_line_id: 0,
            layer_id: 0,
            distance: 0.0,
            acceleration: 0.0,
            max_entry_speed: 0.0,
            safe_feedrate: 0.0,
            recalculate: false,
            nominal_length: false,
            prepare_stage: false,
            feedrate_profile: FeedrateProfile::default(),
            trapezoid: Trapezoid::default(),
        }
    }
}

impl TimeBlock {
    /// GCodeProcessor.cpp:190-213
    pub fn calculate_trapezoid(&mut self) {
        self.trapezoid = self.trapezoid_to(self.feedrate_profile.exit);
    }

    /// The trapezoid of the block when it ends with the speed `exit`.
    fn trapezoid_to(&self, exit: f32) -> Trapezoid {
        let FeedrateProfile { entry, cruise, .. } = self.feedrate_profile;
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

        Trapezoid { accelerate_until: accelerate_distance, decelerate_after: accelerate_distance + cruise_distance, cruise_feedrate }
    }

    /// GCodeProcessor.cpp:215-220
    fn time(&self) -> f32 {
        self.trapezoid.acceleration_time(self.feedrate_profile.entry, self.acceleration)
            + self.trapezoid.cruise_time()
            + self.trapezoid.deceleration_time(self.distance, self.acceleration)
    }
}

/// GCodeProcessor.cpp:271-289
fn planner_forward_pass_kernel(prev: &TimeBlock, curr: &mut TimeBlock) {
    // If the previous block is an acceleration block, but it is not long enough to complete the
    // full speed change within the block, we need to adjust the entry speed accordingly. Entry
    // speeds have already been reset, maximized, and reverse planned by reverse planner.
    // If nominal length is true, max junction speed is guaranteed to be reached. No need to recheck.
    if !prev.nominal_length && prev.feedrate_profile.entry < curr.feedrate_profile.entry {
        let entry_speed =
            curr.feedrate_profile.entry.min(max_allowable_speed(-prev.acceleration, prev.feedrate_profile.entry, prev.distance));

        // Check for junction speed change
        if curr.feedrate_profile.entry != entry_speed {
            curr.feedrate_profile.entry = entry_speed;
            curr.recalculate = true;
        }
    }
}

/// GCodeProcessor.cpp:291-306
fn planner_reverse_pass_kernel(curr: &mut TimeBlock, next: &TimeBlock) {
    // If entry speed is already at the maximum entry speed, no need to recheck. Block is cruising.
    // If not, block in state of acceleration or deceleration. Reset entry speed to maximum and
    // check for maximum allowable speed reductions to ensure maximum possible planned speed.
    if curr.feedrate_profile.entry != curr.max_entry_speed {
        // If nominal length true, max junction speed is guaranteed to be reached. Only compute
        // for max allowable speed if block is decelerating and nominal length is false.
        curr.feedrate_profile.entry = if !curr.nominal_length && curr.max_entry_speed > next.feedrate_profile.entry {
            curr.max_entry_speed.min(max_allowable_speed(-curr.acceleration, next.feedrate_profile.entry, curr.distance))
        } else {
            curr.max_entry_speed
        };

        curr.recalculate = true;
    }
}

/// GCodeProcessor.cpp:308-342. The exit speed a trapezoid is calculated for is not kept in the block.
fn recalculate_trapezoids(blocks: &mut [TimeBlock]) {
    for i in 1..blocks.len() {
        let (head, tail) = blocks.split_at_mut(i);
        let (curr, next) = (&mut head[i - 1], &tail[0]);
        // Recalculate if current block entry or exit junction speed has changed.
        if curr.recalculate || next.recalculate {
            // NOTE: Entry and exit factors always > 0 by all previous logic operations.
            curr.trapezoid = curr.trapezoid_to(next.feedrate_profile.entry);
            curr.recalculate = false; // Reset current only to ensure next trapezoid is computed
        }
    }

    // Last/newest block in buffer. Always recalculated.
    if let Some(next) = blocks.last_mut() {
        next.trapezoid = next.trapezoid_to(next.safe_feedrate);
        next.recalculate = false;
    }
}

/// GCodeProcessor.hpp:390-476 `struct TimeMachine`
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
    /// s
    pub time: f32,
    pub stop_times: Vec<StopTime>,
    pub curr: State,
    pub prev: State,
    pub gcode_time: CustomGCodeTime,
    pub blocks: Vec<TimeBlock>,
    pub g1_times_cache: Vec<G1LinesCacheItem>,
    pub moves_time: [f32; EMoveType::Extrude as usize + 1],
    pub roles_time: [f32; ExtrusionRole::COUNT],
    pub layers_time: Vec<f32>,
    /// BBS: prepare stage time before print model, including start gcode time and mostly same with start gcode time
    pub prepare_time: f32,
}

impl Default for TimeMachine {
    /// GCodeProcessor.cpp:240-262 `TimeMachine::reset()`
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
            time: 0.0,
            stop_times: Vec::new(),
            curr: State::default(),
            prev: State::default(),
            gcode_time: CustomGCodeTime::default(),
            blocks: Vec::new(),
            g1_times_cache: Vec::new(),
            moves_time: [0.0; EMoveType::Extrude as usize + 1],
            roles_time: [0.0; ExtrusionRole::COUNT],
            layers_time: Vec::new(),
            prepare_time: 0.0,
        }
    }
}

impl TimeMachine {
    /// GCodeProcessor.cpp:264-269. Simulates firmware st_synchronize() call
    pub fn simulate_st_synchronize(&mut self, additional_time: f32) {
        self.calculate_time(0, additional_time);
    }

    /// GCodeProcessor.cpp:344-400
    pub fn calculate_time(&mut self, keep_last_n_blocks: usize, additional_time: f32) {
        if !self.enabled || self.blocks.len() < 2 {
            return;
        }

        // forward_pass
        for i in 1..self.blocks.len() {
            let (prev, curr) = self.blocks.split_at_mut(i);
            planner_forward_pass_kernel(&prev[i - 1], &mut curr[0]);
        }

        // reverse_pass
        for i in (1..self.blocks.len()).rev() {
            let (curr, next) = self.blocks.split_at_mut(i);
            planner_reverse_pass_kernel(&mut curr[i - 1], &next[0]);
        }

        recalculate_trapezoids(&mut self.blocks);

        let n_blocks_process = self.blocks.len() - keep_last_n_blocks;
        for (i, block) in self.blocks.drain(..n_blocks_process).enumerate() {
            let mut block_time = block.time();
            if i == 0 {
                block_time += additional_time;
            }

            self.time += block_time;
            self.gcode_time.cache += block_time;
            // BBS: don't calculate travel of start gcode into travel time
            if !block.prepare_stage || block.move_type != EMoveType::Travel {
                self.moves_time[block.move_type as usize] += block_time;
            }
            self.roles_time[block.role as usize] += block_time;
            let layer_id = block.layer_id as usize;
            if layer_id >= self.layers_time.len() {
                self.layers_time.resize(layer_id, 0.0);
            }
            self.layers_time[layer_id - 1] += block_time;
            // BBS
            if block.prepare_stage {
                self.prepare_time += block_time;
            }
            self.g1_times_cache.push(G1LinesCacheItem { id: block.g1_line_id, elapsed_time: self.time });
            // update times for remaining time to printer stop placeholders
            let stop = self.stop_times.partition_point(|t| t.g1_line_id < block.g1_line_id);
            if let Some(stop_time) = self.stop_times.get_mut(stop).filter(|t| t.g1_line_id == block.g1_line_id) {
                stop_time.elapsed_time = self.time;
            }
        }
    }

    /// The times of `gcode_time` up to now belong to `code` (GCodeProcessor.cpp:4983-4986).
    pub fn close_custom_gcode_time(&mut self, code: CustomGCodeType) {
        if self.gcode_time.cache != 0.0 {
            self.gcode_time.times.push((code, self.gcode_time.cache));
            self.gcode_time.cache = 0.0;
        }
    }

    // GCodeProcessor.cpp:4891-4948: the acceleration is clamped with the maximum.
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
