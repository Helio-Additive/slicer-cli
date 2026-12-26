//! The limits of the machine the time estimate plans with (GCodeProcessor.cpp:7931-8185): the feedrate, the acceleration and
//! the jerk of each axis, and the junction deviation of Marlin 2 and of Klipper.

use super::kinematics::{State, TimeBlock};
use super::{get_option_value, sqr, sqr_f64, E, X, Y, Z};
use crate::print_config::enums::GCodeFlavor;
use libslic3r::gcode::g_code_processor::MachineLimits;
use std::f64::consts::PI;

/// What the limits of one time mode are read from.
#[derive(Clone, Copy)]
pub(super) struct Limits<'a> {
    pub machine_limits: &'a MachineLimits,
    /// `machine_max_junction_deviation`, which the shared limits have no place for
    pub junction_deviation: &'a [f32],
    pub flavor: GCodeFlavor,
    pub mode: usize,
    /// `m_machine_config_idx`: the arrays of the speeds and accelerations hold two modes for each kind of nozzle.
    pub machine_idx: usize,
    /// `get_acceleration(mode)`
    pub acceleration: f32,
}

impl Limits<'_> {
    pub fn minimum_feedrate(&self, feedrate: f32) -> f32 {
        Self::minimum(&self.machine_limits.machine_min_extruding_rate, self.mode, feedrate)
    }

    pub fn minimum_travel_feedrate(&self, feedrate: f32) -> f32 {
        Self::minimum(&self.machine_limits.machine_min_travel_rate, self.mode, feedrate)
    }

    fn minimum(option: &[f32], mode: usize, feedrate: f32) -> f32 {
        if option.is_empty() {
            return feedrate;
        }
        feedrate.max(get_option_value(option, mode))
    }

    /// `get_axis_max_feedrate(mode, axis, m_machine_config_idx)`
    pub fn axis_max_feedrate(&self, axis: usize) -> f32 {
        let l = self.machine_limits;
        let options = [&l.machine_max_speed_x, &l.machine_max_speed_y, &l.machine_max_speed_z, &l.machine_max_speed_e];
        get_option_value(options[axis], self.machine_idx * 2 + self.mode)
    }

    /// `get_axis_max_acceleration(mode, axis, m_machine_config_idx)`
    pub fn axis_max_acceleration(&self, axis: usize) -> f32 {
        self.axis_max_acceleration_of(axis, self.machine_idx)
    }

    fn axis_max_acceleration_of(&self, axis: usize, machine_idx: usize) -> f32 {
        let l = self.machine_limits;
        let options =
            [&l.machine_max_acceleration_x, &l.machine_max_acceleration_y, &l.machine_max_acceleration_z, &l.machine_max_acceleration_e];
        get_option_value(options[axis], machine_idx * 2 + self.mode)
    }

    /// GCodeProcessor.cpp:7994-8013
    fn axis_max_jerk_with_jd(&self, axis: usize) -> f32 {
        let jd = get_option_value(self.junction_deviation, self.mode);
        if jd <= 0.0 {
            return 0.0;
        }

        let axis_max_acc = self.axis_max_acceleration_of(axis, 0);
        let mut effective_acc = self.acceleration;
        if axis_max_acc > 0.0 {
            effective_acc = if effective_acc > 0.0 { effective_acc.min(axis_max_acc) } else { axis_max_acc };
        }
        if effective_acc <= 0.0 {
            return 0.0;
        }

        (jd * effective_acc * 2.5).sqrt()
    }

    /// GCodeProcessor.cpp:8143-8159
    pub fn axis_max_jerk(&self, axis: usize) -> f32 {
        if self.flavor == GCodeFlavor::GcfMarlinFirmware && get_option_value(self.junction_deviation, self.mode) > 0.0 {
            return self.axis_max_jerk_with_jd(axis);
        }
        let l = self.machine_limits;
        get_option_value([&l.machine_max_jerk_x, &l.machine_max_jerk_y, &l.machine_max_jerk_z, &l.machine_max_jerk_e][axis], self.mode)
    }

    /// GCodeProcessor.cpp:8161-8185
    pub fn xyz_max_jerk(&self) -> [f32; 3] {
        [X, Y, Z].map(|axis| self.axis_max_jerk(axis))
    }

    /// GCodeProcessor.cpp:8020-8041
    pub fn get_junction_deviation(&self) -> f32 {
        // Klipper derives junction deviation from the live toolhead acceleration,
        // before a move is constrained by Z or extruder limits.
        if self.flavor == GCodeFlavor::GcfKlipper {
            // machine_max_jerk_x holds the square corner velocity; process_SET_VELOCITY_LIMIT() writes it.
            let scv = get_option_value(&self.machine_limits.machine_max_jerk_x, self.mode);
            if scv <= 0.0 || self.acceleration <= 0.0 {
                return 0.0;
            }
            return sqr(scv) * (2.0f32.sqrt() - 1.0) / self.acceleration;
        }

        // Marlin 2 plans with junction deviation only when M205 J > 0; classic jerk leaves it at 0.
        if self.flavor == GCodeFlavor::GcfMarlinFirmware {
            return get_option_value(self.junction_deviation, self.mode);
        }

        0.0
    }

    /// GCodeProcessor.cpp:8043-8056
    fn calc_junction_acceleration(&self, block: &TimeBlock, junction_unit_vec: [f32; 4]) -> f32 {
        let mut junction_acceleration = block.acceleration;
        for (a, unit) in junction_unit_vec.into_iter().enumerate() {
            if unit == 0.0 {
                continue;
            }
            let axis_max_acceleration = self.axis_max_acceleration(a);
            if axis_max_acceleration > 0.0 {
                junction_acceleration = junction_acceleration.min((axis_max_acceleration / unit).abs());
            }
        }
        junction_acceleration
    }

    #[allow(clippy::excessive_precision)]
    /// GCodeProcessor.cpp:8059-8141: the speed at the junction of `prev` and `curr` by the junction deviation, negative on a
    /// machine with the classic jerk. `previous` is the block before, when there is one that moved.
    pub fn calc_vmax_junction_deviation(&self, block: &TimeBlock, prev: &State, curr: &State, previous: Option<&TimeBlock>) -> f32 {
        if self.flavor == GCodeFlavor::GcfKlipper {
            return klipper_vmax_junction(block, prev, curr, previous);
        }
        let junction_deviation = self.get_junction_deviation();
        if junction_deviation <= 0.0 {
            return -1.0; // classic jerk machine, the caller keeps its own computation
        }
        if previous.is_none() {
            return 0.0; // starts from rest, the planner raises this on the reverse pass
        }

        // Unit vectors over XYZE keep this a cosine. Scaling by 1 / XYZ distance
        // leaves an E term that makes extruding corners appear straighter.
        // Marlin normalizes over XYZE; the Klipper branch above uses XYZ only.
        let mut junction_cos_theta = dot4(prev.jd_unit_vec.map(|v| -v), curr.jd_unit_vec);
        if junction_cos_theta > 0.999999 {
            return 0.0; // the path doubles back, the machine has to stop
        }
        junction_cos_theta = junction_cos_theta.max(-0.999999); // guards the division below

        let sin_theta_d2 = (0.5 * (1.0 - junction_cos_theta)).sqrt(); // always positive
        let junction_vec: [f32; 4] = std::array::from_fn(|a| curr.jd_unit_vec[a] - prev.jd_unit_vec[a]);
        let junction_vec_norm = dot4(junction_vec, junction_vec).sqrt();
        let junction_unit_vec = if junction_vec_norm > 0.0 { junction_vec.map(|v| v / junction_vec_norm) } else { [0.0; 4] };
        let junction_acceleration = self.calc_junction_acceleration(block, junction_unit_vec);

        let mut vmax_junction_sqr = (junction_acceleration * junction_deviation * sin_theta_d2) / (1.0 - sin_theta_d2);

        // Marlin's JD_HANDLE_SMALL_SEGMENTS: a short move through a shallow corner is treated as an arc and
        // capped by the centripetal acceleration it needs.
        if block.distance < 1.0 && junction_cos_theta < -0.7071067812 {
            // Fast acos(-t), max. error +-0.033rad. MinMax polynomial by W. Randolph Franklin:
            // https://wrf.ecse.rpi.edu/Research/Short_Notes/arcsin/onlyelem.html
            const COEFFICIENTS: [f32; 6] = [-242.7199627, 262.8130562, -131.1123477, 29.66153956, -1.451838349, 0.032843707];
            let neg: f32 = if junction_cos_theta < 0.0 { -1.0 } else { 1.0 };
            let t = neg * junction_cos_theta;
            let asinx = COEFFICIENTS.into_iter().fold(84.31466202f32, |sum, coefficient| t.mul_add(sum, coefficient));
            let junction_theta = neg.mul_add(asinx, (0.5 * PI) as f32); // acos(-t), bottoms out at 0.033
            vmax_junction_sqr = vmax_junction_sqr.min((block.distance * junction_acceleration) / junction_theta);
        }

        // Never faster than either of the two moves the junction joins.
        vmax_junction_sqr.min(sqr(block.feedrate_profile.cruise).min(sqr(prev.feedrate))).sqrt()
    }
}

/// GCodeProcessor.cpp:8063-8095, the junction of Klipper
fn klipper_vmax_junction(block: &TimeBlock, prev: &State, curr: &State, previous: Option<&TimeBlock>) -> f32 {
    /// `isZero()` of a vector of floats
    fn is_zero(v: [f32; 3]) -> bool {
        v.iter().all(|c| c.abs() <= 1e-5)
    }

    let Some(previous) = previous.filter(|_| !is_zero(curr.enter_direction) && !is_zero(prev.exit_direction)) else { return 0.0 };
    let mut limit = sqr_f64(block.feedrate_profile.cruise as f64).min(sqr_f64(prev.feedrate as f64));
    let extrude_ratio_change = (curr.axis_feedrate[E] / curr.feedrate as f64 - prev.axis_feedrate[E] / prev.feedrate as f64).abs();
    // Klipper's instantaneous_corner_velocity defaults to 1 mm/s.
    // It is independent of machine_max_jerk_e; custom firmware values
    // cannot be inferred from the slicer's jerk setting.
    if extrude_ratio_change > 0.0 {
        limit = limit.min(sqr_f64(1.0 / extrude_ratio_change));
    }
    // Recover directions from the double-precision axis velocities: float
    // unit vectors lose the angle between nearly collinear short segments.
    let direction = |state: &State| {
        let [x, y, z, _] = state.axis_feedrate;
        let squared_norm = (x * x + y * y) + z * z;
        if squared_norm > 0.0 {
            [x, y, z].map(|v| v / squared_norm.sqrt())
        } else {
            [x, y, z]
        }
    };
    let (prev_direction, curr_direction) = (direction(prev), direction(curr));
    // `Vec3d::dot()`: the first two products are a packet, the last one is fused to their sum.
    let dot = prev_direction[2].mul_add(curr_direction[2], prev_direction[0] * curr_direction[0] + prev_direction[1] * curr_direction[1]);
    let cosine = (-dot).clamp(-1.0, 1.0);
    let sin_half = (0.5 * (1.0 - cosine)).sqrt();
    let cos_half = (0.5 * (1.0 + cosine)).sqrt();
    if sin_half < 1.0 && cos_half > 0.0 {
        let radius = sin_half / (1.0 - sin_half);
        let half_tan = 0.5 * sin_half / cos_half;
        for block in [block, previous] {
            let acceleration = block.acceleration as f64;
            limit = limit.min(radius * block.junction_deviation as f64 * acceleration).min(half_tan * block.distance as f64 * acceleration);
        }
    }
    limit.sqrt() as f32
}

/// `Vec4f::dot()` and `Vec4f::squaredNorm()`: one packet, whose halves are added.
pub(super) fn dot4(a: [f32; 4], b: [f32; 4]) -> f32 {
    (a[0] * b[0] + a[1] * b[1]) + (a[2] * b[2] + a[3] * b[3])
}
