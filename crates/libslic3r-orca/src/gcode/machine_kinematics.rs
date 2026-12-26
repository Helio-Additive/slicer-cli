//! OrcaSlicer's `GCode/MachineKinematics.cpp` and `.hpp`: the frame contract for emitted movement.
//!
//! GCodeWriter produces points in the *logical placed* frame: plate offsets have already been subtracted, but no
//! machine-specific mapping has been applied. A MachineKinematics turns that into the coordinates actually written to
//! G-code, and answers the questions the writer needs in order to decide which axis words it may omit.

use libslic3r::geometry::Vec3d;

/// MachineKinematics.hpp:23-61 `class MachineKinematics`
pub trait MachineKinematics {
    /// Logical placed point -> emitted machine point.
    fn to_machine(&self, p: Vec3d) -> Vec3d;
    /// True when a move must emit X, Y and Z because omitting a word would be wrong under this mapping.
    fn must_emit_all_axes(&self) -> bool;
    /// True when a lift must be suppressed while the current position is unknown, because _travel_to_z() re-emits the
    /// logical X/Y through this mapping.
    fn suppress_lift_at_unknown_position(&self) -> bool;
    /// True when a G2/G3 arc in the logical XY plane is still the same arc in the machine frame.
    fn supports_arc_moves(&self) -> bool;
    fn set_axis_remap(&mut self, rx: i32, ry: i32, rz: i32);
    fn set_build_volume_max(&mut self, max: Vec3d);
}

/// MachineKinematics.hpp:63-96 `class CartesianKinematics`: axis remap only.
///
/// The remap encodes, per output axis, which source axis feeds it and how: below 3 the source axis r, unchanged; below 6
/// the source axis r-3, negated; else the source axis r-6, reversed within the build volume.
pub struct CartesianKinematics {
    m_remap_x: i32,
    m_remap_y: i32,
    m_remap_z: i32,
    m_build_vol_max: Vec3d,
}

impl Default for CartesianKinematics {
    fn default() -> Self {
        CartesianKinematics { m_remap_x: 0, m_remap_y: 1, m_remap_z: 2, m_build_vol_max: Vec3d::new(0.0, 0.0, 0.0) }
    }
}

impl CartesianKinematics {
    pub fn has_axis_remap(&self) -> bool {
        self.m_remap_x != 0 || self.m_remap_y != 1 || self.m_remap_z != 2
    }

    /// MachineKinematics.cpp:7-18
    fn apply_axis_remap(&self, pos: Vec3d) -> Vec3d {
        if !self.has_axis_remap() {
            return pos;
        }
        let at = |v: &Vec3d, axis: i32| match axis {
            0 => v.x,
            1 => v.y,
            _ => v.z,
        };
        let remap = |r: i32| {
            let axis = r % 3;
            if r < 3 {
                at(&pos, axis)
            } else if r < 6 {
                -at(&pos, axis)
            } else {
                at(&self.m_build_vol_max, axis) - at(&pos, axis)
            }
        };
        Vec3d::new(remap(self.m_remap_x), remap(self.m_remap_y), remap(self.m_remap_z))
    }
}

impl MachineKinematics for CartesianKinematics {
    fn to_machine(&self, p: Vec3d) -> Vec3d {
        self.apply_axis_remap(p)
    }

    fn must_emit_all_axes(&self) -> bool {
        self.has_axis_remap()
    }

    fn suppress_lift_at_unknown_position(&self) -> bool {
        self.has_axis_remap()
    }

    fn supports_arc_moves(&self) -> bool {
        self.m_remap_x == 0 && self.m_remap_y == 1
    }

    fn set_axis_remap(&mut self, rx: i32, ry: i32, rz: i32) {
        self.m_remap_x = rx;
        self.m_remap_y = ry;
        self.m_remap_z = rz;
    }

    fn set_build_volume_max(&mut self, max: Vec3d) {
        self.m_build_vol_max = max;
    }
}
