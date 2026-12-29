//! OrcaSlicer's `GCode/BeltKinematics.cpp` and `.hpp`: the machine frame of a belt printer. For each emitted point:
//! `machine = MachineFrameTransform(axis_remap(BeltBackTransform(logical)))`.
//!
//! The map without the back-transform (`world_coordinates`) serves the generators of the pressure advance calibration.

use super::belt_back_transform::BeltBackTransform;
use super::machine_frame_transform::MachineFrameTransform;
use super::machine_kinematics::{CartesianKinematics, MachineKinematics};
use crate::g_code_writer::GCodeWriter;
use libslic3r::geometry::{geometry, Vec3d};
use libslic3r_snapmaker::config_access::ConfigAccess;

/// BeltKinematics.hpp:29-49 `class BeltKinematics`
pub struct BeltKinematics {
    base: CartesianKinematics,
    m_back_transform: BeltBackTransform,
    m_machine_frame: MachineFrameTransform,
    /// The points are on the belt already: the slicing rotation is not undone.
    m_world_coordinates: bool,
}

impl MachineKinematics for BeltKinematics {
    /// BeltKinematics.cpp:17-22
    fn to_machine(&self, p: Vec3d) -> Vec3d {
        let back = if self.m_world_coordinates {
            p
        } else {
            let back = self.m_back_transform.apply(geometry::Vec3d::new(p.x, p.y, p.z));
            Vec3d::new(back.x, back.y, back.z)
        };
        let base = self.base.to_machine(back);
        let machine = self.m_machine_frame.apply(geometry::Vec3d::new(base.x, base.y, base.z));
        Vec3d::new(machine.x, machine.y, machine.z)
    }

    /// A belt writer has always emitted full XYZ on every move, whether or not any individual stage reports itself active.
    fn must_emit_all_axes(&self) -> bool {
        true
    }

    fn suppress_lift_at_unknown_position(&self) -> bool {
        true
    }

    /// The machine frame shears and scales, so a circle is an ellipse in machine coordinates and G2/G3 cannot describe it.
    fn supports_arc_moves(&self) -> bool {
        false
    }

    fn set_axis_remap(&mut self, rx: i32, ry: i32, rz: i32) {
        self.base.set_axis_remap(rx, ry, rz);
    }

    fn set_build_volume_max(&mut self, max: Vec3d) {
        self.base.set_build_volume_max(max);
    }
}

/// BeltKinematics.cpp:24-27: install a belt machine frame on a GCodeWriter. Any axis remap and build volume already configured on
/// the writer are carried over.
pub fn install_belt_kinematics<C: ConfigAccess + ?Sized>(writer: &mut GCodeWriter, config: &C, world_coordinates: bool) {
    writer.set_kinematics(Box::new(BeltKinematics {
        base: CartesianKinematics::default(),
        m_back_transform: BeltBackTransform::new(config),
        m_machine_frame: MachineFrameTransform::new(config),
        m_world_coordinates: world_coordinates,
    }));
}
