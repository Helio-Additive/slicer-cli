//! OrcaSlicer's `BeltGCode.cpp` and `.hpp`: what the G-code of a belt printer adds to `GCode`.

use crate::belt_transform::BeltTransformPipeline;
use crate::g_code::{ExportResult, GCode, GCodeOutputStream};
use crate::gcode::belt_kinematics::install_belt_kinematics;
use libslic3r::config::ConfigBase;
use libslic3r::geometry::geometry::eigen::{linear, mat3_mul_vec};
use libslic3r::geometry::geometry::Vec3d;
use libslic3r::geometry::Vec2d;
use libslic3r_snapmaker::config_access::ConfigAccess;

impl GCode<'_> {
    /// BeltGCode.cpp:13-19
    pub(crate) fn init_belt_writer(&mut self) {
        // Axis remap and build volume max are set after this; the kinematics take them over, so the order does not matter.
        install_belt_kinematics(&mut self.m_writer, self.print.config(), false);
        self.m_writer.set_force_normal_lift(true);
    }

    /// BeltGCode.cpp:21-32: the settings the G-code viewer reads back, written outside of the block of the configuration.
    pub(crate) fn write_belt_header(&self, file: &mut GCodeOutputStream) -> ExportResult<()> {
        let config = self.print.config();
        // Slicing rotation: the belt tilt (axis + angle), from which the G-code viewer takes the physical tilt.
        let rotation = self.print.full_print_config().opt_serialize("belt_slice_rotation").map_err(|e| e.to_string())?;
        file.write(&format!("; belt_slice_rotation = {rotation}\n"));
        file.write(&format!("; belt_slice_rotation_angle = {:.1}\n", config.float("belt_slice_rotation_angle")));
        // Machine-frame transform: shear (cot) + scale (1/|sin|) derived from the belt
        // tilt angle (or belt_frame_tilt_angle when decoupled).
        file.write(&format!("; belt_frame_tilt_decouple = {}\n", config.boolean("belt_frame_tilt_decouple") as i32));
        file.write(&format!("; belt_frame_tilt_angle = {:.1}\n", config.float("belt_frame_tilt_angle")));
        Ok(())
    }

    /// BeltGCode.cpp:34-48. The origin of an instance goes through the forward transform, so that the back transform of the
    /// writer finds the position in the model again. The hook of `GCode` does nothing on any other printer.
    pub(crate) fn on_set_origin(&mut self) {
        if !self.is_belt() {
            return;
        }
        let Some(forward) = BeltTransformPipeline::build_forward_transform(&self.m_config) else { return };
        let origin = self.origin();
        let adjusted = mat3_mul_vec(&linear(&forward), &Vec3d::new(origin.x, origin.y, 0.));
        self.set_origin(Vec2d::new(adjusted.x, adjusted.y));
    }
}
