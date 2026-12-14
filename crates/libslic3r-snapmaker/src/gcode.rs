//! The files of the C++ directory `GCode/`.

pub mod g_code_processor;
pub mod thumbnails;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod adaptive_pa_interpolator;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod adaptive_pa_processor;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod cooling_buffer;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod extrusion_processor;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod fan_mover;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod pchip_interpolator_helper;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod retract_when_crossing_perimeters;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod small_area_infill_flow_compensator;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod spiral_vase;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod tool_ordering;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod avoid_crossing_perimeters;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod pressure_equalizer;
#[allow(unexpected_cfgs)]
#[cfg(snap_e)]
pub mod seam_placer;
