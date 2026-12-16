//! Snapmaker Orca's `GCode/WipeTowerHelper.cpp`: the outline and the meshes of a prime tower with ribs, the least depth of
//! a tower of a given height, and the move that brings a box inside another one.
//!
//! Bambu Studio has the same five functions, body for body, and the same `min_depth_per_height` in its class `WipeTower`,
//! so the shared crate's port of them is the port of this file too. The engine's pinned source calls them for the preview
//! of the desktop app (`WipeTowerData::construct_mesh`, which the G-code does not read).

pub use libslic3r::gcode::wipe_tower::WipeTower as WipeTowerHelper;
