//! Being ported.
use super::{ExportResult, GCode, GCodeOutputStream, LayerToPrint};
use crate::print::Print;
pub struct WipeTowerIntegration;
impl WipeTowerIntegration {
    pub fn new(_print: &Print<'_>) -> ExportResult<Self> {
        Err("the prime tower is being ported".to_string())
    }
    pub fn next_layer(&mut self) {}
    pub fn enable_timelapse_print(&self) -> bool {
        false
    }
    pub fn set_is_first_print(&mut self, _is: bool) {}
}
impl<'a> GCode<'a> {
    pub(super) fn is_empty_wipe_tower_gcode(&mut self, _extruder_id: i32, _finish_layer: bool) -> ExportResult<bool> {
        Ok(true)
    }
    pub(super) fn wipe_tower_tool_change(&mut self, _extruder_id: i32, _finish_layer: bool) -> ExportResult<String> {
        Ok(String::new())
    }
    pub(super) fn wipe_tower_finalize(&mut self) -> ExportResult<String> {
        Ok(String::new())
    }
    pub(super) fn prime_extruders(&mut self, _file: &mut GCodeOutputStream, _layers: &[(f64, Vec<LayerToPrint<'a>>)]) -> ExportResult<()> {
        Ok(())
    }
}
