//! OrcaSlicer's LayerRegion.cpp.

use crate::print_config::{is_bbl_printer, nozzle_diameter_for_filament};
use crate::print_region;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::layer::LayerRegion;
use libslic3r::{Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;

/// LayerRegion.cpp:52-55 `Flow LayerRegion::flow(FlowRole role, double layer_height) const`
pub fn flow(this: &LayerRegion, role: FlowRole, layer_height: f64) -> Result<Flow> {
    print_region::flow_of(
        this.print_config().engine_options.get(),
        this.object_config().engine_options.get(),
        this.region().config().engine_options.get(),
        role,
        layer_height,
        this.layer_id() == 0,
    )
    .map_err(Error::Config)
}

/// LayerRegion.cpp:57-87 `Flow LayerRegion::bridging_flow(FlowRole role, bool thick_bridge) const`
pub fn bridging_flow(this: &LayerRegion, role: FlowRole, thick_bridge: bool, layer_height: f64) -> Result<Flow> {
    let print_config = this.print_config().engine_options.get();
    let region_config = this.region().config().engine_options.get();
    // Here this->extruder(role) - 1 may underflow to MAX_INT, but then the get_at() will fall back to zero'th element, so everything is all right.
    let extruder = print_region::extruder(region_config, role).map_err(Error::Config)?;
    let nozzle_diameter = nozzle_diameter_for_filament(print_config, extruder as i32, is_bbl_printer(print_config)) as f32;
    let bridge_width = region_config.float_or_percent("bridge_line_width").get_abs_value(f64::from(nozzle_diameter));
    let has_bridge_width = bridge_width > 0.;
    let bridge_flow_ratio = region_config.float("bridge_flow");

    if thick_bridge {
        // The old Slic3r way (different from all other slicers): Use rounded extrusions.
        // Get the configured nozzle_diameter for the extruder associated to the flow role requested.
        let mut thread_diameter = if has_bridge_width { bridge_width as f32 } else { nozzle_diameter };
        if bridge_flow_ratio > 0. {
            thread_diameter *= bridge_flow_ratio.sqrt() as f32;
        }
        Ok(Flow::bridging_flow(f64::from(thread_diameter), f64::from(nozzle_diameter)))
    } else {
        // The same way as other slicers: Use normal extrusions. Apply bridge_flow while maintaining the original spacing.
        let mut base_flow = flow(this, role, layer_height)?;
        if has_bridge_width {
            base_flow = Flow::new(f64::from(bridge_width as f32), base_flow.height(), f64::from(nozzle_diameter))?;
        }
        Ok(base_flow.with_flow_ratio(bridge_flow_ratio)?)
    }
}
