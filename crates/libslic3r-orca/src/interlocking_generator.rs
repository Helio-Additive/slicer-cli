//! OrcaSlicer's Interlocking/InterlockingGenerator.cpp: Snapmaker Orca's text but for the settings it makes nothing with.

use crate::print_region;
use libslic3r::flow::FlowRole;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_object::PrintObject;
use libslic3r::Result;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::interlocking_generator::generate_interlocking_structure_with;

/// InterlockingGenerator.cpp:26-65 `void InterlockingGenerator::generate_interlocking_structure(PrintObject* print_object,
/// const ThrowOnCancel& throw_on_cancel)`
pub fn generate_interlocking_structure(print_object: &mut PrintObject) -> Result<()> {
    let config = print_object.config().engine_options.get();
    // ORCA: Skip interlocking if the beam is too thin, too short, or the layer count is less than 1.
    if !config.boolean("interlocking_beam")
        || config.int("interlocking_beam_layer_count") < 1
        || config.int("interlocking_depth") < 1
        || config.float("interlocking_beam_width") < EPSILON
    {
        return Ok(());
    }
    generate_interlocking_structure_with(print_object, &|print_config, config, region| {
        let role = FlowRole::ExternalPerimeter;
        let flow = print_region::flow_of(print_config, config, region, role, 0.1, false)?;
        Ok((print_region::extruder(region, role)?, flow.scaled_width()))
    })
}
