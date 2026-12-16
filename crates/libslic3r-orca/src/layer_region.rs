//! OrcaSlicer's LayerRegion.cpp.

mod external_surfaces;
pub use external_surfaces::{prepare_fill_surfaces, process_external_surfaces, slices_to_fill_surfaces_clipped};

use crate::perimeter_generator::PerimeterGenerator;
use crate::print_config::{is_bbl_printer, nozzle_diameter_for_filament};
use crate::print_region;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::EPSILON;
use libslic3r::surface::Surface;
use libslic3r::{Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::layer_region::{PerimeterOutput, Walls};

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

/// PrintConfig.hpp:482 `enum class PerimeterGeneratorType { Classic, Arachne }`
const PERIMETER_GENERATOR_ARACHNE: i32 = 1;

/// LayerRegion.cpp:110-174 `void LayerRegion::make_perimeters(const SurfaceCollection &slices, const LayerRegionPtrs
/// &compatible_regions, SurfaceCollection* fill_surfaces, ExPolygons* fill_no_overlap)` of the region `region_id` of
/// `layer`.
pub fn make_perimeters(layer: &Layer, region_id: usize, slices: &[Surface], compatible_regions: &[usize], object_layers: Option<&[Layer]>) -> Result<PerimeterOutput> {
    let this = &layer.regions()[region_id];
    let print_config = this.print_config().engine_options.get();
    let region_config = this.region().config().engine_options.get();
    let object_config = this.object_config().engine_options.get();
    // This needs to be in sync with PrintObject::_slice() slicing_mode_normal_below_layer!
    let spiral_mode = print_config.boolean("spiral_mode")
        //FIXME account for raft layers.
        && (layer.id() >= region_config.int("bottom_shell_layers") as usize && layer.print_z >= region_config.float("bottom_shell_thickness") - EPSILON);

    let model_rotation_rad = if region_config.boolean("align_infill_direction_to_model") {
        let (m10, m00) = layer.object_trafo_x_axis;
        m10.atan2(m00)
    } else {
        0.
    };

    let compatible: Vec<_> =
        compatible_regions.iter().map(|i| &layer.regions()[*i]).map(|r| (r.region().config().engine_options.get(), r.slices.surfaces.as_slice())).collect();

    // Cumulative sum of polygons over all the regions, less what the lower layer could not print.
    let lower_slices;

    let mut g = PerimeterGenerator::new(
        // input:
        slices,
        compatible,
        layer.height,
        layer.slice_z,
        this.flow(FlowRole::Perimeter, layer.height)?,
        region_config,
        object_config,
        print_config,
        spiral_mode,
        model_rotation_rad,
    );

    g.upper_slices = this.upper_slices.as_ref();
    // `this->layer()->upper_layer->get_region(region_id)->slices`
    g.upper_slices_same_region = object_layers.and_then(|layers| {
        let this_layer = layers.iter().position(|l| l.id() == layer.id())?;
        Some(layers.get(this_layer + 1)?.regions()[region_id].slices.surfaces.as_slice())
    });

    g.layer_id = layer.id() as i32;
    g.ext_perimeter_flow = this.flow(FlowRole::ExternalPerimeter, layer.height)?;
    g.overhang_flow = this.bridging_flow(FlowRole::Perimeter, object_config.boolean("thick_bridges"), layer.height)?;
    g.solid_infill_flow = this.flow(FlowRole::SolidInfill, layer.height)?;

    if let Some(lslices) = &this.lower_slices {
        lower_slices = g.printable_slices(lslices);
        g.lower_slices = Some(&lower_slices);
    }

    if object_config.int("wall_generator") == PERIMETER_GENERATOR_ARACHNE && !spiral_mode {
        g.process_arachne();
    } else {
        g.process_classic();
    }
    Ok(PerimeterOutput { walls: Walls::new(g.loops, g.gap_fill), fill_surfaces: g.fill_surfaces, fill_no_overlap: g.fill_no_overlap })
}
