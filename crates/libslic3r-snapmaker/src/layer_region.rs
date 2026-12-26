//! LayerRegion.cpp.

use crate::config_access::ConfigAccess;
use crate::mixed_filament::{mixed_filament_manager, normalize_manual_pattern};
use crate::perimeter_generator::PerimeterGenerator;
use crate::print_region;
use libslic3r::config::ConfigOptionInt;
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::ExPolygons;
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::surface::Surface;
use libslic3r::{Error, Result};

/// What `effective_layer_filament_id` reads of a layer: its id, its `print_z` and its height.
#[derive(Clone, Copy)]
pub struct LayerPlace {
    pub id: usize,
    pub print_z: f64,
    pub height: f64,
}

impl LayerPlace {
    pub fn of(layer: &Layer) -> Self {
        LayerPlace { id: layer.id(), print_z: layer.print_z, height: layer.height }
    }

    fn of_region(layerm: &LayerRegion) -> Self {
        LayerPlace { id: layerm.layer_id(), print_z: layerm.layer_print_z(), height: layerm.layer_height() }
    }
}

/// LayerRegion.cpp:27-47 `unsigned int effective_layer_filament_id(const Layer &layer, unsigned int filament_id)`
pub fn effective_layer_filament_id(print_config: &DynamicPrintConfig, layer: LayerPlace, filament_id: u32) -> u32 {
    let num_physical = print_config.floats("filament_diameter").len();
    // Only an id after the physical filaments can be a mixed one.
    if filament_id as usize <= num_physical || num_physical == 0 {
        return filament_id;
    }
    // Ordinary mixed rows still print with one physical filament per layer even when region collapse is disabled, so
    // geometry / flow decisions must use that effective physical filament to avoid per-layer thin-feature drift.
    mixed_filament_manager(print_config).effective_painted_region_filament_id(
        filament_id,
        num_physical,
        layer.id as i32,
        layer.print_z as f32,
        layer.height as f32,
        0.,
        0.,
        0.2,
    )
}

/// LayerRegion.cpp:49-84 `unsigned int effective_infill_filament_id(const Layer &layer, const PrintRegionConfig &config,
/// unsigned int filament_id)`
fn effective_infill_filament_id(print_config: &DynamicPrintConfig, layer: LayerPlace, config: &DynamicPrintConfig, filament_id: u32) -> u32 {
    let effective = effective_layer_filament_id(print_config, layer, filament_id);
    let num_physical = print_config.floats("filament_diameter").len();
    if effective != filament_id || filament_id as usize <= num_physical || num_physical == 0 {
        return effective;
    }

    let mixed_mgr = mixed_filament_manager(print_config);
    let Some(mixed_row) = mixed_mgr.mixed_filament_from_id(filament_id, num_physical) else { return filament_id };
    if !normalize_manual_pattern(&mixed_row.manual_pattern).contains(',') {
        return filament_id;
    }

    let innermost_perimeter_index = (config.int("wall_loops") - 1).max(0);
    mixed_mgr.resolve_perimeter(filament_id, num_physical, layer.id as i32, innermost_perimeter_index, layer.print_z as f32, layer.height as f32, false)
}

/// LayerRegion.cpp:88-102 `unsigned int LayerRegion::extruder(FlowRole role) const`, `config` the region's.
pub fn extruder_of(print_config: &DynamicPrintConfig, config: &DynamicPrintConfig, layer: LayerPlace, role: FlowRole) -> std::result::Result<u32, String> {
    let filament_id = print_region::extruder(config, role)?;
    Ok(if role == FlowRole::Infill || role == FlowRole::SolidInfill {
        effective_infill_filament_id(print_config, layer, config, filament_id)
    } else {
        effective_layer_filament_id(print_config, layer, filament_id)
    })
}

/// `LayerRegion::extruder(FlowRole role) const`
pub fn extruder(this: &LayerRegion, role: FlowRole) -> Result<u32> {
    extruder_of(this.print_config().engine_options.get(), this.region().config().engine_options.get(), LayerPlace::of_region(this), role).map_err(Error::Config)
}

/// LayerRegion.cpp:114-139 `Flow LayerRegion::flow(FlowRole role, double layer_height) const`
pub fn flow(this: &LayerRegion, role: FlowRole, layer_height: f64) -> Result<Flow> {
    print_region::flow_with_extruder(
        this.print_config().engine_options.get(),
        this.object_config().engine_options.get(),
        this.region().config().engine_options.get(),
        role,
        layer_height,
        this.layer_id() == 0,
        extruder(this, role)?,
    )
    .map_err(Error::Config)
}

/// PrintConfig.hpp `enum class PerimeterGeneratorType { Classic, Arachne }`
const PERIMETER_GENERATOR_ARACHNE: i32 = 1;

/// `this->perimeters` and `this->thin_fills` of a region.
pub struct Walls {
    /// One collection per island.
    perimeters: Vec<ExtrusionEntityCollection>,
    thin_fills: Vec<ExtrusionEntityType>,
}

impl Walls {
    pub fn new(perimeters: Vec<ExtrusionEntityCollection>, thin_fills: Vec<ExtrusionEntityType>) -> Self {
        Self { perimeters, thin_fills }
    }

    /// Stores the walls the way the shared layer region keeps them: the walls of all islands one after the other, and
    /// beside them which belong to one island.
    pub fn store(self, layerm: &mut LayerRegion) {
        for mut island in self.perimeters {
            let base = layerm.perimeters.entities.len();
            layerm.perimeters.entities.append(&mut island.entities);
            layerm.perimeter_islands.push((base..layerm.perimeters.entities.len(), island));
        }
        layerm.thin_fills.entities.extend(self.thin_fills);
    }
}

/// What `LayerRegion::make_perimeters` writes: to the region itself, and through its two last arguments.
pub struct PerimeterOutput {
    pub walls: Walls,
    pub fill_surfaces: Vec<Surface>,
    pub fill_no_overlap: ExPolygons,
}

/// LayerRegion.cpp:182-238 `void LayerRegion::make_perimeters(const SurfaceCollection &slices, const LayerRegionPtrs
/// &compatible_regions, SurfaceCollection* fill_surfaces, ExPolygons* fill_no_overlap)` of the region `region_id` of
/// `layer`.
pub fn make_perimeters(layer: &Layer, region_id: usize, slices: &[Surface], compatible_regions: &[usize], object_layers: Option<&[Layer]>) -> Result<PerimeterOutput> {
    let this = &layer.regions()[region_id];
    let print_config = this.print_config().engine_options.get();
    let region_config = this.region().config().engine_options.get();
    let object_config = this.object_config().engine_options.get();
    let mut perimeter_config = std::borrow::Cow::Borrowed(region_config);
    for key in ["wall_filament", "sparse_infill_filament", "solid_infill_filament"] {
        let filament_id = region_config.int(key).max(0);
        let effective = effective_layer_filament_id(print_config, LayerPlace::of(layer), filament_id as u32) as i32;
        if effective != region_config.int(key) {
            perimeter_config.to_mut().set_key_value(key, Box::new(ConfigOptionInt::with_value(effective)));
        }
    }

    // This needs to be in sync with PrintObject::_slice() slicing_mode_normal_below_layer!
    let spiral_mode = print_config.boolean("spiral_mode")
        //FIXME account for raft layers.
        && (layer.id() >= region_config.int("bottom_shell_layers") as usize && layer.print_z >= region_config.float("bottom_shell_thickness") - EPSILON);

    let compatible: Vec<_> =
        compatible_regions.iter().map(|i| &layer.regions()[*i]).map(|r| (r.region().config().engine_options.get(), r.slices.surfaces.as_slice())).collect();

    let mut g = PerimeterGenerator::new(
        // input:
        slices,
        compatible,
        layer.height,
        layer.slice_z,
        this.flow(FlowRole::Perimeter, layer.height)?,
        &perimeter_config,
        object_config,
        print_config,
        spiral_mode,
    );

    // Cummulative sum of polygons over all the regions.
    g.lower_slices = this.lower_slices.as_ref();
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

    if object_config.int("wall_generator") == PERIMETER_GENERATOR_ARACHNE && !spiral_mode {
        g.process_arachne();
    } else {
        g.process_classic();
    }
    Ok(PerimeterOutput { walls: Walls { perimeters: g.loops, thin_fills: g.gap_fill }, fill_surfaces: g.fill_surfaces, fill_no_overlap: g.fill_no_overlap })
}

/// LayerRegion.cpp:140-161 `Flow LayerRegion::bridging_flow(FlowRole role, bool thick_bridge) const`
pub fn bridging_flow(this: &LayerRegion, role: FlowRole, thick_bridge: bool, layer_height: f64) -> Result<Flow> {
    let bridge_flow = this.region().config().engine_options.get().float("bridge_flow");
    let extruder = extruder(this, role)?;
    let nozzle_diameter = this.print_config().engine_options.get().float_at("nozzle_diameter", extruder.wrapping_sub(1) as usize) as f32;
    if thick_bridge {
        // The old Slic3r way (different from all other slicers): Use rounded extrusions.
        // Applies default bridge spacing.
        let dmr = bridge_flow.sqrt() as f32 * nozzle_diameter;
        Ok(Flow::bridging_flow(dmr as f64, nozzle_diameter as f64))
    } else {
        // The same way as other slicers: Use normal extrusions. Apply bridge_flow while maintaining the original spacing.
        Ok(this.flow(role, layer_height)?.with_flow_ratio(bridge_flow)?)
    }
}
