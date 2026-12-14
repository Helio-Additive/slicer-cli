//! LayerRegion.cpp.

use crate::config_access::ConfigAccess;
use crate::perimeter_generator::PerimeterGenerator;
use crate::print_config::enums::FuzzySkinType;
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::ExPolygons;
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::EPSILON;
use libslic3r::region_config::NoiseType;
use libslic3r::surface::Surface;
use libslic3r::{Error, Result};

/// PrintConfig.hpp `enum class PerimeterGeneratorType { Classic, Arachne }`
const PERIMETER_GENERATOR_ARACHNE: i32 = 1;

/// `this->perimeters` and `this->thin_fills` of a region.
pub struct Walls {
    /// One collection per island.
    perimeters: Vec<ExtrusionEntityCollection>,
    thin_fills: Vec<ExtrusionEntityType>,
}

impl Walls {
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
///
/// FIDELITY-NOTE: `perimeter_config` is the region's configuration: the filaments `effective_layer_filament_id` puts into
/// it are other ones only for a mixed filament (`mixed_filament_definitions`).
pub fn make_perimeters(layer: &Layer, region_id: usize, slices: &[Surface], compatible_regions: &[usize], object_layers: Option<&[Layer]>) -> Result<PerimeterOutput> {
    let this = &layer.regions()[region_id];
    let print_config = this.print_config().engine_options.get();
    let region_config = this.region().config().engine_options.get();
    let object_config = this.object_config().engine_options.get();

    // This needs to be in sync with PrintObject::_slice() slicing_mode_normal_below_layer!
    let spiral_mode = print_config.boolean("spiral_mode")
        //FIXME account for raft layers.
        && (layer.id() >= region_config.int("bottom_shell_layers") as usize && layer.print_z >= region_config.float("bottom_shell_thickness") - EPSILON);

    let compatible: Vec<_> =
        compatible_regions.iter().map(|i| &layer.regions()[*i]).map(|r| (r.region().config().engine_options.get(), r.slices.surfaces.as_slice())).collect();
    for (config, _) in &compatible {
        if config.int("fuzzy_skin") != FuzzySkinType::None as i32 && config.int("fuzzy_skin_noise_type") != NoiseType::Classic as i32 {
            return Err(Error::Config("FuzzySkin.cpp get_noise_module(): only the classic fuzzy skin noise is ported; set fuzzy_skin_noise_type to classic".into()));
        }
    }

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
    let region_config = this.region().config().engine_options.get();
    let bridge_flow = region_config.float("bridge_flow");
    let extruder = crate::print_region::extruder(region_config, role).map_err(Error::Config)?;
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
