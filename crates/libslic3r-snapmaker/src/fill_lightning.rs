//! Fill/FillLightning.cpp and the constructor of Fill/Lightning/Generator.cpp for an object. The trees are the shared crate's;
//! what they are grown by is of the widths as Snapmaker Orca reads them, and the lines are joined by `chain_or_connect_infill`.

use crate::config_access::ConfigAccess;
use crate::fill_adaptive::max_nozzle_diameter;
use crate::fill_base::{Fill, FillParams};
use crate::infill_pattern::InfillPattern;
use crate::libslic3r::scale_;
use libslic3r::fill::fill_base::multiline_fill;
use libslic3r::fill::lightning::generator::Generator;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{ExPolygon, Polygons, Polylines};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_object::PrintObject;

/// FillLightning.cpp:9-24 `Filler::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let generator = this.generator.expect("the lightning infill has the trees of its object");
    let layer = generator.get_trees_for_layer(this.base.layer_id);
    let line_overlap = scale_(0.5f64.mul_add(this.base.spacing, -this.base.overlap)) as i64;
    let mut fill_lines = layer.convert_to_lines(&expolygon.to_polygons(), line_overlap);

    // Apply multiline offset if needed
    multiline_fill(&mut fill_lines, &params.shared(), this.base.spacing as f32);

    Fill::chain_or_connect_infill(fill_lines, &expolygon, polylines_out, this.base.spacing, params);
}

/// Lightning/Generator.cpp:73-87 and :115-123: `m_infill_extrusion_width` of the two constructors, of the first region of the
/// object.
pub(crate) fn infill_extrusion_width(print_object: &PrintObject) -> f32 {
    let object_config = print_object.config().engine_options.get();
    let region = print_object.printing_region(0).expect("an object has a region");
    let max_nozzle_diameter = max_nozzle_diameter(print_object);
    let default_infill_extrusion_width = Flow::auto_extrusion_width(FlowRole::Infill, max_nozzle_diameter as f32 as f64);
    let width = scale_(region.config().engine_options.get().float_or_percent("sparse_infill_line_width").get_abs_value(max_nozzle_diameter)) as f32;
    if width as f64 >= EPSILON {
        return width;
    }
    // Orca: fix lightning infill divide by zero when infill line width is set to 0.
    // firstly attempt to set it to the default line width. If that is not provided either, set it to a sane default
    // based on the nozzle diameter.
    let line_width = object_config.float_or_percent("line_width").get_abs_value(max_nozzle_diameter);
    scale_(if line_width < EPSILON { default_infill_extrusion_width } else { line_width }) as f32
}

/// Lightning/Generator.cpp:60-101 `Generator::Generator(const PrintObject &, ...)` over the infill outlines of the layers.
pub fn build_generator(print_object: &PrintObject, infill_outlines: &[Polygons]) -> Generator {
    let infill_extrusion_width = infill_extrusion_width(print_object);
    let region = print_object.printing_region(0).expect("an object has a region");
    let sparse_infill_density = region.config().engine_options.get().float("sparse_infill_density");
    let supporting_radius = ((infill_extrusion_width as i64 * 100) as f64 / sparse_infill_density) as i64;
    let layer_thickness = scale_(print_object.config().engine_options.get().float("layer_height"));
    Generator::new_with_parameters(infill_extrusion_width, supporting_radius, layer_thickness, infill_outlines, &|| {})
}

/// PrintObject.cpp:803-813 `PrintObject::prepare_lightning_infill_data()`
pub fn prepare_lightning_infill_data(print_object: &PrintObject) -> Option<Generator> {
    let has_lightning_infill = (0..print_object.num_printing_regions()).filter_map(|region_id| print_object.printing_region(region_id)).any(|region| {
        let config = region.config().engine_options.get();
        config.float("sparse_infill_density") > 0. && InfillPattern::from_int(config.int("sparse_infill_pattern")) == InfillPattern::Lightning
    });
    has_lightning_infill.then(|| build_generator(print_object, &Generator::infill_outlines_of_object(print_object)))
}
