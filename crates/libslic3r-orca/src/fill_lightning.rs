//! Fill/FillLightning.cpp and the constructor of Fill/Lightning/Generator.cpp for an object. The trees are the shared crate's;
//! OrcaSlicer reads the angles of their branches from the configuration, and rounds and clips the lines.

use crate::clipper_utils::*;
use crate::fill_base::{join_cut_outlines, multiline_fill, Fill, FillParams};
use crate::fill_corner_smoothing::smooth_polylines_corners;
use crate::infill_pattern::InfillPattern;
use libslic3r::fill::lightning::generator::Generator;
use libslic3r::geometry::{ExPolygon, Polygons, Polylines};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_object::PrintObject;
use libslic3r::Coord;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::fill_lightning::infill_extrusion_width;
use libslic3r_snapmaker::libslic3r::scale_;
use std::f64::consts::PI;

/// FillLightning.cpp:18-48 `Filler::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let generator = this.generator.expect("the lightning infill has the trees of its object");
    let layer = generator.get_trees_for_layer(this.base.layer_id);
    let line_overlap = scale_(0.5f64.mul_add(this.base.spacing, -this.base.overlap)) as Coord;
    let mut fill_lines = layer.convert_to_lines(&expolygon.to_polygons(), line_overlap);

    // Orca: round the turns of the branches. Hairpins are left sharp, as they cannot be rounded, and
    // the reach is capped: cutting a corner moves the branch, and a branch is as long as the object
    // rather than as long as one cell of a pattern, so half of a leg would merge it with its neighbour
    // instead of rounding the turn between them. Half the distance between two branches keeps them
    // apart. With more than one line per infill wall the branches are printed as outlines drawn around
    // them, and the outlines of branches that run into each other merge into a single one; moving a
    // branch by more than a fraction of its printed width breaks such an outline up into separate
    // loops, so that width bounds the reach as well.
    let branch_width = this.scaled_spacing() * params.multiline as f64;
    let branch_spacing = branch_width / (params.density as f64).max(EPSILON);
    let max_reach = 0.5 * if params.multiline > 1 { branch_width } else { branch_spacing };
    smooth_polylines_corners(&mut fill_lines, params.corner_smoothing(), max_reach);

    // Apply multiline offset if needed
    multiline_fill(&mut fill_lines, params, this.base.spacing as f32);

    let mut fill_lines = intersection_pl(fill_lines.as_slice(), &expolygon);
    join_cut_outlines(&mut fill_lines, params);

    // Pellet printers (GingerSlicer): as one path, keep the line along the wall on layers with few branches.
    let connect_params = FillParams { sparse_wall_lining: params.connect_polygons, ..params.clone() };
    Fill::chain_or_connect_infill(fill_lines, &expolygon, polylines_out, this.base.spacing, &connect_params);
}

/// Lightning/Generator.cpp:90-125 `Generator::Generator(const PrintObject &, ...)` over the infill outlines of the layers.
pub fn build_generator(print_object: &PrintObject, infill_outlines: &[Polygons]) -> Generator {
    let infill_extrusion_width = infill_extrusion_width(print_object);
    let region = print_object.printing_region(0).expect("an object has a region");
    let region_config = region.config().engine_options.get();
    let n_multiline = region_config.int("fill_multiline") as Coord;
    let supporting_radius = ((infill_extrusion_width as Coord * 100 * n_multiline) as f64 / region_config.float("sparse_infill_density")) as Coord;
    let layer_thickness = scale_(print_object.config().engine_options.get().float("layer_height"));
    let angles = ["lightning_overhang_angle", "lightning_prune_angle", "lightning_straightening_angle"].map(|key| region_config.float(key) * PI / 180.0);
    Generator::new_with_angles(infill_extrusion_width, supporting_radius, layer_thickness, angles, infill_outlines, &|| {})
}

/// PrintObject.cpp:1262-1272 `PrintObject::prepare_lightning_infill_data()`
pub fn prepare_lightning_infill_data(print_object: &PrintObject) -> Option<Generator> {
    let has_lightning_infill = (0..print_object.num_printing_regions()).filter_map(|region_id| print_object.printing_region(region_id)).any(|region| {
        let config = region.config().engine_options.get();
        config.float("sparse_infill_density") > 0. && InfillPattern::from_int(config.int("sparse_infill_pattern")) == InfillPattern::Lightning
    });
    has_lightning_infill.then(|| build_generator(print_object, &Generator::infill_outlines_of_object(print_object)))
}
