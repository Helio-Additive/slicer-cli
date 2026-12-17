//! Fill/FillAdaptive.cpp. The octree and the lines in it are the shared crate's; the spacing of the lines is of the widths as
//! Snapmaker Orca reads them, and the lines are joined by `chain_or_connect_infill`.

use crate::config_access::ConfigAccess;
use crate::fill_base::{Fill, FillParams};
use crate::infill_pattern::InfillPattern;
use libslic3r::fill::fill_adaptive::Filler;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{ExPolygon, Polylines};
use libslic3r::print_object::PrintObject;

/// FillAdaptive.cpp:1315-1408 `Filler::_fill_surface_single`
pub(crate) fn fill_surface_single(this: &Fill, params: &FillParams, expolygon: ExPolygon, polylines_out: &mut Polylines) {
    let filler = Filler { z: this.base.z, spacing: this.base.spacing, adapt_fill_octree: this.adapt_fill_octree };
    let all_polylines_with_hooks = filler.lines_with_hooks(&params.shared(), &expolygon);
    Fill::chain_or_connect_infill(all_polylines_with_hooks, &expolygon, polylines_out, this.base.spacing, params);
}

/// FillAdaptive.cpp:276-352 `adaptive_fill_line_spacing`: the line spacing of the adaptive cubic and of the support cubic
/// infill, 0 without one.
pub fn adaptive_fill_line_spacing(print_object: &PrintObject) -> (f64, f64) {
    #[derive(Default)]
    struct Average {
        fill_density: f64,
        infill_extrusion_width: f64,
        cnt: i32,
    }
    let (mut adaptive, mut support) = (Average::default(), Average::default());
    let max_nozzle_diameter = max_nozzle_diameter(print_object);
    let default_infill_extrusion_width = Flow::auto_extrusion_width(FlowRole::Infill, max_nozzle_diameter as f32 as f64);
    for region_id in 0..print_object.num_printing_regions() {
        let Some(region) = print_object.printing_region(region_id) else { continue };
        let config = region.config().engine_options.get();
        let nonempty = config.float("sparse_infill_density") > 0.;
        let average = match InfillPattern::from_int(config.int("sparse_infill_pattern")) {
            InfillPattern::AdaptiveCubic if nonempty => &mut adaptive,
            InfillPattern::SupportCubic if nonempty => &mut support,
            _ => continue,
        };
        // (Does the region have fill surfaces on any layer?)
        let has_infill = print_object.layers().iter().any(|layer| layer.regions().get(region_id).is_some_and(|layerm| !layerm.fill_surfaces.surfaces.is_empty()));
        if has_infill {
            let sparse_infill_line_width = config.float_or_percent("sparse_infill_line_width").get_abs_value(max_nozzle_diameter);
            average.fill_density += config.float("sparse_infill_density");
            average.infill_extrusion_width += if sparse_infill_line_width != 0. { sparse_infill_line_width } else { default_infill_extrusion_width };
            average.cnt += 1;
        }
    }
    let to_line_spacing = |average: Average| {
        if average.cnt > 0 {
            let density = average.fill_density / average.cnt as f64;
            let extrusion_width = average.infill_extrusion_width / average.cnt as f64;
            extrusion_width / ((density / 100.0f32 as f64) * 0.333333333f32 as f64)
        } else {
            0.
        }
    };
    (to_line_spacing(adaptive), to_line_spacing(support))
}

/// `*std::max_element(nozzle_diameters.begin(), nozzle_diameters.end())`
pub(crate) fn max_nozzle_diameter(print_object: &PrintObject) -> f64 {
    print_object.print().config().engine_options.get().floats("nozzle_diameter").iter().copied().fold(f64::NEG_INFINITY, f64::max)
}
