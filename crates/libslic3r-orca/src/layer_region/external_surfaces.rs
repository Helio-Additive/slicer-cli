//! LayerRegion.cpp, the steps of `PrintObject::prepare_infill` that work on one region of one layer: the fill surfaces
//! are cut out of the typed slices, and the top, bottom and bridge surfaces grow into the infill around them.

use crate::clipper_utils::{closing_ex, diff_ex, intersection_ex_by_piece, to_polygons, union_ex, ApplySafetyOffset};
use crate::region_expansion::{
    lower_by_src_and_boundary, merge_expansions_into_expolygons, propagate_waves, propagate_waves_ex, wave_seeds, RegionExpansion,
    RegionExpansionEx, RegionExpansionParameters, WaveSeed,
};
use libslic3r::flow::FlowRole;
use libslic3r::geometry::{ExPolygon, ExPolygons};
use libslic3r::layer::LayerRegion;
use libslic3r::libslic3r::EPSILON;
use libslic3r::surface::{Surface, SurfaceType, Surfaces};
use libslic3r::Result;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::layer_region_surfaces::{
    detect_bridge_directions, fill_surfaces_extract_expolygons, get_grouped_bridges, merge_bridges, surface_of, ExpansionZone, SURFACE_TYPES,
};
use libslic3r_snapmaker::libslic3r::{scale_, scaled_epsilon, std_sort};
use libslic3r_snapmaker::perimeter_generator::union_ex_2;

/// LayerRegion.cpp:965-1003 `prepare_fill_surfaces()`. `PrintObject::infill_only_where_needed` is always false. The
/// regions too small for sparse infill are turned solid later, in `process_external_surfaces()`.
pub fn prepare_fill_surfaces(this: &mut LayerRegion) {
    let spiral_mode = this.print_config().engine_options.get().boolean("spiral_mode");
    let config = this.region().config().engine_options.get();
    let top_shell_layers = config.int("top_shell_layers");
    let bottom_shell_layers = config.int("bottom_shell_layers");
    let sparse_infill_density = config.float("sparse_infill_density");

    // if no solid layers are requested, turn top/bottom surfaces to internal
    if !spiral_mode && top_shell_layers == 0 {
        for surface in &mut this.fill_surfaces.surfaces {
            if surface.surface_type == SurfaceType::Top {
                surface.surface_type = SurfaceType::Internal;
            }
        }
    }
    if bottom_shell_layers == 0 {
        for surface in &mut this.fill_surfaces.surfaces {
            if matches!(surface.surface_type, SurfaceType::Bottom | SurfaceType::BottomBridge) {
                surface.surface_type = SurfaceType::Internal;
            }
        }
    }

    if !spiral_mode && (sparse_infill_density - 100.).abs() < EPSILON {
        // Turn all internal sparse infill into solid infill, if sparse_infill_density is 100%
        for surface in &mut this.fill_surfaces.surfaces {
            if surface.surface_type == SurfaceType::Internal {
                surface.surface_type = SurfaceType::InternalSolid;
            }
        }
    }
}

/// LayerRegion.cpp:89-108 `slices_to_fill_surfaces_clipped()`: fills in fill_surfaces by trimming the slices by the
/// cumulative fill_surfaces.
pub fn slices_to_fill_surfaces_clipped(this: &mut LayerRegion) {
    // Trim surfaces by the fill_boundaries.
    this.fill_surfaces.surfaces.clear();
    let fill_boundaries = to_polygons(&this.fill_expolygons);
    for surface_type in SURFACE_TYPES {
        // Collect polygons per surface type.
        let this_surfaces: ExPolygons =
            this.slices.surfaces.iter().filter(|s| s.surface_type == surface_type).map(|s| s.expolygon.clone()).collect();
        if !this_surfaces.is_empty() {
            this.fill_surfaces.append(intersection_ex_by_piece(&this_surfaces, &fill_boundaries, ApplySafetyOffset::No), surface_type);
        }
    }
}

/// LayerRegion.cpp:389-424 `expand_expolygons()`
fn expand_expolygons(expolygons: &[ExPolygon], expansion_zones: &mut [ExpansionZone]) -> (Vec<WaveSeed>, Vec<RegionExpansionEx>) {
    let mut bridge_anchors = Vec::new();
    let mut bridge_expansions = Vec::new();

    let mut processed_bridges_count = 0;
    for expansion_zone in expansion_zones {
        let mut seeds = wave_seeds(expolygons, &expansion_zone.expolygons, expansion_zone.parameters.tiny_expansion, true);
        let mut expansions = propagate_waves_ex(&seeds, &expansion_zone.expolygons, &expansion_zone.parameters);

        for seed in &mut seeds {
            seed.boundary += processed_bridges_count;
        }
        for expansion in &mut expansions {
            expansion.boundary_id += processed_bridges_count;
        }

        expansion_zone.expanded_into = !expansions.is_empty();

        bridge_anchors.append(&mut seeds);
        bridge_expansions.append(&mut expansions);

        processed_bridges_count += expansion_zone.expolygons.len() as u32;
    }
    (bridge_anchors, bridge_expansions)
}

/// LayerRegion.cpp:426-467 `expand_bridges_detect_orientations()`: extracts bridging surfaces from "surfaces", expands them
/// into the zones, detects bridges and trims the zones by the expanded bridges.
fn expand_bridges_detect_orientations(surfaces: &[Surface], expansion_zones: &mut [ExpansionZone], closing_radius: f32) -> Surfaces {
    let mut thickness = -1.;
    let bridge_expolygons = fill_surfaces_extract_expolygons(surfaces, SurfaceType::BottomBridge, &mut thickness);
    if bridge_expolygons.is_empty() {
        return Surfaces::new();
    }

    // Calculate bridge anchors and their expansions in their respective shell region.
    let (mut anchors, mut expansions) = expand_expolygons(&bridge_expolygons, expansion_zones);

    let mut bridges = get_grouped_bridges(bridge_expolygons, &expansions);

    std_sort(&mut anchors, lower_by_src_and_boundary);
    detect_bridge_directions(&anchors, &mut bridges, expansion_zones);

    // Merge the groups with the same group id, produce surfaces by merging source overhangs with their newly expanded
    // anchors.
    std_sort(&mut expansions, |l, r| (l.src_id, l.boundary_id) < (r.src_id, r.boundary_id));
    let out = merge_bridges(&mut bridges, &expansions, closing_radius);

    // Clip by the expanded bridges.
    for expansion_zone in expansion_zones {
        if expansion_zone.expanded_into {
            expansion_zone.expolygons = diff_ex(expansion_zone.expolygons.as_slice(), out.as_slice());
        }
    }
    out
}

/// LayerRegion.cpp:469-514 `expand_merge_surfaces()`
fn expand_merge_surfaces(
    surfaces: &[Surface],
    surface_type: SurfaceType,
    expansion_zones: &mut [ExpansionZone],
    closing_radius: f32,
    bridge_angle: f64,
) -> Surfaces {
    let mut thickness = -1.;
    let src = fill_surfaces_extract_expolygons(surfaces, surface_type, &mut thickness);
    if src.is_empty() {
        return Surfaces::new();
    }

    let mut processed_expolygons_count = 0;
    let mut expansions: Vec<RegionExpansion> = Vec::new();
    for expansion_zone in expansion_zones.iter_mut() {
        let mut zone_expansions = propagate_waves(&src, &expansion_zone.expolygons, &expansion_zone.parameters);
        expansion_zone.expanded_into = !zone_expansions.is_empty();

        for expansion in &mut zone_expansions {
            expansion.boundary_id += processed_expolygons_count;
        }

        processed_expolygons_count += expansion_zone.expolygons.len() as u32;
        expansions.append(&mut zone_expansions);
    }

    let expanded = merge_expansions_into_expolygons(src, expansions);
    // NOTE: The current regularization of the shells can create small unasigned regions in the object (E.G. benchy)
    // without the following closing operation, those regions will stay unfilled and cause small holes in the expanded
    // surface. look for narrow_ensure_vertical_wall_thickness_region_radius filter.
    let expanded = closing_ex(expanded.as_slice(), closing_radius);
    // Trim the zones by the expanded expolygons.
    for expansion_zone in expansion_zones {
        if expansion_zone.expanded_into {
            expansion_zone.expolygons = diff_ex(expansion_zone.expolygons.as_slice(), expanded.as_slice());
        }
    }

    expanded.into_iter().map(|expoly| surface_of(surface_type, Some(bridge_angle), expoly)).collect()
}

/// LayerRegion.cpp:516-653 `process_external_surfaces()`. Its two arguments, the lower layer and the areas of it that are
/// covered, are not read. `trafo_x_axis` are the elements (1, 0) and (0, 0) of the object's transformation.
pub fn process_external_surfaces(this: &mut LayerRegion, layer_height: f64, trafo_x_axis: (f64, f64)) -> Result<()> {
    let config = this.region().config().engine_options.get();

    // Width of the perimeters.
    let mut shell_width: f32;
    let expansion_min: f32;
    let num_perimeters = config.int("wall_loops");
    if num_perimeters > 0 {
        let external_perimeter_flow = this.flow(FlowRole::ExternalPerimeter, layer_height)?;
        let perimeter_flow = this.flow(FlowRole::Perimeter, layer_height)?;
        shell_width = 0.5f32 * external_perimeter_flow.scaled_width() as f32 + external_perimeter_flow.scaled_spacing() as f32;
        shell_width += (perimeter_flow.scaled_spacing() * (num_perimeters - 1) as i64) as f32;
        expansion_min = perimeter_flow.scaled_spacing() as f32;
    } else {
        // TODO: Maybe there is better solution when printing with zero perimeters, but this works reasonably well, given
        // the situation
        shell_width = scaled_epsilon() as f32;
        expansion_min = scaled_epsilon() as f32;
    }

    // Scaled expansions of the respective external surfaces.
    let expansion_top = (shell_width as f64 * 2f64.sqrt()) as f32;
    let expansion_bottom = expansion_top;
    let expansion_bottom_bridge = expansion_top;
    // Expand by waves of expansion_step size (expansion_step is scaled), but with no more steps than
    // max_nr_expansion_steps.
    let expansion_step = scale_(0.1) as f32;
    // Don't take more than max_nr_steps for small expansion_step.
    const MAX_NR_EXPANSION_STEPS: usize = 5;
    let build = |expansion: f32| RegionExpansionParameters::build(expansion, expansion_step, MAX_NR_EXPANSION_STEPS);
    // Radius (with added epsilon) to absorb empty regions emering from regularization of ensuring, viz  const float
    // narrow_ensure_vertical_wall_thickness_region_radius = 0.5f * 0.65f * min_perimeter_infill_spacing;
    let closing_radius = 0.55f32 * 0.65f32 * 1.05f32 * this.flow(FlowRole::SolidInfill, layer_height)?.scaled_spacing() as f32;

    // Expand the top / bottom / bridge surfaces into the shell thickness solid infills.
    let mut layer_thickness = -1.;
    let surfaces = &this.fill_surfaces.surfaces;
    let shells = union_ex(fill_surfaces_extract_expolygons(surfaces, SurfaceType::InternalSolid, &mut layer_thickness).as_slice());
    let sparse = union_ex(fill_surfaces_extract_expolygons(surfaces, SurfaceType::Internal, &mut layer_thickness).as_slice());
    let top_expolygons = union_ex(fill_surfaces_extract_expolygons(surfaces, SurfaceType::Top, &mut layer_thickness).as_slice());
    let expansion_params_into_sparse_infill = build(expansion_min);
    let expansion_params_into_solid_infill = build(expansion_bottom_bridge);

    let zone = |expolygons, parameters| ExpansionZone { expolygons, parameters, expanded_into: false };
    let mut expansion_zones = vec![
        zone(shells, expansion_params_into_solid_infill),
        zone(sparse, expansion_params_into_sparse_infill),
        zone(top_expolygons, expansion_params_into_solid_infill),
    ];

    // ORCA: Relative/Align Bridge Angle
    let custom_angle_deg = config.float("bridge_angle");
    let relative_angle = config.boolean("relative_bridge_angle");
    let custom_angle_rad = std::f64::consts::PI * custom_angle_deg / 180.;
    let align_offset_rad = if config.boolean("align_infill_direction_to_model") { trafo_x_axis.0.atan2(trafo_x_axis.1) } else { 0. };
    let mut bridges = if custom_angle_deg > 0. && !relative_angle {
        let bridge_angle = custom_angle_rad + align_offset_rad;
        expand_merge_surfaces(surfaces, SurfaceType::BottomBridge, &mut expansion_zones, closing_radius, bridge_angle)
    } else {
        expand_bridges_detect_orientations(surfaces, &mut expansion_zones, closing_radius)
    };
    if custom_angle_deg > 0. && relative_angle {
        for bridge_surface in &mut bridges {
            if let Some(bridge_angle) = bridge_surface.bridge_angle.as_mut().filter(|angle| **angle >= 0.) {
                *bridge_angle += custom_angle_rad;
            }
        }
    }

    let with_thickness = |surface_type: SurfaceType, expolygons: ExPolygons| -> Surfaces {
        expolygons
            .into_iter()
            .map(|ex| {
                let mut surface = Surface::new(surface_type, ex);
                surface.thickness = layer_thickness;
                surface
            })
            .collect()
    };
    // The bridges may have trimmed the top surfaces.
    let mut fill_surfaces: Surfaces = surfaces.iter().filter(|s| s.surface_type != SurfaceType::Top).cloned().collect();
    if let Some(top) = expansion_zones.pop() {
        fill_surfaces.extend(with_thickness(SurfaceType::Top, top.expolygons));
    }

    expansion_zones[0].parameters = build(expansion_bottom);
    let bottoms = expand_merge_surfaces(&fill_surfaces, SurfaceType::Bottom, &mut expansion_zones, closing_radius, -1.);

    expansion_zones[0].parameters = build(expansion_top);
    let tops = expand_merge_surfaces(&fill_surfaces, SurfaceType::Top, &mut expansion_zones, closing_radius, -1.);

    // turn too small internal regions into solid regions according to the user setting
    if !this.print_config().engine_options.get().boolean("spiral_mode") && config.float("sparse_infill_density") > 0. {
        // scaling an area requires two calls!
        let min_area = scale_(scale_(config.float("minimum_sparse_infill_area")));
        let (small_regions, sparse): (ExPolygons, ExPolygons) =
            std::mem::take(&mut expansion_zones[1].expolygons).into_iter().partition(|ex_polygon| ex_polygon.area() <= min_area);
        expansion_zones[1].expolygons = sparse;

        if !small_regions.is_empty() {
            expansion_zones[0].expolygons = union_ex_2(&expansion_zones[0].expolygons, &small_regions);
        }
    }

    let mut zones = expansion_zones.into_iter().map(|zone| zone.expolygons);
    let mut fill_surfaces = with_thickness(SurfaceType::InternalSolid, zones.next().unwrap_or_default());
    fill_surfaces.extend(with_thickness(SurfaceType::Internal, zones.next().unwrap_or_default()));
    fill_surfaces.extend(bridges);
    fill_surfaces.extend(bottoms);
    fill_surfaces.extend(tops);
    this.fill_surfaces.surfaces = fill_surfaces;
    Ok(())
}
