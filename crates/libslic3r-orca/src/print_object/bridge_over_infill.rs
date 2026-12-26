//! PrintObject.cpp:3062-4274 `PrintObject::bridge_over_infill()`. What OrcaSlicer's does as Snapmaker Orca's is there.

use super::adaptive_infill::prepare_adaptive_infill_data;
use crate::adaptive_infill_field::prepare_adaptive_infill_fields;
use crate::clipper_utils::*;
use crate::fill::{generate_sparse_infill_polylines_for_anchoring, FilledObject};
use crate::infill_pattern::InfillPattern;
use libslic3r::fill::fill_adaptive::RegionOctrees;
use libslic3r::fill::lightning::generator::Generator;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::ex_polygon::ExPolygonArea;
use libslic3r::geometry::polygon::{get_extents_polygons, to_polylines};
use libslic3r::geometry::{deg2rad, get_extents, to_lines_polylines, BoundingBox, ExPolygon, ExPolygons, Line, Polygon, Polygons, Polylines};
use libslic3r::layer::Layer;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::surface::{Surface, SurfaceType};
use libslic3r::{Coord, Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::infill_pattern::InfillPattern as SnapmakerInfillPattern;
use libslic3r_snapmaker::libslic3r::{scale_, scaled_epsilon};
use libslic3r_snapmaker::print_object::{flow, printing_region_config, surfaces_to_polygons, throw_if_canceled, EBL_APPLY_TO_ALL, EBL_INTERNAL_BRIDGE_ONLY};
use libslic3r_snapmaker::print_object_bridge_over_infill::{
    additional_ensuring_areas, areas_of_layer, candidates_over, cluster_layers, determine_bridging_angle, expand_solid_over_lightning,
    layer_stands_on_lightning, presorted_candidates, put_bridges_in_layer, restore_fill_surfaces, second_internal_bridge_layer_with, thick_bridging_flow,
    AreasOfLayer, BridgeScan, CandidateSurface, SurfacesByLayer, IBF_DISABLED,
};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn region_config(layer: &Layer, region_id: usize) -> &DynamicPrintConfig {
    layer.regions()[region_id].region().config().engine_options.get()
}

fn has_lightning_pattern(layer: &Layer, region_id: usize) -> bool {
    InfillPattern::from_int(region_config(layer, region_id).int("sparse_infill_pattern")) == InfillPattern::Lightning
}

/// PrintObject.cpp:3062-3085. Whether a fill surface of the layer with the given id prints at full density, by the density
/// Fill.cpp gives its type, once bridge_over_infill() and combine_infill() have run.
fn prints_dense(surface: &Surface, region_config: &DynamicPrintConfig, object_config: &DynamicPrintConfig, layer_id: usize) -> bool {
    let bridges_are_dense = || region_config.float("bridge_density") == 100. && object_config.float("internal_bridge_density") == 100.;
    match surface.surface_type {
        SurfaceType::Internal => region_config.float("sparse_infill_density") == 100.,
        SurfaceType::Top => region_config.float("top_surface_density") == 100.,
        SurfaceType::Bottom => region_config.float("bottom_surface_density") == 100.,
        SurfaceType::BottomBridge => region_config.float("bridge_density") == 100.,
        // Elephant foot compensation thins it on the layers just above the first, and combining infill leaves voids below
        // the top layer of each group. Where it lies over sparse infill, bridge_over_infill() turns it into an internal bridge.
        SurfaceType::InternalSolid => {
            !(region_config.boolean("infill_combination")
                || (object_config.float("elefant_foot_layers_density") < 100.
                    && layer_id > 0
                    && layer_id <= object_config.int("elefant_foot_compensation_layers") as usize))
                && bridges_are_dense()
        }
        SurfaceType::InternalBridge | SurfaceType::SecondInternalBridge | SurfaceType::InternalAfterExternalBridge => bridges_are_dense(),
        _ => false,
    }
}

/// This method applies bridge flow to the first internal solid layer above sparse infill.
pub fn bridge_over_infill(this: &mut PrintObject) -> Result<()> {
    // Orca:
    // Detect use of lightning infill. Moved earlier in the function to pass to the gather and filter surfaces threads.
    let has_lightning_infill = (0..this.num_printing_regions())
        .any(|i| InfillPattern::from_int(printing_region_config(this, i).int("sparse_infill_pattern")) == InfillPattern::Lightning);

    // SECTION to gather and filter surfaces for expanding, and then cluster them by layer
    let layers = &this.layers;
    let object_config = this.config.engine_options.get();
    let candidate_surfaces = PrintObject::parallel_for(layers.len(), |lidx| gather_candidates(layers, lidx, object_config))?;
    let surfaces_by_layer: SurfacesByLayer = candidate_surfaces.into_iter().enumerate().filter(|(_, c)| !c.is_empty()).collect();

    // LIGHTNING INFILL SECTION - If lightning infill is used somewhere, we check the areas that are going to be bridges, and those that rely on the
    // lightning infill under them get expanded. This somewhat helps to ensure that most of the extrusions are anchored to the lightning infill at the ends.
    let lightning_generator = if has_lightning_infill { lightning_infill_section(this, &surfaces_by_layer) } else { None };

    // SECTION to generate infill polylines
    let octrees = {
        let mut surfaces_w_layer = Vec::new();
        for (lidx, candidates) in &surfaces_by_layer {
            let layer = &this.layers[*lidx];
            for c in candidates {
                surfaces_w_layer.push((&layer.regions()[c.region].fill_surfaces.surfaces[c.original_surface], layer));
            }
        }
        prepare_adaptive_infill_data(this, &surfaces_w_layer)?
    };
    this.engine_infill_fields = prepare_adaptive_infill_fields(this)?;
    let infill_lines = generate_infill_lines(this, &surfaces_by_layer, &octrees, lightning_generator.as_ref())?;
    this.region_fill_octrees = Some(std::sync::Arc::new(octrees));
    throw_if_canceled(this)?;

    // cluster layers by depth needed for thick bridges. Each cluster is to be processed by single thread sequentially, so that bridges cannot appear one on another
    let clustered_layers_for_threads = cluster_layers(&this.layers, &surfaces_by_layer)?;

    let expanded = {
        let this = &*this;
        let object = FilledObject::new(this);
        PrintObject::parallel_for(clustered_layers_for_threads.len(), |cluster_idx| {
            expand_candidates_of_cluster(&this.layers, &object, &clustered_layers_for_threads[cluster_idx], &surfaces_by_layer, &infill_lines)
        })?
    };
    let surfaces_by_layer: SurfacesByLayer = expanded.into_iter().flatten().collect();
    throw_if_canceled(this)?;

    let additional_ensuring_areas = additional_ensuring_areas(&this.layers, &surfaces_by_layer)?;
    this.parallel_for_layers(|lidx, layer| {
        if surfaces_by_layer.contains_key(&lidx) || surfaces_by_layer.contains_key(&(lidx + 1)) {
            put_bridges_in_layer(layer, surfaces_by_layer.get(&lidx).map_or(&[], Vec::as_slice), &additional_ensuring_areas[lidx])?;
        }
        Ok(())
    })?;
    throw_if_canceled(this)?;

    // ORCA: Create a second internal bridge layer above the first bridge layer.
    let extra_bridge_layer = this.config.engine_options.get().int("enable_extra_bridge_layer");
    if extra_bridge_layer == EBL_APPLY_TO_ALL || extra_bridge_layer == EBL_INTERNAL_BRIDGE_ONLY {
        second_internal_bridge_layer_with(this, &join_dropped_solid_infill)?;
        // ORCA: Interim workaround - for now the new stSecondInternalBridge surfaces are re-classified
        // back to an internal bridge. As a starting point, this improves bridging reliability as it extrudes
        // two external bridge layers.
        for layer in &mut this.layers {
            for region in layer.regions_mut() {
                for surf in &mut region.fill_surfaces.surfaces {
                    if surf.surface_type == SurfaceType::SecondInternalBridge {
                        surf.surface_type = SurfaceType::InternalBridge;
                    }
                }
            }
        }
    }
    Ok(())
}

/// PrintObject.cpp:4207-4217. ORCA: solid infill that neither opening keeps would leave a hole. Pieces sharing more than half a
/// line of edge with the second bridge join it, and the rest are still dropped.
fn join_dropped_solid_infill(s: &Surface, overlap: &mut ExPolygons, leftover: &[ExPolygon], offset_distance: f32) {
    if s.surface_type != SurfaceType::InternalSolid {
        return;
    }
    let bridge_grown = offset_ex(overlap.as_slice(), 2f32 * scaled_epsilon() as f32);
    let min_contact = 0.5 * offset_distance as f64 * 2. * scaled_epsilon();
    for ep in diff_ex(diff_ex(&s.expolygon, overlap.as_slice()).as_slice(), leftover) {
        if intersection_ex(std::slice::from_ref(&ep), bridge_grown.as_slice()).as_slice().area() > min_contact {
            overlap.push(ep);
        }
    }
    *overlap = union_ex(overlap.as_slice());
}

/// PrintObject.cpp:3122-3210: the parts of the internal solid surfaces of a layer that are worth bridging.
fn gather_candidates(layers: &[Layer], lidx: usize, object_config: &DynamicPrintConfig) -> Result<Vec<CandidateSurface>> {
    if lidx == 0 {
        return Ok(Vec::new());
    }
    let layer = &layers[lidx];
    let lower_layer = &layers[lidx - 1];
    let spacing = flow(layer, 0, FlowRole::SolidInfill)?.scaled_spacing() as f64;
    // unsupported area will serve as a filter for polygons worth bridging.
    let mut unsupported_area = Polygons::new();
    let mut lower_layer_solids = Polygons::new();
    // Whether every fill surface of the lower layer prints at full density, which the early-out below needs. Kept
    // apart from the unchanged rule for what counts as a solid to expand.
    let mut dense_below = true;
    for (region_id, region) in lower_layer.regions().iter().enumerate() {
        // initially consider the whole layer unsupported, but also gather solid layers to later cut off supported parts
        unsupported_area.extend(to_polygons(&region.fill_expolygons));
        let region_config = region_config(lower_layer, region_id);
        let is_solid = region_config.float("sparse_infill_density") == 100.;
        for surface in &region.fill_surfaces.surfaces {
            if surface.surface_type != SurfaceType::Internal || is_solid {
                lower_layer_solids.extend(surface.expolygon.to_polygons());
            }
            dense_below = dense_below && prints_dense(surface, region_config, object_config, lower_layer.id());
        }
    }
    unsupported_area = closing(unsupported_area.as_slice(), scaled_epsilon() as f32);

    // Orca:
    // Don't filter small internal unsupported areas if the user has requested so.
    let dont_filter_internal_bridges = object_config.int("dont_filter_internal_bridges");
    let expansion_multiplier = if dont_filter_internal_bridges != IBF_DISABLED { 1. } else { 3. };
    // By expanding the lower layer solids, we avoid making bridges from the tiny internal overhangs that are (very likely) supported by previous layer solids
    // NOTE that we cannot filter out polygons worth bridging by their area, because sometimes there is a very small internal island that will grow into large hole
    lower_layer_solids = shrink(&lower_layer_solids, (1. * spacing) as f32); // first remove thin regions that will not support anything
    // By shrinking the unsupported area, we avoid making bridges from narrow ensuring region along perimeters.
    unsupported_area = shrink(&unsupported_area, (expansion_multiplier * spacing) as f32);
    // Then expand the solids back (opening), and further for parts supported by internal solids. Over a lower layer
    // printed at full density the expansion nearly always covers everything, which diff_expanded() proves at a
    // fraction of the cost.
    let reach = ((1. + expansion_multiplier) * spacing) as f32;
    unsupported_area = if dense_below {
        diff_expanded(&unsupported_area, &lower_layer_solids, reach)
    } else {
        diff(unsupported_area.as_slice(), expand(lower_layer_solids.as_slice(), reach).as_slice())
    };

    Ok(candidates_over(layer, &unsupported_area, spacing, dont_filter_internal_bridges))
}

/// PrintObject.cpp:3217-3340, the section for lightning infill: the generator of the lightning infill built on solid areas
/// grown around the bridges. The fill surfaces are given back as they were.
fn lightning_infill_section(this: &mut PrintObject, surfaces_by_layer: &SurfacesByLayer) -> Option<Generator> {
    // ORCA: Two-phase split. The first phase reads the original surfaces of the layer below, the second changes the layers.
    let needs_lightning_expansion: Vec<usize> =
        surfaces_by_layer.keys().copied().filter(|&lidx| layer_stands_on_lightning(&this.layers, lidx, has_lightning_pattern)).collect();
    let mut backup_surfaces = Vec::new();
    for lidx in needs_lightning_expansion {
        expand_solid_over_lightning(&mut this.layers[lidx], lidx, &surfaces_by_layer[&lidx], &mut backup_surfaces);
    }

    // Use the modified surfaces to generate expanded lightning anchors
    let lightning_generator = crate::fill_lightning::prepare_lightning_infill_data(this);
    this.lightning_infill_outlines = lightning_generator.as_ref().map(|_| Generator::infill_outlines_of_object(this));

    restore_fill_surfaces(this, backup_surfaces);
    lightning_generator
}

/// PrintObject.cpp:3342-3385: the lines of the sparse infill of the layers below the candidates. The trees of a lightning
/// generator are not shared between threads, so with one the layers are gone over one after the other.
fn generate_infill_lines(
    this: &PrintObject,
    surfaces_by_layer: &SurfacesByLayer,
    octrees: &RegionOctrees,
    lightning_generator: Option<&Generator>,
) -> Result<BTreeMap<usize, Polylines>> {
    let object = FilledObject::new(this);
    let layers_to_generate_infill: Vec<usize> = surfaces_by_layer.keys().map(|lidx| lidx - 1).collect();
    let layers = &this.layers;
    let generate = |lidx: usize, generator: Option<&Generator>| generate_sparse_infill_polylines_for_anchoring(&layers[lidx], &object, Some(octrees), generator);
    let lines = if lightning_generator.is_some() {
        layers_to_generate_infill.iter().map(|&lidx| generate(lidx, lightning_generator)).collect::<Result<Vec<_>>>()?
    } else {
        PrintObject::parallel_for(layers_to_generate_infill.len(), |job_idx| generate(layers_to_generate_infill[job_idx], None))?
    };
    Ok(layers_to_generate_infill.into_iter().zip(lines).collect())
}

/// PrintObject.cpp:3565-3745 `construct_anchored_polygon`
fn construct_anchored_polygon(bridged_area: Polygons, anchors: Vec<Line>, bridging_flow: &Flow, bridging_angle: f64, scan_spacing: Coord, restore_anchors: bool) -> Polygons {
    // Orca: A repaired boundary may already overlap its anchor by one flow width.
    // Include that overlap in the search so restoring rounded corners does not
    // extend every already anchored section into the next sparse infill cell.
    let overlap = if restore_anchors { (bridging_flow.scaled_width() as f64 + scaled_epsilon()) as Coord } else { 0 };
    let scan = BridgeScan { spacing: scan_spacing, overlap, only_anchors_in_reach: true };
    libslic3r_snapmaker::print_object_bridge_over_infill::construct_anchored_polygon(bridged_area, anchors, bridging_flow, bridging_angle, &scan)
}

/// `split_near`, PrintObject.cpp:3862-3868: the polygons near the box, and the others.
fn split_near(polys: Polygons, bbox: &BoundingBox) -> (Polygons, Polygons) {
    polys.into_iter().partition(|p: &Polygon| get_extents_polygons(std::slice::from_ref(p)).overlap(bbox))
}

/// PrintObject.cpp:3750-4027, the body of the parallel loop over the clusters: the candidates of the layers of a cluster
/// grown to their anchors.
fn expand_candidates_of_cluster(
    layers: &[Layer],
    object: &FilledObject,
    cluster: &[usize],
    surfaces_by_layer: &SurfacesByLayer,
    infill_lines: &BTreeMap<usize, Polylines>,
) -> Result<Vec<(usize, Vec<CandidateSurface>)>> {
    let mut done: Vec<(usize, Vec<CandidateSurface>)> = Vec::with_capacity(cluster.len());
    for &lidx in cluster {
        let layer = &layers[lidx];
        let candidates = presorted_candidates(&surfaces_by_layer[&lidx]);
        let AreasOfLayer { deep_infill_area, internal_unsupported_area, mut expansion_area, lightning_area, total_fill_area, total_top_area, anchors } =
            areas_of_layer(layers, lidx, &candidates, &done, &infill_lines[&(lidx - 1)], has_lightning_pattern)?;

        let mut expanded_surfaces: Vec<CandidateSurface> = Vec::with_capacity(candidates.len());
        // The expanded fill boundary depends only on the bridging flow, and total_fill_area is not
        // modified below, so build it once per spacing rather than once per candidate.
        let mut boundary_by_spacing: BTreeMap<Coord, Polylines> = BTreeMap::new();
        for candidate in candidates {
            let region_config = region_config(layer, candidate.region);
            let turning_pattern =
                matches!(InfillPattern::from_int(region_config.int("sparse_infill_pattern")), InfillPattern::HilbertCurve | InfillPattern::OctagramSpiral);
            let flow = thick_bridging_flow(layer, candidate.region)?;
            let scaled_spacing = flow.scaled_spacing();
            let expanded_polys = expand(candidate.new_polys.as_slice(), scaled_spacing as f32);
            // deep_infill_area and internal_unsupported_area cover the whole layer; only their part under
            // this candidate can change the results, so they are clipped to its box first.
            let mut bridge_components = Vec::new();
            if !expanded_polys.is_empty() {
                let bbox = get_extents_polygons(&expanded_polys).inflated(scaled_epsilon());
                bridge_components = intersection_ex(expanded_polys.as_slice(), clip_near(deep_infill_area.as_slice(), &bbox).as_slice());
            }
            // Orca: Filter whole bridge areas so their holes remain holes.
            bridge_components.retain(|component: &ExPolygon| {
                let component = std::slice::from_ref(component);
                let bbox = get_extents(component).inflated(scaled_epsilon());
                !intersection_ex(component, clip_near(internal_unsupported_area.as_slice(), &bbox).as_slice()).is_empty()
            });
            let area_to_be_bridge = to_polygons(&bridge_components);

            if area_to_be_bridge.is_empty() {
                continue;
            }

            // Not split like the cut of expansion_area below: the whole limiting area is grown by 30% of the spacing,
            // which merges neighbouring polygons, and any of its boundary can anchor the bridge.
            let limiting_area = union_2(&area_to_be_bridge, &expansion_area);

            let mut boundary_plines = boundary_by_spacing
                .entry(scaled_spacing)
                .or_insert_with(|| to_polylines(&expand(total_fill_area.as_slice(), 1.3f32 * scaled_spacing as f32)))
                .clone();
            boundary_plines.extend(to_polylines(&expand(limiting_area.as_slice(), 0.3f32 * scaled_spacing as f32)));

            let mut bridging_angle = -1.;
            if !anchors.is_empty() && turning_pattern {
                // Orca: Keep adjacent bridges over Hilbert/Octagram aligned despite
                // their many local turning directions. Use the lower layer's rotation,
                // since that is the infill supporting the bridge, not the current layer's.
                let lower_layer = &layers[lidx - 1];
                // Orca: Apply the configured direction only if the same region has
                // sparse infill below this bridge. A height modifier may put another
                // pattern underneath, requiring the geometry-based fallback below.
                let lower_region = &lower_layer.regions()[candidate.region];
                let internal_below = surfaces_to_polygons(lower_region.fill_surfaces.filter_by_type(SurfaceType::Internal));
                if !intersection(area_to_be_bridge.as_slice(), internal_below.as_slice()).is_empty() {
                    bridging_angle = object.calculate_infill_rotation_angle(
                        lower_layer.id(),
                        region_config.float("infill_direction"),
                        region_config.string("sparse_infill_rotate_template"),
                    )? + 0.5 * PI;
                    // Orca: Apply model alignment as infill generation does, then normalize
                    // the undirected bridge angle to [0, PI), including negative rotations.
                    if region_config.boolean("align_infill_direction_to_model") {
                        let (m10, m00) = object.trafo_x_axis();
                        bridging_angle += m10.atan2(m00);
                    }
                    bridging_angle %= PI;
                    if bridging_angle < 0. {
                        bridging_angle += PI;
                    }
                }
            }
            // Orca: A different region below (e.g. a height modifier) needs the actual anchor
            // directions. When there are no sparse anchors, use the expansion boundaries.
            if bridging_angle < 0. {
                // (The pattern is one that Snapmaker Orca's function has no case for: OrcaSlicer's has no cases.)
                let anchors = to_lines_polylines(if anchors.is_empty() { &boundary_plines } else { &anchors });
                bridging_angle = determine_bridging_angle(&area_to_be_bridge, &anchors, SnapmakerInfillPattern::Line, 0.);
            }

            // Orca: Preserve the user's absolute or relative internal bridge angle
            // override after automatic direction selection.
            let internal_bridge_angle = region_config.float("internal_bridge_angle");
            if internal_bridge_angle > 0. {
                let custom_angle_rad = deg2rad(internal_bridge_angle);
                if region_config.boolean("relative_bridge_angle") {
                    bridging_angle += custom_angle_rad;
                } else {
                    bridging_angle = custom_angle_rad;
                    if region_config.boolean("align_infill_direction_to_model") {
                        let (m10, m00) = object.trafo_x_axis();
                        bridging_angle += m10.atan2(m00);
                    }
                }
            }

            // Orca: Changing the bridge direction must not change its physical supports.
            // Extend to actual sparse infill or the existing boundary anchors, never to
            // a synthetic grid that merely has the same nominal angle and spacing.
            boundary_plines.extend(anchors.iter().cloned());
            if !lightning_area.is_empty() && !intersection(area_to_be_bridge.as_slice(), lightning_area.as_slice()).is_empty() {
                boundary_plines = intersection_pl(boundary_plines.as_slice(), expand(area_to_be_bridge.as_slice(), scale_(10.) as f32).as_slice());
            }
            // Orca: Use four samples per extrusion spacing for Hilbert/Octagram so the
            // reconstructed boundary follows rounded anchors instead of cutting corners.
            // Keep the original step for other patterns and at least one coordinate unit
            // after integer division. This changes boundary accuracy, not infill density.
            let scan_spacing = 1.max(scaled_spacing / if turning_pattern { 4 } else { 1 });
            let boundary_lines = to_lines_polylines(&boundary_plines);
            let mut bridging_area = construct_anchored_polygon(area_to_be_bridge.clone(), boundary_lines.clone(), &flow, bridging_angle, scan_spacing, false);

            // Check collision with other expanded surfaces
            {
                let tmp_expanded_area = expand(bridging_area.as_slice(), (3.0 * scaled_spacing as f64) as f32);
                let tmp_expanded_bbox = get_extents_polygons(&tmp_expanded_area);
                // Surfaces whose boxes miss each other cannot intersect, which is most pairs on a busy layer.
                if let Some(s) = expanded_surfaces.iter().find(|s| {
                    get_extents_polygons(&s.new_polys).overlap(&tmp_expanded_bbox)
                        && !intersection(s.new_polys.as_slice(), tmp_expanded_area.as_slice()).is_empty()
                }) {
                    bridging_angle = s.bridge_angle;
                    // Orca: Retain the same sampling accuracy when matching a nearby
                    // bridge's direction; rebuilding must not lose the curved supports.
                    bridging_area = construct_anchored_polygon(area_to_be_bridge, boundary_lines.clone(), &flow, bridging_angle, scan_spacing, false);
                }
            }

            // Orca: Keep fine details for better anchoring
            bridging_area = opening(bridging_area.as_slice(), scaled_spacing as f32 * 0.75f32);
            bridging_area = closing(bridging_area.as_slice(), scaled_spacing as f32);
            // Orca: Opening/closing can pull rounded bridge ends away from their real
            // supports. Restore those contacts after smoothing, preserving the cleaned
            // area and the selected angle; do not smooth the restored contacts again.
            if turning_pattern && !bridging_area.is_empty() {
                let restored = construct_anchored_polygon(bridging_area.clone(), boundary_lines, &flow, bridging_angle, scan_spacing, true);
                bridging_area = union_2(&bridging_area, &restored);
            }
            // Each of these meets one bridge with the whole layer, so the layer side is first cut down to the
            // bridge's box (and expansion_area split as above); the result is the same.
            if !bridging_area.is_empty() {
                let bridging_bbox = get_extents_polygons(&bridging_area).inflated(scaled_epsilon());
                bridging_area = intersection(bridging_area.as_slice(), clip_near(limiting_area.as_slice(), &bridging_bbox).as_slice());
                bridging_area = intersection(bridging_area.as_slice(), clip_near(total_fill_area.as_slice(), &bridging_bbox).as_slice());
                bridging_area = diff(bridging_area.as_slice(), clip_near(total_top_area.as_slice(), &bridging_bbox).as_slice());
            }
            if !bridging_area.is_empty() {
                let (cut, mut kept) = split_near(expansion_area, &get_extents_polygons(&bridging_area).inflated(scaled_epsilon()));
                kept.extend(diff(cut.as_slice(), bridging_area.as_slice()));
                expansion_area = kept;
            }

            expanded_surfaces.push(CandidateSurface { new_polys: bridging_area, bridge_angle: bridging_angle, ..candidate });
        }
        done.push((lidx, expanded_surfaces));
    }
    Ok(done)
}
