//! PrintObject.cpp:2216-3224 `PrintObject::bridge_over_infill()`.

use crate::clipper_utils::{
    closing, closing_ex, diff, diff_ex, diff_ex_safety, expand, intersection, intersection_ex, intersection_ex_safety, intersection_pl,
    offset_ex, opening, shrink, shrink_ex, to_polygons, union_2, union_ex, union_ex_polygons, union_safety_offset, union_safety_offset_ex,
};
use crate::config_access::ConfigAccess;
use crate::fill::{generate_sparse_infill_polylines_for_anchoring, ObjectOfLayers};
use crate::infill_pattern::InfillPattern;
use crate::libslic3r::{scale_, scaled_epsilon, std_sort, SCALING_FACTOR};
use crate::print_object::{
    flow, printing_region_config, surfaces_append, surfaces_to_expolygons, surfaces_to_polygons, throw_if_canceled, EBL_APPLY_TO_ALL,
    EBL_INTERNAL_BRIDGE_ONLY,
};
use libslic3r::aabb_tree_lines::LinesDistancer;
use libslic3r::clipper::libcxx_sort;
use libslic3r::fill::lightning::generator::Generator;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::polygon::{get_extents_polygons, to_lines_polygons, to_polylines};
use libslic3r::geometry::{area_polygons, get_extents_lines, to_lines_polylines, BoundingBox, ExPolygon, ExPolygons, Line, Point, Points, Polygon, Polygons, Polylines};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_object::PrintObject;
use libslic3r::surface::{Surface, SurfaceType, Surfaces};
use libslic3r::surface_collection::SurfaceCollection;
use libslic3r::Result;
use std::collections::BTreeMap;
use std::f64::consts::PI;

// PrintConfig.hpp:199-201 `enum InternalBridgeFilter`
pub const IBF_DISABLED: i32 = 0;
const IBF_NOFILTER: i32 = 2;

/// PrintObject.cpp:2219-2238 `struct CandidateSurface`. The layer is the key of the map the candidate is in.
#[derive(Clone)]
pub struct CandidateSurface {
    /// Index of the surface in the fill surfaces of the region.
    pub original_surface: usize,
    pub new_polys: Polygons,
    /// Index of the region in its layer.
    pub region: usize,
    pub bridge_angle: f64,
}

pub type SurfacesByLayer = BTreeMap<usize, Vec<CandidateSurface>>;

/// `LayerRegion::bridging_flow(frSolidInfill, true)`
pub fn thick_bridging_flow(layer: &Layer, region_id: usize) -> Result<Flow> {
    layer.regions()[region_id].bridging_flow(FlowRole::SolidInfill, true, layer.height)
}

/// Whether the region of the layer has sparse infill of the lightning pattern.
fn has_lightning_pattern(layer: &Layer, region_id: usize) -> bool {
    InfillPattern::from_int(layer.regions()[region_id].region().config().engine_options.get().int("sparse_infill_pattern")) == InfillPattern::Lightning
}

pub(crate) fn bridge_over_infill(this: &mut PrintObject) -> Result<()> {
    // Orca:
    // Detect use of lightning infill. Moved earlier in the function to pass to the gather and filter surfaces threads.
    let has_lightning_infill = (0..this.num_printing_regions())
        .any(|i| InfillPattern::from_int(printing_region_config(this, i).int("sparse_infill_pattern")) == InfillPattern::Lightning);

    // SECTION to gather and filter surfaces for expanding, and then cluster them by layer
    let dont_filter_internal_bridges = this.config.engine_options.get().int("dont_filter_internal_bridges");
    let layers = &this.layers;
    let candidate_surfaces = PrintObject::parallel_for(layers.len(), |lidx| gather_candidates(layers, lidx, dont_filter_internal_bridges))?;
    let surfaces_by_layer: SurfacesByLayer = candidate_surfaces.into_iter().enumerate().filter(|(_, c)| !c.is_empty()).collect();

    // LIGHTNING INFILL SECTION - If lightning infill is used somewhere, we check the areas that are going to be bridges, and those that rely on the
    // lightning infill under them get expanded. This somewhat helps to ensure that most of the extrusions are anchored to the lightning infill at the ends.
    let lightning_generator = if has_lightning_infill { lightning_infill_section(this, &surfaces_by_layer)? } else { None };

    // SECTION to generate infill polylines
    let octrees = {
        let mut surfaces_w_bottom_z = Vec::new();
        for (lidx, candidates) in &surfaces_by_layer {
            let layer = &this.layers[*lidx];
            for c in candidates {
                surfaces_w_bottom_z
                    .push((&layer.regions()[c.region].fill_surfaces.surfaces[c.original_surface].expolygon, layer.bottom_z() as f32));
            }
        }
        this.prepare_adaptive_infill_data_of_spacing(&surfaces_w_bottom_z, crate::fill_adaptive::adaptive_fill_line_spacing(this))
    };
    this.adaptive_fill_octrees = (octrees.0.map(std::sync::Arc::new), octrees.1.map(std::sync::Arc::new));
    let infill_lines = generate_infill_lines(this, &surfaces_by_layer, lightning_generator.as_ref())?;
    throw_if_canceled(this)?;

    // cluster layers by depth needed for thick bridges. Each cluster is to be processed by single thread sequentially, so that bridges cannot appear one on another
    let clustered_layers_for_threads = cluster_layers(&this.layers, &surfaces_by_layer)?;

    let layers = &this.layers;
    let expanded = PrintObject::parallel_for(clustered_layers_for_threads.len(), |cluster_idx| {
        expand_candidates_of_cluster(layers, &clustered_layers_for_threads[cluster_idx], &surfaces_by_layer, &infill_lines)
    })?;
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
        second_internal_bridge_layer(this)?;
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

/// PrintObject.cpp:2251-2339: the parts of the internal solid surfaces of a layer that are worth bridging.
fn gather_candidates(layers: &[Layer], lidx: usize, dont_filter_internal_bridges: i32) -> Result<Vec<CandidateSurface>> {
    if lidx == 0 {
        return Ok(Vec::new());
    }
    let layer = &layers[lidx];
    let lower_layer = &layers[lidx - 1];
    let spacing = flow(layer, 0, FlowRole::SolidInfill)?.scaled_spacing() as f64;
    // unsupported area will serve as a filter for polygons worth bridging.
    let mut unsupported_area = Polygons::new();
    let mut lower_layer_solids = Polygons::new();
    for region in lower_layer.regions() {
        // initially consider the whole layer unsupported, but also gather solid layers to later cut off supported parts
        unsupported_area.extend(to_polygons(&region.fill_expolygons));
        let is_solid = region.region().config().engine_options.get().float("sparse_infill_density") == 100.;
        for surface in &region.fill_surfaces.surfaces {
            if surface.surface_type != SurfaceType::Internal || is_solid {
                lower_layer_solids.extend(surface.expolygon.to_polygons());
            }
        }
    }
    unsupported_area = closing(unsupported_area.as_slice(), scaled_epsilon() as f32);

    // Orca:
    // Don't filter small internal unsupported areas if the user has requested so.
    let expansion_multiplier = if dont_filter_internal_bridges != IBF_DISABLED { 1. } else { 3. };
    // By expanding the lower layer solids, we avoid making bridges from the tiny internal overhangs that are (very likely) supported by previous layer solids
    // NOTE that we cannot filter out polygons worth bridging by their area, because sometimes there is a very small internal island that will grow into large hole
    lower_layer_solids = shrink(&lower_layer_solids, spacing as f32); // first remove thin regions that will not support anything
    lower_layer_solids = expand(lower_layer_solids.as_slice(), ((1. + expansion_multiplier) * spacing) as f32); // then expand back (opening), and further for parts supported by internal solids
    // By shrinking the unsupported area, we avoid making bridges from narrow ensuring region along perimeters.
    unsupported_area = shrink(&unsupported_area, (expansion_multiplier * spacing) as f32);
    unsupported_area = diff(unsupported_area.as_slice(), lower_layer_solids.as_slice());
    Ok(candidates_over(layer, &unsupported_area, spacing, dont_filter_internal_bridges))
}

/// PrintObject.cpp:2284-2328: the parts of the internal solid surfaces of a layer that lie over the unsupported area.
pub fn candidates_over(layer: &Layer, unsupported_area: &Polygons, spacing: f64, dont_filter_internal_bridges: i32) -> Vec<CandidateSurface> {
    let mut candidate_surfaces = Vec::new();
    for (region_id, region) in layer.regions().iter().enumerate() {
        for (surface_id, s) in region.fill_surfaces.surfaces.iter().enumerate() {
            if s.surface_type != SurfaceType::InternalSolid {
                continue;
            }
            let mut push =
                |new_polys| candidate_surfaces.push(CandidateSurface { original_surface: surface_id, new_polys, region: region_id, bridge_angle: 0. });
            let s_polygons = s.expolygon.to_polygons();
            let mut unsupported = intersection(s_polygons.as_slice(), unsupported_area.as_slice());

            // Orca: If the user has selected to always support internal overhanging regions, no matter how small
            // skip the filtering
            if dont_filter_internal_bridges == IBF_NOFILTER {
                // expand the unsupported area by 4x spacing to trigger internal bridging
                unsupported = expand(unsupported.as_slice(), (4. * spacing) as f32);
                push(unsupported);
                continue;
            }
            // The following flag marks those surfaces, which overlap with unuspported area, but at least part of them is supported.
            // These regions can be filtered by area, because they for sure are touching solids on lower layers, and it does not make sense to bridge their tiny overhangs
            let area_unsupported = area_polygons(&unsupported);
            let partially_supported = area_unsupported < area_polygons(&s_polygons) - EPSILON;
            if !unsupported.is_empty() && (!partially_supported || area_unsupported > 3. * 3. * spacing * spacing) {
                let mut worth_bridging = intersection(s_polygons.as_slice(), expand(unsupported.as_slice(), (4. * spacing) as f32).as_slice());
                // after we extracted the part worth briding, we go over the leftovers and merge the tiny ones back, to not brake the surface too much
                for p in diff(s_polygons.as_slice(), expand(worth_bridging.as_slice(), spacing as f32).as_slice()) {
                    let area = p.area();
                    if area < spacing * scale_(12.0) && area > spacing * spacing {
                        worth_bridging.push(p);
                    }
                }
                worth_bridging = intersection(closing(worth_bridging.as_slice(), scaled_epsilon() as f32).as_slice(), &s.expolygon);
                push(worth_bridging);
            }
        }
    }
    candidate_surfaces
}

/// PrintObject.cpp:2342-2433, the section for lightning infill: the generator of the lightning infill built on solid
/// areas grown around the bridges. The fill surfaces are given back as they were.
fn lightning_infill_section(this: &mut PrintObject, surfaces_by_layer: &SurfacesByLayer) -> Result<Option<Generator>> {
    let mut backup_surfaces = Vec::new();
    for (&lidx, candidates) in surfaces_by_layer {
        if layer_stands_on_lightning(&this.layers, lidx, has_lightning_pattern) {
            expand_solid_over_lightning(&mut this.layers[lidx], lidx, candidates, &mut backup_surfaces);
        }
    }

    // Use the modified surfaces to generate expanded lightning anchors
    let lightning_generator = crate::fill_lightning::prepare_lightning_infill_data(this);
    this.lightning_infill_outlines = lightning_generator.as_ref().map(|_| Generator::infill_outlines_of_object(this));

    restore_fill_surfaces(this, backup_surfaces);
    Ok(lightning_generator)
}

/// The fill surfaces of a region before the section for lightning infill: the layer, the region and the surfaces.
pub type BackupSurfaces = Vec<(usize, usize, SurfaceCollection)>;

/// `lightning_fill`: the layer below has sparse infill of the lightning pattern.
pub fn layer_stands_on_lightning(layers: &[Layer], lidx: usize, has_lightning_pattern: fn(&Layer, usize) -> bool) -> bool {
    if lidx == 0 {
        return false;
    }
    let lower_layer = &layers[lidx - 1];
    (0..lower_layer.regions().len()).any(|r| {
        has_lightning_pattern(lower_layer, r)
            && !lower_layer.regions()[r].fill_surfaces.filter_by_type(SurfaceType::Internal).is_empty()
    })
}

/// The change of one layer: its internal solid areas grow by the bridges to come, at the cost of the sparse infill.
pub fn expand_solid_over_lightning(layer: &mut Layer, lidx: usize, candidates: &[CandidateSurface], backup_surfaces: &mut BackupSurfaces) {
    let regions = layer.regions_mut();
    for (region_id, region) in regions.iter().enumerate() {
        backup_surfaces.push((lidx, region_id, region.fill_surfaces.clone()));
    }

    for (region_id, region) in regions.iter_mut().enumerate() {
        let mut sparse_infill = surfaces_to_expolygons(region.fill_surfaces.filter_by_type(SurfaceType::Internal));
        let mut solid_infill = surfaces_to_expolygons(region.fill_surfaces.filter_by_type(SurfaceType::InternalSolid));

        if sparse_infill.is_empty() {
            break;
        }
        for surface in candidates.iter().filter(|s| s.region == region_id) {
            solid_infill.extend(intersection_ex(
                sparse_infill.as_slice(),
                expand(surface.new_polys.as_slice(), (3.0 / SCALING_FACTOR) as f32).as_slice(),
            ));
        }

        solid_infill = union_safety_offset_ex(solid_infill.as_slice());
        sparse_infill = diff_ex(sparse_infill.as_slice(), solid_infill.as_slice());

        region.fill_surfaces.remove_types(&[SurfaceType::InternalSolid, SurfaceType::Internal]);
        surfaces_append(&mut region.fill_surfaces.surfaces, solid_infill, SurfaceType::InternalSolid);
        surfaces_append(&mut region.fill_surfaces.surfaces, sparse_infill, SurfaceType::Internal);
    }
}

/// And now restore carefully the original surfaces
pub fn restore_fill_surfaces(this: &mut PrintObject, backup_surfaces: BackupSurfaces) {
    for (lidx, region_id, fill_surfaces) in backup_surfaces {
        this.layers[lidx].regions_mut()[region_id].fill_surfaces = fill_surfaces;
    }
}

/// PrintObject.cpp:2447-2472: the lines of the sparse infill of the layers below the candidates. The trees of a lightning
/// generator are not shared between threads, so with one the layers are gone over one after the other.
fn generate_infill_lines(
    this: &PrintObject,
    surfaces_by_layer: &SurfacesByLayer,
    lightning_generator: Option<&Generator>,
) -> Result<BTreeMap<usize, Polylines>> {
    let layers = &this.layers;
    let object = ObjectOfLayers::new(this);
    let octrees = (this.adaptive_fill_octrees.0.as_deref(), this.adaptive_fill_octrees.1.as_deref());
    let layers_to_generate_infill: Vec<usize> = surfaces_by_layer.keys().map(|lidx| lidx - 1).collect();
    let generate = |lidx: usize, generator: Option<&Generator>| generate_sparse_infill_polylines_for_anchoring(&layers[lidx], &object, octrees, generator);
    let lines = if lightning_generator.is_some() {
        layers_to_generate_infill.iter().map(|&lidx| generate(lidx, lightning_generator)).collect::<Result<Vec<_>>>()?
    } else {
        PrintObject::parallel_for(layers_to_generate_infill.len(), |job_idx| generate(layers_to_generate_infill[job_idx], None))?
    };
    Ok(layers_to_generate_infill.into_iter().zip(lines).collect())
}

/// PrintObject.cpp:2483 `target_flow_height_factor`
pub const TARGET_FLOW_HEIGHT_FACTOR: f32 = 0.9;

/// PrintObject.cpp:2481-2538: layers are put into one cluster if they are close to each other (z-axis-wise) and if the
/// inflated boxes of their candidates overlap somewhere.
pub fn cluster_layers(layers: &[Layer], surfaces_by_layer: &SurfacesByLayer) -> Result<Vec<Vec<usize>>> {
    // prepare inflated filter for each candidate on each layer.
    let mut layer_area_covered_by_candidates: BTreeMap<usize, Polygons> = BTreeMap::new();
    for (&lidx, candidates) in surfaces_by_layer {
        let mut covered = Polygons::new();
        for candidate in candidates {
            let candiate_inflated_aabb = get_extents_polygons(&candidate.new_polys).inflated(scale_(7.)).polygon();
            covered = union_2(&covered, &[candiate_inflated_aabb]);
        }
        layer_area_covered_by_candidates.insert(lidx, covered);
    }

    let mut clustered_layers_for_threads: Vec<Vec<usize>> = Vec::new();
    for &lidx in surfaces_by_layer.keys() {
        let joins = match clustered_layers_for_threads.last().and_then(|cluster| cluster.last()) {
            None => false,
            Some(back) => {
                !(layers[*back].print_z
                    < layers[lidx].print_z - (thick_bridging_flow(&layers[lidx], 0)?.height() as f32 * TARGET_FLOW_HEIGHT_FACTOR) as f64 - EPSILON
                    || intersection(layer_area_covered_by_candidates[back].as_slice(), layer_area_covered_by_candidates[&lidx].as_slice())
                        .is_empty())
            }
        };
        match clustered_layers_for_threads.last_mut() {
            Some(cluster) if joins => cluster.push(lidx),
            _ => clustered_layers_for_threads.push(vec![lidx]),
        }
    }
    Ok(clustered_layers_for_threads)
}

/// PrintObject.cpp:2541-2573 `gather_areas_w_depth`: areas with sparse infill deep enough that we can fit thick bridges
/// there.
pub fn gather_areas_w_depth(layers: &[Layer], lidx: usize, target_flow_height: f32) -> Polygons {
    // Gather layers sparse infill areas, to depth defined by used bridge flow
    let mut layers_sparse_infill = ExPolygons::new();
    let mut not_sparse_infill = ExPolygons::new();
    let bottom_z = layers[lidx].print_z - (target_flow_height * TARGET_FLOW_HEIGHT_FACTOR) as f64 - EPSILON;
    for i in (0..lidx).rev() {
        // Stop iterating if layer is lower than bottom_z and at least one iteration was made
        let layer = &layers[i];
        if layer.print_z < bottom_z && i + 1 < lidx {
            break;
        }

        for region in layer.regions() {
            let has_low_density = region.region().config().engine_options.get().float("sparse_infill_density") < 100.;
            for surface in &region.fill_surfaces.surfaces {
                if (surface.surface_type == SurfaceType::Internal && has_low_density) || surface.surface_type == SurfaceType::InternalVoid {
                    layers_sparse_infill.push(surface.expolygon.clone());
                } else {
                    not_sparse_infill.push(surface.expolygon.clone());
                }
            }
        }
    }
    layers_sparse_infill = union_ex(layers_sparse_infill.as_slice());
    layers_sparse_infill = closing_ex(layers_sparse_infill.as_slice(), scaled_epsilon() as f32);
    not_sparse_infill = union_ex(not_sparse_infill.as_slice());
    not_sparse_infill = closing_ex(not_sparse_infill.as_slice(), scaled_epsilon() as f32);
    diff(layers_sparse_infill.as_slice(), not_sparse_infill.as_slice())
}

/// PrintObject.cpp:2550-2635 `determine_bridging_angle`. A direction that the window reaches past the end of the span counts
/// with half a turn taken off or added, which Bambu Studio's does not do.
pub fn determine_bridging_angle(bridged_area: &Polygons, anchors: &[Line], dominant_pattern: InfillPattern, infill_direction: f64) -> f64 {
    let lines_tree = LinesDistancer::new(anchors.to_vec());

    // Check it the infill that require a fixed infill angle.
    match dominant_pattern {
        InfillPattern::Honeycomb3D | InfillPattern::CrossHatch => return (infill_direction + 45.0) * 2.0 * PI / 360.,
        _ => {}
    }

    // std::map<double, int>: the angles lie above 0, where the bits sort as the numbers do.
    let mut counted_directions: BTreeMap<u64, i32> = BTreeMap::new();
    let scaled_2 = libslic3r::scaled(2.0) as f64;
    // Without anchors the C++ would read a line that is not there; nothing is counted then.
    for p in bridged_area.iter().filter(|_| !anchors.is_empty()) {
        let mut acc_distance = 0.0_f64;
        for segment in p.points.windows(2) {
            let start = [segment[0].x as f64, segment[0].y as f64];
            let next = [segment[1].x as f64, segment[1].y as f64];
            // vector from next to current
            let mut v = [next[0] - start[0], next[1] - start[1]];
            let squared_norm = v[0] * v[0] + v[1] * v[1];
            let dist_to_next = squared_norm.sqrt();
            acc_distance += dist_to_next;
            if acc_distance > scaled_2 {
                acc_distance = 0.0;
                if squared_norm > 0. {
                    v = [v[0] / dist_to_next, v[1] / dist_to_next];
                }
                let lines_count = (dist_to_next / scaled_2).ceil() as i32;
                let step_size = (dist_to_next / lines_count as f64) as f32;
                for i in 0..lines_count {
                    let along = (i as f32 * step_size) as f64;
                    let a = Point::new((start[0] + v[0] * along) as i64, (start[1] + v[1] * along) as i64);
                    let (_distance, index, _p) = lines_tree.distance_from_lines_extra::<false>(a);
                    let mut angle = lines_tree.get_line(index).orientation();
                    if angle > PI {
                        angle -= PI;
                    }
                    angle += PI * 0.5;
                    *counted_directions.entry(angle.to_bits()).or_insert(0) += 1;
                }
            }
        }
    }
    let counted_directions: Vec<(f64, i32)> = counted_directions.into_iter().map(|(angle, count)| (f64::from_bits(angle), count)).collect();

    let mut best_dir = (0.0_f64, 0_i32);
    // sliding window accumulation
    for dir in &counted_directions {
        let mut score_acc = 0_i32;
        let mut dir_acc = 0.0_f64;
        let window_start_angle = dir.0 - PI * 0.1;
        let window_end_angle = dir.0 + PI * 0.1;
        for dirs_window in counted_directions.iter().filter(|d| d.0 >= window_start_angle && d.0 <= window_end_angle) {
            dir_acc = dirs_window.0.mul_add(dirs_window.1 as f64, dir_acc);
            score_acc += dirs_window.1;
        }
        // current span of directions is 0.5 PI to 1.5 PI (due to the aproach.). Edge values should also account for the
        //  opposite direction.
        if window_start_angle < 0.5 * PI {
            let from = 1.5 * PI - (0.5 * PI - window_start_angle);
            for dirs_window in counted_directions.iter().filter(|d| d.0 >= from) {
                dir_acc = (dirs_window.0 - PI).mul_add(dirs_window.1 as f64, dir_acc);
                score_acc += dirs_window.1;
            }
        }
        if window_start_angle > 1.5 * PI {
            let to = window_start_angle - 1.5 * PI;
            for dirs_window in counted_directions.iter().filter(|d| d.0 <= to) {
                dir_acc = (dirs_window.0 + PI).mul_add(dirs_window.1 as f64, dir_acc);
                score_acc += dirs_window.1;
            }
        }

        if score_acc > best_dir.1 {
            best_dir = (dir_acc / score_acc as f64, score_acc);
        }
    }
    let mut bridging_angle = best_dir.0;
    if bridging_angle == 0. {
        bridging_angle = 0.001;
    }
    match dominant_pattern {
        InfillPattern::HilbertCurve => bridging_angle += 0.25 * PI,
        InfillPattern::OctagramSpiral => bridging_angle += (1.0 / 16.0) * PI,
        _ => {}
    }

    bridging_angle
}

/// `std::upper_bound` over `len` elements, `value_before(i)` being the comparison of the value with the element `i`.
fn upper_bound(len: usize, value_before: impl Fn(usize) -> bool) -> usize {
    let mut first = 0;
    let mut len = len;
    while len != 0 {
        let half = len / 2;
        if value_before(first + half) {
            len = half;
        } else {
            first += half + 1;
            len -= half + 1;
        }
    }
    first
}

/// `coord_t(round(cos_angle * x - sin_angle * y))`, `coord_t(round(cos_angle * y + sin_angle * x))`
fn rotate(p: &mut Point, cos_angle: f64, sin_angle: f64) {
    let x = p.x as f64;
    let y = p.y as f64;
    p.x = cos_angle.mul_add(x, -(sin_angle * y)).round() as i64;
    p.y = cos_angle.mul_add(y, sin_angle * x).round() as i64;
}

/// Polygon.hpp:165-171 `polygons_rotate()`
fn polygons_rotate(polys: &mut Polygons, angle: f64) {
    let (cos_angle, sin_angle) = (angle.cos(), angle.sin());
    for p in polys.iter_mut().flat_map(|p| &mut p.points) {
        rotate(p, cos_angle, sin_angle);
    }
}

/// PrintObject.cpp:2686-2689 `segments_overlap`
fn segments_overlap(alow: i64, ahigh: i64, blow: i64, bhigh: i64) -> bool {
    (alow >= blow && alow <= bhigh) || (ahigh >= blow && ahigh <= bhigh) || (blow >= alow && blow <= ahigh) || (bhigh >= alow && bhigh <= ahigh)
}

/// PrintObject.cpp:2760-2764 `struct TracedPoly`
#[derive(Default)]
struct TracedPoly {
    lows: Points,
    highs: Points,
}

impl TracedPoly {
    /// The polygon of the lows followed by the highs from the last to the first.
    fn into_polygon(self) -> Polygon {
        let mut points = self.lows;
        points.extend(self.highs.into_iter().rev());
        Polygon::from_points(points)
    }
}

/// How `construct_anchored_polygon` samples the bridged area. Only OrcaSlicer's differs from [`BridgeScan::of_flow`].
pub struct BridgeScan {
    /// The distance of the vertical lines.
    pub spacing: i64,
    /// How far a section may reach over its anchor already.
    pub overlap: i64,
    /// Leave the anchors out that none of the vertical lines can hit.
    pub only_anchors_in_reach: bool,
}

impl BridgeScan {
    pub fn of_flow(bridging_flow: &Flow) -> Self {
        Self { spacing: bridging_flow.scaled_spacing(), overlap: 0, only_anchors_in_reach: false }
    }
}

/// PrintObject.cpp:2670-2841 `construct_anchored_polygon`: fills given polygons with lines, expands the lines to the
/// nearest anchor, and reconstructs polygons from the newly generated lines.
pub fn construct_anchored_polygon(
    mut bridged_area: Polygons,
    mut anchors: Vec<Line>,
    bridging_flow: &Flow,
    bridging_angle: f64,
    scan: &BridgeScan,
) -> Polygons {
    let spacing = bridging_flow.scaled_spacing();
    let width = bridging_flow.scaled_width() as f64;
    let mut expanded_bridged_area = Polygons::new();
    let aligning_angle = -bridging_angle + PI * 0.5;
    {
        polygons_rotate(&mut bridged_area, aligning_angle);
        let (cos_angle, sin_angle) = (aligning_angle.cos(), aligning_angle.sin());
        for l in &mut anchors {
            rotate(&mut l.a, cos_angle, sin_angle);
            rotate(&mut l.b, cos_angle, sin_angle);
        }
        let bb_x = get_extents_polygons(&bridged_area);
        let bb_y = get_extents_lines(&anchors);

        let n_vlines = ((bb_x.max.x - bb_x.min.x + scan.spacing - 1) / scan.spacing) as usize;
        let vertical_lines: Vec<Line> = (0..n_vlines)
            .map(|i| {
                // Orca: Make sure the line is placed in the middle of the extrusion
                let x = (i as f64 + 0.5).mul_add(scan.spacing as f64, bb_x.min.x as f64) as i64;
                let y_min = bb_y.min.y - spacing;
                let y_max = bb_y.max.y + spacing;
                Line::new(Point::new(x, y_min), Point::new(x, y_max))
            })
            .collect();

        if scan.only_anchors_in_reach {
            let scan_x_min = bb_x.min.x;
            let scan_x_max = bb_x.min.x + n_vlines as i64 * scan.spacing;
            anchors.retain(|l| !(l.a.x.max(l.b.x) < scan_x_min || l.a.x.min(l.b.x) > scan_x_max));
        }
        let anchors_and_walls_tree = LinesDistancer::new(anchors);
        let bridged_area_tree = LinesDistancer::new(to_lines_polygons(&bridged_area));

        let polygon_sections: Vec<Vec<Line>> = vertical_lines
            .iter()
            .map(|vertical_line| sections_of_line(vertical_line, &bridged_area_tree, &anchors_and_walls_tree, width, scan.overlap))
            .collect();

        // reconstruct polygon from polygon sections
        let half = Point::new(scan.spacing / 2, 0);
        // `(a - b).cast<double>().squaredNorm() < 36.0 * spacing * spacing`
        let is_near = |a: Point, b: Point| {
            let (dx, dy) = ((a.x - b.x) as f64, (a.y - b.y) as f64);
            dx * dx + dy * dy < 36.0 * spacing as f64 * spacing as f64
        };
        let extend = |side: &mut Points, to: Point| {
            let back = side[side.len() - 1];
            if !is_near(back, to) {
                side.push(back + half);
                side.push(to - half);
            }
            side.push(to);
        };

        let mut current_traced_polys: Vec<TracedPoly> = Vec::new();
        for polygon_slice in &polygon_sections {
            let mut used_segments = vec![false; polygon_slice.len()];
            for traced_poly in &mut current_traced_polys {
                let low = traced_poly.lows[traced_poly.lows.len() - 1];
                let high = traced_poly.highs[traced_poly.highs.len() - 1];
                let candidates_begin = upper_bound(polygon_slice.len(), |i| polygon_slice[i].b.y > low.y);
                let candidates_end = upper_bound(polygon_slice.len(), |i| polygon_slice[i].a.y > high.y);

                let mut segment_added = false;
                for i in candidates_begin..candidates_end {
                    if used_segments[i] {
                        continue;
                    }
                    extend(&mut traced_poly.lows, polygon_slice[i].a);
                    extend(&mut traced_poly.highs, polygon_slice[i].b);
                    segment_added = true;
                    used_segments[i] = true;
                    break;
                }

                if !segment_added {
                    // Zero overlapping segments, we just close this polygon
                    traced_poly.lows.push(low + half);
                    traced_poly.highs.push(high + half);
                    expanded_bridged_area.push(std::mem::take(traced_poly).into_polygon());
                }
            }

            current_traced_polys.retain(|tp| !tp.lows.is_empty());

            for (segment, _) in polygon_slice.iter().zip(&used_segments).filter(|(_, used)| !**used) {
                current_traced_polys
                    .push(TracedPoly { lows: vec![segment.a - half, segment.a], highs: vec![segment.b - half, segment.b] });
            }
        }

        // add not closed polys
        expanded_bridged_area.extend(current_traced_polys.into_iter().map(TracedPoly::into_polygon));
        expanded_bridged_area = union_safety_offset(&expanded_bridged_area);
    }

    polygons_rotate(&mut expanded_bridged_area, -aligning_angle);
    expanded_bridged_area
}

/// PrintObject.cpp:2713-2756: the parts of a vertical line inside the bridged area, grown to the nearest anchors.
fn sections_of_line(vertical_line: &Line, bridged_area_tree: &LinesDistancer, anchors_and_walls_tree: &LinesDistancer, width: f64, overlap: i64) -> Vec<Line> {
    let mut sections: Vec<Line> = Vec::new();
    let area_intersections = bridged_area_tree.intersections_with_line::<true>(vertical_line);
    for pair in area_intersections.windows(2) {
        let (a, b) = (pair[0].0, pair[1].0);
        if bridged_area_tree.outside(Point::new((a.x + b.x) / 2, (a.y + b.y) / 2)) < 0 {
            sections.push(Line::new(a, b));
        }
    }
    let anchors_intersections = anchors_and_walls_tree.intersections_with_line::<true>(vertical_line);
    let n = anchors_intersections.len();

    for section in &mut sections {
        let below = upper_bound(n, |i| section.a.y + overlap > anchors_intersections[n - 1 - i].0.y);
        if below != n {
            section.a = anchors_intersections[n - 1 - below].0;
            section.a.y = (section.a.y as f64 - width * (0.5 + 0.5)) as i64;
        }

        let upper = upper_bound(n, |i| section.b.y - overlap < anchors_intersections[i].0.y);
        if upper != n {
            section.b = anchors_intersections[upper].0;
            section.b.y = (section.b.y as f64 + width * (0.5 + 0.5)) as i64;
        }
    }

    for section_idx in 1..sections.len() {
        let (left, right) = sections.split_at_mut(section_idx);
        let section_a = &mut left[section_idx - 1];
        let section_b = &mut right[0];
        if segments_overlap(section_a.a.y, section_a.b.y, section_b.a.y, section_b.b.y) {
            section_b.a = if section_a.a.y < section_b.a.y { section_a.a } else { section_b.a };
            section_b.b = if section_a.b.y < section_b.b.y { section_b.b } else { section_a.b };
            section_a.a = section_a.b;
        }
    }

    sections.retain(|s| s.a != s.b);
    libcxx_sort(&mut sections, &mut |a: &Line, b: &Line| {
        if a.a == b.a && a.b == b.b {
            return false; // Ensure irreflexivity
        }
        a.a.y < b.b.y
    });
    sections
}

/// Presort the candidate polygons. This will help choose the same angle for neighbournig surfaces, that
/// would otherwise compete over anchoring sparse infill lines, leaving one area unachored
pub fn presorted_candidates(surfaces: &[CandidateSurface]) -> Vec<CandidateSurface> {
    let mut candidates: Vec<(BoundingBox, CandidateSurface)> =
        surfaces.iter().map(|c| (get_extents_polygons(&c.new_polys), c.clone())).collect();
    std_sort(&mut candidates, |(a, _), (b, _)| {
        if a.min.x == b.min.x {
            a.min.y < b.min.y
        } else {
            a.min.x < b.min.x
        }
    });
    if candidates.len() > 2 {
        let origin = candidates[0].0.max;
        let squared_distance = |b: &BoundingBox| {
            let (dx, dy) = (origin.x as f64 - b.min.x as f64, origin.y as f64 - b.min.y as f64);
            dx * dx + dy * dy
        };
        candidates[1..].sort_by(|(a, _), (b, _)| squared_distance(a).total_cmp(&squared_distance(b)));
    }
    candidates.into_iter().map(|(_, candidate)| candidate).collect()
}

/// The areas of a layer that its bridges are grown in, and the lines they are anchored on.
pub struct AreasOfLayer {
    /// Sparse infill deep enough that thick bridges fit there.
    pub deep_infill_area: Polygons,
    pub internal_unsupported_area: Polygons,
    /// Internal infill on the layer, from which we can cut off anchors.
    pub expansion_area: Polygons,
    pub lightning_area: Polygons,
    pub total_fill_area: Polygons,
    pub total_top_area: Polygons,
    pub anchors: Polylines,
}

/// PrintObject.cpp:2876-2930: the areas of the layer, given the bridges of the layers of the cluster that are done.
pub fn areas_of_layer(
    layers: &[Layer],
    lidx: usize,
    candidates: &[CandidateSurface],
    done: &[(usize, Vec<CandidateSurface>)],
    infill_lines_below: &Polylines,
    has_lightning_pattern: fn(&Layer, usize) -> bool,
) -> Result<AreasOfLayer> {
    let layer = &layers[lidx];
    // Gather deep infill areas, where thick bridges fit
    let front_flow = thick_bridging_flow(layer, candidates[0].region)?;
    let spacing = front_flow.scaled_spacing() as f64;
    let target_flow_height = front_flow.height() as f32 * TARGET_FLOW_HEIGHT_FACTOR;
    let mut deep_infill_area = gather_areas_w_depth(layers, lidx, target_flow_height);

    {
        // Now also remove area that has been already filled on lower layers by bridging expansion - For this
        // reason we did the clustering of layers per thread.
        let bottom_z = layer.print_z - target_flow_height as f64 - EPSILON;
        let filled_polyons_on_lower_layers: Polygons = done
            .iter()
            .rev()
            .take_while(|(lower_layer_idx, _)| layers[*lower_layer_idx].print_z >= bottom_z)
            .flat_map(|(_, surfaces)| surfaces.iter().flat_map(|c| c.new_polys.iter().cloned()))
            .collect();
        deep_infill_area = diff(deep_infill_area.as_slice(), filled_polyons_on_lower_layers.as_slice());
    }

    deep_infill_area = expand(deep_infill_area.as_slice(), (spacing * 1.5) as f32);

    // Now gather expansion polygons - internal infill on current layer, from which we can cut off anchors
    let mut lightning_area = Polygons::new();
    let mut expansion_area = Polygons::new();
    let mut total_fill_area = Polygons::new();
    let mut total_top_area = Polygons::new();
    for (region_id, region) in layer.regions().iter().enumerate() {
        total_top_area.extend(surfaces_to_polygons(region.fill_surfaces.filter_by_type(SurfaceType::Top)));
        expansion_area
            .extend(surfaces_to_polygons(region.fill_surfaces.filter_by_types(&[SurfaceType::Internal, SurfaceType::InternalSolid])));
        total_fill_area.extend(to_polygons(&region.fill_expolygons));
        if has_lightning_pattern(layer, region_id) {
            lightning_area.extend(surfaces_to_polygons(region.fill_surfaces.filter_by_type(SurfaceType::Internal)));
        }
    }
    total_fill_area = closing(total_fill_area.as_slice(), scaled_epsilon() as f32);
    expansion_area = closing(expansion_area.as_slice(), scaled_epsilon() as f32);
    expansion_area = intersection(expansion_area.as_slice(), deep_infill_area.as_slice());
    let anchors = intersection_pl(infill_lines_below.as_slice(), shrink(&expansion_area, spacing as f32).as_slice());
    let internal_unsupported_area = shrink(&deep_infill_area, (spacing * 4.5) as f32);
    Ok(AreasOfLayer { deep_infill_area, internal_unsupported_area, expansion_area, lightning_area, total_fill_area, total_top_area, anchors })
}

/// PrintObject.cpp:2851-3031, the body of the parallel loop over the clusters: the candidates of the layers of a cluster
/// grown to their anchors.
fn expand_candidates_of_cluster(
    layers: &[Layer],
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
        for candidate in candidates {
            let flow = thick_bridging_flow(layer, candidate.region)?;
            let flow_spacing = flow.scaled_spacing() as f64;
            let region_config = layer.regions()[candidate.region].region().config().engine_options.get();
            let mut area_to_be_bridge = expand(candidate.new_polys.as_slice(), flow_spacing as f32);
            area_to_be_bridge = intersection(area_to_be_bridge.as_slice(), deep_infill_area.as_slice());

            area_to_be_bridge.retain(|p| !intersection(std::slice::from_ref(p), internal_unsupported_area.as_slice()).is_empty());

            let limiting_area = union_2(&area_to_be_bridge, &expansion_area);

            if area_to_be_bridge.is_empty() {
                continue;
            }

            let mut boundary_plines = to_polylines(&expand(total_fill_area.as_slice(), (1.3 * flow_spacing) as f32));
            // `0.3*flow.spacing()` is in millimetres where the function takes a scaled distance.
            boundary_plines.extend(to_polylines(&expand(limiting_area.as_slice(), (0.3 * (flow.spacing() as f32) as f64) as f32)));

            let mut bridging_angle = if !anchors.is_empty() {
                determine_bridging_angle(
                    &area_to_be_bridge,
                    &to_lines_polylines(&anchors),
                    InfillPattern::from_int(region_config.int("sparse_infill_pattern")),
                    region_config.float("infill_direction"),
                )
            } else {
                // use expansion boundaries as anchors.
                // Also, use Infill pattern that is neutral for angle determination, since there are no infill lines.
                determine_bridging_angle(&area_to_be_bridge, &to_lines_polylines(&boundary_plines), InfillPattern::Line, 0.)
            };

            // ORCA: Internal bridge angle override
            let internal_bridge_angle = region_config.float("internal_bridge_angle");
            if internal_bridge_angle > 0. {
                bridging_angle = internal_bridge_angle * PI / 180.0; // Convert degrees to radians
            }

            boundary_plines.extend(anchors.iter().cloned());
            if !lightning_area.is_empty() && !intersection(area_to_be_bridge.as_slice(), lightning_area.as_slice()).is_empty() {
                boundary_plines =
                    intersection_pl(boundary_plines.as_slice(), expand(area_to_be_bridge.as_slice(), scale_(10.) as f32).as_slice());
            }
            let mut bridging_area =
                construct_anchored_polygon(area_to_be_bridge.clone(), to_lines_polylines(&boundary_plines), &flow, bridging_angle, &BridgeScan::of_flow(&flow));

            // Check collision with other expanded surfaces
            {
                let tmp_expanded_area = expand(bridging_area.as_slice(), (3.0 * flow_spacing) as f32);
                if let Some(s) =
                    expanded_surfaces.iter().find(|s| !intersection(s.new_polys.as_slice(), tmp_expanded_area.as_slice()).is_empty())
                {
                    bridging_angle = s.bridge_angle;
                    bridging_area = construct_anchored_polygon(area_to_be_bridge, to_lines_polylines(&boundary_plines), &flow, bridging_angle, &BridgeScan::of_flow(&flow));
                }
            }

            // Orca: Keep fine details for better anchoring
            bridging_area = opening(bridging_area.as_slice(), (flow_spacing * 0.75) as f32);
            bridging_area = closing(bridging_area.as_slice(), flow_spacing as f32);
            bridging_area = intersection(bridging_area.as_slice(), limiting_area.as_slice());
            bridging_area = intersection(bridging_area.as_slice(), total_fill_area.as_slice());
            // Snapmaker (PrintObject.cpp:2983-2987): on multi-region (multi-material) layers, keep the bridge expansion
            // inside the candidate's own region, otherwise anchoring onto another region's
            // walls can produce a bridge printed in the wrong color.
            if crate::pin_e8f1aa0!("BRIDGE_REGION") && layer.regions().len() > 1 {
                bridging_area = intersection(bridging_area.as_slice(), to_polygons(&layer.regions()[candidate.region].fill_expolygons).as_slice());
            }
            bridging_area = diff(bridging_area.as_slice(), total_top_area.as_slice());
            expansion_area = diff(expansion_area.as_slice(), bridging_area.as_slice());

            expanded_surfaces.push(CandidateSurface { new_polys: bridging_area, bridge_angle: bridging_angle, ..candidate });
        }
        done.push((lidx, expanded_surfaces));
    }
    Ok(done)
}

/// PrintObject.cpp:3049-3058: for each layer the edges of the bridges of the layer above, which get solid infill below.
pub fn additional_ensuring_areas(layers: &[Layer], surfaces_by_layer: &SurfacesByLayer) -> Result<Vec<Polygons>> {
    PrintObject::parallel_for(layers.len(), |lidx| {
        let mut additional_ensuring_areas = Polygons::new();
        for surface in surfaces_by_layer.get(&(lidx + 1)).into_iter().flatten() {
            let spacing = flow(&layers[lidx + 1], surface.region, FlowRole::SolidInfill)?.scaled_spacing() as f32;
            additional_ensuring_areas.extend(diff(surface.new_polys.as_slice(), shrink(&surface.new_polys, spacing).as_slice()));
        }
        Ok(additional_ensuring_areas)
    })
}

/// PrintObject.cpp:3035-3120, the body of the parallel loop over the layers: cuts the bridges of a layer, and the solid
/// areas under the edges of the bridges of the layer above, out of its internal surfaces.
pub fn put_bridges_in_layer(layer: &mut Layer, surfaces: &[CandidateSurface], additional_ensuring_areas: &Polygons) -> Result<()> {
    let cut_from_infill: Polygons = surfaces.iter().flat_map(|surface| surface.new_polys.iter().cloned()).collect();

    for region_id in 0..layer.regions().len() {
        let solid_infill_spacing = flow(layer, region_id, FlowRole::SolidInfill)?.scaled_spacing() as f32;
        let region = &mut layer.regions_mut()[region_id];
        let mut new_surfaces = Surfaces::new();

        let mut near_perimeters = to_polygons(&union_safety_offset_ex(surfaces_to_polygons(&region.fill_surfaces.surfaces).as_slice()));
        near_perimeters = diff(near_perimeters.as_slice(), shrink(&near_perimeters, solid_infill_spacing).as_slice());
        let additional_ensuring = intersection_ex(additional_ensuring_areas.as_slice(), near_perimeters.as_slice());

        let internal_infills = region.fill_surfaces.filter_by_type(SurfaceType::Internal);
        let mut new_internal_infills = diff_ex(internal_infills.as_slice(), cut_from_infill.as_slice());
        new_internal_infills = diff_ex(new_internal_infills.as_slice(), additional_ensuring.as_slice());
        surfaces_append(&mut new_surfaces, new_internal_infills, SurfaceType::Internal);

        for cs in surfaces.iter().filter(|cs| cs.region == region_id) {
            let mut tmp = region.fill_surfaces.surfaces[cs.original_surface].clone();
            tmp.surface_type = SurfaceType::InternalBridge;
            tmp.bridge_angle = Some(cs.bridge_angle);
            for ep in union_ex_polygons(&cs.new_polys) {
                new_surfaces.push(Surface { expolygon: ep, ..tmp.clone() });
            }
        }
        let mut new_internal_solids = surfaces_to_expolygons(region.fill_surfaces.filter_by_type(SurfaceType::InternalSolid));
        new_internal_solids.extend(additional_ensuring);
        new_internal_solids = diff_ex(new_internal_solids.as_slice(), cut_from_infill.as_slice());
        new_internal_solids = union_safety_offset_ex(new_internal_solids.as_slice());
        surfaces_append(&mut new_surfaces, new_internal_solids, SurfaceType::InternalSolid);

        region.fill_surfaces.remove_types(&[SurfaceType::InternalSolid, SurfaceType::Internal]);
        region.fill_surfaces.append_surfaces(new_surfaces);
    }
    Ok(())
}

/// PrintObject.cpp:3131-3204: the second internal bridge layer above the first one. The layers are gone over one after the
/// other: a layer reads the first bridges of the layer below, which this loop does not change.
pub fn second_internal_bridge_layer(this: &mut PrintObject) -> Result<()> {
    second_internal_bridge_layer_with(this, &|_, _, _, _| {})
}

/// `join_dropped` gets every surface that a second bridge takes a part of, that part, the leftover and the offset distance,
/// and may add to the part of the bridge.
pub fn second_internal_bridge_layer_with(this: &mut PrintObject, join_dropped: &dyn Fn(&Surface, &mut ExPolygons, &[ExPolygon], f32)) -> Result<()> {
    // Process layers up to second-to-last
    for lidx in 0..this.layers.len().saturating_sub(1) {
        let layer = &this.layers[lidx];

        // (A) Gather internal bridging surfaces in the current layer
        let mut bridging_current_layer = ExPolygons::new();
        let mut bridging_angle_current = 0.0;

        // Pick a region from which to retrieve the flow width
        let offset_distance = if layer.regions().is_empty() { 0f32 } else { flow(layer, 0, FlowRole::SolidInfill)?.scaled_width() as f32 };

        for region in layer.regions() {
            for surf in region.fill_surfaces.surfaces.iter().filter(|s| s.surface_type == SurfaceType::InternalBridge) {
                bridging_current_layer.push(surf.expolygon.clone());
                bridging_angle_current = surf.bridge_angle.unwrap_or(-1.); // Store the last bridging angle of the current print object
            }
        }

        // If no bridging in this layer, continue with the next
        if bridging_current_layer.is_empty() {
            continue;
        }

        // (B) Shrink-expand to remove trivial bridging areas
        bridging_current_layer = offset_ex(shrink_ex(bridging_current_layer.as_slice(), offset_distance).as_slice(), offset_distance);

        if bridging_current_layer.is_empty() {
            continue; // all bridging was trivial, continue with the next layer
        }

        // (C) If there is a next layer, identify overlapping stInternal & stInternalSolid areas and convert the overlap to stSecondInternalBridge
        // second bridging angle is 90 degrees offset
        let bridging_angle_second = bridging_angle_current + PI / 2.0;

        // Union the bridging polygons
        let bridging_union = union_safety_offset_ex(bridging_current_layer.as_slice());

        for next_region in this.layers[lidx + 1].regions_mut() {
            let mut next_new_surfaces = Surfaces::new();
            let mut keep_surfaces = Surfaces::new();

            // 1) Do not modify (keep) anything that isn't stInternal or stInternalSolid
            let is_internal = |s: &&Surface| matches!(s.surface_type, SurfaceType::Internal | SurfaceType::InternalSolid);
            keep_surfaces.extend(next_region.fill_surfaces.surfaces.iter().filter(|s| !is_internal(s)).cloned());

            // 2) For stInternal & stInternalSolid surfaces, check if they overlap bridging_union
            for s in next_region.fill_surfaces.surfaces.iter().filter(is_internal) {
                // Intersect it with the current layer bridging polygons
                let mut overlap = intersection_ex_safety(&s.expolygon, bridging_union.as_slice());

                // Shrink + expand to remove trivial polygons
                overlap = offset_ex(shrink_ex(overlap.as_slice(), offset_distance).as_slice(), offset_distance);

                // No overlapping portion found: keep the surface intact
                if overlap.is_empty() {
                    keep_surfaces.push(s.clone());
                    continue;
                }

                // Calculate leftover polygons = s->expolygon - bridging_union
                let mut leftover = diff_ex_safety(&s.expolygon, bridging_union.as_slice());
                // Shrink + expand to remove trivial polygons
                leftover = offset_ex(shrink_ex(leftover.as_slice(), offset_distance).as_slice(), offset_distance);

                join_dropped(s, &mut overlap, &leftover, offset_distance);

                // Overlapping portion found -> this will become the second internal bridge
                next_new_surfaces.extend(overlap.into_iter().map(|expolygon| Surface {
                    surface_type: SurfaceType::SecondInternalBridge,
                    bridge_angle: Some(bridging_angle_second),
                    expolygon,
                    ..s.clone()
                }));

                // Leftover polygons exist. Add them to the new surface maintaining their original attributes
                if !leftover.is_empty() {
                    next_new_surfaces
                        .extend(union_safety_offset_ex(leftover.as_slice()).into_iter().map(|expolygon| Surface { expolygon, ..s.clone() }));
                }
            }

            // 3) Rebuild next_region surfaces
            next_region.fill_surfaces.surfaces = keep_surfaces;
            next_region.fill_surfaces.surfaces.append(&mut next_new_surfaces);
        }
    }
    Ok(())
}
