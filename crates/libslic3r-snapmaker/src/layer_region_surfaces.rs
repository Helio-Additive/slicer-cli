//! LayerRegion.cpp, the steps of `PrintObject::prepare_infill` that work on one region of one layer: the fill surfaces
//! are cut out of the typed slices, and the top, bottom and bridge surfaces grow into the infill around them.

use crate::clipper_utils::{
    closing_ex, diff, diff_ex, diff_pl, expand, intersection, intersection_ex, to_polygons, union_ex, union_safety_offset, union_safety_offset_ex,
};
use crate::config_access::ConfigAccess;
use crate::libslic3r::{scale_, scaled_epsilon, std_sort, unscale_, BRIDGE_INFILL_MARGIN};
use crate::perimeter_generator::union_ex_2;
use crate::print_region::nozzle_dmr_avg;
use crate::region_expansion::{
    lower_by_src_and_boundary, merge_expansions_into_expolygons, propagate_waves, propagate_waves_ex, wave_seeds, RegionExpansion,
    RegionExpansionEx, RegionExpansionParameters, WaveSeed,
};
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::cpp::{offset2, IntersectionEx, Offset, OffsetEx};
use libslic3r::clipper_utils::ApplySafetyOffset;
use libslic3r::flow::FlowRole;
use libslic3r::geometry::{get_extents_polygons, BoundingBox, ExPolygon, ExPolygons, Polygons};
use libslic3r::layer::LayerRegion;
use libslic3r::libslic3r::EPSILON;
use libslic3r::region_expansion::detect_bridging_direction_from_lines;
use libslic3r::surface::{surfaces_could_merge, Surface, SurfaceType, Surfaces};
use libslic3r::Result;

/// Surface.hpp:9-32: the order of `enum SurfaceType`, which is the order `slices_to_fill_surfaces_clipped` stores the
/// types in.
pub const SURFACE_TYPES: [SurfaceType; 10] = [
    SurfaceType::Top,
    SurfaceType::Bottom,
    SurfaceType::BottomBridge,
    SurfaceType::InternalAfterExternalBridge,
    SurfaceType::Internal,
    SurfaceType::InternalSolid,
    SurfaceType::InternalBridge,
    SurfaceType::SecondInternalBridge,
    SurfaceType::InternalVoid,
    SurfaceType::Perimeter,
];

/// LayerRegion.cpp:162-180 `slices_to_fill_surfaces_clipped()`: fills in fill_surfaces by trimming the slices by the
/// cumulative fill_surfaces.
pub fn slices_to_fill_surfaces_clipped(this: &mut LayerRegion) {
    // Trim surfaces by the fill_boundaries.
    this.fill_surfaces.surfaces.clear();
    for surface_type in SURFACE_TYPES {
        // Collect polygons per surface type.
        let this_surfaces: Vec<&Surface> = this.slices.surfaces.iter().filter(|s| s.surface_type == surface_type).collect();
        if !this_surfaces.is_empty() {
            let clipped = this_surfaces.as_slice().intersection_ex(this.fill_expolygons.as_slice(), ApplySafetyOffset::No);
            this.fill_surfaces.append(clipped, surface_type);
        }
    }
}

/// LayerRegion.cpp:1046-1087 `prepare_fill_surfaces()`. `PrintObject::infill_only_where_needed` is always false.
pub fn prepare_fill_surfaces(this: &mut LayerRegion) {
    let spiral_mode = this.print_config().engine_options.get().boolean("spiral_mode");
    let config = this.region().config().engine_options.get();
    let top_shell_layers = config.int("top_shell_layers");
    let bottom_shell_layers = config.int("bottom_shell_layers");
    let sparse_infill_density = config.float("sparse_infill_density");
    let minimum_sparse_infill_area = config.float("minimum_sparse_infill_area");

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

    if crate::pin_e8f1aa0!("EXTERNAL_SURFACES") {
        // LayerRegion.cpp:1073-1082
        if !spiral_mode && sparse_infill_density > 0. {
            // Turn too small internal regions into solid regions according to the user setting
            // scaling an area requires two calls!
            let min_area = scale_(scale_(minimum_sparse_infill_area));
            // Turn all internal sparse infill into solid infill, if sparse_infill_density is 100%
            for surface in &mut this.fill_surfaces.surfaces {
                if surface.surface_type == SurfaceType::Internal
                    && ((sparse_infill_density - 100.).abs() < EPSILON || surface.expolygon.area() <= min_area)
                {
                    surface.surface_type = SurfaceType::InternalSolid;
                }
            }
        }
    } else if !spiral_mode && (sparse_infill_density - 100.).abs() < EPSILON {
        // Turn all internal sparse infill into solid infill, if sparse_infill_density is 100%
        for surface in &mut this.fill_surfaces.surfaces {
            if surface.surface_type == SurfaceType::Internal {
                surface.surface_type = SurfaceType::InternalSolid;
            }
        }
    }
}

/// LayerRegion.cpp:243-261 `fill_surfaces_extract_expolygons()`: the areas of the surfaces of one type, and in `thickness`
/// the fill (layer) thickness of one of them.
pub fn fill_surfaces_extract_expolygons(surfaces: &[Surface], surface_type: SurfaceType, thickness: &mut f64) -> ExPolygons {
    surfaces
        .iter()
        .filter(|s| s.surface_type == surface_type)
        .map(|s| {
            *thickness = s.thickness;
            s.expolygon.clone()
        })
        .collect()
}

/// LayerRegion.cpp:263-268 `struct ExpansionZone`
pub struct ExpansionZone {
    pub expolygons: ExPolygons,
    pub parameters: RegionExpansionParameters,
    pub expanded_into: bool,
}

/// LayerRegion.cpp:270-276 `struct Bridge`: cache for detecting bridge orientation and merging regions with overlapping
/// expansions.
pub struct Bridge {
    expolygon: ExPolygon,
    group_id: u32,
    /// Index of the first expansion of the bridge, none when it has no expansion.
    bridge_expansion_begin: Option<usize>,
    angle: Option<f64>,
}

/// LayerRegion.cpp:278-287 `group_id()`: groups the bridge surfaces by overlaps.
fn group_id(bridges: &mut [Bridge], mut src_id: u32) -> u32 {
    let mut group_id = bridges[src_id as usize].group_id;
    while group_id != src_id {
        src_id = group_id;
        group_id = bridges[src_id as usize].group_id;
    }
    bridges[src_id as usize].group_id = group_id;
    group_id
}

/// LayerRegion.cpp:289-357 `get_grouped_bridges()`
pub fn get_grouped_bridges(bridge_expolygons: ExPolygons, bridge_expansions: &[RegionExpansionEx]) -> Vec<Bridge> {
    let mut result: Vec<Bridge> = bridge_expolygons
        .into_iter()
        .enumerate()
        .map(|(id, expolygon)| Bridge { expolygon, group_id: id as u32, bridge_expansion_begin: None, angle: None })
        .collect();

    // Detect overlaps of bridge anchors inside their respective shell regions.
    // bridge_expansions are sorted by boundary id and source id.
    for boundary_region in bridge_expansions.chunk_by(|l, r| l.boundary_id == r.boundary_id) {
        // Cache of bboxes per expansion boundary.
        let bounding_boxes: Vec<BoundingBox> = boundary_region.iter().map(|e| e.expolygon.contour.bounding_box()).collect();

        // For each bridge anchor of the current source:
        for (i, expansion) in boundary_region.iter().enumerate() {
            for (j, candidate) in boundary_region.iter().enumerate().skip(i + 1) {
                if expansion.src_id != candidate.src_id
                    && bounding_boxes[i].overlap(&bounding_boxes[j])
                    // One may ignore holes, they are irrelevant for intersection test.
                    && !intersection(&expansion.expolygon.contour, &candidate.expolygon.contour).is_empty()
                {
                    // The two bridge regions intersect. Give them the same (lower) group id.
                    let id = group_id(&mut result, expansion.src_id);
                    let id2 = group_id(&mut result, candidate.src_id);
                    if id < id2 {
                        result[id2 as usize].group_id = id;
                    } else {
                        result[id as usize].group_id = id2;
                    }
                }
            }
        }
    }
    result
}

/// LayerRegion.cpp:359-405 `detect_bridge_directions()`
pub fn detect_bridge_directions(bridge_anchors: &[WaveSeed], bridges: &mut [Bridge], expansion_zones: &[ExpansionZone]) {
    let mut it_bridge_anchor = 0;
    for (bridge_id, bridge) in bridges.iter_mut().enumerate() {
        let mut anchor_areas = Polygons::new();
        let mut last_anchor_id = -1;
        while let Some(anchor) = bridge_anchors.get(it_bridge_anchor).filter(|a| a.src as usize == bridge_id) {
            if last_anchor_id != anchor.boundary as i32 {
                last_anchor_id = anchor.boundary as i32;

                let mut start_index = 0;
                for expansion_zone in expansion_zones {
                    if let Some(zone) = expansion_zone.expolygons.get(last_anchor_id as usize - start_index) {
                        anchor_areas.extend(zone.to_polygons());
                        break;
                    }
                    start_index += expansion_zone.expolygons.len();
                }
            }
            it_bridge_anchor += 1;
        }
        let floating = diff_pl(bridge.expolygon.to_polylines().as_slice(), expand(anchor_areas.as_slice(), scaled_epsilon() as f32).as_slice());
        let lines = libslic3r::geometry::to_lines_polylines(&floating);
        let (bridging_dir, _unsupported_dist) = detect_bridging_direction_from_lines(&lines, &bridge.expolygon.to_polygons());
        bridge.angle = Some(std::f64::consts::PI + bridging_dir.y.atan2(bridging_dir.x));
    }
}

/// `Surface(const Surface &other, const ExPolygon &)` of a template with a type and a bridge angle.
pub fn surface_of(surface_type: SurfaceType, bridge_angle: Option<f64>, expolygon: ExPolygon) -> Surface {
    let mut surface = Surface::new(surface_type, expolygon);
    surface.bridge_angle = bridge_angle.filter(|angle| *angle != -1.);
    surface
}

/// LayerRegion.cpp:407-448 `merge_bridges()`
pub fn merge_bridges(bridges: &mut [Bridge], bridge_expansions: &[RegionExpansionEx], closing_radius: f32) -> Surfaces {
    let mut begin = 0;
    for group in bridge_expansions.chunk_by(|l, r| l.src_id == r.src_id) {
        bridges[group[0].src_id as usize].bridge_expansion_begin = Some(begin);
        begin += group.len();
    }

    let mut result = Surfaces::new();
    for bridge_id in 0..bridges.len() as u32 {
        if group_id(bridges, bridge_id) == bridge_id {
            // Head of the group.
            let mut acc = Polygons::new();
            for bridge_id2 in bridge_id..bridges.len() as u32 {
                if group_id(bridges, bridge_id2) == bridge_id {
                    let bridge = &bridges[bridge_id2 as usize];
                    acc.extend(bridge.expolygon.to_polygons());
                    if let Some(begin) = bridge.bridge_expansion_begin {
                        for expansion in bridge_expansions[begin..].iter().take_while(|e| e.src_id == bridge_id2) {
                            acc.extend(expansion.expolygon.to_polygons());
                        }
                    }
                }
            }
            // NOTE: The current regularization of the shells can create small unasigned regions in the object (E.G. benchy)
            // without the following closing operation, those regions will stay unfilled and cause small holes in the
            // expanded surface. look for narrow_ensure_vertical_wall_thickness_region_radius filter.
            let angle = bridges[bridge_id as usize].angle;
            result.extend(closing_ex(acc.as_slice(), closing_radius).into_iter().map(|ex| surface_of(SurfaceType::BottomBridge, angle, ex)));
        }
    }
    result
}

/// LayerRegion.cpp:455-489 `expand_expolygons()`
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

/// LayerRegion.cpp:491-534 `expand_bridges_detect_orientations()`: extracts bridging surfaces from "surfaces", expands them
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

/// LayerRegion.cpp:536-581 `expand_merge_surfaces()`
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
    // NOTE: see merge_bridges().
    let expanded = closing_ex(expanded.as_slice(), closing_radius);
    // Trim the zones by the expanded expolygons.
    for expansion_zone in expansion_zones {
        if expansion_zone.expanded_into {
            expansion_zone.expolygons = diff_ex(expansion_zone.expolygons.as_slice(), expanded.as_slice());
        }
    }

    expanded.into_iter().map(|expoly| surface_of(surface_type, Some(bridge_angle), expoly)).collect()
}

/// What `process_external_surfaces()` reads of the layer below.
pub struct LowerLayer {
    /// `to_polygons(lower_layer->lslices)`
    pub lslices: Polygons,
    /// `lower_layer->get_sparse_infill_max_void_area()`
    pub sparse_infill_max_void_area: f64,
}

/// LayerRegion.cpp:708 `EXTERNAL_SURFACES_OFFSET_PARAMETERS`
const EXTERNAL_SURFACES_JOIN_TYPE: JoinType = JoinType::jtSquare;
const EXTERNAL_SURFACES_MITER_LIMIT: f64 = 0.;

/// `surfaces_append(dst, src, surfaceTempl)` (Surface.hpp)
fn surfaces_append(dst: &mut Surfaces, src: ExPolygons, templ: &Surface) {
    dst.extend(src.into_iter().map(|expolygon| Surface {
        expolygon,
        surface_type: templ.surface_type,
        thickness: templ.thickness,
        thickness_layers: templ.thickness_layers,
        bridge_angle: templ.bridge_angle,
        extra_perimeters: templ.extra_perimeters,
        ..Default::default()
    }));
}

/// The loop over `top` and that over `internal` of `process_external_surfaces()`: the areas of `surfaces[i]` and of every
/// later surface that could be merged with it, which are left empty.
fn take_mergeable(surfaces: &mut [Surface], i: usize) -> Polygons {
    let mut polys = std::mem::take(&mut surfaces[i].expolygon).to_polygons();
    let (head, tail) = surfaces.split_at_mut(i + 1);
    for s2 in tail {
        if !s2.expolygon.is_empty() && surfaces_could_merge(&head[i], s2) {
            polys.extend(std::mem::take(&mut s2.expolygon).to_polygons());
        }
    }
    polys
}

/// LayerRegion.cpp:710-1042 `process_external_surfaces()` of 2.4.2: every top, bottom and bridge surface is offset by
/// `external_infill_margin` and clipped by the fill boundaries, in place of the waves of 2.4.1.
///
/// Its argument `lower_layer_covered` is read only where `voids` is not empty, and the line that fills `voids` is
/// commented out.
pub fn process_external_surfaces_by_offset(this: &mut LayerRegion, layer_height: f64, lower_layer: Option<&LowerLayer>) -> Result<()> {
    let config = this.region().config().engine_options.get();
    let infill_density = config.float("sparse_infill_density");
    let max_margin: i64;
    let mut default_margin: i64;
    let wall_loops = config.int("wall_loops") as i64;
    if wall_loops > 0 {
        let external_perimeter_flow = this.flow(FlowRole::ExternalPerimeter, layer_height)?;
        let perimeter_flow = this.flow(FlowRole::Perimeter, layer_height)?;
        let shell_width = 0.5f32 * external_perimeter_flow.scaled_width() as f32
            + external_perimeter_flow.scaled_spacing() as f32
            + (perimeter_flow.scaled_spacing() * (wall_loops - 1)) as f32;
        max_margin = (shell_width as f64 * 2f64.sqrt()) as i64;
        default_margin = max_margin;
        if (infill_density - 100.).abs() < EPSILON {
            // A fully solid region has no sparse infill to anchor the external surfaces into. Keep the
            // smaller legacy default here to avoid reclassifying large internal-solid areas as top surfaces.
            default_margin = (external_perimeter_flow.scaled_width() + perimeter_flow.scaled_spacing()) / 2
                + perimeter_flow.scaled_spacing() * (wall_loops - 1);
        }
    } else {
        max_margin = scaled_epsilon() as i64;
        default_margin = max_margin;
    }
    let has_infill = infill_density > 0.;
    //BBS
    let nozzle_diameter = nozzle_dmr_avg(this.print_config().engine_options.get(), config);
    let external_infill_margin = config.float_or_percent("external_infill_margin").get_abs_value(unscale_(max_margin as f64));
    let mut margin = scale_(external_infill_margin) as f32 as i64;
    let mut bridge_margin = f32::min(scale_(BRIDGE_INFILL_MARGIN) as f32, scale_(nozzle_diameter * BRIDGE_INFILL_MARGIN / 0.4) as f32) as i64;
    // if no infill, reduce the margin for everything to only the perimeter
    if !has_infill {
        margin = margin.min(max_margin);
        bridge_margin = bridge_margin.min(max_margin);
    }
    let infill_margin = margin;
    if margin < scaled_epsilon() as i64 {
        margin = default_margin;
    }
    let grown = |expolygon: &ExPolygon, margin: i64| expolygon.offset_ex(margin as f32, EXTERNAL_SURFACES_JOIN_TYPE, EXTERNAL_SURFACES_MITER_LIMIT);
    // `intersection_ex(offset(surface.expolygon.contour, margin, ...), offset_ex(surface.expolygon, margin, ...))`
    let grown_inside_contour = |expolygon: &ExPolygon, margin: i64| {
        let contour = expolygon.contour.offset(margin as f32, EXTERNAL_SURFACES_JOIN_TYPE, EXTERNAL_SURFACES_MITER_LIMIT);
        intersection_ex(contour.as_slice(), grown(expolygon, margin).as_slice())
    };

    // 1) Collect bottom and bridge surfaces, each of them grown by a fixed 3mm offset
    // for better anchoring.
    // Bottom surfaces, grown.
    let mut bottom = Surfaces::new();
    // Bridge surfaces, initialy not grown.
    let mut bridges = Surfaces::new();
    // Top surfaces, grown.
    let mut top = Surfaces::new();
    // Internal surfaces, not grown.
    let mut internal = Surfaces::new();
    // Areas, where an infill of various types (top, bottom, bottom bride, sparse, void) could be placed.
    let mut fill_boundaries = to_polygons(&this.fill_expolygons);

    // Collect top surfaces and internal surfaces.
    let max_grid_area = lower_layer.map_or(-1., |lower_layer| lower_layer.sparse_infill_max_void_area);
    for surface in &this.fill_surfaces.surfaces {
        match surface.surface_type {
            SurfaceType::Top => {
                // Collect the top surfaces, inflate them and trim them by the bottom surfaces.
                // This gives the priority to bottom surfaces.
                let expolygons = if max_grid_area < 0. || surface.expolygon.area() < max_grid_area {
                    grown(&surface.expolygon, margin)
                } else {
                    //BBS: Don't need to expand too much in this situation. Expand 3mm to eliminate hole and 1mm for contour
                    grown_inside_contour(&surface.expolygon, margin)
                };
                surfaces_append(&mut top, expolygons, surface);
            }
            // Grown by 3mm.
            SurfaceType::Bottom => surfaces_append(&mut bottom, grown(&surface.expolygon, margin), surface),
            SurfaceType::BottomBridge if lower_layer.is_none() => surfaces_append(&mut bottom, grown(&surface.expolygon, margin), surface),
            SurfaceType::BottomBridge => {
                if !surface.expolygon.is_empty() {
                    bridges.push(surface.clone());
                }
            }
            SurfaceType::InternalSolid => surfaces_append(&mut internal, grown_inside_contour(&surface.expolygon, infill_margin), surface),
            _ => internal.push(surface.clone()),
        }
    }

    match lower_layer.filter(|_| !bridges.is_empty()) {
        None => fill_boundaries = union_safety_offset(&fill_boundaries),
        Some(lower_layer) => {
            // 1) Calculate the inflated bridge regions, each constrained to its island.
            let fill_boundaries_ex = union_safety_offset_ex(fill_boundaries.as_slice());
            let mut bridges_grown: Vec<Polygons> = Vec::with_capacity(bridges.len());
            let mut bridge_bboxes: Vec<BoundingBox> = Vec::with_capacity(bridges.len());
            // Bridge expolygons, grown, to be tested for intersection with other bridge regions.
            let fill_boundaries_ex_bboxes: Vec<BoundingBox> = fill_boundaries_ex.iter().map(|ex| ex.contour.bounding_box()).collect();
            for bridge in &bridges {
                // Find the island of this bridge.
                let pt = bridge.expolygon.contour.points()[0];
                let island = fill_boundaries_ex.iter().zip(&fill_boundaries_ex_bboxes).find(|(ex, bbox)| bbox.contains_point(&pt) && ex.contains(&pt, true));
                // Grown by 3mm.
                //BBS: eliminate too narrow area to avoid generating bridge on top layer when wall loop is 1
                let mut polys = offset2(
                    std::slice::from_ref(&bridge.expolygon),
                    -scale_(nozzle_diameter * 0.1) as f32,
                    bridge_margin as f32,
                    EXTERNAL_SURFACES_JOIN_TYPE,
                    EXTERNAL_SURFACES_MITER_LIMIT,
                );
                if let Some((island, _)) = island {
                    // Found an island, to which this bridge region belongs. Trim it,
                    polys = intersection(polys.as_slice(), island);
                }
                bridge_bboxes.push(get_extents_polygons(&polys));
                bridges_grown.push(polys);
            }

            // 2) Group the bridge surfaces by overlaps.
            let mut bridge_group: Vec<Option<usize>> = vec![None; bridges.len()];
            let mut n_groups = 0;
            for i in 0..bridges.len() {
                // A grup id for this bridge.
                let mut group_id = bridge_group[i].unwrap_or_else(|| {
                    n_groups += 1;
                    n_groups - 1
                });
                bridge_group[i] = Some(group_id);
                // For all possibly overlaping bridges:
                for j in i + 1..bridges.len() {
                    if !bridge_bboxes[i].overlap(&bridge_bboxes[j]) || intersection(bridges_grown[i].as_slice(), bridges_grown[j].as_slice()).is_empty() {
                        continue;
                    }
                    // The two bridge regions intersect. Give them the same group id.
                    if let Some(group_id_new) = bridge_group[j] {
                        // The j'th bridge has been merged with some other bridge before.
                        for group in &mut bridge_group[..j] {
                            if *group == Some(group_id) {
                                *group = Some(group_id_new);
                            }
                        }
                        group_id = group_id_new;
                    }
                    bridge_group[j] = Some(group_id);
                }
            }

            // 3) Merge the groups with the same group id, detect bridges.
            for group_id in 0..n_groups {
                let members: Vec<usize> = (0..bridges.len()).filter(|&i| bridge_group[i] == Some(group_id)).collect();
                // This group has no regions assigned as these were moved into another group.
                let Some(&idx_last) = members.last() else { continue };
                // Collect the initial ungrown regions and the grown polygons.
                let mut initial = ExPolygons::new();
                let mut grown = Polygons::new();
                for &i in &members {
                    initial.push(std::mem::take(&mut bridges[i].expolygon));
                    grown.extend(bridges_grown[i].iter().cloned());
                }
                // detect bridge direction before merging grown surfaces otherwise adjacent bridges
                // would get merged into a single one while they need different directions
                // also, supply the original expolygon instead of the grown one, because in case
                // of very thin (but still working) anchors, the grown expolygon would go beyond them
                let custom_angle = std::f64::consts::PI * config.float("bridge_angle") / 180.;
                bridges[idx_last].bridge_angle = Some(if custom_angle > 0. {
                    custom_angle
                } else {
                    let (bridging_dir, _unsupported_dist) = detect_bridging_direction(&to_polygons(&initial), &lower_layer.lslices);
                    std::f64::consts::PI + bridging_dir.y.atan2(bridging_dir.x)
                });
                // without safety offset, artifacts are generated (GH #2494)
                surfaces_append(&mut bottom, union_safety_offset_ex(grown.as_slice()), &bridges[idx_last]);
            }

            fill_boundaries = to_polygons(&fill_boundaries_ex);
        }
    }

    let mut new_surfaces = Surfaces::new();
    // Intersect the grown surfaces with the actual fill boundaries.
    let bottom_polygons = surfaces_to_polygons(&bottom);
    // Merge top and bottom in a single collection.
    top.append(&mut bottom);
    for i in 0..top.len() {
        if top[i].expolygon.is_empty() {
            continue;
        }
        let mut polys = take_mergeable(&mut top, i);
        if top[i].surface_type == SurfaceType::Top {
            // Trim the top surfaces by the bottom surfaces. This gives the priority to the bottom surfaces.
            polys = diff(polys.as_slice(), bottom_polygons.as_slice());
        }
        // Don't use a safety offset as fill_boundaries were already united using the safety offset.
        surfaces_append(&mut new_surfaces, intersection_ex(polys.as_slice(), fill_boundaries.as_slice()), &top[i]);
    }

    // Subtract the new top surfaces from the other non-top surfaces and re-add them.
    let mut new_polygons = surfaces_to_polygons(&new_surfaces);
    if let Some(it) = internal.iter().position(|s| s.surface_type == SurfaceType::InternalSolid) {
        internal.swap(0, it);
    }
    for i in 0..internal.len() {
        if internal[i].expolygon.is_empty() {
            continue;
        }
        let polys = take_mergeable(&mut internal, i);
        let new_expolys = diff_ex(polys.as_slice(), new_polygons.as_slice());
        new_polygons.extend(to_polygons(&new_expolys));
        surfaces_append(&mut new_surfaces, intersection_ex(new_expolys.as_slice(), fill_boundaries.as_slice()), &internal[i]);
    }

    this.fill_surfaces.surfaces = new_surfaces;
    Ok(())
}

/// `to_polygons(const Surfaces &)` (Surface.hpp)
fn surfaces_to_polygons(surfaces: &[Surface]) -> Polygons {
    surfaces.iter().flat_map(|surface| surface.expolygon.to_polygons()).collect()
}

/// BridgeDetector.hpp:122-127 `detect_bridging_direction(const Polygons &to_cover, const Polygons &anchors_area)`
fn detect_bridging_direction(to_cover: &Polygons, anchors_area: &Polygons) -> (libslic3r::geometry::PointF, f64) {
    let overhang_area = diff(to_cover.as_slice(), anchors_area.as_slice());
    let polylines = libslic3r::geometry::polygon::to_polylines(&overhang_area);
    let floating = diff_pl(polylines.as_slice(), expand(anchors_area.as_slice(), scaled_epsilon() as f32).as_slice());
    detect_bridging_direction_from_lines(&libslic3r::geometry::to_lines_polylines(&floating), &overhang_area)
}

/// LayerRegion.cpp:583-703 `process_external_surfaces()` of 2.4.1. Its two arguments, the lower layer and the areas of it that are
/// covered, are not read.
pub fn process_external_surfaces(this: &mut LayerRegion, layer_height: f64) -> Result<()> {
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

    let custom_angle = config.float("bridge_angle");
    let bridges = if custom_angle > 0. {
        let bridge_angle = std::f64::consts::PI * custom_angle / 180.;
        expand_merge_surfaces(surfaces, SurfaceType::BottomBridge, &mut expansion_zones, closing_radius, bridge_angle)
    } else {
        expand_bridges_detect_orientations(surfaces, &mut expansion_zones, closing_radius)
    };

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
