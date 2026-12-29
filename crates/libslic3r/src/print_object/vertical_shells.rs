//! PrintObject.cpp 2301-2685: `PrintObject::discover_vertical_shells`.

use super::{flow, printing_region_config, surfaces_to_polygons, throw_if_canceled, PrintObject};
use crate::clipper::JoinType;
use crate::clipper_calls::{
    closing, diff, diff_ex, expand, intersection, intersection_ex, offset, to_polygons, union_, union_ex_polygons, ApplySafetyOffset,
    DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT,
};
use crate::clipper_utils::cpp::{offset2, Intersection, Offset2Ex, ShrinkEx};
use crate::flow::FlowRole;
use crate::geometry::{ExPolygons, Polygons};
use crate::layer::Layer;
use crate::libslic3r::{scaling_factor, EPSILON};
use crate::region_config::EnsureVerticalThicknessLevel;
use crate::surface::SurfaceType;
use crate::Result;

/// PrintObject.cpp:2307-2313 `struct DiscoverVerticalShellsCacheEntry`
#[derive(Default)]
struct DiscoverVerticalShellsCacheEntry {
    // Collected polygons, offsetted
    top_surfaces: Polygons,
    bottom_surfaces: Polygons,
    holes: Polygons,
}

const SURFACES_BOTTOM: [SurfaceType; 2] = [SurfaceType::Bottom, SurfaceType::BottomBridge];

/// The internal fill surfaces `discover_vertical_shells` gives a region in place of those it has.
struct NewInternalSurfaces {
    internal: ExPolygons,
    internal_void: ExPolygons,
    internal_solid: ExPolygons,
}

/// PrintObject.cpp:2301-2685 `void PrintObject::discover_vertical_shells()`
///
/// Not read here: the shell numbers of `multi_nozzle_diameter_mode` (:2255-2298, 2364-2368), which the front end does not
/// take yet.
pub(super) fn discover_vertical_shells(this: &mut PrintObject) -> Result<()> {
    let num_layers = if this.print_config.spiral_vase {
        (printing_region_config(this, 0).bottom_solid_layers as usize).min(this.layers.len())
    } else {
        this.layers.len()
    };
    let mut cache_top_botom_regions: Vec<DiscoverVerticalShellsCacheEntry> = Vec::new();
    cache_top_botom_regions.resize_with(num_layers, Default::default);
    let top_bottom_surfaces_all_regions = this.num_printing_regions() > 1 && !this.config.interface_shells;
    const TOP_BOTTOM_EXPANSION_COEFF: f32 = 0.05;
    let ensures = |this: &PrintObject, region_id: usize| {
        printing_region_config(this, region_id).ensure_vertical_shell_thickness != EnsureVerticalThicknessLevel::Disabled
    };

    if top_bottom_surfaces_all_regions {
        // This is a multi-material print and interface_shells are disabled, meaning that the vertical shell thickness
        // is calculated over all materials.
        // Is the "ensure vertical wall thickness" applicable to any region?
        let has_extra_layers = (0..this.num_printing_regions()).any(|region_id| ensures(this, region_id));
        if !has_extra_layers {
            // The "ensure vertical wall thickness" feature is not applicable to any of the regions. Quit.
            return Ok(());
        }
        let layers = &this.layers;
        let num_regions = this.num_printing_regions();
        let multi_diameter_mode = &this.print_config.multi_nozzle_diameter_mode_config;
        cache_top_botom_regions = PrintObject::parallel_for(num_layers, |idx_layer| {
            let layer = &layers[idx_layer];
            let mut cache = DiscoverVerticalShellsCacheEntry::default();
            // Simulate single set of perimeters over all merged regions.
            let mut perimeter_offset = 0f32;
            let mut perimeter_min_spacing = f32::MAX;
            for region_id in 0..num_regions {
                let layerm = &layer.regions()[region_id];
                let top_bottom_expansion = flow(layer, region_id, FlowRole::SolidInfill)?.scaled_spacing() as f32 * TOP_BOTTOM_EXPANSION_COEFF;
                // Top surfaces.
                cache.top_surfaces.extend(offset(layerm.slices.filter_by_type(SurfaceType::Top).as_slice(), top_bottom_expansion));
                // Bottom surfaces.
                cache.bottom_surfaces.extend(offset(layerm.slices.filter_by_types(&SURFACES_BOTTOM).as_slice(), top_bottom_expansion));
                let mut perimeters = layerm.slices.surfaces.iter().map(|s| s.extra_perimeters as u32).max().unwrap_or(0);
                // PrintObject.cpp 2457-2465: `int wall_loops = region_config.wall_loops.value;`, in multi-diameter mode
                // `multi_nozzle_wall_loops(...)` of the wall filament's nozzle; `perimeters += wall_loops;`.
                let region_config = layerm.region().config();
                let wall_loops = multi_diameter_mode.effective_wall_loops(region_config.perimeters as i32, region_config.wall_filament as u32);
                perimeters = perimeters.wrapping_add(wall_loops as u32);
                // Then calculate the infill offset.
                if perimeters > 0 {
                    let extflow = flow(layer, region_id, FlowRole::ExternalPerimeter)?;
                    let flow = flow(layer, region_id, FlowRole::Perimeter)?;
                    perimeter_offset = perimeter_offset.max(0.5f32.mul_add(
                        (extflow.scaled_width() + extflow.scaled_spacing()) as f32,
                        (perimeters as f32 - 1.) * flow.scaled_spacing() as f32,
                    ));
                    perimeter_min_spacing = perimeter_min_spacing.min(extflow.scaled_spacing().min(flow.scaled_spacing()) as f32);
                }
                cache.holes.extend(to_polygons(&layerm.fill_expolygons));
            }
            // Save some computing time by reducing the number of polygons.
            cache.top_surfaces = union_(cache.top_surfaces.as_slice());
            cache.bottom_surfaces = union_(cache.bottom_surfaces.as_slice());
            // For a multi-material print, simulate perimeter / infill split as if only a single extruder has been used for the whole print.
            if perimeter_offset > 0. {
                // The layer.lslices are forced to merge by expanding them first.
                cache.holes.extend(offset2(
                    &layer.lslices,
                    0.3 * perimeter_min_spacing,
                    (-0.3f32).mul_add(perimeter_min_spacing, -perimeter_offset),
                    DEFAULT_JOIN_TYPE,
                    DEFAULT_MITER_LIMIT,
                ));
            }
            cache.holes = union_(cache.holes.as_slice());
            Ok(cache)
        })?;
        throw_if_canceled(this)?;
    }

    for region_id in 0..this.num_printing_regions() {
        if !ensures(this, region_id) {
            // This region will be handled by discover_horizontal_shells().
            continue;
        }

        if !top_bottom_surfaces_all_regions {
            // This is either a single material print, or a multi-material print and interface_shells are enabled, meaning that the vertical shell thickness
            // is calculated over a single material.
            let layers = &this.layers;
            let cache_before = &cache_top_botom_regions;
            let cache = PrintObject::parallel_for(num_layers, |idx_layer| {
                let layer = &layers[idx_layer];
                let layerm = &layer.regions()[region_id];
                let top_bottom_expansion = flow(layer, region_id, FlowRole::SolidInfill)?.scaled_spacing() as f32 * TOP_BOTTOM_EXPANSION_COEFF;
                Ok((
                    // Top surfaces.
                    offset(layerm.slices.filter_by_type(SurfaceType::Top).as_slice(), top_bottom_expansion),
                    // Bottom surfaces.
                    offset(layerm.slices.filter_by_types(&SURFACES_BOTTOM).as_slice(), top_bottom_expansion),
                    // Holes over all regions. Only collect them once, they are valid for all region_id iterations.
                    cache_before[idx_layer]
                        .holes
                        .is_empty()
                        .then(|| layer.regions().iter().flat_map(|r| to_polygons(&r.fill_expolygons)).collect::<Polygons>()),
                ))
            })?;
            for (entry, (top_surfaces, bottom_surfaces, holes)) in cache_top_botom_regions.iter_mut().zip(cache) {
                entry.top_surfaces = top_surfaces;
                entry.bottom_surfaces = bottom_surfaces;
                if let Some(holes) = holes {
                    entry.holes = holes;
                }
            }
            throw_if_canceled(this)?;
        }

        let layers = &this.layers;
        let cache = &cache_top_botom_regions;
        let multi_diameter_mode = &this.print_config.multi_nozzle_diameter_mode_config;
        let new_surfaces =
            PrintObject::parallel_for(num_layers, |idx_layer| vertical_shell_of_layer(layers, cache, idx_layer, region_id, multi_diameter_mode))?;
        for (layer, new_surfaces) in this.layers.iter_mut().zip(new_surfaces) {
            if let Some(new_surfaces) = new_surfaces {
                // Assign resulting internal surfaces to layer.
                let fill_surfaces = &mut layer.regions_mut()[region_id].fill_surfaces;
                fill_surfaces.keep_types(&[SurfaceType::Top, SurfaceType::Bottom, SurfaceType::BottomBridge]);
                fill_surfaces.append(new_surfaces.internal, SurfaceType::Internal);
                fill_surfaces.append(new_surfaces.internal_void, SurfaceType::InternalVoid);
                fill_surfaces.append(new_surfaces.internal_solid, SurfaceType::InternalSolid);
            }
        }
        throw_if_canceled(this)?;
    }
    Ok(())
}

/// PrintConfig.hpp:1348-1357 `inline bool periodic_modifier_active(const PrintRegionConfig &cfg, int layer_id)`
fn periodic_modifier_active(cfg: &crate::region_config::PrintRegionConfig, layer_id: i32) -> bool {
    if !cfg.periodic_modifier || cfg.periodic_modifier_apply_layers < 1 || layer_id < 0 {
        return true;
    }
    let m = cfg.periodic_modifier_apply_layers;
    let n = cfg.periodic_modifier_skip_layers.max(0);
    (layer_id % (m + n)) < m
}

/// PrintObject.cpp:2341-2349 `static bool layer_skips_periodic_modifier(const PrintObject &object, int layer_id)`. Each
/// layer has every printing region of the object. Gate PERIODIC_MODIFIER_SHELLS_PIN (`=0`: no layer skips it).
fn layer_skips_periodic_modifier(layer: &Layer, layer_id: i32) -> bool {
    crate::faithful_gate("PERIODIC_MODIFIER_SHELLS_PIN")
        && layer.regions().iter().any(|layerm| {
            let cfg = layerm.region().config();
            cfg.periodic_modifier && !periodic_modifier_active(cfg, layer_id)
        })
}

/// The body of the parallel loop over the layers of `discover_vertical_shells`, PrintObject.cpp:2447-2668: the surfaces of
/// one region of one layer that take the place of its internal ones, none when they stay.
fn vertical_shell_of_layer(
    layers: &[Layer],
    cache_top_botom_regions: &[DiscoverVerticalShellsCacheEntry],
    idx_layer: usize,
    region_id: usize,
    multi_diameter_mode: &crate::print_config::MultiNozzleDiameterModeConfig,
) -> Result<Option<NewInternalSurfaces>> {
    let layer = &layers[idx_layer];
    let layerm = &layer.regions()[region_id];
    let region_config = layerm.region().config();
    let partial = region_config.ensure_vertical_shell_thickness == EnsureVerticalThicknessLevel::Partial;

    let solid_infill_flow = flow(layer, region_id, FlowRole::SolidInfill)?;
    let infill_line_spacing = solid_infill_flow.scaled_spacing();
    // Find a union of perimeters below / above this surface to guarantee a minimum shell thickness.
    let mut shell = Polygons::new();
    let min_perimeter_infill_spacing = infill_line_spacing as f32 * 1.05;
    let mut holes = cache_top_botom_regions[idx_layer].holes.clone();
    let combine_holes = |holes: &mut Polygons, holes2: &Polygons| {
        if holes.is_empty() || holes2.is_empty() {
            holes.clear();
        } else {
            *holes = intersection(holes.as_slice(), holes2.as_slice());
        }
    };
    let combine_shells = |shell: &mut Polygons, shells2: &Polygons| {
        if shell.is_empty() {
            *shell = shells2.clone();
        } else if !shells2.is_empty() {
            shell.extend_from_slice(shells2);
            // Running the union_ using the Clipper library piece by piece is cheaper
            // than running the union_ all at once.
            *shell = union_(shell.as_slice());
        }
    };
    let external_spacing = flow(layer, region_id, FlowRole::ExternalPerimeter)?.scaled_spacing() as f32;

    // PrintObject.cpp 2589-2592: `effective_top_shell_parameters`, `effective_bottom_shell_parameters`.
    let (n_top_layers, top_shell_thickness) = multi_diameter_mode.effective_top_shell_parameters(
        region_config.top_solid_layers as i32,
        region_config.top_solid_min_thickness,
        region_config.solid_infill_filament as u32,
    );
    let (n_bottom_layers, bottom_shell_thickness) = multi_diameter_mode.effective_bottom_shell_parameters(
        region_config.bottom_solid_layers as i32,
        region_config.bottom_solid_min_thickness,
        region_config.solid_infill_filament as u32,
    );
    if n_top_layers > 0 {
        // Gather top regions projected to this layer.
        let print_z = layer.print_z;
        let mut i = idx_layer + 1;
        let itop = idx_layer as i64 + n_top_layers as i64;
        let mut at_least_one_top_projected = false;
        while i < cache_top_botom_regions.len() && ((i as i64) < itop || layers[i].print_z - print_z < top_shell_thickness - EPSILON) {
            at_least_one_top_projected = true;
            let cache = &cache_top_botom_regions[i];
            if !partial {
                combine_holes(&mut holes, &cache.holes);
            }
            combine_shells(&mut shell, &cache.top_surfaces);
            i += 1;
        }
        if !at_least_one_top_projected && i < cache_top_botom_regions.len() {
            // Lets consider this a special case - with only 1 top solid and minimal shell thickness settings, the
            // boundaries of solid layers are not anchored over/under perimeters, so lets fix it by adding at least one
            // perimeter width of area
            let anchor_area = intersection(
                expand(cache_top_botom_regions[idx_layer].top_surfaces.as_slice(), external_spacing).as_slice(),
                to_polygons(&layers[i].lslices).as_slice(),
            );
            combine_shells(&mut shell, &anchor_area);
        }
    }
    if n_bottom_layers > 0 {
        // Gather bottom regions projected to this layer.
        let bottom_z = layer.bottom_z();
        let mut i = idx_layer as i64 - 1;
        let ibottom = idx_layer as i64 - n_bottom_layers as i64;
        let mut at_least_one_bottom_projected = false;
        while i >= 0 && (i > ibottom || bottom_z - layers[i as usize].bottom_z() < bottom_shell_thickness - EPSILON) {
            at_least_one_bottom_projected = true;
            let cache = &cache_top_botom_regions[i as usize];
            if !partial {
                combine_holes(&mut holes, &cache.holes);
            }
            combine_shells(&mut shell, &cache.bottom_surfaces);
            i -= 1;
        }

        if !at_least_one_bottom_projected && i >= 0 {
            let anchor_area = intersection(
                expand(cache_top_botom_regions[idx_layer].bottom_surfaces.as_slice(), external_spacing).as_slice(),
                to_polygons(&layers[i as usize].lslices).as_slice(),
            );
            combine_shells(&mut shell, &anchor_area);
        }
    }

    // Trim the shells region by the internal & internal void surfaces.
    let polygons_internal = surfaces_to_polygons(layerm.fill_surfaces.filter_by_types(&[
        SurfaceType::Internal,
        SurfaceType::InternalVoid,
        SurfaceType::InternalSolid,
    ]));
    shell = shell.as_slice().intersection(polygons_internal.as_slice(), ApplySafetyOffset::Yes);
    // A skipped periodic modifier leaves a 0-wall layer next to a walled layer.
    // Do not fill that missing-wall band with solid infill.
    if !layer_skips_periodic_modifier(layer, idx_layer as i32) {
        shell.extend(diff(polygons_internal.as_slice(), holes.as_slice()));
    }
    if shell.is_empty() {
        return Ok(None);
    }

    // Append the internal solids, so they will be merged with the new ones.
    shell.extend(surfaces_to_polygons(layerm.fill_surfaces.filter_by_type(SurfaceType::InternalSolid)));

    // These regions will be filled by a rectilinear full infill. Currently this type of infill
    // only fills regions, which fit at least a single line. To avoid gaps in the sparse infill,
    // make sure that this region does not contain parts narrower than the infill spacing width.
    let mut regularized_shell;
    {
        // Open to remove (filter out) regions narrower than a bit less than an infill extrusion line width.
        // Such narrow regions are difficult to fill in with a gap fill algorithm (or Arachne), however they are most likely
        // not needed for print stability / quality.
        let narrow_ensure_vertical_wall_thickness_region_radius = 0.5f32 * 0.65f32 * min_perimeter_infill_spacing;
        // Then close gaps narrower than 1.2 * line width, such gaps are difficult to fill in with sparse infill,
        // thus they will be merged into the solid infill.
        let narrow_sparse_infill_region_radius = 0.5f32 * 1.2f32 * min_perimeter_infill_spacing;
        // Finally expand the infill a bit to remove tiny gaps between solid infill and the other regions.
        let tiny_overlap_radius = 0.2f32 * min_perimeter_infill_spacing;
        regularized_shell = union_ex_polygons(&shell)
            .as_slice()
            .offset2_ex(
                -narrow_ensure_vertical_wall_thickness_region_radius,
                narrow_ensure_vertical_wall_thickness_region_radius + narrow_sparse_infill_region_radius,
                JoinType::jtSquare,
                DEFAULT_MITER_LIMIT,
            )
            .as_slice()
            .shrink_ex(narrow_sparse_infill_region_radius - tiny_overlap_radius, JoinType::jtSquare, DEFAULT_MITER_LIMIT);

        // The opening operation may cause scattered tiny drops on the smooth parts of the model, filter them out
        let shrinked_bottom_slice = if idx_layer > 0 { to_polygons(&layers[idx_layer - 1].lslices) } else { Polygons::new() };
        let shrinked_upper_slice = layers.get(idx_layer + 1).map_or_else(Polygons::new, |l| to_polygons(&l.lslices));
        let object_volume = intersection(shrinked_bottom_slice.as_slice(), shrinked_upper_slice.as_slice());
        let internal_volume = closing(polygons_internal.as_slice(), (EPSILON / scaling_factor()).trunc() as f32);

        // The regularization operation may cause scattered tiny drops on the smooth parts of the model, filter them out
        // If the region checks both following conditions, it is removed:
        //   1. the area is very small,
        //      OR the area is quite small and it is fully wrapped in model (not visible)
        //      the in-model condition is there due to small sloping surfaces, e.g. top of the hull of the benchy
        //   2. the area does not fully cover an internal polygon
        //         This is there mainly for a very thin parts, where the solid layers would be missing if the part area is quite small
        let area_1_5 = (min_perimeter_infill_spacing * ((1.5 / scaling_factor()) as i64) as f32) as f64;
        let area_8 = (min_perimeter_infill_spacing * ((8.0 / scaling_factor()) as i64) as f32) as f64;
        regularized_shell.retain(|p| {
            let area = p.area();
            !((area < area_1_5 || (area < area_8 && diff(p.to_polygons().as_slice(), object_volume.as_slice()).is_empty()))
                && diff(internal_volume.as_slice(), expand(p.to_polygons().as_slice(), min_perimeter_infill_spacing).as_slice()).len()
                    >= internal_volume.len())
        });
    }
    if regularized_shell.is_empty() {
        return Ok(None);
    }

    Ok(Some(NewInternalSurfaces {
        internal_solid: intersection_ex(polygons_internal.as_slice(), regularized_shell.as_slice()),
        // Trim the internal & internalvoid by the shell.
        internal: diff_ex(layerm.fill_surfaces.filter_by_type(SurfaceType::Internal).as_slice(), regularized_shell.as_slice()),
        internal_void: diff_ex(layerm.fill_surfaces.filter_by_type(SurfaceType::InternalVoid).as_slice(), regularized_shell.as_slice()),
    }))
}
