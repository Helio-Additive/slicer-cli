//! Support/SupportCommon.cpp. What OrcaSlicer does as Bambu Studio is `libslic3r::support::support_common`.

use crate::clipper_z_utils as cz;
use crate::exclusion_volume_geometry::{active_bed_exclusion_footprints_by_extruder, bed_exclusion_physical_extruders};
use crate::infill_pattern::InfillPattern as OwnInfillPattern;
use crate::print::applied;
use crate::print_config::bed_exclude::{get_bed_excluded_regions_by_extruder, has_bed_exclude_volumes};
use crate::print_config::enums::{BrimType, SupportMaterialStyle};
use crate::print_config::is_bbl_printer;
use crate::support::support_parameters::SupportParameters;
use libslic3r::clipper::JoinType;
use libslic3r::clipper2::clipper2_z::ClipType;
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionMultiPath, ExtrusionPath, ExtrusionRole};
use libslic3r::flow::{Flow, FlowResult};
use libslic3r::geometry::{ExPolygon, ExPolygons, Point, Polygon, Polygons, Polylines};
use libslic3r::libslic3r::{scaling_factor, PointRound, EPSILON};
use libslic3r::print::faithful as pf;
use libslic3r::print_config::{enums, InfillPattern};
use libslic3r::slicing::SlicingParams as SlicingParameters;
use libslic3r::support::support_common::{
    compact_layers, cu, cu_expolygon, deg2rad_f32, draw_perimeters, extrusion_entities_append_paths, fill_expolygons_generate_paths,
    fill_expolygons_generate_paths_params, idx_higher_or_equal, is_approx, layer_cache_pair, support_fill_params, support_generator_layer_less, ExtrusionEntitiesPtr,
    ExtrusionPathFragment, ExtrusionPathFragmentEnd, InterfaceLayerType, LoopInterfaceProcessor, SupportFill, SupportFillers, SupportGeneratorLayerExtruded, LC_BASE,
    LC_BASE_INTERFACE, LC_BOTTOM_CONTACT, LC_INTERFACE, LC_TOP_CONTACT, NULL_LAYER, SUPPORT_TYPES_INTERFACE,
};
use libslic3r::support::support_layer::{SupporLayerType, SupportGeneratorLayer, SupportGeneratorLayerStorage, SupportGeneratorLayersPtr};
use libslic3r::Coord;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::print_object::has_brim;
use std::rc::Rc;

/// libslic3r.h `#define scale_(val) ((val) / SCALING_FACTOR)`
fn scale_(val: f64) -> f64 {
    val / scaling_factor()
}

/// SupportCommon.cpp:61-69 `int object_layer_id_at_z(const PrintObject &object, const coordf_t print_z)`
fn object_layer_id_at_z(object: &pf::PrintObject, print_z: f64) -> i32 {
    let layers = object.layers();
    if layers.is_empty() {
        return -1;
    }
    let it = layers.partition_point(|layer| layer.print_z < print_z - EPSILON);
    (if it == layers.len() { layers.len() - 1 } else { it }) as i32
}

/// SupportCommon.cpp:71-79 `bool support_layer_uses_interface_material(const SupportGeneratorLayer &layer)`
fn support_layer_uses_interface_material(layer: &SupportGeneratorLayer) -> bool {
    SUPPORT_TYPES_INTERFACE.contains(&layer.layer_type)
}

/// SupportCommon.cpp:81-85 `void trim_polygons(Polygons &polygons, const Polygons &excluded)`
fn trim_polygons(polygons: &mut Polygons, excluded: &Polygons) {
    if !polygons.is_empty() && !excluded.is_empty() {
        *polygons = cu::diff(polygons, excluded, cu::ApplySafetyOffset::Yes);
    }
}

/// SupportCommon.cpp:89-102 `std::vector<unsigned int> support_exclusion_filaments(const PrintObject &object, const bool
/// interface_material)`
pub fn support_exclusion_filaments(object: &pf::PrintObject, print: &pf::Print, interface_material: bool) -> Vec<u32> {
    let configured = object.config().int(if interface_material { "support_interface_filament" } else { "support_filament" });
    if configured > 0 {
        return vec![(configured - 1) as u32];
    }

    // "Current filament" is assigned during tool ordering, not from the
    // supported object. It may therefore use a filament from another object,
    // or one selected for flush-into-support, on any particular layer.
    applied::extruders(print, false)
}

/// SupportCommon.cpp:104-139 `std::vector<Polygons> support_exclusion_areas_for_layers(const PrintObject &object, const
/// std::vector<std::pair<coordf_t, coordf_t>> &layer_z_ranges, const bool interface_material)`
pub fn support_exclusion_areas_for_layers(object: &pf::PrintObject, print: &pf::Print, layer_z_ranges: &[(f64, f64)], interface_material: bool) -> Vec<Polygons> {
    let mut result: Vec<Polygons> = vec![Polygons::new(); layer_z_ranges.len()];
    if layer_z_ranges.is_empty() {
        return result;
    }

    // Preserve established support output for legacy bed-exclude areas. Support
    // avoidance is an opt-in property of explicit collision volumes.
    if !has_bed_exclude_volumes(print.config()) {
        return result;
    }

    let mut regions_by_extruder = get_bed_excluded_regions_by_extruder(print.config());
    for regions in &mut regions_by_extruder {
        regions.retain(|region| region.is_collision_volume());
    }
    if regions_by_extruder.iter().all(|regions| regions.is_empty()) {
        return result;
    }

    let filaments = support_exclusion_filaments(object, print, interface_material);
    for (areas, &(z_min, z_max)) in result.iter_mut().zip(layer_z_ranges) {
        let layer_id = object_layer_id_at_z(object, z_max);
        let physical_extruders = bed_exclusion_physical_extruders(
            print.config(),
            print.m_nozzle_group_result.as_deref(),
            is_bbl_printer(print.config()),
            &filaments,
            regions_by_extruder.len(),
            layer_id,
        );
        // ExclusionVolumeGeometry.cpp:167-184 `active_bed_exclusion_footprints_for_object(..)`
        let mut footprints = ExPolygons::new();
        for instance in object.instances() {
            let instance_shift = instance.shift_without_plate_offset(print);
            let shift = Point::new(-instance_shift.x, -instance_shift.y);
            footprints.extend(active_bed_exclusion_footprints_by_extruder(
                &regions_by_extruder,
                &physical_extruders,
                z_min,
                z_max,
                shift,
                scale_(EPSILON) as i64,
            ));
        }
        if !footprints.is_empty() {
            *areas = libslic3r::support::support_material::material::to_polygons(&cu::union_ex_expolygons(&footprints));
        }
    }
    result
}

/// SupportCommon.cpp:141-184 `void trim_support_layers_by_exclusion_volumes(const PrintObject &object, const
/// SupportGeneratorLayersPtr &raft_layers, ... &base_interface_layers)`: `sources` are the six lists.
pub fn trim_support_layers_by_exclusion_volumes(
    object: &pf::PrintObject,
    print: &pf::Print,
    sources: [&SupportGeneratorLayersPtr; 6],
    layer_storage: &mut SupportGeneratorLayerStorage,
) {
    let mut layers: SupportGeneratorLayersPtr = sources.into_iter().flatten().copied().collect();
    layers.sort_unstable();
    layers.dedup();

    for interface_material in [false, true] {
        let mut selected: SupportGeneratorLayersPtr = Vec::new();
        let mut z_ranges: Vec<(f64, f64)> = Vec::new();
        for &layer in &layers {
            if layer != NULL_LAYER && support_layer_uses_interface_material(&layer_storage[layer]) == interface_material {
                selected.push(layer);
                z_ranges.push((layer_storage[layer].bottom_print_z(), layer_storage[layer].print_z));
            }
        }

        let excluded = support_exclusion_areas_for_layers(object, print, &z_ranges, interface_material);
        for (&layer, excluded) in selected.iter().zip(&excluded) {
            let layer = &mut layer_storage[layer];
            trim_polygons(&mut layer.polygons, excluded);
            for polygons in [&mut layer.contact_polygons, &mut layer.overhang_polygons, &mut layer.enforcer_polygons].into_iter().flatten() {
                trim_polygons(polygons, excluded);
            }
        }
    }
}

/// SupportCommon.cpp:240-294, the lambda `insert_layer` of generate_interface_layers(): inserts a new layer into
/// base_interface_layers, if intersection with base exists.
#[allow(clippy::too_many_arguments)]
fn generate_interface_layers_insert_layer(
    layer_storage: &mut SupportGeneratorLayerStorage,
    smooth_supports: bool,
    closing_distance: f64,
    smoothing_distance: f64,
    minimum_island_radius_top: f64,
    minimum_island_radius_bottom: f64,
    intermediate_layer: usize,
    bottom: &mut Polygons,
    top: Polygons,
    top_interface_layer: Option<usize>,
    subtract: Option<usize>,
    r#type: SupporLayerType,
) -> Option<usize> {
    let has_top_interface = top_interface_layer.map(|l| !layer_storage[l].polygons.is_empty()).unwrap_or(false);
    debug_assert!(!bottom.is_empty() || !top.is_empty() || has_top_interface);
    // ORCA: regularize interfaces using the top/bottom radii.
    let regularize = |polys: &Polygons, minimum_island_radius: f64| -> Polygons {
        if polys.is_empty() {
            return Polygons::new();
        }
        if smooth_supports {
            libslic3r::mutable_polygon::smooth_outward_polygons(
                // closing(Polygons, float delta1, float delta2, SUPPORT_SURFACES_OFFSET_PARAMETERS)
                cu::closing(polys, (closing_distance + minimum_island_radius) as f32, closing_distance as f32, JoinType::jtSquare, 0.),
                // smooth_outward(Polygons, coord_t clip_dist_scaled)
                smoothing_distance as Coord,
            )
        } else {
            cu::union_safety_offset(polys)
        }
    };
    // ORCA: apply independent smoothing to bottom vs top.
    let mut bottom_polys = regularize(bottom, minimum_island_radius_bottom);
    bottom_polys.extend(regularize(&top, minimum_island_radius_top));
    *bottom = cu::intersection(&bottom_polys, &layer_storage[intermediate_layer].polygons, cu::ApplySafetyOffset::No);
    if has_top_interface {
        // Don't trim the precomputed Organic supports top interface with base layer
        // as the precomputed top interface likely expands over multiple tree tips.
        let top_interface_layer = top_interface_layer.unwrap();
        *bottom = cu::union_2(&layer_storage[top_interface_layer].polygons, bottom);
        layer_storage[top_interface_layer].polygons.clear();
    }
    if !bottom.is_empty() {
        //FIXME Remove non-printable tiny islands, let them be printed using the base support.
        //bottom = opening(std::move(bottom), minimum_island_radius);
        if !bottom.is_empty() {
            let layer_new = match top_interface_layer {
                Some(l) => l,
                None => {
                    let idx = layer_storage.len();
                    layer_storage.allocate(r#type);
                    idx
                }
            };
            let (print_z, bottom_z, height, bridging) = {
                let il = &layer_storage[intermediate_layer];
                (il.print_z, il.bottom_z, il.height, il.bridging)
            };
            {
                let l = &mut layer_storage[layer_new];
                l.polygons = std::mem::take(bottom);
                l.print_z = print_z;
                l.bottom_z = bottom_z;
                l.height = height;
                l.bridging = bridging;
            }
            // Subtract the interface from the base regions.
            let trimmed = cu::diff(&layer_storage[intermediate_layer].polygons, &layer_storage[layer_new].polygons, cu::ApplySafetyOffset::No);
            layer_storage[intermediate_layer].polygons = trimmed;
            if let Some(subtract) = subtract {
                // Trim the base interface layer with the interface layer.
                let trimmed = cu::diff(&layer_storage[layer_new].polygons, &layer_storage[subtract].polygons, cu::ApplySafetyOffset::No);
                layer_storage[layer_new].polygons = trimmed;
            }
            //FIXME filter layer_new.polygons islands by a minimum area?
            //                  $interface_area = [ grep abs($_->area) >= $area_threshold, @$interface_area ];
            return Some(layer_new);
        }
    }
    None
}

/// SupportCommon.cpp:194-402 `std::pair<SupportGeneratorLayersPtr, SupportGeneratorLayersPtr>
/// generate_interface_layers(...)`: converts some of the intermediate layers into top/bottom interface layers as well as
/// base interface layers.
#[allow(clippy::too_many_arguments)]
pub fn generate_interface_layers(
    support_params: &SupportParameters,
    bottom_contacts: &SupportGeneratorLayersPtr,
    top_contacts: &SupportGeneratorLayersPtr,
    // Input / output, will be merged with output. Only provided for Organic supports.
    top_interface_layers: &mut SupportGeneratorLayersPtr,
    top_base_interface_layers: &mut SupportGeneratorLayersPtr,
    // Input, will be trimmed with the newly created interface layers.
    intermediate_layers: &SupportGeneratorLayersPtr,
    layer_storage: &mut SupportGeneratorLayerStorage,
) -> (SupportGeneratorLayersPtr, SupportGeneratorLayersPtr) {
    let mut base_and_interface_layers: (SupportGeneratorLayersPtr, SupportGeneratorLayersPtr) = (Vec::new(), Vec::new());

    if !intermediate_layers.is_empty() && support_params.has_interfaces() {
        // For all intermediate layers, collect top contact surfaces, which are not further than support_material_interface_layers.
        let snug_supports = support_params.support_style == SupportMaterialStyle::SmsSnug as i32;
        let smooth_supports = support_params.support_style != SupportMaterialStyle::SmsGrid as i32;
        // Contacts printed separately consume one requested interface layer. Organic
        // bottom contacts are projection seeds and are not printed separately.
        let organic_tree = support_params.support_style == SupportMaterialStyle::SmsTreeOrganic as i32;
        let num_top_interface_layers = if support_params.has_top_contacts { support_params.num_top_interface_layers - 1 } else { 0 };
        let num_bottom_interface_layers =
            if support_params.has_bottom_contacts { support_params.num_bottom_interface_layers - if organic_tree { 0 } else { 1 } } else { 0 };
        let num_top_base_interface_layers = support_params.num_top_base_interface_layers.min(num_top_interface_layers);
        let num_bottom_base_interface_layers = support_params.num_bottom_base_interface_layers.min(num_bottom_interface_layers);
        let num_top_interface_layers_only = (num_top_interface_layers - num_top_base_interface_layers) as i32;
        let num_bottom_interface_layers_only = (num_bottom_interface_layers - num_bottom_base_interface_layers) as i32;

        let mut interface_layers: SupportGeneratorLayersPtr = vec![NULL_LAYER; intermediate_layers.len()];
        let mut base_interface_layers: SupportGeneratorLayersPtr = Vec::new();
        if support_params.has_base_interfaces() {
            base_interface_layers = vec![NULL_LAYER; intermediate_layers.len()];
        }
        let smoothing_distance = support_params.support_material_interface_flow.scaled_spacing() as f64 * 1.5;
        // ORCA: use top/bottom interface densities for smoothing.
        let interface_flow_scaled_spacing = support_params.support_material_interface_flow.scaled_spacing() as f64;
        let minimum_island_radius_top = interface_flow_scaled_spacing / support_params.top_interface_density;
        let minimum_island_radius_bottom = interface_flow_scaled_spacing / support_params.bottom_interface_density;
        let closing_distance = smoothing_distance; // scaled<float>(config.support_material_closing_radius.value);
        {
            // Gather the top / bottom contact layers intersecting with num_interface_layers resp. num_interface_layers_only intermediate layers above / below
            // this intermediate layer.
            // Index of the first top contact layer intersecting the current intermediate layer.
            let mut idx_top_contact_first: isize = -1;
            // Index of the first bottom contact layer intersecting the current intermediate layer.
            let mut idx_bottom_contact_first: isize = -1;
            // Index of the first top interface layer intersecting the current intermediate layer.
            let mut idx_top_interface_first: isize = -1;
            // Index of the first top contact interface layer intersecting the current intermediate layer.
            let mut idx_top_base_interface_first: isize = -1;
            let num_intermediate = intermediate_layers.len() as i32;
            let overhang_or_polygons = |layer: &SupportGeneratorLayer| -> Polygons {
                if snug_supports {
                    layer.overhang_polygons.as_ref().expect("overhang_polygons of a top contact layer").clone()
                } else {
                    layer.polygons.clone()
                }
            };
            for idx_intermediate_layer in 0..num_intermediate {
                let intermediate_layer = intermediate_layers[idx_intermediate_layer as usize];
                let (intermediate_print_z, intermediate_bottom_z) = (layer_storage[intermediate_layer].print_z, layer_storage[intermediate_layer].bottom_z);
                let mut polygons_top_contact_projected_interface: Polygons = Vec::new();
                let mut polygons_top_contact_projected_base: Polygons = Vec::new();
                let mut polygons_bottom_contact_projected_interface: Polygons = Vec::new();
                let mut polygons_bottom_contact_projected_base: Polygons = Vec::new();
                if num_top_interface_layers > 0 {
                    // Top Z coordinate of a slab, over which we are collecting the top / bottom contact surfaces
                    let above = |layers: i32| layer_storage[intermediate_layers[(num_intermediate - 1).min(idx_intermediate_layer + layers - 1) as usize]].print_z;
                    let top_z = above(num_top_interface_layers as i32);
                    let mut top_interface_z = f64::MAX;
                    if num_top_base_interface_layers > 0 {
                        // Some top base interface layers will be generated.
                        top_interface_z = if num_top_interface_layers_only == 0 {
                            // Only base interface layers to generate.
                            -f64::MAX
                        } else {
                            above(num_top_interface_layers_only)
                        };
                    }
                    // Move idx_top_contact_first up until above the current print_z.
                    idx_top_contact_first = idx_higher_or_equal(top_contacts, idx_top_contact_first, |&layer| layer_storage[layer].print_z >= intermediate_print_z); //  - EPSILON
                    // Collect the top contact areas above this intermediate layer, below top_z.
                    for idx_top_contact in idx_top_contact_first..top_contacts.len() as isize {
                        let top_contact_layer = &layer_storage[top_contacts[idx_top_contact as usize]];
                        //FIXME maybe this adds one interface layer in excess?
                        if top_contact_layer.bottom_z - EPSILON > top_z {
                            break;
                        }
                        // For snug supports, project the overhang polygons covering the whole overhang, so that they will merge without a gap with support polygons of the other layers.
                        // For grid supports, merging of support regions will be performed by the projection into grid.
                        let src = overhang_or_polygons(top_contact_layer);
                        if top_contact_layer.bottom_z - EPSILON > top_interface_z {
                            polygons_top_contact_projected_base.extend(src);
                        } else {
                            polygons_top_contact_projected_interface.extend(src);
                        }
                    }
                }
                if num_bottom_interface_layers > 0 {
                    // Bottom Z coordinate of a slab, over which we are collecting the top / bottom contact surfaces
                    let bottom_z = layer_storage[intermediate_layers[0.max(idx_intermediate_layer - num_bottom_interface_layers as i32 + 1) as usize]].bottom_z;
                    let mut bottom_interface_z = -f64::MAX;
                    if num_bottom_base_interface_layers > 0 {
                        // Some bottom base interface layers will be generated.
                        bottom_interface_z = if num_bottom_interface_layers_only == 0 {
                            // Only base interface layers to generate.
                            f64::MAX
                        } else {
                            layer_storage[intermediate_layers[0.max(idx_intermediate_layer - num_bottom_interface_layers_only) as usize]].bottom_z
                        };
                    }
                    // Move idx_bottom_contact_first up until touching bottom_z.
                    idx_bottom_contact_first =
                        idx_higher_or_equal(bottom_contacts, idx_bottom_contact_first, |&layer| layer_storage[layer].print_z >= bottom_z - EPSILON);
                    // Collect the top contact areas above this intermediate layer, below top_z.
                    for idx_bottom_contact in idx_bottom_contact_first..bottom_contacts.len() as isize {
                        let bottom_contact_layer = &layer_storage[bottom_contacts[idx_bottom_contact as usize]];
                        if bottom_contact_layer.print_z - EPSILON > intermediate_bottom_z {
                            break;
                        }
                        if bottom_contact_layer.print_z - EPSILON > bottom_interface_z {
                            polygons_bottom_contact_projected_interface.extend(bottom_contact_layer.polygons.iter().cloned());
                        } else {
                            polygons_bottom_contact_projected_base.extend(bottom_contact_layer.polygons.iter().cloned());
                        }
                    }
                }
                let resolve_same_layer = |layers: &SupportGeneratorLayersPtr, idx: &mut isize, print_z: f64, layer_storage: &SupportGeneratorLayerStorage| -> Option<usize> {
                    if !layers.is_empty() {
                        *idx = idx_higher_or_equal(layers, *idx, |&layer| layer_storage[layer].print_z > print_z - EPSILON);
                        if *idx < layers.len() as isize && layer_storage[layers[*idx as usize]].print_z < print_z + EPSILON {
                            return Some(layers[*idx as usize]);
                        }
                    }
                    None
                };
                let top_interface_layer = resolve_same_layer(top_interface_layers, &mut idx_top_interface_first, intermediate_print_z, layer_storage);
                let top_base_interface_layer =
                    resolve_same_layer(top_base_interface_layers, &mut idx_top_base_interface_first, intermediate_print_z, layer_storage);
                let mut interface_layer: Option<usize> = None;
                if !polygons_bottom_contact_projected_interface.is_empty()
                    || !polygons_top_contact_projected_interface.is_empty()
                    || top_interface_layer.map(|l| !layer_storage[l].polygons.is_empty()).unwrap_or(false)
                {
                    let r#type =
                        if polygons_top_contact_projected_interface.is_empty() { SupporLayerType::SltBottomInterface } else { SupporLayerType::SltTopInterface };
                    interface_layer = generate_interface_layers_insert_layer(
                        layer_storage,
                        smooth_supports,
                        closing_distance,
                        smoothing_distance,
                        minimum_island_radius_top,
                        minimum_island_radius_bottom,
                        intermediate_layer,
                        &mut polygons_bottom_contact_projected_interface,
                        std::mem::take(&mut polygons_top_contact_projected_interface),
                        top_interface_layer,
                        None,
                        r#type,
                    );
                    interface_layers[idx_intermediate_layer as usize] = interface_layer.unwrap_or(NULL_LAYER);
                }
                if !polygons_bottom_contact_projected_base.is_empty()
                    || !polygons_top_contact_projected_base.is_empty()
                    || top_base_interface_layer.map(|l| !layer_storage[l].polygons.is_empty()).unwrap_or(false)
                {
                    base_interface_layers[idx_intermediate_layer as usize] = generate_interface_layers_insert_layer(
                        layer_storage,
                        smooth_supports,
                        closing_distance,
                        smoothing_distance,
                        minimum_island_radius_top,
                        minimum_island_radius_bottom,
                        intermediate_layer,
                        &mut polygons_bottom_contact_projected_base,
                        std::mem::take(&mut polygons_top_contact_projected_base),
                        top_base_interface_layer,
                        interface_layer,
                        SupporLayerType::SltBase,
                    )
                    .unwrap_or(NULL_LAYER);
                }
            }
        }

        // Compress contact_out, remove the nullptr items.
        // The parallel_for above may not have merged all the interface and base_interface layers
        // generated by the Organic supports code, do it here.
        let merge_remove_empty = |in1: &mut SupportGeneratorLayersPtr, in2: &mut SupportGeneratorLayersPtr, layer_storage: &SupportGeneratorLayerStorage| -> SupportGeneratorLayersPtr {
            compact_layers(in1, layer_storage);
            compact_layers(in2, layer_storage);
            if in2.is_empty() {
                std::mem::take(in1)
            } else if in1.is_empty() {
                std::mem::take(in2)
            } else {
                // std::merge(in1, in2, [](auto* l, auto* r) { return l->print_z < r->print_z; })
                let mut out: SupportGeneratorLayersPtr = Vec::with_capacity(in1.len() + in2.len());
                let (mut i, mut j) = (0, 0);
                while i < in1.len() && j < in2.len() {
                    if layer_storage[in2[j]].print_z < layer_storage[in1[i]].print_z {
                        out.push(in2[j]);
                        j += 1;
                    } else {
                        out.push(in1[i]);
                        i += 1;
                    }
                }
                out.extend_from_slice(&in1[i..]);
                out.extend_from_slice(&in2[j..]);
                out
            }
        };
        base_and_interface_layers.0 = merge_remove_empty(&mut interface_layers, top_interface_layers, layer_storage);
        base_and_interface_layers.1 = merge_remove_empty(&mut base_interface_layers, top_base_interface_layers, layer_storage);
    }

    base_and_interface_layers
}

/// SupportCommon.cpp:1682-1706 `struct LayerCacheItem` and `struct LayerCache` of generate_support_toolpaths(). The five
/// `SupportGeneratorLayerExtruded` of a cache are `layers[LC_*]`; an item names its one by that index.
#[derive(Debug, Clone, Default)]
struct LayerCacheItem {
    layer_extruded: usize,
    overlapping: Vec<usize>,
}

#[derive(Debug, Clone, Default)]
struct LayerCache {
    layers: [SupportGeneratorLayerExtruded; 5],
    nonempty: Vec<LayerCacheItem>,
    // Orca: support interface ironing
    polys_to_iron: Polygons,
    ironing_angle: f32,
}

impl LayerCache {
    /// `add_nonempty_and_sort()`
    fn add_nonempty_and_sort(&mut self, layer_storage: &SupportGeneratorLayerStorage) {
        for item in [LC_BOTTOM_CONTACT, LC_TOP_CONTACT, LC_INTERFACE, LC_BASE_INTERFACE, LC_BASE] {
            if !self.layers[item].empty(layer_storage) {
                self.nonempty.push(LayerCacheItem { layer_extruded: item, overlapping: Vec::new() });
            }
        }
        // Sort the layers with the same print_z coordinate by their heights, thickest first.
        let height = |lc: &LayerCacheItem| layer_storage[self.layers[lc.layer_extruded].layer.unwrap()].height;
        let mut nonempty = std::mem::take(&mut self.nonempty);
        nonempty.sort_by(|lc1, lc2| {
            if height(lc1) > height(lc2) {
                std::cmp::Ordering::Less
            } else if height(lc2) > height(lc1) {
                std::cmp::Ordering::Greater
            } else {
                std::cmp::Ordering::Equal
            }
        });
        self.nonempty = nonempty;
    }
}

/// SupportCommon.cpp:404-572 `SupportGeneratorLayersPtr generate_raft_base(...)`
///
/// Generate raft layers, also expand the 1st support layer
/// in case there is no raft layer to improve support adhesion.
#[allow(clippy::too_many_arguments)]
pub fn generate_raft_base(
    object: &pf::PrintObject,
    print: &pf::Print,
    support_params: &SupportParameters,
    slicing_params: &SlicingParameters,
    top_contacts: &SupportGeneratorLayersPtr,
    interface_layers: &SupportGeneratorLayersPtr,
    base_interface_layers: &SupportGeneratorLayersPtr,
    base_layers: &SupportGeneratorLayersPtr,
    layer_storage: &mut SupportGeneratorLayerStorage,
) -> SupportGeneratorLayersPtr {
    use cu::ApplySafetyOffset::No;
    // If there is brim to be generated, calculate the trimming regions.
    let mut brim: Polygons = Vec::new();
    if has_brim(object, print) {
        // The object does not have a raft.
        // Calculate the area covered by the brim.
        let brim_type = object.config().int("brim_type");
        // btLeadingEdgeOnly only means anything on a belt printer, where this code path
        // does not run; elsewhere it degrades to an outer brim (see Brim.cpp).
        let brim_outer = brim_type == BrimType::BtOuterOnly as i32 || brim_type == BrimType::BtOuterAndInner as i32 || brim_type == BrimType::BtLeadingEdgeOnly as i32;
        let brim_inner = brim_type == BrimType::BtInnerOnly as i32 || brim_type == BrimType::BtOuterAndInner as i32;
        // BBS: the pattern of raft and brim are the same, thus the brim can be serpated by support raft.
        // scaled<float>(object.config().brim_object_gap.value)
        let brim_object_gap = scale_(object.config().float("brim_object_gap")) as f32;
        //const auto     brim_object_gap = scaled<float>(object.config().brim_object_gap.value + object.config().brim_width.value);
        // float(scale_(0.1))
        let arc_tolerance = scale_(0.1) as f32 as f64;
        for ex in &object.layers()[0].lslices {
            if brim_outer && brim_inner {
                brim.extend(cu::offset_expolygon(ex, brim_object_gap, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT));
            } else {
                if brim_outer {
                    brim.extend(cu::offset_polygon(&ex.contour, brim_object_gap, JoinType::jtRound, arc_tolerance));
                } else {
                    brim.push(ex.contour.clone());
                }
                if brim_inner {
                    let mut holes: Polygons = ex.holes.clone();
                    libslic3r::geometry::polygon::polygons_reverse(&mut holes);
                    // shrink(holes, brim_object_gap, ClipperLib::jtRound, float(scale_(0.1))): offset(holes, -delta, ...)
                    holes = cu::offset(&holes, -brim_object_gap, JoinType::jtRound, arc_tolerance);
                    libslic3r::geometry::polygon::polygons_reverse(&mut holes);
                    brim.extend(holes);
                } else {
                    brim.extend(ex.holes.iter().cloned());
                }
            }
        }
        brim = cu::union_(&brim);
    }

    // How much to inflate the support columns to be stable. This also applies to the 1st layer, if no raft layers are to be printed.
    let inflate_factor_fine: f32 = scale_(if slicing_params.raft_layers() > 1 { 0.5 } else { EPSILON }) as f32;
    // On a belt the first support layer is the leading tip of the support, a sliver where the belt crosses the layer, not a flange on
    // a flat bed. The belt brim takes the adhesion role instead.
    let belt_floor_active = slicing_params.belt_floor.shear_factor.abs() > EPSILON;
    let inflate_factor_1st_layer: f32 = if belt_floor_active { 0. } else { (scale_(object.config().float("raft_first_layer_expansion")) as f32 - inflate_factor_fine).max(0.) };
    let front = |layers: &SupportGeneratorLayersPtr| -> Option<usize> { layers.first().copied() };
    let mut contacts = front(top_contacts);
    let mut interfaces = front(interface_layers);
    let mut base_interfaces = front(base_interface_layers);
    let mut columns_base = front(base_layers);
    if let Some(l) = contacts {
        // std::max(a, b): (a < b) ? b : a
        let m = if slicing_params.first_print_layer_height < slicing_params.raft_contact_top_z {
            slicing_params.raft_contact_top_z
        } else {
            slicing_params.first_print_layer_height
        };
        if layer_storage[l].print_z > m + EPSILON {
            // This is not the raft contact layer.
            contacts = None;
        }
    }
    if let Some(l) = interfaces {
        if layer_storage[l].bottom_print_z() > slicing_params.raft_interface_top_z + EPSILON {
            // This is not the raft column base layer.
            interfaces = None;
        }
    }
    if let Some(l) = base_interfaces {
        if layer_storage[l].bottom_print_z() > slicing_params.raft_interface_top_z + EPSILON {
            // This is not the raft column base layer.
            base_interfaces = None;
        }
    }
    if let Some(l) = columns_base {
        if layer_storage[l].bottom_print_z() > slicing_params.raft_interface_top_z + EPSILON {
            // This is not the raft interface layer.
            columns_base = None;
        }
    }

    let mut interface_polygons: Polygons = Vec::new();
    for l in [contacts, interfaces, base_interfaces].into_iter().flatten() {
        if !layer_storage[l].polygons.is_empty() {
            // expand(polygons, inflate_factor_fine, SUPPORT_SURFACES_OFFSET_PARAMETERS)
            interface_polygons.extend(cu::expand(&layer_storage[l].polygons, inflate_factor_fine, JoinType::jtSquare, 0.));
        }
    }

    // Output vector.
    let mut raft_layers: SupportGeneratorLayersPtr = Vec::new();

    if slicing_params.raft_layers() > 1 {
        let mut base: Polygons = Vec::new();
        let mut columns: Polygons = Vec::new();
        let mut first_layer: Polygons = Vec::new();
        if let Some(columns_base) = columns_base {
            if layer_storage[columns_base].bottom_print_z() > slicing_params.raft_interface_top_z - EPSILON {
                // Classic supports with colums above the raft interface.
                base = layer_storage[columns_base].polygons.clone();
                columns = base.clone();
                if !interface_polygons.is_empty() {
                    // Trim the 1st layer columns with the inflated interface polygons.
                    columns = cu::diff(&columns, &interface_polygons, No);
                }
            } else {
                // Organic supports with raft on print bed.
                debug_assert!(is_approx(layer_storage[columns_base].print_z, slicing_params.first_print_layer_height, EPSILON));
                first_layer = layer_storage[columns_base].polygons.clone();
            }
        }
        if !interface_polygons.is_empty() {
            // Merge the untrimmed columns base with the expanded raft interface, to be used for the support base and interface.
            base = cu::union_2(&base, &interface_polygons);
        }
        // Do not add the raft contact layer, only add the raft layers below the contact layer.
        // Insert the 1st layer.
        {
            let new_layer = layer_storage.len();
            layer_storage
                .allocate(if slicing_params.base_raft_layers > 0 { SupporLayerType::SltRaftBase } else { SupporLayerType::SltRaftInterface });
            raft_layers.push(new_layer);
            layer_storage[new_layer].print_z = slicing_params.first_print_layer_height;
            layer_storage[new_layer].height = slicing_params.first_print_layer_height;
            layer_storage[new_layer].bottom_z = 0.;
            first_layer = cu::union_2(&first_layer, &base);
            layer_storage[new_layer].polygons = if inflate_factor_1st_layer > 0. {
                cu::expand(&first_layer, inflate_factor_1st_layer, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT)
            } else {
                first_layer
            };
        }
        // Insert the base layers.
        for _ in 1..slicing_params.base_raft_layers {
            let print_z = layer_storage[*raft_layers.last().unwrap()].print_z;
            let new_layer = layer_storage.len();
            layer_storage.allocate_unguarded(SupporLayerType::SltRaftBase);
            raft_layers.push(new_layer);
            layer_storage[new_layer].print_z = print_z + slicing_params.base_raft_layer_height;
            layer_storage[new_layer].height = slicing_params.base_raft_layer_height;
            layer_storage[new_layer].bottom_z = print_z;
            layer_storage[new_layer].polygons = base.clone();
        }
        // Insert the interface layers.
        for _ in 1..slicing_params.interface_raft_layers {
            let print_z = layer_storage[*raft_layers.last().unwrap()].print_z;
            let new_layer = layer_storage.len();
            layer_storage.allocate_unguarded(SupporLayerType::SltRaftInterface);
            raft_layers.push(new_layer);
            layer_storage[new_layer].print_z = print_z + slicing_params.interface_raft_layer_height;
            layer_storage[new_layer].height = slicing_params.interface_raft_layer_height;
            layer_storage[new_layer].bottom_z = print_z;
            layer_storage[new_layer].polygons = interface_polygons.clone();
            //FIXME misusing contact_polygons for support columns.
            layer_storage[new_layer].contact_polygons = Some(columns.clone());
        }
    } else {
        if let Some(columns_base) = columns_base {
            // Expand the bases of the support columns in the 1st layer.
            let mut raft: Polygons = std::mem::take(&mut layer_storage[columns_base].polygons);
            // BBS: if first layer of support is intersected with object island, it must have the same function as brim unless in nobrim mode.
            // brim_object_gap is changed to 0 by default, it's no longer appropriate to use it to determine the gap of first layer support.
            //if (object.has_brim())
            //    trimming = offset(object.layers().front()->lslices, (float)scale_(object.config().brim_object_gap.value), SUPPORT_SURFACES_OFFSET_PARAMETERS);
            //else
            let trimming: Polygons =
                cu::offset_expolygons(&object.layers()[0].lslices, scale_(support_params.gap_xy_first_layer) as f32, JoinType::jtSquare, 0.);
            if inflate_factor_1st_layer as f64 > scale_(EPSILON) {
                // Inflate in multiple steps to avoid leaking of the support 1st layer through object walls.
                // std::max(5, int(ceil(inflate_factor_1st_layer / support_params.first_layer_flow.scaled_width()))): a float quotient
                let nsteps = std::cmp::max(5, (inflate_factor_1st_layer / support_params.first_layer_flow.scaled_width() as f32).ceil() as i32);
                let step: f32 = inflate_factor_1st_layer / nsteps as f32;
                for _ in 0..nsteps {
                    raft = cu::diff(&cu::expand(&raft, step, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT), &trimming, No);
                }
            } else {
                raft = cu::diff(&raft, &trimming, No);
            }
            layer_storage[columns_base].polygons = raft;
            if !interface_polygons.is_empty() {
                let trimmed = cu::diff(&layer_storage[columns_base].polygons, &interface_polygons, No);
                layer_storage[columns_base].polygons = trimmed;
            }
        }
        if !brim.is_empty() {
            for l in [columns_base, contacts, interfaces, base_interfaces].into_iter().flatten() {
                let trimmed = cu::diff(&layer_storage[l].polygons, &brim, No);
                layer_storage[l].polygons = trimmed;
            }
        }
    }

    raft_layers
}

/// SupportCommon.cpp:668-740, the lambda `shrink_expolygon_with_contour_idx` of tree_supports_generate_paths(): offsets
/// `expoly` inside, returns the number of expolygons collected (0 or 1). Vertices of the output paths are marked with
/// Z = source contour index of the expoly, vertices at the intersection of source contours with Z = -1.
fn shrink_expolygon_with_contour_idx(expoly: &ExPolygon, delta: f32, join_type: JoinType, miter_limit: f64, out: &mut cz::ZPaths) -> i32 {
    debug_assert!(delta > 0.);
    let append_paths_with_z = |src: Polygons, contour_idx: i64, dst: &mut cz::ZPaths| dst.extend(src.iter().map(|contour| cz::to_zpath(&contour.points, contour_idx, false)));
    // Oriented CCW, the sign of d alone decides between growing and shrinking.
    let offset_ccw = |polygon: &Polygon, d: f32| -> Polygons {
        let mut polygon = polygon.clone();
        if !polygon.is_counter_clockwise() {
            polygon.reverse();
        }
        cu::offset_polygon(&polygon, d, join_type, miter_limit)
    };

    // 1) Offset the outer contour.
    let mut contours = cz::ZPaths::new();
    let contours_raw = offset_ccw(&expoly.contour, -delta);
    if contours_raw.is_empty() {
        // No need to try to offset the holes.
        return 0;
    }
    append_paths_with_z(contours_raw, 0, &mut contours);

    // 2) Offset the holes one by one, collect the offsetted holes.
    let mut holes = cz::ZPaths::new();
    for (idx, hole) in expoly.holes.iter().enumerate() {
        append_paths_with_z(offset_ccw(hole, delta), 1 + idx as i64, &mut holes);
    }

    // 3) Subtract holes from the contours.
    if holes.is_empty() {
        // No hole remaining after an offset. Just copy the outer contour.
        out.append(&mut contours);
    } else {
        // Negative offset. There is a chance, that the offsetted hole intersects the outer contour.
        // Subtract the offsetted holes from the offsetted contours.
        // Just mark the intersection.
        let mut output = cz::clip_zpaths(ClipType::Difference, &contours, false, &holes, Some(Rc::new(|_, _, _, _, pt| pt.z = -1)), false);
        if output.is_empty() {
            // The offsetted holes have eaten up the offsetted outer contour.
            return 0;
        }
        out.append(&mut output);
    }

    1
}

/// SupportCommon.cpp:662-863 `void tree_supports_generate_paths(ExtrusionEntitiesPtr &dst, const Polygons &polygons, const
/// Flow &flow, const SupportParameters &support_params)`
pub fn tree_supports_generate_paths(dst: &mut ExtrusionEntitiesPtr, polygons: &Polygons, flow: &Flow, support_params: &SupportParameters) -> FlowResult<()> {
    let spacing: f64 = flow.scaled_spacing() as f64;
    // Clip the sheath path to avoid the extruder to get exactly on the first point of the loop.
    let clip_length: f64 = spacing * 0.15;
    let anchor_length: f64 = spacing * 6.;
    let scaled_width = flow.scaled_width();
    let mut anchor_candidates = cz::ZPaths::new();
    // closing_ex(polygons, float(SCALED_EPSILON), float(SCALED_EPSILON + 0.5 * flow.scaled_width()))
    let closed = cu::closing_ex(
        polygons,
        scale_(EPSILON) as f32,
        (scale_(EPSILON) + 0.5 * scaled_width as f64) as f32,
        cu::DEFAULT_JOIN_TYPE,
        cu::DEFAULT_MITER_LIMIT,
    );
    for expoly in closed {
        let mut eec: Option<ExtrusionEntityCollection> = None;
        let mut regions_to_draw_inner_wall: ExPolygons = vec![expoly.clone()];
        if support_params.tree_branch_diameter_double_wall_area_scaled > 0. && expoly.area() > support_params.tree_branch_diameter_double_wall_area_scaled {
            let mut collection = ExtrusionEntityCollection::new();
            // Don't reorder internal / external loops of the same island.
            collection.no_sort = true;
            // Make the tree branch stable by adding another perimeter.
            // offset2_ex({expoly}, -1.5 * flow.scaled_width(), 0.5 * flow.scaled_width())
            let level2: ExPolygons = cu::offset2_ex(
                std::slice::from_ref(&expoly),
                (-1.5 * scaled_width as f64) as f32,
                (0.5 * scaled_width as f64) as f32,
                cu::DEFAULT_JOIN_TYPE,
                cu::DEFAULT_MITER_LIMIT,
            );
            if !level2.is_empty() {
                regions_to_draw_inner_wall = level2.clone();
                extrusion_entities_append_paths(
                    &mut collection.entities,
                    draw_perimeters(&expoly, clip_length),
                    ExtrusionRole::SupportMaterial,
                    flow.mm3_per_mm()?,
                    flow.width() as f32,
                    flow.height() as f32,
                    // Disable reversal of the path, always start with the anchor, always print CCW.
                    false,
                );
                // `expoly = level2.front();`: not read again, the loop below declares its own `expoly`.
            }
            eec = Some(collection);
        }
        let mut entities: ExtrusionEntitiesPtr = Vec::new();
        for expoly in &regions_to_draw_inner_wall {
            // Try to produce one more perimeter to place the seam anchor.
            // First genrate a 2nd perimeter loop as a source for anchor candidates.
            // The anchor candidate points are annotated with an index of the source contour or with -1 if on intersection.
            anchor_candidates.clear();
            shrink_expolygon_with_contour_idx(expoly, scaled_width as f32, cu::DEFAULT_JOIN_TYPE, 1.2, &mut anchor_candidates);
            // Orient all contours CW.
            for path in anchor_candidates.iter_mut() {
                if cz::area(path) > 0. {
                    path.reverse();
                }
            }

            // Draw the perimeters.
            let mut polylines: Polylines = Vec::with_capacity(expoly.holes.len() + 1);
            for idx_loop in 0..expoly.num_contours() as i64 {
                // Open the loop with a seam.
                let r#loop: &Polygon = if idx_loop == 0 { &expoly.contour } else { &expoly.holes[idx_loop as usize - 1] };
                let mut pl = libslic3r::geometry::Polyline::from_points(r#loop.points.clone());
                // Orient all contours CW, because the anchor will be added to the end of polyline while we want to start a loop with the anchor.
                if idx_loop == 0 {
                    // It is an outer contour.
                    pl.points.reverse();
                }
                let front = pl.points[0];
                pl.points.push(front);
                pl.clip_end(clip_length);
                if pl.points.len() < 2 {
                    continue;
                }
                // Find the foot of the seam point on anchor_candidates. Only pick an anchor point that was created by offsetting the source contour.
                let mut closest_contour: Option<usize> = None;
                let mut closest_point: (f64, f64) = (0., 0.);
                let mut closest_point_idx: i32 = -1;
                                let mut closest_point_t: f64 = 0.;
                let mut d2min: f64 = f64::MAX;
                let back = *pl.points.last().unwrap();
                let seam_pt: (f64, f64) = (back.x as f64, back.y as f64);
                for (idx_path, path) in anchor_candidates.iter().enumerate() {
                    for i in 0..path.len() as i32 {
                        // next_idx_modulo(i, path)
                        let j = if i + 1 == path.len() as i32 { 0 } else { i + 1 };
                        let (qi, qj) = (&path[i as usize], &path[j as usize]);
                        if qi.z == idx_loop || qj.z == idx_loop {
                            let pi = (qi.x as f64, qi.y as f64);
                            let pj = (qj.x as f64, qj.y as f64);
                            let v = (pj.0 - pi.0, pj.1 - pi.1);
                            let w = (seam_pt.0 - pi.0, seam_pt.1 - pi.1);
                            let l2 = v.0 * v.0 + v.1 * v.1;
                            // std::clamp((l2 == 0) ? 0 : v.dot(w) / l2, 0., 1.)
                            let t0 = if l2 == 0. { 0. } else { (v.0 * w.0 + v.1 * w.1) / l2 };
                            let t = if t0 < 0. {
                                0.
                            } else if 1. < t0 {
                                1.
                            } else {
                                t0
                            };
                            if (qi.z == idx_loop || t > EPSILON) && (qj.z == idx_loop || t < 1. - EPSILON) {
                                // Closest point.
                                let fp = (pi.0 + v.0 * t, pi.1 + v.1 * t);
                                let d = (fp.0 - seam_pt.0, fp.1 - seam_pt.1);
                                let d2 = d.0 * d.0 + d.1 * d.1;
                                if d2 < d2min {
                                    d2min = d2;
                                    closest_contour = Some(idx_path);
                                    closest_point = fp;
                                    closest_point_idx = i;
                                                                        closest_point_t = t;
                                }
                            }
                        }
                    }
                }
                // sqr(flow.scaled_width() * 3.)
                let w3 = scaled_width as f64 * 3.;
                if d2min < w3 * w3 {
                    // Try to cut an anchor from the closest_contour.
                    // Both closest_contour and pl are CW oriented.
                    // closest_point.cast<coord_t>()
                    pl.points.push(Point::new(closest_point.0 as Coord, closest_point.1 as Coord));
                    let path = &anchor_candidates[closest_contour.unwrap()];
                    let next_idx = |i: usize| if i + 1 == path.len() { 0 } else { i + 1 };
                    let point = |i: usize| (path[i].x as f64, path[i].y as f64);
                    let norm = |v: (f64, f64)| (v.0 * v.0 + v.1 * v.1).sqrt();
                    let mut remaining_length = anchor_length - norm((seam_pt.0 - closest_point.0, seam_pt.1 - closest_point.1));
                    let mut i = closest_point_idx as usize;
                    let mut j = next_idx(i);
                    let mut pi = point(i);
                    let mut pj = point(j);
                    let mut v = (pj.0 - pi.0, pj.1 - pi.1);
                    let mut l = norm(v);
                    if remaining_length < (1. - closest_point_t) * l {
                        // Just trim the current line.
                        let s = remaining_length / l;
                        pl.points.push(Point::new((closest_point.0 + v.0 * s) as Coord, (closest_point.1 + v.1 * s) as Coord));
                    } else {
                        // Take the rest of the current line, continue with the other lines.
                        pl.points.push(Point::new(path[j].x as Coord, path[j].y as Coord));
                        pi = pj;
                        i = j;
                        while path[i].z == idx_loop && remaining_length > 0. {
                            j = next_idx(i);
                            pj = point(j);
                            v = (pj.0 - pi.0, pj.1 - pi.1);
                            l = norm(v);
                            if i == closest_point_idx as usize {
                                // Back at the first segment. Most likely this should not happen and we may end the anchor.
                                break;
                            }
                            if remaining_length <= l {
                                let s = remaining_length / l;
                                pl.points.push(Point::new((pi.0 + v.0 * s) as Coord, (pi.1 + v.1 * s) as Coord));
                                break;
                            }
                            pl.points.push(Point::new(path[j].x as Coord, path[j].y as Coord));
                            remaining_length -= l;
                            i = j;
                            pi = pj;
                        }
                    }
                }
                // Start with the anchor.
                pl.points.reverse();
                polylines.push(pl);
            }

            let out: &mut ExtrusionEntitiesPtr = match eec.as_mut() {
                Some(eec) => &mut eec.entities,
                None => &mut entities,
            };
            extrusion_entities_append_paths(
                out,
                polylines,
                ExtrusionRole::SupportMaterial,
                flow.mm3_per_mm()?,
                flow.width() as f32,
                flow.height() as f32,
                // Disable reversal of the path, always start with the anchor, always print CCW.
                false,
            );
        }
        dst.append(&mut entities);
        if let Some(mut eec) = eec {
            if !eec.entities.is_empty() {
                eec.entities.reverse();
                dst.push(ExtrusionEntityType::Collection(Box::new(eec)));
            }
        }
    }
    Ok(())
}

/// SupportCommon.cpp:865-912 `static inline void fill_expolygons_with_sheath_generate_paths(...)`
#[allow(clippy::too_many_arguments)]
pub fn fill_expolygons_with_sheath_generate_paths(
    dst: &mut ExtrusionEntitiesPtr,
    polygons: &Polygons,
    filler: &mut dyn SupportFill,
    density: f32,
    role: ExtrusionRole,
    flow: &Flow,
    support_params: &SupportParameters,
    with_sheath: bool,
    no_sort: bool,
) -> FlowResult<()> {
    if polygons.is_empty() {
        return Ok(());
    }

    if with_sheath {
        if density == 0. {
            return tree_supports_generate_paths(dst, polygons, flow, support_params);
        }
    } else {
        // closing_ex(polygons, float(SCALED_EPSILON))
        let closed = cu::closing_ex(polygons, scale_(EPSILON) as f32, scale_(EPSILON) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT);
        return fill_expolygons_generate_paths(dst, closed, filler, density, role, flow);
    }

    let fill_params = support_fill_params(density);

    let spacing: f64 = flow.scaled_spacing() as f64;
    // Clip the sheath path to avoid the extruder to get exactly on the first point of the loop.
    let clip_length: f64 = spacing * 0.15;

    let closed = cu::closing_ex(
        polygons,
        scale_(EPSILON) as f32,
        (scale_(EPSILON) + 0.5 * flow.scaled_width() as f64) as f32,
        cu::DEFAULT_JOIN_TYPE,
        cu::DEFAULT_MITER_LIMIT,
    );
    for expoly in closed {
        // Don't reorder the skirt and its infills.
        let mut eec = ExtrusionEntityCollection::new();
        if no_sort {
            eec.no_sort = true;
        }
        {
            let out: &mut ExtrusionEntitiesPtr = if no_sort { &mut eec.entities } else { dst };
            extrusion_entities_append_paths(
                out,
                draw_perimeters(&expoly, clip_length),
                ExtrusionRole::SupportMaterial,
                flow.mm3_per_mm()?,
                flow.width() as f32,
                flow.height() as f32,
                true,
            );
            // Fill in the rest.
            fill_expolygons_generate_paths_params(
                out,
                cu_expolygon::offset_ex(&expoly, (-0.4 * spacing) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT),
                filler,
                &fill_params,
                density,
                role,
                flow,
            )?;
        }
        if no_sort && !eec.entities.is_empty() {
            dst.push(ExtrusionEntityType::Collection(Box::new(eec)));
        }
    }
    Ok(())
}

/// SupportCommon.cpp:1244-1481 `static void modulate_extrusion_by_overlapping_layers(ExtrusionEntitiesPtr &extrusions_in_out,
/// const SupportGeneratorLayer &this_layer, const SupportGeneratorLayersPtr &overlapping_layers)`
///
/// When extruding a bottom interface layer over an object, the bottom interface layer is extruded in a thin air, therefore
/// it is being extruded with a bridging flow to not shrink excessively (the die swell effect).
/// Tiny extrusions are better avoided and it is always better to anchor the thread to an existing support structure if possible.
/// Therefore the bottom interface spots are expanded a bit. The expanded regions may overlap with another bottom interface layers,
/// leading to over extrusion, where they overlap. The over extrusion is better avoided as it often makes the interface layers
/// to stick too firmly to the object.
///
/// Modulate thickness (increase bottom_z) of extrusions_in_out generated for this_layer
/// if they overlap with overlapping_layers, whose print_z is above this_layer.bottom_z() and below this_layer.print_z.
fn modulate_extrusion_by_overlapping_layers(
    // Extrusions generated for this_layer.
    extrusions_in_out: &mut ExtrusionEntitiesPtr,
    this_layer: usize,
    // Multiple layers overlapping with this_layer, sorted bottom up.
    overlapping_layers: &SupportGeneratorLayersPtr,
    layer_storage: &SupportGeneratorLayerStorage,
) -> FlowResult<()> {
    let n_overlapping_layers = overlapping_layers.len();
    if n_overlapping_layers == 0 || extrusions_in_out.is_empty() {
        // The extrusions do not overlap with any other extrusion.
        return Ok(());
    }

    // Get the initial extrusion parameters.
    let (extrusion_role, extrusion_width, template): (ExtrusionRole, f32, ExtrusionPathFragment) = match &extrusions_in_out[0] {
        ExtrusionEntityType::Path(path) => (
            path.role,
            path.width as f32,
            ExtrusionPathFragment { polylines: Vec::new(), mm3_per_mm: path.mm3_per_mm, width: path.width as f32, height: path.height as f32 },
        ),
        _ => panic!("modulate_extrusion_by_overlapping_layers: the extrusions are ExtrusionPath objects"),
    };

    // Split the extrusions by the overlapping layers, reduce their extrusion rate.
    // The last path_fragment is from this_layer.
    let path_fragments: std::cell::RefCell<Vec<ExtrusionPathFragment>> = std::cell::RefCell::new(vec![template; n_overlapping_layers + 1]);

    // End points of the original paths.
    let mut path_ends: Vec<(Point, Point)> = Vec::new();
    // Collect the paths of this_layer.
    {
        let mut fragments = path_fragments.borrow_mut();
        let polylines = &mut fragments.last_mut().unwrap().polylines;
        for ee in extrusions_in_out.drain(..) {
            match ee {
                ExtrusionEntityType::Path(path) => {
                    path_ends.push((path.polyline.points[0], *path.polyline.points.last().unwrap()));
                    polylines.push(path.polyline);
                }
                _ => panic!("modulate_extrusion_by_overlapping_layers: the extrusions are ExtrusionPath objects"),
            }
        }
    }
    // Destroy the original extrusion paths, their polylines were moved to path_fragments already.
    // This will be the destination for the new paths.

    // Fragment the path segments by overlapping layers. The overlapping layers are sorted by an increasing print_z.
    // Trim by the highest overlapping layer first.
    {
        let mut fragments = path_fragments.borrow_mut();
        let last = n_overlapping_layers;
        for i_overlapping_layer in (0..n_overlapping_layers).rev() {
            let overlapping_layer = &layer_storage[overlapping_layers[i_overlapping_layer]];
            let polygons_trimming: Polygons = cu::offset_expolygons(
                &cu::union_ex(&overlapping_layer.polygons),
                scale_(0.5 * extrusion_width as f64) as f32,
                cu::DEFAULT_JOIN_TYPE,
                cu::DEFAULT_MITER_LIMIT,
            );
            fragments[i_overlapping_layer].polylines = cu::intersection_pl(&fragments[last].polylines, &polygons_trimming);
            fragments[last].polylines = cu::diff_pl(&fragments[last].polylines, &polygons_trimming);
            // Adjust the extrusion parameters for a reduced layer height and a non-bridging flow (nozzle_dmr = -1, does not matter).
            debug_assert!(layer_storage[this_layer].print_z > overlapping_layer.print_z);
            let frag = &mut fragments[i_overlapping_layer];
            frag.height = (layer_storage[this_layer].print_z - overlapping_layer.print_z) as f32;
            frag.mm3_per_mm = Flow::new(frag.width as f64, frag.height as f64, -1.)?.mm3_per_mm()?;
        }
    }

    // Now chain the split segments using hashing and a nearly exact match, maintaining the order of segments.
    // Create a single ExtrusionPath or ExtrusionEntityCollection per source ExtrusionPath.
    // Map of fragment start/end points to a pair of <i_overlapping_layer, i_polyline_in_layer>
    // Because a non-exact matching is used for the end points, a multi-map is used.
    // As the clipper library may reverse the order of some clipped paths, store both ends into the map.
    let search_radius: Coord = 7;
    // Return an end point of a fragment, or nullptr if the fragment has been consumed already.
    let accessor = |fragment_end: &ExtrusionPathFragmentEnd| -> Option<Point> {
        let fragments = path_fragments.borrow();
        let polyline = &fragments[fragment_end.layer_idx].polylines[fragment_end.polyline_idx];
        if polyline.points.is_empty() {
            None
        } else if fragment_end.is_start {
            Some(polyline.points[0])
        } else {
            Some(*polyline.points.last().unwrap())
        }
    };
    let mut map_fragment_starts = libslic3r::geometry::ClosestPointInRadiusLookup::new(search_radius, accessor);
    for i_overlapping_layer in 0..=n_overlapping_layers {
        let n_polylines = path_fragments.borrow()[i_overlapping_layer].polylines.len();
        for i_polyline in 0..n_polylines {
            // Map a starting point of a polyline to a pair of <layer, polyline>
            if path_fragments.borrow()[i_overlapping_layer].polylines[i_polyline].points.len() >= 2 {
                map_fragment_starts.insert(ExtrusionPathFragmentEnd { layer_idx: i_overlapping_layer, polyline_idx: i_polyline, is_start: true });
                map_fragment_starts.insert(ExtrusionPathFragmentEnd { layer_idx: i_overlapping_layer, polyline_idx: i_polyline, is_start: false });
            }
        }
    }

    // For each source path:
    for &(pt_start, pt_end) in &path_ends {
        let mut pt_current = pt_start;
        // Find a chain of fragments with the original / reduced print height.
        let mut multipath = ExtrusionMultiPath::new();
        loop {
            // Find a closest end point to pt_current.
            let end_and_dist2 = map_fragment_starts.find(&pt_current).map(|(end, dist2)| (*end, dist2));
            // There may be a bug in Clipper flipping the order of two last points in a fragment?
            let Some((fragment_end_min, _)) = end_and_dist2 else {
                // New fragment connecting to pt_current was not found.
                // Verify that the last point found is close to the original end point of the unfragmented path.
                // End of the path.
                break;
            };
            // Fragment to consume.
            let (frag_mm3_per_mm, frag_width, frag_height, mut frag_polyline) = {
                let mut fragments = path_fragments.borrow_mut();
                let frag = &mut fragments[fragment_end_min.layer_idx];
                (frag.mm3_per_mm, frag.width, frag.height, std::mem::take(&mut frag.polylines[fragment_end_min.polyline_idx]))
            };
            // Path to append the fragment to.
            let mut have_path = !multipath.paths.is_empty();
            if have_path {
                // Verify whether the path is compatible with the current fragment.
                let path = multipath.paths.last().unwrap();
                if path.height as f32 != frag_height || path.mm3_per_mm != frag_mm3_per_mm {
                    have_path = false;
                }
                // Merging with the previous path. This can only happen if the current layer was reduced by a base layer, which was split into a base and interface layer.
            }
            if !have_path {
                // Allocate a new path.
                multipath.paths.push(ExtrusionPath::with_params(extrusion_role, frag_mm3_per_mm, frag_width as f64, frag_height as f64, false));
            }
            let path = multipath.paths.last_mut().unwrap();
            // The Clipper library may flip the order of the clipped polylines arbitrarily.
            // Reverse the source polyline, if connecting to the end.
            if !fragment_end_min.is_start {
                frag_polyline.reverse();
            }
            // Enforce exact overlap of the end points of successive fragments.
            frag_polyline.points[0] = pt_current;
            // Don't repeat the first point.
            if !path.polyline.points.is_empty() {
                path.polyline.points.pop();
            }
            // Consume the fragment's polyline, remove it from the input fragments, so it will be ignored the next time.
            if path.polyline.points.is_empty() {
                path.polyline = frag_polyline;
            } else {
                path.polyline.append(&frag_polyline);
            }
            pt_current = *path.polyline.points.last().unwrap();
            if pt_current == pt_end {
                // End of the path.
                break;
            }
        }
        if !multipath.paths.is_empty() {
            if multipath.paths.len() == 1 {
                // This path was not fragmented.
                extrusions_in_out.push(ExtrusionEntityType::Path(multipath.paths.pop().unwrap()));
            } else {
                // This path was fragmented. Copy the collection as a whole object, so the order inside the collection will not be changed
                // during the chaining of extrusions_in_out.
                extrusions_in_out.push(ExtrusionEntityType::MultiPath(multipath));
            }
        }
    }
    drop(map_fragment_starts);
    // If there are any non-consumed fragments, add them separately.
    //FIXME this shall not happen, if the Clipper works as expected and all paths split to fragments could be re-connected.
    for fragment in path_fragments.into_inner() {
        extrusion_entities_append_paths(extrusions_in_out, fragment.polylines, extrusion_role, fragment.mm3_per_mm, fragment.width, fragment.height, true);
    }

    Ok(())
}

/// SupportCommon.cpp:1861-1913, the lambda `extrude_interface` of generate_support_toolpaths().
#[allow(clippy::too_many_arguments)]
fn extrude_interface(
    layer_ex: &mut SupportGeneratorLayerExtruded,
    interface_layer_type: InterfaceLayerType,
    layer_storage: &SupportGeneratorLayerStorage,
    fillers: &mut SupportFillers,
    support_params: &SupportParameters,
    support_layer: &pf::SupportLayer,
    support_layer_id: usize,
    support_interface_angle: f32,
    angles: &[f32],
    link_max_length_factor: f64,
) -> FlowResult<()> {
    if !layer_ex.empty(layer_storage) && !layer_ex.polygons_to_extrude(layer_storage).is_empty() {
        let layer = &layer_storage[layer_ex.layer.unwrap()];
        let interface_as_base = interface_layer_type == InterfaceLayerType::InterfaceAsBase;
        let raft_contact = interface_layer_type == InterfaceLayerType::RaftContact;
        // ORCA: detect bottom interface layers for density selection.
        let bottom_interface = interface_layer_type == InterfaceLayerType::BottomContact
            || (interface_layer_type == InterfaceLayerType::Interface && layer.layer_type == SupporLayerType::SltBottomInterface);
        //FIXME Bottom interfaces are extruded with the briding flow. Some bridging layers have its height slightly reduced, therefore
        // the bridging flow does not quite apply. Reduce the flow to area of an ellipse? (A = pi * a * b)
        let interface_flow = if layer.bridging {
            Flow::bridging_flow(layer.height as f32 as f64, support_params.support_material_bottom_interface_flow.nozzle_diameter())
        } else {
            let flow: Flow = if raft_contact {
                support_params.raft_interface_flow
            } else if interface_as_base {
                support_params.support_material_flow
            } else {
                support_params.support_material_interface_flow
            };
            flow.with_height(layer.height as f32 as f64)?
        };
        let angle: f32 = if interface_as_base {
            // If zero interface layers are configured, use the same angle as for the base layers.
            angles[support_layer_id % angles.len()]
        } else if raft_contact {
            // Use interface angle for the interface layers.
            support_params.raft_interface_angle(support_layer.interface_id())
        } else {
            // Use interface angle for the interface layers.
            support_interface_angle
        };
        // ORCA: pick density based on interface type.
        let density: f64 = if raft_contact {
            support_params.raft_interface_density
        } else if interface_as_base {
            support_params.support_density
        } else if bottom_interface {
            support_params.bottom_interface_density
        } else {
            support_params.top_interface_density
        };
        let filler: &mut dyn SupportFill = if raft_contact { fillers.filler_raft_contact() } else { fillers.filler_interface.as_mut() };
        filler.fill_mut().angle = angle;
        filler.fill_mut().spacing = if raft_contact {
            support_params.raft_interface_flow.spacing()
        } else if interface_as_base {
            support_params.support_material_flow.spacing()
        } else {
            support_params.support_material_interface_flow.spacing()
        };
        filler.fill_mut().link_max_length = scale_(filler.fill().spacing * link_max_length_factor / density) as Coord;
        let regions = cu::union_safety_offset_ex(layer_ex.polygons_to_extrude(layer_storage));
        fill_expolygons_generate_paths(
            // Destination
            &mut layer_ex.extrusions,
            // Regions to fill
            regions,
            // Filler and its parameters
            filler,
            density as f32,
            // Extrusion parameters
            if interface_as_base { ExtrusionRole::SupportMaterial } else { ExtrusionRole::SupportMaterialInterface },
            &interface_flow,
        )?;
    }
    Ok(())
}

/// SupportCommon.cpp:624-642 `void generate_support_ironing(ExtrusionEntitiesPtr &dst, ExPolygons &&polys_to_iron, const
/// SupportParameters &support_params, const BoundingBox &bbox_object, size_t layer_id, coordf_t print_z, float angle)`
pub fn generate_support_ironing(
    dst: &mut ExtrusionEntitiesPtr,
    polys_to_iron: ExPolygons,
    support_params: &SupportParameters,
    bbox_object: &libslic3r::geometry::BoundingBox,
    layer_id: usize,
    print_z: f64,
    angle: f32,
) -> FlowResult<()> {
    let mut f = new_own_filler(support_params.ironing_pattern);
    {
        let f = f.fill_mut();
        f.bounding_box = *bbox_object;
        f.layer_id = layer_id;
        f.z = print_z;
        f.overlap = 0.;
        f.angle = angle;
        f.spacing = support_params.ironing_spacing as f64;
        f.link_max_length = scale_(3. * f.spacing) as Coord;
    }
    fill_expolygons_generate_paths(dst, polys_to_iron, f.as_mut(), 1., ExtrusionRole::Ironing, &support_params.ironing_flow)
}

/// SupportCommon.cpp:1569-2067 `void generate_support_toolpaths(SupportLayerPtrs &support_layers, const PrintObjectConfig
/// &config, const SupportParameters &support_params, const SlicingParameters &slicing_params, const
/// SupportGeneratorLayersPtr &raft_layers, ... &base_interface_layers)`
///
/// The three `tbb::parallel_for` run in the order of the support layers; the second one takes the layers one by one, see
/// the note at the shared `generate_support_toolpaths`.
#[allow(clippy::too_many_arguments)]
pub fn generate_support_toolpaths(
    support_layers: &mut [pf::SupportLayer],
    config: &pf::PrintObjectConfig,
    support_params: &SupportParameters,
    slicing_params: &SlicingParameters,
    raft_layers: &SupportGeneratorLayersPtr,
    bottom_contacts: &SupportGeneratorLayersPtr,
    top_contacts: &SupportGeneratorLayersPtr,
    intermediate_layers: &SupportGeneratorLayersPtr,
    interface_layers: &SupportGeneratorLayersPtr,
    base_interface_layers: &SupportGeneratorLayersPtr,
    layer_storage: &mut SupportGeneratorLayerStorage,
) -> FlowResult<()> {
    use cu::ApplySafetyOffset::No;
    // loop_interface_processor with a given circle radius.
    let mut loop_interface_processor = LoopInterfaceProcessor::new(1.5 * support_params.support_material_interface_flow.scaled_width() as f64);
    loop_interface_processor.n_contact_loops = config.boolean("support_interface_loop_pattern") as i32;

    let mut angles: Vec<f32> = vec![support_params.base_angle];
    let support_base_pattern = config.int("support_base_pattern");
    if support_base_pattern == enums::SupportMaterialPattern::SmpRectilinearGrid as i32 {
        angles.push(support_params.interface_angle);
    }

    // BoundingBox bbox_object(Point(-scale_(1.), -scale_(1.0)), Point(scale_(1.), scale_(1.)));
    let bbox_object = libslic3r::geometry::BoundingBox::from_points_minmax(
        Point::new((-scale_(1.)).point_round() as Coord, (-scale_(1.)).point_round() as Coord),
        Point::new(scale_(1.).point_round() as Coord, scale_(1.).point_round() as Coord),
    );

    //    const coordf_t link_max_length_factor = 3.;
    let link_max_length_factor: f64 = 0.;

    // Insert the raft base layers.
    let n_raft_layers: usize = std::cmp::min(support_layers.len(), std::cmp::max(0, slicing_params.raft_layers() as i32 - 1) as usize);

    for support_layer_id in 0..n_raft_layers {
        debug_assert!(support_layer_id < raft_layers.len());
        let support_layer = &mut support_layers[support_layer_id];
        debug_assert!(support_layer.support_fills.entities.is_empty());
        let raft_layer = &layer_storage[raft_layers[support_layer_id]];

        let mut filler_interface = new_filler(support_params.raft_interface_fill_pattern);
        let mut filler_support = new_filler(support_params.base_fill_pattern);
        filler_interface.fill_mut().bounding_box = bbox_object;
        filler_support.fill_mut().bounding_box = bbox_object;

        // Print the tree supports cutting through the raft with the exception of the 1st layer, where a full support layer will be printed below
        // both the raft and the trees.
        // Trim the raft layers with the tree polygons.
        let tree_polygons: Polygons = if support_layer_id > 0
            && support_layer_id < intermediate_layers.len()
            && is_approx(layer_storage[intermediate_layers[support_layer_id]].print_z, support_layer.layer.print_z, EPSILON)
        {
            layer_storage[intermediate_layers[support_layer_id]].polygons.clone()
        } else {
            Vec::new()
        };

        // Print the support base below the support columns, or the support base for the support columns plus the contacts.
        if support_layer_id > 0 {
            let empty: Polygons = Vec::new();
            let to_infill_polygons: &Polygons = if support_layer_id < slicing_params.base_raft_layers as usize {
                &raft_layer.polygons
            } else {
                //FIXME misusing contact_polygons for support columns.
                match raft_layer.contact_polygons.as_ref() {
                    None => &empty,
                    Some(polygons) => polygons,
                }
            };
            // Trees may cut through the raft layers down to a print bed.
            let flow = Flow::new(
                support_params.support_material_flow.width() as f32 as f64,
                raft_layer.height as f32 as f64,
                support_params.support_material_flow.nozzle_diameter(),
            )?;
            debug_assert!(!raft_layer.bridging);
            if !to_infill_polygons.is_empty() {
                let filler = filler_support.as_mut();
                filler.fill_mut().angle = support_params.raft_angle_base;
                filler.fill_mut().spacing = support_params.support_material_flow.spacing();
                filler.fill_mut().link_max_length = scale_(filler.fill().spacing * link_max_length_factor / support_params.support_density) as Coord;
                let trimmed: Polygons;
                fill_expolygons_with_sheath_generate_paths(
                    // Destination
                    &mut support_layer.support_fills.entities,
                    // Regions to fill
                    if tree_polygons.is_empty() {
                        to_infill_polygons
                    } else {
                        trimmed = cu::diff(to_infill_polygons, &tree_polygons, No);
                        &trimmed
                    },
                    // Filler and its parameters
                    filler,
                    support_params.support_density as f32,
                    // Extrusion parameters
                    ExtrusionRole::SupportMaterial,
                    &flow,
                    support_params,
                    support_params.with_sheath,
                    false,
                )?;
            }
            if !tree_polygons.is_empty() {
                tree_supports_generate_paths(&mut support_layer.support_fills.entities, &tree_polygons, &flow, support_params)?;
            }
        }

        let filler = filler_interface.as_mut();
        let mut flow = support_params.first_layer_flow;
        let density: f32;
        if support_layer_id == 0 {
            // Base flange.
            filler.fill_mut().angle = support_params.raft_angle_1st_layer;
            filler.fill_mut().spacing = support_params.first_layer_flow.spacing();
            density = (config.float("raft_first_layer_density") * 0.01) as f32;
        } else if support_layer_id >= slicing_params.base_raft_layers as usize {
            filler.fill_mut().angle = support_params.raft_interface_angle(support_layer.interface_id());
            // We don't use $base_flow->spacing because we need a constant spacing
            // value that guarantees that all layers are correctly aligned.
            filler.fill_mut().spacing = support_params.support_material_flow.spacing();
            debug_assert!(!raft_layer.bridging);
            flow = Flow::new(
                support_params.raft_interface_flow.width() as f32 as f64,
                raft_layer.height as f32 as f64,
                support_params.raft_interface_flow.nozzle_diameter(),
            )?;
            density = support_params.raft_interface_density as f32;
        } else {
            continue;
        }
        filler.fill_mut().link_max_length = scale_(filler.fill().spacing * link_max_length_factor / density as f64) as Coord;
        let trimmed: Polygons;
        fill_expolygons_with_sheath_generate_paths(
            // Destination
            &mut support_layer.support_fills.entities,
            // Regions to fill
            if tree_polygons.is_empty() {
                &raft_layer.polygons
            } else {
                trimmed = cu::diff(&raft_layer.polygons, &tree_polygons, No);
                &trimmed
            },
            // Filler and its parameters
            filler,
            density,
            // Extrusion parameters
            if support_layer_id < slicing_params.base_raft_layers as usize { ExtrusionRole::SupportMaterial } else { ExtrusionRole::SupportMaterialInterface },
            &flow,
            // sheath at first layer
            support_params,
            support_layer_id == 0,
            support_layer_id == 0,
        )?;
    }

    let mut layer_caches: Vec<LayerCache> = vec![LayerCache::default(); support_layers.len()];

    {
        let fill_type_first_layer = OwnInfillPattern::Rectilinear;
        let top_interfaces = support_params.num_top_interface_layers > 0;
        let bottom_interfaces = support_params.num_bottom_interface_layers > 0;
        let base_interface_density =
            if top_interfaces || !bottom_interfaces { support_params.top_interface_density } else { support_params.bottom_interface_density };
        // ORCA: Organic tree uses projected contacts to build the interface stack; avoid extra bottom-contact extrusion.
        let organic_tree = support_params.support_style == SupportMaterialStyle::SmsTreeOrganic as i32;
        for support_layer_id in n_raft_layers..support_layers.len() {
            // The range of the layer: `range.begin()` is `support_layer_id`.
            // Indices of the 1st layer in their respective container at the support layer height.
            let mut idx_layer_bottom_contact: isize = -1;
            let mut idx_layer_top_contact: isize = -1;
            let mut idx_layer_intermediate: isize = -1;
            let mut idx_layer_interface: isize = -1;
            let mut idx_layer_base_interface: isize = -1;
            let mut fillers = SupportFillers {
                filler_interface: new_own_filler(support_params.contact_fill_pattern),
                // range.begin() == 0 && support_params.contact_fill_pattern != fill_type_first_layer
                filler_first_layer_ptr: if support_layer_id == 0 && support_params.contact_fill_pattern != fill_type_first_layer {
                    Some(new_own_filler(fill_type_first_layer))
                } else {
                    None
                },
                // range.begin() == n_raft_layers && !top_interfaces_enabled
                filler_raft_contact_ptr: if support_layer_id == n_raft_layers && !top_interfaces {
                    Some(new_filler(support_params.raft_interface_fill_pattern))
                } else {
                    None
                },
                filler_base_interface: if base_interface_layers.is_empty() {
                    None
                } else {
                    Some(new_filler(if base_interface_density > 0.95 || support_params.with_sheath {
                        InfillPattern::Rectilinear
                    } else {
                        InfillPattern::SupportBase
                    }))
                },
                filler_support: new_filler(support_params.base_fill_pattern),
            };
            fillers.filler_interface.fill_mut().bounding_box = bbox_object;
            if let Some(filler) = fillers.filler_first_layer_ptr.as_mut() {
                filler.fill_mut().bounding_box = bbox_object;
            }
            if let Some(filler) = fillers.filler_raft_contact_ptr.as_mut() {
                filler.fill_mut().bounding_box = bbox_object;
            }
            if let Some(filler) = fillers.filler_base_interface.as_mut() {
                filler.fill_mut().bounding_box = bbox_object;
            }
            fillers.filler_support.fill_mut().bounding_box = bbox_object;
            let support_layer = &mut support_layers[support_layer_id];
            let layer_cache = &mut layer_caches[support_layer_id];
            let support_layer_print_z = support_layer.layer.print_z;
            let support_interface_angle: f32 = support_params.support_interface_angle(support_layer.interface_id());
            // Find polygons with the same print_z.
            // Increment the layer indices to find a layer at support_layer.print_z.
            {
                let storage: &SupportGeneratorLayerStorage = layer_storage;
                let fun = |l: &usize| storage[*l].print_z >= support_layer_print_z - EPSILON;
                idx_layer_bottom_contact = idx_higher_or_equal(bottom_contacts, idx_layer_bottom_contact, fun);
                idx_layer_top_contact = idx_higher_or_equal(top_contacts, idx_layer_top_contact, fun);
                idx_layer_intermediate = idx_higher_or_equal(intermediate_layers, idx_layer_intermediate, fun);
                idx_layer_interface = idx_higher_or_equal(interface_layers, idx_layer_interface, fun);
                idx_layer_base_interface = idx_higher_or_equal(base_interface_layers, idx_layer_base_interface, fun);
            }
            // Copy polygons from the layers.
            {
                let at = |layers: &SupportGeneratorLayersPtr, idx: isize| -> Option<usize> {
                    if (idx as usize) < layers.len() && layer_storage[layers[idx as usize]].print_z < support_layer_print_z + EPSILON {
                        Some(layers[idx as usize])
                    } else {
                        None
                    }
                };
                if let Some(l) = at(bottom_contacts, idx_layer_bottom_contact) {
                    layer_cache.layers[LC_BOTTOM_CONTACT].layer = Some(l);
                }
                if let Some(l) = at(top_contacts, idx_layer_top_contact) {
                    layer_cache.layers[LC_TOP_CONTACT].layer = Some(l);
                }
                if let Some(l) = at(interface_layers, idx_layer_interface) {
                    layer_cache.layers[LC_INTERFACE].layer = Some(l);
                }
                if let Some(l) = at(base_interface_layers, idx_layer_base_interface) {
                    layer_cache.layers[LC_BASE_INTERFACE].layer = Some(l);
                }
                if let Some(l) = at(intermediate_layers, idx_layer_intermediate) {
                    layer_cache.layers[LC_BASE].layer = Some(l);
                }
            }

            // This layer is a raft contact layer. Any contact polygons at this layer are raft contacts.
            let raft_layer: bool = slicing_params.interface_raft_layers != 0
                && layer_cache.layers[LC_TOP_CONTACT].layer.is_some()
                && is_approx(layer_storage[layer_cache.layers[LC_TOP_CONTACT].layer.unwrap()].print_z, slicing_params.raft_contact_top_z, EPSILON);
            if !top_interfaces {
                // If no top interface layers were requested, we treat the contact layer exactly as a generic base layer.
                // Don't merge the raft contact layer though.
                if support_params.can_merge_support_regions && !raft_layer {
                    let (base_layer, top_contact_layer) = layer_cache_pair(&mut layer_cache.layers, LC_BASE, LC_TOP_CONTACT);
                    if base_layer.could_merge(top_contact_layer, layer_storage) {
                        base_layer.merge(top_contact_layer, layer_storage);
                    } else if base_layer.empty(layer_storage) {
                        base_layer.assign(top_contact_layer);
                    }
                }
            } else {
                if support_params.ironing && !layer_cache.layers[LC_TOP_CONTACT].empty(layer_storage) {
                    // Orca: save the top surface to be ironed later
                    layer_cache.ironing_angle = support_interface_angle; // TODO: should we rotate 90 degrees?
                    layer_cache.polys_to_iron = layer_cache.layers[LC_TOP_CONTACT].polygons_to_extrude(layer_storage).clone();
                }

                loop_interface_processor.generate(&mut layer_cache.layers[LC_TOP_CONTACT], &support_params.support_material_interface_flow, layer_storage)?;

                // If no loops are allowed, we treat the contact layer exactly as a generic interface layer.
                // Merge interface_layer into top_contact_layer, as the top_contact_layer is not synchronized and therefore it will be used
                // to trim other layers.
                let (top_contact_layer, interface_layer) = layer_cache_pair(&mut layer_cache.layers, LC_TOP_CONTACT, LC_INTERFACE);
                if top_contact_layer.could_merge(interface_layer, layer_storage) && !raft_layer {
                    top_contact_layer.merge(interface_layer, layer_storage);
                }
            }
            // Orca: Organic bottom contacts are projection seeds, not same-layer toolpaths.
            // Do not merge them into another same-layer support region.
            if !organic_tree {
                let could_merge = |layers: &mut [SupportGeneratorLayerExtruded; 5], this: usize, other: usize, layer_storage: &SupportGeneratorLayerStorage| {
                    let (this, other) = layer_cache_pair(layers, this, other);
                    this.could_merge(other, layer_storage)
                };
                // `this.set_polygons_to_extrude(diff(this.polygons_to_extrude(), other.polygons_to_extrude()))`
                let trim = |layers: &mut [SupportGeneratorLayerExtruded; 5], this: usize, other: usize, layer_storage: &SupportGeneratorLayerStorage| {
                    let trimmed = cu::diff(layers[this].polygons_to_extrude(layer_storage), layers[other].polygons_to_extrude(layer_storage), No);
                    layers[this].set_polygons_to_extrude(trimmed);
                };
                if !bottom_interfaces && support_params.can_merge_support_regions {
                    let (base_layer, bottom_contact_layer) = layer_cache_pair(&mut layer_cache.layers, LC_BASE, LC_BOTTOM_CONTACT);
                    if base_layer.could_merge(bottom_contact_layer, layer_storage) {
                        base_layer.merge(bottom_contact_layer, layer_storage);
                    } else if base_layer.empty(layer_storage)
                        && !bottom_contact_layer.empty(layer_storage)
                        && !layer_storage[bottom_contact_layer.layer.unwrap()].bridging
                    {
                        base_layer.assign(bottom_contact_layer);
                    }
                } else if could_merge(&mut layer_cache.layers, LC_BOTTOM_CONTACT, LC_TOP_CONTACT, layer_storage) && !raft_layer {
                    if top_interfaces && bottom_interfaces {
                        let (top_contact_layer, bottom_contact_layer) = layer_cache_pair(&mut layer_cache.layers, LC_TOP_CONTACT, LC_BOTTOM_CONTACT);
                        top_contact_layer.merge(bottom_contact_layer, layer_storage);
                    } else if bottom_interfaces {
                        trim(&mut layer_cache.layers, LC_TOP_CONTACT, LC_BOTTOM_CONTACT, layer_storage);
                    } else {
                        trim(&mut layer_cache.layers, LC_BOTTOM_CONTACT, LC_TOP_CONTACT, layer_storage);
                    }
                } else if could_merge(&mut layer_cache.layers, LC_BOTTOM_CONTACT, LC_INTERFACE, layer_storage) {
                    let interface_layer_is_bottom = layer_storage[layer_cache.layers[LC_INTERFACE].layer.unwrap()].layer_type == SupporLayerType::SltBottomInterface;
                    if bottom_interfaces && interface_layer_is_bottom {
                        let (bottom_contact_layer, interface_layer) = layer_cache_pair(&mut layer_cache.layers, LC_BOTTOM_CONTACT, LC_INTERFACE);
                        bottom_contact_layer.merge(interface_layer, layer_storage);
                    } else {
                        trim(&mut layer_cache.layers, LC_BOTTOM_CONTACT, LC_INTERFACE, layer_storage);
                    }
                }
            }

            // Orca: For organic trees the support-material regions are generated from
            // expanded wall polygons. With zero top Z gap and separate interface material,
            // that expansion can overlap same-layer interface-material regions, so trim
            // the support-material regions from those interface footprints here.
            if organic_tree
                && support_params.zero_gap_interface_top
                && !support_params.can_merge_support_regions
                && (!layer_cache.layers[LC_BASE].empty(layer_storage) || !layer_cache.layers[LC_BASE_INTERFACE].empty(layer_storage))
            {
                let mut interface_polygons: Polygons = Vec::new();
                for item in [LC_TOP_CONTACT, LC_INTERFACE] {
                    if !layer_cache.layers[item].empty(layer_storage) {
                        interface_polygons.extend(layer_cache.layers[item].polygons_to_extrude(layer_storage).iter().cloned());
                    }
                }
                if !interface_polygons.is_empty() {
                    let trim_margin = support_params.support_material_flow.scaled_width().max(support_params.support_material_interface_flow.scaled_width());
                    let interface_keepout = cu::offset(&interface_polygons, trim_margin as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT);
                    for item in [LC_BASE, LC_BASE_INTERFACE] {
                        if !layer_cache.layers[item].empty(layer_storage) {
                            let trimmed = cu::diff(layer_cache.layers[item].polygons_to_extrude(layer_storage), &interface_keepout, No);
                            layer_cache.layers[item].set_polygons_to_extrude(trimmed);
                        }
                    }
                }
            }

            // Top and bottom contacts, interface layers.
            let interface_layer = &layer_cache.layers[LC_INTERFACE];
            let interface_layer_enabled = !interface_layer.empty(layer_storage)
                && if layer_storage[interface_layer.layer.unwrap()].layer_type == SupporLayerType::SltBottomInterface { bottom_interfaces } else { top_interfaces };
            for (item, interface_layer_type) in [
                (
                    LC_TOP_CONTACT,
                    if raft_layer {
                        InterfaceLayerType::RaftContact
                    } else if top_interfaces {
                        InterfaceLayerType::TopContact
                    } else {
                        InterfaceLayerType::InterfaceAsBase
                    },
                ),
                (LC_BOTTOM_CONTACT, if bottom_interfaces { InterfaceLayerType::BottomContact } else { InterfaceLayerType::InterfaceAsBase }),
                (LC_INTERFACE, if interface_layer_enabled { InterfaceLayerType::Interface } else { InterfaceLayerType::InterfaceAsBase }),
            ] {
                if item == LC_BOTTOM_CONTACT && organic_tree {
                    continue;
                }
                extrude_interface(
                    &mut layer_cache.layers[item],
                    interface_layer_type,
                    layer_storage,
                    &mut fillers,
                    support_params,
                    support_layer,
                    support_layer_id,
                    support_interface_angle,
                    &angles,
                    link_max_length_factor,
                )?;
            }

            // Base interface layers under soluble interfaces
            if !layer_cache.layers[LC_BASE_INTERFACE].empty(layer_storage) && !layer_cache.layers[LC_BASE_INTERFACE].polygons_to_extrude(layer_storage).is_empty() {
                let base_interface_layer = &mut layer_cache.layers[LC_BASE_INTERFACE];
                let filler = fillers.filler_base_interface.as_mut().expect("filler_base_interface").as_mut();
                //FIXME Bottom interfaces are extruded with the briding flow. Some bridging layers have its height slightly reduced, therefore
                // the bridging flow does not quite apply. Reduce the flow to area of an ellipse? (A = pi * a * b)
                let layer = &layer_storage[base_interface_layer.layer.unwrap()];
                debug_assert!(!layer.bridging);
                let interface_flow: Flow = support_params.support_material_flow.with_height(layer.height as f32 as f64)?;
                filler.fill_mut().angle = support_interface_angle;
                filler.fill_mut().spacing = support_params.support_material_interface_flow.spacing();
                filler.fill_mut().link_max_length = scale_(filler.fill().spacing * link_max_length_factor / base_interface_density) as Coord;
                let regions = cu::union_safety_offset_ex(base_interface_layer.polygons_to_extrude(layer_storage));
                fill_expolygons_generate_paths(
                    // Destination
                    &mut base_interface_layer.extrusions,
                    // Regions to fill
                    regions,
                    // Filler and its parameters
                    filler,
                    base_interface_density as f32,
                    // Extrusion parameters
                    ExtrusionRole::SupportMaterial,
                    &interface_flow,
                )?;
            }

            // Base support or flange.
            if !layer_cache.layers[LC_BASE].empty(layer_storage) && !layer_cache.layers[LC_BASE].polygons_to_extrude(layer_storage).is_empty() {
                let base_layer_idx = layer_cache.layers[LC_BASE].layer.unwrap();
                let (base_height, base_bottom_z) = (layer_storage[base_layer_idx].height, layer_storage[base_layer_idx].bottom_z);
                // We don't use $base_flow->spacing because we need a constant spacing
                // value that guarantees that all layers are correctly aligned.
                debug_assert!(!layer_storage[base_layer_idx].bridging);
                let mut flow = support_params.support_material_flow.with_height(base_height as f32 as f64)?;
                let mut use_first_layer_filler = false;
                {
                    let filler = fillers.filler_support.as_mut();
                    filler.fill_mut().angle = angles[support_layer_id % angles.len()];
                    filler.fill_mut().spacing = support_params.support_material_flow.spacing();
                    filler.fill_mut().link_max_length = scale_(filler.fill().spacing * link_max_length_factor / support_params.support_density) as Coord;
                }
                let mut density: f32 = support_params.support_density as f32;
                let mut sheath: bool = support_params.with_sheath;
                let mut no_sort: bool = false;
                let mut done: bool = false;
                // Belt printers have no flat bed first layer, so the dense raft_first_layer_density flange must not fire anywhere.
                let is_belt_printer = slicing_params.belt_floor.shear_factor.abs() > EPSILON;
                if !is_belt_printer && base_bottom_z < EPSILON {
                    // Base flange (the 1st layer).
                    use_first_layer_filler = true;
                    let filler = fillers.filler_first_layer();
                    // Geometry::deg2rad(float(config.support_angle.value + 90.))
                    filler.fill_mut().angle = deg2rad_f32((config.float("support_angle") + 90.) as f32);
                    density = (config.float("raft_first_layer_density") * 0.01) as f32;
                    flow = support_params.first_layer_flow;
                    // use the proper spacing for first layer as we don't need to align
                    // its pattern to the other layers
                    //FIXME When paralellizing, each thread shall have its own copy of the fillers.
                    filler.fill_mut().spacing = flow.spacing();
                    filler.fill_mut().link_max_length = scale_(filler.fill().spacing * link_max_length_factor / density as f64) as Coord;
                    sheath = true;
                    no_sort = true;
                } else if organic_tree
                    && (support_base_pattern == enums::SupportMaterialPattern::SmpNone as i32 || support_base_pattern == enums::SupportMaterialPattern::SmpDefault as i32)
                {
                    let polygons = layer_cache.layers[LC_BASE].polygons_to_extrude(layer_storage).clone();
                    tree_supports_generate_paths(&mut layer_cache.layers[LC_BASE].extrusions, &polygons, &flow, support_params)?;
                    done = true;
                }
                if !done {
                    let polygons = layer_cache.layers[LC_BASE].polygons_to_extrude(layer_storage).clone();
                    let filler: &mut dyn SupportFill = if use_first_layer_filler { fillers.filler_first_layer() } else { fillers.filler_support.as_mut() };
                    fill_expolygons_with_sheath_generate_paths(
                        // Destination
                        &mut layer_cache.layers[LC_BASE].extrusions,
                        // Regions to fill
                        &polygons,
                        // Filler and its parameters
                        filler,
                        density,
                        // Extrusion parameters
                        ExtrusionRole::SupportMaterial,
                        &flow,
                        support_params,
                        sheath,
                        no_sort,
                    )?;
                }
            }

            // Merge base_interface_layers to base_layers to avoid unneccessary retractions
            {
                let (base_layer, base_interface_layer) = layer_cache_pair(&mut layer_cache.layers, LC_BASE, LC_BASE_INTERFACE);
                if !base_layer.empty(layer_storage)
                    && !base_interface_layer.empty(layer_storage)
                    && !base_layer.polygons_to_extrude(layer_storage).is_empty()
                    && !base_interface_layer.polygons_to_extrude(layer_storage).is_empty()
                    && base_layer.could_merge(base_interface_layer, layer_storage)
                {
                    base_layer.merge(base_interface_layer, layer_storage);
                }
            }

            layer_cache.add_nonempty_and_sort(layer_storage);

            // Collect the support areas with this print_z into islands, as there is no need
            // for retraction over these islands.
            let mut polys: Polygons = Vec::new();
            // Collect the extrusions, sorted by the bottom extrusion height.
            for i_item in 0..layer_cache.nonempty.len() {
                let layer_extruded = layer_cache.nonempty[i_item].layer_extruded;
                // Collect islands to polys.
                layer_cache.layers[layer_extruded].polygons_append(&mut polys, layer_storage);
                // The print_z of the top contact surfaces and bottom_z of the bottom contact surfaces are "free"
                // in a sense that they are not synchronized with other support layers. As the top and bottom contact surfaces
                // are inflated to achieve a better anchoring, it may happen, that these surfaces will at least partially
                // overlap in Z with another support layers, leading to over-extrusion.
                // Mitigate the over-extrusion by modulating the extrusion rate over these regions.
                // The print head will follow the same print_z, but the layer thickness will be reduced
                // where it overlaps with another support layer.
                //FIXME When printing a briging path, what is an equivalent height of the squished extrudate of the same width?
                // Collect overlapping top/bottom surfaces.
                let layer = &layer_storage[layer_cache.layers[layer_extruded].layer.unwrap()];
                let bottom_z: f64 = layer.bottom_print_z() + EPSILON;
                let overlapping = &mut layer_cache.nonempty[i_item].overlapping;
                let mut add_overlapping = |layers: &SupportGeneratorLayersPtr, idx_top: isize| {
                    let mut i = idx_top as i32 - 1;
                    while i >= 0 && layer_storage[layers[i as usize]].print_z > bottom_z {
                        overlapping.push(layers[i as usize]);
                        i -= 1;
                    }
                };
                add_overlapping(top_contacts, idx_layer_top_contact);
                if layer.layer_type == SupporLayerType::SltBottomContact {
                    // Bottom contact layer may overlap with a base layer, which may be changed to interface layer.
                    add_overlapping(intermediate_layers, idx_layer_intermediate);
                    add_overlapping(interface_layers, idx_layer_interface);
                    add_overlapping(base_interface_layers, idx_layer_base_interface);
                }
                // Order the layers by lexicographically by an increasing print_z and a decreasing layer height.
                // std::stable_sort(..., [](auto *l1, auto *l2) { return *l1 < *l2; })
                overlapping.sort_by(|&l1, &l2| {
                    if support_generator_layer_less(&layer_storage[l1], &layer_storage[l2]) {
                        std::cmp::Ordering::Less
                    } else if support_generator_layer_less(&layer_storage[l2], &layer_storage[l1]) {
                        std::cmp::Ordering::Greater
                    } else {
                        std::cmp::Ordering::Equal
                    }
                });
            }
            debug_assert!(support_layer.support_islands.is_empty());
            if !polys.is_empty() {
                support_layer.support_islands = cu::union_ex(&polys);
            }
        } // for each support_layer_id
    }

    // Now modulate the support layer height in parallel.
    for support_layer_id in n_raft_layers..support_layers.len() {
        let layer_cache = &mut layer_caches[support_layer_id];
        // For all extrusion types at this print_z, ordered by decreasing layer height:
        for i_item in 0..layer_cache.nonempty.len() {
            let layer_extruded = layer_cache.nonempty[i_item].layer_extruded;
            // Trim the extrusion height from the bottom by the overlapping layers.
            let this_layer = layer_cache.layers[layer_extruded].layer.unwrap();
            modulate_extrusion_by_overlapping_layers(&mut layer_cache.layers[layer_extruded].extrusions, this_layer, &layer_cache.nonempty[i_item].overlapping, layer_storage)?;
            // support_layer.support_fills.append(std::move(layer_cache_item.layer_extruded->extrusions))
            support_layers[support_layer_id].support_fills.entities.append(&mut layer_cache.layers[layer_extruded].extrusions);
        }

        // Orca: Generate iron toolpath for contact layer
        if !layer_cache.polys_to_iron.is_empty() {
            let mut polys_to_iron: ExPolygons = cu::union_safety_offset_ex(&layer_cache.polys_to_iron);
            layer_cache.polys_to_iron.clear();

            // Find the layer above that directly overlaps current layer, clip the overlapped part
            if support_layer_id < support_layers.len() - 1 {
                let upper_layer = &support_layers[support_layer_id + 1];
                if !upper_layer.support_islands.is_empty() && upper_layer.layer.bottom_z() <= support_layers[support_layer_id].layer.print_z + EPSILON {
                    polys_to_iron = cu::diff_ex_ee(&polys_to_iron, &upper_layer.support_islands, No);
                }
            }

            let support_layer = &mut support_layers[support_layer_id];
            let (layer_id, print_z) = (support_layer.layer.id(), support_layer.layer.print_z);
            generate_support_ironing(&mut support_layer.support_fills.entities, polys_to_iron, support_params, &bbox_object, layer_id, print_z, layer_cache.ironing_angle)?;
        }
    }
    Ok(())
}

/// SupportCommon.cpp:2199-2203 `Vec2d build_plate_tilt_slope(const PrintConfig &print_config)`
pub fn build_plate_tilt_slope(print_config: &pf::PrintConfig) -> (f64, f64) {
    // `Geometry::deg2rad(angle)`: `T(PI) * angle / T(180.0)`
    let slope = |tilt_deg: f64| (std::f64::consts::PI * tilt_deg.clamp(-89., 89.) / 180.).tan();
    (slope(print_config.float("build_plate_tilt_y")), slope(print_config.float("build_plate_tilt_x")))
}

/// FillBase.cpp:65-104 `Fill* Fill::new_from_type(const InfillPattern type)` for the support code. The fillers are
/// OrcaSlicer's own (`crate::fill_base::Fill`), behind the shared crate's `SupportFill`.
fn new_own_filler(pattern: OwnInfillPattern) -> Box<dyn SupportFill> {
    Box::new(SupportFiller::new(pattern))
}

/// [`new_own_filler`] of a pattern the shared crate names.
fn new_filler(pattern: InfillPattern) -> Box<dyn SupportFill> {
    new_own_filler(own_infill_pattern(pattern))
}

/// `Fill::new_from_type()` for the code of the shared crate that asks for a filler.
pub struct FillFactory;

impl libslic3r::support::support_common::SupportFillFactory for FillFactory {
    fn new_from_type(&self, pattern: InfillPattern) -> Box<dyn SupportFill> {
        new_filler(pattern)
    }
}

/// OrcaSlicer's name of the patterns `SupportParameters` holds as the shared crate's.
pub(crate) fn own_infill_pattern(pattern: InfillPattern) -> OwnInfillPattern {
    match pattern {
        InfillPattern::Rectilinear => OwnInfillPattern::Rectilinear,
        InfillPattern::Honeycomb => OwnInfillPattern::Honeycomb,
        InfillPattern::SupportBase => OwnInfillPattern::SupportBase,
        InfillPattern::Lightning => OwnInfillPattern::Lightning,
        pattern => panic!("the supports of OrcaSlicer have no {pattern:?}"),
    }
}

/// A filler of OrcaSlicer (`crate::fill_base::Fill`) behind `SupportFill`. Nothing in generate_support_toolpaths() or
/// TreeSupport::generate_toolpaths() sets its octree, its lightning generator or its configs, so they stay null.
pub struct SupportFiller(pub(crate) crate::fill_base::Fill<'static>);

impl SupportFiller {
    pub(crate) fn new(pattern: OwnInfillPattern) -> Self {
        SupportFiller(crate::fill_base::Fill::new_from_type(pattern))
    }
}

impl SupportFill for SupportFiller {
    fn fill(&self) -> &libslic3r::fill::fill_base::Fill {
        &self.0.base
    }
    fn fill_mut(&mut self) -> &mut libslic3r::fill::fill_base::Fill {
        &mut self.0.base
    }
    /// FillBase.hpp `virtual Polylines fill_surface(const Surface *surface, const FillParams &params)` of the class.
    fn fill_surface(
        &mut self,
        surface: &libslic3r::surface::Surface,
        params: &libslic3r::fill::FillParams,
    ) -> Result<Polylines, libslic3r::support::support_common::InfillFailedException> {
        self.0.fill_surface(surface, &fill_params(params)).map_err(|_| libslic3r::support::support_common::InfillFailedException)
    }
}

/// FillBase.hpp:59-139 `struct FillParams` as the support code filled it: the members it holds in the shared crate's
/// `FillParams`, and the defaults of FillBase.hpp for the members only OrcaSlicer has.
fn fill_params(params: &libslic3r::fill::FillParams) -> crate::fill_base::FillParams<'static> {
    crate::fill_base::FillParams {
        density: params.density as f32,
        multiline: params.multiline,
        anchor_length: params.anchor_length as f32,
        anchor_length_max: params.anchor_length_max as f32,
        resolution: params.resolution,
        dont_adjust: params.dont_adjust,
        monotonic: params.monotonic,
        use_arachne: params.use_arachne,
        layer_height: params.layer_height,
        flow: params.flow,
        extrusion_role: params.extrusion_role,
        using_internal_flow: params.using_internal_flow,
        dont_sort: params.dont_sort,
        can_reverse: params.can_reverse,
        horiz_move: params.horiz_move,
        symmetric_infill_y_axis: params.symmetric_infill_y_axis,
        symmetric_y_axis: params.symmetric_y_axis,
        locked_zag: params.locked_zag,
        ..Default::default()
    }
}
