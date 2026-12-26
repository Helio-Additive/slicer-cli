//! PrintObject.cpp: the steps of `prepare_infill` other than `bridge_over_infill`, which is in
//! [`crate::print_object_bridge_over_infill`].

use crate::clipper_utils::{
    closing, diff, diff_ex, diff_ex_safety, expand, intersection, intersection_ex, intersection_ex_safety, offset, offset_ex, opening_ex,
    shrink_ex, to_polygons, union_, union_ex_polygons, union_safety_offset_ex, ApplySafetyOffset, CLIPPER_SAFETY_OFFSET, DEFAULT_JOIN_TYPE,
    DEFAULT_MITER_LIMIT,
};
use crate::config_access::ConfigAccess;
use crate::infill_pattern::InfillPattern;
use crate::layer::get_sparse_infill_max_void_area;
use crate::layer_region_surfaces::{
    prepare_fill_surfaces, process_external_surfaces, process_external_surfaces_by_offset, slices_to_fill_surfaces_clipped, LowerLayer,
};
use crate::libslic3r::{scaled_epsilon, SCALING_FACTOR};
use crate::perimeter_generator::union_ex_2;
use crate::print::volume_extruders;
use crate::print_config::enums::BrimType;
use crate::print_object_bridge_over_infill::bridge_over_infill;
use crate::print_region::collect_object_printing_extruders;
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::cpp::{offset2, Intersection, Offset2Ex, Opening, ShrinkEx};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::geometry::eigen;
use libslic3r::geometry::{ExPolygon, ExPolygons, Polygons};
use libslic3r::layer::{zs_from_layers, Layer};
use libslic3r::libslic3r::EPSILON;
use libslic3r::model::ModelObject;
use libslic3r::print::faithful as pf;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::{PrintObject, PrintObjectStep};
use libslic3r::stage_dump::pp_typed;
use libslic3r::support::tree_support::CustomFacetsProjector;
use libslic3r::surface::{Surface, SurfaceType, Surfaces};
use libslic3r::triangle_mesh::indexed_triangle_set;
use libslic3r::triangle_mesh_slicer::{slice_mesh_slabs_trafo, transform_mesh_vertices_for_slicing};
use libslic3r::triangle_selector::EnforcerBlockerType;
use libslic3r::{Error, Result};
use std::sync::atomic::Ordering;

mod mixed_layer_heights;
pub use mixed_layer_heights::may_change_layer_heights;

// PrintConfig.hpp:163-165 `enum SupportType`
const ST_NORMAL_AUTO: i32 = 0;
// PrintConfig.hpp:191-196 `enum EnsureVerticalShellThickness`
const EVST_NONE: i32 = 0;
const EVST_CRITICAL_ONLY: i32 = 1;
const EVST_ALL: i32 = 3;
// PrintConfig.hpp:204-206 `enum EnableExtraBridgeLayer`
pub const EBL_EXTERNAL_BRIDGE_ONLY: i32 = 1;
pub const EBL_INTERNAL_BRIDGE_ONLY: i32 = 2;
pub const EBL_APPLY_TO_ALL: i32 = 3;
// PrintConfig.hpp:433-435 `enum CounterboreHoleBridgingOption`
pub const CHB_FILLED: i32 = 2;

/// `PrintBase::throw_if_canceled()`
pub fn throw_if_canceled(this: &PrintObject) -> Result<()> {
    if this.canceled.load(Ordering::Relaxed) {
        return Err(Error::Cancelled);
    }
    Ok(())
}

/// `this->m_layers[layer]->m_regions[region_id]->flow(role)`
pub fn flow(layer: &Layer, region_id: usize, role: FlowRole) -> Result<Flow> {
    layer.regions()[region_id].flow(role, layer.height)
}

/// `this->printing_region(region_id).config()`
pub fn printing_region_config(this: &PrintObject, region_id: usize) -> &DynamicPrintConfig {
    this.printing_region(region_id).expect("a printing region of the object").config().engine_options.get()
}

/// `to_polygons(const Surfaces &)`, `to_polygons(const SurfacesPtr &)`
pub fn surfaces_to_polygons<'a>(surfaces: impl IntoIterator<Item = &'a Surface>) -> Polygons {
    surfaces.into_iter().flat_map(|s| s.expolygon.to_polygons()).collect()
}

/// `to_expolygons(const Surfaces &)`, `to_expolygons(const SurfacesPtr &)`
pub fn surfaces_to_expolygons<'a>(surfaces: impl IntoIterator<Item = &'a Surface>) -> ExPolygons {
    surfaces.into_iter().map(|s| s.expolygon.clone()).collect()
}

/// `surfaces_append(Surfaces &dst, ExPolygons &&src, SurfaceType surfaceType)`
pub fn surfaces_append(dst: &mut Surfaces, src: ExPolygons, surface_type: SurfaceType) {
    dst.extend(src.into_iter().map(|expolygon| Surface::new(surface_type, expolygon)));
}

/// PrintObject.cpp:406-543 `prepare_infill()`
pub fn prepare_infill(this: &mut PrintObject) -> Result<()> {
    if this.is_step_done(PrintObjectStep::PrepareInfill) {
        return Ok(());
    }

    if this.typed_slices {
        // To improve robustness of detect_surfaces_type() when reslicing (working with typed slices), see GH issue #7442.
        // The preceding step (perimeter generator) only modifies extra_perimeters and the extra perimeters are only used by discover_vertical_shells()
        // with more than a single region. If this step does not use Surface::extra_perimeters or Surface::extra_perimeters is always zero, it is safe
        // to reset to the untyped slices before re-runnning detect_surfaces_type().
        for layer in &mut this.layers {
            layer.restore_untyped_slices_no_extra_perimeters();
        }
        throw_if_canceled(this)?;
    }

    // This will assign a type (top/bottom/internal) to $layerm->slices.
    // Then the classifcation of $layerm->slices is transfered onto
    // the $layerm->fill_surfaces by clipping $layerm->fill_surfaces
    // by the cummulative area of the previous $layerm->fill_surfaces.
    detect_surfaces_type(this)?;
    throw_if_canceled(this)?;
    pp_typed("a_detect", &this.layers);

    // Decide what surfaces are to be filled.
    // Here the stTop / stBottomBridge / stBottom infill is turned to just stInternal if zero top / bottom infill layers are configured.
    // Also tiny stInternal surfaces are turned to stInternalSolid.
    for layer in &mut this.layers {
        for region in layer.regions_mut() {
            prepare_fill_surfaces(region);
        }
    }
    throw_if_canceled(this)?;
    pp_typed("b_prepfill", &this.layers);

    // Add solid fills to ensure the shell vertical thickness.
    discover_vertical_shells(this, vertical_shell_of_layer)?;
    throw_if_canceled(this)?;
    pp_typed("c_vshell", &this.layers);

    // Detect, which fill surfaces are near external layers.
    // They will be split in internal and internal-solid surfaces.
    // The purpose is to add a configurable number of solid layers to support the TOP surfaces
    // and to add a configurable number of solid layers above the BOTTOM / BOTTOMBRIDGE surfaces
    // to close these surfaces reliably.
    //FIXME Vojtech: Is this a good place to add supporting infills below sloping perimeters?
    discover_horizontal_shells(this)?;
    throw_if_canceled(this)?;
    pp_typed("e_hshell", &this.layers);

    // this will detect bridges and reverse bridges
    // and rearrange top/bottom/internal surfaces
    // It produces enlarged overlapping bridging areas.
    //
    // 1) stBottomBridge / stBottom infill is grown by 3mm and clipped by the total infill area. Bridges are detected. The areas may overlap.
    // 2) stTop is grown by 3mm and clipped by the grown bottom areas. The areas may overlap.
    // 3) Clip the internal surfaces by the grown top/bottom surfaces.
    // 4) Merge surfaces with the same style. This will mostly get rid of the overlaps.
    //FIXME This does not likely merge surfaces, which are supported by a material with different colors, but same properties.
    process_external_surfaces_of_object(this)?;
    throw_if_canceled(this)?;
    pp_typed("d_external", &this.layers);

    // Only active if config->infill_only_where_needed. This step trims the sparse infill,
    // so it acts as an internal support. It maintains all other infill types intact.
    // `clip_fill_surfaces()`, PrintObject.cpp:4018-4102, returns at once: `PrintObject::infill_only_where_needed` is
    // false and nothing sets it.
    pp_typed("f_clip", &this.layers);

    // the following step needs to be done before combination because it may need
    // to remove only half of the combined infill
    bridge_over_infill(this)?;
    throw_if_canceled(this)?;
    pp_typed("g_bridge", &this.layers);

    // combine fill surfaces to honor the "infill every N layers" option
    combine_infill(this, max_combined_height)?;
    throw_if_canceled(this)?;
    pp_typed("h_combine", &this.layers);

    this.set_step_done(PrintObjectStep::PrepareInfill);
    Ok(())
}

/// The layers `detect_surfaces_type` and `discover_vertical_shells` work on: the bottom layers of a spiral vase, or all.
pub fn num_layers(this: &PrintObject, spiral_mode: bool) -> usize {
    if spiral_mode {
        (printing_region_config(this, 0).int("bottom_shell_layers") as usize).min(this.layers.len())
    } else {
        this.layers.len()
    }
}

/// PrintObject.cpp:1334-1666 `detect_surfaces_type()`.
///
/// This function analyzes slices of a region (SurfaceCollection slices).
/// Each region slice (instance of Surface) is analyzed, whether it is supported or whether it is the top surface.
/// Initially all slices are of type stInternal.
/// Slices are compared against the top / bottom slices and regions and classified to the following groups:
/// stTop          - Part of a region, which is not covered by any upper layer. This surface will be filled with a top solid infill.
/// stBottomBridge - Part of a region, which is not fully supported, but it hangs in the air, or it hangs losely on a support or a raft.
/// stBottom       - Part of a region, which is not supported by the same region, but it is supported either by another region, or by a soluble interface layer.
/// stInternal     - Part of a region, which is supported by the same region type.
/// If a part of a region is of stBottom and stTop, the stBottom wins.
fn detect_surfaces_type(this: &mut PrintObject) -> Result<()> {
    // Interface shells: the intersecting parts are treated as self standing objects supporting each other.
    // Each of the objects will have a full number of top / bottom layers, even if these top / bottom layers
    // are completely hidden inside a collective body of intersecting parts.
    // This is useful if one of the parts is to be dissolved, or if it is transparent and the internal shells
    // should be visible.
    let spiral_mode = this.print_config.engine_options.get().boolean("spiral_mode");
    let m_config = this.config.engine_options.get();
    let interface_shells = !spiral_mode && m_config.boolean("interface_shells");
    let num_layers = num_layers(this, spiral_mode);
    // Only normal automatic support may replace bridge infill with bottom infill
    // on a zero-gap interface. Tree support contacts may be filtered or reduced,
    // so even max_bridge_length == 0 does not guarantee full bottom coverage.
    let has_support = m_config.boolean("enable_support") || m_config.int("enforce_support_layers") > 0;
    let bottom_is_fully_supported = has_support
        && m_config.float("support_top_z_distance") == 0.
        && m_config.int("support_type") == ST_NORMAL_AUTO
        && !m_config.boolean("bridge_no_support");
    let surface_type_bottom_other = if bottom_is_fully_supported { SurfaceType::Bottom } else { SurfaceType::BottomBridge };
    let extra_bridge_layer = m_config.int("enable_extra_bridge_layer");

    for region_id in 0..this.num_printing_regions() {
        // If interface shells are allowed, the region->surfaces cannot be overwritten as they may be used by other threads.
        // Here the result of the parallel loop is always cached.
        let count = if spiral_mode {
            // In spiral vase mode, reserve the last layer for the top surface if more than 1 layer is planned for the vase bottom.
            if num_layers > 1 {
                num_layers - 1
            } else {
                num_layers
            }
        } else {
            // In non-spiral vase mode, go over all layers.
            this.layers.len()
        };
        let layers = &this.layers;
        let surfaces_new = PrintObject::parallel_for(count, |idx_layer| {
            detect_surfaces_type_of_layer(layers, idx_layer, region_id, interface_shells, surface_type_bottom_other)
        })?;
        for (layer, surfaces) in this.layers.iter_mut().zip(surfaces_new) {
            layer.regions_mut()[region_id].slices.surfaces = surfaces;
        }
        throw_if_canceled(this)?;

        if spiral_mode {
            if num_layers > 1 {
                // Turn the last bottom layer infill to a top infill, so it will be extruded with a proper pattern.
                this.layers[num_layers - 1].regions_mut()[region_id].slices.set_type(SurfaceType::Top);
            }
            for layer in this.layers.iter_mut().skip(num_layers) {
                layer.regions_mut()[region_id].slices.set_type(SurfaceType::Internal);
            }
        }

        // ORCA: Create a SECOND bridge layer above the first bridge layer.
        // Surface is flagged as a new surface type called stInternalAfterExternalBridge.
        // Algorithm only considers stInternal surfaces for re-classification, leaving stTop unaffected.
        if extra_bridge_layer == EBL_APPLY_TO_ALL || extra_bridge_layer == EBL_EXTERNAL_BRIDGE_ONLY {
            second_external_bridge_layer(this, region_id)?;
            // ORCA: Interim workaround - for now the new stInternalAfterExternalBridge surfaace is re-classified
            // back to a bottom bridge. As a starting point, this improves bridging reliability as it extrudes
            // two external bridge layers.
            for layer in &mut this.layers {
                for region in layer.regions_mut() {
                    for s in &mut region.slices.surfaces {
                        if s.surface_type == SurfaceType::InternalAfterExternalBridge {
                            s.surface_type = SurfaceType::BottomBridge;
                        }
                    }
                }
            }
        }

        // Fill in layerm->fill_surfaces by trimming the layerm->slices by the cummulative layerm->fill_surfaces.
        this.parallel_for_layers(|_, layer| {
            slices_to_fill_surfaces_clipped(&mut layer.regions_mut()[region_id]);
            Ok(())
        })?;
        throw_if_canceled(this)?;
    }

    // Mark the object to have the region slices classified (typed, which also means they are split based on whether they are supported, bridging, top layers etc.)
    this.typed_slices = true;
    Ok(())
}

/// The body of the parallel loop of `detect_surfaces_type`, PrintObject.cpp:1366-1508: the typed slices of one region of
/// one layer.
fn detect_surfaces_type_of_layer(
    layers: &[Layer],
    idx_layer: usize,
    region_id: usize,
    interface_shells: bool,
    surface_type_bottom_other: SurfaceType,
) -> Result<Surfaces> {
    let layer = &layers[idx_layer];
    let layerm = &layer.regions()[region_id];
    // comparison happens against the *full* slices (considering all regions)
    // unless internal shells are requested
    let upper_layer = layers.get(idx_layer + 1);
    let lower_layer = if idx_layer > 0 { layers.get(idx_layer - 1) } else { None };
    // collapse very narrow parts (using the safety offset in the diff is not enough)
    let external_width = flow(layer, region_id, FlowRole::ExternalPerimeter)?.scaled_width();
    let offset = external_width as f32 / 10.;

    let mut layerm_slices_surfaces = surfaces_to_expolygons(&layerm.slices.surfaces);
    // no_perimeter_full_bridge allow to put bridges where there are nothing, hence adding area to slice, that's why we need to start from the result of PerimeterGenerator.
    if layerm.region().config().engine_options.get().int("counterbore_hole_bridging") == CHB_FILLED {
        layerm_slices_surfaces = union_ex_2(&layerm_slices_surfaces, &surfaces_to_expolygons(&layerm.fill_surfaces.surfaces));
    }

    // find top surfaces (difference between current surfaces
    // of current layer and upper one)
    let mut top = Surfaces::new();
    if let Some(upper_layer) = upper_layer {
        let upper_slices = if interface_shells {
            diff_ex_safety(layerm_slices_surfaces.as_slice(), upper_layer.regions()[region_id].slices.surfaces.as_slice())
        } else {
            diff_ex_safety(layerm_slices_surfaces.as_slice(), upper_layer.lslices.as_slice())
        };
        surfaces_append(&mut top, opening_ex(upper_slices.as_slice(), offset), SurfaceType::Top);
    } else {
        // if no upper layer, all surfaces of this one are solid
        // we clone surfaces because we're going to clear the slices collection
        top = layerm.slices.surfaces.clone();
        for surface in &mut top {
            surface.surface_type = SurfaceType::Top;
        }
    }

    // Find bottom surfaces (difference between current surfaces of current layer and lower one).
    let mut bottom = Surfaces::new();
    if let Some(lower_layer) = lower_layer {
        // Any surface lying on the void is a true bottom bridge (an overhang)
        surfaces_append(
            &mut bottom,
            opening_ex(diff_ex_safety(layerm_slices_surfaces.as_slice(), lower_layer.lslices.as_slice()).as_slice(), offset),
            surface_type_bottom_other,
        );
        // if user requested internal shells, we need to identify surfaces
        // lying on other slices not belonging to this region
        if interface_shells {
            // non-bridging bottom surfaces: any part of this layer lying
            // on something else, excluding those lying on our own region
            surfaces_append(
                &mut bottom,
                opening_ex(
                    diff_ex_safety(
                        intersection(layerm_slices_surfaces.as_slice(), lower_layer.lslices.as_slice()).as_slice(), // supported
                        lower_layer.regions()[region_id].slices.surfaces.as_slice(),
                    )
                    .as_slice(),
                    offset,
                ),
                SurfaceType::Bottom,
            );
        }
    } else {
        // if no lower layer, all surfaces of this one are solid
        // we clone surfaces because we're going to clear the slices collection
        bottom = layerm.slices.surfaces.clone();
        for surface in &mut bottom {
            surface.surface_type = SurfaceType::Bottom;
        }
    }

    // now, if the object contained a thin membrane, we could have overlapping bottom
    // and top surfaces; let's do an intersection to discover them and consider them
    // as bottom surfaces (to allow for bridge detection)
    if !top.is_empty() && !bottom.is_empty() {
        let cracks = intersection_ex(top.as_slice(), bottom.as_slice());
        if !cracks.is_empty() {
            if lower_layer.is_some() {
                // Only detect small cracks for non-first layer, because first layer should always be bottom
                let small_crack_threshold = (-external_width as f64 * 1.5) as f32;

                for crack in &cracks {
                    if offset_ex(crack, small_crack_threshold).is_empty() {
                        // For small cracks, if it's part of a large bottom surface, then it should be added to bottom as well
                        if bottom.iter().any(|s| {
                            let se = &s.expolygon;
                            diff_ex_safety(crack, se).is_empty()
                                && se.area() > crack.area() * 2.
                                && !offset_ex(diff_ex(se, crack).as_slice(), small_crack_threshold).is_empty()
                        }) {
                            continue;
                        }

                        // Crack too small, leave it as part of the top surface, remove it from bottom surfaces
                        let mut bot_tmp = Surfaces::new();
                        for b in &bottom {
                            surfaces_append(
                                &mut bot_tmp,
                                diff_ex(&b.expolygon, offset_ex(crack, -small_crack_threshold).as_slice()),
                                b.surface_type,
                            );
                        }
                        bottom = bot_tmp;
                    }
                }
            }

            let top_polygons = surfaces_to_polygons(&top);
            top.clear();
            surfaces_append(&mut top, diff_ex(top_polygons.as_slice(), bottom.as_slice()), SurfaceType::Top);
        }
    }

    // save surfaces to layer
    let mut surfaces_out = Surfaces::new();
    let surfaces_backup;
    let surfaces_prev_expolys = if interface_shells {
        &layerm_slices_surfaces
    } else {
        surfaces_backup = surfaces_to_expolygons(&layerm.slices.surfaces);
        &surfaces_backup
    };

    // find internal surfaces (difference between top/bottom surfaces and others)
    {
        let mut topbottom = surfaces_to_polygons(&top);
        topbottom.extend(surfaces_to_polygons(&bottom));
        surfaces_append(&mut surfaces_out, diff_ex(surfaces_prev_expolys.as_slice(), topbottom.as_slice()), SurfaceType::Internal);
    }

    surfaces_out.append(&mut top);
    surfaces_out.append(&mut bottom);
    Ok(surfaces_out)
}

/// The second external bridge layer of `detect_surfaces_type`, PrintObject.cpp:1545-1614. The layers are gone over one
/// after the other: a layer reads only the bridges of the layer below, which this loop does not change.
fn second_external_bridge_layer(this: &mut PrintObject, region_id: usize) -> Result<()> {
    // Only iterate to the second-to-last layer, since we look at layer i+1.
    for i in 0..this.layers.len().saturating_sub(1) {
        // Step 1: Find bridge polygons
        // Current layer (i): Search for stBottomBridge polygons.
        // Step 2: Collect the bridge polygons in the current layer region
        let layerm = &this.layers[i].regions()[region_id];
        let polygons_bridge = surfaces_to_polygons(layerm.slices.surfaces.iter().filter(|s| s.surface_type == SurfaceType::BottomBridge));

        // Step 3: Early termination of loop if no meaningfull bridge found
        // No bridge polygons found, continue to the next layer
        if polygons_bridge.is_empty() {
            continue;
        }

        // Step 4: Bottom bridge polygons found - scan and create layer+1 bridge polygon
        //filtering parameters here. Filter bridges that are less than 2x external walls and 2xN internal perimeters wide.
        let number_of_internal_walls = (layerm.region().config().engine_options.get().int("wall_loops") - 1).max(0); // number of internal walls, clamped to a minimum of 0 as a safety precaution
        let offset_distance = (flow(&this.layers[i], region_id, FlowRole::ExternalPerimeter)?.scaled_width() // shrink down by external perimeter width (effectively filtering out 2x external perimeters wide bridges)
            + flow(&this.layers[i], region_id, FlowRole::Perimeter)?.scaled_width() * number_of_internal_walls as i64) as f32; // shrink down by number of external walls * width of them, effectively filtering out 2x internal perimeter wide bridges
        // The reason for doing the above filtering is that in pure bridges, the walls are always printed separately as overhang walls. Here we care about the bridge infill which is distinct and is the remainder
        // of the bridge area minus the perimeter width on both sides of the bridge itself.

        // Next layer (i+1): The layer where stInternal polygons may be re-classified.
        let top_surfs = &mut this.layers[i + 1].regions_mut()[region_id].slices.surfaces;
        let mut new_surfaces = Surfaces::with_capacity(top_surfs.len());
        // For each surface in the layer above
        for s_up in std::mem::take(top_surfs) {
            // Only reclassify stInternal polygons (i.e. what will become later solid and sparse infill)
            // Leave the rest unaffected
            if s_up.surface_type != SurfaceType::Internal {
                new_surfaces.push(s_up); // do not modify them
                continue; // continue to the next surface
            }
            // Identify stInternal polygons that overlap with the bridging polygons on the layer underneath.
            let p_up = s_up.expolygon.to_polygons();
            let mut overlap = intersection_ex_safety(p_up.as_slice(), polygons_bridge.as_slice());
            // Filter out the resulting candidate bridges based on size. First perform a shrink operation...
            // ...followed by an expand operation to bring them back to the original size (positive offset)
            overlap = offset_ex(shrink_ex(overlap.as_slice(), offset_distance).as_slice(), offset_distance);

            // Now subtract the filtered new bridge layer from the remaining internal surfaces to create the new internal surface
            let remainder = diff_ex_safety(p_up.as_slice(), overlap.as_slice());

            // Remainder stays as stInternal
            surfaces_append(&mut new_surfaces, union_safety_offset_ex(remainder.as_slice()), SurfaceType::Internal);
            // Overlap portion becomes the new polygon type - stInternalAfterExternalBridge
            surfaces_append(&mut new_surfaces, union_safety_offset_ex(overlap.as_slice()), SurfaceType::InternalAfterExternalBridge);
        }
        *top_surfs = new_surfaces;
    }
    Ok(())
}

/// PrintObject.cpp:1668-1754 `process_external_surfaces()`.
///
/// FIDELITY-NOTE: the C++ first collects for each layer the areas covered by the sparse infill of the layer below and
/// hands them to `LayerRegion::process_external_surfaces`, whose body in use does not read them. They are not computed
/// here.
fn process_external_surfaces_of_object(this: &mut PrintObject) -> Result<()> {
    if crate::pin_e8f1aa0!("EXTERNAL_SURFACES") {
        let layers = this.layers();
        let below = PrintObject::parallel_for(layers.len(), |layer_idx| {
            Ok(LowerLayer {
                lslices: to_polygons(&layers[layer_idx].lslices),
                sparse_infill_max_void_area: get_sparse_infill_max_void_area(&layers[layer_idx])?,
            })
        })?;
        for region_id in 0..this.num_printing_regions() {
            this.parallel_for_layers(|layer_idx, layer| {
                let height = layer.height;
                let lower_layer = layer_idx.checked_sub(1).map(|lower| &below[lower]);
                process_external_surfaces_by_offset(&mut layer.regions_mut()[region_id], height, lower_layer)
            })?;
            throw_if_canceled(this)?;
        }
        return Ok(());
    }
    for region_id in 0..this.num_printing_regions() {
        this.parallel_for_layers(|_, layer| {
            let height = layer.height;
            process_external_surfaces(&mut layer.regions_mut()[region_id], height)
        })?;
        throw_if_canceled(this)?;
    }
    Ok(())
}

/// PrintObject.cpp:1762-1770 `struct DiscoverVerticalShellsCacheEntry`
#[derive(Default)]
pub struct DiscoverVerticalShellsCacheEntry {
    // Collected polygons, offsetted
    pub top_surfaces: Polygons,
    pub bottom_surfaces: Polygons,
    pub holes: Polygons,
}

const SURFACES_BOTTOM: [SurfaceType; 2] = [SurfaceType::Bottom, SurfaceType::BottomBridge];

/// The internal fill surfaces `discover_vertical_shells` gives a region in place of those it has.
pub struct NewInternalSurfaces {
    pub internal: ExPolygons,
    pub internal_void: ExPolygons,
    pub internal_solid: ExPolygons,
}

/// The surfaces that the caches of all layers give one region (the last number) of one layer (the first number), none when
/// its own stay. OrcaSlicer has its own.
pub type VerticalShellOfLayer = fn(&[Layer], &[DiscoverVerticalShellsCacheEntry], usize, usize) -> Result<Option<NewInternalSurfaces>>;

/// PrintObject.cpp:1756-2196 `discover_vertical_shells()`
pub fn discover_vertical_shells(this: &mut PrintObject, vertical_shell_of_layer: VerticalShellOfLayer) -> Result<()> {
    let spiral_mode = this.print_config.engine_options.get().boolean("spiral_mode");
    let num_layers = num_layers(this, spiral_mode);
    let mut cache_top_botom_regions: Vec<DiscoverVerticalShellsCacheEntry> = Vec::new();
    cache_top_botom_regions.resize_with(num_layers, Default::default);
    let top_bottom_surfaces_all_regions =
        this.num_printing_regions() > 1 && !this.config.engine_options.get().boolean("interface_shells");
    // BBS: FIXME: the previous 0.15 seems to lead to overlap. ORCA.
    const TOP_BOTTOM_EXPANSION_COEFF: f32 = 0.05;
    let evst_all =
        |this: &PrintObject, region_id: usize| printing_region_config(this, region_id).int("ensure_vertical_shell_thickness") == EVST_ALL;

    if top_bottom_surfaces_all_regions {
        // This is a multi-material print and interface_shells are disabled, meaning that the vertical shell thickness
        // is calculated over all materials.
        // Is the "ensure vertical wall thickness" applicable to any region?
        let has_extra_layers = (0..this.num_printing_regions()).any(|region_id| evst_all(this, region_id));
        if !has_extra_layers {
            // The "ensure vertical wall thickness" feature is not applicable to any of the regions. Quit.
            return Ok(());
        }
        let layers = &this.layers;
        let num_regions = this.num_printing_regions();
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
                // Calculate the maximum perimeter offset as if the slice was extruded with a single extruder only.
                // First find the maxium number of perimeters per region slice.
                let mut perimeters = layerm.slices.surfaces.iter().map(|s| s.extra_perimeters as u32).max().unwrap_or(0);
                perimeters = perimeters.wrapping_add(layerm.region().config().engine_options.get().int("wall_loops") as u32);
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
        if !evst_all(this, region_id) {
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
        let new_surfaces = PrintObject::parallel_for(num_layers, |idx_layer| vertical_shell_of_layer(layers, cache, idx_layer, region_id))?;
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

/// The first half of the parallel loop over the layers of `discover_vertical_shells`, PrintObject.cpp:1912-2018: the shell
/// that the top and bottom surfaces of the layers above and below make on this one, and what is a hole on all of them.
pub fn accumulate_shell(layers: &[Layer], cache_top_botom_regions: &[DiscoverVerticalShellsCacheEntry], idx_layer: usize, region_id: usize) -> Result<(Polygons, Polygons)> {
    let layer = &layers[idx_layer];
    let region_config = layer.regions()[region_id].region().config().engine_options.get();
    // Find a union of perimeters below / above this surface to guarantee a minimum shell thickness.
    let mut shell = Polygons::new();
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

    let n_top_layers = region_config.int("top_shell_layers");
    if n_top_layers > 0 {
        // Gather top regions projected to this layer.
        let top_shell_thickness = region_config.float("top_shell_thickness");
        let print_z = layer.print_z;
        let mut i = idx_layer + 1;
        let itop = idx_layer as i64 + n_top_layers as i64;
        let mut at_least_one_top_projected = false;
        while i < cache_top_botom_regions.len() && ((i as i64) < itop || layers[i].print_z - print_z < top_shell_thickness - EPSILON) {
            at_least_one_top_projected = true;
            let cache = &cache_top_botom_regions[i];
            combine_holes(&mut holes, &cache.holes);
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
    let n_bottom_layers = region_config.int("bottom_shell_layers");
    if n_bottom_layers > 0 {
        // Gather bottom regions projected to this layer.
        let bottom_shell_thickness = region_config.float("bottom_shell_thickness");
        let bottom_z = layer.bottom_z();
        let mut i = idx_layer as i64 - 1;
        let ibottom = idx_layer as i64 - n_bottom_layers as i64;
        let mut at_least_one_bottom_projected = false;
        while i >= 0 && (i > ibottom || bottom_z - layers[i as usize].bottom_z() < bottom_shell_thickness - EPSILON) {
            at_least_one_bottom_projected = true;
            let cache = &cache_top_botom_regions[i as usize];
            combine_holes(&mut holes, &cache.holes);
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

    Ok((shell, holes))
}

/// The body of the parallel loop over the layers of `discover_vertical_shells`, PrintObject.cpp:1877-2174: the surfaces of
/// one region of one layer that take the place of its internal ones, none when they stay.
fn vertical_shell_of_layer(
    layers: &[Layer],
    cache_top_botom_regions: &[DiscoverVerticalShellsCacheEntry],
    idx_layer: usize,
    region_id: usize,
) -> Result<Option<NewInternalSurfaces>> {
    let layerm = &layers[idx_layer].regions()[region_id];
    let min_perimeter_infill_spacing = flow(&layers[idx_layer], region_id, FlowRole::SolidInfill)?.scaled_spacing() as f32 * 1.05;
    let (mut shell, holes) = accumulate_shell(layers, cache_top_botom_regions, idx_layer, region_id)?;

    // Trim the shells region by the internal & internal void surfaces.
    let polygons_internal = surfaces_to_polygons(layerm.fill_surfaces.filter_by_types(&[
        SurfaceType::Internal,
        SurfaceType::InternalVoid,
        SurfaceType::InternalSolid,
    ]));
    shell = shell.as_slice().intersection(polygons_internal.as_slice(), ApplySafetyOffset::Yes);
    shell.extend(diff(polygons_internal.as_slice(), holes.as_slice()));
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
        let internal_volume = closing(polygons_internal.as_slice(), scaled_epsilon() as f32);

        // The regularization operation may cause scattered tiny drops on the smooth parts of the model, filter them out
        // If the region checks both following conditions, it is removed:
        //   1. the area is very small,
        //      OR the area is quite small and it is fully wrapped in model (not visible)
        //      the in-model condition is there due to small sloping surfaces, e.g. top of the hull of the benchy
        //   2. the area does not fully cover an internal polygon
        //         This is there mainly for a very thin parts, where the solid layers would be missing if the part area is quite small
        let area_1_5 = (min_perimeter_infill_spacing * ((1.5 / SCALING_FACTOR) as i64) as f32) as f64;
        let area_8 = (min_perimeter_infill_spacing * ((8.0 / SCALING_FACTOR) as i64) as f32) as f64;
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

/// `std::stoi`: leading white space, a sign, then the digits up to the first other character. None where it throws.
fn stoi(s: &str) -> Option<i32> {
    let s = s.trim_start_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']);
    let digits = s.strip_prefix(['+', '-']).unwrap_or(s);
    let end = digits.find(|c: char| !c.is_ascii_digit()).unwrap_or(digits.len());
    let number = digits[..end].parse::<i64>().ok()?;
    i32::try_from(if s.starts_with('-') { -number } else { number }).ok()
}

/// utils.cpp:1768-1850 `check_layer_id_pattern()`. Pattern strings:
/// 1. "5#1": insert 1 solid layer every 5 layers. This can be simplified to "5".
/// 2. "1,7,9": explicitly insert a solid layer at the layers 1, 7, 9.
pub fn check_layer_id_pattern(pattern: &str, layer_id: i32) -> bool {
    if pattern.is_empty() || layer_id < 0 {
        return false;
    }

    // layer_id is 0-based, so we need to add 1 to make it 1-based
    let layer_id = layer_id + 1;

    // Remove whitespace and surrounding quotes.
    let p: String = pattern.chars().filter(|c| !matches!(c, ' ' | '\t' | '\n' | '\r')).collect();
    let p = p.strip_prefix(['"', '\'']).unwrap_or(&p);
    let p = p.strip_suffix(['"', '\'']).unwrap_or(p);
    if p.is_empty() {
        return false;
    }

    // Explicit list form: "1,7,9" or with counts per entry: "5,9#2,18"
    if p.contains(',') {
        for token in p.split(',').filter(|token| !token.is_empty()) {
            // Invalid tokens are ignored.
            match token.split_once('#') {
                None => {
                    if stoi(token) == Some(layer_id) {
                        return true;
                    }
                }
                Some((base_layer, count_str)) => {
                    let Some(base_layer) = stoi(base_layer) else { continue };
                    let Some(local_count) = (if count_str.is_empty() { Some(1) } else { stoi(count_str) }) else { continue };
                    if base_layer > 0 && local_count > 0 && layer_id >= base_layer && layer_id < base_layer.saturating_add(local_count) {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    // Interval form: "N#K" or simplified "N" (equals to N#1)
    let (interval, count) = match p.split_once('#') {
        None => (stoi(p), Some(1)),
        Some((interval, count_str)) => (stoi(interval), if count_str.is_empty() { Some(1) } else { stoi(count_str) }),
    };
    let (Some(interval), Some(count)) = (interval, count) else { return false };
    if interval <= 0 || count <= 0 {
        return false;
    }

    // Layers are 1-based. Match layers interval, interval+1, ..., interval+count-1, then repeat every interval.
    if layer_id < interval {
        return false;
    }
    layer_id % interval < count
}

/// PrintObject.cpp:4104-4311 `discover_horizontal_shells()`
pub fn discover_horizontal_shells(this: &mut PrintObject) -> Result<()> {
    for region_id in 0..this.num_printing_regions() {
        for i in 0..this.layers.len() {
            throw_if_canceled(this)?;
            let region_options = this.layers[i].regions()[region_id].region().config().engine_options.clone();
            let region_config = region_options.get();

            let extra_solid_infills = region_config.string("extra_solid_infills");
            if !extra_solid_infills.is_empty() && check_layer_id_pattern(extra_solid_infills, i as i32) {
                // Insert a solid internal layer. Mark stInternal surfaces as stInternalSolid.
                for surface in &mut this.layers[i].regions_mut()[region_id].fill_surfaces.surfaces {
                    if surface.surface_type == SurfaceType::Internal {
                        surface.surface_type = SurfaceType::InternalSolid;
                    }
                }
            }

            // If ensure_vertical_shell_thickness, then the rest has already been performed by discover_vertical_shells().
            let ensure_vertical_shell_thickness = region_config.int("ensure_vertical_shell_thickness");
            if ensure_vertical_shell_thickness == EVST_ALL {
                continue;
            }

            for surface_type in [SurfaceType::Top, SurfaceType::Bottom, SurfaceType::BottomBridge] {
                horizontal_shells_of_type(this, region_id, i, surface_type, region_config, ensure_vertical_shell_thickness)?;
            }
        }
    }
    Ok(())
}

/// The body of the loop over the surface types of `discover_horizontal_shells`, PrintObject.cpp:4130-4297.
fn horizontal_shells_of_type(
    this: &mut PrintObject,
    region_id: usize,
    i: usize,
    surface_type: SurfaceType,
    region_config: &DynamicPrintConfig,
    ensure_vertical_shell_thickness: i32,
) -> Result<()> {
    let is_top = surface_type == SurfaceType::Top;
    let num_solid_layers = region_config.int(if is_top { "top_shell_layers" } else { "bottom_shell_layers" });
    if num_solid_layers == 0 {
        return Ok(());
    }
    let shell_thickness = region_config.float(if is_top { "top_shell_thickness" } else { "bottom_shell_thickness" });
    let sparse_infill_density = region_config.float("sparse_infill_density");
    let print_z = this.layers[i].print_z;
    let bottom_z = this.layers[i].bottom_z();
    // Find slices of current type for current layer.
    // Use slices instead of fill_surfaces, because they also include the perimeter area,
    // which needs to be propagated in shells; we need to grow slices like we did for
    // fill_surfaces though. Using both ungrown slices and grown fill_surfaces will
    // not work in some situations, as there won't be any grown region in the perimeter
    // area (this was seen in a model where the top layer had one extra perimeter, thus
    // its fill_surfaces were thinner than the lower layer's infill), however it's the best
    // solution so far. Growing the external slices by EXTERNAL_INFILL_MARGIN will put
    // too much solid infill inside nearly-vertical slopes.

    // Surfaces including the area of perimeters. Everything, that is visible from the top / bottom
    // (not covered by a layer above / below).
    // This does not contain the areas covered by perimeters!
    let layerm = &this.layers[i].regions()[region_id];
    let mut solid = surfaces_to_polygons(layerm.slices.surfaces.iter().filter(|s| s.surface_type == surface_type));
    // Infill areas (slices without the perimeters).
    solid.extend(surfaces_to_polygons(layerm.fill_surfaces.surfaces.iter().filter(|s| s.surface_type == surface_type)));
    if solid.is_empty() {
        return Ok(());
    }
    let solid_infill_width = flow(&this.layers[i], region_id, FlowRole::SolidInfill)?.scaled_width();

    // Scatter top / bottom regions to other layers. Scattering process is inherently serial, it is difficult to parallelize without locking.
    let i = i as i64;
    let mut next = if is_top { i - 1 } else { i + 1 };
    loop {
        let n = next;
        let goes_on = if is_top {
            n >= 0 && (i - n < num_solid_layers as i64 || print_z - this.layers[n as usize].print_z < shell_thickness - EPSILON)
        } else {
            n < this.layers.len() as i64
                && (n - i < num_solid_layers as i64 || this.layers[n as usize].bottom_z() - bottom_z < shell_thickness - EPSILON)
        };
        if !goes_on {
            return Ok(());
        }
        next = if is_top { n - 1 } else { n + 1 };

        // Reference to the lower layer of a TOP surface, or an upper layer of a BOTTOM surface.
        let n = n as usize;
        let neighbor_layerm = &this.layers[n].regions()[region_id];

        // find intersection between neighbor and current layer's surfaces
        // intersections have contours and holes
        // we update $solid so that we limit the next neighbor layer to the areas that were
        // found on this one - in other words, solid shells on one layer (for a given external surface)
        // are always a subset of the shells found on the previous shell layer
        // this approach allows for DWIM in hollow sloping vases, where we want bottom
        // shells to be generated in the base but not in the walls (where there are many
        // narrow bottom surfaces): reassigning $solid will consider the 'shadow' of the
        // upper perimeter as an obstacle and shell will not be propagated to more upper layers
        //FIXME How does it work for stInternalBRIDGE? This is set for sparse infill. Likely this does not work.
        let mut new_internal_solid;
        {
            let internal = surfaces_to_polygons(
                neighbor_layerm
                    .fill_surfaces
                    .surfaces
                    .iter()
                    .filter(|s| matches!(s.surface_type, SurfaceType::Internal | SurfaceType::InternalSolid)),
            );
            new_internal_solid = solid.as_slice().intersection(internal.as_slice(), ApplySafetyOffset::Yes);
        }
        if new_internal_solid.is_empty() {
            // No internal solid needed on this layer. In order to decide whether to continue
            // searching on the next neighbor (thus enforcing the configured number of solid
            // layers, use different strategies according to configured infill density:

            // Orca: Also use the same strategy if the user has selected to further reduce
            // the amount of solid infill on walls.
            if sparse_infill_density == 0.
                || ensure_vertical_shell_thickness == EVST_CRITICAL_ONLY
                || ensure_vertical_shell_thickness == EVST_NONE
            {
                // If user expects the object to be void (for example a hollow sloping vase),
                // don't continue the search. In this case, we only generate the external solid
                // shell if the object would otherwise show a hole (gap between perimeters of
                // the two layers), and internal solid shells are a subset of the shells found
                // on each previous layer.
                return Ok(());
            }
            // If we have internal infill, we can generate internal solid shells freely.
            continue;
        }

        let factor = if sparse_infill_density == 0. {
            1f32
        } else if ensure_vertical_shell_thickness == EVST_NONE {
            0.5
        } else if ensure_vertical_shell_thickness == EVST_CRITICAL_ONLY {
            0.2
        } else {
            0.
        };
        if factor > 0. {
            // if we're printing a hollow object we discard any solid shell thinner
            // than a perimeter width, since it's probably just crossing a sloping wall
            // and it's not wanted in a hollow print even if it would make sense when
            // obeying the solid shell count option strictly (DWIM!)

            // Orca: Also use the same strategy if the user has selected to reduce
            // the amount of solid infill on walls. However reduce the margin to 20% overhang
            // as we want to generate infill on sloped vertical surfaces but still keep a small amount of
            // filtering. This is an arbitrary value to make this option safe
            // by ensuring that top surfaces, especially slanted ones dont go **completely** unsupported
            // especially when using single perimeter top layers.
            let margin = flow(&this.layers[n], region_id, FlowRole::ExternalPerimeter)?.scaled_width() as f32 * factor;
            let too_narrow = diff(
                new_internal_solid.as_slice(),
                new_internal_solid.as_slice().opening((margin, margin + CLIPPER_SAFETY_OFFSET), JoinType::jtMiter, 5.).as_slice(),
            );
            // Trim the regularized region by the original region.
            if !too_narrow.is_empty() {
                solid = diff(new_internal_solid.as_slice(), too_narrow.as_slice());
                new_internal_solid = solid.clone();
            }
        }

        // make sure the new internal solid is wide enough, as it might get collapsed
        // when spacing is added in Fill.pm
        {
            //FIXME Vojtech: Disable this and you will be sorry.
            let margin = (if ensure_vertical_shell_thickness != EVST_NONE { 3f32 } else { 1. }) * solid_infill_width as f32; // require at least this size
            // we use a higher miterLimit here to handle areas with acute angles
            // in those cases, the default miterLimit would cut the corner and we'd
            // get a triangle in $too_narrow; if we grow it below then the shell
            // would have a different shape from the external surface and we'd still
            // have the same angle, so the next shell would be grown even more and so on.
            let too_narrow = diff(
                new_internal_solid.as_slice(),
                new_internal_solid.as_slice().opening((margin, margin + CLIPPER_SAFETY_OFFSET), JoinType::jtMiter, 5.).as_slice(),
            );
            if !too_narrow.is_empty() {
                // grow the collapsing parts and add the extra area to  the neighbor layer
                // as well as to our original surfaces so that we support this
                // additional area in the next shell too
                // make sure our grown surfaces don't exceed the fill area
                let internal = surfaces_to_polygons(
                    this.layers[n].regions()[region_id].fill_surfaces.surfaces.iter().filter(|s| s.is_internal() && !s.is_bridge()),
                );
                // Discard bridges as they are grown for anchoring and we can't
                // remove such anchors. (This may happen when a bridge is being
                // anchored onto a wall where little space remains after the bridge
                // is grown, and that little space is an internal solid shell so
                // it triggers this too_narrow logic.)
                new_internal_solid.extend(intersection(expand(too_narrow.as_slice(), margin).as_slice(), internal.as_slice()));
            }
        }

        // internal-solid are the union of the existing internal-solid surfaces
        // and new ones
        let neighbor_layerm = &mut this.layers[n].regions_mut()[region_id];
        let mut backup = std::mem::take(&mut neighbor_layerm.fill_surfaces);
        new_internal_solid.extend(surfaces_to_polygons(backup.filter_by_type(SurfaceType::InternalSolid)));
        let internal_solid = union_ex_polygons(&new_internal_solid);
        // subtract intersections from layer surfaces to get resulting internal surfaces
        let mut polygons_internal = to_polygons(&internal_solid);
        // assign new internal-solid surfaces to layer
        neighbor_layerm.fill_surfaces.set(internal_solid, SurfaceType::InternalSolid);
        let internal = diff_ex_safety(backup.filter_by_type(SurfaceType::Internal).as_slice(), polygons_internal.as_slice());
        // assign resulting internal surfaces to layer
        polygons_internal.extend(to_polygons(&internal));
        neighbor_layerm.fill_surfaces.append(internal, SurfaceType::Internal);
        // assign top and bottom surfaces to layer
        backup.keep_types(&[SurfaceType::Top, SurfaceType::Bottom, SurfaceType::BottomBridge]);
        for group in backup.group() {
            neighbor_layerm.fill_surfaces.append_expolygons_templ(
                diff_ex(group.as_slice(), polygons_internal.as_slice()),
                // Use an existing surface as a template, it carries the bridge angle etc.
                group[0],
            );
        }
    }
}

/// PrintObject.cpp:4332-4334: the nozzle of the walls, the sparse infill or the solid infill, whichever is the smallest.
fn max_combined_height(this: &PrintObject, region: &DynamicPrintConfig) -> f64 {
    let print_config = this.print_config.engine_options.get();
    let nozzle_of = |key: &str| print_config.float_at("nozzle_diameter", region.int(key).wrapping_sub(1) as usize);
    let nozzle_diameter = nozzle_of("wall_filament");
    nozzle_diameter.min(nozzle_of("sparse_infill_filament")).min(nozzle_of("solid_infill_filament"))
}

/// PrintObject.cpp:4315-4436 `combine_infill()`: combine fill surfaces across layers to honor the "infill every N layers"
/// option. Idempotence of this method is guaranteed by the fact that we don't remove things from fill_surfaces but we
/// only turn them into VOID surfaces, thus preserving the boundaries.
/// `max_combined_height` is the smallest of the nozzles that print the region.
pub fn combine_infill(this: &mut PrintObject, max_combined_height: fn(&PrintObject, &DynamicPrintConfig) -> f64) -> Result<()> {
    // Work on each region separately.
    for region_id in 0..this.num_printing_regions() {
        let region = printing_region_config(this, region_id);
        //BBS
        let enable_combine_infill = region.boolean("infill_combination");
        let sparse_infill_density = region.float("sparse_infill_density");
        if !enable_combine_infill || sparse_infill_density == 0. {
            continue;
        }

        // Support internal solid infill when sparse_infill_density is 100%
        let use_solid_infill = (sparse_infill_density - 100.).abs() < EPSILON;
        let surface_type = if use_solid_infill { SurfaceType::InternalSolid } else { SurfaceType::Internal };
        let infill_pattern =
            InfillPattern::from_int(region.int(if use_solid_infill { "internal_solid_infill_pattern" } else { "sparse_infill_pattern" }));

        // Limit the number of combined layers to the maximum height allowed by this regions' nozzle.
        //FIXME limit the layer height to max_layer_height
        let mut nozzle_diameter = max_combined_height(this, region);

        //Orca: Limit combination of infill to up to infill_combination_max_layer_height
        let infill_combination_max_layer_height =
            region.float_or_percent("infill_combination_max_layer_height").get_abs_value(nozzle_diameter);
        if infill_combination_max_layer_height > 0. {
            nozzle_diameter = infill_combination_max_layer_height.min(nozzle_diameter);
        }

        // define the combinations
        let mut combine = vec![0usize; this.layers.len()];
        {
            let mut current_height = 0.;
            let mut num_layers = 0;
            for (layer_idx, layer) in this.layers.iter().enumerate() {
                if layer.id() == 0 {
                    // Skip first print layer (which may not be first layer in array because of raft).
                    continue;
                }
                // Check whether the combination of this layer with the lower layers' buffer
                // would exceed max layer height or max combined layer count.
                // BBS: automatically calculate how many layers should be combined
                if current_height + layer.height >= nozzle_diameter + EPSILON {
                    // Append combination to lower layer.
                    combine[layer_idx - 1] = num_layers;
                    current_height = 0.;
                    num_layers = 0;
                }
                current_height += layer.height;
                num_layers += 1;
            }

            // Append lower layers (if any) to uppermost layer.
            if let Some(last) = combine.last_mut() {
                *last = num_layers;
            }
        }

        // loop through layers to which we have assigned layers to combine
        for layer_idx in 0..this.layers.len() {
            throw_if_canceled(this)?;
            let num_layers = combine[layer_idx];
            if num_layers <= 1 {
                continue;
            }
            // Get all the LayerRegion objects to be combined.
            let layerms = layer_idx + 1 - num_layers..=layer_idx;
            // We need to perform a multi-layer intersection, so let's split it in pairs.
            // Initialize the intersection with the candidates of the lowest layer.
            let surfaces_of = |i: usize| this.layers[i].regions()[region_id].fill_surfaces.filter_by_type(surface_type);
            let mut intersection = surfaces_to_expolygons(surfaces_of(*layerms.start()));
            // Start looping from the second layer and intersect the current intersection with it.
            for i in layerms.clone().skip(1) {
                intersection = intersection_ex(surfaces_of(i).as_slice(), intersection.as_slice());
            }
            // `LayerRegion::infill_area_threshold()`, LayerRegion.cpp:1089-1093
            let ss = flow(&this.layers[*layerms.start()], region_id, FlowRole::SolidInfill)?.scaled_spacing() as f64;
            let area_threshold = ss * ss;
            if !intersection.is_empty() && area_threshold > 0. {
                intersection.retain(|expoly| !(expoly.area() <= area_threshold));
            }
            if intersection.is_empty() {
                continue;
            }
            // intersection now contains the regions that can be combined across the full amount of layers,
            // so let's remove those areas from all layers.
            let grown = matches!(
                infill_pattern,
                InfillPattern::Rectilinear
                    | InfillPattern::Monotonic
                    | InfillPattern::Grid
                    | InfillPattern::LateralLattice
                    | InfillPattern::Line
                    | InfillPattern::Honeycomb
                    | InfillPattern::LateralHoneycomb
            );
            let clearance_offset = 0.5f32.mul_add(
                flow(&this.layers[layer_idx], region_id, FlowRole::Perimeter)?.scaled_width() as f32,
                // Because fill areas for rectilinear and honeycomb are grown
                // later to overlap perimeters, we need to counteract that too.
                (if grown { 1.5f32 } else { 0.5 }) * flow(&this.layers[layer_idx], region_id, FlowRole::SolidInfill)?.scaled_width() as f32,
            );
            let intersection_with_clearance: Polygons = intersection.iter().flat_map(|expoly| offset(expoly, clearance_offset)).collect();
            let thickness: f64 = layerms.clone().fold(0., |sum, i| sum + this.layers[i].height);
            for i in layerms.clone() {
                let fill_surfaces = &mut this.layers[i].regions_mut()[region_id].fill_surfaces;
                let internal = surfaces_to_polygons(fill_surfaces.filter_by_type(surface_type));
                fill_surfaces.remove_type(surface_type);
                fill_surfaces.append(diff_ex(internal.as_slice(), intersection_with_clearance.as_slice()), surface_type);
                if i == layer_idx {
                    // Apply surfaces back with adjusted depth to the uppermost layer.
                    let mut templ = Surface::new(surface_type, ExPolygon::default());
                    templ.thickness = thickness;
                    templ.thickness_layers = num_layers;
                    fill_surfaces.append_expolygons_templ(intersection.clone(), &templ);
                } else {
                    // Save void surfaces.
                    fill_surfaces.append(
                        intersection_ex(internal.as_slice(), intersection_with_clearance.as_slice()),
                        SurfaceType::InternalVoid,
                    );
                }
            }
        }
    }
    Ok(())
}

/// Print.hpp:418-422 `bool PrintObject::has_brim() const`
pub fn has_brim(this: &pf::PrintObject, print: &pf::Print) -> bool {
    object_has_brim(this.config(), this.model_object(print))
}

/// [`has_brim`] of the object `object`, which has the options `config`: a painted brim counts when the object has brim
/// points, the ear brim counts by its width only.
pub fn object_has_brim(config: &DynamicPrintConfig, object: &ModelObject) -> bool {
    let brim_type = config.int("brim_type");
    ((brim_type != BrimType::BtNoBrim as i32 && config.float("brim_width") > 0.)
        || brim_type == BrimType::BtAutoBrim as i32
        || (brim_type == BrimType::BtPainted as i32 && !object.brim_points.is_empty()))
        && config.int("raft_layers") <= 0
}

/// PrintObject.cpp:3378-3397 `std::vector<unsigned int> PrintObject::object_extruders() const`: 0-based indices of extruders
/// used to print the object (without brim, support and other helper extrusions).
pub fn object_extruders(this: &pf::PrintObject, print: &pf::Print) -> Vec<u32> {
    let mut extruders = Vec::new();

    //Orca: Collect extruders from all regions.
    let print_has_brim = has_brim(this, print) || print.m_objects.iter().any(|object| has_brim(object, print));
    for region in this.all_regions() {
        collect_object_printing_extruders(print.config(), region.borrow().config(), print_has_brim, &mut extruders);
    }

    let mo = this.model_object(print);
    for mv in &mo.volumes {
        for extruder in volume_extruders(mv, mo) {
            debug_assert!(extruder > 0);
            extruders.push((extruder - 1) as u32);
        }
    }
    extruders.sort_unstable();
    extruders.dedup();
    extruders
}

/// PrintObject.cpp:3873-3981 `bool PrintObject::update_layer_height_profile(const ModelObject &model_object, const
/// SlicingParameters &slicing_parameters, std::vector<coordf_t> &layer_height_profile, const PrintObject *print_object)`
/// `print_object` is the object with its print; without one, only the settings of the model's object count.
pub fn update_layer_height_profile(
    model_object: &libslic3r::model::ModelObject,
    slicing_parameters: &libslic3r::slicing::SlicingParams,
    layer_height_profile: &mut Vec<f64>,
    print_object: Option<(&pf::Print, &pf::PrintObject)>,
) -> bool {
    let mut updated = false;
    let dithering_ranges = print_object.and_then(|(print, print_object)| mixed_layer_heights::layer_config_ranges(print, print_object, slicing_parameters));

    if layer_height_profile.is_empty() {
        *layer_height_profile = model_object.layer_height_profile.get();
        // The layer height returned is sampled with high density for the UI layer height painting
        // and smoothing tool to work.
        updated = true;
    }

    // Verify the layer_height_profile.
    if !layer_height_profile.is_empty()
        // Must not be of even length.
        && ((layer_height_profile.len() & 1) != 0
            // Last entry must be at the top of the object.
            || (layer_height_profile[layer_height_profile.len() - 2] - slicing_parameters.object_print_z_uncompensated_max + slicing_parameters.object_print_z_min).abs()
                > 1e-3)
    {
        layer_height_profile.clear();
    }

    // A differing first layer height must NOT force regeneration: doing so discards a valid
    // variable layer height profile (e.g. loaded from a 3MF) and replaces it with a fixed-height
    // profile. The first layer height is applied separately in generate_object_layers(), which
    // hard-codes the first layer, so the profile's first segment does not need to match it here.
    if layer_height_profile.is_empty() || dithering_ranges.is_some() {
        let ranges_to_use = dithering_ranges.as_ref().unwrap_or(&model_object.layer_config_ranges);
        *layer_height_profile = crate::slicing::layer_height_profile_from_ranges(slicing_parameters, ranges_to_use);
        // The layer height profile is already compressed.
        updated = true;
    }

    updated
}

/// `(fb - fa).cross(fc - fa).normalized()` of `Vec3f`, as Eigen 3.3.7 computes it: every coordinate of the cross product
/// is one fused expression, and the squares add as `x + (y + z)` (Redux.h, the unrolled sum without packets).
fn face_normal(fa: [f32; 3], fb: [f32; 3], fc: [f32; 3]) -> [f32; 3] {
    let u: [f32; 3] = std::array::from_fn(|i| fb[i] - fa[i]);
    let v: [f32; 3] = std::array::from_fn(|i| fc[i] - fa[i]);
    let n = [
        u[1].mul_add(v[2], -(u[2] * v[1])),
        u[2].mul_add(v[0], -(u[0] * v[2])),
        u[0].mul_add(v[1], -(u[1] * v[0])),
    ];
    let z = n[0] * n[0] + (n[1] * n[1] + n[2] * n[2]);
    if z > 0. {
        let norm = z.sqrt();
        n.map(|c| c / norm)
    } else {
        n
    }
}

/// TriangleMeshSlicer.cpp:2115-2144, the part of `slice_mesh_slabs` that fills `vertical_points`: the middle and the
/// normal of every face that is vertical in the frame of the slices (XY scaled, Z in millimetres).
fn append_vertical_points(mesh: &indexed_triangle_set, trafo: &[f64; 16], vertical_points: &mut Vec<([f32; 3], [f32; 3])>) {
    let vertices = transform_mesh_vertices_for_slicing(mesh, trafo);
    for tri in &mesh.indices {
        let [fa, fb, fc] = [tri[0], tri[1], tri[2]].map(|i| {
            let v = &vertices[i as usize];
            [v.x, v.y, v.z]
        });
        let [a, b, c] = [fa, fb, fc].map(|f| (f[0] as i64, f[1] as i64));
        // `cross2((b - a).cast<int64_t>(), (c - b).cast<int64_t>())`; the sign of the mirroring does not matter for 0.
        let d = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
        let degenerate = fa == fb || fa == fc || fb == fc;
        if d == 0 && !degenerate {
            vertical_points.push((std::array::from_fn(|i| (fa[i] + fb[i] + fc[i]) / 3.), face_normal(fa, fb, fc)));
        }
    }
}

/// `PrintObject::project_and_append_custom_facets`, which the supports call for the painted enforcers and blockers.
#[derive(Debug, Clone, Copy)]
pub struct PaintedSupports;

impl CustomFacetsProjector for PaintedSupports {
    /// PrintObject.cpp:4820-4853 `void PrintObject::project_and_append_custom_facets(bool seam, EnforcerBlockerType type,
    /// std::vector<Polygons>& out, std::vector<std::pair<Vec3f, Vec3f>>* vertical_points) const`
    ///
    /// Every caller passes `seam == false`: the branch for the painted seam (`project_triangles_to_slabs`) is not reached
    /// in the C++ either.
    fn project_and_append_custom_facets(
        &self,
        object: &pf::PrintObject,
        print: &pf::Print,
        seam: bool,
        type_: EnforcerBlockerType,
        out: &mut Vec<Polygons>,
        mut vertical_points: Option<&mut Vec<([f32; 3], [f32; 3])>>,
    ) {
        assert!(!seam, "project_and_append_custom_facets() is called for painted supports only");
        for mv in object.model_object(print).volumes.iter().filter(|mv| mv.is_model_part()) {
            let custom_facets = mv.supported_facets.get_facets_strict(mv.mesh(), type_);
            if custom_facets.indices.is_empty() {
                continue;
            }
            let trafo = eigen::transform_mul(&object.trafo_centered(), &mv.get_matrix(false, false, false, false));
            let trafo: [f64; 16] = std::array::from_fn(|i| trafo[(i / 4, i % 4)]);
            // Support blockers or enforcers. Project downward facing painted areas upwards to their respective slicing plane.
            if let Some(vertical_points) = vertical_points.as_deref_mut() {
                append_vertical_points(&custom_facets, &trafo, vertical_points);
            }
            let (_, projected) = slice_mesh_slabs_trafo(&custom_facets, &zs_from_layers(object.layers()), &trafo, false, true, &|| {});
            // Merge these projections with the output, layer by layer.
            if out.is_empty() {
                *out = projected;
            } else {
                for (out, projected) in out.iter_mut().zip(projected) {
                    out.extend(projected);
                }
            }
        }
    }
}
