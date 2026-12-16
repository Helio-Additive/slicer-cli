//! PrintObject.cpp:1931-2421 `detect_surfaces_type()`.

use crate::clipper_utils::{
    clip_near, diff_ex, diff_ex_by_piece, diff_ex_safety, intersection, intersection_ex, intersection_ex_by_piece, intersection_ex_safety, offset_ex,
    opening_ex, shrink_ex, to_polygons, union_ex, union_safety_offset_ex, ApplySafetyOffset,
};
use crate::layer_region::slices_to_fill_surfaces_clipped;
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::cpp::OffsetEx;
use libslic3r::flow::FlowRole;
use libslic3r::geometry::{ExPolygon, ExPolygons};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::surface::{Surface, SurfaceType, Surfaces};
use libslic3r::Result;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::{scale_, scaled_epsilon};
use libslic3r_snapmaker::perimeter_generator::union_ex_2;
use libslic3r_snapmaker::print_object::{
    flow, num_layers, surfaces_append, surfaces_to_expolygons, surfaces_to_polygons, throw_if_canceled, CHB_FILLED, EBL_APPLY_TO_ALL,
    EBL_EXTERNAL_BRIDGE_ONLY,
};

// PrintConfig.hpp:379-381 `enum SupportType`
const ST_NORMAL_AUTO: i32 = 0;
const ST_TREE_AUTO: i32 = 1;
// PrintConfig.hpp:93-97 `enum class TopSurfaceExpansionDirection`
const INWARD_AND_OUTWARD: i32 = 0;
const INWARD: i32 = 1;

/// PrintObject.cpp:1974-1988: whether the support bears the whole bottom of the overhangs, so that they need no bridges.
fn bottom_is_fully_supported(m_config: &DynamicPrintConfig) -> bool {
    // If we have soluble support material, don't bridge. The overhang will be squished against a soluble layer separating
    // the support from the print.
    // BBS: the above logic only applys for normal(auto) support. Complete logic:
    // 1. has support, top z distance=0 (soluble material), auto support
    // 2. for normal(auto), bridge_no_support is off
    // 3. for tree(auto), interface top layers=0, max bridge length=0, support_critical_regions_only=false (only in this way the bridge is fully supported)
    let has_support = m_config.boolean("enable_support") || m_config.int("enforce_support_layers") > 0;
    let zero_gap = has_support && m_config.float("support_top_z_distance") == 0.;
    match m_config.int("support_type") {
        ST_NORMAL_AUTO => zero_gap && !m_config.boolean("bridge_no_support"),
        ST_TREE_AUTO => {
            zero_gap
                && m_config.int("support_interface_top_layers") > 0
                && m_config.float("max_bridge_length") == 0.
                && !m_config.boolean("support_critical_regions_only")
        }
        _ => false,
    }
}

/// This function analyzes slices of a region (SurfaceCollection slices).
/// Each region slice (instance of Surface) is analyzed, whether it is supported or whether it is the top surface.
/// Initially all slices are of type stInternal.
/// Slices are compared against the top / bottom slices and regions and classified to the following groups:
/// stTop          - Part of a region, which is not covered by any upper layer. This surface will be filled with a top solid infill.
/// stBottomBridge - Part of a region, which is not fully supported, but it hangs in the air, or it hangs losely on a support or a raft.
/// stBottom       - Part of a region, which is not supported by the same region, but it is supported either by another region, or by a soluble interface layer.
/// stInternal     - Part of a region, which is supported by the same region type.
/// If a part of a region is of stBottom and stTop, the stBottom wins.
pub fn detect_surfaces_type(this: &mut PrintObject) -> Result<()> {
    // Interface shells: the intersecting parts are treated as self standing objects supporting each other.
    // Each of the objects will have a full number of top / bottom layers, even if these top / bottom layers
    // are completely hidden inside a collective body of intersecting parts.
    // This is useful if one of the parts is to be dissolved, or if it is transparent and the internal shells
    // should be visible.
    let spiral_mode = this.print_config.engine_options.get().boolean("spiral_mode");
    let m_config = this.config.engine_options.get();
    let interface_shells = !spiral_mode && m_config.boolean("interface_shells");
    let num_layers = num_layers(this, spiral_mode);
    let surface_type_bottom_other = if bottom_is_fully_supported(m_config) { SurfaceType::Bottom } else { SurfaceType::BottomBridge };
    let second_external_bridge = matches!(m_config.int("enable_extra_bridge_layer"), EBL_APPLY_TO_ALL | EBL_EXTERNAL_BRIDGE_ONLY);

    for region_id in 0..this.num_printing_regions() {
        // If interface shells are allowed, the region->surfaces cannot be overwritten as they may be used by other threads.
        // Here the result of the parallel loop is always cached.
        let count = if !spiral_mode {
            // In non-spiral vase mode, go over all layers.
            this.layers.len()
        } else if num_layers > 1 {
            // In spiral vase mode, reserve the last layer for the top surface if more than 1 layer is planned for the vase bottom.
            num_layers - 1
        } else {
            num_layers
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
        if second_external_bridge {
            second_external_bridge_layer(this, region_id)?;
        }
    }

    // ORCA: Interim workaround - for now the new stInternalAfterExternalBridge surfaace is re-classified
    // back to a bottom bridge. As a starting point, this improves bridging reliability as it extrudes
    // two external bridge layers.
    // Once all the regions have their second bridge layer, and before their slices are trimmed into fill surfaces below.
    if second_external_bridge {
        for layerm in this.layers.iter_mut().flat_map(Layer::regions_mut) {
            for s in layerm.slices.surfaces.iter_mut().filter(|s| s.surface_type == SurfaceType::InternalAfterExternalBridge) {
                s.surface_type = SurfaceType::BottomBridge;
            }
        }
    }

    // Fill in layerm->fill_surfaces by trimming the layerm->slices by the cummulative layerm->fill_surfaces.
    this.parallel_for_layers(|_, layer| {
        for layerm in layer.regions_mut() {
            slices_to_fill_surfaces_clipped(layerm);
        }
        Ok(())
    })?;
    throw_if_canceled(this)?;

    // Mark the object to have the region slices classified (typed, which also means they are split based on whether they are supported, bridging, top layers etc.)
    this.typed_slices = true;
    Ok(())
}

/// The body of the parallel loop of `detect_surfaces_type`, PrintObject.cpp:1973-2218: the typed slices of one region of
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
    let typed = |surface_type| {
        let mut surfaces = layerm.slices.surfaces.clone();
        for surface in &mut surfaces {
            surface.surface_type = surface_type;
        }
        surfaces
    };

    // find top surfaces (difference between current surfaces
    // of current layer and upper one)
    let mut top = Surfaces::new();
    if let Some(upper_layer) = upper_layer {
        let upper_slices = if interface_shells {
            diff_ex_safety(layerm_slices_surfaces.as_slice(), upper_layer.regions()[region_id].slices.surfaces.as_slice())
        } else {
            diff_ex_by_piece(&layerm_slices_surfaces, &to_polygons(&upper_layer.lslices), ApplySafetyOffset::Yes)
        };
        surfaces_append(&mut top, opening_ex(upper_slices.as_slice(), offset), SurfaceType::Top);
    } else {
        // if no upper layer, all surfaces of this one are solid
        // we clone surfaces because we're going to clear the slices collection
        top = typed(SurfaceType::Top);
    }

    // Find bottom surfaces (difference between current surfaces of current layer and lower one).
    let mut bottom = Surfaces::new();
    if let Some(lower_layer) = lower_layer {
        // Any surface lying on the void is a true bottom bridge (an overhang)
        let overhangs = diff_ex_by_piece(&layerm_slices_surfaces, &to_polygons(&lower_layer.lslices), ApplySafetyOffset::Yes);
        surfaces_append(&mut bottom, opening_ex(overhangs.as_slice(), offset), surface_type_bottom_other);
        // if user requested internal shells, we need to identify surfaces
        // lying on other slices not belonging to this region
        if interface_shells {
            // non-bridging bottom surfaces: any part of this layer lying
            // on something else, excluding those lying on our own region
            let supported = intersection(layerm_slices_surfaces.as_slice(), lower_layer.lslices.as_slice());
            let on_others = diff_ex_safety(supported.as_slice(), lower_layer.regions()[region_id].slices.surfaces.as_slice());
            surfaces_append(&mut bottom, opening_ex(on_others.as_slice(), offset), SurfaceType::Bottom);
        }
    } else {
        // if no lower layer, all surfaces of this one are solid
        // we clone surfaces because we're going to clear the slices collection
        bottom = typed(SurfaceType::Bottom);
    }

    // now, if the object contained a thin membrane, we could have overlapping bottom
    // and top surfaces; let's do an intersection to discover them and consider them
    // as bottom surfaces (to allow for bridge detection)
    if !top.is_empty() && !bottom.is_empty() {
        let cracks = intersection_ex_by_piece(&surfaces_to_expolygons(&top), &surfaces_to_polygons(&bottom), ApplySafetyOffset::No);
        if !cracks.is_empty() {
            if lower_layer.is_some() {
                // Only detect small cracks for non-first layer, because first layer should always be bottom
                remove_small_cracks(&cracks, &mut bottom, (-external_width as f64 * 1.5) as f32);
            }
            let top_expolygons = surfaces_to_expolygons(&top);
            top.clear();
            surfaces_append(&mut top, diff_ex_by_piece(&top_expolygons, &surfaces_to_polygons(&bottom), ApplySafetyOffset::No), SurfaceType::Top);
        }
    }

    expand_top_surfaces(layer, layerm, region_id, &layerm_slices_surfaces, &mut top, &bottom)?;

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
        surfaces_append(&mut surfaces_out, diff_ex_by_piece(surfaces_prev_expolys, &topbottom, ApplySafetyOffset::No), SurfaceType::Internal);
    }

    surfaces_out.append(&mut top);
    surfaces_out.append(&mut bottom);
    Ok(surfaces_out)
}

/// PrintObject.cpp:2069-2110: the small cracks are left to the top surfaces and taken out of the bottom ones.
fn remove_small_cracks(cracks: &[ExPolygon], bottom: &mut Surfaces, small_crack_threshold: f32) {
    // Only the bottom surfaces near a crack can take part: one that contains it must contain its box,
    // and one whose box misses the grown crack is left unchanged by removing it. A layer cut through
    // a fine relief has thousands of both, which made this loop quadratic.
    for crack in cracks {
        if !offset_ex(crack, small_crack_threshold).is_empty() {
            continue;
        }
        // For small cracks, if it's part of a large bottom surface, then it should be added to bottom as well
        let crack_bbox = crack.contour.bounding_box();
        if bottom.iter().any(|s| {
            let se = &s.expolygon;
            se.contour.bounding_box().inflated(scaled_epsilon()).contains(&crack_bbox)
                && diff_ex_safety(crack, se).is_empty()
                && se.area() > crack.area() * 2.
                && !offset_ex(diff_ex(se, crack).as_slice(), small_crack_threshold).is_empty()
        }) {
            continue;
        }

        // Crack too small, leave it as part of the top surface, remove it from bottom surfaces
        let grown_crack = offset_ex(crack, -small_crack_threshold);
        let mut grown_bbox = libslic3r::geometry::BoundingBox::new();
        for expolygon in &grown_crack {
            grown_bbox.merge(&expolygon.contour.bounding_box());
        }
        let mut bot_tmp = Surfaces::new();
        for b in std::mem::take(bottom) {
            if b.expolygon.contour.bounding_box().overlap(&grown_bbox) {
                surfaces_append(&mut bot_tmp, diff_ex(&b.expolygon, grown_crack.as_slice()), b.surface_type);
            } else {
                bot_tmp.push(b);
            }
        }
        *bottom = bot_tmp;
    }
}

/// PrintObject.cpp:2117-2177, ORCA: grow the top surfaces by top_surface_expansion, so the top solid infill also covers the
/// material left by features rising from the middle of a top surface (filling the holes and
/// joining the tops, so the features rest on solid infill). Each connected island is grown and
/// clipped separately: growing one island's top across a gap into another - which may have no top
/// surface at all, leaving a partially filled layer - is never allowed. The original top is
/// unioned back in and bottom surfaces are never claimed, so this can only add area.
fn expand_top_surfaces(
    layer: &Layer,
    layerm: &LayerRegion,
    region_id: usize,
    layerm_slices_surfaces: &ExPolygons,
    top: &mut Surfaces,
    bottom: &Surfaces,
) -> Result<()> {
    let region_config = layerm.region().config().engine_options.get();
    let top_expansion = region_config.float("top_surface_expansion");
    // Nothing to expand without a top fill: a 0% top surface density leaves the top layer with
    // walls only, and zero top shell layers retypes it as internal in prepare_fill_surfaces().
    if !(top_expansion > 0. && region_config.int("top_shell_layers") > 0 && region_config.float("top_surface_density") > 0. && !top.is_empty()) {
        return Ok(());
    }
    let d = scale_(top_expansion);
    let t = union_ex(surfaces_to_expolygons(top.iter()).as_slice());
    // Walls are laid out on spacing, not width; and only_one_wall_top leaves a single wall over
    // a top surface, which is exactly the situation handled here.
    let wall_loops = region_config.int("wall_loops").min(if region_config.boolean("only_one_wall_top") { 1 } else { i32::MAX });
    let wall_band = if wall_loops <= 0 {
        0.
    } else {
        flow(layer, region_id, FlowRole::ExternalPerimeter)?.scaled_width() as f64
            + flow(layer, region_id, FlowRole::Perimeter)?.scaled_spacing() as f64 * f64::from(wall_loops - 1)
    };
    let margin = scale_(region_config.float("top_surface_expansion_margin"));
    // minimum real top to act on: ignore anything thinner than ~2 top-infill lines
    let min_top = flow(layer, region_id, FlowRole::TopSolidInfill)?.scaled_width() as f32;
    let direction = region_config.int("top_surface_expansion_direction");

    let mut grown = ExPolygons::new();
    for island in union_ex(layerm_slices_surfaces.as_slice()) {
        // The top infill only exists inside the perimeters, so seed and measure from the infill
        // region (the island minus the wall band), not the raw slice: a section whose exposed top
        // is just the walls themselves is then skipped instead of being flooded inward. Clip the
        // layer's tops to the island first, to keep the boolean ops proportional to the island.
        let near = clip_near(t.as_slice(), &island.contour.bounding_box().inflated(scaled_epsilon()));
        let infill_region = if wall_band > 0. { offset_ex(&island, -(wall_band as f32)) } else { vec![island] };
        let island_top = intersection_ex(near.as_slice(), infill_region.as_slice());
        if opening_ex(island_top.as_slice(), min_top).is_empty() {
            continue; // no real top infill in this section - never expand into it
        }

        // Grow, then keep only what the configured direction allows, using the top's own filled
        // outline (same outer edge, holes closed) to tell the two apart.
        let mut expanded = island_top.as_slice().offset_ex(d as f32, JoinType::jtMiter, 2.);
        if direction != INWARD_AND_OUTWARD {
            let outline: ExPolygons = island_top.iter().map(|ex| ExPolygon::new(ex.contour.clone())).collect();
            let outline = union_ex(outline.as_slice());
            expanded = if direction == INWARD {
                intersection_ex(expanded.as_slice(), outline.as_slice()) // only growth into the holes
            } else {
                diff_ex(expanded.as_slice(), diff_ex(outline.as_slice(), island_top.as_slice()).as_slice()) // only growth past the outer edge
            };
        }
        // hold the expansion clear of the walls by the configured margin
        let allowed = if margin > 0. { offset_ex(infill_region.as_slice(), -(margin as f32)) } else { infill_region };
        grown.extend(intersection_ex(expanded.as_slice(), allowed.as_slice()));
    }

    let new_top = diff_ex(union_ex_2(&t, &grown).as_slice(), surfaces_to_expolygons(bottom).as_slice());
    top.clear();
    surfaces_append(top, new_top, SurfaceType::Top);
    Ok(())
}

/// The second external bridge layer of `detect_surfaces_type`, PrintObject.cpp:2236-2365. The layers are gone over one
/// after the other: a layer reads only the bridges of the layer below, which this loop does not change.
fn second_external_bridge_layer(this: &mut PrintObject, region_id: usize) -> Result<()> {
    // Only iterate to the second-to-last layer, since we look at layer i+1.
    for i in 0..this.layers.len().saturating_sub(1) {
        // Step 1 + 2: the bridge polygons of the current source layer.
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

        // ORCA: Same-layer-top guard.
        // Collect every stTop polygon present at layer i+1 (this region) and expand it by the same `offset_distance` used by
        // the bridge filter. Any candidate second-bridge area that falls under this expanded mask will be subtracted out below.
        let same_layer_top = surfaces_to_expolygons(top_surfs.iter().filter(|s| s.surface_type == SurfaceType::Top));
        let same_layer_top_expanded =
            if same_layer_top.is_empty() { ExPolygons::new() } else { offset_ex(same_layer_top.as_slice(), offset_distance) };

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

            // ORCA: subtract the expanded same-layer stTop mask. Drops stInternal islands fully surrounded by
            // stTop at i+1 without affecting bridges that lie away from the top.
            if !same_layer_top_expanded.is_empty() && !overlap.is_empty() {
                overlap = diff_ex_safety(overlap.as_slice(), same_layer_top_expanded.as_slice());
            }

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
