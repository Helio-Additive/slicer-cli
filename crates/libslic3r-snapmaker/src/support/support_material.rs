//! Support/SupportMaterial.cpp: the normal supports. What Snapmaker Orca does as Bambu Studio is
//! `libslic3r::support::support_material`, whose `PrintObjectSupportMaterial` keeps the state of the generator.

use crate::config_access::ConfigAccess;
use crate::layer_region::{extruder_of, LayerPlace};
use crate::print_region::{self, bridging_height_avg};
use crate::support::support_common::{generate_interface_layers, generate_raft_base, generate_support_toolpaths};
use crate::support::support_parameters::SupportParameters;
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionRole};
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{ExPolygon, ExPolygons, Point, Polygons, Polylines};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::{PointRound, EPSILON};
use libslic3r::model::ModelVolumeType;
use libslic3r::print::faithful as pf;
use libslic3r::print_config::config_def::is_auto;
use libslic3r::print_config::enums::SupportType;
use libslic3r::slicing::SlicingParams as SlicingParameters;
use libslic3r::support::support_common::{cu, cu_expolygon, generate_support_layers, BBox, SupportFillFactory, NULL_LAYER};
use libslic3r::support::support_layer::{SupporLayerType, SupportGeneratorLayerStorage, SupportGeneratorLayersPtr};
use libslic3r::support::support_material::material::{
    add_overhang, area_thresh_well_supported, bbox_size, collect_bridging_perimeter_areas, collect_polylines, cx, fill_contact_layer, get_extents_expolygons,
    has_bridging_perimeters, length_thresh_well_supported, multipoint_distance_to, support_type_from_i32, sync_gap_with_object_layer, to_polygons,
    OverhangCluster, PrintObjectSupportMaterial, SlicesMarginCache, SupportAnnotations, G_CONFIG_SUPPORT_SHARP_TAILS, NO_OVERLAP_XY_GAP,
    SHARP_TAIL_MAX_SUPPORT_HEIGHT, SHARP_TAIL_XY_GAP, SSOP_JT, SSOP_ML,
};
use libslic3r::support::support_material::{merge_contact_layers, SUPPORT_MATERIAL_MARGIN};
use libslic3r::support::tree_support::CustomFacetsProjector;
use libslic3r::surface::SurfaceType;
use libslic3r::triangle_selector::EnforcerBlockerType;
use libslic3r::{Error, Result};
use cu::ApplySafetyOffset;
use std::collections::BTreeSet;

/// libslic3r.h `#define scale_(val) ((val) / SCALING_FACTOR)`
fn scale_(val: f64) -> f64 {
    val / crate::libslic3r::SCALING_FACTOR
}

/// libslic3r.h `#define unscale_(val) ((val) * SCALING_FACTOR)`
fn unscale_(val: f64) -> f64 {
    val * crate::libslic3r::SCALING_FACTOR
}

/// LayerRegion.cpp:102-110 `Flow LayerRegion::flow(FlowRole role) const`. `layer` is `m_layer`, `object` its object and
/// `print` the object's Print; the region of a LayerRegion is the printing region of its index.
pub fn layer_region_flow(object: &pf::PrintObject, print: &pf::Print, layer: &Layer, layerm: &LayerRegion, role: FlowRole) -> Result<Flow> {
    let region = object.printing_region(layerm.region_id());
    let region = region.borrow();
    let extruder = extruder_of(print.config(), region.config(), LayerPlace::of(layer), role).map_err(Error::InvalidInput)?;
    print_region::flow_with_extruder(print.config(), object.config(), region.config(), role, layer.height, layer.id() == 0, extruder)
        .map_err(Error::InvalidInput)
}

/// LayerRegion.cpp:141-159 `Flow LayerRegion::bridging_flow(FlowRole role, bool thick_bridge) const`
pub fn layer_region_bridging_flow(
    object: &pf::PrintObject,
    print: &pf::Print,
    layer: &Layer,
    layerm: &LayerRegion,
    role: FlowRole,
    thick_bridge: bool,
) -> Result<Flow> {
    let bridge_flow = {
        let region = object.printing_region(layerm.region_id());
        let region = region.borrow();
        if thick_bridge {
            // The old Slic3r way (different from all other slicers): Use rounded extrusions.
            // Get the configured nozzle_diameter for the extruder associated to the flow role requested.
            // Here this->extruder(role) - 1 may underflow to MAX_INT, but then the get_at() will follback to zero'th element, so everything is all right.
            // Applies default bridge spacing.
            let extruder = extruder_of(print.config(), region.config(), LayerPlace::of(layer), role).map_err(Error::InvalidInput)?;
            let nozzle_diameter = print.config().float_at("nozzle_diameter", extruder.wrapping_sub(1) as usize) as f32;
            return Ok(Flow::bridging_flow(((region.config().float("bridge_flow").sqrt() as f32) * nozzle_diameter) as f64, nozzle_diameter as f64));
        }
        region.config().float("bridge_flow")
    };
    // The same way as other slicers: Use normal extrusions. Apply bridge_flow while maintaining the original spacing.
    Ok(layer_region_flow(object, print, layer, layerm, role)?.with_flow_ratio(bridge_flow)?)
}

/// SupportMaterial.cpp:1150-1162
/// C++: `static bool has_bridging_fills(const ExtrusionEntityCollection &fills)`
pub fn has_bridging_fills(fills: &ExtrusionEntityCollection) -> bool {
    for ee in &fills.entities {
        // assert(ee->is_collection());
        if let ExtrusionEntityType::Collection(collection) = ee {
            for ee2 in &collection.entities {
                // assert(! ee2->is_collection()); assert(! ee2->is_loop());
                let role = match ee2 {
                    ExtrusionEntityType::Path(path) => path.role,
                    ExtrusionEntityType::MultiPath(multipath) => multipath.role(),
                    ExtrusionEntityType::Loop(loop_) => loop_.role(),
                    // ExtrusionEntityCollection.hpp `role()`: the role of its entities, erMixed when they differ.
                    ExtrusionEntityType::Collection(c) => c.role(),
                };
                if role == ExtrusionRole::BridgeInfill || role == ExtrusionRole::InternalBridgeInfill {
                    return true;
                }
            }
        }
    }
    false
}

/// SupportMaterial.cpp:1163-1172
/// C++: `static bool has_bridging_extrusions(const Layer &layer)`
pub fn has_bridging_extrusions(layer: &Layer) -> bool {
    for region in layer.regions() {
        if has_bridging_perimeters(&region.perimeters) {
            return true;
        }
        if region.fill_surfaces.has(SurfaceType::BottomBridge) && has_bridging_fills(&region.fills) {
            return true;
        }
    }
    false
}

/// SupportMaterial.cpp:1214-1295
/// C++: `static void remove_bridges_from_contacts(const PrintConfig &print_config, const Layer &lower_layer, const
/// Polygons &lower_layer_polygons, const LayerRegion &layerm, float fw, Polygons &contact_polygons)`
///
/// `layer` is `layerm.layer()`, `object` its object and `print` the object's Print.
#[allow(clippy::too_many_arguments)]
pub fn remove_bridges_from_contacts(
    object: &pf::PrintObject,
    print: &pf::Print,
    print_config: &pf::PrintConfig,
    lower_layer: &Layer,
    lower_layer_polygons: &Polygons,
    layer: &Layer,
    layerm: &LayerRegion,
    fw: f32,
    contact_polygons: &mut Polygons,
) -> Result<()> {
    // compute the area of bridging perimeters
    let mut bridges: Polygons = Vec::new();
    {
        // Surface supporting this layer, expanded by 0.5 * nozzle_diameter, as we consider this kind of overhang to be sufficiently supported.
        let wall_filament = {
            let region = object.printing_region(layerm.region_id());
            let region = region.borrow();
            region.config().int("wall_filament") as u32
        };
        let lower_grown_slices: Polygons = cu::expand(
            lower_layer_polygons,
            //FIXME to mimic the decision in the perimeter generator, we should use half the external perimeter width.
            0.5f32 * (scale_(print_config.float_at("nozzle_diameter", (wall_filament as i64 - 1) as usize)) as f32),
            SSOP_JT,
            SSOP_ML,
        );
        // Collect perimeters of this layer.
        //FIXME split_at_first_point() could split a bridge mid-way
        let mut perimeters: Polylines = Vec::new();
        collect_polylines(&layerm.perimeters.entities, &mut perimeters);
        let mut overhang_perimeters: Polylines = cu::diff_pl(&perimeters, &lower_grown_slices);

        // only consider straight overhangs
        // only consider overhangs having endpoints inside layer's slices
        // convert bridging polylines into polygons by inflating them with their thickness
        // since we're dealing with bridges, we can't assume width is larger than spacing,
        // so we take the largest value and also apply safety offset to be ensure no gaps
        // are left in between
        // BBS
        let object_config = object.config();
        let perimeter_bridge_flow = layer_region_bridging_flow(object, print, layer, layerm, FlowRole::Perimeter, object_config.boolean("thick_bridges"))?;
        //FIXME one may want to use a maximum of bridging flow width and normal flow width, as the perimeters are calculated using the normal flow
        // and then turned to bridging flow, thus their centerlines are derived from non-bridging flow and expanding them by a bridging flow
        // may not expand them to the edge of their respective islands.
        // const float w = float(0.5 * std::max(scaled_width(), scaled_spacing())) + scaled<float>(0.001);
        let w: f32 = (0.5 * perimeter_bridge_flow.scaled_width().max(perimeter_bridge_flow.scaled_spacing()) as f64) as f32 + scale_(0.001) as f32;
        for polyline in overhang_perimeters.iter_mut() {
            if polyline.is_straight() {
                // This is a bridge
                polyline.extend_start(fw as f64);
                polyline.extend_end(fw as f64);
                // Is the straight perimeter segment supported at both sides?
                let pts = [polyline.first_point(), polyline.last_point()];
                let mut supported = [false, false];
                let mut i = 0;
                while i < lower_layer.lslices.len() && !(supported[0] && supported[1]) {
                    for j in 0..2 {
                        // `lower_layer.lslices_bboxes[i].contains(pts[j])`
                        let b = &lower_layer.lslices_bboxes[i];
                        let in_bbox = pts[j].x >= b.min.x && pts[j].x <= b.max.x && pts[j].y >= b.min.y && pts[j].y <= b.max.y;
                        if !supported[j] && in_bbox && cu_expolygon::contains(&lower_layer.lslices[i], &pts[j], true) {
                            supported[j] = true;
                        }
                    }
                    i += 1;
                }
                if supported[0] && supported[1] {
                    // Offset a polyline into a thick line.
                    bridges.extend(cu::offset_polyline(polyline, w, cu::DEFAULT_LINE_JOIN_TYPE, cu::DEFAULT_LINE_MITER_LIMIT, cu::DEFAULT_END_TYPE));
                }
            }
        }
        bridges = cu::union_(&bridges);
    }
    // remove the entire bridges and only support the unsupported edges
    //FIXME the brided regions are already collected as layerm.bridged. Use it?
    for surface in &layerm.fill_surfaces.surfaces {
        // `surface.bridge_angle != -1`: an angle that is not set is -1 in the C++.
        if surface.surface_type == SurfaceType::BottomBridge && surface.bridge_angle.is_some_and(|a| a >= 0.) {
            libslic3r::geometry::polygons_append_expoly(&mut bridges, &surface.expolygon);
        }
    }
    //FIXME add the gap filled areas. Extrude the gaps with a bridge flow?
    // Remove the unsupported ends of the bridges from the bridged areas.
    //FIXME add supports at regular intervals to support long bridges!
    bridges = cu::diff(
        &bridges,
        // Offset unsupported edges into polygons.
        &cu::offset_polylines(&layerm.unsupported_bridge_edges, scale_(SUPPORT_MATERIAL_MARGIN) as f32, SSOP_JT, SSOP_ML, cu::DEFAULT_END_TYPE),
        ApplySafetyOffset::No,
    );
    // Remove bridged areas from the supported areas.
    *contact_polygons = cu::diff(contact_polygons, &bridges, ApplySafetyOffset::Yes);
    Ok(())
}

/// SupportMaterial.cpp:1327-1347 `SupportAnnotations(const PrintObject &object, const std::vector<Polygons>
/// &buildplate_covered)`
///
/// `projector` is `PrintObject::project_and_append_custom_facets`; without one the object counts as not painted.
pub fn support_annotations<'a>(
    object: &pf::PrintObject,
    print: &pf::Print,
    buildplate_covered: &'a [Polygons],
    projector: Option<&dyn CustomFacetsProjector>,
) -> Result<SupportAnnotations<'a>> {
    let mut this = SupportAnnotations::new(object, print, buildplate_covered, projector)?;
    // Expand the blocker a bit. Custom blockers produce strips
    // spanning just the projection between the two slices.
    // Subtracting them as they are may leave unwanted narrow
    // residues of diff_polygons that would then be supported.
    for blocker in &mut this.blockers_layers {
        if !blocker.is_empty() {
            *blocker = cu::expand(&cu::union_(blocker), (1000. * scale_(EPSILON)) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT);
        }
    }
    Ok(this)
}

/// SupportMaterial.cpp:1369-1547
/// C++: `static inline ExPolygons detect_overhangs(const Layer &layer, const size_t layer_id, Polygons
/// &lower_layer_polygons, const PrintConfig &print_config, const PrintObjectConfig &object_config,
/// SupportAnnotations &annotations, const double gap_xy)`
///
/// `sharp_tails`, `sharp_tails_height` and `cantilevers` are the mutable members of `layer` the function
/// writes (Layer.hpp:172-174); `object` and `print` are what the layer reaches through its pointers.
#[allow(clippy::too_many_arguments)]
pub fn detect_overhangs(
    object: &pf::PrintObject,
    print: &pf::Print,
    layer: &Layer,
    layer_id: usize,
    lower_layer_polygons: &Polygons,
    print_config: &pf::PrintConfig,
    object_config: &pf::PrintObjectConfig,
    annotations: &SupportAnnotations,
    _gap_xy: f64,
    sharp_tails: &mut ExPolygons,
    sharp_tails_height: &mut Vec<f32>,
    cantilevers: &mut ExPolygons,
) -> Result<ExPolygons> {
    // Snug overhang polygons.
    let mut overhang_polygons: Polygons = Vec::new();

    // BBS.
    let auto_normal_support = object_config.int("support_type") == SupportType::StNormalAuto as i32;
    let buildplate_only = !annotations.buildplate_covered.is_empty();
    // If user specified a custom angle threshold, convert it to radians.
    // Zero means automatic overhang detection.
    // +1 makes the threshold inclusive
    let support_threshold_angle = object_config.int("support_threshold_angle");
    let mut thresh_angle: f64 = if support_threshold_angle > 0 { (support_threshold_angle + 1) as f64 } else { 0. };
    thresh_angle = thresh_angle.min(89.); // BBS should be smaller than 90
    // Geometry.hpp:295 `deg2rad(angle)`: `T(PI) * angle / T(180.0)`
    let threshold_rad: f64 = std::f64::consts::PI * thresh_angle / 180.0;
    let _max_bridge_length: f64 = scale_(object_config.float("max_bridge_length"));
    let bridge_no_support = object_config.boolean("bridge_no_support");
    let xy_expansion: f64 = scale_(object_config.float("support_expansion"));
    let mut lower_layer_offset: f32 = 0.;

    if layer_id == 0 {
        // Don't fill in the holes. The user may apply a higher raft_expansion if one wants a better 1st layer adhesion.
        overhang_polygons = to_polygons(&layer.lslices);

        for slice in &layer.lslices {
            // `get_extents(slice).size()`: the box of the contour.
            let bbox_size = bbox_size(&BBox::from_points(&slice.contour.points));
            if G_CONFIG_SUPPORT_SHARP_TAILS
                && !(bbox_size.x as f64 > length_thresh_well_supported() && bbox_size.y as f64 > length_thresh_well_supported())
            {
                sharp_tails.push(slice.clone());
                // `std::vector<float> sharp_tails_height`
                sharp_tails_height.push(layer.height as f32);
            }
        }
    } else if !layer.regions().is_empty() {
        // Generate overhang / contact_polygons for non-raft layers.
        let lower_layer: &Layer = &object.layers()[layer.lower_layer_id.expect("detect_overhangs: a layer above the first has a lower layer")];
        // Can't directly use lower_layer.lslices, or we'll miss some very sharp tails.
        // Filter out areas whose diameter that is smaller than extrusion_width. Do not use offset2() for this purpose!
        // FIXME if there are multiple regions with different extrusion width, the following code may not be right.
        let fw: f32 = layer_region_flow(object, print, layer, &layer.regions()[0], FlowRole::ExternalPerimeter)?.scaled_width() as f32;
        let mut lower_layer_expolys: ExPolygons = Vec::new();
        for expoly in &lower_layer.lslices {
            if !cu_expolygon::offset_ex(expoly, -fw / 2., cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT).is_empty() {
                lower_layer_expolys.push(expoly.clone());
            }
        }

        for layerm in layer.regions() {
            // Extrusion width accounts for the roundings of the extrudates.
            // It is the maximum widh of the extrudate.
            let fw: f32 = layer_region_flow(object, print, layer, layerm, FlowRole::ExternalPerimeter)?.scaled_width() as f32;
            // `layer_id < (size_t)object_config.enforce_support_layers.value`
            lower_layer_offset = if (layer_id as u64) < (object_config.int("enforce_support_layers") as i64 as u64) {
                // Enforce a full possible support, ignore the overhang angle.
                0.
            } else if threshold_rad > 0. {
                // Overhang defined by an angle.
                scale_(lower_layer.height / threshold_rad.tan()) as f32
            } else {
                // Overhang defined by overlap.
                fw - scale_(object_config.float_or_percent("support_threshold_overlap").get_abs_value(unscale_(fw as f64))) as f32
            };
            // Overhang polygons for this layer and region.
            let mut diff_polygons: Polygons = Vec::new();
            let layerm_polygons: Polygons = libslic3r::surface::to_polygons(&layerm.slices.surfaces);
            if lower_layer_offset == 0. {
                // Support everything.
                diff_polygons = cu::diff(&layerm_polygons, lower_layer_polygons, ApplySafetyOffset::No);
                if buildplate_only {
                    // Don't support overhangs above the top surfaces.
                    // This step is done before the contact surface is calculated by growing the overhang region.
                    diff_polygons = cu::diff(&diff_polygons, &annotations.buildplate_covered[layer_id], ApplySafetyOffset::No);
                }
            } else if auto_normal_support {
                // Get the regions needing a suport, collapse very tiny spots.
                //FIXME cache the lower layer offset if this layer has multiple regions.
                diff_polygons =
                    cu::diff(&layerm_polygons, &cu::offset(lower_layer_polygons, lower_layer_offset, SSOP_JT, SSOP_ML), ApplySafetyOffset::No);
                if buildplate_only && !annotations.buildplate_covered[layer_id].is_empty() {
                    // Don't support overhangs above the top surfaces.
                    // This step is done before the contact surface is calculated by growing the overhang region.
                    diff_polygons = cu::diff(&diff_polygons, &annotations.buildplate_covered[layer_id], ApplySafetyOffset::No);
                }
                if !diff_polygons.is_empty() {
                    // Offset the support regions back to a full overhang, restrict them to the full overhang.
                    // This is done to increase size of the supporting columns below, as they are calculated by
                    // propagating these contact surfaces downwards.
                    diff_polygons = cu::diff(
                        &cu::intersection(&cu::offset(&diff_polygons, lower_layer_offset, SSOP_JT, SSOP_ML), &layerm_polygons, ApplySafetyOffset::No),
                        lower_layer_polygons,
                        ApplySafetyOffset::No,
                    );
                }
                //FIXME add user defined filtering here based on minimal area or minimum radius or whatever.

                // BBS
                if G_CONFIG_SUPPORT_SHARP_TAILS {
                    // `ExPolygons raw_slices` (Layer.hpp:44); the crate keeps them as surfaces.
                    for raw_slice in &layerm.raw_slices.surfaces {
                        let expoly: &ExPolygon = &raw_slice.expolygon;
                        // `-0.5 * fw`, `0.5 * fw`, `-0.1 * fw`, `0.05 * fw`: doubles, handed over as floats
                        if cu_expolygon::offset_ex(expoly, (-0.5 * fw as f64) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT).is_empty() {
                            continue;
                        }
                        let mut is_sharp_tail = false;
                        let accum_height: f32 = layer.height as f32;

                        // 1. nothing below
                        // Check whether this is a sharp tail region.
                        // Should use lower_layer_expolys without any offset. Otherwise, it may missing sharp tails near the main body.
                        if !cu_expolygon::overlaps_expolygons(
                            &cu_expolygon::offset_ex(expoly, (0.5 * fw as f64) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT),
                            &lower_layer_expolys,
                        ) {
                            is_sharp_tail = expoly.area() < area_thresh_well_supported()
                                && !cu_expolygon::offset_ex(expoly, (-0.1 * fw as f64) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT).is_empty();
                        }

                        if is_sharp_tail {
                            let mut overhang: ExPolygons = cu::diff_ex_ee(std::slice::from_ref(expoly), &lower_layer_expolys, ApplySafetyOffset::No);
                            sharp_tails.push(expoly.clone());
                            sharp_tails_height.push(accum_height);
                            overhang = cu::offset_ex_expolygons(&overhang, (0.05 * fw as f64) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT);
                            diff_polygons.extend(to_polygons(&overhang));
                        }
                    }
                }
            }

            if diff_polygons.is_empty() {
                continue;
            }

            // Apply the "support blockers".
            if !annotations.blockers_layers.is_empty() && !annotations.blockers_layers[layer_id].is_empty() {
                let blocker = &annotations.blockers_layers[layer_id];
                diff_polygons = cu::diff(&diff_polygons, blocker, ApplySafetyOffset::No);
                *sharp_tails = cu::diff_ex_ep(sharp_tails, blocker, ApplySafetyOffset::No);
            }

            if bridge_no_support {
                //FIXME Expensive, potentially not precise enough. Misses gap fill extrusions, which bridge.
                remove_bridges_from_contacts(object, print, print_config, lower_layer, lower_layer_polygons, layer, layerm, fw, &mut diff_polygons)?;
            }

            if diff_polygons.is_empty() || cu::offset(&diff_polygons, (-0.1 * fw as f64) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT).is_empty() {
                continue;
            }

            if xy_expansion != 0. {
                // `expand()` with a negative delta: its assert is not compiled in, it is the offset.
                diff_polygons = cu::offset(&diff_polygons, xy_expansion as f32, SSOP_JT, SSOP_ML);
            }

            overhang_polygons.extend(diff_polygons);
        } // for each layer.region
    }

    let overhang_areas: ExPolygons = cu::union_ex(&overhang_polygons);
    // check cantilever
    if let Some(lower_layer_idx) = layer.lower_layer_id {
        let lower_layer = &object.layers()[lower_layer_idx];
        for poly in &overhang_areas {
            let fw: f32 = layer_region_flow(object, print, layer, &layer.regions()[0], FlowRole::ExternalPerimeter)?.scaled_width() as f32;
            // `std::max(fw, lower_layer_offset) + scale_(0.1)`: a double, handed over as a float
            let cluster_boundary_ex: ExPolygons = cx::intersection_ex_ee(
                std::slice::from_ref(poly),
                &cu::offset_ex_expolygons(
                    &lower_layer.lslices,
                    (fw.max(lower_layer_offset) as f64 + scale_(0.1)) as f32,
                    cu::DEFAULT_JOIN_TYPE,
                    cu::DEFAULT_MITER_LIMIT,
                ),
            );
            let cluster_boundary: Polygons = to_polygons(&cluster_boundary_ex);
            if cluster_boundary.is_empty() {
                continue;
            }
            let mut dist_max: f64 = 0.;
            for pt in &poly.contour.points {
                let mut dist_pt: f64 = f64::MAX;
                for ply in &cluster_boundary {
                    let d = multipoint_distance_to(&ply.points, pt);
                    dist_pt = dist_pt.min(d);
                }
                dist_max = dist_max.max(dist_pt);
            }
            if dist_max > scale_(3.) {
                // is cantilever if the farmost point is larger than 3mm away from base
                cantilevers.push(poly.clone());
            }
        }
    }

    Ok(overhang_areas)
}

/// SupportMaterial.cpp:1551-1675
/// C++: `static inline std::tuple<Polygons, Polygons, double> detect_contacts(const Layer &layer, const size_t
/// layer_id, Polygons &overhang_polygons, Polygons &lower_layer_polygons, const PrintConfig &print_config, const
/// PrintObjectConfig &object_config, SupportAnnotations &annotations, SlicesMarginCache &slices_margin, const
/// double gap_xy)`
///
/// Tuple: contact_polygons, enforcer_polygons, no_interface_offset
/// no_interface_offset: minimum of external perimeter widths
#[allow(clippy::too_many_arguments)]
pub fn detect_contacts(
    object: &pf::PrintObject,
    print: &pf::Print,
    layer: &Layer,
    layer_id: usize,
    overhang_polygons: &mut Polygons,
    lower_layer_polygons: &Polygons,
    _print_config: &pf::PrintConfig,
    object_config: &pf::PrintObjectConfig,
    annotations: &SupportAnnotations,
    slices_margin: &mut SlicesMarginCache,
    gap_xy: f64,
) -> Result<(Polygons, Polygons, f64)> {
    // Expanded for stability, trimmed by gap_xy.
    let mut contact_polygons: Polygons = Vec::new();
    // Enforcers projected to overhangs, trimmed
    let mut enforcer_polygons: Polygons = Vec::new();

    // BBS.
    let buildplate_only = !annotations.buildplate_covered.is_empty();
    let mut no_interface_offset: f32 = 0.;

    if layer_id == 0 {
        // Expand for better stability.
        let raft_expansion = object_config.float("raft_expansion");
        contact_polygons = if raft_expansion > 0. {
            cu::expand(overhang_polygons, scale_(raft_expansion) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT)
        } else {
            overhang_polygons.clone()
        };
    } else if !layer.regions().is_empty() {
        // Generate overhang / contact_polygons for non-raft layers.
        let lower_layer: &Layer = &object.layers()[layer.lower_layer_id.expect("detect_contacts: a layer above the first has a lower layer")];
        let has_enforcer = !annotations.enforcers_layers.is_empty() && !annotations.enforcers_layers[layer_id].is_empty();

        // Cache support trimming polygons derived from lower layer polygons, possible merged with "on build plate only" trimming polygons.
        let slices_margin_update = |slices_margin: &mut SlicesMarginCache, slices_margin_offset: f32, no_interface_offset: f32| {
            if slices_margin.offset != slices_margin_offset {
                slices_margin.offset = slices_margin_offset;
                slices_margin.polygons = if slices_margin_offset == 0. {
                    lower_layer_polygons.clone()
                } else {
                    // What is the purpose of no_interface_offset? Likely to not trim the contact layer by lower layer regions that are too thin to extrude?
                    cx::offset2(
                        &lower_layer.lslices,
                        -no_interface_offset * 0.5f32,
                        no_interface_offset.mul_add(0.5f32, slices_margin_offset),
                        SSOP_JT,
                        SSOP_ML,
                    )
                };
                if buildplate_only && !annotations.buildplate_covered[layer_id].is_empty() {
                    if has_enforcer {
                        // Make a backup of trimming polygons before enforcing "on build plate only".
                        slices_margin.all_polygons = slices_margin.polygons.clone();
                    }
                    // Trim the inflated contact surfaces by the top surfaces as well.
                    slices_margin.polygons = cu::union_2(&slices_margin.polygons, &annotations.buildplate_covered[layer_id]);
                }
            }
        };

        // std::accumulate(regions, FLT_MAX, min(acc, float(layerm->flow(frExternalPerimeter).scaled_width())))
        no_interface_offset = f32::MAX;
        for layerm in layer.regions() {
            let w = layer_region_flow(object, print, layer, layerm, FlowRole::ExternalPerimeter)?.scaled_width() as f32;
            // std::min(acc, w): `w < acc ? w : acc`
            no_interface_offset = if w < no_interface_offset { w } else { no_interface_offset };
        }

        let lower_layer_offset: f32 = 0.;
        // std::min(lower_layer_offset, float(scale_(gap_xy))): `b < a ? b : a`
        let gap_xy_scaled: f32 = scale_(gap_xy) as f32;
        let margin_offset: f32 = if gap_xy_scaled < lower_layer_offset { gap_xy_scaled } else { lower_layer_offset };
        for layerm in layer.regions() {
            let layerm_polygons: Polygons = libslic3r::surface::to_polygons(&layerm.slices.surfaces);

            // Overhang polygons for this layer and region.
            let mut diff_polygons: Polygons = cu::intersection(overhang_polygons, &layerm_polygons, ApplySafetyOffset::No);
            if diff_polygons.is_empty() {
                continue;
            }

            // Let's define the required contact area by using a max gap of half the upper
            // extrusion width and extending the area according to the configured margin.
            // We increment the area in steps because we don't want our support to overflow
            // on the other side of the object (if it's very thin).
            {
                //FIMXE 1) Make the offset configurable, 2) Make the Z span configurable.
                //FIXME one should trim with the layer span colliding with the support layer, this layer
                // may be lower than lower_layer, so the support area needed may need to be actually bigger!
                // For the same reason, the non-bridging support area may be smaller than the bridging support area!
                slices_margin_update(slices_margin, margin_offset, no_interface_offset);
                // Offset the contact polygons outside.
                diff_polygons = cu::diff(&diff_polygons, &slices_margin.polygons, ApplySafetyOffset::No);
            }
            contact_polygons.extend(diff_polygons);
        } // for each layer.region

        if has_enforcer {
            let enforcer_polygons_src: &Polygons = &annotations.enforcers_layers[layer_id];
            if !enforcer_polygons_src.is_empty() {
                // Enforce supports (as if with 90 degrees of slope) for the regions covered by the enforcer meshes.
                enforcer_polygons = cu::diff(
                    &cx::intersection_ep(&layer.lslices, enforcer_polygons_src),
                    // Inflate just a tiny bit to avoid intersection of the overhang areas with the object.
                    &cu::offset(lower_layer_polygons, 0.05f32 * no_interface_offset, SSOP_JT, SSOP_ML),
                    ApplySafetyOffset::No,
                );
                if !enforcer_polygons.is_empty() {
                    overhang_polygons.extend(enforcer_polygons.iter().cloned());
                    slices_margin_update(slices_margin, margin_offset, no_interface_offset);
                    let enforcer_slices_margin: &Polygons =
                        if slices_margin.all_polygons.is_empty() { &slices_margin.polygons } else { &slices_margin.all_polygons };
                    contact_polygons.extend(cu::diff(&enforcer_polygons, enforcer_slices_margin, ApplySafetyOffset::No));
                }
            }
        }
    }

    Ok((contact_polygons, enforcer_polygons, no_interface_offset as f64))
}

/// SupportMaterial.cpp:1723-1826
/// C++: `static inline std::pair<SupportGeneratorLayer*, SupportGeneratorLayer*> new_contact_layer(const PrintConfig
/// &print_config, const PrintObjectConfig &object_config, const SlicingParameters &slicing_params, const coordf_t
/// support_layer_height_min, const Layer &layer, SupportGeneratorLayerStorage &layer_storage)`
///
/// Allocate one, possibly two support contact layers.
/// For "thick" overhangs, one support layer will be generated to support normal extrusions, the other to support the "thick" extrusions.
#[allow(clippy::too_many_arguments)]
pub fn new_contact_layer(
    object: &pf::PrintObject,
    print_config: &pf::PrintConfig,
    object_config: &pf::PrintObjectConfig,
    slicing_params: &SlicingParameters,
    support_layer_height_min: f64,
    layer: &Layer,
    layer_storage: &mut SupportGeneratorLayerStorage,
) -> (Option<usize>, Option<usize>) {
    let layers = object.layers();
    let print_z: f64;
    let mut bottom_z: f64;
    let mut height: f64;
    let mut print_z_mut: f64;
    let mut bridging_layer: Option<usize> = None;
    debug_assert!(layer.id() >= slicing_params.raft_layers());
    let layer_id: usize = layer.id() - slicing_params.raft_layers();
    let independent_support_layer_height = print_config.boolean("independent_support_layer_height");

    if layer_id == 0 {
        // This is a raft contact layer sitting directly on the print bed.
        debug_assert!(slicing_params.has_raft());
        print_z_mut = slicing_params.raft_contact_top_z;
        bottom_z = slicing_params.raft_interface_top_z;
        height = slicing_params.contact_raft_layer_height;
    } else if slicing_params.soluble_interface {
        // Align the contact surface height with a layer immediately below the supported layer.
        // Interface layer will be synchronized with the object.
        let lower_layer = &layers[layer.lower_layer_id.expect("new_contact_layer: no lower layer")];
        print_z_mut = layer.bottom_z();
        height = lower_layer.height;
        bottom_z = if layer_id == 1 {
            slicing_params.object_print_z_min
        } else {
            layers[lower_layer.lower_layer_id.expect("new_contact_layer: no layer two below")].print_z
        };
    } else {
        // BBS: need to consider adaptive layer heights
        if independent_support_layer_height {
            print_z_mut = layer.bottom_z() - slicing_params.gap_support_object;
            height = 0.;
        } else {
            let synced_layer = &layers[sync_gap_with_object_layer(layers, layer, slicing_params.gap_support_object, true).expect("new_contact_layer: no synced layer")];
            print_z_mut = synced_layer.print_z;
            height = synced_layer.height;
        }
        bottom_z = print_z_mut - height;
        // Ignore this contact area if it's too low.
        // Don't want to print a layer below the first layer height as it may not stick well.
        //FIXME there may be a need for a single layer support, then one may decide to print it either as a bottom contact or a top contact
        // and it may actually make sense to do it with a thinner layer than the first layer height.
        if print_z_mut < slicing_params.first_print_layer_height - EPSILON {
            // This contact layer is below the first layer height, therefore not printable. Don't support this surface.
            return (None, None);
        }
        let has_raft = slicing_params.raft_layers() > 1;
        let min_print_z: f64 = if has_raft { slicing_params.raft_contact_top_z } else { slicing_params.first_print_layer_height };
        if print_z_mut < min_print_z + support_layer_height_min {
            // Align the layer with the 1st layer height or the raft contact layer.
            // With raft active, any contact layer below the raft_contact_top_z will be brought to raft_contact_top_z to extend the raft area.
            print_z_mut = min_print_z;
            bottom_z = if has_raft { slicing_params.raft_interface_top_z } else { 0. };
            height = if has_raft { slicing_params.contact_raft_layer_height } else { min_print_z };
        } else {
            // Don't know the height of the top contact layer yet. The top contact layer is printed with a normal flow and
            // its height will be set adaptively later on.
        }

        // Contact layer will be printed with a normal flow, but
        // it will support layers printed with a bridging flow.
        if object_config.boolean("thick_bridges") && has_bridging_extrusions(layer) && independent_support_layer_height {
            let mut bridging_height: f64 = 0.;
            for region in layer.regions() {
                let print_region = object.printing_region(region.region_id());
                bridging_height += bridging_height_avg(print_config, print_region.borrow().config());
            }
            bridging_height /= layer.regions().len() as f64;
            // BBS: align bridging height
            let object_layer_height = object_config.float("layer_height");
            if !independent_support_layer_height {
                bridging_height = (bridging_height / object_layer_height - EPSILON).ceil() * object_layer_height;
            }
            let mut bridging_print_z: f64 = layer.print_z - bridging_height - slicing_params.gap_support_object;
            if bridging_print_z >= min_print_z {
                // Not below the first layer height means this layer is printable.
                if print_z_mut < min_print_z + support_layer_height_min {
                    // Align the layer with the 1st layer height or the raft contact layer.
                    bridging_print_z = min_print_z;
                }
                if bridging_print_z < print_z_mut - EPSILON {
                    // Allocate the new layer.
                    let idx = layer_storage.len();
                    let bl = layer_storage.allocate(SupporLayerType::SltTopContact);
                    bl.idx_object_layer_above = layer_id;
                    bl.print_z = bridging_print_z;
                    if bridging_print_z == slicing_params.first_print_layer_height {
                        bl.bottom_z = 0.;
                        bl.height = slicing_params.first_print_layer_height;
                    } else {
                        // BBS: if independent_support_layer_height is not enabled, the support layer_height should be the same as layer height.
                        // Note that for this case, adaptive layer height must be disabled.
                        bl.height = if independent_support_layer_height { 0. } else { object_layer_height };
                        // Don't know the height yet.
                        bl.bottom_z = bridging_print_z - bl.height;
                    }
                    bridging_layer = Some(idx);
                }
            }
        }
    }
    print_z = print_z_mut;

    let idx = layer_storage.len();
    let new_layer = layer_storage.allocate(SupporLayerType::SltTopContact);
    new_layer.idx_object_layer_above = layer_id;
    new_layer.print_z = print_z;
    new_layer.bottom_z = bottom_z;
    new_layer.height = height;
    (Some(idx), bridging_layer)
}

/// SupportMaterial.cpp:2095-2369
/// C++: `SupportGeneratorLayersPtr PrintObjectSupportMaterial::top_contact_layers(const PrintObject &object, const
/// std::vector<Polygons> &buildplate_covered, SupportGeneratorLayerStorage &layer_storage) const`
///
/// Generate top contact layers supporting overhangs.
/// For a soluble interface material synchronize the layer heights with the object, otherwise leave the layer height undefined.
/// If supports over bed surface only are requested, don't generate contact layers over an object.
///
/// The `tbb::parallel_for` over the layers runs in their order (a layer writes its own `sharp_tails` and
/// `cantilevers` and reads the slices of the layer below).
pub fn top_contact_layers(
    this: &mut PrintObjectSupportMaterial<'_>,
    object: &pf::PrintObject,
    buildplate_covered: &[Polygons],
    layer_storage: &mut SupportGeneratorLayerStorage,
) -> Result<SupportGeneratorLayersPtr> {

    this.resize_layer_tables(object.layer_count());
    let support_type = this.m_object_config.int("support_type");
    // BBS: tree support is selected so normal supports need not be generated.
    // Note we still need to go through the following steps if support is disabled but raft is enabled.
    if this.m_object_config.boolean("enable_support")
        && (support_type != SupportType::StNormalAuto as i32 && support_type != SupportType::StNormal as i32)
    {
        return Ok(Vec::new());
    }

    // Slice support enforcers / support blockers.
    let annotations = support_annotations(object, this.m_print, buildplate_covered, this.custom_facets_projector)?;

    // Output layers, sorted by top Z.
    let mut contact_out: SupportGeneratorLayersPtr;

    // Determine top contact areas.
    // If generating raft only (no support), only calculate top contact areas for the 0th layer.
    // If having a raft, start with 0th layer, otherwise with 1st layer.
    // Note that layer_id < layer->id when raft_layers > 0 as the layer->id incorporates the raft layers.
    // So layer_id == 0 means first object layer and layer->id == 0 means first print layer if there are no explicit raft layers.
    let num_layers: usize = if this.has_support() { object.layer_count() } else { 1 };
    // For each overhang layer, two supporting layers may be generated: One for the overhangs extruded with a bridging flow,
    // and the other for the overhangs extruded with a normal flow.
    contact_out = vec![NULL_LAYER; num_layers * 2];

    let print_config = this.m_print.config();

    let mut overhangs_per_layers: Vec<ExPolygons> = vec![Vec::new(); num_layers];
    let layer_id_start: usize = if this.has_raft() { 0 } else { 1 };
    // main part of overhang detection can be parallel
    for layer_id in layer_id_start..num_layers {
        let layer = &object.layers()[layer_id];
        let lower_layer_polygons: Polygons = if layer_id == 0 { Vec::new() } else { to_polygons(&object.layers()[layer_id - 1].lslices) };

        overhangs_per_layers[layer_id] = detect_overhangs(
            object,
            this.m_print,
            layer,
            layer_id,
            &lower_layer_polygons,
            print_config,
            &this.m_object_config,
            &annotations,
            this.m_support_params.gap_xy,
            &mut this.layer_sharp_tails[layer_id],
            &mut this.layer_sharp_tails_height[layer_id],
            &mut this.layer_cantilevers[layer_id],
        )?;

        if this.canceled() {
            break;
        }
    }

    if this.canceled() {
        return Ok(Vec::new());
    }

    // check if the sharp tails should be extended higher
    let detect_first_sharp_tail_only = false;
    let nozzle_diameter = print_config.float_at("nozzle_diameter", (this.m_object_config.int("support_interface_filament") as i64 - 1) as usize);
    let extrusion_width: f64 = this.m_object_config.float_or_percent("line_width").get_abs_value(nozzle_diameter);
    let extrusion_width_scaled: f64 = scale_(extrusion_width);
    if is_auto(support_type_from_i32(support_type)) && G_CONFIG_SUPPORT_SHARP_TAILS && !detect_first_sharp_tail_only {
        for layer_nr in layer_id_start..num_layers {
            if this.canceled() {
                break;
            }

            let layer = object.get_layer(layer_nr as i32);
            let Some(lower_layer_idx) = layer.lower_layer_id else {
                continue;
            };
            let lower_layer = &object.layers()[lower_layer_idx];

            // BBS detect sharp tail
            let lower_layer_sharptails: ExPolygons = this.layer_sharp_tails[lower_layer_idx].clone();
            let lower_layer_sharptails_height: Vec<f32> = this.layer_sharp_tails_height[lower_layer_idx].clone();
            for expoly in &layer.lslices {
                let mut is_sharp_tail = false;
                let mut accum_height: f32 = layer.height as f32;
                #[allow(clippy::never_loop)]
                loop {
                    // 2. something below
                    // check whether this is above a sharp tail region.

                    // 2.1 If no sharp tail below, this is considered as common region.
                    let supported_by_lower: ExPolygons = cx::intersection_ex_ee(std::slice::from_ref(expoly), &lower_layer_sharptails);
                    if supported_by_lower.is_empty() {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.2 If sharp tail below, check whether it support this region enough.
                    let bbox = get_extents_expolygons(&supported_by_lower);
                    let size = bbox_size(&bbox);
                    if size.x as f64 > length_thresh_well_supported() && size.y as f64 > length_thresh_well_supported() {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.3 check whether sharp tail exceed the max height
                    for i in 0..lower_layer_sharptails_height.len() {
                        // `lower_layer_sharptails[i]`: the two vectors have the same length unless a blocker
                        // took a sharp tail away (the C++ then reads past the end of the shorter one).
                        let Some(tail) = lower_layer_sharptails.get(i) else {
                            break;
                        };
                        if cu_expolygon::overlaps(tail, expoly) {
                            accum_height += lower_layer_sharptails_height[i];
                            break;
                        }
                    }
                    if accum_height as f64 > SHARP_TAIL_MAX_SUPPORT_HEIGHT {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.4 if the area grows fast than threshold, it get connected to other part or
                    // it has a sharp slop and will be auto supported.
                    let new_overhang_expolys: ExPolygons = cu::diff_ex_ee(std::slice::from_ref(expoly), &lower_layer_sharptails, ApplySafetyOffset::No);
                    let a = bbox_size(&get_extents_expolygons(&new_overhang_expolys));
                    let b = bbox_size(&get_extents_expolygons(&lower_layer_sharptails));
                    let size_diff = Point::new(a.x - b.x, a.y - b.y);
                    // `Point(scale_(5), scale_(5))` rounds (Point.hpp:181)
                    let five = scale_(5.).point_round() as i64;
                    if (size_diff.x > five && size_diff.y > five)
                        || !cu::offset_ex_expolygons(
                            &new_overhang_expolys,
                            (-5.0 * extrusion_width_scaled) as f32,
                            cu::DEFAULT_JOIN_TYPE,
                            cu::DEFAULT_MITER_LIMIT,
                        )
                        .is_empty()
                    {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.5 mark the expoly as sharptail
                    is_sharp_tail = true;
                    break;
                }

                if is_sharp_tail {
                    let mut overhang: ExPolygons = cu::diff_ex_ee(std::slice::from_ref(expoly), &lower_layer.lslices, ApplySafetyOffset::No);
                    this.layer_sharp_tails[layer_nr].push(expoly.clone());
                    this.layer_sharp_tails_height[layer_nr].push(accum_height);
                    // Apply the "support blockers".
                    if !annotations.blockers_layers.is_empty() && !annotations.blockers_layers[layer_nr].is_empty() {
                        overhang = cu::diff_ex_ep(&overhang, &annotations.blockers_layers[layer_nr], ApplySafetyOffset::No);
                    }

                    overhangs_per_layers[layer_nr].extend(overhang);
                }
            }
        }
    }

    if this.canceled() {
        return Ok(Vec::new());
    }

    // BBS group overhang clusters
    let config_remove_small_overhangs = this.m_object_config.boolean("support_remove_small_overhang");
    if config_remove_small_overhangs {
        let mut clusters: Vec<OverhangCluster> = Vec::new();
        let fw_scaled: f64 = scale_(extrusion_width);
        let mut removed_overhang: BTreeSet<(usize, usize)> = BTreeSet::new();

        for layer_id in layer_id_start..num_layers {
            for poly_idx in 0..overhangs_per_layers[layer_id].len() {
                let overhang = &overhangs_per_layers[layer_id][poly_idx];
                let cluster = add_overhang(&mut clusters, (layer_id, poly_idx), overhang, layer_id as i32, fw_scaled);
                if cu_expolygon::overlaps_expolygons(std::slice::from_ref(overhang), &this.layer_cantilevers[layer_id]) {
                    clusters[cluster].is_cantilever = true;
                }
            }
        }

        for cluster in clusters.iter_mut() {
            // 3. check whether the small overhang is sharp tail
            cluster.is_sharp_tail = false;
            // `for (size_t layer_id = cluster.min_layer; layer_id <= cluster.max_layer; layer_id++)`
            let mut layer_id = cluster.min_layer as usize;
            while layer_id <= cluster.max_layer as usize {
                if cu_expolygon::overlaps_expolygons(&this.layer_sharp_tails[layer_id], &cluster.merged_overhangs_dilated) {
                    cluster.is_sharp_tail = true;
                    break;
                }
                layer_id += 1;
            }

            if !cluster.is_sharp_tail && !cluster.is_cantilever {
                // 2. check overhang cluster size is small
                cluster.is_small_overhang = false;
                let erode1 = cu::offset_ex_expolygons(&cluster.merged_overhangs_dilated, (-1.0 * fw_scaled) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT);
                let bbox_sz = bbox_size(&get_extents_expolygons(&erode1));
                if (bbox_sz.x as f64) < 2. * fw_scaled || (bbox_sz.y as f64) < 2. * fw_scaled {
                    cluster.is_small_overhang = true;
                }
            }

            // 5. remove small overhangs
            if cluster.is_small_overhang {
                for overhangs in cluster.layer_overhangs.values() {
                    for poly in overhangs {
                        removed_overhang.insert(*poly);
                    }
                }
            }
        }

        for layer_id in layer_id_start..num_layers {
            let layer_overhangs = &mut overhangs_per_layers[layer_id];
            if layer_overhangs.is_empty() {
                continue;
            }

            for poly_idx in 0..layer_overhangs.len() {
                if removed_overhang.contains(&(layer_id, poly_idx)) {
                    // overhang->clear();
                    layer_overhangs[poly_idx].contour.points.clear();
                    layer_overhangs[poly_idx].holes.clear();
                }
            }
        }
    }

    if this.canceled() {
        return Ok(Vec::new());
    }

    for layer_id in layer_id_start..num_layers {
        let layer = &object.layers()[layer_id];
        let mut overhang_polygons: Polygons = to_polygons(&overhangs_per_layers[layer_id]);
        let lower_layer_polygons: Polygons = if layer_id == 0 { Vec::new() } else { to_polygons(&object.layers()[layer_id - 1].lslices) };
        let mut slices_margin = SlicesMarginCache::default();

        let (contact_polygons, enforcer_polygons, no_interface_offset) = detect_contacts(
            object,
            this.m_print,
            layer,
            layer_id,
            &mut overhang_polygons,
            &lower_layer_polygons,
            print_config,
            &this.m_object_config,
            &annotations,
            &mut slices_margin,
            this.m_support_params.gap_xy,
        )?;

        // Now apply the contact areas to the layer where they need to be made.
        if !contact_polygons.is_empty() || !overhang_polygons.is_empty() {
            // Allocate the two empty layers.
            let (new_layer, bridging_layer) = new_contact_layer(
                object,
                print_config,
                &this.m_object_config,
                &this.m_slicing_params,
                this.m_support_params.support_layer_height_min,
                layer,
                layer_storage,
            );
            if let Some(new_layer) = new_layer {
                // Fill the non-bridging layer with polygons.
                fill_contact_layer(
                    &mut layer_storage[new_layer],
                    layer_id,
                    &this.m_slicing_params,
                    &this.m_object_config,
                    &slices_margin,
                    &overhang_polygons,
                    &contact_polygons,
                    &enforcer_polygons,
                    &lower_layer_polygons,
                    &this.m_support_params.support_material_flow,
                    no_interface_offset as f32,
                );
                // Insert new layer even if there is no interface generated: Likely the support angle is not steep enough to require dense interface,
                // however generating a sparse support will be useful for the object stability.
                // if (! new_layer->polygons.empty())
                contact_out[layer_id * 2] = new_layer;
                if let Some(bridging_layer) = bridging_layer {
                    let (polygons, contact, overhang, enforcer) = {
                        let l = &layer_storage[new_layer];
                        (l.polygons.clone(), l.contact_polygons.clone(), l.overhang_polygons.clone(), l.enforcer_polygons.clone())
                    };
                    let bl = &mut layer_storage[bridging_layer];
                    bl.polygons = polygons;
                    bl.contact_polygons = contact;
                    bl.overhang_polygons = overhang;
                    if enforcer.is_some() {
                        bl.enforcer_polygons = enforcer;
                    }
                    contact_out[layer_id * 2 + 1] = bridging_layer;
                }
            }
        }
    }

    // Compress contact_out, remove the nullptr items.
    contact_out.retain(|&l| l != NULL_LAYER);

    // Merge close contact layers conservatively: If two layers are closer than the minimum allowed print layer height (the min_layer_height parameter),
    // the top contact layer is merged into the bottom contact layer.
    merge_contact_layers(&this.m_slicing_params, this.m_support_params.support_layer_height_min, &mut contact_out, layer_storage);

    Ok(contact_out)
}

/// SupportMaterial.cpp:3103-3212
/// C++: `void PrintObjectSupportMaterial::trim_support_layers_by_object(const PrintObject &object,
/// SupportGeneratorLayersPtr &support_layers, const coordf_t gap_extra_above, const coordf_t gap_extra_below,
/// const coordf_t gap_xy) const`
///
/// Trim support layers by an object to leave a defined gap between
/// the support volume and the object.
///
/// The `tbb::parallel_for` starts every sub-range with the binary search of Layer::idx_higher_or_equal(); the
/// index it finds is the one the walk up from the layer below reaches, so the layers run as one range here.
pub fn trim_support_layers_by_object(
    this: &PrintObjectSupportMaterial<'_>,
    object: &pf::PrintObject,
    support_layers: &SupportGeneratorLayersPtr,
    gap_extra_above: f64,
    gap_extra_below: f64,
    gap_xy: f64,
    layer_storage: &mut SupportGeneratorLayerStorage,
) {
    let gap_xy_scaled: f32 = scale_(gap_xy) as f32;
    let print_config = this.m_print.config();
    let layers = object.layers();

    // Collect non-empty layers to be processed in parallel.
    // This is a good idea as pulling a thread from a thread pool for an empty task is expensive.
    let mut nonempty_layers: SupportGeneratorLayersPtr = Vec::with_capacity(support_layers.len());
    for &support_layer in support_layers {
        let l = &layer_storage[support_layer];
        if !l.polygons.is_empty() && l.print_z >= this.m_slicing_params.raft_contact_top_z + EPSILON {
            // Non-empty support layer and not a raft layer.
            nonempty_layers.push(support_layer);
        }
    }

    // For all intermediate support layers:
    let mut idx_object_layer_overlapping: usize = usize::MAX;

    // `auto is_layers_overlap = [](const SupportGeneratorLayer& support_layer, const Layer& object_layer, coordf_t bridging_height = 0.f) -> bool`
    let is_layers_overlap = |sl_print_z: f64, sl_bottom_z: f64, object_layer: &Layer, bridging_height: f64| -> bool {
        if (sl_print_z - object_layer.print_z).abs() < EPSILON {
            return true;
        }

        let object_lh: f64 = if bridging_height > EPSILON { bridging_height } else { object_layer.height };
        if sl_print_z < object_layer.print_z && sl_print_z > object_layer.print_z - object_lh {
            return true;
        }

        if sl_print_z > object_layer.print_z && sl_bottom_z < object_layer.print_z - EPSILON {
            return true;
        }

        false
    };
    let no_tails: ExPolygons = Vec::new();
    for idx_layer in 0..nonempty_layers.len() {
        let support_layer = nonempty_layers[idx_layer];
        let (sl_layer_type, sl_idx_object_layer_above, sl_print_z, sl_bottom_z, sl_bottom_print_z) = {
            let l = &layer_storage[support_layer];
            (l.layer_type, l.idx_object_layer_above, l.print_z, l.bottom_z, l.bottom_print_z())
        };
        // Find the overlapping object layers including the extra above / below gap.
        let z_threshold: f64 = sl_bottom_print_z - gap_extra_below + EPSILON;
        idx_object_layer_overlapping = Layer::idx_higher_or_equal(layers, idx_object_layer_overlapping, |layer: &Layer| layer.print_z >= z_threshold);
        // Collect all the object layers intersecting with this layer.
        let mut polygons_trimming: Polygons = Vec::new();
        let mut i: usize = idx_object_layer_overlapping;
        while i < layers.len() {
            let object_layer = &layers[i];
            if object_layer.bottom_z() > sl_print_z + gap_extra_above - EPSILON {
                break;
            }

            // Skip the object layer directly supported by this top contact layer: its lslices
            // cover the overhang itself, so trimming by it would cut away the contact area.
            // With variable layer heights the synchronised gap is shorter than the configured
            // gap, so this layer used to fall inside the trimming window and removed ~80% of
            // the contact surface.
            if sl_layer_type == SupporLayerType::SltTopContact && i == sl_idx_object_layer_above {
                i += 1;
                continue;
            }

            let is_overlap = is_layers_overlap(sl_print_z, sl_bottom_z, object_layer, 0.);
            // `object_layer.sharp_tails`
            let sharp_tails: &ExPolygons = this.layer_sharp_tails.get(i).unwrap_or(&no_tails);
            for expoly in &object_layer.lslices {
                // BBS
                let is_sharptail = !cx::intersection_ex_ee(std::slice::from_ref(expoly), sharp_tails).is_empty();
                // coordf_t trimming_offset = is_sharptail ? scale_(sharp_tail_xy_gap) : is_overlap ? gap_xy_scaled : scale_(no_overlap_xy_gap);
                let trimming_offset: f64 = if is_sharptail {
                    scale_(SHARP_TAIL_XY_GAP)
                } else if is_overlap {
                    gap_xy_scaled as f64
                } else {
                    scale_(NO_OVERLAP_XY_GAP)
                };
                polygons_trimming.extend(cu::offset_expolygon(expoly, trimming_offset as f32, SSOP_JT, SSOP_ML));
            }
            i += 1;
        }
        if !this.m_slicing_params.soluble_interface && this.m_object_config.boolean("thick_bridges") {
            // Collect all bottom surfaces, which will be extruded with a bridging flow.
            while i < layers.len() {
                let object_layer = &layers[i];
                let mut some_region_overlaps = false;
                for region in object_layer.regions() {
                    let print_region = object.printing_region(region.region_id());
                    let print_region = print_region.borrow();
                    let bridging_height: f64 = bridging_height_avg(print_config, print_region.config());
                    if object_layer.print_z - bridging_height > sl_print_z + gap_extra_above - EPSILON {
                        break;
                    }
                    some_region_overlaps = true;

                    let is_overlap = is_layers_overlap(sl_print_z, sl_bottom_z, object_layer, bridging_height);
                    let trimming_offset: f64 = if is_overlap { gap_xy_scaled as f64 } else { scale_(NO_OVERLAP_XY_GAP) };
                    // offset(region->fill_surfaces.filter_by_type(stBottomBridge), trimming_offset, SUPPORT_SURFACES_OFFSET_PARAMETERS)
                    let bottom_bridges: ExPolygons =
                        region.fill_surfaces.filter_by_type(SurfaceType::BottomBridge).iter().map(|s| s.expolygon.clone()).collect();
                    polygons_trimming.extend(cu::offset_expolygons(&bottom_bridges, trimming_offset as f32, SSOP_JT, SSOP_ML));
                    if print_region.config().boolean("detect_overhang_wall") {
                        // Add bridging perimeters.
                        collect_bridging_perimeter_areas(&region.perimeters, gap_xy_scaled, &mut polygons_trimming);
                    }
                }
                if !some_region_overlaps {
                    break;
                }
                i += 1;
            }
        }

        // $layer->slices contains the full shape of layer, thus including
        // perimeter's width. $support contains the full shape of support
        // material, thus including the width of its foremost extrusion.
        // We leave a gap equal to a full extrusion width.
        let trimmed = cu::diff(&layer_storage[support_layer].polygons, &polygons_trimming, ApplySafetyOffset::No);
        layer_storage[support_layer].polygons = trimmed;
    }
}

/// SupportMaterial.cpp:374-606
/// C++: `void PrintObjectSupportMaterial::generate(PrintObject &object)`
///
/// Generate support material for the object.
/// New support layers will be added to the object,
/// with extrusion paths and islands filled in for each support layer.
///
/// `fill_factory` is `Fill::new_from_type()` of generate_support_toolpaths() (see `SupportFillFactory`).
pub fn generate(
    this: &mut PrintObjectSupportMaterial<'_>,
    support_params: &SupportParameters,
    object: &mut pf::PrintObject,
    fill_factory: &dyn SupportFillFactory,
) -> Result<()> {
    // Layer instances will be allocated by std::deque and they will be kept until the end of this function call.
    // The layers will be referenced by various LayersPtr (of type std::vector<Layer*>)
    let mut layer_storage = SupportGeneratorLayerStorage::new();

    // Per object layer projection of the object below the layer into print bed.
    let mut buildplate_covered: Vec<Polygons> = this.buildplate_covered(object);

    // Determine the top contact surfaces of the support, defined as:
    // contact = overhangs - clearance + margin
    // This method is responsible for identifying what contact surfaces
    // should the support material expose to the object in order to guarantee
    // that it will be effective, regardless of how it's built below.
    // If raft is to be generated, the 1st top_contact layer will contain the 1st object layer silhouette without holes.
    let top_contacts: SupportGeneratorLayersPtr = top_contact_layers(this, object, &buildplate_covered, &mut layer_storage)?;
    if top_contacts.is_empty() {
        // Nothing is supported, no supports are generated.
        return Ok(());
    }

    if this.canceled() {
        return Ok(());
    }

    // Determine the bottom contact surfaces of the supports over the top surfaces of the object.
    // Depending on whether the support is soluble or not, the contact layer thickness is decided.
    // layer_support_areas contains the per object layer support areas. These per object layer support areas
    // may get merged and trimmed by this->generate_base_layers() if the support layers are not synchronized with object layers.
    let mut layer_support_areas: Vec<Polygons> = Vec::new();
    let bottom_contacts: SupportGeneratorLayersPtr =
        this.bottom_contact_layers_and_layer_support_areas(object, &top_contacts, &mut buildplate_covered, &mut layer_storage, &mut layer_support_areas);

    if this.canceled() {
        return Ok(());
    }

    // Allocate empty layers between the top / bottom support contact layers
    // as placeholders for the base and intermediate support layers.
    // The layers may or may not be synchronized with the object layers, depending on the configuration.
    // For example, a single nozzle multi material printing will need to generate a waste tower, which in turn
    // wastes less material, if there are as little tool changes as possible.
    let intermediate_layers: SupportGeneratorLayersPtr =
        this.raft_and_intermediate_support_layers(object, &bottom_contacts, &top_contacts, &mut layer_storage);

    trim_support_layers_by_object(
        this,
        object,
        &top_contacts,
        this.m_slicing_params.gap_support_object,
        this.m_slicing_params.gap_object_support,
        this.m_support_params.gap_xy,
        &mut layer_storage,
    );

    // Fill in intermediate layers between the top / bottom support contact layers, trim them by the object.
    this.generate_base_layers(object, &bottom_contacts, &top_contacts, &intermediate_layers, &layer_support_areas, &mut layer_storage);

    // Because the top and bottom contacts are thick slabs, they may overlap causing over extrusion
    // and unwanted strong bonds to the object.
    // Rather trim the top contacts by their overlapping bottom contacts to leave a gap instead of over extruding
    // top contacts over the bottom contacts.
    this.trim_top_contacts_by_bottom_contacts(object, &bottom_contacts, &top_contacts, &mut layer_storage);

    // Propagate top / bottom contact layers to generate interface layers
    // and base interface layers (for soluble interface / non souble base only)
    // (the C++ hands one empty vector over twice)
    let mut empty_layers: SupportGeneratorLayersPtr = Vec::new();
    let mut empty_layers_2: SupportGeneratorLayersPtr = Vec::new();
    let (interface_layers, base_interface_layers) = generate_interface_layers(
        &this.m_object_config,
        support_params,
        &bottom_contacts,
        &top_contacts,
        &mut empty_layers,
        &mut empty_layers_2,
        &intermediate_layers,
        &mut layer_storage,
    );

    // If raft is to be generated, the 1st top_contact layer will contain the 1st object layer silhouette with holes filled.
    // There is also a 1st intermediate layer containing bases of support columns.
    // Inflate the bases of the support columns and create the raft base under the object.
    let raft_layers: SupportGeneratorLayersPtr = generate_raft_base(
        object,
        this.m_print,
        support_params,
        &this.m_slicing_params,
        &top_contacts,
        &interface_layers,
        &base_interface_layers,
        &intermediate_layers,
        &mut layer_storage,
    );

    if this.canceled() {
        return Ok(());
    }

    generate_support_layers(
        object,
        &raft_layers,
        &bottom_contacts,
        &top_contacts,
        &intermediate_layers,
        &interface_layers,
        &base_interface_layers,
        &mut layer_storage,
    );

    // Generate the actual toolpaths and save them into each layer.
    generate_support_toolpaths(
        &mut object.m_support_layers,
        &this.m_object_config,
        support_params,
        &this.m_slicing_params,
        &raft_layers,
        &bottom_contacts,
        &top_contacts,
        &intermediate_layers,
        &interface_layers,
        &base_interface_layers,
        &mut layer_storage,
        fill_factory,
    )?;

    Ok(())
}
