//! Support/SupportCommon.cpp. What Snapmaker Orca does as Bambu Studio is `libslic3r::support::support_common`.

use crate::config_access::ConfigAccess;
use crate::print_config::enums::BrimType;
use crate::print_object::has_brim;
use crate::support::support_parameters::SupportParameters;
use libslic3r::clipper::JoinType;
use libslic3r::extrusion_entity::{
    extrusion_entities_append_loops, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionMultiPath, ExtrusionPath, ExtrusionRole,
};
use libslic3r::flow::{Flow, FlowResult};
use libslic3r::geometry::{ExPolygons, Point, Polygon, Polygons, Polylines};
use libslic3r::libslic3r::{PointRound, EPSILON};
use libslic3r::print::faithful as pf;
use libslic3r::print_config::{enums, InfillPattern};
use libslic3r::slicing::SlicingParams as SlicingParameters;
use libslic3r::support::support_common::{
    self as shared, cu, cu_expolygon, deg2rad_f32, draw_perimeters, extrusion_entities_append_paths, fill_expolygons_generate_paths, fill_expolygons_generate_paths_params,
    idx_higher_or_equal, is_approx, layer_cache_pair, shrink_expolygon_with_contour_idx, support_fill_params, support_generator_layer_less,
    ExtrusionEntitiesPtr, ExtrusionPathFragment, ExtrusionPathFragmentEnd, InterfaceLayerType, LoopInterfaceProcessor, SupportFill, SupportFillFactory, SupportFillers,
    SupportGeneratorLayerExtruded, LC_BASE, LC_BASE_INTERFACE, LC_BOTTOM_CONTACT, LC_INTERFACE, LC_TOP_CONTACT,
};
use libslic3r::support::support_layer::{SupporLayerType, SupportGeneratorLayerStorage, SupportGeneratorLayersPtr};
use libslic3r::Coord;
use std::f64::consts::FRAC_PI_2;

/// libslic3r.h `#define scale_(val) ((val) / SCALING_FACTOR)`
fn scale_(val: f64) -> f64 {
    val / crate::libslic3r::SCALING_FACTOR
}

/// ExtrusionEntity.hpp:650-661 `void detach_extrusion_loops(ExtrusionEntitiesPtr &entities, ExtrusionEntitiesPtr
/// &loops_out)`: takes the loops out of the list, keeping their relative order.
fn detach_extrusion_loops(entities: &mut ExtrusionEntitiesPtr) -> ExtrusionEntitiesPtr {
    let (loops, rest) = std::mem::take(entities).into_iter().partition(|entity| matches!(entity, ExtrusionEntityType::Loop(_)));
    *entities = rest;
    loops
}

/// ExtrusionEntity.hpp:666-672 `void prepend_extrusion_entities(ExtrusionEntitiesPtr &entities, ExtrusionEntitiesPtr
/// &&front)`: puts entities back in front of the list, keeping their relative order.
fn prepend_extrusion_entities(entities: &mut ExtrusionEntitiesPtr, front: ExtrusionEntitiesPtr) {
    entities.splice(0..0, front);
}

/// SupportCommon.cpp:125-351 `std::pair<SupportGeneratorLayersPtr, SupportGeneratorLayersPtr>
/// generate_interface_layers(...)`: Bambu Studio's, which also passes the interfaces of the organic supports through
/// where there is no intermediate layer.
#[allow(clippy::too_many_arguments)]
pub fn generate_interface_layers(
    config: &pf::PrintObjectConfig,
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
    if intermediate_layers.is_empty() {
        return Default::default();
    }
    shared::generate_interface_layers(
        config,
        support_params,
        bottom_contacts,
        top_contacts,
        top_interface_layers,
        top_base_interface_layers,
        intermediate_layers,
        layer_storage,
    )
}

/// SupportCommon.cpp:1749-1778 `struct LayerCacheItem` and `struct LayerCache` of generate_support_toolpaths(). The five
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

/// SupportCommon.cpp:353-520 `SupportGeneratorLayersPtr generate_raft_base(...)`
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
        let brim_outer = brim_type == BrimType::BtOuterOnly as i32 || brim_type == BrimType::BtOuterAndInner as i32;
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
    // Resolve auto: -1 means 2.0mm
        let mut initial_inflation = object.config().float("raft_first_layer_expansion") as f32;
        if initial_inflation < 0. {
            initial_inflation = 2.;
        }
        let inflate_factor_1st_layer: f32 = (scale_(initial_inflation as f64) as f32 - inflate_factor_fine).max(0.);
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

/// SupportCommon.cpp:590-815 `void tree_supports_generate_paths(ExtrusionEntitiesPtr &dst, const Polygons &polygons, const
/// Flow &flow, const SupportParameters &support_params)`
pub fn tree_supports_generate_paths(dst: &mut ExtrusionEntitiesPtr, polygons: &Polygons, flow: &Flow, support_params: &SupportParameters) -> FlowResult<()> {
    use libslic3r::clipper_lib_z as cz;
    let spacing: f64 = flow.scaled_spacing() as f64;
    // Clip the sheath path to avoid the extruder to get exactly on the first point of the loop.
    let clip_length: f64 = spacing * 0.15;
    let anchor_length: f64 = spacing * 6.;
    let scaled_width = flow.scaled_width();
    let mut anchor_candidates = cz::Paths::new();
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
            for idx_loop in 0..expoly.num_contours() as i32 {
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
            eec.entities.reverse();
            dst.push(ExtrusionEntityType::Collection(Box::new(eec)));
        }
    }
    Ok(())
}

/// SupportCommon.cpp:817-864 `static inline void fill_expolygons_with_sheath_generate_paths(...)`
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

/// SupportCommon.cpp:1192-1461 `static void modulate_extrusion_by_overlapping_layers(ExtrusionEntitiesPtr &extrusions_in_out,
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

    // Detach loop entities (support transition perimeter loops and tree-support raft walls).
    // Loops carry a constant flow by design and must not be height-modulated, they are handed
    // back unchanged at the end so their closed geometry is preserved. GCode re-chains the
    // support extrusions by proximity at print time, so putting them first is safe.
    let loop_entities = detach_extrusion_loops(extrusions_in_out);
    if extrusions_in_out.is_empty() {
        // Nothing left to modulate, hand the loops back and bail out.
        prepend_extrusion_entities(extrusions_in_out, loop_entities);
        return Ok(());
    }

    // Get the initial extrusion parameters.
    let (extrusion_role, extrusion_width, template): (ExtrusionRole, f32, ExtrusionPathFragment) = match &extrusions_in_out[0] {
        ExtrusionEntityType::Path(path) => (
            path.role,
            path.width as f32,
            ExtrusionPathFragment { polylines: Vec::new(), mm3_per_mm: path.mm3_per_mm, width: path.width as f32, height: path.height as f32 },
        ),
        _ => {
            // Defensive bail-out: the list contains an unexpected entity type. Skip the
            // modulation and hand the loops back rather than dereferencing a null pointer.
            prepend_extrusion_entities(extrusions_in_out, loop_entities);
            return Ok(());
        }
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

    // Hand the untouched loop entities back, in front of the modulated paths.
    prepend_extrusion_entities(extrusions_in_out, loop_entities);
    Ok(())
}

/// SupportCommon.cpp:1885-1960, the lambda `extrude_interface` of generate_support_toolpaths().
#[allow(clippy::too_many_arguments)]
fn extrude_interface(
    layer_ex: &mut SupportGeneratorLayerExtruded,
    interface_layer_type: InterfaceLayerType,
    layer_storage: &SupportGeneratorLayerStorage,
    fillers: &mut SupportFillers,
    config: &pf::PrintObjectConfig,
    support_params: &SupportParameters,
    support_layer: &pf::SupportLayer,
    support_layer_id: usize,
    interface_angles: &[f32],
    angles: &[f32],
    link_max_length_factor: f64,
) -> FlowResult<()> {
    if !layer_ex.empty(layer_storage) && !layer_ex.polygons_to_extrude(layer_storage).is_empty() {
        let layer = &layer_storage[layer_ex.layer.unwrap()];
        let interface_as_base = interface_layer_type == InterfaceLayerType::InterfaceAsBase;
        let raft_contact = interface_layer_type == InterfaceLayerType::RaftContact;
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
            interface_angles[support_layer_id % interface_angles.len()]
        };
        let density: f64 = if raft_contact {
            support_params.raft_interface_density
        } else if interface_as_base {
            support_params.support_density
        } else {
            support_params.interface_density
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
        let mut interface_areas: ExPolygons = cu::union_safety_offset_ex(layer_ex.polygons_to_extrude(layer_storage));

        // Snapmaker: Generate perimeter loop before interface infill for better surface connection.
        // Applies to true interface layers (not InterfaceAsBase or raft contact).
        if !interface_as_base && !raft_contact && config.boolean("support_transition_perimeter") {
            // `offset_ex(interface_areas, delta, jtSquare)`
            let perimeter_area =
                cu::offset_ex_expolygons(&interface_areas, -0.5f32 * interface_flow.scaled_spacing() as f32, JoinType::jtSquare, cu::DEFAULT_MITER_LIMIT);
            let mut perimeter_loops: Polygons = Vec::new();
            for expoly in perimeter_area {
                perimeter_loops.push(expoly.contour);
                perimeter_loops.extend(expoly.holes);
            }
            if !perimeter_loops.is_empty() {
                extrusion_entities_append_loops(
                    &mut layer_ex.extrusions,
                    perimeter_loops,
                    ExtrusionRole::SupportMaterialInterface,
                    interface_flow.mm3_per_mm()? as f32 as f64,
                    interface_flow.width() as f32,
                    interface_flow.height() as f32,
                );
            }
            // Inset the fill area by one line width to leave room for the perimeter.
            interface_areas = cu::offset_ex_expolygons(&interface_areas, -(interface_flow.scaled_width() as f32), JoinType::jtSquare, cu::DEFAULT_MITER_LIMIT);
        }

        if !interface_areas.is_empty() {
            fill_expolygons_generate_paths(
                // Destination
                &mut layer_ex.extrusions,
                // Regions to fill
                interface_areas,
                // Filler and its parameters
                filler,
                density as f32,
                // Extrusion parameters
                if interface_as_base { ExtrusionRole::SupportMaterial } else { ExtrusionRole::SupportMaterialInterface },
                &interface_flow,
            )?;
        }
    }
    Ok(())
}

/// SupportCommon.cpp:1547-2180 `void generate_support_toolpaths(SupportLayerPtrs &support_layers, const PrintObjectConfig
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
    fill_factory: &dyn SupportFillFactory,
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

    let support_interface_pattern = config.int("support_interface_pattern");
    let mut interface_angles: Vec<f32> = Vec::new();
    if support_interface_pattern == enums::SupportMaterialInterfacePattern::SmipRectilinearInterlaced as i32
        || support_interface_pattern == enums::SupportMaterialInterfacePattern::SmipAuto as i32
    {
        interface_angles.push(support_params.base_angle);
    }
    interface_angles.push(support_params.interface_angle);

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

        let mut filler_interface = fill_factory.new_from_type(support_params.raft_interface_fill_pattern);
        let mut filler_support = fill_factory.new_from_type(support_params.base_fill_pattern);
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
        let support_interface_top_layers = config.int("support_interface_top_layers");
        let support_interface_bottom_layers = config.int("support_interface_bottom_layers");
        let fill_type_first_layer = InfillPattern::Rectilinear;
        for support_layer_id in n_raft_layers..support_layers.len() {
            // The range of the layer: `range.begin()` is `support_layer_id`.
            // Indices of the 1st layer in their respective container at the support layer height.
            let mut idx_layer_bottom_contact: isize = -1;
            let mut idx_layer_top_contact: isize = -1;
            let mut idx_layer_intermediate: isize = -1;
            let mut idx_layer_interface: isize = -1;
            let mut idx_layer_base_interface: isize = -1;
            let mut fillers = SupportFillers {
                filler_interface: fill_factory.new_from_type(support_params.contact_fill_pattern),
                // range.begin() == 0 && support_params.contact_fill_pattern != fill_type_first_layer
                filler_first_layer_ptr: if support_layer_id == 0 && support_params.contact_fill_pattern != fill_type_first_layer {
                    Some(fill_factory.new_from_type(fill_type_first_layer))
                } else {
                    None
                },
                // range.begin() == n_raft_layers && config.support_interface_top_layers.value == 0
                filler_raft_contact_ptr: if support_layer_id == n_raft_layers && support_interface_top_layers == 0 {
                    Some(fill_factory.new_from_type(support_params.raft_interface_fill_pattern))
                } else {
                    None
                },
                filler_base_interface: if base_interface_layers.is_empty() {
                    None
                } else {
                    Some(fill_factory.new_from_type(if support_params.interface_density > 0.95 || support_params.with_sheath {
                        InfillPattern::Rectilinear
                    } else {
                        InfillPattern::SupportBase
                    }))
                },
                filler_support: fill_factory.new_from_type(support_params.base_fill_pattern),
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
            let support_interface_angle: f32 = if support_params.support_style == enums::SupportMaterialStyle::SmsGrid as i32
                || support_interface_pattern == enums::SupportMaterialInterfacePattern::SmipRectilinear as i32
            {
                support_params.interface_angle
            } else {
                support_params.raft_interface_angle(support_layer.interface_id())
            };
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
            if support_interface_top_layers == 0 {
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
            if (support_interface_top_layers == 0 || support_interface_bottom_layers == 0) && support_params.can_merge_support_regions {
                let (base_layer, bottom_contact_layer) = layer_cache_pair(&mut layer_cache.layers, LC_BASE, LC_BOTTOM_CONTACT);
                if base_layer.could_merge(bottom_contact_layer, layer_storage) {
                    base_layer.merge(bottom_contact_layer, layer_storage);
                } else if base_layer.empty(layer_storage)
                    && !bottom_contact_layer.empty(layer_storage)
                    && !layer_storage[bottom_contact_layer.layer.unwrap()].bridging
                {
                    base_layer.assign(bottom_contact_layer);
                }
            } else if {
                let (bottom_contact_layer, top_contact_layer) = layer_cache_pair(&mut layer_cache.layers, LC_BOTTOM_CONTACT, LC_TOP_CONTACT);
                bottom_contact_layer.could_merge(top_contact_layer, layer_storage)
            } && !raft_layer
            {
                let (top_contact_layer, bottom_contact_layer) = layer_cache_pair(&mut layer_cache.layers, LC_TOP_CONTACT, LC_BOTTOM_CONTACT);
                top_contact_layer.merge(bottom_contact_layer, layer_storage);
            } else {
                let (bottom_contact_layer, interface_layer) = layer_cache_pair(&mut layer_cache.layers, LC_BOTTOM_CONTACT, LC_INTERFACE);
                if bottom_contact_layer.could_merge(interface_layer, layer_storage) {
                    bottom_contact_layer.merge(interface_layer, layer_storage);
                }
            }

            // Top and bottom contacts, interface layers.
            let top_interfaces: bool = support_interface_top_layers != 0;
            let bottom_interfaces: bool = top_interfaces && support_interface_bottom_layers != 0;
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
                (LC_INTERFACE, if top_interfaces { InterfaceLayerType::Interface } else { InterfaceLayerType::InterfaceAsBase }),
            ] {
                extrude_interface(
                    &mut layer_cache.layers[item],
                    interface_layer_type,
                    layer_storage,
                    &mut fillers,
                    config,
                    support_params,
                    support_layer,
                    support_layer_id,
                    &interface_angles,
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
                filler.fill_mut().angle = if layer.up {
                    (interface_angles[(support_layer_id + 1) % interface_angles.len()] as f64 + FRAC_PI_2) as f32
                } else {
                    (angles[if support_layer_id == 0 { 0 } else { (support_layer_id - 1) % angles.len() }] as f64 + FRAC_PI_2) as f32
                };
                filler.fill_mut().spacing = support_params.support_material_interface_flow.spacing();
                filler.fill_mut().link_max_length = scale_(filler.fill().spacing * link_max_length_factor / support_params.interface_density) as Coord;
                let regions = cu::union_safety_offset_ex(base_interface_layer.polygons_to_extrude(layer_storage));
                fill_expolygons_generate_paths(
                    // Destination
                    &mut base_interface_layer.extrusions,
                    // Regions to fill
                    regions,
                    // Filler and its parameters
                    filler,
                    support_params.interface_density as f32,
                    // Extrusion parameters
                    ExtrusionRole::SupportTransition,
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
                if base_bottom_z < EPSILON {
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
                } else if support_params.support_style == enums::SupportMaterialStyle::SmsTreeOrganic as i32
                                    && (support_base_pattern == enums::SupportMaterialPattern::SmpNone as i32 || support_base_pattern == enums::SupportMaterialPattern::SmpDefault as i32)
                                {
                    // Orca: A special case for the hollow Organic supports
                                        // Orca: If the tree supports are too tall, use a double wall to make it stronger
                    let mut support_params2 = support_params.clone();
                    if support_layer_print_z > 100.0 {
                        support_params2.tree_branch_diameter_double_wall_area_scaled = 0.1;
                    }
                    {
                        let polygons = layer_cache.layers[LC_BASE].polygons_to_extrude(layer_storage).clone();
                        tree_supports_generate_paths(&mut layer_cache.layers[LC_BASE].extrusions, &polygons, &flow, &support_params2)?;
                    }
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
            let mut f = fill_factory.new_from_type(support_params.ironing_pattern);
            {
                let support_layer = &support_layers[support_layer_id];
                let f = f.fill_mut();
                f.bounding_box = bbox_object;
                f.layer_id = support_layer.layer.id();
                f.z = support_layer.layer.print_z;
                f.overlap = 0.;
                f.angle = layer_cache.ironing_angle;
                f.spacing = support_params.ironing_spacing as f64;
                f.link_max_length = scale_(3. * f.spacing) as Coord;
            }

            let mut polys_to_iron: ExPolygons = cu::union_safety_offset_ex(&layer_cache.polys_to_iron);
            layer_cache.polys_to_iron.clear();

            // Find the layer above that directly overlaps current layer, clip the overlapped part
            if support_layer_id < support_layers.len() - 1 {
                let upper_layer = &support_layers[support_layer_id + 1];
                if !upper_layer.support_islands.is_empty() && upper_layer.layer.bottom_z() <= support_layers[support_layer_id].layer.print_z + EPSILON {
                    polys_to_iron = cu::diff_ex_ee(&polys_to_iron, &upper_layer.support_islands, No);
                }
            }

            fill_expolygons_generate_paths(
                // Destination
                &mut support_layers[support_layer_id].support_fills.entities,
                // Regions to fill
                polys_to_iron,
                // Filler and its parameters
                f.as_mut(),
                1.,
                // Extrusion parameters
                ExtrusionRole::Ironing,
                &support_params.ironing_flow,
            )?;
        }
    }
    Ok(())
}

/// SupportCommon.hpp:163-208 `template<typename CollisionPolyType> ExPolygons safe_offset_inc(const ExPolygons &me, coord_t
/// distance, const CollisionPolyType &collision, coord_t safe_step_size, coord_t last_step_offset_without_check, size_t
/// min_amount_offset)` with an ExPolygons collision: offsets the area in steps so that it does not pass through the collision.
/// It differs from Bambu Studio's in its first union (`union_ex(me)`, where Bambu Studio has `safe_union(me)`) and in the
/// width of coord_t (64 bits), which carries the arithmetic of the steps.
pub fn safe_offset_inc(
    me: &[libslic3r::geometry::ExPolygon],
    distance: Coord,
    collision: &[libslic3r::geometry::ExPolygon],
    safe_step_size: Coord,
    last_step_offset_without_check: Coord,
    min_amount_offset: usize,
) -> ExPolygons {
    use libslic3r::support::tree_support::{expolygons_simplify, get_extents_expolygons};
    let mut do_final_difference = last_step_offset_without_check == 0;
    let mut ret: ExPolygons = cu::union_ex_expolygons(me); // ensure sane input

    let mut collision_trimmed_buffer: Polygons = Vec::new();
    macro_rules! collision_trimmed {
        () => {{
            if collision_trimmed_buffer.is_empty() && !collision.is_empty() {
                // `get_extents(ret).inflated(std::max<coord_t>(0, distance) + SCALED_EPSILON)`: inflated(coordf_t) makes
                // `Point v(delta, delta)`, which rounds
                let delta = ((0 as Coord).max(distance) as f64 + crate::libslic3r::scaled_epsilon()).point_round() as Coord;
                let mut bbox = get_extents_expolygons(&ret);
                bbox.min = Point::new(bbox.min.x - delta, bbox.min.y - delta);
                bbox.max = Point::new(bbox.max.x + delta, bbox.max.y + delta);
                collision_trimmed_buffer = libslic3r::clipper_utils::clip_clipper_polygons_with_subject_bbox_expolygons(collision, &bbox, false);
            }
            &collision_trimmed_buffer
        }};
    }
    // scaled<float>(0.01), the arc tolerance of jtRound
    let arc_tolerance = scale_(0.01) as f32 as f64;
    // scaled<double>(0.015)
    let simplify_tolerance = scale_(0.015);

    if distance == 0 {
        return if do_final_difference { cu::diff_ex_ep(&ret, collision_trimmed!(), cu::ApplySafetyOffset::No) } else { cu::union_ex_expolygons(&ret) };
    }
    if safe_step_size < 0 || last_step_offset_without_check < 0 {
        return if do_final_difference { cu::diff_ex_ep(&ret, collision_trimmed!(), cu::ApplySafetyOffset::No) } else { cu::union_ex_expolygons(&ret) };
    }

    let mut step_size: Coord = safe_step_size;
    // `int steps`
    let mut steps: i32 =
        if distance > last_step_offset_without_check { ((distance - last_step_offset_without_check) / step_size) as i32 } else { 0 };
    if distance - steps as Coord * step_size > last_step_offset_without_check {
        if (steps as Coord + 1) * step_size <= distance {
            steps += 1;
        } else {
            do_final_difference = true;
        }
    }
    if steps + ((distance < last_step_offset_without_check || (distance % step_size) != 0) as i32) < min_amount_offset as i32 && min_amount_offset > 1 {
        // `distance / min_amount_offset`: the division is unsigned (size_t)
        step_size = ((distance as u64) / min_amount_offset as u64) as Coord;
        if step_size >= safe_step_size {
            step_size = safe_step_size;
            steps = min_amount_offset as i32;
        } else {
            steps = (distance / step_size) as i32;
        }
    }
    for i in 0..steps {
        ret = cu::diff_ex_ep(&cu::offset_ex_expolygons(&ret, step_size as f32, JoinType::jtRound, arc_tolerance), collision_trimmed!(), cu::ApplySafetyOffset::No);
        if i % 10 == 7 {
            ret = expolygons_simplify(&ret, simplify_tolerance);
        }
    }
    let last_offset: f32 = (distance - steps as Coord * step_size) as f32;
    if last_offset as f64 > crate::libslic3r::scaled_epsilon() {
        ret = cu::offset_ex_expolygons(&ret, (distance - steps as Coord * step_size) as f32, JoinType::jtRound, arc_tolerance);
    }
    ret = expolygons_simplify(&ret, simplify_tolerance);

    if do_final_difference {
        ret = cu::diff_ex_ep(&ret, collision_trimmed!(), cu::ApplySafetyOffset::No);
    }
    cu::union_ex_expolygons(&ret)
}

/// FillBase.cpp:41-79 `Fill* Fill::new_from_type(const InfillPattern type)` of Snapmaker Orca for the support code, which
/// takes its fillers through `SupportFillFactory` (the FIDELITY-NOTE at `libslic3r::support::support_common::SupportFill`).
/// The fillers are Snapmaker Orca's own (`crate::fill_base::Fill`); FillHoneycomb, for one, joins its lines with
/// `chain_or_connect_infill()` (FillHoneycomb.cpp:85, FillBase.cpp:2097-2107), which connects a single line as well.
pub struct FillFactory;

impl SupportFillFactory for FillFactory {
    fn new_from_type(&self, pattern: InfillPattern) -> Box<dyn SupportFill> {
        Box::new(SupportFiller(crate::fill_base::Fill::new_from_type(fill_infill_pattern(pattern))))
    }
}

/// The pattern of Snapmaker Orca's `enum InfillPattern` (PrintConfig.hpp:67-78) of the same name. Those the support code
/// cannot ask for in Snapmaker Orca, having no such pattern, are the `default:` of FillBase.cpp:77.
fn fill_infill_pattern(pattern: InfillPattern) -> crate::infill_pattern::InfillPattern {
    use crate::infill_pattern::InfillPattern as S;
    match pattern {
        InfillPattern::Concentric => S::Concentric,
        InfillPattern::Rectilinear => S::Rectilinear,
        InfillPattern::Grid => S::Grid,
        InfillPattern::Line => S::Line,
        InfillPattern::Cubic => S::Cubic,
        InfillPattern::Triangles => S::Triangles,
        InfillPattern::Stars => S::Stars,
        InfillPattern::Gyroid => S::Gyroid,
        InfillPattern::Honeycomb => S::Honeycomb,
        InfillPattern::AdaptiveCubic => S::AdaptiveCubic,
        InfillPattern::Monotonic => S::Monotonic,
        InfillPattern::MonotonicLine => S::MonotonicLine,
        InfillPattern::AlignedRectilinear => S::AlignedRectilinear,
        InfillPattern::Honeycomb3D => S::Honeycomb3D,
        InfillPattern::HilbertCurve => S::HilbertCurve,
        InfillPattern::ArchimedeanChords => S::ArchimedeanChords,
        InfillPattern::OctagramSpiral => S::OctagramSpiral,
        InfillPattern::SupportCubic => S::SupportCubic,
        InfillPattern::SupportBase => S::SupportBase,
        InfillPattern::ConcentricInternal => S::ConcentricInternal,
        InfillPattern::Lightning => S::Lightning,
        InfillPattern::CrossHatch => S::CrossHatch,
        InfillPattern::ZigZag => S::ZigZag,
        InfillPattern::CrossZag => S::CrossZag,
        InfillPattern::LockedZag => S::LockedZag,
        // FillBase.cpp:77  default: throw Slic3r::InvalidArgument("unknown type");
        InfillPattern::FloatingConcentric
        | InfillPattern::Lattice2D
        | InfillPattern::IroningArchimedeanSpiral
        | InfillPattern::GlobalMonotonicLine => panic!("Fill::new_from_type({pattern:?}): unknown type (FillBase.cpp:77)"),
    }
}

/// A filler of Snapmaker Orca (`crate::fill_base::Fill`) behind `SupportFill`. Nothing in generate_support_toolpaths() or
/// TreeSupport::generate_toolpaths() sets its octree, its lightning generator or its configs, so they stay null.
pub struct SupportFiller(crate::fill_base::Fill<'static>);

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

/// FillBase.hpp:48-111 `struct FillParams` as the support code filled it: the members it holds in the shared crate's
/// `FillParams`, and the defaults of FillBase.hpp for the members only Snapmaker Orca has.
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
        pattern: fill_infill_pattern(params.pattern),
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
