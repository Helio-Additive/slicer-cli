//! TreeSupport.cpp:2099-2899 of OrcaSlicer: the areas of the support layers from the nodes of the trees.

use super::{belt_floor, offset_ex, offset_ex_of, scale_};
use crate::print_config::enums::{DraftShield, SupportMaterialInterfacePattern, SupportMaterialStyle};
use crate::print_region::bridging_height_avg;
use crate::support::support_parameters::number_of_support_interface_bottom_layers;
use libslic3r::geometry::{BoundingBox, ExPolygon, ExPolygons, Polygon, Polygons};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::EPSILON;
use libslic3r::print::faithful as pf;
use libslic3r::print_config::InfillPattern;
use libslic3r::support::support_common::cu;
use libslic3r::support::support_material::collect_region_slices_by_type;
use libslic3r::support::support_material::material::{SupportFloor, NO_OVERLAP_XY_GAP, SHARP_TAIL_XY_GAP, SSOP_JT, SSOP_ML};
use libslic3r::support::tree_support::{append, avoid_object_remove_extra_small_parts, cx, expolygons_simplify, get_extents_expolygons, point_from_f64, to_polygons, NodeId, SupportNode, TreeNodeType, TreeSupport};
use libslic3r::surface::SurfaceType;
use libslic3r::{Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::print_object::has_brim;
use libslic3r_snapmaker::support::tree_support::{draw_circles_get_collision, draw_circles_node_circle, drop_empty_support_layers, make_lightning_generator, move_holes_to_contours};
use pf::{SupportLayerAreaGroup, SupportLayerAreaType};

/// TreeSupport.hpp `const coordf_t MAX_BRANCH_RADIUS_FIRST_LAYER = 12.0;`
const MAX_BRANCH_RADIUS_FIRST_LAYER: f64 = 12.0;
/// TreeSupport.hpp `const coordf_t MIN_BRANCH_RADIUS_FIRST_LAYER = 2.0;`
const MIN_BRANCH_RADIUS_FIRST_LAYER: f64 = 2.0;

/// ClipperUtils.hpp `closing_ex(expolygons, delta)`: `offset2_ex(expolygons, delta, -delta)`
fn closing_ex(expolygons: &[ExPolygon], delta: f64) -> ExPolygons {
    cx::offset2_ex(expolygons, delta as f32, -(delta as f32), cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT)
}

/// `diff_ex(subject, ClipperUtils::clip_clipper_polygons_with_subject_bbox(clip, get_extents(subject)))`
fn diff_ex_in_bbox(subject: &[ExPolygon], clip: &[ExPolygon]) -> ExPolygons {
    cx::diff_ex_polygons(subject, &cx::clip_clipper_polygons_with_subject_bbox(clip, &get_extents_expolygons(subject)))
}

/// TreeSupport.cpp:2114-2127 the lambda `is_layers_overlap` of get_trim_support_regions()
fn is_layers_overlap(support_layer: &Layer, object_layer: &Layer, bridging_height: f64) -> bool {
    if (support_layer.print_z - object_layer.print_z).abs() < EPSILON {
        return true;
    }
    let object_lh = if bridging_height > EPSILON { bridging_height } else { object_layer.height };
    if support_layer.print_z < object_layer.print_z && support_layer.print_z > object_layer.print_z - object_lh {
        return true;
    }
    support_layer.print_z > object_layer.print_z && support_layer.bottom_z() < object_layer.print_z - EPSILON
}

/// TreeSupport.cpp:2099-2173 `Polygons TreeSupport::get_trim_support_regions(const PrintObject& object, SupportLayer*
/// support_layer_ptr, const coordf_t gap_extra_above, const coordf_t gap_extra_below, const coordf_t gap_xy)` of the
/// support layer `support_layer`.
fn get_trim_support_regions(this: &TreeSupport<'_>, support_layer: usize, gap_extra_above: f64, gap_extra_below: f64, gap_xy: f64) -> Polygons {
    let object = &*this.m_object;
    let gap_xy_scaled = scale_(gap_xy);
    let support_layer = &object.m_support_layers[support_layer].layer;
    let layers = object.layers();
    let top = support_layer.print_z + gap_extra_above - EPSILON;

    // Find the overlapping object layers including the extra above / below gap.
    let z_threshold = support_layer.bottom_z() - gap_extra_below + EPSILON;
    let mut i = Layer::idx_higher_or_equal(layers, usize::MAX, |layer: &Layer| layer.print_z >= z_threshold);
    // Collect all the object layers intersecting with this layer.
    let mut polygons_trimming: Polygons = Vec::new();
    while i < layers.len() {
        let object_layer = &layers[i];
        if object_layer.bottom_z() > top {
            break;
        }

        let is_overlap = is_layers_overlap(support_layer, object_layer, 0.);
        let sharp_tails = this.layer_sharp_tails.get(i).map_or(&[][..], |tails| &tails[..]);
        for expoly in &object_layer.lslices {
            // BBS
            let is_sharptail = !cx::intersection_ex(std::slice::from_ref(expoly), sharp_tails).is_empty();
            let trimming_offset = if is_sharptail {
                scale_(SHARP_TAIL_XY_GAP)
            } else if is_overlap {
                gap_xy_scaled
            } else {
                scale_(NO_OVERLAP_XY_GAP)
            };
            polygons_trimming.extend(cu::offset_expolygon(expoly, trimming_offset as f32, SSOP_JT, SSOP_ML));
        }
        i += 1;
    }
    if !this.m_slicing_params.zero_gap_interface_top && object.config().boolean("thick_bridges") {
        // Collect all bottom surfaces, which will be extruded with a bridging flow.
        while i < layers.len() {
            let object_layer = &layers[i];
            let mut some_region_overlaps = false;
            for region in object_layer.regions() {
                let print_region = object.printing_region(region.region_id());
                let bridging_height = bridging_height_avg(this.m_print.config(), print_region.borrow().config());
                if object_layer.print_z - bridging_height > top {
                    break;
                }
                some_region_overlaps = true;

                let is_overlap = is_layers_overlap(support_layer, object_layer, bridging_height);
                let trimming_offset = if is_overlap { gap_xy_scaled } else { scale_(NO_OVERLAP_XY_GAP) };
                let bottom_bridges: ExPolygons = region.fill_surfaces.filter_by_type(SurfaceType::BottomBridge).iter().map(|s| s.expolygon.clone()).collect();
                polygons_trimming.extend(cu::offset_expolygons(&bottom_bridges, trimming_offset as f32, SSOP_JT, SSOP_ML));
            }
            if !some_region_overlaps {
                break;
            }
            i += 1;
        }
    }

    polygons_trimming
}

/// What the bottom interfaces and gaps of a layer leave: TreeSupport.cpp:2448-2584.
#[derive(Default)]
struct BottomInterfaces {
    base_areas: ExPolygons,
    floor_areas: ExPolygons,
    floor_interface_as_base: bool,
}

/// TreeSupport.cpp:2443-2584, the part of draw_circles() for the layer `layer_nr`: the bottom interface and the bottom gap,
/// anchored to the true contact of the support with the model. First the real contact below is found, then there are
///   - an empty gap below (contact_z + gap)
///   - exactly N interface layers above that
fn bottom_interfaces(this: &TreeSupport<'_>, layer_nr: usize, base_areas: &[ExPolygon], bottom_interface_layers: usize) -> BottomInterfaces {
    let bottom_gap_height = this.m_slicing_params.gap_object_support;
    let interface_height = if bottom_interface_layers > 0 { bottom_interface_layers as f64 * this.m_slicing_params.layer_height } else { 0. };
    let (layer_top_z, layer_bottom_z) = {
        let layer = &this.m_object.m_support_layers[layer_nr + this.m_raft_layers].layer;
        (layer.print_z, layer.bottom_z())
    };
    // The object layers from this one down, with their TOP and BOTTOM surfaces.
    let obj_layer_nr = this.m_ts_data.layer_heights[layer_nr].obj_layer_nr;
    let surfaces_below: Vec<(f64, Polygons)> = (0..=obj_layer_nr)
        .rev()
        .map(|idx| {
            let below_layer = this.m_object.get_layer(idx as i32);
            let mut surf_union = collect_region_slices_by_type(below_layer, SurfaceType::Top);
            surf_union.extend(collect_region_slices_by_type(below_layer, SurfaceType::Bottom));
            (below_layer.print_z, surf_union)
        })
        .filter(|(_, surf_union)| !surf_union.is_empty())
        .collect();

    let mut out = BottomInterfaces::default();
    for comp in base_areas {
        let mut comp_poly: ExPolygons = vec![comp.clone()];

        // Search downward for object layers whose TOP/BOTTOM surfaces intersect this component; the bands are taken by
        // rising z (every layer has its own z).
        let bands: Vec<&(f64, Polygons)> = surfaces_below.iter().rev().filter(|(_, surf_union)| !cx::intersection_ex_polygons(&comp_poly, surf_union).is_empty()).collect();
        if bands.is_empty() {
            append(&mut out.base_areas, comp_poly);
            continue;
        }

        let mut interface_id_set = false;
        let mut any_gap_cleared = false;
        for (band_z, band_surfaces) in bands {
            let band_iface_start = band_z + bottom_gap_height;
            // band_applies
            if !(layer_top_z >= band_z - EPSILON) {
                continue;
            }

            // Inside the gap: remove only the part overlapping the contact surface, keep the rest.
            if bottom_gap_height > EPSILON && layer_bottom_z < band_iface_start - EPSILON {
                any_gap_cleared = true;
                comp_poly = cx::diff_ex_polygons(&comp_poly, band_surfaces);
            }

            // Overlaps interface band
            if bottom_interface_layers > 0 && layer_bottom_z >= band_iface_start - EPSILON && layer_bottom_z < band_iface_start + interface_height - EPSILON {
                if !interface_id_set {
                    let mut first_interface_layer = layer_nr;
                    while first_interface_layer > 0 {
                        if this.m_ts_data.layer_heights[first_interface_layer - 1].print_z <= band_iface_start + EPSILON {
                            break;
                        }
                        first_interface_layer -= 1;
                    }
                    // ORCA: Use support-layer index for base-interface selection (robust with independent heights).
                    let num_bottom_base_interface_layers = this.m_support_params.num_bottom_base_interface_layers;
                    if num_bottom_base_interface_layers > 0 {
                        let bottom_interface_idx = (layer_nr as i32 - first_interface_layer as i32).max(0);
                        let bottom_base_start_idx = (bottom_interface_layers as i32 - num_bottom_base_interface_layers as i32).max(0);
                        out.floor_interface_as_base = bottom_interface_idx >= bottom_base_start_idx;
                    }
                    interface_id_set = true;
                }

                let mut band_ex = cx::union_ex_polygons(band_surfaces);
                if !band_ex.is_empty() {
                    let comp_margin = offset_ex(&comp_poly, scale_(this.m_support_params.support_extrusion_width));
                    band_ex = cx::intersection_ex(&band_ex, &comp_margin);
                }
                let comp_interface = if band_ex.is_empty() { Vec::new() } else { cx::intersection_ex(&comp_poly, &band_ex) };
                if !comp_interface.is_empty() {
                    comp_poly = cx::diff_ex(&comp_poly, &offset_ex(&comp_interface, 10.));
                    append(&mut out.floor_areas, comp_interface);
                }
            }
        }

        if any_gap_cleared && comp_poly.is_empty() {
            continue;
        }
        append(&mut out.base_areas, comp_poly);
    }
    out
}

/// TreeSupport.cpp:2586-2612, the part of draw_circles() for the first layer of a hybrid tree: the expansion of the first
/// layer belongs only to the normal support, which `area_poly` holds.
fn expand_first_layer(this: &TreeSupport<'_>, base_areas: &[ExPolygon], area_poly: &[ExPolygon], expansion: f64) -> ExPolygons {
    let mut expanded_base_areas: ExPolygons = Vec::new();
    let inflate_factor_1st_layer = scale_(expansion) as f32;
    let trimming = cu::offset_expolygons(&this.m_object.layers()[0].lslices, scale_(this.m_support_params.gap_xy_first_layer) as f32, SSOP_JT, SSOP_ML);
    // Orca: Match normal support expansion: grow in steps and re-trim against the object each time.
    let nsteps = 5.max((inflate_factor_1st_layer / this.m_support_params.first_layer_flow.scaled_width() as f32).ceil() as i32);
    let step = inflate_factor_1st_layer / nsteps as f32;
    for expoly in base_areas {
        if cx::overlaps_expolygons(std::slice::from_ref(expoly), area_poly) {
            // normal support in Hybrid mode
            let mut expanded = to_polygons(std::slice::from_ref(expoly));
            for _ in 0..nsteps {
                expanded = cu::diff(&cu::expand(&expanded, step, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT), &trimming, cu::ApplySafetyOffset::No);
            }
            append(&mut expanded_base_areas, cx::union_ex_polygons(&expanded));
        } else {
            expanded_base_areas.push(expoly.clone());
        }
    }
    cx::intersection_ex(&expanded_base_areas, std::slice::from_ref(&this.m_machine_border))
}

/// TreeSupport.cpp:2673-2682: the holes smaller than 2 mm in both directions go.
fn erase_small_holes(expoly: &mut ExPolygon) {
    expoly.holes.retain(|hole| {
        let bbox_size = BoundingBox::from_points(&hole.points).size();
        !((bbox_size.x as f64) < scale_(2.) && (bbox_size.y as f64) < scale_(2.))
    });
}

/// TreeSupport.cpp:2175-2899 `void TreeSupport::draw_circles()`
///
/// FIDELITY-NOTE: the tbb::parallel_for over the layers writes per layer state only; here the layers are taken in order.
/// `print->objects()` is `m_print.objects()` and the object under work, which the caller holds apart from the Print.
pub(super) fn draw_circles(this: &mut TreeSupport<'_>) -> Result<()> {
    let print = this.m_print;
    let config = this.m_object.config();
    let branch_radius = config.float("tree_support_branch_diameter") / 2.;
    let branch_radius_scaled = scale_(branch_radius);
    let on_buildplate_only = config.boolean("support_on_build_plate_only");

    // Use square support if there are too many nodes per layer because circle support needs much longer time to compute
    // Hower circle support can be printed faster, so we prefer circle for fewer nodes case.
    let square_support = this.avg_node_per_layer > 200;
    let circle_resolution = if square_support { 4 } else { 100 }; // The number of vertices in each circle.

    //Pre-generate a circle with correct diameter so that we don't have to recompute those (co)sines every time.
    let mut branch_circle = Polygon::new();
    for i in 0..circle_resolution {
        let turn = i as f64 / circle_resolution as f64;
        let angle = if square_support {
            turn.mul_add(std::f64::consts::TAU, std::f64::consts::FRAC_PI_4) + this.nodes_angle as f64
        } else {
            turn * std::f64::consts::TAU
        };
        // cos(angle) and sin(angle) of one argument: one `__sincos_stret` call
        let (sin_a, cos_a) = libslic3r::clipper::sin_cos(angle);
        branch_circle.points.push(point_from_f64(cos_a * branch_radius_scaled, sin_a * branch_radius_scaled));
    }

    // Performance optimization. Only generate lslices for brim and skirt.
    let brim_skirt_layers = {
        let objects = || print.objects().iter().chain(std::iter::once(&*this.m_object));
        // Print.cpp `bool Print::has_infinite_skirt() const`
        let has_infinite_skirt = print.config().int("draft_shield") == DraftShield::DsEnabled as i32 && print.config().int("skirt_loops") > 0;
        let skirt_height = print.config().int("skirt_height") as i64 as usize;
        let skirt_layers = |object: &pf::PrintObject| if has_infinite_skirt { object.layer_count() } else { skirt_height.min(object.layer_count()) };
        objects().map(skirt_layers).fold(usize::from(objects().any(|object| has_brim(object, print))), usize::max)
    };

    // generate areas
    let top_interface_layers = this.m_support_params.num_top_interface_layers as usize;
    let top_base_interface_layers = (this.m_support_params.num_top_base_interface_layers as i32).min(if top_interface_layers > 0 { top_interface_layers as i32 - 1 } else { 0 });
    let bottom_interface_layers = number_of_support_interface_bottom_layers(config) as i64 as usize;
    let nozzle_diameter = print.config().float_at("nozzle_diameter", 0);
    let line_width = config.float_or_percent("support_line_width").get_abs_value(nozzle_diameter);
    let line_width_scaled = scale_(line_width);
    let with_lightning_infill = this.m_support_params.base_fill_pattern == InfillPattern::Lightning;
    let support_extrusion_width = this.m_support_params.support_extrusion_width;
    let tree_brim_width = config.float("tree_support_brim_width") as f32;
    let tree_support_auto_brim = config.boolean("tree_support_auto_brim");
    let hybrid = this.m_support_params.support_style == SupportMaterialStyle::SmsTreeHybrid as i32;
    let raft_first_layer_expansion = config.float("raft_first_layer_expansion");
    let interlaced = config.int("support_interface_pattern") == SupportMaterialInterfacePattern::SmipRectilinearInterlaced as i32;
    let bottom_gap_height = this.m_slicing_params.gap_object_support;
    // Reinforce branches moving more than half a support-line width between layers.
    // Square the threshold for comparison with the squared XY movement below.
    let max_move_sq = {
        let max_move = scale_(config.float_or_percent("support_line_width").value / 2.);
        max_move * max_move
    };
    let border = std::slice::from_ref(&this.m_machine_border).to_vec();

    if this.m_object.support_layer_count() <= this.m_raft_layers {
        return Ok(());
    }

    // The capacity of the `holes` vector of every area group of a layer, for holePropagationInfos of
    // move_holes_to_contours(): the number of holes each expolygon was made with, before the small ones are erased.
    let mut holes_capacity: Vec<Vec<usize>> = vec![Vec::new(); this.m_object.m_support_layers.len()];

    // Belt floor: the first object layer rests on the tilted, moving belt, so the features that make it stick to a flat bed (the brim of
    // the trees, the expansion of the hybrid trees) are left out.
    let belt = belt_floor(this);
    for layer_nr in 0..this.m_ts_data.layer_heights.len() {
        if (this.canceled)() {
            break;
        }
        let ts_idx = layer_nr + this.m_raft_layers;

        // skip if current layer has no points. This fixes potential crash in get_collision (see jira BBL001-355)
        if this.contact_nodes[layer_nr].is_empty() {
            let layer = &mut this.m_object.m_support_layers[ts_idx].layer;
            layer.print_z = 0.;
            layer.height = 0.;
            continue;
        }

        let obj_layer_nr = this.m_ts_data.layer_heights[layer_nr].obj_layer_nr;
        {
            let layer = &mut this.m_object.m_support_layers[ts_idx].layer;
            layer.print_z = this.m_ts_data.layer_heights[layer_nr].print_z;
            layer.height = this.m_ts_data.layer_heights[layer_nr].height;
            if layer.height < EPSILON {
                continue;
            }
        }

        // The areas of a new support layer are empty.
        let mut base_areas: ExPolygons = Vec::new();
        let mut roof_areas: ExPolygons = Vec::new();
        let mut roof_base_areas: ExPolygons = Vec::new();
        let mut roof_1st_layer: ExPolygons = Vec::new();
        let mut floor_areas: ExPolygons = Vec::new();
        let mut roof_gap_areas: ExPolygons = Vec::new();
        let mut max_layers_above_base: f64 = 0.;
        let mut max_layers_above_roof: f64 = 0.;
        let mut max_layers_above_roof1: f64 = 0.;
        let mut floor_interface_as_base = false;
        let mut extra_wall_areas: ExPolygons = Vec::new();
        let mut collision_sharp_tails: ExPolygons = Vec::new();
        let mut collision_base: ExPolygons = Vec::new();

        //Draw the support areas and add the roofs appropriately to the support roof instead of normal areas.
        let mut area_poly: ExPolygons = Vec::new(); // the polygon node area which will be printed as normal support
        let curr_layer_nodes: Vec<NodeId> = this.contact_nodes[layer_nr].clone();
        for &p_node in &curr_layer_nodes {
            if (this.canceled)() {
                break;
            }

            let node: &SupportNode = &this.m_ts_data.contact_nodes[p_node];
            let expanded_overhang = || -> ExPolygons {
                if node.overhang.contour.points.len() > 100 || node.overhang.holes.len() > 1 {
                    vec![node.overhang.clone()]
                } else {
                    offset_ex_of(&node.overhang, scale_(this.m_ts_data.m_xy_distance))
                }
            };
            let sharp_tail_collision = node.is_sharp_tail && node.distance_to_top <= 0;
            let collision = draw_circles_get_collision(this, if sharp_tail_collision { &mut collision_sharp_tails } else { &mut collision_base }, obj_layer_nr, sharp_tail_collision);
            let mut area: ExPolygons;
            // Generate directly from overhang polygon if one of the following is true:
            // 1) node is a normal part of hybrid support
            // 2) node is virtual
            if node.type_ == TreeNodeType::EPolygon || (node.distance_to_top < 0 && !node.is_sharp_tail) {
                area = cx::diff_clipped(&expanded_overhang(), collision);
                if node.type_ == TreeNodeType::EPolygon {
                    append(&mut area_poly, area.clone());
                }
            } else {
                let mut circle = draw_circles_node_circle(node, &branch_circle, branch_radius, branch_radius_scaled, square_support);
                if obj_layer_nr == 0 && this.m_raft_layers == 0 && belt.is_none() {
                    let brim_width = if !tree_support_auto_brim {
                        tree_brim_width as f64
                    } else {
                        let scale = node.radius / branch_radius;
                        let radius = (node.dist_mm_to_top / (scale * branch_radius)).mul_add(0.5, node.radius);
                        MIN_BRANCH_RADIUS_FIRST_LAYER.max(radius.min(MAX_BRANCH_RADIUS_FIRST_LAYER) - node.radius)
                    };
                    let tmp = cu::offset_polygon(&circle, scale_(brim_width) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
                    if let Some(first) = tmp.into_iter().next() {
                        circle = first;
                    }
                }
                area = avoid_object_remove_extra_small_parts(&ExPolygon::new(circle), collision);

                // merge overhang to get a smoother interface surface
                // Do not merge when buildplate_only is on, because some underneath nodes may have been deleted.
                if top_interface_layers > 0 && node.support_roof_layers_below > 0 && !on_buildplate_only && !node.is_sharp_tail {
                    append(&mut area, expanded_overhang());
                }
            }

            // Use the Pythagorean theorem to compare movement magnitude (dx² + dy²) without a square root.
            let (dx, dy) = (node.movement.x as f64, node.movement.y as f64);
            if node.is_processed && dx * dx + dy * dy > max_move_sq {
                append(&mut extra_wall_areas, area.clone());
            }

            if obj_layer_nr > 0 && node.distance_to_top < 0 {
                append(&mut roof_gap_areas, area);
            } else if obj_layer_nr > 0 && node.support_roof_layers_below == 1 && !node.is_sharp_tail {
                append(&mut roof_1st_layer, area);
                max_layers_above_roof1 = max_layers_above_roof1.max(node.dist_mm_to_top);
            } else if obj_layer_nr > 0 && node.support_roof_layers_below > 1 && !node.is_sharp_tail {
                append(if node.support_roof_layers_below <= top_base_interface_layers { &mut roof_base_areas } else { &mut roof_areas }, area);
                max_layers_above_roof = max_layers_above_roof.max(node.dist_mm_to_top);
            } else {
                append(&mut base_areas, area);
                max_layers_above_base = max_layers_above_base.max(node.dist_mm_to_top);
            }
        }

        // join roof segments
        let collision = draw_circles_get_collision(this, &mut collision_base, obj_layer_nr, false);
        roof_areas = cx::intersection_ex(&cx::diff_clipped(&closing_ex(&roof_areas, line_width_scaled), collision), &border);
        roof_base_areas = cx::intersection_ex(&cx::diff_clipped(&closing_ex(&roof_base_areas, line_width_scaled), collision), &border);
        if !roof_base_areas.is_empty() && !roof_areas.is_empty() {
            roof_base_areas = diff_ex_in_bbox(&roof_base_areas, &roof_areas);
        }
        let first_base_roof_area = roof_areas.len();
        append(&mut roof_areas, roof_base_areas);
        roof_1st_layer = cx::diff_clipped(&closing_ex(&roof_1st_layer, line_width_scaled), collision);

        // roof_1st_layer and roof_areas may intersect, so need to subtract roof_areas from roof_1st_layer
        roof_1st_layer = diff_ex_in_bbox(&roof_1st_layer, &roof_areas);
        roof_1st_layer = cx::intersection_ex(&roof_1st_layer, &border);

        let roofs: ExPolygons = roof_1st_layer.iter().chain(&roof_areas).chain(&roof_gap_areas).cloned().collect();
        base_areas = diff_ex_in_bbox(&base_areas, &roofs);
        base_areas = cx::intersection_ex(&base_areas, &border);

        // Belt floor: clip tree support polygons by the belt surface plane. The print_z of these layers is the one of the object layers,
        // which carries the global Z offset.
        if let Some(belt) = &belt {
            let belt_surface = belt.surface_polygon(this.m_object.m_support_layers[ts_idx].layer.print_z);
            for areas in [&mut base_areas, &mut roof_areas, &mut roof_1st_layer, &mut floor_areas, &mut roof_gap_areas] {
                *areas = cx::diff_ex_polygons(areas, &belt_surface);
            }
        }

        if square_support {
            // simplify support contours
            base_areas = expolygons_simplify(&base_areas, scale_(line_width / 2.));
        }

        if !base_areas.is_empty() && !on_buildplate_only && (bottom_gap_height > EPSILON || bottom_interface_layers > 0) {
            let bottom = bottom_interfaces(this, layer_nr, &base_areas, bottom_interface_layers);
            base_areas = bottom.base_areas;
            floor_areas = bottom.floor_areas;
            floor_interface_as_base = bottom.floor_interface_as_base;
        }

        // Apply the expansion before area_groups and lslices are built so toolpaths and brim avoidance use the same footprint.
        if layer_nr == 0 && this.m_raft_layers == 0 && belt.is_none() && hybrid && raft_first_layer_expansion > 0. {
            base_areas = expand_first_layer(this, &base_areas, &area_poly, raft_first_layer_expansion);
        }

        // Orca: Final tree base polygons may be too close above model surfaces.
        // Enforce bottom Z clearance for non-contact support layers as well.
        if !base_areas.is_empty() {
            let trimming = get_trim_support_regions(this, ts_idx, 0., bottom_gap_height, 0.);
            if !trimming.is_empty() {
                base_areas = cx::diff_ex_polygons(&base_areas, &trimming);
            }
        }

        let mut area_groups: Vec<SupportLayerAreaGroup> = Vec::new();
        for (idx, expoly) in base_areas.iter().enumerate() {
            let expoly = std::slice::from_ref(expoly);
            let mut group = SupportLayerAreaGroup::new(idx, SupportLayerAreaType::BaseType, max_layers_above_base);
            group.need_infill = cx::overlaps_expolygons(expoly, &area_poly);
            group.need_extra_wall = !group.need_infill && !extra_wall_areas.is_empty() && cx::overlaps_expolygons(expoly, &extra_wall_areas);
            area_groups.push(group);
        }
        let mut add_groups = |count: usize, type_: i32, dist_to_top: f64, as_base: &dyn Fn(usize) -> bool| {
            for idx in 0..count {
                let mut group = SupportLayerAreaGroup::new(idx, type_, dist_to_top);
                group.interface_as_base = as_base(idx);
                area_groups.push(group);
            }
        };
        add_groups(roof_areas.len(), SupportLayerAreaType::RoofType, max_layers_above_roof, &|idx| idx >= first_base_roof_area);
        add_groups(floor_areas.len(), SupportLayerAreaType::FloorType, 10000., &|_| floor_interface_as_base);
        add_groups(roof_1st_layer.len(), SupportLayerAreaType::Roof1stLayer, max_layers_above_roof1, &|_| top_base_interface_layers > 0);

        let ts_layer = &mut this.m_object.m_support_layers[ts_idx];
        ts_layer.base_areas = base_areas;
        ts_layer.roof_areas = roof_areas;
        ts_layer.roof_1st_layer = roof_1st_layer;
        ts_layer.floor_areas = floor_areas;
        ts_layer.roof_gap_areas = roof_gap_areas;
        ts_layer.area_groups = area_groups;

        for group in ts_layer.area_groups.clone() {
            let expoly = ts_layer.area_group_area_mut(&group);
            holes_capacity[ts_idx].push(expoly.holes.len());
            erase_small_holes(expoly);
            if layer_nr < brim_skirt_layers {
                let expoly = expoly.clone();
                ts_layer.layer.lslices.push(expoly);
            }
        }

        let layer = &mut ts_layer.layer;
        layer.lslices = cx::union_ex(&layer.lslices);
        //Must update bounding box which is used in avoid crossing perimeter
        layer.lslices_bboxes = layer.lslices.iter().map(|expoly| BoundingBox::from_points(&expoly.contour.points)).collect();
        layer.backup_untyped_slices();
    }

    // ORCA: normalize interface_id sequencing to follow printed interface layers only.
    let mut roof_interface_id = 0;
    let mut floor_interface_id = 0;
    let (first, count) = (this.m_raft_layers, this.m_ts_data.layer_heights.len());
    for ts_layer in this.m_object.m_support_layers.iter_mut().skip(first).take(count) {
        let mut has_roof_interface = false;
        let mut has_floor_interface = false;
        for area_group in &mut ts_layer.area_groups {
            if area_group.type_ == SupportLayerAreaType::RoofType || area_group.type_ == SupportLayerAreaType::Roof1stLayer {
                if interlaced {
                    area_group.interface_id = roof_interface_id;
                }
                has_roof_interface = true;
            } else if area_group.type_ == SupportLayerAreaType::FloorType {
                if interlaced {
                    area_group.interface_id = floor_interface_id;
                }
                has_floor_interface = true;
            }
        }
        roof_interface_id += i32::from(has_roof_interface);
        floor_interface_id += i32::from(has_floor_interface);
    }

    if with_lightning_infill {
        let flow = crate::flow::support_material_flow(this.m_object, print, this.m_slicing_params.layer_height as f32).map_err(|e| Error::Slicing(e.to_string()))?;
        make_lightning_generator(this, support_extrusion_width, flow.spacing());
    } else if !this.with_infill {
        // move the holes to contour so they can be well supported
        move_holes_to_contours(this, holes_capacity, line_width_scaled);
    }

    drop_empty_support_layers(this);
    Ok(())
}
