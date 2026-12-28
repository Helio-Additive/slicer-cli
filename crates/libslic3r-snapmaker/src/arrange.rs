//! `Arrange.cpp` of Snapmaker Orca and OrcaSlicer: how the parts of a plate are placed on the bed. Both go back to a Bambu
//! Studio before its items had rotations and inflations of their own; what they share with today's (the geometry of libnest2d,
//! the parameters, the items) is the shared crate's. Line numbers are Snapmaker Orca's; [`ArrangeRules`] has what OrcaSlicer
//! does otherwise.

pub mod nfpplacer;

use self::nfpplacer::{convex_hull_shapes, pack_items, NofitPolyPlacer, PlacerRules};
use libslic3r::arrange::libnest2d::{
    bounding_box_of_boxes, distance, fit_into_box_rotation_by, is_inside_shape_box, is_inside_shape_circle, min_area_bounding_box, NfpPConfig, NfpPConfigAlignment, RotatedBox, _Box, _Item,
    LARGE_COST_TO_REJECT,
};
use libslic3r::arrange::nfpplacer::{bounding_box_shapes, overfit_box_box, shape_within, NestBin};
use libslic3r::arrange::{call_with_bed, ArrangeBed, ArrangeParams, ArrangePolygon, ArrangePolygons, ToNestbin, BIG_ITEM_TRESHOLD};
use libslic3r::boost_rtree_rstar::{RBox, RStarTree};
use crate::config_access::ConfigAccess;
use libslic3r::config::{ConfigEnum, ConfigOptionResolver};
use libslic3r::geometry::geometry::{Axis, Vec2d, Vec3d};
use libslic3r::geometry::{BoundingBox, ExPolygon, Point, Points};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::model::{ModelInstance, ModelObject, ModelVolume};
use libslic3r::print::Print;
use libslic3r::print_config::enums::SupportType;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::Coord;
use std::cell::RefCell;
use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::rc::Rc;

/// Print.hpp:47
pub const MAX_OUTER_NOZZLE_DIAMETER: f64 = 4.0;

/// Arrange.hpp:8 `BED_SHRINK_SEQ_PRINT`, and the member initializers of `ArrangeParams::bed_shrink_x`, `bed_shrink_y`.
pub fn bed_shrink(is_seq_print: bool) -> f32 {
    if is_seq_print {
        5.0
    } else {
        1.0
    }
}

/// What the two engines do differently.
#[derive(Clone, Copy)]
pub struct ArrangeRules {
    pub placer: PlacerRules,
    /// The last word on the order of the items of a print by object. OrcaSlicer takes two areas within a fifth as the same and
    /// goes by the filament then.
    pub similar_areas_by_filament: bool,
    /// Whether a fixed item that is no virtual one takes part: Arrange.cpp:930-941 `remove_large_items` leaves out the ones that are
    /// not wholly on the bed, OrcaSlicer's `remove_items_outside_bin` (its Arrange.cpp:1227-1241) those wholly outside.
    pub keeps_fixed_item: fn(&_Item, &NestBin) -> bool,
}

pub const RULES: ArrangeRules =
    ArrangeRules { placer: PlacerRules { should_check_collision: |_, _| true, pile_stays_on_bin: false }, similar_areas_by_filament: false, keeps_fixed_item: is_inside_bin };

/// `sl::isInside(item.transformedShape(), bin)`
fn is_inside_bin(item: &_Item, bin: &NestBin) -> bool {
    let shape = item.transformed_shape();
    match bin {
        NestBin::Box(bin) => is_inside_shape_box(&shape, bin),
        NestBin::Circle(bin) => is_inside_shape_circle(&shape, bin),
        NestBin::Polygon(bin) => libslic3r::clipper_calls::diff_ex(&shape, bin).is_empty(),
    }
}

/// `scaled<coord_t>(double)`
pub fn scaled(v: f64) -> Coord {
    (v / scaling_factor()) as Coord
}

/// `scaled<coord_t>(float)`: in single precision.
pub fn scaled_float(v: f32) -> Coord {
    (v / scaling_factor() as f32) as Coord
}

/// Arrange.cpp:85-98 `update_arrange_params`, with `get_real_skirt_dist` of the engine.
pub fn update_arrange_params(params: &mut ArrangeParams, skirt_distance: f32) {
    // Note: skirt_distance is now defined between outermost brim and skirt, not the object and skirt.
    // So we can't do max but do adding instead.
    params.brim_skirt_distance = skirt_distance;
    params.bed_shrink_x += params.brim_skirt_distance;
    params.bed_shrink_y += params.brim_skirt_distance;
}

/// PrintConfig.cpp:9510-9517 `has_skirt`
pub fn has_skirt(config: &DynamicPrintConfig) -> bool {
    // The settings of a layout request need not state them.
    let above_zero = |key: &str| config.option(key).is_some() && config.int(key) > 0;
    (above_zero("skirt_height") && above_zero("skirt_loops")) || above_zero("draft_shield")
}

/// PrintConfig.cpp:9518-9520 `get_real_skirt_dist`
pub fn get_real_skirt_dist(config: &DynamicPrintConfig) -> f32 {
    if has_skirt(config) {
        config.float("skirt_distance") as f32
    } else {
        0.0
    }
}

/// Arrange.cpp:103-111, printing by object: the distance the extruder needs between the parts. `short` is the one that parts
/// lower than the nozzle need.
pub fn sequential_distance(selected: &ArrangePolygons, params: &mut ArrangeParams, short: f64) {
    let all_objects_are_short = selected.iter().all(|ap| ap.height < params.nozzle_height as f64);
    // +0.001mm to avoid clearance check fail due to rounding error
    let distance = if all_objects_are_short { short } else { params.cleareance_radius as f64 };
    params.min_obj_distance = params.min_obj_distance.max(scaled(distance + 0.001));
}

/// Arrange.cpp:112-124: the widest brim, whether a part has tree supports, and the inflation of every item from them.
pub fn inflate_selected_items(selected: &mut ArrangePolygons, params: &ArrangeParams) -> (f64, bool) {
    let brim_max = selected.iter().fold(0.0_f64, |widest, ap| widest.max(ap.brim_width));
    let plate_has_tree_support = selected.iter().any(|ap| ap.has_tree_support);
    for ap in selected {
        // 1. if user input a distance, use it
        // 2. if there is an object with tree support, all objects use the max tree branch radius (brim_max=branch diameter)
        // 3. otherwise, use each object's own brim width
        ap.inflation = if params.min_obj_distance != 0 {
            params.min_obj_distance / 2
        } else if plate_has_tree_support {
            scaled(brim_max / 2.0)
        } else {
            scaled(ap.brim_width)
        };
    }
    (brim_max, plate_has_tree_support)
}

/// Arrange.cpp:101-133 `update_selected_items_inflation`
pub fn update_selected_items_inflation(selected: &mut ArrangePolygons, bed: &Points, params: &mut ArrangeParams) {
    // do not inflate brim_width. Objects are allowed to have overlapped brim.
    let bedbb = BoundingBox::from_points(&get_shrink_bedpts(bed, params));
    if params.is_seq_print {
        // `object_skirt_offset` is the desktop app's; the command line leaves it 0.
        sequential_distance(selected, params, MAX_OUTER_NOZZLE_DIAMETER / 2.0);
    }
    inflate_selected_items(selected, params);
    for ap in selected {
        let apbb = BoundingBox::from_points(&ap.poly.contour.points);
        let diffx = (bedbb.max.x - bedbb.min.x) - (apbb.max.x - apbb.min.x) - 5;
        let diffy = (bedbb.max.y - bedbb.min.y) - (apbb.max.y - apbb.min.y) - 5;
        if diffx > 0 && diffy > 0 {
            ap.inflation = ap.inflation.min(diffx.min(diffy) / 2);
        }
    }
}

/// Arrange.cpp:135-157 `update_unselected_items_inflation`, with `keep_apart`, the distance that was added to the bed for a print
/// by object, and `shift`, how far the excluded regions move with the corner of the bed.
pub fn update_unselected_items_inflation(unselected: &mut ArrangePolygons, params: &ArrangeParams, keep_apart: f32, shift: (f32, f32)) {
    let mut exclusion_gap = 1.0_f32;
    if params.is_seq_print {
        // +1mm gap so the exclusion region is not too close
        exclusion_gap = exclusion_gap.max(keep_apart / 2.0 + params.bed_shrink_x + 1.0);
        // dont forget to move the excluded region
        for region in unselected.iter_mut().filter(|region| region.is_virt_object) {
            region.poly.translate(Point::new(scaled_float(shift.0), scaled_float(shift.1)));
        }
    }
    // For occulusion regions, inflation should be larger to prevent genrating brim on them.
    // However, extrusion cali regions are exceptional, since we can allow brim overlaps them.
    for ap in unselected {
        ap.inflation = if !ap.is_virt_object {
            if params.min_obj_distance == 0 { scaled(ap.brim_width) } else { params.min_obj_distance / 2 }
        } else if ap.is_extrusion_cali_object {
            0
        } else {
            // scale_(exclusion_gap), a double cut to a coordinate
            (exclusion_gap as f64 / scaling_factor()) as Coord
        };
    }
}

/// Arrange.cpp:159-257 `update_selected_items_axis_align`: a long part is turned to the Y axis, by its second moments.
pub fn update_selected_items_axis_align(selected: &mut ArrangePolygons, params: &ArrangeParams) {
    // now only need to consider "Align to x axis"
    if !params.align_to_y_axis {
        return;
    }
    for ap in selected {
        // ArrangePolygon::transformed_poly()
        let mut contour = ap.poly.contour.clone();
        contour.rotate(ap.rotation);
        contour.translate(ap.translation);
        let Some(last) = contour.points.last() else { continue };
        let (mut a00, mut a10, mut a01, mut a20, mut a11, mut a02) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
        let (mut xi_1, mut yi_1) = (last.x as f64, last.y as f64);
        for pt in &contour.points {
            let (xi, yi) = (pt.x as f64, pt.y as f64);
            let (xi2, yi2) = (xi * xi, yi * yi);
            let dxy = xi_1.mul_add(yi, -(xi * yi_1));
            let (xii_1, yii_1) = (xi_1 + xi, yi_1 + yi);
            a00 += dxy;
            a10 = dxy.mul_add(xii_1, a10);
            a01 = dxy.mul_add(yii_1, a01);
            a20 = dxy.mul_add(xi_1.mul_add(xii_1, xi2), a20);
            a11 = dxy.mul_add(xi_1.mul_add(yii_1 + yi_1, xi * (yii_1 + yi)), a11);
            a02 = dxy.mul_add(yi_1.mul_add(yii_1, yi2), a02);
            (xi_1, yi_1) = (xi, yi);
        }
        if a00.abs() <= EPSILON {
            continue;
        }
        let sign = if a00 > 0.0 { 1.0 } else { -1.0 };
        let m00 = a00 * (sign * 0.5);
        let m10 = a10 * (sign * 0.16666666666666666);
        let m01 = a01 * (sign * 0.16666666666666666);
        let m20 = a20 * (sign * 0.08333333333333333);
        let m11 = a11 * (sign * 0.041666666666666664);
        let m02 = a02 * (sign * 0.08333333333333333);
        let (cx, cy) = (m10 / m00, m01 / m00);
        let a = (-cx).mul_add(cx, m20 / m00);
        let b = (-cx).mul_add(cy, m11 / m00);
        let c = (-cy).mul_add(cy, m02 / m00);
        // if a and c are close, there is no dominant axis, then do not rotate
        // ratio is always no more than 1
        let ratio = if a.abs() > c.abs() {
            (c / a).abs()
        } else if c.abs() > 0.0 {
            (a / c).abs()
        } else {
            0.0
        };
        if ratio > 0.66 {
            continue;
        }
        let mut angle = PI / 2.0 - (2.0 * b).atan2(a - c) / 2.0;
        // if the angle is close to PI or -PI, it means the object is vertical, then do not rotate
        if (angle.abs() - PI).abs() < 0.01 {
            angle = 0.0;
        }
        ap.rotation += angle;
    }
}

/// Arrange.cpp:260-273 `get_shrink_bedpts`, of the bed's shape
pub fn get_shrink_bedpts(bed: &Points, params: &ArrangeParams) -> Points {
    let mut bedpts = bed.clone();
    // shrink bed by moving to center by dist
    for (direction, dist) in [scaled_float(params.bed_shrink_x), scaled_float(params.bed_shrink_y)].into_iter().enumerate() {
        let bb = BoundingBox::from_points(&bedpts);
        let center = Point::new((bb.min.x + bb.max.x) / 2, (bb.min.y + bb.max.y) / 2);
        for pt in &mut bedpts {
            let (value, center) = if direction == 0 { (&mut pt.x, center.x) } else { (&mut pt.y, center.y) };
            *value += if center - *value >= 0 { dist } else { -dist };
        }
    }
    bedpts
}

/// The steps of Snapmaker Orca's command line before it arranges a plate (cli_plate_arrange.cpp:931-936), for the shape of the
/// bed. Returns the bed to arrange on.
pub fn update_params_and_items(
    config: &DynamicPrintConfig, bed: &Points, selected: &mut ArrangePolygons, unselected: &mut ArrangePolygons, params: &mut ArrangeParams,
) -> Points {
    update_arrange_params(params, get_real_skirt_dist(config));
    // for sequential print, we need to inflate the bed because clearance_radius is so large
    if params.is_seq_print {
        params.bed_shrink_x -= params.cleareance_radius / 2.0;
        params.bed_shrink_y -= params.cleareance_radius / 2.0;
    }
    update_selected_items_inflation(selected, bed, params);
    let (keep_apart, shift) = (params.cleareance_radius, (params.bed_shrink_x, params.bed_shrink_y));
    update_unselected_items_inflation(unselected, params, keep_apart, shift);
    update_selected_items_axis_align(selected, params);
    get_shrink_bedpts(bed, params)
}

/// Arrange.cpp:275-331 `fill_config`
fn fill_config(params: &ArrangeParams) -> NfpPConfig {
    let mut pcfg = NfpPConfig {
        // Start placing the items from the center of the print bed
        starting_point: if params.is_seq_print { NfpPConfigAlignment::BottomLeft } else { NfpPConfigAlignment::TopRight },
        // Align the arranged pile into the center of the bin
        alignment: if params.do_final_align { NfpPConfigAlignment::Center } else { NfpPConfigAlignment::DontAlign },
        // Try 4 angles (45 degree step) and find the one with min cost
        rotations: if params.allow_rotations { vec![0.0, PI / 4.0, PI / 2.0, 3.0 * PI / 4.0] } else { vec![0.0] },
        accuracy: params.accuracy,
        parallel: params.parallel,
        ..Default::default()
    };
    // BBS: excluded regions in BBS bed
    for poly in &params.excluded_regions {
        process_arrangeable(poly, &mut pcfg.m_excluded_regions);
    }
    for itm in &mut pcfg.m_excluded_regions {
        itm.mark_as_fixed_in_bin(0);
        itm.inflate(scaled(-2.0 * EPSILON));
    }
    pcfg
}

/// Arrange.cpp:367-900 `class AutoArranger`: what the placers' function that rates a place reads.
struct AutoArranger {
    m_bin_area: f64,
    /// A coefficient to scale distances
    m_norm: f64,
    /// spatial index for the normal (bigger) objects, and for all of them
    m_rtree: RStarTree<u32>,
    m_smallsrtree: RStarTree<u32>,
    bounds_of_big_items: Option<_Box>,
    m_merged_pile: Vec<ExPolygon>,
    m_pilebb: _Box,
    m_remaining: usize,
    m_items: Vec<_Item>,
    m_item_count: usize,
    params: ArrangeParams,
    starting_point: NfpPConfigAlignment,
}

fn to_rbox(b: &_Box) -> RBox {
    RBox::new([b.min_corner().x as i32, b.min_corner().y as i32], [b.max_corner().x as i32, b.max_corner().y as i32])
}

/// `box.area()`
fn area(b: &_Box) -> f64 {
    (b.width() as i64 * b.height() as i64) as f64
}

impl AutoArranger {
    fn norm(&self, val: f64) -> f64 {
        val / self.m_norm
    }

    fn is_big(&self, area: f64) -> bool {
        area / self.m_bin_area > BIG_ITEM_TRESHOLD
    }

    /// Arrange.cpp:411-425 `dist_for_BOTTOM_LEFT`
    fn dist_for_bottom_left(&self, ibb: &_Box, origin_pack: &Point) -> f64 {
        let dist_corner_y = (ibb.min_corner().y - origin_pack.y) as f64;
        let dist_corner_x = (ibb.min_corner().x - origin_pack.x) as f64;
        // occupy as few rows as possible if we have rotations
        let mut bindist = (ibb.max_corner().y - ibb.min_corner().y) as f64;
        if dist_corner_x >= 0.0 && dist_corner_y >= 0.0 {
            bindist += dist_corner_y + dist_corner_x;
        } else {
            if dist_corner_x < 0.0 {
                bindist = 10.0_f64.mul_add(-dist_corner_x, bindist);
            }
            if dist_corner_y < 0.0 {
                bindist = 10.0_f64.mul_add(-dist_corner_y, bindist);
            }
        }
        self.norm(bindist)
    }

    /// Arrange.cpp:444-737 `objfunc(item, origin_pack)`: the score and the box of the pile with the item. `a * b + c * d` is one
    /// fused operation.
    fn objfunc(&self, item: &_Item, origin_pack: &Point) -> (f64, _Box) {
        let bottom_left = self.starting_point == NfpPConfigAlignment::BottomLeft;
        // Candidate item bounding box
        let ibb = item.bounding_box();
        // Calculate the full bounding box of the pile with the candidate item
        let fullbb = bounding_box_of_boxes(&self.m_pilebb, &ibb);
        // The bounding box of the big items (they will accumulate in the center of the pile
        let bigbb = self.bounds_of_big_items.unwrap_or(fullbb);
        let item_area = item.area();
        let bigitems = self.is_big(item_area) || self.bounds_of_big_items.is_none();

        let mut score;
        if !self.params.is_seq_print && bigitems && self.m_remaining > 0 {
            // BIG_ITEM
            let (minc, maxc) = (ibb.min_corner(), ibb.max_corner());
            // Now the distance of the gravity center will be calculated to the five anchor points and the smallest will be chosen.
            let cc = fullbb.center();
            let anchors = [minc, maxc, ibb.center(), Point::new(minc.x, maxc.y), Point::new(maxc.x, minc.y)];
            let dist = self.norm(anchors.iter().map(|anchor| distance(anchor, &cc)).fold(f64::INFINITY, f64::min));
            if bottom_left {
                score = 0.2_f64.mul_add(dist, 0.8 * self.dist_for_bottom_left(&ibb, origin_pack));
            } else {
                // dist_to_bin
                let corner = if self.starting_point == NfpPConfigAlignment::TopRight { maxc } else { ibb.center() };
                let bindist = self.norm(distance(&corner, origin_pack));
                let dist = 0.8_f64.mul_add(dist, 0.2 * bindist);

                // How well is the candidate item aligned with its neighbors: the score for the best alignment.
                let index = if self.is_big(item_area) { &self.m_rtree } else { &self.m_smallsrtree };
                let result = index.query_intersects(&to_rbox(&ibb));
                let mut alignment_score = 1.0;
                for (_, idx) in &result {
                    let p = &self.m_items[*idx as usize];
                    let parea = p.area();
                    if (1.0 - parea / item_area).abs() < 1e-6 {
                        let bb = bounding_box_of_boxes(&p.bounding_box(), &ibb);
                        let ascore = 1.0 - (item_area + parea) / area(&bb);
                        if ascore < alignment_score {
                            alignment_score = ascore;
                        }
                    }
                }
                let density = (self.norm(fullbb.width() as f64) * self.norm(fullbb.height() as f64)).sqrt();
                let r = self.m_remaining as f64 / self.m_item_count as f64;
                // alighment score is more important for rectangle items
                let alignment_weight = f64::max(0.3, 0.6 * item_area / area(&ibb));
                // The final mix of the score is the balance between the distance from the full pile center, the pack density and
                // the alignment with the neighbors
                score = if result.is_empty() {
                    0.50_f64.mul_add(dist, 0.50 * density)
                } else {
                    // Let the density matter more when fewer objects remain
                    let mixed = (1.0 - 0.2 - alignment_weight).mul_add(dist, (1.0 - r) * 0.20 * density);
                    alignment_weight.mul_add(alignment_score, mixed)
                };
            }
        } else if bottom_left {
            score = self.dist_for_bottom_left(&ibb, origin_pack);
        } else if bigitems && self.m_remaining == 0 {
            // LAST_BIG_ITEM
            let to = if self.m_pilebb.defined { self.m_pilebb.center() } else { *origin_pack };
            score = 0.5 * self.norm(distance(&ibb.center(), &to));
        } else {
            // SMALL_ITEM: Align mainly around existing items
            let center = ibb.center();
            score = 0.8_f64.mul_add(self.norm(distance(&center, &bigbb.center())), 0.2 * self.norm(distance(&center, origin_pack)));
        }

        let others = || self.m_items.iter().filter(|p| !p.is_virt_object);
        let compatible = |p: &_Item| Print::is_filaments_compatible(&[item.filament_temp_type, p.filament_temp_type]);
        if self.params.is_seq_print {
            let clearance_height_to_lid = self.params.clearance_height_to_lid as f64;
            let clearance_height_to_rod = self.params.clearance_height_to_rod as f64;
            let (mut has_row_height_conflict, mut has_lid_height_conflict) = (false, false);
            let (iy1, iy2, ix1) = (ibb.min_corner().y, ibb.max_corner().y, ibb.min_corner().x);
            for p in others() {
                let pbb = p.bounding_box();
                let (px1, py1, py2) = (pbb.min_corner().x, pbb.min_corner().y, pbb.max_corner().y);
                // if this item is lower than existing ones, this item will be printed first, so should not exceed height_to_rod
                if iy2 < py1 {
                    has_row_height_conflict |= item.height > clearance_height_to_rod;
                } else if iy2.min(py2) - iy1.max(py1) > 0 {
                    // if they inter, the one on the left will be printed first
                    let h = if ix1 < px1 { item.height } else { p.height };
                    has_row_height_conflict |= h > clearance_height_to_rod;
                }
                // only last item can be heigher than clearance_height_to_lid, so if the existing items are higher than
                // clearance_height_to_lid, there is height conflict
                has_lid_height_conflict |= p.height > clearance_height_to_lid;
            }
            let (lambda3, lambda4) = (LARGE_COST_TO_REJECT * 1.1, LARGE_COST_TO_REJECT * 1.2);
            for p in others() {
                if !compatible(p) {
                    score += lambda3;
                }
            }
            score += lambda4.mul_add(f64::from(has_row_height_conflict), lambda4 * f64::from(has_lid_height_conflict));
        } else {
            let mut valid_items_cnt = 0;
            let mut height_score = 0.0;
            for p in others() {
                valid_items_cnt += 1;
                // Items of about the same height go together.
                let alike = 1.0 - (item.height - p.height).abs() / self.params.printable_height as f64;
                height_score = alike.mul_add(self.norm(distance(&ibb.center(), &p.bounding_box().center())), height_score);
                if !compatible(p) {
                    score += LARGE_COST_TO_REJECT;
                    break;
                }
            }
            if valid_items_cnt > 0 {
                score += height_score / valid_items_cnt as f64;
            }
        }

        let mut extruder_ids: BTreeSet<i32> = others().flat_map(|p| p.extrude_ids.iter().copied()).collect();
        // add a large cost if not multi materials on same plate is not allowed
        if !self.params.allow_multi_materials_on_same_plate && !extruder_ids.is_empty() {
            // the two objects (previously packed items and the current item) are considered having same color if either one's
            // colors are a subset of the other
            let item_extruder_ids: BTreeSet<i32> = item.extrude_ids.iter().copied().collect();
            if !item_extruder_ids.is_superset(&extruder_ids) && !extruder_ids.is_superset(&item_extruder_ids) {
                score += LARGE_COST_TO_REJECT * 1.3;
            }
        }
        // for layered printing, we want extruder change as few as possible
        // this has very weak effect, CAN NOT use a large weight
        let last_extruder_cnt = extruder_ids.len();
        extruder_ids.extend(item.extrude_ids.iter().copied());
        if !self.params.is_seq_print {
            score += (extruder_ids.len() - last_extruder_cnt) as f64;
        }
        (score, fullbb)
    }

    /// Arrange.cpp:771-804, called just before a place is looked for
    fn before_packing(&mut self, merged_pile: &[ExPolygon], items: &[&_Item], remaining: &[&_Item]) {
        self.m_items = items.iter().map(|item| (*item).clone()).collect();
        self.m_merged_pile = merged_pile.to_vec();
        self.m_remaining = remaining.len();
        self.m_pilebb = _Box::default();
        self.m_pilebb.defined = false;
        if !merged_pile.is_empty() {
            self.m_pilebb = bounding_box_shapes(merged_pile);
            self.m_pilebb.defined = true;
        }
        self.m_rtree.clear();
        self.m_smallsrtree.clear();
        self.bounds_of_big_items = None;
        for (idx, itm) in items.iter().enumerate() {
            if itm.is_virt_object {
                continue;
            }
            let bb = itm.bounding_box();
            if self.is_big(itm.area()) {
                self.m_rtree.insert(to_rbox(&bb), idx as u32);
                self.bounds_of_big_items = Some(self.bounds_of_big_items.map_or(bb, |bounds| bounding_box_of_boxes(&bounds, &bb)));
            }
            self.m_smallsrtree.insert(to_rbox(&bb), idx as u32);
        }
    }
}

/// Arrange.cpp:333-345 `fixed_overfit`: apply penalty to object function result
fn fixed_overfit((score, pilebb): (f64, _Box), binbb: &_Box) -> f64 {
    let diff = area(&bounding_box_of_boxes(&pilebb, binbb)) - area(binbb);
    if diff > 0.0 {
        score + diff
    } else {
        score
    }
}

/// Arrange.cpp:902-985 `get_objfn()` of each kind of bin
fn get_objfn(state: &Rc<RefCell<AutoArranger>>, bin: &NestBin) -> Rc<dyn Fn(&_Item, &[&_Item]) -> f64> {
    let (state, bin, bb) = (state.clone(), bin.clone(), bin.bounding_box());
    let starting_point = state.borrow().starting_point;
    let origin_pack = match (&bin, starting_point) {
        (_, NfpPConfigAlignment::Center) => bb.center(),
        (NestBin::Box(_), NfpPConfigAlignment::TopRight) => bb.max_corner(),
        _ => bb.min_corner(),
    };
    Rc::new(move |item: &_Item, _: &[&_Item]| {
        let arranger = state.borrow();
        let (score, fullbb) = arranger.objfunc(item, &origin_pack);
        let hull_with_item = || {
            let mut pile = arranger.m_merged_pile.clone();
            pile.push(item.transformed_shape());
            convex_hull_shapes(&pile)
        };
        match &bin {
            NestBin::Box(bin) => {
                let miss = overfit_box_box(&fullbb, bin).max(0.0);
                let score = miss.mul_add(miss, score);
                if score > LARGE_COST_TO_REJECT {
                    1.5 * LARGE_COST_TO_REJECT
                } else {
                    score
                }
            }
            NestBin::Circle(_) if !arranger.is_big(item.area()) => score,
            NestBin::Polygon(poly) if starting_point == NfpPConfigAlignment::BottomLeft => {
                if shape_within(&hull_with_item(), poly) {
                    score
                } else {
                    score + LARGE_COST_TO_REJECT
                }
            }
            NestBin::Circle(_) | NestBin::Polygon(_) => {
                let miss = NofitPolyPlacer::overfit(&hull_with_item(), &bin).max(0.0);
                miss.mul_add(miss, score)
            }
        }
    })
}

/// Arrange.cpp:740-868, the constructor of the AutoArranger: the configuration of the placers
fn auto_arranger(bin: &NestBin, params: &ArrangeParams, rules: ArrangeRules) -> (Rc<RefCell<AutoArranger>>, NfpPConfig) {
    let mut pconf = fill_config(params);
    let binbb = bin.bounding_box();
    let m_bin_area = bin.area().abs(); // due to clockwise or anti-clockwise, the result of sl::area may be negative
    // if best object center is not bed center, specify starting point here
    if (params.align_center.x - 0.5).abs() > 0.001 || (params.align_center.y - 0.5).abs() > 0.001 {
        // Point(double, double)
        let at = |size: i32, share: f64| (size as f64 * share).round() as Coord;
        let min = binbb.min_corner();
        pconf.best_object_pos = Point::new(min.x + at(binbb.width(), params.align_center.x), min.y + at(binbb.height(), params.align_center.y));
        pconf.alignment = NfpPConfigAlignment::UserDefined;
    }
    let state = Rc::new(RefCell::new(AutoArranger {
        m_bin_area,
        m_norm: m_bin_area.sqrt(),
        m_rtree: RStarTree::new(),
        m_smallsrtree: RStarTree::new(),
        bounds_of_big_items: None,
        m_merged_pile: Vec::new(),
        m_pilebb: _Box::default(),
        m_remaining: 0,
        m_items: Vec::new(),
        m_item_count: 0,
        params: params.clone(),
        starting_point: pconf.starting_point,
    }));
    let arranger = state.clone();
    pconf.before_packing = Some(Rc::new(move |pile: &[ExPolygon], items: &[&_Item], remaining: &[&_Item]| {
        arranger.borrow_mut().before_packing(pile, items, remaining);
    }));
    pconf.object_function = Some(get_objfn(&state, bin));

    // preload fixed items (and excluded regions) on plate
    let arranger = state.clone();
    pconf.on_preload = Some(Rc::new(move |items: &[&_Item], cfg: &mut NfpPConfig| {
        if items.is_empty() {
            return;
        }
        let corner = if cfg.starting_point == NfpPConfigAlignment::BottomLeft { binbb.min_corner() } else { binbb.center() };
        // if we have wipe tower, items should be arranged around wipe tower
        let starting_point = items.iter().find(|itm| itm.is_wipe_tower).map_or(corner, |tower| tower.bounding_box().center());
        let arranger = arranger.clone();
        cfg.object_function =
            Some(Rc::new(move |item: &_Item, _: &[&_Item]| fixed_overfit(arranger.borrow().objfunc(item, &starting_point), &binbb)));
    }));

    let is_seq_print = params.is_seq_print;
    pconf.sortfunc = Some(Rc::new(move |i1: &_Item, i2: &_Item| -> bool {
        let first = |item: &_Item| item.extrude_ids.first().copied().unwrap_or_default();
        if i1.priority() != i2.priority() {
            i1.priority() > i2.priority()
        } else if i1.bed_temp != i2.bed_temp {
            i1.bed_temp > i2.bed_temp
        } else if is_seq_print && i1.height != i2.height {
            i1.height < i2.height
        } else if is_seq_print && rules.similar_areas_by_filament && (i1.area() / i2.area() - 1.0).abs() <= 0.2 {
            first(i1) < first(i2)
        } else if !is_seq_print && i1.extrude_ids != i2.extrude_ids {
            first(i1) < first(i2)
        } else {
            i1.area() > i2.area()
        }
    }));
    (state, pconf)
}

/// rotcalipers.hpp:39-46 `RotatedBox::angleToX()`
fn angle_to_x(rbox: &RotatedBox) -> f64 {
    let ret = (rbox.axis().y as f64).atan2(rbox.axis().x as f64);
    -(if ret.is_sign_negative() { ret + 2.0 * PI } else { ret })
}

/// Arrange.cpp:1099-1137 `process_arrangeable`: create Item from Arrangeable
fn process_arrangeable(arrpoly: &ArrangePolygon, outp: &mut Vec<_Item>) {
    let before = outp.len();
    libslic3r::arrange::process_arrangeable(arrpoly, outp);
    if let Some(item) = outp.get_mut(before) {
        item.extrude_ids.clone_from(&arrpoly.extrude_ids);
        item.set_inflation(arrpoly.inflation);
    }
}

/// Arrange.cpp:1017-1069 `_arrange`
fn _arrange(shapes: &mut Vec<_Item>, excludes: Vec<_Item>, bin: &NestBin, params: &ArrangeParams, rules: ArrangeRules) {
    let mut mod_params = params.clone();
    mod_params.min_obj_distance = 0; // items are already inflated
    let (state, pconf) = auto_arranger(bin, &mod_params, rules);

    // Use the minimum bounding box rotation as a starting point.
    if params.allow_rotations {
        for itm in shapes.iter_mut() {
            itm.set_rotation(min_area_bounding_box(&itm.transformed_shape()).map_or(0.0, |rbox| angle_to_x(&rbox)));
            // If the item is too big, try to find a rotation that makes it fit
            if let NestBin::Box(bin) = bin {
                let bb = itm.bounding_box();
                if bb.width() >= bin.width() || bb.height() >= bin.height() {
                    let fitting = fit_into_box_rotation_by(&itm.transformed_shape(), bin, 1e-4, angle_to_x).unwrap_or_default();
                    itm.rotate(fitting);
                }
            }
        }
    }

    let placed = shapes.len();
    let excludes = excludes.into_iter().filter(|item| item.is_virt_object || (rules.keeps_fixed_item)(item, bin));
    shapes.extend(excludes.map(|mut item| {
        let bin_id = item.bin_id();
        item.mark_as_fixed_in_bin(bin_id);
        item
    }));
    // `preload(excludes)` counts the fixed items, and `operator()` all of them.
    state.borrow_mut().m_item_count = 2 * shapes.len() - placed;
    pack_items(shapes, bin, &pconf, rules.placer, params.progressind.as_deref());
    shapes.truncate(placed);
    for itm in shapes {
        itm.set_inflation(0);
    }
}

/// Arrange.cpp:1139-1220 `arrange(items, excludes, bed, params)`
pub fn arrange(arrangables: &mut ArrangePolygons, excludes: &ArrangePolygons, bed: &Points, params: &ArrangeParams, rules: ArrangeRules) {
    let bin = call_with_bed(bed, |bed| match bed {
        ArrangeBed::Infinite(bed) => NestBin::Box(bed.to_nestbin()),
        ArrangeBed::Box(bed) => NestBin::Box(bed.to_nestbin()),
        ArrangeBed::Circle(bed) => NestBin::Circle(bed.to_nestbin()),
        ArrangeBed::Polygon(bed) => NestBin::Polygon(bed.to_nestbin()),
    });
    let (mut items, mut fixeditems) = (Vec::with_capacity(arrangables.len()), Vec::new());
    for arrangeable in arrangables.iter() {
        process_arrangeable(arrangeable, &mut items);
    }
    for fixed in excludes {
        process_arrangeable(fixed, &mut fixeditems);
    }
    for itm in &mut fixeditems {
        itm.inflate(scaled(-2.0 * EPSILON));
    }
    _arrange(&mut items, fixeditems, &bin, params, rules);
    for (arrangeable, item) in arrangables.iter_mut().zip(&items) {
        arrangeable.translation = item.translation();
        arrangeable.rotation = item.rotation();
        arrangeable.bed_idx = item.bin_id();
        arrangeable.itemid = item.item_id(); // arrange order is useful for sequential printing
    }
}

/// PrintConfig.cpp:9464-9480 `get_bed_shape`
pub fn get_bed_shape(config: &DynamicPrintConfig) -> Points {
    if config.option("printable_area").is_none() {
        // The bed shape is missing, so an infinite one has to be used. No profile states a "center".
        return Points::new();
    }
    // to_points(make_counter_clockwise(printable_area)): Point(double, double) rounds.
    let area = config.points("printable_area");
    let mut bed = libslic3r::geometry::Polygon::from_points(
        area.iter().map(|pt| Point::new((pt.x / scaling_factor()).round() as Coord, (pt.y / scaling_factor()).round() as Coord)).collect(),
    );
    if bed.points.len() >= 3 && !bed.is_counter_clockwise() {
        bed.points.reverse();
    }
    bed.points
}

/// Model.cpp:3634-3682 `ModelInstance::get_arrange_polygon(ap, config)`: the outline as the part stands but for its turn about Z,
/// which is the item's rotation. The filaments go after those that `ap` has. `volume_extruders` is the engine's
/// `ModelVolume::get_extruders()`. `unique`: OrcaSlicer leaves a filament out that follows itself (Model.cpp:3978).
pub fn get_arrange_polygon(
    object: &ModelObject, instance: &ModelInstance, config: &DynamicPrintConfig, volume_extruders: fn(&ModelVolume, &ModelObject) -> Vec<i32>, unique: bool,
    ap: &mut ArrangePolygon,
) {
    let rotation = instance.get_rotation();
    let mut t = *instance.get_transformation();
    t.set_offset(&Vec3d::new(0.0, 0.0, instance.get_offset_axis(Axis::Z)));
    t.set_rotation(&Vec3d::new(rotation.x, rotation.y, 0.0));
    ap.poly.contour = object.convex_hull_2d(&t.matrix());
    ap.translation = Point::new(scaled(instance.get_offset_axis(Axis::X)), scaled(instance.get_offset_axis(Axis::Y)));
    ap.rotation = rotation.z;

    //BBS: add materials related information
    ap.extrude_ids.extend(object.volumes.iter().filter(|volume| volume.is_model_part()).flat_map(|volume| volume_extruders(volume, object)));
    // get per-object support extruders
    let of_object = |key: &str| object.get_config_value(config, key);
    if of_object("enable_support").is_some_and(|opt| opt.get_bool().unwrap_or(false)) {
        // id==0 means follow previous material, so need not be recorded
        let of_support = ["support_filament", "support_interface_filament"].into_iter().filter_map(of_object);
        ap.extrude_ids.extend(of_support.filter_map(|opt| opt.get_int().ok()).filter(|&id| id > 0));
    }
    if unique {
        ap.extrude_ids.dedup();
    }
    if ap.extrude_ids.is_empty() {
        ap.extrude_ids.push(1); // the default extruder
    }
}

/// ModelArrange.cpp:10-27 `get_arrange_polys(model, instances)`: one item is filled again for every instance, so the filaments of
/// those before it stay in it.
pub fn get_arrange_polys(
    model: &libslic3r::model::Model, instances: &mut Vec<(usize, usize)>, volume_extruders: fn(&ModelVolume, &ModelObject) -> Vec<i32>, unique: bool,
) -> ArrangePolygons {
    let (mut input, mut ap, config) = (ArrangePolygons::new(), ArrangePolygon::default(), DynamicPrintConfig::default());
    instances.clear();
    for (oi, object) in model.objects.iter().enumerate() {
        for (ii, instance) in object.instances.iter().enumerate() {
            get_arrange_polygon(object, instance, &config, volume_extruders, unique, &mut ap);
            input.push(ap.clone());
            instances.push((oi, ii));
        }
    }
    input
}

/// ModelArrange.cpp:119-185 `get_instance_arrange_poly`
pub fn get_instance_arrange_poly(
    object: &ModelObject, instance: &ModelInstance, config: &DynamicPrintConfig, volume_extruders: fn(&ModelVolume, &ModelObject) -> Vec<i32>, unique: bool,
) -> ArrangePolygon {
    let mut ap = ArrangePolygon::default();
    get_arrange_polygon(object, instance, config, volume_extruders, unique, &mut ap);
    let of_object = |key: &str| object.get_config_value(config, key);
    let enable_support = of_object("enable_support").is_some_and(|opt| opt.get_bool().unwrap_or(false));

    ap.bed_idx = 0;
    let filaments = ap.extrude_ids.clone();
    libslic3r::model_arrange::set_arrange_poly_temperatures(&mut ap, config, &filaments);

    // get brim width
    ap.brim_width = 1.0;
    // For by-layer printing, need to shrink bed a little, so the support won't go outside bed.
    if enable_support {
        let support_type = of_object("support_type").and_then(|opt| opt.get_int().ok());
        let normal = [SupportType::StNormalAuto, SupportType::StNormal].into_iter().any(|kind| support_type == Some(kind.to_int()));
        ap.brim_width = if normal { 6.0 } else { 24.0 }; // 2*MAX_BRANCH_RADIUS_FIRST_LAYER
        ap.has_tree_support = !normal;
    }
    let bb = object.instance_convex_hull_bounding_box_of(instance, false);
    ap.height = bb.max.z - bb.min.z;
    ap.name.clone_from(&object.name);
    ap
}

/// Model.hpp `ModelInstance::apply_arrange_result(offs, rotation)`: write the transformation data into the model instance
pub fn apply_arrange_result(object: &mut ModelObject, instance: usize, offs: &Vec2d, rotation: f64) {
    let this = &mut object.instances[instance];
    this.set_rotation_axis(Axis::Z, rotation);
    this.set_offset_axis(Axis::X, offs.x * scaling_factor());
    this.set_offset_axis(Axis::Y, offs.y * scaling_factor());
    object.invalidate_bounding_box();
}
