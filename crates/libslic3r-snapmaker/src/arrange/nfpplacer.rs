//! `deps_src/libnest2d` of Snapmaker Orca and OrcaSlicer: `placers/nfpplacer.hpp` and `selections/firstfit.hpp` as they were before
//! Bambu Studio gave every item its own rotations. The geometry below them is the shared crate's. Line numbers are Snapmaker
//! Orca's; what OrcaSlicer does otherwise is in [`PlacerRules`].

use libslic3r::arrange::libnest2d::{
    bounding_box, bounding_box_of_boxes, distance, is_inside_box_box, is_inside_shape_box, translate, NfpPConfig, NfpPConfigAlignment, _Box, _Item,
    LARGE_COST_TO_REJECT,
};
use libslic3r::arrange::nfp::{merge, nfp_convex_only, rightmost_up_vertex, subtract};
use libslic3r::arrange::nfpplacer::{bounding_box_shapes, bounding_circle, convex_hull_path, expolygon_location, overfit_box_box, shape_within, NestBin};
use libslic3r::arrange::nlopt_optimizer::{bound, NloptOptimizer, StopCriteria};
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use std::f64::consts::PI;

/// What the placers of the two engines do differently.
#[derive(Clone, Copy)]
pub struct PlacerRules {
    /// `NfpPConfig::should_check_collision` of OrcaSlicer: whether a packed item constrains the candidate. Its bed exclusion
    /// volumes are the only items that may not, and no printer states any.
    pub should_check_collision: fn(&_Item, &_Item) -> bool,
    /// nfpplacer.hpp:1126-1143 of OrcaSlicer: the aligned pile stays on the bin.
    pub pile_stays_on_bin: bool,
}

/// nfpplacer.hpp:134-329 `EdgeCache` of an open contour: the edge that closes it is not walked, and the first corner is there twice.
struct ContourCache {
    corners: Vec<f64>,
    emap: Vec<(Point, Point)>,
    distances: Vec<f64>,
    full_distance: f64,
}

impl ContourCache {
    fn new(points: &[Point], accuracy: f64, first_corners: usize) -> Self {
        let mut cache = Self { corners: vec![0.0; first_corners], emap: Vec::new(), distances: Vec::new(), full_distance: 0.0 };
        for edge in points.windows(2) {
            cache.full_distance += distance(&edge[0], &edge[1]);
            cache.emap.push((edge[0], edge[1]));
            cache.distances.push(cache.full_distance);
        }
        // stride(N)
        let n = cache.distances.len();
        let stride = ((n as f64 / (n as f64).powf(accuracy.powf(1.0 / 3.0))).round() as usize).max(1);
        for at in (0..n.saturating_sub(1)).step_by(stride) {
            cache.corners.push(cache.distances[at] / cache.full_distance);
        }
        cache
    }

    /// nfpplacer.hpp:232-260 `coords(cache, distance)`
    fn coords(&self, mut distance: f64) -> Point {
        if self.distances.is_empty() || self.emap.is_empty() {
            return Point::new(0, 0);
        }
        if distance > 1.0 {
            distance %= 1.0;
        }
        // distance is from 0.0 to 1.0, we scale it up to the full length of the circumference
        let d = distance * self.full_distance;
        // Magic: we find the right edge in log time
        let idx = self.distances.partition_point(|v| *v < d);
        let (first, second) = self.emap[idx];
        // Get the remaining distance on the target edge
        let ed = d - if idx > 0 { self.distances[idx - 1] } else { 0.0 };
        // geometry_traits.hpp `_Segment::angleToXaxis()`
        let mut angle = ((second.y - first.y) as f64).atan2((second.x - first.x) as f64);
        if angle.is_sign_negative() {
            angle += 2.0 * PI;
        }
        Point::new(first.x + (ed * angle.cos()).round() as i64, first.y + (ed * angle.sin()).round() as i64)
    }
}

struct EdgeCache {
    contour: ContourCache,
    holes: Vec<ContourCache>,
}

impl EdgeCache {
    fn new(sh: &ExPolygon, accuracy: f64) -> Self {
        Self {
            contour: ContourCache::new(&sh.contour.points, accuracy, 2),
            holes: sh.holes.iter().map(|hole| ContourCache::new(&hole.points, accuracy, 1)).collect(),
        }
    }

    fn of(&self, hidx: i32) -> &ContourCache {
        if hidx < 0 {
            &self.contour
        } else {
            &self.holes[hidx as usize]
        }
    }
}

/// geometry_traits.hpp:1047-1124 `convexHull(const RawShapes&, const MultiPolygonTag&)`: a contour of three points has none.
pub fn convex_hull_shapes(shapes: &[ExPolygon]) -> ExPolygon {
    let points: Vec<Point> = shapes.iter().flat_map(|shape| shape.contour.points.iter().copied()).collect();
    ExPolygon::new(Polygon::from_points(if points.len() <= 3 { Vec::new() } else { convex_hull_path(&points) }))
}

/// geometry_traits_nfp.hpp:190-216 `nfpInnerRectBed(bed, other)`: nothing for a shape larger than the bed.
fn nfp_inner_rect_bed(bed: &_Box, other: &ExPolygon) -> ExPolygon {
    let sbox = bounding_box(other);
    if sbox.height() > bed.height() || sbox.width() > bed.width() {
        return ExPolygon::new(Polygon::new());
    }
    let sliding_top = rightmost_up_vertex(other);
    let left = bed.min_corner().x + sliding_top.x - sbox.min_corner().x;
    let right = bed.max_corner().x + sliding_top.x - sbox.max_corner().x;
    let top = bed.max_corner().y;
    let bottom = bed.min_corner().y + sbox.height() as i64;
    ExPolygon::new(Polygon::from_points(vec![
        Point::new(left, top),
        Point::new(right, top),
        Point::new(right, bottom),
        Point::new(left, bottom),
        Point::new(left, top),
    ]))
}

/// nfpplacer.hpp:317-353 `correctNfpPosition`: the leftmost bottom vertex of the orbiter touches the rightmost top vertex of the
/// stationary shape, and the orbiter's reference vertex is there the nfp's.
fn correct_nfp_position(nfp: &mut (ExPolygon, Point), stationary_top: Point, orbiter: &_Item) {
    let (touch_other, top) = (orbiter.leftmost_bottom_vertex(), orbiter.rightmost_top_vertex());
    let top_other = Point::new(top.x + stationary_top.x - touch_other.x, top.y + stationary_top.y - touch_other.y);
    let dnfp = Point::new(top_other.x - nfp.1.x, top_other.y - nfp.1.y);
    translate(&mut nfp.0, &dnfp);
}

/// nfpplacer.hpp:578-634 `calcnfp`: where the reference vertex of the orbiter may be inside the bed and outside the fixed shapes.
fn calcnfp(orbiter: &_Item, stationary: &[ExPolygon], bed: &_Box) -> Vec<ExPolygon> {
    let sliding = orbiter.transformed_shape();
    let nfps: Vec<ExPolygon> = stationary
        .iter()
        .map(|fixed| {
            let mut subnfp = nfp_convex_only(fixed, &sliding);
            correct_nfp_position(&mut subnfp, rightmost_up_vertex(fixed), orbiter);
            subnfp.0
        })
        .collect();
    subtract(&[nfp_inner_rect_bed(bed, &sliding)], &nfps)
}

/// placer_boilerplate.hpp `class PackResult`
#[derive(Clone)]
pub struct PackResult {
    pub packed: bool,
    pub move_: Point,
    pub rot_: f64,
    pub score_: f64,
}

/// nfpplacer.hpp:421-1212 `_NofitPolyPlacer`. It holds the caller's items by their number; the C++ holds references.
pub struct NofitPolyPlacer {
    bin_box: _Box,
    nest_bin: NestBin,
    pub items_: Vec<usize>,
    config_: NfpPConfig,
    rules: PlacerRules,
    norm_: f64,
    pub score_: f64,
    merged_pile_: Vec<ExPolygon>,
}

/// `cb - ci` for the alignment of `bb` with `bin`: nfpplacer.hpp:1080-1112, 1168-1198.
fn alignment_corners(alignment: NfpPConfigAlignment, bb: &_Box, bin: &_Box, user: Point) -> (Point, Point) {
    let corner = |b: &_Box, right: bool, top: bool| {
        Point::new(if right { b.max_corner().x } else { b.min_corner().x }, if top { b.max_corner().y } else { b.min_corner().y })
    };
    match alignment {
        NfpPConfigAlignment::Center => (bb.center(), bin.center()),
        NfpPConfigAlignment::BottomLeft => (corner(bb, false, false), corner(bin, false, false)),
        NfpPConfigAlignment::BottomRight => (corner(bb, true, false), corner(bin, true, false)),
        NfpPConfigAlignment::TopLeft => (corner(bb, false, true), corner(bin, false, true)),
        NfpPConfigAlignment::TopRight => (corner(bb, true, true), corner(bin, true, true)),
        NfpPConfigAlignment::UserDefined => (bb.center(), user),
        NfpPConfigAlignment::DontAlign => (Point::new(0, 0), Point::new(0, 0)),
    }
}

impl NofitPolyPlacer {
    pub fn new(bin: &NestBin, config: NfpPConfig, rules: PlacerRules) -> Self {
        Self {
            bin_box: bin.bounding_box(),
            nest_bin: bin.clone(),
            items_: Vec::new(),
            config_: config,
            rules,
            norm_: bin.area().abs().sqrt(),
            score_: 0.0,
            merged_pile_: Vec::new(),
        }
    }

    /// nfpplacer.hpp:480-516 `overfit(chull, bin)` for each kind of bin
    pub fn overfit(chull: &ExPolygon, bin: &NestBin) -> f64 {
        match bin {
            NestBin::Box(bin) => overfit_box_box(&bounding_box(chull), bin),
            NestBin::Circle(bin) => bounding_circle(chull).radius() - bin.radius(),
            NestBin::Polygon(bin) => {
                let (cb, cc) = (bounding_box(bin).center(), bounding_box(chull).center());
                let mut centred = chull.clone();
                translate(&mut centred, &Point::new(cb.x - cc.x, cb.y - cc.y));
                if shape_within(&centred, bin) {
                    -1.0
                } else {
                    1.0
                }
            }
        }
    }

    /// nfpplacer.hpp:565-571 `accept(r)`
    fn accept(&mut self, items: &mut [_Item], at: usize, r: &PackResult) {
        items[at].set_translation(r.move_);
        items[at].set_rotation(r.rot_);
        self.items_.push(at);
        self.merged_pile_.push(items[at].transformed_shape());
        self.merged_pile_ = merge(&self.merged_pile_);
        self.score_ += r.score_;
    }

    /// nfpplacer.hpp:580-590 `clearItems(clearFunc)`: the pile is aligned, then the items go.
    fn clear_items(&mut self, items: &mut [_Item], clear: impl Fn(&_Item) -> bool) {
        self.final_align(items);
        self.items_.retain(|&at| !clear(&items[at]));
    }

    /// nfpplacer.hpp:592-597 `preload(packeditems)`
    fn preload(&mut self, items: &[_Item], packed: &[usize]) {
        self.items_.extend_from_slice(packed);
        if let Some(on_preload) = self.config_.on_preload.clone() {
            let refs: Vec<&_Item> = packed.iter().map(|&at| &items[at]).collect();
            on_preload(&refs, &mut self.config_);
        }
    }

    /// nfpplacer.hpp:717-1032 `_trypack(item, remaining)`. The item stays where the last attempt left it.
    fn trypack(&self, items: &mut [_Item], at: usize, remaining: &[usize]) -> PackResult {
        let packed: Vec<_Item> = self.items_.iter().map(|&at| items[at].clone()).collect();
        let packed_refs: Vec<&_Item> = packed.iter().collect();
        let remaining: Vec<_Item> = remaining.iter().map(|&at| items[at].clone()).collect();
        let remaining_refs: Vec<&_Item> = remaining.iter().collect();
        let item = &mut items[at];
        let mut can_pack = false;
        let mut global_score = f64::MAX;
        let (initial_tr, initial_rot) = (item.translation(), item.rotation());
        let mut final_tr = Point::new(0, 0);
        let mut final_rot = initial_rot;
        let binbb = self.bin_box;

        let objfunc = |item: &_Item| -> f64 {
            if let Some(object_function) = &self.config_.object_function {
                return object_function(item, &packed_refs);
            }
            let bottom_left = self.config_.alignment == NfpPConfigAlignment::BottomLeft;
            let origin = if bottom_left { binbb.min_corner() } else { binbb.center() };
            let ibb = item.bounding_box();
            let fullbb = bounding_box_of_boxes(&bounding_box_shapes(&self.merged_pile_), &ibb);
            let score = if bottom_left { (ibb.center().y - origin.y).abs() as f64 } else { distance(&ibb.center(), &origin) } / self.norm_;
            score
                + if self.config_.alignment == NfpPConfigAlignment::DontAlign {
                    if is_inside_box_box(&fullbb, &binbb) { 0.0 } else { self.norm_ }
                } else {
                    overfit_box_box(&fullbb, &binbb).max(0.0).powi(2)
                }
        };
        let calc = |item: &_Item| {
            let stationary: Vec<ExPolygon> = packed.iter().filter(|p| (self.rules.should_check_collision)(item, p)).map(|p| p.transformed_shape()).collect();
            calcnfp(item, &stationary, &binbb)
        };

        // The first object goes where the pile starts, in the rotation that fits best.
        if packed.iter().all(|p| p.is_virt_object && !p.is_wipe_tower) {
            let overlap_with_virt_object = |item: &_Item| -> f64 {
                if packed.is_empty() {
                    return 0.0;
                }
                let v = item.reference_vertex();
                if calc(item).iter().any(|nfp| expolygon_location(nfp, &v) != Some(false)) { 0.0 } else { 1.0 }
            };
            self.set_initial_position(item);
            let (mut best_tr, mut best_rot) = (item.translation(), item.rotation());
            let mut best_overfit = Self::overfit(&item.transformed_shape(), &self.nest_bin) + overlap_with_virt_object(item);
            for rot in &self.config_.rotations {
                item.set_translation(initial_tr);
                item.set_rotation(initial_rot + rot);
                self.set_initial_position(item);
                let of = Self::overfit(&item.transformed_shape(), &self.nest_bin);
                if of + overlap_with_virt_object(item) < best_overfit {
                    best_overfit = of;
                    best_tr = item.translation();
                    best_rot = item.rotation();
                }
            }
            can_pack = best_overfit <= 0.0;
            if can_pack {
                global_score = 0.2;
            }
            item.set_rotation(best_rot);
            item.set_translation(best_tr);
        }
        if !can_pack {
            for rot in &self.config_.rotations {
                item.set_translation(initial_tr);
                item.set_rotation(initial_rot + rot);
                self.place_outside_of_bin(item);

                let nfps = calc(item);
                let iv = item.reference_vertex();
                let startpos = item.translation();
                let accuracy = self.config_.accuracy;
                let ecache: Vec<EdgeCache> = nfps.iter().map(|nfp| EdgeCache::new(nfp, accuracy as f64)).collect();
                let place = |v: Point| Point::new(v.x - iv.x + startpos.x, v.y - iv.y + startpos.y);

                // boundaryCheck
                let boundary_check = |v: Point| -> f64 {
                    let mut placed = item.clone();
                    placed.set_translation(place(v));
                    let mut pile = self.merged_pile_.clone();
                    pile.push(placed.transformed_shape());
                    let chull = convex_hull_shapes(&pile);
                    if self.config_.alignment != NfpPConfigAlignment::DontAlign {
                        return Self::overfit(&chull, &self.nest_bin);
                    }
                    let inside = match &self.nest_bin {
                        NestBin::Box(bin) => is_inside_shape_box(&chull, bin),
                        NestBin::Circle(bin) => libslic3r::arrange::libnest2d::is_inside_shape_circle(&chull, bin),
                        NestBin::Polygon(bin) => shape_within(&chull, bin),
                    };
                    if inside { -1.0 } else { 1.0 }
                };

                let mut optimum: Option<Point> = None;
                let mut best_score = f64::MAX;
                if let Some(before_packing) = &self.config_.before_packing {
                    before_packing(&self.merged_pile_, &packed_refs, &remaining_refs);
                }
                for cache in &ecache {
                    for hidx in -1..cache.holes.len() as i32 {
                        let contour = cache.of(hidx);
                        // std::min_element: the first of the smallest scores
                        let mut best: Option<(f64, f64)> = None;
                        for &corner in &contour.corners {
                            let mut solver = NloptOptimizer::subplex(StopCriteria {
                                max_iterations: (1000.0f32 * accuracy).floor() as u32,
                                relative_score_difference: 1e-20,
                                ..Default::default()
                            });
                            let mut placed = item.clone();
                            let mut ofn = |x: &[f64]| -> f64 {
                                placed.set_translation(place(contour.coords(x[0])));
                                objfunc(&placed)
                            };
                            let result = solver.optimize(&mut ofn, &[corner], &[bound(0.0, 1.0)]);
                            if best.is_none_or(|(score, _)| result.score < score) {
                                best = Some((result.score, result.optimum[0]));
                            }
                        }
                        let Some((score, relpos)) = best else { continue };
                        if score < best_score && boundary_check(contour.coords(relpos)) <= 0.0 {
                            best_score = score;
                            optimum = Some(contour.coords(relpos));
                        }
                    }
                }
                if best_score < global_score {
                    final_tr = place(optimum.expect("a score without a place"));
                    final_rot = initial_rot + rot;
                    can_pack = true;
                    global_score = best_score;
                }
            }
            item.set_translation(final_tr);
            item.set_rotation(final_rot);
        }
        PackResult { packed: can_pack, move_: item.translation(), rot_: item.rotation(), score_: if can_pack { global_score } else { -1.11 } }
    }

    /// nfpplacer.hpp:1055-1162 `finalAlign(bin)`
    fn final_align(&mut self, items: &mut [_Item]) {
        if self.items_.is_empty() || self.config_.alignment == NfpPConfigAlignment::DontAlign {
            return;
        }
        if let NestBin::Circle(cbin) = &self.nest_bin {
            let shapes: Vec<ExPolygon> = self.items_.iter().map(|&at| items[at].transformed_shape()).collect();
            let (cb, cc) = (cbin.center(), bounding_circle(&convex_hull_shapes(&shapes)).center());
            for &at in &self.items_ {
                items[at].translate(&Point::new(cb.x - cc.x, cb.y - cc.y));
            }
            return;
        }
        let bbin = self.bin_box;
        let mut bb = _Box::default();
        for &at in &self.items_ {
            if !items[at].is_virt_object {
                bb = bounding_box_of_boxes(&items[at].bounding_box(), &bb);
            }
        }
        let (ci, cb) = alignment_corners(self.config_.alignment, &bb, &bbin, self.config_.best_object_pos);
        let mut d = Point::new(cb.x - ci.x, cb.y - ci.y);
        if self.rules.pile_stays_on_bin {
            let on_bin = |lo: i64, hi: i64, bin_lo: i64, bin_hi: i64, mut shift: i64| -> i64 {
                if hi - lo >= bin_hi - bin_lo {
                    return (bin_lo + bin_hi) / 2 - (lo + hi) / 2;
                }
                if lo + shift < bin_lo {
                    shift = bin_lo - lo;
                }
                if hi + shift > bin_hi {
                    shift = bin_hi - hi;
                }
                shift
            };
            let (lo, hi, bin_lo, bin_hi) = (bb.min_corner(), bb.max_corner(), bbin.min_corner(), bbin.max_corner());
            d = Point::new(on_bin(lo.x, hi.x, bin_lo.x, bin_hi.x, d.x), on_bin(lo.y, hi.y, bin_lo.y, bin_hi.y, d.y));
        }

        // BBS make sure the item won't clash with excluded regions
        let shapes = |fixed: bool| -> Vec<ExPolygon> {
            self.items_.iter().map(|&at| &items[at]).filter(|item| item.is_fixed() == fixed).map(|item| item.transformed_shape()).collect()
        };
        let (objs, excludes) = (shapes(false), shapes(true));
        if objs.is_empty() {
            return;
        }
        // find a best position inside NFP of fixed items (excluded regions), so the center of pile is cloest to bed center
        if !excludes.is_empty() || !self.rules.pile_stays_on_bin {
            let hull = convex_hull_shapes(&objs);
            let hull_item = _Item::new(hull.clone());
            let nfps = calcnfp(&hull_item, &excludes, &bbin);
            if nfps.is_empty() {
                return;
            }
            let reference = hull_item.reference_vertex();
            // reference point when pile center aligned with bed center
            let ref_aligned = if self.rules.pile_stays_on_bin {
                Point::new(reference.x + d.x, reference.y + d.y)
            } else {
                let center = bounding_box(&hull).center();
                Point::new(cb.x + reference.x - center.x, cb.y + reference.y - center.y)
            };
            if !nfps.iter().any(|nfp| expolygon_location(nfp, &ref_aligned) == Some(true)) {
                // ref_aligned is not good, then find a nearest point on nfp boundary
                let ref_projected = libslic3r::ex_polygon::projection_onto(&nfps, &ref_aligned);
                d = Point::new(d.x + ref_projected.x - ref_aligned.x, d.y + ref_projected.y - ref_aligned.y);
            }
        }
        for &at in &self.items_ {
            if !items[at].is_virt_object {
                items[at].translate(&d);
            }
        }
    }

    /// nfpplacer.hpp:1164-1205 `setInitialPosition(item)`
    fn set_initial_position(&self, item: &mut _Item) {
        let (min, max) = (self.bin_box.min_corner(), self.bin_box.max_corner());
        let bbin = _Box::new(Point::new(min.x + 10, min.y + 10), Point::new(max.x - 10, max.y - 10));
        // An alignment without a corner leaves the two points at the origin.
        let starting_point = match self.config_.starting_point {
            NfpPConfigAlignment::UserDefined => NfpPConfigAlignment::DontAlign,
            corner => corner,
        };
        let (ci, cb) = alignment_corners(starting_point, &item.bounding_box(), &bbin, Point::new(0, 0));
        item.translate(&Point::new(cb.x - ci.x, cb.y - ci.y));
    }

    /// nfpplacer.hpp:1207-1217 `placeOutsideOfBin(item)`
    fn place_outside_of_bin(&self, item: &mut _Item) {
        let (bb, top) = (item.bounding_box(), self.bin_box.max_corner());
        item.translate(&Point::new(top.x - bb.max_corner().x, top.y - bb.min_corner().y));
    }
}

/// common.hpp:14 `MAX_NUM_PLATES`, nester.hpp `BIN_ID_UNFIT`
const MAX_NUM_PLATES: usize = 36;
const BIN_ID_UNFIT: i32 = -1;

/// firstfit.hpp:32-228 `_FirstFitSelection::packItems(first, last, bin, pconfig)`
///
/// `progress` hears of every packed item, by how many there are and its name (Arrange.cpp:782-798, `progressIndicator`).
pub fn pack_items(items: &mut [_Item], bin: &NestBin, pconfig: &NfpPConfig, rules: PlacerRules, progress: Option<&dyn Fn(u32, &str)>) {
    let mut fixed_bins: Vec<Vec<usize>> = Vec::new();
    let mut store: Vec<usize> = Vec::new();
    for at in 0..items.len() {
        if items[at].is_fixed() {
            if items[at].bin_id() < 0 {
                items[at].set_bin_id(0);
            }
            let binidx = items[at].bin_id() as usize;
            if fixed_bins.len() <= binidx {
                fixed_bins.resize(binidx + 1, Vec::new());
            }
            fixed_bins[binidx].push(at);
        } else {
            store.push(at);
        }
    }
    if let Some(sortfunc) = &pconfig.sortfunc {
        libslic3r::clipper::libcxx_sort(store.as_mut_slice(), |a: &usize, b: &usize| sortfunc(&items[*a], &items[*b]));
    }

    // The excluded items are the configuration's own: they follow the caller's here.
    let caller_items = items.len();
    let mut all: Vec<_Item> = items.to_vec();
    all.extend(pconfig.m_excluded_regions.iter().cloned());
    let excluded_items: Vec<usize> = (caller_items..all.len()).collect();

    // selection_boilerplate.hpp:34-60 `remove_unpackable_items`: try to pack each item into an empty bin
    let mut empty = NofitPolyPlacer::new(bin, pconfig.clone(), rules);
    empty.preload(&all, &excluded_items);
    for &at in &store {
        let before = all[at].clone();
        let packed = empty.trypack(&mut all, at, &[]).packed;
        all[at] = before;
        if all[at].area() <= 0.0 || !packed {
            all[at].set_bin_id(BIN_ID_UNFIT);
        }
    }

    let mut item_id = 0;
    let mut placers: Vec<NofitPolyPlacer> = Vec::new();
    let is_fixed_region = |item: &_Item| item.is_fixed() && !item.is_wipe_tower;
    let fixed_of = |plates: usize| -> &[usize] { fixed_bins.get(plates - 1).map_or(&[], Vec::as_slice) };
    for next in 0..store.len() {
        let at = store[next];
        // skip unpackable item
        if all[at].bin_id() == BIN_ID_UNFIT {
            continue;
        }
        let mut was_packed = false;
        let mut has_tried_with_excluded = false;
        let mut best: Option<(usize, PackResult)> = None;
        let mut score_all_plates_best = f64::MAX;
        let mut j = 0;
        while !was_packed {
            while j < placers.len() {
                let result = placers[j].trypack(&mut all, at, &store[next + 1..]);
                let score = result.score_;
                let mut score_all_plates = score;
                for placer in &placers {
                    score_all_plates += placer.score_;
                }
                if (0.0..LARGE_COST_TO_REJECT).contains(&score) && score_all_plates < score_all_plates_best {
                    score_all_plates_best = score_all_plates;
                    best = Some((j, result));
                }
                j += 1;
            }
            if let Some((bed, result)) = &best {
                was_packed = true;
                j = *bed;
                all[at].set_bin_id(j as i32);
                all[at].set_item_id(item_id);
                item_id += 1;
                placers[j].accept(&mut all, at, result);
                if let Some(progress) = progress {
                    progress(item_id as u32, &all[at].name);
                }
            }

            if was_packed && has_tried_with_excluded {
                placers[j].clear_items(&mut all, is_fixed_region);
                if fixed_bins.len() >= placers.len() {
                    let plates = placers.len();
                    placers[j].preload(&all, fixed_of(plates));
                }
            }
            // large item is not placed into the bin
            let nothing_packed = |placer: &NofitPolyPlacer| placer.items_.iter().all(|&at| all[at].is_fixed());
            if !was_packed && !placers.is_empty() && nothing_packed(&placers[j - 1]) {
                placers[j - 1].clear_items(&mut all, is_fixed_region);
                if !has_tried_with_excluded {
                    has_tried_with_excluded = true;
                    placers[j - 1].preload(&all, &excluded_items);
                    j -= 1;
                    continue;
                }
                let plates = placers.len();
                placers[j - 1].preload(&all, fixed_of(plates));
            }
            if !was_packed {
                // The C++ goes on for ever with an item that no plate takes; it does not come here with one that passed the
                // test above.
                if placers.len() > MAX_NUM_PLATES + caller_items {
                    all[at].set_bin_id(BIN_ID_UNFIT);
                    break;
                }
                placers.push(NofitPolyPlacer::new(bin, pconfig.clone(), rules));
                let plates = placers.len();
                if fixed_bins.len() >= plates {
                    placers[plates - 1].preload(&all, fixed_of(plates));
                }
                j = plates - 1;
            }
        }
    }
    // The destructors of the placers, from the last (libc++), align the piles.
    while let Some(mut placer) = placers.pop() {
        placer.final_align(&mut all);
    }
    all.truncate(caller_items);
    items.clone_from_slice(&all);
}
