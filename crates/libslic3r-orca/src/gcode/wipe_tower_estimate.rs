//! OrcaSlicer's `GCode/WipeTowerEstimate.cpp`: the size of the prime tower before it is planned, and the place nearest to
//! where it stood that is clear of the objects. With the static functions of `WipeTower` and `WipeTower2` only it calls.

use super::wipe_tower::nozzle_change_width;
use super::wipe_tower2::plan::extract_wipe_volumes;
use crate::clipper_utils::diff_ex;
use crate::print::wipe_tower::cone_base_polygon;
use crate::print::TL_SMOOTH;
use crate::print_config::enums::{WipeTowerType, WipeTowerWallType};
use crate::print_config::is_bbl_printer;
use libslic3r::bounding_box::BoundingBox;
use libslic3r::config::ConfigEnum;
use libslic3r::filament_mixer::{expand_mixed_filaments, has_any_mixed_filament};
use libslic3r::gcode::wipe_tower::{align_ceil, WipeTower};
use libslic3r::geometry::{convex_hull_points, line_alg, to_lines_expoly, Point, Polygon};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::PrimeVolumeMode;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::scaled_epsilon;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_4, PI, SQRT_2};

/// `Width_To_Nozzle_Ratio`
const WIDTH_TO_NOZZLE_RATIO: f32 = 1.25;
/// `float(1. - M_PI_4)`
const ROUND_CORNERS: f32 = (1. - FRAC_PI_4) as f32;
/// WipeTower.cpp `wrapping_wipe_tower_depth`
const WRAPPING_WIPE_TOWER_DEPTH: f64 = 10.;

/// WipeTowerEstimate.hpp:17-23 `struct WipeTowerFootprint`
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct WipeTowerFootprint {
    /// effective width: equals depth for a rib wall, which squares the tower
    pub width: f64,
    /// 0 when these inputs imply no tower
    pub depth: f64,
    /// tallest object; drives the stability floor and the auto brim
    pub height: f64,
    /// printed width: auto (-1) resolved by height, laid in whole loops
    pub brim_width: f64,
}

/// WipeTower.hpp `struct WipeTower::PurgeEstimate`: what one filament adds to a layer of the tower.
#[derive(Debug, Clone, Copy)]
struct PurgeEstimate {
    prime_volume: f32,
    category: i32,
    filament_change_length: f32,
    filament_diameter: f32,
}

/// WipeTowerEstimate.cpp:63-75 `WipeTowerType resolve_wipe_tower_type(const ConfigBase &config)`
pub fn resolve_wipe_tower_type(config: &DynamicPrintConfig) -> WipeTowerType {
    if is_bbl_printer(config) || config.int("wipe_tower_type") == WipeTowerType::Type1.to_int() {
        return WipeTowerType::Type1;
    }
    WipeTowerType::Type2
}

/// WipeTowerEstimate.cpp:77-86 `Polygon estimate_wipe_tower_first_layer_outline(const ConfigBase &config, WipeTowerType
/// tower_type, double width, double depth, double height)`: type 1 ignores the cone option.
pub fn estimate_wipe_tower_first_layer_outline(config: &DynamicPrintConfig, tower_type: WipeTowerType, width: f64, depth: f64, height: f64) -> Polygon {
    let cone = tower_type == WipeTowerType::Type2 && config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwCone.to_int();
    cone_base_polygon(width, depth, height, if cone { config.float("wipe_tower_cone_angle") } else { 0. })
}

/// WipeTower.cpp:1741-1750 `float WipeTower::estimate_brim_real_width(float brim_width, float nozzle_diameter, float
/// first_layer_height, bool type2)`
fn estimate_brim_real_width(brim_width: f32, nozzle_diameter: f32, first_layer_height: f32, type2: bool) -> f32 {
    if brim_width <= 0. {
        return brim_width;
    }
    let spacing = nozzle_diameter.mul_add(WIDTH_TO_NOZZLE_RATIO, -(first_layer_height * ROUND_CORNERS));
    if spacing as f64 <= EPSILON {
        return brim_width;
    }
    let loops_num = ((brim_width + spacing / 2.) / spacing) as i32;
    (loops_num as f32).mul_add(spacing, if type2 { 0. } else { spacing / 2. })
}

/// WipeTower.cpp:1763-1800 `float WipeTower::estimate_tower_blocks_depth(const std::vector<PurgeEstimate> &purges, float width,
/// float layer_height, float nozzle_diameter, float extra_spacing)`
fn estimate_tower_blocks_depth(purges: &[PurgeEstimate], width: f32, layer_height: f32, nozzle_diameter: f32, extra_spacing: f32) -> f32 {
    if purges.is_empty() || (layer_height as f64) < EPSILON || (nozzle_diameter as f64) < EPSILON {
        return 0.;
    }
    let pw = nozzle_diameter * WIDTH_TO_NOZZLE_RATIO;
    let ncpw = nozzle_change_width(nozzle_diameter, pw);
    let line_width = (-2_f32).mul_add(pw, width);
    if line_width as f64 <= EPSILON {
        return 0.;
    }
    // Line cross-section as volume_to_length() sees it; the infill gap stretches the perimeter width by the configured ratio and
    // nozzle-change lines keep their own width (calc_block_infill_gap).
    let line_area = |w: f32| layer_height * (-layer_height).mul_add(ROUND_CORNERS, w);
    let extra_width = (extra_spacing - 1.) * pw;
    let gap = pw + extra_width;
    let nc_gap = ncpw + extra_width;
    // A layer purges into at most (filaments - 1) targets, so a category holding every filament never sees its smallest purge (the
    // layer's first filament) in its worst layer.
    #[derive(Default)]
    struct Block {
        depth: f32,
        min_purge: f32,
        filaments: usize,
    }
    let mut blocks: BTreeMap<i32, Block> = BTreeMap::new();
    for purge in purges {
        let block = blocks.entry(purge.category).or_default();
        let purge_depth = (purge.prime_volume / line_area(pw) / line_width).ceil() * gap;
        block.min_purge = if block.filaments == 0 { purge_depth } else { block.min_purge.min(purge_depth) };
        block.depth += purge_depth;
        block.filaments += 1;
        if purge.filament_change_length as f64 > EPSILON {
            // The leaving filament is rammed over the nozzle-change flow, again in whole lines.
            let filament_area = PI as f32 * purge.filament_diameter * purge.filament_diameter / 4.;
            let nc_length = purge.filament_change_length * filament_area / line_area(ncpw);
            block.depth = (nc_length / (width - ncpw - pw)).ceil().mul_add(nc_gap, block.depth);
        }
    }
    // plan_tower_new starts the first block one perimeter width in
    blocks.values().fold(pw, |depth, block| depth + if block.filaments == purges.len() { block.depth - block.min_purge } else { block.depth })
}

/// WipeTower.cpp:1802-1817 `float WipeTower::rib_footprint_side(float width, float depth, float rib_width, float
/// extra_rib_length, float max_height)`
fn rib_footprint_side(width: f32, depth: f32, rib_width: f32, extra_rib_length: f32, max_height: f32) -> f32 {
    if (width as f64) < EPSILON || (depth as f64) < EPSILON {
        return 0.;
    }
    // Ribs run the diagonal; below the height-based minimum they are extended rather than the body, then by the extra length, never
    // ending up shorter than the diagonal.
    let diagonal = width.mul_add(width, depth * depth).sqrt();
    let mut rib_length = diagonal;
    let limit = WipeTower::get_limit_depth_by_height(max_height);
    if depth as f64 + EPSILON < limit as f64 {
        rib_length = rib_length.max(limit * SQRT_2 as f32);
    }
    rib_length = diagonal.max(rib_length + extra_rib_length);
    // Half the extension at each end of the diagonal plus half the rib width, projected onto the axes.
    let rib_w = rib_width.min(width.min(depth) / 2.);
    let per_side = ((rib_length - diagonal) / 2. + rib_w / 2.) / SQRT_2 as f32;
    2_f32.mul_add(per_side, width.max(depth))
}

/// WipeTower.cpp:1819-1827 `float WipeTower::estimate_rib_tower_bbox_side(..)`
#[allow(clippy::too_many_arguments)]
fn estimate_rib_tower_bbox_side(
    purges: &[PurgeEstimate], width: f32, layer_height: f32, nozzle_diameter: f32, extra_spacing: f32, rib_width: f32, extra_rib_length: f32, max_height: f32,
) -> f32 {
    if purges.is_empty() || (width as f64) < EPSILON || (layer_height as f64) < EPSILON || (nozzle_diameter as f64) < EPSILON {
        return 0.;
    }
    let pw = nozzle_diameter * WIDTH_TO_NOZZLE_RATIO;
    let square = align_ceil((estimate_tower_blocks_depth(purges, width, layer_height, nozzle_diameter, extra_spacing) * width).sqrt(), pw);
    let depth = estimate_tower_blocks_depth(purges, square, layer_height, nozzle_diameter, extra_spacing);
    rib_footprint_side(square, depth, rib_width, extra_rib_length, max_height)
}

/// WipeTower2.cpp:2239-2253 `float WipeTower2::estimate_semm_flush_volume(const ConfigBase& config, size_t filaments_cnt)`
fn estimate_semm_flush_volume(config: &DynamicPrintConfig, filaments_cnt: usize) -> f32 {
    let wipe_volumes = extract_wipe_volumes(config);
    if wipe_volumes.is_empty() {
        // an empty flush matrix would make the average below 0/0
        return 0.;
    }
    let mut maximum = wipe_volumes.iter().fold(0_f32, |sum, v| sum + v.iter().copied().fold(f32::MIN, f32::max));
    maximum = maximum * filaments_cnt as f32 / wipe_volumes.len() as f32;
    // Orca: it's overshooting a bit, so let's reduce it a bit
    (maximum as f64 * 0.6) as f32
}

/// WipeTowerEstimate.cpp:88-246 `WipeTowerFootprint estimate_wipe_tower_footprint(const ConfigBase &config, WipeTowerType
/// tower_type, const std::vector<unsigned int> &filament_slots, double layer_height, double max_object_height)`
pub fn estimate_wipe_tower_footprint(
    config: &DynamicPrintConfig, tower_type: WipeTowerType, filament_slots: &[u32], mut layer_height: f64, max_object_height: f64,
) -> WipeTowerFootprint {
    let mut footprint = WipeTowerFootprint { height: max_object_height, ..Default::default() };
    // A mixed slot is virtual: the tool ordering resolves it to one of its physical components on every layer, with or without colour
    // sublayers, so the tower only ever purges those.
    let is_mixed = config.booleans("filament_is_mixed");
    let filament_ids = if has_any_mixed_filament(is_mixed) {
        expand_mixed_filaments(filament_slots, is_mixed, config.strings("filament_mixed_components"))
    } else {
        filament_slots.to_vec()
    };
    let filaments_cnt = filament_ids.len();
    if filaments_cnt == 0 || layer_height < EPSILON {
        return footprint;
    }

    let max_of = |key: &str, fallback: f64| config.floats(key).iter().copied().reduce(f64::max).unwrap_or(fallback);
    let float_at = |key: &str, id: u32, fallback: f64| if config.floats(key).is_empty() { fallback } else { config.float_at(key, id as usize) };
    let int_at = |key: &str, id: u32, fallback: i32| if config.ints(key).is_empty() { fallback } else { config.int_at(key, id as usize) };

    // Both planners size every layer, so the tower has to fit its thinnest one: the first layer when it is printed thinner than the
    // rest.
    let first_layer_height = config.float("initial_layer_print_height");
    if first_layer_height > EPSILON {
        layer_height = layer_height.min(first_layer_height);
    }

    let type1 = tower_type == WipeTowerType::Type1;
    let width = config.float("prime_tower_width");
    let prime_volume = config.float("prime_volume");
    // Type1 spaces its purge lines by prime_tower_infill_gap, Type2 by wipe_tower_extra_spacing. Type2's extra flow cancels out of the
    // depth: the line length is divided by it and the row pitch multiplied by it (WipeTower2::get_wipe_depth).
    let extra_spacing = config.float(if type1 { "prime_tower_infill_gap" } else { "wipe_tower_extra_spacing" }) / 100.;
    let rib_width = config.float("wipe_tower_rib_width");
    let extra_rib_length = config.float("wipe_tower_extra_rib_length");
    let nozzles = config.floats("nozzle_diameter");
    let nozzle_diameter = nozzles.first().copied().unwrap_or(0.4);
    let dual_nozzle = nozzles.len() == 2;
    let rib_wall = config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwRib.to_int();
    let smooth_timelapse = config.int("timelapse_type") == TL_SMOOTH;
    let wrapping = config.boolean("enable_wrapping_detection");
    // Reasons a tower is printed with no tool change to purge for: the ones that stop normalize_fdm_2 clearing enable_prime_tower.
    // Its mixed-filament case is not modelled.
    let need_wipe_tower = smooth_timelapse || wrapping;

    // Fewer than two filaments cannot make a tool change, so only wrapping detection or smooth timelapse print a tower then. The flush
    // volume is no proof of one: it is read from the matrix of every configured slot, nonzero even when a single one of them is used.
    if filaments_cnt < 2 && !need_wipe_tower {
        return footprint;
    }

    // A tower printed for one of the reasons above has no tool change to purge for; both planners give it the idle depth below and
    // nothing more.
    let purge_count = match (filaments_cnt > 1, dual_nozzle) {
        (true, true) => filaments_cnt,
        (true, false) => filaments_cnt - 1,
        (false, _) => 0,
    };

    // Type2 purges one volume per tool change. Type1 plans per filament below; here the volume only decides whether a tower exists.
    let mut volume = prime_volume * purge_count as f64;
    if dual_nozzle {
        // Dual-nozzle printers also purge the filament change length on the tower.
        let length = max_of("filament_change_length", 0.);
        let diameter = max_of("filament_diameter", 1.75);
        volume = (length * PI * diameter * diameter / 4.).mul_add((filaments_cnt / 2) as f64, volume);
    }
    // Single-extruder multi-material purges the flush matrix instead of the prime volume.
    let semm_flush = config.boolean("purge_in_prime_tower") && config.boolean("single_extruder_multi_material");
    if semm_flush {
        volume = estimate_semm_flush_volume(config, filaments_cnt) as f64;
    }

    // The Type1 planner wipes each filament's own prime volume after changing to it, in a block per adhesiveness category. On a
    // two-nozzle printer the leaving filament is also rammed at every nozzle change; the tool order groups filaments by nozzle, so a
    // layer crosses (nozzles used - 1) times, charged here to the longest ramming.
    let mut purges = Vec::new();
    if type1 && filaments_cnt > 1 {
        let saving_mode = config.int("prime_volume_mode") == PrimeVolumeMode::PvmSaving as i32;
        let mut used_nozzles = BTreeSet::new();
        let mut longest_ramming = 0;
        for (i, &id) in filament_ids.iter().enumerate() {
            purges.push(PurgeEstimate {
                prime_volume: if saving_mode { 15. } else { float_at("filament_prime_volume", id, prime_volume) as f32 },
                category: int_at("filament_adhesiveness_category", id, 0),
                filament_change_length: 0.,
                filament_diameter: float_at("filament_diameter", id, 1.75) as f32,
            });
            if dual_nozzle {
                used_nozzles.insert(int_at("filament_map", id, 1));
                if float_at("filament_change_length", id, 0.) > float_at("filament_change_length", filament_ids[longest_ramming], 0.) {
                    longest_ramming = i;
                }
            }
        }
        if used_nozzles.len() > 1 {
            purges[longest_ramming].filament_change_length =
                (float_at("filament_change_length", filament_ids[longest_ramming], 0.) * (used_nozzles.len() - 1) as f64) as f32;
        }
    }

    let min_depth = WipeTower::get_limit_depth_by_height(max_object_height as f32) as f64;
    let perimeter_width = nozzle_diameter as f32 * WIDTH_TO_NOZZLE_RATIO;
    // With nothing to purge, plan_tower_new sizes the tower for wrapping detection or the stability minimum; WipeTower2 only knows the
    // latter.
    let idle_depth = if type1 && wrapping && !smooth_timelapse { WRAPPING_WIPE_TOWER_DEPTH } else { min_depth };
    if rib_wall {
        // Both planners square the tower to the purge area and extend the ribs, not the body, below the stability minimum.
        let side = if !purges.is_empty() {
            estimate_rib_tower_bbox_side(
                &purges,
                width as f32,
                layer_height as f32,
                nozzle_diameter as f32,
                extra_spacing as f32,
                rib_width as f32,
                extra_rib_length as f32,
                max_object_height as f32,
            )
        } else {
            // Type2 squares the tower from its purge volume; Type1 with no purge list (a lone filament kept for timelapse or wrapping)
            // sizes for the idle depth.
            let has_purge = !type1 && volume > EPSILON;
            let square = if has_purge { (volume / layer_height * extra_spacing).sqrt() } else { idle_depth };
            rib_footprint_side(square as f32, square as f32, rib_width as f32, extra_rib_length as f32, max_object_height as f32)
        };
        (footprint.width, footprint.depth) = (side as f64, side as f64);
    } else {
        footprint.width = width;
        footprint.depth = if type1 {
            // plan_tower_new stretches a short purge stack to the stability minimum behind its leading perimeter width.
            if purges.is_empty() {
                idle_depth
            } else {
                let stack = estimate_tower_blocks_depth(&purges, width as f32, layer_height as f32, nozzle_diameter as f32, extra_spacing as f32);
                (min_depth + perimeter_width as f64).max(stack as f64)
            }
        } else {
            let mut depth = volume / (layer_height * width);
            // The flush volumes already hold the spacing between wipes.
            if !semm_flush {
                depth *= extra_spacing;
            }
            min_depth.max(depth)
        };
    }

    let mut brim_width = config.float("prime_tower_brim_width");
    if brim_width < 0. {
        brim_width = WipeTower::get_auto_brim_by_height(max_object_height as f32) as f64;
    }
    let brim_layer = if first_layer_height > EPSILON { first_layer_height } else { layer_height };
    footprint.brim_width = estimate_brim_real_width(brim_width as f32, nozzle_diameter as f32, brim_layer as f32, !type1) as f64;
    footprint
}

/// WipeTowerEstimate.cpp:248-283 `std::optional<Point> nearest_clear_wipe_tower_anchor(const BoundingBox &anchor_bounds, const
/// Polygon &footprint, const Polygons &obstacles, const Point &target)`
pub fn nearest_clear_wipe_tower_anchor(anchor_bounds: &BoundingBox, footprint: &Polygon, obstacles: &[Polygon], target: Point) -> Option<Point> {
    // The anchors that put the footprint on a convex obstacle form the obstacle grown by the reflected footprint. For two convex shapes
    // that Minkowski sum is the hull of the differences of their vertices.
    let tower = convex_hull_points(footprint.points.clone());
    let blocked: Vec<Polygon> = obstacles
        .iter()
        .map(|obstacle| {
            let differences = obstacle.points.iter().flat_map(|o| tower.points.iter().map(|f| Point::new(o.x - f.x, o.y - f.y))).collect();
            convex_hull_points(differences)
        })
        .collect();

    // Grown by a hair so bounds pinned to one coordinate on a cramped plate still have an area.
    let mut bounds = *anchor_bounds;
    bounds.offset(scaled_epsilon());
    let mut nearest = None;
    let mut nearest_distance = f64::MAX;
    for region in diff_ex([bounds.polygon()].as_slice(), blocked.as_slice()) {
        if region.contains(&target, true) {
            return Some(target);
        }
        for edge in to_lines_expoly(&region) {
            let mut closest = Point::zero();
            let distance = line_alg::distance_to_squared(&edge, &target, &mut closest);
            if distance < nearest_distance {
                nearest_distance = distance;
                nearest = Some(closest);
            }
        }
    }
    nearest
}

#[cfg(test)]
mod tests {
    use super::*;

    /// slicer_cli-orcaslicer moves a tower off a 300 mm bed to y 18.19955825805664 with the 15 mm margin, a brim of 3 mm, a nozzle
    /// of 0.4 mm and a first layer of 0.2 mm.
    #[test]
    fn a_brim_is_laid_in_whole_loops() {
        assert_eq!((15. + estimate_brim_real_width(3., 0.4, 0.2, true)) as f64, 18.19955825805664);
        assert_eq!(estimate_brim_real_width(0., 0.4, 0.2, true), 0.);
    }
}
