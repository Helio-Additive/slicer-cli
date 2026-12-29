//! OrcaSlicer's `Arrange.cpp` where it is not Snapmaker Orca's (`libslic3r_snapmaker::arrange`): the room on the bed for the parts
//! with what keeps them apart, and the filament that settles the order of two parts. A belt printer's packing along the belt and
//! the clearance of a compacted prime tower are the desktop app's: the command line sets neither.

use libslic3r::arrange::{libnest2d, ArrangeParams, ArrangePolygon, ArrangePolygons};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r::config::ConfigOptionResolver;
use libslic3r::geometry::{BoundingBox, Point, Points};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::Coord;
use libslic3r_snapmaker::arrange::nfpplacer::PlacerRules;
use libslic3r_snapmaker::arrange::{
    get_shrink_bedpts, has_skirt, inflate_selected_items, scaled, scaled_float, sequential_distance, update_arrange_params,
    update_selected_items_axis_align, update_unselected_items_inflation, ArrangeRules, MAX_OUTER_NOZZLE_DIAMETER,
};
use std::f64::consts::PI;

pub const RULES: ArrangeRules = ArrangeRules {
    // Arrange.cpp:509-515: only a bed exclusion volume may leave a part alone, and no printer states one.
    placer: PlacerRules { should_check_collision: |_, _| true, pile_stays_on_bin: true },
    similar_areas_by_filament: true,
    keeps_fixed_item: |item, bin| {
        let (item, bin) = (item.bounding_box(), bin.bounding_box());
        let apart = |max: Point, min: Point| max.x < min.x || max.y < min.y;
        !apart(item.max_corner(), bin.min_corner()) && !apart(bin.max_corner(), item.min_corner())
    },
};

/// PrintConfig.cpp:14438-14470 `get_real_skirt_dist`
pub fn get_real_skirt_dist(config: &DynamicPrintConfig) -> f32 {
    if !has_skirt(config) {
        return 0.0;
    }
    let mut loops = config.int("skirt_loops");
    if config.option("draft_shield").is_some() && config.int("draft_shield") != 0 && loops == 0 {
        loops = 1;
    }
    let nozzles = if config.option("nozzle_diameter").is_some() { config.floats("nozzle_diameter") } else { &[] };
    let nozzle = nozzles.iter().copied().reduce(f64::max).unwrap_or(0.4_f32 as f64) as f32;
    // A line width can be a percent of the nozzle diameter.
    let line_width =
        |key: &str| if config.option(key).is_some() { config.float_or_percent(key).get_abs_value(nozzle as f64) as f32 } else { 0.0 };
    let mut width = line_width("initial_layer_line_width");
    if width <= 0.0 {
        width = line_width("line_width");
    }
    if width <= 0.0 {
        width = nozzle;
    }
    (loops as f32).mul_add(width, config.float("skirt_distance") as f32)
}

/// Arrange.cpp:171-178 `packed_size`: the size of an item as the nester packs it, inflated with square joins and then turned
fn packed_size(ap: &ArrangePolygon, inflation: Coord, rotation: f64) -> Point {
    let mut inflated = ap.poly.clone();
    if inflation > 0 {
        libnest2d::offset(&mut inflated, inflation);
    }
    inflated.contour.rotate(rotation);
    let bb = BoundingBox::from_points(&inflated.contour.points);
    Point::new(bb.max.x - bb.min.x, bb.max.y - bb.min.y)
}

/// Arrange.cpp:180-187 `struct ItemSizes`: an item's inflation as set, the rotation it is measured at, and its packed size without
/// and with the inflation
struct ItemSizes {
    inflation: Coord,
    rotation: f64,
    bare: Point,
    inflated: Point,
}

/// Arrange.cpp:189-205 `cap_to_room`: lowers the inflation of `ap`, which starts as `item`'s, so it fits `room` where it can, and
/// returns its packed size.
fn cap_to_room(ap: &mut ArrangePolygon, item: &ItemSizes, room: &Point) -> Point {
    let mut size = item.inflated;
    // The packed size grows convexly with the inflation, so one step along the line from the bare size fits the item, and a
    // second covers rounding.
    for _ in 0..2 {
        if ap.inflation <= 0 || (size.x <= room.x && size.y <= room.y) {
            break;
        }
        let mut ratio = 1.0_f64;
        for (size, room, bare) in [(size.x, room.x, item.bare.x), (size.y, room.y, item.bare.y)] {
            if size > room {
                ratio = ratio.min((room - bare) as f64 / (size - bare) as f64);
            }
        }
        ap.inflation = (ap.inflation as f64 * ratio.max(0.0)) as Coord;
        size = packed_size(ap, ap.inflation, item.rotation);
    }
    size
}

/// Arrange.cpp:207-212 `is_box_bed`: whether the bed fills its bounding box, so the nester packs it as a box
fn is_box_bed(bed: &Points) -> bool {
    libslic3r::arrange::call_with_bed(bed, |bed| matches!(bed, libslic3r::arrange::ArrangeBed::Box(_)))
}

/// Arrange.cpp:214-315 `update_selected_items_inflation`
pub fn update_selected_items_inflation(selected: &mut ArrangePolygons, bed_shape: &Points, params: &mut ArrangeParams) {
    // do not inflate brim_width. Objects are allowed to have overlapped brim.
    let bedbb = BoundingBox::from_points(bed_shape);
    let (bed_x, bed_y) = (bedbb.max.x - bedbb.min.x, bedbb.max.y - bedbb.min.y);
    // set obj distance for auto seq_print
    if params.is_seq_print {
        // The gap Print::sequential_print_clearance_valid() requires between short objects.
        sequential_distance(selected, params, MAX_OUTER_NOZZLE_DIAMETER);
    }
    let (brim_max, plate_has_tree_support) = inflate_selected_items(selected, params);

    // The inflation past every item's brim or tree support only keeps items apart, so the bed may grow by it, and by all of it
    // when printing by object. A round bed would grow unevenly at its diagonals, so a set distance grows only a rectangular bed.
    let mut reach = if params.is_seq_print {
        params.min_obj_distance / 2
    } else if is_box_bed(bed_shape) {
        params.min_obj_distance / 2 - if plate_has_tree_support { scaled(brim_max / 2.0) } else { scaled(brim_max) }
    } else {
        0
    }
    .max(0);

    // Kept between an item and the edge of the arrange bed, since the nester cannot place an item beside one that fills the bed
    // exactly.
    let slack = scaled(EPSILON);
    let skirt = scaled_float(params.brim_skirt_distance);
    // The bed less the room for the skirt and the slack, grown by `grow`.
    let room = |grow: Coord| {
        let edge = 2 * (skirt + slack - grow);
        Point::new(bed_x - edge, bed_y - edge)
    };
    // An item no larger than the bed less the room for the skirt can be placed.
    let plain = Point::new(room(0).x + 2 * slack, room(0).y + 2 * slack);
    let fits = |bare: &Point| bare.x <= plain.x && bare.y <= plain.y;
    let (allow_rotations, is_seq_print) = (params.allow_rotations, params.is_seq_print);
    // With rotations allowed the nester turns an item that does not fit as it lies, so no item is too big for the bed.
    let placeable = |item: &ItemSizes| allow_rotations || fits(&item.bare);

    let sizes: Vec<ItemSizes> = selected
        .iter()
        .map(|ap| {
            let mut rotation = ap.rotation;
            let mut bare = packed_size(ap, 0, rotation);
            // An item the nester has to turn is measured at an angle it fits along the bed's axes, if there is one. Printing by
            // object nothing is capped, so every item is measured as it lies.
            if allow_rotations && !is_seq_print && !fits(&bare) {
                for turned in [0.0, PI / 2.0, ap.rotation + PI / 2.0] {
                    let size = packed_size(ap, 0, turned);
                    if fits(&size) {
                        rotation = turned;
                        bare = size;
                        break;
                    }
                }
            }
            ItemSizes { inflation: ap.inflation, rotation, bare, inflated: packed_size(ap, ap.inflation, rotation) }
        })
        .collect();
    // Caps every item to the bed grown by `grow` and returns the largest that can be placed, as packed.
    let cap_items = |selected: &mut ArrangePolygons, grow: Coord| {
        let fit = room(grow);
        let mut largest = Point::new(0, 0);
        for (ap, item) in selected.iter_mut().zip(&sizes) {
            ap.inflation = item.inflation;
            // An almost bed filling item gets less inflation, or it could never be placed. An item too big for the bed keeps all
            // of it and stays too big for the grown bed, unless the nester may turn it. Printing by object, the distance keeps
            // the extruder clear of printed objects, so it is never shrunk.
            let size = if !is_seq_print && placeable(item) { cap_to_room(ap, item, &fit) } else { item.inflated };
            if placeable(item) {
                largest = Point::new(largest.x.max(size.x), largest.y.max(size.y));
            }
        }
        largest
    };
    let mut largest = cap_items(selected, reach);
    // An item cut to less inflation than the reach could be placed off the bed, so the bed does not grow. An item that fills the
    // bed falls short by the slack at most, which BuildVolume::BedEpsilon covers.
    if reach > 0 && selected.iter().zip(&sizes).any(|(ap, item)| placeable(item) && ap.inflation + slack < reach) {
        reach = 0;
        largest = cap_items(selected, reach);
    }

    // Give the bed margin, which the arrange bed keeps from the printable area, back where the largest item needs it. The skirt
    // keeps its room: pushing a skirt off the bed is worse than saying the item does not fit.
    let unscaled = |v: Coord| v as f64 * scaling_factor();
    if !selected.is_empty() {
        let skirt = params.brim_skirt_distance as f64;
        let margin = |bed: Coord, item: Coord| (unscaled(bed - item + 2 * (reach - slack)) / 2.0).max(0.0);
        params.bed_shrink_x = (params.bed_shrink_x as f64).min(skirt.max(margin(bed_x, largest.x))) as f32;
        params.bed_shrink_y = (params.bed_shrink_y as f64).min(skirt.max(margin(bed_y, largest.y))) as f32;
    }
    // Grow the bed by the reach, so the items themselves keep the bed margin.
    params.bed_shrink_x -= unscale_float(reach);
    params.bed_shrink_y -= unscale_float(reach);
}

/// `unscale<float>(v)`: in single precision
fn unscale_float(v: Coord) -> f32 {
    v as f32 * scaling_factor() as f32
}

/// Arrange.cpp:317-344 `update_unselected_items_inflation`: bed_shrink_x includes the bed's growth by min_obj_distance / 2; it is
/// added back so the gap is the bed margin.
pub fn update_unselected_items(unselected: &mut ArrangePolygons, params: &ArrangeParams) {
    let shift = (params.bed_shrink_x.min(0.0), params.bed_shrink_y.min(0.0));
    update_unselected_items_inflation(unselected, params, unscale_float(params.min_obj_distance), shift);
}

/// The steps of the command line before it arranges a plate (cli_plate_arrange.cpp:931-936), for the shape of the bed. Returns the
/// bed to arrange on.
pub fn update_params_and_items(
    config: &DynamicPrintConfig, bed: &Points, selected: &mut ArrangePolygons, unselected: &mut ArrangePolygons, params: &mut ArrangeParams,
) -> Points {
    update_arrange_params(params, get_real_skirt_dist(config));
    update_selected_items_inflation(selected, bed, params);
    update_unselected_items(unselected, params);
    update_selected_items_axis_align(selected, params);
    get_shrink_bedpts(bed, params)
}
