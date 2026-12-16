//! PrintObject.cpp:209-347: round holes printed as polygons with few corners ("polyholes").

use libslic3r::geometry::{Point, Polygon, Polygons};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::{scaled_epsilon, scaling_factor, EPSILON};
use libslic3r::print_object::PrintObject;
use libslic3r::Coord;
use libslic3r_snapmaker::config_access::ConfigAccess;
use std::f64::consts::PI;

/// The `std::tuple<Point, float, int, coord_t, bool, int>` of the C++: holes that print alike.
#[derive(Clone, Copy, PartialEq)]
struct HoleId {
    center: Point,
    diameter_max: f32,
    extruder_id: i32,
    max_variation: Coord,
    twist: bool,
    max_edges: i32,
}

/// The `Polygon*` of the C++: a hole of a surface of a region of a layer.
#[derive(Clone, Copy)]
struct HoleRef {
    layer: usize,
    region: usize,
    surface: usize,
    hole: usize,
}

/// PrintObject.cpp:209-235 `Polygons create_polyholes(const Point center, const coord_t radius, const coord_t nozzle_diameter,
/// bool multiple, int max_edges)`
fn create_polyholes(center: Point, radius: Coord, nozzle_diameter: Coord, multiple: bool, max_edges: i32) -> Polygons {
    let unscaled = |v: Coord| v as f64 * scaling_factor();
    // n = max(round(2 * d), 3); // for 0.4mm nozzle
    let nb_edges = max_edges.min(3.max((4. * unscaled(radius) * 0.4 / unscaled(nozzle_diameter)).round() as i32)) as usize;
    // cylinder(h = h, r = d / cos (180 / n), $fn = n);
    //create x polyholes by rotation if multiple
    let mut nb_polyhole = 1;
    let mut rotation = 0f32;
    if multiple {
        nb_polyhole = 5;
        rotation = 2. * PI as f32 / (nb_edges * nb_polyhole) as f32;
    }
    let mut list: Polygons = vec![Polygon::new(); nb_polyhole];
    for i_poly in 0..nb_polyhole {
        let pts = if i_poly % 2 == 0 { &mut list[i_poly / 2] } else { &mut list[(nb_polyhole + 1) / 2 + i_poly / 2] };
        let new_radius = radius as f32 / (PI / nb_edges as f64).cos() as f32;
        for i_edge in 0..nb_edges {
            let angle = rotation.mul_add(i_poly as f32, (PI as f32 * 2. * i_edge as f32) / nb_edges as f32);
            pts.points.push(Point::new(
                f64::from(new_radius.mul_add(angle.cos(), center.x as f32)).round() as Coord,
                f64::from(new_radius.mul_add(angle.sin(), center.y as f32)).round() as Coord,
            ));
        }
        pts.make_clockwise();
    }
    //alternate
    list
}

/// The `id` of a hole that is round enough, PrintObject.cpp:256-287.
fn round_hole_id(layerm: &LayerRegion, hole: &Polygon) -> Option<HoleId> {
    //test if convex (as it's clockwise bc it's a hole, we have to do the opposite)
    if !hole.convex_points(PI).is_empty() || hole.points.len() <= 8 {
        return None;
    }
    let region_config = layerm.region().config().engine_options.get();
    // Computing circle center
    let center = hole.centroid();
    let (mut diameter_min, mut diameter_max) = (f64::from(f32::MAX), 0f64);
    let mut diameter_sum = 0f64;
    for point in &hole.points {
        let dist = point.distance_to(&center);
        diameter_min = diameter_min.min(dist);
        diameter_max = diameter_max.max(dist);
        diameter_sum += dist;
    }
    //also use center of lines to check it's not a rectangle
    let (mut diameter_line_min, mut diameter_line_max) = (f64::from(f32::MAX), 0f64);
    for l in hole.lines() {
        let midline = Point::new((l.a.x + l.b.x) / 2, (l.a.y + l.b.y) / 2);
        let dist = center.distance_to(&midline);
        diameter_line_min = diameter_line_min.min(dist);
        diameter_line_max = diameter_line_max.max(dist);
    }

    // SCALED_EPSILON was a bit too harsh. Now using a config, as some may want some harsh setting and some don't.
    let mean = diameter_sum / hole.points.len() as f64 * scaling_factor();
    let threshold = region_config.float_or_percent("hole_to_polyhole_threshold").get_abs_value(mean);
    let max_variation = scaled_epsilon().max(threshold / scaling_factor()) as Coord;
    let round = diameter_max - diameter_min < (max_variation * 2) as f64 && diameter_line_max - diameter_line_min < (max_variation * 2) as f64;
    round.then(|| HoleId {
        center,
        diameter_max: diameter_max as f32,
        extruder_id: region_config.int("outer_wall_filament_id"),
        max_variation,
        twist: region_config.boolean("hole_to_polyhole_twisted"),
        max_edges: region_config.int("hole_to_polyhole_max_edges"),
    })
}

/// PrintObject.cpp:240-294: all circular holes of a layer.
fn round_holes(layer_idx: usize, layer: &Layer) -> Vec<(HoleId, HoleRef)> {
    let mut holes = Vec::new();
    for (region_idx, layerm) in layer.regions().iter().enumerate() {
        if !layerm.region().config().engine_options.get().boolean("hole_to_polyhole") {
            continue;
        }
        for (surface_idx, surf) in layerm.slices.surfaces.iter().enumerate() {
            for (hole_idx, hole) in surf.expolygon.holes.iter().enumerate() {
                if let Some(id) = round_hole_id(layerm, hole) {
                    holes.push((id, HoleRef { layer: layer_idx, region: region_idx, surface: surface_idx, hole: hole_idx }));
                }
            }
        }
    }
    holes
}

/// PrintObject.cpp:237-347 `void PrintObject::_transform_hole_to_polyholes()`
///
/// Detect and convert holes to polyholes, implementation is ported from SuperSlicer
pub fn transform_hole_to_polyholes(this: &mut PrintObject) {
    // get all circular holes for each layer
    // the id is center-diameter-extruderid
    let mut layerid2center: Vec<Vec<(HoleId, HoleRef)>> =
        this.layers().iter().enumerate().map(|(layer_idx, layer)| round_holes(layer_idx, layer)).collect();

    //sort holes per center-diameter
    let mut id2layerz2hole: Vec<(HoleId, Vec<HoleRef>)> = Vec::new();

    //search & find hole that span at least X layers
    let min_nb_layers = 2;
    for layer_idx in 0..layerid2center.len() {
        for hole_idx in 0..layerid2center[layer_idx].len() {
            //get all other same polygons
            let (id, first) = layerid2center[layer_idx][hole_idx];
            let mut max_z = this.layers()[layer_idx].print_z as f32;
            let mut holes = vec![first];
            for search_layer_idx in layer_idx + 1..layerid2center.len() {
                let search_layer = &this.layers()[search_layer_idx];
                if search_layer.print_z - search_layer.height - f64::from(max_z) > EPSILON {
                    break;
                }
                //search an other polygon with same id
                let found = layerid2center[search_layer_idx].iter().position(|(search_id, _)| {
                    id.extruder_id == search_id.extruder_id
                        && id.center.distance_to(&search_id.center) < id.max_variation as f64
                        && (id.diameter_max - search_id.diameter_max).abs() < id.max_variation as f32
                });
                if let Some(search_hole_idx) = found {
                    max_z = search_layer.print_z as f32;
                    holes.push(layerid2center[search_layer_idx].remove(search_hole_idx).1);
                }
            }
            //check if strait hole or first layer hole (cause of first layer compensation)
            if (holes.len() >= min_nb_layers || (holes.len() == 1 && holes[0].layer == 0)) && !id2layerz2hole.iter().any(|(other, _)| *other == id) {
                id2layerz2hole.push((id, holes));
            }
        }
    }
    //create a polyhole per id and replace holes points by it.
    for (id, holes) in id2layerz2hole {
        let nozzle_diameter = this.print_config.engine_options.get().float_at("nozzle_diameter", (id.extruder_id - 1) as usize);
        let polyholes =
            create_polyholes(id.center, id.diameter_max as Coord, (nozzle_diameter / scaling_factor()) as Coord, id.twist, id.max_edges);
        for at in holes {
            let polyhole = &polyholes[at.layer % polyholes.len()];
            let layer = &mut this.layers_mut()[at.layer];
            let poly_to_replace =
                std::mem::replace(&mut layer.regions_mut()[at.region].slices.surfaces[at.surface].expolygon.holes[at.hole].points, polyhole.points.clone());
            //search the clone in layers->slices
            for poly_slice in layer.lslices.iter_mut().flat_map(|explo_slice| &mut explo_slice.holes) {
                if poly_slice.points == poly_to_replace {
                    poly_slice.points = polyhole.points.clone();
                }
            }
        }
    }
}
