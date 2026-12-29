//! PrintObject.cpp:157-295: round holes that span several layers become polyholes (`hole_to_polyhole`).

use crate::config_access::ConfigAccess;
use libslic3r::geometry::{Point, Polygon, Polygons};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{scaled_epsilon, scaling_factor, EPSILON};
use libslic3r::print_object::PrintObject;
use std::cmp::Ordering;

/// `std::tuple<Point, float, int, coord_t, bool>`: centre, largest radius, filament of the walls, allowed variation, twist.
#[derive(Clone, Copy)]
struct HoleId {
    center: Point,
    diameter_max: f32,
    extruder_id: i32,
    max_variation: i64,
    twist: bool,
}

impl HoleId {
    /// `operator<` of the tuple.
    fn cmp(&self, other: &HoleId) -> Ordering {
        (self.center.x, self.center.y)
            .cmp(&(other.center.x, other.center.y))
            .then(self.diameter_max.total_cmp(&other.diameter_max))
            .then(self.extruder_id.cmp(&other.extruder_id))
            .then(self.max_variation.cmp(&other.max_variation))
            .then(self.twist.cmp(&other.twist))
    }
}

/// The `Polygon*` of the C++: a hole of the slices of a layer.
#[derive(Clone, Copy)]
struct HolePlace {
    layer: usize,
    region: usize,
    surface: usize,
    hole: usize,
}

/// Point.hpp:256 `double distance_to(const Point &point) const`
fn distance(a: Point, b: Point) -> f64 {
    let (x, y) = ((b.x - a.x) as f64, (b.y - a.y) as f64);
    (x * x + y * y).sqrt()
}

/// PrintObject.cpp:157-183 `Polygons create_polyholes(const Point center, const coord_t radius, const coord_t nozzle_diameter, bool
/// multiple)`. The sums with a product are one operation in the C++, and the centre is added as a float.
fn create_polyholes(center: Point, radius: i64, nozzle_diameter: i64, multiple: bool) -> Polygons {
    // n = max(round(2 * d), 3); // for 0.4mm nozzle
    let unscaled = |value: i64| value as f64 * scaling_factor();
    let nb_edges = 3.max((4.0 * unscaled(radius) * 0.4 / unscaled(nozzle_diameter)).round() as i32) as usize;
    // cylinder(h = h, r = d / cos (180 / n), $fn = n);
    //create x polyholes by rotation if multiple
    let pi = std::f64::consts::PI as f32;
    let (nb_polyhole, rotation) = if multiple { (5, 2. * pi / (nb_edges * 5) as f32) } else { (1, 0.) };
    let mut list: Polygons = vec![Polygon::new(); nb_polyhole];
    for i_poly in 0..nb_polyhole {
        let pts = if i_poly % 2 == 0 { &mut list[i_poly / 2] } else { &mut list[nb_polyhole.div_ceil(2) + i_poly / 2] };
        let new_radius = radius as f32 / (std::f64::consts::PI / nb_edges as f64).cos() as f32;
        for i_edge in 0..nb_edges {
            let angle = rotation.mul_add(i_poly as f32, (pi * 2. * i_edge as f32) / nb_edges as f32);
            let x = new_radius.mul_add(angle.cos(), center.x as f32) as f64;
            let y = new_radius.mul_add(angle.sin(), center.y as f32) as f64;
            pts.push(Point::new(x.round() as _, y.round() as _));
        }
        pts.make_clockwise();
    }
    //alternate
    list
}

/// PrintObject.cpp:192-250: the circular holes of a layer. `threshold` and the rest are read from the hole's region.
fn circular_holes(layer_idx: usize, layer: &Layer) -> Vec<(HoleId, HolePlace)> {
    let mut found = Vec::new();
    for (region_idx, layerm) in layer.regions().iter().enumerate() {
        let region = layerm.region();
        let config = region.config().engine_options.get();
        if !config.boolean("hole_to_polyhole") {
            continue;
        }
        for (surface_idx, surf) in layerm.slices.surfaces.iter().enumerate() {
            for (hole_idx, hole) in surf.expolygon.holes.iter().enumerate() {
                //test if convex (as it's clockwise bc it's a hole, we have to do the opposite)
                if !(hole.convex_points(std::f64::consts::PI).is_empty() && hole.points.len() > 8) {
                    continue;
                }
                // Computing circle center
                let center = hole.centroid();
                let (mut diameter_min, mut diameter_max, mut diameter_sum) = (f32::MAX as f64, 0f64, 0f64);
                for &point in &hole.points {
                    let dist = distance(point, center);
                    diameter_min = diameter_min.min(dist);
                    diameter_max = diameter_max.max(dist);
                    diameter_sum += dist;
                }
                //also use center of lines to check it's not a rectangle
                let (mut diameter_line_min, mut diameter_line_max) = (f32::MAX as f64, 0f64);
                for l in hole.lines() {
                    let midline = Point::new((l.a.x + l.b.x) / 2, (l.a.y + l.b.y) / 2);
                    let dist = distance(center, midline);
                    diameter_line_min = diameter_line_min.min(dist);
                    diameter_line_max = diameter_line_max.max(dist);
                }

                // SCALED_EPSILON was a bit too harsh. Now using a config, as some may want some harsh setting and some don't.
                let threshold = config.float_or_percent("hole_to_polyhole_threshold").get_abs_value(diameter_sum / hole.points.len() as f64 * scaling_factor());
                let max_variation = scaled_epsilon().max(threshold / scaling_factor()) as i64;
                let allowed = (max_variation * 2) as f64;
                if diameter_max - diameter_min < allowed && diameter_line_max - diameter_line_min < allowed {
                    let id = HoleId {
                        center,
                        diameter_max: diameter_max as f32,
                        extruder_id: config.int("wall_filament"),
                        max_variation,
                        twist: config.boolean("hole_to_polyhole_twisted"),
                    };
                    found.push((id, HolePlace { layer: layer_idx, region: region_idx, surface: surface_idx, hole: hole_idx }));
                }
            }
        }
    }
    found
}

/// PrintObject.cpp:185-295 `void PrintObject::_transform_hole_to_polyholes()`: detect and convert holes to polyholes,
/// implementation is ported from SuperSlicer
pub(super) fn _transform_hole_to_polyholes(this: &mut PrintObject) {
    // get all circular holes for each layer
    // the id is center-diameter-extruderid
    let mut layerid2center: Vec<Vec<(HoleId, HolePlace)>> =
        this.layers().iter().enumerate().map(|(layer_idx, layer)| circular_holes(layer_idx, layer)).collect();
    //sort holes per center-diameter
    let mut id2layerz2hole: Vec<(HoleId, Vec<HolePlace>)> = Vec::new();

    //search & find hole that span at least X layers
    let min_nb_layers = 2;
    let layers = this.layers();
    for layer_idx in 0..layers.len() {
        for hole_idx in 0..layerid2center[layer_idx].len() {
            //get all other same polygons
            let (id, place) = layerid2center[layer_idx][hole_idx];
            let mut max_z = layers[layer_idx].print_z as f32;
            let mut holes = vec![place];
            for search_layer_idx in layer_idx + 1..layers.len() {
                let layer = &layers[search_layer_idx];
                if layer.print_z - layer.height - max_z as f64 > EPSILON {
                    break;
                }
                //search an other polygon with same id
                let same = layerid2center[search_layer_idx].iter().position(|(search_id, _)| {
                    id.extruder_id == search_id.extruder_id
                        && distance(id.center, search_id.center) < id.max_variation as f64
                        && (id.diameter_max - search_id.diameter_max).abs() < id.max_variation as f32
                });
                if let Some(search_hole_idx) = same {
                    max_z = layer.print_z as f32;
                    holes.push(layerid2center[search_layer_idx].remove(search_hole_idx).1);
                }
            }
            //check if strait hole or first layer hole (cause of first layer compensation)
            if holes.len() >= min_nb_layers || (holes.len() == 1 && holes[0].layer == 0) {
                // `std::map::emplace`: the first one of an id stays
                if let Err(position) = id2layerz2hole.binary_search_by(|(other, _)| other.cmp(&id)) {
                    id2layerz2hole.insert(position, (id, holes));
                }
            }
        }
    }
    //create a polyhole per id and replace holes points by it.
    for (id, places) in id2layerz2hole {
        let nozzle_diameter = this.print_config.engine_options.get().float_at("nozzle_diameter", (id.extruder_id - 1) as usize);
        let polyholes = create_polyholes(id.center, id.diameter_max as i64, (nozzle_diameter / scaling_factor()) as i64, id.twist);
        for place in places {
            let polyhole = &polyholes[place.layer % polyholes.len()];
            let layer = &mut this.layers_mut()[place.layer];
            // copy
            let replaced = &mut layer.regions_mut()[place.region].slices.surfaces[place.surface].expolygon.holes[place.hole].points;
            let previous = std::mem::replace(replaced, polyhole.points.clone());
            //search the clone in layers->slices
            for poly_slice in layer.lslices.iter_mut().flat_map(|explo_slice| &mut explo_slice.holes) {
                if poly_slice.points == previous {
                    poly_slice.points = polyhole.points.clone();
                }
            }
        }
    }
}
