//! GCode.cpp:2708-2866 `static void set_mass_locator(GCodeProcessor &processor, const Print &print)`: which object instance an
//! extrusion belongs to.
//!
//! Only `--export-statistics` reads it here. The C++ asks the locator while it reads the G-code; here the processor keeps the
//! extrusions ([`MassMove`]) and they are located, in their order, once it is done. The masses of the plate and of the bodies, the
//! moments and the boxes are read by the app's preview alone and left out.

use crate::connected_bodies::{connected_bodies, IslandLocator};
use crate::gcode::g_code_processor::{MassMove, ObjectMass};
use crate::print::Print;
use libslic3r::bounding_box::BoundingBox;
use libslic3r::geometry::{ExPolygon, Point};
use libslic3r::libslic3r::scaling_factor;
use libslic3r::Coord;

/// `scaled<coord_t>(v)`
fn scaled(v: f64) -> Coord {
    (v / scaling_factor()) as Coord
}

struct Object<'a> {
    first_instance: usize,
    /// The shift of each instance.
    shifts: Vec<Point>,
    print_zs: Vec<f64>,
    /// Per layer, a locator whose boxes are widened for walls reaching past them.
    islands: Vec<IslandLocator<'a>>,
    /// Per instance, whether its widened box reaches another's, so that the box of an island proves nothing.
    crowded: Vec<bool>,
}

#[derive(Clone, Copy)]
struct Hit {
    object: usize,
    instance: usize,
    layer: usize,
    island: usize,
}

struct MassLocator<'a> {
    objects: Vec<Object<'a>>,
    footprints: Vec<BoundingBox>,
    last: Option<Hit>,
}

/// The masses of the object instances and of their supports, numbered alike (`object_masses` and `support_masses`).
pub fn object_masses(print: &Print<'_>, moves: &[MassMove]) -> (Vec<ObjectMass>, Vec<ObjectMass>) {
    let mut masses: Vec<ObjectMass> = Vec::new();
    let mut objects: Vec<Object<'_>> = Vec::new();
    for (object_idx, object) in print.objects().iter().enumerate() {
        let instances = print.instances_of(object_idx);
        let (false, Some(first)) = (object.layers.is_empty(), instances.first()) else { continue };
        // Bodies for assemblies only, as the Prepare tab counts them: those separated infills found, if it needed them.
        let volumes = &first.model_object.volumes;
        let assembly = volumes.iter().filter(|v| v.is_model_part()).count() > 1 || volumes.iter().any(|v| v.is_negative_volume());
        let mut count = 0;
        if assembly {
            count = object.separated_body_bboxes.len();
            if count == 0 || object.layers.iter().any(|l| l.lslices_separated_component_ids.len() != l.lslices.len()) {
                let islands: Vec<&[ExPolygon]> = object.layers.iter().map(|layer| layer.lslices.as_slice()).collect();
                count = connected_bodies(&islands).1;
            }
        }
        let has_bodies = count >= 2;
        let first_instance = masses.len();
        for instance in instances {
            // Copies of another rotation or scale slice as objects of their own, so number them in the model object.
            let model_instances = &instance.model_object.instances;
            let index = model_instances.iter().position(|other| std::ptr::eq(other, instance.model_instance)).unwrap_or(model_instances.len());
            masses.push(ObjectMass { name: instance.model_object.name.clone(), instance: index as i32, ..Default::default() });
        }
        // Without bodies only the instance matters, which any island box of an instance no other reaches proves. The
        // islands of crowded instances are tested strictly anyway.
        objects.push(Object {
            first_instance,
            shifts: instances.iter().map(|instance| instance.shift).collect(),
            print_zs: object.layers.iter().map(|layer| layer.print_z).collect(),
            islands: object.layers.iter().map(|layer| IslandLocator::new(&layer.lslices, scaled(1.), has_bodies)).collect(),
            crowded: Vec::new(),
        });
    }
    let mut supports = vec![ObjectMass::default(); masses.len()];
    if objects.is_empty() {
        return (masses, supports);
    }
    let mut boxes = Vec::with_capacity(masses.len());
    for o in &objects {
        let mut bbox = BoundingBox::new();
        for island in o.islands.iter().flat_map(IslandLocator::boxes) {
            bbox.merge_bb(island);
        }
        for shift in &o.shifts {
            let mut moved = bbox;
            moved.translate(shift.x as f64, shift.y as f64);
            boxes.push(moved);
        }
    }
    for o in &mut objects {
        let reaches_another = |i: usize| boxes.iter().enumerate().any(|(j, other)| j != i && boxes[i].overlap(other));
        o.crowded = (0..o.shifts.len()).map(|instance| reaches_another(o.first_instance + instance)).collect();
    }

    let mut locator = MassLocator { objects, footprints: boxes, last: None };
    for mass_move in moves {
        let (masses, found) =
            if mass_move.support { (&mut supports, locator.locate_support(mass_move.point)) } else { (&mut masses, locator.locate(mass_move.point)) };
        if let Some(index) = found {
            masses[index].add(mass_move);
        }
    }
    (masses, supports)
}

impl MassLocator<'_> {
    /// Supports stand below and around their object: the instance whose footprint holds the point, the one whose center
    /// is nearest among several, else the nearest footprint.
    fn locate_support(&self, point: [f64; 3]) -> Option<usize> {
        let p = Point::new(scaled(point[0]), scaled(point[1]));
        let squared_norm = |x: Coord, y: Coord| (x as f64) * (x as f64) + (y as f64) * (y as f64);
        let (mut found, mut inside, mut best) = (None, false, f64::MAX);
        for (i, bbox) in self.footprints.iter().enumerate() {
            let outside = |min: Coord, max: Coord, p: Coord| (min - p).max(p - max).max(0);
            let gap = squared_norm(outside(bbox.min.x, bbox.max.x, p.x), outside(bbox.min.y, bbox.max.y, p.y));
            let is_in = gap == 0.;
            let center = bbox.center();
            let d = if is_in { squared_norm(center.x - p.x, center.y - p.y) } else { gap };
            if (is_in && !inside) || (is_in == inside && d < best) {
                (found, inside, best) = (Some(i), is_in, d);
            }
        }
        found
    }

    fn local(&self, point: [f64; 3], object: usize, instance: usize) -> Point {
        let shift = self.objects[object].shifts[instance];
        Point::new(scaled(point[0]) - shift.x, scaled(point[1]) - shift.y)
    }

    fn location(&mut self, hit: Hit) -> Option<usize> {
        self.last = Some(hit);
        Some(self.objects[hit.object].first_instance + hit.instance)
    }

    fn locate(&mut self, point: [f64; 3]) -> Option<usize> {
        const Z_TOLERANCE: f64 = 0.002;
        // A point lies on the first layer whose print_z is at least its height less the tolerance, as spiral vase rises
        // through each layer. Both paths below pick it alike, as lower_bound does.
        let z = point[2] - Z_TOLERANCE;
        // Extrusions mostly follow each other on one island.
        if let Some(last) = self.last {
            let o = &self.objects[last.object];
            if o.print_zs[last.layer] >= z
                && (last.layer == 0 || o.print_zs[last.layer - 1] < z)
                && o.islands[last.layer].holds(last.island, &self.local(point, last.object, last.instance), o.crowded[last.instance])
            {
                return self.location(last);
            }
        }
        // Outside the islands of instances crowding each other, the nearest outline.
        let mut nearest = None;
        let mut distance = f64::MAX;
        for object in 0..self.objects.len() {
            let o = &self.objects[object];
            let layer = o.print_zs.partition_point(|print_z| *print_z < z);
            if layer == o.print_zs.len() {
                continue;
            }
            for instance in 0..o.shifts.len() {
                let Some((island, d)) = o.islands[layer].find(&self.local(point, object, instance), o.crowded[instance]) else { continue };
                let hit = Hit { object, instance, layer, island };
                if d == 0. || !o.crowded[instance] {
                    return self.location(hit);
                }
                if d < distance {
                    distance = d;
                    nearest = Some(hit);
                }
            }
        }
        nearest.and_then(|hit| self.location(hit))
    }
}
