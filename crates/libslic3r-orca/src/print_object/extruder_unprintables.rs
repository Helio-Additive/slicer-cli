//! PrintObject.cpp:349-515 `PrintObject::detect_extruder_geometric_unprintables`: the filaments of an object whose
//! extrusions an extruder of a printer with several cannot reach.

use crate::clipper_utils::{diff_ex, intersection};
use crate::model::intersects_bed_exclude_regions;
use crate::print::applied::printing_extruders;
use crate::print::{region_config, Print, PrintInstance};
use crate::print_config::bed_exclude::get_bed_excluded_regions_by_extruder;
use libslic3r::bounding_box::BoundingBox;
use libslic3r::geometry::{ExPolygon, Point, Polygon};
use libslic3r::print_region::PrintRegion;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::scale_;
use std::collections::BTreeSet;

/// The filaments, counted from zero, of the infill and of the walls of a region.
struct RegionFilaments {
    infill: Vec<i32>,
    walls: Vec<i32>,
}

impl RegionFilaments {
    fn of(region: &PrintRegion) -> Self {
        let config = region_config(region);
        let set = |keys: &[&str]| keys.iter().map(|key| config.int(key)).filter(|&id| id > 0).map(|id| id - 1).collect();
        RegionFilaments {
            infill: set(&["internal_solid_filament_id", "top_surface_filament_id", "bottom_surface_filament_id", "sparse_infill_filament_id"]),
            walls: set(&["outer_wall_filament_id", "inner_wall_filament_id"]),
        }
    }
}

/// `get_extents(const ExPolygons&)`
fn extents_of_expolygons(expolygons: &[ExPolygon]) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    for expolygon in expolygons.iter().filter(|expolygon| !expolygon.contour.points.is_empty()) {
        bbox.merge_bb(&BoundingBox::new_from_points_slice(&expolygon.contour.points));
    }
    bbox
}

/// `get_extents(const Polygons&)`
fn extents_of_polygons(polygons: &[Polygon]) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    for polygon in polygons.iter().filter(|polygon| !polygon.points.is_empty()) {
        bbox.merge_bb(&BoundingBox::new_from_points_slice(&polygon.points));
    }
    bbox
}

/// PrintObject.cpp:349-515
pub fn detect_extruder_geometric_unprintables(print: &Print<'_>, object_idx: usize) -> Result<Vec<BTreeSet<i32>>, String> {
    let config = print.config();
    let extruder_size = config.floats("nozzle_diameter").len();
    let mut geometric_unprintables = vec![BTreeSet::new(); extruder_size]; // the container to return
    if extruder_size == 1 {
        return Ok(geometric_unprintables);
    }
    let object = &print.objects()[object_idx];
    let layers = &object.layers;

    // the filaments of an object that touches a region its extruder must keep out of
    let origin = print.get_plate_origin();
    let plate_origin = Point::new(scale_(origin.x) as i64, scale_(origin.y) as i64);
    for (unprintables, mut regions) in geometric_unprintables.iter_mut().zip(get_bed_excluded_regions_by_extruder(config)) {
        for region in &mut regions {
            region.polygon.translate(plate_origin);
        }
        let touches = |instance: &PrintInstance<'_>| intersects_bed_exclude_regions(instance.model_object, instance.model_instance, &regions);
        if print.instances_of(object_idx).iter().any(touches) {
            unprintables.extend(print.printing_extruders_of(object_idx).into_iter().map(|id| id as i32));
        }
    }

    // check unprintable filaments caused by printable height limit
    for (unprintables, &printable_height) in geometric_unprintables.iter_mut().zip(config.floats("extruder_printable_height")) {
        for layer in layers.iter().filter(|layer| layer.print_z > printable_height) {
            for layerm in layer.regions() {
                let filaments = RegionFilaments::of(layerm.region());
                if !layerm.fills.entities.is_empty() {
                    unprintables.extend(filaments.infill);
                }
                if !layerm.perimeters.entities.is_empty() {
                    unprintables.extend(filaments.walls);
                }
            }
        }
    }

    // transform the unprintable areas to obj coord is cheaper than thransform obj into world coord
    let mut unprintable_areas = print.get_extruder_unprintable_polygons();
    unprintable_areas.truncate(extruder_size);
    if let Some(instance) = print.instances_of(object_idx).first() {
        // Print.cpp:7230-7235 `Point PrintInstance::shift_without_plate_offset() const`
        let shift = instance.shift - plate_origin;
        for polygon in unprintable_areas.iter_mut().flatten() {
            polygon.translate(Point::new(-shift.x, -shift.y));
        }
    }
    let unprintable_area_bbox: Vec<BoundingBox> = unprintable_areas.iter().map(|area| extents_of_polygons(area)).collect();

    // check unprintbale filaments caused by printable area limit
    let mut unprintable_by_area: Vec<BTreeSet<i32>> = vec![BTreeSet::new(); extruder_size];
    for layerm in layers.iter().flat_map(|layer| layer.regions()) {
        let filaments = RegionFilaments::of(layerm.region());
        let fill_expolys = &layerm.fill_expolygons;
        let mut wall_expolys: Option<Vec<ExPolygon>> = None;
        let has_infill = !layerm.fills.entities.is_empty();
        let has_walls = !layerm.perimeters.entities.is_empty();

        for ((unprintables, area), area_bbox) in unprintable_by_area.iter_mut().zip(&unprintable_areas).zip(&unprintable_area_bbox) {
            let reaches = |expolys: &[ExPolygon]| {
                !expolys.is_empty() && !area.is_empty() && extents_of_expolygons(expolys).overlap(area_bbox) && !intersection(expolys, &area[..]).is_empty()
            };

            let mut infill_unprintable = has_infill && filaments.infill.iter().any(|id| unprintables.contains(id));
            let do_infill_filament_detect = filaments.infill.iter().any(|id| !unprintables.contains(id));
            if has_infill && do_infill_filament_detect && reaches(fill_expolys) {
                unprintables.extend(&filaments.infill);
                infill_unprintable = true;
            }

            let do_wall_filament_detect = filaments.walls.iter().any(|id| !unprintables.contains(id));
            if has_walls && do_wall_filament_detect {
                // if infill is unprintable, no need to check wall since wall contour surrounds infill contour
                if infill_unprintable {
                    unprintables.extend(&filaments.walls);
                    continue;
                }
                let wall_expolys = wall_expolys.get_or_insert_with(|| diff_ex(&layerm.raw_slices.to_expolygons()[..], &fill_expolys[..]));
                if reaches(wall_expolys) {
                    unprintables.extend(&filaments.walls);
                }
            }
        }
    }

    // add the elems in tbb container to final contianer
    for (all, by_area) in geometric_unprintables.iter_mut().zip(unprintable_by_area) {
        all.extend(by_area);
    }
    Ok(geometric_unprintables)
}
