//! ExclusionVolumeGeometry.cpp: the outlines of the volumes a nozzle must not enter, between two heights.

use crate::clipper_utils::{offset_ex, union_ex_polygons};
use crate::print_config::bed_exclude::{bed_exclusion_extruder_for_filament, BedExcludeRegion};
use crate::print_config::enums::FilamentMapMode;
use libslic3r::bounding_box::BoundingBox;
use libslic3r::config::{ConfigEnum, ConfigOptionResolver};
use libslic3r::filament_mixer::expand_mixed_filaments;
use libslic3r::geometry::{convex_hull_points, ExPolygons, Point, Polygon, Polygons};
use libslic3r::multi_nozzle_utils::LayeredNozzleGroupResult;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;

const Z_EPSILON_MM: f64 = 1e-6;

/// ExclusionVolumeGeometry.cpp:25-41
fn append_active_footprints(out: &mut Polygons, regions: &[BedExcludeRegion], z_min: f64, z_max: f64, translation: Point) {
    for region in regions {
        if region.polygon.points.len() < 3
            || region.z_max < region.z_min
            || !bed_exclusion_z_ranges_overlap(z_min, z_max, region.z_min, region.z_max)
        {
            continue;
        }
        out.push(region.polygon.translated(translation));
    }
}

/// ExclusionVolumeGeometry.cpp:43-52
fn union_active_footprints(footprints: Polygons, clearance: i64) -> ExPolygons {
    if footprints.is_empty() {
        return Vec::new();
    }
    let result = union_ex_polygons(&footprints);
    if clearance > 0 {
        offset_ex(result.as_slice(), clearance as f32)
    } else {
        result
    }
}

/// ExclusionVolumeGeometry.cpp:56-67
pub fn bed_exclusion_z_ranges_overlap(first_min: f64, first_max: f64, second_min: f64, second_max: f64) -> bool {
    let ordered = |min: f64, max: f64| if min > max { (max, min) } else { (min, max) };
    let (first_min, first_max) = ordered(first_min, first_max);
    let (second_min, second_max) = ordered(second_min, second_max);
    first_max >= second_min - Z_EPSILON_MM && first_min <= second_max + Z_EPSILON_MM
}

/// ExclusionVolumeGeometry.cpp:69-82
pub fn bed_exclusion_arrange_polygon(polygon: &Polygon) -> Polygon {
    if polygon.points.len() < 3 {
        return polygon.clone();
    }
    let convex_hull = convex_hull_points(polygon.points.clone());
    let polygon_area = polygon.area().abs();
    let hull_area = convex_hull.area().abs();
    let tolerance = hull_area.max(1.0) * 1e-12;
    if (hull_area - polygon_area).abs() <= tolerance {
        return polygon.clone();
    }
    BoundingBox::new_from_points_slice(&polygon.points).polygon()
}

/// ExclusionVolumeGeometry.cpp:84-95
pub fn active_bed_exclusion_footprints(regions: &[BedExcludeRegion], z_min: f64, z_max: f64, translation: Point, clearance: i64) -> ExPolygons {
    let mut footprints = Polygons::new();
    append_active_footprints(&mut footprints, regions, z_min, z_max, translation);
    union_active_footprints(footprints, clearance)
}

/// ExclusionVolumeGeometry.cpp:97-117, the overload for the regions of each extruder.
pub fn active_bed_exclusion_footprints_by_extruder(
    regions_by_extruder: &[Vec<BedExcludeRegion>],
    physical_extruders: &[usize],
    z_min: f64,
    z_max: f64,
    translation: Point,
    clearance: i64,
) -> ExPolygons {
    let mut footprints = Polygons::new();
    let mut visited = vec![false; regions_by_extruder.len()];
    for &extruder_id in physical_extruders {
        if extruder_id >= regions_by_extruder.len() || visited[extruder_id] {
            continue;
        }
        visited[extruder_id] = true;
        append_active_footprints(&mut footprints, &regions_by_extruder[extruder_id], z_min, z_max, translation);
    }
    union_active_footprints(footprints, clearance)
}

/// ExclusionVolumeGeometry.cpp:119-165 `std::vector<size_t> bed_exclusion_physical_extruders(const Print &print, ..)`. Of the
/// print it reads its configuration, `get_layered_nozzle_group_result()` (which is set together with
/// `get_nozzle_group_result()`) and `is_BBL_printer()`.
pub fn bed_exclusion_physical_extruders(
    config: &DynamicPrintConfig,
    grouping: Option<&LayeredNozzleGroupResult>,
    is_bbl_printer: bool,
    filament_ids: &[u32],
    physical_extruder_count: usize,
    layer_id: i32,
) -> Vec<usize> {
    if physical_extruder_count == 0 {
        return Vec::new();
    }

    let mut result: Vec<usize> = Vec::new();
    // `is_auto_filament_map_mode(print.get_filament_map_mode())`
    let automatic = config.int("filament_map_mode") < FilamentMapMode::FmmManual.to_int();
    let automatic_mapping_resolved = !automatic || !is_bbl_printer || grouping.is_some();
    // A mixed filament prints with its component filaments.
    let is_mixed = config.option("filament_is_mixed").map(|_| config.booleans("filament_is_mixed")).unwrap_or_default();
    let components = config.option("filament_mixed_components").map(|_| config.strings("filament_mixed_components")).unwrap_or_default();
    let physical_filament_ids = expand_mixed_filaments(filament_ids, is_mixed, components);
    let mut unresolved = physical_filament_ids.is_empty();

    for filament_id in physical_filament_ids {
        if let Some(nozzle) = grouping.and_then(|grouping| grouping.get_nozzle_for_filament(filament_id as i32, layer_id)) {
            if nozzle.extruder_id >= 0 && (nozzle.extruder_id as usize) < physical_extruder_count {
                result.push(nozzle.extruder_id as usize);
                continue;
            }
        }

        let resolved = bed_exclusion_extruder_for_filament(
            filament_id as usize,
            config.ints("filament_map"),
            automatic,
            is_bbl_printer,
            automatic_mapping_resolved,
            physical_extruder_count,
        );
        if resolved >= 0 {
            result.push(resolved as usize);
        } else {
            unresolved = true;
        }
    }

    result.sort_unstable();
    result.dedup();
    if !unresolved && !result.is_empty() {
        return result;
    }
    (0..physical_extruder_count).collect()
}
