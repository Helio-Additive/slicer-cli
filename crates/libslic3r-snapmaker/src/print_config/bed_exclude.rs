//! The bed and the areas of it a print has to leave alone (PrintConfig.cpp 9462-9509).

use crate::config_access::ConfigAccess;
use libslic3r::geometry::{Point, Polygon, Polygons, Vec2d};
use libslic3r::libslic3r::scaling_factor;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::support::support_common::cu::{diff, ApplySafetyOffset};
use libslic3r::Coord;

/// ClipperUtils.cpp:1410-1418 `Pointfs make_counter_clockwise(const Pointfs& pointfs)`.
fn make_counter_clockwise(pointfs: &[Vec2d]) -> Vec<Vec2d> {
    let mut ps = pointfs.to_vec();
    if Polygon::new_scale(pointfs).is_clockwise() {
        ps.reverse();
    }
    ps
}

/// PrintConfig.cpp:9478-9481 `Points get_bed_shape(const PrintConfig &cfg)`, through `to_points()` (9454-9460), which
/// divides, then truncates.
pub fn get_bed_shape(cfg: &DynamicPrintConfig) -> Vec<Point> {
    make_counter_clockwise(&cfg.points("printable_area"))
        .iter()
        .map(|v| Point::new((v.x / scaling_factor()) as Coord, (v.y / scaling_factor()) as Coord))
        .collect()
}

/// PrintConfig.cpp:9485-9498 `Polygons get_bed_excluded_area(const PrintConfig& cfg)`: all the points are one outline.
/// Bambu Studio reads them as rectangles of four points each.
pub fn get_bed_excluded_area(cfg: &impl ConfigAccess) -> Polygons {
    let mut exclude_poly = Polygon::default();
    for pt in cfg.points("bed_exclude_area") {
        // Point(double, double) rounds.
        exclude_poly.points.push(Point::new((pt.x / scaling_factor()).round() as Coord, (pt.y / scaling_factor()).round() as Coord));
    }
    exclude_poly.make_counter_clockwise();
    vec![exclude_poly]
}

/// PrintConfig.cpp:9500-9509 `Polygon get_bed_shape_with_excluded_area(const PrintConfig& cfg)`. Gate
/// `BED_EXCLUDED_AREA_OUTLINE`; off, the area is read as Bambu Studio reads it.
pub fn get_bed_shape_with_excluded_area(cfg: &DynamicPrintConfig) -> Polygon {
    if !libslic3r::faithful_gate("BED_EXCLUDED_AREA_OUTLINE") {
        return libslic3r::print_config::config_def::get_bed_shape_with_excluded_area(cfg, false);
    }
    let mut bed_poly = Polygon::default();
    bed_poly.points = get_bed_shape(cfg);
    let exclude_polys = get_bed_excluded_area(cfg);
    let tmp = diff(std::slice::from_ref(&bed_poly), &exclude_polys, ApplySafetyOffset::No);
    tmp.into_iter().next().unwrap_or(bed_poly)
}
