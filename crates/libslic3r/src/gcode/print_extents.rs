// Calculate extents of the extrusions assigned to Print / PrintObject.
// The extents are used for assessing collisions of the print with the priming towers,
// to decide whether to pause the print after the priming towers are extruded
// to let the operator remove them from the print bed.
//
// Faithful 1:1 port of BambuStudio's src/libslic3r/GCode/PrintExtents.cpp.
// coord_t -> i64, coordf_t -> f64.

use crate::extrusion_entity::{
    ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionMultiPath,
    ExtrusionPath,
};
use crate::geometry::{BoundingBox, BoundingBoxF, PointF, Polyline};
use crate::print::Print;
use crate::print_object::PrintObject;
use crate::Coord;

// PrintExtents.cpp:249-252 (BoundingBox.hpp Slic3r::empty()) —
//   return ! bb.defined || bb.min(0) >= bb.max(0) || bb.min(1) >= bb.max(1);
// BoundingBox::is_empty() only tests `defined`, so we reproduce the full predicate here
// to match the C++ `empty()` free function used below.
#[inline]
fn empty_bbox(bb: &BoundingBox) -> bool {
    !bb.is_defined() || bb.min.x >= bb.max.x || bb.min.y >= bb.max.y
}

// PrintExtents.cpp:17-29
fn extrusion_polyline_extents(polyline: &Polyline, radius: Coord) -> BoundingBox {
    // PrintExtents.cpp:19
    let mut bbox = BoundingBox::new();
    // PrintExtents.cpp:20-21
    if !polyline.points.is_empty() {
        bbox.merge_point(polyline.points[0]);
    }
    // PrintExtents.cpp:22-27
    for pt in &polyline.points {
        bbox.min.x = bbox.min.x.min(pt.x - radius);
        bbox.min.y = bbox.min.y.min(pt.y - radius);
        bbox.max.x = bbox.max.x.max(pt.x + radius);
        bbox.max.y = bbox.max.y.max(pt.y + radius);
    }
    // PrintExtents.cpp:28
    bbox
}

// PrintExtents.cpp:33, 46-47, 60-61 `coord_t(scale_(0.5 * extrusion_path.width))`: `scale_` is a
// division by SCALING_FACTOR (libslic3r.h:58-84) and the cast truncates.
#[inline]
fn extrusion_path_radius(extrusion_path: &ExtrusionPath) -> Coord {
    (0.5 * extrusion_path.width / crate::libslic3r::scaling_factor()) as Coord
}

// PrintExtents.cpp:35-39, 49-53, 63-67: `bboxf.min = unscale(bbox.min); bboxf.max = unscale(bbox.max);
// bboxf.defined = true;` (unscale: the point cast to double times SCALING_FACTOR, Point.hpp).
#[inline]
fn unscaled_extents(bbox: &BoundingBox) -> BoundingBoxF {
    let sf = crate::libslic3r::scaling_factor();
    BoundingBoxF::from_coords(bbox.min.x as f64 * sf, bbox.min.y as f64 * sf, bbox.max.x as f64 * sf, bbox.max.y as f64 * sf)
}

/// PrintExtents.cpp:31-99: the overloads of `static BoundingBoxf extrusionentity_extents(...)`, one
/// implementation per C++ argument type.
pub trait ExtrusionentityExtents {
    fn extrusionentity_extents(&self) -> BoundingBoxF;
}

/// PrintExtents.cpp:31-99 `extrusionentity_extents(...)`: the overload of the argument's type.
pub fn extrusionentity_extents<T: ExtrusionentityExtents + ?Sized>(extrusion_entity: &T) -> BoundingBoxF {
    extrusion_entity.extrusionentity_extents()
}

// PrintExtents.cpp:31-41 `extrusionentity_extents(const ExtrusionPath &extrusion_path)`
impl ExtrusionentityExtents for ExtrusionPath {
    fn extrusionentity_extents(&self) -> BoundingBoxF {
        // PrintExtents.cpp:33
        let bbox = extrusion_polyline_extents(&self.polyline, extrusion_path_radius(self));
        // PrintExtents.cpp:34
        let mut bboxf = BoundingBoxF::new();
        // PrintExtents.cpp:35-39
        if !empty_bbox(&bbox) {
            bboxf = unscaled_extents(&bbox);
        }
        // PrintExtents.cpp:40
        bboxf
    }
}

// PrintExtents.cpp:43-55 `extrusionentity_extents(const ExtrusionLoop &extrusion_loop)`
impl ExtrusionentityExtents for ExtrusionLoop {
    fn extrusionentity_extents(&self) -> BoundingBoxF {
        // PrintExtents.cpp:45
        let mut bbox = BoundingBox::new();
        // PrintExtents.cpp:46-47
        for extrusion_path in &self.paths {
            bbox.merge(&extrusion_polyline_extents(&extrusion_path.polyline, extrusion_path_radius(extrusion_path)));
        }
        // PrintExtents.cpp:48
        let mut bboxf = BoundingBoxF::new();
        // PrintExtents.cpp:49-53
        if !empty_bbox(&bbox) {
            bboxf = unscaled_extents(&bbox);
        }
        // PrintExtents.cpp:54
        bboxf
    }
}

// PrintExtents.cpp:57-69 `extrusionentity_extents(const ExtrusionMultiPath &extrusion_multi_path)`
impl ExtrusionentityExtents for ExtrusionMultiPath {
    fn extrusionentity_extents(&self) -> BoundingBoxF {
        // PrintExtents.cpp:59
        let mut bbox = BoundingBox::new();
        // PrintExtents.cpp:60-61
        for extrusion_path in &self.paths {
            bbox.merge(&extrusion_polyline_extents(&extrusion_path.polyline, extrusion_path_radius(extrusion_path)));
        }
        // PrintExtents.cpp:62
        let mut bboxf = BoundingBoxF::new();
        // PrintExtents.cpp:63-67
        if !empty_bbox(&bbox) {
            bboxf = unscaled_extents(&bbox);
        }
        // PrintExtents.cpp:68
        bboxf
    }
}

// PrintExtents.cpp:71 (forward declaration)
// PrintExtents.cpp:73-79 `extrusionentity_extents(const ExtrusionEntityCollection &extrusion_entity_collection)`
impl ExtrusionentityExtents for ExtrusionEntityCollection {
    fn extrusionentity_extents(&self) -> BoundingBoxF {
        // PrintExtents.cpp:75
        let mut bbox = BoundingBoxF::new();
        // PrintExtents.cpp:76-77
        for extrusion_entity in &self.entities {
            bbox.merge(&extrusionentity_extents(extrusion_entity));
        }
        // PrintExtents.cpp:78
        bbox
    }
}

// PrintExtents.cpp:81-99 `extrusionentity_extents(const ExtrusionEntity *extrusion_entity)`: the
// dynamic_cast chain is the match on the entity's type.
impl ExtrusionentityExtents for ExtrusionEntityType {
    fn extrusionentity_extents(&self) -> BoundingBoxF {
        match self {
            // PrintExtents.cpp:85-87
            ExtrusionEntityType::Path(extrusion_path) => extrusionentity_extents(extrusion_path),
            // PrintExtents.cpp:88-90
            ExtrusionEntityType::Loop(extrusion_loop) => extrusionentity_extents(extrusion_loop),
            // PrintExtents.cpp:91-93
            ExtrusionEntityType::MultiPath(extrusion_multi_path) => extrusionentity_extents(extrusion_multi_path),
            // PrintExtents.cpp:94-96
            ExtrusionEntityType::Collection(extrusion_entity_collection) => {
                extrusionentity_extents(&**extrusion_entity_collection)
            }
        }
        // PrintExtents.cpp:97-98: the throw for another type cannot happen, the match is exhaustive.
    }
}

// PrintExtents.cpp:81-84: the `const ExtrusionEntity *` overload with its `nullptr` case.
impl ExtrusionentityExtents for Option<&ExtrusionEntityType> {
    fn extrusionentity_extents(&self) -> BoundingBoxF {
        match self {
            // PrintExtents.cpp:83-84
            None => BoundingBoxF::new(),
            Some(extrusion_entity) => extrusionentity_extents(*extrusion_entity),
        }
    }
}

// PrintExtents.cpp:101-106
pub fn get_print_extrusions_extents(print: &Print) -> BoundingBoxF {
    //BBS: usage of m_brim are deleted, the bbx of skrit is always larger than that of brim
    // PrintExtents.cpp:104
    let bbox = extrusionentity_extents(print.skirt());
    // PrintExtents.cpp:105
    bbox
}

// PrintExtents.cpp:108-132
pub fn get_print_object_extrusions_extents(
    print_object: &PrintObject,
    max_print_z: f64,
) -> BoundingBoxF {
    // PrintExtents.cpp:110
    let mut bbox = BoundingBoxF::new();
    // PrintExtents.cpp:111
    for layer in print_object.layers() {
        // PrintExtents.cpp:112-113
        if layer.print_z > max_print_z {
            break;
        }
        // PrintExtents.cpp:114
        let mut bbox_this = BoundingBoxF::new();
        // PrintExtents.cpp:115
        for layerm in layer.regions() {
            // PrintExtents.cpp:116
            bbox_this.merge(&extrusionentity_extents(&layerm.perimeters));
            // PrintExtents.cpp:117-119
            for ee in &layerm.fills.entities {
                // fill represents infill extrusions of a single island.
                // C++ does `*dynamic_cast<const ExtrusionEntityCollection*>(ee)`; the Rust
                // enum dispatch in `extrusionentity_extents_entity` reaches the Collection arm,
                // matching the same extents accumulation.
                bbox_this.merge(&extrusionentity_extents(ee));
            }
        }
        // PrintExtents.cpp:121-124
        // C++ tests `dynamic_cast<const SupportLayer*>(layer)`; this crate folds the support
        // layer into `Layer`, exposing the optional `support_fills` collection in its place.
        if let Some(support_fills) = &layer.support_fills {
            for extrusion_entity in &support_fills.entities {
                bbox_this.merge(&extrusionentity_extents(extrusion_entity));
            }
        }
        // PrintExtents.cpp:125-129
        // FIDELITY-NOTE(blocked-dep): C++ iterates `print_object.instances()` and merges
        // `bbox_this` translated by `unscale(instance.shift)` for every PrintInstance. This crate
        // does not model the PrintInstance subsystem on PrintObject (no `instances()`, and
        // `PrintInstance` is an empty stub with no `shift` field), so we emulate the single
        // zero-shift instance case (`bbox_translated = bbox_this`, shift == 0) and merge directly.
        // Restoring exact parity requires adding the print-instance subsystem (cross-cutting).
        bbox.merge(&bbox_this);
    }
    // PrintExtents.cpp:131
    bbox
}

// The tower's extrusions are saved as if the tower stood at the origin unrotated (PrintExtents.cpp:138-139);
// `trafo` places them. R1048 PRINT_EXTENTS_EIGEN_TRAFO (faithful): `Transform2d trafo = Eigen::Translation2d(x, y) *
// Eigen::Rotation2Dd(angle)` and `trafo * p` as Eigen evaluates them (eigen-min `Translation2::mul_rotation`,
// `Transform2::mul_vec`: the linear part's rows `fma(m(r, 1), p(1), m(r, 0) * p(0))`, then the translation added),
// and `p1.cwiseMin(p2)` / `p1.cwiseMax(p2)` as one packet; =0 keeps the earlier arm (`cos * x - sin * y + tx`, f64
// min / max), which differed from the pin's `trafo * p` in about one case in eight.
#[derive(Clone, Copy, Debug)]
struct WipeTowerTrafo {
    trafo: eigen_min::geometry::translation::Transform2d,
    translation: PointF,
    cos_a: f64,
    sin_a: f64,
}

impl WipeTowerTrafo {
    // PrintExtents.cpp:144-146
    fn new(wipe_tower_x: f64, wipe_tower_y: f64, angle_rad: f64) -> Self {
        use eigen_min::geometry::rotation_2d::Rotation2Dd;
        use eigen_min::geometry::translation::Translation2d;
        let trafo = Translation2d::new(wipe_tower_x, wipe_tower_y).mul_rotation(&Rotation2Dd::new(angle_rad));
        WipeTowerTrafo {
            trafo,
            translation: PointF::new(wipe_tower_x, wipe_tower_y),
            cos_a: angle_rad.cos(),
            sin_a: angle_rad.sin(),
        }
    }
}

// PrintExtents.cpp:152-162: one `ToolChangeResult`'s extrusions through `trafo`, each widened by half its width.
fn wipe_tower_toolchange_extents(
    bbox: &mut BoundingBoxF,
    extrusions: &[crate::gcode::wipe_tower::Extrusion],
    trafo: &WipeTowerTrafo,
) {
    let eigen = crate::faithful_gate("PRINT_EXTENTS_EIGEN_TRAFO");
    // PrintExtents.cpp:153
    for i in 1..extrusions.len() {
        // PrintExtents.cpp:154
        let e = &extrusions[i];
        // PrintExtents.cpp:155
        if e.width > 0.0 {
            // PrintExtents.cpp:156: Vec2d delta = 0.5 * Vec2d(e.width, e.width);
            let delta = PointF::new(0.5 * e.width as f64, 0.5 * e.width as f64);
            let prev = &extrusions[i - 1];
            if eigen {
                use eigen_min::plugins::matrix_cwise_binary_ops::{cwise_max2, cwise_min2};
                // PrintExtents.cpp:157-158: p1 = trafo * (&e - 1)->pos.cast<double>(); p2 = trafo * e.pos.cast<double>();
                let p1 = trafo.trafo.mul_vec(&[prev.pos.x as f64, prev.pos.y as f64]);
                let p2 = trafo.trafo.mul_vec(&[e.pos.x as f64, e.pos.y as f64]);
                // PrintExtents.cpp:159: bbox.merge(p1.cwiseMin(p2) - delta);
                let mn = cwise_min2(&p1, &p2);
                bbox.merge_point(PointF::new(mn[0] - delta.x, mn[1] - delta.y));
                // PrintExtents.cpp:160: bbox.merge(p1.cwiseMax(p2) + delta);
                let mx = cwise_max2(&p1, &p2);
                bbox.merge_point(PointF::new(mx[0] + delta.x, mx[1] + delta.y));
            } else {
                let p1 = apply_trafo(trafo.translation, trafo.cos_a, trafo.sin_a, prev.pos.x as f64, prev.pos.y as f64);
                let p2 = apply_trafo(trafo.translation, trafo.cos_a, trafo.sin_a, e.pos.x as f64, e.pos.y as f64);
                bbox.merge_point(PointF::new(p1.x.min(p2.x), p1.y.min(p2.y)) - delta);
                bbox.merge_point(PointF::new(p1.x.max(p2.x), p1.y.max(p2.y)) + delta);
            }
        }
    }
}

// The PRINT_EXTENTS_EIGEN_TRAFO=0 arm: rotate by `[cos -sin; sin cos]`, then translate, unfused.
#[inline]
fn apply_trafo(translation: PointF, cos_a: f64, sin_a: f64, x: f64, y: f64) -> PointF {
    PointF::new(
        cos_a * x - sin_a * y + translation.x,
        sin_a * x + cos_a * y + translation.y,
    )
}

// PrintExtents.cpp:134-166
// Returns a bounding box of a projection of the wipe tower for the layers <= max_print_z.
// The projection does not contain the priming regions.
// The pin calls it only from GCode.cpp 3493-3499, inside `#if 0` (the priming check of `_do_export`), so nothing on
// the slicing path reaches it. It reads `print.wipe_tower_data()` with no filament count (Print.cpp 3671-3740), which
// changes at most the tower's estimated depth and brim width, never the tool changes: they are read from the field.
pub fn get_wipe_tower_extrusions_extents(print: &crate::print::faithful::Print, max_print_z: f64) -> BoundingBoxF {
    use crate::gcode::wipe_tower::{cfg_float, cfg_floats, get_at};
    // Wipe tower extrusions are saved as if the tower was at the origin with no rotation
    // We need to get position and angle of the wipe tower to transform them to actual position.
    // PrintExtents.cpp:140-143
    let plate_idx = print.base.base.get_plate_index();
    let plate_origin = print.get_plate_origin();
    // ConfigOptionFloats::get_at: `values.front()` past the end (Config.hpp).
    let wipe_tower_x = get_at(&cfg_floats(&print.m_config, "wipe_tower_x"), plate_idx as usize) + plate_origin[0];
    let wipe_tower_y = get_at(&cfg_floats(&print.m_config, "wipe_tower_y"), plate_idx as usize) + plate_origin[1];
    // PrintExtents.cpp:144-146
    let trafo = WipeTowerTrafo::new(
        wipe_tower_x,
        wipe_tower_y,
        crate::geometry::geometry::deg2rad(cfg_float(&print.m_config, "wipe_tower_rotation_angle")),
    );

    // PrintExtents.cpp:148
    let mut bbox = BoundingBoxF::new();
    // PrintExtents.cpp:149
    for tool_changes in &print.m_wipe_tower_data.tool_changes {
        // PrintExtents.cpp:150-151
        if !tool_changes.is_empty() && tool_changes[0].print_z as f64 > max_print_z {
            break;
        }
        // PrintExtents.cpp:152
        for tcr in tool_changes {
            wipe_tower_toolchange_extents(&mut bbox, &tcr.extrusions, &trafo);
        }
    }
    // PrintExtents.cpp:165
    bbox
}

// `std::min(a, b)` / `std::max(a, b)` of doubles (libc++ <algorithm>: `b < a ? b : a`, `a < b ? b : a`).
#[inline]
fn std_min(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}
#[inline]
fn std_max(a: f64, b: f64) -> f64 {
    if a < b { b } else { a }
}

// PrintExtents.cpp:168-190
// Returns a bounding box of the wipe tower priming extrusions.
pub fn get_wipe_tower_priming_extrusions_extents(print: &crate::print::faithful::Print) -> BoundingBoxF {
    // PrintExtents.cpp:171
    let mut bbox = BoundingBoxF::new();
    // PrintExtents.cpp:172: `if (print.wipe_tower_data().priming != nullptr)` (the field, as above)
    if let Some(priming) = &print.m_wipe_tower_data.priming {
        // PrintExtents.cpp:173
        for tcr in priming {
            // PrintExtents.cpp:174
            for i in 1..tcr.extrusions.len() {
                // PrintExtents.cpp:175
                let e = &tcr.extrusions[i];
                // PrintExtents.cpp:176
                if e.width > 0.0 {
                    // PrintExtents.cpp:177-178
                    let prev = &tcr.extrusions[i - 1];
                    let p1 = PointF::new(prev.pos.x as f64, prev.pos.y as f64);
                    let p2 = PointF::new(e.pos.x as f64, e.pos.y as f64);
                    // PrintExtents.cpp:179
                    bbox.merge_point(p1);
                    // PrintExtents.cpp:180
                    let radius = 0.5 * e.width as f64;
                    // PrintExtents.cpp:181-184
                    bbox.min.x = std_min(bbox.min.x, std_min(p1.x, p2.x) - radius);
                    bbox.min.y = std_min(bbox.min.y, std_min(p1.y, p2.y) - radius);
                    bbox.max.x = std_max(bbox.max.x, std_max(p1.x, p2.x) + radius);
                    bbox.max.y = std_max(bbox.max.y, std_max(p1.y, p2.y) + radius);
                }
            }
        }
    }
    // PrintExtents.cpp:189
    bbox
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::extrusion_entity::ExtrusionRole;
    use crate::scale;
    use crate::geometry::{Point, Polyline};

    fn make_path(points: Vec<Point>, width: f64) -> ExtrusionPath {
        let mut path = ExtrusionPath::new(ExtrusionRole::Perimeter);
        path.polyline = Polyline::from_points(points);
        path.width = width;
        path
    }

    #[test]
    fn test_extrusion_polyline_extents_empty() {
        let polyline = Polyline::new();
        let bbox = extrusion_polyline_extents(&polyline, scale(0.5));
        assert!(!bbox.is_defined());
    }

    #[test]
    fn test_extrusion_polyline_extents_single_segment() {
        // Two points; radius adds margin on every side.
        let polyline =
            Polyline::from_points(vec![Point::new_scale(0.0, 0.0), Point::new_scale(10.0, 0.0)]);
        let radius = scale(0.2);
        let bbox = extrusion_polyline_extents(&polyline, radius);
        assert!(bbox.is_defined());
        assert_eq!(bbox.min.x, Point::new_scale(0.0, 0.0).x - radius);
        assert_eq!(bbox.min.y, Point::new_scale(0.0, 0.0).y - radius);
        assert_eq!(bbox.max.x, Point::new_scale(10.0, 0.0).x + radius);
        assert_eq!(bbox.max.y, Point::new_scale(0.0, 0.0).y + radius);
    }

    #[test]
    fn test_extrusionentity_extents_path() {
        // Point::new_scale truncates as the pin does (Point.hpp:183-187): 10.0 mm is 999999 units,
        // not 1000000, so the extents are taken from the point itself.
        let end = Point::new_scale(10.0, 5.0);
        let path = make_path(vec![Point::new_scale(0.0, 0.0), end], 0.4);
        let bboxf = extrusionentity_extents(&path);
        assert!(bboxf.is_defined());
        // The path width contributes 0.5 * 0.4 = 0.2 mm of radius.
        assert!((bboxf.min.x - (0.0 - 0.2)).abs() < 1e-6);
        assert!((bboxf.max.x - (crate::unscale(end.x) + 0.2)).abs() < 1e-6);
    }

    #[test]
    fn test_empty_collection() {
        let collection = ExtrusionEntityCollection::new();
        let bboxf = extrusionentity_extents(&collection);
        assert!(!bboxf.is_defined());
    }

    #[test]
    fn test_print_extrusions_extents_empty_skirt() {
        let print = Print::new();
        let bboxf = get_print_extrusions_extents(&print);
        assert!(!bboxf.is_defined());
    }
}
