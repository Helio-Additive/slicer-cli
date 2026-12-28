//! PrintConfig.cpp:13786-14460: the shape of the bed and what is cut out of it. A printer can give the areas
//! it must not print on (`bed_exclude_area`) and volumes a nozzle must not enter, for all nozzles together or
//! for each.
//!
//! The C++ has every function twice, for `DynamicPrintConfig` and for `PrintConfig`. There is one type here,
//! so there is one function: where an option is missing it answers as the first of the two does.

use super::enums::BedExcludeVolumeMode;
use crate::belt_transform::BeltTransformPipeline;
use crate::clipper_utils::{diff, intersection, make_counter_clockwise};
use libslic3r::config::{
    ConfigOptionBool, ConfigOptionFloat, ConfigOptionFloatOrPercent, ConfigOptionFloats, ConfigOptionInt, ConfigOptionPoint, ConfigOptionPoints,
    ConfigOptionPointsGroups, ConfigOptionResolver, ConfigOptionString, ConfigOptionStrings,
};
use libslic3r::geometry::{Point, Polygon, Polygons, Vec2d};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use libslic3r::locales_utils::string_to_double_decimal_point;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::DraftShield;
use libslic3r::Coord;

/// PrintConfig.cpp:13786-13792 `static Points to_points(const std::vector<Vec2d> &dpts)`: divides, then truncates.
fn to_points(dpts: &[Vec2d]) -> Vec<Point> {
    dpts.iter().map(|v| Point::new((v.x / scaling_factor()) as Coord, (v.y / scaling_factor()) as Coord)).collect()
}

/// `Point(scale_(x), scale_(y))`: the constructor from doubles, which rounds half away from zero (Point.hpp:208).
pub(crate) fn point_scaled(x: f64, y: f64) -> Point {
    Point::new((x / scaling_factor()).round() as Coord, (y / scaling_factor()).round() as Coord)
}

/// PrintConfig.cpp:13794-13816 `Polygon get_shared_poly(const std::vector<Pointfs>& extruder_polys, const Pointfs& bed)`:
/// the area every extruder can reach: the whole bed when no extruder has an area of its own, and empty when
/// the extruder areas do not overlap.
pub fn get_shared_poly(extruder_polys: &[Vec<Vec2d>], bed: &[Vec2d]) -> Polygon {
    let mut result = Polygon::new();
    let mut limited = false;
    for extruder_area in extruder_polys {
        // Not a shape: this extruder reaches the whole bed.
        if extruder_area.len() < 3 {
            continue;
        }
        let mut extruder_poly = Polygon::new();
        extruder_poly.points = to_points(extruder_area);
        if !limited {
            result = extruder_poly;
            limited = true;
            continue;
        }
        let shared = intersection(&extruder_poly, &result);
        let Some(first) = shared.into_iter().next() else { return Polygon::new() };
        result = first;
    }
    if !limited {
        result.points = to_points(&make_counter_clockwise(bed));
    }
    result
}

/// PrintConfig.cpp:13818-13824 `static Points placement_bed_shape(..)`. Objects are placed on the area every
/// extruder reaches. Without one, an object can still be printed by the extruders that reach it, so place on
/// the whole bed: slicing rejects what cannot be reached.
fn placement_bed_shape(extruder_polys: &[Vec<Vec2d>], bed: &[Vec2d]) -> Vec<Point> {
    let shared = get_shared_poly(extruder_polys, bed).points;
    if shared.is_empty() {
        to_points(&make_counter_clockwise(bed))
    } else {
        shared
    }
}

/// PrintConfig.cpp:13826-13852 `Points get_bed_shape(const DynamicPrintConfig &config, bool use_share)`.
pub fn get_bed_shape(config: &DynamicPrintConfig, use_share: bool) -> Vec<Point> {
    let Some(bed_shape_opt) = config.opt::<ConfigOptionPoints>("printable_area") else {
        // Here, it is certain that the bed shape is missing, so an infinite one has to be used, but still,
        // the center of bed can be queried
        if let Some(center_opt) = config.opt::<ConfigOptionPoint>("center") {
            return to_points(&[center_opt.value]);
        }
        return Vec::new();
    };
    if use_share {
        if let Some(extruder_area_opt) = config.opt::<ConfigOptionPointsGroups>("extruder_printable_area") {
            return placement_bed_shape(&extruder_area_opt.values, &bed_shape_opt.values);
        }
    }
    to_points(&make_counter_clockwise(&bed_shape_opt.values))
}

/// PrintConfig.hpp:2556-2562 `enum class BedExcludeRegion::Purpose`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Purpose {
    MaterialKeepout,
    CollisionVolume,
}

/// PrintConfig.hpp:2555-2568 `struct BedExcludeRegion`.
#[derive(Debug, Clone, PartialEq)]
pub struct BedExcludeRegion {
    pub polygon: Polygon,
    pub z_min: f64,
    pub z_max: f64,
    pub purpose: Purpose,
    pub has_z_range: bool,
}

impl BedExcludeRegion {
    pub fn is_collision_volume(&self) -> bool {
        self.purpose == Purpose::CollisionVolume
    }
}

/// `boost::trim` in the classic locale.
fn trim(text: &str) -> &str {
    text.trim_matches(|c: char| matches!(c, ' ' | '\t' | '\n' | '\x0b' | '\x0c' | '\r'))
}

/// PrintConfig.cpp:13858-13861 `static bool looks_like_bed_exclusion_volume_syntax(const std::string &value)`, and
/// 14269-14272 `bool is_bed_exclusion_volume_syntax(const std::string &value)`, which calls it.
pub fn is_bed_exclusion_volume_syntax(value: &str) -> bool {
    value.contains('|') || (value.contains("..") && value.contains(';'))
}

/// PrintConfig.cpp:13863-13873 `static bool parse_double_token(const std::string &text, double &out)`.
fn parse_double_token(text: &str, out: &mut f64) -> bool {
    let token = trim(text);
    if token.is_empty() {
        return false;
    }
    let (value, parsed) = string_to_double_decimal_point(token);
    *out = value;
    parsed == token.len() && out.is_finite()
}

/// PrintConfig.cpp:13875-13911 `static bool parse_z_range_token(..)`.
fn parse_z_range_token(token_in: &str, printable_height: f64, z_min: &mut f64, z_max: &mut f64, has_z: &mut bool) -> bool {
    let token = trim(token_in);
    if token.is_empty() {
        return false;
    }
    let Some(range_pos) = token.find("..") else { return false };
    let min_token = trim(&token[..range_pos]);
    let max_token = trim(&token[range_pos + 2..]);

    let mut parsed_min = 0.0;
    let mut parsed_max = printable_height;
    if !min_token.is_empty() && !parse_double_token(min_token, &mut parsed_min) {
        return false;
    }
    if !max_token.is_empty() && !parse_double_token(max_token, &mut parsed_max) {
        return false;
    }

    *z_min = parsed_min.clamp(0.0, printable_height);
    *z_max = parsed_max.clamp(0.0, printable_height);
    *has_z = true;
    // A range wholly outside the printable height clamps to a plane, which is not a volume and must not
    // participate in conservative unknown-Z checks.
    *z_min < *z_max
}

/// PrintConfig.cpp:13913-13944 `static std::optional<Polygon> parse_exclude_polygon_points(const std::string &points_str)`.
fn parse_exclude_polygon_points(points_str: &str) -> Option<Polygon> {
    let mut points: Vec<Vec2d> = Vec::new();
    for point_token in points_str.split(',') {
        let point_token = trim(point_token);
        let separator = point_token.find('x')?;
        if point_token[separator + 1..].contains('x') {
            return None;
        }
        let (mut x, mut y) = (0.0, 0.0);
        if !parse_double_token(&point_token[..separator], &mut x) || !parse_double_token(&point_token[separator + 1..], &mut y) {
            return None;
        }
        points.push(Vec2d::new(x, y));
    }
    if points.len() < 3 {
        return None;
    }
    let mut polygon = Polygon::new();
    polygon.points = points.iter().map(|pt| point_scaled(pt.x, pt.y)).collect();
    if polygon.area() == 0.0 {
        return None;
    }
    polygon.make_counter_clockwise();
    Some(polygon)
}

/// PrintConfig.cpp:13946-13962 `static void append_legacy_bed_exclude_regions(..)`.
fn append_legacy_bed_exclude_regions(out: &mut Vec<BedExcludeRegion>, legacy_points: &[Vec2d], printable_height: f64) {
    if legacy_points.len() < 3 {
        return;
    }
    let mut polygon = Polygon::new();
    polygon.points = legacy_points.iter().map(|pt| point_scaled(pt.x, pt.y)).collect();
    polygon.make_counter_clockwise();
    out.push(BedExcludeRegion { polygon, z_min: 0.0, z_max: printable_height, purpose: Purpose::MaterialKeepout, has_z_range: false });
}

/// `boost::algorithm::istarts_with` with a prefix of ASCII letters, and what follows it.
fn strip_prefix_ignoring_case<'a>(field: &'a str, prefix: &str) -> Option<&'a str> {
    let head = field.as_bytes().get(..prefix.len())?;
    head.eq_ignore_ascii_case(prefix.as_bytes()).then(|| &field[prefix.len()..])
}

/// PrintConfig.cpp:13964-14025 `static void append_bed_exclusion_volume_regions(..)`.
fn append_bed_exclusion_volume_regions(out: &mut Vec<BedExcludeRegion>, region_specs_raw: &str, printable_height: f64) {
    for spec_raw in region_specs_raw.split(['|', '\n']) {
        let spec = trim(spec_raw);
        if spec.is_empty() {
            continue;
        }

        let mut z_min = 0.0;
        let mut z_max = printable_height;
        let mut has_z_range = false;
        let mut points_field = "";
        let mut invalid_z = false;

        for field in spec.split(';') {
            let mut field = trim(field);
            if field.is_empty() {
                continue;
            }
            if parse_z_range_token(field, printable_height, &mut z_min, &mut z_max, &mut has_z_range) {
                continue;
            }
            if field.contains("..") && !field.contains('x') {
                invalid_z = true;
                break;
            }
            if let Some(rest) = strip_prefix_ignoring_case(field, "points=") {
                field = rest;
            } else if let Some(rest) = strip_prefix_ignoring_case(field, "polygon=") {
                field = rest;
            }
            points_field = field;
        }

        if invalid_z {
            continue;
        }
        if !has_z_range {
            z_min = 0.0;
            z_max = printable_height;
        }
        if z_min >= z_max {
            continue;
        }
        let Some(polygon) = parse_exclude_polygon_points(points_field) else { continue };
        out.push(BedExcludeRegion { polygon, z_min, z_max, purpose: Purpose::CollisionVolume, has_z_range });
    }
}

/// PrintConfig.cpp:14027-14030 `static bool has_nonempty_string(const std::string &value)`.
fn has_nonempty_string(value: &str) -> bool {
    !trim(value).is_empty()
}

/// PrintConfig.cpp:14032-14040 `static bool collision_volumes_configured(..)`.
fn collision_volumes_configured(shared_specs: &str, mode: BedExcludeVolumeMode, per_extruder_specs: &[String]) -> bool {
    if mode == BedExcludeVolumeMode::PerExtruder {
        return per_extruder_specs.iter().any(|specs| has_nonempty_string(specs));
    }
    has_nonempty_string(shared_specs)
}

/// PrintConfig.cpp:14042-14058 `static std::vector<BedExcludeRegion> parse_master_bed_excluded_regions(..)`.
fn parse_master_bed_excluded_regions(
    legacy_points: &[Vec2d],
    shared_specs: &str,
    use_collision_volumes: bool,
    mode: BedExcludeVolumeMode,
    printable_height: f64,
) -> Vec<BedExcludeRegion> {
    let mut regions = Vec::new();
    let height = if 0.0 < printable_height { printable_height } else { 0.0 };
    // Legacy excluded areas remain a shared material/placement keep-out even when collision volumes are
    // configured. Collision volumes add constraints; they do not silently remove the printer profile's
    // established area.
    append_legacy_bed_exclude_regions(&mut regions, legacy_points, height);
    if use_collision_volumes && mode != BedExcludeVolumeMode::PerExtruder {
        append_bed_exclusion_volume_regions(&mut regions, shared_specs, height);
    }
    regions
}

/// PrintConfig.cpp:14060-14080 `static void project_bed_material_keepouts(std::vector<BedExcludeRegion> &regions, const ConfigBase &cfg)`.
fn project_bed_material_keepouts(regions: &mut [BedExcludeRegion], cfg: &DynamicPrintConfig) {
    if !cfg.opt::<ConfigOptionBool>("belt_printer").is_some_and(|belt| belt.value) {
        return;
    }
    let (Some(axis), Some(angle)) = (cfg.option("belt_slice_rotation"), cfg.opt::<ConfigOptionFloat>("belt_slice_rotation_angle")) else {
        return;
    };
    let tilt = BeltTransformPipeline::physical_tilt(axis.get_int().expect("belt_slice_rotation is an enum"), angle.value);
    let cos_x = deg2rad(tilt.tilt_x_deg).cos();
    let cos_y = deg2rad(tilt.tilt_y_deg).cos();
    // Resolve bed-surface coordinates once, before any placement or tower consumer sees them. Collision
    // volumes already use model coordinates.
    for region in regions {
        if !region.is_collision_volume() {
            for point in &mut region.polygon.points {
                *point = point_scaled(point.x as f64 * scaling_factor() * cos_y, point.y as f64 * scaling_factor() * cos_x);
            }
        }
    }
}

/// Geometry.hpp `template<typename T> T deg2rad(T angle)`.
fn deg2rad(angle: f64) -> f64 {
    std::f64::consts::PI * angle / 180.0
}

/// PrintConfig.cpp:14082-14120 `static std::vector<BedExcludeRegion> resolve_bed_excluded_regions(..)`.
fn resolve_bed_excluded_regions(
    master_regions: &[BedExcludeRegion],
    mode: BedExcludeVolumeMode,
    per_extruder_specs: &[String],
    extruder_offsets: &[Vec2d],
    reference_extruder: usize,
    extruder_id: usize,
    printable_height: f64,
) -> Vec<BedExcludeRegion> {
    let mut regions = master_regions.to_vec();
    if mode == BedExcludeVolumeMode::Shared {
        return regions;
    }
    if mode == BedExcludeVolumeMode::PerExtruder {
        if let Some(specs) = per_extruder_specs.get(extruder_id) {
            append_bed_exclusion_volume_regions(&mut regions, specs, if 0.0 < printable_height { printable_height } else { 0.0 });
        }
        return regions;
    }
    if extruder_id >= extruder_offsets.len() {
        return regions;
    }

    let clamped_reference = reference_extruder.min(extruder_offsets.len() - 1);
    // A model-space point is emitted as model_position - extruder_offset. Therefore a carriage/toolhead
    // obstacle described through the reference nozzle appears in another nozzle's model space translated by
    // (other_offset - reference_offset).
    let (to, from) = (extruder_offsets[extruder_id], extruder_offsets[clamped_reference]);
    let translation = point_scaled(to.x - from.x, to.y - from.y);
    for region in &mut regions {
        // Toolhead-relative offsets apply only to opt-in collision volumes. A legacy material keep-out is
        // bed-fixed and shared by every nozzle.
        if region.is_collision_volume() {
            region.polygon.translate(translation);
        }
    }
    regions
}

/// PrintConfig.cpp:14122-14128 `static size_t bed_exclusion_extruder_count(..)`.
fn bed_exclusion_extruder_count(nozzle_count: usize, offset_count: usize, per_extruder_count: usize) -> usize {
    nozzle_count.max(offset_count).max(per_extruder_count).max(1)
}

/// PrintConfig.cpp:14130-14157 `static std::vector<BedExcludeRegion> flatten_bed_excluded_regions(..)`.
fn flatten_bed_excluded_regions(mode: BedExcludeVolumeMode, regions_by_extruder: Vec<Vec<BedExcludeRegion>>) -> Vec<BedExcludeRegion> {
    if mode == BedExcludeVolumeMode::Shared {
        return regions_by_extruder.into_iter().next().unwrap_or_default();
    }
    let mut flattened = Vec::new();
    // A shared legacy area is present in every resolved nozzle group so object validation sees it for every
    // tool. Flatten it only once, while retaining every nozzle-specific collision volume.
    let mut material_keepout_added = false;
    for region in regions_by_extruder.into_iter().flatten() {
        if !region.is_collision_volume() {
            if material_keepout_added {
                continue;
            }
            material_keepout_added = true;
        }
        flattened.push(region);
    }
    flattened
}

/// PrintConfig.cpp:14161-14184 `int bed_exclusion_extruder_for_filament(..)`: the nozzle whose exclusion regions
/// apply to a filament, both counted from zero; -1 while Bambu Lab's automatic grouping has assigned none.
/// `automatic` is `is_auto_filament_map_mode(map_mode)`.
pub fn bed_exclusion_extruder_for_filament(
    filament_id: usize,
    configured_map: &[i32],
    automatic: bool,
    is_bambu: bool,
    automatic_map_resolved: bool,
    extruder_count: usize,
) -> i32 {
    if extruder_count == 0 {
        return -1;
    }
    if automatic && is_bambu && !automatic_map_resolved {
        return -1;
    }
    // Generic multi-tool printers use filament ids as tool ids. Their global filament_map still carries the
    // Bambu grouping seed [1, 1, ...], which is not a meaningful assignment for these machines.
    if automatic && !is_bambu && filament_id < extruder_count {
        return filament_id as i32;
    }
    if let Some(&extruder) = configured_map.get(filament_id) {
        if extruder > 0 && extruder as usize <= extruder_count {
            return extruder - 1;
        }
    }
    if filament_id < extruder_count {
        filament_id as i32
    } else {
        -1
    }
}

/// `cfg.opt_enum<BedExcludeVolumeMode>("bed_exclude_volume_mode")`, `Shared` when the option is missing.
fn bed_exclude_volume_mode(cfg: &DynamicPrintConfig) -> BedExcludeVolumeMode {
    match cfg.option("bed_exclude_volume_mode").map(|o| o.get_int().expect("bed_exclude_volume_mode is an enum")) {
        Some(1) => BedExcludeVolumeMode::ToolheadOffset,
        Some(2) => BedExcludeVolumeMode::PerExtruder,
        _ => BedExcludeVolumeMode::Shared,
    }
}

fn string_of<'a>(cfg: &'a DynamicPrintConfig, key: &str) -> &'a str {
    cfg.opt::<ConfigOptionString>(key).map_or("", |o| o.value.as_str())
}

fn strings_of<'a>(cfg: &'a DynamicPrintConfig, key: &str) -> &'a [String] {
    cfg.opt::<ConfigOptionStrings>(key).map_or(&[], |o| o.values.as_slice())
}

fn points_of<'a>(cfg: &'a DynamicPrintConfig, key: &str) -> &'a [Vec2d] {
    cfg.opt::<ConfigOptionPoints>(key).map_or(&[], |o| o.values.as_slice())
}

/// PrintConfig.cpp:14186-14244 `get_bed_excluded_regions_by_extruder(cfg)`.
pub fn get_bed_excluded_regions_by_extruder(cfg: &DynamicPrintConfig) -> Vec<Vec<BedExcludeRegion>> {
    let printable_height = cfg.opt::<ConfigOptionFloat>("printable_height").map_or(0.0, |o| o.value);
    let shared_specs = string_of(cfg, "bed_exclude_volumes");
    let configured_mode = bed_exclude_volume_mode(cfg);
    let per_extruder_specs = strings_of(cfg, "extruder_bed_exclude_volumes");
    let use_collision_volumes = collision_volumes_configured(shared_specs, configured_mode, per_extruder_specs);
    let active_mode = if use_collision_volumes { configured_mode } else { BedExcludeVolumeMode::Shared };
    let mut master_regions =
        parse_master_bed_excluded_regions(points_of(cfg, "bed_exclude_area"), shared_specs, use_collision_volumes, active_mode, printable_height);
    project_bed_material_keepouts(&mut master_regions, cfg);
    let offsets = points_of(cfg, "extruder_offset");
    let count = bed_exclusion_extruder_count(
        cfg.opt::<ConfigOptionFloats>("nozzle_diameter").map_or(0, |o| o.values.len()),
        offsets.len(),
        per_extruder_specs.len(),
    );
    let reference = cfg.opt::<ConfigOptionInt>("master_extruder_id").map_or(0, |o| if o.value > 0 { o.value as usize - 1 } else { 0 });
    (0..count)
        .map(|extruder_id| {
            resolve_bed_excluded_regions(&master_regions, active_mode, per_extruder_specs, offsets, reference, extruder_id, printable_height)
        })
        .collect()
}

/// PrintConfig.cpp:14246-14256 `get_bed_excluded_regions(cfg, extruder_id)`.
pub fn get_bed_excluded_regions_of_extruder(cfg: &DynamicPrintConfig, extruder_id: usize) -> Vec<BedExcludeRegion> {
    get_bed_excluded_regions_by_extruder(cfg).into_iter().nth(extruder_id).unwrap_or_default()
}

/// PrintConfig.cpp:14258-14266 `get_bed_excluded_regions(cfg)`.
pub fn get_bed_excluded_regions(cfg: &DynamicPrintConfig) -> Vec<BedExcludeRegion> {
    flatten_bed_excluded_regions(active_bed_exclude_volume_mode(cfg), get_bed_excluded_regions_by_extruder(cfg))
}

/// PrintConfig.cpp:14274-14294 `bool is_valid_bed_exclude_volumes_string(const std::string &value, const double printable_height)`.
pub fn is_valid_bed_exclude_volumes_string(value: &str, printable_height: f64) -> bool {
    if value.is_empty() {
        return true;
    }
    let mut found_nonempty = false;
    for spec in value.split(['|', '\n']) {
        let spec = trim(spec);
        if spec.is_empty() {
            continue;
        }
        found_nonempty = true;
        let mut parsed = Vec::new();
        append_bed_exclusion_volume_regions(&mut parsed, spec, if 0.0 < printable_height { printable_height } else { 0.0 });
        if parsed.len() != 1 {
            return false;
        }
    }
    found_nonempty
}

/// PrintConfig.cpp:14326-14343 `bool has_bed_exclude_volumes(cfg)`.
pub fn has_bed_exclude_volumes(cfg: &DynamicPrintConfig) -> bool {
    collision_volumes_configured(string_of(cfg, "bed_exclude_volumes"), bed_exclude_volume_mode(cfg), strings_of(cfg, "extruder_bed_exclude_volumes"))
}

/// PrintConfig.cpp:14345-14355 `BedExcludeVolumeMode active_bed_exclude_volume_mode(cfg)`.
pub fn active_bed_exclude_volume_mode(cfg: &DynamicPrintConfig) -> BedExcludeVolumeMode {
    if has_bed_exclude_volumes(cfg) {
        bed_exclude_volume_mode(cfg)
    } else {
        BedExcludeVolumeMode::Shared
    }
}

/// PrintConfig.cpp:14357-14373 `Polygons get_bed_excluded_area(const PrintConfig& cfg)`.
pub fn get_bed_excluded_area(cfg: &DynamicPrintConfig) -> Polygons {
    get_bed_excluded_regions(cfg)
        .into_iter()
        .filter(|region| !(region.has_z_range && region.z_min > EPSILON) && region.z_max > EPSILON)
        .map(|region| region.polygon)
        .collect()
}

/// PrintConfig.cpp:14375-14385 `Polygon get_bed_shape_with_excluded_area(const PrintConfig& cfg, bool use_share)`. Gate
/// `BED_EXCLUDED_AREA_OUTLINE`; off, the area is read as Bambu Studio reads it, as rectangles of four points each.
pub fn get_bed_shape_with_excluded_area(cfg: &DynamicPrintConfig, use_share: bool) -> Polygon {
    if !libslic3r::faithful_gate("BED_EXCLUDED_AREA_OUTLINE") {
        return libslic3r::print_config::config_def::get_bed_shape_with_excluded_area(cfg, use_share);
    }
    let mut bed_poly = Polygon::new();
    bed_poly.points = get_bed_shape(cfg, use_share);
    let exclude_polys = get_bed_excluded_area(cfg);
    let tmp = diff(std::slice::from_ref(&bed_poly), &exclude_polys[..]);
    tmp.into_iter().next().unwrap_or(bed_poly)
}

/// PrintConfig.cpp:14386-14393 `bool has_skirt(const DynamicPrintConfig& cfg)`.
pub fn has_skirt(cfg: &DynamicPrintConfig) -> bool {
    let int = |key: &str| cfg.option(key).map(|o| o.get_int().expect("ConfigOption::getInt"));
    (int("skirt_height").is_some_and(|v| v > 0) && int("skirt_loops").is_some_and(|v| v > 0))
        || int("draft_shield").is_some_and(|v| v != DraftShield::DsDisabled as i32)
}

/// PrintConfig.cpp:14394-14429 `float get_real_skirt_dist(const DynamicPrintConfig& cfg)`.
pub fn get_real_skirt_dist(cfg: &DynamicPrintConfig) -> f32 {
    if !has_skirt(cfg) {
        return 0.;
    }
    let dist = cfg.option("skirt_distance").map_or(0., |o| o.get_float().expect("ConfigOption::getFloat")) as f32;
    let mut loops = cfg.option("skirt_loops").map_or(0, |o| o.get_int().expect("ConfigOption::getInt"));
    if cfg.option("draft_shield").is_some_and(|o| o.get_int().expect("ConfigOption::getInt") != DraftShield::DsDisabled as i32) && loops == 0 {
        loops = 1;
    }
    let mut nozzle = 0.4f32;
    if let Some(nd) = cfg.opt::<ConfigOptionFloats>("nozzle_diameter") {
        if let Some(max) = nd.values.iter().copied().reduce(|a, b| if a < b { b } else { a }) {
            nozzle = max as f32;
        }
    }
    // A line width can be a percent of the nozzle diameter.
    let line_width = |key: &str| -> f32 {
        if let Some(width) = cfg.opt::<ConfigOptionFloatOrPercent>(key) {
            return width.get_abs_value(nozzle as f64) as f32;
        }
        cfg.option(key).map_or(0., |o| o.get_float().expect("ConfigOption::getFloat") as f32)
    };
    let mut width = line_width("initial_layer_line_width");
    if width <= 0. {
        width = line_width("line_width");
    }
    if width <= 0. {
        width = nozzle;
    }
    (loops as f32).mul_add(width, dist)
}
