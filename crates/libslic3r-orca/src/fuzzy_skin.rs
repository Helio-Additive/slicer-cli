//! Feature/FuzzySkin/FuzzySkin.cpp.

use crate::clipper_utils::{diff_ex, intersection_ex, offset_ex, union_ex};
use crate::line_split::{split_line, SplitLineJunction};
use crate::perimeter_generator::PerimeterGenerator;
use crate::print_config::enums::{FuzzySkinType, NoiseType};
use libslic3r::print_config::enums::FuzzySkinMode;
use libnoise_min::module::{Billow, Module, Perlin, RidgedMulti, Voronoi};
use libslic3r::arachne::utils::extrusion_junction::ExtrusionJunction;
use libslic3r::arachne::utils::extrusion_line::ExtrusionLine;
use libslic3r::clipper_utils::cpp::CLIPPER_SAFETY_OFFSET;
use libslic3r::fuzzy_skin::random_value;
use libslic3r::geometry::{ExPolygons, Point, PointF, Polygon};
use libslic3r::libslic3r::EPSILON;
use libslic3r::surface::Surface;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::{scale_, unscale_, SCALING_FACTOR};
use std::f64::consts::PI;

/// PerimeterGenerator.hpp:24-57 `struct FuzzySkinConfig`. Its `operator==` leaves out `layer_id`, which is the same
/// for every region of one generator.
#[derive(Debug, Clone, PartialEq)]
pub struct FuzzySkinConfig {
    pub type_: i32,
    pub thickness: i64,
    pub point_distance: i64,
    pub fuzzy_first_layer: bool,
    pub noise_type: i32,
    pub noise_scale: f64,
    pub noise_octaves: i32,
    pub noise_persistence: f64,
    pub mode: i32,
    pub ripples_per_layer: i32,
    pub ripple_offset: f64,
    pub layers_between_ripple_offset: i32,
    pub layer_id: i32,
}

/// FuzzySkin.cpp:45-51 `class UniformNoise: public noise::module::Module`
struct UniformNoise;

impl Module for UniformNoise {
    fn get_value(&self, _x: f64, _y: f64, _z: f64) -> f64 {
        random_value() * 2. - 1.
    }
}

/// FuzzySkin.cpp:53-79 `std::unique_ptr<noise::module::Module> get_noise_module(const FuzzySkinConfig& cfg)`
fn get_noise_module(cfg: &FuzzySkinConfig) -> Box<dyn Module> {
    let frequency = 1. / cfg.noise_scale;
    if cfg.noise_type == NoiseType::Perlin as i32 {
        Box::new(Perlin { frequency, octave_count: cfg.noise_octaves, persistence: cfg.noise_persistence })
    } else if cfg.noise_type == NoiseType::Billow as i32 {
        Box::new(Billow { frequency, octave_count: cfg.noise_octaves, persistence: cfg.noise_persistence })
    } else if cfg.noise_type == NoiseType::RidgedMulti as i32 {
        Box::new(RidgedMulti { frequency, octave_count: cfg.noise_octaves })
    } else if cfg.noise_type == NoiseType::Voronoi as i32 {
        Box::new(Voronoi { frequency, displacement: 1.0 })
    } else {
        Box::new(UniformNoise)
    }
}

/// `v.cast<coord_t>()`
fn cast_coord(v: PointF) -> Point {
    Point::new(v.x as i64, v.y as i64)
}

/// `(b - a).cast<double>()`
fn vector(a: Point, b: Point) -> PointF {
    PointF::new((b.x - a.x) as f64, (b.y - a.y) as f64)
}

/// `perp(p0p1).cast<double>().normalized() * r`
fn perp_normalized(p0p1: PointF, r: f64) -> PointF {
    let n = p0p1.perp().normalize();
    PointF::new(n.x * r, n.y * r)
}

/// FuzzySkin.cpp:102-111 `double ripple_phase_shift_rad(const FuzzySkinConfig& cfg)`: compute the per-layer-group
/// phase shift in radians.
fn ripple_phase_shift_rad(cfg: &FuzzySkinConfig) -> f64 {
    if cfg.ripple_offset == 0.0 || cfg.layers_between_ripple_offset <= 0 {
        return 0.0;
    }

    let effective_layer = cfg.layer_id.max(0);
    let period_index = effective_layer / cfg.layers_between_ripple_offset.max(1);
    let raw_shift = period_index as f64 * (cfg.ripple_offset / 100.) * (2.0 * PI);
    raw_shift % (2.0 * PI)
}

/// FuzzySkin.cpp:117-168 `double ripple_anchor_arc_mm(const Points& poly)`: the arc length, in millimetres, at which
/// the wave has its peak when nothing shifts it: the leftmost crossing of the polygon with Y = 0.
fn ripple_anchor_arc_mm(poly: &[Point]) -> f64 {
    let np = poly.len();

    // Find anchor world position: leftmost Y=0 crossing.
    let mut anchor_world = PointF::new(f64::MAX, f64::MAX);
    let mut found_crossing = false;
    for i in 0..np {
        let next = poly[(i + 1) % np];
        let ya = unscale_(poly[i].y as f64);
        let yb = unscale_(next.y as f64);
        if (ya <= 0.0 && yb >= 0.0) || (ya >= 0.0 && yb <= 0.0) {
            let t = if (yb - ya).abs() < 1e-9 { 0.0 } else { ya / (ya - yb) };
            let dx = (next.x as f64).mul_add(SCALING_FACTOR, -unscale_(poly[i].x as f64));
            let x_cross = (poly[i].x as f64).mul_add(SCALING_FACTOR, cpp_max(0.0, cpp_min(1.0, t)) * dx);
            if !found_crossing || x_cross < anchor_world.x {
                anchor_world = PointF::new(x_cross, 0.0);
                found_crossing = true;
            }
        }
    }
    if !found_crossing {
        let mut best_abs_y = f64::MAX;
        for p in poly {
            let ay = unscale_(p.y as f64).abs();
            if ay < best_abs_y {
                best_abs_y = ay;
                anchor_world = PointF::new(unscale_(p.x as f64), unscale_(p.y as f64));
            }
        }
    }

    // Find the arc-length of the closest point on the polyline to anchor_world.
    let mut anchor_arc_mm = 0.0;
    let mut best_dist_sq = f64::MAX;
    let mut accum_mm = 0.0;
    for i in 0..np {
        let next = poly[(i + 1) % np];
        let pa_mm = PointF::new(unscale_(poly[i].x as f64), unscale_(poly[i].y as f64));
        let pb_mm = PointF::new(unscale_(next.x as f64), unscale_(next.y as f64));
        let seg = PointF::new(pb_mm.x - pa_mm.x, pb_mm.y - pa_mm.y);
        let seg_len = (seg.x * seg.x + seg.y * seg.y).sqrt();
        if seg_len > 1e-9 {
            let dot = (anchor_world.x - pa_mm.x) * seg.x + (anchor_world.y - pa_mm.y) * seg.y;
            let t = cpp_max(0.0, cpp_min(1.0, dot / (seg_len * seg_len)));
            let (dx, dy) = (pa_mm.x + seg.x * t - anchor_world.x, pa_mm.y + seg.y * t - anchor_world.y);
            let dist_sq = dx * dx + dy * dy;
            if dist_sq < best_dist_sq {
                best_dist_sq = dist_sq;
                anchor_arc_mm = t.mul_add(seg_len, accum_mm);
            }
        }
        accum_mm += seg_len;
    }
    anchor_arc_mm
}

/// `std::max(a, b)`
fn cpp_max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// `std::min(a, b)`
fn cpp_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// The wave of one path: what `fuzzy_polyline_ripple` and `fuzzy_extrusion_line_ripple` both work out before they walk
/// along the path (FuzzySkin.cpp:174-200 and 238-265).
struct Ripple {
    amplitude: f64,
    n: f64,
    fill_step_mm: f64,
    perimeter_mm: f64,
    anchor_arc_mm: f64,
    phase_at_anchor: f64,
}

impl Ripple {
    /// `closed`: the length takes in the segment from the last point to the first. Nothing when the path has no wave.
    fn new(poly: &[Point], cfg: &FuzzySkinConfig, closed: bool) -> Option<Self> {
        let amplitude = unscale_(cfg.thickness as f64);
        let n = cfg.ripples_per_layer as f64;
        let fill_step_mm = unscale_(cfg.point_distance as f64);

        if n <= 0.0 || fill_step_mm < 1e-6 {
            return None;
        }

        // Compute total perimeter length in mm.
        let np = poly.len();
        let mut perimeter_mm = 0.0;
        for i in 0..if closed { np } else { np - 1 } {
            perimeter_mm = vector(poly[i], poly[(i + 1) % np]).length().mul_add(SCALING_FACTOR, perimeter_mm);
        }

        if perimeter_mm < 1e-6 {
            return None;
        }

        let anchor_arc_mm = ripple_anchor_arc_mm(poly);
        let phase_shift_rad = ripple_phase_shift_rad(cfg);

        // Phase function: φ(s) = N·2π·(s - anchor_arc) / perimeter + phase_at_anchor
        Some(Self { amplitude, n, fill_step_mm, perimeter_mm, anchor_arc_mm, phase_at_anchor: PI * 2.0 + phase_shift_rad })
    }

    /// `arc_phase`
    fn arc_phase(&self, arc_mm: f64) -> f64 {
        self.n * (2.0 * PI) * (arc_mm - self.anchor_arc_mm) / self.perimeter_mm + self.phase_at_anchor
    }

    /// The new points of the segment from `p0` to `p1`; `accum_mm` is the length of the path before it (FuzzySkin.cpp:
    /// 206-224 and 272-290).
    fn walk(&self, p0: Point, p1: Point, accum_mm: &mut f64, mut add: impl FnMut(Point)) {
        let seg = vector(p0, p1);
        let seg_len = seg.length();
        if seg_len < EPSILON {
            return;
        }

        let seg_len_mm = unscale_(seg_len);
        let seg_unit = PointF::new(seg.x / seg_len, seg.y / seg_len);
        let seg_perp = PointF::new(-seg_unit.y, seg_unit.x);
        let seg_end_mm = *accum_mm + seg_len_mm;
        let first_s = (*accum_mm / self.fill_step_mm).ceil() * self.fill_step_mm;

        let mut s = first_s;
        while s < seg_end_mm {
            let t = (s - *accum_mm) / seg_len_mm;
            let disp = self.arc_phase(s).sin() * self.amplitude;
            let pt = p0 + cast_coord(PointF::new(seg.x * t, seg.y * t));
            add(pt + cast_coord(PointF::new(seg_perp.x * scale_(disp), seg_perp.y * scale_(disp))));
            s += self.fill_step_mm;
        }

        *accum_mm = seg_end_mm;
    }
}

/// FuzzySkin.cpp:172-231 `void fuzzy_polyline_ripple(Points& poly, const FuzzySkinConfig& cfg)`: apply ripple
/// displacement to a closed polygon.
fn fuzzy_polyline_ripple(poly: &mut Vec<Point>, cfg: &FuzzySkinConfig) {
    let Some(ripple) = Ripple::new(poly, cfg, true) else {
        return;
    };
    let np = poly.len();
    let mut out: Vec<Point> = Vec::with_capacity((ripple.perimeter_mm / ripple.fill_step_mm) as usize + np * 2);

    let mut accum_mm = 0.0;
    for i in 0..np {
        ripple.walk(poly[i], poly[(i + 1) % np], &mut accum_mm, |p| out.push(p));
    }

    while out.len() < 3 {
        out.push(poly[poly.len() - 2]);
    }

    *poly = out;
}

/// FuzzySkin.cpp:236-304 `void fuzzy_extrusion_line_ripple(Arachne::ExtrusionJunctions& ext_lines, const FuzzySkinConfig&
/// cfg)`: apply ripple displacement to an Arachne extrusion line.
fn fuzzy_extrusion_line_ripple(ext_lines: &mut Vec<ExtrusionJunction>, cfg: &FuzzySkinConfig) {
    // Build a Points vector for perimeter/anchor calculations.
    let poly: Vec<Point> = ext_lines.iter().map(|j| j.p).collect();
    let Some(ripple) = Ripple::new(&poly, cfg, false) else {
        return;
    };
    let np = poly.len();
    let mut out: Vec<ExtrusionJunction> = Vec::with_capacity((ripple.perimeter_mm / ripple.fill_step_mm) as usize + np * 2);

    let mut accum_mm = 0.0;
    for i in 0..np - 1 {
        let j1 = ext_lines[i + 1];
        ripple.walk(poly[i], poly[i + 1], &mut accum_mm, |p| out.push(ExtrusionJunction::new(p, j1.w, j1.perimeter_index)));
    }

    while out.len() < 3 {
        // The C++ counts `point_idx` down and declares it anew in every pass.
        let point_idx = ext_lines.len() - 2;
        out.push(ExtrusionJunction::new(ext_lines[point_idx].p, ext_lines[point_idx].w, ext_lines[point_idx].perimeter_index));
        if point_idx == 0 {
            break;
        }
    }

    if out.len() >= 3 {
        *ext_lines = out;
    }
}

/// FuzzySkin.cpp:307-355 `void fuzzy_polyline(Points& poly, bool closed, coordf_t slice_z, const FuzzySkinConfig& cfg)`.
/// Thanks Cura developers for this function.
fn fuzzy_polyline(poly: &mut Vec<Point>, mut closed: bool, slice_z: f64, cfg: &FuzzySkinConfig) {
    if cfg.noise_type == NoiseType::Ripple as i32 {
        if poly.len() < 3 {
            return;
        }
        fuzzy_polyline_ripple(poly, cfg);
        return;
    }

    let noise = get_noise_module(cfg);

    let min_dist_between_points = cfg.point_distance as f64 * 3. / 4.; // hardcoded: the point distance may vary between 3/4 and 5/4 the supplied value
    let range_random_point_dist = cfg.point_distance as f64 / 2.;
    let mut dist_left_over = random_value() * (min_dist_between_points / 2.); // the distance to be traversed on the line before making the first new point
    let mut p0 = *poly.last().expect("a polyline has points");
    let mut out: Vec<Point> = Vec::with_capacity(poly.len());
    for p1 in poly.iter().copied() {
        if !closed {
            // Skip the first point for open path
            closed = true;
            p0 = p1;
            continue;
        }
        // 'a' is the (next) new point between p0 and p1
        let p0p1 = vector(p0, p1);
        let p0p1_size = p0p1.length();
        let mut p0pa_dist = dist_left_over;
        while p0pa_dist < p0p1_size {
            let t = p0pa_dist / p0p1_size;
            let pa = p0 + cast_coord(PointF::new(p0p1.x * t, p0p1.y * t));
            let r = noise.get_value(unscale_(pa.x as f64), unscale_(pa.y as f64), slice_z) * cfg.thickness as f64;
            out.push(pa + cast_coord(perp_normalized(p0p1, r)));
            p0pa_dist += random_value().mul_add(range_random_point_dist, min_dist_between_points);
        }
        dist_left_over = p0pa_dist - p0p1_size;
        p0 = p1;
    }
    while out.len() < 3 {
        // The C++ counts `point_idx` down and declares it anew in every pass.
        let point_idx = poly.len() - 2;
        out.push(poly[point_idx]);
        if point_idx == 0 {
            break;
        }
    }
    if out.len() >= 3 {
        *poly = out;
    }
}

/// FuzzySkin.cpp:358-428 `void fuzzy_extrusion_line(Arachne::ExtrusionJunctions& ext_lines, coordf_t slice_z, coordf_t
/// layer_height, const FuzzySkinConfig& cfg, bool closed)`. Thanks Cura developers for this function.
fn fuzzy_extrusion_line(ext_lines: &mut Vec<ExtrusionJunction>, slice_z: f64, layer_height: f64, cfg: &FuzzySkinConfig, closed: bool) {
    if cfg.noise_type == NoiseType::Ripple as i32 {
        if ext_lines.len() < 3 {
            return;
        }
        fuzzy_extrusion_line_ripple(ext_lines, cfg);
        return;
    }

    let noise = get_noise_module(cfg);

    let min_dist_between_points = cfg.point_distance as f64 * 3. / 4.; // hardcoded: the point distance may vary between 3/4 and 5/4 the supplied value
    let range_random_point_dist = cfg.point_distance as f64 / 2.;
    // ExtrusionJunction::w is a scaled coord_t, so this floor must be scaled too.
    // Flow::rounded_rectangle_extrusion_spacing() requires width > height * (1 - 0.25 * PI); keep 5% above it.
    let min_extrusion_width = scale_(layer_height * (1. - 0.25 * PI) * 1.05);
    let mut dist_left_over = random_value() * (min_dist_between_points / 2.); // the distance to be traversed on the line before making the first new point

    let mut p0 = ext_lines[0];
    let mut out: Vec<ExtrusionJunction> = Vec::with_capacity(ext_lines.len());
    for p1 in ext_lines.iter().copied() {
        // Orca: only skip the first point for closed path, open path should not skip any point
        if closed && p0.p == p1.p {
            // Connect endpoints.
            out.push(ExtrusionJunction::new(p1.p, p1.w, p1.perimeter_index));
            continue;
        }

        // 'a' is the (next) new point between p0 and p1
        let p0p1 = vector(p0.p, p1.p);
        let p0p1_size = p0p1.length();
        let mut p0pa_dist = dist_left_over;
        while p0pa_dist < p0p1_size {
            let t = p0pa_dist / p0p1_size;
            let pa = p0.p + cast_coord(PointF::new(p0p1.x * t, p0p1.y * t));
            let r = noise.get_value(unscale_(pa.x as f64), unscale_(pa.y as f64), slice_z) * cfg.thickness as f64;
            let rad = cpp_max(p1.w as f64 + r + min_extrusion_width, min_extrusion_width);
            if cfg.mode == FuzzySkinMode::Displacement as i32 {
                out.push(ExtrusionJunction::new(pa + cast_coord(perp_normalized(p0p1, r)), p1.w, p1.perimeter_index));
            } else if cfg.mode == FuzzySkinMode::Extrusion as i32 {
                out.push(ExtrusionJunction::new(pa, rad as i64, p1.perimeter_index));
            } else if cfg.mode == FuzzySkinMode::Combined as i32 {
                out.push(ExtrusionJunction::new(pa + cast_coord(perp_normalized(p0p1, (rad - p1.w as f64) / 2.)), rad as i64, p1.perimeter_index)); //0.05 - minimum width of extruded line
            }
            p0pa_dist += random_value().mul_add(range_random_point_dist, min_dist_between_points);
        }
        dist_left_over = p0pa_dist - p0p1_size;
        p0 = p1;
    }

    while out.len() < 3 {
        let point_idx = ext_lines.len() - 2;
        out.push(ExtrusionJunction::new(ext_lines[point_idx].p, ext_lines[point_idx].w, ext_lines[point_idx].perimeter_index));
        if point_idx == 0 {
            break;
        }
    }

    if ext_lines[ext_lines.len() - 1].p == ext_lines[0].p {
        // Connect endpoints.
        let back = out[out.len() - 1];
        out[0].p = back.p;
        out[0].w = back.w;
    }

    if out.len() >= 3 {
        *ext_lines = out;
    }
}

/// FuzzySkin.cpp:430-499 `void group_region_by_fuzzify(PerimeterGenerator& g)`
pub fn group_region_by_fuzzify(g: &mut PerimeterGenerator) {
    g.regions_by_fuzzify.clear();
    g.has_fuzzy_skin = false;
    g.has_fuzzy_hole = false;

    let mut regions: Vec<(FuzzySkinConfig, Vec<Surface>)> = Vec::with_capacity(g.compatible_regions.len());
    for (region_config, slices) in &g.compatible_regions {
        let cfg = FuzzySkinConfig {
            type_: region_config.int("fuzzy_skin"),
            thickness: scale_(region_config.float("fuzzy_skin_thickness")) as i64,
            point_distance: scale_(region_config.float("fuzzy_skin_point_distance")) as i64,
            fuzzy_first_layer: region_config.boolean("fuzzy_skin_first_layer"),
            noise_type: region_config.int("fuzzy_skin_noise_type"),
            noise_scale: region_config.float("fuzzy_skin_scale"),
            noise_octaves: region_config.int("fuzzy_skin_octaves"),
            noise_persistence: region_config.float("fuzzy_skin_persistence"),
            mode: region_config.int("fuzzy_skin_mode"),
            ripples_per_layer: region_config.int("fuzzy_skin_ripples_per_layer"),
            ripple_offset: region_config.float("fuzzy_skin_ripple_offset"),
            layers_between_ripple_offset: region_config.int("fuzzy_skin_layers_between_ripple_offset"),
            layer_id: g.layer_id,
        };

        if should_fuzzify(&cfg, g.layer_id, 0, true) {
            g.has_fuzzy_skin = true;
        }
        if should_fuzzify(&cfg, g.layer_id, 0, false) {
            g.has_fuzzy_hole = true;
        }

        match regions.iter_mut().find(|(config, _)| *config == cfg) {
            Some((_, surfaces)) => surfaces.extend(slices.iter().cloned()),
            None => regions.push((cfg, slices.to_vec())),
        }
    }

    g.fuzzy_supported_area = None;
    if g.has_fuzzy_skin || g.has_fuzzy_hole {
        if let Some(lower_slices) = &g.lower_slices {
            let mut max_thickness = 0;
            for (config, _) in &regions {
                if should_fuzzify(config, g.layer_id, 0, true) || should_fuzzify(config, g.layer_id, 0, false) {
                    max_thickness = max_thickness.max(config.thickness);
                }
            }
            // Walls farther than a line width plus the noise amplitude from the layer below are bridging; keep them smooth.
            g.fuzzy_supported_area = Some(offset_ex(lower_slices.as_slice(), (g.ext_perimeter_flow.scaled_width() + max_thickness) as f32));
        }
    }

    if regions.len() == 1 {
        // optimization
        g.regions_by_fuzzify = vec![(regions.remove(0).0, ExPolygons::new())];
        return;
    }

    g.regions_by_fuzzify = regions.into_iter().map(|(cfg, surfaces)| (cfg, offset_ex(surfaces.as_slice(), CLIPPER_SAFETY_OFFSET))).collect();
}

/// FuzzySkin.cpp:501-518 `bool should_fuzzify(const FuzzySkinConfig& config, const int layer_id, const size_t loop_idx,
/// const bool is_contour)`
pub fn should_fuzzify(config: &FuzzySkinConfig, layer_id: i32, loop_idx: usize, is_contour: bool) -> bool {
    let fuzziy_type = config.type_;
    let is = |t: FuzzySkinType| fuzziy_type == t as i32;

    if is(FuzzySkinType::None) || is(FuzzySkinType::Disabled_fuzzy) {
        return false;
    }
    if !config.fuzzy_first_layer && layer_id <= 0 {
        // Do not fuzzy first layer unless told to
        return false;
    }

    let fuzzify_contours = (loop_idx == 0 && !is(FuzzySkinType::Hole)) || is(FuzzySkinType::AllWalls);
    let fuzzify_holes = (is(FuzzySkinType::Hole) || is(FuzzySkinType::All) || is(FuzzySkinType::AllWalls)) && (loop_idx == 0 || is(FuzzySkinType::AllWalls));

    if is_contour {
        fuzzify_contours
    } else {
        fuzzify_holes
    }
}

/// FuzzySkin.cpp:520-525 `struct MergedFuzzyRegion`
struct MergedFuzzyRegion<'g> {
    config: &'g FuzzySkinConfig,
    expolygons: ExPolygons,
}

/// FuzzySkin.cpp:527-539 `bool same_fuzzy_effect(const FuzzySkinConfig& a, const FuzzySkinConfig& b)`
fn same_fuzzy_effect(a: &FuzzySkinConfig, b: &FuzzySkinConfig) -> bool {
    a.thickness == b.thickness
        && a.point_distance == b.point_distance
        && a.noise_type == b.noise_type
        && a.noise_scale == b.noise_scale
        && a.noise_octaves == b.noise_octaves
        && a.noise_persistence == b.noise_persistence
        && a.mode == b.mode
        && a.ripples_per_layer == b.ripples_per_layer
        && a.ripple_offset == b.ripple_offset
        && a.layers_between_ripple_offset == b.layers_between_ripple_offset
}

/// FuzzySkin.cpp:541-584 `std::vector<MergedFuzzyRegion> collect_merged_fuzzy_regions(regions, layer_id, loop_idx,
/// is_contour)`
fn collect_merged_fuzzy_regions<'g>(regions: &'g [(FuzzySkinConfig, ExPolygons)], layer_id: i32, loop_idx: usize, is_contour: bool) -> Vec<MergedFuzzyRegion<'g>> {
    // Merge regions that produce identical fuzzy effects (differ only in type).
    // When the style (e.g. External) and a painted region (All) both fuzzify this loop
    // with the same noise parameters, merging their ExPolygons avoids splitting the
    // perimeter at the painted boundary, eliminating discontinuity artifacts.
    let mut merged_regions: Vec<MergedFuzzyRegion> = Vec::with_capacity(regions.len());
    for (config, expolygons) in regions {
        if !should_fuzzify(config, layer_id, loop_idx, is_contour) {
            continue;
        }

        match merged_regions.iter_mut().find(|merged_region| same_fuzzy_effect(merged_region.config, config)) {
            Some(merged_region) => {
                if merged_region.expolygons.is_empty() {
                    // Already full coverage, nothing to add.
                } else if expolygons.is_empty() {
                    merged_region.expolygons.clear();
                } else {
                    merged_region.expolygons.extend(expolygons.iter().cloned());
                }
            }
            None => merged_regions.push(MergedFuzzyRegion { config, expolygons: expolygons.clone() }),
        }
    }

    for merged_region in &mut merged_regions {
        if !merged_region.expolygons.is_empty() {
            merged_region.expolygons = union_ex(merged_region.expolygons.as_slice());
        }
    }

    merged_regions
}

/// FuzzySkin.cpp:586-593 `void restrict_to_supported(std::vector<MergedFuzzyRegion>& merged_regions, const
/// std::optional<ExPolygons>& supported)`
fn restrict_to_supported(merged_regions: &mut [MergedFuzzyRegion], supported: &Option<ExPolygons>) {
    let Some(supported) = supported else {
        return;
    };
    for merged_region in merged_regions {
        merged_region.expolygons =
            if merged_region.expolygons.is_empty() { supported.clone() } else { intersection_ex(merged_region.expolygons.as_slice(), supported.as_slice()) };
    }
}

/// FuzzySkin.cpp:660-667 and 788-795: make each region's ExPolygons exclusive so overlapping regions don't double-fuzz
/// the same perimeter section. Later regions in the list take priority over earlier ones in overlapping areas (matching
/// modifier precedence order).
fn make_regions_exclusive(merged_regions: &mut [MergedFuzzyRegion]) {
    for i in 0..merged_regions.len() {
        for j in i + 1..merged_regions.len() {
            if !merged_regions[i].expolygons.is_empty() && !merged_regions[j].expolygons.is_empty() {
                merged_regions[i].expolygons = diff_ex(merged_regions[i].expolygons.as_slice(), merged_regions[j].expolygons.as_slice());
            }
        }
    }
}

/// FuzzySkin.cpp:595-720 `Polygon apply_fuzzy_skin(const Polygon& polygon, const PerimeterGenerator& perimeter_generator,
/// const size_t loop_idx, const bool is_contour)`
pub fn apply_fuzzy_skin(polygon: &Polygon, perimeter_generator: &PerimeterGenerator, loop_idx: usize, is_contour: bool) -> Polygon {
    let slice_z = perimeter_generator.slice_z;
    let regions = &perimeter_generator.regions_by_fuzzify;
    let supported = &perimeter_generator.fuzzy_supported_area;
    let mut fuzzified = polygon.clone();
    if regions.len() == 1 && supported.is_none() {
        // optimization
        let config = &regions[0].0;
        if should_fuzzify(config, perimeter_generator.layer_id, loop_idx, is_contour) {
            fuzzy_polyline(&mut fuzzified.points, true, slice_z, config);
        }
        return fuzzified;
    }

    let mut merged_regions = collect_merged_fuzzy_regions(regions, perimeter_generator.layer_id, loop_idx, is_contour);
    if merged_regions.is_empty() {
        return fuzzified;
    }

    // Fast path: single merged region, apply directly without splitting
    if merged_regions.len() == 1 && merged_regions[0].expolygons.is_empty() && supported.is_none() {
        fuzzy_polyline(&mut fuzzified.points, true, slice_z, merged_regions[0].config);
        return fuzzified;
    }

    make_regions_exclusive(&mut merged_regions);

    restrict_to_supported(&mut merged_regions, supported);

    // Split the loops into lines with different config, and fuzzy them separately
    for r in &merged_regions {
        let mut splitted = split_line(&fuzzified.points, &r.expolygons, true);
        if splitted.is_empty() {
            // No intersection, skip
            continue;
        }

        // Fuzzy splitted polygon
        // Start from a non-clipped junction so wrapped clipped segments do
        // not need an artificial reconnection across the seam.
        let Some(first_non_clipped) = splitted.iter().position(|j| !j.clipped) else {
            // The entire polygon is fuzzified
            fuzzy_polyline(&mut fuzzified.points, true, slice_z, r.config);
            continue;
        };
        splitted.rotate_left(first_non_clipped);

        let mut segment: Vec<Point> = Vec::with_capacity(splitted.len());
        fuzzified.points.clear();

        let fuzzy_current_segment = |segment: &mut Vec<Point>, points: &mut Vec<Point>| {
            points.push(segment[0]);
            let back = segment[segment.len() - 1];
            fuzzy_polyline(segment, false, slice_z, r.config);
            points.append(segment);
            points.push(back);
        };

        for p in &splitted {
            if p.clipped {
                segment.push(p.p);
            } else if segment.is_empty() {
                fuzzified.points.push(p.p);
            } else {
                segment.push(p.p);
                fuzzy_current_segment(&mut segment, &mut fuzzified.points);
            }
        }
        if !segment.is_empty() {
            // Close the loop
            segment.push(splitted[0].p);
            fuzzy_current_segment(&mut segment, &mut fuzzified.points);
        }
    }

    fuzzified
}

/// FuzzySkin.cpp:722-864 `void apply_fuzzy_skin(Arachne::ExtrusionLine* extrusion, const PerimeterGenerator&
/// perimeter_generator, const bool is_contour, const bool closed)`
pub fn apply_fuzzy_skin_extrusion(extrusion: &mut ExtrusionLine, perimeter_generator: &PerimeterGenerator, is_contour: bool, closed: bool) {
    let slice_z = perimeter_generator.slice_z;
    let layer_height = perimeter_generator.layer_height;
    let regions = &perimeter_generator.regions_by_fuzzify;
    let supported = &perimeter_generator.fuzzy_supported_area;
    if regions.len() == 1 && supported.is_none() {
        // optimization
        let config = &regions[0].0;
        if should_fuzzify(config, perimeter_generator.layer_id, extrusion.inset_idx, is_contour) {
            fuzzy_extrusion_line(&mut extrusion.junctions, slice_z, layer_height, config, closed);
        }
        return;
    }

    let mut merged_regions = collect_merged_fuzzy_regions(regions, perimeter_generator.layer_id, extrusion.inset_idx, is_contour);
    if merged_regions.is_empty() {
        return;
    }

    // Fast path: single merged region, apply directly without splitting
    if merged_regions.len() == 1 && merged_regions[0].expolygons.is_empty() && supported.is_none() {
        fuzzy_extrusion_line(&mut extrusion.junctions, slice_z, layer_height, merged_regions[0].config, closed);
        return;
    }

    // Open path means this is a thin wall that collapsed into a single thick line, in this case the path will go exactly
    // between the middle two sides of the object. And since the paint segmentation never goes beyond the middle line because
    // it uses voronoi diagram, we need to expand the segmentation a little bit to make sure it covers the path.
    if !closed {
        for r in &mut merged_regions {
            r.expolygons = offset_ex(r.expolygons.as_slice(), (perimeter_generator.ext_perimeter_flow.scaled_width() / 10) as f32);
        }
    }

    make_regions_exclusive(&mut merged_regions);

    restrict_to_supported(&mut merged_regions, supported);

    // Split the loops into lines with different config, and fuzzy them separately
    for r in &merged_regions {
        let points: Vec<Point> = extrusion.junctions.iter().map(|j| j.p).collect();
        let splitted = split_line(&points, &r.expolygons, false);
        if splitted.is_empty() {
            // No intersection, skip
            continue;
        }

        // Fuzzy splitted extrusion
        if splitted.iter().all(|j| j.clipped) {
            // The entire polygon is fuzzified
            fuzzy_extrusion_line(&mut extrusion.junctions, slice_z, layer_height, r.config, closed);
            continue;
        }

        let current_ext = std::mem::take(&mut extrusion.junctions);
        let mut segment: Vec<ExtrusionJunction> = Vec::with_capacity(current_ext.len());

        let fuzzy_current_segment = |segment: &mut Vec<ExtrusionJunction>, junctions: &mut Vec<ExtrusionJunction>| {
            // Orca: non fuzzy points to isolate fuzzy region
            let front = segment[0];
            let back = segment[segment.len() - 1];

            fuzzy_extrusion_line(segment, slice_z, layer_height, r.config, false);
            // Orca: only add non fuzzy point if it's not in the extrusion closing point.
            if !junctions.is_empty() && junctions[0].p != front.p {
                junctions.push(front);
            }
            junctions.append(segment);
            // Orca: only add non fuzzy point if it's not in the extrusion closing point.
            if !junctions.is_empty() && junctions[junctions.len() - 1].p != front.p {
                junctions.push(back);
            }
        };

        let to_ex_junction = |j: &SplitLineJunction| -> ExtrusionJunction {
            let mut res = current_ext[j.get_src_index()];
            if !j.is_src() {
                res.p = j.p;
            }
            res
        };

        for p in &splitted {
            if p.clipped {
                segment.push(to_ex_junction(p));
            } else if segment.is_empty() {
                extrusion.junctions.push(to_ex_junction(p));
            } else {
                segment.push(to_ex_junction(p));
                fuzzy_current_segment(&mut segment, &mut extrusion.junctions);
            }
        }
        if !segment.is_empty() {
            fuzzy_current_segment(&mut segment, &mut extrusion.junctions);
        }

        // Orca: ensure the loop is closed after fuzzy
        if closed && !extrusion.junctions.is_empty() {
            let front = extrusion.junctions[0];
            let back = extrusion.junctions.last_mut().expect("the line has junctions");
            if front.p != back.p {
                back.p = front.p;
                back.w = front.w;
            }
        }
    }
}
