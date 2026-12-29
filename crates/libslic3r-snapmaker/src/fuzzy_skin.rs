//! Feature/FuzzySkin/FuzzySkin.cpp.

use crate::clipper_utils::offset_ex;
use crate::config_access::ConfigAccess;
use crate::libslic3r::{scale_, unscale_};
use crate::line_split::{split_line, SplitLineJunction};
use crate::perimeter_generator::PerimeterGenerator;
use crate::print_config::enums::FuzzySkinType;
use libcxx_sort::unordered_order;
use libnoise_min::module::{Billow, Module, Perlin, RidgedMulti, Voronoi};
use libslic3r::arachne::utils::extrusion_junction::ExtrusionJunction;
use libslic3r::arachne::utils::extrusion_line::ExtrusionLine;
use libslic3r::clipper_utils::cpp::CLIPPER_SAFETY_OFFSET;
use libslic3r::fuzzy_skin::random_value;
use libslic3r::geometry::{ExPolygons, Point, PointF, Polygon};
use libslic3r::region_config::{FuzzySkinDisplacementMode, NoiseType};
use libslic3r::surface::Surface;

/// PerimeterGenerator.hpp:14-43 `struct FuzzySkinConfig`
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
}

impl FuzzySkinConfig {
    /// PerimeterGenerator.hpp:43-57 `std::hash<Slic3r::FuzzySkinConfig>`, which leaves `mode` out, with libc++'s hashes: a
    /// whole number is its own and a double is its bits.
    fn hash(&self) -> usize {
        let of_double = |v: f64| if v == 0. { 0 } else { v.to_bits() as usize };
        let mut seed = self.type_ as usize;
        for v in [
            self.thickness as usize,
            self.point_distance as usize,
            usize::from(self.fuzzy_first_layer),
            self.noise_type as usize,
            of_double(self.noise_scale),
            self.noise_octaves as usize,
            of_double(self.noise_persistence),
        ] {
            hash_combine(&mut seed, v);
        }
        seed
    }
}

/// `boost::hash_combine(seed, std::size_t)` with `hash_mix` of 64 bits (container_hash/hash.hpp, detail/hash_mix.hpp).
fn hash_combine(seed: &mut usize, v: usize) {
    const M: u64 = 0xe9846af9b1a615d;
    let mut x = (*seed as u64).wrapping_add(0x9e3779b9).wrapping_add(v as u64);
    x ^= x >> 32;
    x = x.wrapping_mul(M);
    x ^= x >> 32;
    x = x.wrapping_mul(M);
    x ^= x >> 28;
    *seed = x as usize;
}

/// The order `group_region_by_fuzzify` leaves different settings in, as places in `configs`: they go into one
/// `unordered_map` as the layer's regions have them and from there, in its order, into `regions_by_fuzzify`, which is
/// another. Each region's fuzzy skin takes its random numbers in turn.
pub fn order_of_regions(configs: &[FuzzySkinConfig]) -> Vec<usize> {
    let hashes: Vec<usize> = configs.iter().map(FuzzySkinConfig::hash).collect();
    let regions = unordered_order(&hashes);
    let again: Vec<usize> = regions.iter().map(|at| hashes[*at]).collect();
    unordered_order(&again).into_iter().map(|at| regions[at]).collect()
}

/// FuzzySkin.cpp:29-35 `class UniformNoise: public noise::module::Module`
struct UniformNoise;

impl Module for UniformNoise {
    fn get_value(&self, _x: f64, _y: f64, _z: f64) -> f64 {
        random_value() * 2. - 1.
    }
}

/// FuzzySkin.cpp:37-63 `std::unique_ptr<noise::module::Module> get_noise_module(const FuzzySkinConfig& cfg)`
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

/// `perp(p0p1).cast<double>().normalized() * r`
fn perp_normalized(p0p1: PointF, r: f64) -> PointF {
    let n = p0p1.perp().normalize();
    PointF::new(n.x * r, n.y * r)
}

/// FuzzySkin.cpp:65-104 `void fuzzy_polyline(Points& poly, bool closed, coordf_t slice_z, const FuzzySkinConfig& cfg)`.
/// Thanks Cura developers for this function.
fn fuzzy_polyline(poly: &mut Vec<Point>, mut closed: bool, slice_z: f64, cfg: &FuzzySkinConfig) {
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
        let p0p1 = PointF::new((p1.x - p0.x) as f64, (p1.y - p0.y) as f64);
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

/// FuzzySkin.cpp:106-162 `void fuzzy_extrusion_line(Arachne::ExtrusionJunctions& ext_lines, coordf_t slice_z, const
/// FuzzySkinConfig& cfg)`. Thanks Cura developers for this function.
fn fuzzy_extrusion_line(ext_lines: &mut Vec<ExtrusionJunction>, slice_z: f64, cfg: &FuzzySkinConfig) {
    let noise = get_noise_module(cfg);

    let min_dist_between_points = cfg.point_distance as f64 * 3. / 4.; // hardcoded: the point distance may vary between 3/4 and 5/4 the supplied value
    let range_random_point_dist = cfg.point_distance as f64 / 2.;
    let min_extrusion_width = 0.01; // workaround for many print options. Need overwrite formula with the layer height parameter. The width must more than >>> layer_height * (1 - 0.25 * PI) * 1.05 <<< (last num is the coeff of overlay error case)
    let mut dist_left_over = random_value() * (min_dist_between_points / 2.); // the distance to be traversed on the line before making the first new point

    let mut p0 = ext_lines[0];
    let mut out: Vec<ExtrusionJunction> = Vec::with_capacity(ext_lines.len());
    for p1 in ext_lines.iter().copied() {
        if p0.p == p1.p {
            // Connect endpoints.
            out.push(ExtrusionJunction::new(p1.p, p1.w, p1.perimeter_index));
            continue;
        }

        // 'a' is the (next) new point between p0 and p1
        let p0p1 = PointF::new((p1.p.x - p0.p.x) as f64, (p1.p.y - p0.p.y) as f64);
        let p0p1_size = p0p1.length();
        let mut p0pa_dist = dist_left_over;
        while p0pa_dist < p0p1_size {
            let t = p0pa_dist / p0p1_size;
            let pa = p0.p + cast_coord(PointF::new(p0p1.x * t, p0p1.y * t));
            let r = noise.get_value(unscale_(pa.x as f64), unscale_(pa.y as f64), slice_z) * cfg.thickness as f64;
            let rad = f64::max(p1.w as f64 + r + min_extrusion_width, min_extrusion_width);
            if cfg.mode == FuzzySkinDisplacementMode::Displacement as i32 {
                out.push(ExtrusionJunction::new(pa + cast_coord(perp_normalized(p0p1, r)), p1.w, p1.perimeter_index));
            } else if cfg.mode == FuzzySkinDisplacementMode::Extrusion as i32 {
                out.push(ExtrusionJunction::new(pa, rad as i64, p1.perimeter_index));
            } else if cfg.mode == FuzzySkinDisplacementMode::Combined as i32 {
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

/// FuzzySkin.cpp:164-203 `void group_region_by_fuzzify(PerimeterGenerator& g)`.
/// Gate FUZZY_REGIONS_UNORDERED_MAP (`=0`: the regions in the layer's order, as before).
pub fn group_region_by_fuzzify(g: &mut PerimeterGenerator) {
    g.regions_by_fuzzify.clear();
    g.has_fuzzy_skin = false;
    g.has_fuzzy_hole = false;

    let mut regions: Vec<(FuzzySkinConfig, Vec<Surface>)> = Vec::new();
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
        };
        if cfg.type_ != FuzzySkinType::None as i32 {
            g.has_fuzzy_skin = true;
            if cfg.type_ != FuzzySkinType::External as i32 {
                g.has_fuzzy_hole = true;
            }
        }
        match regions.iter_mut().find(|(c, _)| *c == cfg) {
            Some((_, surfaces)) => surfaces.extend(slices.iter().cloned()),
            None => regions.push((cfg, slices.to_vec())),
        }
    }

    if regions.len() == 1 {
        // optimization
        g.regions_by_fuzzify = vec![(regions.remove(0).0, ExPolygons::new())];
        return;
    }

    let order = if libslic3r::faithful_gate("FUZZY_REGIONS_UNORDERED_MAP") {
        order_of_regions(&regions.iter().map(|(cfg, _)| cfg.clone()).collect::<Vec<_>>())
    } else {
        (0..regions.len()).collect()
    };
    g.regions_by_fuzzify = order
        .into_iter()
        .map(|at| (regions[at].0.clone(), offset_ex(regions[at].1.as_slice(), CLIPPER_SAFETY_OFFSET)))
        .collect();
}

/// FuzzySkin.cpp:205-220 `bool should_fuzzify(const FuzzySkinConfig& config, const int layer_id, const size_t loop_idx,
/// const bool is_contour)`
pub fn should_fuzzify(config: &FuzzySkinConfig, layer_id: i32, loop_idx: usize, is_contour: bool) -> bool {
    let fuzziy_type = config.type_;

    if fuzziy_type == FuzzySkinType::None as i32 {
        return false;
    }
    if !config.fuzzy_first_layer && layer_id <= 0 {
        // Do not fuzzy first layer unless told to
        return false;
    }

    let fuzzify_contours = loop_idx == 0 || fuzziy_type == FuzzySkinType::AllWalls as i32;
    let fuzzify_holes = fuzzify_contours && (fuzziy_type == FuzzySkinType::All as i32 || fuzziy_type == FuzzySkinType::AllWalls as i32);

    if is_contour {
        fuzzify_contours
    } else {
        fuzzify_holes
    }
}

/// The regions of `regions_by_fuzzify` that `should_fuzzify` (FuzzySkin.cpp:240-246, 326-332).
fn fuzzified_regions<'g>(g: &'g PerimeterGenerator, loop_idx: usize, is_contour: bool) -> Vec<&'g (FuzzySkinConfig, ExPolygons)> {
    g.regions_by_fuzzify.iter().filter(|(config, _)| should_fuzzify(config, g.layer_id, loop_idx, is_contour)).collect()
}

/// FuzzySkin.cpp:222-314 `Polygon apply_fuzzy_skin(const Polygon& polygon, const PerimeterGenerator& perimeter_generator,
/// const size_t loop_idx, const bool is_contour)`
pub fn apply_fuzzy_skin(polygon: &Polygon, perimeter_generator: &PerimeterGenerator, loop_idx: usize, is_contour: bool) -> Polygon {
    let slice_z = perimeter_generator.slice_z;
    let regions = &perimeter_generator.regions_by_fuzzify;
    let mut fuzzified = polygon.clone();
    if regions.len() == 1 {
        // optimization
        let config = &regions[0].0;
        if should_fuzzify(config, perimeter_generator.layer_id, loop_idx, is_contour) {
            fuzzy_polyline(&mut fuzzified.points, true, slice_z, config);
        }
        return fuzzified;
    }

    // Find all affective regions. Split the loops into lines with different config, and fuzzy them separately
    for (config, expolygons) in fuzzified_regions(perimeter_generator, loop_idx, is_contour) {
        let splitted = split_line(&fuzzified.points, expolygons, true);
        if splitted.is_empty() {
            // No intersection, skip
            continue;
        }

        // Fuzzy splitted polygon
        if splitted.iter().all(|j| j.clipped) {
            // The entire polygon is fuzzified
            fuzzy_polyline(&mut fuzzified.points, true, slice_z, config);
        } else {
            let mut segment: Vec<Point> = Vec::with_capacity(splitted.len());
            fuzzified.points.clear();

            let fuzzy_current_segment = |segment: &mut Vec<Point>, points: &mut Vec<Point>| {
                points.push(segment[0]);
                let back = segment[segment.len() - 1];
                fuzzy_polyline(segment, false, slice_z, config);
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
    }

    fuzzified
}

/// FuzzySkin.cpp:316-384 `void apply_fuzzy_skin(Arachne::ExtrusionLine* extrusion, const PerimeterGenerator&
/// perimeter_generator, const bool is_contour)`
pub fn apply_fuzzy_skin_extrusion(extrusion: &mut ExtrusionLine, perimeter_generator: &PerimeterGenerator, is_contour: bool) {
    let slice_z = perimeter_generator.slice_z;
    let regions = &perimeter_generator.regions_by_fuzzify;
    if regions.len() == 1 {
        // optimization
        let config = &regions[0].0;
        if should_fuzzify(config, perimeter_generator.layer_id, extrusion.inset_idx, is_contour) {
            fuzzy_extrusion_line(&mut extrusion.junctions, slice_z, config);
        }
        return;
    }

    // Find all affective regions. Split the loops into lines with different config, and fuzzy them separately
    for (config, expolygons) in fuzzified_regions(perimeter_generator, extrusion.inset_idx, is_contour) {
        let points: Vec<Point> = extrusion.junctions.iter().map(|j| j.p).collect();
        let splitted = split_line(&points, expolygons, false);
        if splitted.is_empty() {
            // No intersection, skip
            continue;
        }

        // Fuzzy splitted extrusion
        if splitted.iter().all(|j| j.clipped) {
            // The entire polygon is fuzzified
            fuzzy_extrusion_line(&mut extrusion.junctions, slice_z, config);
        } else {
            let current_ext = std::mem::take(&mut extrusion.junctions);
            let mut segment: Vec<ExtrusionJunction> = Vec::with_capacity(current_ext.len());

            let fuzzy_current_segment = |segment: &mut Vec<ExtrusionJunction>, junctions: &mut Vec<ExtrusionJunction>| {
                junctions.push(segment[0]);
                let back = segment[segment.len() - 1];
                fuzzy_extrusion_line(segment, slice_z, config);
                junctions.append(segment);
                junctions.push(back);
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
        }
    }
}
