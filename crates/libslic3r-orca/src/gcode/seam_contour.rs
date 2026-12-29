//! OrcaSlicer's `GCode/SeamContour.cpp` and `.hpp`: which contours of the neighbouring layer continue the wall a seam
//! lies on, decided from the geometry of the two layers.

use libslic3r::aabb_tree_lines::tree2d;
use libslic3r::gcode::seam_placer::Vec2d;
use std::cell::RefCell;
use std::collections::BTreeMap;

/// SeamContour.hpp:14-22 `struct Contour`. Geometry is immutable during string construction; finalized state is
/// deliberately absent.
#[derive(Clone, Debug)]
pub struct Contour {
    pub points: Vec<Vec2d>,
    pub hole: bool,
    /// Only closed extrusion loops provide a trustworthy boundary role.
    pub reliable: bool,
    pub width: f64,
    pub nozzle: f64,
    pub min: Vec2d,
    pub max: Vec2d,
}

impl Default for Contour {
    fn default() -> Self {
        Contour { points: Vec::new(), hole: false, reliable: true, width: 0.4, nozzle: 0.4, min: Vec2d::zeros(), max: Vec2d::zeros() }
    }
}

/// SeamContour.hpp:23
pub type Layers = Vec<Vec<Contour>>;

/// SeamContour.hpp:25-32 `struct Options`
#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// One nozzle diameter plus a quarter-diameter reserve.
    pub bounds_nozzle_factor: f64,
    /// Preserve the existing continuation radius.
    pub radius_width_factor: f64,
    pub noise_width_factor: f64,
    /// Up to 60 degrees for geometric admissibility.
    pub normal_cosine: f64,
    /// Distance advantage required to discard another contour.
    pub dominance_width_factor: f64,
    /// Normal agreement must also improve by this margin.
    pub dominance_angle_degrees: f64,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            bounds_nozzle_factor: 1.25,
            radius_width_factor: 4.0,
            noise_width_factor: 0.125,
            normal_cosine: 0.5,
            dominance_width_factor: 0.25,
            dominance_angle_degrees: 5.0,
        }
    }
}

/// SeamContour.hpp:34
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Unique,
    None,
    Multiple,
}

/// SeamContour.hpp:35
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    Bounds,
    Local,
}

/// SeamContour.hpp:36-41 `struct Result`
#[derive(Clone, Debug, PartialEq)]
pub struct Continuation {
    pub outcome: Outcome,
    pub method: Method,
    /// Empty means no geometric restriction on the legacy search.
    pub contours: Vec<usize>,
    /// Reverse checks must propagate unknown geometry, not reject one candidate.
    pub uncertain: bool,
}

impl Default for Continuation {
    fn default() -> Self {
        Continuation { outcome: Outcome::None, method: Method::Local, contours: Vec::new(), uncertain: false }
    }
}

impl Continuation {
    fn uncertain() -> Self {
        Continuation { uncertain: true, ..Default::default() }
    }

    fn unique_by_bounds(index: usize) -> Self {
        Continuation { outcome: Outcome::Unique, method: Method::Bounds, contours: vec![index], uncertain: false }
    }
}

/// SeamContour.cpp:14-17 `struct Foot`
#[derive(Clone, Copy)]
struct Foot {
    point: Vec2d,
    distance: f64,
}

/// SeamContour.cpp:18-22 `struct Witness`
struct Witness {
    contour: usize,
    distance: f64,
    angle_degrees: f64,
}

/// SeamContour.cpp:23-29 `struct BoxEntry`
struct BoxEntry {
    index: usize,
    bbox: tree2d::BoundingBox,
}

impl tree2d::SourceNode for BoxEntry {
    fn idx(&self) -> usize {
        self.index
    }
    fn centroid(&self) -> [f64; 2] {
        [(self.bbox.min[0] + self.bbox.max[0]) / 2., (self.bbox.min[1] + self.bbox.max[1]) / 2.]
    }
    fn bbox(&self) -> tree2d::BoundingBox {
        self.bbox
    }
}

/// SeamContour.cpp:31-33
fn box_distance(c: &Contour, p: &Vec2d) -> f64 {
    ((c.min - p).sup(&Vec2d::zeros()) + (p - c.max).sup(&Vec2d::zeros())).norm()
}

/// The edges of a contour: its start point and its direction.
fn edges(c: &Contour) -> impl Iterator<Item = (Vec2d, Vec2d)> + '_ {
    (0..c.points.len()).map(|i| {
        let a = c.points[i];
        (a, c.points[(i + 1) % c.points.len()] - a)
    })
}

/// SeamContour.cpp:35-61 `closest()`
fn closest(c: &Contour, p: &Vec2d, stop: f64, source_normals: Option<&[Vec2d]>, normal_cosine: f64) -> Foot {
    let mut result = Foot { point: Vec2d::zeros(), distance: f64::INFINITY };
    if stop >= 0.0 && source_normals.is_none() {
        for vertex in &c.points {
            if (vertex - p).norm() <= stop {
                return Foot { point: *vertex, distance: (vertex - p).norm() };
            }
        }
    }
    for (a, d) in edges(c) {
        let length2 = d.norm_squared();
        if let Some(source_normals) = source_normals {
            if length2 <= 1e-18 {
                continue;
            }
            let normal = (if c.hole { -1.0 } else { 1.0 }) * Vec2d::new(d.y, -d.x) / length2.sqrt();
            // A thin contour's nearest opposite side must not hide its slightly farther facing side.
            if !source_normals.iter().any(|n| n.dot(&normal) >= normal_cosine) {
                continue;
            }
        }
        let t = if length2 > 0.0 { ((p - a).dot(&d) / length2).clamp(0.0, 1.0) } else { 0.0 };
        let q = a + t * d;
        let distance = (q - p).norm();
        if distance < result.distance {
            result = Foot { point: q, distance };
        }
        if result.distance <= stop {
            break; // A proximity certificate needs no exact closest point.
        }
    }
    result
}

/// SeamContour.cpp:63-78 `normals()`: every caller supplies a vertex or closest foot on this boundary; avoid a second full
/// search.
fn normals(c: &Contour, p: &Vec2d) -> Vec<Vec2d> {
    let mut result = Vec::new();
    for (a, d) in edges(c) {
        let length2 = d.norm_squared();
        if length2 <= 1e-18 {
            continue;
        }
        let t = ((p - a).dot(&d) / length2).clamp(0.0, 1.0);
        if (a + t * d - p).norm() <= 1e-6 {
            // Candidate polygons are CCW; a hole has material on their opposite side.
            let n = Vec2d::new(d.y, -d.x);
            result.push((if c.hole { -1.0 } else { 1.0 }) * (n / n.norm_squared().sqrt()));
        }
    }
    result
}

/// Alternative string starts reuse the same geometric queries in both directions: layer, contour, vertex, direction and
/// the bits of the radius.
type Key = (usize, usize, usize, i32, u64);

/// SeamContour.hpp:43-60 `class Resolver`
pub struct Resolver {
    m_layers: Layers,
    m_indices: Vec<tree2d::Tree>,
    m_options: Options,
    m_cache: RefCell<BTreeMap<Key, Continuation>>,
}

impl Resolver {
    /// SeamContour.cpp:122-139
    pub fn new(mut layers: Layers, options: Options) -> Self {
        let mut indices = Vec::with_capacity(layers.len());
        for layer in &mut layers {
            let mut boxes = Vec::new();
            for (j, c) in layer.iter_mut().enumerate() {
                c.min = Vec2d::repeat(f64::INFINITY);
                c.max = -c.min;
                for p in &c.points {
                    c.min = c.min.inf(p);
                    c.max = c.max.sup(p);
                }
                if !c.points.is_empty() {
                    boxes.push(BoxEntry { index: j, bbox: tree2d::BoundingBox { min: [c.min.x, c.min.y], max: [c.max.x, c.max.y] } });
                }
            }
            // Build once per layer; all seeds, reverse matches and material probes reuse the boxes.
            let mut tree = tree2d::Tree::new();
            tree.build(boxes);
            indices.push(tree);
        }
        Resolver { m_layers: layers, m_indices: indices, m_options: options, m_cache: RefCell::default() }
    }

    /// SeamContour.cpp:82-92
    fn query(&self, layer: usize, p: &Vec2d, reach: f64) -> Vec<usize> {
        let mut result = Vec::new();
        let bbox = tree2d::BoundingBox { min: [p.x - reach, p.y - reach], max: [p.x + reach, p.y + reach] };
        tree2d::traverse(
            &self.m_indices[layer],
            |node| bbox.intersects(&node.bbox),
            |node| {
                result.push(node.idx);
                true
            },
        );
        // Tree traversal order must not alter tie-breaking in the existing contour predicates.
        result.sort_unstable();
        result
    }

    /// SeamContour.cpp:94-109
    fn in_material(&self, layer: usize, p: &Vec2d) -> bool {
        let mut inside = false;
        for index in self.query(layer, p, 0.0) {
            let c = &self.m_layers[layer][index];
            if !c.reliable {
                continue; // select() already falls back wherever unknown geometry can affect a probe.
            }
            if p.x < c.min.x || p.y < c.min.y || p.x > c.max.x || p.y > c.max.y {
                continue;
            }
            for i in 0..c.points.len() {
                let (a, b) = (&c.points[i], &c.points[(i + 1) % c.points.len()]);
                if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y) {
                    inside = !inside;
                }
            }
        }
        inside
    }

    /// SeamContour.cpp:111-117
    fn near_boundary(&self, layer: usize, p: &Vec2d, noise: f64) -> bool {
        self.query(layer, p, noise).into_iter().any(|index| {
            let c = &self.m_layers[layer][index];
            box_distance(c, p) <= noise && closest(c, p, noise, None, 0.0).distance <= noise
        })
    }

    /// SeamContour.cpp:141-240
    fn select(&self, layer: usize, contour: usize, p: &Vec2d, direction: i32, radius: f64, check_reverse: bool) -> Continuation {
        let target = layer.wrapping_add_signed(direction as isize);
        let source = &self.m_layers[layer][contour];
        let next = &self.m_layers[target];
        let bounds = source.nozzle * self.m_options.bounds_nozzle_factor;
        let noise = source.width * self.m_options.noise_width_factor;
        let reach = radius.max(bounds).max(noise);
        let candidates = self.query(target, p, reach);
        // An open path near either end or a material probe makes the geometric restriction uncertain.
        if self.query(layer, p, reach).into_iter().any(|i| !self.m_layers[layer][i].reliable) || candidates.iter().any(|i| !next[*i].reliable) {
            return Continuation::uncertain();
        }
        let mut fast = Vec::new();
        let mut nearby = Vec::new();
        for &i in &candidates {
            let c = &next[i];
            if c.points.len() < 3 {
                continue;
            }
            // A wall can become a hole when an opening closes; local geometry decides that continuation.
            if box_distance(c, p) <= radius {
                nearby.push(i);
            }
            if c.hole == source.hole && (c.min - source.min).amax() <= bounds && (c.max - source.max).amax() <= bounds {
                fast.push(i);
            }
        }
        let source_normals = normals(source, p);
        let compatible_foot = |c: &Contour| {
            // Across a type change, use the closest patch itself: another side can mimic a shifted annulus.
            closest(c, p, -1.0, (c.hole == source.hole).then_some(source_normals.as_slice()), self.m_options.normal_cosine)
        };
        let normal_agreement = |c: &Contour, foot: &Vec2d| {
            let mut agreement = -1.0f64;
            let target_normals = normals(c, foot);
            for a in &source_normals {
                for b in &target_normals {
                    agreement = agreement.max(a.dot(b));
                }
            }
            agreement
        };
        if let [index] = fast[..] {
            let foot = compatible_foot(&next[index]);
            // Bounds alone cannot certify a wall: only a near-coincident, consistently oriented patch can.
            if foot.distance <= noise && normal_agreement(&next[index], &foot.point) >= self.m_options.normal_cosine {
                let competing = nearby.iter().any(|&other| {
                    if other == index || box_distance(&next[other], p) > noise {
                        return false;
                    }
                    let alternative = compatible_foot(&next[other]);
                    alternative.distance <= noise && normal_agreement(&next[other], &alternative.point) >= self.m_options.normal_cosine
                });
                // A competing local wall or failed reverse match must reach the full fallback.
                if !competing {
                    if !check_reverse {
                        return Continuation::unique_by_bounds(index);
                    }
                    let back = self.select(target, index, &foot.point, -direction, radius, false);
                    // An uncertain certificate must leave the entire legacy candidate set unrestricted.
                    if back.uncertain {
                        return back;
                    }
                    if back.contours.contains(&contour) {
                        return Continuation::unique_by_bounds(index);
                    }
                }
            }
        }
        let mut witnessed: Vec<Witness> = Vec::new();
        for &i in &nearby {
            let foot = compatible_foot(&next[i]);
            if foot.distance > radius {
                continue;
            }
            let agreement = normal_agreement(&next[i], &foot.point);
            if agreement < self.m_options.normal_cosine {
                continue;
            }
            if foot.distance > noise {
                // Three witnesses reject connectors through material (or air) shared by both layers.
                let shared = [0.25, 0.5, 0.75].into_iter().any(|t: f64| {
                    let probe = p + t * (foot.point - p);
                    self.in_material(layer, &probe) == self.in_material(target, &probe)
                        && !self.near_boundary(layer, &probe, noise)
                        && !self.near_boundary(target, &probe, noise)
                });
                if shared {
                    continue;
                }
            }
            if check_reverse {
                let back = self.select(target, i, &foot.point, -direction, radius, false);
                if back.uncertain {
                    return back;
                }
                // Several reverse continuations are valid if they still include the source wall.
                if !back.contours.contains(&contour) {
                    continue;
                }
            }
            witnessed.push(Witness { contour: i, distance: foot.distance, angle_degrees: agreement.clamp(-1.0, 1.0).acos() * 180.0 / (-1.0f64).acos() });
        }
        let distance_margin = (source.width * self.m_options.dominance_width_factor).max(1e-6);
        let angle_margin = self.m_options.dominance_angle_degrees.max(1e-6);
        // A contour is discarded only with a meaningful advantage in every scored criterion.
        let dominated = |candidate: &Witness| {
            witnessed.iter().any(|other| {
                other.distance + distance_margin <= candidate.distance && other.angle_degrees + angle_margin <= candidate.angle_degrees
            })
        };
        let contours: Vec<usize> = witnessed.iter().filter(|candidate| !dominated(candidate)).map(|candidate| candidate.contour).collect();
        let outcome = match contours.len() {
            0 => Outcome::None,
            1 => Outcome::Unique,
            _ => Outcome::Multiple,
        };
        Continuation { outcome, method: Method::Local, contours, uncertain: false }
    }

    /// SeamContour.cpp:242-261. A negative `radius` takes the options' one.
    pub fn resolve(&self, layer: usize, contour: usize, vertex: usize, direction: i32, mut radius: f64) -> Continuation {
        if direction != -1 && direction != 1 {
            return Continuation::default();
        }
        let source = &self.m_layers[layer][contour];
        if !source.reliable {
            return Continuation::uncertain();
        }
        if radius < 0.0 {
            radius = source.width * self.m_options.radius_width_factor;
        }
        if !radius.is_finite() {
            return Continuation::default();
        }
        // Alternative seeds may have different widths; their actual KD search radii cannot share a cache entry.
        let key = (layer, contour, vertex, direction, radius.to_bits());
        if let Some(cached) = self.m_cache.borrow().get(&key) {
            return cached.clone();
        }
        let result = match layer.checked_add_signed(direction as isize) {
            Some(target) if target < self.m_layers.len() && source.points.len() >= 3 => {
                self.select(layer, contour, &source.points[vertex], direction, radius, true)
            }
            _ => Continuation::default(),
        };
        self.m_cache.borrow_mut().insert(key, result.clone());
        result
    }
}
