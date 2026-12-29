//! Fill/AdaptiveInfillField.hpp and Fill/AdaptiveInfillField.cpp: the infill of the TPMS patterns graded from the density at
//! the surface to another one in the depth of a body (`adaptive_infill_mode`).

mod construction;

use crate::clipper_utils::*;
use crate::fill_base::{Fill, FillParams};
use crate::fill_gyroid::{FieldRaster, SCALED_SPARSE_INFILL_RESOLUTION};
use crate::infill_pattern::{is_adaptive_infill_pattern, AdaptiveInfillGradient, AdaptiveInfillMode, InfillPattern};
use crate::marching_squares::{self, Coord as RasterCoord, Raster};
use libslic3r::geometry::{align_to_grid_point, get_extents, BoundingBox, ExPolygon, ExPolygons, Point, Polygon, Polygons, Polylines};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_object::PrintObject;
use libslic3r::{Coord, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::libslic3r::{scale_, scaled_coord_of_float, unscale_};
use libslic3r_snapmaker::print_object::{printing_region_config, throw_if_canceled};
use std::any::Any;
use std::f64::consts::PI;
use std::sync::Arc;

pub type Vec3d = [f64; 3];

/// Densities of the levels of Stepped shells, and of Smooth blend, are at most these ratios apart. Fewer levels blend
/// with fewer lines running along the blends.
const SHELL_RATIO: f64 = 1.5;
const BLEND_RATIO: f64 = 2.5;
/// Width of the morph between the patterns of two lobes, in their distance to the center over its depth.
const LOBE_MORPH: f64 = 0.1;
/// Distance warp: samples of the mean depth along a ray.
const SAMPLES: usize = 32;
const MAX_MORPH: usize = 4;
const POLAR: usize = 24;
const AZIMUTH: usize = 48;

fn sub(a: Vec3d, b: Vec3d) -> Vec3d {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `a + t * d`
fn step_along(a: Vec3d, t: f64, d: Vec3d) -> Vec3d {
    [a[0] + t * d[0], a[1] + t * d[1], a[2] + t * d[2]]
}

fn squared_norm(v: Vec3d) -> f64 {
    v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
}

fn norm(v: Vec3d) -> f64 {
    squared_norm(v).sqrt()
}

/// AdaptiveInfillField.hpp:21-26 `Slice`
pub struct Slice<'a> {
    pub bottom_z: f64,
    pub top_z: f64,
    pub expolygons: &'a [ExPolygon],
}

/// AdaptiveInfillField.hpp:28-33 `Radial`
#[derive(Clone, Copy, Default)]
struct Radial {
    center: Vec3d,
    t: f64,
    weight: f32,
}

/// `Radials` and the count of those set
#[derive(Default)]
struct Radials {
    items: [Radial; 2 * MAX_MORPH],
    count: usize,
}

impl Radials {
    fn push(&mut self, radial: Radial) {
        self.items[self.count] = radial;
        self.count += 1;
    }
}

struct Lobe {
    center: Vec3d,
    depth: f64,
    reach: Vec<f32>,
    mean_depth: Vec<f32>,
}

struct Body {
    first_lobe: usize,
    lobes: usize,
    depth: f64,
}

/// AdaptiveInfillField.hpp:18-83 `class AdaptiveInfillField`
pub struct AdaptiveInfillField {
    mode: AdaptiveInfillMode,
    /// the axis the sections of a 2D mode are normal to
    axis: Option<usize>,
    origin: Vec3d,
    cell: f64,
    size: [usize; 3],
    /// the body of each node
    body: Vec<i32>,
    bodies: Vec<Body>,
    lobes: Vec<Lobe>,
    section: Vec<usize>,
    depth: Vec<f32>,
}

impl AdaptiveInfillField {
    pub fn empty(&self) -> bool {
        self.bodies.is_empty()
    }

    fn directions(&self) -> usize {
        if self.axis.is_none() { POLAR * AZIMUTH } else { AZIMUTH }
    }

    /// The node nearest to a coordinate along an axis, within the grid.
    fn node_along(&self, axis: usize, coordinate: f64) -> usize {
        (((coordinate - self.origin[axis]) / self.cell).round() as i64).clamp(0, self.size[axis] as i64 - 1) as usize
    }

    fn node(&self, idx: [usize; 3]) -> usize {
        (idx[2] * self.size[1] + idx[1]) * self.size[0] + idx[0]
    }

    /// AdaptiveInfillField.cpp:491-509
    fn depth(&self, pt: Vec3d) -> f64 {
        let mut n0 = [0usize; 3];
        let mut w = [0f64; 3];
        for a in 0..3 {
            let f = (pt[a] - self.origin[a]) / self.cell;
            n0[a] = (f.floor() as i64).clamp(0, self.size[a] as i64 - 2) as usize;
            w[a] = (f - n0[a] as f64).clamp(0., 1.);
        }
        let mut value = 0f64;
        for c in 0..8 {
            let side = [c & 1, c >> 1 & 1, c >> 2];
            let n = self.node([n0[0] + side[0], n0[1] + side[1], n0[2] + side[2]]);
            let weight = |a: usize| if side[a] != 0 { w[a] } else { 1. - w[a] };
            value = (weight(0) * weight(1) * weight(2)).mul_add(self.depth[n] as f64, value);
        }
        value
    }

    fn offset(&self, pt: Vec3d, center: Vec3d) -> Vec3d {
        let mut d = sub(pt, center);
        if let Some(axis) = self.axis {
            d[axis] = 0.;
        }
        d
    }

    /// AdaptiveInfillField.cpp:519-563
    fn radial_of_lobe(&self, lobe: &Lobe, pt: Vec3d) -> f64 {
        let d = self.offset(pt, lobe.center);
        let r = norm(d);
        // Distance warp: the radial coordinate of the linear profile with the same mean depth, which is 1 - 3/4 of it.
        let warp = |mean_depth: f64| 0f64.max(4. / 3. * (1. - mean_depth));
        if r < EPSILON {
            return lobe.mean_depth.first().map_or(0., |&mean| warp(mean as f64));
        }
        let (mut i, mut fi) = (0, 0.);
        let mut azimuth = match self.axis {
            None => {
                let polar = ((d[2] / r).clamp(-1., 1.).acos() / PI).mul_add(POLAR as f64, -0.5).clamp(0., (POLAR - 1) as f64);
                i = (polar as usize).min(POLAR - 2);
                fi = polar - i as f64;
                d[1].atan2(d[0])
            }
            Some(axis) => d[(axis + 2) % 3].atan2(d[(axis + 1) % 3]),
        };
        azimuth *= AZIMUTH as f64 / (2. * PI);
        if azimuth < 0. {
            azimuth += AZIMUTH as f64;
        }
        let j0 = azimuth as usize % AZIMUTH;
        let j1 = (j0 + 1) % AZIMUTH;
        let fj = azimuth - azimuth.floor();
        // Linear between the directions around the one of the point
        let interpolate = |at: &dyn Fn(usize) -> f64| {
            let of_row = |i: usize| at(i * AZIMUTH + j0).mul_add(1. - fj, at(i * AZIMUTH + j1) * fj);
            let value = of_row(i);
            if fi > 0. { value.mul_add(1. - fi, of_row(i + 1) * fi) } else { value }
        };
        let tau = r / interpolate(&|direction| lobe.reach[direction] as f64);
        if lobe.mean_depth.is_empty() {
            return tau;
        }
        // Beyond the surface, the depth is zero.
        warp(interpolate(&|direction| {
            let mean = &lobe.mean_depth[direction * (SAMPLES + 1)..][..SAMPLES + 1];
            if tau >= 1. {
                return mean[SAMPLES] as f64 / (tau * tau * tau);
            }
            let x = tau * SAMPLES as f64;
            let k = (x as usize).min(SAMPLES - 1);
            ((mean[k + 1] - mean[k]) as f64).mul_add(x - k as f64, mean[k] as f64)
        }))
    }

    /// AdaptiveInfillField.cpp:565-589
    fn radial(&self, pt: Vec3d) -> Radials {
        let mut out = Radials::default();
        let mut idx = [0, 1, 2].map(|axis| self.node_along(axis, pt[axis]));
        let Some(axis) = self.axis else {
            self.body_radial(self.node(idx), pt, 1., &mut out);
            return out;
        };

        // The sections around pt, or the nearest ones with a body.
        let f = ((pt[axis] - self.origin[axis]) / self.cell).clamp(0., (self.size[axis] - 1) as f64);
        let k = (f as usize).min(self.size[axis] - 2);
        let w = (f - k as f64) as f32;
        if w < 1. {
            idx[axis] = self.section[k];
            self.body_radial(self.node(idx), pt, 1. - w, &mut out);
        }
        if w > 0. {
            idx[axis] = self.section[k + 1];
            self.body_radial(self.node(idx), pt, w, &mut out);
        }
        out
    }

    /// AdaptiveInfillField.cpp:591-634
    fn body_radial(&self, node: usize, pt: Vec3d, weight: f32, out: &mut Radials) {
        let body = &self.bodies[self.body[node] as usize];
        let lobes = &self.lobes[body.first_lobe..][..body.lobes];
        if let [lobe] = lobes {
            out.push(Radial { center: lobe.center, t: self.radial_of_lobe(lobe, pt), weight });
            return;
        }

        // The lobes nearest relative to their depth; they morph into each other near the sides where they are as near.
        let mut nearest = [(0f64, 0usize); MAX_MORPH];
        let mut count = 0;
        for (l, lobe) in lobes.iter().enumerate() {
            let d = norm(self.offset(pt, lobe.center)) / lobe.depth;
            if count < MAX_MORPH {
                nearest[count] = (d, l);
                count += 1;
            } else if d < nearest[MAX_MORPH - 1].0 {
                nearest[MAX_MORPH - 1] = (d, l);
            } else {
                continue;
            }
            let mut k = count - 1;
            while k > 0 && nearest[k].0 < nearest[k - 1].0 {
                nearest.swap(k, k - 1);
                k -= 1;
            }
        }
        let mut blend = [0f64; MAX_MORPH];
        let mut total = 0.;
        let mut morphs = 0;
        while morphs < count {
            let u = 0.5 - (nearest[morphs].0 - nearest[0].0) / LOBE_MORPH;
            if u <= 0. {
                break;
            }
            blend[morphs] = u * u * (3. - 2. * u);
            total += blend[morphs];
            morphs += 1;
        }
        for k in 0..morphs {
            let lobe = &lobes[nearest[k].1];
            out.push(Radial { center: lobe.center, t: self.radial_of_lobe(lobe, pt), weight: (weight as f64 * blend[k] / total) as f32 });
        }
    }
}

/// AdaptiveInfillField.cpp:148-156. Scale of the pattern relative to the surface at a depth from 0 at the surface to 1 at the
/// deepest point.
fn target_scale(ratio: f64, gradient: AdaptiveInfillGradient, depth: f64) -> f64 {
    match gradient {
        AdaptiveInfillGradient::Quadratic => ((ratio - 1.) * depth).mul_add(depth, 1.),
        AdaptiveInfillGradient::Exponential => ratio.powf(depth),
        _ => (ratio - 1.).mul_add(depth, 1.),
    }
}

/// AdaptiveInfillField.cpp:158-176. Levels of Stepped shells and Smooth blend, geometric from the surface at 0 to the interior
/// at count, and the continuous level of the target of a depth.
struct DensityLevels {
    ratio: f64,
    gradient: AdaptiveInfillGradient,
    count: i32,
}

impl DensityLevels {
    fn new(ratio: f64, step: f64, gradient: AdaptiveInfillGradient) -> Self {
        Self { ratio, gradient, count: (ratio.ln().abs() / step.ln() - EPSILON).ceil() as i32 }
    }

    fn scale(&self, level: i32) -> f64 {
        if self.count == 0 { 1. } else { self.ratio.powf(level as f64 / self.count as f64) }
    }

    fn level(&self, depth: f64) -> f64 {
        if self.count == 0 { 0. } else { self.count as f64 * target_scale(self.ratio, self.gradient, depth).ln() / self.ratio.ln() }
    }
}

/// AdaptiveInfillField.cpp:178-211. Scale of the pattern around the center at a radial coordinate t. The mean cell scale over
/// the ball of radius t, t^-3 * integral of 3 t'^2 * target(t'), or over the disc in 2D, follows the gradient; beyond the
/// surface the target is the surface scale.
struct RadialScale {
    dimensions: f64,
    scale: [f64; 257],
}

impl RadialScale {
    fn new(tpms: &AdaptiveTpms, dimensions: f64) -> Self {
        let ratio = tpms.ratio();
        let target = |depth: f64| target_scale(ratio, tpms.gradient, depth);
        let mut scale = [0f64; 257];
        let last = (scale.len() - 1) as f64;
        scale[0] = target(1.);
        let mut volume = 0f64;
        for i in 1..scale.len() {
            let t0 = (i - 1) as f64 / last;
            let t1 = i as f64 / last;
            volume = (t1.powf(dimensions) - t0.powf(dimensions)).mul_add(target(1. - 0.5 * (t0 + t1)), volume);
            scale[i] = volume / t1.powf(dimensions);
        }
        Self { dimensions, scale }
    }

    fn at(&self, t: f64) -> f64 {
        let last = self.scale.len() - 1;
        if t >= 1. {
            let volume = t.powf(self.dimensions);
            return (self.scale[last] + volume - 1.) / volume;
        }
        let x = t * last as f64;
        let i = (x as usize).min(last - 1);
        (self.scale[i + 1] - self.scale[i]).mul_add(x - i as f64, self.scale[i])
    }
}

/// AdaptiveInfillField.hpp:88-94 `AdaptiveTpms`: the field of a pattern, and its radians per mm at the surface and inside.
pub struct AdaptiveTpms {
    pub equation: fn(f32, f32, f32) -> f32,
    pub surface_frequency: f64,
    pub interior_frequency: f64,
    pub gradient: AdaptiveInfillGradient,
}

impl AdaptiveTpms {
    fn ratio(&self) -> f64 {
        (self.interior_frequency / self.surface_frequency).max(1e-3)
    }
}

/// AdaptiveInfillField.cpp:636-706 `AdaptiveTpmsField`
struct AdaptiveTpmsField<'a> {
    tpms: &'a AdaptiveTpms,
    radial_field: &'a AdaptiveInfillField,
    scale: RadialScale,
    levels: DensityLevels,
    z: f64,
    cos_angle: f64,
    sin_angle: f64,
}

impl AdaptiveTpmsField<'_> {
    /// The pattern is scaled around the center of the lobe, morphing into the pattern of a neighbouring lobe near the
    /// side between them. In the 2D modes only within the section, with the interior frequency along the axis.
    /// The radial field is in the object frame, the fill is rotated by -angle.
    fn get_scalar(&self, x: f64, y: f64) -> f32 {
        let (cos, sin) = (self.cos_angle, self.sin_angle);
        let obj = [cos.mul_add(x, -(sin * y)), sin.mul_add(x, cos * y), self.z];
        if self.radial_field.mode == AdaptiveInfillMode::SmoothBlend {
            return self.blend_of_levels(x, y, self.radial_field.depth(obj));
        }
        let radials = self.radial_field.radial(obj);
        let mut value = 0f32;
        for radial in &radials.items[..radials.count] {
            let frequency = self.tpms.surface_frequency * self.scale.at(radial.t);
            let mut q = sub(obj, radial.center).map(|d| frequency * d);
            if let Some(axis) = self.radial_field.axis {
                q[axis] = self.tpms.interior_frequency * obj[axis];
            }
            let of_pattern = (self.tpms.equation)(cos.mul_add(q[0], sin * q[1]) as f32, cos.mul_add(q[1], -(sin * q[0])) as f32, q[2] as f32);
            value = radial.weight.mul_add(of_pattern, value);
        }
        value
    }

    /// The regular patterns of the two levels around the target of the depth, blended by a smoothstep.
    fn blend_of_levels(&self, x: f64, y: f64, depth: f64) -> f32 {
        let lattice = |level: i32| {
            let frequency = self.tpms.surface_frequency * self.levels.scale(level);
            (self.tpms.equation)((frequency * x) as f32, (frequency * y) as f32, (frequency * self.z) as f32)
        };
        if self.levels.count == 0 {
            return lattice(0);
        }
        let c = self.levels.level(depth).clamp(0., self.levels.count as f64);
        let k = (c as i32).min(self.levels.count - 1);
        let u = c - k as f64;
        let w = u * u * (3. - 2. * u);
        let of_surface = if w < 1. { (1. - w) * lattice(k) as f64 } else { 0. };
        let of_interior = if w > 0. { w * lattice(k + 1) as f64 } else { 0. };
        (of_surface + of_interior) as f32
    }
}

/// AdaptiveInfillField.cpp:716-745 `AdaptiveLevelField`: continuous density level of the depth over a layer, in the object
/// frame.
struct AdaptiveLevelField<'a> {
    field: &'a AdaptiveInfillField,
    levels: &'a DensityLevels,
    rsize: Coord,
    size: Point,
    offs: Point,
    z: f64,
}

impl AdaptiveLevelField<'_> {
    const GSIZEF: f32 = 0.5;
    const RSIZEF: f32 = 0.05;

    fn to_point(&self, p: RasterCoord) -> Point {
        Point::new(p.c * self.rsize + self.offs.x, p.r * self.rsize + self.offs.y)
    }

    /// The outlines of what is deeper than a level.
    fn deeper_than(&self, level: f32) -> Polygons {
        let gsize = (Self::GSIZEF / Self::RSIZEF).round() as i64;
        marching_squares::execute(self, level, gsize)
            .into_iter()
            .map(|ring| Polygon::from_points(ring.into_iter().map(|crd| self.to_point(crd)).collect()))
            .collect()
    }
}

impl Raster for AdaptiveLevelField<'_> {
    fn get(&self, row: i64, col: i64) -> f32 {
        let pt = self.to_point(RasterCoord::new(row, col));
        self.levels.level(self.field.depth([unscale_(pt.x as f64), unscale_(pt.y as f64), self.z])) as f32
    }

    fn rows(&self) -> i64 {
        self.size.y / self.rsize
    }

    fn cols(&self) -> i64 {
        self.size.x / self.rsize
    }
}

/// A cell of margin for the rings closed along the raster border, and a fixed sampling grid for every region.
fn raster_box(mut bbox: BoundingBox, cell_size: f32) -> BoundingBox {
    let cell = scaled_coord_of_float(cell_size);
    bbox.offset(cell as f64);
    bbox.merge_point(align_to_grid_point(bbox.min, Point::new(cell, cell)));
    bbox
}

/// AdaptiveInfillField.cpp:751-776
pub fn make_adaptive_tpms(tpms: &AdaptiveTpms, field: &AdaptiveInfillField, bbox: BoundingBox, z: f64, layer_height: f64, spacing: f64, angle: f32) -> Polylines {
    let bbox = raster_box(bbox, 0.40);
    let (sin_angle, cos_angle) = angle.sin_cos();
    let raster = AdaptiveTpmsField {
        tpms,
        radial_field: field,
        scale: RadialScale::new(tpms, if field.axis.is_none() { 3. } else { 2. }),
        levels: DensityLevels::new(tpms.ratio(), BLEND_RATIO, tpms.gradient),
        z: z - 0.5 * layer_height,
        cos_angle: cos_angle as f64,
        sin_angle: sin_angle as f64,
    };
    let mut polylines =
        FieldRaster { size: bbox.size(), offs: bbox.min, get_scalar: |x: f64, y: f64| raster.get_scalar(x, y) }.polylines(SCALED_SPARSE_INFILL_RESOLUTION);

    // Loops narrower than two lines print as blobs.
    let min_loop_length = scale_(2. * PI * spacing) as Coord as f64;
    polylines.retain(|polyline| polyline.length() >= min_loop_length);
    polylines
}

/// AdaptiveInfillField.cpp:778-809 `make_adaptive_infill_shells`: the density and the area of each shell.
fn make_adaptive_infill_shells(field: &AdaptiveInfillField, expolygon: ExPolygon, z: f64, params: &FillParams) -> Vec<(f32, ExPolygons)> {
    let (surface_density, interior_density) = (params.density, params.adaptive_infill_interior_density);
    let levels = DensityLevels::new((interior_density / surface_density) as f64, SHELL_RATIO, params.adaptive_infill_gradient);
    if levels.count == 0 {
        return vec![(surface_density, vec![expolygon])];
    }
    let bbox = raster_box(get_extents(std::slice::from_ref(&expolygon)), AdaptiveLevelField::GSIZEF);
    let raster = AdaptiveLevelField {
        field,
        levels: &levels,
        rsize: scaled_coord_of_float(AdaptiveLevelField::RSIZEF),
        size: bbox.size(),
        offs: bbox.min,
        z,
    };

    // Each level takes the part deeper than the middle between it and the previous one.
    let mut shells = Vec::new();
    let mut remaining = vec![expolygon];
    for level in 0..levels.count {
        if remaining.is_empty() {
            break;
        }
        let deeper = raster.deeper_than((level as f64 + 0.5) as f32);
        let inner = intersection_ex(union_ex_polygons(&deeper).as_slice(), remaining.as_slice());
        shells.push(((surface_density as f64 * levels.scale(level)) as f32, diff_ex(remaining.as_slice(), inner.as_slice())));
        remaining = inner;
    }
    if !remaining.is_empty() {
        shells.push((interior_density, remaining));
    }
    shells
}

/// AdaptiveInfillField.cpp:811-822 `fill_adaptive_infill_shells`: every shell filled by the pattern at its own density. False
/// when the infill is not graded by shells.
pub fn fill_adaptive_infill_shells(
    this: &Fill,
    params: &FillParams,
    expolygon: &ExPolygon,
    polylines_out: &mut Polylines,
    fill_shell: fn(&Fill, &FillParams, ExPolygon, &mut Polylines),
) -> bool {
    let Some(field) = this.adaptive_infill_field.filter(|_| params.adaptive_infill_mode == AdaptiveInfillMode::SteppedShells) else { return false };
    let mut shell_params = params.clone();
    shell_params.adaptive_infill_mode = AdaptiveInfillMode::Disabled;
    for (density, expolygons) in make_adaptive_infill_shells(field, expolygon.clone(), this.base.z - 0.5 * params.layer_height, params) {
        shell_params.density = density;
        for part in offset_ex(expolygons.as_slice(), -(scale_(0.5 * this.base.spacing) as f32)) {
            fill_shell(this, &shell_params, part, polylines_out);
        }
    }
    true
}

/// `AdaptiveInfillFields`: the field of each mode the regions of an object fill with.
#[derive(Default)]
pub struct AdaptiveInfillFields(Vec<AdaptiveInfillField>);

impl AdaptiveInfillFields {
    /// Print.hpp:410 `const AdaptiveInfillField* adaptive_infill_field(AdaptiveInfillMode mode) const`
    pub fn of_object(object: &PrintObject, mode: AdaptiveInfillMode) -> Option<&AdaptiveInfillField> {
        let fields = object.engine_infill_fields.as_ref()?.downcast_ref::<Self>()?;
        fields.0.iter().find(|field| field.mode == mode)
    }
}

/// PrintObject.cpp:1274-1304 `AdaptiveInfillFields PrintObject::prepare_adaptive_infill_fields() const`
pub fn prepare_adaptive_infill_fields(this: &PrintObject) -> Result<Option<Arc<dyn Any + Send + Sync>>> {
    let mut modes = [false; AdaptiveInfillMode::NormalX as usize + 1];
    for region_id in 0..this.num_printing_regions() {
        let config = printing_region_config(this, region_id);
        let density = config.float("sparse_infill_density");
        if density > 0. && density < 100. && is_adaptive_infill_pattern(InfillPattern::from_int(config.int("sparse_infill_pattern"))) {
            modes[config.int("adaptive_infill_mode") as usize] = true;
        }
    }
    modes[AdaptiveInfillMode::Disabled as usize] = false;
    if !modes.contains(&true) || this.layers.is_empty() {
        return Ok(None);
    }

    let slices: Vec<Slice> =
        this.layers.iter().map(|layer| Slice { bottom_z: layer.bottom_z(), top_z: layer.print_z, expolygons: &layer.lslices }).collect();
    let mut bbox = BoundingBox::new();
    for slice in &slices {
        bbox.merge(&get_extents(slice.expolygons));
    }
    if !bbox.is_defined() {
        return Ok(None);
    }
    let mut fields = AdaptiveInfillFields::default();
    for mode in (0..modes.len()).filter(|&mode| modes[mode]) {
        // Without a field, the infill falls back to the regular pattern.
        let field = AdaptiveInfillField::new(&slices, &bbox, AdaptiveInfillMode::from_int(mode as i32), &|| throw_if_canceled(this))?;
        if !field.empty() {
            fields.0.push(field);
        }
    }
    Ok(Some(Arc::new(fields)))
}
