//! OrcaSlicer's `BeltBrim.cpp` and `.hpp`: the brim of a belt printer, which lies on the tilted belt over many layers.
//!
//! The belt is the plane `z = shear * u + floor_offset + z_shift` of the slicing coordinates, `u` = X or Y. A layer touches it
//! along a narrow strip at its leading edge, so the footprint of an object is spread over all its layers. Distances along `u` are
//! `1 / cos(tilt)` longer on the belt, so the brim is offset in a flattened space. The brim ahead of the part lies below the
//! object's first layer.

use crate::clipper_utils::{closing_ex, diff_ex, diff_pl, intersection, intersection_ex, intersection_pl, offset_ex, to_polygons, union_, union_ex};
use crate::print::{object_config, region_config, Print};
use crate::print_config::enums::{BeltRotationAxis, BrimType};
use crate::support::belt_floor_context::BeltFloorContext;
use libslic3r::clipper::{EndType, JoinType};
use libslic3r::clipper_utils::cpp::{OffsetEx, OffsetPolyline, UnionEx, DEFAULT_LINE_JOIN_TYPE, DEFAULT_LINE_MITER_LIMIT};
use libslic3r::config::ConfigEnum;
use libslic3r::extrusion_entity::{extrusion_entities_append_paths, ExtrusionRole};
use libslic3r::extrusion_entity_collection::ExtrusionEntityCollection;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::ex_polygon::get_extents;
use libslic3r::geometry::{polygons_reverse, BoundingBox, ExPolygon, ExPolygons, Point, Polygon, Polygons, Polyline, Polylines};
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{unscale, EPSILON};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::shortest_path::chain_polylines;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::fill_base::polygons_covered_by_spacing;
use libslic3r_snapmaker::libslic3r::scale_;
use std::sync::Arc;

/// The tilts, in degrees, within which the belt and not the bed is what the brim sticks to.
pub const BELT_BRIM_MIN_TILT_DEG: f64 = 1.;
pub const BELT_BRIM_MAX_TILT_DEG: f64 = 85.;

/// One brim-only layer printed before the first layer of the object.
#[derive(Clone, Default)]
pub struct BeltBrimBand {
    pub print_z: f64,
    /// The height of the layer; every path has its own, the clearance of its line over the belt.
    pub height: f64,
    /// The brim paths in the slicing frame of the object, untranslated.
    pub fills: ExtrusionEntityCollection,
    /// The footprint of those paths.
    pub areas: ExPolygons,
}

/// The members `m_belt_brim_*` of `PrintObject` (Print.hpp:694-699).
#[derive(Clone, Default)]
pub struct BeltBrim {
    pub by_layer: Vec<ExtrusionEntityCollection>,
    pub areas_by_layer: Vec<ExPolygons>,
    pub prologue: Vec<BeltBrimBand>,
}

/// The brim of the object that [`make_belt_brims`] left on it.
pub fn belt_brim(object: &PrintObject) -> Option<&BeltBrim> {
    object.engine_brim.as_ref()?.downcast_ref()
}

/// `PrintObject::belt_brim_prologue()`
pub fn belt_brim_prologue(object: &PrintObject) -> &[BeltBrimBand] {
    belt_brim(object).map_or(&[], |brim| &brim.prologue)
}

/// Print.cpp:858-869 `bool Print::has_tilted_belt() const`
pub fn has_tilted_belt(config: &DynamicPrintConfig) -> bool {
    if !config.boolean("belt_printer") {
        return false;
    }
    // A Z rotation leaves the belt flat, and without a rotation the machine is a flat bed.
    let axis = config.int("belt_slice_rotation");
    if axis != BeltRotationAxis::X as i32 && axis != BeltRotationAxis::Y as i32 {
        return false;
    }
    let tilt = config.float("belt_slice_rotation_angle").abs();
    (BELT_BRIM_MIN_TILT_DEG..=BELT_BRIM_MAX_TILT_DEG).contains(&tilt)
}

/// PrintObject.cpp:1369-1393 `bool PrintObject::has_belt_brim() const`
pub fn has_belt_brim(print_config: &DynamicPrintConfig, config: &DynamicPrintConfig) -> bool {
    if !has_tilted_belt(print_config) || config.boolean("belt_purge_tower_object") {
        return false;
    }
    let brim_type = config.int("brim_type");
    if brim_type == BrimType::BtNoBrim.to_int() {
        return false;
    }
    // An inner-only brim has none of the widths that widen the outer ring.
    let has_width = if brim_type == BrimType::BtInnerOnly.to_int() {
        config.float("brim_width") > 0.
    } else {
        ["brim_width", "leading_brim_length", "extra_brim_width"].iter().any(|key| config.float(key) > 0.)
    };
    has_width && config.int("raft_layers") <= 0
}

/// PrintObject.cpp:1395-1408 `unsigned int PrintObject::belt_brim_filament() const`: the lowest filament of an outer wall, from 1.
pub fn belt_brim_filament(object: &PrintObject) -> u32 {
    (0..object.num_printing_regions())
        .filter_map(|i| object.printing_region(i))
        .map(|region| region_config(region).int("outer_wall_filament_id"))
        .filter(|&filament| filament > 0)
        .min()
        .unwrap_or(1) as u32
}

/// BeltBrim.hpp:52-70 `struct BeltBrimFrame`
#[derive(Clone, Copy)]
pub struct BeltBrimFrame {
    /// tan(tilt). The sign selects which way is downhill.
    pub shear: f64,
    /// 0 = X, 1 = Y
    pub from_axis: usize,
}

impl BeltBrimFrame {
    /// 1 / cos(tilt): turns a projected distance along `from_axis` into the distance travelled across the belt.
    fn u_stretch(&self) -> f64 {
        self.shear.mul_add(self.shear, 1.).sqrt()
    }

    fn cos_tilt(&self) -> f64 {
        1. / self.u_stretch()
    }

    /// Downhill is where the belt is lower, printed earlier: the leading edge of the part.
    fn downhill_sign(&self) -> i64 {
        if self.shear > 0. { -1 } else { 1 }
    }

    fn along(&self, u: i64, across: i64) -> Point {
        if self.from_axis == 0 { Point::new(u, across) } else { Point::new(across, u) }
    }

    fn u(&self, p: Point) -> i64 {
        if self.from_axis == 0 { p.x } else { p.y }
    }

    /// BeltBrim.cpp:31-57 `belt_scale_u()`: scales the `from_axis` component, rounding to nearest.
    fn scale_u(&self, src: &[ExPolygon], factor: f64) -> ExPolygons {
        let scaled = |v: i64| (v as f64 * factor).round() as i64;
        let mut out = src.to_vec();
        for polygon in out.iter_mut().flat_map(|ex| std::iter::once(&mut ex.contour).chain(&mut ex.holes)) {
            for p in polygon.points_mut() {
                *p = if self.from_axis == 0 { Point::new(scaled(p.x), p.y) } else { Point::new(p.x, scaled(p.y)) };
            }
        }
        out
    }

    fn flatten(&self, src: &[ExPolygon]) -> ExPolygons {
        self.scale_u(src, self.u_stretch())
    }

    fn unflatten(&self, src: &[ExPolygon]) -> ExPolygons {
        self.scale_u(src, self.cos_tilt())
    }
}

fn union_ex_2(a: &[ExPolygon], b: &[ExPolygon]) -> ExPolygons {
    UnionEx::union_ex(a, (b, false))
}

/// BeltBrim.cpp:70-111 `sweep_ex()`: the region swept by sliding `src` along `t`: `src`, `src + t` and a parallelogram for each
/// edge of the contours and the holes.
fn sweep_ex(src: &[ExPolygon], t: Point) -> ExPolygons {
    if src.is_empty() || (t.x == 0 && t.y == 0) {
        return src.to_vec();
    }
    let mut quads: Polygons = Vec::new();
    for polygon in src.iter().flat_map(|ex| std::iter::once(&ex.contour).chain(&ex.holes)) {
        let points = polygon.points();
        for (i, &a) in points.iter().enumerate() {
            let b = points[(i + 1) % points.len()];
            if a == b {
                continue;
            }
            let mut quad = Polygon::from_points(vec![a, b, b + t, a + t]);
            // The non-zero fill rule counts a clockwise ring as -1.
            if quad.is_clockwise() {
                quad.reverse();
            }
            quads.push(quad);
        }
    }
    let shifted: ExPolygons = src.iter().map(|ex| ex.translated(t)).collect();
    UnionEx::union_ex(union_ex_2(src, &shifted).as_slice(), quads.as_slice())
}

/// The lengths of the brim, scaled and measured on the belt.
struct BrimWidths {
    brim_width: i64,
    object_gap: i64,
    leading: i64,
    lateral: i64,
}

/// BeltBrim.cpp:115-193 `belt_brim_region()`: the brim region of a flattened footprint.
fn belt_brim_region(footprint_flat: &[ExPolygon], has_outer: bool, has_inner: bool, widths: &BrimWidths, frame: &BeltBrimFrame) -> ExPolygons {
    if footprint_flat.is_empty() || (!has_outer && !has_inner) {
        return Vec::new();
    }
    let scaled_resolution = scale_(0.0125);
    let mut out: ExPolygons = Vec::new();
    if has_outer {
        // Offset the outer ring from the contours only, so a hole cannot punch through it.
        let contours: Polygons = footprint_flat.iter().map(|ex| ex.contour.clone()).collect();
        let inner = OffsetEx::offset_ex(contours.as_slice(), widths.object_gap as f32, JoinType::jtRound, scaled_resolution);
        // Close the interior before offsetting outwards: the space between two islands lies under the part.
        let envelope = if widths.brim_width > 0 { closing_ex(inner.as_slice(), widths.brim_width as f32) } else { inner };
        let mut base = envelope.clone();
        if widths.leading > 0 {
            // Sweep downhill from the gapped keep-out.
            base = union_ex_2(&base, &sweep_ex(&envelope, frame.along(frame.downhill_sign() * widths.leading, 0)));
        }
        if widths.lateral > 0 {
            // Across the belt, both ways.
            let t = frame.along(0, widths.lateral);
            let widened = union_ex_2(&sweep_ex(&base, t), &sweep_ex(&base, Point::new(-t.x, -t.y)));
            base = UnionEx::union_ex(base.as_slice(), to_polygons(&widened).as_slice());
        }
        let outer = OffsetEx::offset_ex(base.as_slice(), widths.brim_width as f32, JoinType::jtRound, scaled_resolution);
        out.extend(diff_ex(outer.as_slice(), envelope.as_slice()));
    }
    if has_inner {
        // Holes reversed so a negative offset grows inward.
        let mut holes: Polygons = footprint_flat.iter().flat_map(|ex| ex.holes.iter().cloned()).collect();
        polygons_reverse(&mut holes);
        if !holes.is_empty() {
            let hole_inner = offset_ex(holes.as_slice(), -((widths.brim_width + widths.object_gap) as f32));
            let hole_outer = offset_ex(holes.as_slice(), -(widths.object_gap as f32));
            out.extend(intersection_ex(diff_ex(hole_outer.as_slice(), hole_inner.as_slice()).as_slice(), holes.as_slice()));
        }
    }
    union_ex(out.as_slice())
}

/// BeltBrim.cpp:197-220 `belt_brim_line_positions()`: the points of the lattice `u_anchor + k * pitch_u` in `[u_lo, u_hi)`.
fn belt_brim_line_positions(u_lo: i64, u_hi: i64, pitch_u: i64, u_anchor: i64) -> Vec<i64> {
    if pitch_u <= 0 || u_hi <= u_lo {
        return Vec::new();
    }
    let mut k = ((u_lo - u_anchor) as f64 / pitch_u as f64).floor() as i64 - 1;
    while u_anchor + k * pitch_u < u_lo {
        k += 1;
    }
    (k..).map(|k| u_anchor + k * pitch_u).take_while(|&u| u < u_hi).collect()
}

/// BeltBrim.cpp:228-251 `band_box()`: a band of the belt as a box within `bounds`; `None` when it is empty.
fn band_box(bounds: &BoundingBox, frame: &BeltBrimFrame, u_lo: f64, u_hi: f64) -> Option<Polygon> {
    let lo = (scale_(u_lo) as i64).max(frame.u(bounds.min));
    let hi = (scale_(u_hi) as i64).min(frame.u(bounds.max));
    if hi <= lo {
        return None;
    }
    let (min, max) = (bounds.min, bounds.max);
    let points = if frame.from_axis == 0 {
        [(lo, min.y), (hi, min.y), (hi, max.y), (lo, max.y)]
    } else {
        [(min.x, lo), (max.x, lo), (max.x, hi), (min.x, hi)]
    };
    Some(Polygon::from_points(points.map(|(x, y)| Point::new(x, y)).to_vec()))
}

/// BeltBrim.cpp:253-265 `belt_brim_clip_leading_edge()`: the part of a brim region at or downhill of `u_cut`.
fn belt_brim_clip_leading_edge(region: &[ExPolygon], frame: &BeltBrimFrame, u_cut: f64) -> ExPolygons {
    if region.is_empty() {
        return Vec::new();
    }
    let mut keep_bb = get_extents(region);
    keep_bb.offset(scale_(1.));
    let keep = if frame.downhill_sign() < 0 {
        band_box(&keep_bb, frame, unscale(frame.u(keep_bb.min)), u_cut)
    } else {
        band_box(&keep_bb, frame, u_cut, unscale(frame.u(keep_bb.max)))
    };
    keep.map_or_else(Vec::new, |keep| intersection_ex(region, [keep].as_slice()))
}

/// BeltBrim.cpp:268-277 `struct BeltBrimContext`
struct BeltBrimContext {
    ctx: BeltFloorContext,
    frame: BeltBrimFrame,
    region: ExPolygons,
    region_bbox: BoundingBox,
    brim_flow: Flow,
    pitch_u: i64,
    u_anchor: i64,
    /// mm
    in_plane_pitch: f64,
}

impl BeltBrimContext {
    /// The band of the belt between the bottom and the top of a layer.
    fn band(&self, print_z: f64, height: f64) -> (f64, f64) {
        band_of(&self.ctx, print_z, height)
    }

    /// BeltBrim.cpp:282-396 `belt_brim_band_paths()`: the brim lines across the belt of the band `[print_z - height, print_z]`.
    /// `wall_inset` is how far the centreline of the outer wall of the layer lies inside where its slice met the belt, mm.
    fn band_paths(&self, print_z: f64, height: f64, wall_inset: f64, obstacles: &[Polygon]) -> Result<(ExtrusionEntityCollection, ExPolygons), String> {
        let mut out = ExtrusionEntityCollection::default();
        let mut areas_out: ExPolygons = Vec::new();
        let (u_lo, u_hi) = self.band(print_z, height);
        // How wide this band is on the belt.
        let band_in_plane = (u_hi - u_lo) * self.frame.u_stretch();
        // Clearance of the object's own outer wall where it rests on the belt: brim and object are laid at the same height.
        let wall_clearance = 0.5f64.mul_add(height, wall_inset * self.frame.shear.abs()).max(0.1 * height);

        // 0: derived for each line from its own place.
        let mut uniform_clearance = 0.;
        let mut line_pitch = self.in_plane_pitch;
        let us = if band_in_plane <= 1.5f64.mul_add(self.in_plane_pitch, EPSILON) {
            // Steep belt: one line fits, at the clearance of the outer wall, with its flow matched to the pitch of the bands.
            uniform_clearance = wall_clearance;
            line_pitch = band_in_plane;
            vec![scale_(self.ctx.cutoff_u(print_z - wall_clearance)) as i64]
        } else {
            // Shallow belt: several lines on the nominal lattice.
            belt_brim_line_positions(scale_(u_lo) as i64, scale_(u_hi) as i64, self.pitch_u, self.u_anchor)
        };
        let region_polys = to_polygons(&self.region);
        // Overshoot the region so the clip decides the ends of a line.
        let margin = scale_(EPSILON) as i64 + 1;
        let mut u_prev: Option<i64> = None;
        for mut u in us {
            let mut clearance = uniform_clearance;
            if clearance <= 0. {
                clearance = (print_z - self.ctx.floor_print_z(self.frame.along(u, 0))).min(height);
                if clearance < wall_clearance {
                    clearance = wall_clearance;
                    u = scale_(self.ctx.cutoff_u(print_z - clearance)) as i64;
                }
            }
            // A line moved uphill can land almost on its neighbour.
            if u_prev.is_some_and(|prev| (u - prev).abs() < self.pitch_u / 2) {
                continue;
            }
            u_prev = Some(u);

            let across = |p: Point| if self.frame.from_axis == 0 { p.y } else { p.x };
            let line = Polyline::from_points(vec![
                self.frame.along(u, across(self.region_bbox.min) - margin),
                self.frame.along(u, across(self.region_bbox.max) + margin),
            ]);
            let mut pieces: Polylines = intersection_pl([line].as_slice(), region_polys.as_slice());
            if !obstacles.is_empty() {
                pieces = diff_pl(pieces.as_slice(), obstacles);
            }
            if pieces.is_empty() {
                continue;
            }
            // A bead as tall as the clearance and line_pitch apart from the next fills one pitch x clearance cell of the sheet.
            let height_f = clearance as f32;
            let width = Flow::rounded_rectangle_extrusion_width_from_spacing(f64::from(line_pitch as f32), f64::from(height_f)) as f32;
            let flow = Flow::new(f64::from(width), f64::from(height_f), self.brim_flow.nozzle_diameter()).map_err(|e| e.to_string())?;
            let covered = pieces.as_slice().offset(0.5f32 * flow.scaled_width() as f32, DEFAULT_LINE_JOIN_TYPE, DEFAULT_LINE_MITER_LIMIT, EndType::etOpenButt);
            areas_out.extend(covered.into_iter().map(ExPolygon::new));
            extrusion_entities_append_paths(
                &mut out.entities,
                chain_polylines(pieces, None),
                ExtrusionRole::Brim,
                flow.mm3_per_mm().map_err(|e| e.to_string())?,
                flow.width() as f32,
                clearance as f32,
            );
        }
        Ok((out, areas_out))
    }
}

fn band_of(ctx: &BeltFloorContext, print_z: f64, height: f64) -> (f64, f64) {
    let u_lo = ctx.cutoff_u(print_z - height);
    let u_hi = ctx.cutoff_u(print_z);
    if u_lo > u_hi { (u_hi, u_lo) } else { (u_lo, u_hi) }
}

/// Print.hpp `get_layer_at_printz(coordf_t print_z, coordf_t epsilon)`: the first layer from `print_z - epsilon`, within `epsilon`.
fn layer_at_printz(layers: &[Layer], print_z: f64, epsilon: f64) -> Option<&Layer> {
    let limit = print_z - epsilon;
    layers.get(layers.partition_point(|layer| layer.print_z < limit)).filter(|layer| layer.print_z <= print_z + epsilon)
}

/// BeltBrim.cpp:398-457 `belt_brim_obstacles()`: what is extruded at `print_z` that the brim keeps clear of, in the frame of the
/// object `idx`: the slices of every object, and the supports of this one.
fn belt_brim_obstacles(print: &Print<'_>, idx: usize, region_bbox: &BoundingBox, print_z: f64, tol: f64) -> Result<Polygons, String> {
    let shift_self = print.instances_of(idx).first().map_or(Point::new(0, 0), |instance| instance.shift);
    let mut out: Polygons = Vec::new();
    for (k, object) in print.objects().iter().enumerate() {
        let layer = layer_at_printz(&object.layers, print_z, tol);
        for instance in print.instances_of(k) {
            let delta = instance.shift - shift_self;
            if let Some(layer) = layer {
                let mut bbox = get_extents(layer.lslices.as_slice());
                bbox.translate(delta);
                if bbox.overlap(region_bbox) {
                    out.extend(to_polygons(&layer.lslices).iter().map(|p| p.translated(delta)));
                }
            }
            if k != idx {
                continue;
            }
            if let Some(fills) = layer_at_printz(&object.support_layers, print_z, tol).and_then(|layer| layer.support_fills.as_ref()) {
                let covered = polygons_covered_by_spacing(&fills.entities, 0.).map_err(|e| e.to_string())?;
                out.extend(covered.iter().map(|p| p.translated(delta)));
            }
        }
    }
    Ok(if out.len() < 2 { out } else { union_(out.as_slice()) })
}

/// The belt brims of all objects of the print, which run once every support is made (Print.cpp:3614-3617).
pub fn make_belt_brims(print: &Print<'_>) -> Result<Vec<Option<Arc<BeltBrim>>>, String> {
    (0..print.objects().len()).map(|idx| Ok(make_belt_brim(print, idx)?.map(Arc::new))).collect()
}

/// BeltBrim.cpp:459-692 `void make_belt_brim(PrintObject &object)`
fn make_belt_brim(print: &Print<'_>, idx: usize) -> Result<Option<BeltBrim>, String> {
    let object = &print.objects()[idx];
    let cfg = object_config(object);
    if !has_belt_brim(print.config(), cfg) || object.layers.is_empty() {
        return Ok(None);
    }
    let Some(ctx) = BeltFloorContext::new(object.slicing_parameters(), print.config()) else { return Ok(None) };
    let frame = BeltBrimFrame { shear: ctx.shear_factor, from_axis: ctx.from_axis };
    let nlayers = object.layers.len();

    // 1. Belt footprint: the slice of each layer in that layer's contact band.
    let mut footprint_acc: ExPolygons = Vec::new();
    let mut first_contact: Option<&Layer> = None;
    // For each layer, the width of the narrowest outer wall on the belt; 0 where the layer does not rest on it.
    let mut contact_wall_width = vec![0f64; nlayers];
    for (layer, wall_width) in object.layers.iter().zip(&mut contact_wall_width) {
        if layer.lslices.is_empty() {
            continue;
        }
        let (u_lo, u_hi) = band_of(&ctx, layer.print_z, layer.height);
        let mut bb = get_extents(layer.lslices.as_slice());
        bb.offset(scale_(1.));
        let Some(band) = band_box(&bb, &frame, u_lo, u_hi) else { continue };
        let band = [band];
        let contact = intersection_ex(layer.lslices.as_slice(), band.as_slice());
        if contact.is_empty() {
            continue;
        }
        first_contact = first_contact.or(Some(layer));
        footprint_acc.extend(contact);
        for layerm in layer.regions() {
            let slices: Polygons = layerm.slices.surfaces.iter().flat_map(|s| to_polygons(std::slice::from_ref(&s.expolygon))).collect();
            if !slices.is_empty() && !intersection(slices.as_slice(), band.as_slice()).is_empty() {
                let width = crate::layer_region::flow(layerm, FlowRole::ExternalPerimeter, layer.height).map_err(|e| e.to_string())?.width();
                *wall_width = if *wall_width > 0. { wall_width.min(width) } else { width };
            }
        }
    }
    let footprint = union_ex(footprint_acc.as_slice());
    if footprint.is_empty() {
        return Ok(None);
    }

    // 2. Brim region, offset in the flattened metric.
    let brim_flow = crate::print::brim_flow(print.config(), region_config(print.get_print_region(0)), object_config(&print.objects()[0])).map_err(|e| e.to_string())?;
    let flow_w = brim_flow.scaled_spacing() as f64 * libslic3r::libslic3r::scaling_factor();
    let widths = BrimWidths {
        // An even number of lines, as the plate brim has.
        brim_width: scale_((cfg.float("brim_width") / flow_w / 2.).floor() * flow_w * 2.) as i64,
        leading: scale_(cfg.float("leading_brim_length")) as i64,
        lateral: scale_(cfg.float("extra_brim_width")) as i64,
        object_gap: scale_(cfg.float("brim_object_gap")) as i64,
    };
    // Auto, Mouse ear, Painted and Leading edge only are outer brims on a belt.
    let brim_type = cfg.int("brim_type");
    let has_outer = brim_type != BrimType::BtNoBrim.to_int() && brim_type != BrimType::BtInnerOnly.to_int();
    let has_inner = brim_type == BrimType::BtInnerOnly.to_int() || brim_type == BrimType::BtOuterAndInner.to_int();
    let mut region = frame.unflatten(&belt_brim_region(&frame.flatten(&footprint), has_outer, has_inner, &widths, &frame));
    if let Some(first_contact) = first_contact.filter(|_| brim_type == BrimType::BtLeadingEdgeOnly.to_int()) {
        // The cut is the uphill edge of the first contact's band.
        region = belt_brim_clip_leading_edge(&region, &frame, ctx.cutoff_u(first_contact.print_z));
    }
    if region.is_empty() {
        return Ok(None);
    }

    // 3. Line lattice, anchored at the leading-most edge of the footprint.
    let low_side = frame.shear > 0.;
    let leading_edge = |bbox: &BoundingBox| frame.u(if low_side { bbox.min } else { bbox.max });
    let pitch_u = ((brim_flow.scaled_spacing() as f64 * frame.cos_tilt()) as i64).max(1);
    let region_bbox = get_extents(region.as_slice());
    let bc = BeltBrimContext {
        ctx,
        frame,
        region,
        region_bbox,
        brim_flow,
        pitch_u,
        u_anchor: leading_edge(&get_extents(footprint.as_slice())),
        in_plane_pitch: unscale(pitch_u) * frame.u_stretch(),
    };

    // How far each layer's outer wall lies inside where its slice met the belt: half its width, less the XY contour compensation.
    // A layer that does not rest on the belt takes the wall of the last one before it that does.
    let painted = print.config().floats("filament_diameter").len() > 1 && object.is_mm_painted();
    let contour_compensation = if painted { 0. } else { cfg.float("xy_contour_compensation") };
    let mut width = contact_wall_width.iter().copied().find(|&w| w > 0.).unwrap_or(0.);
    let wall_insets: Vec<f64> = contact_wall_width
        .iter()
        .map(|&w| {
            if w > 0. {
                width = w;
            }
            0.5f64.mul_add(width, -contour_compensation)
        })
        .collect();

    // 4. Bands coincident with an object layer.
    let mut brim = BeltBrim::default();
    for (layer, &wall_inset) in object.layers.iter().zip(&wall_insets) {
        let obstacles = belt_brim_obstacles(print, idx, &bc.region_bbox, layer.print_z, 0.5 * layer.height)?;
        let (fills, areas) = bc.band_paths(layer.print_z, layer.height, wall_inset, &obstacles)?;
        brim.by_layer.push(fills);
        brim.areas_by_layer.push(areas);
    }

    // 5. Apron prologue: the part of the region downhill of the object's first layer.
    let first = &object.layers[0];
    let h = first.height;
    let u_lead = unscale(leading_edge(&bc.region_bbox));
    // print_z at which the belt crosses the region's leading edge.
    let z_lead = bc.ctx.shear_factor.mul_add(u_lead, bc.ctx.floor_offset) + bc.ctx.z_shift;
    if h > EPSILON {
        let mut z = first.print_z - h;
        while z > z_lead - h {
            let obstacles = belt_brim_obstacles(print, idx, &bc.region_bbox, z, 0.5 * h)?;
            let (fills, areas) = bc.band_paths(z, h, wall_insets[0], &obstacles)?;
            if !fills.entities.is_empty() {
                brim.prologue.push(BeltBrimBand { print_z: z, height: h, fills, areas });
            }
            z -= h;
        }
    }
    // Lowest Z first, in print order.
    brim.prologue.reverse();
    Ok(Some(brim))
}
