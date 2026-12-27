//! Faithful 1:1 port of BambuStudio `src/libslic3r/Fill/Fill.cpp`.
//!
//! This file mirrors the C++ source line-by-line (snake_case). With the
//! config hierarchy wired (`layer.object().print().config()`,
//! `layer_region.region().config()`, `LayerRegion::flow/bridging_flow`),
//! `group_fills` (Fill.cpp:166-549) and `Layer::set_outlook_range`
//! (Fill.cpp:571-586) are ported here. Since R926 `group_fills` is what the
//! live `Layer::make_fills` and `Layer::generate_sparse_infill_polylines_for_anchoring`
//! of `layer.rs` take their list from (`group_fills_for_consumers`, gate
//! FILL_GROUP_PIN, on unless `FILL_GROUP_PIN=0`). The remaining `Layer::*` methods
//! (`make_fills`, `make_ironing`) and the debug `export_group_fills_to_svg` are
//! not ported in this file — see the notes at the bottom of it.
//!
//! C++ source: src/libslic3r/Fill/Fill.cpp
//! C++ header: src/libslic3r/Fill/Fill.hpp
//!
//! FIDELITY-NOTE(F1): geo-clipper approximation vs C++ ClipperLib. Every
//! boolean/offset primitive used below (`offset_expolygon`, `expand_polygons`,
//! `opening_polygons_2`, `diff_polygons`, `diff_ex_polygons_polygons`,
//! `union`, `union_ex`, `union_safety_offset_ex`,
//! `union_safety_offset_ex_expolygons`, `intersection_ex_*`,
//! `clip_clipper_polygons_with_subject_bbox_expolygons`) is routed through
//! `clipper_utils`, which runs the `geo` crate (geo-clipper, fixed scale
//! 1000) rather than ClipperLib at `coord_t` integer precision. The faithful
//! Clipper2 FFI in `clipper2_utils.rs` is unused by these primitives. This is
//! a CROSS-CUTTING approximation — not re-routed per call site here.
//! FIDELITY-NOTE(F2): crate-wide `Coord = i64` vs C++ `coord_t = int32_t`
//! (libslic3r.h:40). The integer coordinate math below (`scaled_spacing`,
//! `distance_between_surfaces`, `scale(...)`) keeps i64 width; no per-file
//! narrowing is attempted.

use crate::clipper_utils::{
    clip_clipper_polygons_with_subject_bbox_expolygons, diff_ex_polygons_polygons, diff_polygons,
    expand_polygons, intersection_ex_expolygons_polygons, intersection_ex_polygons_polygons,
    offset_expolygon, opening_polygons_2, union_ex, union_safety_offset_ex,
    union_safety_offset_ex_expolygons, ApplySafetyOffset, OffsetJoinType,
};
use crate::extrusion_entity::ExtrusionRole;
use crate::fill::LockRegionParam;
use crate::flow::{Flow, FlowRole};
use crate::geometry::{
    deg2rad, get_extents, get_extents_expoly, get_extents_polygons, to_polygons, ExPolygon,
    Polygon,
};
use crate::layer::{Layer, LayerRegion};
use crate::libslic3r::{scale, EPSILON, scaled_epsilon};
use crate::print_config::{ConformalPole, ConformalStagger, InfillPattern};

pub mod make_fills;
use crate::surface::SurfaceType;
use crate::Coord;

// Fill.cpp:19
// #define NARROW_INFILL_AREA_THRESHOLD 3
pub const NARROW_INFILL_AREA_THRESHOLD: f64 = 3.0;

// Fill.cpp:23
// struct SurfaceFillParams
#[derive(Debug, Clone)]
pub struct SurfaceFillParams {
    // Fill.cpp:25-26
    // Zero based extruder ID.
    pub extruder: u32,
    // Fill.cpp:27-28
    // Infill pattern, adjusted for the density etc.
    pub pattern: InfillPattern,
    // Fill.cpp:29-30
    // for locked zag
    pub skin_pattern: InfillPattern,
    // Fill.cpp:31
    pub skeleton_pattern: InfillPattern,

    // Fill.cpp:33-35
    // FillBase
    // in unscaled coordinates
    pub spacing: f64,
    // Fill.cpp:36-37
    // infill / perimeter overlap, in unscaled coordinates
    pub overlap: f64,
    // Fill.cpp:38-39
    // Angle as provided by the region config, in radians.
    pub angle: f32,
    // Fill.cpp:40-41
    // Is bridging used for this fill? Bridging parameters may be used even if this->flow.bridge() is not set.
    pub bridge: bool,
    // Fill.cpp:42-43
    // Non-negative for a bridge.
    pub bridge_angle: f32,

    // Fill.cpp:45-46
    // FillParams
    pub density: f32,
    // Fill.cpp:47
    pub multiline: i32,
    // Fill.cpp:48-49
    // travel into wall length, ratio to line width
    pub monotonic_travel_into_wall: f32,
    // Fill.cpp:50-51
    // Don't adjust spacing to fill the space evenly.
    //    bool        	dont_adjust = false;
    // Fill.cpp:52-55
    // Length of the infill anchor along the perimeter line.
    // 1000mm is roughly the maximum length line that fits into a 32bit coord_t.
    pub anchor_length: f32,
    pub anchor_length_max: f32,
    // Fill.cpp:56-59
    // BBS
    // width, height of extrusion, nozzle diameter, is bridge
    // For the output, for fill generator.
    pub flow: Flow,

    // Fill.cpp:61-62
    // For the output
    pub extrusion_role: ExtrusionRole,

    // Fill.cpp:64
    // Various print settings?

    // Fill.cpp:66-67
    // Index of this entry in a linear vector.
    pub idx: usize,
    // Fill.cpp:68-71
    // infill speed settings
    pub sparse_infill_speed: f32,
    pub top_surface_speed: f32,
    pub solid_infill_speed: f32,
    pub bridge_speed: f32,
    pub initial_layer_flow_ratio: f32,
    // Fill.cpp:72
    pub infill_shift_step: f32, // param for cross zag
    // Fill.cpp:73
    pub infill_rotate_step: f32, // param for zig zag to get cross texture
    // Fill.cpp:74
    pub symmetric_infill_y_axis: bool,
    // Fill.cpp:77-83 (7aff212)
    pub conformal_infill: bool,
    pub conformal_stagger: ConformalStagger,
    pub conformal_link_keep_layers: i32,
    pub conformal_link_flip_layers: i32,
    pub conformal_pole: ConformalPole,
    pub conformal_ray_count: i32,
    pub conformal_hub_radius: f32,

    // Fill.cpp:76-78
    // Params for 2Dlattice infill angles
    pub lattice_angle_1: f32,
    pub lattice_angle_2: f32,
}

impl Default for SurfaceFillParams {
    // Mirrors the C++ in-class member initializers (Fill.cpp:25-78).
    fn default() -> Self {
        Self {
            extruder: 0,
            // InfillPattern(0) == ipConcentric (PrintConfig.hpp:77). Spelled
            // explicitly: the Rust enum's #[default] is Grid (struct-default
            // convenience), not the C++ zero value.
            pattern: InfillPattern::Concentric,
            skin_pattern: InfillPattern::Concentric,
            skeleton_pattern: InfillPattern::Concentric,
            spacing: 0.,
            overlap: 0.,
            angle: 0.,
            // C++: bool bridge; (uninitialized, but only set before use in group_fills)
            bridge: false,
            bridge_angle: 0.,
            density: 0.,
            multiline: 1,
            monotonic_travel_into_wall: 0.,
            anchor_length: 1000.,
            anchor_length_max: 1000.,
            flow: Flow::zero(),
            extrusion_role: ExtrusionRole::None,
            idx: 0,
            sparse_infill_speed: 0.,
            top_surface_speed: 0.,
            solid_infill_speed: 0.,
            bridge_speed: 0.,
            initial_layer_flow_ratio: 1.,
            infill_shift_step: 0.,
            infill_rotate_step: 0.,
            symmetric_infill_y_axis: false,
            conformal_infill: false,
            conformal_stagger: ConformalStagger::None,
            conformal_link_keep_layers: 1,
            conformal_link_flip_layers: 0,
            conformal_pole: ConformalPole::Layer,
            conformal_ray_count: 0,
            conformal_hub_radius: 0.,
            lattice_angle_1: -45.0,
            lattice_angle_2: 45.0,
        }
    }
}

impl SurfaceFillParams {
    // Fill.cpp:80-114
    // bool operator<(const SurfaceFillParams &rhs) const
    //
    // The C++ macros expand to: for each KEY, if this->KEY < rhs.KEY return
    // true; if this->KEY > rhs.KEY return false. We translate the strict
    // weak ordering directly into an Ordering chain.
    pub fn lt(&self, rhs: &SurfaceFillParams) -> bool {
        use std::cmp::Ordering;

        // Fill.cpp:84-86
        // Sort first by decreasing bridging angle, so that the bridges are processed with priority when trimming one layer by the other.
        if self.bridge_angle > rhs.bridge_angle {
            return true;
        }
        if self.bridge_angle < rhs.bridge_angle {
            return false;
        }

        // Each comparator step: Less => true, Greater => false, Equal => fall through.
        macro_rules! return_compare_non_equal {
            ($a:expr, $b:expr) => {{
                let a = $a;
                let b = $b;
                if a < b {
                    return true;
                }
                if a > b {
                    return false;
                }
            }};
        }
        macro_rules! return_compare_non_equal_ord {
            ($a:expr, $b:expr) => {{
                match $a.cmp(&$b) {
                    Ordering::Less => return true,
                    Ordering::Greater => return false,
                    Ordering::Equal => {}
                }
            }};
        }

        // Fill.cpp:88
        return_compare_non_equal!(self.extruder, rhs.extruder);
        // Fill.cpp:89  RETURN_COMPARE_NON_EQUAL_TYPED(unsigned, pattern);
        return_compare_non_equal!(self.pattern as u32, rhs.pattern as u32);
        // Fill.cpp:90
        return_compare_non_equal!(self.spacing, rhs.spacing);
        // Fill.cpp:91
        return_compare_non_equal!(self.overlap, rhs.overlap);
        // Fill.cpp:92
        return_compare_non_equal!(self.angle, rhs.angle);
        // Fill.cpp:93
        return_compare_non_equal!(self.density, rhs.density);
        // Fill.cpp:94
        return_compare_non_equal_ord!(self.multiline, rhs.multiline);
        // Fill.cpp:95  RETURN_COMPARE_NON_EQUAL_TYPED(unsigned, dont_adjust); (commented out)
        // Fill.cpp:96
        return_compare_non_equal!(self.anchor_length, rhs.anchor_length);
        // Fill.cpp:97
        return_compare_non_equal!(self.anchor_length_max, rhs.anchor_length_max);
        // Fill.cpp:98
        return_compare_non_equal!(self.flow.width(), rhs.flow.width());
        // Fill.cpp:99
        return_compare_non_equal!(self.flow.height(), rhs.flow.height());
        // Fill.cpp:100
        return_compare_non_equal!(self.flow.nozzle_diameter(), rhs.flow.nozzle_diameter());
        // Fill.cpp:101  RETURN_COMPARE_NON_EQUAL_TYPED(unsigned, bridge);
        return_compare_non_equal!(self.bridge as u32, rhs.bridge as u32);
        // Fill.cpp:102  RETURN_COMPARE_NON_EQUAL_TYPED(unsigned, extrusion_role);
        return_compare_non_equal!(self.extrusion_role as u32, rhs.extrusion_role as u32);
        // Fill.cpp:112 (7aff212)
        return_compare_non_equal!(self.initial_layer_flow_ratio, rhs.initial_layer_flow_ratio);
        // Fill.cpp:103
        return_compare_non_equal!(self.sparse_infill_speed, rhs.sparse_infill_speed);
        // Fill.cpp:104
        return_compare_non_equal!(self.top_surface_speed, rhs.top_surface_speed);
        // Fill.cpp:105
        return_compare_non_equal!(self.solid_infill_speed, rhs.solid_infill_speed);
        // Fill.cpp:116 (7aff212)
        return_compare_non_equal!(self.bridge_speed, rhs.bridge_speed);
        // Fill.cpp:106
        return_compare_non_equal!(self.infill_shift_step, rhs.infill_shift_step);
        // Fill.cpp:107
        return_compare_non_equal!(self.infill_rotate_step, rhs.infill_rotate_step);
        // Fill.cpp:108
        return_compare_non_equal!(
            self.symmetric_infill_y_axis as u32,
            rhs.symmetric_infill_y_axis as u32
        );
        // Fill.cpp:120-126 (7aff212)
        return_compare_non_equal!(self.conformal_infill as u32, rhs.conformal_infill as u32);
        return_compare_non_equal!(self.conformal_stagger as u32, rhs.conformal_stagger as u32);
        return_compare_non_equal!(self.conformal_link_keep_layers, rhs.conformal_link_keep_layers);
        return_compare_non_equal!(self.conformal_link_flip_layers, rhs.conformal_link_flip_layers);
        return_compare_non_equal!(self.conformal_pole as u32, rhs.conformal_pole as u32);
        return_compare_non_equal!(self.conformal_ray_count, rhs.conformal_ray_count);
        return_compare_non_equal!(self.conformal_hub_radius, rhs.conformal_hub_radius);
        // Fill.cpp:109
        return_compare_non_equal!(self.lattice_angle_1, rhs.lattice_angle_1);
        // Fill.cpp:110
        return_compare_non_equal!(self.lattice_angle_2, rhs.lattice_angle_2);
        // Fill.cpp:111  RETURN_COMPARE_NON_EQUAL_TYPED(unsigned, skin_pattern);
        return_compare_non_equal!(self.skin_pattern as u32, rhs.skin_pattern as u32);
        // Fill.cpp:112  RETURN_COMPARE_NON_EQUAL_TYPED(unsigned, skeleton_pattern);
        return_compare_non_equal!(self.skeleton_pattern as u32, rhs.skeleton_pattern as u32);
        // Fill.cpp:113
        false
    }
}

// Fill.cpp:116-141
// bool operator==(const SurfaceFillParams &rhs) const
impl PartialEq for SurfaceFillParams {
    fn eq(&self, rhs: &Self) -> bool {
        // Fill.cpp:117-140
        self.extruder == rhs.extruder
            && self.pattern == rhs.pattern
            && self.spacing == rhs.spacing
            && self.overlap == rhs.overlap
            && self.angle == rhs.angle
            && self.bridge == rhs.bridge
            // this->bridge_angle == rhs.bridge_angle (commented out in C++)
            && self.density == rhs.density
            && self.multiline == rhs.multiline
            // this->dont_adjust == rhs.dont_adjust (commented out in C++)
            && self.anchor_length == rhs.anchor_length
            && self.anchor_length_max == rhs.anchor_length_max
            && self.flow == rhs.flow
            && self.extrusion_role == rhs.extrusion_role
            && self.initial_layer_flow_ratio == rhs.initial_layer_flow_ratio
            && self.sparse_infill_speed == rhs.sparse_infill_speed
            && self.top_surface_speed == rhs.top_surface_speed
            && self.solid_infill_speed == rhs.solid_infill_speed
            && self.bridge_speed == rhs.bridge_speed
            && self.infill_shift_step == rhs.infill_shift_step
            && self.infill_rotate_step == rhs.infill_rotate_step
            && self.symmetric_infill_y_axis == rhs.symmetric_infill_y_axis
            && self.conformal_infill == rhs.conformal_infill
            && self.conformal_stagger == rhs.conformal_stagger
            && self.conformal_link_keep_layers == rhs.conformal_link_keep_layers
            && self.conformal_link_flip_layers == rhs.conformal_link_flip_layers
            && self.conformal_pole == rhs.conformal_pole
            && self.conformal_ray_count == rhs.conformal_ray_count
            && self.conformal_hub_radius == rhs.conformal_hub_radius
            && self.lattice_angle_1 == rhs.lattice_angle_1
            && self.lattice_angle_2 == rhs.lattice_angle_2
            && self.skin_pattern == rhs.skin_pattern
            && self.skeleton_pattern == rhs.skeleton_pattern
    }
}

// Fill.cpp:144-154
// struct SurfaceFill
#[derive(Debug, Clone)]
pub struct SurfaceFill {
    // Fill.cpp:147
    pub region_id: usize,
    // Fill.cpp:148
    pub surface: crate::surface::Surface,
    // Fill.cpp:149
    pub expolygons: Vec<ExPolygon>,
    // Fill.cpp:150
    pub params: SurfaceFillParams,
    // Fill.cpp:151-152
    // BBS
    pub region_id_group: Vec<usize>,
    // Fill.cpp:153
    pub no_overlap_expolygons: Vec<ExPolygon>,
}

impl SurfaceFill {
    // Fill.cpp:145
    // SurfaceFill(const SurfaceFillParams& params) : region_id(size_t(-1)), surface(stCount, ExPolygon()), params(params) {}
    pub fn new(params: SurfaceFillParams) -> Self {
        Self {
            region_id: usize::MAX, // size_t(-1)
            // surface(stCount, ExPolygon())
            // DIVERGENCE: the crate SurfaceType enum has no `stCount` sentinel
            // (only SurfaceType::COUNT as a usize constant). The surface is a
            // placeholder always overwritten in group_fills (Fill.cpp:343)
            // before use, so the default-constructed Surface is equivalent.
            surface: crate::surface::Surface::default(),
            expolygons: Vec::new(),
            params,
            region_id_group: Vec::new(),
            no_overlap_expolygons: Vec::new(),
        }
    }
}

// Fill.cpp:156-164
// BBS: used to judge whether the internal solid infill area is narrow
// static bool is_narrow_infill_area(const ExPolygon& expolygon)
pub fn is_narrow_infill_area(expolygon: &ExPolygon) -> bool {
    // A shortcut by the bounding box (R732: a box that does not survive the inset means a shape that does
    // not either) is not what Fill.cpp does, and it is wrong for a contour that runs back over itself: a
    // strip with a spike of no width keeps the spike's reversed loop in ClipperLib's offset, grown by the
    // delta, so `offset_ex` is not empty there and the strip is not narrow. Off unless
    // NARROW_BBOX_EARLYOUT=1, which gives the earlier result.
    if crate::opt_in_gate("NARROW_BBOX_EARLYOUT") {
        let bb = expolygon.contour.bounding_box();
        let min_side = std::cmp::min(bb.max.x - bb.min.x, bb.max.y - bb.min.y);
        if (min_side as f64) < 2.0 * NARROW_INFILL_AREA_THRESHOLD * crate::units_per_mm() {
            return true;
        }
    }

    // Fill.cpp:159
    // ExPolygons offsets = offset_ex(expolygon, -scale_(NARROW_INFILL_AREA_THRESHOLD));
    // C++ passes the delta in scaled units; this crate's offset helpers take
    // millimeters (the geo backend unscales the coordinates), so the
    // -scale_() wrapper drops out.
    // R740: native is `offset_ex(...)` — real ClipperLib at coord_t — so the geo
    // backend is the deviation here (the R737 pattern). It is also the whole
    // cost: a NARROWCENSUS of all 1,094 calls found only 8 above 1 ms, and ONE
    // 5,628-vertex expolygon taking **359.5 ms — 89% of the function's 402 ms
    // and 22% of the entire slice** — to produce a single boolean (its -3 mm
    // inset is empty, so the answer is `true`).
    //
    // Units: the geo helpers UNSCALE (`expolygon_to_geo` maps every point
    // through `unscale`), so geo's delta is in mm; `offset_expolygons_clib`
    // (via `shrink_clib`) also takes mm. The delta is unchanged by this swap —
    // only the backend and its coordinate grid change.
    let offsets = if crate::faithful_gate("NARROW_OFFSET_CLIB") {
        crate::clipper_utils::shrink_clib(
            std::slice::from_ref(expolygon),
            NARROW_INFILL_AREA_THRESHOLD,
            OffsetJoinType::Miter,
        )
    } else {
        offset_expolygon(
            expolygon,
            -NARROW_INFILL_AREA_THRESHOLD,
            OffsetJoinType::Miter,
        )
    };
    // Fill.cpp:160-161
    if offsets.is_empty() {
        return true;
    }

    // Fill.cpp:163
    false
}

// FillBase.cpp:80-92
// bool Fill::use_bridge_flow(const InfillPattern type)
//
// The C++ builds a lazily-initialized table by instantiating every filler
// through Fill::new_from_type (FillBase.cpp:33-67) and querying the virtual
// Fill::use_bridge_flow() (default false, FillBase.hpp:146). The only
// override returning true is Fill3DHoneycomb (Fill3DHoneycomb.hpp:19);
// FillGyroid restates the default false (FillGyroid.hpp:17). The table
// therefore collapses to this comparison. Housed here (its only caller is
// group_fills) until a Fill factory exists in the crate.
pub fn use_bridge_flow(pattern: InfillPattern) -> bool {
    pattern == InfillPattern::Honeycomb3D
}

// Fill.cpp:175-181
// auto append_flow_param = [](std::map<Flow, ExPolygons> &flow_params, Flow flow, const ExPolygon &exp)
//
// The C++ std::map<Flow, ExPolygons> is modeled as a Vec kept sorted
// ascending by key (the std::map iteration order). `find` uses the map's
// comparator equivalence `!(a<b) && !(b<a)` over Flow::operator<, which
// compares mm3_per_mm() (Flow.hpp:88-90) — mirrored by the crate's
// `Flow::partial_cmp`.
pub(crate) fn append_flow_param(flow_params: &mut Vec<(Flow, Vec<ExPolygon>)>, flow: Flow, exp: &ExPolygon) {
    use std::cmp::Ordering;
    let lt = |a: &Flow, b: &Flow| a.partial_cmp(b) == Some(Ordering::Less);
    // Fill.cpp:176-180
    match flow_params
        .iter_mut()
        .find(|(k, _)| !lt(k, &flow) && !lt(&flow, k))
    {
        Some((_, exps)) => exps.push(exp.clone()),
        None => {
            let pos = flow_params
                .iter()
                .position(|(k, _)| lt(&flow, k))
                .unwrap_or(flow_params.len());
            flow_params.insert(pos, (flow, vec![exp.clone()]));
        }
    }
}

// Fill.cpp:183-189
// auto append_density_param = [](std::map<float, ExPolygons> &density_params, float density, const ExPolygon &exp)
//
// Same Vec-as-std::map modeling as `append_flow_param`, keyed by f32 with
// the float's own `<` (exact comparison, as in C++).
pub(crate) fn append_density_param(
    density_params: &mut Vec<(f32, Vec<ExPolygon>)>,
    density: f32,
    exp: &ExPolygon,
) {
    // Fill.cpp:184-188
    match density_params.iter_mut().find(|(k, _)| *k == density) {
        Some((_, exps)) => exps.push(exp.clone()),
        None => {
            let pos = density_params
                .iter()
                .position(|(k, _)| density < *k)
                .unwrap_or(density_params.len());
            density_params.insert(pos, (density, vec![exp.clone()]));
        }
    }
}

// Fill.cpp:166-549
// std::vector<SurfaceFill> group_fills(const Layer &layer, LockRegionParam &lock_param)
//
// Porting notes (divergences forced by the crate's structure, all
// behavior-preserving):
//  * C++ reads `layer.lower_layer` (Fill.cpp:546) through the Layer's
//    sibling pointer; the Rust Layer stores only `lower_layer_id`, so the
//    caller passes the lower layer explicitly.
//  * The C++ `std::set<SurfaceFillParams>` is modeled as an insertion-order
//    Vec with comparator-equivalence find (`!(a<b) && !(b<a)` over
//    `SurfaceFillParams::lt`); the set's sorted iteration order at
//    Fill.cpp:329 is reproduced by sorting an index permutation with the
//    same comparator (set elements are unique under it, so no ties exist).
//  * Per-extruder vector options (`sparse_infill_speed.get_at(
//    layer.get_process_config_idx(...))`, `nozzle_diameter.get_at(...)`,
//    `filament_enable_overhang_speed.get_at(layer.get_filament_config_idx(
//    ...))`) collapse onto this crate's scalar config fields — same
//    convention as LayerRegion::bridging_flow / PrintRegion::flow.
//  * C++ Surface default-initializes `thickness = -1` ("unset"); this
//    crate's Surface defaults to 0.0 and the pipeline never assigns it, so
//    the `(surface.thickness == -1) ? layer.height : surface.thickness`
//    ternary maps to a `> 0.0` test.
//  * Flow construction / extruder lookup return Result in Rust (C++
//    asserts); errors propagate via crate::Result.
//
// Rust PrintRegionConfig field-name mapping (C++ name -> Rust name):
//   sparse_infill_pattern        -> fill_pattern
//   sparse_infill_density (pct)  -> fill_density (0..1 ratio; *100 below)
//   internal_solid_infill_pattern-> solid_fill_pattern
//   top_surface_pattern          -> top_fill_pattern
//   bottom_surface_pattern       -> bottom_fill_pattern
//   infill_direction             -> fill_angle
//   sparse_infill_speed          -> infill_speed
//   internal_solid_infill_speed  -> solid_infill_speed
//   top_surface_speed            -> top_solid_infill_speed
//   sparse_infill_anchor(_max)   -> infill_anchor(_max)
pub fn group_fills(
    layer: &Layer,
    lower_layer: Option<&Layer>,
    lock_param: &mut LockRegionParam,
) -> crate::Result<Vec<SurfaceFill>> {
    // Fill.cpp:228-229: `layer.object()->layers().empty() ? 0. : ...front()->bottom_z()`. A Layer of
    // this crate has no pointer back to the object's layer list, so the three-argument form is the
    // pin's empty-list arm (0.); a caller that holds the object passes the first layer's bottom_z to
    // `group_fills_at_object_base`.
    group_fills_at_object_base(layer, lower_layer, lock_param, 0.)
}

/// Fill.cpp:193-639 `group_fills`, with `object_base_z` (Fill.cpp:228-229,
/// `layer.object()->layers().front()->bottom_z()`, 0 for an empty list) threaded by the caller.
pub fn group_fills_at_object_base(
    layer: &Layer,
    lower_layer: Option<&Layer>,
    lock_param: &mut LockRegionParam,
    object_base_z: f64,
) -> crate::Result<Vec<SurfaceFill>> {
    group_fills_lower(layer, lower_layer, None, lock_param, object_base_z)
}

/// Fill.cpp:193-639 `group_fills` for a caller that holds the result of Fill.cpp:546-551 (the
/// stInternal and stInternalVoid expolygons of every region of the layer below, in order) instead of
/// the layer below itself, as `Layer::make_fills` of this crate does.
pub fn group_fills_with_lower_internal_areas(
    layer: &Layer,
    lower_internal_areas: &[ExPolygon],
    lock_param: &mut LockRegionParam,
    object_base_z: f64,
) -> crate::Result<Vec<SurfaceFill>> {
    group_fills_lower(layer, None, Some(lower_internal_areas), lock_param, object_base_z)
}

/// Fill.cpp:193-639, the body of both forms above.
fn group_fills_lower(
    layer: &Layer,
    lower_layer: Option<&Layer>,
    lower_internal_areas_given: Option<&[ExPolygon]>,
    lock_param: &mut LockRegionParam,
    object_base_z: f64,
) -> crate::Result<Vec<SurfaceFill>> {
    // Fill.cpp:195
    let mut surface_fills: Vec<SurfaceFill> = Vec::new();
    // Fill.cpp:196-198
    // Fill in a map of a region & surface to SurfaceFillParams.
    let mut set_surface_params: Vec<SurfaceFillParams> = Vec::new();
    let mut region_to_surface_params: Vec<Vec<Option<usize>>> =
        vec![Vec::new(); layer.regions().len()];
    // Fill.cpp:199
    let mut has_internal_voids = false;
    // Fill.cpp:200
    // const PrintObjectConfig &object_config = layer.object()->config();
    let object = layer.object();
    let object_config = object.config();

    // Fill.cpp:218
    for region_id in 0..layer.regions().len() {
        // Fill.cpp:219
        let layerm: &LayerRegion = &layer.regions()[region_id];
        // Fill.cpp:220
        region_to_surface_params[region_id] = vec![None; layerm.fill_surfaces.surfaces.len()];
        // Fill.cpp:221
        for (surface_index, surface) in layerm.fill_surfaces.surfaces.iter().enumerate() {
            // Fill.cpp:222-223
            if surface.surface_type == SurfaceType::InternalVoid {
                has_internal_voids = true;
            } else {
                // Fill.cpp:225-226
                let mut params = SurfaceFillParams::default();
                let region_config = layerm.region().config();
                // Fill.cpp:234
                let extrusion_role: FlowRole = if surface.is_top() {
                    FlowRole::TopSolidInfill
                } else if surface.is_solid() {
                    FlowRole::SolidInfill
                } else {
                    FlowRole::Infill
                };
                // Fill.cpp:235
                let is_bridge = layer.id() > 0 && surface.is_bridge();
                // Fill.cpp:236
                params.extruder = layerm
                    .region()
                    .extruder(extrusion_role)
                    .map_err(crate::Error::Config)?;
                // Fill.cpp:239
                params.pattern = region_config.fill_pattern;
                // Gate SURFACE_FILL_KEYS_PIN (`=0`: the fills are grouped without the keys below and the bridge speed).
                let keys_of_pin = crate::faithful_gate("SURFACE_FILL_KEYS_PIN");
                if keys_of_pin {
                    // Fill.cpp:246-255 (7aff212)
                    let surface_height = if surface.thickness > 0.0 { surface.thickness } else { layer.height };
                    let starts_at_object_base = (layer.print_z - surface_height - object_base_z).abs() <= EPSILON;
                    let touches_bed = starts_at_object_base && object_base_z.abs() <= EPSILON;
                    if touches_bed {
                        params.initial_layer_flow_ratio = region_config.initial_layer_flow_ratio as f32;
                    }
                    // Fill.cpp:257-267 (7aff212)
                    params.conformal_infill = region_config.conformal_infill && !surface.is_solid();
                    if params.conformal_infill {
                        params.conformal_stagger = match region_config.conformal_stagger {
                            ConformalStagger::HalfStep => ConformalStagger::Alternate,
                            ConformalStagger::Orthogonal => ConformalStagger::None,
                            stagger => stagger,
                        };
                        params.conformal_link_keep_layers = region_config.conformal_link_keep_layers;
                        params.conformal_link_flip_layers = region_config.conformal_link_flip_layers;
                        params.conformal_pole = region_config.conformal_pole;
                        params.conformal_ray_count = region_config.conformal_ray_count;
                        params.conformal_hub_radius = region_config.conformal_hub_radius as f32;
                    }
                }
                // Fill.cpp:251 — C++ Percent .value is the raw percent number;
                // the Rust field stores a 0..1 ratio.
                params.density = (region_config.fill_density * 100.0) as f32;
                // Fill.cpp:252
                params.multiline = region_config.fill_multiline;
                // Fill.cpp:253-256
                if params.pattern == InfillPattern::LockedZag {
                    params.skin_pattern = region_config.locked_skin_infill_pattern;
                    params.skeleton_pattern = region_config.locked_skeleton_infill_pattern;
                }
                // Fill.cpp:257-266
                if params.pattern == InfillPattern::CrossZag
                    || params.pattern == InfillPattern::LockedZag
                {
                    // Fill.cpp:258 — scale_(infill_shift_step)
                    params.infill_shift_step = scale(region_config.infill_shift_step) as f32;
                    params.symmetric_infill_y_axis = region_config.symmetric_infill_y_axis;
                } else if params.pattern == InfillPattern::ZigZag {
                    // Fill.cpp:261 — infill_rotate_step * M_PI / 360
                    params.infill_rotate_step =
                        (region_config.infill_rotate_step * std::f64::consts::PI / 360.0) as f32;
                    params.symmetric_infill_y_axis = region_config.symmetric_infill_y_axis;
                } else if params.pattern == InfillPattern::Lattice2D {
                    // Fill.cpp:264-265
                    params.lattice_angle_1 = region_config.sparse_infill_lattice_angle_1 as f32;
                    params.lattice_angle_2 = region_config.sparse_infill_lattice_angle_2 as f32;
                }

                // Fill.cpp:268-285
                if surface.is_solid() {
                    // Fill.cpp:269
                    params.density = 100.0;
                    // FIXME for non-thick bridges, shall we allow a bottom surface pattern?
                    // Fill.cpp:271-272
                    if surface.is_floating_vertical_shell() {
                        params.pattern = InfillPattern::FloatingConcentric;
                    // Fill.cpp:273-274
                    } else if surface.surface_type.is_sub_top() {
                        params.pattern = region_config.sub_top_surface_pattern;
                    // Fill.cpp:275-276
                    } else if surface.is_solid_infill() {
                        params.pattern = region_config.solid_fill_pattern;
                    // Fill.cpp:277-279
                    } else if surface.is_external() && !is_bridge {
                        params.pattern = if surface.is_top() {
                            region_config.top_fill_pattern
                        } else {
                            region_config.bottom_fill_pattern
                        };
                        params.density = if surface.is_top() {
                            region_config.top_surface_density as f32
                        } else {
                            region_config.bottom_surface_density as f32
                        };
                    // Fill.cpp:280-281
                    } else {
                        params.pattern =
                            if region_config.top_fill_pattern == InfillPattern::Monotonic {
                                InfillPattern::Monotonic
                            } else {
                                InfillPattern::Rectilinear
                            };
                    }
                    // Fill.cpp:282-283
                    if matches!(params.pattern, InfillPattern::MonotonicLine | InfillPattern::GlobalMonotonicLine) {
                        params.monotonic_travel_into_wall =
                            region_config.monotonic_travel_into_wall as f32;
                    }
                // Fill.cpp:284-285
                } else if params.density <= 0.0 {
                    continue;
                }

                // Fill.cpp:287-292
                params.extrusion_role = if is_bridge {
                    ExtrusionRole::BridgeInfill
                } else if surface.is_solid() {
                    if surface.is_top() {
                        ExtrusionRole::TopSolidInfill
                    } else if surface.is_bottom() {
                        ExtrusionRole::BottomSurface
                    } else if surface.is_floating_vertical_shell() {
                        ExtrusionRole::FloatingVerticalShell
                    } else {
                        ExtrusionRole::SolidInfill
                    }
                } else {
                    ExtrusionRole::InternalInfill
                };
                // Fill.cpp:293 — C++ Surface.bridge_angle defaults to -1
                // ("not a bridge"); the Rust Option maps None onto it.
                params.bridge_angle = surface.bridge_angle.unwrap_or(-1.0) as f32;
                // Fill.cpp:294
                params.angle = deg2rad(region_config.fill_angle) as f32;
                // Fill.cpp:295-298
                let support_multiline_infill = params.pattern == InfillPattern::Cubic
                    || params.pattern == InfillPattern::Grid
                    || params.pattern == InfillPattern::Rectilinear
                    || params.pattern == InfillPattern::Stars
                    || params.pattern == InfillPattern::AlignedRectilinear
                    || params.pattern == InfillPattern::Gyroid
                    || params.pattern == InfillPattern::Honeycomb
                    || params.pattern == InfillPattern::Lightning
                    || params.pattern == InfillPattern::Honeycomb3D
                    || params.pattern == InfillPattern::AdaptiveCubic
                    || params.pattern == InfillPattern::SupportCubic;
                // Fill.cpp:299
                params.multiline = if params.extrusion_role == ExtrusionRole::InternalInfill
                    && support_multiline_infill
                {
                    region_config.fill_multiline
                } else {
                    1
                };

                // Calculate the actual flow we'll be using for this infill.
                // Fill.cpp:302
                params.bridge = is_bridge || use_bridge_flow(params.pattern);
                // Fill.cpp:227 `(surface.thickness == -1) ? layer.height : surface.thickness`; see the
                // sentinel porting note above.
                let surface_thickness = if surface.thickness > 0.0 {
                    surface.thickness
                } else {
                    layer.height
                };
                // Fill.cpp:230-231
                let starts_at_object_base =
                    (layer.print_z - surface_thickness - object_base_z).abs() <= EPSILON;
                // Fill.cpp:305-306 / 325-326: layerm.region().flow(*layer.object(), extrusion_role,
                // surface_height, layer.id() == 0 || starts_at_object_base) (PrintRegion.cpp:21-50,
                // the config-level core over the wired hierarchy)
                let region_flow = || {
                    crate::print_region::print_region_flow(
                        object.print().config(),
                        object_config,
                        region_config,
                        extrusion_role,
                        surface_thickness,
                        layer.id() == 0 || starts_at_object_base,
                    )
                    .map_err(crate::Error::Config)
                };
                // Fill.cpp:303-329
                params.flow = if !params.bridge {
                    // Fill.cpp:304-306
                    region_flow()?
                } else {
                    // BBS: always enable thick bridge for internal bridge
                    // Fill.cpp:309
                    let thick = (surface.is_bridge() && !surface.is_external())
                        || object_config.thick_bridges;
                    // Fill.cpp:310
                    let merged_span = is_bridge && surface_thickness > layer.height + EPSILON;
                    // Fill.cpp:315-317
                    let thick_flow = if thick {
                        Some(layerm.bridging_flow(extrusion_role, true, layer.height)?)
                    } else {
                        None
                    };
                    match thick_flow {
                        // Fill.cpp:318-319: double(thick_flow.height()) + EPSILON >= surface_height
                        Some(thick_flow)
                            if !merged_span
                                || (thick_flow.height() as f32) as f64 + EPSILON
                                    >= surface_thickness =>
                        {
                            thick_flow
                        }
                        // Fill.cpp:320-326: the merged span is extruded at the merged height
                        _ if merged_span => {
                            region_flow()?.with_flow_ratio(region_config.bridge_flow_ratio)?
                        }
                        // Fill.cpp:327-328
                        _ => layerm.bridging_flow(extrusion_role, false, layer.height)?,
                    }
                };
                // BBS: record speed params
                // Fill.cpp:330-348
                if !params.bridge {
                    // Fill.cpp:332-333
                    if params.extrusion_role == ExtrusionRole::InternalInfill {
                        params.sparse_infill_speed = region_config.infill_speed as f32;
                    // Fill.cpp:334-335
                    } else if params.extrusion_role == ExtrusionRole::TopSolidInfill {
                        params.top_surface_speed = region_config.top_solid_infill_speed as f32;
                    // Fill.cpp:336-337
                    } else if params.extrusion_role == ExtrusionRole::SolidInfill {
                        params.solid_infill_speed = region_config.solid_infill_speed as f32;
                    // Fill.cpp:338-347
                    } else if params.extrusion_role == ExtrusionRole::FloatingVerticalShell {
                        // Fill.cpp:339 — int filament_id = sparse_infill_filament - 1;
                        // (only feeds the get_at index, which collapses here)
                        let _filament_id = region_config.sparse_infill_filament as i32 - 1;
                        // Fill.cpp:340-341 — layerm.layer()->object()->print()->config()
                        // (layerm.layer() == layer)
                        let print_config = object.print().config();
                        let use_filament_bridge_speed =
                            print_config.filament_enable_overhang_speed;
                        // Fill.cpp:343-346
                        if use_filament_bridge_speed {
                            params.solid_infill_speed = print_config.filament_bridge_speed as f32;
                        } else {
                            params.solid_infill_speed = region_config.bridge_speed as f32;
                        }
                    }
                } else if keys_of_pin && params.extrusion_role == ExtrusionRole::BridgeInfill {
                    // Fill.cpp:365-367 (7aff212)
                    params.bridge_speed = region_config.bridge_speed as f32;
                }
                // Calculate flow spacing for infill pattern generation.
                // Fill.cpp:277-294
                if surface.is_solid() || is_bridge {
                    // Fill.cpp:278
                    params.spacing = params.flow.spacing();
                    // Don't limit anchor length for solid or bridging infill.
                    // Fill.cpp:280-281
                    params.anchor_length = 1000.0;
                    params.anchor_length_max = 1000.0;
                } else {
                    // Internal infill. Calculating infill line spacing independent of the current layer height and 1st layer status,
                    // so that internall infill will be aligned over all layers of the current region.
                    // Fill.cpp:285
                    // C++: layerm.region().flow(*layer.object(), frInfill, layer.object()->config().layer_height, false).spacing()
                    // (the shared config-level core of PrintRegion::flow, over
                    // the wired Arc hierarchy)
                    params.spacing = crate::print_region::print_region_flow(
                        object.print().config(),
                        object_config,
                        region_config,
                        FlowRole::Infill,
                        object_config.layer_height,
                        false,
                    )
                    .map_err(crate::Error::Config)?
                    .spacing();
                    // Anchor a sparse infill to inner perimeters with the following anchor length:
                    // Fill.cpp:287-289
                    params.anchor_length = region_config.infill_anchor.value as f32;
                    if region_config.infill_anchor.percent {
                        params.anchor_length =
                            (params.anchor_length as f64 * 0.01 * params.spacing) as f32;
                    }
                    // Fill.cpp:290-292
                    params.anchor_length_max = region_config.infill_anchor_max.value as f32;
                    if region_config.infill_anchor_max.percent {
                        params.anchor_length_max =
                            (params.anchor_length_max as f64 * 0.01 * params.spacing) as f32;
                    }
                    // Fill.cpp:293
                    params.anchor_length = params.anchor_length.min(params.anchor_length_max);
                }

                // get locked region param
                // Fill.cpp:297-319
                if params.pattern == InfillPattern::LockedZag {
                    // Fill.cpp:298-299
                    // C++: auto nozzle_diameter = float(object->print()->config().nozzle_diameter.get_at(layerm.region().extruder(extrusion_role) - 1));
                    // The extruder(role) call is kept for its Unknown-role
                    // error semantics; the per-extruder get_at collapses.
                    let _ = layerm
                        .region()
                        .extruder(extrusion_role)
                        .map_err(crate::Error::Config)?;
                    let nozzle_diameter = object.print().config().nozzle_diameter;
                    // Fill.cpp:300
                    let skin_flow = if params.bridge {
                        params.flow
                    } else {
                        Flow::new_from_config_width(
                            extrusion_role,
                            region_config.skin_infill_line_width,
                            nozzle_diameter,
                            surface_thickness,
                        )?
                    };
                    // add skin flow
                    // Fill.cpp:302
                    append_flow_param(&mut lock_param.skin_flow_params, skin_flow, &surface.expolygon);

                    // Fill.cpp:304
                    let skeleton_flow = if params.bridge {
                        params.flow
                    } else {
                        Flow::new_from_config_width(
                            extrusion_role,
                            region_config.skeleton_infill_line_width,
                            nozzle_diameter,
                            surface_thickness,
                        )?
                    };
                    // add skeleton flow
                    // Fill.cpp:306
                    append_flow_param(
                        &mut lock_param.skeleton_flow_params,
                        skeleton_flow,
                        &surface.expolygon,
                    );

                    // add skin density
                    // Fill.cpp:309
                    let skin_density = (0.01 * region_config.skin_infill_density) as f32;
                    // Fill.cpp:311-313
                    append_density_param(
                        &mut lock_param.skin_density_params,
                        skin_density,
                        &surface.expolygon,
                    );
                    append_density_param(
                        &mut lock_param.skin_depths_params,
                        scale(region_config.skin_infill_depth) as f32,
                        &surface.expolygon,
                    );
                    append_density_param(
                        &mut lock_param.locked_depths_params,
                        scale(region_config.infill_lock_depth) as f32,
                        &surface.expolygon,
                    );

                    // add skeleton densitys
                    // Fill.cpp:317-318
                    let skeleton_density = (0.01 * region_config.skeleton_infill_density) as f32;
                    append_density_param(
                        &mut lock_param.skeleton_density_params,
                        skeleton_density,
                        &surface.expolygon,
                    );
                }
                // Fill.cpp:320-323 — std::set find/insert by comparator
                // equivalence (see porting notes).
                let it_params = match set_surface_params
                    .iter()
                    .position(|p| !p.lt(&params) && !params.lt(p))
                {
                    Some(pos) => pos,
                    None => {
                        set_surface_params.push(params);
                        set_surface_params.len() - 1
                    }
                };
                // Fill.cpp:324 — &surface - &front() == surface_index
                region_to_surface_params[region_id][surface_index] = Some(it_params);
            }
        }
    }

    // Fill.cpp:328-332 — iterate the set in its sorted (comparator) order
    // and assign each entry its index in the linear vector.
    let mut sorted_params: Vec<usize> = (0..set_surface_params.len()).collect();
    sorted_params.sort_by(|&a, &b| {
        if set_surface_params[a].lt(&set_surface_params[b]) {
            std::cmp::Ordering::Less
        } else if set_surface_params[b].lt(&set_surface_params[a]) {
            std::cmp::Ordering::Greater
        } else {
            std::cmp::Ordering::Equal
        }
    });
    surface_fills.reserve(set_surface_params.len());
    for &insertion_idx in &sorted_params {
        // Fill.cpp:330
        set_surface_params[insertion_idx].idx = surface_fills.len();
        // Fill.cpp:331
        surface_fills.push(SurfaceFill::new(set_surface_params[insertion_idx].clone()));
    }

    // Fill.cpp:334-359
    for region_id in 0..layer.regions().len() {
        // Fill.cpp:335
        let layerm = &layer.regions()[region_id];
        // Fill.cpp:336-337
        for (surface_index, surface) in layerm.fill_surfaces.surfaces.iter().enumerate() {
            if surface.surface_type != SurfaceType::InternalVoid {
                // Fill.cpp:338-339
                if let Some(params_pos) = region_to_surface_params[region_id][surface_index] {
                    // Fill.cpp:340
                    let fill = &mut surface_fills[set_surface_params[params_pos].idx];
                    // Fill.cpp:341-347
                    if fill.region_id == usize::MAX {
                        fill.region_id = region_id;
                        fill.surface = surface.clone();
                        // C++ emplace_back(std::move(fill.surface.expolygon))
                        // — the surface copy inside `fill` is left with an
                        // empty expolygon, exactly like the moved-from C++ one.
                        let exp = std::mem::take(&mut fill.surface.expolygon);
                        fill.expolygons.push(exp);
                        // BBS
                        fill.region_id_group.push(region_id);
                        fill.no_overlap_expolygons = layerm.fill_no_overlap_expolygons.clone();
                    } else {
                        // Fill.cpp:348-356
                        fill.expolygons.push(surface.expolygon.clone());
                        // BBS
                        // Fill.cpp:351-355
                        if !fill.region_id_group.contains(&region_id) {
                            fill.region_id_group.push(region_id);
                            // C++ union_ex(fill.no_overlap_expolygons, layerm.fill_no_overlap_expolygons)
                            fill.no_overlap_expolygons = crate::clipper_utils::union(
                                &fill.no_overlap_expolygons,
                                &layerm.fill_no_overlap_expolygons,
                            );
                        }
                    }
                }
            }
        }
    }

    // Fill.cpp:361-374
    {
        // Fill.cpp:362
        let mut all_polygons: Vec<Polygon> = Vec::new();
        let n_fills = surface_fills.len();
        // Fill.cpp:363-364
        for i in 0..n_fills {
            let fill = &mut surface_fills[i];
            if !fill.expolygons.is_empty() {
                // Fill.cpp:365-370
                if fill.expolygons.len() > 1 || !all_polygons.is_empty() {
                    // Fill.cpp:366
                    let polys = to_polygons(&std::mem::take(&mut fill.expolygons));
                    // Make a union of polygons, use a safety offset, subtract the preceding polygons.
                    // Bridges are processed first (see SurfaceFill::operator<())
                    // Fill.cpp:369
                    fill.expolygons = if all_polygons.is_empty() {
                        union_safety_offset_ex(&polys)
                    } else {
                        diff_ex_polygons_polygons(&polys, &all_polygons, ApplySafetyOffset::Yes)
                    };
                    // Fill.cpp:370
                    all_polygons.extend(polys);
                // Fill.cpp:371-372
                } else if i + 1 != n_fills {
                    all_polygons.extend(to_polygons(&fill.expolygons));
                }
            }
        }
    }

    // we need to detect any narrow surfaces that might collapse
    // when adding spacing below
    // such narrow surfaces are often generated in sloping walls
    // by bridge_over_infill() and combine_infill() as a result of the
    // subtraction of the combinable area from the layer infill area,
    // which leaves small areas near the perimeters
    // we are going to grow such regions by overlapping them with the void (if any)
    // TODO: detect and investigate whether there could be narrow regions without
    // any void neighbors
    // Fill.cpp:385-450
    if has_internal_voids {
        // Internal voids are generated only if "infill_only_where_needed" or "infill_every_layers" are active.
        // Fill.cpp:387-392
        let mut distance_between_surfaces: Coord = 0;
        let mut surfaces_polygons: Vec<Polygon> = Vec::new();
        let mut voids: Vec<Polygon> = Vec::new();
        let mut region_internal_infill: i32 = -1;
        let mut region_solid_infill: i32 = -1;
        let mut region_some_infill: i32 = -1;
        // Fill.cpp:393-403
        for surface_fill in &surface_fills {
            if !surface_fill.expolygons.is_empty() {
                // Fill.cpp:395
                distance_between_surfaces = distance_between_surfaces
                    .max(surface_fill.params.flow.scaled_spacing());
                // Fill.cpp:396
                let polys = to_polygons(&surface_fill.expolygons);
                if surface_fill.surface.surface_type == SurfaceType::InternalVoid {
                    voids.extend(polys);
                } else {
                    surfaces_polygons.extend(polys);
                }
                // Fill.cpp:397-402
                if surface_fill.surface.surface_type == SurfaceType::InternalSolid {
                    region_internal_infill = surface_fill.region_id as i32;
                }
                if surface_fill.surface.is_solid() {
                    region_solid_infill = surface_fill.region_id as i32;
                }
                if surface_fill.surface.surface_type != SurfaceType::InternalVoid {
                    region_some_infill = surface_fill.region_id as i32;
                }
            }
        }
        // Fill.cpp:404
        if !voids.is_empty() && !surfaces_polygons.is_empty() {
            // First clip voids by the printing polygons, as the voids were ignored by the loop above during mutual clipping.
            // Fill.cpp:406
            voids = diff_polygons(&voids, &surfaces_polygons);
            // Corners of infill regions, which would not be filled with an extrusion path with a radius of distance_between_surfaces/2
            // Fill.cpp:408-410 — C++ passes scaled deltas; the crate's offset
            // helpers take millimeters (ClipperSafetyOffset = 10 scaled units,
            // ClipperUtils.hpp).
            let collapsed = diff_polygons(
                &surfaces_polygons,
                &opening_polygons_2(
                    &surfaces_polygons,
                    crate::unscale(distance_between_surfaces / 2),
                    crate::unscale(distance_between_surfaces / 2)
                        + 10.0 / crate::units_per_mm(),
                ),
            );
            // FIXME why the voids are added to collapsed here? First it is expensive, second the result may lead to some unwanted regions being
            // added if two offsetted void regions merge.
            // polygons_append(voids, collapsed);
            // Fill.cpp:414
            let extensions = intersection_ex_polygons_polygons(
                &expand_polygons(&collapsed, crate::unscale(distance_between_surfaces)),
                &voids,
                ApplySafetyOffset::Yes,
            );
            // Now find an internal infill SurfaceFill to add these extrusions to.
            // Fill.cpp:416-423
            let mut region_id: usize = 0;
            if region_internal_infill != -1 {
                region_id = region_internal_infill as usize;
            } else if region_solid_infill != -1 {
                region_id = region_solid_infill as usize;
            } else if region_some_infill != -1 {
                region_id = region_some_infill as usize;
            }
            // Fill.cpp:424
            let layerm = &layer.regions()[region_id];
            // Fill.cpp:425-429
            let mut internal_solid_fill: Option<usize> = None;
            for (i, surface_fill) in surface_fills.iter().enumerate() {
                if surface_fill.surface.surface_type == SurfaceType::InternalSolid
                    && (layer.height - surface_fill.params.flow.height()).abs() < EPSILON
                {
                    internal_solid_fill = Some(i);
                    break;
                }
            }
            match internal_solid_fill {
                // Fill.cpp:430-444
                None => {
                    // Produce another solid fill.
                    let mut params = SurfaceFillParams::default();
                    // Fill.cpp:433
                    params.extruder = layerm
                        .region()
                        .extruder(FlowRole::SolidInfill)
                        .map_err(crate::Error::Config)?;
                    // Fill.cpp:434
                    params.pattern = if layerm.region().config().top_fill_pattern
                        == InfillPattern::Monotonic
                    {
                        InfillPattern::Monotonic
                    } else {
                        InfillPattern::Rectilinear
                    };
                    // Fill.cpp:435
                    params.density = 100.0;
                    // Fill.cpp:436
                    params.extrusion_role = ExtrusionRole::InternalInfill;
                    // Fill.cpp:437
                    params.angle = deg2rad(layerm.region().config().fill_angle) as f32;
                    // calculate the actual flow we'll be using for this infill
                    // Fill.cpp:439 — C++ layerm.flow(frSolidInfill) reads
                    // m_layer->height; threaded as layer.height.
                    params.flow = layerm.flow(FlowRole::SolidInfill, layer.height)?;
                    // Fill.cpp:440
                    params.spacing = params.flow.spacing();
                    // Fill.cpp:441-444
                    surface_fills.push(SurfaceFill::new(params));
                    let back = surface_fills.last_mut().unwrap();
                    back.surface.surface_type = SurfaceType::InternalSolid;
                    back.surface.thickness = layer.height;
                    back.expolygons = extensions;
                }
                // Fill.cpp:445-448
                Some(i) => {
                    let mut extensions = extensions;
                    extensions.append(&mut surface_fills[i].expolygons);
                    surface_fills[i].expolygons = union_ex(&extensions);
                }
            }
        }
    }

    // BBS: detect narrow internal solid infill area and use ipConcentricInternal pattern instead
    // Fill.cpp:542-636
    if layer.object().config().detect_narrow_internal_solid_infill {
        // Fill.cpp:543 — declared but unused in the C++ body too.
        let _narrow_threshold: f64 = scale(NARROW_INFILL_AREA_THRESHOLD) as f64 * 2.0;
        // Fill.cpp:544-545
        let mut lower_internal_areas: Vec<ExPolygon> = Vec::new();
        // (lower_internal_bbox is computed but never read afterwards in C++.)
        // Fill.cpp:546-553
        if let Some(given) = lower_internal_areas_given {
            // The caller made the collection of Fill.cpp:547-551.
            lower_internal_areas.extend(given.iter().cloned());
        } else if let Some(lower_layer) = lower_layer {
            for layerm in lower_layer.regions() {
                // Fill.cpp:548
                let internal_surfaces = layerm
                    .fill_surfaces
                    .filter_by_types(&[SurfaceType::Internal, SurfaceType::InternalVoid]);
                // Fill.cpp:549-550
                for surface in internal_surfaces {
                    lower_internal_areas.push(surface.expolygon.clone());
                }
            }
            // Fill.cpp:552
            let _lower_internal_bbox = get_extents(&lower_internal_areas);
        }
        // Fill.cpp:554-555
        let surface_fills_size = surface_fills.len();
        for i in 0..surface_fills_size {
            // Fill.cpp:556-558
            if surface_fills[i].surface.surface_type != SurfaceType::InternalSolid
                && surface_fills[i].surface.surface_type != SurfaceType::SubTop
            {
                continue;
            }

            // Fill.cpp:560-563
            let expolygons_size = surface_fills[i].expolygons.len();
            let mut narrow_expoly_idx: Vec<usize> = Vec::new();
            let mut narrow_floating_expoly_idx: Vec<usize> = Vec::new();
            // (C++ also declares `std::vector<bool> use_floating_filler;` — unused.)
            // BBS: get the index list of narrow expolygon
            // Fill.cpp:565-577
            for j in 0..expolygons_size {
                // Fill.cpp:566
                let bbox = get_extents_expoly(&surface_fills[i].expolygons[j]);
                // Fill.cpp:567 — bbox.inflated(scale_(2)); the crate's
                // BoundingBox names it `expanded`. expand a little
                let clipped_internals = clip_clipper_polygons_with_subject_bbox_expolygons(
                    &lower_internal_areas,
                    &bbox.expanded(scale(2.0)),
                    false,
                );
                // Fill.cpp:568
                let clipped_internal_bbox = get_extents_polygons(&clipped_internals);
                // Fill.cpp:569-576
                if is_narrow_infill_area(&surface_fills[i].expolygons[j]) {
                    // Fill.cpp:570 — offset_ex(expoly, SCALED_EPSILON): the delta is a
                    // float (ClipperUtils.hpp), the offset runs in scaled coordinates.
                    if !clipped_internals.is_empty()
                        && bbox.intersects(&clipped_internal_bbox)
                        && !intersection_ex_expolygons_polygons(
                            &crate::clipper_utils::offset_expolygons_clib_scaled(
                                std::slice::from_ref(&surface_fills[i].expolygons[j]),
                                (scaled_epsilon() as f32) as f64,
                                OffsetJoinType::Miter,
                            ),
                            &clipped_internals,
                        )
                        .is_empty()
                    {
                        narrow_floating_expoly_idx.push(j);
                    } else {
                        narrow_expoly_idx.push(j);
                    }
                }
            }

            // Fill.cpp:579-582
            if narrow_expoly_idx.is_empty() && narrow_floating_expoly_idx.is_empty() {
                // BBS: has no narrow expolygon
                continue;
            // Fill.cpp:583-587
            } else if narrow_floating_expoly_idx.len() == expolygons_size {
                surface_fills[i].params.pattern = InfillPattern::FloatingConcentric;
                surface_fills[i].params.extrusion_role = ExtrusionRole::FloatingVerticalShell;
                surface_fills[i].surface.surface_type = SurfaceType::FloatingVerticalShell;
            // Fill.cpp:588-590
            } else if narrow_expoly_idx.len() == expolygons_size {
                surface_fills[i].params.pattern = InfillPattern::ConcentricInternal;
            } else {
                // BBS: some expolygons are narrow, spilit surface_fills[i] and rearrange the expolygons
                // Fill.cpp:595-608
                if !narrow_expoly_idx.is_empty() {
                    let mut params = surface_fills[i].params.clone();
                    params.pattern = InfillPattern::ConcentricInternal;
                    // Fill.cpp:598-603
                    let region_id_i = surface_fills[i].region_id;
                    // Fill.cpp:602 — `surface_fills.back().surface.surface_type =
                    // surface_fills[i].surface.surface_type;`: the split-off narrow areas of a
                    // stSubTop fill stay stSubTop. FILL_NARROW_SPLIT_TYPE=0 is the earlier
                    // stInternalSolid (an older Fill.cpp, where only stInternalSolid got here).
                    let surface_type_i = if crate::faithful_gate("FILL_NARROW_SPLIT_TYPE") {
                        surface_fills[i].surface.surface_type
                    } else {
                        SurfaceType::InternalSolid
                    };
                    let thickness_i = surface_fills[i].surface.thickness;
                    let region_id_group_i = surface_fills[i].region_id_group.clone();
                    let no_overlap_i = surface_fills[i].no_overlap_expolygons.clone();
                    surface_fills.push(SurfaceFill::new(params));
                    let back_idx = surface_fills.len() - 1;
                    surface_fills[back_idx].region_id = region_id_i;
                    surface_fills[back_idx].surface.surface_type = surface_type_i;
                    surface_fills[back_idx].surface.thickness = thickness_i;
                    surface_fills[back_idx].region_id_group = region_id_group_i;
                    surface_fills[back_idx].no_overlap_expolygons = no_overlap_i;
                    // Fill.cpp:604-607
                    for j in 0..narrow_expoly_idx.len() {
                        // BBS: move the narrow expolygons to new surface_fills.back();
                        let exp = std::mem::take(
                            &mut surface_fills[i].expolygons[narrow_expoly_idx[j]],
                        );
                        surface_fills[back_idx].expolygons.push(exp);
                    }
                }

                // Fill.cpp:610-624
                if !narrow_floating_expoly_idx.is_empty() {
                    let mut params = surface_fills[i].params.clone();
                    params.pattern = InfillPattern::FloatingConcentric;
                    params.extrusion_role = ExtrusionRole::FloatingVerticalShell;
                    // Fill.cpp:614-619
                    let region_id_i = surface_fills[i].region_id;
                    let thickness_i = surface_fills[i].surface.thickness;
                    let region_id_group_i = surface_fills[i].region_id_group.clone();
                    let no_overlap_i = surface_fills[i].no_overlap_expolygons.clone();
                    surface_fills.push(SurfaceFill::new(params));
                    let back_idx = surface_fills.len() - 1;
                    surface_fills[back_idx].region_id = region_id_i;
                    surface_fills[back_idx].surface.surface_type =
                        SurfaceType::FloatingVerticalShell;
                    surface_fills[back_idx].surface.thickness = thickness_i;
                    surface_fills[back_idx].region_id_group = region_id_group_i;
                    surface_fills[back_idx].no_overlap_expolygons = no_overlap_i;
                    // Fill.cpp:620-623
                    for j in 0..narrow_floating_expoly_idx.len() {
                        // BBS: move the narrow expolygons to new surface_fills.back();
                        let exp = std::mem::take(
                            &mut surface_fills[i].expolygons[narrow_floating_expoly_idx[j]],
                        );
                        surface_fills[back_idx].expolygons.push(exp);
                    }
                }

                // Fill.cpp:626-628
                let mut to_be_delete = narrow_floating_expoly_idx.clone();
                to_be_delete.extend(narrow_expoly_idx.iter().cloned());
                to_be_delete.sort_unstable();

                // Fill.cpp:630-633
                for j in (0..to_be_delete.len()).rev() {
                    // BBS: delete the narrow expolygons from old surface_fills
                    surface_fills[i].expolygons.remove(to_be_delete[j]);
                }
            }
        }
    }

    // Fill.cpp:638
    Ok(surface_fills)
}

// Fill.cpp:571-586
// void Layer::set_outlook_range(LockRegionParam &lock_param)
//
// C++ defines this Layer method inside Fill.cpp; the Rust port mirrors that
// file placement with an `impl Layer` block here.
impl Layer {
    pub fn set_outlook_range(&mut self, lock_param: &mut LockRegionParam) {
        // Fill.cpp:572
        for region_id in 0..self.regions().len() {
            // Fill.cpp:573
            let layerm = &mut self.regions_mut()[region_id];

            // Fill.cpp:575
            // C++: layerm.region().config().infill_instead_top_bottom_surfaces
            //      && layerm.region().config().sparse_infill_pattern == ipLockedZag
            if layerm.region().config().infill_instead_top_bottom_surfaces
                && layerm.region().config().fill_pattern == InfillPattern::LockedZag
            {
                // Fill.cpp:576-579
                for surface in &layerm.fill_surfaces.surfaces {
                    if surface.surface_type != SurfaceType::Internal {
                        lock_param.outlook.push(surface.expolygon.clone());
                    }
                }
                // Fill.cpp:580
                lock_param.outlook = union_safety_offset_ex_expolygons(&lock_param.outlook);
                // Fill.cpp:581-583
                // C++: layerm.fill_surfaces.keep_type(SurfaceType::stInternal, exps);
                // (the two-argument keep_type overload is
                // `keep_type_collect_exps` in this crate)
                let mut exps: Vec<ExPolygon> = Vec::new();
                layerm
                    .fill_surfaces
                    .keep_type_collect_exps(SurfaceType::Internal, &mut exps);
                layerm.fill_surfaces.append(exps, SurfaceType::Internal);
            }
        }
    }
}

// Fill.cpp:983-1250 — `void Layer::make_ironing()`.
//
// The ironing parameters of one region (Fill.cpp:990-1054). `layerm` is the index of the region in
// `m_regions`.
#[derive(Debug, Clone, Copy)]
struct IroningParams {
    pattern: InfillPattern,
    extruder: i32,
    just_infill: bool,
    // Spacing of the ironing lines, also to calculate the extrusion flow from.
    line_spacing: f64,
    // Height of the extrusion, to calculate the extrusion flow from.
    height: f64,
    speed: f64,
    angle: f64,
    inset: f64,
    layerm: usize,
}

impl IroningParams {
    // Fill.cpp:1002-1032 `bool operator<(const IroningParams &rhs) const` (the pattern is not compared).
    fn less(&self, rhs: &IroningParams) -> bool {
        if self.extruder < rhs.extruder {
            return true;
        }
        if self.extruder > rhs.extruder {
            return false;
        }
        if (self.just_infill as i32) < (rhs.just_infill as i32) {
            return true;
        }
        if (self.just_infill as i32) > (rhs.just_infill as i32) {
            return false;
        }
        if self.line_spacing < rhs.line_spacing {
            return true;
        }
        if self.line_spacing > rhs.line_spacing {
            return false;
        }
        if self.height < rhs.height {
            return true;
        }
        if self.height > rhs.height {
            return false;
        }
        if self.speed < rhs.speed {
            return true;
        }
        if self.speed > rhs.speed {
            return false;
        }
        if self.angle < rhs.angle {
            return true;
        }
        if self.angle > rhs.angle {
            return false;
        }
        if self.inset < rhs.inset {
            return true;
        }
        if self.inset > rhs.inset {
            return false;
        }
        false
    }
    // Fill.cpp:1034-1037 `bool operator==(const IroningParams &rhs) const`
    fn equal(&self, rhs: &IroningParams) -> bool {
        self.extruder == rhs.extruder
            && self.just_infill == rhs.just_infill
            && self.line_spacing == rhs.line_spacing
            && self.height == rhs.height
            && self.speed == rhs.speed
            && self.angle == rhs.angle
            && self.pattern == rhs.pattern
            && self.inset == rhs.inset
    }
}

/// The filler of Fill.cpp:1104-1124: `Fill::new_from_type(ironing_params.pattern)`. The pin's ironing
/// patterns are ipRectilinear ("zig-zag") and ipConcentric (PrintConfig.cpp:4832-4843); any other value
/// runs the rectilinear filler, whose `fill_surface` the pin's types other than those share.
enum IroningFiller<'a> {
    Rectilinear(crate::fill::fill_rectilinear::FillRectilinear),
    Concentric(crate::fill::fill_concentric::FillConcentric<'a>, crate::fill::fill_base::Fill),
}

impl<'a> IroningFiller<'a> {
    // Fill.cpp:1104-1109, 1116-1123: new_from_type, set_bounding_box, layer_id, z, overlap = 0.
    fn new(pattern: InfillPattern, bbox: &crate::geometry::BoundingBox, layer_id: usize, z: f64) -> Self {
        let mut base = crate::fill::fill_base::Fill::new();
        base.set_bounding_box(bbox);
        base.layer_id = layer_id;
        base.z = z;
        base.overlap = 0.;
        if pattern == InfillPattern::Concentric {
            let c = crate::fill::fill_concentric::FillConcentric { spacing: base.spacing, loop_clipping: base.loop_clipping, print_config: None, print_object_config: None };
            IroningFiller::Concentric(c, base)
        } else {
            let mut r = crate::fill::fill_rectilinear::FillRectilinear::new();
            r.base = base;
            IroningFiller::Rectilinear(r)
        }
    }
    fn base_mut(&mut self) -> &mut crate::fill::fill_base::Fill {
        match self {
            IroningFiller::Rectilinear(r) => &mut r.base,
            IroningFiller::Concentric(_, b) => b,
        }
    }
    // `f->fill_surface(&surface_fill, fill_params)`: FillRectilinear::fill_surface (FillRectilinear.cpp:3075-3095)
    // or Fill::fill_surface of FillConcentric (FillBase.cpp:99-113).
    fn fill_surface(&mut self, surface: &crate::surface::Surface, params: &crate::fill::FillParams) -> Vec<crate::geometry::Polyline> {
        match self {
            IroningFiller::Rectilinear(r) => r.fill_surface(surface, params),
            IroningFiller::Concentric(c, b) => {
                c.spacing = b.spacing;
                c.loop_clipping = b.loop_clipping;
                c.fill_surface(surface, params, b.overlap)
            }
        }
    }
}

/// `config.ironing_type` of the pin (PrintConfig.hpp:1216, IroningType with NoIroning): this crate's
/// PrintRegionConfig parses "no ironing" into `ironing == false` and keeps an IroningType of three values.
fn region_ironing_type(config: &crate::region_config::PrintRegionConfig) -> crate::print_config::IroningType {
    use crate::print_config::IroningType as T;
    use crate::region_config::IroningType as R;
    if !config.ironing {
        return T::NoIroning;
    }
    match config.ironing_type {
        R::TopSurfaces => T::TopSurfaces,
        R::TopmostOnly => T::TopmostOnly,
        R::AllSolid => T::AllSolid,
    }
}

impl Layer {
    /// Fill.cpp:983-1250 — `void Layer::make_ironing()`.
    ///
    /// The multi-nozzle arm (Fill.cpp:1077-1081) reads the print's full config, which a Layer of this crate
    /// does not hold: [`Layer::make_ironing_with_full_config`] takes it; this one runs as a print without
    /// `multi_nozzle_diameter_mode`. `nozzle_diameter.get_at(extruder - 1)` (Fill.cpp:1131) is the
    /// PrintConfig's `nozzle_diameter`, the first extruder's: this crate's PrintConfig holds one.
    pub fn make_ironing(&mut self) -> crate::Result<()> {
        self.make_ironing_with_full_config(None);
        Ok(())
    }

    /// Fill.cpp:983-1250, the print's full config handed in for Fill.cpp:1077-1081.
    pub fn make_ironing_with_full_config(&mut self, full_print_config: Option<&crate::print_config::config_def::DynamicPrintConfig>) {
        use crate::clipper_utils::cpp::{DiffEx, IntersectionEx, Offset, UnionEx, UnionSafetyOffset, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT};
        use crate::clipper_utils::ApplySafetyOffset;
        use crate::geometry::{ExPolygon, ExPolygons, Polygon};
        use crate::print_config::IroningType;
        use crate::surface::Surface;

        let Some(object_config) = self.object_config.clone() else { return };
        let Some(print_config) = self.print_config.clone() else { return };
        // Fill.cpp:1056-1057
        let mut by_extruder: Vec<IroningParams> = Vec::new();
        let default_layer_height = object_config.layer_height;

        // Fill.cpp:1059-1093
        let has_upper = self.upper_layer_id.is_some();
        for (idx, layerm) in self.regions().iter().enumerate() {
            if layerm.slices.surfaces.is_empty() {
                continue;
            }
            let config = layerm.region().config();
            // This crate's config parses "no ironing" into `ironing == false` (region_config.rs).
            let ironing_type = region_ironing_type(config);
            let mut extruder: i32 = -1;
            if ironing_type != IroningType::NoIroning
                && (ironing_type == IroningType::AllSolid
                    || (config.top_solid_layers > 0 && (ironing_type == IroningType::TopSurfaces || (ironing_type == IroningType::TopmostOnly && !has_upper))))
            {
                if config.wall_filament == config.solid_infill_filament || config.perimeters == 0 {
                    // Iron the whole face.
                    extruder = config.solid_infill_filament as i32;
                } else {
                    // Iron just the infill.
                    extruder = config.solid_infill_filament as i32;
                }
            }
            if extruder != -1 {
                // Fill.cpp:1073-1076
                let mut inset = config.ironing_inset;
                // Fill.cpp:1077-1081
                if let Some(full) = full_print_config {
                    if crate::print_config::config_def::multi_nozzle_diameter_mode_enabled(full) {
                        let nozzle_diameter = crate::print::faithful::nozzle_diameter_for_filament(full, config.solid_infill_filament as u32) as f64;
                        // Fill.cpp 1111 (7aff212): `multi_nozzle_ironing_inset(this->object()->print()->full_print_config(), ...)`
                        inset = crate::print_config::config_def::throw_configuration_error(
                            crate::print_config::config_def::multi_nozzle_ironing_inset(full, nozzle_diameter, inset),
                        );
                    }
                }
                by_extruder.push(IroningParams {
                    pattern: config.ironing_pattern,
                    extruder,
                    //TODO just_infill is currently not used.
                    just_infill: false,
                    line_spacing: config.ironing_spacing,
                    inset,
                    // Fill.cpp:1082 default_layer_height * 0.01 * config.ironing_flow
                    height: default_layer_height * 0.01 * config.ironing_flow,
                    speed: config.ironing_speed,
                    // Fill.cpp:1084 (int(ironing_direction + infill_direction) % 180) * M_PI / 180.
                    angle: (((config.ironing_direction + config.fill_angle) as i32) % 180) as f64 * std::f64::consts::PI / 180.,
                    layerm: idx,
                });
            }
        }
        // Fill.cpp:1094 std::sort(by_extruder.begin(), by_extruder.end());
        crate::clipper::libcxx_sort(&mut by_extruder, |a, b| a.less(b));

        // Fill.cpp:1096-1109
        let mut fill_params = crate::fill::FillParams::default();
        fill_params.density = 1.;
        fill_params.monotonic = true;
        fill_params.extrusion_role = ExtrusionRole::Ironing;
        let bbox = self.object_bounding_box.clone().unwrap_or_default();
        let layer_id = self.id();
        let print_z = self.print_z;
        let mut f_pattern = InfillPattern::Rectilinear;
        let mut f = IroningFiller::new(f_pattern, &bbox, layer_id, print_z);
        let mut i = 0usize;
        while i < by_extruder.len() {
            // Find span of regions equivalent to the ironing operation.
            let ironing_params = by_extruder[i];
            // Fill.cpp:1114-1124 Create the filler object.
            if f_pattern != ironing_params.pattern {
                f_pattern = ironing_params.pattern;
                f = IroningFiller::new(f_pattern, &bbox, layer_id, print_z);
            }
            // Fill.cpp:1126-1127
            let mut j = i + 1;
            while j < by_extruder.len() && ironing_params.equal(&by_extruder[j]) {
                j += 1;
            }

            // Fill.cpp:1130-1191 Create the ironing extrusions for regions <i, j)
            let mut ironing_areas: ExPolygons = ExPolygons::new();
            let nozzle_dmr = print_config.nozzle_diameter;
            if ironing_params.just_infill {
                //TODO just_infill is currently not used.
            } else {
                // Infill and perimeter.
                // Merge top surfaces with the same ironing parameters.
                let mut polys: Vec<Polygon> = Vec::new();
                let mut infills: Vec<Polygon> = Vec::new();
                let mut void_fill_areas: Vec<Polygon> = Vec::new();
                for k in i..j {
                    let layerm = &self.regions()[by_extruder[k].layerm];
                    let region_config = layerm.region().config();
                    let region_ironing_type = region_ironing_type(region_config);
                    // Fill.cpp:1145-1149
                    for surface in &layerm.fill_surfaces.surfaces {
                        if surface.surface_type == SurfaceType::InternalVoid {
                            void_fill_areas.extend(surface.expolygon.to_polygons());
                        }
                    }
                    // Fill.cpp:1150-1162
                    let iron_everything = region_ironing_type == IroningType::AllSolid;
                    let mut iron_completely = iron_everything;
                    if iron_everything {
                        // Check whether there is any non-solid hole in the regions.
                        let internal_infill_solid = region_config.fill_density > 0.95;
                        for surface in &layerm.fill_surfaces.surfaces {
                            if (!internal_infill_solid && surface.surface_type == SurfaceType::Internal)
                                || surface.surface_type == SurfaceType::InternalBridge
                                || surface.surface_type == SurfaceType::InternalVoid
                            {
                                // Some fill region is not quite solid. Don't iron over the whole surface.
                                iron_completely = false;
                                break;
                            }
                        }
                    }
                    // Fill.cpp:1163-1173
                    if iron_completely {
                        // Iron everything. This is likely only good for solid transparent objects.
                        for surface in &layerm.slices.surfaces {
                            polys.extend(surface.expolygon.to_polygons());
                        }
                    } else {
                        for surface in &layerm.slices.surfaces {
                            if (surface.surface_type == SurfaceType::Top && region_config.top_solid_layers > 0)
                                || (iron_everything && surface.surface_type == SurfaceType::Bottom && region_config.bottom_solid_layers > 0)
                            {
                                // stBottomBridge is not being ironed on purpose, as it would likely destroy the bridges.
                                polys.extend(surface.expolygon.to_polygons());
                            }
                        }
                    }
                    // Fill.cpp:1174-1180
                    if iron_everything && !iron_completely {
                        // Add solid fill surfaces.
                        for surface in &layerm.fill_surfaces.surfaces {
                            if surface.surface_type == SurfaceType::InternalSolid || surface.surface_type == SurfaceType::SubTop {
                                infills.extend(surface.expolygon.to_polygons());
                            }
                        }
                    }
                }
                // Fill.cpp:1183-1190
                if !infills.is_empty() || j > i + 1 {
                    // Ironing over more than a single region or over solid internal infill.
                    if !infills.is_empty() {
                        polys.append(&mut infills);
                    }
                    polys = UnionSafetyOffset::union_safety_offset(polys.as_slice());
                }
                // Fill.cpp:1191-1196 Trim the top surfaces with half the nozzle diameter.
                let ironing_areas_offset: f64 = if ironing_params.inset == 0. {
                    ((0.5 * nozzle_dmr) / crate::libslic3r::scaling_factor()) as f32 as f64
                } else {
                    ironing_params.inset / crate::libslic3r::scaling_factor()
                };
                let trimmed: Vec<Polygon> = Offset::offset(self.lslices.as_slice(), (-ironing_areas_offset) as f32, DEFAULT_JOIN_TYPE, DEFAULT_MITER_LIMIT);
                ironing_areas = IntersectionEx::intersection_ex(polys.as_slice(), trimmed.as_slice(), ApplySafetyOffset::No);
                if !void_fill_areas.is_empty() {
                    let voids: ExPolygons = UnionEx::union_ex(void_fill_areas.as_slice(), crate::clipper::PolyFillType::pftNonZero);
                    ironing_areas = DiffEx::diff_ex(ironing_areas.as_slice(), voids.as_slice(), ApplySafetyOffset::No);
                }
            }

            // Fill.cpp:1199-1206 Create the filler object.
            {
                let b = f.base_mut();
                b.spacing = ironing_params.line_spacing;
                b.angle = ironing_params.angle as f32;
                b.link_max_length = ((3. * b.spacing) / crate::libslic3r::scaling_factor()) as Coord;
            }
            let spacing = ironing_params.line_spacing;
            let extrusion_height = ironing_params.height * spacing / nozzle_dmr;
            let extrusion_width = Flow::rounded_rectangle_extrusion_width_from_spacing(nozzle_dmr as f32 as f64, extrusion_height as f32 as f64) as f32;
            let flow_mm3_per_mm = nozzle_dmr * extrusion_height;
            // Fill.cpp:1207-1229
            let mut surface_fill = Surface::new(SurfaceType::Top, ExPolygon::default());
            for expoly in ironing_areas.into_iter() {
                surface_fill.expolygon = expoly;
                let polylines = f.fill_surface(&surface_fill, &fill_params);
                if !polylines.is_empty() {
                    // Save into layer.
                    let mut eec = crate::extrusion_entity::ExtrusionEntityCollection::new();
                    // Don't sort the ironing infill lines as they are monotonicly ordered.
                    eec.no_sort = true;
                    crate::extrusion_entity::extrusion_entities_append_paths(&mut eec.entities, polylines, ExtrusionRole::Ironing, flow_mm3_per_mm, extrusion_width, extrusion_height as f32);
                    let layerm = ironing_params.layerm;
                    self.regions_mut()[layerm].fills.entities.push(crate::extrusion_entity::ExtrusionEntityType::Collection(Box::new(eec)));
                }
            }
            // Regions up to j were processed.
            i = j;
        }
    }
}

// ---------------------------------------------------------------------------
// BLOCKED symbols (not ported here)
// ---------------------------------------------------------------------------
//
// The following `Fill.cpp` symbols require infrastructure that does not yet
// exist in this Rust crate and therefore cannot be ported faithfully without
// fabricating behavior. They are intentionally left unported. The config
// hierarchy (layer.object().print().config() / layerm.region().config())
// is WIRED and is no longer a blocker for any of them.
//
// - export_group_fills_to_svg (Fill.cpp:551-570)
//     Debug-only (SLIC3R_DEBUG_SLICE_PROCESSING), depends on SVG + surface
//     type legend helpers; not part of byte-exact G-code output.
//
// - Layer::make_fills (Fill.cpp:588-770)
// - Layer::make_ironing (Fill.cpp:879-1103)
//
// R717 CORRECTION: `Layer::generate_sparse_infill_polylines_for_anchoring`
// (Fill.cpp:772-875) was listed here as BLOCKED and is NOT — it is ported at
// `layer.rs::generate_sparse_infill_polylines_for_anchoring` and is LIVE:
// `print_object.rs` calls it to build `lower_sparse_polys`, which is threaded
// into `make_fills` exactly as C++ does at Fill.cpp:669. R717 nearly built a
// round on the stale entry; a comment is a carried claim like any other.
//     BLOCKED on the virtual Fill dispatch infrastructure: a Fill base type
//     with Fill::new_from_type (FillBase.cpp:33-67) returning concrete
//     fillers (FillConcentricInternal, FillLightning::Filler,
//     FillMonotonicLineWGapFill, FillFloatingConcentric, ...) behind a
//     common fill_surface / fill_surface_extrusion interface
//     (FillBase.cpp:94-172), plus the FillAdaptive::Octree /
//     FillLightning::Generator inputs. The crate currently has standalone
//     per-pattern fillers without the polymorphic base; a divergent
//     simplified make_fills lives in layer.rs (Layer::make_fills) driving
//     the group_fills above (R926, FILL_GROUP_PIN; `FILL_GROUP_PIN=0` is the
//     earlier grouping of fill/mod.rs).

/// FILL_GROUP_PIN: the list of `group_fills` (Fill.cpp:193-639, the port above, equal to the pin on
/// the vectors of `tests/fill_native_parity.rs`) in the form the consumers of `layer.rs` read
/// (`Layer::make_fills`, `Layer::generate_sparse_infill_polylines_for_anchoring`), which were
/// written against `crate::fill::SurfaceFillParams` (fill/mod.rs). Every field the pin's
/// `SurfaceFillParams` (Fill.cpp:23-142) holds is taken from the port; the ones whose unit or
/// meaning differs in the consumers are converted here and nowhere else:
///   * `pattern`, `skin_pattern`, `skeleton_pattern`: `print_config::InfillPattern` to the fill
///     module's enum (`From`, fill/mod.rs: ipConcentricInternal becomes its `Concentric`, which the
///     consumers hand to FillConcentricInternal).
///   * `sparse_pattern` (not a field of the pin): the pin's `params.pattern` of a surface that is
///     not solid (Fill.cpp:239), which the consumers read to tell ipZigZag, ipCrossZag and
///     ipLockedZag from ipRectilinear.
///   * `angle`: the pin holds radians (Fill.cpp:294, 526), the consumers read the region's
///     `infill_direction` in degrees and convert at each use; both pin sites take the angle of the
///     region `region_id` names, so the degrees are read from that region.
///   * `overlap`: `group_fills` of the pin never sets it (0); the consumers of layer.rs do not read
///     `params.overlap`. It keeps the value
///     the earlier grouping gave (the region's `infill_overlap`).
///   * `conformal_*`: the port's params do not hold Fill.cpp:240-250 yet; computed here as the
///     earlier grouping did (fill/mod.rs), from the region `region_id` names.
/// `monotonic_travel_into_wall` of the pin has no field in the consumers' struct and is dropped.
pub fn group_fills_for_consumers(
    layer: &Layer,
    lower_internal_areas: &[ExPolygon],
    lock_param: &mut LockRegionParam,
    object_base_z: f64,
) -> crate::Result<Vec<crate::fill::SurfaceFill>> {
    let fills =
        group_fills_with_lower_internal_areas(layer, lower_internal_areas, lock_param, object_base_z)?;
    let mut out: Vec<crate::fill::SurfaceFill> = Vec::with_capacity(fills.len());
    for sf in fills {
        let p = &sf.params;
        let region_config = layer.regions().get(sf.region_id).map(|layerm| layerm.region().config());
        let is_solid = sf.surface.is_solid();
        // Fill.cpp:240-250
        let conformal_infill = region_config.map_or(false, |c| c.conformal_infill) && !is_solid;
        let mut conformal_stagger = match region_config {
            Some(c) if conformal_infill => c.conformal_stagger,
            _ => crate::print_config::ConformalStagger::None,
        };
        if conformal_stagger == crate::print_config::ConformalStagger::HalfStep {
            conformal_stagger = crate::print_config::ConformalStagger::Alternate;
        } else if conformal_stagger == crate::print_config::ConformalStagger::Orthogonal {
            conformal_stagger = crate::print_config::ConformalStagger::None;
        }
        let conformal_config = region_config.filter(|_| conformal_infill);
        let params = crate::fill::SurfaceFillParams {
            extruder: p.extruder,
            pattern: p.pattern.into(),
            skin_pattern: p.skin_pattern.into(),
            skeleton_pattern: p.skeleton_pattern.into(),
            sparse_pattern: if is_solid { None } else { Some(p.pattern) },
            // Fill.cpp:28: the pattern as it stands after the narrow block (ipConcentric and
            // ipConcentricInternal are one variant of the consumers' enum).
            pin_pattern: Some(p.pattern),
            spacing: p.spacing,
            overlap: region_config.map_or(p.overlap, |c| c.infill_overlap),
            angle: match region_config {
                Some(c) => c.fill_angle as f32,
                // Fill.cpp:519-533: the fill made for the internal voids has no region_id
                // (size_t(-1)) and the angle of a region chosen there (Fill.cpp:501-508, 526):
                // the degrees of the first region whose angle gives the pin's radians.
                None => layer
                    .regions()
                    .iter()
                    .map(|layerm| layerm.region().config().fill_angle)
                    .find(|a| deg2rad(*a) as f32 == p.angle)
                    .map_or((p.angle as f64).to_degrees() as f32, |a| a as f32),
            },
            bridge: p.bridge,
            bridge_angle: p.bridge_angle,
            density: p.density,
            multiline: p.multiline,
            anchor_length: p.anchor_length,
            anchor_length_max: p.anchor_length_max,
            flow: p.flow.clone(),
            extrusion_role: p.extrusion_role,
            idx: p.idx,
            sparse_infill_speed: p.sparse_infill_speed,
            top_surface_speed: p.top_surface_speed,
            solid_infill_speed: p.solid_infill_speed,
            infill_shift_step: p.infill_shift_step,
            infill_rotate_step: p.infill_rotate_step,
            symmetric_infill_y_axis: p.symmetric_infill_y_axis,
            lattice_angle_1: p.lattice_angle_1,
            lattice_angle_2: p.lattice_angle_2,
            conformal_infill,
            conformal_stagger,
            conformal_link_keep_layers: conformal_config
                .map_or(1, |c| c.conformal_link_keep_layers),
            conformal_link_flip_layers: conformal_config
                .map_or(0, |c| c.conformal_link_flip_layers),
            conformal_pole: conformal_config
                .map_or(crate::print_config::ConformalPole::Layer, |c| c.conformal_pole),
            conformal_ray_count: conformal_config.map_or(0, |c| c.conformal_ray_count),
            conformal_hub_radius: conformal_config
                .map_or(0.0, |c| c.conformal_hub_radius as f32),
        };
        let mut fill = crate::fill::SurfaceFill::new(params);
        fill.region_id = sf.region_id;
        fill.surface = sf.surface;
        fill.expolygons = sf.expolygons;
        fill.region_id_group = sf.region_id_group;
        fill.no_overlap_expolygons = sf.no_overlap_expolygons;
        out.push(fill);
    }
    Ok(out)
}
