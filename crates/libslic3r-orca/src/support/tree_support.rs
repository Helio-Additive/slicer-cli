//! Support/TreeSupport.cpp: the overhangs of every tree style, and the slim, strong and hybrid trees (the organic trees
//! are TreeSupport3D.cpp). The struct is the shared crate's `TreeSupport`; the members OrcaSlicer's lacks stay at their
//! defaults. The functions that do as Bambu Studio's are called in the shared crate.

mod contact_points;
mod draw_circles;
mod drop_nodes;
mod toolpaths;

use super::belt_floor_context::BeltFloorContext;
use super::support_common::build_plate_tilt_slope;
use super::support_parameters::SupportParameters;
use crate::print::is_tree;
use crate::print_config::enums::SupportMaterialStyle;
use libslic3r::clipper::JoinType;
use libslic3r::config::{ConfigEnum, ConfigOptionFloat};
use libslic3r::geometry::{ExPolygon, ExPolygons, Point, Polygon, Polygons, Polyline, Polylines};
use libslic3r::libslic3r::{scaling_factor, PointRound, EPSILON};
use libslic3r::print::faithful as pf;
use libslic3r::print_config::config_def::is_auto;
use libslic3r::print_config::enums::{SupportMaterialPattern, SupportType};
use libslic3r::print_config::InfillPattern;
use libslic3r::support::support_common::cu;
use libslic3r::support::support_material::material::SupportFloor;
use libslic3r::support::tree_support::{
    append, cx, multipoint_distance_to, point_from_f64, print_object_remove_bridges_from_contacts_with_flow, to_polygons, BBoxCpp, TreeSupport, TreeSupport3DGenerator, TreeSupportData,
};
use libslic3r::support_merge_plan::SupportMergePlan;
use libslic3r::{Coord, Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::support::tree_support as sm;
use rayon::prelude::*;
use std::collections::{BTreeMap, HashMap};

/// TreeSupport.hpp:466 `const coordf_t MIN_BRANCH_RADIUS = 0.4;`
const MIN_BRANCH_RADIUS: f64 = 0.4;
/// libslic3r.h `static constexpr float g_config_tree_support_collision_resolution = 0.2;`
const G_CONFIG_TREE_SUPPORT_COLLISION_RESOLUTION: f32 = 0.2;
/// libslic3r.h `static constexpr bool g_config_support_sharp_tails = true;`
const G_CONFIG_SUPPORT_SHARP_TAILS: bool = true;

/// `enum OverhangType` of TreeSupport.hpp as `Layer::loverhangs_with_type` carries it (`overhang_types` of the C++).
pub mod overhang_type {
    pub const DETECTED: i32 = 0;
    pub const ENFORCED: i32 = 1;
    pub const SHARP_TAIL: i32 = 2;
}

/// libslic3r.h `#define scale_(val) ((val) / SCALING_FACTOR)`
fn scale_(val: f64) -> f64 {
    val / scaling_factor()
}

/// `offset_ex(expolygons, delta)` with the defaults of ClipperUtils.hpp
fn offset_ex(expolygons: &[ExPolygon], delta: f64) -> ExPolygons {
    cx::offset_ex(expolygons, delta as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT)
}

/// `offset_ex(expolygon, delta)` with the defaults of ClipperUtils.hpp
fn offset_ex_of(expolygon: &ExPolygon, delta: f64) -> ExPolygons {
    cx::offset_ex_expolygon(expolygon, delta as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT)
}

/// Polygon.hpp `inline Polylines to_polylines(const Polygons &polys)`: every polygon closed.
fn to_polylines(polygons: &[Polygon]) -> Polylines {
    let closed = |polygon: &Polygon| {
        let mut points = polygon.points.clone();
        points.extend(polygon.points.first().copied());
        Polyline::from_points(points)
    };
    polygons.iter().map(closed).collect()
}

/// `BeltFloorContext::init(m_slicing_params, *m_print_config)`: the belt in the frame of the layers.
fn belt_floor(this: &TreeSupport<'_>) -> Option<BeltFloorContext> {
    BeltFloorContext::new(&this.m_slicing_params.belt_floor, this.m_print.config())
}

/// TreeSupport.cpp:719-725 `bool TreeSupport::belt_node_landed(const Point &pos_slicing, double radius, double print_z) const`
fn belt_node_landed(belt: &BeltFloorContext, pos_slicing: Point, radius: f64, print_z: f64) -> bool {
    print_z <= (-belt.shear_factor.abs()).mul_add(radius.max(0.), belt.floor_print_z(pos_slicing))
}

/// TreeSupport.cpp:727-736 `bool TreeSupport::belt_polygon_landed(const ExPolygon &poly, double print_z) const`
fn belt_polygon_landed(belt: &BeltFloorContext, poly: &ExPolygon, print_z: f64) -> bool {
    print_z <= poly.contour.points.iter().fold(f64::MAX, |min_floor, &pt| min_floor.min(belt.floor_print_z(pt)))
}

/// TreeSupport.cpp:672-707 `TreeSupport::TreeSupport(PrintObject& object, const SlicingParameters &slicing_params)`.
/// `object.print()` is `print`; `bed_shape_with_excluded_area` is `get_bed_shape_with_excluded_area(*m_print_config)`.
/// `m_ts_data` is made by `generate()`.
pub fn tree_support_new<'a>(object: &'a mut pf::PrintObject, print: &'a pf::Print, support_params: SupportParameters, bed_shape_with_excluded_area: &Polygon) -> TreeSupport<'a> {
    let slicing_params = object.slicing_parameters().clone();
    let mut m_support_params = support_params.shared;
    let object_config = object.config();
    let support_type = object_config.int("support_type");
    let style = m_support_params.support_style;

    let mut support_pattern = object_config.int("support_base_pattern");
    if style == SupportMaterialStyle::SmsTreeHybrid as i32 && support_pattern == SupportMaterialPattern::SmpDefault as i32 {
        support_pattern = SupportMaterialPattern::SmpRectilinear as i32;
    }
    if support_pattern == SupportMaterialPattern::SmpLightning as i32 {
        m_support_params.base_fill_pattern = InfillPattern::Lightning;
    }

    let mut m_machine_border = ExPolygon::default();
    m_machine_border.contour = bed_shape_with_excluded_area.clone();
    let plate_offset = print.get_plate_origin();
    // align with the centered object in current plate (may not be the 1st plate, so need to add the plate offset)
    let shift = object.instances()[0].shift;
    let offset = point_from_f64(scale_(plate_offset[0]), scale_(plate_offset[1]));
    m_machine_border.translate(Point::new(offset.x - shift.x, offset.y - shift.y));

    let mut top_z_distance = object_config.float("support_top_z_distance") as f32;
    if top_z_distance as f64 > EPSILON {
        top_z_distance = top_z_distance.max(slicing_params.min_layer_height as f32);
    }

    TreeSupport {
        avg_node_per_layer: 0,
        nodes_angle: 0.0,
        has_sharp_tails: false,
        has_cantilever: false,
        max_cantilever_dist: 0.0,
        support_type,
        m_print_config: print.config(),
        m_machine_border,
        m_vertical_enforcer_points: Vec::new(),
        contact_nodes: Vec::new(),
        m_ts_data: TreeSupportData::default(),
        m_print: print,
        m_support_params,
        m_support_merge_plan: SupportMergePlan::default(),
        m_raft_layers: slicing_params.base_raft_layers + slicing_params.interface_raft_layers,
        m_highest_overhang_layer: 0,
        m_spanning_trees: Vec::new(),
        do_not_mover_under_mm: 2.0,
        base_radius: MIN_BRANCH_RADIUS.max(object_config.float("tree_support_branch_diameter") / 2.),
        // TreeSupport.hpp of OrcaSlicer has no tip radius: its branches start at MIN_BRANCH_RADIUS.
        tip_radius: MIN_BRANCH_RADIUS,
        diameter_angle_scale_factor: (object_config.float("tree_support_branch_diameter_angle") * std::f64::consts::PI / 180.).clamp(0., 0.5 * std::f64::consts::PI - EPSILON),
        // TreeSupport.hpp:474 `const double minimum_roof_area{SQ(scaled<double>(1.))};`
        minimum_roof_area: scale_(1.) * scale_(1.),
        top_z_distance,
        m_top_z_outlines: Vec::new(),
        m_top_z_max: top_z_distance,
        is_strong: is_tree(support_type) && style == SupportMaterialStyle::SmsTreeStrong as i32,
        is_slim: is_tree(support_type) && style == SupportMaterialStyle::SmsTreeSlim as i32,
        // by default tree support needs no infill, unless it's tree hybrid which contains normal nodes.
        with_infill: support_pattern != SupportMaterialPattern::SmpNone as i32 && support_pattern != SupportMaterialPattern::SmpDefault as i32,
        m_fold_carriers: Vec::new(),
        m_fold_slab_of_layer: Vec::new(),
        m_base_only_fold_layers: Vec::new(),
        generator: None,
        print_z_to_lightninglayer: HashMap::new(),
        lightning_support_generator: Some(Box::new(sm::LightningSupportGenerator)),
        lightning_contours: Vec::new(),
        lightning_overhangs: Vec::new(),
        lightning_support_density: 0.0,
        canceled: Box::new(|| false),
        layer_sharp_tails: Vec::new(),
        layer_sharp_tails_height: Vec::new(),
        layer_cantilevers: Vec::new(),
        custom_facets_projector: Some(Box::new(libslic3r_snapmaker::print_object::PaintedSupports)),
        support_base_width: ConfigOptionFloat::with_value(0.),
        preset_nozzle_diameter: 0.,
        multi_nozzle_diameter_mode: false,
        m_raft_only_overhangs: Vec::new(),
        m_xy_ramp: false,
        m_ramp_collision_cache: Default::default(),
        m_ramp_draw_collision_cache: Default::default(),
        m_first_support_layer_z: 0.,
        m_slicing_params: slicing_params,
        m_object: object,
    }
}

/// TreeSupport.cpp:1943-1998 `void TreeSupport::generate()`. `tree_support_3d` is `generate_tree_support_3D()` of the
/// organic style, `support_params` the object's `SupportParameters` (the constructor's changes are in `m_support_params`).
pub fn generate(this: &mut TreeSupport<'_>, support_params: &SupportParameters, tree_support_3d: &dyn TreeSupport3DGenerator) -> Result<()> {
    if this.m_support_params.support_style == SupportMaterialStyle::SmsTreeOrganic as i32 {
        return tree_support_3d.generate_tree_support_3d(this);
    }
    let print = this.m_print;
    let status = |percent: i32, text: &str| print.base.base.set_status(percent, text, 0, -1);

    // Generate overhang areas
    status(55, "Generating support");
    detect_overhangs(this, false)?;
    sm::pp_overhangs(this);

    contact_points::create_tree_support_layers(this);
    this.m_ts_data = sm::alloc_tree_support_preview_cache(this.m_object);
    this.m_ts_data.is_slim = this.is_slim;

    status(56, "Support: generate contact points");
    contact_points::generate_contact_points(this);
    sm::pp_nodes("ts_contact", this);

    this.m_ts_data.layer_heights = contact_points::plan_layer_heights(this);
    sm::pp_layer_heights(this);
    sm::pp_nodes("ts_contact2", this);

    //Drop nodes to lower layers.
    status(60, "Generating support");
    drop_nodes::drop_nodes(this);
    sm::pp_nodes("ts_drop", this);

    sm::smooth_nodes(this);
    sm::pp_nodes("ts_smooth", this);

    //Generate support areas.
    status(65, "Generating support");
    draw_circles::draw_circles(this)?;
    sm::pp_areas(this);

    status(70, "Generating support");
    toolpaths::generate_toolpaths(this, support_params).map_err(Error::Flow)
}

/// TreeSupport.cpp:792-879 `struct OverhangCluster` of detect_overhangs(): for small overhang removal.
struct OverhangCluster {
    /// `std::map<int, const ExPolygon*> layer_overhangs`: `emplace` keeps the first overhang of a layer.
    layer_overhangs: BTreeMap<i32, ExPolygon>,
    merged_poly: ExPolygons,
    merged_bbox: BBoxCpp,
    min_layer: i32,
    max_layer: i32,
    is_cantilever: bool,
    is_sharp_tail: bool,
    is_small_overhang: bool,
}

impl OverhangCluster {
    /// `OverhangCluster(const ExPolygon* expoly, int layer_nr)`: grown by `offset`, which is still zero.
    fn new(expoly: &ExPolygon, layer_nr: i32) -> Self {
        let mut this = OverhangCluster {
            layer_overhangs: BTreeMap::new(),
            merged_poly: Vec::new(),
            merged_bbox: BBoxCpp::new(),
            min_layer: 10_000_000,
            max_layer: 0,
            is_cantilever: false,
            is_sharp_tail: false,
            is_small_overhang: false,
        };
        let dilated = offset_ex_of(expoly, 0.);
        let bbox = BBoxCpp::of_expolygons(&dilated);
        this.take(expoly, layer_nr, &dilated, &bbox);
        this
    }

    /// What `push_back` and `push_back_if_intersects` do with an overhang that belongs to the cluster.
    fn take(&mut self, expoly: &ExPolygon, layer_nr: i32, dilated: &[ExPolygon], bbox: &BBoxCpp) {
        self.layer_overhangs.entry(layer_nr).or_insert_with(|| expoly.clone());
        if !dilated.is_empty() {
            self.merged_poly = cx::union_ex_2(&self.merged_poly, dilated);
        }
        self.min_layer = self.min_layer.min(layer_nr);
        self.max_layer = self.max_layer.max(layer_nr);
        self.merged_bbox.merge(bbox);
    }

    /// `bool push_back_if_intersects(const ExPolygon& region, int layer_nr, coordf_t offset)`: it's basically the
    /// combination of push_back and intersects, but saves an offset_ex.
    fn push_back_if_intersects(&mut self, region: &ExPolygon, layer_nr: i32, offset: f64) -> bool {
        if layer_nr < 1 {
            return false;
        }
        let Some(overhang) = self.layer_overhangs.get(&(layer_nr - 1)) else { return false };
        let dilated = offset_ex_of(region, offset);
        if dilated.is_empty() {
            return false;
        }
        let bbox = BBoxCpp::of_expolygons(&dilated);
        if !self.merged_bbox.overlap(&bbox) || !cx::overlaps_expolygons(std::slice::from_ref(overhang), &dilated) {
            return false;
        }
        self.take(region, layer_nr, &dilated, &bbox);
        true
    }
}

/// TreeSupport.cpp:880-895 the lambda `find_and_insert_cluster` of detect_overhangs(): the index of the cluster.
fn find_and_insert_cluster(clusters: &mut Vec<OverhangCluster>, region: &ExPolygon, layer_nr: i32, offset: f64) -> usize {
    if let Some(i) = clusters.iter_mut().position(|cluster| cluster.push_back_if_intersects(region, layer_nr, offset)) {
        return i;
    }
    clusters.push(OverhangCluster::new(region, layer_nr));
    clusters.len() - 1
}

/// TreeSupport.cpp:1014-1041: whether an island grown a little meets one of the islands below. Each island is tested only
/// against the lower islands whose box meets its own, cut to the island's box first.
fn overlaps_nearby(expanded: &[ExPolygon], lower: &[ExPolygon], lower_bboxes: &[BBoxCpp]) -> bool {
    let bbox = BBoxCpp::of_expolygons(expanded);
    let lower_nearby: Vec<&ExPolygon> = lower.iter().zip(lower_bboxes).filter(|(_, b)| b.overlap(&bbox)).map(|(expoly, _)| expoly).collect();
    // `a_bbox.inflated(SCALED_EPSILON)`: `Point v(delta, delta)` rounds
    let eps = scale_(EPSILON).point_round() as Coord;
    for a in expanded.iter().filter(|a| !a.contour.points.is_empty()) {
        let a_bbox = BBoxCpp::of_expolygon(a);
        let mut inflated = libslic3r::support::tree_support::get_extents_expolygons(std::slice::from_ref(a));
        inflated.min = Point::new(inflated.min.x - eps, inflated.min.y - eps);
        inflated.max = Point::new(inflated.max.x + eps, inflated.max.y + eps);
        for &b in &lower_nearby {
            if b.contour.points.is_empty() || !BBoxCpp::of_expolygon(b).overlap(&a_bbox) {
                continue;
            }
            let b_near = cx::clip_clipper_polygons_with_subject_bbox(std::slice::from_ref(b), &inflated);
            if !cx::intersection_pl(&to_polylines(&b_near), a).is_empty() || cx::contains(b, &a.contour.points[0], true) {
                return true;
            }
        }
    }
    false
}

/// TreeSupport.cpp:738-1330 `void TreeSupport::detect_overhangs(bool check_support_necessity)`.
///
/// The sharp tails, their heights and the cantilevers of the layers are `layer_sharp_tails`, `layer_sharp_tails_height`
/// and `layer_cantilevers` of the tree support, by the index of the layer (see the shared crate's detect_overhangs()).
///
/// FIDELITY-NOTE: the tbb::parallel_for loops run in layer order, what the C++ does on one thread; the main loop turns the
/// sharp tail detection and the small overhang removal off for the layers after one with more than 100 overhangs (or after
/// 30 seconds), so its result depends on that order.
pub fn detect_overhangs(this: &mut TreeSupport<'_>, check_support_necessity: bool) -> Result<()> {
    let tree_support_enable = this.m_object.config().boolean("enable_support") && is_tree(this.m_object.config().int("support_type"));
    if !tree_support_enable && !check_support_necessity {
        return Ok(());
    }

    let layer_count = this.m_object.layer_count();
    // Clear and create Tree Support Layers
    // m_object->clear_support_layers(); the preview cache is `m_ts_data`, made again by generate().
    if this.m_object.m_shared_object.is_none() {
        this.m_object.m_support_layers.clear();
        this.layer_sharp_tails.clear();
        this.layer_sharp_tails_height.clear();
        this.layer_cantilevers.clear();
    }
    this.layer_sharp_tails.resize(layer_count, Vec::new());
    this.layer_sharp_tails_height.resize(layer_count, Vec::new());
    this.layer_cantilevers.resize(layer_count, Vec::new());

    let config = this.m_object.config();
    let stype = this.support_type;
    let auto = is_auto(SupportType::from_int(stype));
    let radius_sample_resolution = G_CONFIG_TREE_SUPPORT_COLLISION_RESOLUTION as f64;
    let nozzle_diameter = this.m_print.config().float_at("nozzle_diameter", 0);
    let extrusion_width = config.float_or_percent("line_width").get_abs_value(nozzle_diameter);
    let extrusion_width_scaled = scale_(extrusion_width);
    let max_bridge_length = scale_(config.float("max_bridge_length"));
    let support_critical_regions_only = config.boolean("support_critical_regions_only");
    let mut config_remove_small_overhangs = config.boolean("support_remove_small_overhang");
    let mut config_detect_sharp_tails = G_CONFIG_SUPPORT_SHARP_TAILS;
    // `layer_nr > enforce_support_layers` and `layer_nr < enforce_support_layers`: the int converted to size_t
    let enforce_support_layers = config.int("enforce_support_layers") as i64 as usize;
    let length_thresh_well_supported = scale_(6.);
    const SHARP_TAIL_MAX_SUPPORT_HEIGHT: f64 = 16.;
    // +1 makes the threshold inclusive
    let support_threshold_angle = config.int("support_threshold_angle");
    let thresh_angle: f64 = if support_threshold_angle as f64 > EPSILON { (support_threshold_angle + 1) as f64 } else { 30. };
    let thresh_angle = thresh_angle.min(89.); // should be smaller than 90
    let threshold_rad = std::f64::consts::PI * thresh_angle / 180.0;
    let thick_bridges = config.boolean("thick_bridges");
    // Build plate tilt: compute per-layer XY shift for tilted gravity direction
    let tilt_slope = build_plate_tilt_slope(this.m_print.config());
    let has_tilt = tilt_slope.0.abs().max(tilt_slope.1.abs()) > EPSILON;
    // Belt printers: the object is turned by the belt angle before slicing, so a wall that is vertical in the world advances by one
    // layer height per layer in the sliced frame. The direction of the shift above has to follow the belt shear.
    let belt = belt_floor(this);
    // FIXME this is a fudge constant!
    let support_tree_tip_diameter = 0.8;
    let enforcer_overhang_offset = scale_(support_tree_tip_diameter);

    if !is_tree(stype) {
        return Ok(());
    }

    this.max_cantilever_dist = 0.;
    this.m_highest_overhang_layer = 0;

    // calc the extrudable expolygons of each layer
    for layer in &mut this.m_object.m_layers {
        // Filter out areas whose diameter that is smaller than extrusion_width, but we don't want to lose any details.
        let opened = cx::offset2_ex(&layer.lslices, (-extrusion_width_scaled / 2.) as f32, extrusion_width_scaled as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
        layer.lslices_extrudable = cx::intersection_ex(&layer.lslices, &opened);
        layer.loverhangs.clear();
        layer.loverhangs_with_type.clear();
    }

    let t0 = std::time::Instant::now();
    // main part of overhang detection can be parallel
    // One worker of the C++ takes the layers in order, and a layer with more than 100 overhangs ends the detection of sharp tails
    // for those after it. So the overhangs of all layers come first here, then what is made of them.
    let layers = &this.m_object.m_layers[..];
    let lower_offset_of = |layer_nr: usize, lower_layer: &libslic3r::layer::Layer| {
        if layer_nr < enforce_support_layers {
            -0.15 * extrusion_width
        } else {
            (lower_layer.height as f32) as f64 / threshold_rad.tan()
        }
    };
    let overhangs_of_layer = |layer_nr: usize| -> (ExPolygons, ExPolygons, ExPolygons) {
        let layer = &layers[layer_nr];
        let Some(lower_layer_nr) = layer.lower_layer_id.filter(|_| auto || layer_nr <= enforce_support_layers) else {
            return Default::default();
        };

        let lower_layer = &layers[lower_layer_nr];
        let support_offset_scaled = scale_(lower_offset_of(layer_nr, lower_layer));
        let curr_polys: &ExPolygons = &layer.lslices_extrudable;
        let lower_polys: &ExPolygons = &lower_layer.lslices_extrudable;

        // Apply build plate tilt: shift lower layer polygons to simulate tilted gravity
        let mut effective_lower = lower_polys.clone();
        if belt.is_some() || has_tilt {
            let lh = lower_layer.height;
            let tilt_shift = match &belt {
                Some(belt) => {
                    let d = -scale_(lh * belt.shear_factor) as Coord;
                    if belt.from_axis == 0 {
                        Point::new(d, 0)
                    } else {
                        Point::new(0, d)
                    }
                }
                None => Point::new_scale(tilt_slope.0 * lh, tilt_slope.1 * lh),
            };
            for expoly in &mut effective_lower {
                expoly.translate(tilt_shift);
            }
        }

        // Belt printers: material resting on the belt is held up by the belt, not by the layer below it, so the belt surface counts as
        // support from underneath. It is taken at the bottom of the layer, which meets the belt across its whole thickness.
        if let Some(belt) = &belt {
            let mut clip_bb = BBoxCpp::of_expolygons(curr_polys);
            clip_bb.merge(&BBoxCpp::of_expolygons(lower_polys));
            let v = scale_(10.).point_round() as Coord;
            let (min, max) = (Point::new(clip_bb.min.x - v, clip_bb.min.y - v), Point::new(clip_bb.max.x + v, clip_bb.max.y + v));
            let clip = Polygon::from_points(vec![min, Point::new(max.x, min.y), max, Point::new(min.x, max.y)]);
            let belt_surface = cu::intersection(&belt.surface_polygon(layer.print_z - layer.height), &vec![clip], cu::ApplySafetyOffset::No);
            if !belt_surface.is_empty() {
                append(&mut effective_lower, cu::union_ex(&belt_surface));
                effective_lower = cx::union_ex(&effective_lower);
            }
        }

        // normal overhang
        let lower_layer_offseted = cx::offset_ex(&effective_lower, support_offset_scaled as f32, JoinType::jtSquare, 0.);
        let overhangs = cx::diff_ex(curr_polys, &lower_layer_offseted);
        (overhangs, lower_layer_offseted, if belt.is_some() { effective_lower } else { Vec::new() })
    };
    let detected: Vec<_> = (0..layer_count).into_par_iter().map(overhangs_of_layer).collect();
    let first_crowded = detected.iter().position(|(overhangs, ..)| overhangs.len() > 100).unwrap_or(layer_count);
    let took_too_long = std::sync::atomic::AtomicBool::new(false);

    #[derive(Default)]
    struct Unsupported {
        sharp_tails: ExPolygons,
        sharp_tails_height: Vec<f32>,
        cantilevers: ExPolygons,
        max_cantilever_dist: f64,
    }
    let unsupported_of_layer = |layer_nr: usize| -> Unsupported {
        let mut found = Unsupported::default();
        let layer = &layers[layer_nr];
        if !auto && layer_nr > enforce_support_layers {
            return found;
        }
        let Some(lower_layer_nr) = layer.lower_layer_id else {
            for slice in &layer.lslices_extrudable {
                let bbox_size = BBoxCpp::of_expolygon(slice).size();
                if !(bbox_size.x as f64 > length_thresh_well_supported && bbox_size.y as f64 > length_thresh_well_supported) && G_CONFIG_SUPPORT_SHARP_TAILS {
                    found.sharp_tails.push(slice.clone());
                    found.sharp_tails_height.push(layer.height as f32);
                }
            }
            return found;
        };
        let lower_layer = &layers[lower_layer_nr];
        let lower_layer_offset = lower_offset_of(layer_nr, lower_layer);
        let curr_polys: &ExPolygons = &layer.lslices_extrudable;
        let lower_polys: &ExPolygons = &lower_layer.lslices_extrudable;
        let (overhangs, lower_layer_offseted, effective_lower) = &detected[layer_nr];

        if t0.elapsed().as_secs_f64() > 30. {
            took_too_long.store(true, std::sync::atomic::Ordering::Relaxed);
            return found;
        }
        if overhangs.len() > 100 {
            return found;
        }
        if auto && config_detect_sharp_tails && layer_nr < first_crowded && !took_too_long.load(std::sync::atomic::Ordering::Relaxed) {
            // BBS detect sharp tail
            // On a belt, "below" has to include the belt itself and the shear-advanced lower layer.
            let tail_lower = if belt.is_some() { effective_lower } else { lower_polys };
            let lower_bboxes: Vec<BBoxCpp> = tail_lower.iter().map(BBoxCpp::of_expolygon).collect();
            for expoly in curr_polys {
                // 1. nothing below
                // this is a sharp tail region if it's floating and non-ignorable
                let expanded = offset_ex_of(expoly, 0.1 * extrusion_width_scaled);
                if !overlaps_nearby(&expanded, tail_lower, &lower_bboxes) && !offset_ex_of(expoly, -0.1 * extrusion_width_scaled).is_empty() {
                    found.sharp_tails.push(expoly.clone());
                    found.sharp_tails_height.push(0.);
                }
            }
        }

        // check cantilever
        // lower_layer_offset may be very small, so we need to do max and then add 0.1
        let lower_layer_offseted = offset_ex(lower_layer_offseted, scale_((extrusion_width - lower_layer_offset).max(0.) + 0.1));
        for poly in overhangs {
            let cluster_boundary: Polygons = to_polygons(&cx::intersection_ex(std::slice::from_ref(poly), &lower_layer_offseted));
            if cluster_boundary.is_empty() {
                continue;
            }
            let mut dist_max: f64 = 0.;
            for pt in &poly.contour.points {
                let mut dist_pt = f64::MAX;
                for ply in &cluster_boundary {
                    dist_pt = dist_pt.min(multipoint_distance_to(&ply.points, pt));
                }
                dist_max = dist_max.max(dist_pt);
            }
            // is cantilever if the farmost point is larger than 3mm away from base
            if dist_max > scale_(3.) {
                found.max_cantilever_dist = found.max_cantilever_dist.max(dist_max);
                found.cantilevers.push(poly.clone());
            }
        }
        found
    };
    let unsupported: Vec<Unsupported> = (0..layer_count).into_par_iter().map(unsupported_of_layer).collect(); // end tbb::parallel_for
    if first_crowded < layer_count || took_too_long.into_inner() {
        config_detect_sharp_tails = false;
        config_remove_small_overhangs = false;
    }
    let overhangs_all_layers: Vec<ExPolygons> = detected.into_iter().map(|(overhangs, ..)| overhangs).collect();
    for (layer_nr, found) in unsupported.into_iter().enumerate() {
        // The first layer's do not count as such (TreeSupport.cpp sets `has_sharp_tails` for those with nothing below).
        this.has_sharp_tails |= !found.sharp_tails.is_empty() && this.m_object.get_layer(layer_nr as i32).lower_layer_id.is_some();
        this.has_cantilever |= !found.cantilevers.is_empty();
        this.max_cantilever_dist = this.max_cantilever_dist.max(found.max_cantilever_dist);
        this.layer_sharp_tails[layer_nr].extend(found.sharp_tails);
        this.layer_sharp_tails_height[layer_nr].extend(found.sharp_tails_height);
        this.layer_cantilevers[layer_nr].extend(found.cantilevers);
    }

    if check_support_necessity {
        return Ok(());
    }

    // check if the sharp tails should be extended higher
    if auto && config_detect_sharp_tails {
        for layer_nr in 0..layer_count {
            let layer = this.m_object.get_layer(layer_nr as i32);
            let Some(lower_layer_nr) = layer.lower_layer_id else { continue };

            // BBS detect sharp tail
            let lower_layer_sharptails = this.layer_sharp_tails[lower_layer_nr].clone();
            let lower_layer_sharptails_height = this.layer_sharp_tails_height[lower_layer_nr].clone();
            for expoly in &layer.lslices_extrudable {
                let expoly_only = std::slice::from_ref(expoly);
                // 2. something below
                // check whether this is above a sharp tail region.

                // 2.1 If no sharp tail below, this is considered as common region.
                let supported_by_lower = cx::intersection_ex(expoly_only, &lower_layer_sharptails);
                if supported_by_lower.is_empty() {
                    continue;
                }

                // 2.2 If sharp tail below, check whether it support this region enough.
                let size = BBoxCpp::of_expolygons(&supported_by_lower).size();
                if size.x as f64 > length_thresh_well_supported && size.y as f64 > length_thresh_well_supported {
                    continue;
                }

                // 2.3 check whether sharp tail exceed the max height
                let mut accum_height = layer.height as f32;
                if let Some(i) = lower_layer_sharptails.iter().position(|tail| cx::overlaps(tail, expoly)) {
                    accum_height += lower_layer_sharptails_height[i];
                }
                if accum_height as f64 > SHARP_TAIL_MAX_SUPPORT_HEIGHT {
                    continue;
                }

                // 2.4 if the area grows fast than threshold, it get connected to other part or
                // it has a sharp slop and will be auto supported.
                let new_overhang_expolys = cx::diff_ex(expoly_only, &lower_layer_sharptails);
                let (grown, below) = (BBoxCpp::of_expolygons(&new_overhang_expolys).size(), BBoxCpp::of_expolygons(&lower_layer_sharptails).size());
                let five = point_from_f64(scale_(5.), scale_(5.));
                if (grown.x - below.x > five.x && grown.y - below.y > five.y) || !offset_ex(&new_overhang_expolys, -5.0 * extrusion_width_scaled).is_empty() {
                    continue;
                }

                // 2.5 mark the expoly as sharptail
                this.layer_sharp_tails[layer_nr].push(expoly.clone());
                this.layer_sharp_tails_height[layer_nr].push(accum_height);
            }
        }
    }

    // group overhang clusters
    let mut overhang_clusters: Vec<OverhangCluster> = Vec::new();
    for layer_nr in 0..layer_count {
        for overhang in &overhangs_all_layers[layer_nr] {
            let cluster = find_and_insert_cluster(&mut overhang_clusters, overhang, layer_nr as i32, extrusion_width_scaled);
            if cx::overlaps_expolygons(std::slice::from_ref(overhang), &this.layer_cantilevers[layer_nr]) {
                overhang_clusters[cluster].is_cantilever = true;
            }
        }
    }

    use libslic3r::model::ModelVolumeType;
    let slice_volumes = |object: &pf::PrintObject, volume_type| object.slice_support_volumes(this.m_print, volume_type).map_err(|e| Error::Slicing(e.what().to_string()));
    let mut enforcers: Vec<Polygons> = slice_volumes(this.m_object, ModelVolumeType::SupportEnforcer)?;
    let mut blockers: Vec<Polygons> = slice_volumes(this.m_object, ModelVolumeType::SupportBlocker)?;
    this.m_vertical_enforcer_points.clear();
    if let Some(projector) = this.custom_facets_projector.take() {
        use libslic3r::triangle_selector::EnforcerBlockerType;
        projector.project_and_append_custom_facets(this.m_object, this.m_print, false, EnforcerBlockerType::ENFORCER, &mut enforcers, Some(&mut this.m_vertical_enforcer_points));
        projector.project_and_append_custom_facets(this.m_object, this.m_print, false, EnforcerBlockerType::BLOCKER, &mut blockers, None);
        this.custom_facets_projector = Some(projector);
    }

    if auto && config_remove_small_overhangs {
        // remove small overhangs
        for cluster in &mut overhang_clusters {
            // 3. check whether the small overhang is sharp tail
            cluster.is_sharp_tail =
                (cluster.min_layer..=cluster.max_layer).any(|layer_id| cx::overlaps_expolygons(&this.layer_sharp_tails[layer_id as usize], &cluster.merged_poly));

            if !cluster.is_sharp_tail && !cluster.is_cantilever {
                // 2. check overhang cluster size is smaller than 3.0 * fw_scaled
                let bbox_sz = BBoxCpp::of_expolygons(&offset_ex(&cluster.merged_poly, -extrusion_width_scaled)).size();
                if (bbox_sz.x as f64) < 2. * extrusion_width_scaled || (bbox_sz.y as f64) < 2. * extrusion_width_scaled {
                    cluster.is_small_overhang = true;
                }
            }
        }
    }

    for cluster in overhang_clusters.into_iter().filter(|cluster| !cluster.is_small_overhang) {
        // collect overhangs that's not small overhangs
        for (layer_nr, overhang) in cluster.layer_overhangs {
            this.m_object.m_layers[layer_nr as usize].loverhangs.push(overhang);
        }
    }

    for layer_nr in 0..layer_count {
        let lower_layer_nr = this.m_object.m_layers[layer_nr].lower_layer_id;
        let mut loverhangs = std::mem::take(&mut this.m_object.m_layers[layer_nr].loverhangs);

        // add support for every 1mm height for sharp tails
        let mut sharp_tail_overhangs: ExPolygons = Vec::new();
        match lower_layer_nr {
            None => sharp_tail_overhangs = this.layer_sharp_tails[layer_nr].clone(),
            Some(lower_layer_nr) => {
                // libslic3r.h `SCALED_RESOLUTION (RESOLUTION / SCALING_FACTOR)`, RESOLUTION = 0.0125
                let lower_layer_expanded = offset_ex(&this.m_object.m_layers[lower_layer_nr].lslices_extrudable, scale_(0.0125));
                for (tail, &accum_height) in this.layer_sharp_tails[layer_nr].iter().zip(&this.layer_sharp_tails_height[layer_nr]) {
                    let areas = cx::diff_clipped(std::slice::from_ref(tail), &lower_layer_expanded);
                    if !areas.is_empty() && ((accum_height * 10.) as i32) % 5 == 0 {
                        append(&mut sharp_tail_overhangs, areas);
                        this.has_sharp_tails = true;
                    }
                }
            }
        }

        if layer_nr < blockers.len() {
            // Arthur: union_ is a must because after mirroring, the blocker polygons are in left-hand coordinates, ie clockwise,
            // which are not valid polygons, and will be removed by offset_ex. union_ can make these polygons right.
            let blocker = cu::offset_ex(&cu::union_(&blockers[layer_nr]), scale_(radius_sample_resolution) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
            loverhangs = cx::diff_ex(&loverhangs, &blocker);
            this.layer_cantilevers[layer_nr] = cx::diff_ex(&this.layer_cantilevers[layer_nr], &blocker);
            sharp_tail_overhangs = cx::diff_ex(&sharp_tail_overhangs, &blocker);
        }

        if support_critical_regions_only && auto {
            // remove oridinary overhangs, only keep cantilevers and sharp tails (added later)
            loverhangs = this.layer_cantilevers[layer_nr].clone();
        }

        if let (true, false, Some(lower_layer_nr)) = (max_bridge_length > 0., loverhangs.is_empty(), lower_layer_nr) {
            // do not break bridge as the interface will be poor, see #4318
            let break_bridge = false;
            let layer = &this.m_object.m_layers[layer_nr];
            // PrintObject.cpp:5165-5287
            print_object_remove_bridges_from_contacts_with_flow(
                &this.m_object.m_layers[lower_layer_nr],
                layer,
                extrusion_width_scaled as f32,
                &mut loverhangs,
                max_bridge_length as f32,
                break_bridge,
                None,
                &|layerm| crate::layer_region::bridging_flow(layerm, libslic3r::flow::FlowRole::Perimeter, thick_bridges, layer.height),
            )?;
        }

        let detected = loverhangs.len();
        // enforcers now follow same logic as normal support. See STUDIO-3692
        if let (true, Some(lower_layer_nr)) = (layer_nr < enforcers.len(), lower_layer_nr) {
            let (slices, lower_slices) = (&this.m_object.m_layers[layer_nr].lslices_extrudable, &this.m_object.m_layers[lower_layer_nr].lslices_extrudable);
            let enforced_overhangs = cx::intersection_ex_polygons(&cx::diff_ex(slices, lower_slices), &enforcers[layer_nr]);
            if !enforced_overhangs.is_empty() {
                // FIXME this is a hack to make enforcers work on steep overhangs. See STUDIO-7538.
                append(&mut loverhangs, cx::diff_ex(&offset_ex(&enforced_overhangs, enforcer_overhang_offset), lower_slices));
            }
        }
        let enforced = loverhangs.len();

        // add sharp tail overhangs
        append(&mut loverhangs, sharp_tail_overhangs);

        // fill overhang_types
        let type_of = |i: usize| match i {
            i if i < detected => overhang_type::DETECTED,
            i if i < enforced => overhang_type::ENFORCED,
            _ => overhang_type::SHARP_TAIL,
        };
        let layer = &mut this.m_object.m_layers[layer_nr];
        layer.loverhangs_with_type = loverhangs.iter().enumerate().map(|(i, overhang)| (overhang.clone(), type_of(i))).collect();
        layer.loverhangs = loverhangs;

        if !layer.loverhangs.is_empty() {
            this.m_highest_overhang_layer = this.m_highest_overhang_layer.max(layer_nr);
        }
        if !this.layer_cantilevers[layer_nr].is_empty() {
            this.has_cantilever = true;
        }
    }
    Ok(())
}
