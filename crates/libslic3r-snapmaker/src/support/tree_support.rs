//! Support/TreeSupport.cpp of Snapmaker Orca: the tree supports of the slim, strong and hybrid styles (the organic
//! style is TreeSupport3D.cpp). The struct is the shared crate's `TreeSupport` (TreeSupport.hpp of the two engines
//! differs in members Bambu Studio has and Snapmaker Orca lacks: they stay at their defaults here); the members that
//! differ are ported below, the ones that are the same are called in the shared crate.

use crate::config_access::ConfigAccess;
use libslic3r::config::{ConfigEnum, ConfigOptionFloat};
use libslic3r::geometry::{ExPolygon, ExPolygons, Point, Polygon, Polygons};
use libslic3r::layer::Layer;
use libslic3r::print::faithful as pf;
use libslic3r::print_config::config_def::{is_auto, is_tree, is_tree_slim};
use libslic3r::print_config::enums::{SupportMaterialPattern, SupportMaterialStyle, SupportType};
use libslic3r::print_config::InfillPattern;
use libslic3r::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionRole};
use libslic3r::flow::{Flow, FlowResult, FlowRole};
use libslic3r::support::support_common::{ExtrusionEntitiesPtr, SupportFill, SupportFillFactory};
use libslic3r::support::tree_support::{
    self as ts, add_overhang, append, contour_or_hole, cx, find_and_insert_cluster, is_inside_ex, multipoint_distance_to, point_dist,
    detect_layer_overhangs, LayerOverhangs, point_from_f64, projection_onto, to_expolygons_of_polygons, to_polygons, BBoxCpp, LayerHeightData, NodeId, OverhangCluster,
    OverhangType, SupportNode, TreeSupport, TreeSupport3DGenerator, TreeSupportData,
};
use libslic3r::support_merge_plan::SupportMergePlan;
use libslic3r::{Coord, CoordF};
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicUsize, Ordering};

use super::support_parameters::SupportParameters;

/// libslic3r.h `EPSILON`
const EPSILON: f64 = 1e-4;
/// TreeSupport.cpp:37-39
const M_PI: f64 = std::f64::consts::PI;
/// TreeSupport.hpp `const coordf_t MAX_BRANCH_RADIUS = 10.0;`
const MAX_BRANCH_RADIUS: CoordF = 10.0;
/// TreeSupport.hpp `const coordf_t MIN_BRANCH_RADIUS = 0.4;`
const MIN_BRANCH_RADIUS: CoordF = 0.4;
/// libslic3r.h `static constexpr float g_config_tree_support_collision_resolution = 0.2;`
const G_CONFIG_TREE_SUPPORT_COLLISION_RESOLUTION: f32 = 0.2;
/// libslic3r.h `static constexpr bool g_config_support_sharp_tails = true;`
const G_CONFIG_SUPPORT_SHARP_TAILS: bool = true;

/// libslic3r.h `#define scale_(val) ((val) / SCALING_FACTOR)`
#[inline]
fn scale_(val: f64) -> f64 {
    val / libslic3r::libslic3r::scaling_factor()
}

/// TreeSupport.cpp `#define unscale_(val) ((val) * SCALING_FACTOR)`
#[inline]
fn unscale_(val: Coord) -> f64 {
    val as f64 * libslic3r::libslic3r::scaling_factor()
}

#[inline]
fn sq(x: f64) -> f64 {
    x * x
}

fn support_type_of(object: &pf::PrintObject) -> SupportType {
    SupportType::from_int(object.config().int("support_type"))
}

/// TreeSupport.cpp:611-638 `TreeSupport::TreeSupport(PrintObject& object, const SlicingParameters &slicing_params)`.
/// `object.print()` is `print`; `bed_shape_with_excluded_area` is `get_bed_shape_with_excluded_area(*m_print_config)`.
/// `m_ts_data` is made by generate() (`m_object->alloc_tree_support_preview_cache()`).
pub fn tree_support_new<'a>(
    object: &'a mut pf::PrintObject,
    print: &'a pf::Print,
    support_params: SupportParameters,
    bed_shape_with_excluded_area: &Polygon,
) -> TreeSupport<'a> {
    let slicing_params = object.slicing_parameters().clone();
    let m_print_config = print.config();
    let m_raft_layers = slicing_params.base_raft_layers + slicing_params.interface_raft_layers;
    let mut m_support_params = support_params.shared;
    let object_config = object.config();
    let support_type = object_config.int("support_type");

    let mut support_pattern = object_config.int("support_base_pattern");
    if m_support_params.support_style == SupportMaterialStyle::SmsTreeHybrid as i32 && support_pattern == SupportMaterialPattern::SmpDefault as i32 {
        support_pattern = SupportMaterialPattern::SmpRectilinear as i32;
    }

    if support_pattern == SupportMaterialPattern::SmpLightning as i32 {
        m_support_params.base_fill_pattern = InfillPattern::Lightning;
    }
    let diameter_angle_scale_factor = (object_config.float("tree_support_branch_diameter_angle") * M_PI / 180.).clamp(0., 0.5 * M_PI - EPSILON);
    let support_type_enum = SupportType::from_int(support_type);
    let is_slim = is_tree_slim(support_type_enum, SupportMaterialStyle::from_int(m_support_params.support_style));
    let is_strong = is_tree(support_type_enum) && m_support_params.support_style == SupportMaterialStyle::SmsTreeStrong as i32;
    let base_radius = MIN_BRANCH_RADIUS.max(object_config.float("tree_support_branch_diameter") / 2.);
    // by default tree support needs no infill, unless it's tree hybrid which contains normal nodes.
    let with_infill = support_pattern != SupportMaterialPattern::SmpNone as i32 && support_pattern != SupportMaterialPattern::SmpDefault as i32;
    let mut m_machine_border = ExPolygon::default();
    m_machine_border.contour = bed_shape_with_excluded_area.clone();
    let plate_offset = print.get_plate_origin();
    // align with the centered object in current plate (may not be the 1st plate, so need to add the plate offset)
    let shift = object.instances()[0].shift;
    let offset_pt = point_from_f64(scale_(plate_offset[0]), scale_(plate_offset[1]));
    m_machine_border.translate(Point::new(offset_pt.x - shift.x, offset_pt.y - shift.y));
    let mut top_z_distance = object_config.float("support_top_z_distance") as f32;
    // `scaled<double>(scaled<double>(m_object_config->support_interface_min_area.value))`
    let minimum_roof_area = scale_(scale_(object_config.float("support_interface_min_area")));
    if top_z_distance as f64 > EPSILON {
        top_z_distance = top_z_distance.max(slicing_params.min_layer_height as f32);
    }
    // SupportParameters.hpp `support_base_width`: not read by Snapmaker Orca's tree supports.
    let support_base_width = ConfigOptionFloat::with_value(0.);
    TreeSupport {
        avg_node_per_layer: 0,
        nodes_angle: 0.0,
        has_sharp_tails: false,
        has_cantilever: false,
        max_cantilever_dist: 0.0,
        support_type,
        m_print_config,
        m_machine_border,
        m_vertical_enforcer_points: Vec::new(),
        contact_nodes: Vec::new(),
        m_ts_data: TreeSupportData::default(),
        m_object: object,
        m_print: print,
        m_slicing_params: slicing_params,
        m_support_params,
        m_support_merge_plan: SupportMergePlan::default(),
        m_raft_layers,
        m_highest_overhang_layer: 0,
        m_spanning_trees: Vec::new(),
        do_not_mover_under_mm: 2.0,
        base_radius,
        // TreeSupport.hpp of Snapmaker Orca has no tip radius: its branches start at MIN_BRANCH_RADIUS.
        tip_radius: MIN_BRANCH_RADIUS,
        diameter_angle_scale_factor,
        minimum_roof_area,
        top_z_distance,
        m_top_z_outlines: Vec::new(),
        m_top_z_max: top_z_distance,
        is_strong,
        is_slim,
        with_infill,
        m_fold_carriers: Vec::new(),
        m_fold_slab_of_layer: Vec::new(),
        m_base_only_fold_layers: Vec::new(),
        generator: None,
        print_z_to_lightninglayer: HashMap::new(),
        // TreeSupport.cpp draw_circles() makes the generator with Snapmaker Orca's constructor (Generator.cpp:103-143)
        lightning_support_generator: Some(Box::new(LightningSupportGenerator)),
        lightning_contours: Vec::new(),
        lightning_overhangs: Vec::new(),
        lightning_support_density: 0.0,
        canceled: Box::new(|| false),
        layer_sharp_tails: Vec::new(),
        layer_sharp_tails_height: Vec::new(),
        layer_cantilevers: Vec::new(),
        custom_facets_projector: Some(Box::new(crate::print_object::PaintedSupports)),
        support_base_width,
        preset_nozzle_diameter: 0.,
        multi_nozzle_diameter_mode: false,
        // Members of Bambu Studio's TreeSupport at pin 7aff212, which Snapmaker Orca's tree supports do not have.
        m_raft_only_overhangs: Vec::new(),
        m_xy_ramp: false,
        m_ramp_collision_cache: std::cell::RefCell::new(std::collections::HashMap::new()),
        m_ramp_draw_collision_cache: std::cell::RefCell::new(std::collections::HashMap::new()),
        m_first_support_layer_z: 0.,
    }
}

/// TreeSupport.cpp:3905-3949 `TreeSupportData::TreeSupportData(const PrintObject &object, coordf_t xy_distance, coordf_t
/// radius_sample_resolution)`
pub fn tree_support_data_new(object: &pf::PrintObject, xy_distance: CoordF, radius_sample_resolution: CoordF) -> TreeSupportData {
    let mut this = TreeSupportData { m_xy_distance: xy_distance, m_radius_sample_resolution: radius_sample_resolution, ..TreeSupportData::default() };
    this.branch_scale_factor = (object.config().float("tree_support_branch_angle") * M_PI / 180.).tan();
    this.clear_nodes();
    this.m_max_move_distances.resize(object.layers().len(), 0.);
    for layer_nr in 0..object.layers().len() {
        let layer = object.get_layer(layer_nr as i32);
        this.m_max_move_distances[layer_nr] = layer.height * this.branch_scale_factor;
        let mut outline: ExPolygons = Vec::new();
        // `poly.simplify(scale_(m_radius_sample_resolution), &outline)`
        for poly in &layer.lslices {
            append(&mut outline, ts::expolygons_simplify(std::slice::from_ref(poly), scale_(this.m_radius_sample_resolution)));
        }

        if layer_nr == 0 {
            this.m_layer_outlines_below.push(outline.clone());
        } else {
            let below = cx::union_ex_2(this.m_layer_outlines_below.last().unwrap(), &outline);
            this.m_layer_outlines_below.push(below);
        }
        this.m_layer_outlines.push(outline);
    }
    this
}

/// PrintObject.cpp:857-865 `PrintObject::alloc_tree_support_preview_cache()`
pub fn alloc_tree_support_preview_cache(object: &pf::PrintObject) -> TreeSupportData {
    let xy_distance = object.config().float("support_object_xy_distance");
    tree_support_data_new(object, xy_distance, G_CONFIG_TREE_SUPPORT_COLLISION_RESOLUTION as f64)
}

/// TreeSupport.cpp:1951-2006 `void TreeSupport::generate()`. `support_params` is the object's SupportParameters (the
/// constructor's changes are in `this.m_support_params`), `fill_factory` makes the fillers of generate_toolpaths(),
/// `tree_support_3d` is `generate_tree_support_3D()` of the organic style.
pub fn generate(
    this: &mut TreeSupport<'_>,
    support_params: &SupportParameters,
    fill_factory: &dyn SupportFillFactory,
    tree_support_3d: &dyn TreeSupport3DGenerator,
) -> libslic3r::Result<()> {
    if !is_tree(SupportType::from_int(this.m_object.config().int("support_type"))) {
        return Ok(());
    }

    if this.m_support_params.support_style == SupportMaterialStyle::SmsTreeOrganic as i32 {
        return tree_support_3d.generate_tree_support_3d(this);
    }

    // Generate overhang areas
    this.m_print.base.base.set_status(55, "Generating support", 0, -1);
    detect_overhangs(this, false)?;
    pp_overhangs(this);

    create_tree_support_layers(this);
    this.m_ts_data = alloc_tree_support_preview_cache(this.m_object);
    this.m_ts_data.is_slim = this.is_slim;

    this.m_print.base.base.set_status(56, "Support: generate contact points", 0, -1);
    generate_contact_points(this);
    pp_nodes("ts_contact", this);

    this.m_ts_data.layer_heights = plan_layer_heights(this);
    pp_layer_heights(this);
    pp_nodes("ts_contact2", this);

    //Drop nodes to lower layers.
    this.m_print.base.base.set_status(60, "Generating support", 0, -1);
    drop_nodes(this);
    pp_nodes("ts_drop", this);

    smooth_nodes(this);
    pp_nodes("ts_smooth", this);

    //Generate support areas.
    this.m_print.base.base.set_status(65, "Generating support", 0, -1);
    draw_circles(this)?;
    pp_areas(this);

    this.m_print.base.base.set_status(70, "Generating support", 0, -1);
    generate_toolpaths(this, support_params, fill_factory).map_err(libslic3r::Error::Flow)?;
    Ok(())
}

/// TreeSupport.cpp:1377-1416 `void TreeSupport::create_tree_support_layers()`: create support layers for raft and tree
/// support; if support is disabled, only raft layers are created.
pub fn create_tree_support_layers(this: &mut TreeSupport<'_>) {
    let mut layer_id: i32 = 0;
    if this.m_raft_layers > 0 {
        //create raft layers
        let mut raft_print_z: CoordF = 0.;
        let mut raft_slice_z: CoordF;
        {
            // Do not add the raft contact layer, 1st layer should use first_print_layer_height
            let height = this.m_slicing_params.first_print_layer_height;
            raft_print_z += height;
            raft_slice_z = raft_print_z - height / 2.;
            this.m_object.add_tree_support_layer(layer_id, height, raft_print_z, raft_slice_z);
            layer_id += 1;
        }
        // Insert the base layers.
        for _ in 1..this.m_slicing_params.base_raft_layers {
            let height = this.m_slicing_params.base_raft_layer_height;
            raft_print_z += height;
            raft_slice_z = raft_print_z - height / 2.;
            this.m_object.add_tree_support_layer(layer_id, height, raft_print_z, raft_slice_z);
            layer_id += 1;
        }
        // Insert the interface layers.
        for _ in 0..this.m_slicing_params.interface_raft_layers {
            let height = this.m_slicing_params.interface_raft_layer_height;
            raft_print_z += height;
            raft_slice_z = raft_print_z - height / 2.;
            this.m_object.add_tree_support_layer(layer_id, height, raft_print_z, raft_slice_z);
            layer_id += 1;
        }

        // Layers between the raft contacts and bottom of the object.
        let dist_to_go: f64 = this.m_slicing_params.object_print_z_min - raft_print_z;
        let nsteps = (dist_to_go / this.m_slicing_params.max_suport_layer_height).ceil() as i32;
        let height: f64 = dist_to_go / nsteps as f64;
        for _ in 0..nsteps {
            raft_print_z += height;
            raft_slice_z = raft_print_z - height / 2.;
            this.m_object.add_tree_support_layer(layer_id, height, raft_print_z, raft_slice_z);
            layer_id += 1;
        }
        this.m_raft_layers = layer_id as usize;
    }
}

/// TreeSupport.cpp:2008-2026 `coordf_t TreeSupport::calc_branch_radius(coordf_t base_radius, size_t layers_to_top, size_t
/// tip_layers, double diameter_angle_scale_factor)`
pub fn calc_branch_radius_layers(this: &TreeSupport<'_>, base_radius: CoordF, layers_to_top: usize, tip_layers: usize, diameter_angle_scale_factor: f64) -> CoordF {
    let mut radius: f64;
    if !this.is_slim {
        if (layers_to_top + 1) > tip_layers {
            radius = (base_radius * (layers_to_top + 1) as f64).mul_add(diameter_angle_scale_factor, base_radius);
        } else {
            radius = base_radius * (layers_to_top + 1) as f64 / tip_layers as f64;
        }
    } else if (layers_to_top + 1) > tip_layers * 2 {
        radius = (base_radius * (layers_to_top + 1) as f64).mul_add(diameter_angle_scale_factor, base_radius);
    } else {
        radius = base_radius * (layers_to_top + 1) as f64 / (tip_layers * 2) as f64;
    }
    radius = radius.clamp(MIN_BRANCH_RADIUS, MAX_BRANCH_RADIUS);
    radius
}

/// TreeSupport.cpp:2028-2045 `coordf_t TreeSupport::calc_branch_radius(coordf_t base_radius, coordf_t mm_to_top, double
/// diameter_angle_scale_factor, bool use_min_distance)`
pub fn calc_branch_radius(this: &TreeSupport<'_>, base_radius: CoordF, mm_to_top: CoordF, diameter_angle_scale_factor: f64) -> CoordF {
    let mut radius: f64;
    let tip_height: CoordF = base_radius; // this is a 45 degree tip
    if mm_to_top > tip_height {
        radius = (mm_to_top - tip_height).mul_add(diameter_angle_scale_factor, base_radius);
    } else {
        radius = mm_to_top; // this is a 45 degree tip
    }
    radius = radius.clamp(MIN_BRANCH_RADIUS, MAX_BRANCH_RADIUS);
    // if have interface layers, radius should be larger
    if this.m_object.config().int("support_interface_top_layers") > 0 {
        radius = radius.max(base_radius);
    }
    radius
}

/// TreeSupport.cpp:2047-2050 `coordf_t TreeSupport::calc_radius(coordf_t mm_to_top)`
pub fn calc_radius(this: &TreeSupport<'_>, mm_to_top: CoordF) -> CoordF {
    calc_branch_radius(this, this.base_radius, mm_to_top, this.diameter_angle_scale_factor)
}

/// TreeSupport.cpp:2052-2057 `coordf_t TreeSupport::get_radius(const SupportNode* node)`
pub fn get_radius(this: &mut TreeSupport<'_>, node: NodeId) -> CoordF {
    if this.m_ts_data.contact_nodes[node].radius == 0. {
        let r = calc_radius(this, this.m_ts_data.contact_nodes[node].dist_mm_to_top);
        this.m_ts_data.contact_nodes[node].radius = r;
    }
    this.m_ts_data.contact_nodes[node].radius
}

/// TreeSupport.cpp:665-1374 `void TreeSupport::detect_overhangs(bool check_support_necessity)`.
///
/// The sharp tails, their heights and the cantilevers of the layers are `layer_sharp_tails`, `layer_sharp_tails_height`
/// and `layer_cantilevers` of the tree support, by the index of the layer (see the shared crate's detect_overhangs()).
///
/// FIDELITY-NOTE: the tbb::parallel_for loops run in layer order, what the C++ does on one thread; the loop of
/// 916-1068 turns the sharp tail detection and the small overhang removal off for the layers after one with more than
/// 100 overhangs (or after 30 seconds), so its result depends on that order. The painted facets
/// (`project_and_append_custom_facets`) and the enforcer and blocker volumes are the shared crate's
/// (`custom_facets_projector`, `slice_support_volumes`).
pub fn detect_overhangs(this: &mut TreeSupport<'_>, check_support_necessity: bool) -> libslic3r::Result<()> {
    use libslic3r::clipper::JoinType;
    use libslic3r::support::support_common::cu as scu;
    let tree_support_enable = this.m_object.config().boolean("enable_support") && is_tree(support_type_of(this.m_object));
    if !tree_support_enable && !check_support_necessity {
        return Ok(());
    }

    let layer_count = this.m_object.layer_count();
    // Clear and create Tree Support Layers
    // m_object->clear_support_layers();
    if this.m_object.m_shared_object.is_none() {
        this.m_object.m_support_layers.clear();
        this.layer_sharp_tails.clear();
        this.layer_sharp_tails_height.clear();
        this.layer_cantilevers.clear();
    }
    this.layer_sharp_tails.resize(layer_count, Vec::new());
    this.layer_sharp_tails_height.resize(layer_count, Vec::new());
    this.layer_cantilevers.resize(layer_count, Vec::new());
    // m_object->clear_tree_support_preview_cache(): the cache is `m_ts_data`, made again by generate().

    let config = this.m_object.config();
    let stype: SupportType = SupportType::from_int(this.support_type);
    let radius_sample_resolution: CoordF = G_CONFIG_TREE_SUPPORT_COLLISION_RESOLUTION as f64;
    let nozzle_diameter: f64 = this.m_print.config().float_at("nozzle_diameter", 0);
    let extrusion_width: CoordF = config.float_or_percent("line_width").get_abs_value(nozzle_diameter);
    let extrusion_width_scaled: CoordF = scale_(extrusion_width);
    let max_bridge_length: CoordF = scale_(config.float("max_bridge_length"));
    let support_critical_regions_only = config.boolean("support_critical_regions_only");
    let mut config_remove_small_overhangs = config.boolean("support_remove_small_overhang");
    let mut config_detect_sharp_tails = G_CONFIG_SUPPORT_SHARP_TAILS;
    let enforce_support_layers: i32 = config.int("enforce_support_layers");
    let length_thresh_well_supported: f64 = scale_(6.);
    let length_thresh_small_overhang: f64 = scale_(2.);
    let radius_thresh_small_overhang: f64 = 2.5 * extrusion_width_scaled;
    // `static const double sharp_tail_max_support_height = 16.f;`
    const SHARP_TAIL_MAX_SUPPORT_HEIGHT: f64 = 16.;
    // +1 makes the threshold inclusive
    let support_threshold_angle: i32 = config.int("support_threshold_angle");
    let mut thresh_angle: f64 = if support_threshold_angle as f64 > EPSILON { (support_threshold_angle + 1) as f64 } else { 30. };
    thresh_angle = thresh_angle.min(89.); // should be smaller than 90
    // Geometry.hpp `deg2rad(angle)`: `T(PI) * angle / T(180.0)`
    let threshold_rad: f64 = M_PI * thresh_angle / 180.0;
    // FIXME this is a fudge constant!
    let support_tree_tip_diameter: f64 = 0.8;
    let enforcer_overhang_offset: f64 = scale_(support_tree_tip_diameter);
    let thick_bridges = config.boolean("thick_bridges");
    let thresh_big_overhang: f64 = this.m_support_params.thresh_big_overhang;

    let mut overhang_clusters: Vec<OverhangCluster> = Vec::new();
    // `find_and_insert_cluster` of Snapmaker Orca looks for the cluster's overhangs one layer below
    // (`layer_overhangs.find(layer_nr - 1)`), which is the shared one with a gap of one layer.
    const MAX_CLUSTER_LAYER_GAP: usize = 1;

    if !is_tree(stype) {
        return Ok(());
    }

    this.max_cantilever_dist = 0.;
    this.m_highest_overhang_layer = 0;

    // calc the extrudable expolygons of each layer
    for layer_nr in 0..layer_count {
        if (this.canceled)() {
            break;
        }
        let layer = &mut this.m_object.m_layers[layer_nr];
        // Filter out areas whose diameter that is smaller than extrusion_width, but we don't want to lose any details.
        layer.lslices_extrudable = cx::intersection_ex(
            &layer.lslices,
            &cx::offset2_ex(&layer.lslices, (-extrusion_width_scaled / 2.) as f32, extrusion_width_scaled as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT),
        );
        layer.loverhangs.clear();
        layer.loverhangs_with_type.clear();
    }

    // Pre-compute cumulative object outlines below each layer for BigFlat/ThinPlate classification.
    let mut layer_outlines_below: Vec<ExPolygons> = Vec::with_capacity(layer_count);
    for layer_nr in 0..layer_count {
        let layer = this.m_object.get_layer(layer_nr as i32);
        let mut outline: ExPolygons = Vec::new();
        for poly in &layer.lslices {
            append(&mut outline, ts::expolygons_simplify(std::slice::from_ref(poly), scale_(radius_sample_resolution)));
        }
        if layer_nr == 0 {
            layer_outlines_below.push(outline);
        } else {
            let below = cx::union_ex_2(&layer_outlines_below[layer_nr - 1], &outline);
            layer_outlines_below.push(below);
        }
    }

    let t0 = std::time::Instant::now();
    // Slice enforcers/blockers BEFORE the parallel loop so that enforcer overhangs can be merged into
    // overhangs_all_layers inside the loop and go through OverhangCluster cross-layer merge.
    let mut enforcers: Vec<Polygons> = this
        .m_object
        .slice_support_volumes(this.m_print, libslic3r::model::ModelVolumeType::SupportEnforcer)
        .map_err(|e| libslic3r::Error::Slicing(e.what().to_string()))?;
    let mut blockers: Vec<Polygons> = this
        .m_object
        .slice_support_volumes(this.m_print, libslic3r::model::ModelVolumeType::SupportBlocker)
        .map_err(|e| libslic3r::Error::Slicing(e.what().to_string()))?;
    this.m_vertical_enforcer_points.clear();
    if let Some(projector) = this.custom_facets_projector.take() {
        use libslic3r::triangle_selector::EnforcerBlockerType;
        projector.project_and_append_custom_facets(
            this.m_object,
            this.m_print,
            false,
            EnforcerBlockerType::ENFORCER,
            &mut enforcers,
            Some(&mut this.m_vertical_enforcer_points),
        );
        projector.project_and_append_custom_facets(this.m_object, this.m_print, false, EnforcerBlockerType::BLOCKER, &mut blockers, None);
        this.custom_facets_projector = Some(projector);
    }
    // main part of overhang detection can be parallel
    let layers = &this.m_object.m_layers[..];
    let layer_overhangs = |layer_nr: usize, first_crowded: &AtomicUsize| -> LayerOverhangs {
        let mut found = LayerOverhangs::default();

        // Process this layer if it is auto mode, within the enforce-support window, or has painted enforcers.
        // `layer_nr <= enforce_support_layers`: the int converted to size_t
        if !(is_auto(stype) || layer_nr as u64 <= enforce_support_layers as i64 as u64 || (layer_nr < enforcers.len() && !enforcers[layer_nr].is_empty())) {
            return found;
        }

        let layer = &layers[layer_nr];

        let Some(lower_layer_nr) = layer.lower_layer_id else {
            let height = layer.height;
            for slice in &layer.lslices_extrudable {
                let bbox_size = BBoxCpp::of_expolygon(slice).size();
                if !(bbox_size.x as f64 > length_thresh_well_supported || bbox_size.y as f64 > length_thresh_well_supported) && G_CONFIG_SUPPORT_SHARP_TAILS {
                    found.sharp_tails.push(slice.clone());
                    found.sharp_tails_height.push(height as f32);
                }
            }
            return found;
        };

        let lower_layer = &layers[lower_layer_nr];
        // `layer_nr < enforce_support_layers ? -0.15 * extrusion_width : (float)lower_layer->height / tan(threshold_rad)`
        let lower_layer_offset: CoordF = if (layer_nr as u64) < (enforce_support_layers as i64 as u64) {
            -0.15 * extrusion_width
        } else {
            (lower_layer.height as f32) as f64 / threshold_rad.tan()
        };
        //lower_layer_offset = std::min(lower_layer_offset, extrusion_width);
        let support_offset_scaled: CoordF = scale_(lower_layer_offset);
        let curr_polys: &ExPolygons = &layer.lslices_extrudable;
        let lower_polys: &ExPolygons = &lower_layer.lslices_extrudable;

        // normal overhang
        let mut lower_layer_offseted: ExPolygons = cx::offset_ex(lower_polys, support_offset_scaled as f32, JoinType::jtSquare, 0.);
        // Merge painted-enforcer overhangs into the SAME stream as normal overhangs.
        let mut enforced_overhangs: ExPolygons = Vec::new();
        if layer_nr < enforcers.len() && !enforcers[layer_nr].is_empty() {
            enforced_overhangs = cx::intersection_ex_polygons(&cx::diff_ex(&layer.lslices_extrudable, &lower_layer.lslices_extrudable), &enforcers[layer_nr]);
        }
        if is_auto(stype) {
            found.overhangs = cx::diff_ex(curr_polys, &lower_layer_offseted);
            if !enforced_overhangs.is_empty() {
                // STUDIO-7538: expand enforcers a bit so they work on steep overhangs.
                enforced_overhangs = cx::diff_ex(
                    &cx::offset_ex(&enforced_overhangs, enforcer_overhang_offset as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT),
                    &lower_layer.lslices_extrudable,
                );
                found.overhangs = cx::union_ex_2(&found.overhangs, &enforced_overhangs);
            }
        } else {
            // Manual mode: keep only the painted overhangs (expanded per STUDIO-7538), never the full-layer auto diff.
            found.overhangs = if !enforced_overhangs.is_empty() {
                cx::diff_ex(
                    &cx::offset_ex(&enforced_overhangs, enforcer_overhang_offset as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT),
                    &lower_layer.lslices_extrudable,
                )
            } else {
                Vec::new()
            };
        }

        let duration: f64 = t0.elapsed().as_secs_f64();
        if duration > 30. || found.overhangs.len() > 100 {
            found.crowded = true;
            return found;
        }
        if is_auto(stype) && config_detect_sharp_tails && layer_nr < first_crowded.load(Ordering::Relaxed) {
            // Scan enforcer overhangs for sharp tails too.
            let mut curr: ExPolygons = curr_polys.clone();
            if !enforced_overhangs.is_empty() {
                curr = cx::union_ex_2(&curr, &enforced_overhangs);
            }
            // BBS detect sharp tail
            for expoly in &curr {
                let mut is_sharp_tail = false;
                // 1. nothing below. Rescue thin-but-wide rings (small area + large bbox, or erodes to nothing) as sharp
                // tails so they aren't dropped later.
                if !cx::overlaps_expolygons(&cx::offset_ex_expolygon(expoly, (0.1 * extrusion_width_scaled) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT), lower_polys)
                    && expoly.area() < sq(thresh_big_overhang)
                    && (BBoxCpp::of_expolygon(expoly).area() < sq(thresh_big_overhang)
                        || cx::offset_ex_expolygon(expoly, (-radius_thresh_small_overhang) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT).is_empty())
                {
                    is_sharp_tail = !cx::offset_ex_expolygon(expoly, (-0.1 * extrusion_width_scaled) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT).is_empty();
                }
                if is_sharp_tail {
                    if let Some(lower_lower_nr) = lower_layer.lower_layer_id {
                        if cx::overlaps_expolygons(
                            &cx::offset_ex_expolygon(expoly, (0.1 * extrusion_width_scaled) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT),
                            &layers[lower_lower_nr].lslices_extrudable,
                        ) {
                            is_sharp_tail = false;
                        }
                    }
                }

                if is_sharp_tail {
                    if let Some(lower_lower_nr) = lower_layer.lower_layer_id {
                        if cx::overlaps_expolygons(
                            &cx::offset_ex_expolygon(expoly, (0.1 * extrusion_width_scaled) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT),
                            &layers[lower_lower_nr].lslices_extrudable,
                        ) {
                            is_sharp_tail = false;
                        }
                    }
                }

                if is_sharp_tail {
                    found.sharp_tails.push(expoly.clone());
                    found.sharp_tails_height.push(0.);

                    found.has_sharp_tails = true;
                }
            }
        }

        // check cantilever
        let lower_layer_support_thresh: ExPolygons = cx::offset_ex(lower_polys, extrusion_width_scaled as f32, JoinType::jtSquare, 0.);
        // lower_layer_offset may be very small, so we need to do max and then add 0.1
        lower_layer_offseted =
            cx::offset_ex(&lower_layer_offseted, scale_((extrusion_width - lower_layer_offset).max(0.) + 0.1) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
        for poly in &found.overhangs {
            // check if there is some contour that is totally floating
            let mut is_cantilever = false;
            let mut dist_max: f64 = 0.;
            for i in 0..poly.num_contours() {
                let contour = contour_or_hole(poly, i);
                let mut is_floating = true;
                let mut tmp_dist_max: f64 = 0.;
                for pt in &contour.points {
                    if is_inside_ex(&lower_layer_support_thresh, pt) {
                        is_floating = false;
                        break;
                    } else {
                        tmp_dist_max = tmp_dist_max.max(point_dist(projection_onto(&lower_layer_support_thresh, pt), *pt));
                    }
                }
                if is_floating {
                    is_cantilever = true;
                    dist_max = tmp_dist_max;
                    break;
                }
            }
            if !is_cantilever {
                dist_max = 0.;
                let cluster_boundary_ex = cx::intersection_ex(std::slice::from_ref(poly), &lower_layer_offseted);
                let cluster_boundary: Polygons = to_polygons(&cluster_boundary_ex);
                if cluster_boundary.is_empty() {
                    continue;
                }
                for pt in &poly.contour.points {
                    let mut dist_pt = f64::MAX;
                    for ply in &cluster_boundary {
                        let d = multipoint_distance_to(&ply.points, pt);
                        dist_pt = dist_pt.min(d);
                    }
                    dist_max = dist_max.max(dist_pt);
                }
            }
            // is cantilever if a contour is fully floating or the farmost point is > 3mm away from base
            if is_cantilever || dist_max > scale_(3.) {
                found.max_cantilever_dist = found.max_cantilever_dist.max(dist_max);
                found.cantilevers.push(poly.clone());
                found.has_cantilever = true;
            }
        }
        found
    };
    let (detected, crowded) = detect_layer_overhangs(layer_count, layer_overhangs);
    if crowded {
        config_detect_sharp_tails = false;
        config_remove_small_overhangs = false;
    }
    let overhangs_all_layers = this.take_layer_overhangs(detected); // end tbb::parallel_for

    if check_support_necessity {
        return Ok(());
    }

    // check if the sharp tails should be extended higher
    if is_auto(stype) && config_detect_sharp_tails {
        for layer_nr in 0..layer_count {
            if (this.canceled)() {
                break;
            }

            let layer = this.m_object.get_layer(layer_nr as i32);
            let Some(lower_layer_nr) = layer.lower_layer_id else {
                continue;
            };

            // BBS detect sharp tail
            let lower_layer_sharptails: ExPolygons = this.layer_sharp_tails[lower_layer_nr].clone();
            let lower_layer_sharptails_height: Vec<f32> = this.layer_sharp_tails_height[lower_layer_nr].clone();
            let layer_height = layer.height;
            let curr_polys: ExPolygons = layer.lslices_extrudable.clone();
            for expoly in &curr_polys {
                let mut is_sharp_tail = false;
                let mut accum_height: f32 = layer_height as f32;
                #[allow(clippy::never_loop)]
                loop {
                    // 2. something below
                    // check whether this is above a sharp tail region.

                    // 2.1 If no sharp tail below, this is considered as common region.
                    let supported_by_lower: ExPolygons = cx::intersection_ex(std::slice::from_ref(expoly), &lower_layer_sharptails);
                    if supported_by_lower.is_empty() {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.2 If sharp tail below, check whether it support this region enough.
                    let bbox = BBoxCpp::of_expolygons(&supported_by_lower);
                    if bbox.size().x as f64 > length_thresh_well_supported && bbox.size().y as f64 > length_thresh_well_supported {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.3 check whether sharp tail exceed the max height
                    for i in 0..lower_layer_sharptails.len() {
                        if cx::overlaps(&lower_layer_sharptails[i], expoly) {
                            accum_height += lower_layer_sharptails_height[i];
                            break;
                        }
                    }
                    if accum_height as f64 > SHARP_TAIL_MAX_SUPPORT_HEIGHT {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.4 if the area grows fast than threshold, it get connected to other part or
                    // it has a sharp slop and will be auto supported.
                    let new_overhang_expolys: ExPolygons = cx::diff_ex(std::slice::from_ref(expoly), &lower_layer_sharptails);
                    let (sa, sb) = (BBoxCpp::of_expolygons(&new_overhang_expolys).size(), BBoxCpp::of_expolygons(&lower_layer_sharptails).size());
                    let d = Point::new(sa.x - sb.x, sa.y - sb.y);
                    // `.both_comp(Point(scale_(5), scale_(5)), ">")`
                    let five = point_from_f64(scale_(5.), scale_(5.));
                    if (d.x > five.x && d.y > five.y)
                        || !cx::offset_ex(&new_overhang_expolys, (-5.0 * extrusion_width_scaled) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT).is_empty()
                    {
                        is_sharp_tail = false;
                        break;
                    }

                    // 2.5 mark the expoly as sharptail
                    is_sharp_tail = true;
                    break;
                }

                if is_sharp_tail {
                    this.layer_sharp_tails[layer_nr].push(expoly.clone());
                    this.layer_sharp_tails_height[layer_nr].push(accum_height);
                }
            }
        }
    }

    // group overhang clusters
    for layer_nr in 0..layer_count {
        if (this.canceled)() {
            break;
        }
        for overhang in &overhangs_all_layers[layer_nr] {
            let cluster = find_and_insert_cluster(&mut overhang_clusters, overhang, layer_nr as i32, extrusion_width_scaled, MAX_CLUSTER_LAYER_GAP);
            if cx::overlaps_expolygons(std::slice::from_ref(overhang), &this.layer_cantilevers[layer_nr]) {
                overhang_clusters[cluster].set_type(OverhangType::CANTILEVER, true);
            }
        }
    }

    for cluster in overhang_clusters.iter_mut() {
        let mut enforce_add = false;
        // remove small overhangs
        if is_auto(stype) && config_remove_small_overhangs {
            // 3. check whether the small overhang is sharp tail
            cluster.set_type(OverhangType::SHARP_TAIL, false);
            // `cluster.layer_overhangs[layer_id]`: std::map::operator[] makes the entry of a layer that has none
            for layer_id in cluster.min_layer as usize..=cluster.max_layer as usize {
                if cx::overlaps_expolygons(&this.layer_sharp_tails[layer_id], cluster.layer_overhangs.entry(layer_id as i32).or_default()) {
                    cluster.set_type(OverhangType::SHARP_TAIL, true);
                    break;
                }
            }
            if !enforcers.is_empty() && (cluster.min_layer as usize) < enforcers.len() {
                for layer_id in cluster.min_layer as usize..=cluster.max_layer as usize {
                    if layer_id >= enforcers.len() {
                        break;
                    }
                    if enforcers[layer_id].is_empty() {
                        continue;
                    }
                    if cx::overlaps_expolygons(&to_expolygons_of_polygons(&enforcers[layer_id]), cluster.layer_overhangs.entry(layer_id as i32).or_default()) {
                        enforce_add = true;
                        break;
                    }
                }
            }

            cluster.check_small_overhang(extrusion_width_scaled, length_thresh_small_overhang, radius_thresh_small_overhang);
            // Keep deep Small fragments: scalloped-cantilever nubs reach past the model below by one radius_thresh.
            if cluster.is_type(OverhangType::SMALL) && !enforce_add && cluster.min_layer >= 1 {
                let deep_part: ExPolygons = cx::diff_ex(
                    &cluster.merged_poly,
                    &cx::offset_ex(
                        &layer_outlines_below[(cluster.min_layer - 1) as usize],
                        radius_thresh_small_overhang as f32,
                        cx::DEFAULT_JOIN_TYPE,
                        cx::DEFAULT_MITER_LIMIT,
                    ),
                );
                if !deep_part.is_empty() {
                    cluster.set_type(OverhangType::SMALL, false);
                }
            }
        }

        if !cluster.is_type(OverhangType::SMALL) || enforce_add {
            cluster.check_polygon_node(thresh_big_overhang as f32, &layer_outlines_below[(cluster.min_layer - 1) as usize]);
            let cluster_type = cluster.type_.0 as i32;
            let is_small = cluster.is_type(OverhangType::SMALL);
            for (layer_nr, overhangs) in cluster.layer_overhangs.iter() {
                let layer_nr = *layer_nr as usize;
                let mut overhangs: ExPolygons = overhangs.clone();
                if is_small {
                    if layer_nr >= enforcers.len() || enforcers[layer_nr].is_empty() || !cx::overlaps_expolygons(&to_expolygons_of_polygons(&enforcers[layer_nr]), &overhangs) {
                        continue;
                    }
                    overhangs = cx::intersection_ex_polygons(&overhangs, &enforcers[layer_nr]);
                }
                for overhang in &overhangs {
                    add_overhang(&mut this.m_object.m_layers[layer_nr], overhang, cluster_type);
                }
            }
        }
    }

    for layer_nr in 0..layer_count {
        if (this.canceled)() {
            break;
        }

        let lower_layer_nr: Option<usize> = this.m_object.m_layers[layer_nr].lower_layer_id;

        // add support for every 1mm height for sharp tails
        let mut sharp_tail_overhangs: ExPolygons = Vec::new();
        match lower_layer_nr {
            None => sharp_tail_overhangs = this.layer_sharp_tails[layer_nr].clone(),
            Some(lower_layer_nr) => {
                // libslic3r.h `SCALED_RESOLUTION (RESOLUTION / SCALING_FACTOR)`, RESOLUTION = 0.0125
                let lower_layer_expanded: ExPolygons = cx::offset_ex(
                    &this.m_object.m_layers[lower_layer_nr].lslices_extrudable,
                    scale_(0.0125) as f32,
                    cx::DEFAULT_JOIN_TYPE,
                    cx::DEFAULT_MITER_LIMIT,
                );
                for i in 0..this.layer_sharp_tails_height[layer_nr].len() {
                    let areas: ExPolygons = cx::diff_clipped(std::slice::from_ref(&this.layer_sharp_tails[layer_nr][i]), &lower_layer_expanded);
                    let accum_height: f32 = this.layer_sharp_tails_height[layer_nr][i];
                    // `int(accum_height * 10) % 5 == 0`
                    if !areas.is_empty() && ((accum_height * 10.) as i32) % 5 == 0 {
                        append(&mut sharp_tail_overhangs, areas);
                        this.has_sharp_tails = true;
                    }
                }
            }
        }

        if layer_nr < blockers.len() {
            // Arthur: union_ is a must because after mirroring, the blocker polygons are in left-hand coordinates, ie
            // clockwise, which are not valid polygons, and will be removed by offset_ex. union_ makes them right.
            let blocker: ExPolygons =
                scu::offset_ex(&scu::union_(&blockers[layer_nr]), scale_(radius_sample_resolution) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
            // filter loverhangs_with_type with blocker, propagating type to each resulting fragment
            let mut filtered: Vec<(ExPolygon, i32)> = Vec::new();
            for wt in &this.m_object.m_layers[layer_nr].loverhangs_with_type {
                let diffed: ExPolygons = cx::diff_ex(std::slice::from_ref(&wt.0), &blocker);
                for d in diffed {
                    filtered.push((d, wt.1));
                }
            }
            this.m_object.m_layers[layer_nr].loverhangs_with_type = filtered;
            this.layer_cantilevers[layer_nr] = cx::diff_ex(&this.layer_cantilevers[layer_nr], &blocker);
            sharp_tail_overhangs = cx::diff_ex(&sharp_tail_overhangs, &blocker);
        }

        if support_critical_regions_only && is_auto(stype) {
            // Ported from Bambu: keep only enforced / cantilever / sharp tail areas
            let has_no_enforcers = enforcers.is_empty() || layer_nr >= enforcers.len() || enforcers[layer_nr].is_empty();
            if lower_layer_nr.is_none() || has_no_enforcers {
                let layer = &mut this.m_object.m_layers[layer_nr];
                layer.loverhangs_with_type.clear();
                for cantilever in &this.layer_cantilevers[layer_nr] {
                    add_overhang(layer, cantilever, OverhangType::CANTILEVER.0 as i32);
                }
            } else {
                let enforced_overhangs_scr: ExPolygons =
                    cx::offset_ex(&to_expolygons_of_polygons(&enforcers[layer_nr]), enforcer_overhang_offset as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
                let mut loverhangs_with_type_new: Vec<(ExPolygon, i32)> = Vec::new();
                let mut bigflat: ExPolygons = Vec::new();
                let layer = &mut this.m_object.m_layers[layer_nr];
                for wt in &layer.loverhangs_with_type {
                    let mut overhangs: ExPolygons = Vec::new();
                    if wt.1 & OverhangType::CANTILEVER.0 as i32 != 0 || wt.1 & OverhangType::SHARP_TAIL.0 as i32 != 0 {
                        overhangs = vec![wt.0.clone()];
                    } else if enforced_overhangs_scr.iter().any(|e| cx::overlaps(e, &wt.0)) {
                        // `overlaps(const ExPolygons &expolys, const ExPolygon &expoly)`, `intersection_ex(const ExPolygons
                        // &subject, const ExPolygon &clip)`
                        overhangs = cx::intersection_ex(&enforced_overhangs_scr, std::slice::from_ref(&wt.0));
                    }
                    if !overhangs.is_empty() {
                        if wt.1 & OverhangType::BIG_FLAT.0 as i32 != 0 {
                            append(&mut bigflat, overhangs);
                        } else {
                            for expoly in overhangs {
                                loverhangs_with_type_new.push((expoly, wt.1));
                            }
                        }
                    }
                }
                for expoly in cx::union_ex(&bigflat) {
                    loverhangs_with_type_new.push((expoly, OverhangType::BIG_FLAT.0 as i32));
                }
                layer.loverhangs_with_type = loverhangs_with_type_new;
            }
        }

        // add sharp tail overhangs via add_overhang (with SharpTail type)
        for area in &sharp_tail_overhangs {
            add_overhang(&mut this.m_object.m_layers[layer_nr], area, OverhangType::SHARP_TAIL.0 as i32);
        }

        // rebuild loverhangs from loverhangs_with_type (for bridge removal + debug SVG + export)
        {
            let layer = &mut this.m_object.m_layers[layer_nr];
            layer.loverhangs = layer.loverhangs_with_type.iter().map(|wt| wt.0.clone()).collect();
        }

        if let Some(lower_layer_nr) = lower_layer_nr {
            if max_bridge_length > 0. && !this.m_object.m_layers[layer_nr].loverhangs.is_empty() {
                // do not break bridge as the interface will be poor, see #4318
                let break_bridge = false;
                let mut loverhangs = std::mem::take(&mut this.m_object.m_layers[layer_nr].loverhangs);
                let mut loverhangs_with_type = std::mem::take(&mut this.m_object.m_layers[layer_nr].loverhangs_with_type);
                let object: &pf::PrintObject = this.m_object;
                let print = this.m_print;
                let current_layer = &object.m_layers[layer_nr];
                let res = ts::print_object_remove_bridges_from_contacts_with_flow(
                    &object.m_layers[lower_layer_nr],
                    current_layer,
                    extrusion_width_scaled as f32,
                    &mut loverhangs,
                    max_bridge_length as f32,
                    break_bridge,
                    Some(&mut loverhangs_with_type),
                    &|layerm| {
                        super::support_material::layer_region_bridging_flow(object, print, current_layer, layerm, libslic3r::flow::FlowRole::Perimeter, thick_bridges)
                    },
                );
                this.m_object.m_layers[layer_nr].loverhangs = loverhangs;
                this.m_object.m_layers[layer_nr].loverhangs_with_type = loverhangs_with_type;
                res?;
            }
        }
        // loverhangs_with_type must stay in sync with loverhangs here: generate_initial_nodes iterates
        // loverhangs_with_type, so an unsynced list would make bridge removal invisible to node generation.

        if !this.m_object.m_layers[layer_nr].loverhangs_with_type.is_empty() {
            this.m_highest_overhang_layer = this.m_highest_overhang_layer.max(layer_nr);
        }
        if !this.layer_cantilevers[layer_nr].is_empty() {
            this.has_cantilever = true;
        }
    }
    Ok(())
}

/// The locals the lambda `insert_point` of generate_contact_points() captures, per layer (TreeSupport.cpp:3696-3726).
struct ContactPointsLayer {
    layer_nr: usize,
    curr_nodes: Vec<NodeId>,
    already_inserted: HashSet<Point>,
    bottom_z: CoordF,
    added: bool,
    is_sharp_tail: bool,
}

/// TreeSupport.cpp:3707-3726 the lambda `insert_point` of generate_contact_points()
#[allow(clippy::too_many_arguments)]
fn contact_points_insert_point(
    this: &mut TreeSupport<'_>,
    ctx: &mut ContactPointsLayer,
    pt: Point,
    overhang: &ExPolygon,
    radius: f64,
    force_add: bool,
    add_interface: bool,
    radius_scaled: Coord,
    support_roof_layers: usize,
    gap_layers: i32,
    z_distance_top: CoordF,
) -> Option<NodeId> {
    let hash_pos = ts::point_div(pt, (radius_scaled + 1) / 1);
    let mut contact_node: Option<NodeId> = None;
    if force_add || !ctx.already_inserted.contains(&hash_pos) {
        ctx.already_inserted.insert(hash_pos);
        let to_buildplate = true;
        let roof_layers: usize = if add_interface { support_roof_layers } else { 0 };
        // add a new node as a virtual node which acts as the invisible gap between support and object
        // distance_to_top=-1: it's virtual
        // print_z=object_layer->bottom_z: it directly contacts the bottom
        // height=z_distance_top: it's height is exactly the gap distance
        // dist_mm_to_top=0: it directly contacts the bottom
        let node = this.m_ts_data.create_node(
            pt,
            -gap_layers,
            ctx.layer_nr as i32 - 1,
            (roof_layers as i64 + gap_layers as i64) as i32,
            to_buildplate,
            SupportNode::NO_PARENT,
            ctx.bottom_z,
            z_distance_top,
            0.0,
            radius,
        );
        let n = &mut this.m_ts_data.contact_nodes[node];
        n.overhang = overhang.clone();
        n.is_sharp_tail = ctx.is_sharp_tail;
        ctx.curr_nodes.push(node);
        ctx.added = true;
        contact_node = Some(node);
    }
    contact_node
}

/// libnest2d's `EdgeCache<ExPolygon>` as Snapmaker Orca's copy has it (deps_src/libnest2d/include/libnest2d/placers/
/// nfpplacer.hpp:148-320): the edges of a path run from its first point to its last and do not close it, where Bambu
/// Studio's copy adds the edge back to the first point (`libslic3r::support::tree_support::EdgeCache`).
pub struct EdgeCache {
    contour_: EdgeCacheContour,
    holes_: Vec<EdgeCacheContour>,
}

/// nfpplacer.hpp:153-158 `struct ContourCache`
#[derive(Default)]
struct EdgeCacheContour {
    emap: Vec<(Point, Point)>,
    distances: Vec<f64>,
    full_distance: f64,
}

impl EdgeCache {
    /// nfpplacer.hpp:164-167 `static double length(const Edge &e)`: sqrt of `_Segment::sqlength<double>()`, `a * a + b *
    /// b` with the left product contracted.
    fn length(e: &(Point, Point)) -> f64 {
        let a = e.1.x as f64 - e.0.x as f64;
        let b = e.1.y as f64 - e.0.y as f64;
        a.mul_add(a, b * b).sqrt()
    }

    /// nfpplacer.hpp:169-200 `void createCache(const RawShape& sh)`: the edges of one path.
    fn create_contour_cache(points: &[Point]) -> EdgeCacheContour {
        let mut cache = EdgeCacheContour::default();
        // `std::next(first)` of an empty path is past its end: not a path of an ExPolygon
        cache.distances.reserve(points.len());
        for i in 1..points.len() {
            cache.emap.push((points[i - 1], points[i]));
            cache.full_distance += Self::length(&cache.emap[cache.emap.len() - 1]);
            cache.distances.push(cache.full_distance);
        }
        cache
    }

    /// nfpplacer.hpp `EdgeCache(const RawShape& sh)` → `createCache(sh)`
    pub fn new(sh: &ExPolygon) -> Self {
        let mut cache = EdgeCache { contour_: Self::create_contour_cache(&sh.contour.points), holes_: Vec::new() };
        for h in &sh.holes {
            cache.holes_.push(Self::create_contour_cache(&h.points));
        }
        cache
    }

    /// nfpplacer.hpp:242-268 `Vertex coords(const ContourCache& cache, double distance) const`
    fn coords_cache(cache: &EdgeCacheContour, mut distance: f64) -> Point {
        if cache.distances.is_empty() || cache.emap.is_empty() {
            return Point::new(0, 0);
        }
        if distance > 1. {
            distance %= 1.;
        }
        // distance is from 0.0 to 1.0, we scale it up to the full length of the circumference
        let d = distance * cache.full_distance;
        let distances = &cache.distances;
        // Magic: we find the right edge in log time (std::lower_bound)
        let idx = distances.partition_point(|&x| x < d);
        let edge = cache.emap[idx]; // extrac the edge
        // Get the remaining distance on the target edge
        let ed = d - (if idx > 0 { distances[idx - 1] } else { 0. });
        // geometry_traits.hpp:455-468 `_Segment::angleToXaxis()`
        let dx = edge.1.x - edge.0.x;
        let dy = edge.1.y - edge.0.y;
        let mut angle = (dy as f64).atan2(dx as f64);
        if angle.is_sign_negative() {
            angle += 2. * std::f64::consts::PI;
        }
        // Get the point on the edge which lies in ed distance from the start
        Point::new(edge.0.x + (ed * angle.cos()).round() as Coord, edge.0.y + (ed * angle.sin()).round() as Coord)
    }

    pub fn coords(&self, distance: f64) -> Point {
        Self::coords_cache(&self.contour_, distance)
    }
    pub fn coords_hole(&self, hidx: usize, distance: f64) -> Point {
        Self::coords_cache(&self.holes_[hidx], distance)
    }
    pub fn circumference(&self) -> f64 {
        self.contour_.full_distance
    }
    pub fn circumference_hole(&self, hidx: usize) -> f64 {
        self.holes_[hidx].full_distance
    }
    pub fn hole_count(&self) -> usize {
        self.holes_.len()
    }
}

/// TreeSupport.cpp:3613-3889 `void TreeSupport::generate_contact_points()`
///
/// FIDELITY-NOTE: the tbb::parallel_for over the layers runs in order; every layer fills its own
/// `contact_nodes[layer_nr - 1]`, and `all_nodes` (a concurrent vector whose order the threads decide) is filled in
/// layer order.
pub fn generate_contact_points(this: &mut TreeSupport<'_>) {
    use ts::{bbox_radius, intersection_ex, is_stable, offset2_ex, offset_ex, point_div, point_rotate, safe_offset_inc, std_clamp, vec2d_normalized};
    let config = this.m_object.config();
    let point_spread: CoordF = scale_(config.float("tree_support_branch_distance"));
    let max_bridge_length: CoordF = scale_(config.float("max_bridge_length"));
    let radius_scaled: Coord = scale_(this.base_radius) as Coord;
    let extrusion_width: CoordF = config.float_or_percent("line_width").value;
    let support_expansion = config.float("support_expansion");
    let mut xy_expansion: CoordF = scale_(support_expansion);
    if this.m_support_params.soluble_interface && xy_expansion < EPSILON {
        xy_expansion = scale_(2.);
    }

    let _on_buildplate_only = this.m_object.config().boolean("support_on_build_plate_only");
    let roof_enabled = config.int("support_interface_top_layers") > 0;
    let force_tip_to_roof = roof_enabled && this.m_support_params.soluble_interface;

    //First generate grid points to cover the entire area of the print.
    let bounding_box = this.m_object.bounding_box();
    let bounding_box_size = Point::new(bounding_box.max.x - bounding_box.min.x, bounding_box.max.y - bounding_box.min.y);
    let rotate_angle: f64 = 22.0 / 180.0 * M_PI;

    let center = point_div(Point::new(bounding_box.max.x + bounding_box.min.x, bounding_box.max.y + bounding_box.min.y), 2);
    let sin_angle = rotate_angle.sin();
    let cos_angle = rotate_angle.cos();
    let rotated_dims = point_div(
        point_from_f64(
            (bounding_box_size.x as f64).mul_add(cos_angle, bounding_box_size.y as f64 * sin_angle),
            (bounding_box_size.x as f64).mul_add(sin_angle, bounding_box_size.y as f64 * cos_angle),
        ),
        2,
    );

    let mut grid_points: Vec<Point> = Vec::new();
    let sample_step: CoordF = point_spread.max(max_bridge_length / 2.);
    // `auto x = -rotated_dims(0)` is a coord_t: `x += sample_step` truncates every step.
    let mut x: Coord = -rotated_dims.x;
    while x < rotated_dims.x {
        let mut y: Coord = -rotated_dims.y;
        while y < rotated_dims.y {
            let mut pt = Point::new(x, y);
            pt = point_rotate(pt, cos_angle, sin_angle);
            pt = Point::new(pt.x + center.x, pt.y + center.y);
            if bounding_box.contains_point(&pt) {
                grid_points.push(pt);
            }
            y = (y as f64 + sample_step) as Coord;
        }
        x = (x as f64 + sample_step) as Coord;
    }

    let layer_height: CoordF = config.float("layer_height");
    let z_distance_top: CoordF = this.top_z_distance as f64;
    // round_up_divide<double>: (dividend + divisor - 1) / divisor
    let z_distance_top_layers: i32 = {
        let dividend = scale_(z_distance_top);
        let divisor = scale_(layer_height);
        ((dividend + divisor - 1.) / divisor + 1.) as i32
    }; //Support must always be 1 layer below overhang.
    let gap_layers: i32 = if z_distance_top == 0. { 0 } else { 1 };

    let mut support_roof_layers: usize = config.int("support_interface_top_layers") as usize;
    if support_roof_layers > 0 {
        support_roof_layers += 1;
    }
    // thresh_angle and half_overhang_distance are not read.

    // fix bug of generating support for very thin objects
    let n_layers = this.m_object.layers().len();
    if n_layers <= (z_distance_top_layers + 1) as usize {
        return;
    }

    this.contact_nodes.clear();
    this.contact_nodes.resize(n_layers, Vec::new());

    // add vertical enforcer points
    // Layer.hpp zs_from_layers(): `(float)l->slice_z`
    let zs: Vec<f32> = this.m_object.layers().iter().map(|l| l.slice_z as f32).collect();
    let mut vertical_enforcer_points_by_layers: Vec<Vec<(Point, Point)>> = vec![Vec::new(); this.m_object.layer_count()];
    for pt_and_normal in &this.m_vertical_enforcer_points {
        let pt = pt_and_normal.0;
        let normal = pt_and_normal.1; // normal seems useless
        let iter = zs.partition_point(|&z| z < pt[2]);
        if iter != zs.len() {
            let layer_nr = iter;
            if layer_nr > 0 && layer_nr < this.contact_nodes.len() {
                // { to_2d(pt).cast<coord_t>(), scaled(to_2d(normal)) }
                vertical_enforcer_points_by_layers[layer_nr].push((
                    Point::new(pt[0] as Coord, pt[1] as Coord),
                    Point::new(
                        (normal[0] / libslic3r::libslic3r::scaling_factor() as f32) as Coord,
                        (normal[1] / libslic3r::libslic3r::scaling_factor() as f32) as Coord,
                    ),
                ));
            }
        }
    }

    let mut nonempty_layers: i32 = 0;
    let mut all_nodes: Vec<[f32; 3]> = Vec::new();
    let soluble_interface = this.m_support_params.soluble_interface;
    let support_style = this.m_support_params.support_style;
    let xy_distance = this.m_ts_data.m_xy_distance;
    let support_object_xy_distance = this.m_object.config().float("support_object_xy_distance");
    for layer_nr in 1..n_layers {
        if (this.canceled)() {
            break;
        }
        let (loverhangs_with_type, layer_bottom_z, lower_lslices_extrudable) = {
            let layer = this.m_object.get_layer(layer_nr as i32);
            let lower = this.m_object.get_layer(layer_nr as i32 - 1);
            (layer.loverhangs_with_type.clone(), layer.bottom_z(), lower.lslices_extrudable.clone())
        };
        let mut ctx = ContactPointsLayer {
            layer_nr,
            curr_nodes: std::mem::take(&mut this.contact_nodes[layer_nr - 1]),
            already_inserted: HashSet::new(),
            bottom_z: layer_bottom_z,
            added: false, // Did we add a point this way?
            is_sharp_tail: false,
        };

        // take the least restrictive avoidance possible
        // (shadowed by the one of every overhang below, so not read)
        let relevant_forbidden_layer: ExPolygons = offset_ex(&this.m_ts_data.m_layer_outlines[layer_nr - 1], scale_(MIN_BRANCH_RADIUS) as f32);
        // prevent rounding errors down the line, points placed directly on the line of the forbidden area may not be added otherwise.
        let _relevant_forbidden_layer: ExPolygons =
            cx::offset_ex(&cx::union_ex(&relevant_forbidden_layer), (0.005 / libslic3r::libslic3r::scaling_factor()) as f32, libslic3r::clipper::JoinType::jtMiter, 1.2);

        // Ported from Bambu 976b5062c + f9d99ec8c:
        // Type-based classification replaces area-threshold binary cliff.
        let extrudable_collision = offset_ex(&lower_lslices_extrudable, xy_distance as f32);
        for overhang_with_type in &loverhangs_with_type {
            let overhang_part = &overhang_with_type.0;
            let overhang_type = overhang_with_type.1;
            ctx.is_sharp_tail = (overhang_type & OverhangType::SHARP_TAIL.0 as i32) != 0;
            let mut add_interface = force_tip_to_roof || overhang_part.area() > this.minimum_roof_area;
            let relevant_forbidden = this.get_collision(0., layer_nr - 1);
            let mut overhangs: ExPolygons = vec![overhang_part.clone()];
            let mut overhangs_regular: ExPolygons;
            if !ctx.is_sharp_tail && (support_expansion > EPSILON) {
                overhangs = safe_offset_inc(
                    &vec![overhang_part.clone()],
                    scale_(support_expansion) as Coord,
                    &relevant_forbidden,
                    scale_(MIN_BRANCH_RADIUS * 1.75) as Coord,
                    0,
                    1,
                );
            }
            if support_style == SupportMaterialStyle::SmsTreeHybrid as i32
                && (overhang_type & (OverhangType::BIG_FLAT.0 as i32 | OverhangType::THIN_PLATE.0 as i32)) != 0
            {
                let outlines_below_expanded = offset_ex(&this.m_ts_data.m_layer_outlines_below[layer_nr - 1], scale_(support_object_xy_distance) as f32);
                overhangs_regular = intersection_ex(&overhangs, &outlines_below_expanded);
                let mut overhangs_normal = offset2_ex(
                    &ts::diff_ex(std::slice::from_ref(overhang_part), &overhangs_regular),
                    scale_(extrusion_width) as f32,
                    -scale_(extrusion_width) as f32,
                );
                if add_interface && xy_expansion > EPSILON && !ctx.is_sharp_tail {
                    overhangs_normal = safe_offset_inc(
                        &overhangs_normal,
                        xy_expansion as Coord,
                        &outlines_below_expanded,
                        scale_(MIN_BRANCH_RADIUS * 1.75) as Coord,
                        0,
                        1,
                    );
                }
                // if the outside area is still big, we can need normal nodes
                let gap_width: Coord = (scale_(extrusion_width / 2.) + scale_(xy_distance)) as Coord;
                let mut overhangs_normal_split: ExPolygons = Vec::new();
                let collision_layer = this.get_collision(0., layer_nr);
                for overhang in &overhangs_normal {
                    let sub_overhangs = ts::expolygon_split_expoly_with_holes(overhang, gap_width, &collision_layer);
                    if !sub_overhangs.is_empty() {
                        for sub in sub_overhangs {
                            overhangs_normal_split.push(sub);
                        }
                    } else {
                        overhangs_normal_split.push(overhang.clone());
                    }
                }
                for overhang in &overhangs_normal_split {
                    if !is_stable(layer_bottom_z as f32, overhang, 0.) || overhang.area() < sq(scale_(2.)) {
                        let unstable = intersection_ex(std::slice::from_ref(overhang), &overhangs);
                        overhangs_regular.extend(unstable);
                        continue;
                    }
                    let overhang_bounds = libslic3r::geometry::get_extents_expoly(overhang);
                    let radius = bbox_radius(&overhang_bounds) * libslic3r::libslic3r::scaling_factor();
                    let candidate = point_div(Point::new(overhang_bounds.min.x + overhang_bounds.max.x, overhang_bounds.min.y + overhang_bounds.max.y), 2);
                    let Some(contact_node) = contact_points_insert_point(
                        this,
                        &mut ctx,
                        candidate,
                        overhang,
                        radius,
                        true,
                        true,
                        radius_scaled,
                        support_roof_layers,
                        gap_layers,
                        z_distance_top,
                    ) else {
                        continue;
                    };
                    this.m_ts_data.contact_nodes[contact_node].type_ = ts::TreeNodeType::EPolygon;
                    ctx.curr_nodes.push(contact_node);
                }
            } else {
                overhangs_regular = overhangs.clone();
            }

            // if (!is_sharp_tail && layer->lower_layer)
            if !ctx.is_sharp_tail {
                overhangs_regular = ts::diff_ex(&overhangs_regular, &extrudable_collision);
            }
            for overhang in &overhangs_regular {
                if ctx.is_sharp_tail && !soluble_interface && overhang.area() < sq(scale_(2.)) {
                    add_interface = false;
                }
                let overhang_bounds = libslic3r::geometry::get_extents_expoly(overhang);
                let radius: f64 = std_clamp(bbox_radius(&overhang_bounds) * libslic3r::libslic3r::scaling_factor(), MIN_BRANCH_RADIUS, this.base_radius);
                // add supports at corners for both auto and manual overhangs, github #2008
                let points = &overhang.contour.points;
                let n_size = points.len() as i32;
                for i in 0..n_size {
                    let pt = points[i as usize];
                    let v1 = vec2d_normalized(pt, points[((i - 1 + n_size) % n_size) as usize]);
                    let v2 = vec2d_normalized(pt, points[((i + 1) % n_size) as usize]);
                    if v1.0 * v2.0 + v1.1 * v2.1 > -0.7 {
                        // angle smaller than 135 degrees
                        let contact_node = contact_points_insert_point(
                            this,
                            &mut ctx,
                            pt,
                            overhang,
                            radius,
                            false,
                            add_interface,
                            radius_scaled,
                            support_roof_layers,
                            gap_layers,
                            z_distance_top,
                        );
                        if let Some(contact_node) = contact_node {
                            this.m_ts_data.contact_nodes[contact_node].is_corner = true;
                        }
                    }
                }

                // add supports along contours
                let edge_cache = EdgeCache::new(overhang);
                for i in 0..edge_cache.hole_count() + 1 {
                    let step = point_spread / (if i == 0 { edge_cache.circumference() } else { edge_cache.circumference_hole(i - 1) });
                    let mut distance = 0.0_f64;
                    while distance < 1. {
                        let pt = if i == 0 { edge_cache.coords(distance) } else { edge_cache.coords_hole(i - 1, distance) };
                        contact_points_insert_point(
                            this,
                            &mut ctx,
                            pt,
                            overhang,
                            radius,
                            false,
                            add_interface,
                            radius_scaled,
                            support_roof_layers,
                            gap_layers,
                            z_distance_top,
                        );
                        distance += step;
                    }
                }

                // don't add inner supports for sharp tails
                if ctx.is_sharp_tail {
                    continue;
                }

                // add inner supports
                // overhang_bounds.inflated(-radius_scaled);  (the inflated copy is dropped)
                let overhang_inner = offset_ex(std::slice::from_ref(overhang), -(radius_scaled as f32));
                for &candidate in &grid_points {
                    if overhang_bounds.contains_point(&candidate) {
                        // BBS: move_inside_expoly shouldn't be used if candidate is already inside, as it moves point to boundary and the inside is not well supported!
                        let is_inside = is_inside_ex(&overhang_inner, &candidate);
                        if is_inside {
                            contact_points_insert_point(
                                this,
                                &mut ctx,
                                candidate,
                                overhang,
                                radius,
                                false,
                                add_interface,
                                radius_scaled,
                                support_roof_layers,
                                gap_layers,
                                z_distance_top,
                            );
                        }
                    }
                }
            }
        }
        for pt_and_normal in &vertical_enforcer_points_by_layers[layer_nr] {
            ctx.is_sharp_tail = true; // fake it as sharp tail point so the contact distance will be 0
            let vertical_enforcer_point = pt_and_normal.0;
            // insert_point(vertical_enforcer_point, ExPolygon(), false): the radius is `false`, 0
            let node = contact_points_insert_point(
                this,
                &mut ctx,
                vertical_enforcer_point,
                &ExPolygon::default(),
                0.,
                false,
                true,
                radius_scaled,
                support_roof_layers,
                gap_layers,
                z_distance_top,
            );
            if let Some(node) = node {
                this.m_ts_data.contact_nodes[node].skin_direction = pt_and_normal.1;
            }
        }
        if !ctx.curr_nodes.is_empty() {
            nonempty_layers += 1;
        }
        for &node in &ctx.curr_nodes {
            let n = &this.m_ts_data.contact_nodes[node];
            all_nodes.push([n.position.x as f32, n.position.y as f32, scale_(n.print_z) as f32]);
        }
        this.contact_nodes[layer_nr - 1] = ctx.curr_nodes;
    }

    let n_nodes = all_nodes.len() as i32;
    this.avg_node_per_layer = 0;
    this.nodes_angle = 0.;
    if n_nodes > 0 {
        this.avg_node_per_layer = n_nodes / nonempty_layers;
        // get orientation of nodes by line fitting
        // line: y=kx+b, where
        //       k=tan(nodes_angle)=(n\sum{xy}-\sum{x}\sum{y})/(n\sum{x^2}-\sum{x}^2)
        let (mut mx, mut my, mut mxy, mut mx2) = (0.0_f32, 0.0_f32, 0.0_f32, 0.0_f32);
        for pt in &all_nodes {
            // `unscale_(pt(0))`: the float times the double SCALING_FACTOR
            let x: f32 = (pt[0] as f64 * libslic3r::libslic3r::scaling_factor()) as f32;
            let y: f32 = (pt[1] as f64 * libslic3r::libslic3r::scaling_factor()) as f32;
            mx += x;
            my += y;
            mxy = x.mul_add(y, mxy);
            mx2 = x.mul_add(x, mx2);
        }
        let n = n_nodes as f32;
        this.nodes_angle = n.mul_add(mxy, -(mx * my)).atan2(n.mul_add(mx2, -(mx * mx)));
    }
}

/// TreeSupport.cpp:3482-3611 `std::vector<LayerHeightData> TreeSupport::plan_layer_heights()`
///
/// The support layers are added with `add_tree_support_layer(support_layer_nr, print_z, height, print_z)`: the second
/// argument is the height and the third the print_z (PrintObject.cpp:867), so a layer is made with them swapped, and
/// draw_circles() sets both from `layer_heights` again.
pub fn plan_layer_heights(this: &mut TreeSupport<'_>) -> Vec<LayerHeightData> {
    use std::collections::BTreeMap;
    use ts::MapKeyF64;
    let mut layer_heights: Vec<LayerHeightData> = Vec::new();
    let mut z_heights: BTreeMap<MapKeyF64, CoordF> = BTreeMap::new(); // print_z:height
    if !this.m_support_params.independent_layer_height {
        layer_heights.resize(this.m_object.layer_count(), LayerHeightData::default());
        for layer_nr in 0..this.m_object.layer_count() {
            let layer = this.m_object.get_layer(layer_nr as i32);
            z_heights.insert(MapKeyF64(layer.print_z), layer.height);
            layer_heights[layer_nr] = LayerHeightData::from_values(layer.print_z, layer.height, layer_nr);
        }
    } else {
        let max_layer_height = this.m_slicing_params.max_suport_layer_height;
        let min_layer_height = this.m_slicing_params.min_layer_height;
        let mut bounds: BTreeMap<MapKeyF64, CoordF> = BTreeMap::new(); // print_z: height
        // Keep first layer still
        let layer0_print_z = this.m_object.get_layer(0).print_z;
        let layer0_height = this.m_object.get_layer(0).height;
        bounds.insert(MapKeyF64(layer0_print_z), layer0_height);
        let mut obj_layer_zs: Vec<f32> = Vec::with_capacity(this.m_object.layer_count());
        for l in this.m_object.layers() {
            obj_layer_zs.push(l.print_z as f32);
        }
        z_heights.insert(MapKeyF64(layer0_print_z), layer0_height);
        // Collect top contact layers
        for layer_nr in 1..this.contact_nodes.len() {
            if !this.contact_nodes[layer_nr].is_empty() {
                let front = &this.m_ts_data.contact_nodes[this.contact_nodes[layer_nr][0]];
                let print_z = front.print_z;
                let height = front.height;
                // insertion will fail if there is already a key of print_z, so no need to check
                bounds.entry(MapKeyF64(print_z)).or_insert(height);
                bounds.entry(MapKeyF64(print_z - height)).or_insert(0.); // the bottom_z of the layer
            }
        }

        let bounds_vec: Vec<(CoordF, CoordF)> = bounds.iter().map(|(k, v)| (k.0, *v)).collect();
        let mut it1 = 0usize;
        for it2 in 1..bounds_vec.len() {
            let z2 = bounds_vec[it2].0;
            let z1 = bounds_vec[it1].0;
            let dist = z2 - z1;
            if dist < min_layer_height - EPSILON {
                continue;
            }

            // Insert intermediate layers.
            let n_layers_extra = (dist / max_layer_height).ceil() as usize;
            let step = dist / n_layers_extra as CoordF;
            let mut print_z = z1 + step;
            for _i in 0..n_layers_extra {
                z_heights.insert(MapKeyF64(print_z), step);
                print_z += step;
            }
            it1 = it2;
        }

        // map z_heights to layer_heights
        let mut obj_layer_nr: usize = 0;
        layer_heights.resize(z_heights.len(), LayerHeightData::default());
        for (i, (k, v)) in z_heights.iter().enumerate() {
            let print_z = k.0;
            let height = *v;
            while obj_layer_nr < obj_layer_zs.len() && (obj_layer_zs[obj_layer_nr] as f64) < print_z - height / 2. {
                obj_layer_nr += 1;
            }
            layer_heights[i] = LayerHeightData::from_values(print_z, height, obj_layer_nr);
        }
    }

    // add support layers according to layer_heights
    let mut support_layer_nr: i32 = this.m_raft_layers as i32;
    for i in 0..layer_heights.len() {
        let id = this
            .m_object
            .add_tree_support_layer(support_layer_nr, layer_heights[i].print_z, layer_heights[i].height, layer_heights[i].print_z)
            .layer
            .id();
        if id > this.m_raft_layers {
            // SupportLayer *lower_layer = m_object->get_support_layer(ts_layer->id() - 1);
            // The links are the positions in `m_support_layers`, which is what the ids of these layers are.
            let n = this.m_object.m_support_layers.len();
            if id - 1 < n {
                this.m_object.m_support_layers[id - 1].layer.upper_layer_id = Some(n - 1);
                this.m_object.m_support_layers[n - 1].layer.lower_layer_id = Some(id - 1);
            }
        }
        support_layer_nr += 1;
    }

    // re-distribute contact_nodes to support layers
    let mut contact_nodes2: Vec<Vec<NodeId>> = vec![Vec::new(); support_layer_nr as usize];
    for layer_nr in 0..this.contact_nodes.len() {
        if this.contact_nodes[layer_nr].is_empty() {
            continue;
        }
        let node1_print_z = this.m_ts_data.contact_nodes[this.contact_nodes[layer_nr][0]].print_z;
        // std::min_element: the first of the smallest
        let mut it = 0usize;
        for l in 1..layer_heights.len() {
            if (layer_heights[l].print_z - node1_print_z).abs() < (layer_heights[it].print_z - node1_print_z).abs() {
                it = l;
            }
        }
        let layer_nr2 = it;
        let src = this.contact_nodes[layer_nr].clone();
        contact_nodes2[layer_nr2].extend(src);
    }
    this.contact_nodes = contact_nodes2;

    // adjust contact nodes' distance_to_top and support_roof_layers_below according to layer_heights
    // In case of very large top z distance, one gap layer is not enough, we need to split it into multiple layers
    for layer_nr in 0..this.contact_nodes.len() {
        if this.contact_nodes[layer_nr].is_empty() {
            continue;
        }
        let node1_height = this.m_ts_data.contact_nodes[this.contact_nodes[layer_nr][0]].height;
        let new_height = layer_heights[layer_nr].height;
        if (node1_height - new_height).abs() < EPSILON {
            continue;
        }
        if (this.top_z_distance as f64) < EPSILON && node1_height < EPSILON {
            continue; // top_z_distance==0, this is soluable interface
        }
        let mut accum_height: CoordF = 0.;
        let mut num_layers: i32 = 0;
        let mut i = layer_nr as i32;
        while i >= 0 {
            if layer_heights[i as usize].height > EPSILON {
                accum_height += layer_heights[i as usize].height;
                num_layers += 1;
                if accum_height > node1_height - EPSILON {
                    break;
                }
            }
            i -= 1;
        }
        for &node in &this.contact_nodes[layer_nr] {
            let n = &mut this.m_ts_data.contact_nodes[node];
            n.height = new_height;
            n.distance_to_top = -num_layers;
            n.support_roof_layers_below += num_layers - 1;
        }
    }
    layer_heights
}

/// TreeSupport.cpp:3403-3480 `void TreeSupport::smooth_nodes()`
pub fn smooth_nodes(this: &mut TreeSupport<'_>) {
    use ts::{point_div, TreeNodeType};
    for layer_nr in 0..this.contact_nodes.len() {
        if this.contact_nodes[layer_nr].is_empty() {
            continue;
        }
        for &node in &this.contact_nodes[layer_nr] {
            this.m_ts_data.contact_nodes[node].is_processed = false;
        }
    }

    // `scale_(m_object_config->support_line_width / 2)`: the value of the option, a percentage too
    let max_move: f32 = scale_(this.m_object.config().float_or_percent("support_line_width").value / 2.) as f32;
    // if the branch is very tall, the tip also needs extra wall
    let thresh_tall_branch: f32 = 100.;
    let thresh_dist_to_top: f32 = 30.;

    let nodes = &mut this.m_ts_data.contact_nodes;
    for layer_nr in 0..this.contact_nodes.len() {
        if this.contact_nodes[layer_nr].is_empty() {
            continue;
        }
        for &node in &this.contact_nodes[layer_nr] {
            if !nodes[node].is_processed {
                let mut pts: Vec<Point> = Vec::new();
                let mut radii: Vec<f64> = Vec::new();
                let mut branch: Vec<NodeId> = Vec::new();
                let mut p_node: Option<NodeId> = Some(node);
                let mut total_height: f32 = 0.;
                // add a fixed head if it's not a polygon node, see STUDIO-4403
                // Polygon node can't be added because the move distance might be huge, making the nodes in between jump and dangling
                if let Some(child) = nodes[node].child {
                    if nodes[child].type_ != TreeNodeType::EPolygon {
                        pts.push(nodes[child].position);
                        radii.push(nodes[child].radius);
                        branch.push(child);
                        total_height = (total_height as f64 + nodes[child].height) as f32;
                    }
                }
                loop {
                    let p = p_node.unwrap();
                    pts.push(nodes[p].position);
                    radii.push(nodes[p].radius);
                    branch.push(p);
                    total_height = (total_height as f64 + nodes[p].height) as f32;
                    p_node = nodes[p].parent;
                    if !(p_node.is_some() && !nodes[p_node.unwrap()].is_processed) {
                        break;
                    }
                }
                if pts.len() < 3 {
                    continue;
                }

                let mut pts1 = pts.clone();
                let mut radii1 = radii.clone();
                // TODO here we assume layer height gap is constant. If not true, need to consider height jump
                const ITERATIONS: usize = 100;
                for k in 0..ITERATIONS {
                    for i in 1..pts.len() - 1 {
                        let pt = point_div(Point::new(pts[i - 1].x + pts[i].x + pts[i + 1].x, pts[i - 1].y + pts[i].y + pts[i + 1].y), 3);
                        pts1[i] = pt;
                        radii1[i] = (radii[i - 1] + radii[i] + radii[i + 1]) / 3.;
                        if k == ITERATIONS - 1 {
                            let b = &mut nodes[branch[i]];
                            b.position = pt;
                            b.radius = radii1[i];
                            b.movement = point_div(Point::new(pts[i + 1].x - pts[i - 1].x, pts[i + 1].y - pts[i - 1].y), 2);
                            b.is_processed = true;
                            if b.parents.len() > 1
                                || (b.movement.x as f32 > max_move || b.movement.y as f32 > max_move)
                                || (total_height > thresh_tall_branch && b.dist_mm_to_top < thresh_dist_to_top as f64)
                            {
                                b.need_extra_wall = true;
                            }
                        }
                    }
                    if k < ITERATIONS - 1 {
                        std::mem::swap(&mut pts, &mut pts1);
                        std::mem::swap(&mut radii, &mut radii1);
                    } else {
                        // interpolate need_extra_wall in the end
                        for i in 1..branch.len() - 1 {
                            if nodes[branch[i - 1]].need_extra_wall && nodes[branch[i + 1]].need_extra_wall {
                                nodes[branch[i]].need_extra_wall = true;
                            }
                        }
                    }
                }
            }
        }
    }
}

/// A libc++ `std::unordered_map<Point, SupportNode*, PointHash>` that is only inserted into and looked up, with its
/// iteration order: drop_nodes() hands its nodes to the spanning tree and walks them in that order. `PointHash`
/// (Point.hpp:375-379) is `coord_t((89 * 31 + int64_t(x)) * 31 + y)`; the table is the one of `__hash_table`, a
/// singly linked list whose buckets point at the node before their first one, with a load factor of 1.
#[derive(Default)]
pub struct LibcxxPointMap {
    /// (hash, key, value, next)
    nodes: Vec<(u64, Point, Option<NodeId>, Option<usize>)>,
    /// First node of the list (`__p1_.first().__next_`).
    head: Option<usize>,
    /// Per bucket: the node before its first node. `Some(None)` is the before-begin anchor, `None` an empty bucket.
    buckets: Vec<Option<Option<usize>>>,
}

impl LibcxxPointMap {
    pub fn new() -> Self {
        Self::default()
    }

    fn hash(key: &Point) -> u64 {
        ((89i64 * 31).wrapping_add(key.x).wrapping_mul(31).wrapping_add(key.y)) as u64
    }

    /// `std::__constrain_hash`
    fn constrain(h: u64, bc: usize) -> usize {
        let bc64 = bc as u64;
        if bc64 & (bc64 - 1) == 0 {
            (h & (bc64 - 1)) as usize
        } else if h < bc64 {
            h as usize
        } else {
            (h % bc64) as usize
        }
    }

    fn next_of(&self, pred: Option<usize>) -> Option<usize> {
        match pred {
            None => self.head,
            Some(i) => self.nodes[i].3,
        }
    }

    fn set_next(&mut self, pred: Option<usize>, next: Option<usize>) {
        match pred {
            None => self.head = next,
            Some(i) => self.nodes[i].3 = next,
        }
    }

    /// `std::__next_prime`: the smallest prime not below `n`.
    fn next_prime(mut n: usize) -> usize {
        fn is_prime(n: usize) -> bool {
            if n < 2 {
                return false;
            }
            let mut d = 2usize;
            while d * d <= n {
                if n % d == 0 {
                    return false;
                }
                d += 1;
            }
            true
        }
        while !is_prime(n) {
            n += 1;
        }
        n
    }

    /// `__hash_table::__rehash_unique` on the growing path, with `__do_rehash`.
    fn rehash(&mut self, mut n: usize) {
        if n == 1 {
            n = 2;
        } else if n & (n - 1) != 0 {
            n = Self::next_prime(n);
        }
        if n <= self.buckets.len() {
            return;
        }
        self.buckets = vec![None; n];
        let mut pp: Option<usize> = None; // before-begin
        let Some(first) = self.head else { return };
        let mut phash = Self::constrain(self.nodes[first].0, n);
        self.buckets[phash] = Some(pp);
        pp = Some(first);
        let mut cp = self.nodes[first].3;
        while let Some(c) = cp {
            let chash = Self::constrain(self.nodes[c].0, n);
            if chash == phash {
                pp = Some(c);
            } else if self.buckets[chash].is_none() {
                self.buckets[chash] = Some(pp);
                pp = Some(c);
                phash = chash;
            } else {
                // Unlink `c` and put it behind its bucket's predecessor.
                let after = self.nodes[c].3;
                self.set_next(pp, after);
                let bucket_pred = self.buckets[chash].unwrap();
                let bucket_first = self.next_of(bucket_pred);
                self.nodes[c].3 = bucket_first;
                self.set_next(bucket_pred, Some(c));
            }
            cp = self.next_of(pp);
        }
    }

    fn find(&self, key: &Point) -> Option<usize> {
        let hash = Self::hash(key);
        let bc = self.buckets.len();
        if bc == 0 {
            return None;
        }
        let chash = Self::constrain(hash, bc);
        let pred = self.buckets[chash]?;
        let mut nd = self.next_of(pred);
        while let Some(i) = nd {
            let (h, k, _, next) = self.nodes[i];
            if !(h == hash || Self::constrain(h, bc) == chash) {
                break;
            }
            if h == hash && k == *key {
                return Some(i);
            }
            nd = next;
        }
        None
    }

    /// `operator[]`: the value under `key`, a null pointer if new.
    pub fn entry(&mut self, key: Point) -> &mut Option<NodeId> {
        if let Some(i) = self.find(&key) {
            return &mut self.nodes[i].2;
        }
        let hash = Self::hash(&key);
        let mut bc = self.buckets.len();
        let size = self.nodes.len();
        if (size + 1) as f32 > bc as f32 * 1.0f32 || bc == 0 {
            let is_power2 = bc > 2 && (bc & (bc - 1)) == 0;
            let want = (2 * bc + usize::from(!is_power2)).max(((size + 1) as f32 / 1.0f32).ceil() as usize);
            self.rehash(want);
            bc = self.buckets.len();
        }
        let chash = Self::constrain(hash, bc);
        let new_idx = self.nodes.len();
        self.nodes.push((hash, key, None, None));
        match self.buckets[chash] {
            None => {
                // Empty bucket: to the front of the list.
                self.nodes[new_idx].3 = self.head;
                self.head = Some(new_idx);
                self.buckets[chash] = Some(None);
                if let Some(next) = self.nodes[new_idx].3 {
                    let next_bucket = Self::constrain(self.nodes[next].0, bc);
                    self.buckets[next_bucket] = Some(Some(new_idx));
                }
            }
            Some(pred) => {
                let after = self.next_of(pred);
                self.nodes[new_idx].3 = after;
                self.set_next(pred, Some(new_idx));
            }
        }
        &mut self.nodes[new_idx].2
    }

    /// `nodes_this_part[key]` of a key that is there.
    pub fn at(&self, key: &Point) -> NodeId {
        let i = self.find(key).expect("a vertex of the spanning tree is a node of the part");
        self.nodes[i].2.expect("a node of the part")
    }

    /// The entries in the order the iterators of the table walk them.
    pub fn in_order(&self) -> Vec<(Point, NodeId)> {
        let mut out = Vec::with_capacity(self.nodes.len());
        let mut cur = self.head;
        while let Some(i) = cur {
            out.push((self.nodes[i].1, self.nodes[i].2.expect("a node of the part")));
            cur = self.nodes[i].3;
        }
        out
    }
}

/// TreeSupport.cpp:70-78 `inline Point normal(Point pt, double scale)`: Snapmaker Orca's returns a vector shorter than
/// SCALED_EPSILON as it is.
pub fn normal(pt: Point, scale: f64) -> Point {
    let length = scale_(ts::vsize2_with_unscale(pt).sqrt());
    // SCALED_EPSILON: scale_(EPSILON)
    if length < scale_(EPSILON) {
        return pt;
    }
    // `pt * (scale / length)`: the member operator* of a non-const Point
    ts::point_mul(pt, scale / length)
}

/// TreeSupport.cpp:2782-2790 the lambda `get_max_move_dist` of drop_nodes()
pub fn get_max_move_dist(this: &mut TreeSupport<'_>, node: NodeId, tan_angle: f64, support_extrusion_width: CoordF, power: i32) -> f64 {
    if this.m_ts_data.contact_nodes[node].max_move_dist == 0. {
        let radius = get_radius(this, node);
        let n = &mut this.m_ts_data.contact_nodes[node];
        n.radius = radius;
        n.max_move_dist = (tan_angle * n.height).min(support_extrusion_width);
    }
    let mut move_dist = this.m_ts_data.contact_nodes[node].max_move_dist;
    if power == 2 {
        move_dist = sq(move_dist);
    }
    move_dist
}

/// TreeSupport.cpp:2795-2842 the avoidance and collision areas of every radius a node of drop_nodes() may have.
pub fn precalculate_avoidance(this: &mut TreeSupport<'_>) {
    use ts::MapKeyF64;
    // precalculate avoidance of all possible radii.
    // This will cause computing more (radius, layer_nr) pairs, but it's worth to do so since we are doning this in parallel.
    // get all the possible radiis
    let n = this.contact_nodes.len();
    let mut all_layer_radius: Vec<std::collections::BTreeSet<MapKeyF64>> = vec![Default::default(); n];
    let mut all_layer_node_dist: Vec<std::collections::BTreeSet<MapKeyF64>> = vec![Default::default(); n];
    let mut layer_nr = n - 1;
    while layer_nr > 0 {
        for &p_node in &this.contact_nodes[layer_nr] {
            all_layer_node_dist[layer_nr].insert(MapKeyF64(this.m_ts_data.contact_nodes[p_node].dist_mm_to_top));
        }
        let layer_nr_next = layer_nr - 1;
        if layer_nr_next <= n - 1 && layer_nr_next > 0 {
            let dists: Vec<f64> = all_layer_node_dist[layer_nr].iter().map(|d| d.0).collect();
            for node_dist in dists {
                all_layer_node_dist[layer_nr_next].insert(MapKeyF64(node_dist + this.m_ts_data.layer_heights[layer_nr].height));
            }
        }
        let dists: Vec<f64> = all_layer_node_dist[layer_nr].iter().map(|d| d.0).collect();
        for node_dist in dists {
            all_layer_radius[layer_nr].insert(MapKeyF64(calc_radius(this, node_dist)));
        }
        layer_nr -= 1;
    }
    // parallel pre-compute avoidance
    for layer_nr in 0..n - 1 {
        for node_radius in &all_layer_radius[layer_nr] {
            let obj_layer_nr = this.m_ts_data.layer_heights[layer_nr].obj_layer_nr;
            this.m_ts_data.get_avoidance(node_radius.0, obj_layer_nr, 0);
            this.get_collision(0., obj_layer_nr);
            this.get_collision(node_radius.0, obj_layer_nr);
        }
    }
}

/// TreeSupport.cpp:3357-3399 the end of a layer in drop_nodes(): the branches that nothing holds leave their layers.
pub fn prune_unsupported_branches(this: &mut TreeSupport<'_>, mut unsupported_branch_leaves: std::collections::VecDeque<(usize, NodeId)>) {
    macro_rules! n {
        ($id:expr) => {
            this.m_ts_data.contact_nodes[$id]
        };
    }
    // Prune all branches that couldn't find support on either the model or the buildplate (resulting in 'mid-air' branches).
    while let Some(&entry) = unsupported_branch_leaves.back() {
        unsupported_branch_leaves.pop_back();
        let mut i_node_opt = Some(entry.1);
        while let Some(i_node) = i_node_opt {
            let i_layer = n!(i_node).obj_layer_nr as usize;
            // update the parent-child chain
            let (parent, child) = (n!(i_node).parent, n!(i_node).child);
            if let Some(parent) = parent {
                n!(parent).child = child;
                let parents = n!(i_node).parents.clone();
                for p in parents {
                    if n!(p).child == Some(i_node) {
                        n!(p).child = child;
                    }
                }
            }
            if let Some(child) = child {
                n!(child).parent = parent;
                // `erase(std::find(...))`: the node is a parent of its child
                if let Some(pos) = n!(child).parents.iter().position(|&p| p == i_node) {
                    n!(child).parents.remove(pos);
                }
                let parents = n!(i_node).parents.clone();
                n!(child).parents.extend(parents);
            }
            n!(i_node).is_processed = true; // mark to be deleted later

            let merged = n!(i_node).merged_neighbours.clone();
            for neighbour in merged {
                if !n!(neighbour).is_processed {
                    unsupported_branch_leaves.push_front((i_layer, neighbour));
                }
            }
            i_node_opt = parent;
        }
    }
    let nodes = &this.m_ts_data.contact_nodes;
    for layer_contact_nodes in this.contact_nodes.iter_mut() {
        if !layer_contact_nodes.is_empty() {
            layer_contact_nodes.retain(|&node| !nodes[node].is_processed);
        }
    }
}

/// TreeSupport.cpp:2760-3401 `void TreeSupport::drop_nodes()`
///
/// FIDELITY-NOTE: the two passes over the nodes of a part are `tbb::parallel_for_each`, which append the nodes of the
/// layer below under a mutex in the order the threads reach them; here the nodes are taken in order, the schedule
/// of one thread. The avoidance of all radii is precalculated in order as well.
pub fn drop_nodes(this: &mut TreeSupport<'_>) {
    use super::super::minimum_spanning_tree::MinimumSpanningTree;
    use ts::{
        avoid_object_remove_extra_small_parts, bbox_radius, diff_clipped, intersection_ln, is_inside_ex_poly, is_line_cut_by_contour, move_out_expolys,
        offset2_ex, offset_ex_expolygon, point_div, point_mul, point_norm, polygon_centroid, polygon_closest_vertex, safe_offset_inc, shrink_ex,
        vsize2_with_unscale, TreeNodeType,
    };
    use libslic3r::geometry::Line;
    macro_rules! n {
        ($id:expr) => {
            this.m_ts_data.contact_nodes[$id]
        };
    }
    let config = this.m_object.config();
    // Use Minimum Spanning Tree to connect the points on each layer and move them while dropping them down.
    let support_extrusion_width: CoordF = this.m_support_params.support_extrusion_width;
    let layer_height: CoordF = config.float("layer_height");
    let angle: f64 = config.float("tree_support_branch_angle") * M_PI / 180.;
    let wall_count: i32 = 1.max(config.int("tree_support_wall_count"));
    let tan_angle = angle.tan(); // when nodes are thick, they can move further. this is the max angle
    let max_move_distance: CoordF = if angle < M_PI / 2. { (tan_angle * layer_height) * wall_count as f64 } else { CoordF::MAX };
    let max_move_distance2: f64 = max_move_distance * max_move_distance;
    let _tip_layers: usize = (this.base_radius / layer_height) as usize; //The number of layers to be shrinking the circle to create a tip. This produces a 45 degree angle.
    let radius_sample_resolution: CoordF = this.m_ts_data.m_radius_sample_resolution;
    let support_on_buildplate_only = config.boolean("support_on_build_plate_only");
    let _top_interface_layers: usize = config.int("support_interface_top_layers") as usize;
    SupportNode::set_diameter_angle_scale_factor(this.diameter_angle_scale_factor);
    // Ported from BambuStudio d61ebefa2: bottom expansion grows branch radius in the first
    // DO_NOT_MOVER_UNDER_MM above the bed so tree bases fill cavities/grooves instead of spilling
    // out of them. Bambu gates it on wall_count > 1 || < 0 (their auto is -1); here the range is
    // [0,2] with 0 meaning auto, so the gate is every value except an explicit single wall.
    let bottom_expand_enabled = config.int("tree_support_wall_count") != 1;
    let do_not_mover_under_mm: f64 = this.do_not_mover_under_mm as f64;
    let num_top_interface_layers: usize = this.m_support_params.num_top_interface_layers;
    let is_strong = this.is_strong;

    if this.m_ts_data.layer_heights.is_empty() {
        return;
    }

    precalculate_avoidance(this);

    this.m_spanning_trees.resize(this.contact_nodes.len(), Vec::new());

    let mut layer_nr = this.contact_nodes.len() - 1;
    // Skip layer 0, since we can't drop down the vertices there.
    while layer_nr > 0 {
        let this_layer_nr = layer_nr;
        layer_nr -= 1;
        let layer_nr = this_layer_nr;
        if (this.canceled)() {
            break;
        }
        if this.contact_nodes[layer_nr].is_empty() {
            continue;
        }

        let layer_nr_next = layer_nr - 1;
        let _print_z: CoordF = this.m_ts_data.layer_heights[layer_nr].print_z;
        let print_z_next: CoordF = this.m_ts_data.layer_heights[layer_nr_next].print_z;
        let height_next: CoordF = this.m_ts_data.layer_heights[layer_nr_next].height;
        let obj_layer_nr: usize = this.m_ts_data.layer_heights[layer_nr].obj_layer_nr;
        let obj_layer_nr_next: usize = this.m_ts_data.layer_heights[layer_nr_next].obj_layer_nr;
        // All nodes that are leaves on this layer that would result in unsupported ('mid-air') branches.
        let mut unsupported_branch_leaves: std::collections::VecDeque<(usize, NodeId)> = std::collections::VecDeque::new();

        let progress = 60 + (10. * (1. - layer_nr as f32 / this.contact_nodes.len() as f32)) as i32;
        this.m_print.base.base.set_status(progress, "Generating support", 0, -1);

        let layer_contours: Polygons = this.m_ts_data.get_contours_with_holes(obj_layer_nr);
        let mut mst_line_x_layer_contour_cache: HashMap<(Point, Point), bool> = HashMap::new();

        //Group together all nodes for each part.
        let parts: ExPolygons = this.m_ts_data.m_layer_outlines_below[obj_layer_nr].clone();
        //All nodes that aren't inside a part get grouped together in the 0th part.
        let mut nodes_per_part: Vec<LibcxxPointMap> = (0..1 + parts.len()).map(|_| LibcxxPointMap::new()).collect();
        let layer_contact_nodes = this.contact_nodes[layer_nr].clone();
        for &p_node in &layer_contact_nodes {
            if support_on_buildplate_only && !n!(p_node).to_buildplate {
                //Can't rest on model and unable to reach the build plate. Then we must drop the node and leave parts unsupported.
                unsupported_branch_leaves.push_front((layer_nr, p_node));
                continue;
            }
            // Port of Bambu Studio: a node that can no longer reach the build plate and is
            // allowed to rest on the model must stop growing downward here. If the node
            // center is already inside the (radius-shrunk) collision area it has landed;
            // otherwise it is converted to a polygon overhang on the model surface.
            if !n!(p_node).to_buildplate {
                let node_radius = n!(p_node).radius;
                let node_position = n!(p_node).position;
                let collision0 = this.get_collision(0., obj_layer_nr);
                let overlap_with_circle = shrink_ex(&collision0, scale_(node_radius) as f32);
                if !overlap_with_circle.is_empty() && is_inside_ex(&overlap_with_circle, &node_position) {
                    continue;
                }
                let mut circle = libslic3r::geometry::make_circle(scale_(node_radius), 0.00789 * scale_(node_radius));
                circle.translate(node_position);
                let area = avoid_object_remove_extra_small_parts(&ExPolygon::new(circle), &collision0);
                if !area.is_empty() {
                    n!(p_node).overhang = area[0].clone();
                    let parent = n!(p_node).parent.expect("a node that cannot reach the build plate has a parent");
                    if area[0].area() < sq(scale_(1.))
                        || (!n!(parent).to_buildplate
                            && !libslic3r::ex_polygon::overlaps_expolys(std::slice::from_ref(&n!(p_node).overhang), std::slice::from_ref(&n!(parent).overhang)))
                    {
                        n!(p_node).valid = false;
                        n!(p_node).is_processed = true;
                        continue;
                    }
                } else {
                    continue;
                }
            }
            if n!(p_node).to_buildplate || parts.is_empty() {
                //It's outside, so make it go towards the build plate.
                *nodes_per_part[0].entry(n!(p_node).position) = Some(p_node);
                continue;
            }

            // Find which part this node is located in and group the nodes in the same part together.
            // Since nodes have a radius and the avoidance areas are offset by that radius, the set of parts
            // may be different per node. Here we consider a node to be inside the part that is closest.
            let node_position = n!(p_node).position;
            let mut closest_part_distance2: CoordF = CoordF::MAX;
            let mut closest_part: usize = usize::MAX;
            for part_index in 0..parts.len() {
                //If it's inside, the distance is 0 and this part is considered the best.
                if is_inside_ex_poly(&parts[part_index], &node_position) {
                    closest_part = part_index;
                    closest_part_distance2 = 0.;
                    break;
                }
                let closest_point = polygon_closest_vertex(&parts[part_index].contour, &node_position).unwrap_or(Point::new(0, 0));
                let distance2: CoordF = vsize2_with_unscale(Point::new(node_position.x - closest_point.x, node_position.y - closest_point.y));
                if distance2 < closest_part_distance2 {
                    closest_part_distance2 = distance2;
                    closest_part = part_index;
                }
            }
            let _ = closest_part_distance2;
            //Put it in the best one. Index + 1 because the 0th index is the outside part.
            *nodes_per_part[closest_part.wrapping_add(1)].entry(node_position) = Some(p_node);
        }

        //Create a MST for every part.
        let mut spanning_trees: Vec<MinimumSpanningTree> = Vec::new();
        for group in &nodes_per_part {
            let points_to_buildplate: Vec<Point> = group.in_order().into_iter().map(|e| e.0).collect(); //Just the position of the node.
            spanning_trees.push(MinimumSpanningTree::new(points_to_buildplate));
        }

        for group_index in 0..nodes_per_part.len() {
            let nodes_this_part = &nodes_per_part[group_index];
            let mst = &spanning_trees[group_index];
            //In the first pass, merge all nodes that are close together.
            let nodes_vec: Vec<(Point, NodeId)> = nodes_this_part.in_order();
            for entry in &nodes_vec {
                let p_node = entry.1;
                if !n!(p_node).valid {
                    continue; //Delete this node (don't create a new node for it on the next layer).
                }
                if n!(p_node).fading {
                    continue; // a fading node is shrinking to nothing; don't merge others into it
                }
                let node_position = n!(p_node).position;
                let neighbours: Vec<Point> = mst.adjacent_nodes(node_position);
                if n!(p_node).type_ == TreeNodeType::EPolygon {
                    // Remove all circle neighbours that are completely inside the polygon and merge them into this node.
                    for neighbour in &neighbours {
                        let neighbour_node = nodes_this_part.at(neighbour);
                        if !n!(neighbour_node).valid {
                            continue;
                        }
                        if n!(neighbour_node).fading {
                            continue; // don't touch a node already fading out
                        }
                        if n!(neighbour_node).type_ == TreeNodeType::EPolygon {
                            continue;
                        }
                        let neighbour_radius: Coord = scale_(n!(neighbour_node).radius) as Coord;
                        let pt_north = Point::new(neighbour.x, neighbour.y + neighbour_radius);
                        let pt_south = Point::new(neighbour.x, neighbour.y - neighbour_radius);
                        let pt_west = Point::new(neighbour.x - neighbour_radius, neighbour.y);
                        let pt_east = Point::new(neighbour.x + neighbour_radius, neighbour.y);
                        let node_overhang = n!(p_node).overhang.clone();
                        if is_inside_ex_poly(&node_overhang, neighbour)
                            && is_inside_ex_poly(&node_overhang, &pt_north)
                            && is_inside_ex_poly(&node_overhang, &pt_south)
                            && is_inside_ex_poly(&node_overhang, &pt_west)
                            && is_inside_ex_poly(&node_overhang, &pt_east)
                        {
                            n!(p_node).distance_to_top = n!(p_node).distance_to_top.max(n!(neighbour_node).distance_to_top);
                            n!(p_node).support_roof_layers_below = n!(p_node).support_roof_layers_below.max(n!(neighbour_node).support_roof_layers_below);
                            n!(p_node).dist_mm_to_top = n!(p_node).dist_mm_to_top.max(n!(neighbour_node).dist_mm_to_top);
                            let nb_merged = n!(neighbour_node).merged_neighbours.clone();
                            n!(p_node).merged_neighbours.insert(0, neighbour_node);
                            n!(p_node).merged_neighbours.extend(nb_merged);
                            n!(neighbour_node).valid = false;
                        } else if is_inside_ex_poly(&node_overhang, neighbour) {
                            // Partial overlap: center inside, edge spills out.
                            // Mark fade-out (976b5062c), then adopt radius as expansion target.
                            n!(neighbour_node).fading = true;
                            if bbox_radius(&node_overhang.contour.bounding_box()) < neighbour_radius as f64 {
                                n!(p_node).target_radius = n!(p_node).target_radius.max(n!(neighbour_node).radius);
                            }
                        }
                    }
                } else if neighbours.len() == 1
                    && vsize2_with_unscale(Point::new(neighbours[0].x - node_position.x, neighbours[0].y - node_position.y))
                        < get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 2)
                    && mst.adjacent_nodes(neighbours[0]).len() == 1
                    && n!(nodes_this_part.at(&neighbours[0])).type_ != TreeNodeType::EPolygon
                {
                    // We have just two nodes left, and they're very close, and the only neighbor is not ePolygon
                    //Insert a completely new node and let both original nodes fade.
                    let mut next_position = point_div(Point::new(node_position.x + neighbours[0].x, node_position.y + neighbours[0].y), 2); //Average position of the two nodes.
                    let next_radius: CoordF = calc_radius(this, n!(p_node).dist_mm_to_top + height_next);
                    let avoid_layer = this.get_avoidance(next_radius, obj_layer_nr_next);
                    if group_index == 0 {
                        //Avoid collisions.
                        let max_move_between_samples: CoordF = max_move_distance + radius_sample_resolution + EPSILON; //100 micron extra for rounding errors.
                        move_out_expolys(&avoid_layer, &mut next_position, radius_sample_resolution + EPSILON, max_move_between_samples);
                    }

                    let neighbour = nodes_this_part.at(&neighbours[0]);
                    let node_parent: NodeId = if n!(p_node).parent.is_some() && n!(neighbour).parent.is_some() {
                        if n!(p_node).dist_mm_to_top >= n!(neighbour).dist_mm_to_top {
                            p_node
                        } else {
                            neighbour
                        }
                    } else if n!(p_node).parent.is_some() {
                        p_node
                    } else {
                        neighbour
                    };
                    // Make sure the next pass doesn't drop down either of these (since that already happened).
                    let other = if node_parent == p_node { neighbour } else { p_node };
                    n!(node_parent).merged_neighbours.insert(0, other);
                    let to_buildplate = !is_inside_ex(&this.get_collision(0., obj_layer_nr_next), &next_position);
                    let (parent_dtt, parent_roof) = (n!(node_parent).distance_to_top, n!(node_parent).support_roof_layers_below);
                    let next_node = this.m_ts_data.create_node(
                        next_position,
                        parent_dtt + 1,
                        obj_layer_nr_next as i32,
                        parent_roof - 1,
                        to_buildplate,
                        Some(node_parent),
                        print_z_next,
                        height_next,
                        0.,
                        0.,
                    );
                    get_max_move_dist(this, next_node, tan_angle, support_extrusion_width, 1);
                    this.contact_nodes[layer_nr_next].push(next_node);
                    n!(neighbour).valid = false;
                    n!(p_node).valid = false;
                } else if neighbours.len() > 1 {
                    //Don't merge leaf nodes because we would then incur movement greater than the maximum move distance.
                    //Remove all neighbours that are too close and merge them into this node.
                    for neighbour in &neighbours {
                        if vsize2_with_unscale(Point::new(neighbour.x - node_position.x, neighbour.y - node_position.y))
                            < get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 2)
                        {
                            let neighbour_node = nodes_this_part.at(neighbour);
                            if n!(neighbour_node).type_ == TreeNodeType::EPolygon {
                                continue;
                            }
                            // only allow bigger node to merge smaller nodes. See STUDIO-6326
                            if n!(p_node).dist_mm_to_top < n!(neighbour_node).dist_mm_to_top {
                                continue;
                            }

                            if n!(p_node).valid {
                                // since we are processing all nodes in parallel, p_node may have been deleted by another thread. In this case, we should not delete neighbour_node.
                                let nb_merged = n!(neighbour_node).merged_neighbours.clone();
                                n!(p_node).merged_neighbours.insert(0, neighbour_node);
                                n!(p_node).merged_neighbours.extend(nb_merged);
                                n!(neighbour_node).valid = false;
                            }
                        }
                    }
                }
            }

            //In the second pass, move all middle nodes.
            for entry in &nodes_vec {
                let p_node = entry.1;
                if !n!(p_node).valid {
                    continue;
                }
                if n!(p_node).fading {
                    // Shrink radius by max_move_distance each lower layer until it vanishes,
                    // instead of growing a full redundant trunk next to an ePolygon column.
                    let next_radius: CoordF = n!(p_node).radius - max_move_distance;
                    if next_radius < EPSILON {
                        continue; // shrunk to nothing -> no child, branch ends here
                    }
                    let (pos, dtt, roof, tb) = (n!(p_node).position, n!(p_node).distance_to_top, n!(p_node).support_roof_layers_below, n!(p_node).to_buildplate);
                    let next_node =
                        this.m_ts_data.create_node(pos, dtt + 1, obj_layer_nr_next as i32, roof - 1, tb, Some(p_node), print_z_next, height_next, 0., 0.);
                    n!(next_node).max_move_dist = 0.;
                    n!(next_node).radius = next_radius;
                    n!(next_node).fading = true; // propagate fading downward
                    this.contact_nodes[layer_nr_next].push(next_node);
                    continue;
                }
                if n!(p_node).type_ == TreeNodeType::EPolygon {
                    // polygon node do not merge or move
                    if n!(p_node).overhang.contour.points.is_empty() {
                        n!(p_node).valid = false;
                        continue;
                    }
                    let to_buildplate = true;
                    let node_overhang = n!(p_node).overhang.clone();
                    let mut overhangs_next: ExPolygons = vec![node_overhang.clone()];
                    let poly_radius = bbox_radius(&node_overhang.contour.bounding_box());
                    let node_target_radius = n!(p_node).target_radius;

                    // Polygon support expansion (ported from Bambu Studio):
                    // 1. bottom expansion enabled
                    // 2. target_radius gate: small polygons or polygons near a merged circle branch
                    if (bottom_expand_enabled && n!(p_node).print_z < do_not_mover_under_mm)
                        || (poly_radius < scale_(node_target_radius) || node_overhang.area() < 3. * sq(scale_(node_target_radius)))
                    {
                        // `offset_ex({node.overhang}, ...)`: the overload of one ExPolygon
                        overhangs_next = offset_ex_expolygon(&node_overhang, scale_(max_move_distance / 2.) as f32);
                    }

                    // Keep only the part that won't be removed by the next layer.
                    let collision_next = this.get_collision(0., obj_layer_nr_next);
                    overhangs_next = diff_clipped(&overhangs_next, &collision_next);

                    // Smooth the transition at the first contact layer.
                    let node_dtt = n!(p_node).distance_to_top;
                    if node_dtt == 0 {
                        overhangs_next = offset2_ex(&overhangs_next, scale_(max_move_distance) as f32, -scale_(max_move_distance) as f32);
                        n!(p_node).origin_area = node_overhang.area();
                    }

                    // Expand when entering the first transition layer (srlb == 1).
                    let node_roof = n!(p_node).support_roof_layers_below;
                    if num_top_interface_layers > 0 && obj_layer_nr_next > 0 && node_roof == 1 && node_dtt >= num_top_interface_layers as i32 {
                        overhangs_next = safe_offset_inc(
                            &overhangs_next,
                            scale_(max_move_distance) as Coord,
                            &collision_next,
                            scale_(MIN_BRANCH_RADIUS * 1.75) as Coord,
                            0,
                            1,
                        );
                    }

                    let node_origin_area = n!(p_node).origin_area;
                    for overhang in overhangs_next {
                        if overhang.contour.points.is_empty() {
                            continue;
                        }
                        let next_pt = polygon_centroid(&overhang.contour);
                        let next_node = this.m_ts_data.create_node(
                            next_pt,
                            node_dtt + 1,
                            obj_layer_nr_next as i32,
                            node_roof - 1,
                            to_buildplate,
                            Some(p_node),
                            print_z_next,
                            height_next,
                            0.,
                            0.,
                        );
                        n!(next_node).max_move_dist = 0.;
                        n!(next_node).target_radius = node_target_radius;
                        n!(next_node).overhang = overhang;
                        n!(next_node).origin_area = node_origin_area;
                        this.contact_nodes[layer_nr_next].push(next_node);
                    }
                    continue;
                }

                let node_position = n!(p_node).position;
                //If the branch falls completely inside a collision area (the entire branch would be removed by the X/Y offset), delete it.
                if group_index > 0 && is_inside_ex(&this.get_collision(0., obj_layer_nr), &node_position) {
                    let branch_radius_node: CoordF = get_radius(this, p_node);
                    let to_outside = ts::projection_onto(&this.get_collision(0., obj_layer_nr), &node_position);
                    let dist2_to_outside = vsize2_with_unscale(Point::new(node_position.x - to_outside.x, node_position.y - to_outside.y));
                    if dist2_to_outside >= branch_radius_node * branch_radius_node {
                        //Too far inside.
                        if support_on_buildplate_only {
                            unsupported_branch_leaves.push_front((layer_nr, p_node));
                        } else {
                            n!(p_node).valid = false;
                        }
                        continue;
                    }
                    // if the link between parent and current is cut by contours, mark current as bottom contact node
                    if let Some(parent) = n!(p_node).parent {
                        if !intersection_ln(&Line::new(n!(p_node).position, n!(parent).position), &layer_contours).is_empty() {
                            n!(p_node).valid = false;
                            continue;
                        }
                    }
                }
                let mut next_layer_vertex = node_position;
                // `Point move_to_neighbor_center;`
                let mut move_to_neighbor_center = Point::new(0, 0);
                let neighbours: Vec<Point> = mst.adjacent_nodes(node_position);
                // 1. do not merge neighbors under 5mm
                // 2. Only merge node with single neighbor in distance between [max_move_distance, 10mm/layer_height]
                let dist2_to_first_neighbor: f32 = if neighbours.is_empty() {
                    0.
                } else {
                    vsize2_with_unscale(Point::new(neighbours[0].x - node_position.x, neighbours[0].y - node_position.y)) as f32
                };
                let node_print_z = n!(p_node).print_z;
                let node_dist_mm_to_top = n!(p_node).dist_mm_to_top;
                // Only nodes that aren't about to collapse.
                if node_print_z > do_not_mover_under_mm
                    && (neighbours.len() > 1
                        || (neighbours.len() == 1
                            && dist2_to_first_neighbor as f64 >= get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 2)))
                {
                    // Move towards the average position of all neighbours.
                    let mut sum_direction = Point::new(0, 0);
                    for neighbour in &neighbours {
                        // do not move to the neighbor to be deleted
                        let neighbour_node = nodes_this_part.at(neighbour);
                        if !n!(neighbour_node).valid {
                            continue;
                        }

                        let direction = Point::new(neighbour.x - node_position.x, neighbour.y - node_position.y);
                        // do not move to neighbor that's too far away
                        let dist2_to_neighbor: f32 = vsize2_with_unscale(direction) as f32;

                        let branch_bottom_radius: CoordF = calc_radius(this, node_dist_mm_to_top + node_print_z);
                        let neighbour_bottom_radius: CoordF = calc_radius(this, n!(neighbour_node).dist_mm_to_top + n!(neighbour_node).print_z);
                        let max_converge_distance: f64 = tan_angle.mul_add(node_print_z - do_not_mover_under_mm, branch_bottom_radius.max(neighbour_bottom_radius));
                        if dist2_to_neighbor as f64 > max_converge_distance * max_converge_distance {
                            continue;
                        }

                        if is_line_cut_by_contour(&mut mst_line_x_layer_contour_cache, &layer_contours, node_position, *neighbour) {
                            continue;
                        }

                        if !is_strong {
                            // `direction * (1 / dist2_to_neighbor)`: a float, the member operator* of a non-const Point
                            let d = point_mul(direction, (1.0f32 / dist2_to_neighbor) as f64);
                            sum_direction = Point::new(sum_direction.x + d.x, sum_direction.y + d.y);
                        } else {
                            sum_direction = Point::new(sum_direction.x + direction.x, sum_direction.y + direction.y);
                        }
                    }

                    if !is_strong {
                        move_to_neighbor_center = sum_direction;
                    } else if vsize2_with_unscale(sum_direction) <= get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 2) {
                        move_to_neighbor_center = sum_direction;
                    } else {
                        move_to_neighbor_center = normal(sum_direction, scale_(get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 1)));
                    }
                }

                let next_radius: CoordF = calc_radius(this, node_dist_mm_to_top + height_next);
                let avoidance_next = this.get_avoidance(next_radius, obj_layer_nr_next);

                let mut to_outside = ts::projection_onto(&avoidance_next, &node_position);
                let mut direction_to_outer = Point::new(to_outside.x - node_position.x, to_outside.y - node_position.y);
                // Ported from BambuStudio 976b5062c: a sharp tail within 3 mm of its tip steers both
                // directions along the skin, so the tip keeps growing down the slanted surface
                // instead of being flung to the avoidance border.
                let skin_direction = n!(p_node).skin_direction;
                if skin_direction != Point::new(0, 0) && node_dist_mm_to_top < 3. {
                    move_to_neighbor_center = normal(skin_direction, scale_(max_move_distance));
                    direction_to_outer = move_to_neighbor_center;
                }
                let mut dist2_to_outer: f64 = vsize2_with_unscale(direction_to_outer);
                // don't move if
                // 1) line of node and to_outside is cut by contour (means supports may intersect with object)
                // 2) it's impossible to move to build plate
                if is_line_cut_by_contour(&mut mst_line_x_layer_contour_cache, &layer_contours, node_position, to_outside)
                    || dist2_to_outer > max_move_distance2 * (obj_layer_nr * obj_layer_nr) as f64
                    || !is_inside_ex(&avoidance_next, &node_position)
                {
                    // try move to outside of lower layer instead
                    let mut candidate_vertex = node_position;
                    let max_move_between_samples: CoordF = max_move_distance + radius_sample_resolution + EPSILON; // 100 micron extra for rounding errors.
                    // use get_collision instead of get_avoidance here (See STUDIO-4252)
                    let is_outside =
                        move_out_expolys(&this.get_collision(next_radius, obj_layer_nr_next), &mut candidate_vertex, max_move_between_samples, max_move_between_samples);
                    if is_outside {
                        direction_to_outer = Point::new(candidate_vertex.x - node_position.x, candidate_vertex.y - node_position.y);
                        dist2_to_outer = vsize2_with_unscale(direction_to_outer);
                    } else {
                        direction_to_outer = Point::new(0, 0);
                        dist2_to_outer = 0.;
                    }
                }
                // move to the averaged direction of neighbor center and contour edge if they are roughly same direction
                let mut movement = Point::new(0, 0);
                if support_on_buildplate_only {
                    // With "support on build plate only" a branch has to reach the plate or its whole area goes
                    // unsupported, so keep the full-speed escape semantics: outward when touching the
                    // avoidance area, otherwise converge to the neighbor center.
                    // Sharp tails keep following their skin for the first layers.
                    if n!(p_node).is_sharp_tail && node_dist_mm_to_top < 3. && skin_direction != Point::new(0, 0) {
                        movement = normal(skin_direction, scale_(get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 1)));
                    } else if dist2_to_outer > EPSILON {
                        movement = normal(direction_to_outer, scale_(get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 1)));
                    } else {
                        movement = normal(move_to_neighbor_center, scale_(get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 1)));
                    }
                } else {
                    // `movement.dot(move_to_neighbor_center)`: `movement` is (0, 0) here
                    let dot = movement.x * move_to_neighbor_center.x + movement.y * move_to_neighbor_center.y;
                    if dot as f64 >= 0.2 || move_to_neighbor_center == Point::new(0, 0) {
                        movement = Point::new(direction_to_outer.x + move_to_neighbor_center.x, direction_to_outer.y + move_to_neighbor_center.y);
                    } else {
                        movement = move_to_neighbor_center; // otherwise move to neighbor center first
                    }
                }

                // Port of Bambu 976b5062c: keep the movement computed above and only clamp its magnitude.
                if vsize2_with_unscale(movement) > get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 2) {
                    movement = normal(movement, scale_(get_max_move_dist(this, p_node, tan_angle, support_extrusion_width, 1)));
                }

                next_layer_vertex = Point::new(next_layer_vertex.x + movement.x, next_layer_vertex.y + movement.y);

                // `if (group_index == 0 && 0)`: never taken

                let next_collision = this.get_collision(0., obj_layer_nr_next);
                let to_buildplate = !is_inside_ex(&this.m_ts_data.m_layer_outlines[obj_layer_nr_next], &next_layer_vertex);
                let (node_dtt, node_roof) = (n!(p_node).distance_to_top, n!(p_node).support_roof_layers_below);
                let next_node = this.m_ts_data.create_node(
                    next_layer_vertex,
                    node_dtt + 1,
                    obj_layer_nr_next as i32,
                    node_roof - 1,
                    to_buildplate,
                    Some(p_node),
                    print_z_next,
                    height_next,
                    0.,
                    0.,
                );
                // don't increase radius if next node will collide partially with the object (STUDIO-7883)
                to_outside = ts::projection_onto(&next_collision, &n!(next_node).position);
                direction_to_outer = Point::new(to_outside.x - node_position.x, to_outside.y - node_position.y);
                let dist_to_outer: f64 = point_norm(direction_to_outer) * libslic3r::libslic3r::scaling_factor();
                let node_radius = n!(p_node).radius;
                let (next_print_z, next_radius_now) = (n!(next_node).print_z, n!(next_node).radius);
                // Near the bed the branch keeps the full radius lineage and grows by half an extrusion
                // width per layer (bottom expansion), which widens the base instead of dodging outward.
                n!(next_node).radius = if bottom_expand_enabled && next_print_z < do_not_mover_under_mm && node_dist_mm_to_top > do_not_mover_under_mm {
                    node_radius + support_extrusion_width / 2.
                } else {
                    node_radius.max(next_radius_now.min(dist_to_outer))
                };
                get_max_move_dist(this, next_node, tan_angle, support_extrusion_width, 1);
                this.contact_nodes[layer_nr_next].push(next_node);
            }
        }

        // Port of Bambu 851e982b: the loop above skips layer 0, so a node that only flips
        // to_buildplate at layer 0 would be drawn resting on the model despite
        // build-plate-only being enabled. Drop it with the rest of the failed leaves.
        if layer_nr_next == 0 && support_on_buildplate_only && !this.contact_nodes[layer_nr_next].is_empty() {
            for &node in &this.contact_nodes[layer_nr_next] {
                if !n!(node).to_buildplate {
                    unsupported_branch_leaves.push_front((layer_nr_next, node));
                }
            }
        }

        prune_unsupported_branches(this, unsupported_branch_leaves);
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// `PP=1`: the stages of the tree supports, the twin of the probe's lines (ts_ovh, ts_tail, ts_cantilever, ts_extrudable,
// ts_contact, ts_lh, ts_contact2, ts_drop, ts_smooth, ts_area, ...). Diagnostics only.
// ---------------------------------------------------------------------------------------------------------------------

/// TreeSupport.hpp:365-368 `inline size_t tree_support_effective_wall_count(SupportMaterialStyle style, int wall_count)`:
/// the hybrid style takes "auto" (0) as one wall.
pub fn tree_support_effective_wall_count(style: i32, wall_count: i32) -> usize {
    if style == SupportMaterialStyle::SmsTreeHybrid as i32 && wall_count == 0 {
        1
    } else {
        wall_count as i64 as usize
    }
}

/// TreeSupport.hpp:389-432 `inline void erase_small_area_group_holes(ExPolygon &expoly, const std::vector<const ExPolygon*>
/// &all_group_areas)`: erases the holes smaller than 2 mm in both directions from the area of group `group` of the layer,
/// except the ones another group of the layer fills. `all_group_areas` is every group of the layer.
fn erase_small_area_group_holes(ts_layer: &mut pf::SupportLayer, group: usize) {
    use libslic3r::geometry::BoundingBox;
    // 2mm box filter inherited from Bambu Studio (TreeSupport area_groups hole cleanup).
    let small_hole_edge = scale_(2.);
    // Intersections below this area are boundary-touching degeneracies, not overlaps.
    let degenerate_overlap_area = sq(scale_(0.02));
    let is_small = |hole: &Polygon| {
        let bbox_size = BoundingBox::from_points(&hole.points).size();
        (bbox_size.x as f64) < small_hole_edge && (bbox_size.y as f64) < small_hole_edge
    };

    let area_group = ts_layer.area_groups[group].clone();
    if !ts_layer.area_group_area(&area_group).holes.iter().any(is_small) {
        return;
    }

    let mut other_solids: ExPolygons = Vec::with_capacity(ts_layer.area_groups.len());
    for (idx, other) in ts_layer.area_groups.iter().enumerate() {
        if idx != group {
            other_solids.push(ts_layer.area_group_area(other).clone());
        }
    }

    let expoly = ts_layer.area_group_area_mut(&area_group);
    let mut hole_idx = 0;
    while hole_idx < expoly.holes.len() {
        if is_small(&expoly.holes[hole_idx]) {
            let mut hole_outer = expoly.holes[hole_idx].clone();
            // Holes are stored clockwise; clipper subjects must be counter-clockwise.
            hole_outer.make_counter_clockwise();
            let overlap = cx::intersection_ex(&[ExPolygon::new(hole_outer)], &other_solids);
            let mut overlap_area = 0.;
            for island in &overlap {
                overlap_area += island.area();
            }
            if overlap_area > degenerate_overlap_area {
                // The hole is the carve-out of another area group (e.g. a transition strip inside an interface polygon). Keep it.
                hole_idx += 1;
                continue;
            }
            expoly.holes.remove(hole_idx);
        } else {
            hole_idx += 1;
        }
    }
}

/// Print.cpp:1067-1073 `bool Print::has_infinite_skirt() const` of Snapmaker Orca (no ooze prevention term).
fn print_has_infinite_skirt(print: &pf::Print) -> bool {
    use crate::print_config::enums::DraftShield;
    print.config().int("draft_shield") == DraftShield::DsEnabled as i32 && print.config().int("skirt_loops") > 0
}

/// TreeSupport.cpp:2313-2335 the circle of a node in draw_circles(). Snapmaker Orca's ellipse matrix is
/// `scale * (0 + moveX * moveY * vsize_inv)` off the diagonal, where Bambu Studio has `scale * move_x * move_y * vsize_inv`.
pub fn draw_circles_node_circle(node: &SupportNode, branch_circle: &Polygon, branch_radius: CoordF, branch_radius_scaled: CoordF, square_support: bool) -> Polygon {
    let mut circle = branch_circle.clone();
    let scale = node.radius / branch_radius;
    let move_x = node.movement.x as f64 / (scale * branch_radius_scaled);
    let move_y = node.movement.y as f64 / (scale * branch_radius_scaled);

    if !square_support && move_x.abs() > 0.001 && move_y.abs() > 0.001 {
        // draw ellipse along movement direction
        // `std::sqrt(moveX * moveX + moveY * moveY)`: the first product is contracted with the sum
        let vsize_inv = 0.5 / (0.01 + move_x.mul_add(move_x, move_y * move_y).sqrt());
        // `1 + moveX * moveX * vsize_inv` is contracted, `0 + moveX * moveY * vsize_inv` is a fused multiply-add with a zero
        // addend, which is the rounded product of the two (the product is not zero here)
        let off = move_x * move_y * vsize_inv;
        let matrix: [f64; 4] =
            [scale * (move_x * move_x).mul_add(vsize_inv, 1.), scale * off, scale * off, scale * (move_y * move_y).mul_add(vsize_inv, 1.)];
        for (i, vertex) in branch_circle.points.iter().enumerate() {
            let (vx, vy) = (vertex.x as f64, vertex.y as f64);
            let v = point_from_f64(matrix[0].mul_add(vx, matrix[1] * vy), matrix[2].mul_add(vx, matrix[3] * vy));
            circle.points[i] = Point::new(node.position.x + v.x, node.position.y + v.y);
        }
    } else {
        for vertex in circle.points.iter_mut() {
            // `circle.points[i] * scale + node.position`: the member operator* of a non-const Point
            let p = ts::point_mul(*vertex, scale);
            *vertex = Point::new(p.x + node.position.x, p.y + node.position.y);
        }
    }
    circle
}

/// TreeSupport.cpp:2267-2287 the lambda `get_collision` of draw_circles(): the outline of the object layer, offset by the
/// top Z distance for a sharp tail and by the XY distance (the first layer gap on the first layer) otherwise, with the
/// outlines of the layers within the top Z distance above. `cache` is the area of the kind asked for, filled when empty.
pub fn draw_circles_get_collision<'c>(this: &TreeSupport<'_>, cache: &'c mut ExPolygons, obj_layer_nr: usize, sharp_tail: bool) -> &'c ExPolygons {
    if cache.is_empty() {
        let delta = if sharp_tail {
            scale_(this.top_z_distance as f64)
        } else {
            scale_(if obj_layer_nr == 0 { this.m_object.config().float("support_object_first_layer_gap") } else { this.m_ts_data.m_xy_distance })
        };
        let mut collision = cx::offset_ex(&this.m_ts_data.m_layer_outlines[obj_layer_nr], delta as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
        // the top layers may be too close to interface with adaptive layer heights and very small overhang angle
        if this.top_z_distance as f64 > EPSILON {
            let mut accum_height: f32 = 0.;
            let mut layer_id = obj_layer_nr + 1;
            while layer_id < this.m_ts_data.m_layer_outlines.len() {
                // `(accum_height += m_object->get_layer(layer_id)->height) && accum_height <= top_z_distance`
                accum_height = (accum_height as f64 + this.m_object.get_layer(layer_id as i32).height) as f32;
                if accum_height == 0. || accum_height > this.top_z_distance {
                    break;
                }
                collision = cx::union_ex_2(
                    &collision,
                    &cx::offset_ex(&this.m_ts_data.m_layer_outlines[layer_id], scale_(this.top_z_distance as f64) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT),
                );
                layer_id += 1;
            }
        }
        *cache = collision;
    }
    cache
}

/// TreeSupport.cpp:2538-2600 the end of draw_circles() with the lightning pattern: the generator of the lightning infill of
/// the bases. `flow_spacing` is the spacing of `support_material_flow(m_object, m_slicing_params.layer_height)`.
pub fn make_lightning_generator(this: &mut TreeSupport<'_>, support_extrusion_width: CoordF, flow_spacing: CoordF) {
    let mut contours: Vec<Polygons> = Vec::new();
    let mut overhangs: Vec<Polygons> = Vec::new();
    for layer_nr in 1..this.contact_nodes.len() {
        if (this.canceled)() {
            break;
        }
        let ts_idx = layer_nr + this.m_raft_layers;
        // skip if current layer has no points. This fixes potential crash in get_collision (see jira BBL001-355)
        if this.contact_nodes[layer_nr].is_empty() {
            continue;
        }
        if this.m_object.m_support_layers[ts_idx].layer.height < EPSILON {
            continue;
        }
        if this.m_object.m_support_layers[ts_idx].area_groups.is_empty() {
            continue;
        }

        let mut layer_nr_lower: i32 = layer_nr as i32 - 1;
        while layer_nr_lower >= 0 {
            if !this.m_object.m_support_layers[layer_nr_lower as usize + this.m_raft_layers].area_groups.is_empty() {
                break;
            }
            layer_nr_lower -= 1;
        }
        if layer_nr_lower <= 0 {
            continue;
        }

        let lower_layer = &this.m_object.m_support_layers[layer_nr_lower as usize + this.m_raft_layers];
        let base_areas = &this.m_object.m_support_layers[ts_idx].base_areas;
        //search overhangs globally
        let overhang = cx::diff_ex(
            &cx::offset_ex(&lower_layer.base_areas, (-2.0 * scale_(support_extrusion_width)) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT),
            base_areas,
        );
        overhangs.push(to_polygons(&overhang));
        contours.push(to_polygons(&lower_layer.base_areas));
        let key = ts::f64_key(lower_layer.layer.print_z);
        this.print_z_to_lightninglayer.insert(key, overhangs.len() - 1);
    }

    let support_spacing: CoordF = this.m_object.config().float("support_base_pattern_spacing") + flow_spacing;
    // for lightning infill the density is defined differently, so need to double it
    let support_density: CoordF = (1.0_f64).min(flow_spacing / support_spacing * 2.);
    this.lightning_support_density = support_density as f32;
    if let Some(factory) = this.lightning_support_generator.as_ref() {
        this.generator = Some(factory.generate(this.m_object, this.m_print, &mut contours, &mut overhangs, support_density as f32));
    }
    this.lightning_contours = contours;
    this.lightning_overhangs = overhangs;
}

/// TreeSupport.cpp:2601-2718 the end of draw_circles() without infill. `holes_capacity` is the capacity of the `holes` of
/// every area group of every support layer, see the FIDELITY-NOTE of draw_circles().
pub fn move_holes_to_contours(this: &mut TreeSupport<'_>, mut holes_capacity: Vec<Vec<usize>>, line_width_scaled: CoordF) {
    use pf::SupportLayerAreaType;
    use ts::{polygon_closest_vertex, vsize2_with_unscale};
    // move the holes to contour so they can be well supported

    // check if poly's contour intersects with expoly's contour
    // the lambda `intersects_contour` (TreeSupport.cpp:2604-2626), with its default threshold of 0.01
    let intersects_contour = |poly: &Polygon, expoly: &ExPolygon, pt_on_poly: &mut Point, pt_on_expoly: &mut Point, pt_far_on_poly: &mut Point| -> bool {
        let dist_thresh: f32 = 0.01;
        let pl_out = cx::intersection_pl(&cx::to_polylines(expoly), &ExPolygon::new(poly.clone()));
        if pl_out.is_empty() {
            return false;
        }
        let mut min_dist: f32 = f32::MAX;
        let mut max_dist: f32 = 0.;
        for &from in &poly.points {
            for i in 0..expoly.num_contours() {
                let candidate = match polygon_closest_vertex(contour_or_hole(expoly, i), &from) {
                    Some(c) => c,
                    None => continue,
                };
                let dist2: f64 = vsize2_with_unscale(Point::new(candidate.x - from.x, candidate.y - from.y));
                if dist2 < min_dist as f64 {
                    min_dist = dist2 as f32;
                    *pt_on_poly = from;
                    *pt_on_expoly = candidate;
                }
                if dist2 > max_dist as f64 {
                    max_dist = dist2 as f32;
                    *pt_far_on_poly = from;
                }
                if dist2 < dist_thresh as f64 {
                    return true;
                }
            }
        }
        false
    };

    // polygon pointer: depth, direction, farPoint. The pointer is (support layer, area group, generation of the buffer
    // of its `holes`, index of the hole).
    let mut hole_propagation_infos: HashMap<(usize, usize, u32, usize), (i32, Point, Point)> = HashMap::new();
    let mut holes_generation: Vec<Vec<u32>> = holes_capacity.iter().map(|c| vec![0u32; c.len()]).collect();
    let mut layer_nr: i32 = this.contact_nodes.len() as i32 - 1;
    while layer_nr > 0 {
        let this_layer_nr = layer_nr;
        layer_nr -= 1;
        let layer_nr = this_layer_nr;
        if (this.canceled)() {
            break;
        }
        let ts_idx = layer_nr as usize + this.m_raft_layers;

        // skip if current layer has no points. This fixes potential crash in get_collision (see jira BBL001-355)
        if this.contact_nodes[layer_nr as usize].is_empty() {
            continue;
        }
        if this.m_object.m_support_layers[ts_idx].layer.height < EPSILON {
            continue;
        }
        if this.m_object.m_support_layers[ts_idx].area_groups.is_empty() {
            continue;
        }

        let mut layer_nr_lower: i32 = layer_nr - 1;
        while layer_nr_lower >= 0 {
            if !this.m_object.m_support_layers[layer_nr_lower as usize + this.m_raft_layers].area_groups.is_empty() {
                break;
            }
            layer_nr_lower -= 1;
        }
        if layer_nr_lower < 0 {
            continue;
        }
        let lower_idx = layer_nr_lower as usize + this.m_raft_layers;
        let n_groups_lower = this.m_object.m_support_layers[lower_idx].area_groups.len();

        for group_idx in 0..this.m_object.m_support_layers[ts_idx].area_groups.len() {
            let area_group = this.m_object.m_support_layers[ts_idx].area_groups[group_idx].clone();
            if area_group.type_ != SupportLayerAreaType::BaseType {
                continue;
            }
            // the holes of `area`, which this loop does not change
            let holes: Polygons = this.m_object.m_support_layers[ts_idx].area_group_area(&area_group).holes.clone();
            for (hole_idx, hole) in holes.iter().enumerate() {
                let hole_key = (ts_idx, group_idx, holes_generation[ts_idx][group_idx], hole_idx);
                for group_lower_idx in 0..n_groups_lower {
                    let area_group_lower = this.m_object.m_support_layers[lower_idx].area_groups[group_lower_idx].clone();
                    let mut pt_on_poly = Point::new(0, 0);
                    let mut pt_on_expoly = Point::new(0, 0);
                    let mut pt_far_on_poly = Point::new(0, 0);
                    // if a hole doesn't intersect with lower layer's contours, add a hole to lower layer and move it slightly to the contour
                    let contour_contains_front;
                    let intersects;
                    {
                        let base_area_lower = this.m_object.m_support_layers[lower_idx].area_group_area(&area_group_lower);
                        contour_contains_front = libslic3r::geometry::contains_polygon(&base_area_lower.contour, &hole.points[0], true);
                        intersects = contour_contains_front && intersects_contour(hole, base_area_lower, &mut pt_on_poly, &mut pt_on_expoly, &mut pt_far_on_poly);
                    }
                    if contour_contains_front && !intersects {
                        let mut hole_lower: Polygon = hole.clone();
                        let direction = normal(Point::new(pt_on_expoly.x - pt_on_poly.x, pt_on_expoly.y - pt_on_poly.y), line_width_scaled / 2.);
                        hole_lower.translate(direction);
                        // note to expand a hole, we need to do negative offset
                        let mut hole_expanded = cx::offset_polygon(&hole_lower, (-line_width_scaled / 4.) as f32, libslic3r::clipper::JoinType::jtSquare, cx::DEFAULT_MITER_LIMIT);
                        if !hole_expanded.is_empty() {
                            let base_area_lower = this.m_object.m_support_layers[lower_idx].area_group_area_mut(&area_group_lower);
                            // push_back: the buffer of the vector is replaced when it is full
                            if base_area_lower.holes.len() == holes_capacity[lower_idx][group_lower_idx] {
                                holes_capacity[lower_idx][group_lower_idx] = (2 * holes_capacity[lower_idx][group_lower_idx]).max(base_area_lower.holes.len() + 1);
                                holes_generation[lower_idx][group_lower_idx] += 1;
                            }
                            base_area_lower.holes.push(hole_expanded.swap_remove(0));
                            hole_propagation_infos
                                .entry((lower_idx, group_lower_idx, holes_generation[lower_idx][group_lower_idx], base_area_lower.holes.len() - 1))
                                .or_insert((25, direction, pt_far_on_poly));
                        }
                        break;
                    } else if hole_propagation_infos.get(&hole_key).map(|info| {
                        info.0 > 0
                            && libslic3r::geometry::contains_polygon(
                                &this.m_object.m_support_layers[lower_idx].area_group_area(&area_group_lower).contour,
                                &info.2,
                                true,
                            )
                    }) == Some(true)
                    {
                        let info = hole_propagation_infos[&hole_key];
                        let mut hole_lower: Polygon = hole.clone();
                        let direction = info.1;
                        hole_lower.translate(direction);
                        // note to shrink a hole, we need to do positive offset
                        let mut hole_expanded = cx::offset_polygon(&hole_lower, (line_width_scaled / 2.) as f32, libslic3r::clipper::JoinType::jtSquare, cx::DEFAULT_MITER_LIMIT);
                        // `direction * 2`: Eigen's integer product
                        let far_point = Point::new(info.2.x + direction.x * 2, info.2.y + direction.y * 2);
                        if !hole_expanded.is_empty() {
                            let base_area_lower = this.m_object.m_support_layers[lower_idx].area_group_area_mut(&area_group_lower);
                            if base_area_lower.holes.len() == holes_capacity[lower_idx][group_lower_idx] {
                                holes_capacity[lower_idx][group_lower_idx] = (2 * holes_capacity[lower_idx][group_lower_idx]).max(base_area_lower.holes.len() + 1);
                                holes_generation[lower_idx][group_lower_idx] += 1;
                            }
                            base_area_lower.holes.push(hole_expanded.swap_remove(0));
                            hole_propagation_infos
                                .entry((lower_idx, group_lower_idx, holes_generation[lower_idx][group_lower_idx], base_area_lower.holes.len() - 1))
                                .or_insert((info.0 - 1, direction, far_point));
                        }
                        break;
                    }
                }
                {
                    // if roof1 interface is inside a hole, need to expand the interface
                    let n_roof1 = this.m_object.m_support_layers[ts_idx].roof_1st_layer.len();
                    for roof1_idx in 0..n_roof1 {
                        let roof1_contour: Polygon = this.m_object.m_support_layers[ts_idx].roof_1st_layer[roof1_idx].contour.clone();
                        let is_inside_hole = roof1_contour.points.iter().all(|pt| libslic3r::geometry::contains_polygon(hole, pt, true));
                        if is_inside_hole {
                            let mut hole_reoriented: Polygon = hole.clone();
                            if roof1_contour.is_counter_clockwise() {
                                hole_reoriented.make_counter_clockwise();
                            } else if roof1_contour.is_clockwise() {
                                hole_reoriented.make_clockwise();
                            }
                            let tmp = cx::union_(&[roof1_contour.clone(), hole_reoriented]);
                            if !tmp.is_empty() {
                                this.m_object.m_support_layers[ts_idx].roof_1st_layer[roof1_idx].contour = tmp[0].clone();
                            }

                            // make sure 1) roof1 and object 2) roof1 and roof, won't intersect
                            // Note: We can't replace roof1 directly, as we have recorded its address.
                            //       So instead we need to replace its members one by one.
                            let roof1: ExPolygon = this.m_object.m_support_layers[ts_idx].roof_1st_layer[roof1_idx].clone();
                            let collision = this.get_collision(0., this.m_ts_data.layer_heights[layer_nr as usize].obj_layer_nr);
                            let mut tmp1 = cx::diff_ex(std::slice::from_ref(&roof1), &collision);
                            tmp1 = cx::diff_ex(&tmp1, &this.m_object.m_support_layers[ts_idx].roof_areas);
                            if !tmp1.is_empty() {
                                let first = tmp1.swap_remove(0);
                                let roof1 = &mut this.m_object.m_support_layers[ts_idx].roof_1st_layer[roof1_idx];
                                roof1.contour = first.contour;
                                roof1.holes = first.holes;
                            }
                            break;
                        }
                    }
                }
            }
        }
    }
}

/// TreeSupport.cpp:2741-2752 the end of draw_circles(): the support layers without a height go, the others are linked.
pub fn drop_empty_support_layers(this: &mut TreeSupport<'_>) {
    let ts_layers = &mut this.m_object.m_support_layers;
    ts_layers.retain(|ts_layer| !(ts_layer.layer.height < EPSILON));
    let n = ts_layers.len();
    for layer_nr in 0..n {
        ts_layers[layer_nr].layer.upper_layer_id = if layer_nr != n - 1 { Some(layer_nr + 1) } else { None };
        ts_layers[layer_nr].layer.lower_layer_id = if layer_nr > 0 { Some(layer_nr - 1) } else { None };
    }
}

/// TreeSupport.cpp:2205-2753 `void TreeSupport::draw_circles()`
///
/// FIDELITY-NOTE: the `tbb::parallel_for` over the layers writes per layer state only; here the layers are taken in order.
/// `print->objects()` is `m_print.objects()` and the object under work, which the caller holds apart from the Print (the
/// brim and skirt tests are an any_of and a maximum, so counting it twice is the same). `holePropagationInfos` is keyed by
/// the address of a hole, which a later `push_back` into the same `holes` vector invalidates when the vector grows; here
/// the key is the hole's position and the generation of the vector's buffer (libc++ doubles the capacity), as in the
/// shared crate's draw_circles(). The lightning generator is made by `lightning_support_generator` when the caller set
/// one; its inputs are kept in `lightning_contours` / `lightning_overhangs` / `lightning_support_density`.
pub fn draw_circles(this: &mut TreeSupport<'_>) -> libslic3r::Result<()> {
    use pf::{SupportLayerAreaGroup, SupportLayerAreaType};
    use ts::get_extents_expolygons;

    let has_brim = this.m_print.objects().iter().chain(std::iter::once(&*this.m_object)).any(|object| crate::print_object::has_brim(object, this.m_print));
    let bottom_gap_layers: i32 = (this.m_slicing_params.gap_object_support / this.m_slicing_params.layer_height).round() as i32;
    let branch_radius: CoordF = this.m_object.config().float("tree_support_branch_diameter") / 2.;
    let branch_radius_scaled: CoordF = scale_(branch_radius);
    let on_buildplate_only = this.m_object.config().boolean("support_on_build_plate_only");
    //Pre-generate a circle with correct diameter so that we don't have to recompute those (co)sines every time.
    let mut branch_circle = Polygon::new();

    // Use square support if there are too many nodes per layer because circle support needs much longer time to compute
    // Hower circle support can be printed faster, so we prefer circle for fewer nodes case.
    let square_support = this.avg_node_per_layer > 200;
    // The number of vertices in each circle.
    let circle_resolution: i32 = if square_support { 4 } else { 100 };

    for i in 0..circle_resolution {
        let angle: f64 = if square_support {
            // `(double) i / CIRCLE_RESOLUTION * TAU + PI / 4.0 + nodes_angle`: the product is contracted with the first sum
            (i as f64 / circle_resolution as f64).mul_add(std::f64::consts::TAU, M_PI / 4.0) + this.nodes_angle as f64
        } else {
            i as f64 / circle_resolution as f64 * std::f64::consts::TAU
        };
        // cos(angle) and sin(angle) of one argument: one `__sincos_stret` call
        let (sin_a, cos_a) = libslic3r::clipper::sin_cos(angle);
        branch_circle.points.push(point_from_f64(cos_a * branch_radius_scaled, sin_a * branch_radius_scaled));
    }

    // Performance optimization. Only generate lslices for brim and skirt.
    let mut brim_skirt_layers: usize = if has_brim { 1 } else { 0 };
    {
        let has_infinite_skirt = print_has_infinite_skirt(this.m_print);
        let skirt_height = this.m_print.config().int("skirt_height") as i64 as usize;
        for object in this.m_print.objects().iter().chain(std::iter::once(&*this.m_object)) {
            let skirt_layers: usize = if has_infinite_skirt { object.layer_count() } else { skirt_height.min(object.layer_count()) };
            brim_skirt_layers = brim_skirt_layers.max(skirt_layers);
        }
    }

    // generate areas
    let config = this.m_object.config();
    let top_interface_layers: usize = config.int("support_interface_top_layers") as i64 as usize;
    let bottom_interface_layers: usize =
        if config.int("support_interface_bottom_layers") < 0 { top_interface_layers } else { config.int("support_interface_bottom_layers") as i64 as usize };
    let nozzle_diameter: f64 = this.m_print.config().float_at("nozzle_diameter", 0);
    let line_width: CoordF = config.float_or_percent("support_line_width").get_abs_value(nozzle_diameter);
    let line_width_scaled: CoordF = scale_(line_width);
    let with_lightning_infill = this.m_support_params.base_fill_pattern == InfillPattern::Lightning;
    let support_extrusion_width: CoordF = this.m_support_params.support_extrusion_width;
    // -1 = auto, 0 = none, >=1 = explicit width in mm.
    let tree_brim_width: f32 = config.float("raft_first_layer_expansion") as f32;
    // `get_value_at(config, config.support_speed, ConfigFlowDomain::Process)`: the object config has no flow variants, the
    // index is 0
    let support_speed: f64 = config.float_at("support_speed", 0);

    if this.m_object.support_layer_count() <= this.m_raft_layers {
        return Ok(());
    }

    // The capacity of the `holes` vector of every area group of a layer, for holePropagationInfos below: the number of
    // holes each expolygon was made with, before the small ones are erased.
    let mut holes_capacity: Vec<Vec<usize>> = vec![Vec::new(); this.m_object.m_support_layers.len()];

    for layer_nr in 0..this.m_ts_data.layer_heights.len() {
        if (this.canceled)() {
            break;
        }
        let ts_idx = layer_nr + this.m_raft_layers;

        // skip if current layer has no points. This fixes potential crash in get_collision (see jira BBL001-355)
        if this.contact_nodes[layer_nr].is_empty() {
            let ts_layer = &mut this.m_object.m_support_layers[ts_idx];
            ts_layer.layer.print_z = 0.;
            ts_layer.layer.height = 0.;
            continue;
        }

        let obj_layer_nr: usize = this.m_ts_data.layer_heights[layer_nr].obj_layer_nr;
        {
            let (print_z, height) = (this.m_ts_data.layer_heights[layer_nr].print_z, this.m_ts_data.layer_heights[layer_nr].height);
            let ts_layer = &mut this.m_object.m_support_layers[ts_idx];
            ts_layer.layer.print_z = print_z;
            ts_layer.layer.height = height;
            if ts_layer.layer.height < EPSILON {
                continue;
            }
        }

        // `ExPolygons& base_areas = ts_layer->base_areas;` and the like: taken out of the layer, put back below
        let mut base_areas: ExPolygons = std::mem::take(&mut this.m_object.m_support_layers[ts_idx].base_areas);
        let mut roof_areas: ExPolygons = std::mem::take(&mut this.m_object.m_support_layers[ts_idx].roof_areas);
        let mut roof_1st_layer: ExPolygons = std::mem::take(&mut this.m_object.m_support_layers[ts_idx].roof_1st_layer);
        let mut floor_areas: ExPolygons = std::mem::take(&mut this.m_object.m_support_layers[ts_idx].floor_areas);
        let mut roof_gap_areas: ExPolygons = std::mem::take(&mut this.m_object.m_support_layers[ts_idx].roof_gap_areas);
        let mut max_layers_above_base: CoordF = 0.;
        let mut max_layers_above_roof: CoordF = 0.;
        let mut max_layers_above_roof1: CoordF = 0.;
        let mut interface_id: i32 = 0;
        let mut _has_circle_node = false;
        let mut need_extra_wall = false;
        let mut collision_sharp_tails: ExPolygons = Vec::new();
        let mut collision_base: ExPolygons = Vec::new();
        macro_rules! get_collision {
            ($sharp_tail:expr) => {{
                let sharp_tail: bool = $sharp_tail;
                let cache = if sharp_tail { &mut collision_sharp_tails } else { &mut collision_base };
                draw_circles_get_collision(this, cache, obj_layer_nr, sharp_tail)
            }};
        }

        //Draw the support areas and add the roofs appropriately to the support roof instead of normal areas.
        let mut area_poly: ExPolygons = Vec::new(); // the polygon node area which will be printed as normal support
        let curr_layer_nodes: Vec<NodeId> = this.contact_nodes[layer_nr].clone();
        for &p_node in &curr_layer_nodes {
            if (this.canceled)() {
                break;
            }

            let node: &SupportNode = &this.m_ts_data.contact_nodes[p_node];
            let mut area: ExPolygons;
            // Generate directly from overhang polygon if one of the following is true:
            // 1) node is a normal part of hybrid support
            // 2) node is virtual
            if node.type_ == ts::TreeNodeType::EPolygon || (node.distance_to_top < 0 && !node.is_sharp_tail) {
                if node.overhang.contour.points.len() > 100 || node.overhang.holes.len() > 1 {
                    area = vec![node.overhang.clone()];
                } else {
                    // `offset_ex({ node.overhang }, ...)`: the overload of one ExPolygon
                    area = cx::offset_ex_expolygon(&node.overhang, scale_(this.m_ts_data.m_xy_distance) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
                }
                area = cx::diff_clipped(&area, get_collision!(node.is_sharp_tail && node.distance_to_top <= 0));
                if node.type_ == ts::TreeNodeType::EPolygon {
                    append(&mut area_poly, area.clone());
                }
            } else {
                let circle = draw_circles_node_circle(node, &branch_circle, branch_radius, branch_radius_scaled, square_support);
                area = ts::avoid_object_remove_extra_small_parts(&ExPolygon::new(circle), get_collision!(node.is_sharp_tail && node.distance_to_top <= 0));

                if !area.is_empty() {
                    _has_circle_node = true;
                }
                if node.need_extra_wall {
                    need_extra_wall = true;
                }

                // merge overhang to get a smoother interface surface.
                if top_interface_layers > 0 && (node.support_roof_layers_below > 1 || (node.support_roof_layers_below >= 0 && !node.is_sharp_tail)) {
                    let overhang_expanded: ExPolygons = if node.overhang.contour.points.len() > 100 || node.overhang.holes.len() > 1 {
                        vec![node.overhang.clone()]
                    } else {
                        cx::offset_ex_expolygon(&node.overhang, scale_(this.m_ts_data.m_xy_distance) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT)
                    };
                    // Replace the circle area with the expanded overhang (aligns with Bambu)
                    area = overhang_expanded;
                    // Apply collision avoidance to the overhang area
                    area = cx::diff_clipped(&area, get_collision!(node.is_sharp_tail && node.distance_to_top <= 0));
                    if !area.is_empty() {
                        _has_circle_node = true;
                    }
                }
            }

            if obj_layer_nr == 0 && this.m_raft_layers == 0 {
                let mut brim_width: f64 = if tree_brim_width >= 0. { tree_brim_width as f64 } else { 0. };
                for expoly in &area {
                    brim_width = brim_width.max(expoly.map_moment_to_expansion(support_speed, node.dist_mm_to_top));
                }
                area = super::support_common::safe_offset_inc(
                    &area,
                    scale_(brim_width) as Coord,
                    get_collision!(false),
                    scale_(MIN_BRANCH_RADIUS * 0.5) as Coord,
                    0,
                    1,
                );
            }

            if obj_layer_nr > 0 && node.distance_to_top < 0 {
                append(&mut roof_gap_areas, area);
            } else if top_interface_layers > 0
                && obj_layer_nr > 0
                && (node.support_roof_layers_below == 0 || node.support_roof_layers_below == 1)
                && node.distance_to_top >= top_interface_layers as i32
            {
                append(&mut roof_1st_layer, area);
                max_layers_above_roof1 = max_layers_above_roof1.max(node.dist_mm_to_top);
            } else if top_interface_layers > 0 && obj_layer_nr > 0 && node.support_roof_layers_below > 0 {
                append(&mut roof_areas, area);
                max_layers_above_roof = max_layers_above_roof.max(node.dist_mm_to_top);
                // `node.obj_layer_nr % top_interface_layers`: int % size_t, unsigned
                interface_id = ((node.obj_layer_nr as i64 as u64) % top_interface_layers as u64) as i32;
            } else {
                append(&mut base_areas, area);
                max_layers_above_base = max_layers_above_base.max(node.dist_mm_to_top);
            }
        }

        // join roof segments
        let lw = line_width_scaled as f32;
        roof_areas = cx::diff_clipped(&cx::offset2_ex(&roof_areas, lw, -lw, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT), get_collision!(false));
        roof_areas = cx::intersection_ex(&roof_areas, std::slice::from_ref(&this.m_machine_border));
        roof_areas = cx::union_ex(&roof_areas); // merge fragments into continuous surfaces (align with Bambu)
        roof_1st_layer = cx::diff_clipped(&cx::offset2_ex(&roof_1st_layer, lw, -lw, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT), get_collision!(false));
        roof_1st_layer = cx::union_ex(&roof_1st_layer); // merge fragments into continuous transition surface

        // roof_areas and roof_1st_layer may intersect.
        // Subtract roof_1st_layer from roof_areas so transition strips keep support body filament.
        roof_areas = cx::diff_ex(&roof_areas, &roof_1st_layer);
        roof_1st_layer = cx::intersection_ex(&roof_1st_layer, std::slice::from_ref(&this.m_machine_border));

        // Move small roof_areas (< 1mm^2) into roof_1st_layer, matching Bambu Studio behavior.
        let mut new_roofs: ExPolygons = Vec::new();
        for expoly in roof_areas {
            if expoly.area() < sq(scale_(1.)) && max_layers_above_roof > EPSILON {
                roof_1st_layer.push(expoly);
                continue;
            }
            new_roofs.push(expoly);
        }
        roof_areas = new_roofs;

        // build-plate-only pruning can collapse the roof stack down to a single printable layer. In that case still emit an
        // interface layer instead of downgrading the last roof-adjacent layer to base support.
        if on_buildplate_only && top_interface_layers > 0 && roof_areas.is_empty() && !roof_1st_layer.is_empty() {
            append(&mut roof_areas, std::mem::take(&mut roof_1st_layer));
            max_layers_above_roof = max_layers_above_roof.max(max_layers_above_roof1);
            max_layers_above_roof1 = 0.;
            interface_id = (obj_layer_nr % top_interface_layers) as i32;
        }

        let mut roofs: ExPolygons = Vec::new();
        append(&mut roofs, roof_1st_layer.clone());
        append(&mut roofs, roof_areas.clone());
        append(&mut roofs, roof_gap_areas.clone());
        base_areas = cx::diff_ex_polygons(&base_areas, &cx::clip_clipper_polygons_with_subject_bbox(&roofs, &get_extents_expolygons(&base_areas)));
        base_areas = cx::intersection_ex(&base_areas, std::slice::from_ref(&this.m_machine_border));

        if square_support {
            // simplify support contours
            base_areas = ts::expolygons_simplify(&base_areas, scale_(line_width / 2.));
        }
        //Subtract support floors. We can only compute floor_areas here instead of with roof_areas,
        // or we'll get much wider floor than necessary.
        // `size_t + int`: unsigned
        let gap_layers_u: usize = bottom_gap_layers as i64 as usize;
        if bottom_interface_layers.wrapping_add(gap_layers_u) > 0 {
            if layer_nr >= bottom_interface_layers.wrapping_add(gap_layers_u) {
                // find the lowest interface layer
                // TODO the gap may not be exact when "independent support layer height" is enabled
                let layer_nr_next: usize = layer_nr - bottom_interface_layers;
                let obj_layer_nr_next: usize = this.m_ts_data.layer_heights[layer_nr_next].obj_layer_nr;
                let mut i: usize = 0;
                while i <= gap_layers_u && i <= obj_layer_nr_next {
                    let below_layer: &Layer = this.m_object.get_layer((obj_layer_nr_next - i) as i32);
                    let bottom_interface: ExPolygons = cx::intersection_ex(&base_areas, &below_layer.lslices);
                    floor_areas.extend(bottom_interface);
                    i += 1;
                }
            }
            if !floor_areas.is_empty() {
                base_areas = cx::diff_ex(&base_areas, &cx::offset_ex(&floor_areas, 10., cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT));
            }
        }
        if bottom_gap_layers > 0 && this.m_ts_data.layer_heights[layer_nr].obj_layer_nr > gap_layers_u {
            let below_layer: &Layer = this.m_object.get_layer((this.m_ts_data.layer_heights[layer_nr].obj_layer_nr - gap_layers_u) as i32);
            let bottom_gap_area: ExPolygons = cx::intersection_ex(&floor_areas, &below_layer.lslices);
            if !bottom_gap_area.is_empty() {
                floor_areas = cx::diff_ex(&floor_areas, &bottom_gap_area);
            }
        }

        let ts_layer = &mut this.m_object.m_support_layers[ts_idx];
        let mut area_groups: Vec<SupportLayerAreaGroup> = std::mem::take(&mut ts_layer.area_groups);
        for (idx, expoly) in base_areas.iter().enumerate() {
            let mut group = SupportLayerAreaGroup::new(idx, SupportLayerAreaType::BaseType, max_layers_above_base);
            group.need_infill = cx::overlaps_expolygons(std::slice::from_ref(expoly), &area_poly);
            group.need_extra_wall = need_extra_wall && !group.need_infill;
            area_groups.push(group);
        }
        for idx in 0..roof_areas.len() {
            let mut group = SupportLayerAreaGroup::new(idx, SupportLayerAreaType::RoofType, max_layers_above_roof);
            group.interface_id = interface_id;
            area_groups.push(group);
        }
        for idx in 0..floor_areas.len() {
            area_groups.push(SupportLayerAreaGroup::new(idx, SupportLayerAreaType::FloorType, 10000.));
        }
        for idx in 0..roof_1st_layer.len() {
            area_groups.push(SupportLayerAreaGroup::new(idx, SupportLayerAreaType::Roof1stLayer, max_layers_above_roof1));
        }
        ts_layer.base_areas = base_areas;
        ts_layer.roof_areas = roof_areas;
        ts_layer.roof_1st_layer = roof_1st_layer;
        ts_layer.floor_areas = floor_areas;
        ts_layer.roof_gap_areas = roof_gap_areas;
        ts_layer.area_groups = area_groups;

        // the polygons of all area groups at this layer, so the small-hole cleanup can tell slivers from carve holes that
        // another group owns
        holes_capacity[ts_idx] = ts_layer.area_groups.iter().map(|g| ts_layer.area_group_area(g).holes.len()).collect();
        for group in 0..ts_layer.area_groups.len() {
            erase_small_area_group_holes(ts_layer, group);
            if layer_nr < brim_skirt_layers {
                let expoly = ts_layer.area_group_area(&ts_layer.area_groups[group]).clone();
                ts_layer.layer.lslices.push(expoly);
            }
        }

        ts_layer.layer.lslices = cx::union_ex(&ts_layer.layer.lslices);
        //Must update bounding box which is used in avoid crossing perimeter
        ts_layer.layer.lslices_bboxes.clear();
        for expoly in &ts_layer.layer.lslices {
            ts_layer.layer.lslices_bboxes.push(libslic3r::geometry::BoundingBox::from_points(&expoly.contour.points));
        }
        ts_layer.layer.backup_untyped_slices();
    }

    if with_lightning_infill {
        let m_support_material_flow = crate::flow::support_material_flow(this.m_object, this.m_print, this.m_slicing_params.layer_height as f32)
            .map_err(libslic3r::Error::Flow)?;
        make_lightning_generator(this, support_extrusion_width, m_support_material_flow.spacing());
    } else if !this.with_infill {
        move_holes_to_contours(this, holes_capacity, line_width_scaled);
    }

    drop_empty_support_layers(this);
    Ok(())
}

/// TreeSupport.cpp:1503-1566 `static void make_perimeter_and_infill(ExtrusionEntitiesPtr& dst, const ExPolygon& support_area,
/// size_t wall_count, const Flow& flow, ExtrusionRole role, Fill* filler_support, double support_density, bool
/// infill_first=true)`. It differs from Bambu Studio's in the erase of the empty entities: only a collection can be empty.
#[allow(clippy::too_many_arguments)]
pub fn make_perimeter_and_infill(
    dst: &mut ExtrusionEntitiesPtr,
    support_area: &ExPolygon,
    wall_count: usize,
    flow: &Flow,
    role: ExtrusionRole,
    filler_support: &mut dyn SupportFill,
    support_density: f64,
    infill_first: bool,
) -> FlowResult<()> {
    use libslic3r::clipper::JoinType;
    let mut support_area_new: ExPolygons =
        cx::offset_ex_expolygon(support_area, -0.5f32 * flow.scaled_spacing() as f32, JoinType::jtSquare, cx::DEFAULT_MITER_LIMIT);

    // draw infill
    let mut fill_params = ts::default_fill_params();
    // `float density`
    fill_params.density = (support_density as f32) as f64;
    fill_params.dont_adjust = true;
    let mut to_infill: ExPolygons =
        cx::offset_ex_expolygon(support_area, -(wall_count as f32) * flow.scaled_spacing() as f32, JoinType::jtSquare, cx::DEFAULT_MITER_LIMIT);
    let fill_boxes = ts::fill_expolygons_generate_paths(dst, &mut to_infill, filler_support, &fill_params, role, flow)?;

    // allow wall_count to be zero, which means only draw infill
    if wall_count == 0 {
        for fill_bbox in &fill_boxes {
            let mut fill_bbox = fill_bbox.clone();
            // extend bounding box on x-axis
            let angle: f32 = filler_support.fill().angle;
            if angle.cos() >= angle.sin() {
                fill_bbox.min.x = (fill_bbox.min.x as f64 - scale_(10.)) as Coord;
                fill_bbox.max.x = (fill_bbox.max.x as f64 + scale_(10.)) as Coord;
            } else {
                fill_bbox.min.y = (fill_bbox.min.y as f64 - scale_(10.)) as Coord;
                fill_bbox.max.y = (fill_bbox.max.y as f64 + scale_(10.)) as Coord;
            }
            // `to_expolygons({ fill_bbox.polygon() })`
            let boxes: ExPolygons = vec![ExPolygon::new(fill_bbox.polygon())];
            support_area_new =
                cx::diff_ex(&support_area_new, &cx::offset_ex(&boxes, (0.5 * flow.scaled_width() as f64) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT));
        }
        // filter out small areas
        let scaled_width = flow.scaled_width();
        support_area_new.retain(|it| !cx::offset_ex_expolygon(it, -scaled_width as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT).is_empty());
    }

    {
        // draw loops
        let mut loops_entities: ExtrusionEntitiesPtr = Vec::new();
        ts::_make_loops(&mut loops_entities, &mut support_area_new, role, wall_count, flow)?;

        if infill_first {
            dst.extend(loops_entities);
        } else {
            // loops first
            loops_entities.append(dst);
            *dst = loops_entities;
        }
    }

    // Orca: Some entities are direct paths, so check the type before testing for an empty collection.
    dst.retain(|entity| !matches!(entity, ExtrusionEntityType::Collection(collection) if collection.entities.is_empty()));

    if infill_first {
        // sort regions to reduce travel
        let mut ordering_points: Vec<Point> = Vec::new();
        for area in dst.iter() {
            ordering_points.push(ts::extrusion_entity_first_point(area));
        }
        let order: Vec<usize> = libslic3r::shortest_path::chain_points(&ordering_points, None);
        let mut old: Vec<Option<ExtrusionEntityType>> = std::mem::take(dst).into_iter().map(Some).collect();
        let mut new_dst: ExtrusionEntitiesPtr = Vec::with_capacity(ordering_points.len());
        for i in order {
            // `new_dst.emplace_back(dst[i])`: the order is a permutation
            new_dst.push(old[i].take().expect("chain_points: a permutation"));
        }
        *dst = new_dst;
    }
    Ok(())
}

/// TreeSupport.cpp:1568-1904 `void TreeSupport::generate_toolpaths()`. `support_params` is the SupportParameters of the
/// object with the changes of the constructor, which `m_support_params` holds the shared part of.
///
/// FIDELITY-NOTE: the tbb::parallel_for over the support layers runs in order; the fillers `filler_interface` and
/// `filler_Roof1stLayer` are shared by the iterations, as in the C++, so the angle and layer of the interface that one
/// layer sets stay for the next, as they do with one worker thread. The lightning infill of the bases needs
/// `generator`, which draw_circles() only has when the caller handed in a `LightningSupportGenerator`.
pub fn generate_toolpaths(this: &mut TreeSupport<'_>, support_params: &SupportParameters, fill_factory: &dyn SupportFillFactory) -> FlowResult<()> {
    use libslic3r::print_config::enums::SupportMaterialInterfacePattern;
    use pf::SupportLayerAreaType;
    let deg2rad = |angle: f64| -> f64 { M_PI * angle / 180.0 };
    let min1 = |v: f64| -> f64 {
        if v < 1. {
            v
        } else {
            1.
        }
    };
    let support_params = SupportParameters { shared: this.m_support_params.clone(), ..support_params.clone() };

    let object_config = this.m_object.config();
    let mut support_extrusion_width: CoordF = this.m_support_params.support_extrusion_width;
    let nozzle_diameter: CoordF = this.m_print.config().float_at("nozzle_diameter", (object_config.int("support_filament") as i64 - 1) as usize);
    let wall_count: usize = tree_support_effective_wall_count(this.m_support_params.support_style, object_config.int("tree_support_wall_count"));
    let tree_support_wall_count = object_config.int("tree_support_wall_count");
    let support_base_pattern_spacing = object_config.float("support_base_pattern_spacing");
    let raft_first_layer_density = object_config.float("raft_first_layer_density");
    let support_angle = object_config.float("support_angle");
    let support_interface_pattern = object_config.int("support_interface_pattern");
    let object_support_base_pattern = object_config.int("support_base_pattern");

    // Check if set to zero, use default if so.
    if support_extrusion_width <= 0.0 {
        support_extrusion_width = Flow::auto_extrusion_width(FlowRole::SupportMaterial, nozzle_diameter as f32 as f64) as f64;
    }

    // coconut: use same intensity settings as SupportMaterial.cpp
    let m_support_material_interface_flow = crate::flow::support_material_interface_flow(this.m_object, this.m_print, this.m_slicing_params.layer_height as f32)?;
    let interface_spacing: CoordF = object_config.float("support_interface_spacing") + m_support_material_interface_flow.spacing();
    let bottom_interface_spacing: CoordF = object_config.float("support_bottom_interface_spacing") + m_support_material_interface_flow.spacing();
    let interface_density: CoordF = min1(m_support_material_interface_flow.spacing() / interface_spacing);
    let bottom_interface_density: CoordF = min1(m_support_material_interface_flow.spacing() / bottom_interface_spacing);
    let raft_1st_layer_expansion: f32 = object_config.float("raft_first_layer_expansion") as f32;

    if this.m_object.support_layers().is_empty() {
        return Ok(());
    }

    // calculate fill areas for raft layers
    let mut raft_areas: ExPolygons = Vec::new();
    if this.m_object.layer_count() > 0 {
        let layer = &this.m_object.layers()[0];
        for expoly in &layer.lslices {
            raft_areas.push(expoly.clone());
        }
    }

    if this.m_object.support_layer_count() > this.m_raft_layers {
        let ts_layer = &this.m_object.m_support_layers[this.m_raft_layers];
        for expoly in &ts_layer.floor_areas {
            raft_areas.push(expoly.clone());
        }
        for expoly in &ts_layer.roof_areas {
            raft_areas.push(expoly.clone());
        }
        for expoly in &ts_layer.base_areas {
            raft_areas.push(expoly.clone());
        }
    }

    // Base raft grip: fixed 3.0mm margin, applied to all raft layers; raft_first_layer_expansion is added on layer 0 only.
    raft_areas = cx::offset_ex(&raft_areas, scale_(3.) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);

    let mut layer_nr: usize = 0;
    while layer_nr < this.m_slicing_params.base_raft_layers {
        let ts_height = this.m_object.m_support_layers[layer_nr].layer.height;
        let expand_offset: CoordF = if layer_nr == 0 { raft_1st_layer_expansion as f64 } else { 0. };
        let mut raft_areas1 = cx::offset_ex(&raft_areas, scale_(expand_offset) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);

        let support_flow = Flow::new(support_extrusion_width, ts_height, nozzle_diameter)?;
        let mut filler_raft = fill_factory.new_from_type(InfillPattern::Rectilinear);
        filler_raft.fill_mut().angle = if layer_nr == 0 { (M_PI / 2.) as f32 } else { 0. };
        filler_raft.fill_mut().spacing = support_flow.spacing();

        let mut fill_params = ts::default_fill_params();
        let raft_density: CoordF = min1(support_flow.spacing() / (support_base_pattern_spacing + support_flow.spacing()));
        fill_params.density = ((if layer_nr == 0 { raft_first_layer_density * 0.01 } else { raft_density }) as f32) as f64;
        fill_params.dont_adjust = true;

        let mut entities = std::mem::take(&mut this.m_object.m_support_layers[layer_nr].support_fills.entities);
        // wall of first layer raft
        if layer_nr == 0 {
            let flow = Flow::new(support_extrusion_width, ts_height, nozzle_diameter)?;
            ts::extrusion_entities_append_loops(
                &mut entities,
                to_polygons(&raft_areas1),
                ExtrusionRole::SupportMaterial,
                (flow.mm3_per_mm()? as f32) as f64,
                flow.width() as f32,
                flow.height() as f32,
            );
            raft_areas1 = cx::offset_ex(&raft_areas1, (-(flow.scaled_spacing() as f64) / 2.) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
        }
        let res = ts::fill_expolygons_generate_paths(&mut entities, &mut raft_areas1, filler_raft.as_mut(), &fill_params, ExtrusionRole::SupportMaterial, &support_flow);
        this.m_object.m_support_layers[layer_nr].support_fills.entities = entities;
        res?;
        layer_nr += 1;
    }

    // subtract the non-raft support bases, otherwise we'll get support base on top of raft interfaces which is not stable
    let mut first_non_raft_base: ExPolygons = Vec::new();
    if let Some(first_non_raft_layer) = this.m_object.m_support_layers.get(this.m_raft_layers) {
        for area_group in &first_non_raft_layer.area_groups {
            if area_group.type_ == SupportLayerAreaType::BaseType {
                first_non_raft_base.push(first_non_raft_layer.area_group_area(area_group).clone());
            }
        }
    }
    // `offset_ex(first_non_raft_base, support_extrusion_width)`: the width in mm is the delta, as the C++ has it.
    first_non_raft_base = cx::offset_ex(&first_non_raft_base, support_extrusion_width as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
    let mut raft_base_areas: ExPolygons = cx::intersection_ex(&raft_areas, &first_non_raft_base);
    let mut raft_interface_areas: ExPolygons = cx::diff_ex(&raft_areas, &raft_base_areas);

    // raft interfaces
    layer_nr = this.m_slicing_params.base_raft_layers;
    while layer_nr < this.m_slicing_params.base_raft_layers + this.m_slicing_params.interface_raft_layers {
        let ts_height = this.m_object.m_support_layers[layer_nr].layer.height;
        let support_flow = Flow::new(support_extrusion_width, ts_height, nozzle_diameter)?;
        let mut filler_interface = fill_factory.new_from_type(InfillPattern::Rectilinear);
        filler_interface.fill_mut().angle = (M_PI / 2.) as f32; // interface should be perpendicular to base
        filler_interface.fill_mut().spacing = support_flow.spacing();

        let mut fill_params = ts::default_fill_params();
        fill_params.density = (interface_density as f32) as f64;
        fill_params.dont_adjust = true;

        let mut entities = std::mem::take(&mut this.m_object.m_support_layers[layer_nr].support_fills.entities);
        let res = (|| -> FlowResult<()> {
            ts::fill_expolygons_generate_paths(
                &mut entities,
                &mut raft_interface_areas,
                filler_interface.as_mut(),
                &fill_params,
                ExtrusionRole::SupportMaterialInterface,
                &support_flow,
            )?;
            fill_params.density = ((raft_first_layer_density * 0.01) as f32) as f64;
            ts::fill_expolygons_generate_paths(&mut entities, &mut raft_base_areas, filler_interface.as_mut(), &fill_params, ExtrusionRole::SupportMaterial, &support_flow)?;
            Ok(())
        })();
        this.m_object.m_support_layers[layer_nr].support_fills.entities = entities;
        res?;
        layer_nr += 1;
    }

    // layers between raft and object
    while layer_nr < this.m_raft_layers {
        let ts_height = this.m_object.m_support_layers[layer_nr].layer.height;
        let support_flow = Flow::new(support_extrusion_width, ts_height, nozzle_diameter)?;
        let mut filler_raft = fill_factory.new_from_type(InfillPattern::Rectilinear);
        filler_raft.fill_mut().angle = (M_PI / 2.) as f32;
        filler_raft.fill_mut().spacing = support_flow.spacing();
        let mut entities = std::mem::take(&mut this.m_object.m_support_layers[layer_nr].support_fills.entities);
        let mut res: FlowResult<()> = Ok(());
        for poly in &first_non_raft_base {
            res = make_perimeter_and_infill(
                &mut entities,
                poly,
                1usize.min(wall_count),
                &support_flow,
                ExtrusionRole::SupportMaterial,
                filler_raft.as_mut(),
                interface_density,
                false,
            );
            if res.is_err() {
                break;
            }
        }
        this.m_object.m_support_layers[layer_nr].support_fills.entities = entities;
        res?;
        layer_nr += 1;
    }

    if this.m_object.support_layer_count() <= this.m_raft_layers {
        return Ok(());
    }

    let bbox_object = libslic3r::geometry::BoundingBox::from_points_minmax(point_from_f64(-scale_(1.), -scale_(1.0)), point_from_f64(scale_(1.), scale_(1.)));

    let mut filler_interface = fill_factory.new_from_type(this.m_support_params.contact_fill_pattern);
    let mut filler_roof1st_layer = fill_factory.new_from_type(InfillPattern::Rectilinear);
    filler_interface.fill_mut().bounding_box = bbox_object.clone();
    filler_roof1st_layer.fill_mut().bounding_box = bbox_object.clone();
    filler_interface.fill_mut().angle = deg2rad(support_angle + 90.) as f32;
    filler_roof1st_layer.fill_mut().angle = deg2rad(support_angle + 90.) as f32;

    // generate tree support tool paths
    for layer_id in this.m_raft_layers..this.m_object.support_layer_count() {
        if (this.canceled)() {
            break;
        }

        let (ts_height, ts_print_z, area_groups) = {
            let ts_layer = &this.m_object.m_support_layers[layer_id];
            (ts_layer.layer.height, ts_layer.layer.print_z, ts_layer.area_groups.clone())
        };
        let support_flow = Flow::new(support_extrusion_width, ts_height, nozzle_diameter)?;
        // update flow using real support layer height
        let interface_flow = crate::flow::support_material_interface_flow(this.m_object, this.m_print, ts_height as f32)?;
        let support_spacing: CoordF = support_base_pattern_spacing + support_flow.spacing();
        let support_density: CoordF = min1(support_flow.spacing() / support_spacing);
        this.m_object.m_support_layers[layer_id].support_fills.no_sort = false;
        let mut entities = std::mem::take(&mut this.m_object.m_support_layers[layer_id].support_fills.entities);

        let res = (|| -> FlowResult<bool> {
            for area_group in &area_groups {
                let poly: ExPolygon = this.m_object.m_support_layers[layer_id].area_group_area(area_group).clone();
                let mut polys: ExPolygons = Vec::new();
                let mut fill_params = ts::default_fill_params();
                if area_group.type_ != SupportLayerAreaType::BaseType {
                    // interface
                    if layer_id == 0 {
                        let flow = if this.m_raft_layers == 0 { crate::brim::brim_flow(this.m_print)? } else { support_flow.clone() };
                        ts::make_perimeter_and_inner_brim(
                            &mut entities,
                            &poly,
                            wall_count,
                            &flow,
                            if area_group.type_ == SupportLayerAreaType::RoofType { ExtrusionRole::SupportMaterialInterface } else { ExtrusionRole::SupportMaterial },
                        )?;
                        polys = cx::offset_ex_expolygon(&poly, -flow.scaled_spacing() as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
                    } else if area_group.type_ == SupportLayerAreaType::Roof1stLayer {
                        polys = cx::offset_ex_expolygon(&poly, (0.5 * support_flow.scaled_width() as f64) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);
                    } else {
                        polys.push(poly.clone());
                    }
                    fill_params.density = (interface_density as f32) as f64;
                    fill_params.dont_adjust = true;
                }
                if area_group.type_ == SupportLayerAreaType::Roof1stLayer {
                    // roof_1st_layer: transition strips that use support body filament.
                    fill_params.density = (interface_density as f32) as f64;
                    filler_roof1st_layer.fill_mut().spacing = interface_flow.spacing();
                    let mut temp_support_fills = ExtrusionEntityCollection::new();
                    make_perimeter_and_infill(
                        &mut temp_support_fills.entities,
                        &poly,
                        1,
                        &interface_flow,
                        ExtrusionRole::SupportTransition,
                        filler_roof1st_layer.as_mut(),
                        interface_density,
                        false,
                    )?;
                    temp_support_fills.no_sort = true; // make sure loops are first
                    if !temp_support_fills.entities.is_empty() {
                        entities.push(ExtrusionEntityType::Collection(Box::new(temp_support_fills)));
                    }
                } else if area_group.type_ == SupportLayerAreaType::FloorType {
                    // floor_areas
                    fill_params.density = (bottom_interface_density as f32) as f64;
                    filler_interface.fill_mut().spacing = interface_flow.spacing();
                    ts::fill_expolygons_generate_paths(&mut entities, &mut polys, filler_interface.as_mut(), &fill_params, ExtrusionRole::SupportMaterialInterface, &interface_flow)?;
                } else if area_group.type_ == SupportLayerAreaType::RoofType {
                    // roof_areas
                    fill_params.density = (interface_density as f32) as f64;
                    filler_interface.fill_mut().spacing = interface_flow.spacing();
                    if support_interface_pattern == SupportMaterialInterfacePattern::SmipGrid as i32 {
                        filler_interface.fill_mut().angle = deg2rad(support_angle) as f32;
                        fill_params.dont_sort = true;
                    }
                    if support_interface_pattern == SupportMaterialInterfacePattern::SmipRectilinearInterlaced as i32 {
                        filler_interface.fill_mut().layer_id = area_group.interface_id as usize;
                    }

                    // Generate perimeter first to support interface better
                    let mut temp_support_fills = ExtrusionEntityCollection::new();
                    make_perimeter_and_infill(
                        &mut temp_support_fills.entities,
                        &poly,
                        1,
                        &interface_flow,
                        ExtrusionRole::SupportMaterialInterface,
                        filler_interface.as_mut(),
                        interface_density,
                        false,
                    )?;
                    temp_support_fills.no_sort = true; // make sure loops are first
                    if !temp_support_fills.entities.is_empty() {
                        entities.push(ExtrusionEntityType::Collection(Box::new(temp_support_fills)));
                    }
                } else {
                    // base_areas
                    let support_base_on_bed = layer_id == 0 && this.m_raft_layers == 0;
                    let flow: Flow = if support_base_on_bed { crate::brim::brim_flow(this.m_print)? } else { support_flow.clone() };
                    let mut need_infill = this.with_infill;
                    if object_support_base_pattern == SupportMaterialPattern::SmpDefault as i32 {
                        need_infill &= area_group.need_infill;
                    }
                    // on the bed-contacting base layer, ipRectilinear (which has no offset-convergence loop) and the real flow
                    // spacing (always > 0)
                    let base_fill_pattern = if support_base_on_bed { InfillPattern::Rectilinear } else { this.m_support_params.base_fill_pattern };
                    let mut filler_support = fill_factory.new_from_type(base_fill_pattern);
                    filler_support.fill_mut().bounding_box = bbox_object.clone();
                    // TreeSupport.cpp:1817-1825: a base pattern spacing of 0 takes the flow's spacing, as the layer on the bed does.
                    // It left the filler a step of 0 in 2.4.1.
                    let flow_spacing = support_base_on_bed || (support_base_pattern_spacing <= 0. && crate::pin_e8f1aa0!("SUPPORT"));
                    filler_support.fill_mut().spacing = if flow_spacing { flow.spacing() } else { support_base_pattern_spacing * support_density };
                    filler_support.fill_mut().angle = deg2rad(support_angle) as f32;

                    let loops: Polygons = to_polygons(std::slice::from_ref(&poly));
                    if layer_id == 0 {
                        let density: f32 = (raft_first_layer_density * 0.01) as f32;
                        super::support_common::fill_expolygons_with_sheath_generate_paths(
                            &mut entities,
                            &loops,
                            filler_support.as_mut(),
                            density,
                            ExtrusionRole::SupportMaterial,
                            &flow,
                            &support_params,
                            true,
                            false,
                        )?;
                    } else if need_infill && this.m_support_params.base_fill_pattern != InfillPattern::Lightning {
                        // allow infill-only mode if support is thick enough (so min_wall_count is 0);
                        // otherwise must draw 1 wall
                        // Don't need extra walls if we have infill. Extra walls may overlap with the infills.
                        let min_wall_count: usize = if libslic3r::support::support_common::cu::offset_expolygon(&poly, -scale_(support_spacing * 1.5) as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT).is_empty()
                        {
                            1
                        } else {
                            0
                        };
                        make_perimeter_and_infill(
                            &mut entities,
                            &poly,
                            min_wall_count.max(wall_count),
                            &flow,
                            ExtrusionRole::SupportMaterial,
                            filler_support.as_mut(),
                            support_density,
                            true,
                        )?;
                    } else {
                        let mut support_params = support_params.clone();
                        if area_group.need_extra_wall && tree_support_wall_count == 0 {
                            support_params.tree_branch_diameter_double_wall_area_scaled = 0.1;
                        }
                        super::support_common::tree_supports_generate_paths(&mut entities, &loops, &flow, &support_params)?;
                    }
                }
            }
            if this.m_support_params.base_fill_pattern == InfillPattern::Lightning {
                let print_z = ts_print_z;
                let Some(&lightning_layer_idx) = this.print_z_to_lightninglayer.get(&ts::f64_key(print_z)) else {
                    return Ok(false);
                };
                // See the FIDELITY-NOTE of generate_toolpaths().
                let Some(generator) = this.generator.as_ref() else {
                    return Ok(false);
                };
                let lightning_layer = generator.get_trees_for_layer(lightning_layer_idx);

                let flow: Flow = if layer_id == 0 && this.m_raft_layers == 0 { crate::brim::brim_flow(this.m_print)? } else { support_flow.clone() };
                let areas: ExPolygons =
                    cx::offset_ex(&this.m_object.m_support_layers[layer_id].base_areas, -flow.scaled_spacing() as f32, cx::DEFAULT_JOIN_TYPE, cx::DEFAULT_MITER_LIMIT);

                for area in &areas {
                    let mut polylines: libslic3r::geometry::Polylines = lightning_layer.convert_to_lines(&to_polygons(std::slice::from_ref(area)), 0);
                    polylines.retain(|itr| !(itr.length() < scale_(1.0)));
                    //this wont create connection patterns along contours
                    let opt_polylines: libslic3r::geometry::Polylines = libslic3r::shortest_path::chain_polylines(polylines, None);
                    ts::extrusion_entities_append_paths(
                        &mut entities,
                        opt_polylines,
                        ExtrusionRole::SupportMaterial,
                        (flow.mm3_per_mm()? as f32) as f64,
                        flow.width() as f32,
                        flow.height() as f32,
                    );
                }
            }
            Ok(true)
        })();
        let ts_layer = &mut this.m_object.m_support_layers[layer_id];
        ts_layer.support_fills.entities = entities;
        // sort extrusions to reduce travel, also make sure walls go before infills
        if res? && !ts_layer.support_fills.no_sort {
            libslic3r::shortest_path::chain_and_reorder_extrusion_entities(&mut ts_layer.support_fills.entities, None);
        }
    }
    Ok(())
}

/// Fill/Lightning/Generator.cpp:103-143 `Generator::Generator(PrintObject* m_object, std::vector<Polygons>& contours,
/// std::vector<Polygons>& overhangs, const std::function<void()> &throw_on_cancel_callback, float density)` of Snapmaker Orca,
/// which draw_circles() makes `TreeSupport::generator` with. Unlike Bambu Studio's, the infill width is
/// `sparse_infill_line_width` of the first region as an absolute value of the largest nozzle, with the object's `line_width`
/// and then the default width in its place when it is zero, and the supporting radius is the width cut to a coord_t and
/// divided by the float density, with no lower bound. The trees are grown by `Generator::generateTreesforSupport()`, the
/// shared crate's `generate_trees_for_support`.
pub struct LightningSupportGenerator;

impl ts::LightningSupportGenerator for LightningSupportGenerator {
    fn generate(
        &self,
        object: &pf::PrintObject,
        print: &pf::Print,
        contours: &mut Vec<Polygons>,
        overhangs: &mut Vec<Polygons>,
        density: f32,
    ) -> libslic3r::fill::lightning::generator::Generator {
        let mut this = libslic3r::fill::lightning::generator::Generator::default();
        // Generator.cpp:105-110
        let print_config = print.config();
        let object_config = object.config();
        let shared_regions = object.m_shared_regions.as_ref().expect("PrintObject::shared_regions").borrow();
        let region = shared_regions.all_regions.first().expect("all_regions.front()").borrow();
        let region_config = region.config();
        let nozzle_diameters = print_config.floats("nozzle_diameter");
        // `*std::max_element(begin, end)`: the first of the largest values
        let mut max_nozzle_diameter: f64 = nozzle_diameters[0];
        for &d in &nozzle_diameters[1..] {
            if max_nozzle_diameter < d {
                max_nozzle_diameter = d;
            }
        }
        // Generator.cpp:111 `Flow::auto_extrusion_width(FlowRole::frInfill, float(max_nozzle_diameter))`, a float
        let default_infill_extrusion_width: f64 = Flow::auto_extrusion_width(FlowRole::Infill, max_nozzle_diameter as f32 as f64) as f32 as f64;
        // Note: There's not going to be a layer below the first one, so the 'initial layer height' doesn't have to be taken into account.
        // Generator.cpp:113 `scaled<double>(v)` is `v / SCALING_FACTOR`
        let layer_thickness: f64 = scale_(object_config.float("layer_height"));

        // Generator.cpp:115 `scaled<float>(v)` is `float(v / SCALING_FACTOR)`
        this.m_infill_extrusion_width = scale_(region_config.float_or_percent("sparse_infill_line_width").get_abs_value(max_nozzle_diameter)) as f32;
        // Orca: fix lightning infill divide by zero when infill line width is set to 0.
        // firstly attempt to set it to the default line width. If that is not provided either, set it to a sane default
        // based on the nozzle diameter.
        // Generator.cpp:119-124: the float is compared with the double EPSILON
        if (this.m_infill_extrusion_width as f64) < EPSILON {
            let line_width = object_config.float_or_percent("line_width").get_abs_value(max_nozzle_diameter);
            this.m_infill_extrusion_width = scale_(if line_width < EPSILON { default_infill_extrusion_width } else { line_width }) as f32;
        }
        //m_supporting_radius: against to the density of lightning, failures may happen if set to high density
        //higher density lightning makes support harder, more time-consuming on computing and printing, but more reliable on supporting overhangs
        //lower density lightning performs opposite
        //TODO: decide whether enable density controller in advanced options or not
        // Generator.cpp:129-130: `coord_t(m_infill_extrusion_width) / density` is a float, cut to the coord_t member
        let density = 0.15f32.max(density);
        this.m_supporting_radius = ((this.m_infill_extrusion_width as Coord) as f32 / density) as Coord;

        // Generator.cpp:132-137: doubles assigned to coord_t members
        let lightning_infill_overhang_angle: f64 = std::f64::consts::PI / 4.; // 45 degrees
        let lightning_infill_prune_angle: f64 = std::f64::consts::PI / 4.; // 45 degrees
        let lightning_infill_straightening_angle: f64 = std::f64::consts::PI / 4.; // 45 degrees
        this.m_wall_supporting_radius = (layer_thickness * lightning_infill_overhang_angle.tan()) as Coord;
        this.m_prune_length = (layer_thickness * lightning_infill_prune_angle.tan()) as Coord;
        this.m_straightening_max_distance = (layer_thickness * lightning_infill_straightening_angle.tan()) as Coord;

        // Generator.cpp:139
        this.m_overhang_per_layer = overhangs.clone();

        // Generator.cpp:141 `[this]() { m_object->print()->throw_if_canceled(); }`: nothing is cancelled here
        this.generate_trees_for_support(contours, &|| {});
        this
    }
}

pub fn pp_overhangs(this: &TreeSupport<'_>) {
    use libslic3r::stage_dump::{pp_enabled, PpAcc};
    if !pp_enabled() {
        return;
    }
    for i in 0..this.m_object.layer_count() {
        let l: &Layer = this.m_object.get_layer(i as i32);
        let mut a = PpAcc::default();
        for o in &l.loverhangs_with_type {
            a.add_expolygon(&o.0);
            a.mix(o.1 as i64);
        }
        a.print("ts_ovh", i);
        let mut b = PpAcc::default();
        l.loverhangs.iter().for_each(|o| b.add_expolygon(o));
        b.print("ts_ovh_plain", i);
        let mut c = PpAcc::default();
        if let Some(tails) = this.layer_sharp_tails.get(i) {
            tails.iter().for_each(|o| c.add_expolygon(o));
        }
        if let Some(heights) = this.layer_sharp_tails_height.get(i) {
            heights.iter().for_each(|h| c.mix(h.to_bits() as i32 as i64));
        }
        c.print("ts_tail", i);
        let mut d = PpAcc::default();
        if let Some(cantilevers) = this.layer_cantilevers.get(i) {
            cantilevers.iter().for_each(|o| d.add_expolygon(o));
        }
        d.print("ts_cantilever", i);
        let mut e = PpAcc::default();
        l.lslices_extrudable.iter().for_each(|o| e.add_expolygon(o));
        e.print("ts_extrudable", i);
    }
}

fn pp_node(a: &mut libslic3r::stage_dump::PpAcc, nodes: &[SupportNode], n: &SupportNode) {
    a.n += 1;
    a.np += 1;
    a.sx = a.sx.wrapping_add(n.position.x);
    a.sy = a.sy.wrapping_add(n.position.y);
    for v in [
        n.position.x,
        n.position.y,
        n.distance_to_top as i64,
        n.obj_layer_nr as i64,
        n.support_roof_layers_below as i64,
        n.to_buildplate as i64,
        n.print_z.to_bits() as i64,
        n.height.to_bits() as i64,
        n.radius.to_bits() as i64,
        n.dist_mm_to_top.to_bits() as i64,
        n.type_ as i64,
        n.is_sharp_tail as i64,
        n.valid as i64,
        n.need_extra_wall as i64,
        n.is_corner as i64,
        n.parents.len() as i64,
        n.child.is_some() as i64,
        n.fading as i64,
    ] {
        a.mix(v);
    }
    let _ = nodes;
}

pub fn pp_nodes(stage: &str, this: &TreeSupport<'_>) {
    use libslic3r::stage_dump::{pp_enabled, PpAcc};
    if !pp_enabled() {
        return;
    }
    let ppn = std::env::var("PPN").ok();
    let ppl = std::env::var("PPL").ok().and_then(|v| v.parse::<usize>().ok());
    let nodes = &this.m_ts_data.contact_nodes;
    for (i, layer) in this.contact_nodes.iter().enumerate() {
        let mut a = PpAcc::default();
        for &id in layer {
            let n = &nodes[id];
            pp_node(&mut a, nodes, n);
            if ppn.as_deref() == Some(stage) && ppl == Some(i) {
                eprintln!(
                    "PPN {} pos=({},{}) dtt={} obj={} roof={} bp={} z={:.6} h={:.6} r={:.6} mm={:.6} type={} tail={} valid={} wall={} par={}",
                    stage,
                    n.position.x,
                    n.position.y,
                    n.distance_to_top,
                    n.obj_layer_nr,
                    n.support_roof_layers_below,
                    n.to_buildplate as i32,
                    n.print_z,
                    n.height,
                    n.radius,
                    n.dist_mm_to_top,
                    n.type_ as i32,
                    n.is_sharp_tail as i32,
                    n.valid as i32,
                    n.need_extra_wall as i32,
                    n.parents.len()
                );
            }
        }
        a.print(stage, i);
    }
}

pub fn pp_layer_heights(this: &TreeSupport<'_>) {
    use libslic3r::stage_dump::{pp_enabled, PpAcc};
    if !pp_enabled() {
        return;
    }
    for (i, l) in this.m_ts_data.layer_heights.iter().enumerate() {
        let mut a = PpAcc { n: 1, np: l.obj_layer_nr, ..Default::default() };
        a.sx = (l.print_z * 1e6).round() as i64;
        a.sy = (l.height * 1e6).round() as i64;
        a.mix(l.print_z.to_bits() as i64);
        a.mix(l.height.to_bits() as i64);
        a.print("ts_lh", i);
    }
}

pub fn pp_areas(this: &TreeSupport<'_>) {
    use libslic3r::stage_dump::{pp_enabled, PpAcc};
    if !pp_enabled() {
        return;
    }
    for (i, l) in this.m_object.m_support_layers.iter().enumerate() {
        let mut a = PpAcc::default();
        for g in &l.area_groups {
            a.add_expolygon(l.area_group_area(g));
            a.mix(g.type_ as i64);
            a.mix(g.dist_to_top.to_bits() as i64);
            a.mix(g.need_infill as i64);
            a.mix(g.need_extra_wall as i64);
            a.mix(g.interface_id as i64);
        }
        a.print("ts_area", i);
        let polys = |stage: &str, v: &ExPolygons| {
            let mut a = PpAcc::default();
            v.iter().for_each(|o| a.add_expolygon(o));
            a.print(stage, i);
        };
        polys("ts_base", &l.base_areas);
        polys("ts_roof", &l.roof_areas);
        polys("ts_roof1", &l.roof_1st_layer);
        polys("ts_floor", &l.floor_areas);
        polys("ts_roofgap", &l.roof_gap_areas);
        let mut z = PpAcc { n: 1, np: l.layer.id(), ..Default::default() };
        z.sx = (l.layer.print_z * 1e6).round() as i64;
        z.sy = (l.layer.height * 1e6).round() as i64;
        z.print("ts_z", i);
    }
}

#[allow(dead_code)]
fn _unused(_: &LayerHeightData, _: RefCell<()>, _: InfillPattern, _: Coord) {
    let _ = unscale_(0);
}
