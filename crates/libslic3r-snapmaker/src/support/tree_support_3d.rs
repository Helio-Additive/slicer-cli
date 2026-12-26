//! Support/TreeSupport3D.cpp of Snapmaker Orca: the organic tree support. The element, volume and layer types are
//! the shared crate's (`libslic3r::support::tree_support_3d`); the functions that differ from Bambu Studio's are
//! ported here, the ones that are the same are called in the shared crate.

use super::support_common::{generate_interface_layers, generate_raft_base, generate_support_toolpaths};
use super::support_parameters::SupportParameters;
use super::tree_support_common::{tree_support_mesh_group_settings, tree_support_settings};
use crate::config_access::ConfigAccess;
use libslic3r::build_volume::BuildVolume;
use libslic3r::geometry::{Point, PointF, Polygon, Polygons};
use libslic3r::print::faithful as pf;
use libslic3r::stage_dump;
use libslic3r::support::support_common::{cu, generate_support_layers, SupportFillFactory};
use libslic3r::support::support_layer::{SupportGeneratorLayerStorage, SupportGeneratorLayersPtr};
use libslic3r::support::tree_model_volumes::{ThrowOnCancel, TreeModelVolumes};
use libslic3r::support::tree_support::{OverhangType, TreeSupport, TreeSupport3DGenerator};
use libslic3r::aabb_tree_lines::aabb_tree_indirect_2d as tree2d;
use libslic3r::geometry::geometry::{eigen, Vec3d};
use libslic3r::normal_utils::{indexed_triangle_set, Vec3f};
use libslic3r::slicing::SlicingParams;
use libslic3r::support::support_layer::SupporLayerType;
use libslic3r::support::tree_model_volumes::polygons_simplify_pin;
use libslic3r::support::tree_support_3d::{
    build_aabb_tree_over_indexed_linesf, create_layer_pathing, create_nodes_from_area, diff_clipped, discretize_circle, generate_initial_areas,
    generate_raft_contact, intersection_clipped, organic_elements_with_link_down, organic_visit_recursive, precalculate_with, sin_cos_f32,
    squared_distance_to_indexed_linesf, support_element_collision_radius, support_element_radius, triangulate_fan, triangulate_strip,
    InterfacePlacerOutputs, Linef, OrganicBranch, OrganicSlice, OrganicTree, SupportElement, SupportElementState, SupportElements,
};
use libslic3r::support::tree_support_common::{
    layer_allocate, layer_z, InterfacePlacer, LayerIndex, TreeSupportSettings, SOLUBLE, SUPPORT_GENERATOR_LAYER_PTR_NULL, SUPPORT_TREE_CIRCLE_RESOLUTION,
};
use libslic3r::{Coord, Error, Result};

const EPSILON: f64 = 1e-4;

// `scale_(v)`
fn scale_(v: f64) -> f64 {
    v / libslic3r::libslic3r::scaling_factor()
}

// `unscale(p)`: `Vec2d(unscale<double>(p.x()), unscale<double>(p.y()))`
pub fn unscale(p: &Point) -> PointF {
    let f = libslic3r::libslic3r::scaling_factor();
    PointF::new(p.x as f64 * f, p.y as f64 * f)
}

/// Polygon.cpp:780-797 `Polygon make_circle(double radius, double error)`. The cosine and the sine of one angle are
/// a single call in the reference build.
pub fn make_circle(radius: f64, error: f64) -> Polygon {
    let angle: f64 = 2. * (1. - error / radius).acos();
    let num_segments: usize = (2. * std::f64::consts::PI / angle).ceil() as usize;
    let mut out = Polygon::new();
    out.points.reserve(num_segments);
    let angle_inc: f64 = 2.0 * std::f64::consts::PI / num_segments as f64;
    for i in 0..num_segments {
        let angle: f64 = angle_inc * i as f64;
        let (s, c) = libslic3r::clipper::sin_cos(angle);
        out.points.push(Point::new((c * radius) as Coord, (s * radius) as Coord));
    }
    out
}

/// TreeSupport3D.cpp:125-175 `static std::vector<std::pair<TreeSupportSettings, std::vector<size_t>>>
/// group_meshes(const Print &print, const std::vector<size_t> &print_object_ids)`. `get_object` is
/// `print.get_object()`: the object being supported is borrowed apart from the print.
pub fn group_meshes<'a>(
    print: &'a pf::Print,
    print_object_ids: &[usize],
    get_object: &dyn Fn(usize) -> &'a pf::PrintObject,
) -> libslic3r::flow::FlowResult<Vec<(TreeSupportSettings, Vec<usize>)>> {
    let mut grouped_meshes: Vec<(TreeSupportSettings, Vec<usize>)> = Vec::new();

    //FIXME this is ugly, it does not belong here.
    for &object_id in print_object_ids {
        let print_object = get_object(object_id);
        if print_object.config().float("support_top_z_distance") < EPSILON {
            // || min_feature_size < scaled<coord_t>(0.1) that is the minimum line width
            SOLUBLE.store(true, std::sync::atomic::Ordering::Relaxed);
        }
    }

    let mut largest_printed_mesh_idx: usize = 0;

    // Group all meshes that can be processed together. NOTE this is different from mesh-groups! Only one setting object is needed per group,
    // as different settings in the same group may only occur in the tip, which uses the original settings objects from the meshes.
    for &object_id in print_object_ids {
        let print_object = get_object(object_id);
        let found_existing_group = false;
        let next_settings = tree_support_settings(
            &tree_support_mesh_group_settings(print_object, print)?,
            print_object.slicing_parameters(),
            print_object.config().int("support_base_pattern"),
        );
        //FIXME for now only a single object per group is enabled.
        if !found_existing_group {
            grouped_meshes.push((next_settings, vec![object_id]));
        }

        // no need to do this per mesh group as adaptive layers and raft setting are not setable per mesh.
        if get_object(largest_printed_mesh_idx).layers().last().unwrap().print_z < print_object.layers().last().unwrap().print_z {
            largest_printed_mesh_idx = object_id;
        }
    }

    Ok(grouped_meshes)
}

/// TreeSupport3D.cpp:3410-3664 `static void generate_support_areas(Print &print, TreeSupport* tree_support, const
/// BuildVolume &build_volume, const std::vector<size_t> &print_object_ids, std::function<void()> throw_on_cancel)`.
/// The object is `tree_support.m_object`, the print `tree_support.m_print`.
pub fn generate_support_areas(
    tree_support: &mut TreeSupport<'_>,
    build_volume: &BuildVolume,
    print_object_ids: &[usize],
    fill_factory: &dyn SupportFillFactory,
    throw_on_cancel: ThrowOnCancel,
) -> Result<()> {
    let print: &pf::Print = tree_support.m_print;
    let flow_err = |e: libslic3r::flow::FlowError| Error::Slicing(e.to_string());

    // Settings with the indexes of meshes that use these settings.
    let grouped_meshes: Vec<(TreeSupportSettings, Vec<usize>)> = {
        let print_object: &pf::PrintObject = &*tree_support.m_object;
        group_meshes(print, print_object_ids, &|_object_id| print_object).map_err(flow_err)?
    };
    if grouped_meshes.is_empty() {
        return Ok(());
    }

    // Process every mesh group. These groups can not be processed parallel, as the processing in each group is parallelized, and nested parallelization is disables and slow.
    for processing in &grouped_meshes {
        // Contains config settings to avoid loading them in every function. This was done to improve readability of the code.
        let config: &TreeSupportSettings = &processing.0;
        // Generator for model collision, avoidance and internal guide volumes.
        let mut volumes = TreeModelVolumes::from_print_object(
            &*tree_support.m_object,
            print,
            build_volume,
            config.maximum_move_distance,
            config.maximum_move_distance_slow,
            processing.1[0],
            &[],
        )
        .map_err(Error::Slicing)?;

        //FIXME generating overhangs just for the first mesh of the group.
        // use smart overhang detection
        super::tree_support::detect_overhangs(tree_support, false)?;
        let print_object: &pf::PrintObject = &*tree_support.m_object;
        let num_raft_layers: usize = config.raft_layers.len();
        let num_layers: usize = print_object.layer_count() + num_raft_layers;
        let mut overhangs: Vec<Polygons> = vec![Polygons::new(); num_layers];

        for i in 0..print_object.layer_count() {
            for overhang_with_type in &print_object.get_layer(i as i32).loverhangs_with_type {
                let mut polys: Polygons = libslic3r::geometry::to_polygons(std::slice::from_ref(&overhang_with_type.0));
                if overhang_with_type.1 == OverhangType::SHARP_TAIL.0 as i32 {
                    // `offset(polys, scale_(0.2))`: the double as the float delta
                    polys = cu::offset(&polys, scale_(0.2) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT);
                }
                overhangs[i + num_raft_layers].extend(polys);
            }
        }
        // add vertical enforcer points
        let zs: Vec<f32> = libslic3r::layer::zs_from_layers(print_object.layers());
        let base_circle: Polygon = make_circle(scale_(0.5), SUPPORT_TREE_CIRCLE_RESOLUTION as f64);
        for pt_and_normal in &tree_support.m_vertical_enforcer_points {
            let pt = pt_and_normal.0;
            // normal seems useless
            // `std::lower_bound(zs.begin(), zs.end(), pt.z())`
            let layer_nr: usize = zs.partition_point(|&z| z < pt[2]);
            if layer_nr != zs.len() && layer_nr > 0 && layer_nr < print_object.layer_count() {
                let mut circle: Polygon = base_circle.clone();
                // `circle.translate(to_2d(pt).cast<coord_t>())`
                let (dx, dy) = (pt[0] as Coord, pt[1] as Coord);
                for p in &mut circle.points {
                    p.x += dx;
                    p.y += dy;
                }
                overhangs[layer_nr + num_raft_layers].push(circle);
            }
        }
        for (i, layer) in overhangs.iter().enumerate() {
            stage_dump::pp_polys("o3_ovh", i, layer);
        }

        // ### Precalculate avoidances, collision etc.
        let mut num_support_layers: usize =
            precalculate_with(&overhangs, config, &processing.1, &mut volumes, throw_on_cancel, &|_object_id| print_object) as usize;
        if stage_dump::pp_enabled() {
            eprintln!("PP o3_nsl L0 n=1 np={num_support_layers} sx=0 sy=0 h=0");
        }
        let has_support: bool = num_support_layers > 0;
        let has_raft: bool = !config.raft_layers.is_empty();
        num_support_layers = num_support_layers.max(config.raft_layers.len());

        if num_support_layers == 0 {
            continue;
        }

        let mut support_params = SupportParameters::new(print_object, print).map_err(flow_err)?;
        support_params.with_sheath = true;
        // Don't override the support density of tree supports, as the support density is used for raft.
        // The trees will have the density zeroed in tree_supports_generate_paths()
        //        support_params.support_density = 0;

        let mut layer_storage = SupportGeneratorLayerStorage::new();
        let mut top_contacts: SupportGeneratorLayersPtr = Vec::new();
        let mut bottom_contacts: SupportGeneratorLayersPtr = Vec::new();
        let mut interface_layers: SupportGeneratorLayersPtr = Vec::new();
        let mut base_interface_layers: SupportGeneratorLayersPtr = Vec::new();
        let mut intermediate_layers: SupportGeneratorLayersPtr = vec![SUPPORT_GENERATOR_LAYER_PTR_NULL; num_support_layers];
        if support_params.has_top_contacts || has_raft {
            top_contacts = vec![SUPPORT_GENERATOR_LAYER_PTR_NULL; num_support_layers];
        }
        if support_params.has_bottom_contacts {
            bottom_contacts = vec![SUPPORT_GENERATOR_LAYER_PTR_NULL; num_support_layers];
        }
        if support_params.has_interfaces() || has_raft {
            interface_layers = vec![SUPPORT_GENERATOR_LAYER_PTR_NULL; num_support_layers];
        }
        if support_params.has_base_interfaces() || has_raft {
            base_interface_layers = vec![SUPPORT_GENERATOR_LAYER_PTR_NULL; num_support_layers];
        }

        // `remove_undefined_layers`
        fn doit(layers: &mut SupportGeneratorLayersPtr) {
            layers.retain(|&ptr| ptr != SUPPORT_GENERATOR_LAYER_PTR_NULL);
        }

        let sp = print_object.slicing_parameters().clone();
        let mut interface_placer = InterfacePlacer::new(&sp, &support_params.shared, config);

        if has_support {
            // value is the area where support may be placed. As this is calculated in CreateLayerPathing it is saved and reused in draw_areas
            let mut move_bounds: Vec<SupportElements> = vec![Vec::new(); num_support_layers];

            // ### Place tips of the support tree
            for _mesh_idx in &processing.1 {
                generate_initial_areas(
                    print_object,
                    print,
                    &volumes,
                    config,
                    &overhangs,
                    &mut move_bounds,
                    &mut interface_placer,
                    InterfacePlacerOutputs {
                        layer_storage: &mut layer_storage,
                        top_contacts: &mut top_contacts,
                        top_interfaces: &mut interface_layers,
                        top_base_interfaces: &mut base_interface_layers,
                    },
                    fill_factory,
                    throw_on_cancel,
                )
                .map_err(flow_err)?;
            }
            stage_dump::pp_support_elements("o3_init", &move_bounds);

            // ### Propagate the influence areas downwards. This is an inherently serial operation.
            // TreeSupport3D.cpp 3567
            print.base.base.set_status(60, "Generating support", 0, -1);
            create_layer_pathing(&volumes, config, &mut move_bounds, throw_on_cancel);
            stage_dump::pp_support_elements("o3_path", &move_bounds);

            // ### Set a point in each influence area
            create_nodes_from_area(&volumes, config, &mut move_bounds, throw_on_cancel);
            stage_dump::pp_support_elements("o3_nodes", &move_bounds);

            // ### draw these points as circles
            // this new function give correct result when raft is also enabled
            organic_draw_branches(
                print_object,
                &mut volumes,
                config,
                &mut move_bounds,
                &mut bottom_contacts,
                &mut top_contacts,
                &mut interface_placer,
                &mut intermediate_layers,
                &mut layer_storage,
                throw_on_cancel,
            );
            stage_dump::pp_generator_layers("o3_bot", &bottom_contacts, &layer_storage);
            stage_dump::pp_generator_layers("o3_top", &top_contacts, &layer_storage);
            stage_dump::pp_generator_layers("o3_mid", &intermediate_layers, &layer_storage);
            stage_dump::pp_generator_layers("o3_if", &interface_layers, &layer_storage);

            //tree_support->move_bounds_to_contact_nodes(move_bounds, print_object, config);

            doit(&mut bottom_contacts);
            doit(&mut top_contacts);
            doit(&mut interface_layers);
            doit(&mut base_interface_layers);
            doit(&mut intermediate_layers);

            let (new_interface_layers, new_base_interface_layers) = generate_interface_layers(
                print_object.config(),
                &support_params,
                &bottom_contacts,
                &top_contacts,
                &mut interface_layers,
                &mut base_interface_layers,
                &intermediate_layers,
                &mut layer_storage,
            );
            interface_layers = new_interface_layers;
            base_interface_layers = new_base_interface_layers;
            stage_dump::pp_generator_layers("o3_if2", &interface_layers, &layer_storage);
            stage_dump::pp_generator_layers("o3_bif2", &base_interface_layers, &layer_storage);

            move_bounds.clear();
        } else if generate_raft_contact(
            print_object,
            config,
            &mut interface_placer,
            &mut InterfacePlacerOutputs {
                layer_storage: &mut layer_storage,
                top_contacts: &mut top_contacts,
                top_interfaces: &mut interface_layers,
                top_base_interfaces: &mut base_interface_layers,
            },
        ) >= 0
        {
            doit(&mut bottom_contacts);
            doit(&mut top_contacts);
            doit(&mut interface_layers);
            doit(&mut base_interface_layers);
            doit(&mut intermediate_layers);
        } else {
            // No raft.
            continue;
        }

        // Produce the support G-code.
        let raft_layers: SupportGeneratorLayersPtr = generate_raft_base(
            print_object,
            print,
            &support_params,
            &sp,
            &top_contacts,
            &interface_layers,
            &base_interface_layers,
            &intermediate_layers,
            &mut layer_storage,
        );
        let object: &mut pf::PrintObject = &mut *tree_support.m_object;
        let layers_sorted: SupportGeneratorLayersPtr = generate_support_layers(
            object,
            &raft_layers,
            &bottom_contacts,
            &top_contacts,
            &intermediate_layers,
            &interface_layers,
            &base_interface_layers,
            &mut layer_storage,
        );

        // BBS: This is a hack to avoid the support being generated outside the bed area. See #4769.
        for &layer in &layers_sorted {
            if layer != SUPPORT_GENERATOR_LAYER_PTR_NULL {
                layer_storage[layer].polygons =
                    cu::intersection(&layer_storage[layer].polygons, std::slice::from_ref(&volumes.m_bed_area), cu::ApplySafetyOffset::No);
            }
        }

        // Don't fill in the tree supports, make them hollow with just a single sheath line.
        let object_config = object.config().clone();
        // TreeSupport3D.cpp 3623
        print.base.base.set_status(69, "Generating support", 0, -1);
        generate_support_toolpaths(
            &mut object.m_support_layers,
            &object_config,
            &support_params,
            &sp,
            &raft_layers,
            &bottom_contacts,
            &top_contacts,
            &intermediate_layers,
            &interface_layers,
            &base_interface_layers,
            &mut layer_storage,
            fill_factory,
        )
        .map_err(flow_err)?;
    }

    //   storage.support.generated = true;
    Ok(())
}

/// TreeSupport3D.cpp:4081-4096 `void generate_tree_support_3D(PrintObject &print_object, TreeSupport* tree_support,
/// std::function<void()> throw_on_cancel)`. `idx` is the place of the object among the print's objects.
pub fn generate_tree_support_3d(
    idx: usize,
    tree_support: &mut TreeSupport<'_>,
    fill_factory: &dyn SupportFillFactory,
    throw_on_cancel: ThrowOnCancel,
) -> Result<()> {
    let bedpts: Vec<Point> = tree_support.m_machine_border.contour.points.clone();
    let bedptsf: Vec<PointF> = bedpts.iter().map(unscale).collect();
    let build_volume = BuildVolume::new_from_config(bedptsf, tree_support.m_print_config.float("printable_height"), Vec::new(), Vec::new());

    generate_support_areas(tree_support, &build_volume, &[idx], fill_factory, throw_on_cancel)
}

/// The organic style of `TreeSupport::generate()` (TreeSupport.cpp:1955-1958): `generate_tree_support_3D(*m_object,
/// this, this->throw_on_cancel)`, with what the C++ reaches through the object.
pub struct OrganicTreeSupport3D<'f> {
    /// The index of the object in `print.objects()` (TreeSupport3D.cpp:4083-4088).
    pub idx: usize,
    pub fill_factory: &'f dyn SupportFillFactory,
    pub throw_on_cancel: ThrowOnCancel<'f>,
}

impl TreeSupport3DGenerator for OrganicTreeSupport3D<'_> {
    fn generate_tree_support_3d(&self, tree_support: &mut TreeSupport<'_>) -> Result<()> {
        generate_tree_support_3d(self.idx, tree_support, self.fill_factory, self.throw_on_cancel)
    }
}

/// TreeSupport3D.cpp:1690-1702, in `increase_single_area()`: a branch that goes to the bed grows towards
/// `bp_radius` by at most one step a layer, if the larger radius still leaves it somewhere to go. `radius` is the
/// function's collision radius, `valid_with_radius` its `validWithRadius`.
pub fn increase_bp_foot(
    config: &TreeSupportSettings,
    layer_idx: LayerIndex,
    current_elem: &mut SupportElementState,
    radius: &mut Coord,
    valid_with_radius: &dyn Fn(Coord, &SupportElementState, Coord) -> bool,
) {
    // const coord_t foot_radius_increase = std::max(config.bp_radius_increase_per_layer - config.branch_radius_increase_per_layer, 0.0);
    let d = config.bp_radius_increase_per_layer - config.branch_radius_increase_per_layer;
    let foot_radius_increase: Coord = (if d < 0.0 { 0.0 } else { d }) as Coord;
    // Is nearly all of the time 1, but sometimes an increase of 1 could cause the radius to become bigger than recommendedMinRadius,
    // which could cause the radius to become bigger than precalculated.
    // double planned_foot_increase = std::min(1.0, double(...) / foot_radius_increase);
    let q: f64 = (config.recommended_min_radius(layer_idx - 1) - support_element_radius(config, &*current_elem)) as f64
        / foot_radius_increase as f64;
    let planned_foot_increase: f64 = if q < 1.0 { q } else { 1.0 };
    //FIXME
    let increase_bp_foot = planned_foot_increase > 0. && current_elem.to_buildplate;

    if increase_bp_foot
        && support_element_radius(config, &*current_elem) >= config.branch_radius
        && support_element_radius(config, &*current_elem) >= config.increase_radius_until_radius
        && valid_with_radius(
            config.get_radius(
                current_elem.effective_radius_height as usize,
                current_elem.elephant_foot_increases + planned_foot_increase,
            ),
            &*current_elem,
            *radius,
        )
    {
        current_elem.elephant_foot_increases += planned_foot_increase;
        *radius = support_element_collision_radius(config, &*current_elem);
    }
}

/// TreeSupport3D.cpp:1844-1852, in `increase_areas_one_layer()`: close to the bed, a guaranteed growth towards
/// `bp_radius` adds to the fast speed, else to the slow one.
#[allow(clippy::too_many_arguments)]
pub fn bp_foot_extra_speed(
    volumes: &TreeModelVolumes,
    config: &TreeSupportSettings,
    layer_idx: LayerIndex,
    elem: &SupportElementState,
    parent: &SupportElementState,
    ceiled_parent_radius: Coord,
    extra_speed: &mut Coord,
    extra_slow_speed: &mut Coord,
) {
    if config.layer_start_bp_radius > layer_idx
        && config.recommended_min_radius(layer_idx - 1)
            < config.get_radius(elem.effective_radius_height as usize + 1, elem.elephant_foot_increases)
    {
        // can guarantee elephant foot radius increase
        if ceiled_parent_radius
            == volumes.ceil_radius_min_xy(
                config.get_radius(parent.effective_radius_height as usize + 1, parent.elephant_foot_increases + 1.),
                parent.use_min_xy_dist,
            )
        {
            // `coord_t += double`: the sum is a double, truncated on assignment.
            *extra_speed = (*extra_speed as f64 + config.bp_radius_increase_per_layer) as Coord;
        } else {
            *extra_slow_speed += std::cmp::min(
                config.bp_radius_increase_per_layer as Coord,
                config.maximum_move_distance - (config.maximum_move_distance_slow + *extra_slow_speed),
            );
        }
    }
}

// `to_3d(unscaled<double>(p), z)`: `p.cast<double>() * SCALING_FACTOR` and the height.
fn unscaled_to_3d(p: &Point, z: f64) -> Vec3d {
    let sf = libslic3r::libslic3r::scaling_factor();
    Vec3d::new(p.x as f64 * sf, p.y as f64 * sf, z)
}

// `unscaled<float>(v)` of a coordinate: `float(v) * float(SCALING_FACTOR)`.
fn unscaled_f32(v: Coord) -> f32 {
    v as f32 * libslic3r::libslic3r::scaling_factor() as f32
}

// `v.cast<float>()` of a `Vec3d`
fn cast3f(v: &Vec3d) -> Vec3f {
    Vec3f::new(v.x as f32, v.y as f32, v.z as f32)
}

// `Vec2d::norm()`: the two products and their sum, nothing contracted.
fn norm2(v: (f64, f64)) -> f64 {
    (v.0 * v.0 + v.1 * v.1).sqrt()
}

// `Vec2d::normalized()`
fn normalized2(v: (f64, f64)) -> (f64, f64) {
    let z = v.0 * v.0 + v.1 * v.1;
    if z > 0. {
        let s = z.sqrt();
        (v.0 / s, v.1 / s)
    } else {
        v
    }
}

/// TreeSupportCommon.hpp:625-628 `inline double first_object_support_layer_z(const SlicingParameters &slicing_params)`
fn first_object_support_layer_z(slicing_params: &SlicingParams) -> f64 {
    slicing_params.object_print_z_min + slicing_params.first_object_layer_height
}

/// TreeSupportCommon.hpp:633-642 `inline LayerIndex layer_idx_ceil(const SlicingParameters &slicing_params, const
/// TreeSupportSettings &config, const double z)`: the lowest collision layer. Below the first object layer the support
/// layers of the raft are searched.
pub fn layer_idx_ceil(slicing_params: &SlicingParams, config: &TreeSupportSettings, z: f64) -> LayerIndex {
    let first_object_z = first_object_support_layer_z(slicing_params);
    if !config.raft_layers.is_empty() && z < first_object_z - EPSILON {
        // std::lower_bound(raft_layers, z - EPSILON)
        let it = config.raft_layers.partition_point(|&v| v < z - EPSILON);
        return it as LayerIndex;
    }
    config.raft_layers.len() as LayerIndex + std::cmp::max(0, ((z - first_object_z) / slicing_params.layer_height).ceil() as LayerIndex)
}

/// TreeSupportCommon.hpp:644-653 `inline LayerIndex layer_idx_floor(const SlicingParameters &slicing_params, const
/// TreeSupportSettings &config, const double z)`: the highest collision layer.
pub fn layer_idx_floor(slicing_params: &SlicingParams, config: &TreeSupportSettings, z: f64) -> LayerIndex {
    let first_object_z = first_object_support_layer_z(slicing_params);
    if !config.raft_layers.is_empty() && z < first_object_z - EPSILON {
        // std::upper_bound(raft_layers, z + EPSILON)
        let it = config.raft_layers.partition_point(|&v| v <= z + EPSILON);
        return if it == 0 { 0 } else { it as LayerIndex - 1 };
    }
    config.raft_layers.len() as LayerIndex + std::cmp::max(0, ((z - first_object_z) / slicing_params.layer_height).floor() as LayerIndex)
}

/// TreeSupport3D.cpp:3035-3297 `static void organic_smooth_branches_avoid_collisions(const PrintObject &print_object,
/// const TreeModelVolumes &volumes, const TreeSupportSettings &config, std::vector<SupportElements> &move_bounds, const
/// std::vector<std::pair<SupportElement*, int>> &elements_with_link_down, const std::vector<size_t>
/// &linear_data_layers, std::function<void()> throw_on_cancel)` (`TREE_SUPPORT_ORGANIC_NUDGE_NEW` is defined at :45).
///
/// The spheres of the elements are nudged away from the object and smoothed; every move is limited so that a sphere
/// stays within reach of the spheres it is linked to in the layers above and below. The C++ moves the spheres of an
/// iteration through `tbb::parallel_for`: a sphere reads the previous positions of the others and writes its own only,
/// so they are taken in their order here.
pub fn organic_smooth_branches_avoid_collisions(
    print_object: &pf::PrintObject,
    volumes: &TreeModelVolumes,
    config: &TreeSupportSettings,
    move_bounds: &mut [SupportElements],
    elements_with_link_down: &[((usize, usize), i32)],
    linear_data_layers: &[usize],
    throw_on_cancel: ThrowOnCancel,
) {
    struct LayerCollisionCache {
        min_element_radius: Coord,
        #[allow(dead_code)]
        collision_radius: Coord,
        lines: Vec<Linef>,
        aabbtree_lines: tree2d::Tree,
    }
    impl LayerCollisionCache {
        fn new() -> Self {
            // coord_t min_element_radius{ std::numeric_limits<coord_t>::max() };
            Self { min_element_radius: Coord::MAX, collision_radius: 0, lines: Vec::new(), aabbtree_lines: tree2d::Tree::new() }
        }
        fn min_element_radius_known(&self) -> bool {
            self.min_element_radius != Coord::MAX
        }
        fn empty(&self) -> bool {
            self.lines.is_empty()
        }
    }
    let mut layer_collision_cache: Vec<LayerCollisionCache> = Vec::with_capacity(1024);
    let slicing_params = print_object.slicing_parameters();
    for element in elements_with_link_down {
        let elem: &SupportElement = &move_bounds[element.0 .0][element.0 .1];
        let layer_idx: LayerIndex = elem.state.layer_idx;
        let num_layers = (layer_idx + 1) as usize;
        if num_layers > layer_collision_cache.len() {
            if num_layers > layer_collision_cache.capacity() {
                // reserve_power_of_2(layer_collision_cache, num_layers)
                let cap = libslic3r::utils::next_highest_power_of_2(num_layers);
                layer_collision_cache.reserve(cap - layer_collision_cache.len());
            }
            layer_collision_cache.resize_with(num_layers, LayerCollisionCache::new);
        }
        let l = &mut layer_collision_cache[layer_idx as usize];
        l.min_element_radius = std::cmp::min(l.min_element_radius, support_element_radius(config, elem));
    }

    throw_on_cancel();

    for layer_idx in 0..layer_collision_cache.len() as LayerIndex {
        let l = &mut layer_collision_cache[layer_idx as usize];
        if !l.min_element_radius_known() {
            l.min_element_radius = 0;
        } else {
            //FIXME
            l.min_element_radius = 0;
            let res = volumes.get_collision_lower_bound_area(layer_idx, l.min_element_radius).expect("collision area of the layer");
            l.collision_radius = res.0;
            // Lines alines = to_lines(res->second.get()); unscaled<double>(line.a), unscaled<double>(line.b)
            let sf = libslic3r::libslic3r::scaling_factor();
            let un = |p: &Point| (p.x as f64 * sf, p.y as f64 * sf);
            l.lines.reserve(res.1.iter().map(|p| p.points.len()).sum());
            for poly in res.1.iter() {
                let n = poly.points.len();
                for k in 0..n.saturating_sub(1) {
                    l.lines.push(Linef { a: un(&poly.points[k]), b: un(&poly.points[k + 1]) });
                }
                l.lines.push(Linef { a: un(&poly.points[n - 1]), b: un(&poly.points[0]) });
            }
            l.aabbtree_lines = build_aabb_tree_over_indexed_linesf(&l.lines);
            throw_on_cancel();
        }
    }

    struct CollisionSphere {
        element: (usize, usize),
        element_below_id: i32,
        locked: bool,
        radius: f32,
        // Current position, when nudged away from the collision.
        position: Vec3f,
        // Previous position, for Laplacian smoothing.
        prev_position: Vec3f,
        //
        last_collision: Vec3f,
        last_collision_depth: f64,
        // Minimum Z for which the sphere collision will be evaluated.
        // Limited by the minimum sloping angle and by the bottom of the tree.
        min_z: f32,
        // Maximum Z for which the sphere collision will be evaluated.
        // Limited by the minimum sloping angle and by the tip of the current branch.
        max_z: f32,
        layer_begin: u32,
        layer_end: u32,
    }

    let mut collision_spheres: Vec<CollisionSphere> = Vec::with_capacity(elements_with_link_down.len());
    for element_with_link in elements_with_link_down {
        let element: &SupportElement = &move_bounds[element_with_link.0 .0][element_with_link.0 .1];
        let link_down: i32 = element_with_link.1;
        // to_3d(unscaled<float>(element.state.result_on_layer), float(layer_z(slicing_params, config, element.state.layer_idx)))
        let position = Vec3f::new(
            unscaled_f32(element.state.result_on_layer.x),
            unscaled_f32(element.state.result_on_layer.y),
            layer_z(slicing_params, config, element.state.layer_idx as usize) as f32,
        );
        collision_spheres.push(CollisionSphere {
            element: element_with_link.0,
            element_below_id: link_down,
            // locked
            locked: element.parents.is_empty() || (link_down == -1 && element.state.layer_idx > 0),
            radius: unscaled_f32(support_element_radius(config, element)),
            // 3D position
            position,
            // Not read before they are written.
            prev_position: Vec3f::new(0., 0., 0.),
            last_collision: Vec3f::new(0., 0., 0.),
            last_collision_depth: 0.,
            min_z: -f32::MAX,
            max_z: f32::MAX,
            layer_begin: 0,
            layer_end: 0,
        });
        // Update min_z coordinate to min_z of the tree below.
        let last = collision_spheres.len() - 1;
        if link_down != -1 {
            let offset_below: usize = linear_data_layers[(element.state.layer_idx - 1) as usize];
            collision_spheres[last].min_z = collision_spheres[offset_below + link_down as usize].min_z;
        } else {
            collision_spheres[last].min_z = collision_spheres[last].position.z;
        }
    }
    // Update max_z by propagating max_z from the tips of the branches.
    for collision_sphere_id in (0..collision_spheres.len()).rev() {
        let element: &SupportElement = &move_bounds[collision_spheres[collision_sphere_id].element.0][collision_spheres[collision_sphere_id].element.1];
        if element.parents.is_empty() {
            // Tip
            collision_spheres[collision_sphere_id].max_z = collision_spheres[collision_sphere_id].position.z;
        } else {
            // Below tip
            let offset_above: usize = linear_data_layers[(element.state.layer_idx + 1) as usize];
            for &iparent in &element.parents {
                let parent_z: f32 = collision_spheres[offset_above + iparent as usize].max_z;
                // collision_sphere.max_z = std::min(collision_sphere.max_z, parent_z);
                if parent_z < collision_spheres[collision_sphere_id].max_z {
                    collision_spheres[collision_sphere_id].max_z = parent_z;
                }
            }
        }
    }
    // Update min_z / max_z to limit the search Z span of a given sphere for collision detection.
    for collision_sphere in collision_spheres.iter_mut() {
        let layer_idx: LayerIndex = move_bounds[collision_sphere.element.0][collision_sphere.element.1].state.layer_idx;
        //FIXME limit the collision span by the tree slope.
        let lo: f32 = collision_sphere.position.z - collision_sphere.radius;
        if collision_sphere.min_z < lo {
            collision_sphere.min_z = lo;
        }
        let hi: f32 = collision_sphere.position.z + collision_sphere.radius;
        if hi < collision_sphere.max_z {
            collision_sphere.max_z = hi;
        }
        collision_sphere.layer_begin = std::cmp::min(layer_idx, layer_idx_ceil(slicing_params, config, collision_sphere.min_z as f64)) as u32;
        debug_assert!((collision_sphere.layer_begin as usize) < layer_collision_cache.len());
        collision_sphere.layer_end = std::cmp::min(
            layer_collision_cache.len() as LayerIndex,
            std::cmp::max(layer_idx, layer_idx_floor(slicing_params, config, collision_sphere.max_z as f64)) + 1,
        ) as u32;
    }

    throw_on_cancel();

    const COLLISION_EXTRA_GAP: f64 = 0.1;
    const MAX_NUDGE_COLLISION_AVOIDANCE: f64 = 0.5;
    const MAX_NUDGE_SMOOTHING: f64 = 0.2;
    const NUM_ITER: usize = 100; // 1000;

    // The radius of the element of every sphere, `support_element_radius(config, sphere.element)`.
    let element_radius: Vec<f64> = collision_spheres
        .iter()
        .map(|s| support_element_radius(config, &move_bounds[s.element.0][s.element.1]) as f64)
        .collect();

    // Orca:
    // Collision and Laplacian smoothing run iteratively; keep each candidate reachable from linked upper/lower layers to avoid accumulated drift.
    let limit_candidate_to_linked_layers = |collision_spheres: &[CollisionSphere], collision_sphere_id: usize, mut candidate: (f64, f64)| -> (f64, f64) {
        let constrain_to_anchor = |candidate: (f64, f64), current_pos: (f64, f64), anchor: (f64, f64), allowed_shift: f64| -> (f64, f64) {
            let delta = (candidate.0 - anchor.0, candidate.1 - anchor.1);
            let candidate_dist = norm2(delta);
            let current_dist = norm2((current_pos.0 - anchor.0, current_pos.1 - anchor.1));
            // allowed_shift = std::max(allowed_shift, current_dist);
            let allowed_shift = if allowed_shift < current_dist { current_dist } else { allowed_shift };
            if candidate_dist > allowed_shift && candidate_dist > EPSILON {
                let k = allowed_shift / candidate_dist;
                (anchor.0 + delta.0 * k, anchor.1 + delta.1 * k)
            } else {
                candidate
            }
        };

        let sphere: &CollisionSphere = &collision_spheres[collision_sphere_id];
        let element: &SupportElement = &move_bounds[sphere.element.0][sphere.element.1];
        let layer_idx: LayerIndex = element.state.layer_idx;
        let current_pos: (f64, f64) = (sphere.position.x as f64, sphere.position.y as f64);
        let current_radius: f64 = element_radius[collision_sphere_id];
        let maximum_move_distance_slow: f64 = config.maximum_move_distance_slow as f64;
        let sf = libslic3r::libslic3r::scaling_factor();

        if sphere.element_below_id != -1 && layer_idx > 0 {
            let lower_id: usize = linear_data_layers[(layer_idx - 1) as usize] + sphere.element_below_id as usize;
            if lower_id < collision_spheres.len() {
                let lower: &CollisionSphere = &collision_spheres[lower_id];
                let lower_radius: f64 = element_radius[lower_id];
                // unscaled<double>(std::max(0., lower_radius - current_radius) + maximum_move_distance_slow)
                let d = lower_radius - current_radius;
                let allowed_shift: f64 = ((if 0. < d { d } else { 0. }) + maximum_move_distance_slow) * sf;
                candidate = constrain_to_anchor(candidate, current_pos, (lower.prev_position.x as f64, lower.prev_position.y as f64), allowed_shift);
            }
        }

        let upper_layer_idx: LayerIndex = layer_idx + 1;
        if !element.parents.is_empty() && upper_layer_idx < linear_data_layers.len() as LayerIndex {
            let upper_offset: usize = linear_data_layers[upper_layer_idx as usize];
            for &parent_idx in &element.parents {
                let upper_id: usize = upper_offset + parent_idx as usize;
                if upper_id >= collision_spheres.len() {
                    continue;
                }
                let upper: &CollisionSphere = &collision_spheres[upper_id];
                let upper_radius: f64 = element_radius[upper_id];
                let d = current_radius - upper_radius;
                let allowed_shift: f64 = ((if 0. < d { d } else { 0. }) + maximum_move_distance_slow) * sf;
                candidate = constrain_to_anchor(candidate, current_pos, (upper.prev_position.x as f64, upper.prev_position.y as f64), allowed_shift);
            }
        }

        candidate
    };

    for _iter in 0..NUM_ITER {
        // Back up prev position before Laplacian smoothing.
        for collision_sphere in collision_spheres.iter_mut() {
            collision_sphere.prev_position = collision_sphere.position;
        }
        let mut num_moved: usize = 0;
        for collision_sphere_id in 0..collision_spheres.len() {
            if collision_spheres[collision_sphere_id].locked {
                continue;
            }
            let element: &SupportElement = &move_bounds[collision_spheres[collision_sphere_id].element.0][collision_spheres[collision_sphere_id].element.1];
            let layer_idx: LayerIndex = element.state.layer_idx;
            {
                let collision_sphere = &mut collision_spheres[collision_sphere_id];
                // Calculate collision of multiple 2D layers against a collision sphere.
                collision_sphere.last_collision_depth = -f64::MAX;
                let mut layer_id: u32 = collision_sphere.layer_begin;
                while layer_id != collision_sphere.layer_end {
                    // `(layer_id - collision_sphere.element.state.layer_idx) * slicing_params.layer_height`: the
                    // difference of an `uint32_t` and an `int` is unsigned, it wraps for the layers below the element.
                    let dz: f64 = layer_id.wrapping_sub(layer_idx as u32) as f64 * slicing_params.layer_height;
                    // sqr(collision_sphere.radius) - sqr(dz): the square of the float, then doubles.
                    let r2: f64 = (collision_sphere.radius * collision_sphere.radius) as f64 - dz * dz;
                    if r2 > 0. {
                        let layer_collision_cache_item = &layer_collision_cache[layer_id as usize];
                        if !layer_collision_cache_item.empty() {
                            let mut hit_idx_out: usize = 0;
                            let mut hit_point_out: (f64, f64) = (0., 0.);
                            let dist: f64 = squared_distance_to_indexed_linesf(
                                &layer_collision_cache_item.lines,
                                &layer_collision_cache_item.aabbtree_lines,
                                (collision_sphere.position.x as f64, collision_sphere.position.y as f64),
                                &mut hit_idx_out,
                                &mut hit_point_out,
                                r2,
                            )
                            .sqrt();
                            if dist >= 0. {
                                let collision_depth: f64 = r2.sqrt() - dist;
                                if collision_depth > collision_sphere.last_collision_depth {
                                    collision_sphere.last_collision_depth = collision_depth;
                                    collision_sphere.last_collision =
                                        Vec3f::new(hit_point_out.0 as f32, hit_point_out.1 as f32, layer_z(slicing_params, config, layer_id as usize) as f32);
                                }
                            }
                        }
                    }
                    layer_id = layer_id.wrapping_add(1);
                }
            }
            if collision_spheres[collision_sphere_id].last_collision_depth > 0. {
                let collision_sphere = &collision_spheres[collision_sphere_id];
                // Collision detected to be removed.
                // Nudge the circle center away from the collision.
                if collision_sphere.last_collision_depth > EPSILON {
                    // a little bit of hysteresis to detect end of
                    num_moved += 1;
                }
                // Limit collision-avoidance nudge per iteration.
                let d = collision_sphere.last_collision_depth + COLLISION_EXTRA_GAP;
                let d = if 0. < d { d } else { 0. };
                let nudge_dist: f64 = if MAX_NUDGE_COLLISION_AVOIDANCE < d { MAX_NUDGE_COLLISION_AVOIDANCE } else { d };
                // (to_2d(position) - to_2d(last_collision)).cast<double>().normalized() * nudge_dist
                let n = normalized2((
                    (collision_sphere.position.x - collision_sphere.last_collision.x) as f64,
                    (collision_sphere.position.y - collision_sphere.last_collision.y) as f64,
                ));
                let nudge_vector: (f64, f64) = (n.0 * nudge_dist, n.1 * nudge_dist);
                let mut candidate: (f64, f64) = (
                    collision_sphere.position.x as f64 + nudge_vector.0 * nudge_dist,
                    collision_sphere.position.y as f64 + nudge_vector.1 * nudge_dist,
                );
                candidate = limit_candidate_to_linked_layers(&collision_spheres, collision_sphere_id, candidate);
                let collision_sphere = &mut collision_spheres[collision_sphere_id];
                collision_sphere.position.x = candidate.0 as f32;
                collision_sphere.position.y = candidate.1 as f32;
            }
            // Laplacian smoothing
            let collision_sphere = &collision_spheres[collision_sphere_id];
            let mut avg: (f64, f64) = (0., 0.);
            let offset_above: usize = linear_data_layers[(layer_idx + 1) as usize];
            let mut weight: f64 = 0.;
            for &iparent in &element.parents {
                let w: f64 = collision_sphere.radius as f64;
                let p = &collision_spheres[offset_above + iparent as usize].prev_position;
                avg.0 += w * p.x as f64;
                avg.1 += w * p.y as f64;
                weight += w;
            }
            if collision_sphere.element_below_id != -1 {
                let offset_below: usize = linear_data_layers[(layer_idx - 1) as usize];
                let w: f64 = weight;
                let p = &collision_spheres[offset_below + collision_sphere.element_below_id as usize].prev_position;
                avg.0 += w * p.x as f64;
                avg.1 += w * p.y as f64;
                weight += w;
            }
            avg.0 /= weight;
            avg.1 /= weight;
            const SMOOTHING_FACTOR: f64 = 0.5;
            let old_pos: (f64, f64) = (collision_sphere.position.x as f64, collision_sphere.position.y as f64);
            let new_pos: (f64, f64) =
                ((1. - SMOOTHING_FACTOR) * old_pos.0 + SMOOTHING_FACTOR * avg.0, (1. - SMOOTHING_FACTOR) * old_pos.1 + SMOOTHING_FACTOR * avg.1);
            let shift: (f64, f64) = (new_pos.0 - old_pos.0, new_pos.1 - old_pos.1);
            let nudge_dist_max: f64 = norm2(shift);
            // Limit Laplacian smoothing nudge per iteration.
            let d = if 0. < nudge_dist_max { nudge_dist_max } else { 0. };
            let nudge_dist: f64 = if MAX_NUDGE_SMOOTHING < d { MAX_NUDGE_SMOOTHING } else { d };
            if nudge_dist > 0. {
                let k = nudge_dist / nudge_dist_max;
                let mut candidate: (f64, f64) = (old_pos.0 + shift.0 * k, old_pos.1 + shift.1 * k);
                candidate = limit_candidate_to_linked_layers(&collision_spheres, collision_sphere_id, candidate);
                let collision_sphere = &mut collision_spheres[collision_sphere_id];
                collision_sphere.position.x = candidate.0 as f32;
                collision_sphere.position.y = candidate.1 as f32;
            }

            throw_on_cancel();
        }
        if num_moved == 0 {
            break;
        }
    }

    let sf = libslic3r::libslic3r::scaling_factor() as f32;
    for i in 0..collision_spheres.len() {
        // scaled<coord_t>(to_2d(collision_spheres[i].position)): `(v / SCALING_FACTOR).cast<coord_t>()` of a vector of
        // floats, the factor taken as a float.
        let p = &collision_spheres[i].position;
        let e = elements_with_link_down[i].0;
        move_bounds[e.0][e.1].state.result_on_layer = Point::new((p.x / sf) as Coord, (p.y / sf) as Coord);
    }
}

/// TreeSupport3D.cpp:2918-3031 `static std::pair<float, float> extrude_branch(const std::vector<const SupportElement*>
/// &path, const TreeSupportSettings &config, const SlicingParameters &slicing_params, const
/// std::vector<SupportElements> &move_bounds, bool has_root, indexed_triangle_set &result)`
///
/// Returns Z span of the generated mesh. A root on the bed gets a flat foot, any other bottom and every top a half
/// sphere. `cos(angle)` and `sin(angle)` of the half spheres take a `float` and are one call (`sin_cos_f32`).
pub fn extrude_branch(
    path: &[&SupportElement],
    config: &TreeSupportSettings,
    slicing_params: &SlicingParams,
    has_root: bool,
    result: &mut indexed_triangle_set,
) -> (f32, f32) {
    use std::f64::consts::PI as M_PI;

    let mut nprev: Vec3d = Vec3d::new(0., 0., 0.);
    const EPS: f32 = 0.015;
    // Not initialized in the C++; a bottom half sphere of one step would leave it so.
    let mut prev_strip: (i32, i32) = (0, 0);
    let mut zmin: f32 = 0.;
    let mut zmax: f32 = 0.;

    for ipath in 1..path.len() {
        let prev: &SupportElement = path[ipath - 1];
        let current: &SupportElement = path[ipath];
        let p1: Vec3d = unscaled_to_3d(&prev.state.result_on_layer, layer_z(slicing_params, config, prev.state.layer_idx as usize));
        let p2: Vec3d = unscaled_to_3d(&current.state.result_on_layer, layer_z(slicing_params, config, current.state.layer_idx as usize));
        let v1: Vec3d = eigen::normalized3(&Vec3d::new(p2.x - p1.x, p2.y - p1.y, p2.z - p1.z));
        if ipath == 1 {
            nprev = v1;
            let radius: f32 = unscaled_f32(support_element_radius(config, prev));
            if has_root && prev.state.layer_idx == 0 {
                // Orca #14092: Buildplate roots need a flat foot. A rounded cap can extend far
                // below the bed and make the first layer slice cut unrelated trunk geometry.
                let normal = Vec3f::new(0., 0., 1.);
                let bottom_center = Vec3f::new(p1.x as f32, p1.y as f32, 0.);
                let top_center = Vec3f::new(p1.x as f32, p1.y as f32, p1.z as f32);
                let ifan = result.vertices.len() as i32;
                result.vertices.push(bottom_center);
                let bottom_strip = discretize_circle(&bottom_center, &normal, radius, EPS, &mut result.vertices);
                triangulate_fan(result, false, ifan, bottom_strip.0, bottom_strip.1);
                prev_strip = discretize_circle(&top_center, &normal, radius, EPS, &mut result.vertices);
                triangulate_strip(result, bottom_strip.0, bottom_strip.1, prev_strip.0, prev_strip.1);
                zmin = 0.;
            } else {
                // Extrude the bottom half sphere.
                // `float angle_step = 2. * acos(1. - eps / radius);`: the quotient of the floats, the rest in doubles.
                let mut angle_step: f32 = (2. * (1. - (EPS / radius) as f64).acos()) as f32;
                let nsteps: i32 = (M_PI / (2. * angle_step as f64)).ceil() as i32;
                angle_step = (M_PI / (2. * nsteps as f64)) as f32;
                let ifan = result.vertices.len() as i32;
                let r = radius as f64;
                // (p1 - nprev * radius).cast<float>()
                result.vertices.push(cast3f(&Vec3d::new(p1.x - nprev.x * r, p1.y - nprev.y * r, p1.z - nprev.z * r)));
                zmin = result.vertices[result.vertices.len() - 1].z;
                let mut angle: f32 = angle_step;
                let mut i = 1;
                while i < nsteps {
                    let (s, c) = sin_cos_f32(angle);
                    // (p1 - nprev * radius * cos(angle)).cast<float>()
                    let c = c as f64;
                    let center = Vec3d::new(p1.x - nprev.x * r * c, p1.y - nprev.y * r * c, p1.z - nprev.z * r * c);
                    let strip = discretize_circle(&cast3f(&center), &cast3f(&nprev), radius * s, EPS, &mut result.vertices);
                    if i == 1 {
                        triangulate_fan(result, false, ifan, strip.0, strip.1);
                    } else {
                        triangulate_strip(result, prev_strip.0, prev_strip.1, strip.0, strip.1);
                    }
                    prev_strip = strip;
                    i += 1;
                    angle += angle_step;
                }
            }
        }
        if ipath + 1 == path.len() {
            // End of the tube.
            let ncurrent: Vec3d = v1;
            // Extrude the top half sphere.
            let radius: f32 = unscaled_f32(support_element_radius(config, current));
            let mut angle_step: f32 = (2. * (1. - (EPS / radius) as f64).acos()) as f32;
            let nsteps: i32 = (M_PI / (2. * angle_step as f64)).ceil() as i32;
            angle_step = (M_PI / (2. * nsteps as f64)) as f32;
            let mut angle: f32 = (M_PI / 2.) as f32;
            let r = radius as f64;
            for _ in 0..nsteps {
                let (s, c) = sin_cos_f32(angle);
                // (p2 + ncurrent * radius * cos(angle)).cast<float>()
                let c = c as f64;
                let center = Vec3d::new(p2.x + ncurrent.x * r * c, p2.y + ncurrent.y * r * c, p2.z + ncurrent.z * r * c);
                let strip = discretize_circle(&cast3f(&center), &cast3f(&ncurrent), radius * s, EPS, &mut result.vertices);
                triangulate_strip(result, prev_strip.0, prev_strip.1, strip.0, strip.1);
                prev_strip = strip;
                angle -= angle_step;
            }
            let ifan = result.vertices.len() as i32;
            // (p2 + ncurrent * radius).cast<float>()
            result.vertices.push(cast3f(&Vec3d::new(p2.x + ncurrent.x * r, p2.y + ncurrent.y * r, p2.z + ncurrent.z * r)));
            zmax = result.vertices[result.vertices.len() - 1].z;
            triangulate_fan(result, true, ifan, prev_strip.0, prev_strip.1);
        } else {
            let next: &SupportElement = path[ipath + 1];
            let p3: Vec3d = unscaled_to_3d(&next.state.result_on_layer, layer_z(slicing_params, config, next.state.layer_idx as usize));
            let v2: Vec3d = eigen::normalized3(&Vec3d::new(p3.x - p2.x, p3.y - p2.y, p3.z - p2.z));
            let ncurrent: Vec3d = eigen::normalized3(&Vec3d::new(v1.x + v2.x, v1.y + v2.y, v1.z + v2.z));
            let radius: f32 = unscaled_f32(support_element_radius(config, current));
            let strip = discretize_circle(&cast3f(&p2), &cast3f(&ncurrent), radius, EPS, &mut result.vertices);
            triangulate_strip(result, prev_strip.0, prev_strip.1, strip.0, strip.1);
            prev_strip = strip;
        }
    }

    (zmin, zmax)
}

/// TreeSupport3D.cpp:3666-4078 `void organic_draw_branches(PrintObject &print_object, TreeModelVolumes &volumes, const
/// TreeSupportSettings &config, std::vector<SupportElements> &move_bounds, SupportGeneratorLayersPtr &bottom_contacts,
/// SupportGeneratorLayersPtr &top_contacts, InterfacePlacer &interface_placer, SupportGeneratorLayersPtr
/// &intermediate_layers, SupportGeneratorLayerStorage &layer_storage, std::function<void()> throw_on_cancel)`
///
/// The points of the elements smoothed and nudged off the object, every tree extruded branch by branch into meshes
/// sliced at the middle of the layers, the slices of a tree put together, what rests on the object dropped onto it,
/// then the layers. The C++ takes the trees and the layers through `tbb::parallel_for`; a tree and a layer are written
/// by their own pass only, here they go in their order (which is also the order the layers are allocated in).
#[allow(clippy::too_many_arguments)]
pub fn organic_draw_branches(
    print_object: &pf::PrintObject,
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    move_bounds: &mut [SupportElements],
    // I/O:
    bottom_contacts: &mut SupportGeneratorLayersPtr,
    top_contacts: &mut SupportGeneratorLayersPtr,
    _interface_placer: &mut InterfacePlacer,
    // Output:
    intermediate_layers: &mut SupportGeneratorLayersPtr,
    layer_storage: &mut SupportGeneratorLayerStorage,
    throw_on_cancel: ThrowOnCancel,
) {
    use libslic3r::triangle_mesh_slicer::{slice_mesh_its_identity, MeshSlicingParams, SlicingMode};
    use std::f64::consts::PI as M_PI;

    // All SupportElements are put into a layer independent storage to improve parallelization.
    let (elements_with_link_down, linear_data_layers) = organic_elements_with_link_down(move_bounds);

    throw_on_cancel();

    organic_smooth_branches_avoid_collisions(print_object, volumes, config, move_bounds, &elements_with_link_down, &linear_data_layers, throw_on_cancel);
    stage_dump::pp_support_elements("o3_smooth", move_bounds);

    // Reduce memory footprint. After this point only finalize_interface_and_support_areas() will use volumes and from that only collisions with zero radius will be used.
    volumes.clear_all_but_object_collision();
    let volumes: &TreeModelVolumes = volumes;

    // Unmark all nodes.
    for elements in move_bounds.iter_mut() {
        for element in elements.iter_mut() {
            element.state.marked = false;
        }
    }

    // Traverse all nodes, generate tubes.
    // Traversal stack with nodes and their current parent
    let mut trees: Vec<OrganicTree> = Vec::new();

    let mut layer_idx: usize = 0;
    while layer_idx + 1 < move_bounds.len() {
        for start_idx in 0..move_bounds[layer_idx].len() {
            let start_element: &SupportElement = &move_bounds[layer_idx][start_idx];
            if !start_element.state.marked && !start_element.parents.is_empty() {
                trees.push(OrganicTree::default());
                let last = trees.len() - 1;
                organic_visit_recursive(move_bounds, (layer_idx, start_idx), &mut trees[last]);
            }
        }
        layer_idx += 1;
    }

    let slicing_params = print_object.slicing_parameters().clone();
    let mut mesh_slicing_params = MeshSlicingParams::default();
    mesh_slicing_params.mode = SlicingMode::Positive;

    {
        let move_bounds: &[SupportElements] = move_bounds;
        let mut partial_mesh = indexed_triangle_set::default();
        let mut slice_z: Vec<f32> = Vec::new();
        let mut bottom_contacts: Vec<Polygons> = Vec::new();
        for tree in trees.iter_mut() {
            for branch_idx in 0..tree.branches.len() {
                let branch: &OrganicBranch = &tree.branches[branch_idx];
                let path: Vec<&SupportElement> = branch.path.iter().map(|&(l, i)| &move_bounds[l][i]).collect();
                let path_front: &SupportElement = path[0];
                let path_back: &SupportElement = path[path.len() - 1];
                // Triangulate the tube.
                partial_mesh.vertices.clear();
                partial_mesh.indices.clear();
                let zspan: (f32, f32) = extrude_branch(&path, config, &slicing_params, branch.has_root, &mut partial_mesh);
                let mut layer_begin: LayerIndex = if branch.has_root {
                    path_front.state.layer_idx
                } else {
                    std::cmp::min(path_front.state.layer_idx, layer_idx_ceil(&slicing_params, config, zspan.0 as f64))
                };
                let mut layer_end: LayerIndex = (if branch.has_tip {
                    path_back.state.layer_idx
                } else {
                    std::cmp::max(path_back.state.layer_idx, layer_idx_floor(&slicing_params, config, zspan.1 as f64))
                }) + 1;
                slice_z.clear();
                for layer_idx in layer_begin..layer_end {
                    let print_z: f64 = layer_z(&slicing_params, config, layer_idx as usize);
                    let bottom_z: f64 = if layer_idx > 0 { layer_z(&slicing_params, config, (layer_idx - 1) as usize) } else { 0. };
                    slice_z.push((0.5 * (bottom_z + print_z)) as f32);
                }
                let mut slices: Vec<Polygons> = slice_mesh_its_identity(&partial_mesh, &slice_z, &mesh_slicing_params, &|| throw_on_cancel());
                bottom_contacts.clear();
                //FIXME parallelize?
                for i in 0..slices.len() {
                    slices[i] = diff_clipped(&slices[i], &volumes.get_collision(0, layer_begin + i as LayerIndex, true)); // FIXME parent_uses_min || draw_area.element->state.use_min_xy_dist);
                    slices[i] = cu::intersection(&slices[i], std::slice::from_ref(&volumes.m_bed_area), cu::ApplySafetyOffset::No);
                }
                let mut num_empty: usize = 0;
                if slices[0].is_empty() {
                    // Some of the initial layers are empty.
                    num_empty = slices.iter().position(|s| !s.is_empty()).unwrap_or(slices.len());
                } else if branch.has_root {
                    if path_front.state.to_model_gracious {
                        if config.settings.support_floor_layers > 0 {
                            //FIXME one may just take the whole tree slice as bottom interface.
                            bottom_contacts.push(intersection_clipped(&slices[0], &volumes.get_placeable_areas(0, layer_begin, &|| {})));
                        }
                    } else if layer_begin > 0 {
                        // Drop down areas that do rest non - gracefully on the model to ensure the branch actually rests on something.
                        struct BottomExtraSlice {
                            polygons: Polygons,
                            #[allow(dead_code)]
                            area: f64,
                        }
                        let mut bottom_extra_slices: Vec<BottomExtraSlice> = Vec::new();
                        let mut rest_support: Polygons = Vec::new();
                        let bottom_radius: Coord = support_element_radius(config, path_front);
                        // Don't propagate further than 1.5 * bottom radius.
                        //LayerIndex                      layers_propagate_max = 2 * bottom_radius / config.layer_height;
                        let layers_propagate_max: LayerIndex = (5 * bottom_radius / config.layer_height) as LayerIndex;
                        let layer_bottommost: LayerIndex = if path_front.state.verylost {
                            // If the tree bottom is hanging in the air, bring it down to some surface.
                            0
                        } else {
                            //FIXME the "verylost" branches should stop when crossing another support.
                            std::cmp::max(0, layer_begin - layers_propagate_max)
                        };
                        let branch_radius: f64 = config.branch_radius as f64;
                        let support_area_min_radius: f64 = M_PI * (branch_radius * branch_radius);
                        // std::max(0.2 * M_PI * sqr(double(bottom_radius)), 0.5 * support_area_min_radius)
                        let bottom_radius_f: f64 = bottom_radius as f64;
                        let a: f64 = 0.2 * M_PI * (bottom_radius_f * bottom_radius_f);
                        let b: f64 = 0.5 * support_area_min_radius;
                        let support_area_stop: f64 = if a < b { b } else { a };
                        // Only propagate until the rest area is smaller than this threshold.
                        //double                          support_area_min = 0.1 * support_area_min_radius;
                        let mut layer_idx: LayerIndex = layer_begin - 1;
                        while layer_idx >= layer_bottommost {
                            rest_support = diff_clipped(if rest_support.is_empty() { &slices[0] } else { &rest_support }, &volumes.get_collision(0, layer_idx, false));
                            let rest_support_area: f64 = libslic3r::geometry::area_polygons(&rest_support);
                            if rest_support_area < support_area_stop {
                                // Don't propagate a fraction of the tree contact surface.
                                break;
                            }
                            bottom_extra_slices.push(BottomExtraSlice { polygons: rest_support.clone(), area: rest_support_area });
                            layer_idx -= 1;
                        }
                        // Now remove those bottom slices that are not supported at all.
                        if config.settings.support_floor_layers > 0 {
                            let mut i: i32 = bottom_extra_slices.len() as i32 - 2;
                            while i >= 0 {
                                bottom_contacts
                                    .push(intersection_clipped(&bottom_extra_slices[i as usize].polygons, &volumes.get_placeable_areas(0, layer_begin - i - 1, &|| {})));
                                i -= 1;
                            }
                        }
                        layer_begin -= bottom_extra_slices.len() as LayerIndex;
                        // slices.insert(slices.begin(), bottom_extra_slices.size(), {}); then the extra slices from the
                        // last one to the first.
                        let mut new_slices: Vec<Polygons> = Vec::with_capacity(bottom_extra_slices.len() + slices.len());
                        for src in bottom_extra_slices.into_iter().rev() {
                            new_slices.push(src.polygons);
                        }
                        new_slices.append(&mut slices);
                        slices = new_slices;
                    }
                }

                layer_begin += num_empty as LayerIndex;
                while !slices.is_empty() && slices[slices.len() - 1].is_empty() {
                    slices.pop();
                    layer_end -= 1;
                }
                if layer_begin < layer_end {
                    let new_begin: LayerIndex = if tree.first_layer_id == -1 { layer_begin } else { std::cmp::min(tree.first_layer_id, layer_begin) };
                    let new_end: LayerIndex =
                        if tree.first_layer_id == -1 { layer_end } else { std::cmp::max(tree.first_layer_id + tree.slices.len() as LayerIndex, layer_end) };
                    let new_size: usize = (new_end - new_begin) as usize;
                    if tree.first_layer_id != -1 {
                        // Empty slices in front (the C++ makes a new vector when the capacity does not do).
                        let dif: LayerIndex = tree.first_layer_id - new_begin;
                        if dif > 0 {
                            let mut new_slices: Vec<OrganicSlice> = Vec::with_capacity(new_size);
                            new_slices.resize_with(dif as usize, OrganicSlice::default);
                            new_slices.append(&mut tree.slices);
                            tree.slices = new_slices;
                        }
                    }
                    tree.slices.resize_with(new_size, OrganicSlice::default);
                    layer_begin -= num_empty as LayerIndex;
                    for i in layer_begin..layer_end {
                        let j: usize = (i - layer_begin) as usize;
                        if !slices[j].is_empty() {
                            let src: Polygons = std::mem::take(&mut slices[j]);
                            let dst: &mut OrganicSlice = &mut tree.slices[(i - new_begin) as usize];
                            dst.num_branches += 1;
                            if dst.num_branches > 1 {
                                dst.polygons.extend(src);
                                if j < bottom_contacts.len() {
                                    dst.bottom_contacts.extend(std::mem::take(&mut bottom_contacts[j]));
                                }
                            } else {
                                dst.polygons = src;
                                if j < bottom_contacts.len() {
                                    dst.bottom_contacts = std::mem::take(&mut bottom_contacts[j]);
                                }
                            }
                        }
                    }
                    tree.first_layer_id = new_begin;
                }
            }
        }
    }

    for tree in trees.iter_mut() {
        for slice in tree.slices.iter_mut() {
            if slice.num_branches > 1 {
                slice.polygons = cu::union_(&slice.polygons);
                slice.bottom_contacts = cu::union_(&slice.bottom_contacts);
                slice.num_branches = 1;
            }
        }
        throw_on_cancel();
    }

    let mut num_layers: usize = 0;
    for tree in &trees {
        if tree.first_layer_id >= 0 {
            num_layers = std::cmp::max(num_layers, tree.first_layer_id as usize + tree.slices.len());
        }
    }

    let mut slices: Vec<OrganicSlice> = vec![OrganicSlice::default(); num_layers];
    for tree in trees.iter_mut() {
        if tree.first_layer_id >= 0 {
            for i in tree.first_layer_id..tree.first_layer_id + tree.slices.len() as LayerIndex {
                let src: &mut OrganicSlice = &mut tree.slices[(i - tree.first_layer_id) as usize];
                if !src.polygons.is_empty() {
                    let dst: &mut OrganicSlice = &mut slices[i as usize];
                    dst.num_branches += 1;
                    if dst.num_branches > 1 {
                        dst.polygons.extend(std::mem::take(&mut src.polygons));
                        dst.bottom_contacts.extend(std::mem::take(&mut src.bottom_contacts));
                    } else {
                        dst.polygons = std::mem::take(&mut src.polygons);
                        dst.bottom_contacts = std::mem::take(&mut src.bottom_contacts);
                    }
                }
            }
        }
    }

    for (i, slice) in slices.iter().enumerate() {
        stage_dump::pp_polys("o3_sl", i, &slice.polygons);
    }
    let sf = libslic3r::libslic3r::scaling_factor();
    for layer_idx in 0..std::cmp::min(move_bounds.len(), slices.len()) {
        let slice: &mut OrganicSlice = &mut slices[layer_idx];
        debug_assert!(intermediate_layers[layer_idx] == SUPPORT_GENERATOR_LAYER_PTR_NULL);
        let mut base_layer_polygons: Polygons = if slice.num_branches > 1 { cu::union_(&slice.polygons) } else { std::mem::take(&mut slice.polygons) };
        let mut bottom_contact_polygons: Polygons =
            if slice.num_branches > 1 { cu::union_(&slice.bottom_contacts) } else { std::mem::take(&mut slice.bottom_contacts) };

        if !base_layer_polygons.is_empty() {
            // Most of the time in this function is this union call. Can take 300+ ms when a lot of areas are to be unioned.
            base_layer_polygons = libslic3r::mutable_polygon::smooth_outward_polygons(cu::union_(&base_layer_polygons), config.support_line_width); //FIXME was .smooth(50);
            stage_dump::pp_polys("o3_smo", layer_idx, &base_layer_polygons);
            //smooth_outward(closing(std::move(bottom), closing_distance + minimum_island_radius, closing_distance, SUPPORT_SURFACES_OFFSET_PARAMETERS), smoothing_distance) :
            // simplify a bit, to ensure the output does not contain outrageous amounts of vertices. Should not be necessary, just a precaution.
            // polygons_simplify(base_layer_polygons, std::min(scaled<double>(0.03), double(config.resolution)), polygons_strictly_simple)
            let resolution = config.resolution as f64;
            let scaled_003 = 0.03 / sf;
            let tolerance = if resolution < scaled_003 { resolution } else { scaled_003 };
            base_layer_polygons = polygons_simplify_pin(&base_layer_polygons, tolerance);
            stage_dump::pp_polys("o3_simp", layer_idx, &base_layer_polygons);
        }

        // Subtract top contact layer polygons from support base.
        let top_contact_layer: usize = if top_contacts.is_empty() { SUPPORT_GENERATOR_LAYER_PTR_NULL } else { top_contacts[layer_idx] };
        if top_contact_layer != SUPPORT_GENERATOR_LAYER_PTR_NULL && !layer_storage[top_contact_layer].polygons.is_empty() && !base_layer_polygons.is_empty() {
            base_layer_polygons = cu::diff(&base_layer_polygons, &layer_storage[top_contact_layer].polygons, cu::ApplySafetyOffset::No);
            if !bottom_contact_polygons.is_empty() {
                //FIXME it may be better to clip bottom contacts with top contacts first after they are propagated to produce interface layers.
                bottom_contact_polygons = cu::diff(&bottom_contact_polygons, &layer_storage[top_contact_layer].polygons, cu::ApplySafetyOffset::No);
            }
        }
        if !bottom_contact_polygons.is_empty() {
            base_layer_polygons = cu::diff(&base_layer_polygons, &bottom_contact_polygons, cu::ApplySafetyOffset::No);
            let bottom_contact_layer: usize = layer_allocate(layer_storage, SupporLayerType::SltBottomContact, &slicing_params, config, layer_idx);
            bottom_contacts[layer_idx] = bottom_contact_layer;
            layer_storage[bottom_contact_layer].polygons = bottom_contact_polygons;
        }
        if !base_layer_polygons.is_empty() {
            let base_layer: usize = layer_allocate(layer_storage, SupporLayerType::SltBase, &slicing_params, config, layer_idx);
            intermediate_layers[layer_idx] = base_layer;
            layer_storage[base_layer].polygons = cu::union_(&base_layer_polygons);
        }

        throw_on_cancel();
    }
}
