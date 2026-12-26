//! Support/TreeSupport3D.cpp: the organic tree support. The element, volume and layer types and the functions that do as
//! Bambu Studio's are the shared crate's (`libslic3r::support::tree_support_3d`); the smoothing and the tubes of the
//! branches are the ones of Snapmaker Orca, which has the same code there.

use super::belt_floor_context::BeltFloorContext;
use super::support_common::{
    generate_interface_layers, generate_raft_base, generate_support_toolpaths, support_exclusion_areas_for_layers, trim_support_layers_by_exclusion_volumes, FillFactory,
};
use super::support_parameters::{number_of_support_interface_bottom_layers, SupportParameters};
use super::tree_support::{detect_overhangs, overhang_type};
use super::tree_support_common::{tiny_area_threshold, tree_support_mesh_group_settings, tree_support_settings};
use libslic3r::build_volume::BuildVolume;
use libslic3r::flow::{FlowError, FlowResult};
use libslic3r::geometry::{area_polygons, get_extents_polygons, polygon::remove_small, to_polygons, Point, PointF, Polygon, Polygons};
use libslic3r::libslic3r::{scaling_factor, PointRound, EPSILON};
use libslic3r::normal_utils::indexed_triangle_set;
use libslic3r::print::faithful as pf;
use libslic3r::stage_dump;
use libslic3r::support::support_common::cu::{self, ApplySafetyOffset};
use libslic3r::support::support_common::generate_support_layers;
use libslic3r::support::support_layer::{SupporLayerType, SupportGeneratorLayerStorage, SupportGeneratorLayersPtr};
use libslic3r::support::support_material::material::SupportFloor;
use libslic3r::support::support_parameters::SupportParameters as SharedSupportParameters;
use libslic3r::support::tree_model_volumes::{polygons_simplify_pin, ThrowOnCancel, TreeModelVolumes};
use libslic3r::support::tree_support::{TreeSupport, TreeSupport3DGenerator};
use libslic3r::support::tree_support_3d::{
    create_layer_pathing, create_nodes_from_area, generate_initial_areas, generate_raft_contact, organic_elements_with_link_down, organic_visit_recursive, precalculate_with,
    support_element_radius, InterfacePlacerOutputs, OrganicBranch, OrganicSlice, OrganicTree, SupportElement, SupportElements,
};
use libslic3r::support::tree_support_common::{
    layer_allocate, layer_z, InterfacePlacer, LayerIndex, TreeSupportSettings, SOLUBLE, SUPPORT_GENERATOR_LAYER_PTR_NULL, SUPPORT_TREE_CIRCLE_RESOLUTION,
};
use libslic3r::{Coord, Error, Result};
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::support::tree_support_3d::{extrude_branch, layer_idx_ceil, layer_idx_floor, make_circle, organic_smooth_branches_avoid_collisions, unscale};
use std::f64::consts::PI as M_PI;

/// `scale_(v)`
fn scale_(v: f64) -> f64 {
    v / scaling_factor()
}

/// ClipperUtils.cpp:735-736, 771-772 `clip_clipper_polygons_with_subject_bbox(clip, get_extents(subject).inflated(SCALED_EPSILON))`;
/// `None` when there is no subject.
fn clip_near(subject: &[Polygon], clip: &[Polygon]) -> Option<Polygons> {
    let mut bbox = get_extents_polygons(subject);
    if !bbox.is_defined() {
        return None;
    }
    let eps = scale_(EPSILON).point_round() as Coord;
    bbox.min = Point::new(bbox.min.x - eps, bbox.min.y - eps);
    bbox.max = Point::new(bbox.max.x + eps, bbox.max.y + eps);
    Some(libslic3r::clipper_utils::clip_clipper_polygons_with_subject_bbox_polygons(clip, &bbox))
}

/// `diff_clipped(subject, clip, ApplySafetyOffset::Yes)`
fn diff_clipped_safe(subject: &[Polygon], clip: &[Polygon]) -> Polygons {
    clip_near(subject, clip).map_or_else(Vec::new, |clip| cu::diff(subject, &clip, ApplySafetyOffset::Yes))
}

/// `intersection_clipped(subject, clip, ApplySafetyOffset::Yes)`
fn intersection_clipped_safe(subject: &[Polygon], clip: &[Polygon]) -> Polygons {
    clip_near(subject, clip).map_or_else(Vec::new, |clip| cu::intersection(subject, &clip, ApplySafetyOffset::Yes))
}

/// `remove_undefined_layers` of generate_support_areas()
fn remove_undefined_layers(lists: [&mut SupportGeneratorLayersPtr; 5]) {
    for layers in lists {
        layers.retain(|&ptr| ptr != SUPPORT_GENERATOR_LAYER_PTR_NULL);
    }
}

/// TreeSupport3D.cpp:148-201 `static std::vector<std::pair<TreeSupportSettings, std::vector<size_t>>> group_meshes(const
/// Print &print, const std::vector<size_t> &print_object_ids)`: a group of its own for every object. `print_object` is the
/// one object the caller asks for.
fn group_meshes(print: &pf::Print, print_object: &pf::PrintObject) -> FlowResult<TreeSupportSettings> {
    // Orca: Recompute static mesh-group state for this support generation pass.
    // (`zero_top_z_gap` is OrcaSlicer's name of `soluble`.)
    SOLUBLE.store(print_object.config().float("support_top_z_distance") < EPSILON, std::sync::atomic::Ordering::Relaxed);
    Ok(tree_support_settings(
        &tree_support_mesh_group_settings(print_object, print)?,
        print_object.slicing_parameters(),
        print_object.config().int("support_base_pattern"),
    ))
}

/// TreeSupport3D.cpp:3483-3514: the areas the bed exclusion volumes keep free, by the layers of the tree.
fn exclusion_areas(print: &pf::Print, print_object: &pf::PrintObject, config: &TreeSupportSettings) -> Vec<Polygons> {
    let mut tree_layer_z_ranges: Vec<(f64, f64)> = Vec::with_capacity(config.raft_layers.len() + print_object.layer_count());
    let mut previous_z = 0.;
    for &print_z in &config.raft_layers {
        tree_layer_z_ranges.push((previous_z, print_z));
        previous_z = print_z;
    }
    tree_layer_z_ranges.extend(print_object.layers().iter().map(|layer| (layer.print_z - layer.height, layer.print_z)));
    // A tree is one continuous structure while "current filament" may alternate between base and interface nozzles from
    // layer to layer. Planning against both masks prevents a locally valid layer from forcing a branch through another
    // possible nozzle's exclusion volume.
    let mut exclusion_areas = support_exclusion_areas_for_layers(print_object, print, &tree_layer_z_ranges, false);
    let object_config = print_object.config();
    let tree_uses_interface_material =
        !config.raft_layers.is_empty() || object_config.int("support_interface_top_layers") > 0 || number_of_support_interface_bottom_layers(object_config) > 0;
    if tree_uses_interface_material {
        let interface_exclusion_areas = support_exclusion_areas_for_layers(print_object, print, &tree_layer_z_ranges, true);
        for (areas, interface_areas) in exclusion_areas.iter_mut().zip(interface_exclusion_areas) {
            areas.extend(interface_areas);
            *areas = cu::union_(areas);
        }
    }
    exclusion_areas
}

/// TreeSupport3D.cpp:3449-3738 `static void generate_support_areas(Print &print, TreeSupport* tree_support, const
/// BuildVolume &build_volume, const std::vector<size_t> &print_object_ids, std::function<void()> throw_on_cancel)`.
/// The object is `tree_support.m_object`, the `idx`-th of `tree_support.m_print`.
fn generate_support_areas(tree_support: &mut TreeSupport<'_>, build_volume: &BuildVolume, idx: usize, throw_on_cancel: ThrowOnCancel) -> Result<()> {
    let print: &pf::Print = tree_support.m_print;
    let flow_err = |e: FlowError| Error::Slicing(e.to_string());
    let print_object_ids = [idx];

    // Contains config settings to avoid loading them in every function. This was done to improve readability of the code.
    let config = &group_meshes(print, &*tree_support.m_object).map_err(flow_err)?;
    // Generator for model collision, avoidance and internal guide volumes.
    let exclusion_areas = exclusion_areas(print, &*tree_support.m_object, config);
    let mut volumes =
        TreeModelVolumes::from_print_object(&*tree_support.m_object, print, build_volume, config.maximum_move_distance, config.maximum_move_distance_slow, idx, &exclusion_areas)
            .map_err(Error::Slicing)?;

    // use smart overhang detection
    detect_overhangs(tree_support, false)?;
    let print_object: &pf::PrintObject = &*tree_support.m_object;
    let num_raft_layers = config.raft_layers.len();
    let mut overhangs: Vec<Polygons> = vec![Polygons::new(); print_object.layer_count() + num_raft_layers];
    for (i, layer) in print_object.layers().iter().enumerate() {
        for (expoly, overhang_type) in &layer.loverhangs_with_type {
            let mut polys = to_polygons(std::slice::from_ref(expoly));
            if *overhang_type == overhang_type::SHARP_TAIL {
                polys = cu::offset(&polys, scale_(0.2) as f32, cu::DEFAULT_JOIN_TYPE, cu::DEFAULT_MITER_LIMIT);
            }
            overhangs[i + num_raft_layers].extend(polys);
        }
    }
    // add vertical enforcer points
    let zs: Vec<f32> = libslic3r::layer::zs_from_layers(print_object.layers());
    let base_circle = make_circle(scale_(0.5), SUPPORT_TREE_CIRCLE_RESOLUTION as f64);
    // normal seems useless
    for (pt, _normal) in &tree_support.m_vertical_enforcer_points {
        let layer_nr = zs.partition_point(|&z| z < pt[2]);
        if layer_nr != zs.len() && layer_nr > 0 && layer_nr < print_object.layer_count() {
            let mut circle = base_circle.clone();
            // `circle.translate(to_2d(pt).cast<coord_t>())`
            for p in &mut circle.points {
                p.x += pt[0] as Coord;
                p.y += pt[1] as Coord;
            }
            overhangs[layer_nr + num_raft_layers].push(circle);
        }
    }
    for (i, layer) in overhangs.iter().enumerate() {
        stage_dump::pp_polys("o3_ovh", i, layer);
    }

    // ### Precalculate avoidances, collision etc.
    let mut num_support_layers = precalculate_with(&overhangs, config, &print_object_ids, &mut volumes, throw_on_cancel, &|_object_id| print_object) as usize;
    if stage_dump::pp_enabled() {
        eprintln!("PP o3_nsl L0 n=1 np={num_support_layers} sx=0 sy=0 h=0");
    }
    let has_support = num_support_layers > 0;
    let has_raft = !config.raft_layers.is_empty();
    num_support_layers = num_support_layers.max(config.raft_layers.len());
    if num_support_layers == 0 {
        return Ok(());
    }

    let mut support_params = SupportParameters::new(print_object, print).map_err(flow_err)?;
    support_params.with_sheath = true;
    // Don't override the support density of tree supports, as the support density is used for raft.
    // The trees will have the density zeroed in tree_supports_generate_paths()
    // What the shared crate reads under Bambu Studio's names: the top interfaces are the ones the trees make.
    let shared_params = SharedSupportParameters {
        soluble_interface: support_params.zero_gap_interface_top,
        interface_density: support_params.top_interface_density,
        ..support_params.shared.clone()
    };

    let layers_of = |used: bool| if used { vec![SUPPORT_GENERATOR_LAYER_PTR_NULL; num_support_layers] } else { SupportGeneratorLayersPtr::new() };
    let mut layer_storage = SupportGeneratorLayerStorage::new();
    let mut top_contacts = layers_of(support_params.has_top_contacts || has_raft);
    let mut bottom_contacts = layers_of(support_params.has_bottom_contacts);
    let mut interface_layers = layers_of(support_params.has_interfaces() || has_raft);
    let mut base_interface_layers = layers_of(support_params.has_base_interfaces() || has_raft);
    let mut intermediate_layers = layers_of(true);

    let sp = print_object.slicing_parameters().clone();
    let mut interface_placer = InterfacePlacer::new(&sp, &shared_params, config);

    if has_support {
        // value is the area where support may be placed. As this is calculated in CreateLayerPathing it is saved and reused in draw_areas
        let mut move_bounds: Vec<SupportElements> = vec![Vec::new(); num_support_layers];

        // ### Place tips of the support tree
        let outputs = InterfacePlacerOutputs {
            layer_storage: &mut layer_storage,
            top_contacts: &mut top_contacts,
            top_interfaces: &mut interface_layers,
            top_base_interfaces: &mut base_interface_layers,
        };
        generate_initial_areas(print_object, print, &volumes, config, &overhangs, &mut move_bounds, &mut interface_placer, outputs, &FillFactory, throw_on_cancel)
            .map_err(flow_err)?;
        stage_dump::pp_support_elements("o3_init", &move_bounds);

        // ### Propagate the influence areas downwards. This is an inherently serial operation.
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
            print,
            &mut volumes,
            config,
            &mut move_bounds,
            &mut bottom_contacts,
            &mut interface_placer,
            &mut InterfacePlacerOutputs {
                layer_storage: &mut layer_storage,
                top_contacts: &mut top_contacts,
                top_interfaces: &mut interface_layers,
                top_base_interfaces: &mut base_interface_layers,
            },
            &mut intermediate_layers,
            throw_on_cancel,
        );
        stage_dump::pp_generator_layers("o3_bot", &bottom_contacts, &layer_storage);
        stage_dump::pp_generator_layers("o3_top", &top_contacts, &layer_storage);
        stage_dump::pp_generator_layers("o3_mid", &intermediate_layers, &layer_storage);
        stage_dump::pp_generator_layers("o3_if", &interface_layers, &layer_storage);

        remove_undefined_layers([&mut bottom_contacts, &mut top_contacts, &mut interface_layers, &mut base_interface_layers, &mut intermediate_layers]);

        (interface_layers, base_interface_layers) = generate_interface_layers(
            &support_params,
            &bottom_contacts,
            &top_contacts,
            &mut interface_layers,
            &mut base_interface_layers,
            &intermediate_layers,
            &mut layer_storage,
        );
        stage_dump::pp_generator_layers("o3_if2", &interface_layers, &layer_storage);
        stage_dump::pp_generator_layers("o3_bif2", &base_interface_layers, &layer_storage);
    } else {
        let mut outputs = InterfacePlacerOutputs {
            layer_storage: &mut layer_storage,
            top_contacts: &mut top_contacts,
            top_interfaces: &mut interface_layers,
            top_base_interfaces: &mut base_interface_layers,
        };
        if generate_raft_contact(print_object, config, &mut interface_placer, &mut outputs) < 0 {
            // No raft.
            return Ok(());
        }
        remove_undefined_layers([&mut bottom_contacts, &mut top_contacts, &mut interface_layers, &mut base_interface_layers, &mut intermediate_layers]);
    }

    // Produce the support G-code.
    let raft_layers =
        generate_raft_base(print_object, print, &support_params, &sp, &top_contacts, &interface_layers, &base_interface_layers, &intermediate_layers, &mut layer_storage);
    trim_support_layers_by_exclusion_volumes(
        print_object,
        print,
        [&raft_layers, &bottom_contacts, &top_contacts, &intermediate_layers, &interface_layers, &base_interface_layers],
        &mut layer_storage,
    );
    let object: &mut pf::PrintObject = &mut *tree_support.m_object;
    let layers_sorted = generate_support_layers(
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
    for &layer in layers_sorted.iter().filter(|&&layer| layer != SUPPORT_GENERATOR_LAYER_PTR_NULL) {
        layer_storage[layer].polygons = cu::intersection(&layer_storage[layer].polygons, std::slice::from_ref(&volumes.m_bed_area), ApplySafetyOffset::No);
    }

    // Belt floor: clip all organic support layers against the belt surface, the layers between the branches and the belt too.
    if let Some(belt) = belt_floor_of(object, print) {
        for &layer in layers_sorted.iter().filter(|&&layer| layer != SUPPORT_GENERATOR_LAYER_PTR_NULL) {
            let layer = &mut layer_storage[layer];
            if !layer.polygons.is_empty() {
                layer.polygons = cu::diff(&layer.polygons, &belt.surface_polygon(layer.print_z), ApplySafetyOffset::No);
            }
        }
    }

    print.base.base.set_status(69, "Generating support", 0, -1);
    let object_config = object.config().clone();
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
    )
    .map_err(flow_err)
}

/// TreeSupport3D.cpp:3742-3766 `static void recover_pending_branch_roofs(InterfacePlacer &interface_placer, const
/// std::vector<const SupportElement*> &branch_path, const LayerIndex layer_begin, std::vector<Polygons> &slices)`: the
/// slices below a tip that could not place its roofs become the roofs.
fn recover_pending_branch_roofs(
    interface_placer: &mut InterfacePlacer,
    outputs: &mut InterfacePlacerOutputs,
    branch_path: &[&SupportElement],
    layer_begin: LayerIndex,
    slices: &mut [Polygons],
) {
    if !interface_placer.support_parameters.has_top_contacts {
        return;
    }

    for el in branch_path.iter().rev() {
        if !el.state.has_pending_roof_recovery() {
            break;
        }
        let slice_idx = el.state.layer_idx - layer_begin;
        if slice_idx < 0 || slice_idx >= slices.len() as LayerIndex || slices[slice_idx as usize].is_empty() {
            continue;
        }
        let roof_recovery_dtt = el.state.roof_recovery_dtt as usize;
        if roof_recovery_dtt > interface_placer.support_parameters.num_top_interface_layers {
            continue;
        }

        interface_placer.add_roof(
            std::mem::take(&mut slices[slice_idx as usize]),
            el.state.layer_idx as usize,
            roof_recovery_dtt,
            outputs.layer_storage,
            outputs.top_contacts,
            outputs.top_interfaces,
            outputs.top_base_interfaces,
        );
    }
}

/// The belt under an object in the Z of the organic trees, which do not carry the offset of the layers.
fn belt_floor_of(print_object: &pf::PrintObject, print: &pf::Print) -> Option<BeltFloorContext> {
    BeltFloorContext::new_local(&print_object.slicing_parameters().belt_floor, print.config(), print_object.m_belt_global_z_offset)
}

/// TreeModelVolumes.cpp:148-172 `m_belt_floor`: the belt at the height of every layer, those of a raft first; empty for a flat bed.
fn per_layer_belt_floors(print_object: &pf::PrintObject, print: &pf::Print, config: &TreeSupportSettings) -> Vec<Polygons> {
    let Some(belt) = belt_floor_of(print_object, print) else { return Vec::new() };
    let object_layers = print_object.layers().iter().map(|layer| layer.print_z - print_object.m_belt_global_z_offset);
    config.raft_layers.iter().copied().chain(object_layers).map(|print_z| belt.surface_polygon(print_z)).collect()
}

/// TreeSupport3D.cpp:4037-4060, 4137-4149: what the bottom of a branch rests on, cut from `footprint`. A bottom Z gap that
/// is not zero is not clipped by the placeable areas; `None` then stands for them.
fn bottom_contacts_of(footprint: &[Polygon], volumes: &TreeModelVolumes, config: &TreeSupportSettings, layer_begin: LayerIndex) -> Option<Polygons> {
    if config.support_rests_on_model && config.z_distance_bottom_layers > 0 && layer_begin > 0 {
        return None;
    }
    Some(intersection_clipped_safe(footprint, &volumes.get_placeable_areas(0, layer_begin, &|| {})))
}

/// TreeSupport3D.cpp:4027-4185: the bottom of a branch that starts a tree. `slices` begins at `layer_begin` and gets the
/// slices in front that bring the branch down to what it rests on; the result is the bottom contacts from the new
/// `layer_begin` up.
///
/// `belt_floor` is `m_belt_floor` of the volumes, empty for a flat bed; `num_empty` the count of slices cut off in front.
fn finish_branch_root(
    volumes: &TreeModelVolumes,
    belt_floor: &[Polygons],
    config: &TreeSupportSettings,
    path_front: &SupportElement,
    num_empty: usize,
    layer_begin: &mut LayerIndex,
    slices: &mut Vec<Polygons>,
) -> Vec<Polygons> {
    let tiny_area = tiny_area_threshold();
    let mut bottom_contacts: Vec<Polygons> = Vec::new();
    let has_floor = config.settings.support_floor_layers > 0;
    // ORCA: use the trimmed front slice as the contact reference.
    let slice_front_contact = slices[0].clone();
    // ORCA: ensure bottom contacts exist if clipping removed them.
    let keeps_contact = |layer_begin: LayerIndex| config.support_rests_on_model && layer_begin > 0 && !slice_front_contact.is_empty();

    if path_front.state.to_model_gracious {
        if has_floor {
            // If bottom Z gap is non-zero, keep bottom contacts even when not touching the model.
            let mut contacts = bottom_contacts_of(&slice_front_contact, volumes, config, *layer_begin).unwrap_or_else(|| slice_front_contact.clone());
            remove_small(&mut contacts, tiny_area);
            if contacts.is_empty() && keeps_contact(*layer_begin) {
                contacts = slice_front_contact.clone();
            }
            if !contacts.is_empty() {
                bottom_contacts.push(contacts);
            }
        }
    } else if *layer_begin > 0 && (belt_floor.is_empty() || num_empty == 0) {
        // Drop down areas that do rest non - gracefully on the model to ensure the branch actually rests on something.
        let mut bottom_extra_slices: Vec<Polygons> = Vec::new();
        let mut rest_support: Polygons = Vec::new();
        let bottom_radius = support_element_radius(config, path_front);
        // Don't propagate further than 1.5 * bottom radius.
        let layers_propagate_max = (5 * bottom_radius / config.layer_height) as LayerIndex;
        // The tilted belt is the build surface of a belt printer, so a branch ends on the belt with a thin tip and is never forced down.
        let belt_mode = !belt_floor.is_empty();
        let layer_bottommost = if path_front.state.verylost && !belt_mode {
            // If the tree bottom is hanging in the air, bring it down to some surface.
            0
        } else {
            //FIXME the "verylost" branches should stop when crossing another support.
            (*layer_begin - layers_propagate_max).max(0)
        };
        let sqr = |v: Coord| v as f64 * v as f64;
        let support_area_min_radius = M_PI * sqr(config.branch_radius);
        // Only propagate until the rest area is smaller than this threshold.
        let support_area_stop = (0.2 * M_PI * sqr(bottom_radius)).max(0.5 * support_area_min_radius);
        for layer_idx in (layer_bottommost..*layer_begin).rev() {
            let collision_layer = if layer_idx == *layer_begin - 1 { *layer_begin } else { layer_idx };
            let collision = volumes.get_collision(0, collision_layer, false);
            rest_support = diff_clipped_safe(if rest_support.is_empty() { &slice_front_contact } else { &rest_support }, &collision);
            // The belt is reached only when it removes a part of the footprint of this branch.
            let mut belt_cut = false;
            if let Some(belt) = belt_floor.get(layer_idx as usize) {
                let area_before = area_polygons(&rest_support);
                rest_support = cu::diff(&rest_support, belt, ApplySafetyOffset::No);
                belt_cut = area_polygons(&rest_support) < area_before - tiny_area;
            }
            remove_small(&mut rest_support, tiny_area);
            if area_polygons(&rest_support) < support_area_stop {
                // Don't propagate a fraction of the tree contact surface.
                break;
            }
            bottom_extra_slices.push(rest_support.clone());
            // The last, clipped slice is the contact with the belt.
            if belt_cut {
                break;
            }
        }
        // No solid support-floor pad under the branches on a belt: it would weld them together.
        if !belt_mode && has_floor {
            let mut contacts = match bottom_extra_slices.last() {
                // Use the lowest contact slice as the footprint.
                Some(lowest) => bottom_contacts_of(lowest, volumes, config, *layer_begin)
                    .unwrap_or_else(|| intersection_clipped_safe(lowest, std::slice::from_ref(&volumes.m_bed_area))),
                // Fallback: use the current contact slice when no propagation happened.
                None => bottom_contacts_of(&slice_front_contact, volumes, config, *layer_begin).unwrap_or_else(|| slice_front_contact.clone()),
            };
            remove_small(&mut contacts, tiny_area);
            if !contacts.is_empty() {
                bottom_contacts.push(contacts);
            }
            if bottom_contacts.is_empty() && keeps_contact(*layer_begin) {
                bottom_contacts.push(slice_front_contact.clone());
            }
        }
        *layer_begin -= bottom_extra_slices.len() as LayerIndex;
        slices.splice(0..0, bottom_extra_slices.into_iter().rev());
    }

    // ORCA: retain bottom contacts even when no placeable areas intersect.
    if belt_floor.is_empty()
        && config.support_rests_on_model
        && path_front.state.layer_idx > 0
        && has_floor
        && config.z_distance_bottom_layers > 0
        && bottom_contacts.is_empty()
        && !slice_front_contact.is_empty()
    {
        bottom_contacts.push(slice_front_contact);
    }
    bottom_contacts
}

/// TreeSupport3D.cpp:4212-4229, 4286-4304: what a branch adds to a layer of its tree, or a tree to a layer of the object.
fn add_slice(dst: &mut OrganicSlice, polygons: Polygons, bottom_contacts: Polygons) {
    // ORCA: preserve bottom contacts even if base polygons are empty.
    if polygons.is_empty() && bottom_contacts.is_empty() {
        return;
    }
    dst.num_branches += 1;
    dst.polygons.extend(polygons);
    dst.bottom_contacts.extend(bottom_contacts);
}

/// TreeSupport3D.cpp:3769-4346 `void organic_draw_branches(PrintObject &print_object, TreeModelVolumes &volumes, const
/// TreeSupportSettings &config, std::vector<SupportElements> &move_bounds, SupportGeneratorLayersPtr &bottom_contacts,
/// SupportGeneratorLayersPtr &top_contacts, InterfacePlacer &interface_placer, SupportGeneratorLayersPtr
/// &intermediate_layers, SupportGeneratorLayerStorage &layer_storage, std::function<void()> throw_on_cancel)`. The top
/// contacts and the storage are in `outputs`, with the interface layers the placer of the C++ holds.
///
/// The C++ takes the trees and the layers through `tbb::parallel_for`; here they go in their order, which is also the order
/// the layers are allocated in.
#[allow(clippy::too_many_arguments)]
fn organic_draw_branches(
    print_object: &pf::PrintObject,
    print: &pf::Print,
    volumes: &mut TreeModelVolumes,
    config: &TreeSupportSettings,
    move_bounds: &mut [SupportElements],
    bottom_contacts: &mut SupportGeneratorLayersPtr,
    interface_placer: &mut InterfacePlacer,
    outputs: &mut InterfacePlacerOutputs,
    intermediate_layers: &mut SupportGeneratorLayersPtr,
    throw_on_cancel: ThrowOnCancel,
) {
    use libslic3r::triangle_mesh_slicer::{slice_mesh_its_identity, MeshSlicingParams, SlicingMode};

    // All SupportElements are put into a layer independent storage to improve parallelization.
    let (elements_with_link_down, linear_data_layers) = organic_elements_with_link_down(move_bounds);
    throw_on_cancel();

    organic_smooth_branches_avoid_collisions(print_object, volumes, config, move_bounds, &elements_with_link_down, &linear_data_layers, throw_on_cancel);
    stage_dump::pp_support_elements("o3_smooth", move_bounds);

    // Reduce memory footprint. After this point only finalize_interface_and_support_areas() will use volumes and from that only collisions with zero radius will be used.
    volumes.clear_all_but_object_collision();
    let volumes: &TreeModelVolumes = volumes;

    // Unmark all nodes.
    for element in move_bounds.iter_mut().flatten() {
        element.state.marked = false;
    }

    // Traverse all nodes, generate tubes.
    let mut trees: Vec<OrganicTree> = Vec::new();
    for layer_idx in 0..move_bounds.len().saturating_sub(1) {
        for start_idx in 0..move_bounds[layer_idx].len() {
            let start_element = &move_bounds[layer_idx][start_idx];
            if !start_element.state.marked && !start_element.parents.is_empty() {
                let mut tree = OrganicTree::default();
                organic_visit_recursive(move_bounds, (layer_idx, start_idx), &mut tree);
                trees.push(tree);
            }
        }
    }

    let slicing_params = print_object.slicing_parameters();
    let belt_floor = per_layer_belt_floors(print_object, print, config);
    let mut mesh_slicing_params = MeshSlicingParams::default();
    mesh_slicing_params.mode = SlicingMode::Positive;
    let move_bounds: &[SupportElements] = move_bounds;
    let bed_area = std::slice::from_ref(&volumes.m_bed_area);
    let tiny_area = tiny_area_threshold();
    let mut partial_mesh = indexed_triangle_set::default();
    for tree in &mut trees {
        for branch in std::mem::take(&mut tree.branches) {
            let OrganicBranch { path, has_root, has_tip, .. } = branch;
            let path: Vec<&SupportElement> = path.iter().map(|&(layer, i)| &move_bounds[layer][i]).collect();
            let (path_front, path_back) = (path[0], path[path.len() - 1]);
            // Triangulate the tube.
            partial_mesh.vertices.clear();
            partial_mesh.indices.clear();
            let zspan = extrude_branch(&path, config, slicing_params, has_root, &mut partial_mesh);
            let mut layer_begin = if has_root {
                path_front.state.layer_idx
            } else {
                path_front.state.layer_idx.min(layer_idx_ceil(slicing_params, config, zspan.0 as f64))
            };
            let layer_end = 1 + if has_tip { path_back.state.layer_idx } else { path_back.state.layer_idx.max(layer_idx_floor(slicing_params, config, zspan.1 as f64)) };
            let z_of = |layer_idx: LayerIndex| layer_z(slicing_params, config, layer_idx as usize);
            let slice_z: Vec<f32> = (layer_begin..layer_end)
                .map(|layer_idx| {
                    let bottom_z = if layer_idx > 0 { z_of(layer_idx - 1) } else { 0. };
                    (0.5 * (bottom_z + z_of(layer_idx))) as f32
                })
                .collect();

            let mut slices: Vec<Polygons> = slice_mesh_its_identity(&partial_mesh, &slice_z, &mesh_slicing_params, &|| throw_on_cancel());
            for (i, slice) in slices.iter_mut().enumerate() {
                // ORCA: safety offset when trimming collision/bed to improve robustness.
                *slice = diff_clipped_safe(slice, &volumes.get_collision(0, layer_begin + i as LayerIndex, true)); // FIXME parent_uses_min || draw_area.element->state.use_min_xy_dist);
                *slice = cu::intersection(slice, bed_area, ApplySafetyOffset::Yes);
                // Belt floor: clip branch slices against the belt surface plane.
                if let Some(belt) = belt_floor.get(layer_begin as usize + i) {
                    *slice = cu::diff(slice, belt, ApplySafetyOffset::No);
                }
                // ORCA: trim tiny fragments to reduce degenerate polygon booleans.
                remove_small(slice, tiny_area);
            }

            // ORCA: trim leading empty slices to keep layer indices aligned.
            let Some(num_empty) = slices.iter().position(|s| !s.is_empty()) else { continue };
            slices.drain(..num_empty);
            layer_begin += num_empty as LayerIndex;

            // ORCA: bottom contacts provide the footprint; interface layers are built later.
            let mut branch_bottom_contacts = if has_root { finish_branch_root(volumes, &belt_floor, config, path_front, num_empty, &mut layer_begin, &mut slices) } else { Vec::new() };

            recover_pending_branch_roofs(interface_placer, outputs, &path, layer_begin, &mut slices);

            while slices.last().is_some_and(|slice| slice.is_empty()) {
                slices.pop();
            }

            // ORCA: recompute layer_end after trimming trailing empty slices.
            let layer_end = layer_begin + slices.len() as LayerIndex;
            if layer_begin < layer_end {
                let (new_begin, new_end) = if tree.first_layer_id == -1 {
                    (layer_begin, layer_end)
                } else {
                    (tree.first_layer_id.min(layer_begin), layer_end.max(tree.first_layer_id + tree.slices.len() as LayerIndex))
                };
                if tree.first_layer_id > new_begin {
                    tree.slices.splice(0..0, std::iter::repeat_with(OrganicSlice::default).take((tree.first_layer_id - new_begin) as usize));
                }
                tree.slices.resize_with((new_end - new_begin) as usize, OrganicSlice::default);
                for (j, slice) in slices.into_iter().enumerate() {
                    let contacts = branch_bottom_contacts.get_mut(j).map(std::mem::take).unwrap_or_default();
                    add_slice(&mut tree.slices[(layer_begin - new_begin) as usize + j], slice, contacts);
                }
                tree.first_layer_id = new_begin;
            }
        }
    }

    // ORCA: avoid union_ on empty containers.
    let union_of = |polygons: Polygons| if polygons.is_empty() { polygons } else { cu::union_(&polygons) };
    for slice in trees.iter_mut().flat_map(|tree| &mut tree.slices).filter(|slice| slice.num_branches > 1) {
        slice.polygons = union_of(std::mem::take(&mut slice.polygons));
        slice.bottom_contacts = union_of(std::mem::take(&mut slice.bottom_contacts));
        slice.num_branches = 1;
    }
    throw_on_cancel();

    let num_layers = trees.iter().filter(|tree| tree.first_layer_id >= 0).map(|tree| tree.first_layer_id as usize + tree.slices.len()).max().unwrap_or(0);
    let mut slices: Vec<OrganicSlice> = vec![OrganicSlice::default(); num_layers];
    for tree in trees.into_iter().filter(|tree| tree.first_layer_id >= 0) {
        for (dst, src) in slices[tree.first_layer_id as usize..].iter_mut().zip(tree.slices) {
            add_slice(dst, src.polygons, src.bottom_contacts);
        }
    }

    for (i, slice) in slices.iter().enumerate() {
        stage_dump::pp_polys("o3_sl", i, &slice.polygons);
    }
    let resolution = scale_(0.03).min(config.resolution as f64);
    for (layer_idx, slice) in slices.into_iter().enumerate().take(move_bounds.len()) {
        debug_assert!(intermediate_layers[layer_idx] == SUPPORT_GENERATOR_LAYER_PTR_NULL);
        let united = |polygons: Polygons| if slice.num_branches > 1 { union_of(polygons) } else { polygons };
        let mut base_layer_polygons = united(slice.polygons);
        let mut bottom_contact_polygons = united(slice.bottom_contacts);

        if !base_layer_polygons.is_empty() {
            // Most of the time in this function is this union call. Can take 300+ ms when a lot of areas are to be unioned.
            base_layer_polygons = libslic3r::mutable_polygon::smooth_outward_polygons(cu::union_(&base_layer_polygons), config.support_line_width); //FIXME was .smooth(50);
            stage_dump::pp_polys("o3_smo", layer_idx, &base_layer_polygons);
            // simplify a bit, to ensure the output does not contain outrageous amounts of vertices. Should not be necessary, just a precaution.
            base_layer_polygons = polygons_simplify_pin(&base_layer_polygons, resolution);
            stage_dump::pp_polys("o3_simp", layer_idx, &base_layer_polygons);
        }

        // Subtract top contact layer polygons from support base.
        let top_contact_layer = outputs.top_contacts.get(layer_idx).copied().unwrap_or(SUPPORT_GENERATOR_LAYER_PTR_NULL);
        if top_contact_layer != SUPPORT_GENERATOR_LAYER_PTR_NULL && !base_layer_polygons.is_empty() {
            let top_contact_polygons = &outputs.layer_storage[top_contact_layer].polygons;
            if !top_contact_polygons.is_empty() {
                base_layer_polygons = cu::diff(&base_layer_polygons, top_contact_polygons, ApplySafetyOffset::No);
                if !bottom_contact_polygons.is_empty() {
                    //FIXME it may be better to clip bottom contacts with top contacts first after they are propagated to produce interface layers.
                    bottom_contact_polygons = cu::diff(&bottom_contact_polygons, top_contact_polygons, ApplySafetyOffset::No);
                }
            }
        }
        if !bottom_contact_polygons.is_empty() {
            base_layer_polygons = cu::diff(&base_layer_polygons, &bottom_contact_polygons, ApplySafetyOffset::No);
            let bottom_contact_layer = layer_allocate(outputs.layer_storage, SupporLayerType::SltBottomContact, slicing_params, config, layer_idx);
            bottom_contacts[layer_idx] = bottom_contact_layer;
            outputs.layer_storage[bottom_contact_layer].polygons = bottom_contact_polygons;
        }
        if !base_layer_polygons.is_empty() {
            let base_layer = layer_allocate(outputs.layer_storage, SupporLayerType::SltBase, slicing_params, config, layer_idx);
            intermediate_layers[layer_idx] = base_layer;
            outputs.layer_storage[base_layer].polygons = cu::union_(&base_layer_polygons);
        }

        throw_on_cancel();
    }
}

/// `void generate_tree_support_3D(PrintObject &print_object, TreeSupport* tree_support, std::function<void()>
/// throw_on_cancel)` (TreeSupport3D.cpp:4350-4367), for the organic style of `TreeSupport::generate()`.
pub struct OrganicTreeSupport3D<'f> {
    /// The place of the object among the print's objects.
    pub idx: usize,
    pub throw_on_cancel: ThrowOnCancel<'f>,
}

impl TreeSupport3DGenerator for OrganicTreeSupport3D<'_> {
    fn generate_tree_support_3d(&self, tree_support: &mut TreeSupport<'_>) -> Result<()> {
        let bedptsf: Vec<PointF> = tree_support.m_machine_border.contour.points.iter().map(unscale).collect();
        let build_volume = BuildVolume::new_from_config(bedptsf, tree_support.m_print_config.float("printable_height"), Vec::new(), Vec::new());
        generate_support_areas(tree_support, &build_volume, self.idx, self.throw_on_cancel)
    }
}
