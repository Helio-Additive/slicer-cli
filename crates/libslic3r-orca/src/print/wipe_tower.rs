//! The prime tower of the print: the step `psWipeTower` of `Print::process()` (Print.cpp:3645-3679) and what reads
//! `m_wipe_tower_data` of it.

use super::applied::wipe_tower_certain_before_slicing;
use super::compacted_tower::validate_compacted_wipe_tower_clearance;
use super::fake_wipe_tower::FakeWipeTower;
use super::validate::{applied_print, validate_wipe_tower_layering};
use super::{object_config, region_config, Print, Thrown};
use crate::belt_brim::make_belt_brims;
use crate::belt_purge::{align_belt_purge_layers, plan_belt_purge, plans_belt_purge};
use crate::g_code::{chain_print_object_instances, sort_object_instances_by_model_order};
use crate::gcode::tool_ordering::{
    build_sequential_group_result, collect_sorted_used_filaments, flush_volumes_rows, get_flush_volumes_matrix, get_recommended_filament_maps, ToolOrdering, NO_EXTRUDER,
};
use crate::clipper_utils::{diff, intersection, offset, union_};
use crate::extruder::cpp_max;
use crate::gcode::wipe_tower::{wipe_tower_sparse_layers_skipped, ToolChangeResult, WipeTower as WipeTower1, WipeTowerSetup};
use crate::gcode::wipe_tower2::WipeTower2;
use crate::print_config::bed_exclude::get_bed_excluded_area;
use crate::print_object::detect_extruder_geometric_unprintables;
use crate::print_config::enums::{FilamentMapMode, NozzleVolumeType, WipeTowerType, WipeTowerWallType};
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::config::{ConfigBase, ConfigEnum, ConfigOptionPointsGroups};
use libslic3r::extrusion_entity::ExtrusionPath;
use libslic3r::filament_group_utils::update_used_filament_values;
use libslic3r::filament_mixer::{expand_mixed_filaments, has_any_mixed_filament};
use libslic3r::gcode::wipe_tower::WipeTower;
use libslic3r::geometry::{deg2rad, Point, Polygon, Polyline, Vec2d};
use libslic3r::libslic3r::{sort_remove_duplicates, EPSILON};
use libslic3r::multi_nozzle_utils::{LayeredNozzleGroupResult, NozzleStatusRecorder, UnorderedMapInt};
use libslic3r::print::BrimFilaments;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::{PrimeVolumeMode, PrintSequence};
use libslic3r::print_object::PrintObject;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::gcode::wipe_tower::Vec2f;
use libslic3r_snapmaker::gcode::wipe_tower2::plan::get_wipe_tower_cone_base;
use libslic3r_snapmaker::libslic3r::{scale_, scaled_coord_of_float};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

/// Print.hpp:724-777 `struct WipeTowerData`
pub struct WipeTowerData {
    /// Following section will be consumed by the GCodeGenerator.
    /// Cache of tool changes per print layer.
    pub priming: Vec<ToolChangeResult>,
    pub tool_changes: Vec<Vec<ToolChangeResult>>,
    pub final_purge: Option<ToolChangeResult>,
    /// Filament used by each extruder for the tower, in millimetres.
    pub used_filament: Vec<f32>,
    pub number_of_toolchanges: i32,

    /// Depth of the wipe tower to pass to GLCanvas3D for exact bounding box:
    pub depth: f32,
    pub width: f32,
    pub z_and_depth_pairs: Vec<(f32, f32)>,
    pub brim_width: f32,
    pub height: f32,
    pub bbx: BoundingBoxf,
    pub rib_offset: Vec2f,
}

impl Default for WipeTowerData {
    /// Print.hpp:752-765 `void clear()`
    fn default() -> Self {
        WipeTowerData {
            priming: Vec::new(),
            tool_changes: Vec::new(),
            final_purge: None,
            used_filament: Vec::new(),
            number_of_toolchanges: -1,
            depth: 0.,
            width: 0.,
            z_and_depth_pairs: Vec::new(),
            brim_width: 0.,
            height: 0.,
            bbx: BoundingBoxf::new(),
            rib_offset: Vec2f::new(0., 0.),
        }
    }
}

/// What the step `psWipeTower` leaves in the print: `m_wipe_tower_data` and `m_tool_ordering`, which the tower's data
/// has a reference to in the C++.
#[derive(Default)]
pub struct WipeTowerStep {
    pub wipe_tower_data: WipeTowerData,
    /// Tool ordering of a non-sequential print has to be known to calculate the wipe tower.
    /// Cache it here, so it does not need to be recalculated during the G-code generation.
    pub tool_ordering: ToolOrdering,
    /// What `ToolOrdering::sort_and_build_data` wrote into the print.
    pub(crate) configs: Option<ConfigsAfterWipeTower>,
    /// What `psSkirtBrim` works out of a print by object before it makes the brim.
    pub(crate) sequential: Option<SequentialOrderings>,
}

/// The tool orderings that the step `psSkirtBrim` makes of the objects of a print by object (Print.cpp:3753-3889).
pub(crate) struct SequentialOrderings {
    /// `print_object_instances_ordering`: the place of the object of each instance.
    objects_by_model_order: Vec<usize>,
    /// `Print::m_slice_used_filaments_first_layer` and `Print::m_slice_used_filaments`
    pub first_layer_used_filaments: Vec<u32>,
    pub used_filaments: Vec<u32>,
    /// `Print::m_slice_used_mixed_filaments`
    pub used_mixed_filaments: Vec<u32>,
    /// `printExtruders`
    print_extruders: Vec<u32>,
    /// `object->object_first_layer_wall_extruders.front()` of each object
    first_layer_wall_extruder: Vec<Option<u32>>,
    /// `seq_mixed_resolution` of each object
    mixed_resolution: Vec<BTreeMap<u32, u32>>,
    /// `Print::m_sequential_dynamic_orderings`: with the filament selector, the plan of each object by its index.
    pub dynamic_orderings: BTreeMap<usize, ToolOrdering>,
}

/// The members of the print that `Print::update_filament_maps_to_config` (Print.cpp:4712-4810) and
/// `Print::set_nozzle_group_result` (5093-5098) write during the step.
pub(crate) struct ConfigsAfterWipeTower {
    pub m_config: DynamicPrintConfig,
    pub m_full_print_config: DynamicPrintConfig,
    pub m_ori_full_print_config: DynamicPrintConfig,
    pub m_filament_overrides: DynamicPrintConfig,
    pub m_layered_nozzle_group_result: Option<Arc<LayeredNozzleGroupResult>>,
    pub m_has_auto_filament_map_result: bool,
    pub m_geometric_unprintable_filaments: Vec<BTreeSet<i32>>,
}

/// A layer that has the tower and neither an object nor a support, nor a support layer at its height.
struct TowerLayer {
    height: f64,
    print_z: f64,
    slice_z: f64,
}

/// What `_make_wipe_tower` changes of the print besides `m_wipe_tower_data`.
#[derive(Default)]
struct MadeTower {
    /// Layers to insert into the support layers of the first object, from the bottom up.
    tower_layers: Vec<TowerLayer>,
    /// `m_fake_wipe_tower.outer_wall`, which only a tower of type 1 has.
    outer_wall: Option<Vec<(f32, Vec<Polyline>)>>,
    /// The paths of `m_fake_wipe_tower` for a tower of type 2.
    fake_paths: Option<Vec<Vec<ExtrusionPath>>>,
    brim_filaments: Option<BrimFilaments>,
}

/// Print.cpp:3645-3679, the step `psWipeTower` of `Print::process()`
pub fn process_wipe_tower(live: &mut libslic3r::print::Print) -> libslic3r::Result<()> {
    let belt_purge = plans_belt_purge(live);
    if live.config().engine_options.get().boolean("belt_printer") {
        make_brims_of_belt(live).map_err(libslic3r::Error::Slicing)?;
    }
    if belt_purge {
        align_belt_purge_layers(live);
    }
    let (mut step, made) = make_step(live)?;
    if belt_purge {
        plan_belt_purge(live, &mut step).map_err(libslic3r::Error::Slicing)?;
    }

    if let Some(object) = live.objects_mut().first_mut() {
        // Print.cpp:5356-5379
        let mut place = 0;
        for layer in made.tower_layers {
            place += object.support_layers[place..].iter().take_while(|below| below.print_z + EPSILON < layer.print_z).count();
            let Some(beside) = object.support_layers.first().or(object.layers.first()) else { break };
            //FIXME the support layer ID is set to -1, as Vojtech hopes it is not being used anyway.
            let support_layer = beside.empty_layer_of_object(usize::MAX, layer.height, layer.print_z, layer.slice_z);
            object.support_layers.insert(place, support_layer);
            place += 1;
        }
    }

    // `m_fake_wipe_tower`: the brim and the conflict check take its outer wall at the tower's place. The rib offset is that of a
    // tower of type 1, since a tower of type 2 has no outer wall.
    live.wipe_tower_rib_offset = step.wipe_tower_data.rib_offset;
    live.fake_wipe_tower_outer_wall = made.outer_wall;
    live.fake_wipe_tower_paths = made.fake_paths;
    live.brim_filaments = made.brim_filaments;
    live.engine_wipe_tower = Some(Arc::new(step));
    Ok(())
}

/// Print.cpp:3614-3617: the brims keep clear of the layers and supports of every object, which are all made now.
fn make_brims_of_belt(live: &mut libslic3r::print::Print) -> Result<(), String> {
    let brims = make_belt_brims(&Print::view(live, live.extruders_model().ok_or("the print has no model")?)?)?;
    for (object, brim) in live.objects_mut().iter_mut().zip(brims) {
        object.engine_brim = brim.map(|brim| brim as _);
    }
    Ok(())
}

fn make_step(live: &libslic3r::print::Print) -> Result<(WipeTowerStep, MadeTower), Thrown> {
    let model = live.extruders_model().ok_or("the print has no model")?;
    let mut print = Print::view(live, model)?;
    let mut step = WipeTowerStep::default();
    let mut made = MadeTower::default();
    // Print.cpp:3679-3690 `set_geometric_unprintable_filaments`: what the grouping of filaments on several nozzles reads.
    let mut geometric_unprintables = vec![BTreeSet::new(); print.config().floats("nozzle_diameter").len()];
    for object_idx in 0..print.objects().len() {
        for (all, of_object) in geometric_unprintables.iter_mut().zip(detect_extruder_geometric_unprintables(&print, object_idx)?) {
            all.extend(of_object);
        }
    }
    print.m_geometric_unprintable_filaments = geometric_unprintables;
    // A belt printer has no wipe tower; its purge tower (`belt_purge.rs`) starts from the tool ordering of a print without one.
    if print.has_wipe_tower() {
        print._make_wipe_tower(live, &mut step, &mut made)?;
    } else if print.config().int("print_sequence") != PrintSequence::ByObject.to_int() {
        // Initialize the tool ordering, so it could be used by the G-code preview slider for planning tool changes and
        // filament switches.
        step.tool_ordering = ToolOrdering::new(&print, NO_EXTRUDER, false);
        step.tool_ordering.sort_and_build_data(&mut print, NO_EXTRUDER, false)?;
        if step.tool_ordering.empty() || step.tool_ordering.last_extruder() == NO_EXTRUDER {
            return Err(Thrown::Slicing("The print is empty. The model is not printable with current print settings.".to_string()));
        }
    }
    if print.is_by_object() {
        live.tell_skirt_brim();
        step.sequential = Some(sequential_orderings(&mut print)?);
    }
    made.brim_filaments = Some(brim_filaments(&print, &step.tool_ordering, step.sequential.as_ref()));
    step.configs = Some(print.configs_after_wipe_tower());
    Ok((step, made))
}

/// `layers_to_print.front().first` of `GCode::collect_layers_to_print(*this)`
fn first_print_z(print: &Print<'_>) -> f64 {
    let first_layer = |object: &PrintObject| object.layers.first().into_iter().chain(object.support_layers.first()).map(|layer| layer.print_z).min_by(f64::total_cmp);
    print.objects().iter().filter_map(first_layer).min_by(f64::total_cmp).unwrap_or_default()
}

/// Print.cpp:3753-3889, the part of the step `psSkirtBrim` for a print by object. It writes the maps of the filaments and
/// the group of the nozzles into the print.
fn sequential_orderings(print: &mut Print<'_>) -> Result<SequentialOrderings, String> {
    // Order object instances for sequential print.
    let objects_by_model_order: Vec<usize> = sort_object_instances_by_model_order(print).iter().map(|instance| instance.object_idx).collect();
    // A mixed slot is virtual; only its components reach a nozzle. These per-object orderings
    // are unsorted (no resolve_mixed_filaments), so expand the slots here for the grouping, the
    // unprintable sets and the slice-used lists. Because the expansion happens here rather than
    // on the sorted orderings, the first-layer used set lists every component of a mixed slot,
    // not just the one layer 0 resolves to. No-op without mixed filaments.
    let is_mixed = print.config().booleans("filament_is_mixed").to_vec();
    let comp_strs = print.config().strings("filament_mixed_components").to_vec();
    let has_mixed = has_any_mixed_filament(&is_mixed);
    let mut first_layer_used_filaments: Vec<u32> = Vec::new();
    let mut all_filaments: Vec<Vec<u32>> = Vec::new();
    for &object_idx in &objects_by_model_order {
        let tool_ordering = ToolOrdering::new_for_object(print, object_idx, NO_EXTRUDER, false);
        for (idx, layer_tools) in tool_ordering.layer_tools().iter().enumerate() {
            let mut layer_filament = layer_tools.extruders.clone();
            if has_mixed {
                layer_filament = expand_mixed_filaments(&layer_filament, &is_mixed, &comp_strs);
            }
            if idx == 0 {
                first_layer_used_filaments.extend_from_slice(&layer_filament);
            }
            all_filaments.push(layer_filament);
        }
    }
    sort_remove_duplicates(&mut first_layer_used_filaments);
    let used_filaments = collect_sorted_used_filaments(&all_filaments);

    let unprintables = print.unprintables(&used_filaments)?;
    // Selector (per-layer regroup) prints skip the static grouping: their print-wide result
    // is stitched from the per-object plans after the ordering loop below.
    let dynamic_reorder = print.is_dynamic_group_reorder();
    if !dynamic_reorder {
        let map_mode = print.get_filament_map_mode();
        // Grouping returns a nozzle-aware result; the 1-based extruder map for the by-object
        // path is derived from it. It is computed in every static map mode (in manual modes it
        // mirrors the user's assignment) and published print-wide.
        let grouping_result = get_recommended_filament_maps(&all_filaments, print, map_mode, &unprintables, &UnorderedMapInt::new())?;
        print.set_nozzle_group_result(Arc::new(grouping_result.clone()));
        // Orca: the sequential write-back stays gated to auto modes.
        if map_mode < FilamentMapMode::FmmManual.to_int() {
            let derived_maps = grouping_result.get_extruder_map(false, -1);
            if !derived_maps.is_empty() {
                // Write the maps back: used filaments adopt the engine's extruder/nozzle
                // choice, unused ones keep their config assignment.
                // Orca: the config maps are the merge base; fall back to a synthesized base
                // when no producer sized them to the filament count.
                let mut base_filament_map = print.get_filament_maps();
                if base_filament_map.len() != derived_maps.len() {
                    base_filament_map = vec![1; derived_maps.len()];
                }
                let mut base_volume_map = print.get_filament_volume_maps();
                if base_volume_map.len() != derived_maps.len() {
                    base_volume_map = vec![NozzleVolumeType::NvtStandard.to_int(); derived_maps.len()];
                }
                print.update_filament_maps_to_config(
                    update_used_filament_values(&base_filament_map, &derived_maps, &used_filaments).map_err(|e| e.to_string())?,
                    update_used_filament_values(&base_volume_map, &grouping_result.get_volume_map(-1), &used_filaments).map_err(|e| e.to_string())?,
                    grouping_result.get_nozzle_map(-1),
                )?;
            }
        }
    }

    let first_print_z = first_print_z(print);
    let mut print_extruders = Vec::new();
    let mut first_layer_wall_extruder = vec![None; print.objects().len()];
    let mut mixed_resolution = vec![BTreeMap::new(); print.objects().len()];
    let mut used_mixed_filaments: Vec<u32> = Vec::new();
    let mut initial_extruder_id = NO_EXTRUDER;
    let mut dynamic_orderings: BTreeMap<usize, ToolOrdering> = BTreeMap::new();
    let mut prev_planned_object = None;
    let mut seq_last_extruder = NO_EXTRUDER;
    let mut nozzle_status = NozzleStatusRecorder::default();
    let mut nozzle_map_per_layer: Vec<Vec<i32>> = Vec::new();
    let mut stitched_layer_filaments: Vec<Vec<u32>> = Vec::new();
    for &object_idx in &objects_by_model_order {
        let made;
        let tool_ordering = if dynamic_reorder {
            if prev_planned_object != Some(object_idx) {
                // Plan each unique object once, threading the physical nozzle occupancy and
                // the previous object's last filament into the next plan; repeated instances
                // of an object reuse the plan, mirroring the export loop's reuse.
                let mut ordering = ToolOrdering::new_for_object(print, object_idx, seq_last_extruder, false);
                first_layer_wall_extruder[object_idx] = ordering.object_first_layer_wall_extruders(object_idx).first().copied();
                ordering.set_nozzle_status(&nozzle_status);
                ordering.sort_and_build_data_of_object(print, object_idx, seq_last_extruder, false)?;
                nozzle_status = ordering.get_nozzle_status().clone();
                if ordering.last_extruder() != NO_EXTRUDER {
                    seq_last_extruder = ordering.last_extruder();
                }
                nozzle_map_per_layer.extend_from_slice(ordering.get_layered_nozzle_group_result().get_layer_filament_nozzle_maps());
                // Orca: the stitch input comes from the same orderings that produced the
                // per-layer maps. layer_tools() of a sorted
                // ordering already carries the planned per-layer filament order.
                stitched_layer_filaments.extend(ordering.layer_tools().iter().map(|layer_tools| layer_tools.extruders.clone()));
                dynamic_orderings.insert(object_idx, ordering);
                prev_planned_object = Some(object_idx);
            }
            &dynamic_orderings[&object_idx]
        } else {
            let mut ordering = ToolOrdering::new_for_object(print, object_idx, initial_extruder_id, false);
            first_layer_wall_extruder[object_idx] = ordering.object_first_layer_wall_extruders(object_idx).first().copied();
            ordering.sort_and_build_data_of_object(print, object_idx, initial_extruder_id, false)?;
            if let Some(first) = ordering.layer_tools().first() {
                mixed_resolution[object_idx] = first.mixed_filament_resolution.clone();
            }
            made = ordering;
            &made
        };
        // Only sorted orderings have run resolve_mixed_filaments, so only they know which
        // mixed slots actually print.
        used_mixed_filaments.extend_from_slice(tool_ordering.used_mixed_filaments());
        initial_extruder_id = tool_ordering.first_extruder();
        if initial_extruder_id != NO_EXTRUDER {
            print_extruders.extend_from_slice(&tool_ordering.tools_for_layer(first_print_z).extruders);
        }
    }
    sort_remove_duplicates(&mut used_mixed_filaments);
    if dynamic_reorder && print.objects().len() > 1 {
        // Stitch the per-object plans into one print-wide selector result. A single-object
        // sequential print publishes (and writes back) from its own ordering instead: the
        // per-object publish gate treats one object as not sequential.
        let stitched = build_sequential_group_result(print, nozzle_map_per_layer, &stitched_layer_filaments, &used_filaments, &unprintables)?;
        print.set_nozzle_group_result(Arc::new(stitched.clone()));
        print.update_to_config_by_nozzle_group_result(&stitched)?;
    }
    Ok(SequentialOrderings {
        objects_by_model_order,
        first_layer_used_filaments,
        used_filaments,
        used_mixed_filaments,
        print_extruders,
        first_layer_wall_extruder,
        mixed_resolution,
        dynamic_orderings,
    })
}

/// The step `psSkirtBrim` of `Print::process()` before it makes the brim (Print.cpp:3890-3937): `objPrintVec`, with the
/// place of each object in the print, and `printExtruders`.
fn brim_filaments(print: &Print<'_>, tool_ordering: &ToolOrdering, sequential: Option<&SequentialOrderings>) -> BrimFilaments {
    let objects = print.objects();
    let print_extruders;
    // `object->object_first_layer_wall_extruders.front()`
    let first_layer_wall_extruder: Vec<Option<u32>>;
    let print_object_instances_ordering: Vec<usize>;
    if let Some(sequential) = sequential {
        print_object_instances_ordering = sequential.objects_by_model_order.clone();
        print_extruders = sequential.print_extruders.clone();
        first_layer_wall_extruder = sequential.first_layer_wall_extruder.clone();
    } else {
        print_object_instances_ordering = chain_print_object_instances(print.instances(), None).iter().map(|instance| instance.object_idx).collect();
        print_extruders = tool_ordering.tools_for_layer(first_print_z(print)).extruders.clone();
        first_layer_wall_extruder = (0..objects.len()).map(|object_idx| tool_ordering.object_first_layer_wall_extruders(object_idx).first().copied()).collect();
    }

    // Print.cpp:2381-2402 `getObjectExtruderMap(const Print& print)`
    let object_extruder = |object_idx: usize| {
        first_layer_wall_extruder[object_idx].unwrap_or_else(|| {
            let regions = objects[object_idx].layers.first().map_or(&[][..], |layer| layer.regions());
            let wall_filaments = regions.iter().filter(|layerm| layerm.has_extrusions()).map(|layerm| region_config(layerm.region()).int("outer_wall_filament_id") as u32);
            wall_filaments.fold(print.config().floats("filament_diameter").len() as u32, u32::min)
        })
    };
    // Print.cpp:3904-3927. Resolve mixed filament virtual slots to physical components so brim
    // extruder matching works correctly (mixed slot IDs are not present
    // in printExtruders after ToolOrdering::resolve_mixed_filaments).
    let physical = |object_idx: usize, ext_1based: u32| {
        let resolution = match sequential {
            Some(sequential) => Some(&sequential.mixed_resolution[object_idx]),
            None => tool_ordering.layer_tools().first().map(|first_lt| &first_lt.mixed_filament_resolution),
        };
        match resolution.and_then(|resolution| resolution.get(&ext_1based.wrapping_sub(1))) {
            Some(component) if ext_1based != 0 => component + 1,
            _ => ext_1based,
        }
    };
    let mut object_filaments: Vec<(usize, u32)> = Vec::new();
    for object_idx in print_object_instances_ordering {
        if !object_filaments.iter().any(|(object, _)| *object == object_idx) {
            object_filaments.push((object_idx, physical(object_idx, object_extruder(object_idx))));
        }
    }
    BrimFilaments { objects: object_filaments, print_extruders, nozzle_group_result: print.get_layered_nozzle_group_result().cloned() }
}

/// Print.cpp:5347-5379. Check whether there are any layers in m_tool_ordering, which are marked with has_wipe_tower, they print
/// neither object, nor support. Each such layer needs a virtual support layer counterpart in the first object so that
/// `GCode::collect_layers_to_print` picks it up and the wipe tower G-code is actually emitted for that z.
fn mark_tower_layers(tool_ordering: &mut ToolOrdering, first_object: &PrintObject) -> Vec<TowerLayer> {
    let layer_tools = &mut tool_ordering.m_layer_tools;
    let support_layers = &first_object.support_layers;
    let mut tower_layers = Vec::new();
    for i in 0..layer_tools.len() {
        let previous_print_z = if i == 0 { 0. } else { layer_tools[i - 1].print_z };
        let lt = &mut layer_tools[i];
        if !(lt.has_wipe_tower && !lt.has_object && !lt.has_support) {
            continue;
        }
        lt.has_support = true;
        let not_below = support_layers.iter().find(|layer| layer.print_z + EPSILON >= lt.print_z);
        if not_below.is_some_and(|layer| (layer.print_z - lt.print_z).abs() < EPSILON) {
            continue;
        }
        let height = lt.print_z - previous_print_z;
        tower_layers.push(TowerLayer { height, print_z: lt.print_z, slice_z: 0.5f64.mul_add(-height, lt.print_z) });
    }
    tower_layers
}

/// WipeTower2.cpp:2174-2193 `Polygon WipeTower2::cone_base_polygon(double width, double depth, double height, double angle_deg)`
pub(crate) fn cone_base_polygon(width: f64, depth: f64, height: f64, angle_deg: f64) -> Polygon {
    let to_point = |x: f64, y: f64| Point::new(scale_(x) as i64, scale_(y) as i64);
    let rectangle = Polygon::from_points(vec![to_point(0., 0.), to_point(width, 0.), to_point(width, depth), to_point(0., depth)]);
    if angle_deg <= EPSILON || height <= EPSILON || width <= EPSILON || depth <= EPSILON {
        return rectangle;
    }
    let (r, x_scale) = get_wipe_tower_cone_base(width, height, depth, angle_deg);
    if r <= EPSILON {
        return rectangle;
    }
    let mut ellipse = Vec::new();
    let mut alpha = 0.;
    while alpha < 2. * std::f64::consts::PI {
        let (sin, cos) = libslic3r_snapmaker::gcode::wipe_tower2::writer::sincos(alpha);
        ellipse.push(to_point(width / 2. + r * (cos / x_scale), depth / 2. + r * sin));
        alpha += std::f64::consts::PI / 20.;
    }
    let u = union_([rectangle.clone(), Polygon::from_points(ellipse)].as_slice());
    u.into_iter().next().unwrap_or(rectangle)
}

/// Print.cpp:7308-7344 `WipeTowerData::construct_mesh`: `wipe_tower_mesh_data->bottom`, the outline of the tower with its brim.
/// The meshes are for the desktop's 3D view.
fn tower_bottom(data: &WipeTowerData, height: f32, (rib_width, rib_length): (f32, f32), config: &DynamicPrintConfig, cone_angle: f32) -> Polygon {
    let (width, depth, brim_width) = (data.width, data.depth, data.brim_width);
    if (width as f64) < EPSILON || (depth as f64) < EPSILON || (height as f64) < EPSILON {
        return Polygon::new();
    }
    let scaled = |x: f32, y: f32| Point::new(scaled_coord_of_float(x), scaled_coord_of_float(y));
    let with_brim = |bottom: Polygon| offset(&bottom, scaled_coord_of_float(brim_width) as f32).into_iter().next().unwrap_or(bottom);
    let is_rib_wipe_tower = config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwRib.to_int();
    if is_rib_wipe_tower && rib_length as f64 >= EPSILON {
        let mut bottom = with_brim(WipeTower::rib_section(width, depth, rib_length, rib_width, config.boolean("wipe_tower_fillet_wall")));
        bottom.translate(scaled(data.rib_offset.x, data.rib_offset.y));
        bottom
    } else if cone_angle as f64 > EPSILON {
        with_brim(cone_base_polygon(width as f64, depth as f64, height as f64, cone_angle as f64))
    } else {
        Polygon::from_points(vec![
            scaled(-brim_width, -brim_width),
            scaled(width + brim_width, -brim_width),
            scaled(width + brim_width, depth + brim_width),
            scaled(-brim_width, depth + brim_width),
        ])
    }
}

/// Print.cpp:5111-5125 `Polygons Print::get_extruder_shared_printable_polygon() const`. Region reachable by every extruder =
/// intersection of all per-extruder printable areas. For single-nozzle printers, or whenever extruder_printable_area is unpopulated
/// / degenerate (all current single/dual profiles), fall back to the full printable_area.
pub(super) fn extruder_shared_printable_polygon(config: &DynamicPrintConfig) -> Vec<Polygon> {
    let extruder_printable_areas = config.opt::<ConfigOptionPointsGroups>("extruder_printable_area").map_or(&[][..], |option| &option.values);
    if config.floats("nozzle_diameter").len() < 2 || extruder_printable_areas.iter().any(|area| area.len() < 3) {
        return vec![Polygon::new_scale(config.points("printable_area"))];
    }
    let mut areas = extruder_printable_areas.iter().map(|area| Polygon::new_scale(area));
    let Some(first) = areas.next() else {
        return vec![Polygon::new_scale(config.points("printable_area"))];
    };
    areas.fold(vec![first], |shared, area| intersection(&shared[..], std::slice::from_ref(&area)))
}

impl Print<'_> {
    /// Print.cpp:5325-5743
    fn _make_wipe_tower(&mut self, live: &libslic3r::print::Print, step: &mut WipeTowerStep, made: &mut MadeTower) -> Result<(), Thrown> {
        let is_wipe_tower_type2 = self.wipe_tower_type() == WipeTowerType::Type2;
        // The C++ reads the settings of a filament that does not exist.
        let (tower_filament, filaments) = (self.config().int("wipe_tower_filament"), self.config().floats("filament_diameter").len());
        if tower_filament > filaments as i32 {
            return Err(format!("wipe_tower_filament is {tower_filament} and the print has {filaments} filaments: choose one of them, or 0 for any").into());
        }

        // Let the ToolOrdering class know there will be initial priming extrusions at the start of the print.
        let mut tool_ordering = ToolOrdering::new(self, NO_EXTRUDER, is_wipe_tower_type2);
        tool_ordering.sort_and_build_data(self, NO_EXTRUDER, is_wipe_tower_type2)?;

        if tool_ordering.has_wipe_tower() {
            // What the two checks below read, where one of them can find something.
            let checked = self.objects().len() > 1 || wipe_tower_sparse_layers_skipped(self.config());
            let applied = checked.then(|| applied_print(live)).transpose()?;
            // Orca: validate() leaves the layering unchecked when only the support could change filaments, since
            // it cannot know before slicing whether there is any support. Now that there are tool changes, check it.
            if let Some(applied) = applied.as_ref().filter(|applied| !wipe_tower_certain_before_slicing(applied)) {
                let error = validate_wipe_tower_layering(applied);
                if !error.string.is_empty() {
                    return Err(Thrown::Slicing(error.string));
                }
            }
            made.tower_layers = mark_tower_layers(&mut tool_ordering, &self.objects()[0]);
            if is_wipe_tower_type2 {
                self.make_wipe_tower2(&mut step.wipe_tower_data, &mut tool_ordering)?;
                if libslic3r::faithful_gate("FAKE_WIPE_TOWER2_CONFLICTS") {
                    made.fake_paths = Some(self.fake_wipe_tower2(&step.wipe_tower_data).fake_extrusion_paths_from_wipe_tower2(&step.wipe_tower_data));
                }
            } else {
                made.outer_wall = Some(self.make_wipe_tower1(&mut step.wipe_tower_data, &mut tool_ordering)?);
            }
            // Print.cpp:3713-3723
            if let Some(applied) = &applied {
                validate_compacted_wipe_tower_clearance(applied, &step.wipe_tower_data, self.wipe_tower_type()).map_err(Thrown::Slicing)?;
            }
        }
        // Without one, don't generate any wipe tower.
        step.tool_ordering = tool_ordering;
        Ok(())
    }

    /// Print.cpp:5381-5586, the tower of type 1. Returns its walls.
    fn make_wipe_tower1(&self, data: &mut WipeTowerData, tool_ordering: &mut ToolOrdering) -> Result<Vec<(f32, Vec<Polyline>)>, Thrown> {
        let config = self.config();
        let object_config_floats = |key: &str| self.default_object_config().floats(key).to_vec();
        // Per-layer filament->nozzle grouping. sort_and_build_data() above publishes it on the Print
        // for by-layer prints; by-object prints publish only later (psSkirtBrim), so fall back to the
        // ToolOrdering's own copy there.
        let nozzle_group_result =
            self.get_layered_nozzle_group_result().cloned().unwrap_or_else(|| Arc::new(tool_ordering.get_layered_nozzle_group_result().clone()));
        // Orca: initial_layer_travel_acceleration is FloatOrPercent over travel_acceleration and needs the full config to resolve.
        let accelerations = config.floats_or_percents("initial_layer_travel_acceleration").len();
        let first_layer_travel_accelerations = (0..accelerations)
            .map(|i| self.full_print_config().get_abs_value_at("initial_layer_travel_acceleration", i))
            .collect::<Result<Vec<f64>, _>>()
            .map_err(|e| e.to_string())?;
        // Orca: the tower's first-layer flow follows the user's first-layer flow ratio. Honor the set_other_flow_ratios gate
        // that governs the option everywhere else.
        let first_layer_flow_ratio = if self.default_object_config().boolean("set_other_flow_ratios") {
            self.default_region_config().float("first_layer_flow_ratio") as f32
        } else {
            1.
        };
        let mut current_filament_id = tool_ordering.first_extruder();
        // in BBL machine, wipe tower is only use to prime extruder. So just use a global wipe volume.
        let mut wipe_tower = WipeTower1::new(
            config,
            self.get_plate_index(),
            current_filament_id as usize,
            tool_ordering.layer_tools().last().map_or(0., |back| back.print_z as f32),
            tool_ordering.all_extruders().len(),
            WipeTowerSetup {
                first_layer_flow_ratio,
                nozzle_group_result: nozzle_group_result.clone(),
                normal_accelerations: object_config_floats("default_acceleration"),
                first_layer_normal_accelerations: object_config_floats("initial_layer_acceleration"),
                travel_accelerations: object_config_floats("travel_acceleration"),
                first_layer_travel_accelerations,
                has_filament_switcher: self.has_filament_switcher(),
                shared_print_bed: self.get_extruder_shared_printable_polygon(),
            },
        );
        // Set the extruder & material properties at the wipe tower object.
        let number_of_extruders = config.strings("filament_colour").len();
        for i in 0..number_of_extruders {
            wipe_tower.set_extruder(i, config);
        }

        // Lets go through the wipe tower layers and determine pairs of extruder changes for each
        // to pass to wipe_tower (so that it can use it for planning the layout of the tower)
        let nozzle_nums = config.floats("nozzle_diameter").len();
        let flush_matrices: Vec<&[f64]> =
            (0..nozzle_nums).map(|nozzle_id| get_flush_volumes_matrix(config.floats("flush_volumes_matrix"), nozzle_id, nozzle_nums)).collect();
        let prime_volume_mode = config.int("prime_volume_mode");
        // Fast purge mode uses flush_multiplier_fast; Default is inert.
        let flush_multiplier = if prime_volume_mode == PrimeVolumeMode::PvmFast as i32 { "flush_multiplier_fast" } else { "flush_multiplier" };

        // Per-carousel-slot purge tracking via NozzleStatusRecorder (BBS pattern); the layered
        // group result resolves each filament to its nozzle slot per layer.
        let mut nozzle_recorder = NozzleStatusRecorder::new();
        if let Some(nozzle) = nozzle_group_result.get_nozzle_for_filament(current_filament_id as i32, -1) {
            nozzle_recorder.set_nozzle_status(nozzle.group_id, current_filament_id as i32, nozzle.extruder_id);
        }

        let filament_maps = self.get_filament_maps();
        for layer_idx in 0..tool_ordering.m_layer_tools.len() {
            let no_tower_above = tool_ordering.m_layer_tools.get(layer_idx + 1).is_none_or(|above| above.wipe_tower_partitions == 0);
            let layer_tools = &mut tool_ordering.m_layer_tools[layer_idx];
            if !layer_tools.has_wipe_tower {
                continue;
            }
            let print_z = layer_tools.wipe_tower_print_z as f32;
            let layer_height = layer_tools.wipe_tower_layer_height as f32;
            let current = current_filament_id as usize;
            wipe_tower.plan_toolchange(print_z, layer_height, current, current, 0., 0., 0.);

            for filament_id in layer_tools.extruders.clone() {
                if filament_id == current_filament_id {
                    continue;
                }
                let filament = filament_id as usize;

                let mut volume_to_purge = 0.;
                if let Some(nozzle) = nozzle_group_result.get_nozzle_for_filament(filament_id as i32, layer_idx as i32) {
                    let extruder_id = nozzle.extruder_id as usize;
                    let prev_nozzle_filament = nozzle_recorder.get_filament_in_nozzle(nozzle.group_id);
                    if !nozzle_recorder.is_nozzle_empty(nozzle.group_id) && filament_id as i32 != prev_nozzle_filament {
                        // As in [`flush_volumes_rows`].
                        volume_to_purge = flush_matrices[extruder_id].get(prev_nozzle_filament as usize * number_of_extruders + filament).map_or(0., |&volume| volume as f32);
                        volume_to_purge *= config.float_at(flush_multiplier, extruder_id) as f32;
                        volume_to_purge = layer_tools.mark_wiping_extrusions(self, current_filament_id, filament_id, volume_to_purge);
                    }
                    nozzle_recorder.set_nozzle_status(nozzle.group_id, filament_id as i32, nozzle.extruder_id);
                }

                //During the filament change, the extruder will extrude an extra length of grab_length for the corresponding detection, so the purge can reduce this length.
                let grab_extruder_id = (filament_maps[filament] - 1) as usize;
                let grab_purge_volume = (config.float_at("grab_length", grab_extruder_id) * 2.4) as f32; //(diameter/2)^2*PI=2.4
                volume_to_purge = cpp_max(0., volume_to_purge - grab_purge_volume);

                // Prime volume per-filament: the tower now picks extruder-change vs nozzle-change
                // (carousel) internally per plan layer, so pass both candidates (BBS pattern).
                let prime_volume = |key: &str| {
                    if prime_volume_mode == PrimeVolumeMode::PvmSaving as i32 {
                        return 15.;
                    }
                    config.floats(key).get(filament).copied().unwrap_or_else(|| config.float("prime_volume")) as f32
                };
                let (wipe_volume_ec, wipe_volume_nc) = (prime_volume("filament_prime_volume"), prime_volume("filament_prime_volume_nc"));
                wipe_tower.plan_toolchange(print_z, layer_height, current_filament_id as usize, filament, wipe_volume_ec, wipe_volume_nc, volume_to_purge);
                current_filament_id = filament_id;
            }
            layer_tools.ensure_perimeters_infills_order(self, &[]);

            // if enable timelapse, slice all layer
            if config.boolean("enable_wrapping_detection") || self.enable_timelapse_print() {
                if layer_tools.wipe_tower_partitions == 0 {
                    wipe_tower.set_last_layer_extruder_fill(false);
                }
                continue;
            }

            if no_tower_above {
                break;
            }
        }

        // Generate the wipe tower layers.
        data.tool_changes = wipe_tower.generate_new();
        data.depth = wipe_tower.get_depth();
        data.width = wipe_tower.width();
        data.brim_width = wipe_tower.get_brim_width();
        data.bbx = wipe_tower.get_bbx();
        data.rib_offset = wipe_tower.get_rib_offset();

        // Unload the current filament over the purge tower.
        let layer_height = object_config(&self.objects()[0]).float("layer_height");
        let back = &tool_ordering.m_layer_tools[tool_ordering.m_layer_tools.len() - 1];
        data.final_purge = Some(if back.wipe_tower_partitions > 0 {
            // The wipe tower goes up to the last layer of the print.
            if wipe_tower.layer_finished() {
                // The wipe tower is printed to the top of the print and it has no space left for the final extruder purge.
                // Lift Z to the next layer.
                wipe_tower.set_layer((back.print_z + layer_height) as f32, layer_height as f32);
            } else {
                // There is yet enough space at this layer of the wipe tower for the final purge.
            }
            wipe_tower.final_purge()
        } else {
            // The wipe tower does not reach the last print layer.
            // Skip final purge to avoid generating purge lines in mid-air.
            ToolChangeResult::default()
        });

        data.used_filament = wipe_tower.get_used_filament();
        data.number_of_toolchanges = wipe_tower.get_number_of_toolchanges();
        let rib = (wipe_tower.get_rib_width(), wipe_tower.get_rib_length());
        self.check_tower_footprint(tower_bottom(data, wipe_tower.get_height(), rib, config, 0.))?;
        Ok(wipe_tower.into_outer_wall())
    }

    /// Print.cpp:5588-5742, the tower of type 2.
    fn make_wipe_tower2(&self, data: &mut WipeTowerData, tool_ordering: &mut ToolOrdering) -> Result<(), Thrown> {
        let config = self.config();
        // BBS
        let number_of_extruders = config.strings("filament_colour").len();
        let purge_in_prime_tower = config.boolean("purge_in_prime_tower") && config.boolean("single_extruder_multi_material");
        let prime_volume = config.float("prime_volume") as f32;

        // Get wiping matrix to get number of extruders and convert vector<double> to vector<float>:
        let flush_matrix: Vec<f32> = config.floats("flush_volumes_matrix").iter().map(|&volume| volume as f32).collect();
        // Extract purging volumes for each extruder pair:
        let mut wipe_volumes: Vec<Vec<f32>> =
            flush_volumes_rows(&flush_matrix, number_of_extruders);
        // Orca: itertate over wipe_volumes and change the non-zero values to the prime_volume
        if !purge_in_prime_tower {
            for volume in wipe_volumes.iter_mut().flatten().filter(|volume| **volume > 0.) {
                *volume = prime_volume;
            }
        }

        // Initialize the wipe tower.
        let mut wipe_tower = WipeTower2::new(
            config,
            self.default_region_config(),
            self.get_plate_index(),
            wipe_volumes.clone(),
            tool_ordering.first_extruder() as usize,
        );

        // Set the extruder & material properties at the wipe tower object.
        for i in 0..number_of_extruders {
            wipe_tower.set_extruder(i, config);
        }

        data.priming = wipe_tower.prime(self.skirt_first_layer_height() as f32, tool_ordering.all_extruders());

        // Lets go through the wipe tower layers and determine pairs of extruder changes for each
        // to pass to wipe_tower (so that it can use it for planning the layout of the tower)
        let last_primed = *tool_ordering.all_extruders().last().ok_or("the prime tower has no filament")?;
        let mut current_extruder_id = last_primed;
        for i in 0..tool_ordering.m_layer_tools.len() {
            let no_tower_above = tool_ordering.m_layer_tools.get(i + 1).is_none_or(|above| above.wipe_tower_partitions == 0);
            let layer_tools = &mut tool_ordering.m_layer_tools[i];
            if !layer_tools.has_wipe_tower {
                continue;
            }
            let first_layer = i == 0;
            let print_z = layer_tools.wipe_tower_print_z as f32;
            let layer_height = layer_tools.wipe_tower_layer_height as f32;
            wipe_tower.plan_toolchange(print_z, layer_height, current_extruder_id as usize, current_extruder_id as usize, 0.);
            for extruder_id in layer_tools.extruders.clone() {
                if !(first_layer && extruder_id == last_primed) && extruder_id == current_extruder_id {
                    continue;
                }
                let mut volume_to_wipe = prime_volume;
                if purge_in_prime_tower {
                    let minimal_purge = config.float_at("filament_minimal_purge_on_wipe_tower", extruder_id as usize) as f32;
                    volume_to_wipe = wipe_volumes[current_extruder_id as usize][extruder_id as usize]; // total volume to wipe after this toolchange
                    volume_to_wipe = (volume_to_wipe as f64 * config.float_at("flush_multiplier", 0)) as f32;
                    // Not all of that can be used for infill purging:
                    volume_to_wipe -= minimal_purge;

                    // try to assign some infills/objects for the wiping:
                    volume_to_wipe = layer_tools.mark_wiping_extrusions(self, current_extruder_id, extruder_id, volume_to_wipe);

                    // add back the minimal amount toforce on the wipe tower:
                    volume_to_wipe += minimal_purge;
                }

                // request a toolchange at the wipe tower with at least volume_to_wipe purging amount
                wipe_tower.plan_toolchange(print_z, layer_height, current_extruder_id as usize, extruder_id as usize, volume_to_wipe);
                current_extruder_id = extruder_id;
            }
            layer_tools.ensure_perimeters_infills_order(self, &[]);
            if no_tower_above {
                break;
            }
        }

        // Generate the wipe tower layers.
        data.tool_changes = wipe_tower.generate()?;
        data.depth = wipe_tower.get_depth();
        data.width = wipe_tower.width();
        data.z_and_depth_pairs = wipe_tower.get_z_and_depth_pairs();
        data.brim_width = wipe_tower.get_brim_width();
        data.height = wipe_tower.get_wipe_tower_height();
        data.bbx = wipe_tower.get_bbx();
        data.rib_offset = wipe_tower.get_rib_offset();

        // Unload the current filament over the purge tower.
        let layer_height = object_config(&self.objects()[0]).float("layer_height");
        let back = &tool_ordering.m_layer_tools[tool_ordering.m_layer_tools.len() - 1];
        let mut generate_final_purge = true;
        if back.wipe_tower_partitions > 0 {
            // The wipe tower goes up to the last layer of the print.
            if wipe_tower.layer_finished() {
                // The wipe tower is printed to the top of the print and it has no space left for the final extruder purge.
                // Lift Z to the next layer.
                wipe_tower.set_layer((back.print_z + layer_height) as f32, layer_height as f32);
            } else {
                // There is yet enough space at this layer of the wipe tower for the final purge.
            }
        } else if config.boolean("single_extruder_multi_material") {
            // The tower stops below the last print layer, but a single-extruder MMU still has to unload the last
            // filament. Unload at the object's top layer so the nozzle doesn't descend into the part on its way
            // to the tower.
            wipe_tower.set_layer(back.print_z as f32, layer_height as f32);
        } else {
            // The wipe tower does not reach the last print layer and nothing needs unloading: without SEMM the
            // final purge only rams, with no retraction or parking, so it would just extrude in mid-air.
            // Skip final purge to avoid generating purge lines in mid-air.
            generate_final_purge = false;
        }
        data.final_purge = Some(if generate_final_purge { wipe_tower.tool_change(None) } else { ToolChangeResult::default() });

        data.used_filament = wipe_tower.get_used_filament();
        data.number_of_toolchanges = wipe_tower.get_number_of_toolchanges();
        // Only a cone wall prints the stabilization cone, whatever cone angle the config holds.
        let is_cone = config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwCone.to_int();
        let cone_angle = if is_cone { config.float("wipe_tower_cone_angle") as f32 } else { 0. };
        let rib = (wipe_tower.get_rib_width(), wipe_tower.get_rib_length());
        self.check_tower_footprint(tower_bottom(data, data.height, rib, config, cone_angle))
    }

    /// Print.cpp:5720-5742. The clamps and checks above work from estimates; re-test the exact generated footprint so an
    /// off-plate tower fails with a clear error instead of exporting unprintable G-code.
    fn check_tower_footprint(&self, mut footprint: Polygon) -> Result<(), Thrown> {
        let config = self.config();
        let plate_index = self.get_plate_index();
        footprint.rotate(deg2rad(config.float("wipe_tower_rotation_angle")));
        footprint.translate(Point::new(
            scale_(config.float_at("wipe_tower_x", plate_index)).round() as i64,
            scale_(config.float_at("wipe_tower_y", plate_index)).round() as i64,
        ));
        let printable_polys = self.get_extruder_shared_printable_polygon();
        if !printable_polys.is_empty() && !diff(std::slice::from_ref(&footprint), &printable_polys[..]).is_empty() {
            return Err(Thrown::Slicing("Prime tower is partially outside the printable area, and it cannot be printed.\n".to_string()));
        }
        // The cutter/purge corner is a physical obstacle — the brim must stay out like the body.
        if !intersection(&get_bed_excluded_area(config)[..], std::slice::from_ref(&footprint)).is_empty() {
            return Err(Thrown::Slicing("Prime tower is too close to an exclusion area, and collisions will be caused.\n".to_string()));
        }
        Ok(())
    }

    /// Print.cpp:5111-5125. Region reachable by every extruder = intersection of all per-extruder printable areas.
    /// For single-nozzle printers, or whenever extruder_printable_area is unpopulated / degenerate (all current single/dual
    /// profiles), fall back to the full printable_area.
    pub fn get_extruder_shared_printable_polygon(&self) -> Vec<Polygon> {
        extruder_shared_printable_polygon(self.config())
    }

    /// `m_fake_wipe_tower.pos`: the place of the tower on the bed with its rib offset, which is turned as the tower is for one of
    /// type 2 (Print.cpp:5580-5583, 5706-5712 and 3716).
    pub fn fake_wipe_tower_pos(&self) -> Vec2f {
        self.fake_wipe_tower_pos_of(self.wipe_tower_data())
    }

    fn fake_wipe_tower_pos_of(&self, data: &WipeTowerData) -> Vec2f {
        let config = self.config();
        let plate_index = self.get_plate_index();
        let mut rib_offset = data.rib_offset;
        if !self.wipe_tower_type_is_type1() {
            let angle = (config.float("wipe_tower_rotation_angle") as f32) * std::f32::consts::PI / 180.;
            rib_offset = crate::g_code::wipe_tower_integration::Rotation2Df::new(angle).rotate(rib_offset);
        }
        Vec2f::new(config.float_at("wipe_tower_x", plate_index) as f32, config.float_at("wipe_tower_y", plate_index) as f32) + rib_offset
    }

    /// Print.cpp:5710-5717 and 4036
    fn fake_wipe_tower2(&self, data: &WipeTowerData) -> FakeWipeTower {
        let config = self.config();
        // Only a cone wall prints the stabilization cone, whatever cone angle the config holds.
        let is_cone = config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwCone.to_int();
        FakeWipeTower {
            pos: self.fake_wipe_tower_pos_of(data),
            layer_height: config.float("initial_layer_print_height") as f32,
            rotation_angle: config.float("wipe_tower_rotation_angle") as f32,
            cone_angle: if is_cone { config.float("wipe_tower_cone_angle") as f32 } else { 0. },
        }
    }

    /// Print.cpp:4518-4552
    pub fn first_layer_wipe_tower_corners(&self) -> Vec<Point> {
        let data = self.wipe_tower_data();
        if !self.has_wipe_tower() || data.tool_changes.is_empty() {
            return Vec::new();
        }
        let config = self.config();
        let width = data.bbx.max.x - data.bbx.min.x;
        let depth = data.bbx.max.y - data.bbx.min.y;
        let pt0 = Vec2d::new(data.bbx.min.x + data.rib_offset.x as f64, data.bbx.min.y + data.rib_offset.y as f64);

        // First the corners.
        let mut pts =
            vec![pt0, Vec2d::new(pt0.x + width, pt0.y), Vec2d::new(pt0.x + width, pt0.y + depth), Vec2d::new(pt0.x, pt0.y + depth)];

        // Now the stabilization cone, which only a Type2 tower with a cone wall prints.
        let center = Vec2d::new((pts[0].x + pts[2].x) / 2., (pts[0].y + pts[2].y) / 2.);
        let has_cone = self.wipe_tower_type() == WipeTowerType::Type2 && config.int("wipe_tower_wall_type") == WipeTowerWallType::WtwCone.to_int();
        let cone_angle = if has_cone { config.float("wipe_tower_cone_angle") } else { 0. };
        let (cone_r, cone_x_scale) = get_wipe_tower_cone_base(config.float("prime_tower_width"), data.height as f64, data.depth as f64, cone_angle);
        let r = cone_r + data.brim_width as f64;
        let mut alpha = 0.;
        while alpha < 2. * std::f64::consts::PI {
            let (sin, cos) = libslic3r_snapmaker::gcode::wipe_tower2::writer::sincos(alpha);
            pts.push(Vec2d::new(center.x + r * (cos / cone_x_scale), center.y + r * sin));
            alpha += std::f64::consts::PI / 20.;
        }

        let plate_index = self.get_plate_index();
        let origin = self.get_plate_origin();
        let (sin, cos) = libslic3r_snapmaker::gcode::wipe_tower2::writer::sincos(deg2rad(config.float("wipe_tower_rotation_angle")));
        pts.into_iter()
            .map(|pt| {
                // `Eigen::Rotation2Dd * pt`: the product of the columns, the second one fused.
                let x = pt.y.mul_add(-sin, pt.x * cos);
                let y = pt.y.mul_add(cos, pt.x * sin);
                //Orca: offset the wipe tower to the plate origin
                let x = x + (config.float_at("wipe_tower_x", plate_index) + origin.x);
                let y = y + (config.float_at("wipe_tower_y", plate_index) + origin.y);
                Point::new(scale_(x).round() as i64, scale_(y).round() as i64)
            })
            .collect()
    }
}
