//! The prime tower of the print: the step `psWipeTower` of `Print::process()` (Print.cpp:3645-3679) and what reads
//! `m_wipe_tower_data` of it.

use super::{region_config, Print};
use crate::g_code::{chain_print_object_instances, sort_object_instances_by_model_order};
use crate::gcode::tool_ordering::{collect_sorted_used_filaments, get_recommended_filament_maps, ToolOrdering, NO_EXTRUDER};
use crate::print_config::enums::{FilamentMapMode, NozzleVolumeType, WipeTowerType, WipeTowerWallType};
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::config::ConfigEnum;
use libslic3r::filament_group_utils::update_used_filament_values;
use libslic3r::filament_mixer::{expand_mixed_filaments, has_any_mixed_filament};
use libslic3r::geometry::{deg2rad, Point, Polyline, Vec2d};
use libslic3r::libslic3r::{sort_remove_duplicates, EPSILON};
use libslic3r::multi_nozzle_utils::LayeredNozzleGroupResult;
use libslic3r::print::BrimFilaments;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_config::enums::PrintSequence;
use libslic3r::print_object::PrintObject;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::gcode::wipe_tower::{BoxCoordinates, ToolChangeResult, Vec2f};
use libslic3r_snapmaker::gcode::wipe_tower2::plan::get_wipe_tower_cone_base;
use libslic3r_snapmaker::libslic3r::scale_;
use std::collections::BTreeMap;
use std::sync::Arc;

/// Print.hpp:724-777 `struct WipeTowerData`
pub struct WipeTowerData {
    /// Following section will be consumed by the GCodeGenerator.
    /// Cache of tool changes per print layer.
    pub priming: Vec<ToolChangeResult>,
    pub tool_changes: Vec<Vec<ToolChangeResult>>,
    pub local_z_tool_changes: Vec<Vec<ToolChangeResult>>,
    pub local_z_reserve_boxes: Vec<Vec<BoxCoordinates>>,
    pub final_purge: Option<ToolChangeResult>,
    /// Filament used by each extruder for the tower, in millimetres.
    pub used_filament: Vec<f32>,
    pub number_of_toolchanges: i32,

    /// Depth of the wipe tower to pass to GLCanvas3D for exact bounding box:
    pub depth: f32,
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
            local_z_tool_changes: Vec::new(),
            local_z_reserve_boxes: Vec::new(),
            final_purge: None,
            used_filament: Vec::new(),
            number_of_toolchanges: -1,
            depth: 0.,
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
    /// `printExtruders`
    print_extruders: Vec<u32>,
    /// `object->object_first_layer_wall_extruders.front()` of each object
    first_layer_wall_extruder: Vec<Option<u32>>,
    /// `seq_mixed_resolution` of each object
    mixed_resolution: Vec<BTreeMap<u32, u32>>,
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
}

/// A layer that has the tower and neither an object nor a support.
struct TowerLayer {
    height: f64,
    print_z: f64,
    slice_z: f64,
}

/// What `_make_wipe_tower` changes of the print besides `m_wipe_tower_data`.
#[derive(Default)]
struct MadeTower {
    /// Layers to insert into the support layers of the first object.
    tower_layers: Vec<TowerLayer>,
    /// `m_fake_wipe_tower.outer_wall`
    outer_wall: Vec<(f32, Vec<Polyline>)>,
    brim_filaments: Option<BrimFilaments>,
}

/// Print.cpp:3645-3679, the step `psWipeTower` of `Print::process()`
pub fn process_wipe_tower(live: &mut libslic3r::print::Print) -> libslic3r::Result<()> {
    let (step, made) = make_step(live).map_err(libslic3r::Error::Slicing)?;

    if let Some(object) = live.objects_mut().first_mut() {
        // Print.cpp:5325-5370: the place in m_objects.first()->support_layers to insert the new support layers.
        let mut place = 0;
        if let Some(first) = made.tower_layers.first() {
            place = object.support_layers.iter().take_while(|layer| layer.print_z - EPSILON < first.print_z).count();
        }
        for layer in made.tower_layers {
            let Some(beside) = object.support_layers.first().or(object.layers.first()) else { break };
            //FIXME the support layer ID is set to -1, as Vojtech hopes it is not being used anyway.
            let support_layer = beside.empty_layer_of_object(usize::MAX, layer.height, layer.print_z, layer.slice_z);
            object.support_layers.insert(place, support_layer);
            place += 1;
        }
    }

    // `m_fake_wipe_tower`: the brim and the conflict check take its outer wall at the tower's place.
    live.wipe_tower_rib_offset = step.wipe_tower_data.rib_offset;
    live.fake_wipe_tower_outer_wall = (!made.outer_wall.is_empty()).then_some(made.outer_wall);
    live.brim_filaments = made.brim_filaments;
    live.engine_wipe_tower = Some(Arc::new(step));
    Ok(())
}

fn make_step(live: &libslic3r::print::Print) -> Result<(WipeTowerStep, MadeTower), String> {
    let model = live.extruders_model().ok_or("the print has no model")?;
    let mut print = Print::view(live, model)?;
    let mut step = WipeTowerStep::default();
    let mut made = MadeTower::default();
    // Print.cpp:3646-3656 `set_geometric_unprintable_filaments`: what the grouping of filaments on several nozzles reads.
    // `has_belt_purge_tower()` is true on a belt printer alone.
    if print.config().boolean("belt_printer") {
        return Err("OrcaSlicer's belt printers are not ported yet (Print.cpp Print::_plan_belt_purge)".to_string());
    } else if print.has_wipe_tower() {
        return Err("OrcaSlicer's prime tower is not ported yet (Print.cpp Print::_make_wipe_tower)".to_string());
    } else if print.config().int("print_sequence") != PrintSequence::ByObject.to_int() {
        // Initialize the tool ordering, so it could be used by the G-code preview slider for planning tool changes and
        // filament switches.
        step.tool_ordering = ToolOrdering::new(&print, NO_EXTRUDER, false);
        step.tool_ordering.sort_and_build_data(&mut print, NO_EXTRUDER, false)?;
        if step.tool_ordering.empty() || step.tool_ordering.last_extruder() == NO_EXTRUDER {
            return Err("The print is empty. The model is not printable with current print settings.".to_string());
        }
    }
    if print.is_by_object() {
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
/// the group of the nozzles into the print. The choice of a nozzle for each filament on each layer
/// (`is_dynamic_group_reorder()`) is refused where the orderings are sorted.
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

    // Selector (per-layer regroup) prints skip the static grouping: their print-wide result
    // is stitched from the per-object plans after the ordering loop below.
    if !print.is_dynamic_group_reorder() {
        let map_mode = print.get_filament_map_mode();
        // Grouping returns a nozzle-aware result; the 1-based extruder map for the by-object
        // path is derived from it. It is computed in every static map mode (in manual modes it
        // mirrors the user's assignment) and published print-wide.
        let grouping_result = get_recommended_filament_maps(&all_filaments, print, map_mode)?;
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
    let mut initial_extruder_id = NO_EXTRUDER;
    for &object_idx in &objects_by_model_order {
        let mut tool_ordering = ToolOrdering::new_for_object(print, object_idx, initial_extruder_id, false);
        first_layer_wall_extruder[object_idx] = tool_ordering.object_first_layer_wall_extruders(object_idx).first().copied();
        tool_ordering.sort_and_build_data_of_object(print, object_idx, initial_extruder_id, false)?;
        if let Some(first) = tool_ordering.layer_tools().first() {
            mixed_resolution[object_idx] = first.mixed_filament_resolution.clone();
        }
        initial_extruder_id = tool_ordering.first_extruder();
        if initial_extruder_id != NO_EXTRUDER {
            print_extruders.extend_from_slice(&tool_ordering.tools_for_layer(first_print_z).extruders);
        }
    }
    Ok(SequentialOrderings { objects_by_model_order, first_layer_used_filaments, used_filaments, print_extruders, first_layer_wall_extruder, mixed_resolution })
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

impl Print<'_> {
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
                Point::new(scale_(x).round_ties_even() as i64, scale_(y).round_ties_even() as i64)
            })
            .collect()
    }
}
