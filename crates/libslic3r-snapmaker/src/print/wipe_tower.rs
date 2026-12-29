//! The prime tower of the print: the step `psWipeTower` of `Print::process()` (Print.cpp:2630-2645),
//! `Print::_make_wipe_tower()` (3207-3511) and what reads `m_wipe_tower_data` of it.

use super::{object_config, region_config, Print};
use crate::config_access::ConfigAccess;
use crate::g_code::{chain_print_object_instances, sort_object_instances_by_model_order, GCode};
use crate::gcode::tool_ordering::{ToolOrdering, NO_EXTRUDER};
use crate::gcode::wipe_tower::{BoxCoordinates, ToolChangeResult, Vec2f, WipeTower};
use crate::gcode::wipe_tower2::plan::get_wipe_tower_cone_base;
use crate::gcode::wipe_tower2::WipeTower2;
use crate::libslic3r::scale_;
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use crate::print_object_slice::local_z_plan::LocalZPlan;
use libslic3r::app_slice::ExportSlicingError;
use libslic3r::Error;
use libslic3r::bounding_box::BoundingBoxf;
use libslic3r::config::ConfigEnum;
use libslic3r::geometry::{deg2rad, Point, Polyline, Vec2d};
use libslic3r::libslic3r::EPSILON;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print::BrimFilaments;
use libslic3r::print_config::enums::PrintSequence;
use libslic3r::print_object::PrintObject;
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

/// Print.cpp:2630-2645, the step `psWipeTower` of `Print::process()`
pub fn process_wipe_tower(live: &mut libslic3r::print::Print) -> libslic3r::Result<()> {
    let (step, made) = make_step(live)?;

    if let Some(object) = live.objects_mut().first_mut() {
        // Print.cpp:3265-3281: the place in m_objects.first()->support_layers to insert the new support layers.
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

/// An exception of the export's code in a step of `Print::process()`.
fn thrown_by_step(thrown: crate::g_code::Thrown) -> Error {
    Error::Process(ExportSlicingError { kind: thrown.kind, message: thrown.message })
}

fn make_step(live: &libslic3r::print::Print) -> libslic3r::Result<(WipeTowerStep, MadeTower)> {
    let model = live.extruders_model().ok_or_else(|| Error::Slicing("the print has no model".to_owned()))?;
    let print = Print::view(live, model).map_err(Error::Slicing)?;
    let mut step = WipeTowerStep::default();
    let mut made = MadeTower::default();
    if print.has_wipe_tower() {
        made = print._make_wipe_tower(&mut step)?;
    } else if print.config().int("print_sequence") != PrintSequence::ByObject.to_int() {
        // Initialize the tool ordering, so it could be used by the G-code preview slider for planning tool changes and
        // filament switches.
        step.tool_ordering = ToolOrdering::new(&print, NO_EXTRUDER, false);
        if step.tool_ordering.empty() || step.tool_ordering.last_extruder() == NO_EXTRUDER {
            return Err(Error::Process(ExportSlicingError {
                kind: ExportSlicingError::SLICING_ERROR,
                message: "The print is empty. The model is not printable with current print settings.".to_string(),
            }));
        }
    }
    made.brim_filaments = Some(brim_filaments(&print, &step.tool_ordering));
    Ok((step, made))
}

/// Print.cpp:2662-2702, the step `psSkirtBrim` of `Print::process()` before it makes the brim: `objPrintVec`, with the place of
/// each object in the print, and `printExtruders`.
fn brim_filaments(print: &Print<'_>, tool_ordering: &ToolOrdering) -> BrimFilaments {
    let objects = print.objects();
    // `layers_to_print.front().first`
    let first_layer = |object: &PrintObject| object.layers.first().into_iter().chain(object.support_layers.first()).map(|layer| layer.print_z).min_by(f64::total_cmp);
    let first_print_z = objects.iter().filter_map(first_layer).min_by(f64::total_cmp).unwrap_or_default();

    let mut print_extruders = Vec::new();
    // `object->object_first_layer_wall_extruders.front()`
    let mut first_layer_wall_extruder: Vec<Option<u32>> = vec![None; objects.len()];
    let print_object_instances_ordering;
    if print.config().int("print_sequence") == PrintSequence::ByObject.to_int() {
        // Order object instances for sequential print.
        print_object_instances_ordering = sort_object_instances_by_model_order(print);
        let mut initial_extruder_id = NO_EXTRUDER;
        for instance in &print_object_instances_ordering {
            let tool_ordering = ToolOrdering::new_for_object(print, instance.object_idx, initial_extruder_id, false);
            first_layer_wall_extruder[instance.object_idx] = tool_ordering.object_first_layer_wall_extruders(instance.object_idx).first().copied();
            initial_extruder_id = tool_ordering.first_extruder();
            if initial_extruder_id != NO_EXTRUDER {
                print_extruders.extend_from_slice(&tool_ordering.tools_for_layer(first_print_z).extruders);
            }
        }
    } else {
        print_object_instances_ordering = chain_print_object_instances(print.instances(), None);
        print_extruders.extend_from_slice(&tool_ordering.tools_for_layer(first_print_z).extruders);
        for (object_idx, extruder) in first_layer_wall_extruder.iter_mut().enumerate() {
            *extruder = tool_ordering.object_first_layer_wall_extruders(object_idx).first().copied();
        }
    }

    // Print.cpp:2390-2411 `getObjectExtruderMap(const Print& print)`
    let object_extruder = |object_idx: usize| {
        first_layer_wall_extruder[object_idx].unwrap_or_else(|| {
            let regions = objects[object_idx].layers.first().map_or(&[][..], |layer| layer.regions());
            let wall_filaments = regions.iter().filter(|layerm| layerm.has_extrusions()).map(|layerm| region_config(layerm.region()).int("wall_filament") as u32);
            wall_filaments.fold(print.config().floats("filament_diameter").len() as u32, u32::min)
        })
    };
    let mut object_filaments: Vec<(usize, u32)> = Vec::new();
    for instance in &print_object_instances_ordering {
        if !object_filaments.iter().any(|(object_idx, _)| *object_idx == instance.object_idx) {
            object_filaments.push((instance.object_idx, object_extruder(instance.object_idx)));
        }
    }
    BrimFilaments { objects: object_filaments, print_extruders, nozzle_group_result: None }
}

/// Print.cpp:164-172
fn rotate_extruders_to_start_with(extruders: &[u32], start_extruder: u32) -> Vec<u32> {
    let mut rotated = extruders.to_vec();
    if let Some(it) = rotated.iter().position(|&extruder| extruder == start_extruder) {
        rotated.rotate_left(it);
    }
    rotated
}

/// Print.cpp:506-512. Return the effective wipe tower volume for a given extruder: the greater of the global
/// prime_volume and the per-filament minimal purge. This ensures per-filament overrides are respected even in non-SEMM
/// mode.
fn effective_wipe_tower_volume(config: &DynamicPrintConfig, extruder_id: usize) -> f32 {
    let prime_volume = config.float("prime_volume") as f32;
    let minimal_purge = if crate::pin_e8f1aa0!("GCODE") {
        config.flow_float("filament_minimal_purge_on_wipe_tower", ConfigFlowDomain::Filament, extruder_id as u32) as f32
    } else {
        config.float_at("filament_minimal_purge_on_wipe_tower", extruder_id) as f32
    };
    if prime_volume < minimal_purge {
        minimal_purge
    } else {
        prime_volume
    }
}

/// The layers of Print.cpp:3249-3282, which print neither object, nor support. These layers are above the raft and below
/// the object, and they shall be added to the support layers to be printed.
/// see <https://github.com/prusa3d/PrusaSlicer/issues/607>
fn mark_tower_layers(tool_ordering: &mut ToolOrdering) -> Vec<TowerLayer> {
    let layer_tools = &mut tool_ordering.m_layer_tools;
    let mut tower_layers = Vec::new();
    // Find the first wipe tower layer, which does not have a counterpart in an object or a support layer.
    let Some(idx_begin) = layer_tools.iter().position(|lt| lt.has_wipe_tower && !lt.has_object && !lt.has_support) else {
        return tower_layers;
    };
    // Find the stopper of the sequence of wipe tower layers, which do not have a counterpart in an object or a support layer.
    for i in idx_begin..layer_tools.len() {
        let previous_print_z = if i == 0 { 0. } else { layer_tools[i - 1].print_z };
        let lt = &mut layer_tools[i];
        if !(lt.has_wipe_tower && !lt.has_object && !lt.has_support) {
            break;
        }
        lt.has_support = true;
        // Insert the new support layer.
        let height = lt.print_z - previous_print_z;
        tower_layers.push(TowerLayer { height, print_z: lt.print_z, slice_z: lt.print_z - 0.5 * height });
    }
    tower_layers
}

impl Print<'_> {
    /// Print.cpp:3216-3520
    fn _make_wipe_tower(&self, step: &mut WipeTowerStep) -> libslic3r::Result<MadeTower> {
        let config = self.config();
        // The C++ reads the settings of a filament that does not exist.
        let (wall_filament, filaments) = (config.int("wipe_tower_filament"), config.floats("filament_diameter").len());
        if wall_filament > filaments as i32 {
            return Err(Error::Slicing(format!(
                "wipe_tower_filament is {wall_filament} and the print has {filaments} filaments: choose one of them, or 0 for any"
            )));
        }

        // Get wiping matrix to get number of extruders and convert vector<double> to vector<float>:
        let flush_matrix: Vec<f32> = config.floats("flush_volumes_matrix").iter().map(|&volume| volume as f32).collect();

        // BBS
        let number_of_extruders = ((flush_matrix.len() as f64).sqrt() + EPSILON) as usize;
        // Extract purging volumes for each extruder pair:
        let mut wipe_volumes: Vec<Vec<f32>> =
            (0..number_of_extruders).map(|i| flush_matrix[i * number_of_extruders..(i + 1) * number_of_extruders].to_vec()).collect();

        let use_wipe_tower2 = !self.is_bbl_printer();
        let purge_in_prime_tower = config.boolean("purge_in_prime_tower") && config.boolean("single_extruder_multi_material");
        // Orca: itertate over wipe_volumes and change the non-zero values to the prime_volume
        if !purge_in_prime_tower && use_wipe_tower2 {
            for volumes in &mut wipe_volumes {
                for (j, volume) in volumes.iter_mut().enumerate() {
                    if *volume > 0. {
                        *volume = effective_wipe_tower_volume(config, j);
                    }
                }
            }
        }

        // Let the ToolOrdering class know there will be initial priming extrusions at the start of the print.
        let mut tool_ordering = ToolOrdering::new(self, NO_EXTRUDER, use_wipe_tower2);
        tool_ordering.refuse_support_without_filament().map_err(Error::Slicing)?;

        let mut made = MadeTower::default();
        if tool_ordering.has_wipe_tower() {
            made.tower_layers = mark_tower_layers(&mut tool_ordering);
            if use_wipe_tower2 {
                self.make_wipe_tower2(&mut step.wipe_tower_data, &mut tool_ordering, wipe_volumes, number_of_extruders, &mut made)?;
            } else {
                self.make_wipe_tower(&mut step.wipe_tower_data, &mut tool_ordering, wipe_volumes, number_of_extruders)?;
            }
        }
        // Without one, don't generate any wipe tower.
        step.tool_ordering = tool_ordering;
        Ok(made)
    }

    /// Print.cpp:3286-3381. In BBL machine, wipe tower is only use to prime extruder. So just use a global wipe volume.
    ///
    /// `m_fake_wipe_tower.set_fake_extrusion_data` is left out: the brim and the skirt read the outer wall of that tower,
    /// which this one does not have, and the check for conflicts between the paths prints a warning at most.
    ///
    /// FIDELITY-NOTE: the C++ leaves `m_wipe_tower_data.height` and `rib_offset` without a value here and reads them all the
    /// same, in `first_layer_wipe_tower_corners` and in the tower's moves. They are zero here. The C++'s G-code has other
    /// values of `first_layer_print_min` and `first_layer_print_size` in every run.
    fn make_wipe_tower(
        &self,
        data: &mut WipeTowerData,
        tool_ordering: &mut ToolOrdering,
        wipe_volumes: Vec<Vec<f32>>,
        number_of_extruders: usize,
    ) -> libslic3r::Result<()> {
        let config = self.config();
        let prime_volume = config.float("prime_volume") as f32;
        let wipe_tower_height = tool_ordering.m_layer_tools.last().map_or(0., |back| back.print_z as f32);
        let first_extruder = tool_ordering.first_extruder();
        let mut wipe_tower = WipeTower::new(config, self.get_plate_index(), first_extruder as usize, wipe_tower_height);

        // Set the extruder & material properties at the wipe tower object.
        for i in 0..number_of_extruders {
            wipe_tower.set_extruder(i, config);
        }

        // Lets go through the wipe tower layers and determine pairs of extruder changes for each
        // to pass to wipe_tower (so that it can use it for planning the layout of the tower)
        // BBS: priming logic is removed, so get the initial extruder by first_extruder()
        let mut current_extruder_id = first_extruder;
        for i in 0..tool_ordering.m_layer_tools.len() {
            let no_tower_above = tool_ordering.m_layer_tools.get(i + 1).is_none_or(|above| above.wipe_tower_partitions == 0);
            let layer_tools = &mut tool_ordering.m_layer_tools[i];
            if !layer_tools.has_wipe_tower {
                continue;
            }
            let print_z = layer_tools.print_z as f32;
            let layer_height = layer_tools.wipe_tower_layer_height as f32;
            wipe_tower.plan_toolchange(print_z, layer_height, current_extruder_id as usize, current_extruder_id as usize, 0., 0.);

            for extruder_id in layer_tools.extruders.clone() {
                // BBS: priming logic is removed, so no need to do toolchange for first extruder
                if extruder_id == current_extruder_id {
                    continue;
                }
                let volume_to_purge = wipe_volumes[current_extruder_id as usize][extruder_id as usize];
                let volume_to_purge = (volume_to_purge as f64 * config.float("flush_multiplier")) as f32;

                // try to assign some infills/objects for the wiping:
                let volume_to_purge = layer_tools.mark_wiping_extrusions(self, current_extruder_id, extruder_id, volume_to_purge);

                // request a toolchange at the wipe tower with at least volume_to_wipe purging amount
                wipe_tower.plan_toolchange(
                    print_z,
                    layer_height,
                    current_extruder_id as usize,
                    extruder_id as usize,
                    prime_volume,
                    volume_to_purge,
                );
                current_extruder_id = extruder_id;
            }
            layer_tools.ensure_perimeters_infills_order(self);

            // if enable timelapse, slice all layer
            if self.enable_timelapse_print() {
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
        data.tool_changes = wipe_tower.generate();
        data.depth = wipe_tower.get_depth();
        data.brim_width = wipe_tower.get_brim_width();

        // Unload the current filament over the purge tower.
        let layer_height = object_config(&self.objects()[0]).float("layer_height");
        let back = &tool_ordering.m_layer_tools[tool_ordering.m_layer_tools.len() - 1];
        if back.wipe_tower_partitions > 0 {
            // The wipe tower goes up to the last layer of the print.
            if wipe_tower.layer_finished() {
                // The wipe tower is printed to the top of the print and it has no space left for the final extruder purge.
                // Lift Z to the next layer.
                wipe_tower.set_layer((back.print_z + layer_height) as f32, layer_height as f32);
            } else {
                // There is yet enough space at this layer of the wipe tower for the final purge.
            }
        } else {
            // The wipe tower does not reach the last print layer, perform the pruge at the last print layer.
            wipe_tower.set_layer(back.print_z as f32, layer_height as f32);
        }
        data.final_purge = Some(wipe_tower.tool_change(None, false));

        data.used_filament = wipe_tower.get_used_filament();
        data.number_of_toolchanges = wipe_tower.get_number_of_toolchanges();
        Ok(())
    }

    /// Print.cpp:3383-3519
    fn make_wipe_tower2(
        &self,
        data: &mut WipeTowerData,
        tool_ordering: &mut ToolOrdering,
        wipe_volumes: Vec<Vec<f32>>,
        number_of_extruders: usize,
        made: &mut MadeTower,
    ) -> libslic3r::Result<()> {
        let config = self.config();
        let purge_in_prime_tower = config.boolean("purge_in_prime_tower") && config.boolean("single_extruder_multi_material");

        // The layers are needed for their Local-Z passes only, but collecting them tells of the empty ones (Print.cpp 3375).
        // Gate WIPE_TOWER_COLLECTS_LAYERS (faithful). `=0`: they are collected for the passes only.
        let has_local_z_passes =
            libslic3r::faithful_gate("WIPE_TOWER_COLLECTS_LAYERS") || self.objects().iter().any(|object| LocalZPlan::of(object).is_some());
        let layers_to_print = if has_local_z_passes { GCode::collect_all_layers_to_print(self).map_err(thrown_by_step)? } else { Vec::new() };
        let mut layers_to_print_idx = 0;

        // Initialize the wipe tower.
        let mut wipe_tower = WipeTower2::new(
            config,
            self.default_region_config(),
            self.get_plate_index(),
            wipe_volumes.clone(),
            tool_ordering.first_extruder() as usize,
        );

        // Set the extruder & material properties at the wipe tower object.
        // FIDELITY-NOTE: the raft below an object with a mixed filament has that filament's number, which is higher than those
        // the tower knows. The C++ then reads past the end of its filaments and finds what a vector that grew has left there:
        // in most runs the settings of a filament. Here it gets those of the first one, as in every list of the settings.
        let tools = tool_ordering.all_extruders().iter().max().map_or(0, |&last| last as usize + 1);
        for i in 0..number_of_extruders.max(tools) {
            wipe_tower.set_extruder(i, config);
        }

        data.priming = wipe_tower.prime(self.skirt_first_layer_height() as f32, tool_ordering.all_extruders());

        // Lets go through the wipe tower layers and determine pairs of extruder changes for each
        // to pass to wipe_tower (so that it can use it for planning the layout of the tower)
        let last_primed = *tool_ordering.all_extruders().last().ok_or_else(|| Error::Slicing("the prime tower has no filament".to_owned()))?;
        let mut current_extruder_id = last_primed;
        for i in 0..tool_ordering.m_layer_tools.len() {
            let no_tower_above = tool_ordering.m_layer_tools.get(i + 1).is_none_or(|above| above.wipe_tower_partitions == 0);
            let layer_tools = &mut tool_ordering.m_layer_tools[i];
            if !layer_tools.has_wipe_tower {
                continue;
            }
            let first_layer = i == 0;
            let print_z = layer_tools.print_z as f32;
            let layer_height = layer_tools.wipe_tower_layer_height as f32;

            while layers_to_print_idx + 1 < layers_to_print.len() && layers_to_print[layers_to_print_idx].0 + EPSILON < layer_tools.print_z {
                layers_to_print_idx += 1;
            }
            if let Some((_, layers)) = layers_to_print.get(layers_to_print_idx).filter(|(z, _)| (z - layer_tools.print_z).abs() <= EPSILON) {
                for new_tool in self.collect_local_z_wipe_tower_toolchanges(layers, current_extruder_id) {
                    let volume_to_wipe = effective_wipe_tower_volume(config, new_tool as usize);
                    wipe_tower.plan_local_z_toolchange(print_z, layer_height, current_extruder_id as usize, new_tool as usize, volume_to_wipe);
                    current_extruder_id = new_tool;
                }
            }
            let nominal_layer_extruders = rotate_extruders_to_start_with(&layer_tools.extruders, current_extruder_id);

            wipe_tower.plan_toolchange(print_z, layer_height, current_extruder_id as usize, current_extruder_id as usize, 0.);
            for extruder_id in nominal_layer_extruders {
                if !(first_layer && extruder_id == last_primed) && extruder_id == current_extruder_id {
                    continue;
                }
                let mut volume_to_wipe = effective_wipe_tower_volume(config, extruder_id as usize);
                if purge_in_prime_tower {
                    let minimal_purge = config.flow_float("filament_minimal_purge_on_wipe_tower", ConfigFlowDomain::Filament, extruder_id) as f32;
                    volume_to_wipe = wipe_volumes[current_extruder_id as usize][extruder_id as usize]; // total volume to wipe after this toolchange
                    volume_to_wipe = (volume_to_wipe as f64 * config.float("flush_multiplier")) as f32;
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

            layer_tools.ensure_perimeters_infills_order(self);
            if no_tower_above {
                break;
            }
        }

        wipe_tower.set_filament_categories(config.ints("filament_adhesiveness_category").to_vec());

        // Generate the wipe tower layers.
        (data.tool_changes, data.local_z_tool_changes) = wipe_tower.generate_new().map_err(Error::Slicing)?;
        data.depth = wipe_tower.get_depth();
        data.z_and_depth_pairs = wipe_tower.get_z_and_depth_pairs();
        data.local_z_reserve_boxes = wipe_tower.get_local_z_reserve_boxes();
        data.brim_width = wipe_tower.get_brim_width();
        data.height = wipe_tower.get_wipe_tower_height();
        data.bbx = wipe_tower.get_bbx();
        data.rib_offset = wipe_tower.get_rib_offset();

        // Unload the current filament over the purge tower.
        let layer_height = object_config(&self.objects()[0]).float("layer_height");
        let back = &tool_ordering.m_layer_tools[tool_ordering.m_layer_tools.len() - 1];
        if back.wipe_tower_partitions > 0 {
            // The wipe tower goes up to the last layer of the print.
            if wipe_tower.layer_finished() {
                // The wipe tower is printed to the top of the print and it has no space left for the final extruder purge.
                // Lift Z to the next layer.
                wipe_tower.set_layer((back.print_z + layer_height) as f32, layer_height as f32);
            } else {
                // There is yet enough space at this layer of the wipe tower for the final purge.
            }
        } else {
            // The wipe tower does not reach the last print layer, perform the pruge at the last print layer.
            wipe_tower.set_layer(back.print_z as f32, layer_height as f32);
        }
        data.final_purge = Some(wipe_tower.tool_change(None));

        data.used_filament = wipe_tower.get_used_filament();
        data.number_of_toolchanges = wipe_tower.get_number_of_toolchanges();
        made.outer_wall = wipe_tower.get_outer_wall();
        Ok(())
    }

    /// Print.cpp:3038-3071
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

        // Now the stabilization cone.
        let center = Vec2d::new((pts[0].x + pts[2].x) / 2., (pts[0].y + pts[2].y) / 2.);
        let (cone_r, cone_x_scale) =
            get_wipe_tower_cone_base(config.float("prime_tower_width"), data.height as f64, data.depth as f64, config.float("wipe_tower_cone_angle"));
        let r = cone_r + data.brim_width as f64;
        let mut alpha = 0.;
        while alpha < 2. * std::f64::consts::PI {
            let (sin, cos) = crate::gcode::wipe_tower2::writer::sincos(alpha);
            pts.push(Vec2d::new(center.x + r * (cos / cone_x_scale), center.y + r * sin));
            alpha += std::f64::consts::PI / 20.;
        }

        let plate_index = self.get_plate_index();
        let origin = self.get_plate_origin();
        let (sin, cos) = crate::gcode::wipe_tower2::writer::sincos(deg2rad(config.float("wipe_tower_rotation_angle")));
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
