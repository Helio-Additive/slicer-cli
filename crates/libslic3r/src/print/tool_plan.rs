//! The tool ordering of a print whose objects come from a loaded Model: `ToolOrdering` (ToolOrdering.cpp) and
//! `ByObjectPrintData` (ByObjectPrintData.cpp) over the sliced layers of the live print and the `Print` that
//! `Print::apply` made of the Model, and what they write back into the configuration.

use super::{faithful, PrintObject, TowerPlan, TowerWiping, WipeTowerLayerTools};
use crate::custom_g_code::Info;
use crate::extrusion_entity::{ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionPath};
use crate::filament_group::FilamentGroupError;
use crate::gcode::tool_ordering::{
    wiping_entity_id, ObjectMaxLayerHeightInputs, SortAndBuildData, ToolOrdering, ToolOrderingCalibParams, ToolOrderingConfigPtr, ToolOrderingLayer,
    ToolOrderingLayerRegion, ToolOrderingMergePatch, ToolOrderingObject, ToolOrderingObjectOutputs, ToolOrderingPrint, ToolOrderingPrintConfig,
    ToolOrderingPrintObjects,
    ToolOrderingSupportLayer, WipingEntity, WipingExtrusions, WipingLayer, WipingObject, WipingRegion, WipingSupportLayer,
};
use crate::gcode::wipe_tower::{cfg_bools, cfg_floats, cfg_ints, cfg_strings};
use crate::multi_nozzle_utils::{LayeredNozzleGroupResult, NozzleStatusRecorder, UnorderedMapInt};
use std::cell::{OnceCell, RefCell};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;

/// `ToolOrdering(*this, -1, false)` (Print.cpp:4166, 2580) or one ordering per object
/// (`ByObjectPrintData::object_tool_ordering_map`), in the order the objects are printed.
pub(super) enum ToolPlan {
    ByLayer(ToolOrdering),
    ByObject(Vec<ToolOrdering>),
}

/// The height of the tallest path of an entity, which `extrusion_touches_bed` (ToolOrdering.cpp:59-73) compares.
fn tallest(entity: &ExtrusionEntityType) -> f64 {
    let of = |paths: &[ExtrusionPath]| paths.iter().map(|p| p.height).fold(0.0, f64::max);
    match entity {
        ExtrusionEntityType::Path(p) => p.height,
        ExtrusionEntityType::MultiPath(m) => of(&m.paths),
        ExtrusionEntityType::Loop(l) => of(&l.paths),
        ExtrusionEntityType::Collection(c) => c.entities.iter().map(tallest).fold(0.0, f64::max),
    }
}

/// The entities as `ToolOrdering` reads them: the roles in the order they first appear, each with its tallest path. The
/// points of the paths are not read, and a copy of every wall of a print would be as large as the print.
fn outline(entities: &[ExtrusionEntityType]) -> ExtrusionEntityCollection {
    let mut out: Vec<ExtrusionPath> = Vec::new();
    for entity in entities {
        let (role, height) = (super::wiping_role_volume(entity).0, tallest(entity));
        match out.iter_mut().find(|path| path.role == role) {
            Some(path) => path.height = path.height.max(height),
            None => {
                let mut path = ExtrusionPath::new(role);
                path.height = height;
                out.push(path);
            }
        }
    }
    let mut collection = ExtrusionEntityCollection::new();
    collection.entities = out.into_iter().map(ExtrusionEntityType::Path).collect();
    collection
}

fn outlined(entities: &[ExtrusionEntityType]) -> ExtrusionEntityType {
    ExtrusionEntityType::Collection(Box::new(outline(entities)))
}

/// `layerm->perimeters`: one collection per island (PerimeterGenerator.cpp:1340-1342, 1837-1838).
fn perimeters(layerm: &crate::layer::LayerRegion) -> ExtrusionEntityCollection {
    let walls = &layerm.perimeters.entities;
    let mut out = ExtrusionEntityCollection::new();
    let mut islands = layerm.perimeter_islands.iter().map(|(range, _)| range).peekable();
    let mut i = 0;
    while i < walls.len() {
        match islands.next_if(|range| range.start == i) {
            Some(range) => {
                out.entities.push(outlined(&walls[range.clone()]));
                i = range.end.max(i + 1);
            }
            None => {
                out.entities.push(outlined(std::slice::from_ref(&walls[i])));
                i += 1;
            }
        }
    }
    out
}

/// `layerm->fills`: one collection per filled surface.
fn fills(layerm: &crate::layer::LayerRegion) -> ExtrusionEntityCollection {
    let mut out = ExtrusionEntityCollection::new();
    out.entities = layerm
        .fills
        .entities
        .iter()
        .map(|fill| match fill {
            ExtrusionEntityType::Collection(c) => outlined(&c.entities),
            other => outlined(std::slice::from_ref(other)),
        })
        .collect();
    out
}

/// What `ToolOrdering` reads of the print object `applied`, whose layers the live object holds.
fn object_view(key: usize, live: &PrintObject, applied: &faithful::PrintObject, print: &faithful::Print) -> ToolOrderingObject {
    use crate::config::ConfigOptionResolver;
    use crate::gcode::wipe_tower::{cfg_enum, cfg_float};
    let config = applied.config();
    let cfg_bool = |key: &str| config.option(key).and_then(|o| o.get_bool().ok()).unwrap_or(false);
    let filament = |key: &str| cfg_enum(config, key).max(0) as u32;
    let layers = live
        .layers()
        .iter()
        .map(|layer| {
            let regions: Vec<ToolOrderingLayerRegion> = layer
                .regions()
                .iter()
                .map(|layerm| {
                    let region = layerm.region();
                    let volume = region.gradient_volume_id();
                    ToolOrderingLayerRegion {
                        region: region.clone(),
                        gradient_volume_id: volume.valid().then_some(volume.id),
                        perimeters: perimeters(layerm),
                        fills: fills(layerm),
                        raw_slices: layerm.raw_slices.surfaces.iter().map(|s| s.expolygon.clone()).collect(),
                        slices_empty: layerm.slices.surfaces.is_empty(),
                        adaptive_merge_patches: layerm
                            .adaptive_merge_patches
                            .iter()
                            .map(|patch| ToolOrderingMergePatch {
                                group_top: patch.group_top,
                                bottom_idx: patch.bottom_idx,
                                area_empty: patch.area().is_empty(),
                                merged_height: patch.merged_height,
                            })
                            .collect(),
                    }
                })
                .collect();
            ToolOrderingLayer {
                id: layer.id(),
                print_z: layer.print_z,
                height: layer.height,
                has_extrusions: layer.regions().iter().any(|r| r.has_extrusions()),
                regions,
            }
        })
        .collect();
    let support_layers = live
        .support_layers
        .iter()
        .map(|layer| ToolOrderingSupportLayer {
            print_z: layer.print_z,
            support_fills: layer.support_fills.as_ref().map(|f| outline(&f.entities)).unwrap_or_default(),
            // Set only where several nozzle diameters print one plate (SupportLayer, Layer.hpp).
            planned_filament_id: 0,
            planned_interface_filament_id: 0,
            height: layer.height,
            base_slab_height: 0.,
            interface_slab_height: 0.,
        })
        .collect();
    ToolOrderingObject {
        key,
        layers,
        support_layers,
        raft_layers: applied.slicing_parameters().raft_layers(),
        max_layer_height_inputs: ObjectMaxLayerHeightInputs {
            single_diameter_layering_nozzle: print.single_diameter_layering_nozzle(),
            slicing_max_layer_height: applied.slicing_parameters().max_layer_height,
            layer_height: cfg_float(config, "layer_height"),
        },
        printing_region_bridge_flows: applied.all_regions().iter().map(|r| cfg_float(r.borrow().config(), "bridge_flow")).collect(),
        support_filament: filament("support_filament"),
        support_interface_filament: filament("support_interface_filament"),
        support_interface_not_for_body: cfg_bool("support_interface_not_for_body"),
        flush_into_objects: cfg_bool("flush_into_objects"),
        flush_into_infill: cfg_bool("flush_into_infill"),
        flush_into_support: cfg_bool("flush_into_support"),
        line_width: cfg_float(config, "line_width"),
        has_brim: applied.has_brim(),
        object_extruders: applied.object_extruders(print),
    }
}

/// The `Print` of `Print::apply` with the objects' layers, as `ToolOrdering` takes it. The functions that write into the
/// print (`update_filament_maps_to_config`, ...) take `&self`, so it stands behind a cell, and `config()` hands out the
/// configuration of the last of them.
struct AppliedPrint<'a> {
    print: RefCell<&'a mut faithful::Print>,
    objects: Vec<ToolOrderingObject>,
    custom_gcodes: Info,
    full_config: ToolOrderingPrintConfig,
    configs: [OnceCell<ToolOrderingPrintConfig>; 4],
    loaded: Vec<crate::filament_group_utils::NozzleLoadedFilamentInfo>,
    ext_info: Vec<Vec<ToolOrderingPrintConfig>>,
}

impl<'a> AppliedPrint<'a> {
    fn new(print: &'a mut faithful::Print, objects: Vec<ToolOrderingObject>) -> Self {
        let configs: [OnceCell<ToolOrderingPrintConfig>; 4] = Default::default();
        let _ = configs[0].set(print.config().clone());
        AppliedPrint {
            objects,
            custom_gcodes: print.m_model.get_curr_plate_custom_gcodes(),
            full_config: print.full_print_config().clone(),
            configs,
            loaded: Vec::new(),
            ext_info: print.get_extruder_filament_info().clone(),
            print: RefCell::new(print),
        }
    }

    /// `m_config` after a function that wrote into it.
    fn config_changed(&self) {
        let config = self.print.borrow().config().clone();
        for cell in &self.configs {
            if cell.get().is_none() {
                let _ = cell.set(config);
                return;
            }
        }
        unreachable!("the configuration is written once for the nozzle map and once for the grouping");
    }
}

impl ToolOrderingPrint for AppliedPrint<'_> {
    fn config(&self) -> &ToolOrderingPrintConfig {
        self.configs.iter().rev().find_map(|cell| cell.get()).expect("m_config")
    }
    fn full_print_config(&self) -> &ToolOrderingPrintConfig {
        &self.full_config
    }
    fn uses_multiple_nozzle_diameters(&self) -> bool {
        self.print.borrow().uses_multiple_nozzle_diameters()
    }
    fn object_extruders(&self) -> Vec<u32> {
        self.print.borrow().object_extruders()
    }
    fn curr_plate_custom_gcodes(&self) -> &Info {
        &self.custom_gcodes
    }
    fn get_layered_nozzle_group_result(&self) -> Option<Arc<LayeredNozzleGroupResult>> {
        self.print.borrow().get_layered_nozzle_group_result()
    }
    fn get_geometric_unprintable_filaments(&self) -> Vec<BTreeSet<i32>> {
        self.print.borrow().get_geometric_unprintable_filaments()
    }
    fn get_physical_unprintable_filaments(&self, used_filaments: &[u32]) -> Vec<BTreeSet<i32>> {
        self.print.borrow().get_physical_unprintable_filaments(used_filaments)
    }
    fn get_filament_unprintable_flow(&self, used_filaments: &[u32]) -> BTreeMap<i32, BTreeSet<crate::extruder::NozzleVolumeType>> {
        self.print
            .borrow()
            .get_filament_unprintable_flow(used_filaments)
            .into_iter()
            .map(|(filament, volumes)| (filament, volumes.into_iter().map(|volume| crate::extruder::NozzleVolumeType::from_i32(volume as i32)).collect()))
            .collect()
    }
    fn calib_params(&self) -> ToolOrderingCalibParams {
        // Print.hpp:1183. The front end's calibrations name no Bowden extruder (`has_bowden_extruder` stays false).
        self.print.borrow().m_calib_params.as_ref().map_or_else(ToolOrderingCalibParams::default, |params| ToolOrderingCalibParams {
            extruder_id: params.extruder_id as _,
            has_bowden_extruder: false,
            mode: params.mode,
        })
    }
    fn get_extruder_filament_info(&self) -> &[Vec<ToolOrderingPrintConfig>] {
        &self.ext_info
    }
    fn get_filament_usage_type(&self) -> Vec<crate::filament_group_utils::FilamentUsageType> {
        use crate::filament_group_utils::FilamentUsageType as Out;
        use crate::print_config::enums::FilamentUsageType as In;
        let of = |usage| match usage {
            In::SupportOnly => Out::SupportOnly,
            In::ModelOnly => Out::ModelOnly,
            In::Hybrid => Out::Hybrid,
        };
        self.print.borrow().get_filament_usage_type().into_iter().map(of).collect()
    }
    fn get_filament_print_time(&self) -> UnorderedMapInt<UnorderedMapInt<f64>> {
        let time = self.print.borrow().get_filament_print_time();
        let mut out = UnorderedMapInt::new();
        for (filament, per_extruder) in time.iter().collect::<BTreeMap<_, _>>() {
            let mut extruders = UnorderedMapInt::new();
            for (extruder, seconds) in per_extruder.iter().collect::<BTreeMap<_, _>>() {
                extruders.insert(*extruder, *seconds);
            }
            out.insert(*filament, extruders);
        }
        out
    }
    fn get_nozzle_loaded_filament_info(&self) -> &[crate::filament_group_utils::NozzleLoadedFilamentInfo] {
        // What the printer holds comes from the desktop application's device; the command line has none.
        &self.loaded
    }
    fn is_dynamic_group_reorder(&self) -> bool {
        self.print.borrow().is_dynamic_group_reorder()
    }
    fn is_sequential_print(&self) -> bool {
        self.print.borrow().is_sequential_print()
    }
    fn resolve_manual_nozzle_map(&self, used_filaments: &[u32]) -> Result<(), crate::exception::RuntimeError> {
        self.print.borrow_mut().resolve_manual_nozzle_map(used_filaments)?;
        self.config_changed();
        Ok(())
    }
    fn set_nozzle_group_result(&self, result: Arc<LayeredNozzleGroupResult>) {
        self.print.borrow_mut().set_nozzle_group_result(Some(result));
    }
    fn update_filament_maps_to_config(&self, f_maps: Vec<i32>, f_volume_maps: Vec<i32>, f_nozzle_maps: Vec<i32>) {
        self.print.borrow_mut().update_filament_maps_to_config(f_maps, f_volume_maps, f_nozzle_maps);
        self.config_changed();
    }
    fn update_to_config_by_nozzle_group_result(&self, result: &LayeredNozzleGroupResult) {
        self.print.borrow_mut().update_to_config_by_nozzle_group_result(result);
        self.config_changed();
    }
}

impl ToolOrderingPrintObjects for AppliedPrint<'_> {
    fn as_tool_ordering_print(&self) -> &dyn ToolOrderingPrint {
        self
    }
    fn objects(&self) -> Vec<&ToolOrderingObject> {
        self.objects.iter().collect()
    }
    fn has_skirt(&self) -> bool {
        self.print.borrow().has_skirt()
    }
    fn extruders(&self) -> Vec<u32> {
        self.print.borrow().extruders(false)
    }
    fn nozzle_diameter_for_filament(&self, filament: u32) -> f32 {
        faithful::nozzle_diameter_for_filament(self.config(), filament)
    }
}

/// The errors `Print::process` throws here.
fn process_error(error: FilamentGroupError) -> crate::Error {
    match error {
        FilamentGroupError::Runtime(e) => crate::Error::ProcessRuntime(e),
        FilamentGroupError::Group(e) => crate::Error::Process(crate::app_slice::ExportSlicingError {
            kind: "N6Slic3r18FilamentGroupUtils22FilamentGroupExceptionE",
            message: e.to_string(),
        }),
        FilamentGroupError::OutOfRange(message) => crate::Error::Process(crate::app_slice::ExportSlicingError { kind: "St12out_of_range", message }),
    }
}

/// Print.cpp:2546-2575: the filaments an extruder cannot reach, and how long each filament prints on each extruder.
fn measure_objects(print: &mut faithful::Print, live: &mut [PrintObject], first_of: &[usize]) {
    let mut geometric_unprintables: Vec<BTreeSet<i32>> = vec![BTreeSet::new(); cfg_floats(print.config(), "nozzle_diameter").len()];
    let mut filament_print_time: HashMap<i32, HashMap<i32, f64>> = HashMap::new();
    for (k, &first) in first_of.iter().enumerate() {
        // The two functions read `m_layers`: the live object's layers, lent for the time of the call.
        let mut object = print.m_objects.remove(k);
        std::mem::swap(&mut object.m_layers, &mut live[first].layers);
        for (idx, filaments) in object.detect_extruder_geometric_unprintables(print).into_iter().enumerate() {
            if let Some(all) = geometric_unprintables.get_mut(idx) {
                all.extend(filaments);
            }
        }
        // Print.cpp:2555: a calibration has no print times.
        let calibrates = print.m_calib_params.as_ref().is_some_and(|params| params.mode != crate::calib::CalibMode::None);
        let times = if calibrates { HashMap::new() } else { object.calc_estimated_filament_print_time(print) };
        for (filament, extruder_time) in times {
            for (extruder, time) in extruder_time {
                *filament_print_time.entry(filament).or_default().entry(extruder).or_insert(0.0) += time;
            }
        }
        std::mem::swap(&mut object.m_layers, &mut live[first].layers);
        print.m_objects.insert(k, object);
    }
    print.set_geometric_unprintable_filaments(geometric_unprintables);
    print.set_filament_print_time(filament_print_time);
}

/// ByObjectPrintData.cpp:61-84 `ByObjectPrintData::collect_filament_data`
fn collect_filament_data(print: &AppliedPrint<'_>, order: &[usize]) -> Vec<Vec<u32>> {
    let is_mixed: Vec<u8> = cfg_bools(print.config(), "filament_is_mixed").iter().map(|&b| b as u8).collect();
    let components = cfg_strings(print.config(), "filament_mixed_components");
    let mut all_filaments = Vec::new();
    for &k in order {
        let (ordering, _) = ToolOrdering::from_object(&print.objects[k], print, u32::MAX, false);
        for lt in ordering.layer_tools() {
            all_filaments.push(if is_mixed.iter().any(|&m| m != 0) {
                crate::filament_mixer::expand_mixed_filaments(&lt.extruders, &is_mixed, &components)
            } else {
                lt.extruders.clone()
            });
        }
    }
    all_filaments
}

/// ByObjectPrintData.cpp:86-206 `ByObjectPrintData::build`, for a print without the dynamic nozzle map: that one is
/// refused by name, since the groups it makes for each object are put together in a way of their own (137-191).
fn by_object(
    print: &AppliedPrint<'_>, order: &[usize],
) -> Result<(Vec<ToolOrdering>, Vec<ToolOrderingObjectOutputs>), FilamentGroupError> {
    use crate::filament_group_utils::update_used_filament_values;
    use crate::print_config::enums::FilamentMapMode;
    let runtime = |text: &str| FilamentGroupError::Runtime(crate::exception::RuntimeError::new(text.to_owned()));
    if print.is_dynamic_group_reorder() {
        return Err(runtime("Printing by object with a filament switcher is not supported by this program. Use slicer_cli."));
    }
    let all_filaments = collect_filament_data(print, order);
    let used_filaments = crate::filament_group::collect_sorted_used_filaments(&all_filaments);
    print.resolve_manual_nozzle_map(&used_filaments).map_err(FilamentGroupError::Runtime)?;
    let physical_unprintables = print.get_physical_unprintable_filaments(&used_filaments);
    let mut geometric_unprintables = print.get_geometric_unprintable_filaments();
    let is_mixed: Vec<u8> = cfg_bools(print.config(), "filament_is_mixed").iter().map(|&b| b as u8).collect();
    if is_mixed.iter().any(|&m| m != 0) {
        crate::filament_mixer::expand_mixed_slots_in_unprintables(
            &mut geometric_unprintables,
            &is_mixed,
            &cfg_strings(print.config(), "filament_mixed_components"),
        );
    }
    let filament_unprintable_volumes = print.get_filament_unprintable_flow(&used_filaments);
    let map_mode = print.print.borrow().get_filament_map_mode();
    let group_result = ToolOrdering::get_recommended_filament_maps(
        print,
        &all_filaments,
        map_mode,
        &physical_unprintables,
        &geometric_unprintables,
        &filament_unprintable_volumes,
        &UnorderedMapInt::new(),
    )?;
    print.set_nozzle_group_result(Arc::new(group_result.clone()));

    let mut last_filament_id = u32::MAX;
    let mut nozzle_status = NozzleStatusRecorder::new();
    let mut orderings = Vec::with_capacity(order.len());
    let mut object_outputs = Vec::with_capacity(order.len());
    for &k in order {
        let object = &print.objects[k];
        let (mut ordering, outputs) = ToolOrdering::from_object(object, print, last_filament_id, false);
        object_outputs.push(outputs);
        ordering.set_nozzle_status(&nozzle_status);
        SortAndBuildData::<(&ToolOrderingObject, &dyn ToolOrderingPrintObjects)>::sort_and_build_data(
            &mut ordering,
            (object, print),
            last_filament_id,
            false,
        )?;
        nozzle_status.assign_from(ordering.get_nozzle_status());
        if let Some(last) = ordering.last_extruder() {
            last_filament_id = last;
        }
        orderings.push(ordering);
    }

    if group_result.is_support_dynamic_nozzle_map() {
        print.update_to_config_by_nozzle_group_result(&group_result);
    } else {
        let config = print.config();
        let keep_user_nozzle_map = config.opt_bool("handle_hotend_as_extruder") && map_mode == FilamentMapMode::FmmNozzleManual;
        let used = group_result.get_used_filaments();
        let f_maps = update_used_filament_values(&cfg_ints(config, "filament_map"), &group_result.get_extruder_map(false, -1), &used)
            .map_err(FilamentGroupError::Runtime)?;
        let f_volume_maps =
            update_used_filament_values(&cfg_ints(config, "filament_volume_map"), &group_result.get_volume_map(-1), &used)
                .map_err(FilamentGroupError::Runtime)?;
        let f_nozzle_maps = if keep_user_nozzle_map { cfg_ints(config, "filament_nozzle_map") } else { group_result.get_nozzle_map(-1) };
        print.update_filament_maps_to_config(f_maps, f_volume_maps, f_nozzle_maps);
    }
    Ok((orderings, object_outputs))
}

/// What the tool ordering writes into the print objects (ToolOrdering.cpp:1108-1110).
fn write_object_outputs(print: &mut faithful::Print, outputs: Vec<ToolOrderingObjectOutputs>) {
    for (object, output) in print.m_objects.iter_mut().zip(outputs) {
        object.object_first_layer_wall_extruders = output.object_first_layer_wall_extruders;
        object.object_brim_filament = output.object_brim_filament;
        object.object_brim_print_z = output.object_brim_print_z;
        object.support_filament_ranks = output.support_filament_ranks;
    }
}

/// Print.cpp:2546-2590 (the wipe tower step up to the tower itself) and 2637-2638 for a print by object. `first_of[k]` is
/// the live object with the layers of `print.m_objects[k]`.
pub(super) fn plan(print: &mut faithful::Print, live: &mut [PrintObject], first_of: &[usize]) -> crate::Result<ToolPlan> {
    measure_objects(print, live, first_of);
    print.set_nozzle_group_result(None);
    let objects = first_of.iter().enumerate().map(|(k, &first)| object_view(k, &live[first], &print.m_objects[k], print)).collect();
    let by_objects = print.is_sequential_print();
    let applied = AppliedPrint::new(print, objects);
    if by_objects {
        // Print.cpp:5500 `sort_object_instances_by_model_order`: the objects in the order of the model.
        let order: Vec<usize> = (0..first_of.len()).collect();
        let (orderings, outputs) = by_object(&applied, &order).map_err(process_error)?;
        write_object_outputs(print, outputs);
        return Ok(ToolPlan::ByObject(orderings));
    }
    let config = ToolOrderingConfigPtr(Arc::new(applied.config().clone()));
    let (mut ordering, outputs) = ToolOrdering::from_print(&applied, config, u32::MAX, false);
    SortAndBuildData::<&dyn ToolOrderingPrintObjects>::sort_and_build_data(&mut ordering, &applied, u32::MAX, false).map_err(process_error)?;
    if ordering.is_empty() || ordering.last_extruder().is_none() {
        return Err(crate::Error::Process(crate::app_slice::ExportSlicingError {
            kind: crate::app_slice::ExportSlicingError::SLICING_ERROR,
            message: "The print is empty. The model is not printable with current print settings.".to_owned(),
        }));
    }
    write_object_outputs(print, outputs);
    Ok(ToolPlan::ByLayer(ordering))
}

/// Print.cpp:2672, GCode.cpp:3262 `tool_ordering.assign_custom_gcodes(print)`: the plate's pauses, colour changes and
/// custom G-code on the layers they come before. It reads the print only, not the objects' layers.
pub(super) fn assign_custom_gcodes(print: &mut faithful::Print, ordering: &mut ToolOrdering) {
    let applied = AppliedPrint::new(print, Vec::new());
    crate::gcode::tool_ordering::ToolOrderingCpp::assign_custom_gcodes(ordering, &applied);
}

/// The tools of each layer as the export walks them.
fn layer_tools_of(ordering: &ToolOrdering) -> Vec<(f64, Vec<usize>)> {
    ordering.layer_tools().iter().map(|lt| (lt.print_z, lt.extruders.iter().map(|&e| e as usize).collect())).collect()
}

/// The wiping into the print's own extrusions, on the layers of the tool ordering (`LayerTools::wiping_extrusions()`),
/// and the overrides of each layer as the export reads them, by live object.
struct FlushIntoPrint<'a> {
    ordering: &'a mut ToolOrdering,
    print: &'a faithful::Print,
    live: &'a [PrintObject],
    /// The live objects of each print object: one per instance.
    copies: Vec<Vec<usize>>,
    objects: Vec<WipingObject>,
    extruders: Vec<u32>,
    layer: usize,
    filament_soluble: Vec<bool>,
    filament_is_support: Vec<bool>,
    is_infill_first: bool,
    layer_overrides: Vec<(f64, Vec<HashMap<(usize, usize), usize>>)>,
    support_overrides: Vec<(f64, Vec<(i32, i32)>)>,
}

impl<'a> FlushIntoPrint<'a> {
    fn new(ordering: &'a mut ToolOrdering, print: &'a faithful::Print, live: &'a [PrintObject], applied_objects: &[usize]) -> Self {
        use crate::config::ConfigOptionResolver;
        let copies = (0..print.m_objects.len())
            .map(|k| applied_objects.iter().enumerate().filter(|&(_, &object)| object == k).map(|(at, _)| at).collect())
            .collect();
        FlushIntoPrint {
            ordering,
            print,
            live,
            copies,
            objects: Vec::new(),
            extruders: Vec::new(),
            layer: 0,
            filament_soluble: cfg_bools(print.config(), "filament_soluble"),
            filament_is_support: cfg_bools(print.config(), "filament_is_support"),
            is_infill_first: print.config().option("is_infill_first").and_then(|o| o.get_bool().ok()).unwrap_or(false),
            layer_overrides: Vec::new(),
            support_overrides: Vec::new(),
        }
    }

    /// What `mark_wiping_extrusions` and `ensure_perimeters_infills_order` (ToolOrdering.cpp:3906-4117) read of the print
    /// object `k` at the layer `li`.
    fn object_at(&self, k: usize, li: usize) -> WipingObject {
        let layer_tools = &self.ordering.layer_tools()[li];
        let at = |print_z: f64| (print_z - layer_tools.print_z).abs() < crate::libslic3r::EPSILON;
        let live = &self.live[self.copies[k][0]];
        let view = object_settings(&self.print.m_objects[k]);
        let entities = |id_base: u64, entities: &[ExtrusionEntityType], region: &crate::print_region::PrintRegion| {
            entities
                .iter()
                .enumerate()
                .map(|(i, entity)| {
                    let (role, total_volume) = super::wiping_role_volume(entity);
                    let extruder = match entity {
                        ExtrusionEntityType::Collection(c) => layer_tools.extruder(c, region),
                        other => layer_tools.extruder(&outline(std::slice::from_ref(other)), region),
                    };
                    WipingEntity { id: id_base | i as u64, role, total_volume, extruder }
                })
                .collect::<Vec<_>>()
        };
        let regions = live.layers().iter().find(|layer| at(layer.print_z)).map(|layer| {
            layer
                .regions()
                .iter()
                .enumerate()
                .map(|(region_id, layerm)| {
                    let region = layerm.region();
                    let id_base = |walls: bool| wiping_entity_id(region_id, 0, walls);
                    WipingRegion {
                        wall_filament: layer_tools.wall_filament(region.config().wall_filament as u32),
                        sparse_infill_filament: layer_tools.sparse_infill_filament(region.config().sparse_infill_filament as u32),
                        fills: entities(id_base(false), &layerm.fills.entities, region),
                        // Read with flush_into_objects only.
                        perimeters: if view.flush_into_objects {
                            entities(id_base(true), &layerm.perimeter_island_collections().entities, region)
                        } else {
                            Vec::new()
                        },
                    }
                })
                .collect()
        });
        let support_layer = live.support_layers.iter().find(|layer| at(layer.print_z)).map(|layer| WipingSupportLayer {
            planned_filament_id: 0,
            planned_interface_filament_id: 0,
            entities: layer.support_fills.iter().flat_map(|fills| fills.entities.iter().map(super::wiping_role_volume)).collect(),
        });
        WipingObject { id: k as u64, num_of_copies: self.copies[k].len(), regions, support_layer, ..view }
    }

    /// The wiping extrusions of the layer `li` beside what they read of the print.
    fn with_layer<R>(&mut self, li: usize, f: impl FnOnce(&mut WipingExtrusions, &WipingLayer) -> R) -> R {
        use crate::gcode::wipe_tower::get_at;
        let (soluble, is_support) = (&self.filament_soluble, &self.filament_is_support);
        let filament_soluble = |f: u32| get_at(soluble, f as usize);
        let filament_is_support = |f: u32| get_at(is_support, f as usize);
        let layer = WipingLayer {
            objects: &self.objects,
            extruders: &self.extruders,
            filament_soluble: &filament_soluble,
            filament_is_support: &filament_is_support,
            is_infill_first: self.is_infill_first,
        };
        f(self.ordering.layer_tools_mut()[li].wiping_extrusions_mut(), &layer)
    }
}

/// The settings of a print object that the wiping reads.
fn object_settings(object: &faithful::PrintObject) -> WipingObject {
    use crate::config::ConfigOptionResolver;
    let config = object.config();
    let flag = |key: &str| config.option(key).and_then(|o| o.get_bool().ok()).unwrap_or(false);
    let filament = |key: &str| config.option(key).and_then(|o| o.get_int().ok()).unwrap_or(0);
    WipingObject {
        flush_into_objects: flag("flush_into_objects"),
        flush_into_infill: flag("flush_into_infill"),
        flush_into_support: flag("flush_into_support"),
        support_filament: filament("support_filament"),
        support_interface_filament: filament("support_interface_filament"),
        support_interface_not_for_body: flag("support_interface_not_for_body"),
        support_filament_ranks: object.support_filament_ranks.clone(),
        ..Default::default()
    }
}

impl TowerWiping for FlushIntoPrint<'_> {
    fn begin_layer(&mut self, li: usize, layer_tools: &WipeTowerLayerTools) {
        self.extruders.clone_from(&layer_tools.extruders);
        self.objects = (0..self.copies.len()).map(|k| self.object_at(k, li)).collect();
        self.layer = li;
    }

    fn mark_wiping_extrusions(&mut self, old_filament_id: u32, filament_id: u32, volume_to_purge: f32) -> f32 {
        self.with_layer(self.layer, |wiping, layer| wiping.mark_wiping_extrusions(layer, old_filament_id, filament_id, volume_to_purge))
    }

    fn end_layer(&mut self, li: usize) {
        self.with_layer(li, |wiping, layer| wiping.ensure_perimeters_infills_order(layer));
        let layer_tools = &self.ordering.layer_tools()[li];
        let wiping = layer_tools.wiping_extrusions();
        if !wiping.is_anything_overridden() {
            return;
        }
        let mut fills = vec![HashMap::new(); self.live.len()];
        let mut supports = vec![(-1, -1); self.live.len()];
        for (object, copies) in self.objects.iter().zip(&self.copies) {
            for (copy, &at) in copies.iter().enumerate() {
                supports[at] =
                    (wiping.get_support_extruder_overrides(object.id), wiping.get_support_interface_extruder_overrides(object.id));
                for fill in object.regions.iter().flatten().flat_map(|region| &region.fills) {
                    if let Some(filament) = wiping.entity_override(fill.id, object.id, copy) {
                        fills[at].insert(((fill.id >> 32) as usize, (fill.id & 0xffff_ffff) as usize), filament as usize);
                    }
                }
            }
        }
        self.layer_overrides.push((layer_tools.print_z, fills));
        self.support_overrides.push((layer_tools.print_z, supports));
    }
}

/// The fields of `LayerTools` that the wipe tower reads.
fn tower_layer_tools(ordering: &ToolOrdering) -> Vec<WipeTowerLayerTools> {
    ordering
        .layer_tools()
        .iter()
        .map(|lt| WipeTowerLayerTools {
            print_z: lt.print_z,
            has_object: lt.has_object,
            has_support: lt.has_support,
            extruders: lt.extruders.clone(),
            has_wipe_tower: lt.has_wipe_tower,
            wipe_tower_partitions: lt.wipe_tower_partitions,
            wipe_tower_layer_height: lt.wipe_tower_layer_height,
        })
        .collect()
}

impl super::Print {
    /// The wipe tower step of `Print::process` (Print.cpp:2543-2590) and the tool ordering of the skirt and brim step
    /// (2637-2676) for objects that come from a loaded Model. `applied` is the `Print` of `Print::apply`; what the
    /// grouping writes into its configuration is taken over by this print.
    pub(super) fn plan_tools(&mut self, applied: &mut faithful::Print) -> crate::Result<()> {
        let first_of: Vec<usize> = (0..applied.m_objects.len())
            .map(|k| self.applied_objects.iter().position(|&object| object == k).expect("a live object for every print object"))
            .collect();
        let before = applied.config().clone();
        if applied.is_sequential_print() {
            self.tell_skirt_brim();
        }
        let plan = plan(applied, &mut self.objects, &first_of)?;
        self.take_regrouped_config(&before, applied)?;
        self.nozzle_group_result = applied.get_layered_nozzle_group_result();
        match plan {
            ToolPlan::ByObject(orderings) => {
                let tools: Vec<_> = orderings.iter().map(layer_tools_of).collect();
                self.by_object_layer_tools = self.applied_objects.iter().map(|&object| tools[object].clone()).collect();
                self.planned_tools = orderings;
            }
            ToolPlan::ByLayer(mut ordering) => {
                if applied.has_wipe_tower() && ordering.has_wipe_tower() {
                    self.make_planned_wipe_tower(applied, &mut ordering, &first_of);
                }
                assign_custom_gcodes(applied, &mut ordering);
                self.optimized_layer_tools = layer_tools_of(&ordering);
                self.planned_tools = vec![ordering];
            }
        }
        Ok(())
    }

    /// `Print::_make_wipe_tower` (Print.cpp:4173-4397) over `ordering`.
    fn make_planned_wipe_tower(&mut self, applied: &mut faithful::Print, ordering: &mut ToolOrdering, first_of: &[usize]) {
        use crate::config::ConfigOptionResolver;
        use crate::gcode::wipe_tower::cfg_float;
        // :4173-4176
        let foundation_required = ordering.front().is_some_and(|lt| lt.has_object || lt.has_support);
        self.insert_virtual_support_layers(ordering);

        let layer_tools = tower_layer_tools(ordering);
        self.wipe_tower_layers_with_tower = layer_tools.iter().filter(|lt| lt.has_wipe_tower).map(|lt| lt.print_z).collect();
        let front = &applied.m_objects[0];
        let plan = TowerPlan {
            layer_tools,
            first_extruder: ordering.first_extruder().unwrap_or(u32::MAX),
            all_extruders: ordering.all_extruders().to_vec(),
            foundation_required,
            first_layer_flow_ratio: cfg_float(applied.default_region_config(), "initial_layer_flow_ratio") as f32,
            multi_diameter_print: applied.uses_multiple_nozzle_diameters(),
            single_diameter_layering_nozzle: applied.single_diameter_layering_nozzle(),
            grid_layer_height: front.slicing_parameters().layer_height,
            layer_height: front.config().option("layer_height").and_then(|o| o.get_float().ok()).unwrap_or(0.),
        };
        // The printable polygon the extruders share is read from it.
        let _ = self.full_print_config_from_raw_settings();
        let mut wiping = FlushIntoPrint::new(ordering, applied, &self.objects, &self.applied_objects);
        let wipe_tower = self.plan_wipe_tower(applied.config(), applied.full_print_config(), &plan, &mut wiping);
        let FlushIntoPrint { layer_overrides, support_overrides, .. } = wiping;
        self.wiping_layer_overrides = layer_overrides.iter().map(|(z, fills)| (*z, fills[first_of[0]].clone())).collect();
        self.wiping_support_overrides = support_overrides.iter().map(|(z, supports)| (*z, supports[first_of[0]])).collect();
        self.wiping_layer_overrides_several = layer_overrides;
        self.wiping_support_overrides_several = support_overrides;

        let seeded = self.generate_wipe_tower(applied.config(), plan, wipe_tower);
        if let Some((data, mut fake)) = self.planned_tower.take() {
            let [x, y, _] = applied.get_plate_origin();
            let scale = crate::libslic3r::scaling_factor();
            fake.plate_origin = [x / scale, y / scale];
            applied.m_wipe_tower_data = data;
            applied.m_fake_wipe_tower = fake;
        }
        // Print.cpp:4148-4155 `seed_emitted_tower_foundation`
        if let Some(&filament) = seeded.iter().find(|lt| lt.has_wipe_tower).and_then(|lt| lt.extruders.first()) {
            ordering.seed_first_tower_layer(filament);
        }
    }

    /// Print.cpp:4178-4210: a layer of the tower that prints neither object nor support gets a support layer of its own
    /// in the first print object, so that the export visits it.
    fn insert_virtual_support_layers(&mut self, ordering: &mut ToolOrdering) {
        const EPSILON: f64 = crate::libslic3r::EPSILON;
        let mut inserted = Vec::new();
        let mut at = 0;
        let mut previous_z = 0.;
        let front = self.applied_objects.iter().position(|&object| object == 0).expect("the first print object");
        for lt in ordering.layer_tools_mut() {
            let height = lt.print_z - std::mem::replace(&mut previous_z, lt.print_z);
            if !(lt.has_wipe_tower && !lt.has_object && !lt.has_support) {
                continue;
            }
            lt.has_support = true;
            let support_layers = &mut self.objects[front].support_layers;
            while support_layers.get(at).is_some_and(|layer| layer.print_z + EPSILON < lt.print_z) {
                at += 1;
            }
            if !support_layers.get(at).is_some_and(|layer| (layer.print_z - lt.print_z).abs() < EPSILON) {
                let layer = crate::layer::Layer::new(usize::MAX, front, height, lt.print_z, lt.print_z - 0.5 * height);
                support_layers.insert(at, layer.clone());
                inserted.push((at, layer));
            }
            at += 1;
        }
        // The other instances of the first print object have the same support layers.
        for (copy, _) in self.applied_objects.iter().enumerate().filter(|&(copy, &object)| object == 0 && copy != front) {
            for (at, layer) in &inserted {
                self.objects[copy].support_layers.insert(*at, layer.clone());
            }
        }
    }

    /// What `Print::update_filament_maps_to_config` (Print.cpp:3241-3320) and
    /// `update_to_config_by_nozzle_group_result` (3347-3400) changed in `m_config`, into the settings and the typed
    /// configuration of this print. The settings block makes the values of each filament from the maps by itself.
    fn take_regrouped_config(&mut self, before: &ToolOrderingPrintConfig, applied: &faithful::Print) -> crate::Result<()> {
        use crate::app_slice::{load_bambustudio_settings, write_changed_settings};
        let error = |e: &dyn std::fmt::Display| crate::Error::Config(e.to_string());
        let after = applied.config();
        let changed = before.diff(after).map_err(|e| error(&e))?;
        let (before, changed) = (named_options(before, &changed).map_err(|e| error(&e))?, named_options(after, &changed).map_err(|e| error(&e))?);
        if let Some(settings) = self.raw_settings.as_mut() {
            let (old, _, _) = load_bambustudio_settings(settings).map_err(|e| error(&e))?;
            write_changed_settings(settings, &before, &changed);
            let (new, _, _) = load_bambustudio_settings(settings).map_err(|e| error(&e))?;
            let as_json = |config: &crate::print_config::PrintConfig| serde_json::to_value(config).map_err(|e| error(&e));
            let (old, new, mut own) = (as_json(&old)?, as_json(&new)?, as_json(&self.config)?);
            for (key, value) in new.as_object().into_iter().flatten() {
                if old.get(key) != Some(value) {
                    own[key] = value.clone();
                }
            }
            let engine_options = std::mem::take(&mut self.config.engine_options);
            self.config = serde_json::from_value(own).map_err(|e| error(&e))?;
            // Not part of the serialized form.
            self.config.engine_options = engine_options;
        }
        if let Some(block) = self.config_block_settings.as_mut() {
            for key in ["filament_map", "filament_volume_map", "filament_nozzle_map", "filament_map_2"] {
                let only = |values: Vec<i32>| {
                    let mut config = ToolOrderingPrintConfig::new();
                    config.set_key_value(key, Box::new(crate::config::ConfigOptionInts::from_values(values)));
                    config
                };
                write_changed_settings(block, &only(Vec::new()), &only(cfg_ints(after, key)));
            }
        }
        self.full_print_config = None;
        let config = Arc::new(self.config.clone());
        for object in &mut self.objects {
            object.set_print_config(config.clone());
        }
        Ok(())
    }
}

/// The options `keys` of `config`. An option of a static class does not know the names of its enumeration, so each is made
/// from its definition.
fn named_options(config: &ToolOrderingPrintConfig, keys: &[String]) -> crate::config::CfgResult<ToolOrderingPrintConfig> {
    use crate::config::ConfigOptionResolver;
    let mut out = ToolOrderingPrintConfig::new();
    for key in keys {
        let (Some(option), Some(def)) = (config.option(key), crate::print_config::config_def::print_config_def().get(key)) else { continue };
        let mut named = def.create_default_option()?;
        named.set(option)?;
        out.set_key_value(key, named);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::extrusion_entity::ExtrusionRole;

    fn path(role: ExtrusionRole, height: f64) -> ExtrusionEntityType {
        let mut path = ExtrusionPath::new(role);
        path.height = height;
        ExtrusionEntityType::Path(path)
    }

    #[test]
    fn an_outline_keeps_the_roles_and_the_tallest_path_of_each() {
        let entities = [path(ExtrusionRole::Perimeter, 0.2), path(ExtrusionRole::GapFill, 0.2), path(ExtrusionRole::Perimeter, 0.3)];
        let out = outline(&entities);
        assert_eq!(out.entities.len(), 2);
        assert_eq!(out.role(), ExtrusionRole::Mixed);
        assert_eq!(tallest(&out.entities[0]), 0.3);
        assert_eq!(outline(&entities[..1]).role(), ExtrusionRole::Perimeter);
        assert!(outline(&[]).entities.is_empty());
    }
}
