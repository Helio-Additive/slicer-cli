//! The last steps of a print whose objects come from a loaded Model: the skirt and the brim (Print.cpp:2609-2778) and
//! the export (`Print::export_gcode`, Print.cpp:2834-2867), on the `Print` that `Print::apply` made.
//!
//! The slicing steps run on the live objects, one for each instance. The steps here take the layers of the first live
//! object of every print object.

use super::{faithful, skirt_brim, PrintObject};
use crate::app_slice::run_exports::{ExportedPlate, FirstLayerBox};
use crate::config_access::ConfigAccess;
use crate::extrusion_entity::ExtrusionEntityType;
use crate::g_code::do_export::PlannedTools;
use crate::g_code::gcode_class::{sort_object_instances_by_model_order, GCode};
use crate::gcode::g_code_processor::GCodeProcessorResult;
use crate::gcode::seam_placer::{SeamPlacer, SeamPlacerConfig, SeamPosition, SeamPositionMode};
use crate::layer::{Layer, LayerRegion};
use crate::object_id::ObjectID;
use std::collections::BTreeMap;

/// GCODE_CLASS_EXPORT (faithful): the class `GCode` (GCode.cpp) writes the G-code of a project. `=0`: the export of the
/// prints that come from model files.
pub(super) fn class_exports() -> bool {
    crate::faithful_gate("GCODE_CLASS_EXPORT")
}

/// SUPPORT_LAYER_WITHOUT_SLICES (faithful): a `SupportLayer` has islands and no `lslices`; the supports fill
/// `support_islands` alone (SupportCommon.cpp, TreeSupport.cpp 4342), and `get_boundary` of the travel planner starts
/// from nothing on one (AvoidCrossingPerimeters.cpp 1119). `=0`: the islands stay in `lslices` too, as the live layer
/// has them.
fn support_layer_without_slices() -> bool {
    crate::faithful_gate("SUPPORT_LAYER_WITHOUT_SLICES")
}

/// A support layer of a live object as the `SupportLayer` of the print object `object`.
fn support_layer(id: usize, object: usize, mut live: Layer) -> faithful::SupportLayer {
    let mut layer = faithful::SupportLayer::new(id, live.support_interface_id, object, live.height, live.print_z, live.slice_z);
    layer.support_fills = live.support_fills.take().unwrap_or_default();
    if support_layer_without_slices() {
        layer.support_islands = std::mem::take(&mut live.lslices);
    } else {
        layer.support_islands.clone_from(&live.lslices);
    }
    layer.layer = live;
    layer
}

pub(super) fn live_support_layer(layer: faithful::SupportLayer) -> Layer {
    let faithful::SupportLayer { mut layer, support_fills, support_islands, .. } = layer;
    layer.support_fills = Some(support_fills);
    if support_layer_without_slices() {
        // The live support layer keeps its islands in `lslices`.
        layer.lslices = support_islands;
    }
    layer
}

/// The walls of a region as `LayerRegion::perimeters` of the C++ holds them: a collection for each island, every wall
/// with its cooling node (Layer.cpp:550-574).
fn nest_perimeters(layerm: &mut LayerRegion) {
    for (entity, &node) in layerm.perimeters.entities.iter_mut().zip(&layerm.entity_cooling_nodes) {
        let path = match entity {
            ExtrusionEntityType::Path(path) => Some(path),
            ExtrusionEntityType::MultiPath(multi_path) => multi_path.paths.first_mut(),
            ExtrusionEntityType::Loop(r#loop) => r#loop.paths.first_mut(),
            _ => None,
        };
        if let Some(path) = path {
            path.set_cooling_node(node);
        }
    }
    layerm.perimeters = layerm.perimeter_island_collections();
    layerm.perimeter_islands.clear();
}

/// SeamPlacer.cpp:1395 `SeamPlacer::init` for one object.
fn seam_placer(object: &PrintObject, print_in_clockwise: bool) -> SeamPlacer {
    let (mode, position) = match object.config.seam_position {
        crate::print_config::SeamPosition::Nearest => (SeamPositionMode::Nearest, SeamPosition::spNearest),
        crate::print_config::SeamPosition::Aligned => (SeamPositionMode::Aligned, SeamPosition::spAligned),
        crate::print_config::SeamPosition::Rear => (SeamPositionMode::Rear, SeamPosition::spRear),
        crate::print_config::SeamPosition::Random => (SeamPositionMode::Random, SeamPosition::spRandom),
    };
    let mut placer = SeamPlacer::new(SeamPlacerConfig { seam_position: mode, print_in_clockwise, ..Default::default() });
    placer.init(object, position);
    placer
}

impl super::Print {
    /// For each object of `applied`, the first live object that is an instance of it.
    fn first_live_objects(&self, applied: &faithful::Print) -> Vec<usize> {
        (0..applied.m_objects.len())
            .map(|k| self.applied_objects.iter().position(|&object| object == k).expect("a live object for every print object"))
            .collect()
    }

    /// The layers of the live objects, moved into the print objects.
    fn lend_layers(&mut self, applied: &mut faithful::Print, first_of: &[usize]) {
        for (k, &first) in first_of.iter().enumerate() {
            let (live, object) = (&mut self.objects[first], &mut applied.m_objects[k]);
            object.m_layers = std::mem::take(&mut live.layers);
            object.m_support_layers =
                std::mem::take(&mut live.support_layers).into_iter().enumerate().map(|(id, layer)| support_layer(id, k, layer)).collect();
        }
    }

    /// The layers of the live objects moved into the print objects in the form of the C++, once the G-code is written. The export
    /// of an engine on the print of `Print::apply` has moved them already.
    pub(super) fn lend_layers_for_good(&mut self, applied: &mut faithful::Print) {
        if crate::engine::engine().finishes_applied_print() && class_exports() {
            return;
        }
        let first_of = self.first_live_objects(applied);
        self.lend_layers(applied, &first_of);
        for layerm in applied.m_objects.iter_mut().flat_map(|object| &mut object.m_layers).flat_map(|layer| layer.regions_mut()) {
            nest_perimeters(layerm);
        }
    }

    /// Print.cpp:2596-2778: the place of the wipe tower, the skirt and the brim.
    pub(super) fn make_applied_skirt_and_brim(&mut self, applied: &mut faithful::Print) -> crate::Result<()> {
        let first_of = self.first_live_objects(applied);
        self.lend_layers(applied, &first_of);
        let made = self.place_tower_and_make_brim(applied);
        self.take_layers_back(applied, &first_of);
        made
    }

    /// The brim of the step `psSkirtBrim` on `applied`, for an engine that finishes the live print itself: its
    /// `print_process_wipe_tower` gave the filaments ([`super::BrimFilaments`]) and the outer wall of the prime tower before.
    pub(super) fn make_brim_of_applied(&mut self, applied: &mut faithful::Print) -> crate::Result<()> {
        self.applied_brims = None;
        self.instance_brims.clear();
        self.live_brim_islands_area.clear();
        let Some(filaments) = self.brim_filaments.as_ref().filter(|_| self.has_brim()) else {
            return Ok(());
        };
        if let Some(outer_wall) = self.fake_wipe_tower_outer_wall.as_deref() {
            applied.m_fake_wipe_tower.pos =
                [self.config.wipe_tower_x as f32 + self.wipe_tower_rib_offset.x, self.config.wipe_tower_y as f32 + self.wipe_tower_rib_offset.y];
            applied.m_fake_wipe_tower.outer_wall =
                outer_wall.iter().map(|(z, lines)| (ordered_float::OrderedFloat(*z), lines.clone())).collect();
        }
        let ids: Vec<ObjectID> = applied.m_objects.iter().map(|object| object.id()).collect();
        let obj_print_vec: Vec<(ObjectID, u32)> = filaments.objects.iter().map(|&(object, filament)| (ids[object], filament)).collect();
        let print_extruders = filaments.print_extruders.clone();
        if filaments.nozzle_group_result.is_some() {
            applied.m_nozzle_group_result = filaments.nozzle_group_result.clone();
        }
        let first_of = self.first_live_objects(applied);
        self.lend_layers(applied, &first_of);
        let (extruder_params, speed_map) = crate::brim::live::brim_parameters(applied.full_print_config(), applied.config());
        let (mut brims, mut support_brims) = (BTreeMap::new(), BTreeMap::new());
        let mut islands_area = Vec::new();
        let made = crate::engine::engine().make_brim(
            applied,
            &mut islands_area,
            &mut brims,
            &mut support_brims,
            &obj_print_vec,
            &print_extruders,
            &extruder_params,
            &speed_map,
        );
        self.take_layers_back(applied, &first_of);
        made.map_err(|e| crate::Error::Slicing(format!("brim: {e:?}")))?;
        self.live_brim_islands_area = islands_area;
        self.instance_brims = self.applied_objects.iter().map(|&k| crate::brim::ObjectBrims::of(applied, &applied.m_objects[k])).collect();
        self.applied_brims =
            Some(ids.iter().map(|id| (brims.remove(id).unwrap_or_default(), support_brims.remove(id).unwrap_or_default())).collect());
        Ok(())
    }

    fn take_layers_back(&mut self, applied: &mut faithful::Print, first_of: &[usize]) {
        for (k, &first) in first_of.iter().enumerate() {
            let (live, object) = (&mut self.objects[first], &mut applied.m_objects[k]);
            live.layers = std::mem::take(&mut object.m_layers);
            live.support_layers = std::mem::take(&mut object.m_support_layers).into_iter().map(live_support_layer).collect();
        }
    }

    fn place_tower_and_make_brim(&self, applied: &mut faithful::Print) -> crate::Result<()> {
        if applied.has_wipe_tower() {
            let plate = applied.base.base.get_plate_index().max(0) as usize;
            let position = |key: &str| applied.config().float_at(key, plate) as f32;
            let position = [position("wipe_tower_x"), position("wipe_tower_y")];
            applied.m_fake_wipe_tower.set_pos(position);
            applied.validate_compacted_wipe_tower_clearance().map_err(crate::Error::Slicing)?;
        }
        skirt_brim::make_skirt_and_brim(applied, &self.planned_tools)
    }

    /// Print.cpp:2834-2867 `std::string Print::export_gcode(const std::string& path_template, GCodeProcessorResult*
    /// result, ThumbnailsGeneratorCallback thumbnail_cb)`, after [`Self::process_applied`]. The output path is the command
    /// line's, not a template. The layers move into `applied` for good.
    pub(crate) fn export_applied(&mut self, applied: &mut faithful::Print, output_path: &std::path::Path) -> crate::Result<()> {
        if !class_exports() {
            return self.export_gcode(output_path);
        }
        self.set_status(80, "Generating G-code");
        let first_of = self.first_live_objects(applied);
        let seam_placers: Vec<SeamPlacer> = if applied.config().boolean("spiral_mode") {
            Vec::new()
        } else {
            // SeamPlacer.cpp 1210 (pin 7aff212) `po->print()->config().print_in_clockwise.value`
            let print_in_clockwise = applied.config().boolean("print_in_clockwise");
            first_of.iter().map(|&first| seam_placer(&self.objects[first], print_in_clockwise)).collect()
        };
        self.lend_layers(applied, &first_of);
        for layerm in applied.m_objects.iter_mut().flat_map(|object| &mut object.m_layers).flat_map(|layer| layer.regions_mut()) {
            nest_perimeters(layerm);
        }

        let mut orderings = std::mem::take(&mut self.planned_tools);
        let tools = if applied.is_sequential_print() {
            // ByObjectPrintData.cpp:86-99: the instances in the order of the model, and their objects.
            let print_instance_order = sort_object_instances_by_model_order(applied, false);
            let mut print_object_order: Vec<usize> = print_instance_order.iter().map(|&(object, _)| object).collect();
            print_object_order.dedup();
            PlannedTools::ByObject { print_instance_order, print_object_order, object_tool_ordering: orderings }
        } else {
            PlannedTools::ByLayer(orderings.pop().ok_or_else(|| crate::Error::GCode("The print has no tool ordering".to_owned()))?)
        };

        // `m_tool_ordering` of a print by object without a tower is empty (Print.cpp:2567-2582).
        let first_extruder = match &tools {
            PlannedTools::ByLayer(ordering) => ordering.first_extruder(),
            PlannedTools::ByObject { .. } => None,
        }
        .unwrap_or(u32::MAX);
        let [origin_x, origin_y, _] = applied.get_plate_origin();
        let mut gcode = GCode::new();
        gcode.m_seam_placers = &seam_placers;
        // Print.cpp 2528-2530: an object that is the same as another has the layers of that one.
        let fills = |object: usize| applied.m_objects[object].m_layers.iter().flat_map(crate::layer::Layer::infill_entities);
        for (object, base) in applied.shared_objects().into_iter().enumerate() {
            if let Some(base) = base {
                gcode.m_reversed.share_layers(fills(object), fills(base));
            }
        }
        gcode.m_thumbnails = std::mem::take(&mut self.gcode_thumbnails);
        gcode.set_gcode_offset(origin_x, origin_y);
        // The lines of the layers are the print's (GCode.cpp 3888, 4033 `print.set_status(80, ...)`).
        if let Some(status) = self.status_callback.clone() {
            applied.base.base.set_status_callback(std::sync::Arc::new(move |line: &crate::print_base::SlicingStatus| {
                if let Ok(percent) = usize::try_from(line.percent) {
                    status(percent, &line.text);
                }
            }));
        }
        let exported = gcode.do_export(applied, &self.config, tools).map_err(|thrown| {
            crate::Error::Export(crate::app_slice::ExportSlicingError { kind: thrown.kind, message: thrown.message })
        })?;
        self.reversed_by_export = std::mem::take(&mut gcode.m_reversed).into();
        std::fs::write(output_path, exported.gcode)?;

        let mut result = exported.result;
        let printable = exported.filament_printable;
        if self.keeps_exported_plate.is_some() {
            self.set_exported_plate(exported_plate(applied, &mut result, exported.print_statistics.total_weight, first_extruder));
        }
        self.set_export_check(result.gcode_check_result, result.limit_filament_maps, (printable.conflict_filament, printable.plate_name));
        let plate_times = crate::app_slice::plate_report::plate_times_bambu(&result.print_statistics);
        self.set_export_result(result.print_statistics, result.filament_densities, result.warnings, result.timelapse_warning_code, plate_times);
        Ok(())
    }
}

/// What `record_plate_for_export` (src/cli_plate_report.cpp:367-531) reads of the print and of its result.
fn exported_plate(applied: &faithful::Print, result: &mut GCodeProcessorResult, total_weight: f64, first_extruder: u32) -> ExportedPlate {
    let mut kept = result.clone_without_moves();
    // Print.cpp:2856, once the G-code is written.
    kept.nozzle_group_result = applied.get_layered_nozzle_group_result();
    let first_layer_boxes = applied
        .m_objects
        .iter()
        .map(|object| {
            let (mut area, mut layer_height, mut name) = (0f32, 0f32, String::new());
            let bbox = object.get_first_layer_bbox(applied, &mut area, &mut layer_height, &mut name);
            FirstLayerBox { id: object.id().id, name, area, layer_height, bbox }
        })
        .collect();
    let corners = if applied.has_wipe_tower() { applied.first_layer_wipe_tower_corners(true) } else { Vec::new() };
    ExportedPlate {
        result: kept,
        total_weight,
        is_support_used: applied.is_support_used(),
        filament_maps: applied.get_filament_maps(),
        used_mixed_filaments: applied.get_slice_used_mixed_filaments().clone(),
        first_extruder,
        first_layer_boxes,
        wipe_tower_corners: corners.first().copied().zip(corners.get(2).copied()),
        config: applied.config().clone(),
        statistics: None,
    }
}
