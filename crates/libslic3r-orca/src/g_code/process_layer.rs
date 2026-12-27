//! GCode.cpp:5650-6050 and 6140-8266: one layer of the print, its extrusions grouped by extruder, object and island.
//!
//! FIDELITY-NOTE: partial. Left out of `process_layer` are the calibration prints (6796-6935), which no setting asks for.

mod mixed_sub_layers;

use mixed_sub_layers::MixedSlotToPrint;
use super::belt::print_has_belt_brim;
use super::extrude::{entity_role, Region};
use super::pellet_routing::pellet_island_order;
use super::nozzle_placeholders::nozzle_id_for_gcode_placeholder;
use super::timelapse::SupportFilaments;
use super::travel::get_instance_name;
use super::{ETags, ExportResult, GCode, LayerResult, LayerToPrint, Thrown};
use libslic3r_snapmaker::config_access::ConfigAccess;
use crate::belt_brim::{belt_brim_filament, has_belt_brim};
use crate::extruder::cpp_max;
use crate::g_code_writer::{gcode_flavor, GCodeWriter};
use crate::gcode::tool_ordering::{is_inner_wall, LayerTools};
use crate::gcode::ordering_strategies::order_points_with_strategy;
use crate::gcode::pellet_g_code::{has_zones, zone_temperatures};
use super::do_export::get_imex_active_tools;
use crate::imex_helpers::{is_parallel_mode, physical_head_of, resolve_filament_for_head};
use crate::pellet_single_path::is_single_path;
use crate::print::{layer_object_config, object_config, region_config, Print, PrintInstance};
use crate::print_config::enums::{BedExcludeVolumeMode, GCodeFlavor, PowerLossRecoveryMode, PrintOrder, SkirtType};
use crate::g_code_writer::LiftType;
use libslic3r::config::{ConfigBase, ConfigEnum, ConfigOptionBool, ConfigOptionFloat, ConfigOptionInt, DynamicConfig};
use libslic3r::custom_g_code::{Item, Type as CustomGCodeType};
use libslic3r::extrusion_entity::{ExtrusionEntity, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionRole};
use libslic3r::g_code_writer::format_g;
use libslic3r::geometry::{BoundingBox, Point};
use libslic3r::layer::Layer;
use libslic3r::print_region::PrintRegion;
use libslic3r::shortest_path::chain_points;
use crate::shortest_path::chain_points_with_postprocessing;
use crate::print_config::bed_exclude::{active_bed_exclude_volume_mode, has_bed_exclude_volumes};
use libslic3r::libslic3r::{scaling_factor, EPSILON};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::rc::Rc;

/// PrintConfig.hpp `PrintSequence::ByLayer`, `ByObject`
const BY_LAYER: i32 = 0;
const BY_OBJECT: i32 = 1;

/// PrintConfig.hpp `PrinterStructure::psI3`
const PS_I3: i32 = 2;

/// PrintConfig.hpp `TimelapseType::tlTraditional`
const TL_TRADITIONAL: i32 = 0;

/// PrintConfig.hpp `BedTempFormula::btfHighestTemp`
const BTF_HIGHEST_TEMP: i32 = 1;

/// PrintConfig.hpp `ZHopType::zhtNormal`
const ZHT_NORMAL: i32 = 1;

/// GCode.cpp:211 `g_max_label_object`
const G_MAX_LABEL_OBJECT: usize = 64;

/// GCode.hpp:692-703 `struct InstanceVisit`. One stop of the island-level tour: consecutive islands of a single instance. An
/// instance can have several visits per layer when its islands are toured non-consecutively.
#[derive(Clone)]
struct InstanceVisit {
    /// Index into the per-filament InstanceToPrint vector.
    instance_idx: usize,
    /// Islands to print, in order (indices into ObjectByExtruder::islands). Empty: print all
    /// islands, ordered at extrusion time.
    islands: Vec<usize>,
    /// First visit of this instance this layer; skirt, brim and support are emitted here.
    first_visit: bool,
}

/// GCode.hpp:705-719 `struct IslandOrderNode`. One node of the island-level tour, also used as cache key: identity plus
/// quantized position.
#[derive(Clone, PartialEq)]
struct IslandOrderNode {
    object_id: usize,
    instance_id: usize,
    /// Index into ObjectByExtruder::islands, or nothing for an instance without chainable
    /// islands (e.g. support only), which is toured as a single stop.
    island_idx: Option<usize>,
    /// Island centroid in G-code coordinates, quantized to 1 mm for cache stability.
    pos: Point,
}

/// GCode.hpp:721-736 `struct IslandOrderCacheEntry`. Cache the per-filament island tour to avoid recomputing while the
/// layer's island layout is unchanged. The layout is part of the key: per instance, the number of the islands and whether
/// the trailing catch-all island has anything to print.
#[derive(Default)]
pub(super) struct IslandOrderCacheEntry {
    nodes: Vec<IslandOrderNode>,
    layout: Vec<(usize, bool)>,
    visits: Vec<InstanceVisit>,
}

/// GCode.hpp:433-480 `struct ObjectByExtruder::Island`
#[derive(Default, Clone)]
pub struct Island<'a> {
    /// all extrusions for this island, grouped by regions
    pub by_region: Vec<Region<'a>>,
}

/// GCode.hpp:428-483 `struct ObjectByExtruder`
#[derive(Clone)]
pub struct ObjectByExtruder<'a> {
    pub support: Option<&'a ExtrusionEntityCollection>,
    /// erSupportMaterial / erSupportMaterialInterface / erSupportTransition or erMixed.
    pub support_extrusion_role: ExtrusionRole,
    pub islands: Vec<Island<'a>>,
}

impl Default for ObjectByExtruder<'_> {
    fn default() -> Self {
        ObjectByExtruder { support: None, support_extrusion_role: ExtrusionRole::None, islands: Vec::new() }
    }
}

impl ObjectByExtruder<'_> {
    /// `!islands.empty() || (support != nullptr && !support->empty())`
    fn prints_object(&self) -> bool {
        !self.islands.is_empty() || self.support.is_some_and(|support| !support.entities.is_empty())
    }

    /// `! islands.empty() && ! islands.back().by_region.empty()`: whether the trailing catch-all island prints
    fn prints_trailing_island(&self) -> bool {
        self.islands.last().is_some_and(|island| !island.by_region.is_empty())
    }
}

type ByExtruder<'a> = BTreeMap<u32, Vec<ObjectByExtruder<'a>>>;

/// GCode.hpp:485-500 `struct InstanceToPrint`. `object_by_extruder` is the entry at `layer_id`.
struct InstanceToPrint<'a> {
    layer_id: usize,
    instance: PrintInstance<'a>,
}

/// `std::pair<std::vector<InstanceToPrint>, std::vector<InstanceVisit>>` of `filament_to_print_instances`
#[derive(Default)]
struct FilamentPlan<'a> {
    instances: Vec<InstanceToPrint<'a>>,
    visits: Vec<InstanceVisit>,
}

/// The name, id and copy of an instance in the comments around its extrusions
fn object_label(inst: &PrintInstance<'_>) -> String {
    format!("object {} id:{} copy {}\n", inst.model_object.name, inst.object_idx, inst.id)
}

/// The flavors that tell the objects apart with M486
fn labels_objects_like_marlin(flavor: GCodeFlavor) -> bool {
    matches!(flavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware | GCodeFlavor::GcfRepRapFirmware)
}

/// Whether `single_path_mode` is on in any region with something to print: a height range or a modifier can turn it on for a part.
fn prints_single_path(print: &Print, islands: &[Island<'_>]) -> bool {
    islands.iter().flat_map(|island| island.by_region.iter().enumerate()).any(|(region_id, region)| {
        !(region.perimeters.is_empty() && region.infills.is_empty()) && is_single_path(print.config(), region_config(print.get_print_region(region_id)))
    })
}

/// What the islands of a layer have in common.
struct IslandContext<'c> {
    first_layer: bool,
    print_z: f64,
    most_used_extruder: usize,
    layer_object_label_ids: &'c BTreeSet<usize>,
    auto_lift_type: LiftType,
    /// Whether the timelapse picture of the layer is taken before its first infill.
    timelapse_before_infill: bool,
}

impl InstanceToPrint<'_> {
    fn label_object_id(&self) -> usize {
        self.instance.get_labeled_id()
    }
}

/// GCode.cpp:4791-4800 `object_by_extruder`
fn object_by_extruder<'m, 'a>(by_extruder: &'m mut ByExtruder<'a>, extruder_id: u32, object_idx: usize, num_objects: usize) -> &'m mut ObjectByExtruder<'a> {
    let objects = by_extruder.entry(extruder_id).or_default();
    if objects.is_empty() {
        objects.resize_with(num_objects, ObjectByExtruder::default);
    }
    &mut objects[object_idx]
}

/// GCode.cpp:4802-4813 `object_islands_by_extruder`
fn object_islands_by_extruder<'m, 'a>(
    by_extruder: &'m mut ByExtruder<'a>,
    extruder_id: u32,
    object_idx: usize,
    num_objects: usize,
    num_islands: usize,
) -> &'m mut Vec<Island<'a>> {
    let islands = &mut object_by_extruder(by_extruder, extruder_id, object_idx, num_objects).islands;
    if islands.is_empty() {
        islands.resize_with(num_islands, Island::default);
    }
    islands
}

/// `ExtrusionEntity::first_point()`
fn first_point_of(entity: &ExtrusionEntityType) -> Option<Point> {
    match entity {
        ExtrusionEntityType::Path(path) => Some(path.first_point()),
        ExtrusionEntityType::MultiPath(multi_path) => Some(multi_path.first_point()),
        ExtrusionEntityType::Loop(eloop) => Some(eloop.first_point()),
        ExtrusionEntityType::Collection(collection) => collection.first_point(),
    }
}

/// The entities of a collection and of the collections in it (ExtrusionEntityCollection.cpp:124-147 `flatten(false)`)
fn flattened<'a>(collection: &'a ExtrusionEntityCollection, out: &mut Vec<&'a ExtrusionEntityType>) {
    for entity in &collection.entities {
        match entity {
            ExtrusionEntityType::Collection(inner) => flattened(inner, out),
            entity => out.push(entity),
        }
    }
}

impl<'a> Region<'a> {
    /// GCode.cpp:9433-9478. This function takes the eec and appends its entities to either perimeters or infills of this
    /// Region (depending on the first parameter). It also saves the ExtruderPerCopy struct (for each entity), that holds
    /// information about which extruders should be used for which copy.
    fn append(&mut self, infill: bool, added: &[&'a ExtrusionEntityType], copies_extruder: Option<&Rc<Vec<i32>>>) {
        // We are going to manipulate either perimeters or infills, exactly in the same way.
        let (entities, overrides) =
            if infill { (&mut self.infills, &mut self.infills_overrides) } else { (&mut self.perimeters, &mut self.perimeters_overrides) };

        // First we append the entities, there are eec->entities.size() of them:
        let old_size = entities.len();
        entities.extend(added);

        if let Some(copies_extruder) = copies_extruder {
            // Don't reallocate overrides if not needed.
            // Missing overrides are implicitely considered non-overridden.
            overrides.resize(old_size, None);
            overrides.resize(entities.len(), Some(Rc::clone(copies_extruder)));
        }
    }
}

impl<'a> Island<'a> {
    /// GCode.cpp:9377-9431. Goes through by_region and returns the entities that are to be printed during
    /// infill/perimeter wiping, or normally (depends on wiping_entities parameter)
    fn by_region_per_copy(&self, copy: usize, extruder: u32, wiping_entities: bool) -> Vec<Region<'a>> {
        let has_overrides = self.by_region.iter().any(|reg| !reg.infills_overrides.is_empty() || !reg.perimeters_overrides.is_empty());

        if !has_overrides {
            // Simple case. No need to copy the regions.
            return if wiping_entities { Vec::new() } else { self.by_region.clone() };
        }

        // Complex case. Some of the extrusions of some object instances are to be printed first - those are the wiping extrusions.
        // Some of the extrusions of some object instances are printed later - those are the clean print extrusions.
        // Filter out the extrusions based on the infill_overrides / perimeter_overrides:
        // See function ToolOrdering::get_extruder_overrides for details about the negative numbers hack.
        let pick = |entities: &[&'a ExtrusionEntityType], overrides: &[Option<Rc<Vec<i32>>>]| -> Vec<&'a ExtrusionEntityType> {
            entities
                .iter()
                .enumerate()
                .filter(|(i, _)| {
                    let this_override = overrides.get(*i).and_then(|this_override| this_override.as_ref());
                    if wiping_entities {
                        // This copy (aka object instance) should be printed with this extruder, which overrides the default one.
                        this_override.is_some_and(|copies| copies[copy] == extruder as i32)
                    } else {
                        // This copy (aka object instance) should be printed with this extruder, which shall be equal to the default one.
                        this_override.is_none_or(|copies| copies[copy] == -(extruder as i32) - 1)
                    }
                })
                .map(|(_, &entity)| entity)
                .collect()
        };
        self.by_region
            .iter()
            .map(|reg| Region {
                perimeters: pick(&reg.perimeters, &reg.perimeters_overrides),
                infills: pick(&reg.infills, &reg.infills_overrides),
                ..Region::default()
            })
            .collect()
    }
}

/// GCode.cpp:5032-5058 `Skirt::find_start_point`
fn find_start_point(extrusion_loop: &ExtrusionLoop, start_angle: f32) -> Point {
    // `std::numeric_limits<coord_t>::min()` of the C++ is the smallest integer.
    let (mut min_x, mut max_x) = (i64::MAX, i64::MIN);
    let (mut min_y, mut max_y) = (min_x, max_x);

    for pt in extrusion_loop.paths.iter().flat_map(|path| &path.polyline.points) {
        if pt.x < min_x {
            min_x = pt.x;
        } else if pt.x > max_x {
            max_x = pt.x;
        }
        if pt.y < min_y {
            min_y = pt.y;
        } else if pt.y > max_y {
            max_y = pt.y;
        }
    }

    let center = Point::new((min_x.wrapping_add(max_x) as f64 / 2.0).round() as i64, (min_y.wrapping_add(max_y) as f64 / 2.0).round() as i64);
    let r = center.distance_to(&Point::new(min_x, min_y));
    let deg = start_angle as f64 * PI / 180.0;
    let shift_x = r * deg.cos();
    let shift_y = r * deg.sin();
    Point::new((center.x as f64 + shift_x).round() as i64, (center.y as f64 + shift_y).round() as i64)
}

/// ShortestPath.cpp:2533-2557 `chain_print_object_instances(const std::vector<const PrintObject*>&, const Point*)`
pub(crate) fn chain_print_object_instances<'a>(instances: &[PrintInstance<'a>], start_near: Option<&Point>) -> Vec<PrintInstance<'a>> {
    // Sliced PrintObjects are centered, object.instances()[j].shift is the center of the PrintObject in G-code coordinates.
    let object_reference_points: Vec<Point> = instances.iter().map(|instance| instance.shift).collect();
    // Order objects using nearest neighbor + post-processing (crossing removal + 2-opt).
    chain_points_with_postprocessing(&object_reference_points, start_near).into_iter().map(|idx| instances[idx]).collect()
}

/// GCode.cpp:8676-8688: the eight bytes of `value`, the lowest first, in base64 (`boost::beast::detail::base64::encode`).
fn encode_base64(value: u64) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut dest = String::new();
    for chunk in value.to_le_bytes().chunks(3) {
        let bits = (0..3).fold(0_u32, |bits, i| bits << 8 | chunk.get(i).copied().unwrap_or(0) as u32);
        for i in 0..4 {
            dest.push(if i <= chunk.len() { TABLE[(bits >> (18 - 6 * i) & 63) as usize] as char } else { '=' });
        }
    }
    dest
}

impl<'a> GCode<'a> {
    /// GCode.cpp:8690-8708
    pub(super) fn _encode_label_ids_to_base64(&self, ids: &[usize]) -> ExportResult<String> {
        let mut bitset = 0_u64;
        for id in ids {
            match self.m_label_objects_ids.binary_search(id) {
                Ok(index) => bitset |= 1 << index,
                Err(_) => return Err(Thrown::logic_error("Unknown label object id!")),
            }
        }
        if bitset == 0 {
            return Err(Thrown::logic_error("Label object id error!"));
        }
        Ok(encode_base64(bitset))
    }

    /// GCode.cpp:4815-4868
    fn sort_print_object_instances(
        &self,
        num_objects: usize,
        layers: &[LayerToPrint<'a>],
        // Ordering must be defined for normal (non-sequential print).
        ordering: Option<&[PrintInstance<'a>]>,
        // For sequential print, the instance of the object to be printing has to be defined.
        single_object_instance_idx: Option<usize>,
    ) -> Vec<InstanceToPrint<'a>> {
        match ordering {
            // Sequential print, single object is being printed.
            None => (0..num_objects)
                .filter(|&layer_id| layers[layer_id].layer().is_some())
                .map(|layer_id| InstanceToPrint {
                    layer_id,
                    instance: self.print.instances_of(layers[layer_id].object_idx)[single_object_instance_idx.unwrap_or(0)],
                })
                .collect(),
            Some(ordering) => ordering
                .iter()
                .filter_map(|&instance| {
                    let layer_id = (0..num_objects).find(|&id| layers[id].object_idx == instance.object_idx && layers[id].layer().is_some())?;
                    // ObjectByExtruder for this PrintObject was found.
                    Some(InstanceToPrint { layer_id, instance })
                })
                .collect(),
        }
    }

    /// GCode.cpp:4872-4953 `ProcessLayer::emit_custom_gcode_per_print_z`
    fn emit_custom_gcode_per_print_z(&mut self, custom_gcode: Option<&Item>, current_extruder_id: u32) -> String {
        let mut gcode = String::new();
        // Extruder switches are processed by LayerTools, they should be filtered out.
        let Some(custom_gcode) = custom_gcode else { return gcode };
        let config = self.print.config();
        if custom_gcode.gcode_type == CustomGCodeType::PausePrint {
            // Pause print: add tag for processor
            gcode += &self.tag_line(ETags::PausePrint, "");
            gcode += &self.placeholder_parser_process("machine_pause_gcode", config.string("machine_pause_gcode"), current_extruder_id, None);
            gcode.push('\n');
        } else {
            // add tag for processor
            gcode += &self.tag_line(ETags::CustomCode, "");
            if custom_gcode.gcode_type == CustomGCodeType::Template {
                // Template Custom Gcode
                gcode += &self.placeholder_parser_process("template_custom_gcode", config.string("template_custom_gcode"), current_extruder_id, None);
            } else {
                // custom Gcode
                gcode += &custom_gcode.extra;
            }
        }
        gcode.push('\n');
        gcode
    }

    /// GCode.cpp:4956-5030 and 5087-5149. The skirt is extruded with the first extruder of the layer.
    #[allow(clippy::too_many_arguments)]
    fn generate_skirt(
        &mut self,
        skirt: &ExtrusionEntityCollection,
        offset: Point,
        skirt_start_angle: f32,
        // `layer_tools.extruders.front()`, `layer_tools.has_skirt`, `layer_tools.print_z`
        first_tool: u32,
        tools_have_skirt: bool,
        tools_print_z: f64,
        layer: &Layer,
        extruder_id: u32,
        // Heights (print_z) at which the skirt has already been extruded.
        skirt_done: &mut Vec<f64>,
    ) -> ExportResult<String> {
        let print = self.print;
        let first_layer = layer.id() == 0 && layer.bottom_z().abs() < EPSILON;
        let mut gcode = String::new();
        // Extrude skirt at the print_z of the raft layers and normal object layers
        // not at the print_z of the interlaced support material layers.
        let has_skirt = (print.has_skirt() || print.has_infinite_skirt()) && !skirt.entities.is_empty() && tools_have_skirt;
        let make_loops = has_skirt
            && if first_layer {
                // For sequential print, the following test may fail when extruding the 2nd and other objects.
                skirt_done.is_empty()
            } else {
                // Not enough skirt layers printed yet.
                (skirt_done.len() < print.config().int("skirt_height") as usize || print.has_infinite_skirt())
                    // This print_z has not been extruded yet (sequential print)
                    && skirt_done.last().is_some_and(|&done| done < tools_print_z - EPSILON)
            };
        if make_loops {
            skirt_done.push(tools_print_z);
        }
        if !make_loops || first_tool != extruder_id {
            return Ok(gcode);
        }
        let n_loops = skirt.entities.len();

        self.set_origin_to(offset);

        self.m_avoid_crossing_perimeters.use_external_mp(true);
        let previous = if skirt_done.len() == 1 { 0.0 } else { skirt_done[skirt_done.len() - 2] };
        let layer_skirt_flow = print.skirt_flow()?.with_height((skirt_done[skirt_done.len() - 1] - previous) as f32 as f64).map_err(|e| e.to_string())?;
        let mm3_per_mm = layer_skirt_flow.mm3_per_mm().map_err(|e| format!("{e:?}"))?;
        // Decide where to start looping:
        // - If it's the first layer or if we do NOT want a single-wall skirt/draft shield, start from loops.first (all loops).
        // - Otherwise, if single_loop_draft_shield == true (and not the first layer), start from loops.second - 1 (just one loop).
        let single_loop = !first_layer && print.config().boolean("single_loop_draft_shield");
        let start_idx = if single_loop { n_loops - 1 } else { 0 };

        // Loop over the skirt loops and extrude
        for i in start_idx..n_loops {
            // Adjust flow according to this layer's layer height.
            let ExtrusionEntityType::Loop(skirt_loop) = &skirt.entities[i] else { continue };
            let mut skirt_loop = skirt_loop.clone();
            for path in &mut skirt_loop.paths {
                path.height = layer_skirt_flow.height();
                path.mm3_per_mm = mm3_per_mm;
            }

            // FIXME using the support_speed of the 1st object printed.
            // set skirt start point location
            let start_point = (first_layer && i == 0).then(|| find_start_point(&skirt_loop, skirt_start_angle));
            let speed = self.nozzle_float("support_speed");
            gcode += &self.extrude_loop(skirt_loop, "skirt", speed, &[], start_point, None)?;

            // If we only want a single wall on non-first layers, break now
            if single_loop {
                break;
            }
        }
        self.m_avoid_crossing_perimeters.use_external_mp(false);
        // Allow a straight travel move to the first object point if this is the first layer (but don't in next layers).
        if first_layer {
            self.m_avoid_crossing_perimeters.disable_once();
        }
        Ok(gcode)
    }

    /// GCode.cpp:6018-6029 `find_skirt_brim_group_idx`. The instance is its place in `Print::instances()`.
    fn find_skirt_brim_group_idx(&self, instance: usize) -> Option<usize> {
        self.print.skirt_brim_groups().iter().position(|group| group.instances.contains(&instance))
    }

    /// GCode.cpp:6031-6051
    fn generate_object_skirt_group(&mut self, instance: &PrintInstance<'a>, layer_tools: &LayerTools, layer: &Layer, extruder_id: u32) -> ExportResult<String> {
        let print = self.print;
        if print.config().int("skirt_type") != SkirtType::StPerObject.to_int() || !layer_tools.has_skirt {
            return Ok(String::new());
        }
        let Some(group_idx) = self.find_skirt_brim_group_idx(instance.unique_id) else { return Ok(String::new()) };
        let group = &print.skirt_brim_groups()[group_idx];
        if group.skirt.entities.is_empty() {
            return Ok(String::new());
        }
        let start_angle = object_config(instance.print_object).float("skirt_start_angle") as f32;
        let mut skirt_done = std::mem::take(&mut self.m_skirt_group_done[group_idx]);
        let gcode =
            self.generate_skirt(&group.skirt, Point::new(0, 0), start_angle, extruder_id, true, layer_tools.print_z, layer, extruder_id, &mut skirt_done);
        self.m_skirt_group_done[group_idx] = skirt_done;
        gcode
    }

    /// GCode.cpp:6053-6138
    fn generate_object_brim(&mut self, instance: &PrintInstance<'a>, first_layer: bool, extruder_id: u32) -> ExportResult<String> {
        let print = self.print;
        let mut gcode = String::new();
        if !first_layer {
            return Ok(gcode);
        }

        let wait_for_owner_filament = has_bed_exclude_volumes(&self.m_config) && active_bed_exclude_volume_mode(&self.m_config) != BedExcludeVolumeMode::Shared;
        let Some(group_idx) = self.find_skirt_brim_group_idx(instance.unique_id) else { return Ok(gcode) };
        for brim in print.skirt_brim_groups()[group_idx].brims.iter().filter(|brim| brim.instances.contains(&instance.unique_id)) {
            // Combined brims have an explicit owner filament. Waiting for that
            // filament is only required when each nozzle has different obstacles.
            // Otherwise retain Orca's established first-visit emission order.
            if wait_for_owner_filament && brim.filament_id != extruder_id {
                continue;
            }
            let already_emitted = !brim.instances.iter().any(|instance| self.m_objs_with_brim.contains(instance));
            if already_emitted || brim.brim.entities.is_empty() {
                continue;
            }

            self.set_origin_to(Point::new(0, 0));
            self.m_avoid_crossing_perimeters.use_external_mp(true);
            for ee in &brim.brim.entities {
                let speed = self.nozzle_float("support_speed");
                gcode += &self.extrude_entity(ee, "brim", speed, &[], None, None)?;
            }
            self.m_avoid_crossing_perimeters.use_external_mp(false);
            self.m_avoid_crossing_perimeters.disable_once();
            for instance in &brim.instances {
                self.m_objs_with_brim.remove(instance);
            }
        }
        Ok(gcode)
    }

    /// `m_config.physical_extruder_map.get_at(extruder)`
    pub(super) fn physical_extruder(&self, extruder: usize) -> i32 {
        self.m_config.int_at("physical_extruder_map", extruder)
    }

    /// GCode.cpp:6140-6179
    pub(super) fn process_layer_change_gcode(&mut self, print_z: f64, most_used_extruder: usize, has_wipe_tower: bool) -> String {
        let print = self.print;
        let mut config = DynamicConfig::default();
        let filament = self.m_writer.filament().expect("a filament is active");
        let (cur_filament_id, extruder_id) = (filament.id(), filament.extruder_id());
        config.set_key_value("most_used_physical_extruder_id", Box::new(ConfigOptionInt::with_value(self.physical_extruder(most_used_extruder))));
        config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index)));
        config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(print_z)));
        config.set_key_value("max_layer_z", Box::new(ConfigOptionFloat::with_value(self.m_max_layer_z as f64)));
        config.set_key_value("current_filament_id", Box::new(ConfigOptionInt::with_value(cur_filament_id as i32)));
        let nozzle_id = nozzle_id_for_gcode_placeholder(print, cur_filament_id as i32, extruder_id as i32, self.m_layer_index);
        config.set_key_value("current_nozzle_id", Box::new(ConfigOptionInt::with_value(nozzle_id)));

        let mut total_weight = 0.0;
        for extruder in self.m_writer.extruders() {
            // assumes 1.75mm filament diameter
            let tower = if has_wipe_tower { print.wipe_tower_data().used_filament[extruder.id() as usize] * 2.4052_f32 } else { 0.0 };
            let extruded_volume = extruder.extruded_volume() + tower as f64;
            let filament_weight = extruded_volume * extruder.filament_density() * 0.001;
            if filament_weight > 0.0 {
                total_weight += filament_weight;
            }
        }
        let (curr_y_acceleration_limit, curr_accumulated_mass) = self.mass_load_limited_machine_acceleration(total_weight);
        // Runs before this layer prints, so the mass added since the last layer change is the previous layer's.
        let mut previous_layer_mass = total_weight - self.m_last_layer_accumulated_mass;
        if previous_layer_mass <= EPSILON {
            previous_layer_mass = 0.0;
        }
        self.m_last_layer_accumulated_mass = total_weight;
        config.set_key_value("curr_y_acceleration_limit", Box::new(ConfigOptionFloat::with_value(curr_y_acceleration_limit)));
        config.set_key_value("curr_accumulated_mass", Box::new(ConfigOptionFloat::with_value(curr_accumulated_mass)));
        config.set_key_value("previous_layer_mass", Box::new(ConfigOptionFloat::with_value(previous_layer_mass)));
        // Bambu Studio's name for previous_layer_mass.
        config.set_key_value("curr_layer_mass", Box::new(ConfigOptionFloat::with_value(previous_layer_mass)));

        self.placeholder_parser_process("layer_change_gcode", print.config().string("layer_change_gcode"), cur_filament_id, Some(&config)) + "\n"
    }

    /// GCode.cpp:6326-6358. Bedslinger model. The heavier the bed load, the lower the achievable Y acceleration for a given
    /// drive force (a = F / (bed_mass + printed_mass)). Gives `curr_y_acceleration_limit` and `curr_accumulated_mass`.
    pub(super) fn mass_load_limited_machine_acceleration(&self, total_weight: f64) -> (f64, f64) {
        let config = self.print.config();
        let curr_acceleration_y_config = config.floats("machine_max_acceleration_y").iter().fold(1e10, |min, &acc| if min > acc { acc } else { min });
        // mass in g, acceleration in mm/s2
        let machine_max_force_y = config.float("machine_max_force_Y");
        let machine_bed_mass_y = config.float("machine_bed_mass_Y");
        let mut limit = curr_acceleration_y_config;
        if machine_max_force_y > EPSILON && machine_bed_mass_y > EPSILON && total_weight > EPSILON {
            let virtual_force_g_mms2 = machine_max_force_y * 1e6; // x N =x * 1e6 g*mm/s2
            limit = (virtual_force_g_mms2 / (machine_bed_mass_y + total_weight)).min(curr_acceleration_y_config);
        }
        (limit, total_weight)
    }

    /// GCode.cpp:6528-6581
    pub(super) fn generate_timelapse_gcode(
        &mut self,
        print_z: f64,
        most_used_extruder: usize,
        layer_object_label_ids: &BTreeSet<usize>,
        skip_pos_pick: bool,
    ) -> ExportResult<String> {
        let print = self.print;
        if self.m_writer.filament().is_none() {
            return Ok(String::new());
        }

        let mut timelapse_gcode = String::new();
        if !print.config().string("time_lapse_gcode").is_empty() {
            timelapse_gcode = self.time_lapse_gcode(print_z, most_used_extruder, skip_pos_pick);
        }

        if !timelapse_gcode.is_empty() {
            self.m_writer.set_current_position_clear(false);
            self.update_z_from_gcode(&timelapse_gcode);
        }

        // (layer_object_label_ids->size() < 64) this restriction comes from _encode_label_ids_to_base64()
        let num_object_instances = print.instances().len();
        if self.is_bbl_printer()
            // Don't support too many objects on one plate, don't support skipping single object
            && num_object_instances <= G_MAX_LABEL_OBJECT
            && num_object_instances > 1
            && !layer_object_label_ids.is_empty()
        {
            let ids: Vec<usize> = layer_object_label_ids.iter().copied().collect();
            let oss = ids.iter().map(usize::to_string).collect::<Vec<_>>().join(",");
            let layer_num = self.m_layer_index + 1;
            let encoded = self._encode_label_ids_to_base64(&ids)?;
            timelapse_gcode = format!(
                "; object ids of layer {layer_num} start: {oss}\nM624 {encoded}\n{timelapse_gcode}; object ids of this layer{layer_num} end: {oss}\nM625\n"
            );
        }

        Ok(timelapse_gcode)
    }

    /// GCode.cpp:7456-7477, the lambda `insert_wrapping_detection_gcode`
    fn insert_wrapping_detection_gcode(&mut self, print_z: f64, most_used_extruder: usize) -> String {
        let print = self.print;
        let mut wrapping_gcode = String::new();
        let templ = print.config().string("wrapping_detection_gcode");
        if print.config().boolean("enable_wrapping_detection") && !templ.is_empty() {
            let curr_extruder_id = self.m_writer.filament().expect("a filament is active").extruder_id();
            let mut config = DynamicConfig::default();
            config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index)));
            config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(print_z)));
            config.set_key_value("max_layer_z", Box::new(ConfigOptionFloat::with_value(self.m_max_layer_z as f64)));
            config.set_key_value("most_used_physical_extruder_id", Box::new(ConfigOptionInt::with_value(self.physical_extruder(most_used_extruder))));
            config.set_key_value("curr_physical_extruder_id", Box::new(ConfigOptionInt::with_value(self.physical_extruder(curr_extruder_id))));
            let filament_id = self.filament_id();
            wrapping_gcode = self.placeholder_parser_process("wrapping_detection_gcode", templ, filament_id, Some(&config)) + "\n";
        }
        self.m_writer.set_current_position_clear(false);
        self.update_z_from_gcode(&wrapping_gcode);
        wrapping_gcode
    }

    /// When starting a new object, use the external motion planner for the first travel move. (GCode.cpp:6900-6906)
    fn start_object_copy(&mut self, instance: &PrintInstance<'a>) {
        let this_object_copy = (Some(instance.object_idx), instance.shift);
        if self.m_last_obj_copy != this_object_copy {
            self.m_avoid_crossing_perimeters.use_external_mp_once();
        }
        self.m_last_obj_copy = this_object_copy;
        self.set_origin_to(instance.shift);
        self.on_set_origin();
    }

    /// GCode.cpp:7664-7722: the settings, the labels and the origin of the instance that is printed next. Gives whether its layer
    /// lies over the raft.
    fn start_instance(&mut self, gcode: &mut String, instance_to_print: &InstanceToPrint<'a>, layer_to_print: &LayerToPrint<'a>) -> ExportResult<bool> {
        let print = self.print;
        let inst = &instance_to_print.instance;
        // To control print speed of the 1st object layer printed over raft interface.
        let object_layer_over_raft = layer_to_print.object_layer.is_some_and(|layer| layer.id() > 0 && crate::print::raft_layers(inst.print_object) == layer.id());
        self.m_config.apply(print.default_region_config(), true).map_err(|e| e.to_string())?;
        self.m_config.apply(object_config(inst.print_object), true).map_err(|e| e.to_string())?;
        self.set_layer(layer_to_print.layer(), inst.object_idx);
        self.m_object_layer_over_raft = object_layer_over_raft;
        if self.m_config.boolean("reduce_crossing_wall") {
            if let Some(layer) = self.m_layer {
                self.m_avoid_crossing_perimeters.init_layer(print, layer, inst.object_idx);
            }
        }

        if self.m_config.boolean("gcode_label_objects") {
            *gcode += "; printing ";
            *gcode += &object_label(inst);
        }
        // exclude objects
        if self.m_enable_exclude_object {
            let gflavor = gcode_flavor(print.config());
            if self.is_bbl_printer() {
                let id = instance_to_print.label_object_id();
                let encoded = self._encode_label_ids_to_base64(&[id])?;
                self.m_writer.set_object_start_str(format!("; start printing object, unique label id: {id}\nM624 {encoded}\n"));
            } else if gflavor == GCodeFlavor::GcfKlipper {
                self.m_writer.set_object_start_str(format!("EXCLUDE_OBJECT_START NAME={}\n", get_instance_name(inst)));
            } else if labels_objects_like_marlin(gflavor) {
                self.m_writer.set_object_start_str(format!("M486 S{}\n", inst.unique_id));
            }
        }

        // Orca(#7946): set current obj regardless of the `enable_overhang_speed` value, because
        // `enable_overhang_speed` is a PrintRegionConfig and here we don't have a region yet.
        // And no side effect doing this even if `enable_overhang_speed` is off, so don't bother
        // checking anything here.
        self.m_extrusion_quality_estimator.set_current_object(inst.object_idx);

        self.start_object_copy(inst);
        Ok(object_layer_over_raft)
    }

    /// GCode.cpp:7823-7843: the end label of an instance.
    fn end_instance(&mut self, instance_to_print: &InstanceToPrint<'a>) {
        let gflavor = gcode_flavor(self.print.config());
        // exclude objects
        // Don't set m_gcode_label_objects_end if you don't had to write the m_gcode_label_objects_start.
        if !self.m_writer.is_object_start_str_empty() {
            self.m_writer.set_object_start_str(String::new());
        } else if self.m_enable_exclude_object {
            if self.is_bbl_printer() {
                let id = instance_to_print.label_object_id();
                self.m_writer.set_object_end_str(format!("; stop printing object, unique label id: {id}\nM625\n"));
            } else if gflavor == GCodeFlavor::GcfKlipper {
                self.m_writer.set_object_end_str(format!("EXCLUDE_OBJECT_END NAME={}\n", get_instance_name(&instance_to_print.instance)));
            } else if labels_objects_like_marlin(gflavor) {
                self.m_writer.set_object_end_str("M486 S-1\n".to_string());
            }
        }
    }

    /// GCode.cpp:7788-7815: the extrusions of an island.
    fn extrude_island(&mut self, gcode: &mut String, by_region: &[Region<'a>], next_island: Option<Point>, context: &IslandContext<'_>, has_insert_timelapse_gcode: &mut bool) -> ExportResult<()> {
        // FIXME the following code prints regions in the order they are defined, the path is not optimized in any way.

        // Print perimeters of regions that has is_infill_first == false
        *gcode += &self.extrude_perimeters(by_region, context.first_layer, false, false, next_island)?;
        if context.timelapse_before_infill && !*has_insert_timelapse_gcode && by_region.iter().any(|region| !region.infills.is_empty()) {
            *gcode += &self.retract(false, false, context.auto_lift_type, true, ExtrusionRole::None);

            *gcode += &self.generate_timelapse_gcode(context.print_z, context.most_used_extruder, context.layer_object_label_ids, false)?;
            *has_insert_timelapse_gcode = true;
        }
        // Then print infill
        *gcode += &self.extrude_infill(by_region, false)?;
        // Then the walls left hanging in mid air, now that the infill can anchor them
        *gcode += &self.extrude_perimeters(by_region, context.first_layer, false, true, None)?;
        // Then print perimeters of regions that has is_infill_first == true
        *gcode += &self.extrude_perimeters(by_region, context.first_layer, true, false, next_island)?;
        // ironing
        *gcode += &self.extrude_infill(by_region, true)?;
        Ok(())
    }

    /// GCode.cpp:6937-7001: the settings that change with the first and the second layer.
    fn first_and_second_layer_settings(&mut self, gcode: &mut String, first_layer: bool, object_layer: Option<&Layer>, first_extruder_id: u32) {
        let print = self.print;
        let round = |v: f64| (v + 0.5).floor() as u32;
        let default_acceleration = self.nozzle_float("default_acceleration");
        let initial_layer_acceleration = self.nozzle_float("initial_layer_acceleration");
        let default_jerk = self.nozzle_float("default_jerk");
        let initial_layer_jerk = self.nozzle_float("initial_layer_jerk");
        // BBS
        if first_layer {
            // Orca: we don't need to optimize the Klipper as only set once
            if default_acceleration > 0.0 && initial_layer_acceleration > 0.0 {
                *gcode += &self.m_writer.set_print_acceleration(round(initial_layer_acceleration));
            }

            if default_jerk > 0.0 && initial_layer_jerk > 0.0 {
                *gcode += &self.m_writer.set_jerk_xy(initial_layer_jerk);
            }

            let junction_deviation = self.nozzle_float("default_junction_deviation");
            if self.m_writer.get_gcode_flavor() == GCodeFlavor::GcfMarlinFirmware && junction_deviation > 0.0 {
                *gcode += &self.m_writer.set_junction_deviation(junction_deviation);
            }
        }

        // Belt printers: wait until the entire layer is past the first-layer band above the belt.
        let past_first_layer_band = self.belt_layer_past_first_layer_band(object_layer).unwrap_or(!first_layer);
        if !past_first_layer_band || self.m_second_layer_things_done {
            return;
        }
        // Orca: set power loss recovery
        *gcode += &self.m_writer.enable_power_loss_recovery(PowerLossRecoveryMode::from_int(print.config().int("enable_power_loss_recovery")));

        // BBS: open first layer inspection at second layer
        if print.is_bbl_printer() && print.config().boolean("scan_first_layer") {
            // BBS: retract first to avoid droping when scan model
            *gcode += &self.retract_default();
            *gcode += "M976 S1 P1 ; scan model before printing 2nd layer\n";
            *gcode += "M400 P100\n";
            *gcode += &self.unretract(0.0);
        }
        // Reset acceleration at sencond layer
        // Orca: only set once, don't need to call set_accel_and_jerk
        if default_acceleration > 0.0 && initial_layer_acceleration > 0.0 {
            *gcode += &self.m_writer.set_print_acceleration(round(default_acceleration));
        }

        if default_jerk > 0.0 && initial_layer_jerk > 0.0 {
            *gcode += &self.m_writer.set_jerk_xy(default_jerk);
        }

        // Transition from 1st to 2nd layer: set non-initial-layer nozzle temperatures.
        // IMEX parallel modes: secondary carriages never receive tool-change commands, so all active tools need explicit temps.
        let parallel = is_parallel_mode(&self.m_imex_parallel_mode);
        if parallel {
            let num_filament_slots = print.config().floats("filament_diameter").len() as i32;
            let pem = self.m_config.ints("physical_extruder_map");
            let initial_physical = physical_head_of(pem, first_extruder_id);
            for tool_idx in get_imex_active_tools(print) {
                let logical = if tool_idx == initial_physical {
                    first_extruder_id as i32
                } else {
                    resolve_filament_for_head(&self.m_imex_head_filament_map, pem, tool_idx)
                };
                if logical < 0 || logical >= num_filament_slots {
                    continue;
                }
                // Variant-expanded printers column each filament; index as the standard path does.
                let temperature = print.config().int_at("nozzle_temperature", self.get_filament_config_index(logical));
                if temperature > 0 {
                    let flavor = gcode_flavor(print.config());
                    *gcode += &GCodeWriter::set_temperature_flavor(temperature as u32, flavor, false, tool_idx, "set IMEX tool temperature");
                }
            }
        }
        // Adjust nozzle temperatures as prescribed by the nozzle dependent
        // nozzle_temperature_initial_layer vs. temperature settings.
        let current_only = print.config().boolean("single_extruder_multi_material") || self.m_ooze_prevention.enable;
        for extruder_id in self.m_writer.extruder_ids().into_iter().filter(|_| !parallel) {
            if current_only && extruder_id != self.filament_id() {
                // In single extruder multi material mode, set the temperature for the current extruder only.
                continue;
            }
            if has_zones(print.config()) {
                let one_tool = !self.m_writer.multiple_extruders || print.config().boolean("single_extruder_multi_material");
                *gcode += &zone_temperatures(print.config(), extruder_id, if one_tool { -1 } else { extruder_id as i32 }, false, false, false);
                continue;
            }
            let fi = self.get_filament_config_index(extruder_id as i32);
            let temperature = print.config().int_at("nozzle_temperature", fi);
            if temperature > 0 && temperature != print.config().int_at("nozzle_temperature_initial_layer", fi) {
                *gcode += &self.m_writer.set_temperature(temperature as u32, false, extruder_id as i32);
            }
        }

        // BBS
        let bed_temp = if self.m_config.int("bed_temperature_formula") == BTF_HIGHEST_TEMP {
            self.get_highest_bed_temperature(false)
        } else {
            self.get_bed_temperature(first_extruder_id, false, self.m_config.int("curr_bed_type"))
        };
        *gcode += &self.m_writer.set_bed_temperature(bed_temp, false);
        // Mark the temperature transition from 1st to 2nd layer to be finished.
        self.m_second_layer_things_done = true;
    }

    /// GCode.cpp:5817-5908: the extruders of an object's support.
    fn group_support(
        &self,
        support_filaments: &mut SupportFilaments,
        by_extruder: &mut ByExtruder<'a>,
        layer_tools: &LayerTools,
        layer_to_print: &LayerToPrint<'a>,
        layer_to_print_idx: usize,
        num_layers: usize,
    ) {
        let Some(support_fills) = layer_to_print.support_layer.and_then(|layer| layer.support_fills.as_ref()).filter(|fills| !fills.entities.is_empty()) else {
            return;
        };
        let print_config = self.print.config();
        let config = object_config(&self.print.objects()[layer_to_print.object_idx]);
        let role = support_fills.role();
        let has_support = matches!(role, ExtrusionRole::Mixed | ExtrusionRole::SupportMaterial | ExtrusionRole::SupportTransition);
        let has_interface = matches!(role, ExtrusionRole::Mixed | ExtrusionRole::SupportMaterialInterface);
        // Extruder ID of the support base. -1 if "don't care".
        let mut support_extruder = (config.int("support_filament") - 1) as u32;
        // Shall the support be printed with the active extruder, preferably with non-soluble, to avoid tool changes?
        let mut support_dontcare = config.int("support_filament") == 0;
        // Extruder ID of the support interface. -1 if "don't care".
        let mut interface_extruder = (config.int("support_interface_filament") - 1) as u32;
        // Shall the support interface be printed with the active extruder, preferably with non-soluble, to avoid tool changes?
        let mut interface_dontcare = config.int("support_interface_filament") == 0;

        // BBS: apply wiping overridden extruders
        if support_dontcare {
            let extruder_override = layer_tools.wiping_extrusions.get_support_extruder_overrides(layer_to_print.object_idx);
            if extruder_override >= 0 {
                support_extruder = extruder_override as u32;
                support_dontcare = false;
            }
        }

        if interface_dontcare {
            let extruder_override = layer_tools.wiping_extrusions.get_support_interface_extruder_overrides(layer_to_print.object_idx);
            if extruder_override >= 0 {
                interface_extruder = extruder_override as u32;
                interface_dontcare = false;
            }
        }

        let first_extruder_id = layer_tools.extruders[0];
        let soluble = |id: u32| print_config.bool_at("filament_soluble", id as usize);
        if support_dontcare && !interface_dontcare {
            // BBS: try to print support base with a filament other than interface filament
            // BBS: now we don't consider interface filament used in other object
            support_extruder = layer_tools.extruders.iter().copied().find(|&id| !soluble(id) && id != interface_extruder).unwrap_or(first_extruder_id);
        } else if support_dontcare || interface_dontcare {
            // Some support will be printed with "don't care" material, preferably non-soluble.
            // Is the current extruder assigned a soluble filament?
            let mut dontcare_extruder = first_extruder_id;
            if soluble(dontcare_extruder) {
                // The last extruder printed on the previous layer extrudes soluble filament.
                // Try to find a non-soluble extruder on the same layer.
                dontcare_extruder = layer_tools.extruders.iter().copied().find(|&id| !soluble(id)).unwrap_or(dontcare_extruder);
            }
            let is_support = |id: u32| print_config.bool_at("filament_is_support", id as usize);
            if is_support(dontcare_extruder) {
                // The last extruder printed on the previous layer extrudes support filament.
                // Try to find a non-support extruder on the same layer.
                dontcare_extruder = layer_tools.extruders.iter().copied().find(|&id| !is_support(id)).unwrap_or(dontcare_extruder);
            }
            if support_dontcare {
                support_extruder = dontcare_extruder;
            }
            if interface_dontcare {
                interface_extruder = dontcare_extruder;
            }
        }
        // Both the support and the support interface are printed with the same extruder, therefore
        // the interface may be interleaved with the support base.
        let single_extruder = !has_support || support_extruder == interface_extruder;
        // Farthest-point timelapse: record the extruder for each support role so
        // compute_farthest_point can attribute farthest support points correctly.
        if has_support {
            support_filaments.push((layer_to_print_idx, ExtrusionRole::SupportMaterial, support_extruder));
            support_filaments.push((layer_to_print_idx, ExtrusionRole::SupportTransition, support_extruder));
        }
        if has_interface {
            let extruder = if single_extruder && has_support { support_extruder } else { interface_extruder };
            support_filaments.push((layer_to_print_idx, ExtrusionRole::SupportMaterialInterface, extruder));
        }
        // Assign an extruder to the base.
        let obj = object_by_extruder(by_extruder, if has_support { support_extruder } else { interface_extruder }, layer_to_print_idx, num_layers);
        obj.support = Some(support_fills);
        obj.support_extrusion_role = if single_extruder { ExtrusionRole::Mixed } else { ExtrusionRole::SupportMaterial };
        if !single_extruder && has_interface {
            let obj_interface = object_by_extruder(by_extruder, interface_extruder, layer_to_print_idx, num_layers);
            obj_interface.support = Some(support_fills);
            obj_interface.support_extrusion_role = ExtrusionRole::SupportMaterialInterface;
        }
    }

    /// GCode.cpp:5910-6230: the extrusions of an object layer, grouped by extruder, island and region.
    fn group_object_layer(&self, by_extruder: &mut ByExtruder<'a>, layer_tools: &LayerTools, layer_to_print: &LayerToPrint<'a>, layer_to_print_idx: usize, num_layers: usize) {
        let Some(layer) = layer_to_print.object_layer else { return };
        let print = self.print;
        let is_anything_overridden = layer_tools.wiping_extrusions.is_anything_overridden();
        // We now define a strategy for building perimeters and fills. The separation
        // between regions doesn't matter in terms of printing order, as we follow
        // another logic instead:
        // - we group all extrusions by extruder so that we minimize toolchanges
        // - we start from the last used extruder
        // - for each extruder, we group extrusions by island
        // - for each island, we extrude perimeters first, unless user set the infill_first
        //   option
        // (Still, we have to keep track of regions because we need to apply their config)
        let n_slices = layer.lslices.len();
        // Traverse the slices in an increasing order of bounding box size, so that the islands inside another islands are tested first,
        // so we can just test a point inside ExPolygon::contour and we may skip testing the holes.
        // `layer.lslices_bboxes`, which the shared layers of a live print leave empty
        let lslices_bboxes: Vec<BoundingBox> = layer.lslices.iter().map(|expoly| BoundingBox::from_points(&expoly.contour.points)).collect();
        let area = |i: usize| {
            let size = lslices_bboxes[i].size();
            size.x as f64 * size.y as f64
        };
        let mut slices_test_order: Vec<usize> = (0..n_slices).collect();
        slices_test_order.sort_by(|&i, &j| area(i).total_cmp(&area(j)));
        let point_inside_surface = |i: usize, point: &Point| {
            let bbox = &lslices_bboxes[i];
            point.x >= bbox.min.x && point.x < bbox.max.x && point.y >= bbox.min.y && point.y < bbox.max.y && layer.lslices[i].contour.contains(point)
        };

        for layerm in layer.regions() {
            // PrintObjects own the PrintRegions, thus the pointer to PrintRegion would be unique to a PrintObject, they would not
            // identify the content of PrintRegion accross the whole print uniquely. Translate to a Print specific PrintRegion.
            let print_region_id = layerm.region().print_region_id() as usize;
            let region = print.get_print_region(print_region_id);

            // Now we must process perimeters and infills and create islands of extrusions in by_region std::map.
            // It is also necessary to save which extrusions are part of MM wiping and which are not.
            // The process is almost the same for perimeters and infills - we will do it in a cycle that repeats twice:
            for infill in [true, false] {
                let entities = if infill { &layerm.fills.entities } else { &print.perimeters(layerm).entities };
                for ee in entities {
                    // extrusions represents infill or perimeter extrusions of a single island.
                    let ExtrusionEntityType::Collection(extrusions) = ee else { continue };
                    if extrusions.entities.is_empty() {
                        // This shouldn't happen but first_point() would fail.
                        continue;
                    }

                    let mut process_extrusions = |current_extrusions: &ExtrusionEntityCollection, added: &[&'a ExtrusionEntityType], use_overrides: bool| {
                        // This extrusion is part of certain Region, which tells us which extruder should be used for it.
                        let mut correct_extruder_id = layer_tools.extruder(current_extrusions, region);
                        // A mixed-color slot is absent from layer_tools.extruders by design:
                        // resolve_mixed_filaments() replaced it with its physical components,
                        // and the sublayer block emits its geometry separately. Reassigning it
                        // to the last extruder here would print it in the wrong colour, so only
                        // fall back for genuinely stale (dontcare) extruders.
                        if !layer_tools.has_extruder(correct_extruder_id) && !layer_tools.is_mixed_slot(correct_extruder_id) {
                            // this entity is not overridden, but its extruder is not in layer_tools - we'll print it
                            // by last extruder on this layer (could happen e.g. when a wiping object is taller than others - dontcare
                            // extruders are eradicated from layer_tools)
                            correct_extruder_id = layer_tools.extruders[layer_tools.extruders.len() - 1];
                        }
                        let mut printing_extruders = vec![correct_extruder_id];
                        let mut entity_overrides = None;
                        if is_anything_overridden && use_overrides {
                            entity_overrides = layer_tools.wiping_extrusions.get_extruder_overrides(
                                print.entity_place(extrusions),
                                layer_to_print.object_idx,
                                correct_extruder_id as i32,
                                print.instances_of(layer_to_print.object_idx).len(),
                            );
                            if let Some(overrides) = &entity_overrides {
                                printing_extruders = overrides
                                    .iter()
                                    // at least one copy is overridden to use this extruder, or would normally be printed with this
                                    // extruder (see get_extruder_overrides function for explanation)
                                    .map(|&extruder| if extruder >= 0 { extruder } else { -extruder - 1 } as u32)
                                    .collect();
                                libslic3r::libslic3r::sort_remove_duplicates(&mut printing_extruders);
                            }
                        }

                        // extrusions->first_point fits inside ith slice, or does not fit inside any slice
                        let first_point = current_extrusions.first_point().expect("the collection is not empty");
                        let island_idx = slices_test_order.iter().copied().find(|&i| point_inside_surface(i, &first_point)).unwrap_or(n_slices);

                        // Now we must add this extrusion into the by_extruder map, once for each extruder that will print it.
                        for &extruder in &printing_extruders {
                            let islands = object_islands_by_extruder(by_extruder, extruder, layer_to_print_idx, num_layers, n_slices + 1);
                            let by_region = &mut islands[island_idx].by_region;
                            if by_region.is_empty() {
                                by_region.resize_with(print.num_print_regions(), Region::default);
                            }
                            by_region[print_region_id].append(infill, added, entity_overrides.as_ref());
                        }
                    };

                    let config = region_config(region);
                    let inner_count = if infill { 0 } else { extrusions.entities.iter().filter(|entity| is_inner_wall(entity)).count() };
                    let split_mixed_perimeters =
                        config.int("outer_wall_filament_id") != config.int("inner_wall_filament_id") && inner_count > 0 && inner_count < extrusions.entities.len();

                    if split_mixed_perimeters {
                        for inner in [false, true] {
                            let part: Vec<&'a ExtrusionEntityType> = extrusions.entities.iter().filter(|entity| is_inner_wall(entity) == inner).collect();
                            let mut collection = ExtrusionEntityCollection::new();
                            collection.entities.extend(part.iter().map(|&entity| entity.clone()));
                            process_extrusions(&collection, &part, false);
                        }
                    } else if extrusions.no_sort {
                        process_extrusions(extrusions, &[ee], true);
                    } else {
                        process_extrusions(extrusions, &extrusions.entities.iter().collect::<Vec<_>>(), true);
                    }
                }
            }
        }
    }

    /// GCode.cpp:7309-7424. Per filament: instances to print, and the visit sequence over them. Island-level ordering
    /// may visit an instance more than once per layer; otherwise one visit per instance.
    fn plan_filament(
        &mut self,
        filament_id: u32,
        objects_by_extruder: &[ObjectByExtruder<'a>],
        layers: &[LayerToPrint<'a>],
        ordering: Option<&[PrintInstance<'a>]>,
        single_object_instance_idx: Option<usize>,
    ) -> FilamentPlan<'a> {
        let print = self.print;
        let print_order = PrintOrder::from_int(print.config().int("print_order"));
        // Order individual islands rather than whole instances. Off for by-object sequencing,
        // sequential printing, and the explicit AsObjectList order, which tour whole instances.
        let island_level_ordering =
            print.config().int("print_sequence") != BY_OBJECT && single_object_instance_idx.is_none() && print_order != PrintOrder::AsObjectList;
        if !island_level_ordering {
            // One visit per instance, printing all of its islands.
            let instances = self.sort_print_object_instances(objects_by_extruder.len(), layers, ordering, single_object_instance_idx);
            let visits = (0..instances.len()).map(|instance_idx| InstanceVisit { instance_idx, islands: Vec::new(), first_visit: true }).collect();
            return FilamentPlan { instances, visits };
        }

        let plate_idx = print.get_plate_index();
        let wt_pos = Point::new(
            print.config().float_at("wipe_tower_x", plate_idx).round() as i64,
            print.config().float_at("wipe_tower_y", plate_idx).round() as i64,
        );

        // Build the instances and one tour node per non-empty island (a single node for
        // instances without chainable islands). Positions quantized to 1 mm so small
        // centroid drift between layers still hits the tour cache below.
        let mut instances: Vec<InstanceToPrint<'a>> = Vec::new();
        let mut nodes: Vec<IslandOrderNode> = Vec::new();
        let mut layout: Vec<(usize, bool)> = Vec::new();
        let mut node_instances: Vec<usize> = Vec::new();
        let grid = (1.0 / scaling_factor()) as i64;
        // Round to the nearest 1 mm symmetrically (integer division truncates toward
        // zero, which would make the bucket straddling the origin twice as wide).
        let q = |v: i64| (if v >= 0 { v + grid / 2 } else { v - grid / 2 }) / grid * grid;
        let quantize_to_mm = |pt: Point| Point::new(q(pt.x), q(pt.y));
        for (layer_id, object_by_extruder) in objects_by_extruder.iter().enumerate() {
            if !object_by_extruder.prints_object() || layers[layer_id].layer().is_none() {
                continue;
            }

            let islands = &object_by_extruder.islands;
            let chainable_layer = layers[layer_id].object_layer.filter(|layer| islands.len() == layer.lslices.len() + 1);
            for &instance in print.instances_of(layers[layer_id].object_idx) {
                let instance_idx = instances.len();
                instances.push(InstanceToPrint { layer_id, instance });
                layout.push((islands.len(), object_by_extruder.prints_trailing_island()));
                let node = |island_idx: Option<usize>, pos: Point| IslandOrderNode { object_id: instance.object_idx, instance_id: instance.id, island_idx, pos };
                let first_node = nodes.len();
                if let Some(obj_layer) = chainable_layer {
                    for (i, island) in islands[..islands.len() - 1].iter().enumerate() {
                        if !island.by_region.is_empty() {
                            nodes.push(node(Some(i), quantize_to_mm(obj_layer.lslices[i].contour.centroid() + instance.shift)));
                            node_instances.push(instance_idx);
                        }
                    }
                }
                if nodes.len() == first_node {
                    // No chainable islands: tour the whole instance as one stop.
                    nodes.push(node(None, quantize_to_mm(instance.shift)));
                    node_instances.push(instance_idx);
                }
            }
        }

        // Reuse the cached tour while this filament's island layout is unchanged.
        let cache_entry = self.m_ordering_cache.entry(filament_id).or_default();
        if !(cache_entry.nodes == nodes && cache_entry.layout == layout) {
            let node_points: Vec<Point> = nodes.iter().map(|node| node.pos).collect();
            let mut tour = order_points_with_strategy(&node_points, print_order, Some(&wt_pos));
            // Chained starting near the wipe tower, reversed so the layer ends near it.
            tour.reverse();

            // Group consecutive tour stops of the same instance into visits.
            let mut visits: Vec<InstanceVisit> = Vec::new();
            let mut last_visit_of_instance: Vec<Option<usize>> = vec![None; instances.len()];
            for node_idx in tour {
                let instance_idx = node_instances[node_idx];
                if visits.last().is_none_or(|visit| visit.instance_idx != instance_idx) {
                    visits.push(InstanceVisit { instance_idx, islands: Vec::new(), first_visit: last_visit_of_instance[instance_idx].is_none() });
                }
                let last = visits.len() - 1;
                visits[last].islands.extend(nodes[node_idx].island_idx);
                last_visit_of_instance[instance_idx] = Some(last);
            }
            // The trailing catch-all island has no geometry to chain by; append it to the
            // instance's last visit.
            for (instance, last_visit) in instances.iter().zip(last_visit_of_instance) {
                let Some(last_visit) = last_visit else { continue };
                let last_visit = &mut visits[last_visit];
                if last_visit.islands.is_empty() {
                    // A visit without explicit islands already prints everything.
                    continue;
                }
                let object_by_extruder = &objects_by_extruder[instance.layer_id];
                if object_by_extruder.prints_trailing_island() {
                    last_visit.islands.push(object_by_extruder.islands.len() - 1);
                }
            }
            *cache_entry = IslandOrderCacheEntry { nodes, layout, visits };
        }
        FilamentPlan { instances, visits: cache_entry.visits.clone() }
    }

    /// GCode.cpp:7743-7778. Island print order. Use the islands the tour assigned to this visit; if none,
    /// chain all islands nearest-neighbor from the current nozzle position (last_pos(),
    /// in this instance's frame after set_origin() above). Empty islands are skipped;
    /// the trailing catch-all island has no centroid to chain by and always goes last.
    fn island_order(&self, visit: &InstanceVisit, object_by_extruder: &ObjectByExtruder<'a>, object_layer: Option<&Layer>) -> Vec<usize> {
        let islands = &object_by_extruder.islands;
        // Never index past the islands (see IslandOrderCacheEntry)
        let mut island_order: Vec<usize> = visit.islands.iter().copied().filter(|&idx| idx < islands.len()).collect();
        if !island_order.is_empty() {
            return island_order;
        }
        let Some(object_layer) = object_layer.filter(|layer| islands.len() == layer.lslices.len() + 1) else {
            // Unexpected islands layout, keep the stored order.
            return (0..islands.len()).collect();
        };
        island_order.extend((0..islands.len() - 1).filter(|&i| !islands[i].by_region.is_empty()));
        if island_order.len() > 1 {
            let island_centroids: Vec<Point> = island_order.iter().map(|&i| object_layer.lslices[i].contour.centroid()).collect();
            let start_near = self.last_pos();
            let chain = chain_points(&island_centroids, self.last_pos_defined().then_some(&start_near));
            island_order = chain.iter().map(|&k| island_order[k]).collect();
        }
        if object_by_extruder.prints_trailing_island() {
            island_order.push(islands.len() - 1);
        }
        island_order
    }

    /// GCode.cpp:6614-8266.
    /// In sequential mode, process_layer is called once per each object and its copy,
    /// therefore layers will contain a single entry and single_object_instance_idx will point to the copy of the object.
    /// In non-sequential mode, process_layer is called per each print_z height with all object and support layers accumulated.
    /// For multi-material prints, this routine minimizes extruder switches by gathering extruder specific extrusion paths
    /// and performing the extruder specific extrusions together.
    pub(super) fn process_layer(
        &mut self,
        // Set of object & print layers of the same PrintObject and with the same print_z.
        layers: &[LayerToPrint<'a>],
        layer_tools: &LayerTools,
        last_layer: bool,
        // Pairs of PrintObject index and its instance index.
        ordering: Option<&[PrintInstance<'a>]>,
        most_used_extruder: usize,
        // If not set, then print all copies of all objects.
        // Otherwise print a single copy of a single object.
        single_object_instance_idx: Option<usize>,
    ) -> ExportResult<LayerResult> {
        let print = self.print;
        let print_config = print.config();

        // First object, support and raft layer, if available.
        let object_layer = layers.iter().find_map(|l| l.object_layer);
        let support_layer = layers.iter().find_map(|l| l.support_layer);
        let raft_layer = layers.iter().any(|l| {
            l.support_layer.is_some()
                && support_layer.is_some_and(|support_layer| support_layer.id() < crate::print::raft_layers(&print.objects()[l.object_idx]))
        });

        // Belt printers: a brim-only apron layer has neither an object nor a support layer.
        if object_layer.is_none() && support_layer.is_none() && layers.iter().any(|l| l.belt_brim_band.is_some()) {
            return self.process_belt_brim_layer(layers, layer_tools, single_object_instance_idx, most_used_extruder);
        }

        let Some((layer, layer_object_idx)) = layers
            .iter()
            .find_map(|l| l.object_layer.map(|layer| (layer, l.object_idx)))
            .or_else(|| layers.iter().find_map(|l| l.support_layer.map(|layer| (layer, l.object_idx))))
        else {
            return Err("a layer of the print has neither an object nor a support layer".into());
        };
        self.m_cur_layer_idx = layer.id();
        // A per-layer nozzle grouping can move the active filament to another variant column on a
        // layer boundary without a toolchange, so re-resolve the writer's config column here.
        self.refresh_filament_config_index();
        let mut result = LayerResult { layer_id: layer.id(), cooling_buffer_flush: last_layer, ..Default::default() };
        if layer_tools.extruders.is_empty() {
            // Nothing to extrude.
            return Ok(result);
        }

        // Extract 1st object_layer and support_layer of this set of layers with an equal print_z.
        let print_z = layer.print_z;
        // BBS: using layer id to judge whether the layer is first layer is wrong. Because if the normal
        // support is attached above the object, and support layers has independent layer height, then the lowest support
        // interface layer id is 0.
        let first_layer = layer.id() == 0 && layer.bottom_z().abs() < EPSILON;
        self.m_writer.set_is_first_layer(first_layer);

        // Initialize config with the 1st object to be printed at this layer.
        self.m_config.apply(layer_object_config(layer), true).map_err(|e| e.to_string())?;

        // Check whether it is possible to apply the spiral vase logic for this layer.
        // Just a reminder: A spiral vase mode is allowed for a single object, single material print only.
        self.m_enable_loop_clipping = true;
        let skirt_height = print_config.int("skirt_height");
        if self.m_spiral_vase.is_some() && layers.len() == 1 && support_layer.is_none() {
            let enable = (layer.id() > 0 || !print.has_brim())
                && (layer.id() >= skirt_height as usize && !print.has_infinite_skirt())
                && !layer.regions().iter().any(|layer_region| {
                    region_config(layer_region.region()).int("bottom_shell_layers") as usize > layer.id()
                        || layer_region.perimeters.items_count() > 1
                        || layer_region.fills.items_count() > 0
                });
            result.spiral_vase_enable = enable;
            // If we're going to apply spiralvase to this layer, disable loop clipping.
            self.m_enable_loop_clipping = !enable;
        }

        // add tag for processor
        let mut gcode = self.tag_line(ETags::LayerChange, "");
        // export layer z
        gcode += if print.is_bbl_printer() { "; Z_HEIGHT: " } else { ";Z:" };
        gcode += &format_g(print_z, 6);
        gcode.push('\n');
        // export layer height
        let height = if first_layer { print_z as f32 } else { print_z as f32 - self.m_last_layer_z };
        gcode += &self.tag_line(ETags::Height, &format_g(height as f64, 6));
        // update caches
        self.m_last_layer_z = print_z as f32;
        self.m_max_layer_z = cpp_max(self.m_max_layer_z, self.m_last_layer_z);
        self.m_last_height = height;

        // Set new layer - this will change Z and force a retraction if retract_when_changing_layer is enabled.
        if !self.m_config.string("before_layer_change_gcode").is_empty() {
            let mut config = DynamicConfig::default();
            config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index + 1)));
            config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(print_z)));
            config.set_key_value("max_layer_z", Box::new(ConfigOptionFloat::with_value(self.m_max_layer_z as f64)));
            let extruder_id = self.filament_id();
            gcode += &self.placeholder_parser_process("before_layer_change_gcode", print_config.string("before_layer_change_gcode"), extruder_id, Some(&config));
            gcode.push('\n');
        }

        let printer_structure_i3 = self.m_config.int("printer_structure") == PS_I3;
        let is_multi_extruder = self.m_config.floats("nozzle_diameter").len() > 1;

        let mut need_insert_timelapse_gcode_for_traditional = false;
        if !self.m_wipe_tower.as_ref().is_some_and(|tower| tower.enable_timelapse_print())
            && (self.is_bbl_printer() || !self.m_config.string("time_lapse_gcode").is_empty())
        {
            need_insert_timelapse_gcode_for_traditional = (printer_structure_i3 && self.m_spiral_vase.is_none()) || is_multi_extruder;
        }

        // Farthest-point timelapse enable-fold. Corexy-only: gated OFF for i3 (psI3 → A1/A2L), for
        // smooth timelapse, and whenever the toggle is unset.
        self.m_farthest_point_timelapse.enabled = self.m_config.boolean("farthest_point_timelapse")
            && self.m_config.int("timelapse_type") == TL_TRADITIONAL
            && !printer_structure_i3;
        self.m_farthest_point_timelapse.most_used_extruder = most_used_extruder;
        self.m_farthest_point_timelapse.inserted_this_layer = false;

        let mut has_insert_timelapse_gcode = false;
        let has_wipe_tower = layer_tools.has_wipe_tower && self.m_wipe_tower.is_some();

        let auto_lift_type = if self.filament_int("z_hop_types") == ZHT_NORMAL { LiftType::NormalLift } else { LiftType::SpiralLift };

        // BBS: don't use lazy_raise when enable spiral vase
        gcode += &self.change_layer(print_z); // this will increase m_layer_index
        self.update_layer_related_config(self.m_layer_index);
        self.update_placeholder_parser_with_variant_params();
        self.set_layer(Some(layer), layer_object_idx);
        self.m_object_layer_over_raft = false;

        if !need_insert_timelapse_gcode_for_traditional && !self.m_config.string("time_lapse_gcode").is_empty() && !self.is_bbl_printer() {
            gcode += &self.time_lapse_gcode(print_z, most_used_extruder, false);
        }

        if !self.m_config.string("layer_change_gcode").is_empty() {
            gcode += &self.process_layer_change_gcode(print_z, most_used_extruder, has_wipe_tower);
        }

        // BBS: set layer time fan speed after layer change gcode
        gcode += ";_SET_FAN_SPEED_CHANGING_LAYER\n";

        self.first_and_second_layer_settings(&mut gcode, first_layer, object_layer, layer_tools.extruders[0]);

        if single_object_instance_idx.is_none() {
            // Normal (non-sequential) print.
            let extruder_id = self.filament_id();
            gcode += &self.emit_custom_gcode_per_print_z(layer_tools.custom_gcode.as_ref(), extruder_id);
        }

        // GCode.cpp:5180-5183 `overhang_fan_enabled`
        let overhang_fan = self.m_enable_cooling_markers && self.m_config.booleans("enable_overhang_bridge_fan").iter().any(|&enabled| enabled != 0);
        for layer_to_print in layers {
            if let Some(object_layer) = layer_to_print.object_layer {
                // GCode.cpp:5129-5139 `prepares_overhang_estimator`
                let prepares = object_layer.regions().iter().any(|region| {
                    region.has_extrusions() && (overhang_fan || region_config(region.region()).booleans("enable_overhang_speed").iter().any(|&enabled| enabled != 0))
                });
                if prepares {
                    // `layer->lower_layer`
                    let object_layers = &print.objects()[layer_to_print.object_idx].layers;
                    let place = object_layers.iter().position(|other| std::ptr::eq::<Layer>(other, object_layer));
                    let lower_layer = place.and_then(|place| place.checked_sub(1)).map(|place| &object_layers[place]);
                    self.m_extrusion_quality_estimator.prepare_for_new_layer(layer_to_print.object_idx, lower_layer);
                }
            }
        }

        // Group extrusions by an extruder, then by an object, an island and a region.
        let mut by_extruder: ByExtruder<'a> = BTreeMap::new();
        let is_anything_overridden = layer_tools.wiping_extrusions.is_anything_overridden();

        let mut support_filaments = SupportFilaments::new();
        for (layer_to_print_idx, layer_to_print) in layers.iter().enumerate() {
            self.group_support(&mut support_filaments, &mut by_extruder, layer_tools, layer_to_print, layer_to_print_idx, layers.len());
            self.group_object_layer(&mut by_extruder, layer_tools, layer_to_print, layer_to_print_idx, layers.len());
        }

        // Farthest-point timelapse: once all this layer's extrusions are grouped, find the point
        // farthest from the camera. No-op when the subsystem is disabled.
        if self.m_farthest_point_timelapse.enabled {
            self.compute_farthest_point(layers, most_used_extruder, &support_filaments);
        }

        let mut filament_to_print_instances: BTreeMap<u32, FilamentPlan<'a>> = BTreeMap::new();
        // A mixed-color slot is absent from layer_tools.extruders by design: resolve_mixed_filaments()
        // replaced it with its physical components. Its geometry is still keyed under the slot in
        // by_extruder though, and the sublayer emitter looks the plan up by slot id, so append the
        // slots here. Appending rather than merging leaves the flush-optimized order untouched.
        let mut plan_filaments = layer_tools.extruders.clone();
        for grp in &layer_tools.mixed_sub_layer_groups {
            if !plan_filaments.contains(&grp.mixed_slot_0based) {
                plan_filaments.push(grp.mixed_slot_0based);
            }
        }
        for filament_id in plan_filaments {
            if let Some(objects_by_extruder) = by_extruder.get(&filament_id) {
                let plan = self.plan_filament(filament_id, objects_by_extruder, layers, ordering, single_object_instance_idx);
                filament_to_print_instances.insert(filament_id, plan);
            }
        }

        let layer_object_label_ids: BTreeSet<usize> =
            filament_to_print_instances.values().flat_map(|plan| &plan.instances).map(InstanceToPrint::label_object_id).collect();

        self.m_farthest_point_timelapse.layer_object_label_ids = layer_object_label_ids.clone();

        // With farthest-point-is-photo-head active, the snapshot is deferred to the inline _extrude
        // hook / layer-end fallback, so skip the layer-start placement here.
        let inline_photo = self.m_farthest_point_timelapse.enabled && self.m_farthest_point_timelapse.farthest_is_photo_head;
        // Case B (farthest point printed by a non-photo head): the firmware snapshots at the picked safe pos, so insert when
        // leaving the photo head instead.
        let is_case_b = self.m_farthest_point_timelapse.enabled && !self.m_farthest_point_timelapse.farthest_is_photo_head;
        if !need_insert_timelapse_gcode_for_traditional && self.is_bbl_printer() && !inline_photo {
            // Equivalent to the timelapse gcode placed in layer_change_gcode
            if self.filament_bool("retract_when_changing_layer") {
                gcode += &self.retract(false, false, auto_lift_type, true, ExtrusionRole::None);
            }
            gcode += &self.generate_timelapse_gcode(print_z, most_used_extruder, &layer_object_label_ids, false)?;
        }

        // A joined layer continues a tower layer whose first print is already done.
        if !layer_tools.joins_wipe_tower_layer_below() {
            if let Some(wipe_tower) = &mut self.m_wipe_tower {
                wipe_tower.set_is_first_print(true);
            }
        }

        let enable_wrapping_detection = print_config.boolean("enable_wrapping_detection");
        let mut has_insert_wrapping_detection_gcode = false;

        // Extrude the skirt, brim, support, perimeters, infill ordered by the extruders.
        self.m_skirt_group_done.resize(print.skirt_brim_groups().len(), Vec::new());

        let island_context = IslandContext {
            first_layer,
            print_z,
            most_used_extruder,
            layer_object_label_ids: &layer_object_label_ids,
            auto_lift_type,
            timelapse_before_infill: !has_wipe_tower && need_insert_timelapse_gcode_for_traditional && printer_structure_i3,
        };

        // The bands of a belt's brim on the object layers that are written, by the place in `layers` and the instance.
        let has_belt_brims = print_has_belt_brim(print);
        let mut belt_brim_emitted: BTreeSet<(usize, usize)> = BTreeSet::new();

        for &extruder_id in &layer_tools.extruders {
            if print_config.int("skirt_type") == SkirtType::StCombined.to_int() {
                for (group_idx, group) in print.skirt_brim_groups().iter().enumerate() {
                    if group.skirt.entities.is_empty() {
                        continue;
                    }
                    let mut skirt_done = std::mem::take(&mut self.m_skirt_group_done[group_idx]);
                    let start_angle = layer_object_config(layer).float("skirt_start_angle") as f32;
                    let skirt_gcode = self.generate_skirt(
                        &group.skirt,
                        Point::new(0, 0),
                        start_angle,
                        layer_tools.extruders[0],
                        layer_tools.has_skirt,
                        layer_tools.print_z,
                        layer,
                        extruder_id,
                        &mut skirt_done,
                    );
                    self.m_skirt_group_done[group_idx] = skirt_done;
                    gcode += &skirt_gcode?;
                }
            }

            if print_config.int("print_sequence") == BY_LAYER && self.m_enable_exclude_object && print_config.boolean("support_object_skip_flush") {
                // This extruder may also be printing sub-layers on behalf of a mixed slot, whose
                // instances live under the slot id. Their labels belong in the same skip set, or
                // exclude-object would not skip that geometry.
                let mixed_slots = layer_tools.mixed_sub_layer_groups.iter().filter(|grp| grp.components_0based.contains(&extruder_id));
                let all_label_ids: BTreeSet<usize> = std::iter::once(extruder_id)
                    .chain(mixed_slots.map(|grp| grp.mixed_slot_0based))
                    .filter_map(|filament| filament_to_print_instances.get(&filament))
                    .flat_map(|plan| &plan.instances)
                    .map(InstanceToPrint::label_object_id)
                    .collect();
                // Orca: A scheduled extruder may have no object instances on this layer.
                // Clear any pending mask so it cannot be emitted for the wrong toolchange.
                self.m_filament_instances_code.clear();
                if !all_label_ids.is_empty() {
                    self.m_filament_instances_code = self._encode_label_ids_to_base64(&all_label_ids.into_iter().collect::<Vec<_>>())?;
                }
            }

            // The inline _extrude hook may already have taken the snapshot mid-extrusion on a
            // previous extruder; sync so we don't insert it a second time.
            has_insert_timelapse_gcode |= self.m_farthest_point_timelapse.inserted_this_layer;

            let two_nozzles = self.m_config.floats("nozzle_diameter").len() == 2;
            let curr_is_photo_head = self.m_writer.filament().is_some_and(|filament| self.get_extruder_id(filament.id()) == most_used_extruder);
            let should_insert = curr_is_photo_head != is_case_b;
            let gcode_toolchange;
            if has_wipe_tower {
                let finish_tower_layer = extruder_id == layer_tools.extruders[layer_tools.extruders.len() - 1] && layer_tools.wipe_tower_layer_ends;
                if self.is_empty_wipe_tower_gcode(extruder_id as i32, finish_tower_layer)? {
                    gcode_toolchange = String::new();
                } else {
                    if need_insert_timelapse_gcode_for_traditional && !has_insert_timelapse_gcode && !inline_photo && (!two_nozzles || should_insert) {
                        gcode += &self.retract(false, false, auto_lift_type, true, ExtrusionRole::None);
                        self.m_writer.add_object_change_labels(&mut gcode);

                        gcode += &self.generate_timelapse_gcode(print_z, most_used_extruder, &layer_object_label_ids, false)?;
                        has_insert_timelapse_gcode = true;
                    }

                    if enable_wrapping_detection && !has_insert_wrapping_detection_gcode {
                        gcode += &self.retract(false, false, auto_lift_type, true, ExtrusionRole::None);
                        gcode += &self.insert_wrapping_detection_gcode(print_z, most_used_extruder);
                        has_insert_wrapping_detection_gcode = true;
                    }
                    gcode_toolchange = self.wipe_tower_tool_change(extruder_id as i32, finish_tower_layer)?;
                }
            } else {
                if need_insert_timelapse_gcode_for_traditional
                    && !has_insert_timelapse_gcode
                    && !inline_photo
                    && self.m_writer.need_toolchange(extruder_id)
                    && two_nozzles
                    && self.m_writer.filament().is_some()
                    && should_insert
                {
                    gcode += &self.retract(false, false, auto_lift_type, true, ExtrusionRole::None);
                    self.m_writer.add_object_change_labels(&mut gcode);

                    gcode += &self.generate_timelapse_gcode(print_z, most_used_extruder, &layer_object_label_ids, false)?;
                    has_insert_timelapse_gcode = true;
                }

                if enable_wrapping_detection && !has_insert_wrapping_detection_gcode {
                    gcode += &self.retract(false, false, auto_lift_type, true, ExtrusionRole::None);
                    gcode += &self.insert_wrapping_detection_gcode(print_z, most_used_extruder);
                    has_insert_wrapping_detection_gcode = true;
                }

                gcode_toolchange = self.set_extruder(extruder_id, print_z, false, -1, false);
            }

            if !gcode_toolchange.is_empty() {
                // Disable vase mode for layers that has toolchange
                result.spiral_vase_enable = false;
            }
            gcode += &gcode_toolchange;

            // let analyzer tag generator aware of a role type change
            if layer_tools.has_wipe_tower && self.m_wipe_tower.is_some() {
                self.m_last_processor_extrusion_role = ExtrusionRole::WipeTower;
            }

            // Belt printers: now that this pass's tool is selected, lay down any apron band beside the object layers whose brim
            // filament is this extruder, before the object extrusion at this Z.
            if has_belt_brims {
                let saved_origin = self.m_origin;
                gcode += &self.emit_belt_brim_bands(layers, single_object_instance_idx, extruder_id)?;
                self.set_origin(saved_origin);
            }

            let empty_plan = FilamentPlan::default();
            let filament_plan = filament_to_print_instances.get(&extruder_id).unwrap_or(&empty_plan);
            let objects_by_extruder: &[ObjectByExtruder<'a>] = by_extruder.get(&extruder_id).map_or(&[], |objects| objects);

            // We are almost ready to print. However, we must go through all the objects twice to print the overridden extrusions first
            // (infill/perimeter wiping feature):
            for print_wipe_extrusions in if is_anything_overridden { &[true, false][..] } else { &[false] } {
                let print_wipe_extrusions = *print_wipe_extrusions;
                if is_anything_overridden && !print_wipe_extrusions {
                    gcode += "; PURGING FINISHED\n";
                }

                for visit in &filament_plan.visits {
                    let instance_to_print = &filament_plan.instances[visit.instance_idx];
                    let inst = &instance_to_print.instance;
                    let object_by_extruder = &objects_by_extruder[instance_to_print.layer_id];
                    if visit.first_visit && print_wipe_extrusions == is_anything_overridden {
                        gcode += &self.generate_object_skirt_group(inst, layer_tools, layer, extruder_id)?;
                        if has_belt_brims && has_belt_brim(print_config, object_config(inst.print_object)) {
                            // Coincident belt brim: once, only in the pass of this object's brim filament.
                            if extruder_id == belt_brim_filament(inst.print_object) - 1 && belt_brim_emitted.insert((instance_to_print.layer_id, inst.id)) {
                                gcode += &self.generate_belt_object_brim(inst, layers[instance_to_print.layer_id].object_layer)?;
                            }
                        } else {
                            gcode += &self.generate_object_brim(inst, first_layer, extruder_id)?;
                        }
                    }

                    let layer_to_print = &layers[instance_to_print.layer_id];
                    let object_layer_over_raft = self.start_instance(&mut gcode, instance_to_print, layer_to_print)?;
                    if let Some(support) = object_by_extruder.support.filter(|_| visit.first_visit) {
                        self.set_layer(layer_to_print.support_layer, inst.object_idx);
                        self.m_object_layer_over_raft = false;

                        // When starting a new object, use the external motion planner for the first travel move.
                        self.start_object_copy(inst);

                        // BBS
                        let support_extrusion_role = object_by_extruder.support_extrusion_role;
                        let is_overridden = if support_extrusion_role == ExtrusionRole::SupportMaterialInterface {
                            layer_tools.wiping_extrusions.is_support_interface_overridden(layer_to_print.object_idx)
                        } else {
                            layer_tools.wiping_extrusions.is_support_overridden(layer_to_print.object_idx)
                        };
                        if is_overridden == print_wipe_extrusions {
                            // support_extrusion_role is erSupportMaterial, erSupportTransition, erSupportMaterialInterface or erMixed for
                            // all extrusion paths.
                            gcode += &self.extrude_support(support, support_extrusion_role)?;

                            // Make sure ironing is the last
                            if matches!(support_extrusion_role, ExtrusionRole::Mixed | ExtrusionRole::SupportMaterialInterface) {
                                gcode += &self.extrude_support(support, ExtrusionRole::Ironing)?;
                            }
                        }

                        self.set_layer(layer_to_print.layer(), inst.object_idx);
                        self.m_object_layer_over_raft = object_layer_over_raft;
                    }
                    // Sequential tool path ordering of multiple parts within the same object, aka. perimeter tracking (#5511)
                    let mut island_order = self.island_order(visit, object_by_extruder, layer_to_print.object_layer);
                    // Pellet printers (GingerSlicer): order them by the real distance between them, and tell each island where
                    // the next one starts.
                    let mut island_entry = None;
                    if prints_single_path(print, &object_by_extruder.islands) {
                        let (tour, entry) = pellet_island_order(&object_by_extruder.islands, self.last_pos());
                        if visit.islands.is_empty() {
                            island_order = tour;
                        }
                        island_entry = Some(entry);
                    }
                    for (island_seq, &island_idx) in island_order.iter().enumerate() {
                        let next_island = island_entry.as_ref().and_then(|entry| island_order.get(island_seq + 1).map(|&next| entry[next]));
                        let island = &object_by_extruder.islands[island_idx];
                        let by_region_specific = if is_anything_overridden {
                            std::borrow::Cow::Owned(island.by_region_per_copy(inst.id, extruder_id, print_wipe_extrusions))
                        } else {
                            std::borrow::Cow::Borrowed(&island.by_region[..])
                        };
                        self.start_object_copy(inst);
                        self.extrude_island(&mut gcode, &by_region_specific, next_island, &island_context, &mut has_insert_timelapse_gcode)?;
                    }

                    if self.m_config.boolean("gcode_label_objects") {
                        gcode += "; stop printing ";
                        gcode += &object_label(inst);
                    }
                    self.end_instance(instance_to_print);
                }
            }

            // Mixed-color sublayer extrusion: if this extruder is a component of a mixed sublayer
            // group, extrude the mixed slot's geometry at the appropriate sub-Z with scaled flow.
            for grp in &layer_tools.mixed_sub_layer_groups {
                let Some(sub_idx) = grp.components_0based.iter().position(|&component| component == extruder_id) else { continue };
                let Some(plan) = filament_to_print_instances.get(&grp.mixed_slot_0based).filter(|plan| !plan.instances.is_empty()) else { continue };
                let slot = MixedSlotToPrint { grp, sub_idx, instances: &plan.instances, objects: &by_extruder[&grp.mixed_slot_0based] };
                self.print_mixed_group(&mut gcode, layers, &slot, height, &island_context, &mut has_insert_timelapse_gcode)?;
            }
            // Flush any pending object end label before leaving the sublayer block, otherwise the
            // wipe tower's add_object_end_labels may consume it into a local temp string and the
            // M625 would be lost for BBL printers.
            if !layer_tools.mixed_sub_layer_groups.is_empty() {
                self.m_writer.add_object_end_labels(&mut gcode);
                self.m_nominal_z = print_z;
                self.m_need_change_layer_lift_z = true;
            }
        }
        if has_belt_brims {
            self.emit_orphan_belt_brims(&mut gcode, layers, single_object_instance_idx, print_z, &mut belt_brim_emitted)?;
        }

        if first_layer {
            self.m_initial_layer_extruders.extend(by_extruder.iter().filter(|(_, objects)| !objects.is_empty()).map(|(&id, _)| id));
        }

        // The inline _extrude hook may have taken the snapshot; sync.
        has_insert_timelapse_gcode |= self.m_farthest_point_timelapse.inserted_this_layer;

        // Farthest-point-is-photo-head layer-end fallback. If the head never passed within tolerance of
        // the farthest point during extrusion (so the inline hook never fired) insert the snapshot here.
        if inline_photo && !has_insert_timelapse_gcode {
            if self.filament_bool("retract_when_changing_layer") {
                gcode += &self.retract(false, false, auto_lift_type, true, ExtrusionRole::None);
            }
            self.m_writer.add_object_change_labels(&mut gcode);
            gcode += &self.generate_timelapse_gcode(print_z, most_used_extruder, &layer_object_label_ids, false)?;
            has_insert_timelapse_gcode = true;
        }

        if need_insert_timelapse_gcode_for_traditional && !has_insert_timelapse_gcode {
            // The traditional model of thin-walled object will have flaws for I3
            let traditional = self.m_config.int("timelapse_type") == TL_TRADITIONAL;
            if printer_structure_i3 && traditional {
                self.m_support_traditional_timelapse = false;
            }

            // The traditional model will have flaws for multi_extruder when switching extruder
            if self.m_config.floats("nozzle_diameter").len() == 2
                && traditional
                && self.m_writer.filament().is_some_and(|filament| self.get_extruder_id(filament.id()) != most_used_extruder)
            {
                self.m_support_traditional_timelapse = false;
            }
            if self.filament_bool("retract_when_changing_layer") {
                gcode += &self.retract(false, false, auto_lift_type, true, ExtrusionRole::None);
            }
            self.m_writer.add_object_change_labels(&mut gcode);

            gcode += &self.generate_timelapse_gcode(print_z, most_used_extruder, &layer_object_label_ids, false)?;
        }

        result.gcode = gcode;
        result.cooling_buffer_flush = object_layer.is_some() || raft_layer || last_layer;
        Ok(result)
    }
}
