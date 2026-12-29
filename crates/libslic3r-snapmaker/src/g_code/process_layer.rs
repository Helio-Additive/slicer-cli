//! GCode.cpp:4833-5167 and 5174-7163: one layer of the print, its extrusions grouped by extruder, object and island.
//!
//! FIDELITY-NOTE: the parts of `process_layer` for the calibration prints the command line has no name for are left out
//! (GCode.cpp:5494-5503, 5513-5553: speeds, input shaping and junction deviation). The pointillism of mixed filaments is switched off in the C++ itself:
//! `pointillism_sequence_for_row_for_gcode` (GCode.cpp:4553-4618) returns nothing, its body is in `#if 0`.

use super::extrude::{entity_role, Region};
use super::local_z::LocalZPasses;
use super::travel::get_instance_name;
use super::{ETags, ExportResult, GCode, LayerResult, LayerToPrint};
use crate::config_access::ConfigAccess;
use crate::extruder::cpp_max;
use crate::g_code_writer::gcode_flavor;
use crate::gcode::tool_ordering::LayerTools;
use crate::print::{layer_object_config, object_config, region_config, PrintInstance};
use crate::print_config::enums::{DraftShield, GCodeFlavor, SkirtType};
use crate::print_config::flow_variant::{ConfigFlowDomain, FlowValue};
use libslic3r::config::{ConfigBase, ConfigEnum, ConfigOptionFloat, ConfigOptionInt, DynamicConfig};
use libslic3r::custom_g_code::{Item, Type as CustomGCodeType};
use libslic3r::extrusion_entity::{ExtrusionEntity, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionLoop, ExtrusionRole};
use libslic3r::g_code_writer::format_g;
use libslic3r::geometry::{BoundingBox, Point};
use libslic3r::layer::Layer;
use libslic3r::print_region::PrintRegion;
use libslic3r::shortest_path::chain_segments_greedy;
use libslic3r::libslic3r::EPSILON;
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::rc::Rc;

/// PrintConfig.hpp:233 `PrintSequence::ByLayer`, `ByObject`; PrintConfig.hpp:239 `PrintOrder::Default`
const BY_LAYER: i32 = 0;
const BY_OBJECT: i32 = 1;
const PRINT_ORDER_DEFAULT: i32 = 0;

/// PrintConfig.hpp `PrinterStructure::psI3`
const PS_I3: i32 = 2;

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
}

impl<'a> Island<'a> {
    pub(super) fn region(&mut self, print_region_id: usize, num_print_regions: usize) -> &mut Region<'a> {
        if self.by_region.is_empty() {
            self.by_region.resize_with(num_print_regions, Region::default);
        }
        &mut self.by_region[print_region_id]
    }
}

pub(super) type ByExtruder<'a> = BTreeMap<u32, Vec<ObjectByExtruder<'a>>>;

/// GCode.hpp:485-500 `struct InstanceToPrint`. `object_by_extruder` is the entry at `layer_id`.
pub(super) struct InstanceToPrint<'a> {
    pub layer_id: usize,
    pub instance: PrintInstance<'a>,
}

impl InstanceToPrint<'_> {
    fn label_object_id(&self) -> usize {
        self.instance.get_labeled_id()
    }
}

/// GCode.cpp:4809-4818 `object_by_extruder`
fn object_by_extruder<'m, 'a>(by_extruder: &'m mut ByExtruder<'a>, extruder_id: u32, object_idx: usize, num_objects: usize) -> &'m mut ObjectByExtruder<'a> {
    let objects = by_extruder.entry(extruder_id).or_default();
    if objects.is_empty() {
        objects.resize_with(num_objects, ObjectByExtruder::default);
    }
    &mut objects[object_idx]
}

/// GCode.cpp:4820-4831 `object_islands_by_extruder`
pub(super) fn object_islands_by_extruder<'m, 'a>(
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
pub(super) fn flattened(collection: &ExtrusionEntityCollection) -> Vec<&ExtrusionEntityType> {
    let mut out = Vec::new();
    for entity in &collection.entities {
        match entity {
            ExtrusionEntityType::Collection(inner) => out.extend(flattened(inner)),
            entity => out.push(entity),
        }
    }
    out
}

/// The islands of a layer, by the point an extrusion starts at.
pub(super) struct IslandFinder<'a> {
    layer: &'a Layer,
    /// `layer.lslices_bboxes`, which the shared layers of a live print leave empty
    lslices_bboxes: Vec<BoundingBox>,
    slices_test_order: Vec<usize>,
}

impl<'a> IslandFinder<'a> {
    pub fn new(layer: &'a Layer) -> Self {
        let lslices_bboxes: Vec<BoundingBox> = layer.lslices.iter().map(|expoly| BoundingBox::from_points(&expoly.contour.points)).collect();
        let area = |i: usize| {
            let size = lslices_bboxes[i].size();
            size.x as f64 * size.y as f64
        };
        // Traverse the slices in an increasing order of bounding box size, so that the islands inside another islands are tested first,
        // so we can just test a point inside ExPolygon::contour and we may skip testing the holes.
        let mut slices_test_order: Vec<usize> = (0..layer.lslices.len()).collect();
        slices_test_order.sort_by(|&i, &j| area(i).total_cmp(&area(j)));
        IslandFinder { layer, lslices_bboxes, slices_test_order }
    }

    fn point_inside_surface(&self, i: usize, point: &Point) -> bool {
        let bbox = &self.lslices_bboxes[i];
        point.x >= bbox.min.x && point.x < bbox.max.x && point.y >= bbox.min.y && point.y < bbox.max.y && self.layer.lslices[i].contour.contains(point)
    }

    /// The slice the first point of the extrusions fits inside, or the number of the slices if it does not fit inside any.
    pub fn island_of(&self, extrusions: &ExtrusionEntityType) -> usize {
        let first_point = first_point_of(extrusions);
        let found = first_point.and_then(|point| self.slices_test_order.iter().copied().find(|&i| self.point_inside_surface(i, &point)));
        found.unwrap_or(self.layer.lslices.len())
    }
}

/// GCode.cpp:4763-4807 `split_extrusion_collection_for_multi_perimeter_pattern`, with the filament that 5580-5600
/// `grouped_manual_pattern_mixed_filament_id` finds: the walls of an island by their zero based extruder, when the pattern
/// of the mixed filament has a group for each wall. Empty otherwise.
///
/// The C++ copies the walls to new collections, which take `no_sort` of the island. No island of walls has it, so the walls
/// themselves go to the region.
fn split_for_multi_perimeter_pattern<'a>(
    source: &'a ExtrusionEntityCollection,
    // `inset_idx` of the paths the Local-Z passes leave
    wall_insets: Option<&[i32]>,
    layer_tools: &LayerTools,
    region: &PrintRegion,
) -> BTreeMap<u32, Vec<&'a ExtrusionEntityType>> {
    let mut out_by_extruder: BTreeMap<u32, Vec<&'a ExtrusionEntityType>> = BTreeMap::new();
    let Some(mixed) = layer_tools.mixed.as_ref().filter(|mixed| mixed.num_physical > 0) else { return out_by_extruder };
    let mixed_filament_id = layer_tools.wall_filament_1based(region);
    if !mixed.has_grouped_manual_pattern(mixed_filament_id) {
        return out_by_extruder;
    }
    for (idx, entity) in flattened(source).into_iter().enumerate() {
        let inset_idx = match entity {
            ExtrusionEntityType::Loop(eloop) => eloop.inset_idx,
            ExtrusionEntityType::MultiPath(multi_path) => multi_path.inset_idx,
            _ => wall_insets.map_or(-1, |wall_insets| wall_insets[idx]),
        };
        let perimeter_index = if inset_idx >= 0 {
            inset_idx
        } else if entity_role(entity) == ExtrusionRole::ExternalPerimeter {
            0
        } else {
            1
        };
        let extruder_id = mixed.mixed_mgr.resolve_perimeter(mixed_filament_id, mixed.num_physical, layer_tools.layer_index, perimeter_index, 0., 0., false);
        if extruder_id == 0 || extruder_id as usize > mixed.num_physical {
            continue;
        }
        out_by_extruder.entry(extruder_id - 1).or_default().push(entity);
    }
    out_by_extruder
}

impl<'a> Region<'a> {
    /// GCode.cpp:9490-9535. This function takes the eec and appends its entities to either perimeters or infills of this
    /// Region (depending on the first parameter). It also saves the ExtruderPerCopy struct (for each entity), that holds
    /// information about which extruders should be used for which copy.
    pub(super) fn append(&mut self, infill: bool, ee: &'a ExtrusionEntityType, eec: &'a ExtrusionEntityCollection, copies_extruder: Option<&Rc<Vec<i32>>>) {
        // We are going to manipulate either perimeters or infills, exactly in the same way.
        let (entities, overrides) =
            if infill { (&mut self.infills, &mut self.infills_overrides) } else { (&mut self.perimeters, &mut self.perimeters_overrides) };

        // First we append the entities, there are eec->entities.size() of them:
        let old_size = entities.len();
        if eec.no_sort {
            entities.push(ee);
        } else {
            entities.extend(&eec.entities);
        }

        if let Some(copies_extruder) = copies_extruder {
            // Don't reallocate overrides if not needed.
            // Missing overrides are implicitely considered non-overridden.
            overrides.resize(old_size, None);
            overrides.resize(entities.len(), Some(Rc::clone(copies_extruder)));
        }
    }
}

impl<'a> Island<'a> {
    /// GCode.cpp:9434-9488. Goes through by_region and returns the entities that are to be printed during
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

/// GCode.cpp:5050-5076 `Skirt::find_start_point`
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

/// ShortestPath.cpp `chain_print_object_instances(const std::vector<const PrintObject*>&, const Point*)`
pub(crate) fn chain_print_object_instances<'a>(instances: &[PrintInstance<'a>], start_near: Option<&Point>) -> Vec<PrintInstance<'a>> {
    // Sliced PrintObjects are centered, object->instances()[j].shift is the center of the PrintObject in G-code coordinates.
    let ordered = chain_segments_greedy(|idx: usize, _first_point: bool| instances[idx].shift, instances.len(), start_near);
    ordered.iter().map(|segment_and_reversal| instances[segment_and_reversal.0]).collect()
}

/// GCode.cpp:8720-8732: the eight bytes of `value`, the lowest first, in base64 (`boost::beast::detail::base64::encode`).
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
    /// GCode.cpp:8734-8752
    pub(super) fn _encode_label_ids_to_base64(&self, ids: &[usize]) -> ExportResult<String> {
        let mut bitset = 0_u64;
        for id in ids {
            // `std::lower_bound`: the first of two equal ids, as objects of two files can have them.
            let index = self.m_label_objects_ids.partition_point(|other| other < id);
            if self.m_label_objects_ids.get(index) != Some(id) {
                return Err("Unknown label object id!".into());
            }
            bitset |= 1 << index;
        }
        if bitset == 0 {
            return Err("Label object id error!".into());
        }
        Ok(encode_base64(bitset))
    }

    /// GCode.cpp:4833-4886
    pub(super) fn sort_print_object_instances(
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

    /// GCode.cpp:4890-4971 `ProcessLayer::emit_custom_gcode_per_print_z`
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

    /// GCode.cpp:4974-5048 and 5105-5149. The skirt is extruded with the first extruder of the layer.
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
        let has_skirt = print.has_skirt() && !skirt.entities.is_empty() && tools_have_skirt;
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
        let layer_skirt_flow = print.skirt_flow()?.with_height((skirt_done[skirt_done.len() - 1] - previous) as f32 as f64)?;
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
            let speed = self.process_flow_value("support_speed");
            gcode += &self.extrude_loop(skirt_loop, "skirt", speed, &[], start_point)?;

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

    /// The skirt of one object instance (GCode.cpp:6858-6869 and 6888-6900).
    fn generate_object_skirt(&mut self, instance: &PrintInstance<'a>, layer_tools: &LayerTools, layer: &Layer, extruder_id: u32, first_layer: bool) -> ExportResult<String> {
        let print = self.print;
        let key = (instance.object_idx, instance.id);
        // BBS: per-object-instance skirt ledger
        let mut object_skirt_done = self.m_object_skirt_done.remove(&key).unwrap_or_default();
        if first_layer {
            object_skirt_done.clear();
        }
        let start_angle = object_config(instance.print_object).float("skirt_start_angle") as f32;
        let gcode = self.generate_skirt(
            print.object_skirt(instance.object_idx),
            instance.shift,
            start_angle,
            extruder_id,
            true,
            layer_tools.print_z,
            layer,
            extruder_id,
            &mut object_skirt_done,
        );
        self.m_object_skirt_done.insert(key, object_skirt_done);
        gcode
    }

    /// GCode.cpp:5286-5298, the lambda `insert_timelapse_gcode`
    fn insert_timelapse_gcode(&mut self, print_z: f64) -> String {
        if self.m_config.string("time_lapse_gcode").is_empty() {
            return String::new();
        }
        let mut config = DynamicConfig::default();
        config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index)));
        config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(print_z)));
        config.set_key_value("max_layer_z", Box::new(ConfigOptionFloat::with_value(self.m_max_layer_z as f64)));
        let extruder_id = self.m_writer.extruder_id_or_0();
        let templ = self.print.config().string("time_lapse_gcode");
        self.placeholder_parser_process("timelapse_gcode", templ, extruder_id, Some(&config)) + "\n"
    }

    /// GCode.cpp:5307-5318, 6740-6751, 7053-7064, 7135-7146
    fn append_timelapse_gcode(&mut self, gcode: &mut String, print_z: f64) {
        let timelapse_gcode = self.insert_timelapse_gcode(print_z);
        if !timelapse_gcode.is_empty() {
            *gcode += &timelapse_gcode;
            self.m_writer.set_current_position_clear(false);
            // BBS: check whether custom gcode changes the z position. Update if changed
            self.update_z_from_gcode(&timelapse_gcode);
        }
    }

    /// The brim loops of an object or its support (GCode.cpp:6796-6802, 6957-6964, 7010-7017).
    fn extrude_brim(&mut self, gcode: &mut String, brim: &ExtrusionEntityCollection) -> ExportResult<()> {
        self.set_origin_to(Point::new(0, 0));
        self.m_avoid_crossing_perimeters.use_external_mp(true);
        for ee in &brim.entities {
            let speed = self.process_flow_value("support_speed");
            *gcode += &self.extrude_entity(ee, "brim", speed, &[])?;
        }
        self.m_avoid_crossing_perimeters.use_external_mp(false);
        // Allow a straight travel move to the first object point.
        self.m_avoid_crossing_perimeters.disable_once();
        Ok(())
    }

    /// When starting a new object, use the external motion planner for the first travel move. (GCode.cpp:6943-6949)
    pub(super) fn start_object_copy(&mut self, instance: &PrintInstance<'a>) {
        let this_object_copy = (Some(instance.object_idx), instance.shift);
        if self.m_last_obj_copy != this_object_copy {
            self.m_avoid_crossing_perimeters.use_external_mp_once();
        }
        self.m_last_obj_copy = this_object_copy;
        self.set_origin_to(instance.shift);
    }

    /// GCode.cpp:5415-5490: the settings that change with the first and the second layer.
    fn first_and_second_layer_settings(&mut self, gcode: &mut String, first_layer: bool) {
        let print = self.print;
        let round = |v: f64| (v + 0.5).floor() as u32;
        let default_acceleration = self.process_flow_value("default_acceleration");
        let initial_layer_acceleration = self.process_flow_value("initial_layer_acceleration");
        let default_jerk = self.process_flow_value("default_jerk");
        let initial_layer_jerk = self.process_flow_value("initial_layer_jerk");
        // BBS
        if first_layer {
            // Orca: we don't need to optimize the Klipper as only set once
            if default_acceleration > 0.0 && initial_layer_acceleration > 0.0 {
                *gcode += &self.m_writer.set_print_acceleration(round(initial_layer_acceleration));
            }

            if default_jerk > 0.0 && initial_layer_jerk > 0.0 {
                *gcode += &self.m_writer.set_jerk_xy(initial_layer_jerk);
            }

            let junction_deviation = self.process_flow_value("default_junction_deviation");
            if self.m_writer.get_gcode_flavor() == GCodeFlavor::GcfMarlinFirmware && junction_deviation > 0.0 {
                *gcode += &self.m_writer.set_junction_deviation(junction_deviation);
            }
        }

        if first_layer || self.m_second_layer_things_done {
            return;
        }
        if print.is_bbl_printer() {
            // BBS: open powerlost recovery
            *gcode += "; open powerlost recovery\n";
            *gcode += "M1003 S1\n";
            // BBS: open first layer inspection at second layer
            if print.config().boolean("scan_first_layer") {
                // BBS: retract first to avoid droping when scan model
                *gcode += &self.retract_default();
                *gcode += "M976 S1 P1 ; scan model before printing 2nd layer\n";
                *gcode += "M400 P100\n";
                *gcode += &self.unretract(0.0);
            }
        }
        // Reset acceleration at sencond layer
        // Orca: only set once, don't need to call set_accel_and_jerk
        if default_acceleration > 0.0 && initial_layer_acceleration > 0.0 {
            *gcode += &self.m_writer.set_print_acceleration(round(default_acceleration));
        }

        if default_jerk > 0.0 && initial_layer_jerk > 0.0 {
            *gcode += &self.m_writer.set_jerk_xy(default_jerk);
        }

        // Reset TRAVEL acceleration and jerk at second layer
        let travel_acceleration = self.process_flow_value("travel_acceleration");
        let first_layer_travel_accel = self.m_config.float_or_percent("first_layer_travel_acceleration").get_abs_value(travel_acceleration);
        if default_acceleration > 0.0 && travel_acceleration > 0.0 && first_layer_travel_accel > 0.0 {
            *gcode += &self.m_writer.set_travel_acceleration(round(travel_acceleration));
        }
        let travel_jerk = self.process_flow_value("travel_jerk");
        let first_layer_travel_jerk = self.m_config.float_or_percent("first_layer_travel_jerk").get_abs_value(travel_jerk);
        if default_jerk > 0.0 && travel_jerk > 0.0 && first_layer_travel_jerk > 0.0 {
            *gcode += &self.m_writer.set_jerk_xy(travel_jerk);
        }

        // Transition from 1st to 2nd layer. Adjust nozzle temperatures as prescribed by the nozzle dependent
        // nozzle_temperature_initial_layer vs. temperature settings.
        let current_only = print.config().boolean("single_extruder_multi_material") || self.m_ooze_prevention.enable;
        for extruder_id in self.m_writer.extruder_ids() {
            if current_only && extruder_id != self.m_writer.extruder_id_or_0() {
                // In single extruder multi material mode, set the temperature for the current extruder only.
                continue;
            }
            let temperature = print.config().flow_int("nozzle_temperature", ConfigFlowDomain::Filament, extruder_id);
            if temperature > 0 && temperature != print.config().flow_int("nozzle_temperature_initial_layer", ConfigFlowDomain::Filament, extruder_id) {
                *gcode += &self.m_writer.set_temperature(temperature as u32, false, extruder_id as i32);
            }
        }

        // BBS: bed temperature accommodates the highest-temperature filament of the print
        // (max over all used extruders instead of the first extruder of this layer only).
        let bed_temp = self.get_bed_temperature_max(false);
        *gcode += &self.m_writer.set_bed_temperature(bed_temp, false);
        // Mark the temperature transition from 1st to 2nd layer to be finished.
        self.m_second_layer_things_done = true;
    }

    /// GCode.cpp:5835-5926: the extruders of an object's support.
    fn group_support<'b>(
        &self,
        by_extruder: &mut ByExtruder<'b>,
        layer_tools: &LayerTools,
        layer_to_print: &LayerToPrint<'a>,
        layer_to_print_idx: usize,
        num_layers: usize,
    ) where
        'a: 'b,
    {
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

    /// GCode.cpp:5928-6248: the extrusions of an object layer, grouped by extruder, island and region.
    fn group_object_layer<'b>(
        &self,
        by_extruder: &mut ByExtruder<'b>,
        layer_tools: &LayerTools,
        layer_to_print: &LayerToPrint<'a>,
        layer_to_print_idx: usize,
        num_layers: usize,
        local_z_passes: &'b LocalZPasses<'a>,
    ) where
        'a: 'b,
    {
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
        let island_finder = IslandFinder::new(layer);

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
                    if extrusions.first_point().is_none() {
                        // This shouldn't happen but first_point() would fail.
                        continue;
                    }
                    // What the Local-Z passes of the layer do not print
                    let base = if local_z_passes.base.is_empty() { None } else { local_z_passes.base.get(&print.entity_place(extrusions)) };
                    let (ee, extrusions, wall_insets) = match base {
                        None => (ee, extrusions, None),
                        Some(None) => continue,
                        Some(Some(clipped)) => {
                            let ExtrusionEntityType::Collection(extrusions) = &clipped.entity else { continue };
                            (&clipped.entity, extrusions, Some(&clipped.wall_insets[..]))
                        }
                    };

                    // This extrusion is part of certain Region, which tells us which extruder should be used for it:
                    let mut correct_extruder_id = if infill { layer_tools.infill_filament(extrusions, region) } else { layer_tools.wall_filament(region) };
                    if !is_anything_overridden && !infill {
                        let mut split_by_extruder = split_for_multi_perimeter_pattern(extrusions, wall_insets, layer_tools, region);
                        if split_by_extruder.len() >= 2 {
                            for (extruder, walls) in split_by_extruder {
                                let islands = object_islands_by_extruder(by_extruder, extruder, layer_to_print_idx, num_layers, n_slices + 1);
                                let region = islands[island_finder.island_of(walls[0])].region(print_region_id, print.num_print_regions());
                                region.perimeters.extend(walls);
                            }
                            continue;
                        }
                        if let Some((extruder, _)) = split_by_extruder.pop_first() {
                            correct_extruder_id = extruder;
                        }
                    }
                    if !layer_tools.has_extruder(correct_extruder_id) {
                        // this entity is not overridden, but its extruder is not in layer_tools - we'll print it
                        // by last extruder on this layer (could happen e.g. when a wiping object is taller than others - dontcare
                        // extruders are eradicated from layer_tools)
                        correct_extruder_id = layer_tools.extruders[layer_tools.extruders.len() - 1];
                    }
                    // Let's recover vector of extruder overrides:
                    let mut printing_extruders = vec![correct_extruder_id];
                    let mut entity_overrides = None;
                    if is_anything_overridden {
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

                    let island_idx = island_finder.island_of(ee);

                    // Now we must add this extrusion into the by_extruder map, once for each extruder that will print it:
                    for &extruder in &printing_extruders {
                        let islands = object_islands_by_extruder(by_extruder, extruder, layer_to_print_idx, num_layers, n_slices + 1);
                        let region = islands[island_idx].region(print_region_id, print.num_print_regions());
                        region.append(infill, ee, extrusions, entity_overrides.as_ref());
                    }
                }
            }
        }
    }

    /// GCode.cpp:5169-7163.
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

        let Some((layer, layer_object_idx)) = layers
            .iter()
            .find_map(|l| l.object_layer.map(|layer| (layer, l.object_idx)))
            .or_else(|| layers.iter().find_map(|l| l.support_layer.map(|layer| (layer, l.object_idx))))
        else {
            return Err("a layer of the print has neither an object nor a support layer".into());
        };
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
        self.m_config.apply(layer_object_config(layer), true);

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
            let extruder_id = self.m_writer.extruder_id_or_0();
            gcode += &self.placeholder_parser_process("before_layer_change_gcode", print_config.string("before_layer_change_gcode"), extruder_id, Some(&config));
            gcode.push('\n');
        }

        let by_layer = print_config.int("print_sequence") == BY_LAYER;
        let structure_i3 = self.m_config.int("printer_structure") == PS_I3;
        let need_insert_timelapse_gcode_for_traditional =
            structure_i3 && self.m_spiral_vase.is_none() && !self.m_wipe_tower.as_ref().is_some_and(|tower| tower.enable_timelapse_print()) && by_layer;
        let mut has_insert_timelapse_gcode = false;
        let has_wipe_tower = layer_tools.has_wipe_tower && self.m_wipe_tower.is_some();

        // BBS: don't use lazy_raise when enable spiral vase
        gcode += &self.change_layer(print_z); // this will increase m_layer_index
        self.m_layer = Some(layer);
        self.m_layer_object_idx = layer_object_idx;
        self.m_object_layer_over_raft = false;
        if self.is_bbl_printer() {
            if structure_i3 && !need_insert_timelapse_gcode_for_traditional && self.m_spiral_vase.is_none() && by_layer {
                self.append_timelapse_gcode(&mut gcode, print_z);
            }
        } else {
            gcode += &self.insert_timelapse_gcode(print_z);
        }
        if !self.m_config.string("layer_change_gcode").is_empty() {
            let mut config = DynamicConfig::default();
            config.set_key_value("layer_num", Box::new(ConfigOptionInt::with_value(self.m_layer_index)));
            config.set_key_value("layer_z", Box::new(ConfigOptionFloat::with_value(print_z)));
            let extruder_id = self.m_writer.extruder_id_or_0();
            gcode += &self.placeholder_parser_process("layer_change_gcode", print_config.string("layer_change_gcode"), extruder_id, Some(&config));
            gcode.push('\n');
        }
        // BBS: set layer time fan speed after layer change gcode
        gcode += ";_SET_FAN_SPEED_CHANGING_LAYER\n";

        gcode += &self.calibration_layer_gcode(print_z);

        self.first_and_second_layer_settings(&mut gcode, first_layer);

        if single_object_instance_idx.is_none() {
            // Normal (non-sequential) print.
            let extruder_id = self.m_writer.extruder_id_or_0();
            gcode += &self.emit_custom_gcode_per_print_z(layer_tools.custom_gcode.as_ref(), extruder_id);
        }

        for layer_to_print in layers {
            if let Some(object_layer) = layer_to_print.object_layer {
                let enable_overhang_speed =
                    object_layer.regions().iter().any(|r| r.has_extrusions() && region_config(r.region()).bool_at("enable_overhang_speed", 0));
                if enable_overhang_speed {
                    self.m_extrusion_quality_estimator.prepare_for_new_layer(layer_to_print.object_idx, object_layer);
                }
            }
        }

        // Group extrusions by an extruder, then by an object, an island and a region.
        let is_anything_overridden = layer_tools.wiping_extrusions.is_anything_overridden();
        // Local-Z phase-b can run with wipe tower enabled, but wiping-overrides remain unsupported because that flow emits a
        // separate purge/print pass that is not Local-Z aware yet.
        let mut local_z_passes = LocalZPasses::default();
        if !is_anything_overridden {
            local_z_passes = self.collect_local_z_passes(layers);
        } else if self.has_local_z_passes(layers) {
            gcode += "; local-z perimeter phase-b disabled for this layer (wiping overrides active)\n";
        }
        // The cut extrusions of the Local-Z passes live as long as this layer: what is turned around of them is forgotten below.
        let reversed_before_local_z = (!local_z_passes.base.is_empty()).then(|| self.m_reversed.clone());
        let mut by_extruder = ByExtruder::new();

        for (layer_to_print_idx, layer_to_print) in layers.iter().enumerate() {
            self.group_support(&mut by_extruder, layer_tools, layer_to_print, layer_to_print_idx, layers.len());
            self.group_object_layer(&mut by_extruder, layer_tools, layer_to_print, layer_to_print_idx, layers.len(), &local_z_passes);
        }

        if let Some(wipe_tower) = &mut self.m_wipe_tower {
            wipe_tower.set_is_first_print(true);
        }

        let mut layer_extruders = layer_tools.extruders.clone();
        for &extruder_id in by_extruder.keys() {
            if !layer_extruders.contains(&extruder_id) {
                layer_extruders.push(extruder_id);
            }
        }

        let nominal_layer_z = print_z + self.m_config.float("z_offset");
        self.extrude_local_z_passes(&mut gcode, &local_z_passes, layers, ordering, single_object_instance_idx, nominal_layer_z, first_layer, has_wipe_tower)?;

        if let Some(current) = self.m_writer.extruder().map(|extruder| extruder.id()) {
            if let Some(it) = layer_extruders.iter().position(|&id| id == current) {
                layer_extruders.rotate_left(it);
            }
        }
        let last_extruder = layer_extruders[layer_extruders.len() - 1];

        let skirt_type = print_config.int("skirt_type");
        let per_object_skirt_layer = skirt_type == SkirtType::StPerObject.to_int()
            && ((layer.id() as i64) < skirt_height as i64 || print_config.int("draft_shield") == DraftShield::DsEnabled.to_int());

        // Extrude the skirt, brim, support, perimeters, infill ordered by the extruders.
        for &extruder_id in &layer_extruders {
            if skirt_type == SkirtType::StCombined.to_int() && !print.skirt().entities.is_empty() {
                let mut skirt_done = std::mem::take(&mut self.m_skirt_done);
                let start_angle = layer_object_config(layer).float("skirt_start_angle") as f32;
                let skirt_gcode = self.generate_skirt(
                    print.skirt(),
                    Point::new(0, 0),
                    start_angle,
                    layer_tools.extruders[0],
                    layer_tools.has_skirt,
                    layer_tools.print_z,
                    layer,
                    extruder_id,
                    &mut skirt_done,
                );
                self.m_skirt_done = skirt_done;
                gcode += &skirt_gcode?;
            }

            let mut gcode_toolchange = String::new();
            if has_wipe_tower {
                if !self.is_empty_wipe_tower_gcode(extruder_id as i32, extruder_id == last_extruder)? {
                    if need_insert_timelapse_gcode_for_traditional && !has_insert_timelapse_gcode {
                        gcode += &self.retract_default();
                        self.m_writer.add_object_change_labels(&mut gcode);

                        self.append_timelapse_gcode(&mut gcode, print_z);
                        has_insert_timelapse_gcode = true;
                    }
                    gcode_toolchange = self.wipe_tower_tool_change(extruder_id as i32, extruder_id == last_extruder)?;
                }
            } else {
                gcode_toolchange = self.set_extruder(extruder_id, print_z, false);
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

            // BBS: emit object brim for the first extruder on the first layer
            if first_layer {
                for object_idx in self.m_objs_with_brim.clone() {
                    if crate::pin_e8f1aa0!("GCODE") {
                        // Sequential (by-object) mode invokes process_layer once per object,
                        // so only brims of the objects printed in this pass may be consumed
                        // here; brims of later objects are emitted when their own pass starts.
                        // `layer_to_print.object()` (GCode.cpp 6917-6920) is the object the layer was made for: the brim of
                        // one that takes the layers of an equal object comes with its first extrusions, below.
                        // SHARED_OBJECT_BRIM (on unless =0): =0 takes the object that is printed.
                        let printed_in_this_pass = layers.iter().any(|layer_to_print| {
                            let printed = layer_to_print.object_idx;
                            object_idx == if libslic3r::faithful_gate("SHARED_OBJECT_BRIM") { print.live.object_of_layers(printed) } else { printed }
                        });
                        // Each brim is owned by its object's first-layer wall extruder
                        // (object_extruder_map, 1-based). Emit a brim only in its owner's
                        // iteration so every brim is printed with its own filament; brims
                        // of other extruders are left for their own iteration below.
                        if !printed_in_this_pass || print.object_extruder(object_idx) != Some(extruder_id + 1) {
                            continue;
                        }
                    }
                    let brim = print.brim(object_idx);
                    if !brim.entities.is_empty() {
                        self.extrude_brim(&mut gcode, brim)?;
                        self.m_objs_with_brim.remove(&object_idx);
                    }
                }
            }

            let Some(objects_by_extruder) = by_extruder.get(&extruder_id) else { continue };

            // BBS: ordering instances by extruder
            let has_prime_tower = print_config.boolean("enable_prime_tower")
                && print.extruders(false).len() > 1
                && ((by_layer && print_config.int("print_order") == PRINT_ORDER_DEFAULT)
                    || (print_config.int("print_sequence") == BY_OBJECT && print.objects().len() == 1));
            let instances_to_print = if has_prime_tower {
                let plate_idx = print.get_plate_index();
                let wt_pos = Point::new(
                    print_config.float_at("wipe_tower_x", plate_idx).round() as i64,
                    print_config.float_at("wipe_tower_y", plate_idx).round() as i64,
                );

                let instances: Vec<PrintInstance<'a>> = objects_by_extruder
                    .iter()
                    .enumerate()
                    .filter(|(_, object_by_extruder)| object_by_extruder.prints_object())
                    .flat_map(|(obj_idx, _)| print.instances_of(obj_idx).iter().copied())
                    .collect();
                let mut new_ordering = chain_print_object_instances(&instances, Some(&wt_pos));
                new_ordering.reverse();
                self.sort_print_object_instances(objects_by_extruder.len(), layers, Some(&new_ordering), single_object_instance_idx)
            } else {
                self.sort_print_object_instances(objects_by_extruder.len(), layers, ordering, single_object_instance_idx)
            };

            // BBS
            if per_object_skirt_layer && print_config.int("print_sequence") == BY_OBJECT && !print.object_skirt(layer_object_idx).entities.is_empty() {
                for instance_to_print in &instances_to_print {
                    let object_idx = instance_to_print.instance.object_idx;
                    if print.object_skirt(object_idx).entities.is_empty()
                        || (self.m_obj_supports_with_brim.contains(&object_idx) && !print.support_brim(object_idx).entities.is_empty())
                        || (self.m_objs_with_brim.contains(&object_idx) && !print.brim(object_idx).entities.is_empty())
                    {
                        continue;
                    }
                    gcode += &self.generate_object_skirt(&instance_to_print.instance, layer_tools, layer, extruder_id, first_layer)?;
                }
            }

            // We are almost ready to print. However, we must go through all the objects twice to print the the overridden extrusions first
            // (infill/perimeter wiping feature):
            for print_wipe_extrusions in if is_anything_overridden { &[true, false][..] } else { &[false] } {
                let print_wipe_extrusions = *print_wipe_extrusions;
                if is_anything_overridden && !print_wipe_extrusions {
                    gcode += "; PURGING FINISHED\n";
                }

                for instance_to_print in &instances_to_print {
                    let inst = &instance_to_print.instance;
                    let object_by_extruder = &objects_by_extruder[instance_to_print.layer_id];
                    if object_by_extruder.prints_object() && per_object_skirt_layer && by_layer && !print.object_skirt(inst.object_idx).entities.is_empty() {
                        // BBS: emit the object skirt with the extruder printing this object.
                        gcode += &self.generate_object_skirt(inst, layer_tools, layer, extruder_id, first_layer)?;
                    }

                    let layer_to_print = &layers[instance_to_print.layer_id];
                    // To control print speed of the 1st object layer printed over raft interface.
                    let object_layer_over_raft =
                        layer_to_print.object_layer.is_some_and(|layer| layer.id() > 0 && crate::print::raft_layers(inst.print_object) == layer.id());
                    self.m_config.apply(object_config(inst.print_object), true);
                    self.m_layer = layer_to_print.layer();
                    self.m_layer_object_idx = inst.object_idx;
                    self.m_object_layer_over_raft = object_layer_over_raft;
                    if self.m_config.boolean("reduce_crossing_wall") {
                        if let Some(layer) = self.m_layer {
                            // GCode.cpp 7054-7059 (2.4.3): once for a layer that is printed several times in a row. Upstream
                            // calls that the same; it is not, as the boundary is that of the first path around it.
                            // A print object that is the same as an earlier one has that one's very layers (Print.cpp,
                            // `copy_layers_from_shared_object`); gate AVOID_CROSSING_SHARED_LAYERS (`=0`: each has its own).
                            let object = if libslic3r::faithful_gate("AVOID_CROSSING_SHARED_LAYERS") {
                                print.live.object_of_layers(inst.object_idx)
                            } else {
                                inst.object_idx
                            };
                            let printed = Some((object, layer_to_print.object_layer.is_none(), layer.print_z.to_bits()));
                            if !crate::pin_4e2cec3!("AVOID_CROSSING") || self.m_avoid_crossing_last_init_layer != printed {
                                self.m_avoid_crossing_perimeters.init_layer(print, layer, inst.object_idx);
                                self.m_avoid_crossing_last_init_layer = printed;
                            }
                        }
                    }

                    let (object_id, copy_id) = if self.has_object_info() { (inst.object_idx, inst.id) } else { (0, 0) };
                    let object_label = format!("object {} id:{} copy {}\n", inst.model_object.name, object_id, copy_id);
                    if self.m_config.boolean("gcode_label_objects") {
                        gcode += "; printing ";
                        gcode += &object_label;
                    }
                    // exclude objects
                    let gflavor = gcode_flavor(print_config);
                    let marlin = matches!(gflavor, GCodeFlavor::GcfMarlinLegacy | GCodeFlavor::GcfMarlinFirmware | GCodeFlavor::GcfRepRapFirmware);
                    if self.m_enable_exclude_object {
                        if self.is_bbl_printer() {
                            let id = instance_to_print.label_object_id();
                            let encoded = self._encode_label_ids_to_base64(&[id])?;
                            self.m_writer.set_object_start_str(format!("; start printing object, unique label id: {id}\nM624 {encoded}\n"));
                        } else if gflavor == GCodeFlavor::GcfKlipper {
                            self.m_writer.set_object_start_str(format!("EXCLUDE_OBJECT_START NAME={}\n", get_instance_name(inst)));
                        } else if marlin {
                            self.m_writer.set_object_start_str(format!("M486 S{}\n", inst.unique_id));
                        }
                    }

                    // Orca(#7946): set current obj regardless of the `enable_overhang_speed` value, because
                    // `enable_overhang_speed` is a PrintRegionConfig and here we don't have a region yet.
                    // And no side effect doing this even if `enable_overhang_speed` is off, so don't bother
                    // checking anything here.
                    self.m_extrusion_quality_estimator.set_current_object(inst.object_idx);

                    self.start_object_copy(inst);
                    if let Some(support) = object_by_extruder.support {
                        self.m_layer = layer_to_print.support_layer;
                        self.m_object_layer_over_raft = false;

                        // BBS: print supports' brims first
                        if !print_wipe_extrusions && self.m_obj_supports_with_brim.contains(&inst.object_idx) {
                            self.extrude_brim(&mut gcode, print.support_brim(inst.object_idx))?;
                            self.m_obj_supports_with_brim.remove(&inst.object_idx);
                        }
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

                        self.m_layer = layer_to_print.layer();
                        self.m_object_layer_over_raft = object_layer_over_raft;
                    }
                    // BBS: emit object brim before island loop
                    if first_layer && !print_wipe_extrusions && self.m_objs_with_brim.contains(&inst.object_idx) {
                        let brim = print.brim(inst.object_idx);
                        let owned = !crate::pin_e8f1aa0!("GCODE") || print.object_extruder(inst.object_idx).is_none_or(|owner| owner == extruder_id + 1);
                        if !brim.entities.is_empty() && owned {
                            self.extrude_brim(&mut gcode, brim)?;
                            self.m_objs_with_brim.remove(&inst.object_idx);
                        }
                    }
                    // FIXME order islands?
                    //  Sequential tool path ordering of multiple parts within the same object, aka. perimeter tracking (#5511)
                    for island in &object_by_extruder.islands {
                        let by_region_specific = if is_anything_overridden {
                            std::borrow::Cow::Owned(island.by_region_per_copy(inst.id, extruder_id, print_wipe_extrusions))
                        } else {
                            std::borrow::Cow::Borrowed(&island.by_region[..])
                        };
                        self.start_object_copy(inst);
                        // FIXME the following code prints regions in the order they are defined, the path is not optimized in any way.

                        // Print perimeters of regions that has is_infill_first == false
                        gcode += &self.extrude_perimeters(&by_region_specific, first_layer, false)?;
                        if !has_wipe_tower
                            && need_insert_timelapse_gcode_for_traditional
                            && !has_insert_timelapse_gcode
                            && by_region_specific.iter().any(|region| !region.infills.is_empty())
                        {
                            gcode += &self.retract_default();

                            self.append_timelapse_gcode(&mut gcode, print_z);
                            has_insert_timelapse_gcode = true;
                        }
                        // Then print infill
                        gcode += &self.extrude_infill(&by_region_specific, false)?;
                        // Then print perimeters of regions that has is_infill_first == true
                        gcode += &self.extrude_perimeters(&by_region_specific, first_layer, true)?;
                        // ironing
                        gcode += &self.extrude_infill(&by_region_specific, true)?;
                    }

                    if self.m_config.boolean("gcode_label_objects") {
                        gcode += "; stop printing ";
                        gcode += &object_label;
                    }
                    // exclude objects
                    // Don't set m_gcode_label_objects_end if you don't had to write the m_gcode_label_objects_start.
                    if !self.m_writer.is_object_start_str_empty() {
                        self.m_writer.set_object_start_str(String::new());
                    } else if self.m_enable_exclude_object {
                        if self.is_bbl_printer() {
                            let id = instance_to_print.label_object_id();
                            self.m_writer.set_object_end_str(format!("; stop printing object, unique label id: {id}\nM625\n"));
                        } else if gflavor == GCodeFlavor::GcfKlipper {
                            self.m_writer.set_object_end_str(format!("EXCLUDE_OBJECT_END NAME={}\n", get_instance_name(inst)));
                        } else if marlin {
                            self.m_writer.set_object_end_str("M486 S-1\n".to_string());
                        }
                    }
                }
            }
        }
        if first_layer {
            self.m_initial_layer_extruders.extend(by_extruder.iter().filter(|(_, objects)| !objects.is_empty()).map(|(&id, _)| id));
        }

        if !has_wipe_tower && need_insert_timelapse_gcode_for_traditional && !has_insert_timelapse_gcode {
            self.m_support_traditional_timelapse = false;

            gcode += &self.retract_default();
            self.m_writer.add_object_change_labels(&mut gcode);

            self.append_timelapse_gcode(&mut gcode, print_z);
        }

        result.gcode = gcode;
        result.cooling_buffer_flush = object_layer.is_some() || raft_layer || last_layer;
        if let Some(reversed) = reversed_before_local_z {
            self.m_reversed = reversed;
        }
        Ok(result)
    }
}
