//! OrcaSlicer's `GCode/ToolOrdering.cpp`: the filaments of each layer in the order they are printed.

mod mixed_filaments;
pub(crate) mod nozzle_grouping;

pub use nozzle_grouping::{build_sequential_group_result, get_recommended_filament_maps, shared_nozzle_volume_type, Unprintables};
use nozzle_grouping::{build_group_result_from_map, check_filament_printable_after_group, plan_nozzles_of_each_layer};

use crate::belt_brim::{belt_brim, belt_brim_filament, belt_brim_prologue};
use crate::clipper_utils::offset_ex;
use crate::print::{object_config, region_config, EntityPlace, Print, TL_SMOOTH};
use libslic3r::custom_g_code::{custom_tool_changes, Item, Mode, Type};
use libslic3r::extrusion_entity::{is_infill, is_solid_infill, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionRole};
use libslic3r::filament_group_utils::update_used_filament_values;
pub use libslic3r::gcode::tool_ordering::{MixedSubLayerGroup, ObjectGradient, VolumeKey};
use mixed_filaments::{MixedLayers, MixedSlots};
use libslic3r::gcode::tool_order_utils::{reorder_filaments_for_minimum_flush_volume, FlushMatrix};
use libslic3r::geometry::ExPolygon;
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{sort_remove_duplicates, EPSILON};
use libslic3r::multi_nozzle_utils::{LayeredNozzleGroupResult, NozzleStatusRecorder, UnorderedMapInt};
use libslic3r::parameter_utils::LayerPrintSequence;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use crate::print_config::enums::FilamentMapMode;
use libslic3r::print_region::PrintRegion;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::extruder::cpp_max;
use crate::g_code::entity_role;
use libslic3r_snapmaker::gcode::tool_ordering::{abs_line_width, apply_first_layer_order, entity_total_volume, is_nonsoluble, move_to_front};
pub use libslic3r_snapmaker::gcode::tool_ordering::{collections, ExtruderPerCopy, WipingExtrusions, NO_EXTRUDER};
use libslic3r_snapmaker::libslic3r::scale_;
use std::collections::{BTreeMap, HashMap};

/// PrintConfig.hpp:491-495 `enum class ToolChangeOrderingType`
const TOOL_CHANGE_ORDERING_DEFAULT: i32 = 0;
const TOOL_CHANGE_ORDERING_CYCLIC: i32 = 1;
/// PrintConfig.hpp:657-661 `enum PrimeVolumeMode`
const PVM_FAST: i32 = 2;

/// ToolOrdering.hpp:145-265 `class LayerTools`
#[derive(Clone)]
pub struct LayerTools {
    pub print_z: f64,
    pub has_object: bool,
    pub has_support: bool,
    /// Zero based extruder IDs, ordered to minimize tool switches.
    pub extruders: Vec<u32>,
    /// If per layer extruder switches are inserted by the G-code preview slider, this value contains the new (1 based)
    /// extruder, with which the whole object layer is being printed with. If not overriden, it is set to 0.
    pub extruder_override: u32,
    /// Should a skirt be printed at this layer?
    /// Layers are marked for infinite skirt aka draft shield. Not all the layers have to be printed.
    pub has_skirt: bool,
    /// Will there be anything extruded on this layer for the wipe tower?
    /// Due to the support layers possibly interleaving the object layers,
    /// wipe tower will be disabled for some support only layers.
    pub has_wipe_tower: bool,
    /// Number of wipe tower partitions to support the required number of tool switches
    /// and to support the wipe tower partitions above this one.
    pub wipe_tower_partitions: usize,
    pub wipe_tower_layer_height: f64,
    /// print_z of the wipe tower layer this layer's tool changes print on. A layer too thin to be
    /// its own tower layer joins the one below, keeping that layer's z and height.
    pub wipe_tower_print_z: f64,
    /// Whether this layer finishes its wipe tower layer. Of a tower layer and the layers joined to
    /// it, that is the last one changing tools, or the last one when none does.
    pub wipe_tower_layer_ends: bool,
    /// Custom G-code (color change, extruder switch, pause) to be performed before this layer starts to print.
    pub custom_gcode: Option<Item>,
    /// 0-based mixed filament slot to the 0-based physical filament of this layer. Empty without mixed filaments.
    pub mixed_filament_resolution: BTreeMap<u32, u32>,
    /// The mixed slots whose components each print a part of this layer's height.
    pub mixed_sub_layer_groups: Vec<MixedSubLayerGroup>,
    pub wiping_extrusions: WipingExtrusions,
}

/// `ExtrusionEntity::inset_idx`, -1 for an entity that is no wall.
fn inset_idx(entity: &ExtrusionEntityType) -> i32 {
    match entity {
        ExtrusionEntityType::Path(_) => -1,
        ExtrusionEntityType::MultiPath(multi) => multi.inset_idx,
        ExtrusionEntityType::Loop(eloop) => eloop.inset_idx,
        ExtrusionEntityType::Collection(_) => -1,
    }
}

/// ExtrusionEntity.hpp:167-170 `bool is_inner_wall(const ExtrusionEntity &entity)`.
/// Orca: Overhang paths share one role on every wall, so the inset index tells inner walls apart where set.
pub fn is_inner_wall(entity: &ExtrusionEntityType) -> bool {
    let inset_idx = inset_idx(entity);
    if inset_idx >= 0 {
        inset_idx > 0
    } else {
        entity_role(entity) == ExtrusionRole::Perimeter
    }
}

/// ExtrusionEntityCollection.hpp:76-79 `bool ExtrusionEntityCollection::has_infill() const`
pub fn has_infill(collection: &ExtrusionEntityCollection) -> bool {
    collection.entities.iter().any(|ee| is_infill(entity_role(ee)))
}

/// ExtrusionEntityCollection.hpp:80-83 `bool ExtrusionEntityCollection::has_solid_infill() const`
pub fn has_solid_infill(collection: &ExtrusionEntityCollection) -> bool {
    collection.entities.iter().any(|ee| is_solid_infill(entity_role(ee)))
}

/// ToolOrdering.cpp:143-166. 1 based filament of an island's extrusions; the tool ordering and the G-code export must agree
/// on it.
fn region_filament(extrusions: &ExtrusionEntityCollection, config: &DynamicPrintConfig) -> u32 {
    let filament = if has_infill(extrusions) {
        if !has_solid_infill(extrusions) {
            return config.int("sparse_infill_filament_id") as u32;
        }
        // Orca: Gap fill takes the filament of the surface it fills.
        let mut role = ExtrusionRole::None;
        for er in extrusions.entities.iter().map(entity_role).filter(|&er| er != ExtrusionRole::GapFill) {
            role = if role == ExtrusionRole::None || role == er { er } else { ExtrusionRole::Mixed };
        }
        match role {
            ExtrusionRole::TopSolidInfill | ExtrusionRole::Ironing => "top_surface_filament_id",
            ExtrusionRole::BottomSurface => "bottom_surface_filament_id",
            _ => "internal_solid_filament_id",
        }
    } else if extrusions.role() == ExtrusionRole::GapFill {
        // Orca: Classic gap fill lies inside the outer wall. With one wall, the inner wall filament is not in use.
        if config.int("wall_loops") > 1 {
            "inner_wall_filament_id"
        } else {
            "outer_wall_filament_id"
        }
    } else if !extrusions.entities.is_empty() && extrusions.entities.iter().all(is_inner_wall) {
        "inner_wall_filament_id"
    } else {
        "outer_wall_filament_id"
    };
    config.int(filament) as u32
}

impl LayerTools {
    fn new(print_z: f64) -> Self {
        LayerTools {
            print_z,
            has_object: false,
            has_support: false,
            extruders: Vec::new(),
            extruder_override: 0,
            has_skirt: false,
            has_wipe_tower: false,
            wipe_tower_partitions: 0,
            wipe_tower_layer_height: 0.,
            wipe_tower_print_z: 0.,
            wipe_tower_layer_ends: true,
            custom_gcode: None,
            mixed_filament_resolution: BTreeMap::new(),
            mixed_sub_layer_groups: Vec::new(),
            wiping_extrusions: WipingExtrusions::default(),
        }
    }

    pub fn has_extruder(&self, extruder: u32) -> bool {
        self.extruders.contains(&extruder)
    }

    /// ToolOrdering.cpp:87-101. Returns true in case that extruder a comes before b (b does not have to be present). False
    /// otherwise.
    fn is_extruder_order(&self, a: u32, b: u32) -> bool {
        if a == b {
            return false;
        }
        self.extruders.iter().find(|&&extruder| extruder == a || extruder == b) == Some(&a)
    }

    pub fn joins_wipe_tower_layer_below(&self) -> bool {
        self.has_wipe_tower && self.wipe_tower_print_z != self.print_z
    }

    /// ToolOrdering.hpp:255-257
    pub fn is_mixed_slot(&self, slot_id: u32) -> bool {
        self.mixed_sub_layer_groups.iter().any(|group| group.mixed_slot_0based == slot_id)
    }

    pub fn resolve_mixed(&self, filament_0based: u32) -> u32 {
        self.mixed_filament_resolution.get(&filament_0based).copied().unwrap_or(filament_0based)
    }

    fn region_filament_id(&self, region: &PrintRegion, key: &str) -> u32 {
        let filament = if self.extruder_override == 0 { region_config(region).int(key) as u32 } else { self.extruder_override };
        self.resolve_mixed(filament.wrapping_sub(1))
    }

    /// ToolOrdering.cpp:120-126. Return a zero based extruder from the region, or extruder_override if overriden.
    pub fn wall_extruder_id(&self, region: &PrintRegion) -> u32 {
        self.region_filament_id(region, "outer_wall_filament_id")
    }

    /// ToolOrdering.cpp:128-133
    pub fn sparse_infill_filament_id(&self, region: &PrintRegion) -> u32 {
        self.region_filament_id(region, "sparse_infill_filament_id")
    }

    /// ToolOrdering.cpp:135-140
    pub fn internal_solid_filament_id(&self, region: &PrintRegion) -> u32 {
        self.region_filament_id(region, "internal_solid_filament_id")
    }

    /// ToolOrdering.cpp:169-180. Returns a zero based extruder this eec should be printed with, according to PrintRegion
    /// config or extruder_override if overriden.
    pub fn extruder(&self, extrusions: &ExtrusionEntityCollection, region: &PrintRegion) -> u32 {
        // 1 based extruder ID.
        let extruder = if self.extruder_override == 0 { region_filament(extrusions, region_config(region)) } else { self.extruder_override };
        self.resolve_mixed(if extruder == 0 { 0 } else { extruder - 1 })
    }

    /// ToolOrdering.cpp:3439-3451. Decides whether this entity could be overridden
    fn is_overriddable(&self, eec: &ExtrusionEntityCollection, print_config: &DynamicPrintConfig, object: &DynamicPrintConfig, region: &PrintRegion) -> bool {
        if print_config.bool_at("filament_soluble", self.extruder(eec, region) as usize) {
            return false;
        }
        if object.boolean("flush_into_objects") {
            return true;
        }
        object.boolean("flush_into_infill") && eec.role() == ExtrusionRole::InternalInfill
    }

    fn is_overriddable_and_mark(&mut self, eec: &ExtrusionEntityCollection, print_config: &DynamicPrintConfig, object: &DynamicPrintConfig, region: &PrintRegion) -> bool {
        let out = self.is_overriddable(eec, print_config, object, region);
        self.wiping_extrusions.something_overridable |= out;
        out
    }

    /// ToolOrdering.cpp:3454-3472
    fn is_support_overriddable(&self, role: ExtrusionRole, object: &DynamicPrintConfig) -> bool {
        if !object.boolean("flush_into_support") {
            return false;
        }
        let support = object.int("support_filament") == 0;
        let interface = object.int("support_interface_filament") == 0;
        match role {
            ExtrusionRole::Mixed => support || interface,
            ExtrusionRole::SupportMaterial | ExtrusionRole::SupportTransition => support,
            ExtrusionRole::SupportMaterialInterface => interface,
            _ => false,
        }
    }

    /// ToolOrdering.cpp:3417-3425. Finds first non-soluble extruder on the layer
    fn first_nonsoluble_extruder_on_layer(&self, print_config: &DynamicPrintConfig) -> i32 {
        self.extruders.iter().copied().find(|&id| is_nonsoluble(print_config, id)).map_or(-1, |id| id as i32)
    }

    /// ToolOrdering.cpp:3428-3436. Finds last non-soluble extruder on the layer
    fn last_nonsoluble_extruder_on_layer(&self, print_config: &DynamicPrintConfig) -> i32 {
        self.extruders.iter().rev().copied().find(|&id| is_nonsoluble(print_config, id)).map_or(-1, |id| id as i32)
    }

    /// ToolOrdering.cpp:3476-3616 `WipingExtrusions::mark_wiping_extrusions`.
    /// Following function iterates through all extrusions on the layer, remembers those that could be used for wiping
    /// after toolchange and returns volume that is left to be wiped on the wipe tower.
    pub fn mark_wiping_extrusions(&mut self, print: &Print<'_>, old_extruder: u32, new_extruder: u32, mut volume_to_wipe: f32) -> f32 {
        let config = print.config();
        let either = |key: &str| config.bool_at(key, old_extruder as usize) || config.bool_at(key, new_extruder as usize);
        // Soluble filament cannot be wiped in a random infill, neither the filament after it.
        // BBS: Support filament cannot be used to print support, infill, wipe_tower, etc.
        if !self.wiping_extrusions.something_overridable || volume_to_wipe <= 0.0 || either("filament_soluble") || either("filament_is_support") {
            return cpp_max(0.0, volume_to_wipe);
        }
        let min_infill_volume = 0.0_f64; // ignore infill with smaller volume than this

        // we will sort objects so that dedicated for wiping are at the beginning:
        // BBS: fix the exception caused by not fixed order between different objects
        let mut object_list: Vec<usize> = (0..print.objects().len()).collect();
        object_list.sort_by_key(|&idx| (!object_config(&print.objects()[idx]).boolean("flush_into_objects"), idx));

        // We will now iterate through
        //  - first the dedicated objects to mark perimeters or infills (depending on infill_first)
        //  - second through the dedicated ones again to mark infills or perimeters (depending on infill_first)
        //  - then all the others to mark infills (in case that !infill_first, we must also check that the perimeter is finished already
        // this is controlled by the following variable:
        let mut perimeters_done = false;

        let mut i = 0;
        while i < object_list.len() + usize::from(!perimeters_done) {
            if !perimeters_done && (i == object_list.len() || !object_config(&print.objects()[object_list[i]]).boolean("flush_into_objects")) {
                // we passed the last dedicated object in list
                perimeters_done = true;
                i = 0; // let's go from the start again
                continue;
            }

            let object_idx = object_list[i];
            i += 1;
            let object = &print.objects()[object_idx];
            let object_options = object_config(object);

            // Finds this layer:
            let Some(this_layer) = object.get_layer_at_printz(self.print_z, EPSILON).map(|idx| &object.layers[idx]) else { continue };

            let num_of_copies = print.instances_of(object_idx).len();
            let flush_into_infill = object_options.boolean("flush_into_infill");
            let flush_into_objects = object_options.boolean("flush_into_objects");
            let flush_into_support = object_options.boolean("flush_into_support");

            // iterate through copies (aka PrintObject instances) first, so that we mark neighbouring infills to minimize travel moves
            for copy in 0..num_of_copies {
                for layerm in this_layer.regions() {
                    let region = layerm.region();
                    if !flush_into_infill && !flush_into_objects && !flush_into_support {
                        continue;
                    }
                    let wipe_into_infill_only = !flush_into_objects && flush_into_infill;
                    let is_infill_first = region_config(region).boolean("is_infill_first");
                    if is_infill_first != perimeters_done || wipe_into_infill_only {
                        // iterate through all infill Collections
                        for fill in collections(&layerm.fills) {
                            if !self.is_overriddable(fill, config, object_options, region) {
                                continue;
                            }

                            if wipe_into_infill_only && !is_infill_first {
                                // In this case we must check that the original extruder is used on this layer before the one we are overridding
                                // (and the perimeters will be finished before the infill is printed):
                                if !self.is_extruder_order(self.wall_extruder_id(region), new_extruder) {
                                    continue;
                                }
                            }

                            if !self.wiping_extrusions.is_entity_overridden(print.entity_place(fill), object_idx, copy) && fill.total_volume() > min_infill_volume {
                                // this infill will be used to wipe this extruder
                                self.wiping_extrusions.set_extruder_override(print.entity_place(fill), object_idx, copy, new_extruder as i32, num_of_copies);
                                volume_to_wipe -= fill.total_volume() as f32;
                                if volume_to_wipe <= 0.0 {
                                    // More material was purged already than asked for.
                                    return 0.0;
                                }
                            }
                        }
                    }

                    // Now the same for perimeters - see comments above for explanation:
                    if flush_into_objects && is_infill_first == perimeters_done {
                        for fill in collections(print.perimeters(layerm)) {
                            if self.is_overriddable(fill, config, object_options, region)
                                && !self.wiping_extrusions.is_entity_overridden(print.entity_place(fill), object_idx, copy)
                                && fill.total_volume() > min_infill_volume
                            {
                                self.wiping_extrusions.set_extruder_override(print.entity_place(fill), object_idx, copy, new_extruder as i32, num_of_copies);
                                volume_to_wipe -= fill.total_volume() as f32;
                                if volume_to_wipe <= 0.0 {
                                    // More material was purged already than asked for.
                                    return 0.0;
                                }
                            }
                        }
                    }
                }

                // BBS
                if !flush_into_support {
                    continue;
                }
                let Some(this_support_layer) = object.get_support_layer_at_printz(self.print_z, EPSILON).map(|idx| &object.support_layers[idx]) else {
                    continue;
                };

                let support_filament = object_options.int("support_filament");
                let support_interface_filament = object_options.int("support_interface_filament");
                let support_overriddable = support_filament == 0;
                let support_intf_overriddable = support_interface_filament == 0;
                let entities = this_support_layer.support_fills.as_ref().map_or(&[][..], |fills| &fills.entities);
                // Takes the volume of the entities with one of the roles; true when nothing is left to be wiped.
                let mut wipe_into = |roles: &[ExtrusionRole]| {
                    for ee in entities {
                        if roles.contains(&entity_role(ee)) {
                            volume_to_wipe = (volume_to_wipe as f64 - entity_total_volume(ee)) as f32;
                        }
                        if volume_to_wipe <= 0.0 {
                            return true;
                        }
                    }
                    false
                };
                let interface_filament_used = [new_extruder as i32, old_extruder as i32].contains(&(support_interface_filament - 1));
                if support_overriddable
                    && !self.wiping_extrusions.is_support_overridden(object_idx)
                    && !(object_options.boolean("support_interface_not_for_body") && !support_intf_overriddable && interface_filament_used)
                {
                    self.wiping_extrusions.set_support_extruder_override(object_idx, new_extruder as i32);
                    if wipe_into(&[ExtrusionRole::SupportMaterial, ExtrusionRole::SupportTransition]) {
                        return 0.0;
                    }
                }

                if support_intf_overriddable && !self.wiping_extrusions.is_support_interface_overridden(object_idx) {
                    self.wiping_extrusions.set_support_interface_extruder_override(object_idx, new_extruder as i32);
                    if wipe_into(&[ExtrusionRole::SupportMaterialInterface]) {
                        return 0.0;
                    }
                }
            }
        }
        // Some purge remains to be done on the Wipe Tower.
        volume_to_wipe
    }

    /// ToolOrdering.cpp:3624-3683 `WipingExtrusions::ensure_perimeters_infills_order`.
    /// Called after all toolchanges on a layer were mark_infill_overridden. There might still be overridable entities,
    /// that were not actually overridden. If they are part of a dedicated object, printing them with the extruder
    /// they were initially assigned to might mean violating the perimeter-infill order. We will therefore go through
    /// them again and make sure we override it. `dropped` are the fills that a belt printer's purge tower does without.
    pub fn ensure_perimeters_infills_order(&mut self, print: &Print<'_>, dropped: &[EntityPlace]) {
        if !self.wiping_extrusions.something_overridable {
            return;
        }

        let config = print.config();
        let first_nonsoluble_extruder = self.first_nonsoluble_extruder_on_layer(config);
        let last_nonsoluble_extruder = self.last_nonsoluble_extruder_on_layer(config);

        for (object_idx, object) in print.objects().iter().enumerate() {
            // Finds this layer:
            let Some(this_layer) = object.get_layer_at_printz(self.print_z, EPSILON).map(|idx| &object.layers[idx]) else { continue };
            let object_options = object_config(object);
            let num_of_copies = print.instances_of(object_idx).len();

            // iterate through copies first, so that we mark neighbouring infills to minimize travel moves
            for copy in 0..num_of_copies {
                for layerm in this_layer.regions() {
                    let region = layerm.region();
                    // BBS
                    if !object_options.boolean("flush_into_infill") && !object_options.boolean("flush_into_objects") {
                        continue;
                    }

                    let is_infill_first = region_config(region).boolean("is_infill_first");
                    // iterate through all infill Collections
                    for fill in collections(&layerm.fills) {
                        if !dropped.is_empty() && dropped.contains(&print.entity_place(fill)) {
                            continue;
                        }
                        if !self.is_overriddable(fill, config, object_options, region) || self.wiping_extrusions.is_entity_overridden(print.entity_place(fill), object_idx, copy) {
                            continue;
                        }

                        // This infill could have been overridden but was not - unless we do something, it could be
                        // printed before its perimeter, or not be printed at all (in case its original extruder has
                        // not been added to LayerTools
                        // Either way, we will now force-override it with something suitable:
                        // FIDELITY-NOTE: the closing bracket of `is_extruder_order()` is behind the check of the sparse
                        // infill's filament in the C++ (ToolOrdering.cpp:3664-3665), so the second extruder is the truth
                        // value of "the last extruder is not extruder 0, or the infill's extruder is not on the layer".
                        let last_or_missing = last_nonsoluble_extruder != 0 || !self.has_extruder(self.sparse_infill_filament_id(region));
                        if is_infill_first || self.is_extruder_order(self.wall_extruder_id(region), u32::from(last_or_missing)) {
                            let extruder = if is_infill_first { first_nonsoluble_extruder } else { last_nonsoluble_extruder };
                            self.wiping_extrusions.set_extruder_override(print.entity_place(fill), object_idx, copy, extruder, num_of_copies);
                        } else {
                            // In this case we can (and should) leave it to be printed normally.
                            // Force overriding would mean it gets printed before its perimeter.
                        }
                    }

                    // Now the same for perimeters - see comments above for explanation:
                    for fill in collections(print.perimeters(layerm)) {
                        if self.is_overriddable(fill, config, object_options, region) && !self.wiping_extrusions.is_entity_overridden(print.entity_place(fill), object_idx, copy) {
                            let extruder = if is_infill_first { last_nonsoluble_extruder } else { first_nonsoluble_extruder };
                            self.wiping_extrusions.set_extruder_override(print.entity_place(fill), object_idx, copy, extruder, num_of_copies);
                        }
                    }
                }
            }
        }
    }
}

/// ToolOrdering.cpp:182-196
fn calc_max_layer_height(config: &DynamicPrintConfig, max_object_layer_height: f64) -> f64 {
    let mut max_layer_height = f64::MAX;
    for (i, &nozzle_diameter) in config.floats("nozzle_diameter").iter().enumerate() {
        // max_layer_height may be shorter than the extruder count; get_at() clamps.
        let mut mlh = config.float_at("max_layer_height", i);
        if mlh == 0. {
            mlh = 0.75 * nozzle_diameter;
        }
        max_layer_height = max_layer_height.min(mlh);
    }
    // The Prusa3D Fast (0.35mm layer height) print profile sets a higher layer height than what is normally allowed
    // by the nozzle. This is a hack and it works by increasing extrusion width. See GH #3919.
    max_layer_height.max(max_object_layer_height)
}

/// ToolOrdering.cpp:198-204
fn calc_min_layer_height(config: &DynamicPrintConfig) -> f64 {
    let nozzles = config.floats("nozzle_diameter").len();
    (0..nozzles).map(|i| config.float_at("min_layer_height", i)).reduce(f64::min).unwrap_or(0.)
}

/// `offset_ex(expoly, -0.2 * scale_(line_width)).empty()`
fn vanishes(expoly: &ExPolygon, line_width: f64) -> bool {
    offset_ex(expoly, (-0.2 * scale_(line_width)) as f32).is_empty()
}

/// PrintConfig.hpp:2695-2702 `get_flush_volumes_matrix(fv_matrix, extruder_id, nozzle_nums)`, the matrix of one nozzle.
pub fn get_flush_volumes_matrix(fv_matrix: &[f64], extruder_id: usize, nozzle_nums: usize) -> &[f64] {
    if nozzle_nums != 1 {
        let size = (fv_matrix.len() / nozzle_nums) as f64;
        return &fv_matrix[(size * extruder_id as f64 + EPSILON) as usize..(size * (extruder_id + 1) as f64 + EPSILON) as usize];
    }
    fv_matrix
}

/// The rows of one nozzle's flushing volumes, `filaments` values each.
///
/// FIDELITY-NOTE: a matrix saved for fewer nozzles than the printer has makes the C++ read past the end of the block, whatever
/// the memory holds there. Those volumes are 0 here.
pub fn flush_volumes_rows(block: &[f32], filaments: usize) -> Vec<Vec<f32>> {
    (0..filaments).map(|i| (0..filaments).map(|j| block.get(i * filaments + j).copied().unwrap_or(0.)).collect()).collect()
}

/// FilamentGroup.cpp:617-626
pub fn collect_sorted_used_filaments(layer_filaments: &[Vec<u32>]) -> Vec<u32> {
    let mut used_filaments: Vec<u32> = layer_filaments.iter().flatten().copied().collect();
    sort_remove_duplicates(&mut used_filaments);
    used_filaments
}

/// ParameterUtils.cpp:18-49. The two keys are written together by the GUI, but a config edited by hand or overridden on the
/// command line can carry a count that does not divide the values, or groups too short for a layer range and one extruder.
/// Treat such a pair as no custom sequence rather than reading past the groups.
fn get_other_layers_print_sequence(sequence_nums: i32, sequence: &[i32]) -> Vec<LayerPrintSequence> {
    if sequence_nums <= 0 || sequence.is_empty() {
        return Vec::new();
    }
    let item_nums = sequence.len() / sequence_nums as usize;
    if sequence.len() % sequence_nums as usize != 0 || item_nums < 3 {
        return Vec::new();
    }
    libslic3r::parameter_utils::get_other_layers_print_sequence(sequence_nums, sequence)
}

/// ToolOrdering.cpp:2882-2901. An entry that is no number from 1 to `number_of_extruders`, or is there twice, is left out.
pub fn parse_cyclic_order(str: &str, number_of_extruders: u32) -> Vec<u32> {
    let mut order = Vec::new();
    for token in str.split(',') {
        // `std::stoi` skips white space before the number; after it only white space may follow.
        let Ok(filament) = token.trim_matches([' ', '\t', '\r', '\n', '\x0b', '\x0c']).parse::<i32>() else { continue };
        if filament >= 1 && filament as u32 <= number_of_extruders && !order.contains(&(filament as u32 - 1)) {
            order.push(filament as u32 - 1);
        }
    }
    order
}

/// `nvtStandard` (PrintConfig.hpp:619-631 `enum NozzleVolumeType`)
const NVT_STANDARD: i32 = 0;

/// ToolOrdering.hpp:267-470 `class ToolOrdering`
#[derive(Clone)]
pub struct ToolOrdering {
    pub m_layer_tools: Vec<LayerTools>,
    /// First printing extruder, including the multi-material priming sequence.
    m_first_printing_extruder: u32,
    /// Final printing extruder.
    m_last_printing_extruder: u32,
    /// All extruders, which extrude some material over m_layer_tools.
    m_all_printing_extruders: Vec<u32>,
    /// The print_z of the last layer each extruder prints on.
    m_last_layer_per_extruder: BTreeMap<u32, f64>,
    pub most_used_extruder: usize,
    m_nozzle_group_result: LayeredNozzleGroupResult,
    /// What the nozzles hold before the plan of the filament selector, and after it.
    m_initial_nozzle_status: NozzleStatusRecorder,
    m_nozzle_status: NozzleStatusRecorder,
    /// `PrintObject::object_first_layer_wall_extruders` of each object collected, by its index: the 1-based filaments of the
    /// walls on its first layer.
    object_first_layer_wall_extruders: HashMap<usize, Vec<u32>>,
    m_mixed: MixedLayers,
    /// The 0-based mixed slots that print (ToolOrdering.hpp:404).
    m_used_mixed_filaments: Vec<u32>,
}

impl Default for ToolOrdering {
    fn default() -> Self {
        ToolOrdering {
            m_layer_tools: Vec::new(),
            m_first_printing_extruder: NO_EXTRUDER,
            m_last_printing_extruder: NO_EXTRUDER,
            m_all_printing_extruders: Vec::new(),
            m_last_layer_per_extruder: BTreeMap::new(),
            most_used_extruder: 0,
            m_nozzle_group_result: LayeredNozzleGroupResult::default(),
            m_initial_nozzle_status: NozzleStatusRecorder::default(),
            m_nozzle_status: NozzleStatusRecorder::default(),
            object_first_layer_wall_extruders: HashMap::new(),
            m_mixed: MixedLayers::default(),
            m_used_mixed_filaments: Vec::new(),
        }
    }
}

impl ToolOrdering {
    /// ToolOrdering.cpp:516-563. For the use case when each object is printed separately
    /// (print->config().print_sequence == PrintSequence::ByObject is true).
    pub fn new_for_object(print: &Print<'_>, object_idx: usize, first_extruder: u32, prime_multi_material: bool) -> Self {
        let mut this = Self::default();
        let object = &print.objects()[object_idx];
        if object.layers.is_empty() {
            return this;
        }

        // Initialize the print layers for just a single object.
        // The bands of a belt printer's brim below the first layer have no layer of their own.
        let bands = belt_brim_prologue(object).iter().map(|band| band.print_z);
        this.initialize_layers(object.layers.iter().chain(&object.support_layers).map(|layer| layer.print_z).chain(bands).collect());

        // Collect extruders reuqired to print the layers. Add dontcare extruders
        this.collect_extruders(print, object_idx, &[]);

        // BBS
        // Reorder the extruders to minimize tool switches.
        let mut first_layer_tool_order = Vec::new();
        if first_extruder == NO_EXTRUDER {
            let line_width = object_config(object).float_or_percent("line_width");
            let nozzle_diameter = print.config().float_at("nozzle_diameter", 0);
            first_layer_tool_order = generate_first_layer_tool_order(
                print,
                std::slice::from_ref(&object_idx),
                line_width.value,
                abs_line_width(line_width.value, line_width.percent, nozzle_diameter),
            );
        }
        this.handle_dontcare(print, first_layer_tool_order, first_extruder);

        this.collect_extruder_statistics(prime_multi_material);

        this.mark_skirt_layers(calc_max_layer_height(print.config(), object_config(object).float("layer_height")));
        this
    }

    /// ToolOrdering.cpp:567-626. For the use case when all objects are printed at once.
    /// (print->config().print_sequence == PrintSequence::ByObject is false).
    pub fn new(print: &Print<'_>, first_extruder: u32, prime_multi_material: bool) -> Self {
        let mut this = Self::default();
        let config = print.config();

        // Initialize the print layers for all objects and all layers.
        let mut max_layer_height = 0.0;
        let mut zs: Vec<f64> = Vec::new();
        for object in print.objects() {
            zs.extend(object.layers.iter().chain(&object.support_layers).map(|layer| layer.print_z));
            zs.extend(belt_brim_prologue(object).iter().map(|band| band.print_z));
            max_layer_height = cpp_max(max_layer_height, object_config(object).float("layer_height"));
        }
        this.initialize_layers(zs);
        let max_layer_height = calc_max_layer_height(config, max_layer_height);

        // Use the extruder switches from Model::custom_gcode_per_print_z to override the extruder to print the object.
        // Do it only if all the objects were configured to be printed with a single extruder.
        let mut per_layer_extruder_switches = Vec::new();

        // BBS
        let num_filaments = config.floats("filament_diameter").len();
        if num_filaments > 1 && print.object_extruders().len() == 1 {
            // the current Print's configuration is CustomGCode::MultiAsSingle
            // BBS: replace model custom gcode with current plate custom gcode
            let custom_gcodes = print.model().get_curr_plate_custom_gcodes();
            if custom_gcodes.mode == Mode::MultiAsSingle {
                // Printing a single extruder platter on a printer with more than 1 extruder (or single-extruder multi-material).
                // There may be custom per-layer tool changes available at the model.
                per_layer_extruder_switches = custom_tool_changes(&custom_gcodes, num_filaments);
            }
        }

        // Collect extruders reuqired to print the layers.
        for object_idx in 0..print.objects().len() {
            this.collect_extruders(print, object_idx, &per_layer_extruder_switches);
        }

        // Reorder the extruders to minimize tool switches.
        let mut first_layer_tool_order = Vec::new();
        if first_extruder == NO_EXTRUDER {
            let line_width = config.float_or_percent("initial_layer_line_width");
            let all_objects: Vec<usize> = (0..print.objects().len()).collect();
            first_layer_tool_order = generate_first_layer_tool_order(
                print,
                &all_objects,
                line_width.value,
                abs_line_width(line_width.value, line_width.percent, config.float_at("nozzle_diameter", 0)),
            );
        }
        this.handle_dontcare(print, first_layer_tool_order, first_extruder);

        this.collect_extruder_statistics(prime_multi_material);

        this.mark_skirt_layers(max_layer_height);
        this
    }

    /// ToolOrdering.cpp:453-486 `sort_and_build_data(const Print&, ...)`
    pub fn sort_and_build_data(&mut self, print: &mut Print<'_>, first_extruder: u32, prime_multi_material: bool) -> Result<(), String> {
        let mut max_layer_height = 0.;
        let mut object_bottom_z = 0.;
        for object in print.objects() {
            if let Some(layer) = object.layers.iter().find(|layer| layer.has_extrusions()) {
                object_bottom_z = layer.print_z - layer.height;
            }
            max_layer_height = cpp_max(max_layer_height, object_config(object).float("layer_height"));
        }
        let max_layer_height = calc_max_layer_height(print.config(), max_layer_height);
        self.sort_and_build(print, first_extruder, prime_multi_material, object_bottom_z, max_layer_height)
    }

    /// ToolOrdering.cpp:488-511 `sort_and_build_data(const PrintObject&, ...)`
    pub fn sort_and_build_data_of_object(&mut self, print: &mut Print<'_>, object_idx: usize, first_extruder: u32, prime_multi_material: bool) -> Result<(), String> {
        let object = &print.objects()[object_idx];
        let object_bottom_z = object.layers[0].print_z - object.layers[0].height;
        let max_layer_height = calc_max_layer_height(print.config(), object_config(object).float("layer_height"));
        self.sort_and_build(print, first_extruder, prime_multi_material, object_bottom_z, max_layer_height)
    }

    /// What the two `sort_and_build_data` have in common.
    fn sort_and_build(&mut self, print: &mut Print<'_>, first_extruder: u32, prime_multi_material: bool, object_bottom_z: f64, max_layer_height: f64) -> Result<(), String> {
        // if first extruder is -1, we can decide the first layer tool order before doing reorder function
        // so we shouldn't reorder first layer in reorder function
        let reorder_first_layer = first_extruder != NO_EXTRUDER;
        self.resolve_mixed_filaments(print);
        self.reorder_extruders_for_minimum_flush_volume(print, reorder_first_layer)?;
        self.enforce_mixed_component_order();

        self.fill_wipe_tower_partitions(print.config(), object_bottom_z, max_layer_height);
        if self.insert_wipe_tower_extruder(print.config()) {
            self.reorder_extruders_for_minimum_flush_volume(print, reorder_first_layer)?;
            // Orca reorders a second time here (BBS has no such path); re-enforce so the
            // mixed sub-layer component order survives the extra pass.
            self.enforce_mixed_component_order();
            self.fill_wipe_tower_partitions(print.config(), object_bottom_z, max_layer_height);
        }

        self.collect_extruder_statistics(prime_multi_material);
        Ok(())
    }

    pub fn clear(&mut self) {
        self.m_layer_tools.clear();
    }

    /// ToolOrdering.hpp:316
    pub fn used_mixed_filaments(&self) -> &[u32] {
        &self.m_used_mixed_filaments
    }

    /// Get the first extruder printing, including the extruder priming areas, returns -1 if there is no layer printed.
    pub fn first_extruder(&self) -> u32 {
        self.m_first_printing_extruder
    }

    /// Get the first extruder printing the layer_tools, returns -1 if there is no layer printed.
    pub fn last_extruder(&self) -> u32 {
        self.m_last_printing_extruder
    }

    /// For a multi-material print, the printing extruders are ordered in the order they shall be primed.
    pub fn all_extruders(&self) -> &[u32] {
        &self.m_all_printing_extruders
    }

    pub fn layer_tools(&self) -> &[LayerTools] {
        &self.m_layer_tools
    }

    pub fn layer_tools_mut(&mut self) -> &mut [LayerTools] {
        &mut self.m_layer_tools
    }

    pub fn empty(&self) -> bool {
        self.m_layer_tools.is_empty()
    }

    pub fn has_wipe_tower(&self) -> bool {
        self.m_first_printing_extruder != NO_EXTRUDER && self.m_layer_tools.first().is_some_and(|lt| lt.has_wipe_tower)
    }

    /// Logical (extruder, nozzle) grouping of the used filaments, built during reorder.
    /// For single-nozzle printers this is one logical nozzle per extruder (nozzle id == extruder id).
    pub fn get_layered_nozzle_group_result(&self) -> &LayeredNozzleGroupResult {
        &self.m_nozzle_group_result
    }

    /// ToolOrdering.hpp:336-342. A print by object hands what the nozzles hold after one object to the plan of the next.
    pub fn get_nozzle_status(&self) -> &NozzleStatusRecorder {
        &self.m_nozzle_status
    }

    pub fn set_nozzle_status(&mut self, status: &NozzleStatusRecorder) {
        self.m_initial_nozzle_status = status.clone();
        self.m_nozzle_status = status.clone();
    }

    /// ToolOrdering.cpp:546-558, 613-621
    fn handle_dontcare(&mut self, print: &Print<'_>, first_layer_tool_order: Vec<u32>, first_extruder: u32) {
        if first_layer_tool_order.is_empty() {
            self.handle_dontcare_extruder(print, first_extruder);
        } else {
            self.handle_dontcare_extruder_by_first_layer(print, &first_layer_tool_order);
        }
    }

    /// ToolOrdering.cpp:429-451
    fn insert_wipe_tower_extruder(&mut self, config: &DynamicPrintConfig) -> bool {
        if !config.boolean("enable_prime_tower") {
            return false;
        }
        // Belt mode has no classic wipe tower; the dedicated wipe tower filament
        // must not inject extra toolchanges into the purge prism planning.
        if config.boolean("belt_printer") {
            return false;
        }
        if config.int("wipe_tower_filament") == 0 {
            return false;
        }

        let mut changed = false;
        let wipe_extruder = (config.int("wipe_tower_filament") - 1) as u32;
        for lt in self.m_layer_tools.iter_mut().filter(|lt| lt.wipe_tower_partitions > 0) {
            if !lt.extruders.contains(&wipe_extruder) {
                lt.extruders.push(wipe_extruder);
                changed = true;
            }
        }
        changed
    }

    /// ToolOrdering.cpp:775-788
    fn initialize_layers(&mut self, mut zs: Vec<f64>) {
        zs.sort_by(f64::total_cmp);
        zs.dedup();
        // Merge numerically very close Z values.
        let mut i = 0;
        while i < zs.len() {
            // Find the last layer with roughly the same print_z.
            let mut j = i + 1;
            let zmax = zs[i] + EPSILON;
            while j < zs.len() && zs[j] <= zmax {
                j += 1;
            }
            // Assign an average print_z to the set of layers with nearly equal print_z.
            self.m_layer_tools.push(LayerTools::new(0.5 * (zs[i] + zs[j - 1])));
            i = j;
        }
    }

    /// `PrintObject::object_first_layer_wall_extruders`, empty for an object without any.
    pub fn object_first_layer_wall_extruders(&self, object_idx: usize) -> &[u32] {
        self.object_first_layer_wall_extruders.get(&object_idx).map_or(&[], |extruders| extruders)
    }


    /// ToolOrdering.cpp:791-1053. Collect extruders reuqired to print layers.
    fn collect_extruders(&mut self, print: &Print<'_>, object_idx: usize, per_layer_extruder_switches: &[(f64, u32)]) {
        let object = &print.objects()[object_idx];
        let object_options = object_config(object);
        let config = print.config();

        // Extruder overrides are ordered by print_z.
        let mut switches = per_layer_extruder_switches.iter().peekable();
        let mut extruder_override = 0;

        // BBS: collect first layer extruders of an object's wall, which will be used by brim generator
        let mut first_layer_extruders: Vec<u32> = Vec::new();
        let mixed_slots = MixedSlots::of(config);

        // Collect the object extruders.
        for (layer_count, layer) in object.layers.iter().enumerate() {
            let layer_tools_idx = self.tools_index_for_layer(layer.print_z);
            let layer_tools = &mut self.m_layer_tools[layer_tools_idx];

            // Override extruder with the next
            while let Some((_, extruder)) = switches.next_if(|(print_z, _)| *print_z < layer.print_z + EPSILON) {
                extruder_override = *extruder;
            }

            // Store the current extruder override (set to zero if no overriden), so that layer_tools.wiping_extrusions().is_overridable_and_mark() will use it.
            layer_tools.extruder_override = extruder_override;

            // Snapshot extruders before this object's regions to track new additions.
            let ext_snapshot = layer_tools.extruders.len();

            // What extruders are required to print this object layer?
            for layerm in layer.regions() {
                let region = layerm.region();
                let region_options = region_config(region);
                let perimeters = print.perimeters(layerm);

                if !perimeters.entities.is_empty() {
                    // let's check if there are nonoverriddable entities
                    let mut something_nonoverriddable = false;
                    for eec in collections(perimeters) {
                        if !layer_tools.is_overriddable_and_mark(eec, config, object_options, region) {
                            something_nonoverriddable = true;
                        }
                    }

                    if something_nonoverriddable {
                        let outer_wall = if extruder_override == 0 { region_options.int("outer_wall_filament_id") as u32 } else { extruder_override };
                        layer_tools.extruders.push(outer_wall);
                        let has_inner_wall = collections(perimeters).any(|island| island.entities.iter().any(is_inner_wall));
                        if extruder_override == 0 && region_options.int("wall_loops") > 1 && has_inner_wall {
                            layer_tools.extruders.push(region_options.int("inner_wall_filament_id") as u32);
                        }
                        if layer_count == 0 {
                            first_layer_extruders.push(outer_wall);
                        }
                    }

                    layer_tools.has_object = true;
                }

                let mut fill_filaments = Vec::new();
                let mut something_nonoverriddable = false;
                for fill in collections(&layerm.fills) {
                    // fill represents infill extrusions of a single island.
                    if !fill.entities.is_empty() {
                        fill_filaments.push(region_filament(fill, region_options));
                    }

                    if !layer_tools.is_overriddable_and_mark(fill, config, object_options, region) {
                        something_nonoverriddable = true;
                    }
                }

                if something_nonoverriddable {
                    if extruder_override == 0 {
                        layer_tools.extruders.extend_from_slice(&fill_filaments);
                    } else if !fill_filaments.is_empty() {
                        layer_tools.extruders.push(extruder_override);
                    }
                }
                if !fill_filaments.is_empty() {
                    layer_tools.has_object = true;
                }
            }

            self.m_mixed.record(&mixed_slots, object_idx, layer_tools_idx, &layer_tools.extruders[ext_snapshot..], layer);
        }

        sort_remove_duplicates(&mut first_layer_extruders);
        self.object_first_layer_wall_extruders.insert(object_idx, first_layer_extruders);

        // Collect the support extruders.
        for support_layer in &object.support_layers {
            let layer_tools_idx = self.tools_index_for_layer(support_layer.print_z);
            let layer_tools = &mut self.m_layer_tools[layer_tools_idx];
            let role = support_layer.support_fills.as_ref().map_or(ExtrusionRole::None, |fills| fills.role());
            let mut has_support = false;
            let mut has_interface = false;
            for ee in support_layer.support_fills.iter().flat_map(|fills| &fills.entities) {
                match entity_role(ee) {
                    ExtrusionRole::SupportMaterial | ExtrusionRole::SupportTransition => has_support = true,
                    ExtrusionRole::SupportMaterialInterface => has_interface = true,
                    _ => {}
                }
                if has_support && has_interface {
                    break;
                }
            }
            let extruder_support = object_options.int("support_filament") as u32;
            let extruder_interface = object_options.int("support_interface_filament") as u32;
            if has_support {
                if extruder_support > 0 || !has_interface || extruder_interface == 0 || layer_tools.has_object {
                    layer_tools.extruders.push(extruder_support);
                } else {
                    let interface_not_for_body = object_options.boolean("support_interface_not_for_body");
                    let current_extruder = if interface_not_for_body { extruder_interface as i32 - 1 } else { -1 };
                    let next = get_next_extruder(config, extruder_interface as usize - 1, current_extruder, &print.extruders(false));
                    layer_tools.extruders.push((next + 1) as u32);
                }
            }
            if has_interface {
                layer_tools.extruders.push(extruder_interface);
            }
            if has_support || has_interface {
                layer_tools.has_support = true;
                let out = layer_tools.is_support_overriddable(role, object_options);
                layer_tools.wiping_extrusions.something_overridable |= out;
            }
        }

        // The brim of a belt printer prints with the filament of the outer wall on its bands below the object and on the layers it
        // lies on, which may have nothing else to print.
        if let Some(brim) = belt_brim(object) {
            let brim_filament = belt_brim_filament(object);
            let below = brim.prologue.iter().map(|band| (band.print_z, &band.fills));
            let coincident = object.layers.iter().map(|layer| layer.print_z).zip(&brim.by_layer);
            for (print_z, _) in below.chain(coincident).filter(|(_, fills)| !fills.entities.is_empty()) {
                self.tools_for_layer_mut(print_z).extruders.push(brim_filament);
            }
        }

        for layer in &mut self.m_layer_tools {
            // Sort and remove duplicates
            sort_remove_duplicates(&mut layer.extruders);

            // make sure that there are some tools for each object layer (e.g. tall wiping object will result in empty extruders vector)
            if layer.extruders.is_empty() && layer.has_object {
                layer.extruders.push(0); // 0="dontcare" extruder - it will be taken care of in reorder_extruders
            }
        }
    }

    /// ToolOrdering.cpp:344-427 `handle_dontcare_extruder(unsigned int last_extruder_id)`
    fn handle_dontcare_extruder(&mut self, print: &Print<'_>, mut last_extruder_id: u32) {
        if self.m_layer_tools.is_empty() {
            return;
        }
        if last_extruder_id == NO_EXTRUDER {
            // The initial print extruder has not been decided yet.
            // Initialize the last_extruder_id with the first non-zero extruder id used for the print.
            match self.m_layer_tools.iter().flat_map(|lt| &lt.extruders).find(|&&id| id > 0) {
                Some(&id) => last_extruder_id = id,
                // Nothing to extrude.
                None => return,
            }
        } else {
            // 1 based idx
            last_extruder_id += 1;
        }

        let config = print.config();
        let start_with_the_last = config.int("toolchange_ordering") == TOOL_CHANGE_ORDERING_DEFAULT;
        for (i, lt) in self.m_layer_tools.iter_mut().enumerate() {
            if lt.extruders.is_empty() {
                continue;
            }
            if lt.extruders == [0] {
                lt.extruders[0] = last_extruder_id;
            } else {
                if lt.extruders[0] == 0 {
                    // Pop the "don't care" extruder, the "don't care" region will be merged with the next one.
                    lt.extruders.remove(0);
                }

                if start_with_the_last {
                    // Reorder the extruders to start with the last one.
                    move_to_front(&mut lt.extruders, last_extruder_id);
                }

                if i == 0 {
                    // On first layer with wipe tower, prefer a soluble extruder
                    // at the beginning, so it is not wiped on the first layer.
                    if config.boolean("enable_prime_tower") {
                        // 1-based...
                        if let Some(soluble) = lt.extruders.iter().position(|&id| config.bool_at("filament_soluble", id as usize - 1)) {
                            lt.extruders.swap(soluble, 0);
                        }
                    }

                    // Then, if we specified the tool order, apply it now
                    apply_first_layer_order(print.full_print_config(), &mut lt.extruders);
                }
            }
            last_extruder_id = lt.extruders[lt.extruders.len() - 1];
        }

        self.reindex_extruders();
    }

    /// Reindex the extruders, so they are zero based, not 1 based.
    fn reindex_extruders(&mut self) {
        for lt in &mut self.m_layer_tools {
            for extruder_id in &mut lt.extruders {
                *extruder_id -= 1;
            }
        }
    }

    /// ToolOrdering.cpp:264-342 `handle_dontcare_extruder(const std::vector<unsigned int>& tool_order_layer0)`
    fn handle_dontcare_extruder_by_first_layer(&mut self, print: &Print<'_>, tool_order_layer0: &[u32]) {
        if self.m_layer_tools.is_empty() || tool_order_layer0.is_empty() {
            return;
        }

        // Reorder the extruders of first layer
        {
            let lt = &mut self.m_layer_tools[0];
            let layer0_extruders = std::mem::take(&mut lt.extruders);
            lt.extruders.extend(tool_order_layer0.iter().filter(|id| layer0_extruders.contains(id)));
            for &extruder_id in &layer0_extruders {
                if extruder_id != 0 && !tool_order_layer0.contains(&extruder_id) {
                    lt.extruders.push(extruder_id);
                }
            }

            // all extruders are zero
            if lt.extruders.is_empty() {
                lt.extruders.push(tool_order_layer0[0]);
            }
        }

        let start_with_the_last = print.config().int("toolchange_ordering") == TOOL_CHANGE_ORDERING_DEFAULT;
        let mut last_extruder_id = self.m_layer_tools[0].extruders[self.m_layer_tools[0].extruders.len() - 1];
        for lt in &mut self.m_layer_tools[1..] {
            if lt.extruders.is_empty() {
                continue;
            }
            if lt.extruders == [0] {
                lt.extruders[0] = last_extruder_id;
            } else {
                if lt.extruders[0] == 0 {
                    // Pop the "don't care" extruder, the "don't care" region will be merged with the next one.
                    lt.extruders.remove(0);
                }
                if start_with_the_last {
                    // Reorder the extruders to start with the last one.
                    move_to_front(&mut lt.extruders, last_extruder_id);
                }
            }
            last_extruder_id = lt.extruders[lt.extruders.len() - 1];
        }

        self.reindex_extruders();
    }

    /// ToolOrdering.cpp:1056-1288
    fn fill_wipe_tower_partitions(&mut self, config: &DynamicPrintConfig, object_bottom_z: f64, max_layer_height: f64) {
        if self.m_layer_tools.is_empty() {
            return;
        }
        let tools = &mut self.m_layer_tools;

        // Count the minimum number of tool changes per layer.
        let mut last_extruder = None;
        for lt in tools.iter_mut() {
            lt.wipe_tower_partitions = lt.extruders.len();
            if let (Some(&front), Some(&back)) = (lt.extruders.first(), lt.extruders.last()) {
                if last_extruder.is_none_or(|last| last == front) {
                    // The first extruder on this layer is equal to the current one, no need to do an initial tool change.
                    lt.wipe_tower_partitions -= 1;
                }
                last_extruder = Some(back);
            }
        }

        // Propagate the wipe tower partitions down to support the upper partitions by the lower partitions.
        for i in (0..tools.len() - 1).rev() {
            tools[i].wipe_tower_partitions = tools[i + 1].wipe_tower_partitions.max(tools[i].wipe_tower_partitions);
        }

        let enable_wrapping_detection = config.boolean("enable_wrapping_detection");
        let wrapping_layer_nums = config.int("wrapping_detection_layers") as usize;
        for lt in tools.iter_mut().take(wrapping_layer_nums) {
            lt.has_wipe_tower = enable_wrapping_detection;
        }

        // FIXME this is a hack to get the ball rolling.
        // On a belt printer what lies below an object is its brim, its supports or its lead-in, never a raft.
        let belt_no_raft_gap = config.boolean("belt_printer");
        let smooth_timelapse = config.int("timelapse_type") == TL_SMOOTH;
        for lt in tools.iter_mut() {
            lt.has_wipe_tower |= ((lt.has_object || lt.has_support) && (smooth_timelapse || lt.wipe_tower_partitions > 0))
                || (!belt_no_raft_gap && lt.print_z < object_bottom_z + EPSILON);
        }

        // Test for a raft, insert additional wipe tower layer to fill in the raft separation gap.
        let last_raft_layer = (0..tools.len() - 1).filter(|_| !belt_no_raft_gap).find(|&i| tools[i].print_z < object_bottom_z + EPSILON && tools[i + 1].print_z >= object_bottom_z + EPSILON);
        if let Some(i) = last_raft_layer {
            // lt is the last raft layer. Find the 1st object layer.
            if let Some(j) = (i + 1..tools.len()).find(|&j| tools[j].has_wipe_tower) {
                let (print_z, object_print_z) = (tools[i].print_z, tools[j].print_z);
                let gap = object_print_z - print_z;
                if gap > max_layer_height + EPSILON {
                    // Insert one additional wipe tower layer between lh.print_z and lt_object.print_z.
                    let mut lt_new = LayerTools::new(0.5 * (print_z + object_print_z));
                    // Find the 1st layer above lt_new.
                    let j = (i + 1..tools.len()).find(|&j| tools[j].print_z >= lt_new.print_z - EPSILON).expect("the object's layer is above");
                    if (tools[j].print_z - lt_new.print_z).abs() < EPSILON {
                        tools[j].has_wipe_tower = true;
                    } else {
                        lt_new.has_wipe_tower = true;
                        lt_new.extruders.push(tools[j].extruders[0]);
                        lt_new.wipe_tower_partitions = tools[j].wipe_tower_partitions;
                        tools.insert(j, lt_new);
                    }
                }
            }
        }

        // Ensure wipe tower vertical continuity:
        //
        // (1) Any existing LayerTools sandwiched between two has_wipe_tower layers must itself be a
        //     wipe-tower layer. The LayerTools entry already exists, but it has neither object nor
        //     support geometry (has_object == false && has_support == false), so the marking pass
        //     above leaves has_wipe_tower == false. Happens e.g. when one object is fully floating
        //     above another and the support_top_z_distance / support_bottom_z_distance gap leaves an
        //     interior layer with no object and no support (e.g. B top z=20.4, A first layer z=20.8,
        //     the z=20.6 LayerTools entry exists but stays unmarked).
        //
        // (2) When two adjacent has_wipe_tower layers are farther apart than max_layer_height and no
        //     LayerTools entry exists between them, insert virtual wipe-tower-only layers to bridge
        //     the gap. Happens with raft: BambuStudio's raft contact layer can be thicker than
        //     max_layer_height (e.g. raft base top z=0.2, raft contact top z=0.5 — gap 0.3 > 0.28),
        //     and there is no LayerTools entry between those two z values.
        //
        // wipe_tower_partitions has already been max-propagated downward above, so partition counts
        // on the filled-in / inserted layers stay consistent.
        {
            let first_wt_idx = tools.iter().position(|lt| lt.has_wipe_tower);
            let last_wt_idx = tools.iter().rposition(|lt| lt.has_wipe_tower);
            // Without a tower layer the C++ loops from 0 to -1.
            if let (Some(first_wt_idx), Some(last_wt_idx)) = (first_wt_idx, last_wt_idx) {
                for i in first_wt_idx + 1..last_wt_idx {
                    tools[i].has_wipe_tower = true;
                    // GCode::process_layer emits wipe-tower G-code inside `for (extruder_id : layer_tools.extruders)`.
                    // An empty extruders vector here would silently skip wipe tower output, leaving the tower
                    // physically floating. Seed from the nearest non-empty neighbor so the loop actually runs.
                    if tools[i].extruders.is_empty() {
                        let below = tools[..i].iter().rev().find_map(|lt| lt.extruders.last().copied());
                        let seed = below.or_else(|| tools[i + 1..].iter().find_map(|lt| lt.extruders.first().copied()));
                        tools[i].extruders.extend(seed);
                    }
                }
            }

            // Walk adjacent has_wipe_tower pairs and split oversized gaps. Re-evaluate the same i
            // after each insertion so very large gaps get split into multiple layers.
            let mut i = 0;
            while i + 1 < tools.len() {
                let (lt, lt_next) = (&tools[i], &tools[i + 1]);
                if !lt.has_wipe_tower || !lt_next.has_wipe_tower {
                    i += 1;
                    continue;
                }
                let gap = lt_next.print_z - lt.print_z;
                if gap <= max_layer_height + EPSILON {
                    i += 1;
                    continue;
                }
                let mut lt_new = LayerTools::new(0.5 * (lt.print_z + lt_next.print_z));
                lt_new.has_wipe_tower = true;
                lt_new.extruders.extend(lt_next.extruders.first().or(lt.extruders.last()));
                lt_new.wipe_tower_partitions = lt_next.wipe_tower_partitions;
                tools.insert(i + 1, lt_new);
            }
        }

        // If the model contains empty layers (such as https://github.com/prusa3d/Slic3r/issues/1266), there might be layers
        // that were not marked as has_wipe_tower, even when they should have been. This produces a crash with soluble supports
        // and maybe other problems. We will therefore go through layer_tools and detect and fix this.
        // So, if there is a non-object layer starting with different extruder than the last one ended with (or containing more than one extruder),
        // we'll mark it with has_wipe tower.
        for i in 0..tools.len() - 1 {
            let (Some(&back), Some(&next_front)) = (tools[i].extruders.last(), tools[i + 1].extruders.first()) else { break };
            let lt_next = &mut tools[i + 1];
            if !lt_next.has_wipe_tower && (next_front != back || lt_next.extruders.len() > 1) {
                lt_next.has_wipe_tower = true;
            }
            // We should also check that the next wipe tower layer is no further than max_layer_height:
            let mut last_wipe_tower_print_z = lt_next.print_z;
            let mut j = i + 2;
            while j < tools.len() - 1 && !tools[j].has_wipe_tower {
                if tools[j + 1].print_z - last_wipe_tower_print_z > max_layer_height + EPSILON {
                    if !enable_wrapping_detection {
                        tools[j].has_wipe_tower = true;
                    }
                    last_wipe_tower_print_z = tools[j].print_z;
                }
                j += 1;
            }
        }

        // Calculate the wipe_tower_layer_height values. Precise Z height ends each object at its exact
        // top, so another object's layers can sit above these by less than the printer's minimum layer
        // height. A tower layer that thin cannot be printed, and a purge sized for it runs up to hundreds
        // of mm long, so it joins the tower layer below. The floor matches the towers' own WT_EPSILON
        // merge, which would otherwise size the joined tool changes with the sliver's height. The EPSILON
        // margin keeps layers sliced at exactly the minimum height, whose sums round below it, apart.
        let min_tower_layer_height = cpp_max(calc_min_layer_height(config), 1e-3);
        let mut wipe_tower_print_z_last = 0.;
        // The layer that finishes the current tower layer, and whether any layer of it changes tools.
        let mut tower_layer_end: Option<usize> = None;
        let mut tower_layer_changes = false;
        let mut current_extruder = NO_EXTRUDER;
        for i in 0..tools.len() {
            tools[i].wipe_tower_layer_ends = true;
            // The G-code takes one tower result per tool change, so a layer that changes tools always
            // takes one; a layer that does not takes one only when it finishes the tower layer.
            let changes = tools[i].extruders.first().is_some_and(|&front| current_extruder == NO_EXTRUDER || tools[i].extruders.len() > 1 || front != current_extruder);
            if let Some(&back) = tools[i].extruders.last() {
                current_extruder = back;
            }
            if !tools[i].has_wipe_tower {
                continue;
            }
            // Only a layer that prints joins, so the tower layer is always finished by a printing layer.
            let joins = !tools[i].extruders.is_empty() && tools[i].print_z - wipe_tower_print_z_last + EPSILON < min_tower_layer_height;
            match tower_layer_end.filter(|_| joins) {
                Some(end) => {
                    tools[i].wipe_tower_print_z = tools[end].wipe_tower_print_z;
                    tools[i].wipe_tower_layer_height = tools[end].wipe_tower_layer_height;
                    // The finish rides on the last tool change of the joined layers, as it does on its own
                    // layer: one that takes over after the last result is gone has nothing left to print.
                    if changes || !tower_layer_changes {
                        tools[end].wipe_tower_layer_ends = false;
                        tower_layer_end = Some(i);
                    } else {
                        tools[i].wipe_tower_layer_ends = false;
                    }
                    tower_layer_changes |= changes;
                }
                None => {
                    tools[i].wipe_tower_print_z = tools[i].print_z;
                    tools[i].wipe_tower_layer_height = tools[i].print_z - wipe_tower_print_z_last;
                    wipe_tower_print_z_last = tools[i].print_z;
                    tower_layer_end = Some(i);
                    tower_layer_changes = changes;
                }
            }
        }
    }

    /// ToolOrdering.cpp:1290-1329
    fn collect_extruder_statistics(&mut self, prime_multi_material: bool) {
        self.m_first_printing_extruder = self.m_layer_tools.iter().find_map(|lt| lt.extruders.first()).copied().unwrap_or(NO_EXTRUDER);
        self.m_last_printing_extruder = self.m_layer_tools.iter().rev().find_map(|lt| lt.extruders.last()).copied().unwrap_or(NO_EXTRUDER);

        self.m_all_printing_extruders = self.m_layer_tools.iter().flat_map(|lt| lt.extruders.iter().copied()).collect();
        sort_remove_duplicates(&mut self.m_all_printing_extruders);

        self.m_last_layer_per_extruder = self.m_layer_tools.iter().flat_map(|lt| lt.extruders.iter().map(|&extruder| (extruder, lt.print_z))).collect();

        if prime_multi_material && !self.m_all_printing_extruders.is_empty() {
            // Reorder m_all_printing_extruders in the sequence they will be primed, the last one will be m_first_printing_extruder.
            // Then set m_first_printing_extruder to the 1st extruder primed.
            let first = self.m_first_printing_extruder;
            self.m_all_printing_extruders.retain(|&id| id != first);
            self.m_all_printing_extruders.push(first);
            self.m_first_printing_extruder = self.m_all_printing_extruders[0];
        }
    }

    /// ToolOrdering.cpp:1331-1361
    pub fn cal_most_used_extruder(&mut self, config: &DynamicPrintConfig) {
        // record
        let mut extruder_count = vec![0; config.floats("nozzle_diameter").len()];
        let filament_map = config.ints("filament_map");
        for layer_tools in &self.m_layer_tools {
            // count once only
            let mut layer_extruders: Vec<i32> = layer_tools.extruders.iter().map(|&filament| filament_map[filament as usize] - 1).collect();
            sort_remove_duplicates(&mut layer_extruders);
            for extruder_id in layer_extruders {
                extruder_count[extruder_id as usize] += 1;
            }
        }

        // set key for most used extruder
        // count most used extruder
        self.most_used_extruder = 0;
        for extruder_id in 1..extruder_count.len() {
            if extruder_count[extruder_id] >= extruder_count[self.most_used_extruder] {
                self.most_used_extruder = extruder_id;
            }
        }
    }

    /// ToolOrdering.cpp:1363-1384
    pub fn cal_max_additional_fan(&self, config: &DynamicPrintConfig) -> f32 {
        let used_filaments: std::collections::BTreeSet<u32> = self.m_layer_tools.iter().flat_map(|lt| lt.extruders.iter().copied()).collect();
        let Some(&last) = used_filaments.last() else { return 0. };

        // Orca: additional_cooling_fan_speed can hold one value per extruder variant a filament prints with;
        // filament_self_index maps such a column to its filament.
        let self_index = config.ints("filament_self_index");
        let columns = config.ints("additional_cooling_fan_speed").len().max(last as usize + 1);
        let mut max_fan = 0_f32;
        for column in 0..columns {
            let filament_id = if self_index.len() == columns { (self_index[column] - 1) as u32 } else { column as u32 };
            let fan_speed = config.int_at("additional_cooling_fan_speed", column) as f32;
            if used_filaments.contains(&filament_id) && max_fan < fan_speed {
                max_fan = fan_speed;
            }
        }
        max_fan
    }

    /// ToolOrdering.cpp:1388-1448 `cal_non_support_filaments`.
    /// BBS: find first non support filament
    pub fn cal_non_support_filaments(
        &self,
        config: &DynamicPrintConfig,
        first_non_support_filament: &mut u32,
        initial_non_support_filaments: &mut [i32],
        initial_filaments: &mut [i32],
    ) -> bool {
        let mut find_count = 0;
        let mut find_first_filaments_count = 0;
        let has_non_support = self.has_non_support_filament(config);
        // The selector can move a filament between extruders per layer; resolve the extruder from
        // the published result then, so the first filament attributed to an extruder is one it
        // actually prints there. Static results keep the cross-layer filament_map arithmetic.
        let use_dynamic_map = self.m_nozzle_group_result.is_support_dynamic_nozzle_map() && self.m_nozzle_group_result.get_layer_count() > 0;
        let filament_map = config.ints("filament_map");
        for (layer_idx, layer_tools) in self.m_layer_tools.iter().enumerate() {
            for &filament in &layer_tools.extruders {
                let extruder_id = || {
                    if use_dynamic_map {
                        self.m_nozzle_group_result.get_extruder_id(filament as i32, layer_idx as i32)
                    } else {
                        filament_map[filament as usize] - 1
                    }
                };
                // check first filament
                if !filament_map.is_empty() {
                    if let Some(initial @ -1) = usize::try_from(extruder_id()).ok().and_then(|id| initial_filaments.get_mut(id)) {
                        *initial = filament as i32;
                        find_first_filaments_count += 1;
                    }
                }

                if has_non_support {
                    // check first non support filaments
                    if config.bool_at("filament_is_support", filament as usize) {
                        continue;
                    }

                    if *first_non_support_filament == NO_EXTRUDER {
                        *first_non_support_filament = filament;
                    }

                    // params missing, add protection
                    // filament map missing means single nozzle, no need to set initial_non_support_filaments
                    if filament_map.is_empty() {
                        return true;
                    }

                    if let Some(initial @ -1) = usize::try_from(extruder_id()).ok().and_then(|id| initial_non_support_filaments.get_mut(id)) {
                        *initial = filament as i32;
                        find_count += 1;
                    }

                    if find_count == initial_non_support_filaments.len() {
                        return true;
                    }
                } else if find_first_filaments_count == initial_filaments.len() || filament_map.is_empty() {
                    return false;
                }
            }
        }

        false
    }

    /// ToolOrdering.cpp:1450-1458
    fn has_non_support_filament(&self, config: &DynamicPrintConfig) -> bool {
        self.m_all_printing_extruders.iter().any(|&filament| !config.bool_at("filament_is_support", filament as usize))
    }

    /// ToolOrdering.cpp:3716-3722
    pub fn is_last_extrusion_layer(&self, print_z: f64, extruder_id: u32) -> bool {
        self.m_last_layer_per_extruder.get(&extruder_id).is_none_or(|last| print_z >= last - EPSILON)
    }

    /// ToolOrdering.cpp:2903-3259. The counts of filament changes that only the desktop app shows (3175-3255) are left out.
    fn reorder_extruders_for_minimum_flush_volume(&mut self, print: &mut Print<'_>, reorder_first_layer: bool) -> Result<(), String> {
        if self.m_layer_tools.is_empty() {
            return Ok(());
        }
        let layer_filaments: Vec<Vec<u32>> = self.m_layer_tools.iter().map(|lt| lt.extruders.clone()).collect();
        let used_filaments = collect_sorted_used_filaments(&layer_filaments);
        let unprintables = print.unprintables(&used_filaments)?;

        // The C++ reads the configuration of the print by a pointer while `update_filament_maps_to_config` writes the
        // maps of the filaments into it; nothing below reads those after they are written.
        let print_config = &print.config().clone();
        let number_of_extruders = print_config.strings("filament_colour").len();
        let nozzle_nums = print_config.floats("nozzle_diameter").len();

        let mut nozzle_flush_mtx: Vec<FlushMatrix> = Vec::with_capacity(nozzle_nums);
        for nozzle_id in 0..nozzle_nums {
            let wipe_volumes = if (print_config.boolean("purge_in_prime_tower") && print_config.boolean("single_extruder_multi_material")) || print.wipe_tower_type_is_type1() {
                let flush_matrix: Vec<f32> = get_flush_volumes_matrix(print_config.floats("flush_volumes_matrix"), nozzle_id, nozzle_nums).iter().map(|&v| v as f32).collect();
                flush_volumes_rows(&flush_matrix, number_of_extruders)
            } else {
                // populate wipe_volumes with prime_volume
                vec![vec![print_config.float("prime_volume") as f32; number_of_extruders]; number_of_extruders]
            };
            nozzle_flush_mtx.push(wipe_volumes);
        }

        // Fast purge mode uses flush_multiplier_fast; Default is inert.
        let multiplier = if print_config.int("prime_volume_mode") == PVM_FAST { "flush_multiplier_fast" } else { "flush_multiplier" };
        let mut flush_multiplies = print_config.floats(multiplier).to_vec();
        flush_multiplies.resize(nozzle_nums, 1.);
        for (matrix, multiplier) in nozzle_flush_mtx.iter_mut().zip(flush_multiplies) {
            for v in matrix.iter_mut().flatten() {
                *v = (*v as f64 * multiplier) as f32;
            }
        }

        let mut filament_maps = print_config.ints("filament_map").to_vec();
        let map_mode = print_config.int("filament_map_mode");

        let filament_lists: Vec<u32> = (0..number_of_extruders as u32).collect();
        let other_layers_seqs = get_other_layers_print_sequence(print_config.int("other_layers_print_sequence_nums"), print_config.ints("other_layers_print_sequence"));
        let first_layer_filaments = self.m_layer_tools[0].extruders.clone();

        let use_cyclic_ordering = print_config.int("toolchange_ordering") == TOOL_CHANGE_ORDERING_CYCLIC;

        // By default the first layer keeps its adhesion-optimized order (and any custom first layer
        // sequence); the cyclic sequence is only forced onto it when the user opts in.
        let cyclic_first_layer = use_cyclic_ordering && print_config.boolean("toolchange_cyclic_first_layer");

        // Optional user defined cyclic sequence, given as 1-based filament numbers ("3,2,1,4"). Filaments
        // missing from it keep their ascending order after the listed ones, so a partial or bogus entry
        // still yields the default cyclic order.
        let cyclic_order = if use_cyclic_ordering { parse_cyclic_order(print_config.string("toolchange_cyclic_order"), number_of_extruders as u32) } else { Vec::new() };

        // Reorder a layer's filaments (0-based) for cyclic ordering: ascending by default, or following the
        // user defined sequence when one was given. Filaments absent from the sequence keep ascending order
        // after the listed ones.
        let apply_cyclic_order = |filaments: &mut Vec<u32>| {
            filaments.sort();
            if !cyclic_order.is_empty() {
                filaments.sort_by_key(|filament| cyclic_order.iter().position(|listed| listed == filament).unwrap_or(cyclic_order.len()));
            }
        };

        // other_layers_seq: the layer_idx and extruder_idx are base on 1
        let get_custom_seq = |layer_idx: i32, out_seq: &mut Vec<i32>| -> bool {
            let one_based = |filaments: &[u32]| filaments.iter().map(|&item| item as i32 + 1).collect();
            if !reorder_first_layer && layer_idx == 0 {
                // The first layer tool order is already decided (adhesion-optimized, plus any custom first
                // layer sequence). Only override it with the cyclic sequence when the user opted in.
                let mut ordered = first_layer_filaments.clone();
                if cyclic_first_layer {
                    apply_cyclic_order(&mut ordered);
                }
                *out_seq = one_based(&ordered);
                return true;
            }
            if let Some((_, seq)) = other_layers_seqs.iter().rev().find(|((first, last), _)| layer_idx + 1 >= *first && layer_idx + 1 <= *last) {
                *out_seq = seq.clone();
                return true;
            }

            // Skip the first layer here (layer_idx == 0 only reaches this point on the reorder_first_layer
            // path) unless the user asked for cyclic order on it, so it keeps the default flush ordering.
            if use_cyclic_ordering && layer_idx >= 0 && (layer_idx != 0 || cyclic_first_layer) && (layer_idx as usize) < layer_filaments.len() {
                let mut ordered = layer_filaments[layer_idx as usize].clone();
                apply_cyclic_order(&mut ordered);
                *out_seq = one_based(&ordered);
                return true;
            }

            false
        };

        // Dynamic (per-layer filament-selector) regroup. is_dynamic_group_reorder() gates on
        // enable_filament_dynamic_map (unset on every current profile).
        let dynamic_reorder = print.is_dynamic_group_reorder();
        let mut filament_sequences: Vec<Vec<u32>> = Vec::new();
        // Orca: there is no is_sequential_print() helper, so the not-sequential check is mirrored with
        // the same predicate the static by-object gate below uses.
        let not_sequential = !print.is_by_object() || print.objects().len() == 1;

        let grouping_result = if dynamic_reorder {
            // Plan per-combo-range nozzle maps + filament orders, then wrap the per-layer maps in a selector result, which
            // lights the GCode per-layer hotend/nozzle placeholders. filament_sequences is produced here, so
            // the static reorder below is skipped for this branch.
            self.m_nozzle_status = self.m_initial_nozzle_status.clone();
            let (grouping_result, sequences) =
                plan_nozzles_of_each_layer(print, &layer_filaments, &unprintables, &get_custom_seq, &used_filaments, &mut self.m_nozzle_status)?;
            filament_sequences = sequences;
            // A sequential per-object plan must not write its own map: the objects' plans are
            // stitched print-wide afterwards and written back once from there.
            if not_sequential {
                print.update_to_config_by_nozzle_group_result(&grouping_result)?;
            }
            grouping_result
        }
        // only check and map in sequence mode, in by object mode, we check the map in print.cpp
        else if not_sequential {
            let grouping_result = get_recommended_filament_maps(&layer_filaments, print, map_mode, &unprintables, &UnorderedMapInt::new())?;
            let derived_maps = grouping_result.get_extruder_map(false, -1); // 1-based extruder map

            if map_mode < FilamentMapMode::FmmManual as i32 {
                if derived_maps.is_empty() {
                    return Ok(());
                }
                filament_maps = derived_maps.clone();
            } else if !derived_maps.is_empty() {
                // Manual modes: the result mirrors the user's config map; adopt it for consistency.
                filament_maps = derived_maps.clone();
            }
            // Write the maps back for every mode: used filaments adopt the engine's extruder/nozzle
            // choice, unused ones keep their config assignment. In manual modes the extruder map
            // mirrors the user's map (a deviation throws in get_recommended_filament_maps).
            if !derived_maps.is_empty() {
                // Orca: the config maps are the merge base; fall back to a synthesized base when no
                // producer sized them to the filament count (CLI runs until the per-filament
                // synthesis lands there), where indexing per filament would run out of bounds.
                let mut base_filament_map = print_config.ints("filament_map").to_vec();
                if base_filament_map.len() != derived_maps.len() {
                    base_filament_map = vec![1; derived_maps.len()];
                }
                let mut base_volume_map = print_config.ints("filament_volume_map").to_vec();
                if base_volume_map.len() != derived_maps.len() {
                    base_volume_map = vec![NVT_STANDARD; derived_maps.len()];
                }
                print.update_filament_maps_to_config(
                    update_used_filament_values(&base_filament_map, &derived_maps, &used_filaments).map_err(|e| e.to_string())?,
                    update_used_filament_values(&base_volume_map, &grouping_result.get_volume_map(-1), &used_filaments).map_err(|e| e.to_string())?,
                    grouping_result.get_nozzle_map(-1),
                )?;
            }
            filament_maps.iter_mut().for_each(|value| *value -= 1);

            if print.is_bbl_printer() {
                check_filament_printable_after_group(&used_filaments, &filament_maps, print_config)?;
            }
            grouping_result
        } else {
            // by-object: grouping was decided in Print.cpp; just wrap the (0-based) config map.
            filament_maps.iter_mut().for_each(|value| *value -= 1);
            build_group_result_from_map(print_config, &filament_maps, &used_filaments)?
        };

        // The grouping result comes from the nozzle-centric engine. For single-nozzle-per-extruder printers
        // (incl. H2D) each filament resolves to nozzle_id == extruder_id, so GCode's static hotend/nozzle
        // placeholders are unchanged; dynamic mode resolves per-layer. GCode consumes this via Print::get_layered_nozzle_group_result().
        self.m_nozzle_group_result = grouping_result;
        // Orca: the ToolOrdering member is stored unconditionally, but the Print-level store is gated
        // behind the not-sequential check hoisted above.
        if not_sequential {
            print.set_nozzle_group_result(std::sync::Arc::new(self.m_nozzle_group_result.clone()));
        }

        // The dynamic branch produced filament_sequences itself (per-layer selector plan); only the static
        // path needs the extruder-map flush reorder here.
        if !dynamic_reorder {
            let maps_without_group = vec![0; filament_maps.len()];
            reorder_filaments_for_minimum_flush_volume(
                &filament_lists,
                if print.is_bbl_printer() { &filament_maps } else { &maps_without_group }, // non-bbl printers do not support filament group yet
                &layer_filaments,
                &nozzle_flush_mtx,
                Some(&get_custom_seq),
                Some(&mut filament_sequences),
                &HashMap::new(),
            );
        }

        for (lt, sequence) in self.m_layer_tools.iter_mut().zip(filament_sequences) {
            lt.extruders = sequence;
        }
        Ok(())
    }

    /// ToolOrdering.cpp:3261-3299. Layers are marked for infinite skirt aka draft shield. Not all the layers have to be printed.
    fn mark_skirt_layers(&mut self, max_layer_height: f64) {
        let tools = &mut self.m_layer_tools;
        if tools.first().is_none_or(|lt| lt.extruders.is_empty()) {
            // Empty first layer, no skirt will be printed.
            // FIXME throw an exception?
            return;
        }

        let mut i = 0;
        loop {
            tools[i].has_skirt = true;
            // i and j are two successive layers printing an object.
            let Some(j) = (i + 1..tools.len()).find(|&j| tools[j].has_object) else {
                // Don't print skirt above the last object layer.
                break;
            };
            // Mark some printing intermediate layers as having skirt.
            let mut last_z = tools[i].print_z;
            let mut k = i + 1;
            while k < j {
                if tools[k + 1].print_z - last_z > max_layer_height + EPSILON {
                    // Layer k is the last one not violating the maximum layer height.
                    // Don't extrude skirt on empty layers.
                    while tools[k].extruders.is_empty() {
                        k -= 1;
                    }
                    if tools[k].has_skirt {
                        // Skirt cannot be generated due to empty layers, there would be a missing layer in the skirt.
                        // FIXME throw an exception?
                        break;
                    }
                    tools[k].has_skirt = true;
                    last_z = tools[k].print_z;
                }
                k += 1;
            }
            i = j;
        }
    }

    /// ToolOrdering.cpp:3308-3374. Assign a pointer to a custom G-code to the respective ToolOrdering::LayerTools.
    /// Ignore color changes, which are performed on a layer and for such an extruder, that the extruder will not be
    /// printing above that layer.
    /// If multiple events are planned over a span of a single layer, use the last one.
    pub fn assign_custom_gcodes(&mut self, print: &Print<'_>) {
        // Only valid for non-sequential print.
        // BBS: replace model custom gcode with current plate custom gcode
        let custom_gcode_per_print_z = print.model().get_curr_plate_custom_gcodes();
        if custom_gcode_per_print_z.gcodes.is_empty() {
            return;
        }

        // BBS
        let num_filaments = print.config().floats("filament_diameter").len();
        let mode = if num_filaments == 1 {
            Mode::SingleExtruder
        } else if print.object_extruders().len() == 1 {
            Mode::MultiAsSingle
        } else {
            Mode::MultiExtruder
        };
        let model_mode = custom_gcode_per_print_z.mode;
        let mut extruder_printing_above = vec![false; num_filaments];
        let mut custom_gcodes = custom_gcode_per_print_z.gcodes.iter().rev().peekable();
        // Tool changes and color changes will be ignored, if the model's tool/color changes were entered in mm mode and the print is in non mm mode
        // or vice versa.
        let ignore_tool_and_color_changes = (mode == Mode::MultiExtruder) != (model_mode == Mode::MultiExtruder);
        // If printing on a single extruder machine, make the tool changes trigger color change (M600) events.
        let tool_changes_as_color_changes = mode == Mode::SingleExtruder && model_mode == Mode::MultiAsSingle;

        // From the last layer to the first one:
        let mut print_z_above = f64::MIN;
        for idx in (0..self.m_layer_tools.len()).rev() {
            // print_z of the layer below the current layer.
            let print_z_below = if idx == 0 { 0.0 } else { self.m_layer_tools[idx - 1].print_z };
            let lt = &mut self.m_layer_tools[idx];
            // Add the extruders of the current layer to the set of extruders printing at and above this print_z.
            for &i in &lt.extruders {
                extruder_printing_above[i as usize] = true;
            }
            // Skip all custom G-codes above this layer and skip all extruder switches.
            while custom_gcodes
                .next_if(|item| (print_z_above > lt.print_z && item.print_z > 0.5 * (lt.print_z + print_z_above)) || item.gcode_type == Type::ToolChange)
                .is_some()
            {}
            print_z_above = lt.print_z;
            // Some custom G-code is configured for this layer or a layer below.
            let Some(custom_gcode) = custom_gcodes.peek() else {
                // Custom G-codes were processed.
                break;
            };
            if custom_gcode.print_z > 0.5 * (print_z_below + lt.print_z) {
                // The custom G-code applies to the current layer.
                let color_change = custom_gcode.gcode_type == Type::ColorChange;
                let tool_change = custom_gcode.gcode_type == Type::ToolChange;
                let pause_or_custom_gcode = !color_change && !tool_change;
                let apply_color_change = !ignore_tool_and_color_changes
                    // If it is color change, it will actually be useful as the exturder above will print.
                    // BBS
                    && if color_change {
                        mode == Mode::SingleExtruder
                            || (custom_gcode.extruder <= num_filaments as i32 && extruder_printing_above[(custom_gcode.extruder - 1) as usize])
                    } else {
                        tool_change && tool_changes_as_color_changes
                    };
                if pause_or_custom_gcode || apply_color_change {
                    lt.custom_gcode = Some((*custom_gcode).clone());
                }
                // Consume that custom G-code event.
                custom_gcodes.next();
            }
        }
    }

    /// ToolOrdering.cpp:3376-3390. Find LayerTools with the closest print_z.
    pub fn tools_for_layer(&self, print_z: f64) -> &LayerTools {
        &self.m_layer_tools[self.tools_index_for_layer(print_z)]
    }

    pub fn tools_for_layer_mut(&mut self, print_z: f64) -> &mut LayerTools {
        let idx = self.tools_index_for_layer(print_z);
        &mut self.m_layer_tools[idx]
    }

    fn tools_index_for_layer(&self, print_z: f64) -> usize {
        let first = self.m_layer_tools.partition_point(|lt| lt.print_z < print_z - EPSILON);
        let mut dist_min = (self.m_layer_tools[first].print_z - print_z).abs();
        let mut it = first + 1;
        while it < self.m_layer_tools.len() {
            let d = (self.m_layer_tools[it].print_z - print_z).abs();
            if d >= dist_min {
                break;
            }
            dist_min = d;
            it += 1;
        }
        it - 1
    }
}

/// ToolOrdering.cpp:975-1000, the function `get_next_extruder`: the filament that needs the least flushing after `from`.
fn get_next_extruder(config: &DynamicPrintConfig, from: usize, current_extruder: i32, extruders: &[u32]) -> i32 {
    let flush_matrix: Vec<f32> = get_flush_volumes_matrix(config.floats("flush_volumes_matrix"), 0, config.floats("nozzle_diameter").len()).iter().map(|&v| v as f32).collect();
    let number_of_extruders = ((flush_matrix.len() as f64).sqrt() + EPSILON) as usize;
    let mut next_extruder = current_extruder;
    let mut min_flush = f32::MAX;
    for &extruder_id in extruders {
        if config.bool_at("filament_soluble", extruder_id as usize) || extruder_id as i32 == current_extruder {
            continue;
        }
        let flush = flush_matrix[from * number_of_extruders + extruder_id as usize];
        if flush < min_flush {
            next_extruder = extruder_id as i32;
            min_flush = flush;
        }
    }
    next_extruder
}

/// ToolOrdering.cpp:647-709 and 711-773 `generate_first_layer_tool_order`, for a print and for one object. They differ in
/// the line width: `target_width` finds the first layer that prints, `line_width` the islands that count.
fn generate_first_layer_tool_order(print: &Print<'_>, objects: &[usize], target_width: f64, line_width: f64) -> Vec<u32> {
    let mut tool_order: Vec<u32> = Vec::new();
    let mut min_areas_per_extruder: BTreeMap<i32, f64> = BTreeMap::new();

    for &object_idx in objects {
        let prints = |layer: &&Layer| layer.regions().iter().any(|layerm| layerm.raw_slices.surfaces.iter().any(|s| !vanishes(&s.expolygon, target_width)));
        let Some(target_layer) = print.objects()[object_idx].layers.iter().find(prints) else { return tool_order };

        for layerm in target_layer.regions() {
            let extruder_id = region_config(layerm.region()).int("outer_wall_filament_id");

            for surface in &layerm.raw_slices.surfaces {
                if vanishes(&surface.expolygon, line_width) {
                    continue;
                }

                let contour_area = surface.expolygon.contour.area();
                min_areas_per_extruder.entry(extruder_id).and_modify(|area| *area = area.min(contour_area)).or_insert(contour_area);
            }
        }
    }

    for (&extruder_id, &area) in &min_areas_per_extruder {
        let place = tool_order.iter().position(|id| min_areas_per_extruder[&(*id as i32)] < area).unwrap_or(tool_order.len());
        tool_order.insert(place, extruder_id as u32);
    }

    apply_first_layer_order(print.full_print_config(), &mut tool_order);

    tool_order
}
