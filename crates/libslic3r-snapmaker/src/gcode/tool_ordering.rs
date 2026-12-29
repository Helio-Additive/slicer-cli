//! Snapmaker Orca's `GCode/ToolOrdering.cpp`: the filaments of each layer in the order they are printed.

use crate::config_access::ConfigAccess;
use crate::extruder::cpp_max;
use crate::g_code::entity_role;
use crate::libslic3r::std_sort;
use crate::mixed_filament::{normalize_manual_pattern, MixedFilamentManager};
use crate::print::{object_config, region_config, EntityPlace, Print, TL_SMOOTH};
use crate::print_object_slice::local_z_plan::LocalZPlan;
use libslic3r::clipper_utils::{offset_ex_expolygon_clib, OffsetJoinType};
use libslic3r::custom_g_code::{custom_tool_changes, Item, Mode, Type};
use libslic3r::extrusion_entity::{is_infill, is_solid_infill, ExtrusionEntityCollection, ExtrusionEntityType, ExtrusionRole};
use libslic3r::geometry::ExPolygon;
use libslic3r::layer::Layer;
use libslic3r::libslic3r::{scaling_factor, sort_remove_duplicates};
use libslic3r::parameter_utils::get_other_layers_print_sequence;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::print_region::PrintRegion;
use libslic3r::libslic3r::EPSILON;
use std::collections::{BTreeMap, HashMap};
use std::rc::Rc;
use std::sync::Arc;

/// `(unsigned int) -1`
pub const NO_EXTRUDER: u32 = u32::MAX;

/// The extruder of each copy of an entity (`WipingExtrusions::ExtruderPerCopy`).
pub type ExtruderPerCopy = Vec<i32>;

/// ToolOrdering.hpp:27-101 `class WipingExtrusions`. Entities are known by their place in the print, objects by their
/// place in `Print::objects()`. Its functions that read the layer are methods of [`LayerTools`].
#[derive(Clone, Default)]
pub struct WipingExtrusions {
    /// to keep track of who prints what
    entity_map: HashMap<(EntityPlace, usize), ExtruderPerCopy>,
    // BBS
    support_map: BTreeMap<usize, i32>,
    support_intf_map: BTreeMap<usize, i32>,
    pub something_overridable: bool,
    something_overridden: bool,
}

impl WipingExtrusions {
    /// if there are no overrides, all the agenda can be skipped - this function can tell us if that's the case
    pub fn is_anything_overridden(&self) -> bool {
        self.something_overridden
    }

    pub fn is_support_overridden(&self, object_idx: usize) -> bool {
        self.support_map.contains_key(&object_idx)
    }

    pub fn is_support_interface_overridden(&self, object_idx: usize) -> bool {
        self.support_intf_map.contains_key(&object_idx)
    }

    /// Returns true in case that entity is not printed with its usual extruder for a given copy
    pub fn is_entity_overridden(&self, entity: EntityPlace, object_idx: usize, copy_id: usize) -> bool {
        self.entity_map.get(&(entity, object_idx)).is_some_and(|copies| copies[copy_id] != -1)
    }

    /// ToolOrdering.cpp:1444-1457. This function is called from Print::mark_wiping_extrusions and sets extruder this
    /// entity should be printed with (-1 .. as usual)
    pub fn set_extruder_override(&mut self, entity: EntityPlace, object_idx: usize, copy_id: usize, extruder: i32, num_of_copies: usize) {
        self.something_overridden = true;

        let copies_vector = self.entity_map.entry((entity, object_idx)).or_default();
        copies_vector.resize(num_of_copies, -1);

        if copies_vector[copy_id] != -1 {
            println!("ERROR: Entity extruder overriden multiple times!!!"); // A debugging message - this must never happen.
        }

        copies_vector[copy_id] = extruder;
    }

    /// The entities of the print got new places.
    pub fn move_entities(&mut self, new_place: impl Fn(EntityPlace) -> EntityPlace) {
        self.entity_map = std::mem::take(&mut self.entity_map).into_iter().map(|((entity, object_idx), copies)| ((new_place(entity), object_idx), copies)).collect();
    }

    /// ToolOrdering.cpp:1460-1464
    pub fn set_support_extruder_override(&mut self, object_idx: usize, extruder: i32) {
        self.something_overridden = true;
        self.support_map.entry(object_idx).or_insert(extruder);
    }

    /// ToolOrdering.cpp:1466-1470
    pub fn set_support_interface_extruder_override(&mut self, object_idx: usize, extruder: i32) {
        self.something_overridden = true;
        self.support_intf_map.entry(object_idx).or_insert(extruder);
    }

    /// ToolOrdering.cpp:1740-1757.
    /// Following function is called from GCode::process_layer and returns pointer to vector with information about which
    /// extruders should be used for given copy of this entity. If this extrusion does not have any override, None is returned.
    /// Otherwise all -1 become correct_extruder_id (at the time the overrides were created, correct extruders were not known,
    /// so -1 was used as "print as usual").
    /// The resulting vector therefore keeps track of which extrusions are the ones that were overridden and which were not.
    /// If the extruder used is overridden, its number is saved as is (zero-based index). Regular extrusions are saved as
    /// -number-1 (unfortunately there is no negative zero).
    pub fn get_extruder_overrides(
        &self,
        entity: EntityPlace,
        object_idx: usize,
        correct_extruder_id: i32,
        num_of_copies: usize,
    ) -> Option<Rc<ExtruderPerCopy>> {
        let mut overrides = self.entity_map.get(&(entity, object_idx))?.clone();
        overrides.resize(num_of_copies, -1);
        // Each -1 now means "print as usual" - we will replace it with actual extruder id (shifted it so we don't lose that information):
        for extruder in &mut overrides {
            if *extruder == -1 {
                *extruder = -correct_extruder_id - 1;
            }
        }
        Some(Rc::new(overrides))
    }

    /// ToolOrdering.cpp:1760-1767
    pub fn get_support_extruder_overrides(&self, object_idx: usize) -> i32 {
        self.support_map.get(&object_idx).copied().unwrap_or(-1)
    }

    /// ToolOrdering.cpp:1769-1776
    pub fn get_support_interface_extruder_overrides(&self, object_idx: usize) -> i32 {
        self.support_intf_map.get(&object_idx).copied().unwrap_or(-1)
    }
}

/// What a layer needs to find the physical filament of a mixed one (ToolOrdering.hpp:125-160, and the same members of
/// `ToolOrdering`)
#[derive(Clone)]
pub struct MixedFilaments {
    pub mixed_mgr: Arc<MixedFilamentManager>,
    pub num_physical: usize,
    mixed_layer_height_a: f32,
    mixed_layer_height_b: f32,
    mixed_base_layer_height: f32,
}

impl MixedFilaments {
    /// ToolOrdering.cpp:506-531 `ToolOrdering::update_mixed_layer_height_settings` and the members that the constructors
    /// fill. `layer_height` is that of the object, or of the print when all objects are printed at once.
    fn new(print: &Print<'_>, layer_height: f64) -> Self {
        let config = print.full_print_config();
        MixedFilaments {
            mixed_mgr: print.mixed_filament_manager(),
            num_physical: print.config().floats("filament_diameter").len(),
            mixed_layer_height_a: config.float("mixed_color_layer_height_a") as f32,
            mixed_layer_height_b: config.float("mixed_color_layer_height_b") as f32,
            mixed_base_layer_height: (layer_height as f32).max(0.01),
        }
    }

    /// ToolOrdering.cpp:32-71 `resolve_mixed_with_layer_heights`. `of_object` is whether the C++ passes the object.
    fn resolve(&self, filament_id_1based: u32, layer_index: i32, layer_print_z: f32, layer_height: f32, of_object: bool) -> u32 {
        let Some(mixed_row) = self.mixed_mgr.mixed_filament_from_id(filament_id_1based, self.num_physical) else { return filament_id_1based };

        // Z-direction gradient short-circuits the legacy A/B layer cycle below
        let gradient_active = of_object && mixed_row.gradient_enabled && mixed_row.component_a != mixed_row.component_b && layer_index > 0;

        if !mixed_row.custom && !gradient_active && (self.mixed_layer_height_a > 0. || self.mixed_layer_height_b > 0.) {
            return self.mixed_mgr.layer_height_cycle(
                mixed_row,
                layer_index,
                self.mixed_layer_height_a,
                self.mixed_layer_height_b,
                self.mixed_base_layer_height,
            );
        }
        self.mixed_mgr.resolve(filament_id_1based, self.num_physical, layer_index, layer_print_z, layer_height, false)
    }

    /// ToolOrdering.cpp:73-84: the pattern of the filament has a group for each wall
    pub fn has_grouped_manual_pattern(&self, filament_id_1based: u32) -> bool {
        let mixed_row = self.mixed_mgr.mixed_filament_from_id(filament_id_1based, self.num_physical);
        mixed_row.is_some_and(|mixed_row| normalize_manual_pattern(&mixed_row.manual_pattern).contains(','))
    }
}

/// ToolOrdering.cpp:139-146
fn remove_duplicates_preserve_order(values: &mut Vec<u32>) {
    let mut ordered = Vec::with_capacity(values.len());
    for &value in values.iter() {
        if !ordered.contains(&value) {
            ordered.push(value);
        }
    }
    *values = ordered;
}

/// ToolOrdering.hpp:103-175 `class LayerTools`
#[derive(Clone, Default)]
pub struct LayerTools {
    pub print_z: f64,
    pub has_object: bool,
    pub has_support: bool,
    /// Zero based extruder IDs, ordered to minimize tool switches.
    pub extruders: Vec<u32>,
    /// The walls of a mixed filament give the order of the extruders: it is kept.
    pub preserve_extruder_order: bool,
    /// Local-Z divides this layer into sublayers.
    pub has_local_z_subdivision: bool,
    /// The mixed filaments of the print.
    pub mixed: Option<Arc<MixedFilaments>>,
    /// `current_object` is set: the filaments of an object are being collected.
    of_object: bool,
    /// If per layer extruder switches are inserted by the G-code preview slider, this value contains the new (1 based)
    /// extruder, with which the whole object layer is being printed with. If not overriden, it is set to 0.
    pub extruder_override: u32,
    /// Sequential layer index (0-based).
    pub layer_index: i32,
    /// Total number of object layers for the current print object.
    pub object_layer_count: i32,
    /// Actual layer height for this print_z where available.
    pub layer_height: f64,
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
    /// Custom G-code (color change, extruder switch, pause) to be performed before this layer starts to print.
    pub custom_gcode: Option<Item>,
    pub wiping_extrusions: WipingExtrusions,
}

/// ToolOrdering.cpp:92-95
fn internal_solid_infill_uses_sparse_filament(region: &PrintRegion, role: ExtrusionRole) -> bool {
    role == ExtrusionRole::SolidInfill && (region_config(region).float("sparse_infill_density") - 100.0).abs() < EPSILON
}

/// The role of the first entity of a collection, `erNone` without one.
fn front_role(collection: &ExtrusionEntityCollection) -> ExtrusionRole {
    collection.entities.first().map_or(ExtrusionRole::None, entity_role)
}

/// The collections of an `ExtrusionEntityCollection` of collections (`LayerRegion::perimeters`, `LayerRegion::fills`).
pub fn collections(of: &ExtrusionEntityCollection) -> impl Iterator<Item = &ExtrusionEntityCollection> {
    of.entities.iter().filter_map(|ee| match ee {
        ExtrusionEntityType::Collection(collection) => Some(&**collection),
        _ => None,
    })
}

impl LayerTools {
    fn new(print_z: f64) -> Self {
        LayerTools { print_z, ..Default::default() }
    }

    pub fn has_extruder(&self, extruder: u32) -> bool {
        self.extruders.contains(&extruder)
    }

    /// ToolOrdering.cpp:262-276. Returns true in case that extruder a comes before b (b does not have to be present).
    /// False otherwise.
    fn is_extruder_order(&self, a: u32, b: u32) -> bool {
        if a == b {
            return false;
        }
        self.extruders.iter().find(|&&extruder| extruder == a || extruder == b) == Some(&a)
    }

    /// ToolOrdering.cpp:278-291. Resolve a 1-based filament ID through the mixed-filament manager for this layer.
    pub fn resolve_mixed_1based(&self, filament_id: u32) -> u32 {
        self.mixed.as_ref().map_or(filament_id, |mixed| {
            mixed.resolve(filament_id, self.layer_index, self.print_z as f32, self.layer_height as f32, self.of_object)
        })
    }

    /// ToolOrdering.cpp:120-137: the filament of the innermost wall, when the pattern has a group for each wall
    fn grouped_manual_pattern_infill_filament_1based(&self, region: &PrintRegion, configured_filament_id_1based: u32) -> Option<u32> {
        let mixed = self.mixed.as_ref().filter(|mixed| mixed.has_grouped_manual_pattern(configured_filament_id_1based))?;
        let innermost_perimeter_index = (region_config(region).int("wall_loops") - 1).max(0);
        let filament = mixed.mixed_mgr.resolve_perimeter(
            configured_filament_id_1based,
            mixed.num_physical,
            self.layer_index,
            innermost_perimeter_index,
            self.print_z as f32,
            self.layer_height as f32,
            false,
        );
        (filament != 0).then_some(filament)
    }

    /// Return a zero based extruder from the region, or extruder_override if overriden.
    fn region_filament_1based(&self, region: &PrintRegion, key: &str) -> u32 {
        if self.extruder_override == 0 {
            region_config(region).int(key) as u32
        } else {
            self.extruder_override
        }
    }

    fn region_infill_filament(&self, region: &PrintRegion, key: &str) -> u32 {
        let id = self.region_filament_1based(region, key);
        let grouped = self.grouped_manual_pattern_infill_filament_1based(region, id);
        grouped.unwrap_or_else(|| self.resolve_mixed_1based(id)).wrapping_sub(1)
    }

    /// The filament that the settings give to the walls of the region, which may be a mixed one.
    pub fn wall_filament_1based(&self, region: &PrintRegion) -> u32 {
        self.region_filament_1based(region, "wall_filament")
    }

    /// ToolOrdering.cpp:294-299
    pub fn wall_filament(&self, region: &PrintRegion) -> u32 {
        self.resolve_mixed_1based(self.wall_filament_1based(region)).wrapping_sub(1)
    }

    /// ToolOrdering.cpp:301-307
    pub fn sparse_infill_filament(&self, region: &PrintRegion) -> u32 {
        self.region_infill_filament(region, "sparse_infill_filament")
    }

    /// ToolOrdering.cpp:309-315
    pub fn solid_infill_filament(&self, region: &PrintRegion) -> u32 {
        self.region_infill_filament(region, "solid_infill_filament")
    }

    /// ToolOrdering.cpp:102-107 `infill_filament_id_1based` and GCode.cpp:5565-5577 `configured_extruder_id`
    pub fn infill_filament(&self, extrusions: &ExtrusionEntityCollection, region: &PrintRegion) -> u32 {
        let role = front_role(extrusions);
        if internal_solid_infill_uses_sparse_filament(region, role) {
            self.sparse_infill_filament(region)
        } else if is_solid_infill(role) {
            self.solid_infill_filament(region)
        } else {
            self.sparse_infill_filament(region)
        }
    }

    /// ToolOrdering.cpp:317-330. Returns a zero based extruder this eec should be printed with, according to PrintRegion
    /// config or extruder_override if overriden.
    fn extruder(&self, extrusions: &ExtrusionEntityCollection, region: &PrintRegion) -> u32 {
        if extrusions.entities.iter().any(|ee| is_infill(entity_role(ee))) {
            self.infill_filament(extrusions, region)
        } else {
            self.wall_filament(region)
        }
    }

    /// ToolOrdering.cpp:1494-1510. Decides whether this entity could be overridden
    fn is_overriddable(&self, eec: &ExtrusionEntityCollection, print_config: &DynamicPrintConfig, object: &DynamicPrintConfig, region: &PrintRegion) -> bool {
        if self.has_local_z_subdivision {
            return false;
        }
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

    /// ToolOrdering.cpp:1513-1532
    fn is_support_overriddable(&self, role: ExtrusionRole, object: &DynamicPrintConfig) -> bool {
        if self.has_local_z_subdivision || !object.boolean("flush_into_support") {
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

    /// ToolOrdering.cpp:1473-1481. Finds first non-soluble extruder on the layer
    fn first_nonsoluble_extruder_on_layer(&self, print_config: &DynamicPrintConfig) -> i32 {
        self.extruders.iter().copied().find(|&id| is_nonsoluble(print_config, id)).map_or(-1, |id| id as i32)
    }

    /// ToolOrdering.cpp:1484-1492. Finds last non-soluble extruder on the layer
    fn last_nonsoluble_extruder_on_layer(&self, print_config: &DynamicPrintConfig) -> i32 {
        self.extruders.iter().rev().copied().find(|&id| is_nonsoluble(print_config, id)).map_or(-1, |id| id as i32)
    }

    /// ToolOrdering.cpp:1534-1673 `WipingExtrusions::mark_wiping_extrusions`.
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
                                if !self.is_extruder_order(self.wall_filament(region), new_extruder) {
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

    /// ToolOrdering.cpp:1677-1738 `WipingExtrusions::ensure_perimeters_infills_order`.
    /// Called after all toolchanges on a layer were mark_infill_overridden. There might still be overridable entities,
    /// that were not actually overridden. If they are part of a dedicated object, printing them with the extruder
    /// they were initially assigned to might mean violating the perimeter-infill order. We will therefore go through
    /// them again and make sure we override it.
    pub fn ensure_perimeters_infills_order(&mut self, print: &Print<'_>) {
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
                        if !self.is_overriddable(fill, config, object_options, region) || self.wiping_extrusions.is_entity_overridden(print.entity_place(fill), object_idx, copy) {
                            continue;
                        }

                        // This infill could have been overridden but was not - unless we do something, it could be
                        // printed before its perimeter, or not be printed at all (in case its original extruder has
                        // not been added to LayerTools
                        // Either way, we will now force-override it with something suitable:
                        // FIDELITY-NOTE: the closing bracket of `is_extruder_order()` is behind the check of the sparse
                        // infill's filament in the C++ (ToolOrdering.cpp:1720-1721), so the second extruder is the truth
                        // value of "the last extruder is not extruder 0, or the infill's extruder is not on the layer".
                        let last_or_missing = last_nonsoluble_extruder != 0 || !self.has_extruder(self.sparse_infill_filament(region));
                        if is_infill_first || self.is_extruder_order(self.wall_filament(region), u32::from(last_or_missing)) {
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

pub fn is_nonsoluble(print_config: &DynamicPrintConfig, extruder_id: u32) -> bool {
    !print_config.bool_at("filament_soluble", extruder_id as usize) && !print_config.bool_at("filament_is_support", extruder_id as usize)
}

/// `ExtrusionEntity::total_volume()`
pub fn entity_total_volume(entity: &ExtrusionEntityType) -> f64 {
    match entity {
        ExtrusionEntityType::Path(path) => path.total_volume(),
        ExtrusionEntityType::MultiPath(multipath) => multipath.total_volume(),
        ExtrusionEntityType::Loop(extrusion_loop) => extrusion_loop.total_volume(),
        ExtrusionEntityType::Collection(collection) => collection.total_volume(),
    }
}

/// ToolOrdering.cpp:152-221 `solve_extruder_order` and 223-260 `get_extruders_order`: the shortest hamilton path
fn get_extruders_order(wipe_volumes: &[Vec<f32>], mut all_extruders: Vec<u32>, start_extruder_id: Option<u32>) -> Vec<u32> {
    if all_extruders.iter().any(|&id| id as usize >= wipe_volumes.len()) {
        return all_extruders;
    }

    let mut add_start_extruder_flag = false;
    let start_extruder_id = match start_extruder_id {
        Some(start) => {
            match all_extruders.iter().position(|&id| id == start) {
                None => {
                    all_extruders.insert(0, start);
                    add_start_extruder_flag = true;
                }
                Some(position) => all_extruders.swap(0, position),
            }
            start
        }
        None => all_extruders[0],
    };

    // FIDELITY-NOTE: the start can be a mixed filament, the one the layer below was left with (raft layers have the filament of
    // the object's walls). The C++ checks the layer's own filaments only and reads past the end of the volumes for it. What
    // it finds there is small or the same for all, so that no filament is preferred.
    let wipe_volume = |from: u32, to: u32| wipe_volumes.get(from as usize).and_then(|volumes| volumes.get(to as usize)).copied().unwrap_or(0.);

    let count = all_extruders.len();
    let iterations = 1_usize << count;
    let final_state = iterations - 1;
    let mut cache = vec![vec![0x7fffffff_u32 as f32; count]; iterations];
    let mut prev = vec![vec![-1_i32; count]; iterations];
    cache[1][0] = 0.0;
    for state in (1..iterations).step_by(2) {
        for target in (0..count).filter(|target| state >> target & 1 == 1) {
            for mid_point in (0..count).filter(|mid_point| state >> mid_point & 1 == 1) {
                let tmp = cache[state - (1 << target)][mid_point] + wipe_volume(all_extruders[mid_point], all_extruders[target]);
                if cache[state][target] > tmp {
                    cache[state][target] = tmp;
                    prev[state][target] = mid_point as i32;
                }
            }
        }
    }

    // get res
    let mut cost = f32::MAX;
    let mut final_dst = 0;
    for dst in 0..count {
        if all_extruders[dst] != start_extruder_id && cost > cache[final_state][dst] {
            cost = cache[final_state][dst];
            final_dst = dst;
        }
    }

    let mut path = Vec::with_capacity(count);
    let mut curr_state = final_state;
    let mut curr_point = final_dst as i32;
    while curr_point != -1 {
        path.push(all_extruders[curr_point as usize]);
        let mid_point = prev[curr_state][curr_point as usize];
        curr_state -= 1 << curr_point;
        curr_point = mid_point;
    }

    if add_start_extruder_flag {
        path.pop();
    }

    path.reverse();
    path
}

/// ToolOrdering.cpp:332-344
fn calc_max_layer_height(config: &DynamicPrintConfig, max_object_layer_height: f64) -> f64 {
    let mut max_layer_height = f64::MAX;
    let max_heights = config.floats("max_layer_height");
    for (i, &nozzle_diameter) in config.floats("nozzle_diameter").iter().enumerate() {
        // The C++ reads past the end of a list shorter than the nozzles, where the 16 bytes of a one-entry list hold a zero.
        let max_height = max_heights.get(i).copied().unwrap_or(0.0);
        let mlh = if max_height == 0.0 { 0.75 * nozzle_diameter } else { max_height };
        max_layer_height = max_layer_height.min(mlh);
    }
    // The Prusa3D Fast (0.35mm layer height) print profile sets a higher layer height than what is normally allowed
    // by the nozzle. This is a hack and it works by increasing extrusion width. See GH #3919.
    max_layer_height.max(max_object_layer_height)
}

/// ToolOrdering.cpp:533-549
pub fn apply_first_layer_order(config: &DynamicPrintConfig, tool_order: &mut Vec<u32>) {
    let print_sequence_1st = config.ints("first_layer_print_sequence");
    if print_sequence_1st.len() < tool_order.len() {
        return;
    }
    let place = |id: &u32| print_sequence_1st.iter().position(|&listed| listed == *id as i32);
    // An extruder that is not listed is equal to every other one, which is no order: the result is the algorithm's.
    std_sort(tool_order, |lh, rh| matches!((place(lh), place(rh)), (Some(lh), Some(rh)) if lh < rh));
}

/// `offset_ex(expoly, -0.2 * scale_(line_width)).empty()`
fn vanishes(expoly: &ExPolygon, line_width: f64) -> bool {
    let delta = (-0.2 * (line_width / scaling_factor())) as f32 as f64;
    offset_ex_expolygon_clib(expoly, delta, OffsetJoinType::Miter, 3.0).is_empty()
}

/// Brings the extruder that printed last to the front.
pub fn move_to_front(extruders: &mut [u32], last_extruder_id: u32) {
    if let Some(i) = extruders.iter().skip(1).position(|&id| id == last_extruder_id) {
        extruders[..=i + 1].rotate_right(1);
    }
}

/// ToolOrdering.hpp:177-281 `class ToolOrdering`
#[derive(Clone)]
pub struct ToolOrdering {
    pub m_layer_tools: Vec<LayerTools>,
    /// First printing extruder, including the multi-material priming sequence.
    m_first_printing_extruder: u32,
    /// Final printing extruder.
    m_last_printing_extruder: u32,
    /// All extruders, which extrude some material over m_layer_tools.
    m_all_printing_extruders: Vec<u32>,
    m_tool_order_cache: HashMap<u128, Vec<u32>>,
    /// `m_mixed_mgr` and the settings beside it
    mixed: Option<Arc<MixedFilaments>>,
    /// `PrintObject::object_first_layer_wall_extruders` of each object collected, by its index: the 1-based filaments of the
    /// walls on its first layer.
    object_first_layer_wall_extruders: HashMap<usize, Vec<u32>>,
}

impl Default for ToolOrdering {
    fn default() -> Self {
        ToolOrdering {
            m_layer_tools: Vec::new(),
            m_first_printing_extruder: NO_EXTRUDER,
            m_last_printing_extruder: NO_EXTRUDER,
            m_all_printing_extruders: Vec::new(),
            m_tool_order_cache: HashMap::new(),
            mixed: None,
            object_first_layer_wall_extruders: HashMap::new(),
        }
    }
}

impl ToolOrdering {
    /// ToolOrdering.cpp:346-396. For the use case when each object is printed separately
    /// (print->config().print_sequence == PrintSequence::ByObject is true).
    pub fn new_for_object(print: &Print<'_>, object_idx: usize, first_extruder: u32, prime_multi_material: bool) -> Self {
        let mut this = Self::default();
        let object = &print.objects()[object_idx];
        this.mixed = Some(Arc::new(MixedFilaments::new(print, object_config(object).float("layer_height"))));
        if object.layers.is_empty() {
            return this;
        }

        // Initialize the print layers for just a single object.
        let zs = object.layers.iter().chain(&object.support_layers).map(|layer| layer.print_z).collect();
        this.initialize_layers(zs);
        let max_layer_height = calc_max_layer_height(print.config(), object_config(object).float("layer_height"));

        this.collect_local_z_layers(object);

        // Collect extruders reuqired to print the layers.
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
        this.reorder(print, first_layer_tool_order, first_extruder);

        this.fill_wipe_tower_partitions(print.config(), object.layers[0].print_z - object.layers[0].height, max_layer_height);

        this.collect_extruder_statistics(prime_multi_material);

        this.mark_skirt_layers(max_layer_height);
        this
    }

    /// ToolOrdering.cpp:416-504. For the use case when all objects are printed at once.
    /// (print->config().print_sequence == PrintSequence::ByObject is false).
    pub fn new(print: &Print<'_>, first_extruder: u32, prime_multi_material: bool) -> Self {
        let mut this = Self::default();
        let config = print.config();
        this.mixed = Some(Arc::new(MixedFilaments::new(print, print.full_print_config().float("layer_height"))));

        // Initialize the print layers for all objects and all layers.
        let mut object_bottom_z = 0.0;
        let mut max_layer_height = 0.0;
        {
            let mut zs: Vec<f64> = Vec::new();
            for object in print.objects() {
                zs.extend(object.layers.iter().chain(&object.support_layers).map(|layer| layer.print_z));

                // Find first object layer that is not empty and save its print_z
                if let Some(layer) = object.layers.iter().find(|layer| layer.has_extrusions()) {
                    object_bottom_z = layer.print_z - layer.height;
                }

                max_layer_height = cpp_max(max_layer_height, object_config(object).float("layer_height"));
            }
            this.initialize_layers(zs);
        }
        let max_layer_height = calc_max_layer_height(config, max_layer_height);

        // Use the extruder switches from Model::custom_gcode_per_print_z to override the extruder to print the object.
        // Do it only if all the objects were configured to be printed with a single extruder.
        let mut per_layer_extruder_switches = Vec::new();

        // BBS
        let num_physical = config.floats("filament_diameter").len();
        if num_physical > 1 && print.object_extruders().len() == 1 {
            // the current Print's configuration is CustomGCode::MultiAsSingle
            // BBS: replace model custom gcode with current plate custom gcode
            let custom_gcodes = print.model().get_curr_plate_custom_gcodes();
            if custom_gcodes.mode == Mode::MultiAsSingle {
                // Printing a single extruder platter on a printer with more than 1 extruder (or single-extruder multi-material).
                // There may be custom per-layer tool changes available at the model.
                per_layer_extruder_switches = custom_tool_changes(&custom_gcodes, print.mixed_filament_manager().total_filaments(num_physical));
            }
        }

        // Mark every object's Local-Z layers before considering any purge overrides.
        for object in print.objects() {
            this.collect_local_z_layers(object);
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
        this.reorder(print, first_layer_tool_order, first_extruder);

        this.fill_wipe_tower_partitions(config, object_bottom_z, max_layer_height);

        if this.insert_wipe_tower_extruder(config) {
            // Now convert the 0-based list to 1-based again, because that is what reorder_extruder expects.
            for lt in &mut this.m_layer_tools {
                for extruder in &mut lt.extruders {
                    *extruder += 1;
                }
            }
            this.reorder_extruders(print, first_extruder);
            this.fill_wipe_tower_partitions(config, object_bottom_z, max_layer_height);
        }

        this.collect_extruder_statistics(prime_multi_material);

        this.mark_skirt_layers(max_layer_height);
        this
    }

    pub fn clear(&mut self) {
        self.m_layer_tools.clear();
        self.m_tool_order_cache.clear();
    }

    /// Not in the C++: a print whose support has filament `0 - 1` is refused before anything is made for each filament up to
    /// that number, 4,294,967,295. A layer keeps the order of its filaments when one of its mixed filaments has a pattern for
    /// each wall. The support that takes any filament (0) is only taken out at the start of the list, so it stays where the
    /// support comes after the walls (ToolOrdering.cpp `reorder_extruders`). The C++ writes 4 GB past the table
    /// `is_extruder_used` (GCode.cpp) then, or crashes before, where it reads the purge volumes for the number.
    pub fn refuse_support_without_filament(&self) -> Result<(), String> {
        if self.all_extruders().contains(&u32::MAX) {
            return Err("A layer has a mixed filament with a pattern for each wall and a support that prints with any filament, and no filament \
                        is left for the support. Set support_filament and support_interface_filament to the number of a filament."
                .to_string());
        }
        Ok(())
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

    pub fn empty(&self) -> bool {
        self.m_layer_tools.is_empty()
    }

    pub fn has_wipe_tower(&self) -> bool {
        self.m_first_printing_extruder != NO_EXTRUDER && self.m_layer_tools.first().is_some_and(|lt| lt.has_wipe_tower)
    }

    /// ToolOrdering.cpp:382-389, 482-487
    fn reorder(&mut self, print: &Print<'_>, first_layer_tool_order: Vec<u32>, first_extruder: u32) {
        if first_layer_tool_order.is_empty() {
            self.reorder_extruders(print, first_extruder);
        } else {
            self.reorder_extruders_by_first_layer(print, &first_layer_tool_order);
        }
    }

    /// ToolOrdering.cpp:398-414
    fn insert_wipe_tower_extruder(&mut self, config: &DynamicPrintConfig) -> bool {
        if !config.boolean("enable_prime_tower") {
            return false;
        }
        // In case that wipe_tower_extruder is set to non-zero, we must make sure that the extruder will be in the list.
        let mut changed = false;
        let wipe_tower_filament = config.int("wipe_tower_filament");
        if wipe_tower_filament != 0 {
            for lt in self.m_layer_tools.iter_mut().filter(|lt| lt.wipe_tower_partitions > 0) {
                lt.extruders.push((wipe_tower_filament - 1) as u32);
                sort_remove_duplicates(&mut lt.extruders);
                changed = true;
            }
        }
        changed
    }

    /// ToolOrdering.cpp:680-693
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

    /// ToolOrdering.cpp:695-714
    fn collect_local_z_layers(&mut self, object: &PrintObject) {
        for layer in &object.layers {
            if !LocalZPlan::passes(object, layer).is_empty() {
                self.tools_for_layer_mut(layer.print_z).has_local_z_subdivision = true;
            }
        }
    }

    /// `PrintObject::object_first_layer_wall_extruders`, empty for an object without any.
    pub fn object_first_layer_wall_extruders(&self, object_idx: usize) -> &[u32] {
        self.object_first_layer_wall_extruders.get(&object_idx).map_or(&[], |extruders| extruders)
    }

    /// ToolOrdering.cpp:717-921. Collect extruders reuqired to print layers.
    fn collect_extruders(&mut self, print: &Print<'_>, object_idx: usize, per_layer_extruder_switches: &[(f64, u32)]) {
        let object = &print.objects()[object_idx];
        let object_options = object_config(object);
        let config = print.config();
        let mixed = self.mixed.clone();
        let resolve_mixed = |filament_id: u32, layer_index: i32, print_z: f64, height: f64| {
            mixed.as_ref().map_or(filament_id, |mixed| mixed.resolve(filament_id, layer_index, print_z as f32, height as f32, true))
        };
        for layer_tools in &mut self.m_layer_tools {
            layer_tools.mixed = mixed.clone();
            // Set per-object context for the duration of this collect_extruders call.
            layer_tools.of_object = true;
        }

        // Extruder overrides are ordered by print_z.
        let mut switches = per_layer_extruder_switches.iter().peekable();
        let mut extruder_override = 0;

        // BBS: collect first layer extruders of an object's wall, which will be used by brim generator
        let mut first_layer_extruders: Vec<u32> = Vec::new();

        // Collect the object extruders.
        for (layer_count, layer) in object.layers.iter().enumerate() {
            let layer_tools_idx = self.tools_index_for_layer(layer.print_z);
            let layer_tools = &mut self.m_layer_tools[layer_tools_idx];
            // Store the sequential layer index and mixed-filament context for resolution.
            layer_tools.layer_index = layer_count as i32;
            layer_tools.object_layer_count = object.layers.len() as i32;
            layer_tools.layer_height = layer.height;

            // Override extruder with the next
            while let Some((_, extruder)) = switches.next_if(|(print_z, _)| *print_z < layer.print_z + EPSILON) {
                extruder_override = *extruder;
            }

            // Store the current extruder override (set to zero if no overriden), so that layer_tools.wiping_extrusions().is_overridable_and_mark() will use it.
            layer_tools.extruder_override = extruder_override;

            // What extruders are required to print this object layer?
            for layerm in layer.regions() {
                let region = layerm.region();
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
                        let configured_wall = if extruder_override == 0 { region_config(region).int("wall_filament") as u32 } else { extruder_override };
                        let mut ordered = Vec::new();
                        if let Some(mixed) = mixed.as_ref().filter(|mixed| mixed.has_grouped_manual_pattern(configured_wall)) {
                            ordered = mixed.mixed_mgr.ordered_perimeter_extruders(
                                configured_wall,
                                mixed.num_physical,
                                layer_count as i32,
                                layer.print_z as f32,
                                layer.height as f32,
                                false,
                            );
                            if ordered.len() >= 2 {
                                layer_tools.preserve_extruder_order = true;
                            }
                        }
                        if ordered.is_empty() {
                            ordered.push(resolve_mixed(configured_wall, layer_count as i32, layer.print_z, layer.height));
                        }
                        if layer_count == 0 {
                            first_layer_extruders.extend(&ordered);
                        }
                        layer_tools.extruders.append(&mut ordered);
                    }

                    layer_tools.has_object = true;
                }

                let mut has_sparse_infill = false;
                let mut has_solid_infill = false;
                let mut something_nonoverriddable = false;
                for fill in collections(&layerm.fills) {
                    // fill represents infill extrusions of a single island.
                    let role = front_role(fill);
                    if internal_solid_infill_uses_sparse_filament(region, role) {
                        has_sparse_infill = true;
                    } else if is_solid_infill(role) {
                        has_solid_infill = true;
                    } else if role != ExtrusionRole::None {
                        has_sparse_infill = true;
                    }

                    if !layer_tools.is_overriddable_and_mark(fill, config, object_options, region) {
                        something_nonoverriddable = true;
                    }
                }

                if something_nonoverriddable {
                    if extruder_override == 0 {
                        if has_solid_infill {
                            layer_tools.extruders.push(layer_tools.solid_infill_filament(region).wrapping_add(1));
                        }
                        if has_sparse_infill {
                            layer_tools.extruders.push(layer_tools.sparse_infill_filament(region).wrapping_add(1));
                        }
                    } else if has_solid_infill || has_sparse_infill {
                        layer_tools.extruders.push(resolve_mixed(extruder_override, layer_count as i32, layer.print_z, layer.height));
                    }
                }
                if has_solid_infill || has_sparse_infill {
                    layer_tools.has_object = true;
                }
            }
        }

        // Collect the support extruders.
        for support_layer in &object.support_layers {
            let layer_tools_idx = self.tools_index_for_layer(support_layer.print_z);
            let layer_tools = &mut self.m_layer_tools[layer_tools_idx];
            layer_tools.layer_height = support_layer.height;
            let role = support_layer.support_fills.as_ref().map_or(ExtrusionRole::None, |fills| fills.role());
            let has_support = matches!(role, ExtrusionRole::Mixed | ExtrusionRole::SupportMaterial | ExtrusionRole::SupportTransition);
            let has_interface = matches!(role, ExtrusionRole::Mixed | ExtrusionRole::SupportMaterialInterface);
            let support_filament =
                |key: &str| resolve_mixed(object_options.int(key) as u32, layer_tools.layer_index, support_layer.print_z, support_layer.height);
            let extruder_support = support_filament("support_filament");
            let extruder_interface = support_filament("support_interface_filament");

            if has_support && extruder_support == 0 && extruder_interface != 0 {
                let interface_not_for_body = object_options.boolean("support_interface_not_for_body");
                let has_reusable_layer_extruder = layer_tools.extruders.iter().any(|&extruder_id| {
                    extruder_id != 0
                        && !(interface_not_for_body && extruder_id == extruder_interface)
                        && !config.bool_at("filament_soluble", extruder_id as usize - 1)
                });
                if !has_reusable_layer_extruder {
                    let current_extruder = if interface_not_for_body { extruder_interface as i32 - 1 } else { -1 };
                    let next = next_extruder_by_flush(config, extruder_interface as usize - 1, current_extruder, &print.extruders(false));
                    layer_tools.extruders.push((next + 1) as u32);
                }
            }
            if has_support {
                layer_tools.extruders.push(extruder_support);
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

        sort_remove_duplicates(&mut first_layer_extruders);
        self.object_first_layer_wall_extruders.insert(object_idx, first_layer_extruders);

        for layer in &mut self.m_layer_tools {
            if layer.preserve_extruder_order {
                remove_duplicates_preserve_order(&mut layer.extruders);
            } else {
                sort_remove_duplicates(&mut layer.extruders);
            }

            // make sure that there are some tools for each object layer (e.g. tall wiping object will result in empty extruders vector)
            if layer.extruders.is_empty() && layer.has_object {
                layer.extruders.push(0); // 0="dontcare" extruder - it will be taken care of in reorder_extruders
            }

            // Reset per-object context now that this object's collection is done.
            layer.of_object = false;
        }
    }

    /// ToolOrdering.cpp:923-997. Reorder extruders to minimize layer changes.
    fn reorder_extruders(&mut self, print: &Print<'_>, mut last_extruder_id: u32) {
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
            // 1 based index
            last_extruder_id += 1;
        }

        let config = print.config();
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
                if lt.preserve_extruder_order {
                    last_extruder_id = lt.extruders[lt.extruders.len() - 1];
                    continue;
                }
                // Reorder the extruders to start with the last one.
                move_to_front(&mut lt.extruders, last_extruder_id);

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

        // reorder the extruders for minimum flush volume
        self.reorder_extruders_for_minimum_flush_volume(print);
    }

    /// Reindex the extruders, so they are zero based, not 1 based.
    fn reindex_extruders(&mut self) {
        for lt in &mut self.m_layer_tools {
            for extruder_id in &mut lt.extruders {
                *extruder_id -= 1;
            }
        }
    }

    /// ToolOrdering.cpp:999-1074 `reorder_extruders(std::vector<unsigned int> tool_order_layer0)`
    fn reorder_extruders_by_first_layer(&mut self, print: &Print<'_>, tool_order_layer0: &[u32]) {
        if self.m_layer_tools.is_empty() || tool_order_layer0.is_empty() {
            return;
        }

        // Reorder the extruders of first layer
        if !self.m_layer_tools[0].preserve_extruder_order {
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
                if lt.preserve_extruder_order {
                    last_extruder_id = lt.extruders[lt.extruders.len() - 1];
                    continue;
                }
                // Reorder the extruders to start with the last one.
                move_to_front(&mut lt.extruders, last_extruder_id);
            }
            last_extruder_id = lt.extruders[lt.extruders.len() - 1];
        }

        self.reindex_extruders();

        // reorder the extruders for minimum flush volume
        self.reorder_extruders_for_minimum_flush_volume(print);
    }

    /// ToolOrdering.cpp:1076-1173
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

        // FIXME this is a hack to get the ball rolling.
        let smooth_timelapse = config.int("timelapse_type") == TL_SMOOTH;
        for lt in tools.iter_mut() {
            lt.has_wipe_tower = (lt.has_object && (smooth_timelapse || lt.wipe_tower_partitions > 0)) || lt.print_z < object_bottom_z + EPSILON;
        }

        // Test for a raft, insert additional wipe tower layer to fill in the raft separation gap.
        let last_raft_layer = (0..tools.len() - 1).find(|&i| tools[i].print_z < object_bottom_z + EPSILON && tools[i + 1].print_z >= object_bottom_z + EPSILON);
        if let Some(i) = last_raft_layer {
            // lt is the last raft layer. Find the 1st object layer.
            if let Some(j) = (i + 1..tools.len()).find(|&j| tools[j].has_wipe_tower) {
                let (print_z, object_print_z) = (tools[i].print_z, tools[j].print_z);
                let gap = object_print_z - print_z;
                if gap > max_layer_height + EPSILON {
                    // Insert one additional wipe tower layer between lh.print_z and lt_object.print_z.
                    let mut lt_new = LayerTools::new(0.5 * (print_z + object_print_z));
                    // Find the 1st layer above lt_new.
                    if let Some(j) = (i + 1..tools.len()).find(|&j| tools[j].print_z >= lt_new.print_z - EPSILON) {
                        if (tools[j].print_z - lt_new.print_z).abs() < EPSILON {
                            tools[j].has_wipe_tower = true;
                        } else if let Some(&front) = tools[j].extruders.first() {
                            // The layer right above the inserted one may carry no extruders, e.g. when
                            // support generation was toggled off after a slice that had it enabled: the
                            // layer plan for the raft gap then contains no extrusions for some layers.
                            lt_new.has_wipe_tower = true;
                            lt_new.extruders.push(front);
                            lt_new.wipe_tower_partitions = tools[j].wipe_tower_partitions;
                            tools.insert(j, lt_new);
                        }
                    }
                }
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
                    tools[j].has_wipe_tower = true;
                    last_wipe_tower_print_z = tools[j].print_z;
                }
                j += 1;
            }
        }

        // Calculate the wipe_tower_layer_height values.
        let mut wipe_tower_print_z_last = 0.0;
        for lt in tools.iter_mut().filter(|lt| lt.has_wipe_tower) {
            lt.wipe_tower_layer_height = lt.print_z - wipe_tower_print_z_last;
            wipe_tower_print_z_last = lt.print_z;
        }
    }

    /// ToolOrdering.cpp:1175-1207
    fn collect_extruder_statistics(&mut self, prime_multi_material: bool) {
        self.m_first_printing_extruder = self.m_layer_tools.iter().find_map(|lt| lt.extruders.first()).copied().unwrap_or(NO_EXTRUDER);
        self.m_last_printing_extruder = self.m_layer_tools.iter().rev().find_map(|lt| lt.extruders.last()).copied().unwrap_or(NO_EXTRUDER);

        self.m_all_printing_extruders = self.m_layer_tools.iter().flat_map(|lt| lt.extruders.iter().copied()).collect();
        sort_remove_duplicates(&mut self.m_all_printing_extruders);

        if prime_multi_material && !self.m_all_printing_extruders.is_empty() {
            // Reorder m_all_printing_extruders in the sequence they will be primed, the last one will be m_first_printing_extruder.
            // Then set m_first_printing_extruder to the 1st extruder primed.
            let first = self.m_first_printing_extruder;
            self.m_all_printing_extruders.retain(|&id| id != first);
            self.m_all_printing_extruders.push(first);
            self.m_first_printing_extruder = self.m_all_printing_extruders[0];
        }
    }

    /// ToolOrdering.cpp:1209-1314
    fn reorder_extruders_for_minimum_flush_volume(&mut self, print: &Print<'_>) {
        let print_config = print.config();
        if self.m_layer_tools.is_empty() {
            return;
        }

        // Get wiping matrix to get number of extruders and convert vector<double> to vector<float>:
        let flush_matrix = print_config.floats("flush_volumes_matrix");
        let number_of_extruders = ((flush_matrix.len() as f64).sqrt() + EPSILON) as usize;
        // Extract purging volumes for each extruder pair:
        let wipe_volumes: Vec<Vec<f32>> =
            if (print_config.boolean("purge_in_prime_tower") && print_config.boolean("single_extruder_multi_material")) || print.is_bbl_printer() {
                flush_volumes(print_config)
            } else {
                // populate wipe_volumes with prime_volume
                vec![vec![print_config.float("prime_volume") as f32; number_of_extruders]; number_of_extruders]
            };

        // high 16 bit define initial extruder ,others define extruder set
        let extruders_to_hash_key = |extruders: &[u32], initial_extruder_id: Option<u32>| -> u128 {
            let initial = initial_extruder_id.map_or(0, |id| 1_u128 << (16 + id));
            extruders.iter().fold(initial, |key, id| key | 1_u128 << id)
        };

        let other_layers_seqs =
            get_other_layers_print_sequence(print_config.int("other_layers_print_sequence_nums"), print_config.ints("other_layers_print_sequence"));

        // other_layers_seq: the layer_idx and extruder_idx are base on 1
        let get_custom_seq =
            |layer_idx: i32| other_layers_seqs.iter().rev().find(|((first, last), _)| layer_idx + 1 >= *first && layer_idx + 1 <= *last).map(|(_, seq)| seq);

        let mut current_extruder_id = None;
        for (i, lt) in self.m_layer_tools.iter_mut().enumerate() {
            if lt.extruders.is_empty() {
                continue;
            }
            if lt.preserve_extruder_order {
                current_extruder_id = lt.extruders.last().copied();
                continue;
            }

            if let Some(custom_extruder_seq) = get_custom_seq(i as i32).filter(|seq| !seq.is_empty()) {
                lt.extruders = custom_extruder_seq.iter().map(|&extruder| (extruder as u32).wrapping_sub(1)).filter(|id| lt.extruders.contains(id)).collect();
                current_extruder_id = lt.extruders.last().copied();
                continue;
            }

            // The algorithm complexity is O(n2*2^n)
            if i != 0 {
                let hash_key = extruders_to_hash_key(&lt.extruders, current_extruder_id);
                let order = self
                    .m_tool_order_cache
                    .entry(hash_key)
                    .or_insert_with(|| get_extruders_order(&wipe_volumes, lt.extruders.clone(), current_extruder_id));
                lt.extruders = order.clone();
            }
            current_extruder_id = lt.extruders.last().copied();
        }
    }

    /// ToolOrdering.cpp:1316-1356. Layers are marked for infinite skirt aka draft shield. Not all the layers have to be printed.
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

    /// ToolOrdering.cpp:1358-1426. Assign a pointer to a custom G-code to the respective ToolOrdering::LayerTools.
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

    /// ToolOrdering.cpp:1428-1442. Find LayerTools with the closest print_z.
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

/// `config.get_abs_value("line_width", nozzle_diameter)`
pub fn abs_line_width(value: f64, percent: bool, nozzle_diameter: f64) -> f64 {
    if percent {
        nozzle_diameter * value / 100.0
    } else {
        value
    }
}

/// `cast<float>(flush_volumes_matrix.values)` cut into its rows.
pub fn flush_volumes(config: &DynamicPrintConfig) -> Vec<Vec<f32>> {
    let flush_matrix: Vec<f32> = config.floats("flush_volumes_matrix").iter().map(|&v| v as f32).collect();
    let number_of_extruders = ((flush_matrix.len() as f64).sqrt() + EPSILON) as usize;
    (0..number_of_extruders).map(|i| flush_matrix[i * number_of_extruders..(i + 1) * number_of_extruders].to_vec()).collect()
}

/// ToolOrdering.cpp:873-891, the function `get_next_extruder`: the filament that needs the least flushing after `from`.
fn next_extruder_by_flush(config: &DynamicPrintConfig, from: usize, current_extruder: i32, extruders: &[u32]) -> i32 {
    let wipe_volumes = flush_volumes(config);
    let mut next_extruder = current_extruder;
    let mut min_flush = f32::MAX;
    for &extruder_id in extruders {
        if config.bool_at("filament_soluble", extruder_id as usize) || extruder_id as i32 == current_extruder {
            continue;
        }
        if wipe_volumes[from][extruder_id as usize] < min_flush {
            next_extruder = extruder_id as i32;
            min_flush = wipe_volumes[from][extruder_id as usize];
        }
    }
    next_extruder
}

/// ToolOrdering.cpp:551-616 and 618-678 `generate_first_layer_tool_order`, for a print and for one object. They differ in
/// the line width: `target_width` finds the first layer that prints, `line_width` the islands that count.
fn generate_first_layer_tool_order(print: &Print<'_>, objects: &[usize], target_width: f64, line_width: f64) -> Vec<u32> {
    let mut tool_order: Vec<u32> = Vec::new();
    let mut min_areas_per_extruder: BTreeMap<i32, f64> = BTreeMap::new();

    for &object_idx in objects {
        let prints = |layer: &&Layer| layer.regions().iter().any(|layerm| layerm.raw_slices.surfaces.iter().any(|s| !vanishes(&s.expolygon, target_width)));
        let Some(target_layer) = print.objects()[object_idx].layers.iter().find(prints) else { return tool_order };

        for layerm in target_layer.regions() {
            let extruder_id = region_config(layerm.region()).int("wall_filament");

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

#[cfg(test)]
mod tests {
    use super::ToolOrdering;

    /// Without the refusal the start G-code's lists had a value for each of 4,294,967,296 filaments, more than 32 GB.
    #[test]
    fn a_support_without_filament_is_refused() {
        let mut ordering = ToolOrdering { m_all_printing_extruders: vec![0, 1], ..ToolOrdering::default() };
        assert_eq!(ordering.refuse_support_without_filament(), Ok(()));
        ordering.m_all_printing_extruders.push(0_u32.wrapping_sub(1));
        assert!(ordering.refuse_support_without_filament().unwrap_err().contains("Set support_filament"));
    }
}
