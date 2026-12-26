//! OrcaSlicer's `Print.cpp`, `Print.hpp` and `PrintBase.cpp` as the G-code export reads them.
//!
//! The objects, layers and toolpaths are the shared `libslic3r::print::Print`'s. [`Print`] is a view of it that has
//! the engine's own configuration classes and answers under the names of the C++.

use crate::extruder::{Extruder, SharedExtrusion};
use crate::flow::new_from_config_width;
use crate::front_end::{
    append_model_object_extruders, append_support_extruders, append_tool_change_extruders, append_wipe_tower_extruder, has_wipe_tower, volume_extruders,
};
use crate::gcode::tool_ordering::ToolOrdering;
use crate::print_apply::print_config_diffs;
use crate::print_config::enums::{BrimType, DraftShield, NozzleVolumeType, SkirtType, WipeTowerType};
use crate::print_config::variants::FILAMENT_OPTIONS_WITH_VARIANT;
use crate::print_config::{
    compute_filament_override_value, get_extruder_nozzle_volume_count, get_index_for_extruder, has_multi_variant_filament, is_bbl_printer,
    nozzle_diameter_for_filament, support_different_extruders,
};
use crate::print_region::collect_object_printing_extruders;
use libslic3r::multi_nozzle_utils::LayeredNozzleGroupResult;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r::bounding_box::{BoundingBox, BoundingBoxf3};
use libslic3r::clipper_utils::{self, OffsetJoinType};
use libslic3r::config::{
    CfgResult, ConfigBase, ConfigEnum, ConfigOption, ConfigOptionEnumsGeneric, ConfigOptionInt, ConfigOptionInts, ConfigOptionResolver, ConfigOptionString,
    ConfigOptionStrings, DynamicConfig,
};
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole};
use libslic3r::extrusion_entity_collection::ExtrusionEntityCollection;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{convex_hull_points, Point, Polygon, Vec2d, Vec3d};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::{sort_remove_duplicates, EPSILON};
use libslic3r::model::{Model, ModelInstance, ModelObject};
use libslic3r::placeholder_parser::PlaceholderParser;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::print_region::PrintRegion;
use libslic3r::libslic3r::scaling_factor;
use std::collections::HashMap;
use std::sync::Arc;

pub mod applied;
mod wipe_tower;
pub use libslic3r_snapmaker::print::EntityPlace;
use libslic3r_snapmaker::print::{entity_places, region_key, region_perimeters};
pub use wipe_tower::{process_wipe_tower, WipeTowerData, WipeTowerStep};

/// `tlSmooth` (PrintConfig.hpp:249-252 `enum TimelapseType`)
pub const TL_SMOOTH: i32 = 1;

/// Print.cpp:4033-4079 `Print::export_gcode`. The output path is the command line's, not a template.
pub fn export_gcode(live: &libslic3r::print::Print, output_path: &std::path::Path) -> libslic3r::Result<()> {
    live.set_status(80, "Generating G-code");
    let model = model_with_convex_hulls(live).map_err(libslic3r::Error::Slicing)?;
    let print = Print::new(live, &model).map_err(libslic3r::Error::Slicing)?;
    // Factory: use BeltGCode for belt printers, plain GCode otherwise.
    if print.config().boolean("belt_printer") {
        return Err(libslic3r::Error::GCode("OrcaSlicer's BeltGCode is not ported yet".to_string()));
    }
    let exported = crate::g_code::GCode::do_export(&print).map_err(libslic3r::Error::GCode)?;
    std::fs::write(output_path, exported.gcode)?;
    let result = &exported.result;
    live.set_export_result(
        result.print_statistics.clone(),
        result.filament_densities.clone(),
        result.warnings.clone(),
        result.timelapse_warning_code,
    );
    Ok(())
}

/// The model of the print. The C++ computes the convex hull of a volume when the volume is made (Model.hpp
/// `ModelVolume(ModelObject*, TriangleMesh&&)`, `calculate_convex_hull()`); the shared loader leaves it out for the model
/// of a live print.
fn model_with_convex_hulls(live: &libslic3r::print::Print) -> Result<Model, String> {
    Ok(with_convex_hulls(live.extruders_model().ok_or("the print has no model")?.clone()))
}

fn with_convex_hulls(mut model: Model) -> Model {
    for volume in model.objects.iter_mut().flat_map(|object| &mut object.volumes) {
        if volume.get_convex_hull_shared_ptr().is_none() {
            volume.calculate_convex_hull();
        }
    }
    model
}

/// Print.hpp `struct PrintInstance`
#[derive(Clone, Copy)]
pub struct PrintInstance<'a> {
    /// Parent PrintObject.
    pub print_object: &'a PrintObject,
    /// The place of the parent in `Print::objects()`.
    pub object_idx: usize,
    /// The place in `PrintObject::instances()`, which is `id` too (GCode::set_object_info).
    pub id: usize,
    /// `unique_id` of GCode::set_object_info.
    pub unique_id: usize,
    /// Source ModelInstance of a ModelObject, for which this print_object was created.
    pub model_object: &'a ModelObject,
    pub model_instance: &'a ModelInstance,
    /// Shift of this instance's center into the world coordinates.
    pub shift: Point,
}

impl PrintInstance<'_> {
    /// Model.hpp:1281-1287 `ModelInstance::get_labeled_id()`: the number the project gives the instance, which the live
    /// object keeps, else the one that the objects of the process are counted with.
    pub fn get_labeled_id(&self) -> usize {
        if self.print_object.label_id > 0 {
            self.print_object.label_id
        } else {
            self.object_idx + libslic3r::print::stl_instance_object_id()
        }
    }

    /// Print.cpp:7186-7188
    pub fn get_bounding_box(&self) -> BoundingBoxf3 {
        self.model_object.instance_bounding_box_of(self.model_instance, false)
    }

    /// Print.cpp:7190-7194
    pub fn get_convex_hull_2d(&self, exclude_object_tolerance: f64) -> Polygon {
        let mut poly = self.model_object.convex_hull_2d(&self.model_instance.get_matrix(false, false, false, false));
        poly.douglas_peucker(exclude_object_tolerance / scaling_factor());
        poly
    }
}

/// Print.hpp:1156-1171 `struct SkirtBrimGroup`. An object of the print stands for one instance, so the `ObjectInstanceID`s are
/// places in `Print::objects()`.
#[derive(Clone, Default)]
pub struct SkirtBrimGroup {
    pub skirt: ExtrusionEntityCollection,
    pub instances: Vec<usize>,
    pub brims: Vec<Brim>,
}

/// `struct SkirtBrimGroup::Brim`
#[derive(Clone, Default)]
pub struct Brim {
    pub brim: ExtrusionEntityCollection,
    pub instances: Vec<usize>,
    pub filament_id: u32,
}

/// Print.hpp `class Print`, what the export reads of it.
pub struct Print<'a> {
    pub live: &'a libslic3r::print::Print,
    model: &'a Model,
    /// `Print::m_config`
    m_config: DynamicPrintConfig,
    /// `PrintBase::m_full_print_config`
    m_full_print_config: DynamicPrintConfig,
    /// `Print::m_ori_full_print_config`
    m_ori_full_print_config: DynamicPrintConfig,
    /// `Print::m_layered_nozzle_group_result`
    m_layered_nozzle_group_result: Option<Arc<LayeredNozzleGroupResult>>,
    /// `Print::m_has_auto_filament_map_result`
    m_has_auto_filament_map_result: bool,
    /// `Print::m_slice_used_filaments` and `Print::m_slice_used_filaments_first_layer` (Print.hpp:1249-1253)
    m_slice_used_filaments: Vec<u32>,
    m_slice_used_filaments_first_layer: Vec<u32>,
    /// `Print::m_filament_self_index` (Print.cpp:5130-5162)
    m_filament_self_index: Vec<i32>,
    /// `Print::m_default_object_config`, `Print::m_default_region_config`
    m_default_object_config: DynamicPrintConfig,
    m_default_region_config: DynamicPrintConfig,
    /// What `Print::apply()` puts over the full configuration in the placeholder parser.
    m_filament_overrides: DynamicPrintConfig,
    instances: Vec<PrintInstance<'a>>,
    /// `LayerRegion::perimeters` of every region of every layer, by the address of the region: a collection for each
    /// island. The shared layer keeps the loops of the islands in one flat list.
    m_perimeters: HashMap<usize, ExtrusionEntityCollection>,
    /// The place of every collection of perimeters and fills, by its address.
    m_entity_places: HashMap<usize, EntityPlace>,
    /// `Print::m_tool_ordering` and `Print::m_wipe_tower_data`
    m_wipe_tower: Arc<WipeTowerStep>,
    /// Ordered collections of extrusion paths to build skirt loops, in print coordinates.
    m_skirt: ExtrusionEntityCollection,
    /// The skirts and brims by the objects they go around.
    m_skirt_brim_groups: Vec<SkirtBrimGroup>,
    /// The brim of each object in print coordinates (`m_brimMap`).
    m_brim_map: Vec<ExtrusionEntityCollection>,
    /// Convex hull of the 1st layer extrusions.
    /// It encompasses the object extrusions, support extrusions, skirt, brim, wipe tower.
    /// It does NOT encompass user extrusions generated by custom G-code, therefore it does NOT encompass the initial
    /// purge line.
    m_first_layer_convex_hull: Polygon,
    m_skirt_convex_hull: Vec<Point>,
}

impl<'a> Print<'a> {
    /// The print whose toolpaths are done, for the export.
    pub fn new(live: &'a libslic3r::print::Print, model: &'a Model) -> Result<Self, String> {
        let mut this = Self::view(live, model)?;
        let step = live.engine_wipe_tower.clone().ok_or("the step psWipeTower of the print is not done")?;
        this.m_wipe_tower = step.downcast::<WipeTowerStep>().map_err(|_| "the prime tower of the print is another engine's")?;
        // What the step `psWipeTower` wrote into the print (`Print::update_filament_maps_to_config`,
        // `Print::set_nozzle_group_result`).
        let step = this.m_wipe_tower.clone();
        if let Some(configs) = &step.configs {
            this.m_config = configs.m_config.clone();
            this.m_full_print_config = configs.m_full_print_config.clone();
            this.m_ori_full_print_config = configs.m_ori_full_print_config.clone();
            this.m_filament_overrides = configs.m_filament_overrides.clone();
            this.m_layered_nozzle_group_result = configs.m_layered_nozzle_group_result.clone();
            this.m_has_auto_filament_map_result = configs.m_has_auto_filament_map_result;
            // Print.cpp:4808
            this.update_filament_self_index_cache();
        }
        this.process_skirt_brim()?;
        Ok(this)
    }

    /// The print before the step `psWipeTower`.
    fn view(live: &'a libslic3r::print::Print, model: &'a Model) -> Result<Self, String> {
        let settings = live.raw_settings.as_ref().ok_or("the print has no settings")?;
        let m_full_print_config = libslic3r::print::full_print_config_from_settings(settings);
        let mut m_config = live.config().engine_options.get().clone();
        let mut m_filament_overrides = DynamicPrintConfig::default();
        // PrintApply.cpp:1529-1541, 1687-1708: `m_config` gets the values that changed, then the filaments' retraction
        // values. A printer with one extruder variant gets no values of another variant (1454-1463), so the full
        // configuration is `m_ori_full_print_config` too (1465).
        let plate_index = usize::try_from(model.curr_plate_index).unwrap_or(0);
        let filament_maps = m_full_print_config.option("filament_map").map(|_| m_full_print_config.ints("filament_map").to_vec()).unwrap_or_default();
        let mut print_diff =
            print_config_diffs(&m_config, &m_full_print_config, &mut m_filament_overrides, plate_index, &filament_maps, None).map_err(|e| e.to_string())?;
        // Orca: filament_map_2 is engine-derived state, never a user input.
        print_diff.retain(|key| key != "filament_map_2");
        m_config.apply_only(&m_full_print_config, &print_diff, true).map_err(|e| e.to_string())?;
        m_config.apply(&m_filament_overrides, true).map_err(|e| e.to_string())?;
        let class = |name: &str| libslic3r::engine_options::EngineOptions::new(name, &m_full_print_config).get().clone();

        // One live PrintObject stands for one instance.
        // FIDELITY-NOTE: the C++ has one PrintObject for all instances of a ModelObject with the same trafo
        // (PrintApply.cpp, print_objects_from_model_object). The names the objects get in the G-code differ then.
        let mut instances = Vec::with_capacity(live.objects().len());
        let placed: Vec<(&ModelObject, &ModelInstance)> = model
            .objects
            .iter()
            .flat_map(|object| object.instances.iter().filter(|instance| instance.is_printable(object)).map(move |instance| (object, instance)))
            .collect();
        for (object_idx, print_object) in live.objects().iter().enumerate() {
            let &(model_object, model_instance) = placed.get(object_idx).ok_or("an object of the print has no instance in the model")?;
            let shift = match print_object.instance_shift {
                Some((x, y)) => Point::new(x, y),
                None => {
                    let (x, y) = print_object.slice_center_offset;
                    Point::new((x / scaling_factor()).round() as i64, (y / scaling_factor()).round() as i64)
                }
            };
            instances.push(PrintInstance { print_object, object_idx, id: 0, unique_id: object_idx, model_object, model_instance, shift });
        }

        let m_perimeters = region_perimeters(live.objects());
        let mut this = Print {
            live,
            model,
            m_default_object_config: class("PrintObjectConfig"),
            m_default_region_config: class("PrintRegionConfig"),
            m_config,
            m_ori_full_print_config: m_full_print_config.clone(),
            m_full_print_config,
            m_layered_nozzle_group_result: None,
            m_has_auto_filament_map_result: false,
            m_slice_used_filaments: Vec::new(),
            m_slice_used_filaments_first_layer: Vec::new(),
            m_filament_self_index: Vec::new(),
            m_filament_overrides,
            instances,
            m_entity_places: entity_places(live.objects(), &m_perimeters),
            m_perimeters,
            m_wipe_tower: Arc::default(),
            m_skirt: ExtrusionEntityCollection::new(),
            m_skirt_brim_groups: Vec::new(),
            m_brim_map: Vec::new(),
            m_first_layer_convex_hull: Polygon::default(),
            m_skirt_convex_hull: Vec::new(),
        };
        // PrintApply.cpp:1709
        this.update_filament_self_index_cache();
        Ok(this)
    }

    pub fn wipe_tower_data(&self) -> &WipeTowerData {
        &self.m_wipe_tower.wipe_tower_data
    }

    pub fn tool_ordering(&self) -> &ToolOrdering {
        &self.m_wipe_tower.tool_ordering
    }

    /// `LayerRegion::perimeters`, a collection for each island.
    pub fn perimeters(&self, layerm: &LayerRegion) -> &ExtrusionEntityCollection {
        &self.m_perimeters[&region_key(layerm)]
    }

    /// The place of a collection of perimeters or fills.
    pub fn entity_place(&self, entity: &ExtrusionEntityCollection) -> EntityPlace {
        self.m_entity_places[&(entity as *const ExtrusionEntityCollection as usize)]
    }

    /// PrintBase.hpp `std::string get_plate_name() const`: the command line names no plate.
    pub fn get_plate_name(&self) -> &str {
        ""
    }

    pub fn config(&self) -> &DynamicPrintConfig {
        &self.m_config
    }

    pub fn full_print_config(&self) -> &DynamicPrintConfig {
        &self.m_full_print_config
    }

    pub fn default_object_config(&self) -> &DynamicPrintConfig {
        &self.m_default_object_config
    }

    pub fn default_region_config(&self) -> &DynamicPrintConfig {
        &self.m_default_region_config
    }

    pub fn model(&self) -> &'a Model {
        self.model
    }

    pub fn objects(&self) -> &'a [PrintObject] {
        self.live.objects()
    }

    /// `PrintObject::instances()` of the object at `object_idx`.
    pub fn instances_of(&self, object_idx: usize) -> &[PrintInstance<'a>] {
        &self.instances[object_idx..=object_idx]
    }

    pub fn instances(&self) -> &[PrintInstance<'a>] {
        &self.instances
    }

    pub fn num_print_regions(&self) -> usize {
        self.live.num_print_regions()
    }

    pub fn get_print_region(&self, idx: usize) -> &PrintRegion {
        self.live.get_print_region(idx)
    }

    pub fn is_bbl_printer(&self) -> bool {
        self.live.is_bbl_printer()
    }

    /// Print.cpp:689-703. Returns 0-based indices of used extruders.
    pub fn object_extruders(&self) -> Vec<u32> {
        let mut extruders: Vec<u32> = Vec::new();

        // Orca: Collect extruders from all regions.
        let has_brim = self.has_brim();
        for idx in 0..self.num_print_regions() {
            collect_object_printing_extruders(&self.m_config, region_config(self.get_print_region(idx)), has_brim, &mut extruders);
        }

        for instance in &self.instances {
            append_model_object_extruders(instance.model_object, &mut extruders);
        }
        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// PrintObject.cpp:3365-3384 `PrintObject::object_extruders()`
    pub fn object_extruders_of(&self, object_idx: usize) -> Vec<u32> {
        let mut extruders: Vec<u32> = Vec::new();
        let has_brim = self.has_brim();
        let mut regions: Vec<&PrintRegion> = Vec::new();
        for layerm in self.objects()[object_idx].layers.iter().flat_map(|layer| layer.regions()) {
            let region = layerm.region();
            if !regions.iter().any(|known| std::ptr::eq(*known, region)) {
                regions.push(region);
            }
        }
        for region in regions {
            collect_object_printing_extruders(&self.m_config, region_config(region), has_brim, &mut extruders);
        }
        for instance in self.instances_of(object_idx) {
            for volume in &instance.model_object.volumes {
                extruders.extend(volume_extruders(volume, instance.model_object).into_iter().map(|extruder| (extruder - 1) as u32));
            }
        }
        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// Print.cpp:730-748. Returns 0-based indices of used extruders.
    pub fn support_material_extruders(&self) -> Vec<u32> {
        let mut extruders: Vec<u32> = Vec::new();
        let mut support_uses_current_extruder = false;
        let num_extruders = self.m_config.floats("filament_diameter").len() as u32;

        for object in self.objects() {
            if object_has_support_material(object) && append_support_extruders(object_config(object), num_extruders, &mut extruders) {
                support_uses_current_extruder = true;
            }
        }

        if support_uses_current_extruder {
            // Add all object extruders to the support extruders as it is not know which one will be used to print supports.
            extruders.extend(self.object_extruders());
        }

        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// Print.cpp:773-783. Returns 0-based indices of used extruders.
    pub fn extruders(&self, conside_custom_gcode: bool) -> Vec<u32> {
        let mut extruders = self.object_extruders();
        extruders.extend(self.support_material_extruders());

        if conside_custom_gcode {
            append_tool_change_extruders(&self.m_config, self.model, &mut extruders);
        }
        append_wipe_tower_extruder(&self.m_config, &mut extruders);
        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// Print.cpp:1077-1094: the objects by the area their overhangs take between `start` and `end`, the layers of each
    /// object in there and the boxes around their overhangs.
    pub fn layers_sorted_for_object(&self, start: f32, end: f32) -> (Vec<usize>, Vec<Vec<&'a Layer>>, Vec<libslic3r::geometry::BoundingBox>) {
        let mut layers_of_objects = Vec::new();
        let mut bounding_box_for_objects = Vec::new();
        for object in self.objects() {
            // PrintObject.cpp:3972-3985 `PrintObject::get_certain_layers`
            let mut temp = libslic3r::geometry::BoundingBox::new();
            let mut out_temp = Vec::new();
            for layer in &object.layers {
                if layer.print_z < start as f64 {
                    continue;
                }
                if layer.print_z > end as f64 + EPSILON {
                    break;
                }
                temp.merge(&layer.loverhangs_bbox);
                out_temp.push(layer);
            }
            bounding_box_for_objects.push(temp);
            layers_of_objects.push(out_temp);
        }
        let mut idx_of_object_sorted: Vec<usize> = (0..layers_of_objects.len()).collect();
        let area = |bb: &libslic3r::geometry::BoundingBox| (bb.max.x - bb.min.x) as f64 * (bb.max.y - bb.min.y) as f64;
        libslic3r::clipper::libcxx_sort(&mut idx_of_object_sorted, |left: &usize, right: &usize| {
            area(&bounding_box_for_objects[*left]) > area(&bounding_box_for_objects[*right])
        });
        (idx_of_object_sorted, layers_of_objects, bounding_box_for_objects)
    }

    /// Print.cpp:833-842
    pub fn has_infinite_skirt(&self) -> bool {
        // Belt printer: no skirt support.
        if self.m_config.boolean("belt_printer") {
            return false;
        }
        // Orca: unclear why (m_config.ooze_prevention && this->extruders().size() > 1) logic is here, removed.
        self.m_config.int("draft_shield") == DraftShield::DsEnabled.to_int() && self.m_config.int("skirt_loops") > 0
    }

    /// Print.cpp:844-850
    pub fn has_skirt(&self) -> bool {
        // Belt printer: no skirt support.
        if self.m_config.boolean("belt_printer") {
            return false;
        }
        self.m_config.int("skirt_height") > 0
    }

    /// Print.cpp:852-855
    pub fn has_brim(&self) -> bool {
        (0..self.objects().len()).any(|idx| self.object_has_brim(idx))
    }

    /// Print.hpp `bool PrintObject::has_brim() const`
    pub fn object_has_brim(&self, object_idx: usize) -> bool {
        let config = object_config(&self.objects()[object_idx]);
        let brim_type = config.int("brim_type");
        ((brim_type != BrimType::BtNoBrim.to_int() && config.float("brim_width") > 0.0)
            || brim_type == BrimType::BtAutoBrim.to_int()
            || (brim_type == BrimType::BtPainted.to_int() && !self.instances[object_idx].model_object.brim_points.is_empty()))
            && config.int("raft_layers") == 0
    }

    /// Print.cpp `bool Print::has_support_material() const`
    pub fn has_support_material(&self) -> bool {
        self.objects().iter().any(object_has_support_material)
    }

    /// Print.cpp:5240-5259
    pub fn has_wipe_tower(&self) -> bool {
        has_wipe_tower(&self.m_config)
    }

    /// Print.cpp:5286-5289
    pub fn enable_timelapse_print(&self) -> bool {
        self.m_config.int("timelapse_type") == TL_SMOOTH
    }

    /// Print.hpp:1353 `WipeTowerType wipe_tower_type() const`
    pub fn wipe_tower_type(&self) -> WipeTowerType {
        if self.is_bbl_printer() {
            WipeTowerType::Type1
        } else {
            WipeTowerType::from_int(self.m_config.int("wipe_tower_type"))
        }
    }

    pub fn wipe_tower_type_is_type1(&self) -> bool {
        self.wipe_tower_type() == WipeTowerType::Type1
    }

    /// Print.cpp:4944-4947
    pub fn get_filament_maps(&self) -> Vec<i32> {
        self.m_config.ints("filament_map").to_vec()
    }

    /// Print.cpp:4949-4952
    pub fn get_filament_nozzle_maps(&self) -> Vec<i32> {
        self.m_config.ints("filament_nozzle_map").to_vec()
    }

    /// Print.cpp:4954-4957
    pub fn get_filament_volume_maps(&self) -> Vec<i32> {
        self.m_config.ints("filament_volume_map").to_vec()
    }

    /// Print.cpp:4959-4962
    pub fn get_filament_map_mode(&self) -> i32 {
        self.m_config.int("filament_map_mode")
    }

    /// Print.cpp:5065-5072
    pub fn get_extruder_id(&self, filament_id: u32) -> usize {
        get_extruder_id(&self.m_config, filament_id)
    }

    /// Print.hpp:1253 `std::vector<unsigned int> get_slice_used_filaments(bool first_layer) const`
    pub fn get_slice_used_filaments(&self, first_layer: bool) -> &[u32] {
        if first_layer {
            &self.m_slice_used_filaments_first_layer
        } else {
            &self.m_slice_used_filaments
        }
    }

    /// Print.hpp:1367 `bool need_check_multi_filaments_compatibility() const`: `m_need_check_multi_filaments_compatibility`
    /// is true (Print.hpp:1596) until a command line's `allow_mix_temp` clears it, which this command line does not take.
    pub fn need_check_multi_filaments_compatibility(&self) -> bool {
        true
    }

    /// Print.cpp:5124-5127 `int Print::get_filament_config_indx(int filament_id, int layer_id, bool use_cache)`.
    /// The caches of the C++ hold what `get_config_index` returns.
    pub fn get_filament_config_indx(&self, filament_id: i32, layer_id: i32) -> i32 {
        // Print.cpp:5171-5204 `Print::get_config_index(..., FilamentIndexMap *index_map)`
        let Some(group_result) = &self.m_layered_nozzle_group_result else {
            // Orca: defensive — when no grouping producer has published a result yet, fall back to the
            // static identity: one filament-variant column per filament.
            return filament_id;
        };
        let Some(nozzle_info) = group_result.get_nozzle_for_filament(filament_id, layer_id) else { return 0 };
        let extruder_type = enum_at(&self.m_config, "extruder_type", nozzle_info.extruder_id as usize);
        crate::print_config::get_config_index_base(
            nozzle_info.volume_type as i32,
            extruder_type,
            filament_id + 1,
            self.m_config.strings("filament_extruder_variant"),
            &self.m_filament_self_index,
        )
    }

    /// Print.cpp:5164-5169 `int Print::get_nozzle_config_index(int filament_id, int layer_id)`
    pub fn get_nozzle_config_index(&self, filament_id: i32, layer_id: i32) -> i32 {
        // Print.cpp:5206-5237 `Print::get_config_index(..., PrintIndexMap &index_map)`
        let Some(group_result) = &self.m_layered_nozzle_group_result else {
            // Orca: same static fallback as the filament overload; the slot degenerates to the filament's
            // extruder column (filament_map is 1 based, get_extruder_id guards the filament id range).
            return self.get_extruder_id(filament_id as u32) as i32;
        };
        let Some(nozzle_info) = group_result.get_nozzle_for_filament(filament_id, layer_id) else { return 0 };
        let extruder_id = nozzle_info.extruder_id + 1; // to 1 based
        let extruder_type = enum_at(&self.m_config, "extruder_type", nozzle_info.extruder_id as usize);
        // Orca: print_extruder_id/print_extruder_variant are PrintRegionConfig members in this codebase;
        // the process-wide expanded values live in the default region config (regions never override them).
        crate::print_config::get_config_index_base(
            nozzle_info.volume_type as i32,
            extruder_type,
            extruder_id,
            self.m_default_region_config.strings("print_extruder_variant"),
            self.m_default_region_config.ints("print_extruder_id"),
        )
    }

    /// Print.cpp:5130-5162
    fn update_filament_self_index_cache(&mut self) {
        let has = |config: &DynamicPrintConfig| config.option("filament_self_index").is_some();
        let values: Vec<i32> = if has(&self.m_full_print_config) {
            self.m_full_print_config.ints("filament_self_index").to_vec()
        } else if has(&self.m_ori_full_print_config) {
            self.m_ori_full_print_config.ints("filament_self_index").to_vec()
        } else {
            self.m_config.ints("filament_self_index").to_vec()
        };

        let expected_size = self.m_config.strings("filament_extruder_variant").len();
        self.m_filament_self_index.clear();
        if expected_size == 0 {
            return;
        }
        self.m_filament_self_index.resize(expected_size, 1);
        if !values.is_empty() {
            for i in 0..expected_size {
                let mut v = if i < values.len() { values[i] } else { 1 };
                if v <= 0 {
                    v = 1;
                }
                self.m_filament_self_index[i] = v;
            }
        }
    }

    /// Print.cpp:5093-5098
    pub fn set_nozzle_group_result(&mut self, result: Arc<LayeredNozzleGroupResult>) {
        self.m_layered_nozzle_group_result = Some(result);
    }

    /// Print.hpp `std::shared_ptr<MultiNozzleUtils::LayeredNozzleGroupResult> get_layered_nozzle_group_result() const`
    pub fn get_layered_nozzle_group_result(&self) -> Option<&Arc<LayeredNozzleGroupResult>> {
        self.m_layered_nozzle_group_result.as_ref()
    }

    /// Print.cpp:5106-5122: `enable_filament_dynamic_map` is a project flag that no profile sets.
    pub fn is_dynamic_group_reorder(&self) -> bool {
        let enabled = self.m_full_print_config.option("enable_filament_dynamic_map").is_some() && self.m_full_print_config.boolean("enable_filament_dynamic_map");
        if !enabled
            || self.m_config.int("filament_map_mode") != crate::print_config::enums::FilamentMapMode::FmmAutoForFlush.to_int()
            || self.m_config.floats("nozzle_diameter").len() <= 1
        {
            return false;
        }

        // Dynamic regrouping and mixed-color slots are incompatible: a mixed slot is resolved to
        // different physical components per layer, so a group assignment made up-front would be wrong.
        let is_mixed = self.m_config.option("filament_is_mixed").map(|_| self.m_config.booleans("filament_is_mixed")).unwrap_or_default();
        for filament_id in self.extruders(false) {
            if (filament_id as usize) < is_mixed.len() && is_mixed[filament_id as usize] != 0 {
                return false;
            }
        }
        true
    }

    /// What the step `psWipeTower` leaves in the print for the export.
    pub(crate) fn configs_after_wipe_tower(&self) -> wipe_tower::ConfigsAfterWipeTower {
        wipe_tower::ConfigsAfterWipeTower {
            m_config: self.m_config.clone(),
            m_full_print_config: self.m_full_print_config.clone(),
            m_ori_full_print_config: self.m_ori_full_print_config.clone(),
            m_filament_overrides: self.m_filament_overrides.clone(),
            m_layered_nozzle_group_result: self.m_layered_nozzle_group_result.clone(),
            m_has_auto_filament_map_result: self.m_has_auto_filament_map_result,
        }
    }

    /// Print.cpp:4712-4810. only used for cli
    pub fn update_filament_maps_to_config(&mut self, f_maps: Vec<i32>, f_volume_maps: Vec<i32>, f_nozzle_maps: Vec<i32>) -> Result<(), String> {
        let err = |e: libslic3r::config::ConfigurationError| e.to_string();
        let nvt_standard = NozzleVolumeType::NvtStandard.to_int();
        if self.m_config.ints("filament_map") != f_maps
            || self.m_config.ints("filament_volume_map") != f_volume_maps
            || self.m_config.ints("filament_nozzle_map") != f_nozzle_maps
        {
            ints_mut(&mut self.m_ori_full_print_config, "filament_map").map_err(err)?.values = f_maps.clone();
            ints_mut(&mut self.m_config, "filament_map").map_err(err)?.values = f_maps.clone();

            if !f_volume_maps.is_empty() {
                ints_mut(&mut self.m_ori_full_print_config, "filament_volume_map").map_err(err)?.values = f_volume_maps.clone();
                ints_mut(&mut self.m_config, "filament_volume_map").map_err(err)?.values = f_volume_maps.clone();
            } else {
                let values = &mut ints_mut(&mut self.m_ori_full_print_config, "filament_volume_map").map_err(err)?.values;
                values.resize(f_maps.len(), nvt_standard);
                let values = &mut ints_mut(&mut self.m_config, "filament_volume_map").map_err(err)?.values;
                values.resize(f_maps.len(), nvt_standard);
            }

            if !f_nozzle_maps.is_empty() {
                ints_mut(&mut self.m_ori_full_print_config, "filament_nozzle_map").map_err(err)?.values = f_nozzle_maps.clone();
                ints_mut(&mut self.m_config, "filament_nozzle_map").map_err(err)?.values = f_nozzle_maps.clone();
            }
        }

        {
            let mut extruder_count = 1;
            let support_multi = support_different_extruders(&self.m_ori_full_print_config, &mut extruder_count);
            // Orca: resolve the filament variants wherever Print::apply does, a multi-variant filament
            // on a single-variant printer included.
            let expand_filaments = extruder_count > 1 || support_multi || has_multi_variant_filament(&self.m_ori_full_print_config);
            let mut nozzle_volume_types: Vec<Vec<i32>> = Vec::new();
            let extruder_volume_type_count = get_extruder_nozzle_volume_count(&self.m_ori_full_print_config, extruder_count, &mut nozzle_volume_types);

            // filament_map_2
            // Orca: seed with 0-based extruder indices so the override keying below degenerates to the
            // plain per-extruder slot when the rebuild loop is skipped; the loop overwrites every
            // entry when it runs.
            let mut filament_map_2: Vec<i32> = f_maps.iter().map(|v| v - 1).collect();
            let enums_of = |config: &DynamicPrintConfig, key: &str| -> Option<Vec<i32>> {
                config.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionEnumsGeneric>()).map(|opt| opt.values.clone())
            };
            let opt_extruder_type = enums_of(&self.m_ori_full_print_config, "extruder_type");
            let opt_nozzle_volume_type = enums_of(&self.m_ori_full_print_config, "nozzle_volume_type");
            // Orca: the loop tolerates configs without the extruder options (unit tests, degenerate
            // presets); the backfill and the override are bounds-checked because the change block above
            // is skipped when the maps are unchanged, in which case the stored map may be shorter than
            // the filament count.
            ints_mut(&mut self.m_ori_full_print_config, "filament_volume_map").map_err(err)?;
            if let (Some(opt_extruder_type), Some(opt_nozzle_volume_type)) = (&opt_extruder_type, &opt_nozzle_volume_type) {
                // `ConfigOptionVector::get_at`: the first value stands for a place past the end.
                let get_at = |values: &[i32], i: usize| values.get(i).copied().unwrap_or_else(|| values[0]);
                for index in 0..f_maps.len() {
                    let extruder_type = get_at(opt_extruder_type, (f_maps[index] - 1) as usize);
                    let mut nozzle_volume_type = get_at(opt_nozzle_volume_type, (f_maps[index] - 1) as usize);
                    if f_volume_maps.is_empty() {
                        // No per-filament map supplied: backfill from the extruder's own volume type.
                        let values = &mut ints_mut(&mut self.m_config, "filament_volume_map").map_err(err)?.values;
                        if values.len() > index {
                            values[index] = nozzle_volume_type;
                        }
                        let ori_volume_map = &mut ints_mut(&mut self.m_ori_full_print_config, "filament_volume_map").map_err(err)?.values;
                        if ori_volume_map.len() > index {
                            ori_volume_map[index] = nozzle_volume_type;
                        }
                    } else if extruder_volume_type_count > extruder_count {
                        let values = self.m_config.ints("filament_volume_map");
                        if values.len() > index {
                            nozzle_volume_type = values[index];
                        }
                    }
                    // Orca: when the process variant columns cannot be matched (degenerate
                    // print_extruder_id), key the override by plain extruder index like the seeding
                    // above instead of poisoning the map with -1.
                    let slot_index = get_index_for_extruder(
                        &self.m_ori_full_print_config,
                        f_maps[index],
                        "print_extruder_id",
                        extruder_type,
                        nozzle_volume_type,
                        "print_extruder_variant",
                        1,
                    );
                    filament_map_2[index] = if slot_index >= 0 { slot_index } else { f_maps[index] - 1 };
                }
            }
            ints_mut(&mut self.m_config, "filament_map_2").map_err(err)?.values = filament_map_2.clone();

            self.m_full_print_config = self.m_ori_full_print_config.clone();
            if expand_filaments {
                // `update_values_to_printer_extruders_for_multiple_filaments`: the front end refuses printers with several
                // extruders or extruder variants, and filaments with several variants.
                let _ = FILAMENT_OPTIONS_WITH_VARIANT;
                return Err("OrcaSlicer's values of a filament for each extruder variant are not ported yet (Print.cpp Print::update_filament_maps_to_config)".into());
            }

            let extruder_retract_keys = libslic3r::print_config::config_def::print_config_def().extruder_retract_keys();
            let filament_prefix = "filament_";
            let mut print_diff: Vec<String> = Vec::new();
            let mut filament_overrides = DynamicPrintConfig::default();
            for opt_key in extruder_retract_keys {
                let opt_new_filament = self.m_full_print_config.option(&format!("{filament_prefix}{opt_key}"));
                let opt_new_machine = self.m_full_print_config.option(opt_key);
                let opt_old_machine = self.m_config.option(opt_key);

                if let Some(opt_new_filament) = opt_new_filament {
                    let (Some(opt_old_machine), Some(opt_new_machine)) = (opt_old_machine, opt_new_machine) else {
                        return Err(format!("the configuration has no option {opt_key}"));
                    };
                    compute_filament_override_value(
                        opt_key,
                        opt_old_machine,
                        opt_new_machine,
                        opt_new_filament,
                        &self.m_full_print_config,
                        &mut print_diff,
                        &mut filament_overrides,
                        &mut filament_map_2,
                    )
                    .map_err(err)?;
                }
            }

            if !print_diff.is_empty() {
                self.m_filament_overrides.apply(&filament_overrides, true).map_err(err)?;
                self.m_config.apply(&filament_overrides, true).map_err(err)?;
            }
        }
        self.update_filament_self_index_cache();
        self.m_has_auto_filament_map_result = true;
        Ok(())
    }

    /// Print.hpp `bool is_by_object() const`
    pub fn is_by_object(&self) -> bool {
        self.m_config.int("print_sequence") == libslic3r::print_config::enums::PrintSequence::ByObject.to_int()
    }

    /// Print.hpp `int get_plate_index() const`
    pub fn get_plate_index(&self) -> usize {
        usize::try_from(self.model.curr_plate_index).unwrap_or(0)
    }

    /// Print.hpp `Vec3d get_plate_origin() const`: the command line slices every plate at the origin of the bed.
    pub fn get_plate_origin(&self) -> Vec3d {
        Vec3d::new(0.0, 0.0, 0.0)
    }

    /// Print.cpp:3064-3067
    pub fn translate_to_print_space(&self, point: Vec2d) -> Vec2d {
        let origin = self.get_plate_origin();
        Vec2d::new(point.x - origin.x, point.y - origin.y)
    }

    /// Print.cpp:3069-3071
    pub fn translate_point_to_print_space(&self, point: &Point) -> Vec2d {
        self.translate_to_print_space(Vec2d::new(point.x as f64 * scaling_factor(), point.y as f64 * scaling_factor()))
    }

    pub fn first_layer_convex_hull(&self) -> &Polygon {
        &self.m_first_layer_convex_hull
    }

    /// Print.cpp:3692-3959, the step `psSkirtBrim` of `Print::process()`.
    fn process_skirt_brim(&mut self) -> Result<(), String> {
        self.m_skirt.entities.clear();
        self.m_skirt_convex_hull.clear();
        self.m_first_layer_convex_hull.points.clear();
        self.m_skirt_brim_groups.clear();
        self.m_brim_map = vec![ExtrusionEntityCollection::new(); self.objects().len()];

        if self.is_by_object() {
            return Err("OrcaSlicer's skirt and brim of a print by object are not ported yet (Print.cpp 3718-3848)".to_string());
        }
        // Print.cpp:3850-3864
        {
            let mut tool_ordering = self.tool_ordering().clone();
            tool_ordering.assign_custom_gcodes(self);

            let first_layer_used_filaments = tool_ordering.layer_tools().first().map(|layer_tools| layer_tools.extruders.clone()).unwrap_or_default();
            self.m_slice_used_filaments_first_layer = first_layer_used_filaments;
            self.m_slice_used_filaments = tool_ordering.all_extruders().to_vec();
        }

        if self.has_skirt() && self.m_config.int("skirt_loops") > 0 {
            return Err("OrcaSlicer's skirt is not ported yet (Print.cpp Print::_make_skirt)".to_string());
        }
        if self.has_brim() {
            return Err("OrcaSlicer's brim is not ported yet (Brim.cpp make_brim)".to_string());
        }

        self.finalize_first_layer_convex_hull();
        Ok(())
    }

    /// Print.cpp:3144-3155
    fn finalize_first_layer_convex_hull(&mut self) {
        let mut points = std::mem::take(&mut self.m_first_layer_convex_hull.points);
        points.extend_from_slice(&self.m_skirt_convex_hull);
        if points.is_empty() {
            // Neither skirt nor brim was extruded. Collect points of printed objects from 1st layer.
            points.extend(self.first_layer_islands().into_iter().flat_map(|poly| poly.points));
        }
        points.extend(self.first_layer_wipe_tower_corners());
        self.m_first_layer_convex_hull = convex_hull_points(points);
    }

    /// Print.cpp:3004-3027
    fn first_layer_islands(&self) -> Vec<Polygon> {
        let mut islands = Vec::new();
        for (object_idx, object) in self.objects().iter().enumerate() {
            let mut object_islands: Vec<Polygon> = Vec::new();
            if let Some(layer) = object.layers.first() {
                object_islands.extend(layer.lslices.iter().map(|expoly| expoly.contour.clone()));
            }
            if let Some(support_layer) = object.support_layers.first() {
                if is_tree(object_config(object).int("support_type")) {
                    object_islands.extend(support_layer.lslices.iter().map(|expoly| expoly.contour.clone()));
                } else if let Some(support_fills) = &support_layer.support_fills {
                    support_fills.polygons_covered_by_spacing(&mut object_islands, scaled_epsilon());
                }
            }
            for instance in self.instances_of(object_idx) {
                for poly in &object_islands {
                    islands.push(poly.translated(instance.shift));
                }
            }
        }
        islands
    }

    /// Print.cpp:2234-2237
    pub fn skirt_first_layer_height(&self) -> f64 {
        self.m_config.float("initial_layer_print_height")
    }

    /// Print.cpp:2260-2277
    pub fn skirt_flow(&self) -> Result<Flow, String> {
        skirt_flow(&self.m_config, self.objects().first().map(object_config))
    }

    pub fn skirt(&self) -> &ExtrusionEntityCollection {
        &self.m_skirt
    }

    pub fn skirt_brim_groups(&self) -> &[SkirtBrimGroup] {
        &self.m_skirt_brim_groups
    }

    /// The tool ordering of an object printed by itself: `ToolOrdering(object, first_extruder)` and `sort_and_build_data`.
    pub fn tool_ordering_of_object(&self, _object_idx: usize, _first_extruder: u32) -> Result<ToolOrdering, String> {
        Err("OrcaSlicer's tool ordering of a print by object is not ported yet (GCode.cpp 3622-3650)".to_string())
    }

    /// Print.cpp:3260-3306 `BoundingBox PrintObject::get_first_layer_bbox(float& a, float& layer_height, std::string& name)`,
    /// the box alone.
    /// FIDELITY-NOTE: partial. The box of the brim (`firstLayerObjectBrimBoundingBox`), which takes its place when the object
    /// has one, comes with the brim.
    pub fn get_first_layer_bbox(&self, instance: &PrintInstance<'_>) -> BoundingBox {
        let mut bbox = BoundingBox::new();
        if let Some(layer) = instance.print_object.layers.first() {
            for expoly in &layer.lslices {
                bbox.merge_bb(&BoundingBox::new_from_points_slice(&expoly.contour.points));
            }
            if bbox.defined {
                bbox.translate(instance.shift.x as f64, instance.shift.y as f64);
            }
        }
        bbox
    }

    /// `m_brimMap` of an object
    pub fn brim(&self, object_idx: usize) -> &ExtrusionEntityCollection {
        &self.m_brim_map[object_idx]
    }

    /// Print.cpp:3530-3538
    pub fn get_model_name(&self) -> String {
        self.model.model_info.as_ref().map_or_else(String::new, |info| info.model_name.clone())
    }

    /// Print.cpp:3540-3546
    pub fn get_plate_number_formatted(&self) -> String {
        format!("{:0>2}", self.get_plate_index() + 1)
    }

    /// PrintApply.cpp:1363-1370 and 1809-1815: the parser `Print::apply()` leaves.
    pub fn placeholder_parser(&self) -> CfgResult<PlaceholderParser<'_>> {
        let mut parser = PlaceholderParser::new(Some(&self.m_full_print_config.base));
        parser.clear_config();
        for (key, option) in
            [("print_preset", "print_settings_id"), ("filament_preset", "filament_settings_id"), ("printer_preset", "printer_settings_id")]
        {
            parser.set(key, ConfigOption::clone(self.m_full_print_config.member(option)));
        }
        parser.apply_config(&self.m_filament_overrides)?;
        Ok(parser)
    }

    /// PrintBase.cpp:27-63
    pub fn update_object_placeholders(&self, config: &mut DynamicConfig, default_ext: &str) {
        // get the first input file name
        let mut input_file = String::new();
        let mut v_scale = Vec::new();
        let mut num_objects = 0;
        let mut num_instances = 0;
        for model_object in &self.model.objects {
            let mut printable = None;
            for model_instance in &model_object.instances {
                if model_instance.is_printable(model_object) {
                    printable = Some(model_instance);
                    num_instances += 1;
                }
            }
            if let Some(printable) = printable {
                num_objects += 1;
                let scale = printable.get_scaling_factor();
                // boost::lexical_cast<std::string>(double)
                let cast = |v: f64| libslic3r::g_code_writer::format_g(v * 100.0, 17);
                v_scale.push(format!("x:{}% y:{}% z:{}%", cast(scale.x), cast(scale.y), cast(scale.z)));
                if input_file.is_empty() {
                    input_file = if model_object.name.is_empty() { model_object.input_file.clone() } else { model_object.name.clone() };
                }
            }
        }
        config.set_key_value("num_objects", Box::new(ConfigOptionInt::with_value(num_objects)));
        config.set_key_value("num_instances", Box::new(ConfigOptionInt::with_value(num_instances)));
        config.set_key_value("scale", Box::new(ConfigOptionStrings::from_values(v_scale)));
        if !input_file.is_empty() {
            // get basename with and without suffix
            let input_filename = input_file.rsplit('/').next().unwrap_or_default();
            let input_filename_base = input_filename.rfind('.').map_or(input_filename, |i| &input_filename[..i]);
            config.set_key_value("input_filename", Box::new(ConfigOptionString::with_value(format!("{input_filename_base}{default_ext}"))));
            config.set_key_value("input_filename_base", Box::new(ConfigOptionString::with_value(input_filename_base)));
        }
    }
}

/// `config.option<ConfigOptionInts>(key, true)`
fn ints_mut<'c>(config: &'c mut DynamicPrintConfig, key: &str) -> CfgResult<&'c mut ConfigOptionInts> {
    let option = config.option_mut(key, true)?.ok_or_else(|| libslic3r::config::UnknownOptionException::with_key(key))?;
    Ok(option.as_any_mut().downcast_mut::<ConfigOptionInts>().expect("dynamic_cast<ConfigOptionInts*>"))
}

/// `m_slicing_params.raft_layers()`. The shared print keeps the number of the layers of a raft it lifted the object by.
pub fn raft_layers(object: &PrintObject) -> usize {
    object.raft_lift.map_or_else(|| object.slicing_parameters().raft_layers(), |(raft_layers, _)| raft_layers)
}

/// `PrintObject::config()` with the engine's options.
pub fn object_config(object: &PrintObject) -> &DynamicPrintConfig {
    object.config.engine_options.get()
}

/// `PrintRegion::config()` with the engine's options.
pub fn region_config(region: &PrintRegion) -> &DynamicPrintConfig {
    region.config().engine_options.get()
}

/// `layer.object()->config()` with the engine's options.
pub fn layer_object_config(layer: &Layer) -> &DynamicPrintConfig {
    layer.object().config().engine_options.get()
}

/// PrintConfig.hpp `bool is_tree(SupportType)`: `stTreeAuto` or `stTree`.
pub fn is_tree(support_type: i32) -> bool {
    support_type == 1 || support_type == 3
}

/// Print.hpp `bool PrintObject::has_support_material() const { return this->has_support() || this->has_raft(); }`
pub fn object_has_support_material(object: &PrintObject) -> bool {
    let config = object_config(object);
    config.boolean("enable_support") || config.int("enforce_support_layers") > 0 || config.int("raft_layers") > 0
}

/// libslic3r.h:64 `SCALED_RESOLUTION`: `RESOLUTION / SCALING_FACTOR` with `RESOLUTION = 0.0125`.
pub fn scaled_resolution() -> f64 {
    0.0125 / scaling_factor()
}

/// libslic3r.h:79 `SCALED_EPSILON`: `scale_(EPSILON)`.
pub fn scaled_epsilon() -> f32 {
    (1e-4 / scaling_factor()) as f32
}

/// Geometry.cpp `void simplify_polygons(const Polygons &polygons, double tolerance, Polygons* retval)`
fn simplify_polygons(polygons: &[Polygon], tolerance: f64) -> Vec<Polygon> {
    let mut pp = Vec::with_capacity(polygons.len());
    for polygon in polygons {
        let mut p = polygon.clone();
        let Some(&first) = p.points.first() else { continue };
        p.points.push(first);
        p.points = libslic3r::multi_point::douglas_peucker(&p.points, tolerance);
        p.points.pop();
        pp.push(p);
    }
    clipper_utils::cpp::simplify_polygons(&pp, false)
}

/// Moves every toolpath of `collection` by `shift`.
pub fn translate_collection(collection: &mut ExtrusionEntityCollection, shift: Point) {
    fn translate_path(path: &mut ExtrusionPath, shift: Point) {
        path.polyline.translate(shift);
    }
    for entity in &mut collection.entities {
        match entity {
            ExtrusionEntityType::Path(path) => translate_path(path, shift),
            ExtrusionEntityType::MultiPath(multi) => multi.paths.iter_mut().for_each(|path| translate_path(path, shift)),
            ExtrusionEntityType::Loop(eloop) => eloop.paths.iter_mut().for_each(|path| translate_path(path, shift)),
            ExtrusionEntityType::Collection(inner) => translate_collection(inner, shift),
        }
    }
}

// ---- kept from the earlier file ----

/// Print.cpp:3123-3143 `Flow Print::skirt_flow() const`, with the configuration of the first object.
pub fn skirt_flow(m_config: &DynamicPrintConfig, object_config: Option<&DynamicPrintConfig>) -> Result<Flow, String> {
    // Orca: fall back to m_config if no objects are present
    let mut width = m_config.float_or_percent("initial_layer_line_width");
    if width.value <= 0. {
        if let Some(object_config) = object_config {
            width = object_config.float_or_percent("line_width");
        }
    }
    // We currently use a random object's support material extruder.
    // ORCA: resolve the actual nozzle the support filament is printed with (dual-nozzle printers).
    let support_filament = object_config.map_or(0, |config| config.int("support_filament"));
    let nozzle_diameter = nozzle_diameter_for_filament(m_config, support_filament, is_bbl_printer(m_config)) as f32;
    new_from_config_width(FlowRole::Perimeter, width, nozzle_diameter, skirt_first_layer_height(m_config) as f32).map_err(|e| format!("{e:?}"))
}

/// Print.cpp:3102-3121 `Flow Print::brim_flow() const`, with the configuration of the first region and the first object.
pub fn brim_flow(m_config: &DynamicPrintConfig, region_config: &DynamicPrintConfig, object_config: &DynamicPrintConfig) -> Result<Flow, String> {
    let mut width = m_config.float_or_percent("initial_layer_line_width");
    if width.value <= 0. {
        width = region_config.float_or_percent("inner_wall_line_width");
    }
    if width.value <= 0. {
        width = object_config.float_or_percent("line_width");
    }
    // We currently use a random region's perimeter extruder.
    let nozzle_diameter = nozzle_diameter_for_filament(m_config, region_config.int("outer_wall_filament_id"), is_bbl_printer(m_config)) as f32;
    new_from_config_width(FlowRole::Perimeter, width, nozzle_diameter, skirt_first_layer_height(m_config) as f32).map_err(|e| format!("{e:?}"))
}

/// Print.cpp:3097-3100 `double Print::skirt_first_layer_height() const`
fn skirt_first_layer_height(m_config: &DynamicPrintConfig) -> f64 {
    m_config.float("initial_layer_print_height")
}

/// `config.<key>.get_at(i)` of a `ConfigOptionEnumsGeneric`: the first value stands for a place past the end.
pub fn enum_at(config: &DynamicPrintConfig, key: &str, i: usize) -> i32 {
    let values = &config.option(key).and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionEnumsGeneric>()).unwrap_or_else(|| panic!("the configuration has no option {key}")).values;
    values.get(i).copied().unwrap_or_else(|| values[0])
}

/// Print.cpp:5065-5072 `size_t Print::get_extruder_id(unsigned int filament_id) const`
pub fn get_extruder_id(m_config: &DynamicPrintConfig, filament_id: u32) -> usize {
    m_config.ints("filament_map").get(filament_id as usize).map_or(0, |extruder| (extruder - 1) as usize)
}
