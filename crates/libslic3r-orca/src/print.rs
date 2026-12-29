//! OrcaSlicer's `Print.cpp`, `Print.hpp` and `PrintBase.cpp` as the G-code export reads them.
//!
//! The objects, layers and toolpaths are the shared `libslic3r::print::Print`'s. [`Print`] is a view of it that has
//! the engine's own configuration classes and answers under the names of the C++.

use crate::belt_brim::belt_brim_prologue;
use crate::brim::{brim_exclusion_clearance, collision_volumes_by_extruder};
use crate::clipper_utils::{diff, diff_ex, intersection, intersection_ex, union_2, union_ex};
use crate::imex_helpers::compute_imex_slice_offset;
use crate::imex_zones::primary_zone_box;
use crate::exclusion_volume_geometry::{active_bed_exclusion_footprints_by_extruder, bed_exclusion_physical_extruders};
use crate::extruder::{Extruder, SharedExtrusion};
use crate::flow::new_from_config_width;
use crate::front_end::{
    append_model_object_extruders, append_support_extruders, append_tool_change_extruders, append_wipe_tower_extruder, has_wipe_tower, volume_extruders,
};
use crate::gcode::tool_ordering::{shared_nozzle_volume_type, ToolOrdering, Unprintables};
use crate::print_apply::print_config_diffs;
use crate::print_config::bed_exclude::active_bed_exclude_volume_mode;
use crate::print_config::enums::{BedExcludeVolumeMode, BrimType, DraftShield, NozzleVolumeType, SkirtType, WipeTowerType};
use crate::print_config::variants::{
    update_filament_config_values_for_multiple_extruders, update_values_to_printer_extruders_for_multiple_filaments, FilamentVariantUse, FILAMENT_OPTIONS_WITH_VARIANT,
};
use crate::print_config::{
    compute_filament_override_value, convert_to_nvt_type, get_extruder_nozzle_volume_count, get_index_for_extruder, has_multi_variant_filament, is_bbl_printer,
    nozzle_diameter_for_filament, support_different_extruders,
};
use crate::print_region::collect_object_printing_extruders;
use libslic3r::filament_group_utils::update_used_filament_values;
use libslic3r::multi_nozzle_utils::{LayeredNozzleGroupResult, NozzleInfo};
use libslic3r_snapmaker::brim::make_brim_infill;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r::app_slice::run_exports::{ExportedPlate, FirstLayerBox};
use libslic3r::bounding_box::{BoundingBox, BoundingBoxf, BoundingBoxf3};
use libslic3r::brim::InstanceBrim;
use libslic3r::clipper::JoinType;
use libslic3r::clipper_utils::cpp::{Offset, Offset2Ex, OffsetEx};
use libslic3r::clipper_utils;
use libslic3r::config::{
    CfgResult, ConfigBase, ConfigEnum, ConfigOption, ConfigOptionEnumsGeneric, ConfigOptionInt, ConfigOptionInts, ConfigOptionPointsGroups, ConfigOptionResolver, ConfigOptionString,
    ConfigOptionStrings, ConfigurationError, DynamicConfig,
};
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole};
use libslic3r::extrusion_entity_collection::ExtrusionEntityCollection;
use libslic3r::filament_mixer::{expand_mixed_slots_in_unprintables, has_any_mixed_filament};
use libslic3r::flow::{Flow, FlowResult, FlowRole};
use libslic3r::geometry::{convex_hull_points, ExPolygons, Point, Polygon, Vec2d, Vec3d};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::{sort_remove_duplicates, EPSILON};
use libslic3r::model::{Model, ModelInstance, ModelObject};
use libslic3r::placeholder_parser::PlaceholderParser;
use libslic3r::print_base::{SlicingNotificationType, StepWarning, WarningLevel};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::print_region::PrintRegion;
use libslic3r::libslic3r::scaling_factor;
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::ops::Range;
use std::rc::Rc;
use std::sync::Arc;

pub mod applied;
mod compacted_tower;
mod fake_wipe_tower;
pub mod validate;
pub(crate) mod wipe_tower;
pub use libslic3r_snapmaker::print::EntityPlace;
use libslic3r_snapmaker::print::{entity_places, region_key, region_perimeters};
pub use wipe_tower::{process_wipe_tower, WipeTowerData, WipeTowerStep};

/// Print.hpp:108-121 `enum PrintStep`: `psSkirtBrim` and `psGCodeExport`
pub const PS_SKIRT_BRIM: i32 = 1;
pub const PS_GCODE_EXPORT: i32 = 2;

/// `tlSmooth` (PrintConfig.hpp:249-252 `enum TimelapseType`)
pub const TL_SMOOTH: i32 = 1;

/// What the steps of `Print::process()` throw, by its type, which the event of the failed plate names.
#[derive(Debug)]
pub(crate) enum Thrown {
    /// `Slic3r::SlicingError`
    Slicing(String),
    /// What the export throws too, with the name of its type.
    Export(crate::g_code::Thrown),
    /// `Slic3r::RuntimeError`, as ToolOrdering.cpp (:112, :1713, :1949) throws.
    Runtime(String),
}

impl From<String> for Thrown {
    fn from(message: String) -> Self {
        Self::Runtime(message)
    }
}

impl From<&str> for Thrown {
    fn from(message: &str) -> Self {
        Self::Runtime(message.to_string())
    }
}

impl From<Thrown> for libslic3r::Error {
    fn from(thrown: Thrown) -> Self {
        use libslic3r::app_slice::ExportSlicingError;
        match thrown {
            Thrown::Export(thrown) => Self::Process(ExportSlicingError { kind: thrown.kind, message: thrown.message }),
            Thrown::Slicing(message) => Self::Process(ExportSlicingError { kind: ExportSlicingError::SLICING_ERROR, message }),
            Thrown::Runtime(message) => Self::ProcessRuntime(libslic3r::exception::RuntimeError::new(message)),
        }
    }
}

/// Print.cpp:3692-3959, the step `psSkirtBrim` of `Print::process()`. The toolpaths are not simplified yet: the skirt goes
/// around the supports as they were made.
pub fn process_skirt_brim(live: &mut libslic3r::print::Print) -> libslic3r::Result<()> {
    let step = || -> Result<_, Thrown> {
        let mut print = Print::new(live, live.extruders_model().ok_or("the print has no model")?)?;
        print.process_skirt_brim()?;
        Ok(print.m_skirt_brim)
    };
    live.engine_skirt_brim = Some(Arc::new(step()?));
    Ok(())
}

/// Print.cpp:4033-4079 `Print::export_gcode`. The output path is the command line's, not a template.
pub fn export_gcode(live: &libslic3r::print::Print, output_path: &std::path::Path) -> libslic3r::Result<()> {
    live.set_status(80, "Generating G-code");
    let model = model_with_convex_hulls(live).map_err(libslic3r::Error::Slicing)?;
    let mut print = Print::new(live, &model).map_err(libslic3r::Error::Slicing)?;
    let step = live.engine_skirt_brim.as_ref().and_then(|step| step.downcast_ref::<SkirtBrimStep>());
    print.m_skirt_brim = step.cloned().ok_or_else(|| libslic3r::Error::Slicing("the step psSkirtBrim of the print is not done".to_string()))?;
    // BeltGCode of a belt printer and the plain GCode are one here, see belt_g_code.rs.
    let mut exported = crate::g_code::GCode::do_export(&print)
        .map_err(|thrown| libslic3r::Error::Export(libslic3r::app_slice::ExportSlicingError { kind: thrown.kind, message: thrown.message }))?;
    std::fs::write(output_path, &exported.gcode)?;
    if live.keeps_exported_plate.is_some() {
        live.set_exported_plate(print.exported_plate(&mut exported));
    }
    let result = &exported.result;
    let printable = exported.filament_printable;
    live.set_export_filament_maps(print.get_filament_maps());
    live.set_export_check(result.gcode_check_result.clone(), result.limit_filament_maps.clone(), (printable.conflict_filament, printable.plate_name));
    live.set_export_result(
        result.print_statistics.clone(),
        result.filament_densities.clone(),
        result.warnings.clone(),
        result.timelapse_warning_code,
        crate::front_end::plate_times(result),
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
    /// `unique_id` of GCode::set_object_info: the place in `Print::instances()`.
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
        if !self.print_object.placed_instances.is_empty() {
            self.model_instance.get_labeled_id()
        } else if self.print_object.label_id > 0 {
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

/// Print.hpp:1156-1171 `struct SkirtBrimGroup`. An `ObjectInstanceID` is the place of the instance in `Print::instances()`
/// ([`PrintInstance::unique_id`]).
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
#[derive(Clone)]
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
    /// `Print::m_geometric_unprintable_filaments`: the filaments whose extrusions each extruder cannot reach
    m_geometric_unprintable_filaments: Vec<BTreeSet<i32>>,
    /// `Print::m_filament_self_index` (Print.cpp:5130-5162)
    m_filament_self_index: Vec<i32>,
    /// `Print::m_default_object_config`, `Print::m_default_region_config`
    m_default_object_config: DynamicPrintConfig,
    m_default_region_config: DynamicPrintConfig,
    /// What `Print::apply()` puts over the full configuration in the placeholder parser.
    m_filament_overrides: DynamicPrintConfig,
    instances: Vec<PrintInstance<'a>>,
    /// The places of the instances of each object in `instances`.
    instances_of: Vec<Range<usize>>,
    /// `LayerRegion::perimeters` of every region of every layer, by the address of the region: a collection for each
    /// island. The shared layer keeps the loops of the islands in one flat list.
    m_perimeters: Arc<HashMap<usize, ExtrusionEntityCollection>>,
    /// The place of every collection of perimeters and fills, by its address.
    m_entity_places: Arc<HashMap<usize, EntityPlace>>,
    /// `Print::m_tool_ordering` and `Print::m_wipe_tower_data`
    m_wipe_tower: Arc<WipeTowerStep>,
    m_skirt_brim: SkirtBrimStep,
    /// The step that adds a warning now (PrintBase.hpp `active_step_add_warning`).
    m_step_active: i32,
    /// `Print::m_imex_slice_offset` (Print.hpp:1583): the center of the primary tool's zone where the firmware manages the zones
    /// of independent carriages, zero everywhere else.
    m_imex_slice_offset: Vec2d,
}

/// What the step `psSkirtBrim` leaves in the print. The live print keeps it from the step to the export.
#[derive(Clone, Default)]
struct SkirtBrimStep {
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
    /// `Print::m_slice_used_filaments` and `Print::m_slice_used_filaments_first_layer` (Print.hpp:1249-1253)
    m_slice_used_filaments: Vec<u32>,
    m_slice_used_filaments_first_layer: Vec<u32>,
}

/// PrintApply.cpp:1612-1640, in `Print::apply()`: `filament_map_2`, the place of each filament's extruder variant in the values of
/// the printer and of the process.
fn slots_of_filaments(full_config: &DynamicPrintConfig, filament_maps: &[i32]) -> Vec<i32> {
    // Orca: seeded with 0-based extruder indices so the copy stays a valid slot map even when the variant options are absent.
    let mut filament_map_2: Vec<i32> = filament_maps.iter().map(|map| map - 1).collect();
    let mut extruder_count = 1;
    support_different_extruders(full_config, &mut extruder_count);
    let extruder_volume_type_count = get_extruder_nozzle_volume_count(full_config, extruder_count, &mut Vec::new());
    let has = |key: &str| full_config.option(key).is_some();
    if !has("extruder_type") || !has("nozzle_volume_type") {
        return filament_map_2;
    }
    let volume_maps = if has("filament_volume_map") { full_config.ints("filament_volume_map") } else { &[] };
    for (index, slot) in filament_map_2.iter_mut().enumerate() {
        let extruder = *slot as usize;
        let extruder_type = full_config.int_at("extruder_type", extruder);
        let mut nozzle_volume_type = full_config.int_at("nozzle_volume_type", extruder);
        if extruder_volume_type_count > extruder_count && volume_maps.len() == filament_maps.len() {
            nozzle_volume_type = volume_maps[index];
        }
        let slot_index =
            get_index_for_extruder(full_config, filament_maps[index], "print_extruder_id", extruder_type, nozzle_volume_type, "print_extruder_variant", 1);
        if slot_index >= 0 {
            *slot = slot_index;
        }
    }
    filament_map_2
}

/// Print.hpp:1596 `m_need_check_multi_filaments_compatibility`, one for the run: a command line sets it alike on every print it
/// makes.
static NEED_CHECK_MULTI_FILAMENTS_COMPATIBILITY: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);

/// Print.hpp:1366 `void set_check_multi_filaments_compatibility(bool check)`
pub fn set_check_multi_filaments_compatibility(check: bool) {
    NEED_CHECK_MULTI_FILAMENTS_COMPATIBILITY.store(check, std::sync::atomic::Ordering::Relaxed);
}

/// Print.hpp:1367 `bool need_check_multi_filaments_compatibility() const`
pub fn need_check_multi_filaments_compatibility() -> bool {
    NEED_CHECK_MULTI_FILAMENTS_COMPATIBILITY.load(std::sync::atomic::Ordering::Relaxed)
}

impl<'a> Print<'a> {
    /// The print whose step `psWipeTower` is done.
    fn new(live: &'a libslic3r::print::Print, model: &'a Model) -> Result<Self, String> {
        let mut this = Self::view(live, model)?;
        let step = live.engine_wipe_tower.clone().ok_or("the step psWipeTower of the print is not done")?;
        this.m_wipe_tower = step.downcast::<WipeTowerStep>().map_err(|_| "the prime tower of the print is another engine's")?;
        let step = this.m_wipe_tower.clone();
        this.take_configs_of(&step);
        Ok(this)
    }

    /// The print within the step `psWipeTower`, with the configuration as `step` left it.
    pub(crate) fn with_configs_of(live: &'a libslic3r::print::Print, step: &WipeTowerStep) -> Result<Self, String> {
        let mut this = Self::view(live, live.extruders_model().ok_or("the print has no model")?)?;
        this.take_configs_of(step);
        Ok(this)
    }

    /// What the step `psWipeTower` wrote into the print (`Print::update_filament_maps_to_config`, `Print::set_nozzle_group_result`).
    fn take_configs_of(&mut self, step: &WipeTowerStep) {
        let Some(configs) = &step.configs else { return };
        self.m_config = configs.m_config.clone();
        self.m_full_print_config = configs.m_full_print_config.clone();
        self.m_ori_full_print_config = configs.m_ori_full_print_config.clone();
        self.m_filament_overrides = configs.m_filament_overrides.clone();
        self.m_layered_nozzle_group_result = configs.m_layered_nozzle_group_result.clone();
        self.m_has_auto_filament_map_result = configs.m_has_auto_filament_map_result;
        self.m_geometric_unprintable_filaments = configs.m_geometric_unprintable_filaments.clone();
        // Print.cpp:4808
        self.update_filament_self_index_cache();
    }

    /// The print before the step `psWipeTower`.
    fn view(live: &'a libslic3r::print::Print, model: &'a Model) -> Result<Self, String> {
        let settings = live.raw_settings.as_ref().ok_or("the print has no settings")?;
        let mut m_full_print_config = libslic3r::print::full_print_config_from_settings(settings);
        // PrintApply.cpp:1360-1362: the names of the presets are there even when the settings have none.
        for key in ["print_settings_id", "filament_settings_id", "printer_settings_id"] {
            m_full_print_config.option_mut(key, true).map_err(|e| e.to_string())?;
        }
        let mut m_config = live.config().engine_options.get().clone();
        let mut m_filament_overrides = DynamicPrintConfig::default();
        // PrintApply.cpp:1474: the full configuration before the filaments' values were reduced to those of their extruders.
        let mut m_ori_full_print_config = m_full_print_config.clone();
        if let Some(ori) = &live.ori_full_print_config {
            // A project of another program may lack some of them, and stays without them.
            let keys: Vec<String> =
                FILAMENT_OPTIONS_WITH_VARIANT.iter().copied().chain(["filament_self_index"]).filter(|key| ori.option(key).is_some()).map(str::to_owned).collect();
            m_ori_full_print_config.apply_only(ori, &keys, true).map_err(|e| e.to_string())?;
        }
        // PrintApply.cpp:1529-1541, 1687-1708: `m_config` gets the values that changed, then the filaments' retraction
        // values.
        let plate_index = usize::try_from(model.curr_plate_index).unwrap_or(0);
        let filament_maps = m_full_print_config.option("filament_map").map(|_| m_full_print_config.ints("filament_map").to_vec()).unwrap_or_default();
        let mut print_diff =
            print_config_diffs(&m_config, &m_full_print_config, &mut m_filament_overrides, plate_index, &filament_maps, None).map_err(|e| e.to_string())?;
        // Orca: filament_map_2 is engine-derived state, never a user input.
        print_diff.retain(|key| key != "filament_map_2");
        m_config.apply_only(&m_full_print_config, &print_diff, true).map_err(|e| e.to_string())?;
        m_config.apply(&m_filament_overrides, true).map_err(|e| e.to_string())?;
        ints_mut(&mut m_config, "filament_map_2").map_err(|e| e.to_string())?.values = slots_of_filaments(&m_full_print_config, &filament_maps);
        let class = |name: &str| libslic3r::engine_options::EngineOptions::new(name, &m_full_print_config).get().clone();

        // An object of a project has all its instances (PrintApply.cpp, print_objects_from_model_object). One of a model file
        // stands for one instance.
        let mut instances = Vec::with_capacity(live.objects().len());
        let mut instances_of = Vec::with_capacity(live.objects().len());
        let placed: Vec<(&ModelObject, &ModelInstance)> = model
            .objects
            .iter()
            .flat_map(|object| object.instances.iter().filter(|instance| instance.is_printable(object)).map(move |instance| (object, instance)))
            .collect();
        for (object_idx, print_object) in live.objects().iter().enumerate() {
            let first = instances.len();
            if !print_object.placed_instances.is_empty() {
                let model_object = model.objects.get(print_object.model_object_id).ok_or("an object of the print is not in the model")?;
                for (id, placed) in print_object.placed_instances.iter().enumerate() {
                    let model_instance = model_object.instances.get(placed.model_instance).ok_or("an instance of the print is not in the model")?;
                    let shift = Point::new(placed.shift.0, placed.shift.1);
                    instances.push(PrintInstance { print_object, object_idx, id, unique_id: first + id, model_object, model_instance, shift });
                }
                instances_of.push(first..instances.len());
                continue;
            }
            let &(model_object, model_instance) = placed.get(object_idx).ok_or("an object of the print has no instance in the model")?;
            let shift = match print_object.instance_shift {
                Some((x, y)) => Point::new(x, y),
                None => {
                    let (x, y) = print_object.slice_center_offset;
                    Point::new((x / scaling_factor()).round() as i64, (y / scaling_factor()).round() as i64)
                }
            };
            instances.push(PrintInstance { print_object, object_idx, id: 0, unique_id: first, model_object, model_instance, shift });
            instances_of.push(first..instances.len());
        }

        let m_perimeters = region_perimeters(live.objects());
        let mut this = Print {
            live,
            model,
            m_default_object_config: class("PrintObjectConfig"),
            m_default_region_config: class("PrintRegionConfig"),
            m_config,
            m_ori_full_print_config,
            m_full_print_config,
            m_layered_nozzle_group_result: None,
            m_has_auto_filament_map_result: false,
            m_geometric_unprintable_filaments: Vec::new(),
            m_filament_self_index: Vec::new(),
            m_filament_overrides,
            instances,
            instances_of,
            m_entity_places: Arc::new(entity_places(live.objects(), &m_perimeters)),
            m_perimeters: Arc::new(m_perimeters),
            m_wipe_tower: Arc::default(),
            m_skirt_brim: SkirtBrimStep::default(),
            m_step_active: PS_GCODE_EXPORT,
            m_imex_slice_offset: Vec2d::new(0.0, 0.0),
        };
        this.update_imex_slice_offset();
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

    /// The key of a device, which no static class has, read from the full configuration (Print.cpp:5421-5424).
    pub fn has_filament_switcher(&self) -> bool {
        self.m_full_print_config.option("has_filament_switcher").is_some() && self.m_full_print_config.boolean("has_filament_switcher")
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
        &self.instances[self.instances_of[object_idx].clone()]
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

    /// PrintObject.cpp:4597-4615 `std::vector<unsigned int> PrintObject::printing_extruders() const`
    pub fn printing_extruders_of(&self, object_idx: usize) -> Vec<u32> {
        let mut extruders = self.object_extruders_of(object_idx);
        let object = &self.objects()[object_idx];
        if object_has_support_material(object) {
            append_support_extruders(object_config(object), self.m_config.floats("filament_diameter").len() as u32, &mut extruders);
        }
        if extruders.is_empty() {
            extruders.push(0);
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
            || (brim_type == BrimType::BtPainted.to_int() && !self.instances_of(object_idx).iter().any(|instance| !instance.model_object.brim_points.is_empty())))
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

    /// What the grouping of filaments on the nozzles must keep apart (ToolOrdering.cpp:2990-3006, Print.cpp:3782-3786).
    pub fn unprintables(&self, used_filaments: &[u32]) -> Result<Unprintables, String> {
        // Unprintable sets are keyed by filament id, but a mixed-color slot is virtual: what actually
        // reaches the nozzle are its components. No-op without mixed filaments.
        let mut geometric = self.m_geometric_unprintable_filaments.clone();
        let is_mixed = self.m_config.booleans("filament_is_mixed");
        if has_any_mixed_filament(is_mixed) {
            expand_mixed_slots_in_unprintables(&mut geometric, is_mixed, self.m_config.strings("filament_mixed_components"));
        }
        Ok(Unprintables {
            physical: self.get_physical_unprintable_filaments(used_filaments),
            geometric,
            volumes: self.get_filament_unprintable_flow(used_filaments)?,
        })
    }

    /// Print.cpp:4997-5031
    pub fn get_physical_unprintable_filaments(&self, used_filaments: &[u32]) -> Vec<BTreeSet<i32>> {
        let extruder_num = self.m_config.floats("nozzle_diameter").len();
        let mut physical_unprintables = vec![BTreeSet::new(); extruder_num];
        if extruder_num < 2 {
            return physical_unprintables;
        }
        for &f in used_filaments {
            // filament_printable may be shorter than the filament count; get_at() clamps.
            let status = self.m_config.int_at("filament_printable", f as usize);
            // An int has bits for the first 32 extruders only.
            if let Some(extruder_id) = (0..extruder_num.min(32)).find(|&i| status >> i & 1 == 0) {
                physical_unprintables[extruder_id].insert(f as i32);
            }
        }
        physical_unprintables
    }

    /// Print.cpp:5033-5066
    fn get_filament_unprintable_flow(&self, used_filaments: &[u32]) -> Result<BTreeMap<i32, BTreeSet<libslic3r::extruder::NozzleVolumeType>>, String> {
        let mut ret: BTreeMap<i32, BTreeSet<libslic3r::extruder::NozzleVolumeType>> = BTreeMap::new();
        let nvt_hybrid = NozzleVolumeType::NvtHybrid.to_int();
        let config = &self.m_ori_full_print_config;
        // A filament that declares no extruder variants carries no flow restriction.
        if config.option("filament_extruder_variant").is_none() {
            return Ok(ret);
        }
        let filament_variant_list = config.strings("filament_extruder_variant");
        let filament_self_index =
            if config.option("filament_self_index").is_none() { vec![1; filament_variant_list.len()] } else { config.ints("filament_self_index").to_vec() };

        let mut filament_variant_map: BTreeMap<i32, BTreeSet<i32>> = BTreeMap::new();
        for (variant, &filament) in filament_variant_list.iter().zip(&filament_self_index) {
            let volume = convert_to_nvt_type(variant);
            if volume != nvt_hybrid {
                filament_variant_map.entry(filament).or_default().insert(volume);
            }
        }

        for (filament, volumes) in filament_variant_map {
            let fil_idx = filament - 1;
            if !used_filaments.iter().any(|&f| f as i32 == fil_idx) {
                continue;
            }
            for variant in self.m_config.strings("printer_extruder_variant") {
                let exd_volume = convert_to_nvt_type(variant);
                if !volumes.contains(&exd_volume) && exd_volume != nvt_hybrid {
                    ret.entry(fil_idx).or_default().insert(shared_nozzle_volume_type(exd_volume)?);
                }
            }
        }
        Ok(ret)
    }

    /// Print.cpp:5085-5096
    pub fn get_extruder_unprintable_polygons(&self) -> Vec<Vec<Polygon>> {
        let printable_poly = Polygon::new_scale(self.m_config.points("printable_area"));
        let extruder_printable_areas = self.m_config.opt::<ConfigOptionPointsGroups>("extruder_printable_area").map_or(&[][..], |option| &option.values);
        extruder_printable_areas
            .iter()
            .map(|area| diff(std::slice::from_ref(&printable_poly), std::slice::from_ref(&Polygon::new_scale(area))))
            .collect()
    }

    /// Print.cpp:5065-5072
    pub fn get_extruder_id(&self, filament_id: u32) -> usize {
        get_extruder_id(&self.m_config, filament_id)
    }

    /// Print.hpp:1253 `std::vector<unsigned int> get_slice_used_filaments(bool first_layer) const`
    pub fn get_slice_used_filaments(&self, first_layer: bool) -> &[u32] {
        if first_layer {
            &self.m_skirt_brim.m_slice_used_filaments_first_layer
        } else {
            &self.m_skirt_brim.m_slice_used_filaments
        }
    }

    /// Print.hpp:1367 `bool need_check_multi_filaments_compatibility() const`: `m_need_check_multi_filaments_compatibility`
    /// is true (Print.hpp:1596) until a command line's `allow_mix_temp` clears it.
    pub fn need_check_multi_filaments_compatibility(&self) -> bool {
        need_check_multi_filaments_compatibility()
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
            m_geometric_unprintable_filaments: self.m_geometric_unprintable_filaments.clone(),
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
                update_values_to_printer_extruders_for_multiple_filaments(&mut self.m_full_print_config, extruder_count, extruder_volume_type_count)
                    .map_err(err)?;
            }

            self.apply_filament_overrides(&mut filament_map_2, expand_filaments).map_err(err)?;
        }
        self.update_filament_self_index_cache();
        self.m_has_auto_filament_map_result = true;
        Ok(())
    }

    /// What `update_filament_maps_to_config` and `update_to_config_by_nozzle_group_result` have in common (Print.cpp:4814-4838,
    /// 4943-4966): the retraction settings of the filaments over the printer's, and the values of the filaments' variants, from
    /// the full configuration.
    fn apply_filament_overrides(&mut self, slot_machine_indices: &mut Vec<i32>, expand_filaments: bool) -> CfgResult<()> {
        let extruder_retract_keys = libslic3r::print_config::config_def::print_config_def().extruder_retract_keys();
        let filament_prefix = "filament_";
        let mut print_diff: Vec<String> = Vec::new();
        let mut filament_overrides = DynamicPrintConfig::default();
        for opt_key in extruder_retract_keys {
            let Some(opt_new_filament) = self.m_full_print_config.option(&format!("{filament_prefix}{opt_key}")) else { continue };
            let (Some(opt_old_machine), Some(opt_new_machine)) = (self.m_config.option(opt_key), self.m_full_print_config.option(opt_key)) else {
                return Err(ConfigurationError::new(format!("the configuration has no option {opt_key}")));
            };
            compute_filament_override_value(
                opt_key,
                opt_old_machine,
                opt_new_machine,
                opt_new_filament,
                &self.m_full_print_config,
                &mut print_diff,
                &mut filament_overrides,
                slot_machine_indices,
            )?;
        }

        if expand_filaments {
            // `m_config` is a PrintConfig, which has no more options than its class.
            let keys: Vec<String> = FILAMENT_OPTIONS_WITH_VARIANT
                .iter()
                .copied()
                .chain(["filament_self_index"])
                .filter(|key| self.m_config.option(key).is_some())
                .map(str::to_owned)
                .collect();
            self.m_config.apply_only(&self.m_full_print_config, &keys, true)?;
        }
        if !print_diff.is_empty() {
            self.m_filament_overrides.apply(&filament_overrides, true)?;
            self.m_config.apply(&filament_overrides, true)?;
        }
        Ok(())
    }

    /// Print.cpp:4845-4885. False for a configuration without the types of its filaments or extruders.
    fn collect_filament_variant_uses(group_result: &LayeredNozzleGroupResult, config: &DynamicPrintConfig, uses: &mut BTreeMap<usize, Vec<FilamentVariantUse>>) -> bool {
        let opt_filament_type = config.option("filament_type").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
        let opt_extruder_type = config.option("extruder_type").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionEnumsGeneric>());
        let (Some(opt_filament_type), Some(opt_extruder_type)) = (opt_filament_type, opt_extruder_type) else { return false };

        // `std::set<FilamentVariantUse>`: by the two types, with the extruder that came first.
        let variant_set = |nozzles: &[NozzleInfo]| {
            let mut variant_set: BTreeMap<(i32, i32), i32> = BTreeMap::new();
            for nozzle in nozzles {
                // Orca: a persisted result can outlive a printer swap; never index the extruder
                // arrays with a stale nozzle record.
                if let Some(&extruder_type) = usize::try_from(nozzle.extruder_id).ok().and_then(|id| opt_extruder_type.values.get(id)) {
                    variant_set.entry((extruder_type, nozzle.volume_type as i32)).or_insert(nozzle.extruder_id);
                }
            }
            variant_set
        };
        for f_index in 0..opt_filament_type.values.len() {
            let mut variants = variant_set(&group_result.get_nozzles_for_filament(f_index as i32));
            // A filament the plan never routes (not printed) still needs a deterministic slot: take
            // its default-map assignment from the result itself.
            if variants.is_empty() {
                variants = variant_set(group_result.get_nozzle_for_filament(f_index as i32, -1).as_slice());
            }
            // Filaments still without a variant stay absent from the map: the slot rebuild then
            // resolves them from their static filament_map / filament_volume_map assignment.
            if !variants.is_empty() {
                let variant = |((extruder_type, nozzle_volume_type), extruder_id)| FilamentVariantUse { extruder_type, nozzle_volume_type, extruder_id };
                uses.insert(f_index, variants.into_iter().map(variant).collect());
            }
        }
        true
    }

    /// Print.cpp:4887-4970
    pub fn update_to_config_by_nozzle_group_result(&mut self, group_result: &LayeredNozzleGroupResult) -> Result<(), String> {
        let err = |e: ConfigurationError| e.to_string();
        let derived_maps = group_result.get_extruder_map(false, -1); // 1-based
        if derived_maps.is_empty() {
            return Ok(());
        }

        if !group_result.is_support_dynamic_nozzle_map() {
            // No filament actually migrated between nozzles, so the plan reduces to a single
            // grouping: write all maps like the static paths do.
            let sized = |values: &[i32], value: i32| if values.len() == derived_maps.len() { values.to_vec() } else { vec![value; derived_maps.len()] };
            let base_filament_map = sized(self.m_config.ints("filament_map"), 1);
            let base_volume_map = sized(self.m_config.ints("filament_volume_map"), NozzleVolumeType::NvtStandard.to_int());
            let used_filaments = group_result.get_used_filaments();
            return self.update_filament_maps_to_config(
                update_used_filament_values(&base_filament_map, &derived_maps, &used_filaments).map_err(|e| e.to_string())?,
                update_used_filament_values(&base_volume_map, &group_result.get_volume_map(-1), &used_filaments).map_err(|e| e.to_string())?,
                group_result.get_nozzle_map(-1),
            );
        }

        // Orca: keep the coarse per-filament extruder map published even though the per-layer truth
        // lives in the grouping result. The write is direct: the full map
        // write-back's single-slot rebuild would undo the per-variant expansion below.
        ints_mut(&mut self.m_ori_full_print_config, "filament_map").map_err(err)?.values = derived_maps.clone();
        ints_mut(&mut self.m_config, "filament_map").map_err(err)?.values = derived_maps.clone();

        let mut filament_variant_uses = BTreeMap::new();
        if !Self::collect_filament_variant_uses(group_result, &self.m_ori_full_print_config, &mut filament_variant_uses) {
            // Degenerate config (no filament/extruder typing): fall back to the single-slot
            // write-back so the maps and overrides stay coherent.
            return self.update_filament_maps_to_config(derived_maps, Vec::new(), Vec::new());
        }

        let mut extruder_count = 1;
        support_different_extruders(&self.m_ori_full_print_config, &mut extruder_count);
        let mut nozzle_volume_types: Vec<Vec<i32>> = Vec::new();
        let extruder_volume_type_count = get_extruder_nozzle_volume_count(&self.m_ori_full_print_config, extruder_count, &mut nozzle_volume_types);

        // filament_map_2 keeps its apply-time (static) derivation here; the per-slot machine
        // indices below key the override merge instead.
        self.m_full_print_config = self.m_ori_full_print_config.clone();
        let mut slot_machine_indices =
            update_filament_config_values_for_multiple_extruders(&mut self.m_full_print_config, &filament_variant_uses, extruder_count, extruder_volume_type_count)
                .map_err(err)?;
        self.apply_filament_overrides(&mut slot_machine_indices, true).map_err(err)?;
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

    /// PrintBase.hpp `active_step_add_warning(warning_level, message, message_id)`
    pub fn active_step_add_warning(&self, warning_level: WarningLevel, message: String, message_type: SlicingNotificationType) {
        self.live.step_warnings.add(StepWarning { message, message_type, warning_level, step: self.m_step_active, object: None });
    }

    /// Print.hpp:1313
    pub fn get_imex_slice_offset(&self) -> Vec2d {
        self.m_imex_slice_offset
    }

    /// Print.cpp:4611-4625 `void Print::update_imex_slice_offset()`
    fn update_imex_slice_offset(&mut self) {
        let Some(object) = self.live.objects().first() else { return };
        if !self.m_config.boolean("is_imex") || !self.m_config.boolean("imex_firmware_managed_zones") {
            return;
        }
        // Already the resolved plate-or-process mode: the plate config overrides the process preset's key on the way in.
        let active_mode = object_config(object).string("imex_parallel_mode");
        let bed = BoundingBoxf::new_from_points_slice(self.m_config.points("printable_area"));
        let zone = primary_zone_box(&self.m_full_print_config, active_mode, &bed);
        self.m_imex_slice_offset = compute_imex_slice_offset(active_mode, zone.as_ref());
    }

    /// Print.cpp:4632-4636
    pub fn translate_to_print_space(&self, point: Vec2d) -> Vec2d {
        let (origin, shift) = (self.get_plate_origin(), self.m_imex_slice_offset);
        Vec2d::new(point.x - origin.x - shift.x, point.y - origin.y - shift.y)
    }

    /// Print.cpp:4638-4641
    pub fn translate_point_to_print_space(&self, point: &Point) -> Vec2d {
        self.translate_to_print_space(Vec2d::new(point.x as f64 * scaling_factor(), point.y as f64 * scaling_factor()))
    }

    pub fn first_layer_convex_hull(&self) -> &Polygon {
        &self.m_skirt_brim.m_first_layer_convex_hull
    }

    /// Print.cpp:3692-3959, the step `psSkirtBrim` of `Print::process()`.
    fn process_skirt_brim(&mut self) -> Result<(), Thrown> {
        self.m_step_active = PS_SKIRT_BRIM;
        self.m_skirt_brim = SkirtBrimStep { m_brim_map: vec![ExtrusionEntityCollection::new(); self.objects().len()], ..Default::default() };

        // Print.cpp:3745. The layers order the brims, which are the live print's; what collecting them says and refuses is
        // this step's.
        crate::g_code::GCode::collect_all_layers_to_print(self).map_err(Thrown::Export)?;

        let step = self.m_wipe_tower.clone();
        if let Some(sequential) = &step.sequential {
            // Print.cpp:3753-3889, done before the brim.
            self.m_skirt_brim.m_slice_used_filaments_first_layer = sequential.first_layer_used_filaments.clone();
            self.m_skirt_brim.m_slice_used_filaments = sequential.used_filaments.clone();
        } else {
            // Print.cpp:3890-3902
            let mut tool_ordering = self.tool_ordering().clone();
            tool_ordering.assign_custom_gcodes(self);

            let first_layer_used_filaments = tool_ordering.layer_tools().first().map(|layer_tools| layer_tools.extruders.clone()).unwrap_or_default();
            self.m_skirt_brim.m_slice_used_filaments_first_layer = first_layer_used_filaments;
            self.m_skirt_brim.m_slice_used_filaments = tool_ordering.all_extruders().to_vec();
        }

        if self.has_brim() {
            for (brim_map, brims) in self.m_skirt_brim.m_brim_map.iter_mut().zip(&self.live.instance_brims) {
                brim_map.entities.extend(brims.instances.values().flat_map(|instance| instance.brim.entities.iter().cloned()));
            }
            let mut islands_area = self.live.brim_islands_area().to_vec();
            for poly_ex in &mut islands_area {
                poly_ex.douglas_peucker(scaled_resolution());
            }
            for poly in union_2(&self.first_layer_islands(), &islands_area) {
                self.m_skirt_brim.m_first_layer_convex_hull.points.extend(poly.points);
            }
        }

        // Print.cpp:3958-3975: bound the first-layer convex hull by the lowest apron band of the belt brims, so bed levelling and
        // the initial purge line account for brim that reaches ahead of every object.
        let mut apron = Vec::new();
        for (object_idx, object) in self.objects().iter().enumerate() {
            let Some(lowest) = belt_brim_prologue(object).first() else { continue };
            for instance in self.instances_of(object_idx) {
                for ex in &lowest.areas {
                    apron.extend(ex.contour.points.iter().map(|pt| Point::new(pt.x + instance.shift.x, pt.y + instance.shift.y)));
                }
            }
        }
        self.m_skirt_brim.m_first_layer_convex_hull.points.extend(apron);

        if self.has_skirt() || self.has_infinite_skirt() || self.has_brim() {
            // Generate skirt/brim groups after brim so per-object and draft-shield footprints
            // include brims when grouping and offsetting skirt loops.
            let has_shared_per_object_skirt = self._make_skirt()?;
            if self.is_by_object() && self.m_config.int("skirt_type") == SkirtType::StPerObject.to_int() && has_shared_per_object_skirt {
                return Err(Thrown::Slicing("Per-object skirts cannot fit between the objects in By object print sequence.\n\nMove the objects farther apart, reduce brim/skirt size, switch Skirt type to Combined, or switch Print sequence to By layer.".to_string()));
            }
        }

        self.finalize_first_layer_convex_hull();
        Ok(())
    }

    /// Print.cpp:4115-4531 `void Print::_make_skirt()`: the skirts and the brims by the groups of instances they go around.
    /// Returns `m_has_shared_per_object_skirt`.
    fn _make_skirt(&mut self) -> Result<bool, String> {
        // Belt printer: skirt is not compatible.
        if self.m_config.boolean("belt_printer") {
            return Ok(false);
        }

        let generate_skirt = self.has_skirt() || self.has_infinite_skirt();

        // First off we need to decide how tall the skirt must be.
        // The skirt_height option from config is expressed in layers, but our
        // object might have different layer heights, so we need to find the print_z
        // of the highest layer involved.
        // Note that unless has_infinite_skirt() == true
        // the actual skirt might not reach this $skirt_height_z value since the print
        // order of objects on each layer is not guaranteed and will not generally
        // include the thickest object first. It is just guaranteed that a skirt is
        // prepended to the first 'n' layers (with 'n' = skirt_height).
        // $skirt_height_z in this case is the highest possible skirt height for safety.
        let mut skirt_height_z = 0.0_f64;
        if generate_skirt {
            for object in self.objects() {
                let layer_count = object.layers.len();
                let skirt_layers = if self.has_infinite_skirt() { layer_count } else { (self.m_config.int("skirt_height") as usize).min(layer_count) };
                if skirt_layers > 0 {
                    skirt_height_z = skirt_height_z.max(object.layers[skirt_layers - 1].print_z);
                }
            }
        }
        let above_skirt = |layer: &Layer| generate_skirt && layer.print_z > skirt_height_z;

        // Orca: Build one local occupied hull per object from object/support
        // geometry up to skirt height. Instances translate this hull later.
        let mut object_convex_hulls: Vec<Polygon> = Vec::with_capacity(self.objects().len());
        for object in self.objects() {
            let mut object_points: Vec<Point> = Vec::new();
            // Get object layers up to skirt_height_z.
            for layer in object.layers.iter().take_while(|layer| !above_skirt(layer)) {
                for expoly in &layer.lslices {
                    // Collect the outer contour points only, ignore holes for the calculation of the convex hull.
                    object_points.extend_from_slice(&expoly.contour.points);
                }
            }
            // Get support layers up to skirt_height_z.
            for layer in object.support_layers.iter().take_while(|layer| !above_skirt(layer)) {
                if let Some(support_fills) = &layer.support_fills {
                    support_fills.collect_points(&mut object_points);
                }
            }
            object_convex_hulls.push(convex_hull_points(object_points));
        }

        if object_convex_hulls.is_empty() {
            return Ok(false);
        }

        self.live.throw_if_canceled().map_err(|e| e.to_string())?;

        // Skirt may be printed on several layers, having distinct layer heights,
        // but loops must be aligned so can't vary width/spacing
        let scale_ = |v: f64| v / scaling_factor();
        let flow = self.skirt_flow()?;
        let spacing = flow.spacing() as f32;
        let arc_tolerance = scale_(0.1) as f32 as f64;
        let skirt_distance = self.m_config.float("skirt_distance");
        let per_object = self.m_config.int("skirt_type") == SkirtType::StPerObject.to_int();
        let combined = self.m_config.int("skirt_type") == SkirtType::StCombined.to_int();

        let mut has_shared_per_object_skirt = false;
        if !combined && !per_object {
            return Ok(has_shared_per_object_skirt);
        }

        struct SkirtBrimGroupItem {
            occupied_points: Vec<Point>,
            /// The instance; none for the prime tower.
            instance: Option<usize>,
            emits_skirt: bool,
        }

        // Orca: Each object instance can emit skirt/brim. Wipe tower is only an
        // obstacle here; it may merge nearby items, but does not emit anything.
        let mut group_items: Vec<SkirtBrimGroupItem> = Vec::new();
        let grouping_offset = scale_(skirt_distance + (self.m_config.int("skirt_loops") as f32 * spacing) as f64) as i64;
        for instance in &self.instances {
            let hull = &object_convex_hulls[instance.object_idx];
            if hull.points.len() < 3 {
                continue;
            }
            let mut occupied_points: Vec<Point> = hull.points.iter().map(|pt| Point::new(pt.x + instance.shift.x, pt.y + instance.shift.y)).collect();
            if let Some(brim) = self.instance_brim(instance.unique_id) {
                for area in &brim.area {
                    occupied_points.extend_from_slice(&area.contour.points);
                }
            }
            group_items.push(SkirtBrimGroupItem { occupied_points, instance: Some(instance.unique_id), emits_skirt: true });
        }

        // Orca: the wipe tower contributes occupied area, but does not emit a skirt by itself.
        let wipe_tower_points = self.first_layer_wipe_tower_corners();
        if wipe_tower_points.len() >= 3 {
            group_items.push(SkirtBrimGroupItem { occupied_points: wipe_tower_points, instance: None, emits_skirt: false });
        }

        // Orca: Use union-find so touching items can be merged while scanning.
        let mut parent = UnionFind::new(group_items.len());

        // Orca: Combined skirt starts with all items in the same group.
        if combined {
            for i in 1..group_items.len() {
                parent.unite(0, i);
            }
        }

        #[derive(Default)]
        struct SkirtBrimGroupData {
            points: Vec<Point>,
            instances: Vec<usize>,
            emits_skirt: bool,
        }
        let build_skirt_brim_groups = |parent: &mut UnionFind| {
            let mut grouped: BTreeMap<usize, SkirtBrimGroupData> = BTreeMap::new();
            for (i, item) in group_items.iter().enumerate() {
                let group = grouped.entry(parent.find(i)).or_default();
                group.points.extend_from_slice(&item.occupied_points);
                group.instances.extend(item.instance);
                group.emits_skirt |= item.emits_skirt;
            }
            grouped
        };

        let mut groups_changed = per_object;
        while groups_changed {
            groups_changed = false;
            let mut group_envelopes: Vec<(usize, Polygon)> = Vec::new();
            for (root, group) in build_skirt_brim_groups(&mut parent) {
                if group.points.len() < 3 {
                    continue;
                }
                // Orca: Only skirt-emitting groups are expanded by skirt distance;
                // obstacle-only groups stay at their occupied outline.
                let mut envelope = convex_hull_points(group.points);
                if group.emits_skirt {
                    // Orca: If the expanded skirt outline touches another group
                    // or obstacle, merge them and run the pass again.
                    let Some(first) = envelope.offset(grouping_offset as f32, JoinType::jtRound, arc_tolerance).into_iter().next() else { continue };
                    envelope = first;
                }
                group_envelopes.push((root, envelope));
            }

            for i in 0..group_envelopes.len() {
                for j in i + 1..group_envelopes.len() {
                    let root_i = parent.find(group_envelopes[i].0);
                    let root_j = parent.find(group_envelopes[j].0);
                    if root_i != root_j && !intersection(&group_envelopes[i].1, &group_envelopes[j].1).is_empty() {
                        parent.unite(root_i, root_j);
                        groups_changed = true;
                    }
                }
            }
        }

        for group in build_skirt_brim_groups(&mut parent).into_values() {
            if !group.emits_skirt || group.points.len() < 3 {
                continue;
            }
            if generate_skirt && per_object && group.instances.len() > 1 {
                has_shared_per_object_skirt = true;
            }
            // Orca: Group points already include the occupied outline, so don't
            // add skirt distance here again.
            let mut group_skirt = ExtrusionEntityCollection::new();
            if generate_skirt {
                self.append_skirt_loops_for_hull(&convex_hull_points(group.points), &flow, &mut group_skirt)?;
            }
            let group_brims = self.make_brims_for_skirt_brim_group(&group.instances)?;
            if !group_skirt.entities.is_empty() {
                group_skirt.reverse();
                // Orca: Keep m_skirt filled for code that still reads a flat
                // skirt collection.
                self.m_skirt_brim.m_skirt.entities.extend(group_skirt.entities.iter().cloned());
            }
            if !group_skirt.entities.is_empty() || !group_brims.is_empty() {
                self.m_skirt_brim.m_skirt_brim_groups.push(SkirtBrimGroup { skirt: group_skirt, instances: group.instances, brims: group_brims });
            }
        }
        Ok(has_shared_per_object_skirt)
    }

    /// `append_skirt_loops_for_hull` of Print.cpp:4200-4260. The outer edge of the skirt goes to `m_skirt_convex_hull`.
    ///
    /// Initial skirt centerline offset from the occupied outline.
    /// The skirt will touch the occupied outline if skirt_distance is zero.
    /// Generate loops inward to outward; callers reverse them before G-code export.
    /// Loop while we have less skirts than required or any extruder hasn't reached the min length if any.
    fn append_skirt_loops_for_hull(&mut self, hull: &Polygon, flow: &Flow, dst: &mut ExtrusionEntityCollection) -> Result<(), String> {
        let scale_ = |v: f64| v / scaling_factor();
        let spacing = flow.spacing() as f32;
        let mm3_per_mm = flow.mm3_per_mm().map_err(|e| format!("{e:?}"))?;
        let initial_layer_print_height = self.skirt_first_layer_height();
        let min_skirt_length = self.m_config.float("min_skirt_length");
        let arc_tolerance = scale_(0.1) as f32 as f64;
        let config = Arc::new(self.m_config.clone());
        let share_extruder = self.m_config.boolean("single_extruder_multi_material");
        let extruders_e_per_mm: Vec<f64> = self
            .extruders(false)
            .into_iter()
            .map(|extruder_id| Extruder::new(extruder_id, config.clone(), share_extruder, Rc::new(SharedExtrusion::default())).e_per_mm(mm3_per_mm))
            .collect();

        let mut distance = scale_(self.m_config.float("skirt_distance") - spacing as f64 / 2.) as f32;
        let mut extruded_length = vec![0.0_f64; extruders_e_per_mm.len()];
        let (mut i, mut extruder_idx) = (self.m_config.int("skirt_loops") as usize, 0);
        while i > 0 {
            self.live.throw_if_canceled().map_err(|e| e.to_string())?;
            // Offset the skirt outside.
            distance += scale_(spacing as f64) as f32;
            // Generate the skirt centerline.
            // Orca: the hull already represents the occupied outline used for this skirt.
            let loops = simplify_polygons(&hull.offset(distance, JoinType::jtRound, arc_tolerance), scale_(0.05));
            let Some(outline) = loops.into_iter().next() else { break };
            // Extrude the skirt loop.
            let mut path = ExtrusionPath::new(ExtrusionRole::Skirt);
            path.mm3_per_mm = mm3_per_mm as f32 as f64; // this will be overridden at G-code export time
            path.width = flow.width();
            path.height = initial_layer_print_height as f32 as f64; // this will be overridden at G-code export time
            path.polyline = outline.split_at_first_point();
            dst.entities.push(ExtrusionEntityType::Loop(ExtrusionLoop::from_path(path, ExtrusionLoopRole::SKIRT)));
            if min_skirt_length > 0. {
                // The skirt length is limited. Sum the total amount of filament length extruded, in mm.
                extruded_length[extruder_idx] = (outline.length() * scaling_factor()).mul_add(extruders_e_per_mm[extruder_idx], extruded_length[extruder_idx]);
                if extruded_length[extruder_idx] < min_skirt_length {
                    // Not extruded enough yet with the current extruder. Add another loop.
                    if i == 1 {
                        i += 1;
                    }
                } else if extruder_idx + 1 < extruders_e_per_mm.len() {
                    // Enough extruded with the current extruder. Extrude with the next one,
                    // until the prescribed number of skirt loops is extruded.
                    extruder_idx += 1;
                }
            } else {
                // The skirt length is not limited, extrude the skirt with the 1st extruder only.
            }
            i -= 1;
        }

        let outer = distance + 0.5_f32 * scale_(spacing as f64) as f32;
        for poly in hull.offset(outer, JoinType::jtRound, arc_tolerance) {
            self.m_skirt_brim.m_skirt_convex_hull.extend(poly.points);
        }
        Ok(())
    }

    /// `m_brimMapByInstance` and `m_objectBrimAreasByInstance` of the instance at `instance` in `Print::instances()`.
    fn instance_brim(&self, instance: usize) -> Option<&InstanceBrim> {
        let instance = &self.instances[instance];
        self.live.instance_brims.get(instance.object_idx)?.instances.get(&instance.id)
    }

    /// `make_brims_for_skirt_brim_group` of Print.cpp:4386-4510.
    fn make_brims_for_skirt_brim_group(&self, group_instances: &[usize]) -> Result<Vec<Brim>, String> {
        let mut brims: Vec<Brim> = Vec::new();
        let with_brim = |&instance: &usize| self.instance_brim(instance).filter(|brim| !brim.brim.entities.is_empty()).map(|brim| (instance, brim));
        let brim_instances: Vec<(usize, &InstanceBrim)> = group_instances.iter().filter_map(with_brim).collect();
        if brim_instances.is_empty() {
            return Ok(brims);
        }

        // `m_brimFilamentMap`, 0-based
        let brim_filament = |instance: usize| {
            let object_idx = self.instances[instance].object_idx;
            let filaments = self.live.brim_filaments.as_ref()?;
            filaments.objects.iter().find(|(object, filament)| *object == object_idx && *filament > 0).map(|(_, filament)| filament - 1)
        };

        if !self.m_config.boolean("combine_brims") || brim_instances.len() < 2 {
            for (instance, brim) in brim_instances {
                if let Some(filament_id) = brim_filament(instance) {
                    brims.push(Brim { brim: brim.brim.clone(), instances: vec![instance], filament_id });
                }
            }
            return Ok(brims);
        }

        let brim_exclusion_regions = collision_volumes_by_extruder(&self.m_config);
        let has_nozzle_specific_brim_exclusions = brim_exclusion_regions.iter().any(|regions| !regions.is_empty())
            && active_bed_exclude_volume_mode(&self.m_config) != BedExcludeVolumeMode::Shared;
        let physical_extruders = |filaments: &[u32]| {
            bed_exclusion_physical_extruders(
                &self.m_config,
                self.m_layered_nozzle_group_result.as_deref(),
                self.is_bbl_printer(),
                filaments,
                brim_exclusion_regions.len(),
                0,
            )
        };
        let compatible_brim_nozzles = |first: usize, second: usize| {
            !has_nozzle_specific_brim_exclusions
                || matches!((brim_filament(first), brim_filament(second)), (Some(first), Some(second)) if physical_extruders(&[first, second]).len() == 1)
        };

        let mut brim_parent = UnionFind::new(brim_instances.len());
        let region_config = region_config(self.get_print_region(0));
        let brim_flow = brim_flow(&self.m_config, region_config, object_config(&self.objects()[0])).map_err(|e| format!("{e:?}"))?;
        let brim_contact_distance = (brim_flow.scaled_spacing() as f64 * 2.) as i64;
        for (i, &(first, area_i)) in brim_instances.iter().enumerate() {
            for (j, &(second, area_j)) in brim_instances.iter().enumerate().skip(i + 1) {
                if compatible_brim_nozzles(first, second) {
                    let expanded = area_i.area.as_slice().offset_ex(brim_contact_distance as f32, JoinType::jtRound, scaled_resolution());
                    if !intersection_ex(expanded.as_slice(), area_j.area.as_slice()).is_empty() {
                        brim_parent.unite(i, j);
                    }
                }
            }
        }

        let mut combined_brims: BTreeMap<usize, Vec<(usize, &InstanceBrim)>> = BTreeMap::new();
        for (i, &brim) in brim_instances.iter().enumerate() {
            combined_brims.entry(brim_parent.find(i)).or_default().push(brim);
        }

        for members in combined_brims.into_values() {
            let Some(filament_id) = brim_filament(members[0].0) else { continue };
            let instances: Vec<usize> = members.iter().map(|&(instance, _)| instance).collect();
            if let [(_, brim)] = members[..] {
                brims.push(Brim { brim: brim.brim.clone(), instances, filament_id });
                continue;
            }

            let areas: ExPolygons = members.iter().flat_map(|(_, brim)| brim.area.iter().cloned()).collect();
            let mut combined_area = union_ex(areas.as_slice());
            let resolution = (self.m_config.float("resolution") / scaling_factor()) as f32;
            let brim_cleanup_delta = if resolution < scaled_epsilon() { scaled_epsilon() } else { resolution };
            combined_area = combined_area.as_slice().offset2_ex(brim_cleanup_delta, -brim_cleanup_delta, JoinType::jtRound, resolution as f64);

            // The group has one known physical nozzle. Clip after union and
            // cleanup so the geometry consumed by path generation remains
            // valid for the exact filament recorded on the combined brim.
            let exclusions = active_bed_exclusion_footprints_by_extruder(
                &brim_exclusion_regions,
                &physical_extruders(&[filament_id]),
                0.,
                self.skirt_first_layer_height().max(0.),
                Point::new(0, 0),
                brim_exclusion_clearance(&brim_flow),
            );
            if !exclusions.is_empty() {
                combined_area = diff_ex(combined_area.as_slice(), exclusions.as_slice());
            }
            if combined_area.is_empty() {
                continue;
            }

            let brim = make_brim_infill(&combined_area, &brim_flow, self.skirt_first_layer_height(), Point::new(0, 0)).map_err(|e| format!("{e:?}"))?;
            brims.push(Brim { brim, instances, filament_id });
        }
        Ok(brims)
    }

    /// Print.cpp:3144-3155
    fn finalize_first_layer_convex_hull(&mut self) {
        let mut points = std::mem::take(&mut self.m_skirt_brim.m_first_layer_convex_hull.points);
        points.extend_from_slice(&self.m_skirt_brim.m_skirt_convex_hull);
        if points.is_empty() {
            // Neither skirt nor brim was extruded. Collect points of printed objects from 1st layer.
            points.extend(self.first_layer_islands().into_iter().flat_map(|poly| poly.points));
        }
        points.extend(self.first_layer_wipe_tower_corners());
        self.m_skirt_brim.m_first_layer_convex_hull = convex_hull_points(points);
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
                if support_layer.support_inner_tree {
                    object_islands.extend(support_layer.support_lslices.iter().map(|expoly| expoly.contour.clone()));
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
        &self.m_skirt_brim.m_skirt
    }

    pub fn skirt_brim_groups(&self) -> &[SkirtBrimGroup] {
        &self.m_skirt_brim.m_skirt_brim_groups
    }

    /// The tool ordering of an object printed by itself: `ToolOrdering(object, first_extruder)` and `sort_and_build_data`.
    ///
    /// GCode.cpp:3626-3646, 4668-4678: a print by object with the filament selector takes the plans that `Print::process` made,
    /// with the state of the nozzles handed from object to object; planning again would start from another state.
    pub fn tool_ordering_of_object(&self, object_idx: usize, first_extruder: u32) -> Result<ToolOrdering, String> {
        let planned = self.m_wipe_tower.sequential.as_ref().and_then(|sequential| sequential.dynamic_orderings.get(&object_idx));
        if let Some(planned) = planned.filter(|_| self.is_dynamic_group_reorder()) {
            return Ok(planned.clone());
        }
        let mut tool_ordering = ToolOrdering::new_for_object(self, object_idx, first_extruder, false);
        // With one object it writes the maps of the filaments into the print again, which `process_skirt_brim` did before.
        tool_ordering.sort_and_build_data_of_object(&mut self.clone(), object_idx, first_extruder, false)?;
        Ok(tool_ordering)
    }

    /// Print.cpp:3260-3306 `BoundingBox PrintObject::get_first_layer_bbox(float& a, float& layer_height, std::string& name)`,
    /// the box alone.
    pub fn get_first_layer_bbox(&self, object_idx: usize) -> BoundingBox {
        let mut bbox = BoundingBox::new();
        if let Some(layer) = self.objects()[object_idx].layers.first() {
            // Instances share the same slices, but have different positions on the plate.
            let mut layer_bbox = BoundingBox::new();
            for expoly in &layer.lslices {
                layer_bbox.merge_bb(&BoundingBox::new_from_points_slice(&expoly.contour.points));
            }
            if layer_bbox.defined {
                for instance in self.instances_of(object_idx) {
                    let mut bb = layer_bbox;
                    bb.translate(instance.shift.x as f64, instance.shift.y as f64);
                    bbox.merge_bb(&bb);
                }
            }
        }
        // Guard on `defined`: make_brim() can return before assigning this.
        if self.object_has_brim(object_idx) {
            if let Some(brim_box) = self.live.instance_brims.get(object_idx).map(|brims| brims.first_layer_box).filter(|bbox| bbox.is_defined()) {
                bbox = BoundingBox::new_from_points_slice(&[brim_box.min, brim_box.max]);
            }
        }
        bbox
    }

    /// `m_brimMap` of an object
    pub fn brim(&self, object_idx: usize) -> &ExtrusionEntityCollection {
        &self.m_skirt_brim.m_brim_map[object_idx]
    }

    /// What `record_plate_for_export` (src/cli_plate_report.cpp:367-531) reads of the print and of its result. The ids of the
    /// objects are their places here; `Print::name_exported_objects` of the live print gives them the print objects' own.
    fn exported_plate(&self, exported: &mut crate::g_code::do_export::Exported) -> ExportedPlate {
        let mut result = exported.result.shared.clone_without_moves();
        result.label_object_enabled = exported.label_object_enabled;
        let first_layer_boxes = (0..self.objects().len())
            .map(|object_idx| {
                let (mut area, mut layer_height) = (0f32, 0f32);
                if let Some(layer) = self.objects()[object_idx].layers.first() {
                    layer_height = layer.height as f32;
                    for slice in &layer.lslices {
                        area = (f64::from(area) + slice.area()) as f32;
                    }
                }
                let name = self.instances_of(object_idx).first().map_or_else(String::new, |instance| instance.model_object.name.clone());
                let bbox = Some(self.get_first_layer_bbox(object_idx)).filter(|bbox| bbox.defined);
                let bbox = bbox.map_or_else(libslic3r::geometry::BoundingBox::new, |bbox| {
                    libslic3r::geometry::BoundingBox::from_points_minmax(bbox.min, bbox.max)
                });
                FirstLayerBox { id: object_idx, name, area, layer_height, bbox }
            })
            .collect();
        let corners = if self.has_wipe_tower() { self.first_layer_wipe_tower_corners() } else { Vec::new() };
        ExportedPlate {
            result,
            total_weight: exported.print_statistics.total_weight,
            is_support_used: false,
            filament_maps: self.get_filament_maps(),
            used_mixed_filaments: self.used_mixed_filaments(),
            first_extruder: self.tool_ordering().first_extruder(),
            first_layer_boxes,
            wipe_tower_corners: corners.first().copied().zip(corners.get(2).copied()),
            config: self.config().clone(),
            statistics: exported.result.mass_moves.take().map(|moves| {
                let (object_masses, support_masses) = crate::g_code::mass_locator::object_masses(self, &moves);
                crate::gcode::g_code_statistics::gcode_statistics_json(&exported.result, &object_masses, &support_masses)
            }),
        }
    }

    /// Print.cpp:3870-3876, 3897 `Print::get_slice_used_mixed_filaments()`: the mixed filaments that print.
    fn used_mixed_filaments(&self) -> Vec<u32> {
        match &self.m_wipe_tower.sequential {
            Some(sequential) => sequential.used_mixed_filaments.clone(),
            None => self.tool_ordering().used_mixed_filaments().to_vec(),
        }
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

/// The groups of Print.cpp:4300-4318 and 4438-4452, by the place of each member's parent.
struct UnionFind(Vec<usize>);

impl UnionFind {
    fn new(len: usize) -> Self {
        UnionFind((0..len).collect())
    }

    fn find(&mut self, mut idx: usize) -> usize {
        while self.0[idx] != idx {
            self.0[idx] = self.0[self.0[idx]];
            idx = self.0[idx];
        }
        idx
    }

    fn unite(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[b] = a;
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
pub fn brim_flow(m_config: &DynamicPrintConfig, region_config: &DynamicPrintConfig, object_config: &DynamicPrintConfig) -> FlowResult<Flow> {
    let mut width = m_config.float_or_percent("initial_layer_line_width");
    if width.value <= 0. {
        width = region_config.float_or_percent("inner_wall_line_width");
    }
    if width.value <= 0. {
        width = object_config.float_or_percent("line_width");
    }
    // We currently use a random region's perimeter extruder.
    let nozzle_diameter = nozzle_diameter_for_filament(m_config, region_config.int("outer_wall_filament_id"), is_bbl_printer(m_config)) as f32;
    new_from_config_width(FlowRole::Perimeter, width, nozzle_diameter, skirt_first_layer_height(m_config) as f32)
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
