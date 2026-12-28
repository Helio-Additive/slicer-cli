//! Snapmaker Orca's `Print.cpp`, `Print.hpp` and `PrintBase.cpp` as the G-code export reads them.
//!
//! The objects, layers and toolpaths are the shared `libslic3r::print::Print`'s. [`Print`] is a view of it that has
//! the engine's own configuration classes and answers under the names of the C++.

use crate::config_access::ConfigAccess;
use crate::extruder::{Extruder, SharedExtrusion};
use crate::gcode::tool_ordering::ToolOrdering;
use crate::mixed_filament::{mixed_filament_manager, MixedFilamentManager};
use crate::print_apply::print_config_diffs;
use crate::print_config::enums::{DraftShield, SkirtType};
use crate::print_object::object_has_brim;
use crate::print_region::collect_object_printing_extruders;
use libslic3r::app_slice::run_exports::{ExportedPlate, FirstLayerBox};
use libslic3r::bounding_box::{BoundingBox, BoundingBoxf3};
use libslic3r::clipper_utils::{self, OffsetJoinType};
use libslic3r::config::{CfgResult, ConfigBase, ConfigEnum, ConfigOption, ConfigOptionInt, ConfigOptionInts, ConfigOptionPercent, ConfigOptionString, ConfigOptionStrings, DynamicConfig};
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole};
use libslic3r::extrusion_entity_collection::ExtrusionEntityCollection;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{convex_hull_points, Point, Polygon, Vec2d, Vec3d};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::{sort_remove_duplicates, EPSILON};
use libslic3r::model::{Model, ModelInstance, ModelObject, ModelVolume, ModelVolumeType};
use libslic3r::placeholder_parser::PlaceholderParser;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::print_object::PrintObject;
use libslic3r::print_region::PrintRegion;
use libslic3r::libslic3r::scaling_factor;
use std::collections::HashMap;
use std::sync::Arc;

pub mod applied;
pub(crate) mod local_z;
pub mod validate;
mod wipe_tower;
pub use wipe_tower::{process_wipe_tower, WipeTowerData, WipeTowerStep};

/// `tlSmooth` (PrintConfig.hpp:249-252 `enum TimelapseType`)
pub const TL_SMOOTH: i32 = 1;

/// Print.cpp:2789-2818 `Print::export_gcode`. The output path is the command line's, not a template.
pub fn export_gcode(live: &libslic3r::print::Print, output_path: &std::path::Path) -> libslic3r::Result<()> {
    live.set_status(80, "Generating G-code");
    let model = model_with_convex_hulls(live).map_err(libslic3r::Error::Slicing)?;
    let print = Print::new(live, &model).map_err(libslic3r::Error::Slicing)?;
    let mut exported = crate::g_code::GCode::do_export(&print)
        .map_err(|thrown| libslic3r::Error::Export(libslic3r::app_slice::ExportSlicingError { kind: thrown.kind, message: thrown.message }))?;
    if let Ok(mut reversed) = live.reversed_by_export.lock() {
        *reversed = std::mem::take(&mut exported.reversed);
    }
    std::fs::write(output_path, &exported.gcode)?;
    if live.keeps_exported_plate.is_some() {
        live.set_exported_plate(print.exported_plate(&mut exported));
    }
    let result = &exported.result;
    live.set_export_result(
        result.print_statistics.clone(),
        result.filament_densities.clone(),
        result.warnings.clone(),
        result.timelapse_warning_code,
        crate::front_end::plate_times(&result.print_statistics),
    );
    Ok(())
}

/// Print.cpp:2646-2727, the step `psSkirtBrim` of `Print::process()`. The brim itself is the live print's. The toolpaths of
/// the supports are not simplified yet (Print.cpp:2737): the skirt goes around all their points.
pub fn process_skirt_brim(live: &mut libslic3r::print::Print) -> libslic3r::Result<()> {
    let step = make_skirt_brim_step(live)?;
    live.engine_skirt_brim = Some(Arc::new(step));
    Ok(())
}

fn make_skirt_brim_step(live: &libslic3r::print::Print) -> libslic3r::Result<SkirtBrimStep> {
    let print = || -> Result<_, String> {
        let mut print = Print::view(live, live.extruders_model().ok_or("the print has no model")?)?;
        let wipe_tower = live.engine_wipe_tower.clone().ok_or("the step psWipeTower of the print is not done")?;
        print.m_wipe_tower = wipe_tower.downcast::<WipeTowerStep>().map_err(|_| "the prime tower of the print is another engine's")?;
        print.m_step_active = PrintStep::SkirtBrim;
        Ok(print)
    };
    print().map_err(libslic3r::Error::Slicing)?.process_skirt_brim()
}

/// The model of the print. The C++ computes the convex hull of a volume when the volume is made (Model.hpp
/// `ModelVolume(ModelObject*, TriangleMesh&&)`, `calculate_convex_hull()`); the shared loader leaves it out for the model
/// of a live print.
fn model_with_convex_hulls(live: &libslic3r::print::Print) -> Result<Model, String> {
    Ok(with_convex_hulls(live.extruders_model().ok_or("the print has no model")?.clone()))
}

/// `model` whose parts all have their convex hulls.
pub fn with_convex_hulls(mut model: Model) -> Model {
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
    /// Model.hpp:1294-1300 `ModelInstance::get_labeled_id()`: the number the project gives the instance, which the live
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

    /// Print.cpp:4947-4949
    pub fn get_bounding_box(&self) -> BoundingBoxf3 {
        self.model_object.instance_bounding_box_of(self.model_instance, false)
    }

    /// Print.cpp:4951-4959
    pub fn get_convex_hull_2d(&self) -> Polygon {
        let mut poly = self.model_object.convex_hull_2d(&self.model_instance.get_matrix(false, false, false, false));
        // Change the distance threshold of the Douglas-Peucker algorithm to 0.5 millimeter and reduce the number of points
        poly.douglas_peucker(0.5 / scaling_factor());
        // Round coordinates to 0.1mm grid to limit decimal places
        round_to_grid(&mut poly, 0.1 / scaling_factor());
        poly
    }
}

/// Polygon.cpp:104-112 `void Polygon::round_to_grid(double grid_size)`. The grid stays a double: `scale_(0.1)` is
/// 100000.00000000001, so a point half way between two grid lines goes down.
fn round_to_grid(poly: &mut Polygon, grid_size: f64) {
    if grid_size <= 0. {
        return;
    }
    for p in &mut poly.points {
        p.x = ((p.x as f64 / grid_size).round() * grid_size) as i64;
        p.y = ((p.y as f64 / grid_size).round() * grid_size) as i64;
    }
}

/// Print.hpp `class Print`, what the export reads of it.
pub struct Print<'a> {
    pub live: &'a libslic3r::print::Print,
    model: &'a Model,
    /// `Print::m_config`
    m_config: DynamicPrintConfig,
    /// `PrintBase::m_full_print_config`
    m_full_print_config: DynamicPrintConfig,
    /// `Print::m_default_object_config`, `Print::m_default_region_config`
    m_default_object_config: DynamicPrintConfig,
    m_default_region_config: DynamicPrintConfig,
    /// What `Print::apply()` puts over the full configuration in the placeholder parser.
    m_filament_overrides: DynamicPrintConfig,
    instances: Vec<PrintInstance<'a>>,
    /// The places in `instances` of the instances of each object.
    instances_of: Vec<std::ops::Range<usize>>,
    /// `LayerRegion::perimeters` of every region of every layer, by the address of the region: a collection for each
    /// island. The shared layer keeps the loops of the islands in one flat list.
    m_perimeters: HashMap<usize, ExtrusionEntityCollection>,
    /// The place of every collection of perimeters and fills, by its address.
    m_entity_places: HashMap<usize, EntityPlace>,
    /// `Print::m_tool_ordering` and `Print::m_wipe_tower_data`
    m_wipe_tower: Arc<WipeTowerStep>,
    /// What the step `psSkirtBrim` made.
    m_skirt_brim: Arc<SkirtBrimStep>,
    /// `PrintState::m_step_active`
    m_step_active: PrintStep,
}

/// Print.hpp:112-125 `enum PrintStep`
#[derive(Clone, Copy)]
enum PrintStep {
    WipeTower,
    SkirtBrim,
    GCodeExport,
}

/// What the step `psSkirtBrim` of `Print::process()` leaves in the print.
#[derive(Default)]
struct SkirtBrimStep {
    /// Ordered collections of extrusion paths to build skirt loops, in print coordinates.
    m_skirt: ExtrusionEntityCollection,
    /// `PrintObject::m_skirt` of each object, in the object's frame.
    m_object_skirts: Vec<ExtrusionEntityCollection>,
    /// The brim of each object in print coordinates (`m_brimMap`), and the supports' (`m_supportBrimMap`).
    m_brim_map: Vec<ExtrusionEntityCollection>,
    m_support_brims: Vec<ExtrusionEntityCollection>,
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
        let step = live.engine_skirt_brim.clone().ok_or("the step psSkirtBrim of the print is not done")?;
        this.m_skirt_brim = step.downcast::<SkirtBrimStep>().map_err(|_| "the skirt of the print is another engine's")?;
        this.m_step_active = PrintStep::GCodeExport;
        Ok(this)
    }

    /// The print before the step `psWipeTower`.
    fn view(live: &'a libslic3r::print::Print, model: &'a Model) -> Result<Self, String> {
        let settings = live.raw_settings.as_ref().ok_or("the print has no settings")?;
        let mut m_full_print_config = libslic3r::print::full_print_config_from_settings(settings);
        // cli_setting_overrides.cpp:47-48 and 80-87: keys of --infill and --bed-temp the engine has no option for.
        if let Some(density) = live.cli_fill_density {
            m_full_print_config.set_key_value("fill_density", Box::new(ConfigOptionPercent::with_value(f64::from(density))));
        }
        if let Some(temperature) = live.cli_bed_temperature {
            m_full_print_config.set_key_value("bed_temperature", Box::new(ConfigOptionInts::from_values(vec![temperature])));
        }
        // PrintApply.cpp:1240-1242: the names of the presets are there even when the settings have none.
        for key in ["print_settings_id", "filament_settings_id", "printer_settings_id"] {
            m_full_print_config.option_mut(key, true).map_err(|e| e.to_string())?;
        }
        let mut m_config = live.config().engine_options.get().clone();
        let mut m_filament_overrides = DynamicPrintConfig::default();
        // PrintApply.cpp:1333-1380: `m_config` gets the values that changed, then the filaments' retraction values.
        let plate_index = usize::try_from(model.curr_plate_index).unwrap_or(0);
        let print_diff = print_config_diffs(&m_config, &m_full_print_config, &mut m_filament_overrides, plate_index).map_err(|e| e.to_string())?;
        m_config.apply_only(&m_full_print_config, &print_diff, true).map_err(|e| e.to_string())?;
        m_config.apply(&m_filament_overrides, true).map_err(|e| e.to_string())?;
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
            instances.push(PrintInstance { print_object, object_idx, id: 0, unique_id: object_idx, model_object, model_instance, shift });
            instances_of.push(first..instances.len());
        }

        let m_perimeters = region_perimeters(live.objects());
        Ok(Print {
            live,
            model,
            m_default_object_config: class("PrintObjectConfig"),
            m_default_region_config: class("PrintRegionConfig"),
            m_config,
            m_full_print_config,
            m_filament_overrides,
            instances,
            instances_of,
            m_entity_places: entity_places(live.objects(), &m_perimeters),
            m_perimeters,
            m_wipe_tower: Arc::default(),
            m_skirt_brim: Arc::default(),
            m_step_active: PrintStep::WipeTower,
        })
    }

    /// The step that adds a warning now (PrintBase.hpp `active_step_add_warning`).
    pub(crate) fn active_step(&self) -> i32 {
        self.m_step_active as i32
    }

    pub fn wipe_tower_data(&self) -> &WipeTowerData {
        &self.m_wipe_tower.wipe_tower_data
    }

    /// What `record_plate_for_export` (src/cli_plate_report.cpp:367-531) reads of the print and of its result. The ids of the
    /// objects are their places here; `Print::name_exported_objects` of the live print gives them the print objects' own.
    fn exported_plate(&self, exported: &mut crate::g_code::do_export::Exported) -> ExportedPlate {
        let mut result = exported.result.clone_without_moves();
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
                FirstLayerBox { id: object_idx, name, area, layer_height, bbox: geometry_box(self.get_first_layer_bbox(object_idx)) }
            })
            .collect();
        let corners = if self.has_wipe_tower() { self.first_layer_wipe_tower_corners() } else { Vec::new() };
        ExportedPlate {
            result,
            total_weight: exported.print_statistics.total_weight,
            is_support_used: false,
            filament_maps: Vec::new(),
            used_mixed_filaments: Vec::new(),
            first_extruder: self.tool_ordering().first_extruder(),
            first_layer_boxes,
            wipe_tower_corners: corners.first().copied().zip(corners.get(2).copied()),
            config: self.config().clone(),
            statistics: None,
        }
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

    /// `Print::mixed_filament_manager()`
    pub fn mixed_filament_manager(&self) -> Arc<MixedFilamentManager> {
        mixed_filament_manager(&self.m_full_print_config)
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

    /// Print.cpp:2351-2373 `BoundingBox PrintObject::get_first_layer_bbox(float& a, float& layer_height, std::string& name)`,
    /// the box alone. The brim's box counts even where it holds nothing.
    pub fn get_first_layer_bbox(&self, object_idx: usize) -> BoundingBox {
        let mut bbox = BoundingBox::new();
        if let (Some(layer), Some(instance)) = (self.objects()[object_idx].layers.first(), self.instances_of(object_idx).first()) {
            // only work for object with single instance
            for expoly in &layer.lslices {
                let mut bb = BoundingBox::new_from_points_slice(&expoly.contour.points);
                bb.translate(instance.shift.x as f64, instance.shift.y as f64);
                bbox.merge_bb(&bb);
            }
        }
        if self.object_has_brim(object_idx) && ::libslic3r::faithful_gate("FIRST_LAYER_BOX_WITH_BRIM") {
            if let Some(brim_box) = self.live.instance_brims.get(object_idx).map(|brims| brims.first_layer_box) {
                bbox = if brim_box.is_defined() { BoundingBox::new_from_points_slice(&[brim_box.min, brim_box.max]) } else { BoundingBox::new() };
            }
        }
        bbox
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

    /// Print.cpp:917-952. Returns 0-based indices of used extruders.
    pub fn object_extruders(&self) -> Vec<u32> {
        let mut extruders: Vec<u32> = Vec::new();
        if self.objects().is_empty() {
            return extruders;
        }

        // Orca: Collect extruders from all regions.
        let has_brim = self.has_brim();
        for idx in 0..self.num_print_regions() {
            collect_object_printing_extruders(&self.m_config, region_config(self.get_print_region(idx)), has_brim, &mut extruders);
        }
        for instance in &self.instances {
            model_object_extruders(instance.model_object, &mut extruders);
        }
        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// PrintObject.cpp:3378-3397 `PrintObject::object_extruders()`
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

    /// Print.cpp:954-990. Returns 0-based indices of used extruders.
    pub fn support_material_extruders(&self) -> Vec<u32> {
        let supported = self.objects().iter().filter(|object| object_has_support_material(object)).map(object_config);
        applied::support_extruders_of(supported, self.m_config.floats("filament_diameter").len() as u32, || self.object_extruders())
    }

    /// Print.cpp:992-1035. Returns 0-based indices of used extruders.
    pub fn extruders(&self, conside_custom_gcode: bool) -> Vec<u32> {
        let mut extruders = self.object_extruders();
        extruders.extend(self.support_material_extruders());
        sort_remove_duplicates(&mut extruders);
        applied::add_print_extruders(&mut extruders, &self.m_config, conside_custom_gcode.then_some(self.model), self.has_wipe_tower());
        extruders
    }

    /// Print.cpp:1086-1103: the objects by the area their overhangs take between `start` and `end`, the layers of each
    /// object in there and the boxes around their overhangs.
    pub fn layers_sorted_for_object(&self, start: f32, end: f32) -> (Vec<usize>, Vec<Vec<&'a Layer>>, Vec<libslic3r::geometry::BoundingBox>) {
        let mut layers_of_objects = Vec::new();
        let mut bounding_box_for_objects = Vec::new();
        for object in self.objects() {
            // PrintObject.cpp:3985-3998 `PrintObject::get_certain_layers`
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

    /// Print.cpp:1067-1073
    pub fn has_infinite_skirt(&self) -> bool {
        self.m_config.int("draft_shield") == DraftShield::DsEnabled.to_int() && self.m_config.int("skirt_loops") > 0
    }

    /// Print.cpp:1075-1078
    pub fn has_skirt(&self) -> bool {
        self.m_config.int("skirt_height") > 0
    }

    /// Print.cpp:1080-1083
    pub fn has_brim(&self) -> bool {
        (0..self.objects().len()).any(|idx| self.object_has_brim(idx))
    }

    /// Print.hpp `bool PrintObject::has_brim() const`
    pub fn object_has_brim(&self, object_idx: usize) -> bool {
        object_has_brim(object_config(&self.objects()[object_idx]), self.instances_of(object_idx)[0].model_object)
    }

    /// Print.cpp:2288-2295
    pub fn has_support_material(&self) -> bool {
        self.objects().iter().any(object_has_support_material)
    }

    /// Print.cpp:3166-3175
    pub fn has_wipe_tower(&self) -> bool {
        applied::has_wipe_tower(&self.m_config)
    }

    /// Print.cpp:3211-3214
    pub fn enable_timelapse_print(&self) -> bool {
        applied::enable_timelapse_print(&self.m_config)
    }

    /// Print.hpp `int get_plate_index() const`
    pub fn get_plate_index(&self) -> usize {
        usize::try_from(self.model.curr_plate_index).unwrap_or(0)
    }

    /// Print.hpp `Vec3d get_plate_origin() const`: the command line slices every plate at the origin of the bed.
    pub fn get_plate_origin(&self) -> Vec3d {
        Vec3d::new(0.0, 0.0, 0.0)
    }

    /// Print.cpp:3073-3076
    pub fn translate_to_print_space(&self, point: Vec2d) -> Vec2d {
        let origin = self.get_plate_origin();
        Vec2d::new(point.x - origin.x, point.y - origin.y)
    }

    /// Print.cpp:3078-3080
    pub fn translate_point_to_print_space(&self, point: &Point) -> Vec2d {
        self.translate_to_print_space(Vec2d::new(point.x as f64 * scaling_factor(), point.y as f64 * scaling_factor()))
    }

    pub fn first_layer_convex_hull(&self) -> &Polygon {
        &self.m_skirt_brim.m_first_layer_convex_hull
    }

    /// Print.cpp:2646-2727, the step `psSkirtBrim` of `Print::process()`. The brim itself is the live print's.
    fn process_skirt_brim(&self) -> libslic3r::Result<SkirtBrimStep> {
        let error = libslic3r::Error::Slicing;
        let mut step = SkirtBrimStep { m_object_skirts: vec![ExtrusionEntityCollection::new(); self.objects().len()], ..Default::default() };
        let draft_shield = self.m_config.int("draft_shield") != DraftShield::DsDisabled.to_int();

        if self.has_skirt() && draft_shield {
            // In case that draft shield is active, generate skirt first so brim
            // can be trimmed to make room for it.
            self._make_skirt(&mut step).map_err(error)?;
        }

        // BBS: get the objects' indices when GCodes are generated. The layers order the brims, which are the live print's; what
        // collecting them says and refuses is this step's.
        crate::g_code::GCode::collect_all_layers_to_print(self)
            .map_err(|thrown| libslic3r::Error::Process(libslic3r::app_slice::ExportSlicingError { kind: thrown.kind, message: thrown.message }))?;

        // BBS: m_brimMap and m_supportBrimMap are used instead of m_brim to generate brim of objs and supports seperately
        step.m_first_layer_convex_hull.points.clear();
        step.m_brim_map = vec![ExtrusionEntityCollection::new(); self.objects().len()];
        step.m_support_brims = step.m_brim_map.clone();
        if self.has_brim() {
            if let Some(brims) = self.live.applied_brims() {
                (step.m_brim_map, step.m_support_brims) = brims.iter().cloned().unzip();
            } else {
                for (object_idx, instance) in self.instances.iter().enumerate() {
                    let mut brim = self.live.object_brim(object_idx).clone();
                    translate_collection(&mut brim, instance.shift);
                    step.m_brim_map[object_idx] = brim;
                }
                let mut support_brim = self.live.support_brim().clone();
                if let Some(instance) = self.instances.first() {
                    translate_collection(&mut support_brim, instance.shift);
                }
                step.m_support_brims = vec![support_brim; self.objects().len()];
            }
            let mut islands_area = self.live.brim_islands_area().to_vec();
            for poly_ex in &mut islands_area {
                poly_ex.douglas_peucker(scaled_resolution());
            }
            for poly in crate::clipper_utils::union_2(&self.first_layer_islands().map_err(error)?, &islands_area) {
                step.m_first_layer_convex_hull.points.extend(poly.points);
            }
        }

        if self.has_skirt() && !draft_shield {
            // In case that draft shield is NOT active, generate skirt now.
            // It will be placed around the brim, so brim has to be ready.
            self._make_skirt(&mut step).map_err(error)?;
        }

        self.finalize_first_layer_convex_hull(&mut step).map_err(error)?;
        Ok(step)
    }

    /// Print.cpp:2806-3010
    fn _make_skirt(&self, step: &mut SkirtBrimStep) -> Result<(), String> {
        // First off we need to decide how tall the skirt must be.
        // The skirt_height option from config is expressed in layers, but our
        // object might have different layer heights, so we need to find the print_z
        // of the highest layer involved.
        let mut skirt_height_z = 0.0_f64;
        for object in self.objects() {
            let skirt_layers = if self.has_infinite_skirt() { object.layers.len() } else { (self.m_config.int("skirt_height") as usize).min(object.layers.len()) };
            if skirt_layers > 0 {
                skirt_height_z = skirt_height_z.max(object.layers[skirt_layers - 1].print_z);
            }
        }

        // Collect points from all layers contained in skirt height.
        let mut points: Vec<Point> = Vec::new();

        // BBS
        let mut object_convex_hulls: Vec<Polygon> = Vec::new();
        for (object_idx, object) in self.objects().iter().enumerate() {
            let mut object_points: Vec<Point> = Vec::new();
            // Get object layers up to skirt_height_z.
            for layer in &object.layers {
                if layer.print_z > skirt_height_z {
                    break;
                }
                for expoly in &layer.lslices {
                    // Collect the outer contour points only, ignore holes for the calculation of the convex hull.
                    object_points.extend_from_slice(&expoly.contour.points);
                }
            }
            // Get support layers up to skirt_height_z.
            for layer in &object.support_layers {
                if layer.print_z > skirt_height_z {
                    break;
                }
                if let Some(support_fills) = &layer.support_fills {
                    support_fills.collect_points(&mut object_points);
                }
            }

            object_convex_hulls.push(Polygon { points: convex_hull_points(object_points.clone()).points });

            // Repeat points for each object copy.
            for instance in self.instances_of(object_idx) {
                points.extend(object_points.iter().map(|pt| Point::new(pt.x + instance.shift.x, pt.y + instance.shift.y)));
            }
        }

        // Include the wipe tower.
        points.extend(self.first_layer_wipe_tower_corners());

        // Unless draft shield is enabled, include all brims as well.
        if self.m_config.int("draft_shield") == DraftShield::DsDisabled.to_int() {
            points.extend_from_slice(&step.m_first_layer_convex_hull.points);
        }

        if points.len() < 3 {
            // At least three points required for a convex hull.
            return Ok(());
        }

        self.live.throw_if_canceled().map_err(|e| e.to_string())?;
        let convex_hull = convex_hull_points(points);

        // Skirt may be printed on several layers, having distinct layer heights,
        // but loops must be aligned so can't vary width/spacing
        let initial_layer_print_height = self.skirt_first_layer_height();
        let flow = self.skirt_flow()?;
        let spacing = flow.spacing() as f32;
        let mm3_per_mm = flow.mm3_per_mm().map_err(|e| format!("{e:?}"))?;

        let mut extruders = Vec::new();
        let mut extruders_e_per_mm = Vec::new();
        for extruder_id in self.extruders(false) {
            extruders.push(extruder_id);
            let extruder = Extruder::new(extruder_id, std::sync::Arc::new(self.m_config.clone()), self.m_config.boolean("single_extruder_multi_material"), std::rc::Rc::new(SharedExtrusion::default()));
            extruders_e_per_mm.push(extruder.e_per_mm(mm3_per_mm));
        }

        // Initial offset of the brim inner edge from the object (possible with a support & raft).
        // The skirt will touch the brim if the brim is extruded.
        let scale_ = |v: f64| v / scaling_factor();
        let skirt_distance = self.m_config.float("skirt_distance");
        let min_skirt_length = self.m_config.float("min_skirt_length");
        let skirt_loops = self.m_config.int("skirt_loops") as usize;
        let skirt_type = self.m_config.int("skirt_type");
        let spacing_scaled = scale_(spacing as f64) as f32;
        let arc_tolerance = scale_(0.1) as f32 as f64;
        // One loop around `hull`, and the paths it is printed with.
        let skirt_loop = |hull: &Polygon, distance: f64| -> Option<(Polygon, ExtrusionLoop)> {
            // BBS. skirt_distance is defined as the gap between skirt and outer most brim, so no need to add max_brim_width
            let loops = clipper_utils::offset_polygons_clib_ml(std::slice::from_ref(hull), distance, OffsetJoinType::Round, arc_tolerance);
            let loops = simplify_polygons(&loops, scale_(0.05));
            let outline = loops.into_iter().next()?;
            // Extrude the skirt loop.
            let mut path = ExtrusionPath::new(ExtrusionRole::Skirt);
            path.mm3_per_mm = mm3_per_mm as f32 as f64; // this will be overridden at G-code export time
            path.width = flow.width();
            path.height = initial_layer_print_height as f32 as f64; // this will be overridden at G-code export time
            path.polyline = outline.split_at_first_point();
            Some((outline, ExtrusionLoop::from_path(path, ExtrusionLoopRole::SKIRT)))
        };
        // Draw outlines from outside to inside.
        // Loop while we have less skirts than required or any extruder hasn't reached the min length if any.
        let mut extruded_length = vec![0.0_f64; extruders.len()];
        let mut distance = scale_(skirt_distance - spacing as f64 / 2.0) as f32;
        if skirt_type == SkirtType::StCombined.to_int() {
            let (mut i, mut extruder_idx) = (skirt_loops, 0);
            while i > 0 {
                self.live.throw_if_canceled().map_err(|e| e.to_string())?;
                // Offset the skirt outside.
                distance += spacing_scaled;
                // Generate the skirt centerline.
                let Some((outline, eloop)) = skirt_loop(&convex_hull, distance as f64) else { break };
                step.m_skirt.entities.push(ExtrusionEntityType::Loop(eloop));
                if min_skirt_length > 0.0 {
                    // The skirt length is limited. Sum the total amount of filament length extruded, in mm.
                    extruded_length[extruder_idx] =
                        (outline.length() * scaling_factor()).mul_add(extruders_e_per_mm[extruder_idx], extruded_length[extruder_idx]);
                    if extruded_length[extruder_idx] < min_skirt_length {
                        // Not extruded enough yet with the current extruder. Add another loop.
                        if i == 1 {
                            i += 1;
                        }
                    } else if extruder_idx + 1 < extruders.len() {
                        // Enough extruded with the current extruder. Extrude with the next one,
                        // until the prescribed number of skirt loops is extruded.
                        extruder_idx += 1;
                    }
                } else {
                    // The skirt lenght is not limited, extrude the skirt with the 1st extruder only.
                }
                i -= 1;
            }
        } else {
            step.m_skirt.entities.clear();
        }
        // Brims were generated inside out, reverse to print the outmost contour first.
        step.m_skirt.reverse();

        // Remember the outer edge of the last skirt line extruded as m_skirt_convex_hull.
        let outer = distance + 0.5_f32 * spacing_scaled;
        for poly in clipper_utils::offset_polygons_clib_ml(std::slice::from_ref(&convex_hull), outer as f64, OffsetJoinType::Round, arc_tolerance) {
            step.m_skirt_convex_hull.extend(poly.points);
        }

        if skirt_type == SkirtType::StPerObject.to_int() {
            // BBS
            for (object_idx, hull) in object_convex_hulls.iter().enumerate() {
                let mut object_skirt_distance = scale_(skirt_distance - spacing as f64 / 2.0) as f32 as f64;
                let mut object_skirt = ExtrusionEntityCollection::new();
                extruded_length.fill(0.0);
                let (mut i, mut extruder_idx) = (skirt_loops, 0);
                while i > 0 {
                    object_skirt_distance += spacing_scaled as f64;
                    let Some((outline, eloop)) = skirt_loop(hull, object_skirt_distance as f32 as f64) else { break };
                    object_skirt.entities.push(ExtrusionEntityType::Loop(eloop));
                    if min_skirt_length > 0.0 {
                        extruded_length[extruder_idx] =
                        (outline.length() * scaling_factor()).mul_add(extruders_e_per_mm[extruder_idx], extruded_length[extruder_idx]);
                        if extruded_length[extruder_idx] < min_skirt_length {
                            if i == 1 {
                                i += 1;
                            }
                        } else if extruder_idx + 1 < extruders.len() {
                            extruder_idx += 1;
                        }
                    }
                    i -= 1;
                }
                object_skirt.reverse();
                step.m_object_skirts[object_idx] = object_skirt;
            }
        }
        Ok(())
    }

    /// Print.cpp:3153-3164
    fn finalize_first_layer_convex_hull(&self, step: &mut SkirtBrimStep) -> Result<(), String> {
        let mut points = std::mem::take(&mut step.m_first_layer_convex_hull.points);
        points.extend_from_slice(&step.m_skirt_convex_hull);
        if points.is_empty() {
            // Neither skirt nor brim was extruded. Collect points of printed objects from 1st layer.
            points.extend(self.first_layer_islands()?.into_iter().flat_map(|poly| poly.points));
        }
        points.extend(self.first_layer_wipe_tower_corners());
        step.m_first_layer_convex_hull = convex_hull_points(points);
        Ok(())
    }

    /// Print.cpp:3013-3036
    fn first_layer_islands(&self) -> Result<Vec<Polygon>, String> {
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
                    let covered = crate::fill_base::polygons_covered_by_spacing(&support_fills.entities, scaled_epsilon());
                    object_islands.extend(covered.map_err(|e| format!("{e:?}"))?);
                }
            }
            for instance in self.instances_of(object_idx) {
                for poly in &object_islands {
                    islands.push(poly.translated(instance.shift));
                }
            }
        }
        Ok(islands)
    }

    /// Print.cpp:2243-2246
    pub fn skirt_first_layer_height(&self) -> f64 {
        self.m_config.float("initial_layer_print_height")
    }

    /// Print.cpp:2269-2286
    pub fn skirt_flow(&self) -> Result<Flow, String> {
        skirt_flow(&self.m_config, object_config(self.objects().first().ok_or("the print has no object")?))
    }

    pub fn skirt(&self) -> &ExtrusionEntityCollection {
        &self.m_skirt_brim.m_skirt
    }

    /// `PrintObject::object_skirt()`
    pub fn object_skirt(&self, object_idx: usize) -> &ExtrusionEntityCollection {
        &self.m_skirt_brim.m_object_skirts[object_idx]
    }

    /// `getObjectExtruderMap(print).find(object->id())` (Print.cpp:2390-2411): the filament, from 1, of the walls of the
    /// first layer of an object.
    pub fn object_extruder(&self, object_idx: usize) -> Option<u32> {
        let filaments = self.live.brim_filaments.as_ref()?;
        filaments.objects.iter().find(|(object, _)| *object == object_idx).map(|(_, extruder)| *extruder)
    }

    /// `m_brimMap` of an object
    pub fn brim(&self, object_idx: usize) -> &ExtrusionEntityCollection {
        &self.m_skirt_brim.m_brim_map[object_idx]
    }

    /// `m_supportBrimMap` of an object
    pub fn support_brim(&self, object_idx: usize) -> &ExtrusionEntityCollection {
        &self.m_skirt_brim.m_support_brims[object_idx]
    }

    /// Print.cpp:3539-3547
    pub fn get_model_name(&self) -> String {
        self.model.model_info.as_ref().map_or_else(String::new, |info| info.model_name.clone())
    }

    /// Print.cpp:3549-3555
    pub fn get_plate_number_formatted(&self) -> String {
        format!("{:0>2}", self.get_plate_index() + 1)
    }

    /// PrintApply.cpp:1367-1374 and 1813-1819: the parser `Print::apply()` leaves.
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

pub fn region_key(layerm: &LayerRegion) -> usize {
    layerm as *const LayerRegion as usize
}

pub fn region_perimeters(objects: &[PrintObject]) -> HashMap<usize, ExtrusionEntityCollection> {
    let regions = objects.iter().flat_map(|object| &object.layers).flat_map(|layer| layer.regions());
    regions.map(|layerm| (region_key(layerm), layerm.perimeter_island_collections())).collect()
}

/// The place of the collection of an island's perimeters, or of a fill, in the print. The C++ knows an entity by its
/// address, which here is another one in every [`Print`].
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub struct EntityPlace {
    pub object_idx: usize,
    pub layer_idx: usize,
    pub region_idx: usize,
    pub is_fill: bool,
    pub idx: usize,
}

pub fn entity_places(objects: &[PrintObject], perimeters: &HashMap<usize, ExtrusionEntityCollection>) -> HashMap<usize, EntityPlace> {
    let mut places = HashMap::new();
    for (object_idx, object) in objects.iter().enumerate() {
        for (layer_idx, layer) in object.layers.iter().enumerate() {
            for (region_idx, layerm) in layer.regions().iter().enumerate() {
                for (is_fill, entities) in [(false, &perimeters[&region_key(layerm)]), (true, &layerm.fills)] {
                    for (idx, entity) in entities.entities.iter().enumerate() {
                        if let ExtrusionEntityType::Collection(collection) = entity {
                            let address = &**collection as *const ExtrusionEntityCollection as usize;
                            places.insert(address, EntityPlace { object_idx, layer_idx, region_idx, is_fill, idx });
                        }
                    }
                }
            }
        }
    }
    places
}

/// `m_slicing_params.raft_layers()`. The shared print keeps the number of the layers of a raft it lifted the object by.
pub fn raft_layers(object: &PrintObject) -> usize {
    object.raft_lift.map_or_else(|| object.slicing_parameters().raft_layers(), |(raft_layers, _)| raft_layers)
}

/// Print.cpp:2269-2286 `Flow Print::skirt_flow() const`, with the configuration of the first object.
pub(crate) fn skirt_flow(config: &DynamicPrintConfig, object_config: &DynamicPrintConfig) -> Result<Flow, String> {
    let mut width = config.float_or_percent("initial_layer_line_width");
    if width.value <= 0.0 {
        width = object_config.float_or_percent("line_width");
    }
    // We currently use a random object's support material extruder.
    let support_filament = object_config.int("support_filament") - 1;
    let nozzle_diameter = config.float_at("nozzle_diameter", support_filament as usize) as f32;
    let width = if width.percent { nozzle_diameter as f64 * width.value / 100.0 } else { width.value };
    let first_layer_height = config.float("initial_layer_print_height") as f32;
    Flow::new_from_config_width(FlowRole::Perimeter, width, nozzle_diameter as f64, first_layer_height as f64).map_err(|e| format!("{e:?}"))
}

/// Print.cpp:930-946: the 0-based extruders of the volumes and of the height ranges of an object.
pub(crate) fn model_object_extruders(model_object: &ModelObject, extruders: &mut Vec<u32>) {
    for volume in &model_object.volumes {
        extruders.extend(volume_extruders(volume, model_object).into_iter().map(|extruder| (extruder - 1) as u32));
    }

    // layer range
    for config in model_object.layer_config_ranges.values() {
        if config.has("extruder") {
            // BBS: actually when user doesn't change filament by height range(value is default 0), height range
            // should not save key "extruder".
            let value = config.opt_int("extruder");
            if value > 0 {
                extruders.push((value - 1) as u32);
            }
        }
    }
}

/// Model.cpp:2754-2790 `std::vector<int> ModelVolume::get_extruders() const`, 1-based.
pub(crate) fn volume_extruders(volume: &ModelVolume, object: &ModelObject) -> Vec<i32> {
    if matches!(
        volume.type_(),
        ModelVolumeType::Invalid | ModelVolumeType::NegativeVolume | ModelVolumeType::SupportBlocker | ModelVolumeType::SupportEnforcer
    ) || volume.is_precise_seam()
    {
        return Vec::new();
    }

    // The painted filaments are read from the states of the paint, not from its triangles.
    let (mmuseg_extruders, has_0_extruder) = volume.mmuseg_extruders(|volume| {
        let facets = &volume.mmu_segmentation_facets;
        let used_states = facets.used_states();
        let painted = used_states.iter().enumerate().skip(1).filter(|(_, &used)| used).map(|(idx, _)| idx as i32).collect();
        // Roots that were never painted or split are not serialized and keep the default state 0.
        (painted, used_states[0] || facets.facet_count() < volume.mesh().its.indices.len())
    });
    let mut extruders = mmuseg_extruders.clone();
    if has_0_extruder {
        // extruder_id == 0 means "default", which is equivalent to extruder 1 for statistics.
        let volume_extruder_id = volume.extruder_id(object);
        extruders.push(if volume_extruder_id > 0 { volume_extruder_id } else { 1 });
    }
    extruders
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

/// The box in the type the exported project is written with.
fn geometry_box(bbox: BoundingBox) -> libslic3r::geometry::BoundingBox {
    use libslic3r::geometry::BoundingBox;
    if bbox.defined { BoundingBox::from_points_minmax(bbox.min, bbox.max) } else { BoundingBox::new() }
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

#[cfg(test)]
mod tests {
    use super::*;

    /// The outline of the support jobs' model (Print.cpp:4951-4959): the C++ writes 122.2 for 122.25 and 120.7 for 120.75.
    #[test]
    fn round_to_grid_keeps_the_grid_a_double() {
        let mut poly = Polygon { points: vec![Point::new(122_250_000, 120_750_000), Point::new(125_800_000, 146_640_000)] };
        round_to_grid(&mut poly, 0.1 / 0.000001);
        assert_eq!(poly.points, vec![Point::new(122_200_000, 120_700_000), Point::new(125_800_000, 146_600_000)]);
    }
}
