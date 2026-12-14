//! Snapmaker Orca's `Print.cpp`, `Print.hpp` and `PrintBase.cpp` as the G-code export reads them.
//!
//! The objects, layers and toolpaths are the shared `libslic3r::print::Print`'s. [`Print`] is a view of it that has
//! the engine's own configuration classes and answers under the names of the C++.

use crate::config_access::ConfigAccess;
use crate::extruder::{Extruder, SharedExtrusion};
use crate::gcode::tool_ordering::{ToolOrdering, NO_EXTRUDER};
use crate::print_config::enums::{BrimType, DraftShield, SkirtType};
use libslic3r::bounding_box::{BoundingBox, BoundingBoxf3};
use libslic3r::clipper_utils::{self, OffsetJoinType};
use libslic3r::config::{CfgResult, ConfigEnum, ConfigOption, ConfigOptionInt, ConfigOptionResolver, ConfigOptionString, ConfigOptionStrings, DynamicConfig};
use libslic3r::extrusion_entity::{ExtrusionEntityType, ExtrusionLoop, ExtrusionLoopRole, ExtrusionPath, ExtrusionRole};
use libslic3r::extrusion_entity_collection::ExtrusionEntityCollection;
use libslic3r::flow::{Flow, FlowRole};
use libslic3r::geometry::{convex_hull_points, Point, Polygon, Vec2d, Vec3d};
use libslic3r::layer::{Layer, LayerRegion};
use libslic3r::libslic3r::{sort_remove_duplicates, EPSILON};
use libslic3r::model::{Model, ModelInstance, ModelObject, ModelVolume, ModelVolumeType};
use libslic3r::placeholder_parser::PlaceholderParser;
use libslic3r::print_config::config_def::{print_config_def, DynamicPrintConfig};
use libslic3r::print_config::enums::PrintSequence;
use libslic3r::print_object::PrintObject;
use libslic3r::print_region::PrintRegion;
use libslic3r::libslic3r::scaling_factor;
use std::collections::HashMap;

/// `tlSmooth` (PrintConfig.hpp:249-252 `enum TimelapseType`)
pub const TL_SMOOTH: i32 = 1;

/// `LongRectrationLevel::EnableFilament` (PrintConfig.hpp:151-156)
const LONG_RETRACTION_ENABLE_FILAMENT: i32 = 2;

#[cfg(snap_e)]
#[path = "../../../target/snap-e/replay.rs"]
mod replay;

/// Print.cpp:2780-2809 `Print::export_gcode`. The output path is the command line's, not a template.
pub fn export_gcode(live: &libslic3r::print::Print, output_path: &std::path::Path) -> libslic3r::Result<()> {
    live.set_status(80, "Generating G-code");
    #[cfg(snap_e)]
    replay::apply(live);
    let model = model_with_convex_hulls(live).map_err(libslic3r::Error::Slicing)?;
    let print = Print::new(live, &model).map_err(libslic3r::Error::Slicing)?;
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
    let mut model = live.extruders_model().ok_or("the print has no model")?.clone();
    for volume in model.objects.iter_mut().flat_map(|object| &mut object.volumes) {
        if volume.get_convex_hull_shared_ptr().is_none() {
            volume.calculate_convex_hull();
        }
    }
    Ok(model)
}

/// Print.hpp:724-777 `struct WipeTowerData`
pub struct WipeTowerData {
    /// Filament used by each extruder for the tower, in millimetres.
    pub used_filament: Vec<f32>,
    pub number_of_toolchanges: i32,
}

impl Default for WipeTowerData {
    fn default() -> Self {
        WipeTowerData { used_filament: Vec::new(), number_of_toolchanges: -1 }
    }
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
    /// Print.cpp:4938-4940
    pub fn get_bounding_box(&self) -> BoundingBoxf3 {
        self.model_object.instance_bounding_box_of(self.model_instance, false)
    }

    /// Print.cpp:4942-4950
    pub fn get_convex_hull_2d(&self) -> Polygon {
        let mut poly = self.model_object.convex_hull_2d(&self.model_instance.get_matrix(false, false, false, false));
        // Change the distance threshold of the Douglas-Peucker algorithm to 0.5 millimeter and reduce the number of points
        poly.douglas_peucker(0.5 / scaling_factor());
        // Round coordinates to 0.1mm grid to limit decimal places
        round_to_grid(&mut poly, 0.1 / scaling_factor());
        poly
    }
}

/// MultiPoint.cpp `void MultiPoint::round_to_grid(coord_t grid_size)`
fn round_to_grid(poly: &mut Polygon, grid_size: f64) {
    let grid = grid_size as i64 as f64;
    for point in &mut poly.points {
        point.x = ((point.x as f64 / grid).round() * grid) as i64;
        point.y = ((point.y as f64 / grid).round() * grid) as i64;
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
    /// `LayerRegion::perimeters` of every region of every layer, by the address of the region: a collection for each
    /// island. The shared layer keeps the loops of the islands in one flat list.
    m_perimeters: HashMap<usize, ExtrusionEntityCollection>,
    /// `Print::m_tool_ordering`
    m_tool_ordering: ToolOrdering,
    m_wipe_tower_data: WipeTowerData,
    /// Ordered collections of extrusion paths to build skirt loops, in print coordinates.
    m_skirt: ExtrusionEntityCollection,
    /// `PrintObject::m_skirt` of each object, in the object's frame.
    m_object_skirts: Vec<ExtrusionEntityCollection>,
    /// The brim of each object in print coordinates (`m_brimMap`), and the supports' (`m_supportBrimMap`).
    m_brim_map: Vec<ExtrusionEntityCollection>,
    m_support_brim: ExtrusionEntityCollection,
    /// Convex hull of the 1st layer extrusions.
    /// It encompasses the object extrusions, support extrusions, skirt, brim, wipe tower.
    /// It does NOT encompass user extrusions generated by custom G-code, therefore it does NOT encompass the initial
    /// purge line.
    m_first_layer_convex_hull: Polygon,
    m_skirt_convex_hull: Vec<Point>,
}

impl<'a> Print<'a> {
    pub fn new(live: &'a libslic3r::print::Print, model: &'a Model) -> Result<Self, String> {
        let settings = live.raw_settings.as_ref().ok_or("the print has no settings")?;
        let m_full_print_config = libslic3r::print::full_print_config_from_settings(settings);
        let mut m_config = live.config().engine_options.get().clone();
        let mut m_filament_overrides = DynamicPrintConfig::default();
        print_config_diffs(&mut m_config, &m_full_print_config, &mut m_filament_overrides).map_err(|e| e.to_string())?;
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

        let mut this = Print {
            live,
            model,
            m_default_object_config: class("PrintObjectConfig"),
            m_default_region_config: class("PrintRegionConfig"),
            m_config,
            m_full_print_config,
            m_filament_overrides,
            instances,
            m_perimeters: region_perimeters(live.objects()),
            m_tool_ordering: ToolOrdering::default(),
            m_wipe_tower_data: WipeTowerData::default(),
            m_skirt: ExtrusionEntityCollection::new(),
            m_object_skirts: vec![ExtrusionEntityCollection::new(); live.objects().len()],
            m_brim_map: Vec::new(),
            m_support_brim: ExtrusionEntityCollection::new(),
            m_first_layer_convex_hull: Polygon::default(),
            m_skirt_convex_hull: Vec::new(),
        };
        this.process_wipe_tower()?;
        this.process_skirt_brim()?;
        Ok(this)
    }

    /// Print.cpp:2621-2633, the step `psWipeTower` of `Print::process()`
    fn process_wipe_tower(&mut self) -> Result<(), String> {
        if self.has_wipe_tower() {
            self._make_wipe_tower()?;
        } else if self.m_config.int("print_sequence") != PrintSequence::ByObject.to_int() {
            // Initialize the tool ordering, so it could be used by the G-code preview slider for planning tool changes and
            // filament switches.
            self.m_tool_ordering = ToolOrdering::new(self, NO_EXTRUDER, false);
            if self.m_tool_ordering.empty() || self.m_tool_ordering.last_extruder() == NO_EXTRUDER {
                return Err("The print is empty. The model is not printable with current print settings.".to_string());
            }
        }
        Ok(())
    }

    fn _make_wipe_tower(&mut self) -> Result<(), String> {
        Err("the prime tower is being ported".to_string())
    }

    pub fn wipe_tower_data(&self) -> &WipeTowerData {
        &self.m_wipe_tower_data
    }

    pub fn tool_ordering(&self) -> &ToolOrdering {
        &self.m_tool_ordering
    }

    /// `LayerRegion::perimeters`, a collection for each island.
    pub fn perimeters(&self, layerm: &LayerRegion) -> &ExtrusionEntityCollection {
        &self.m_perimeters[&region_key(layerm)]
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

    /// Print.cpp:908-943. Returns 0-based indices of used extruders.
    pub fn object_extruders(&self) -> Vec<u32> {
        let mut extruders: Vec<u32> = Vec::new();
        if self.objects().is_empty() {
            return extruders;
        }

        // Orca: Collect extruders from all regions.
        let has_brim = self.has_brim();
        for idx in 0..self.num_print_regions() {
            self.collect_object_printing_extruders(region_config(self.get_print_region(idx)), has_brim, &mut extruders);
        }

        for instance in &self.instances {
            let model_object = instance.model_object;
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
            self.collect_object_printing_extruders(region_config(region), has_brim, &mut extruders);
        }
        for instance in self.instances_of(object_idx) {
            for volume in &instance.model_object.volumes {
                extruders.extend(volume_extruders(volume, instance.model_object).into_iter().map(|extruder| (extruder - 1) as u32));
            }
        }
        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// PrintRegion.cpp:77-92
    fn collect_object_printing_extruders(&self, config: &DynamicPrintConfig, has_brim: bool, object_extruders: &mut Vec<u32>) {
        // These checks reflect the same logic used in the GUI for enabling/disabling extruder selection fields.
        let num_extruders = self.m_config.floats("filament_diameter").len() as i32;
        let mut emplace_extruder = |extruder_id: i32| {
            let i = 0.max(extruder_id - 1);
            object_extruders.push(if i >= num_extruders { 0 } else { i as u32 });
        };
        if config.int("wall_loops") > 0 || has_brim {
            emplace_extruder(config.int("wall_filament"));
        }
        if config.float("sparse_infill_density") > 0.0 {
            emplace_extruder(config.int("sparse_infill_filament"));
        }
        if config.int("top_shell_layers") > 0 || config.int("bottom_shell_layers") > 0 {
            emplace_extruder(config.int("solid_infill_filament"));
        }
    }

    /// Print.cpp:945-981. Returns 0-based indices of used extruders.
    pub fn support_material_extruders(&self) -> Vec<u32> {
        let mut extruders: Vec<u32> = Vec::new();
        let mut support_uses_current_extruder = false;
        let num_extruders = self.m_config.floats("filament_diameter").len() as u32;

        for object in self.objects() {
            if object_has_support_material(object) {
                for key in ["support_filament", "support_interface_filament"] {
                    let filament = object_config(object).int(key);
                    if filament == 0 {
                        support_uses_current_extruder = true;
                    } else {
                        let i = filament as u32 - 1;
                        extruders.push(if i >= num_extruders { 0 } else { i });
                    }
                }
            }
        }

        if support_uses_current_extruder {
            // Add all object extruders to the support extruders as it is not know which one will be used to print supports.
            extruders.extend(self.object_extruders());
        }

        sort_remove_duplicates(&mut extruders);
        extruders
    }

    /// Print.cpp:983-1026. Returns 0-based indices of used extruders.
    pub fn extruders(&self, conside_custom_gcode: bool) -> Vec<u32> {
        let mut extruders = self.object_extruders();
        extruders.extend(self.support_material_extruders());
        sort_remove_duplicates(&mut extruders);

        if conside_custom_gcode {
            let num_filaments = self.m_config.strings("filament_colour").len() as i32;
            if let Some(info) = self.model.plates_custom_gcodes.get(&self.model.curr_plate_index) {
                for item in &info.gcodes {
                    if item.gcode_type == libslic3r::custom_g_code::Type::ToolChange && item.extruder <= num_filaments {
                        extruders.push((item.extruder - 1) as u32);
                    }
                }
            }
        }

        // The wipe tower extruder can also be set. When the wipe tower is enabled and it will be generated,
        // append its extruder into the list too.
        let wipe_tower_filament = self.m_config.int("wipe_tower_filament");
        if self.has_wipe_tower() && wipe_tower_filament != 0 && extruders.len() > 1 {
            extruders.push((wipe_tower_filament - 1) as u32); // the config value is 1-based
        }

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

    /// Print.cpp:1058-1064
    pub fn has_infinite_skirt(&self) -> bool {
        self.m_config.int("draft_shield") == DraftShield::DsEnabled.to_int() && self.m_config.int("skirt_loops") > 0
    }

    /// Print.cpp:1066-1069
    pub fn has_skirt(&self) -> bool {
        self.m_config.int("skirt_height") > 0
    }

    /// Print.cpp:1071-1074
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

    /// Print.cpp:2279-2286
    pub fn has_support_material(&self) -> bool {
        self.objects().iter().any(object_has_support_material)
    }

    /// Print.cpp:3157-3166
    pub fn has_wipe_tower(&self) -> bool {
        if self.m_config.boolean("enable_prime_tower") {
            if self.enable_timelapse_print() {
                return true;
            }
            return !self.m_config.boolean("spiral_mode") && self.m_config.floats("filament_diameter").len() > 1;
        }
        false
    }

    /// Print.cpp:3202-3205
    pub fn enable_timelapse_print(&self) -> bool {
        self.m_config.int("timelapse_type") == TL_SMOOTH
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

    /// Print.cpp:2637-2718, the step `psSkirtBrim` of `Print::process()`. The brim itself is the live print's.
    fn process_skirt_brim(&mut self) -> Result<(), String> {
        self.m_skirt.entities.clear();
        self.m_skirt_convex_hull.clear();
        self.m_first_layer_convex_hull.points.clear();
        let draft_shield = self.m_config.int("draft_shield") != DraftShield::DsDisabled.to_int();

        if self.has_skirt() && draft_shield {
            // In case that draft shield is active, generate skirt first so brim
            // can be trimmed to make room for it.
            self._make_skirt()?;
        }

        // BBS: m_brimMap and m_supportBrimMap are used instead of m_brim to generate brim of objs and supports seperately
        self.m_first_layer_convex_hull.points.clear();
        self.m_brim_map = vec![ExtrusionEntityCollection::new(); self.objects().len()];
        if self.has_brim() {
            for (object_idx, instance) in self.instances.iter().enumerate() {
                let mut brim = self.live.object_brim(object_idx).clone();
                translate_collection(&mut brim, instance.shift);
                self.m_brim_map[object_idx] = brim;
            }
            let mut support_brim = self.live.support_brim().clone();
            if let Some(instance) = self.instances.first() {
                translate_collection(&mut support_brim, instance.shift);
            }
            self.m_support_brim = support_brim;
            #[cfg(snap_e)]
            if let Some(brims) = replay::brims() {
                self.m_brim_map.iter_mut().for_each(|brim| brim.entities.clear());
                for (object_idx, brim) in brims {
                    self.m_brim_map[object_idx] = brim;
                }
            }
            let mut islands = self.first_layer_islands();
            for poly_ex in self.live.brim_islands_area() {
                let mut poly_ex = poly_ex.clone();
                poly_ex.douglas_peucker(scaled_resolution());
                islands.push(poly_ex);
            }
            // Only the hull of the union is read, which is the hull of its parts.
            self.m_first_layer_convex_hull.points.extend(islands.into_iter().flat_map(|poly| poly.points));
        }

        if self.has_skirt() && !draft_shield {
            // In case that draft shield is NOT active, generate skirt now.
            // It will be placed around the brim, so brim has to be ready.
            self._make_skirt()?;
        }

        self.finalize_first_layer_convex_hull();
        Ok(())
    }

    /// Print.cpp:2797-3001
    fn _make_skirt(&mut self) -> Result<(), String> {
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
            points.extend_from_slice(&self.m_first_layer_convex_hull.points);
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
                self.m_skirt.entities.push(ExtrusionEntityType::Loop(eloop));
                if min_skirt_length > 0.0 {
                    // The skirt length is limited. Sum the total amount of filament length extruded, in mm.
                    extruded_length[extruder_idx] += outline.length() * scaling_factor() * extruders_e_per_mm[extruder_idx];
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
            self.m_skirt.entities.clear();
        }
        // Brims were generated inside out, reverse to print the outmost contour first.
        self.m_skirt.reverse();

        // Remember the outer edge of the last skirt line extruded as m_skirt_convex_hull.
        let outer = distance + 0.5_f32 * spacing_scaled;
        for poly in clipper_utils::offset_polygons_clib_ml(std::slice::from_ref(&convex_hull), outer as f64, OffsetJoinType::Round, arc_tolerance) {
            self.m_skirt_convex_hull.extend(poly.points);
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
                        extruded_length[extruder_idx] += outline.length() * scaling_factor() * extruders_e_per_mm[extruder_idx];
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
                self.m_object_skirts[object_idx] = object_skirt;
            }
        }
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

    /// Print.cpp:3029-3062
    fn first_layer_wipe_tower_corners(&self) -> Vec<Point> {
        Vec::new()
    }

    /// Print.cpp:2234-2237
    pub fn skirt_first_layer_height(&self) -> f64 {
        self.m_config.float("initial_layer_print_height")
    }

    /// Print.cpp:2260-2277
    pub fn skirt_flow(&self) -> Result<Flow, String> {
        let object = self.objects().first().ok_or("the print has no object")?;
        let mut width = self.m_config.float_or_percent("initial_layer_line_width");
        if width.value <= 0.0 {
            width = object_config(object).float_or_percent("line_width");
        }
        // We currently use a random object's support material extruder.
        let support_filament = object_config(object).int("support_filament") - 1;
        let nozzle_diameter = self.m_config.float_at("nozzle_diameter", support_filament as usize) as f32;
        let width = if width.percent { nozzle_diameter as f64 * width.value / 100.0 } else { width.value };
        Flow::new_from_config_width(FlowRole::Perimeter, width, nozzle_diameter as f64, self.skirt_first_layer_height() as f32 as f64).map_err(|e| format!("{e:?}"))
    }

    pub fn skirt(&self) -> &ExtrusionEntityCollection {
        &self.m_skirt
    }

    /// `PrintObject::object_skirt()`
    pub fn object_skirt(&self, object_idx: usize) -> &ExtrusionEntityCollection {
        &self.m_object_skirts[object_idx]
    }

    /// `m_brimMap` of an object
    pub fn brim(&self, object_idx: usize) -> &ExtrusionEntityCollection {
        &self.m_brim_map[object_idx]
    }

    pub fn support_brim(&self) -> &ExtrusionEntityCollection {
        &self.m_support_brim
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

/// PrintApply.cpp `print_config_diffs()`: `m_config` gets `new_full_config`'s values with the retraction values of
/// the filaments over the printer's, which are kept in `filament_overrides` too.
fn print_config_diffs(config: &mut DynamicPrintConfig, new_full_config: &DynamicPrintConfig, filament_overrides: &mut DynamicPrintConfig) -> CfgResult<()> {
    let filament_level = new_full_config.int("enable_long_retraction_when_cut") == LONG_RETRACTION_ENABLE_FILAMENT;
    for opt_key in print_config_def().extruder_retract_keys() {
        if !config.has(opt_key) {
            continue;
        }
        let (Some(opt_new), Some(opt_new_filament)) = (new_full_config.option(opt_key), new_full_config.option(&format!("filament_{opt_key}"))) else {
            continue;
        };
        if opt_new_filament.is_nil() {
            continue;
        }
        let when_cut = opt_key == "long_retractions_when_cut" || opt_key == "retraction_distances_when_cut";
        if when_cut && !filament_level {
            continue;
        }
        let mut opt_copy = ConfigOption::clone(opt_new);
        opt_copy.apply_override(opt_new_filament, &mut Vec::new())?;
        config.set_key_value(opt_key, ConfigOption::clone(&*opt_copy));
        filament_overrides.set_key_value(opt_key, opt_copy);
    }
    Ok(())
}

fn region_key(layerm: &LayerRegion) -> usize {
    layerm as *const LayerRegion as usize
}

fn region_perimeters(objects: &[PrintObject]) -> HashMap<usize, ExtrusionEntityCollection> {
    let regions = objects.iter().flat_map(|object| &object.layers).flat_map(|layer| layer.regions());
    regions.map(|layerm| (region_key(layerm), layerm.perimeter_island_collections())).collect()
}

/// `m_slicing_params.raft_layers()`. The shared print keeps the number of the layers of a raft it lifted the object by.
pub fn raft_layers(object: &PrintObject) -> usize {
    object.raft_lift.map_or_else(|| object.slicing_parameters().raft_layers(), |(raft_layers, _)| raft_layers)
}

/// Model.cpp:2699-2737 `std::vector<int> ModelVolume::get_extruders() const`, 1-based.
fn volume_extruders(volume: &ModelVolume, object: &ModelObject) -> Vec<i32> {
    if matches!(
        volume.type_(),
        ModelVolumeType::Invalid | ModelVolumeType::NegativeVolume | ModelVolumeType::SupportBlocker | ModelVolumeType::SupportEnforcer
    ) {
        return Vec::new();
    }

    let mut extruders = Vec::new();
    let mut has_0_extruder = true;
    if !volume.mmu_segmentation_facets.is_empty() {
        let mut its_per_type = Vec::new();
        volume.mmu_segmentation_facets.get_facets_per_type(volume.mesh(), &mut its_per_type);
        extruders.extend(its_per_type.iter().enumerate().skip(1).filter(|(_, its)| !its.indices.is_empty()).map(|(idx, _)| idx as i32));
        has_0_extruder = its_per_type.first().is_none_or(|its| !its.indices.is_empty());
    }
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

/// Print.cpp:2356-2379 `BoundingBox PrintObject::get_first_layer_bbox(float& a, float& layer_height, std::string& name)`,
/// the box alone, for an object without a brim.
pub fn get_first_layer_bbox(instance: &PrintInstance<'_>) -> BoundingBox {
    let mut bbox = BoundingBox::new();
    if let Some(layer) = instance.print_object.layers.first() {
        // only work for object with single instance
        for expoly in &layer.lslices {
            let mut bb = BoundingBox::new_from_points_slice(&expoly.contour.points);
            bb.translate(instance.shift.x as f64, instance.shift.y as f64);
            bbox.merge_bb(&bb);
        }
    }
    bbox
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
