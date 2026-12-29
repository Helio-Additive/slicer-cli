//! src/cli_plate_arrange.cpp and src/cli_filament_map.cpp: the plate's bed check before its slice.

use super::cli_load_slice_inputs::{PrinterShape, ProjectMerge};
use super::{cli_bed_fit, cli_bed_size_text, cli_mm_text, emit_slicer_event, BedArrangement, DynamicPrintConfig, PostSliceRefusal};
use crate::bounding_box::{BoundingBoxf, BoundingBoxf3};
use crate::build_volume::{BuildVolume, ObjectState};
use crate::config::{ConfigOptionFloatsNullable, ConfigOptionPoints, ConfigOptionPointsGroups, ConfigOptionResolver};
use crate::geometry::{Vec2d, Vec3d};
use crate::libslic3r::EPSILON;
use crate::model::{GlobalFeatureFilaments, Model, ModelInstanceEPrintVolumeState, ModelObject};
use crate::utils::{CLI_FILAMENT_CAN_NOT_MAP, CLI_NO_SUITABLE_OBJECTS, CLI_OBJECTS_PARTLY_INSIDE};

/// src/cli_plate_arrange.cpp:46-51 `object_world_bbox`.
pub(super) fn object_world_bbox(object: &ModelObject) -> BoundingBoxf3 {
    let mut bbox = BoundingBoxf3::new();
    for i in 0..object.instances.len() {
        bbox.merge_bb(&object.instance_bounding_box(i, false));
    }
    bbox
}

/// src/cli_plate_arrange.cpp:53-56 `object_size_text`.
fn object_size_text(bbox: &BoundingBoxf3) -> String {
    let size = bbox.size();
    format!("{} x {} x {} mm", cli_mm_text(size.x), cli_mm_text(size.y), cli_mm_text(size.z))
}

/// The prime tower of a plate as the engine's front end estimates it (cli_plate_arrange.cpp `downward_plate_bbox`), for the
/// objects of the plate wherever they stand.
pub struct PrimeTowerBox {
    /// Where the tower stands on the plate, with the brim where the engine counts it.
    pub bbox: BoundingBoxf3,
    /// A rib wall sizes the tower by its volume alone.
    pub rib_wall: bool,
    /// The setting that states the volume of a filament change.
    pub volume_setting: &'static str,
    /// Whether the engine prints it without a check of the toolpaths against the bed after the slice.
    pub told_after_slice: bool,
}

/// The bed a tower is estimated on.
pub struct TowerBed {
    pub plate_box: BoundingBoxf3,
    pub exclude_boxes: Vec<BoundingBoxf>,
    /// The extruders of the machine whose tower is estimated and whether its hotends count as extruders; `None` for the printer of the
    /// settings.
    pub target: Option<(i32, bool)>,
    /// A smooth timelapse (`--enable-timelapse`) prints a tower for one filament too.
    pub smooth_timelapse: bool,
}

impl TowerBed {
    /// The bed of the printer: an object off it does not count.
    fn of_printer(config: &DynamicPrintConfig) -> Self {
        Self { plate_box: bed_box(config), exclude_boxes: super::cli_arrange_exclude_boxes(config), target: None, smooth_timelapse: false }
    }

    /// The bed grown to hold every object, wherever it stands.
    fn of_every_object(config: &DynamicPrintConfig, model: &Model) -> Self {
        Self { plate_box: box_of_bed_and_objects(config, model), exclude_boxes: Vec::new(), target: None, smooth_timelapse: false }
    }
}

/// cli_result_json.hpp:41-42 `tower_misfit` and `tower_exceeds_bed`: why the prime tower of the plate cannot fit its bed, its size
/// and the settings that change it. Empty when it fits, or when the plate prints none.
#[derive(Debug, Clone, Default)]
pub struct PrimeTowerMisfit {
    pub sentence: String,
    /// It is larger than the bed itself, whatever stands beside it, and no check after the slice says so.
    pub told_after_slice: bool,
}

impl PrimeTowerMisfit {
    /// The sentence, or `advice` where the tower fits.
    pub fn advice_or<'a>(&'a self, advice: &'a str) -> &'a str {
        if self.sentence.is_empty() { advice } else { &self.sentence }
    }
}

/// The box of the plate's objects, wherever they stand.
fn objects_box(model: &Model) -> BoundingBoxf3 {
    let mut objects_box = BoundingBoxf3::new();
    for object in &model.objects {
        objects_box.merge_bb(&object_world_bbox(object));
    }
    objects_box
}

/// The part of `downward_plate_bbox` that the engines share: whether the plate can print a tower. `by_object`: the plate's own
/// print sequence.
fn plate_may_have_a_tower(model: &Model, config: &DynamicPrintConfig, by_object: bool) -> bool {
    let placed = |key: &str| config.option(key).and_then(|opt| opt.as_vector_base()).is_some_and(|values| values.size() > 0);
    if !placed("wipe_tower_x") || !placed("wipe_tower_y") || !config.option("enable_prime_tower").is_some_and(|opt| opt.get_bool().unwrap_or(false)) {
        return false;
    }
    let printable = model.objects.iter().flat_map(|object| &object.instances).filter(|instance| instance.printable).count();
    printable > 0 && !(by_object && printable > 1)
}

/// Whether the settings print the objects one by one.
pub(super) fn prints_by_object(config: &DynamicPrintConfig) -> bool {
    config.option("print_sequence").and_then(|opt| opt.get_int().ok()) == Some(crate::print_config::PrintSequence::ByObject as i32)
}

/// src/cli_plate_arrange.cpp:235-237: `--enable-timelapse` with a smooth `timelapse_type`.
fn is_smooth_timelapse(config: &DynamicPrintConfig, enable_timelapse: bool) -> bool {
    enable_timelapse && config.option("timelapse_type").and_then(|opt| opt.get_int().ok()) == Some(crate::print_config::enums::TimelapseType::TlSmooth as i32)
}

/// The box of the plate's objects with its prime tower, and whether it has one (cli_plate_arrange.cpp:200-335
/// `downward_plate_bbox`). `target`: as in [`TowerBed::target`].
pub(super) fn downward_plate_bbox(
    model: &Model, config: &DynamicPrintConfig, plate_index: usize, by_object: bool, enable_timelapse: bool, target: Option<(i32, bool)>,
) -> (BoundingBoxf3, bool) {
    let mut bbox = objects_box(model);
    if !plate_may_have_a_tower(model, config, by_object) {
        return (bbox, false);
    }
    let bed = TowerBed { target, smooth_timelapse: is_smooth_timelapse(config, enable_timelapse), ..TowerBed::of_printer(config) };
    let tower = crate::engine::engine().front_end_prime_tower_box(model, config, plate_index, &bed);
    let Some(tower) = tower else { return (bbox, false) };
    // A box of two points on one height is defined only when merged.
    bbox.merge_point(tower.bbox.min);
    bbox.merge_point(tower.bbox.max);
    (bbox, true)
}

/// src/cli_plate_arrange.cpp:440-472 `new_bed_shrink`: 0 the same bed (or no bed known), 1 a larger one, 2 a smaller one or another
/// exclusion area.
fn new_bed_shrink(old: &PrinterShape, new: &PrinterShape) -> i32 {
    let known = |old: i32, new: i32| if old > 0 { old } else { new };
    let (width, depth, height) = (known(old.width, new.width), known(old.depth, new.depth), known(old.height, new.height));
    if width <= 0 || depth <= 0 || height <= 0 {
        return 0;
    }
    if width > new.width || depth > new.depth || height > new.height {
        2
    } else if width < new.width || depth < new.depth {
        1
    } else if !new.exclude_area.is_empty() && new.exclude_area != old.exclude_area {
        2
    } else {
        0
    }
}

/// src/cli_plate_arrange.cpp:474-600 `move_to_new_bed`: a project moved onto a printer with another bed (translate_models,
/// BambuStudio.cpp 4497-4644; OrcaSlicer.cpp 3885-3980). On a larger bed the plate keeps its place around the bed's centre; on a
/// smaller one, or where only the exclusion area differs, the objects and the tower are centred on it, or on the area both nozzles
/// reach. `model` holds the plate's objects in the plate's own frame. Returns `shrink_to_new_bed` and the offset.
///
/// Bambu Studio, whose front end also puts the towers of a project inside the plate, moves only on a change of printer.
pub(super) fn move_to_new_bed(
    model: &Model, config: &DynamicPrintConfig, merge: &ProjectMerge, printer_changed: bool, plate_index: usize, by_object: bool, enable_timelapse: bool,
) -> (i32, Vec2d) {
    let still = Vec2d::new(0., 0.);
    if super::cli_arrange_points(config, "printable_area").len() < 4 {
        return (0, still);
    }
    let bambu = crate::engine::engine().front_end_puts_towers_inside_plate();
    let (old, new) = (&merge.project_printer, (merge.shape_of)(config));
    let shrink = new_bed_shrink(old, &new);
    if if bambu { !printer_changed } else { shrink == 0 } {
        return (shrink, still);
    }
    // The area every nozzle reaches (BambuStudio.cpp 4250-4277; OrcaSlicer.cpp 3662-3689): a box of whole numbers.
    let (mut shared_center, mut shared_size) = ((0i64, 0i64), (0i64, 0i64));
    let areas = config.option("extruder_printable_area").and_then(|o| o.as_any().downcast_ref::<ConfigOptionPointsGroups>());
    let heights = config.option("extruder_printable_height").and_then(|o| o.as_any().downcast_ref::<ConfigOptionFloatsNullable>());
    if let (Some(areas), Some(heights)) = (areas, heights) {
        if !areas.values.is_empty() && areas.values.len() == heights.values.len() {
            let (mut min, mut max) = ((0i64, 0i64), (new.width as i64, new.depth as i64));
            for shape in &areas.values {
                // `Point(double, double)`: std::lrint in Bambu Studio's Point.hpp, std::round in OrcaSlicer's.
                let whole = |v: f64| if bambu { v.round_ties_even() } else { v.round() } as i64;
                let xs = || shape.iter().map(|p| whole(p.x));
                let ys = || shape.iter().map(|p| whole(p.y));
                min = (min.0.max(xs().min().unwrap_or(0)), min.1.max(ys().min().unwrap_or(0)));
                max = (max.0.min(xs().max().unwrap_or(0)), max.1.min(ys().max().unwrap_or(0)));
            }
            shared_size = (max.0 - min.0, max.1 - min.1);
            shared_center = ((min.0 + max.0) / 2, (min.1 + max.1) / 2);
        }
    }
    let (width, depth) = (new.width as f64, new.depth as f64);
    let exclude = match &new.exclude_area[..] {
        [first, _, third, _, ..] => Vec2d::new(third.x - first.x, third.y - first.y),
        _ => still,
    };
    let (bbox, has_wipe_tower) = downward_plate_bbox(model, config, plate_index, by_object, enable_timelapse, None);
    let (size, center) = (bbox.size(), bbox.center());
    let offset = match shrink {
        1 => {
            let old_size = |old: i32, new: i32| if old > 0 { old } else { new } as f64;
            Vec2d::new(width / 2. - old_size(old.width, new.width) / 2., depth / 2. - old_size(old.depth, new.depth) / 2.)
        }
        2 => {
            const DOWNWARD_CHECK_MARGIN: i32 = 10; // BambuStudio.hpp 20
            let place = |shared: i64, bed: f64, exclude: f64, size: f64| {
                let middle = (bed + exclude) / 2.;
                if shared != 0 {
                    shared as f64
                } else if exclude > 0. && size > bed - exclude {
                    bed / 2.
                } else if exclude > 0. && bambu && size <= bed - exclude - DOWNWARD_CHECK_MARGIN as f64 {
                    middle - (DOWNWARD_CHECK_MARGIN / 2) as f64
                } else {
                    middle
                }
            };
            Vec2d::new(place(shared_center.0, width, exclude.x, size.x) - center.x, place(shared_center.1, depth, exclude.y, size.y) - center.y)
        }
        // The same bed: a plate whose objects and tower fit the shared area is centred on it (BambuStudio.cpp 4584-4620).
        _ if bambu && shared_center.0 != 0 && shared_size.0 > 0 && shared_size.1 > 0 && has_wipe_tower
            && size.x <= shared_size.0 as f64
            && size.y <= shared_size.1 as f64 =>
        {
            Vec2d::new(shared_center.0 as f64 - center.x, shared_center.1 as f64 - center.y)
        }
        _ => still,
    };
    (shrink, offset)
}

/// The printable area up to the printable height.
fn bed_box(config: &DynamicPrintConfig) -> BoundingBoxf3 {
    let bed = BoundingBoxf::new_from_points_slice(&super::cli_arrange_points(config, "printable_area"));
    let height = config.option("printable_height").and_then(|opt| opt.get_float().ok()).unwrap_or(0.);
    BoundingBoxf3::new_from_points(Vec3d::new(bed.min.x, bed.min.y, 0.), Vec3d::new(bed.max.x, bed.max.y, height))
}

/// The bed a tower is measured on: the printable area, grown to hold every object, wherever it stands.
pub fn box_of_bed_and_objects(config: &DynamicPrintConfig, model: &Model) -> BoundingBoxf3 {
    let mut plate_box = bed_box(config);
    plate_box.merge_bb(&objects_box(model).inflated(1.));
    plate_box
}

/// `downward_plate_bbox` of Bambu Studio's build, from the filaments on (cli_plate_arrange.cpp:239-318).
pub fn bambu_prime_tower_box(model: &Model, config: &DynamicPrintConfig, plate_index: usize, bed: &TowerBed) -> Option<PrimeTowerBox> {
    let filaments = super::arrange_plate_extruders_of_plate(model, config, plate_index).len() as i32;
    if filaments <= 1 && !bed.smooth_timelapse {
        return None;
    }
    let float = |key: &str| super::cli_arrange_opt(config, key).and_then(|opt| opt.get_float().ok()).unwrap_or(0.);
    let boolean = |key: &str| config.option(key).and_then(|opt| opt.get_bool().ok());
    let place = |key: &str| super::cli_arrange_get_at(&super::cli_arrange_floats(super::cli_arrange_opt(config, key)), plate_index) as f32;
    let (wipe_x, wipe_y) = (place("wipe_tower_x"), place("wipe_tower_y"));
    let mut brim_width = float("prime_tower_brim_width") as f32;
    if brim_width < 0. {
        let top = model.objects.iter().map(|object| object_world_bbox(object).max.z).fold(f64::NEG_INFINITY, f64::max);
        brim_width = crate::gcode::wipe_tower::WipeTower::get_auto_brim_by_height(top as f32);
    }
    let volumes = super::cli_arrange_floats(super::cli_arrange_opt(config, "filament_prime_volume"));
    let volume = if volumes.is_empty() { 0. } else { crate::utils::get_max_element(&volumes) };
    let mut extruder_count = config.option("nozzle_diameter").and_then(|opt| opt.as_vector_base()).map_or(1, |nozzles| nozzles.size().max(1) as i32);
    let mut of_target = None;
    if let Some((extruders, hotend_as_extruder)) = bed.target {
        extruder_count = extruders;
        let mut config = config.clone();
        config.set_key_value("handle_hotend_as_extruder", Box::new(crate::config::ConfigOptionBool::with_value(hotend_as_extruder)));
        of_target = Some(config);
    }
    let config = of_target.as_ref().unwrap_or(config);
    let tower = super::cli_arrange_estimate_wipe_tower_size(
        model,
        config,
        float("prime_tower_width"),
        volume,
        extruder_count,
        filaments,
        boolean("enable_wrapping_detection").unwrap_or(false),
        Some(&bed.plate_box),
        &bed.exclude_boxes,
        true,
        &[],
    );
    Some(PrimeTowerBox {
        bbox: BoundingBoxf3::new_from_points(
            Vec3d::new((wipe_x - brim_width) as f64, (wipe_y - brim_width) as f64, 0.),
            Vec3d::new(wipe_x as f64 + tower.x + brim_width as f64, wipe_y as f64 + tower.y + brim_width as f64, 0.),
        ),
        rib_wall: boolean("prime_tower_rib_wall").unwrap_or(true),
        volume_setting: "filament_prime_volume",
        told_after_slice: false,
    })
}

/// src/cli_plate_arrange.cpp:335-373 `tower_has_room`: whether the tower has a place on the bed beside or between the objects,
/// kept as they stand to each other and moved together into a corner of the bed. A box that has a place has one against the
/// bed's or an object's edges.
fn tower_has_room(model: &Model, objects_box: &BoundingBoxf3, tower: Vec2d, bed: Vec2d) -> bool {
    let boxes: Vec<BoundingBoxf3> =
        model.objects.iter().flat_map(|object| (0..object.instances.len()).map(|i| object.instance_bounding_box(i, false))).collect();
    let spare = Vec2d::new(bed.x - objects_box.size().x, bed.y - objects_box.size().y);
    for corner_x in [0., spare.x] {
        for corner_y in [0., spare.y] {
            let (move_x, move_y) = (corner_x - objects_box.min.x, corner_y - objects_box.min.y);
            // The objects of a grid share their edges.
            let places = |edges: &mut dyn Iterator<Item = f64>| {
                let mut places: Vec<f64> = std::iter::once(0.).chain(edges).collect();
                places.sort_by(f64::total_cmp);
                places.dedup();
                places
            };
            let xs = places(&mut boxes.iter().map(|b| b.max.x + move_x));
            let ys = places(&mut boxes.iter().map(|b| b.max.y + move_y));
            for &x in &xs {
                for &y in &ys {
                    let meets = |b: &BoundingBoxf3| {
                        x < b.max.x + move_x - EPSILON && x + tower.x > b.min.x + move_x + EPSILON && y < b.max.y + move_y - EPSILON && y + tower.y > b.min.y + move_y + EPSILON
                    };
                    if x + tower.x <= bed.x + EPSILON && y + tower.y <= bed.y + EPSILON && !boxes.iter().any(meets) {
                        return true;
                    }
                }
            }
        }
    }
    false
}

/// src/cli_plate_arrange.cpp:375-430 `prime_tower_misfit`: why the plate's prime tower cannot fit its bed: larger than the bed, or
/// no room beside objects that fit the bed themselves.
///
/// Gate PRIME_TOWER_MISFIT (faithful). `=0`: the refusals blame the objects, as before.
pub(super) fn prime_tower_misfit(model: &Model, config: &DynamicPrintConfig, plate_index: usize, enable_timelapse: bool) -> PrimeTowerMisfit {
    let none = PrimeTowerMisfit::default();
    let area = super::cli_arrange_points(config, "printable_area");
    if area.len() < 3 || !crate::faithful_gate("PRIME_TOWER_MISFIT") {
        return none;
    }
    if !plate_may_have_a_tower(model, config, prints_by_object(config)) {
        return none;
    }
    let objects_box = objects_box(model);
    let bed = TowerBed { smooth_timelapse: is_smooth_timelapse(config, enable_timelapse), ..TowerBed::of_every_object(config, model) };
    let Some(tower_box) = crate::engine::engine().front_end_prime_tower_box(model, config, plate_index, &bed) else { return none };
    let bed = BoundingBoxf::new_from_points_slice(&area).size();
    let tower = tower_box.bbox.size();
    let mut tower = Vec2d::new(tower.x, tower.y);
    let objects = objects_box.size();
    // The engines print the tower turned by this angle; the estimate above leaves it out.
    let angle = config.option("wipe_tower_rotation_angle").and_then(|opt| opt.get_float().ok()).unwrap_or(0.);
    if angle != 0. {
        let turn = crate::geometry::deg2rad(angle);
        let (cos, sin) = (turn.cos().abs(), turn.sin().abs());
        tower = Vec2d::new(tower.x.mul_add(cos, tower.y * sin), tower.x.mul_add(sin, tower.y * cos));
    }
    let fits = |width: f64, depth: f64| width <= bed.x + EPSILON && depth <= bed.y + EPSILON;
    let exceeds = !fits(tower.x, tower.y);
    let why = if exceeds {
        format!("the bed is {}.", cli_bed_size_text(config))
    } else if fits(objects.x, objects.y)
        && !fits(objects.x + tower.x, 0.)
        && !fits(0., objects.y + tower.y)
        && !tower_has_room(model, &objects_box, tower, bed)
    {
        format!("it has no room beside the plate's objects ({} x {} mm) on the {} bed.", cli_mm_text(objects.x), cli_mm_text(objects.y), cli_bed_size_text(config))
    } else {
        return none;
    };
    PrimeTowerMisfit {
        sentence: format!(
            "The prime tower takes {} x {} mm with its brim; {why} Make the tower smaller with {}{} or prime_tower_brim_width, or turn it off with \
             enable_prime_tower = 0 (--enable-prime-tower=0).",
            cli_mm_text(tower.x),
            cli_mm_text(tower.y),
            if tower_box.rib_wall { "" } else { "prime_tower_width, " },
            tower_box.volume_setting,
        ),
        told_after_slice: exceeds && tower_box.told_after_slice,
    }
}

/// src/cli_plate_arrange.cpp:76-85 `refuse_tower_misfit`: a prime tower without room pushed the plate's objects off the bed, as the
/// move onto a new bed centres them together: the tower is named, not an object that fits. The code stays the official one,
/// without its sentence, which blames the objects.
fn tower_refused(code: i32, misfit: &PrimeTowerMisfit) -> PostSliceRefusal {
    let refusal = PostSliceRefusal { code, detail: misfit.sentence.clone(), without_the_code: true };
    emit_slicer_event(&serde_json::json!({"event": "plate_error", "tag": "PrimeTowerDoesNotFit", "message": misfit.sentence}));
    eprintln!("Error: {}", refusal.error_string());
    refusal
}

/// The sentence on stderr, the event on stdout, and the plate's failure (src/cli_result_json.cpp:127-138
/// `set_outcome_failure`).
fn refused(code: i32, detail: String, event: serde_json::Value) -> PostSliceRefusal {
    let refusal = PostSliceRefusal { code, detail, without_the_code: false };
    emit_slicer_event(&event);
    // src/cli_slice_plate.cpp:613
    eprintln!("Error: {}", refusal.error_string());
    refusal
}

/// src/cli_plate_arrange.cpp:73-170 `check_objects_inside_bed`: the per-plate gate before `Print::apply`.
/// `Model::update_print_volume_state` against the printer's bed, then an object partly over the edge is refused
/// (CLI_OBJECTS_PARTLY_INSIDE), and a plate with nothing fully inside (CLI_NO_SUITABLE_OBJECTS), and on a printer
/// whose nozzles each reach part of the bed a filament no extruder can print (CLI_FILAMENT_CAN_NOT_MAP). An
/// instance wholly outside keeps that state, and the print leaves it out. `model` holds the plate's instances in
/// the plate's frame.
///
/// `run` holds the arrangement's inputs for the replay behind the advice to turn an object that fits the bed only
/// turned (gate CLI_BED_FIT_ADVICE).
///
/// FIDELITY-NOTE: the replay arranges as Bambu Studio's engine does on every engine.
///
/// The answer is what the refusals after it say about the plate's prime tower.
pub(super) fn check_objects_inside_bed(model: &mut Model, config: &DynamicPrintConfig, run: &BedArrangement) -> Result<PrimeTowerMisfit, PostSliceRefusal> {
    let Some(area) = config.option("printable_area").and_then(|o| o.as_any().downcast_ref::<ConfigOptionPoints>()).filter(|a| a.values.len() >= 3)
    else {
        return Ok(PrimeTowerMisfit::default()); // no bed to check against
    };
    let mut height = config.option("printable_height").and_then(|o| o.get_float().ok()).unwrap_or(0.);
    if height <= 0. {
        height = 1e6;
    }
    // Per-extruder areas only when the printer states them completely; a padded or partial table would shrink
    // the bed the engine itself uses.
    let mut extruder_areas = Vec::new();
    let mut extruder_heights = Vec::new();
    if crate::engine::engine().front_end_checks_extruder_areas() {
        let groups = config.option("extruder_printable_area").and_then(|o| o.as_any().downcast_ref::<ConfigOptionPointsGroups>());
        let heights = config.option("extruder_printable_height").and_then(|o| o.as_any().downcast_ref::<ConfigOptionFloatsNullable>());
        if let (Some(groups), Some(heights)) = (groups, heights) {
            if groups.values.len() > 1 && groups.values.len() == heights.values.len() {
                let complete = groups.values.iter().zip(&heights.values).all(|(group, &height)| group.len() >= 3 && height > 0.);
                if complete {
                    extruder_areas = groups.values.clone();
                    extruder_heights = heights.values.clone();
                }
            }
        }
    }
    let extruder_count = extruder_areas.len();
    let build_volume = BuildVolume::new_from_config(area.values.clone(), height, extruder_areas, extruder_heights);
    let inside = model.update_print_volume_state(&build_volume);
    let misfit = prime_tower_misfit(model, config, run.plate_index, run.enable_timelapse);
    // An object larger than the bed is the cause itself, whatever the tower is.
    let bed_size = BoundingBoxf::new_from_points_slice(&area.values).size();
    let fits_bed = |object: &ModelObject, instance: usize| {
        let size = object.instance_bounding_box(instance, false).size();
        size.x <= bed_size.x + EPSILON && size.y <= bed_size.y + EPSILON && size.z <= height + EPSILON
    };

    for object in &model.objects {
        for (i, instance) in object.instances.iter().enumerate() {
            if instance.print_volume_state != ModelInstanceEPrintVolumeState::ModelInstancePvsPartlyOutside {
                continue;
            }
            if !misfit.sentence.is_empty() && fits_bed(object, i) {
                return Err(tower_refused(CLI_OBJECTS_PARTLY_INSIDE, &misfit));
            }
            let mut detail = format!(
                "Object '{}' ({}) crosses the edge of the {} bed.{}",
                object.name,
                object_size_text(&object.instance_bounding_box(i, false)),
                cli_bed_size_text(config),
                if run.arranged {
                    " Use a printer with a bigger bed."
                } else if run.from_list {
                    " Set need_arrange for this plate in the assemble list, or use a printer with a bigger bed."
                } else {
                    " Give --arrange 1 to re-arrange the plate on this bed, or use a printer with a bigger bed."
                }
            );
            if crate::faithful_gate("CLI_BED_FIT_ADVICE") {
                if let Some(turn) = cli_bed_fit::oversized_fitting_z_rotation(object, i, config) {
                    // A replay keeps the run's own --arrange 1 when it has one.
                    let turned_fits = |turned: &mut Model| {
                        (!run.arranged || cli_bed_fit::plate_arranges(turned, config, run, false))
                            && passes_bed_checks(turned, config, &build_volume, extruder_count)
                    };
                    let arrange_fits = || {
                        let mut plate = model.clone();
                        cli_bed_fit::plate_arranges(&mut plate, config, run, true) && passes_bed_checks(&mut plate, config, &build_volume, extruder_count)
                    };
                    detail += &cli_bed_fit::full_size_turn_advice(turn, object, i, run, turned_fits, arrange_fits);
                }
            }
            let event = serde_json::json!({"event": "plate_error", "tag": "ObjectPartlyOutsideBed", "object": object.name, "message": detail});
            return Err(refused(CLI_OBJECTS_PARTLY_INSIDE, detail, event));
        }
    }
    if inside == 0 {
        let all_fit_bed = !model.objects.is_empty() && model.objects.iter().all(|object| (0..object.instances.len()).all(|i| fits_bed(object, i)));
        if !misfit.sentence.is_empty() && all_fit_bed {
            return Err(tower_refused(CLI_NO_SUITABLE_OBJECTS, &misfit));
        }
        let mut detail = String::new();
        for object in &model.objects {
            if !detail.is_empty() {
                detail += " ";
            }
            detail += &format!("Object '{}' is {};", object.name, object_size_text(&object_world_bbox(object)));
        }
        detail += &format!(" the bed is {}.", cli_bed_size_text(config));
        // src/cli_plate_arrange.cpp:177-181, of OrcaSlicer (OrcaSlicer.cpp 6579-6586).
        if run.says_arranged_without_rotations {
            detail += " Arrange ran without rotations. If an object only fits the bed when rotated, pass --allow-rotations.";
        }
        let event = serde_json::json!({"event": "plate_error", "tag": "NoObjectInsideBed", "message": detail});
        return Err(refused(CLI_NO_SUITABLE_OBJECTS, detail, event));
    }
    // The reach check before the slice.
    if extruder_count > 1 {
        if let Some((detail, blocked)) = extruder_reach_refusal(model, config, &build_volume, extruder_count) {
            let event = serde_json::json!({"event": "plate_error", "tag": "FilamentCannotMapToExtruder", "filament": blocked, "message": detail});
            return Err(refused(CLI_FILAMENT_CAN_NOT_MAP, detail, event));
        }
    }
    Ok(misfit)
}

/// src/cli_bed_fit.cpp:104-120 `passes_bed_checks`: the inside-bed checks a run makes before slicing. Every copy is
/// inside `build_volume`, and with more than one extruder area every mapped nozzle reaches its filament's parts.
fn passes_bed_checks(model: &mut Model, config: &DynamicPrintConfig, build_volume: &BuildVolume, extruder_count: usize) -> bool {
    model.update_print_volume_state(build_volume);
    let inside = |instance: &crate::model::ModelInstance| instance.print_volume_state == ModelInstanceEPrintVolumeState::ModelInstancePvsInside;
    model.objects.iter().all(|object| object.instances.iter().all(inside))
        && (extruder_count <= 1 || extruder_reach_refusal(model, config, build_volume, extruder_count).is_none())
}

/// src/cli_filament_map.cpp:158-247 `extruder_reach_refusal`: nozzles that each reach only part of the bed. A
/// one-filament object in an area some extruders do not reach makes its filament unprintable on those
/// (BambuStudio.cpp 7026-7052). In an automatic mode a filament no extruder can print ends the run, in a manual
/// mode a filament whose map names an extruder that cannot reach it (7254-7281, 7347-7355). The sentence and the
/// filament, `None` when every filament can be printed.
fn extruder_reach_refusal(model: &Model, config: &DynamicPrintConfig, build_volume: &BuildVolume, extruder_count: usize) -> Option<(String, i32)> {
    use crate::print_config::enums::FilamentMapMode;
    use std::collections::BTreeSet;
    let mut unprintable: Vec<BTreeSet<i32>> = vec![BTreeSet::new(); extruder_count];
    let global_features = GlobalFeatureFilaments::from_full_config(config);
    for object in &model.objects {
        let mut object_filaments = BTreeSet::new();
        for volume in &object.volumes {
            object_filaments.extend(volume.get_extruders(object, &global_features));
        }
        if object_filaments.len() != 1 {
            continue; // only a single-colour object is checked
        }
        for instance in &object.instances {
            // An instance the run leaves out restricts nothing.
            if !instance.printable || instance.print_volume_state != ModelInstanceEPrintVolumeState::ModelInstancePvsInside {
                continue;
            }
            let instance_matrix = instance.matrix();
            for volume in object.volumes.iter().filter(|volume| volume.is_model_part()) {
                let bbox = volume.get_convex_hull().transformed_bounding_box(&crate::model::eigen_mul_affine(&instance_matrix, &volume.matrix()));
                let mut inside_extruders = Vec::new();
                if build_volume.check_volume_bbox_state_with_extruder_areas(&bbox, &mut inside_extruders) != ObjectState::Limited {
                    continue;
                }
                let filaments = volume.get_extruders(object, &global_features);
                for (set, _) in unprintable.iter_mut().zip(&inside_extruders).filter(|(_, inside)| !**inside) {
                    set.extend(filaments.iter().copied());
                }
            }
        }
    }
    let mode = config
        .option("filament_map_mode")
        .and_then(|o| o.get_int().ok())
        .map_or(FilamentMapMode::FmmAutoForFlush, FilamentMapMode::from_i32);
    let manual = matches!(mode, FilamentMapMode::FmmManual | FilamentMapMode::FmmNozzleManual);
    let mut blocked = 0;
    let mut blocked_extruder = 0;
    if manual {
        if config.option("filament_map").is_some() {
            for (index, &extruder) in crate::gcode::wipe_tower::cfg_ints(config, "filament_map").iter().enumerate() {
                if extruder >= 1 && extruder <= unprintable.len() as i32 && unprintable[extruder as usize - 1].contains(&(index as i32 + 1)) {
                    blocked = index as i32 + 1;
                    blocked_extruder = extruder;
                    break;
                }
            }
        }
    } else {
        let mut everywhere = unprintable[0].clone();
        for other in &unprintable[1..] {
            everywhere = everywhere.intersection(other).copied().collect();
        }
        if let Some(&first) = everywhere.iter().next() {
            blocked = first;
        }
    }
    if blocked == 0 {
        return None;
    }
    let sentence = if manual {
        let side = match (unprintable.len(), blocked_extruder) {
            (2, 1) => " (left)",
            (2, _) => " (right)",
            _ => "",
        };
        format!(
            "Filament {blocked} prints an object placed where extruder {blocked_extruder}{side} cannot reach, and the filament map names \
             that extruder for it. Give it the other extruder in --filament-map, or move the object to where both nozzles reach \
             (--arrange 1)."
        )
    } else {
        format!(
            "Filament {blocked} prints objects placed where no single extruder reaches all of them. Move the objects to where both \
             nozzles reach (--arrange 1)."
        )
    };
    Some((sentence, blocked))
}

/// cli_plate_arrange.cpp:1271-1358 `assemble_tower_inside_plate` for a plate of an assemble list whose objects keep their places.
pub(super) fn assemble_tower_inside_plate(model: &Model, config: &mut DynamicPrintConfig, plate_index: usize) {
    if !crate::engine::engine().front_end_assemble_tower_inside_plate(model, config, plate_index) {
        super::cli_assemble_tower_inside_plate(config, model, plate_index, false, "");
    }
}

/// cli_plate_arrange.cpp:1443-1575 `arrange_assemble_plate` (BambuStudio.cpp 5350-5502; OrcaSlicer.cpp 4606-4760): one plate of an
/// assemble list with `need_arrange`. Unlike the general arrange, the tower starts at the default corner and is sized for the
/// filaments the plate's objects use, measured over every object of the list (`global_model`), and the objects are only moved, never
/// dropped to the bed.
pub(super) fn arrange_assemble_plate(
    model: &mut Model, config: &mut DynamicPrintConfig, plate_index: usize, filaments_count: usize, global_model: &Model,
    switches: &super::run_steps::RunSwitches, allow_rotations: bool,
) -> anyhow::Result<()> {
    use crate::arrange::ArrangePolygons;
    let area = super::cli_arrange_points(config, "printable_area");
    if area.len() < 3 {
        return Err(PostSliceRefusal::new(crate::utils::CLI_OBJECT_ARRANGE_FAILED, "The printer states no bed shape (printable_area).".to_owned()).into());
    }
    let bed = BoundingBoxf::new_from_points_slice(&area).size();

    // Step 1: every instance of the plate's objects.
    let (mut selected, mut unselected) = (ArrangePolygons::new(), ArrangePolygons::new());
    let mut owners = Vec::new();
    for (oi, object) in model.objects.iter().enumerate() {
        for (ii, instance) in object.instances.iter().enumerate() {
            let mut ap = super::cli_instance_arrange_poly(object, instance, config);
            ap.itemid = selected.len() as i32;
            selected.push(ap);
            owners.push((oi, ii));
        }
    }
    let on = |key: &str| config.option(key).and_then(|option| option.get_bool().ok()).unwrap_or(false);
    let wrapping_detect = on("enable_wrapping_detection") && !super::cli_arrange_points(config, "wrapping_exclude_area").is_empty();
    let several_filaments = !super::run_steps::prints_by_object(config) && filaments_count > 1;
    if !on("belt_printer") && (several_filaments || wrapping_detect) {
        let plate_size = match &area[..] {
            [first, _, third, _, ..] => ((third.x - first.x) as i32, (third.y - first.y) as i32),
            _ => (bed.x as i32, bed.y as i32),
        };
        let tower = crate::engine::engine()
            .front_end_assemble_tower(global_model, config, plate_index, filaments_count, plate_size)
            .unwrap_or_else(|| super::cli_plate_plan::assemble_tower_bambu(global_model, config, plate_index, filaments_count, plate_size));
        unselected.push(tower.item(0));
    }
    super::cli_arrange_add_exclude_areas(&mut unselected, config, 0, 1);

    // Step 2: the same settings as the general arrange.
    let (mut params, beds) = super::cli_model_files_arrange_params(config, allow_rotations, &switches.arrange, &mut selected, &mut unselected);
    super::cli_arrange_add_exclude_areas(&mut params.excluded_regions, config, crate::scale(1.0), 1);

    // Step 3 and the landing check (BambuStudio.cpp 5476-5499; OrcaSlicer.cpp 4733-4756).
    crate::arrange::arrange(&mut selected, &unselected, &beds, &params);
    let off_bed: Vec<String> = selected.iter().filter(|ap| ap.bed_idx != 0).map(|ap| format!("'{}'", ap.name)).collect();
    if !off_bed.is_empty() {
        let detail = format!(
            "These objects of the assemble list's plate {} do not fit on the {} bed together: {}. Give the plate fewer objects or smaller copies, or use a bigger printer.",
            plate_index + 1,
            cli_bed_size_text(config),
            off_bed.join(", ")
        );
        return Err(super::ArrangeRefusal { detail, larger_than_bed: None }.into());
    }
    super::apply_arrange_polys(model, &selected, &owners);
    let placed: Vec<(String, f64, f64)> = model
        .objects
        .iter()
        .map(|object| {
            let center = object_world_bbox(object).center();
            (object.name.clone(), center.x, center.y)
        })
        .collect();
    super::cli_emit_arranged_event(&placed, config);
    Ok(())
}
