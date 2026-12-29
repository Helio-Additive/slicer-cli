//! src/cli_plate_plan.cpp: the plates of a run whose objects are arranged together over every plate of the project, as the
//! official command line arranges them for `--slice 0 --arrange 1`, or placed by a positions file.

use std::collections::BTreeSet;

use super::project::PlateLayout;
use super::run_steps::RunSwitches;
use super::*;
use crate::arrange::{ArrangePolygon, ArrangePolygons};
use crate::bounding_box::BoundingBoxf3;
use crate::config::{ConfigBase, ConfigOptionResolver};
use crate::format::bbs_3mf::PlateData;
use crate::geometry::geometry::Vec3d;
use crate::model::Model;

/// `PartPlateList::MAX_PLATE_COUNT` (PartPlate.hpp)
pub const MAX_PLATE_COUNT: usize = 36;

/// cli_plate_plan.hpp `struct ProjectPlan`: the plates the run slices.
#[derive(Debug, Clone, Default)]
pub struct ProjectPlan {
    /// Per plate its instances in the run's model, as (object, instance).
    pub members: Vec<Vec<(usize, usize)>>,
    /// Per plate its place in the grid.
    pub origins: Vec<(f64, f64)>,
    pub file_plate_count: usize,
    /// Instances on no plate (left off every plate, or not printable).
    pub off_plates: usize,
    pub arranged: bool,
    /// The plates' objects and towers stand where `--import-positions` put them.
    pub imported: bool,
    /// `wipe_tower_x` and `wipe_tower_y` once the plan was made, before a plate's own arrangement.
    pub towers: (Vec<f64>, Vec<f64>),
}

impl ProjectPlan {
    pub fn plate_count(&self) -> usize {
        self.members.len()
    }
}

/// What the settings files of the run did to the project's printer, for the arrangement a change of the extruder's clearances asks for
/// (src/cli_slice_plate.cpp:504-530).
#[derive(Debug, Clone, Copy, Default)]
pub struct MovedProject {
    /// How the new printer's bed differs from the project's (`RunSettings::shrink_to_new_bed`).
    pub shrink_to_new_bed: i32,
    /// The run names a printer of another system preset than the project's.
    pub other_system_printer: bool,
}

/// The plates of the project as the file has them (`RunPlatePlan::plan_file_config` and the ones beside it).
pub struct ProjectPlates<'a> {
    pub(super) layout: PlateLayout<'a>,
    pub(super) plates: &'a [PlateData],
    /// The program that wrote the file is Bambu Studio or OrcaSlicer.
    pub is_bbl_3mf: bool,
    /// The settings as the file states them (`ProjectFacts` reads the old printer's from them).
    pub file_config: &'a DynamicPrintConfig,
    pub moved: MovedProject,
    /// The plates are those of `--load-assemble-list`.
    pub assembled: Option<AssembledRun<'a>>,
}

/// A plate of `--load-assemble-list` (cli_assemble.hpp `AssemblePlate`).
#[derive(Clone)]
pub struct AssembledPlate {
    pub name: String,
    /// Its own settings (`plate_params`).
    pub config: DynamicPrintConfig,
    pub need_arrange: bool,
    /// The filaments its objects use.
    pub filaments_count: usize,
    /// How many of the objects of the list are its own: the list has them plate by plate.
    pub objects: usize,
}

/// The plates of a run of `--load-assemble-list`.
#[derive(Clone, Copy)]
pub struct AssembledRun<'a> {
    pub plates: &'a [AssembledPlate],
    /// The objects as the list has them.
    pub(super) model: &'a Model,
    /// The flags state the place of the prime tower (`has_wipe_tower_position`, src/cli_slice_plate.cpp:393-397). A file of
    /// `--config` does not count.
    pub(super) tower_stated: bool,
    /// A flag was given for the setting.
    pub(super) flag_given: &'a dyn Fn(&str) -> bool,
}

impl AssembledRun<'_> {
    /// cli_slice_plate.cpp:138-147: the plates at their places in the plate grid of this printer's bed
    /// (PartPlateList::compute_origin, PartPlate.cpp 4306-4341), now that the bed is known.
    pub fn place(&self, model: &mut Model, config: &DynamicPrintConfig) -> ProjectPlan {
        let version = crate::semver::Semver::default();
        let grid = PlateLayout::of_settings(config, &version, self.plates.len());
        let mut plan = ProjectPlan { file_plate_count: self.plates.len(), ..Default::default() };
        let mut next = 0;
        for (index, plate) in self.plates.iter().enumerate() {
            let origin = grid.grid_origin(index);
            let mut members = Vec::new();
            for (at, object) in model.objects.iter_mut().enumerate().skip(next).take(plate.objects) {
                for (instance_at, instance) in object.instances.iter_mut().enumerate() {
                    let offset = instance.get_offset();
                    instance.set_offset(&Vec3d::new(offset.x + origin.0, offset.y + origin.1, offset.z));
                    members.push((at, instance_at));
                }
                object.invalidate_bounding_box();
            }
            next += plate.objects;
            plan.members.push(members);
            plan.origins.push(origin);
        }
        plan
    }

    /// cli_slice_plate.cpp:344-420, in `arrange_plate_instances`: the plates of the list take the list's own arrange in place of
    /// `--arrange` and `--repetitions` (BambuStudio.cpp 5326-5557; OrcaSlicer.cpp 4582-4816), every plate of the run in its own
    /// frame. `plate_id` is the plate whose settings `config` has, 0 for the settings of the run. Returns whether a plate was
    /// arranged.
    pub fn arrange(
        &self, model: &mut Model, config: &mut DynamicPrintConfig, plan: &ProjectPlan, plate_id: i32, switches: &RunSwitches, allow_rotations: bool,
    ) -> anyhow::Result<bool> {
        let mut arranged = false;
        let mut next = 0;
        for (index, plate) in self.plates.iter().enumerate() {
            // A plate of `--slice 0` reads its own settings over the run's, as its own slice does.
            let mut own = None;
            if plate_id == 0 {
                let keys: Vec<String> = plate.config.keys().into_iter().filter(|key| !(self.flag_given)(key)).collect();
                own.insert(config.clone()).apply_only(&plate.config, &keys, true)?;
            }
            let config_k = own.as_mut().unwrap_or(config);
            let mut on_plate = crate::object_id::with_ids_given_back(Model::new);
            on_plate.objects = model.objects.drain(next..next + plate.objects).collect();
            let done = run_steps::on_plate(&mut on_plate, plan.origins[index], |on_plate| -> anyhow::Result<bool> {
                if plate.need_arrange {
                    cli_plate_arrange::arrange_assemble_plate(on_plate, config_k, index, plate.filaments_count, self.model, switches, allow_rotations)?;
                    return Ok(true);
                }
                // The objects keep the list's positions; a plate of several filaments gets the tower's default corner unless a
                // position was given.
                let belt_printer = config_k.option("belt_printer").and_then(|option| option.get_bool().ok()).unwrap_or(false);
                if !belt_printer && !run_steps::prints_by_object(config_k) && plate.filaments_count > 1 && !self.tower_stated {
                    cli_plate_arrange::assemble_tower_inside_plate(on_plate, config_k, index);
                }
                Ok(false)
            });
            model.objects.splice(next..next, on_plate.objects.drain(..));
            next += plate.objects;
            arranged |= done?;
            // The plate's tower entry goes into the run's settings.
            if let Some(own) = &own {
                let place = |key: &str| cli_arrange_floats(own.option(key)).get(index).copied();
                if let (Some(x), Some(y)) = (place("wipe_tower_x"), place("wipe_tower_y")) {
                    run_steps::set_tower_entry(config, index, (x, y));
                }
            }
        }
        Ok(arranged)
    }
}

/// What the tower step of the project-wide arrangement reads ([`crate::engine::Engine::front_end_project_towers`]).
pub struct ProjectTowers<'a> {
    /// Every object of the run.
    pub model: &'a Model,
    pub file_plates: usize,
    /// The filaments of the project file, and those of `--load-filament-ids`.
    pub file_filaments: usize,
    pub given_filaments: &'a BTreeSet<i32>,
    pub plate_size: (i32, i32),
    /// The objects of one plate of the file.
    pub plate_model: &'a dyn Fn(usize) -> Model,
    pub enable_timelapse: bool,
    pub is_seq_print: bool,
}

/// The prime tower of one bed: `estimate_tower_polygon_global` (cli_plate_arrange.cpp:1360-1441).
#[derive(Debug, Clone, Copy, Default)]
pub struct PlacedTower {
    pub x: f32,
    pub y: f32,
    pub width: f32,
    pub depth: f32,
    pub brim_width: f32,
}

impl PlacedTower {
    /// cli_plate_arrange.cpp:1406-1440: the place `(x, y)` clamped into a plate of `plate_size`.
    pub fn clamped((x, y): (f32, f32), (width, depth): (f32, f32), brim_width: f32, margin: f32, plate_size: (i32, i32)) -> Self {
        // std::clamp(x, margin, plate - w - margin - brim), spelled out.
        let clamp = |value: f32, lo: f32, hi: f32| {
            if value < lo {
                lo
            } else if hi < value {
                hi
            } else {
                value
            }
        };
        Self {
            x: clamp(x, margin, plate_size.0 as f32 - width - margin - brim_width),
            y: clamp(y, margin, plate_size.1 as f32 - depth - margin - brim_width),
            width,
            depth,
            brim_width,
        }
    }

    /// The fixed item of the arrangement.
    pub(super) fn item(&self, bed_idx: i32) -> ArrangePolygon {
        // Point.hpp `scaled<coord_t>(float)`, in float.
        let scaled = |v: f32| (v / crate::libslic3r::scaling_factor() as f32) as crate::Coord;
        let (x, y, brim) = (self.x, self.y, self.brim_width);
        let mut ap = ArrangePolygon { bed_idx, name: "WipeTower".to_owned(), is_virt_object: true, is_wipe_tower: true, ..Default::default() };
        ap.poly.contour = crate::geometry::Polygon::from_points(vec![
            crate::Point::new(scaled(x - brim), scaled(y - brim)),
            crate::Point::new(scaled(x + self.width + brim), scaled(y - brim)),
            crate::Point::new(scaled(x + self.width + brim), scaled(y + self.depth + brim)),
            crate::Point::new(scaled(x - brim), scaled(y + self.depth + brim)),
        ]);
        ap
    }
}

/// The place of the prime tower of plate `plate_index` in the settings.
pub fn tower_of_plate(config: &DynamicPrintConfig, plate_index: usize) -> (f32, f32) {
    let of = |key: &str| cli_arrange_get_at(&cli_arrange_floats(config.option(key)), plate_index) as f32;
    (of("wipe_tower_x"), of("wipe_tower_y"))
}

/// `wipe_tower_x` and `wipe_tower_y` of plate `plate_index` (`ConfigOptionFloats::set_at`).
pub fn set_tower_of_plate(config: &mut DynamicPrintConfig, plate_index: usize, (x, y): (f32, f32)) {
    cli_arrange_set_floats_at(config, "wipe_tower_x", plate_index, x);
    cli_arrange_set_floats_at(config, "wipe_tower_y", plate_index, y);
}

/// cli_plate_plan.cpp:313-337: a tower on every bed (BambuStudio.cpp 5668-5722; OrcaSlicer.cpp 4927-4981). It starts at
/// `corner` on the first plate, a later plate of the file at the place the plate before it was given, and a bed past them
/// takes the last plate's.
pub fn towers_from_one_corner(
    config: &mut DynamicPrintConfig, file_plates: usize, corner: (f32, f32), tower: &dyn Fn(&DynamicPrintConfig, usize) -> PlacedTower,
) -> Vec<(usize, PlacedTower)> {
    let mut place = corner;
    (0..MAX_PLATE_COUNT)
        .map(|bed| {
            let plate_index = bed.min(file_plates - 1);
            if bed < file_plates {
                set_tower_of_plate(config, plate_index, place);
            }
            let placed = tower(config, plate_index);
            if bed < file_plates {
                place = (placed.x, placed.y);
                set_tower_of_plate(config, plate_index, place);
            }
            (bed, placed)
        })
        .collect()
}

/// The towers of Bambu Studio: for the filaments of the project and of `--load-filament-ids` (BambuStudio.cpp 2041-2046,
/// 2083-2088).
fn project_towers_bambu(job: &ProjectTowers<'_>, config: &mut DynamicPrintConfig) -> Vec<(usize, PlacedTower)> {
    let mut used: BTreeSet<i32> = (1..=job.file_filaments as i32).collect();
    used.extend(job.given_filaments);
    if used.is_empty() {
        return Vec::new();
    }
    let corner = corner_off_the_edges_bambu(config);
    towers_from_one_corner(config, job.file_plates, corner, &|config, plate_index| {
        estimate_tower_bambu(job.model, config, plate_index, used.len(), job.plate_size)
    })
}

/// libslic3r.h `WIPE_TOWER_MARGIN` of Bambu Studio
const BAMBU_WIPE_TOWER_MARGIN: f32 = 15.;

/// The default corner kept off the near edges. The model id has no part here: the A2L's own corner is the desktop's.
fn corner_off_the_edges_bambu(config: &DynamicPrintConfig) -> (f32, f32) {
    let corner = cli_tower_default_corner(config, "");
    ((corner.0 as f32).max(BAMBU_WIPE_TOWER_MARGIN), (corner.1 as f32).max(BAMBU_WIPE_TOWER_MARGIN))
}

/// cli_plate_arrange.cpp:1381-1440 `estimate_tower_polygon_global`
fn estimate_tower_bambu(global_model: &Model, config: &DynamicPrintConfig, plate_index: usize, filaments: usize, plate_size: (i32, i32)) -> PlacedTower {
    let wipe = cli_tower_wipe_params(config);
    let size = cli_arrange_estimate_wipe_tower_size(
        global_model, config, wipe.width as f64, wipe.volume, wipe.extruder_count, filaments as i32, wipe.wrapping, None, &[], true, &[],
    );
    let mut brim_width = 0f32;
    if let Some(brim) = config.option("prime_tower_brim_width") {
        brim_width = brim.get_float().unwrap_or(0.) as f32;
        if brim_width < 0. {
            brim_width = crate::gcode::wipe_tower::WipeTower::get_auto_brim_by_height(size.z as f32);
        }
    }
    PlacedTower::clamped(tower_of_plate(config, plate_index), (wipe.width, size.y as f32), brim_width, BAMBU_WIPE_TOWER_MARGIN, plate_size)
}

/// cli_plate_arrange.cpp:1484-1507, in `arrange_assemble_plate`: Bambu Studio's tower of a plate of an assemble list.
pub(super) fn assemble_tower_bambu(global_model: &Model, config: &mut DynamicPrintConfig, plate_index: usize, filaments: usize, plate_size: (i32, i32)) -> PlacedTower {
    let corner = corner_off_the_edges_bambu(config);
    set_tower_of_plate(config, plate_index, corner);
    let tower = estimate_tower_bambu(global_model, config, plate_index, filaments, plate_size);
    set_tower_of_plate(config, plate_index, (tower.x, tower.y));
    tower
}

impl ProjectPlates<'_> {
    /// The plates of the file.
    pub fn plate_count(&self) -> usize {
        self.plates.len()
    }

    /// `PartPlate::get_build_volume` for plate `index` of `count`, on the bed of the run.
    fn plate_box(&self, plate_size: (f64, f64), first_point: (f64, f64), height: f64, index: usize, count: usize) -> BoundingBoxf3 {
        const EPS: f64 = crate::libslic3r::EPSILON;
        let origin = plan_plate_origin(plate_size, index, plan_plate_cols(count));
        let (x, y) = (origin.0 + first_point.0, origin.1 + first_point.1);
        BoundingBoxf3::new_from_points(crate::geometry::Vec3d::new(x - EPS, y - EPS, -EPS), crate::geometry::Vec3d::new(x + plate_size.0 + EPS, y + plate_size.1 + EPS, height + EPS))
    }
}

/// cli_plate_plan.cpp:101-106 `plan_plate_origin`: a bed past the last plate has its place too.
fn plan_plate_origin(plate_size: (f64, f64), index: usize, cols: usize) -> (f64, f64) {
    let gap = 1. / 5.;
    let (row, col) = (index / cols, index % cols);
    (col as f64 * plate_size.0 * (1. + gap), -(row as f64) * plate_size.1 * (1. + gap))
}

/// compute_colum_count (PartPlate.hpp:38)
pub(super) fn plan_plate_cols(count: usize) -> usize {
    let value = (count.max(1) as f32).sqrt();
    let rounded = value.round();
    if value > rounded {
        rounded as usize + 1
    } else {
        rounded as usize
    }
}

/// `scaled<double>(v)`
fn scaled_f64(v: f64) -> f64 {
    v / crate::libslic3r::scaling_factor()
}

/// An item of the arrangement and the instance it stands for.
struct Item {
    ap: ArrangePolygon,
    of: (usize, usize),
}

/// The items of one list as the arrangement takes them.
fn arrange_items(items: &mut [Item], arrange: impl FnOnce(&mut ArrangePolygons)) {
    let mut polygons: ArrangePolygons = items.iter().map(|item| item.ap.clone()).collect();
    arrange(&mut polygons);
    for (item, ap) in items.iter_mut().zip(polygons) {
        item.ap = ap;
    }
}

/// `ArrangePolygon::apply` with the setter of `get_instance_arrange_poly` (ModelArrange.cpp:99-108), on the plate's place in the
/// grid (`postprocess_arrange_polygon`, PartPlate.cpp 6107-6129).
fn apply_on_grid(model: &mut Model, item: &mut Item, plate_size: (f64, f64), cols: usize) {
    let ap = &mut item.ap;
    let origin = plan_plate_origin(plate_size, ap.bed_idx as usize, cols);
    ap.translation.x = (ap.translation.x as f64 + scaled_f64(origin.0)) as crate::Coord;
    ap.translation.y = (ap.translation.y as f64 + scaled_f64(origin.1)) as crate::Coord;
    apply_arrange_polys(model, &vec![ap.clone()], &[item.of]);
    model.objects[item.of.0].instances[item.of.1].arrange_order = ap.itemid as _;
}

/// cli_plate_plan.cpp:506-575 `plan_project_plates`: with `need_arrange` every instance is arranged over the plates, and without
/// it each plate has the instances that stand on it. `config` is the run's settings, whose `wipe_tower_x` and `wipe_tower_y` the
/// arrangement updates; `file_plates` the plates of the file, with those a positions file added.
pub fn plan_project_plates(
    project: &ProjectPlates<'_>, model: &mut Model, config: &mut DynamicPrintConfig, file_plates: usize, given_filaments: &BTreeSet<i32>,
    need_arrange: bool, switches: &RunSwitches, allow_rotations: bool,
) -> anyhow::Result<ProjectPlan> {
    let file_plates = file_plates.max(1);
    let area = cli_arrange_points(config, "printable_area");
    let plate_size = project.layout.logical_size().filter(|size| size.0 > 0. && size.1 > 0.);
    let (Some(plate_size), true) = (plate_size, area.len() >= 3) else {
        return Err(PostSliceRefusal::new(crate::utils::CLI_OBJECT_ARRANGE_FAILED, "The printer states no bed shape (printable_area).".to_owned()).into());
    };
    let first_point = (area[0].x, area[0].y);
    let height = project.layout.printable_height();
    let plate_box = |index: usize, count: usize| project.plate_box(plate_size, first_point, height, index, count);
    let instances = |model: &Model| -> Vec<(usize, usize)> {
        model.objects.iter().enumerate().flat_map(|(oi, object)| (0..object.instances.len()).map(move |ii| (oi, ii))).collect()
    };

    let mut locked: Vec<bool> = (0..file_plates).map(|k| project.plates.get(k).is_some_and(|plate| plate.locked)).collect();
    let mut arranged = false;
    if need_arrange {
        // The plate each instance is on, as the file states it: the plate's identify ids, else the first plate its box meets.
        let on_plate = |model: &Model, (oi, ii): (usize, usize)| -> Option<usize> {
            let object = &model.objects[oi];
            let id = object.instances[ii].loaded_id;
            let named =
                project.plates.iter().position(|plate| id > 0 && plate.obj_inst_map.values().any(|&(_, identify)| identify > 0 && identify as usize == id));
            named.or_else(|| {
                let bbox = object.instance_convex_hull_bounding_box(ii, false);
                (0..file_plates).find(|&k| plate_box(k, file_plates).intersects(&bbox))
            })
        };
        // Step 1, the global arrange (BambuStudio.cpp 5627-5722; OrcaSlicer.cpp 4887-4983): every instance, those of a locked
        // plate kept where they are (PartPlateList::preprocess_arrange_polygon, PartPlate.cpp 5831-5871).
        let (mut selected, mut unprintable, mut locked_items) = (Vec::new(), Vec::new(), Vec::<Item>::new());
        let file_cols = plan_plate_cols(file_plates);
        let all = instances(model);
        let plates_of: Vec<Option<usize>> = all.iter().map(|&at| on_plate(model, at)).collect();
        for (&of, plate) in all.iter().zip(&plates_of) {
            let object = &model.objects[of.0];
            let instance = &object.instances[of.1];
            let mut ap = cli_instance_arrange_poly(object, instance, config);
            if let Some(k) = plate.filter(|&k| locked[k]) {
                ap.bed_idx = k as i32;
                ap.row = (k / file_cols) as i32;
                ap.col = (k % file_cols) as i32;
                let origin = plan_plate_origin(plate_size, k, file_cols);
                ap.translation.x = (ap.translation.x as f64 - scaled_f64(origin.0)) as crate::Coord;
                ap.translation.y = (ap.translation.y as f64 - scaled_f64(origin.1)) as crate::Coord;
                ap.itemid = locked_items.len() as i32;
                locked_items.push(Item { ap, of });
            } else {
                // The official numbers the unprintable items in the selected list too.
                ap.itemid = selected.len() as i32;
                let list = if instance.printable { &mut selected } else { &mut unprintable };
                list.push(Item { ap, of });
            }
        }
        let plate_model = |k: usize| {
            // Copies with ids of their own, which the objects of the run count on from.
            let mut plate = Model::new();
            let on_it: BTreeSet<usize> = all.iter().zip(&plates_of).filter(|(_, plate)| **plate == Some(k)).map(|(of, _)| of.0).collect();
            for oi in on_it {
                plate.add_object_clone(&model.objects[oi]);
            }
            plate
        };
        let job = ProjectTowers {
            model,
            file_plates,
            file_filaments: config_filaments_of_file(&project.layout),
            given_filaments,
            plate_size: (plate_size.0 as i32, plate_size.1 as i32),
            plate_model: &plate_model,
            enable_timelapse: switches.enable_timelapse,
            is_seq_print: run_steps::prints_by_object(config),
        };
        arrange_project_polygons(&job, config, switches, allow_rotations, &mut selected, &mut unprintable);
        apply_project_arrangement(model, &mut selected, &mut unprintable, &mut locked_items, plate_size, &mut locked);
        arranged = true;
    }
    let mut plan = record_project_plate_members(model, &instances(model), plate_size, locked, &plate_box, need_arrange);
    plan.file_plate_count = file_plates;
    plan.arranged = arranged;
    Ok(plan)
}

/// `RunPlatePlan::plan_file_filaments` (cli_load_project_archive.cpp:906-907)
fn config_filaments_of_file(layout: &PlateLayout<'_>) -> usize {
    layout.config().option("filament_settings_id").and_then(|ids| ids.as_vector_base()).map_or(0, |ids| ids.size())
}

/// cli_plate_plan.cpp:198-398 `arrange_project_polygons`
fn arrange_project_polygons(
    job: &ProjectTowers<'_>, config: &mut DynamicPrintConfig, switches: &RunSwitches, allow_rotations: bool, selected: &mut [Item],
    unprintable: &mut [Item],
) {
    // The exclusion areas on 16 beds (preprocess_exclude_areas' default).
    let mut unselected = ArrangePolygons::new();
    cli_arrange_add_exclude_areas(&mut unselected, config, 0, 16);
    // The tower on every bed.
    let towers = crate::engine::engine().front_end_project_towers(job, config).unwrap_or_else(|| project_towers_bambu(job, config));
    unselected.extend(towers.iter().map(|(bed, tower)| tower.item(*bed as i32)));

    // Step 2 (BambuStudio.cpp 5886-5915; OrcaSlicer.cpp 5142-5172): the same settings as the one-plate arrange.
    let mut setup = None;
    arrange_items(selected, |selected| {
        let (mut params, beds) = cli_model_files_arrange_params(config, allow_rotations, &switches.arrange, selected, &mut unselected);
        cli_arrange_add_exclude_areas(&mut params.excluded_regions, config, crate::scale(1.0), 1);
        // Step 3.
        crate::arrange::arrange(selected, &unselected, &beds, &params);
        setup = Some((params, beds));
    });
    if let Some((params, beds)) = setup {
        arrange_items(unprintable, |unprintable| crate::arrange::arrange(unprintable, &ArrangePolygons::new(), &beds, &params));
    }
}

/// cli_plate_plan.cpp:400-484 `apply_project_arrangement`, step 4 (BambuStudio.cpp 5946-6006; OrcaSlicer.cpp 6031-6104): each
/// selected item's bed past the locked plates, adding plates while the bed is past the last one
/// (`postprocess_bed_index_for_selected` and `create_plate`, PartPlate.cpp 6009-6051, 4834-4842).
fn apply_project_arrangement(
    model: &mut Model, selected: &mut [Item], unprintable: &mut [Item], locked_items: &mut [Item], plate_size: (f64, f64), locked: &mut Vec<bool>,
) {
    let mut bed_idx_max = 0;
    for Item { ap, .. } in selected.iter_mut() {
        if ap.bed_idx != -1 {
            let mut placed = false;
            for (i, &plate_locked) in locked.iter().enumerate() {
                if plate_locked {
                    ap.bed_idx += 1;
                } else if ap.bed_idx <= i as i32 {
                    placed = true;
                    break;
                }
            }
            while !placed && locked.len() < MAX_PLATE_COUNT {
                locked.push(false);
                placed = ap.bed_idx <= locked.len() as i32 - 1;
            }
        }
        bed_idx_max = bed_idx_max.max(ap.bed_idx);
    }
    // Onto the plate in the grid of the plates there are now; an item the arrange could not place goes past the last plate.
    let plate_count = locked.len();
    let cols = plan_plate_cols(plate_count);
    for item in locked_items.iter_mut() {
        bed_idx_max = bed_idx_max.max(item.ap.bed_idx);
        apply_on_grid(model, item, plate_size, cols);
    }
    for item in selected.iter_mut() {
        if item.ap.bed_idx == -1 {
            let size = crate::geometry::BoundingBox::from_points(&item.ap.transformed_poly().contour.points).size();
            item.ap.bed_idx = plate_count as i32;
            item.ap.translation.x = (0.5 * size.x as f64) as crate::Coord;
            item.ap.translation.y = (scaled_f64(plate_size.1 as i32 as f64) - 0.5 * size.y as f64) as crate::Coord;
        }
        apply_on_grid(model, item, plate_size, cols);
    }
    for item in unprintable.iter_mut() {
        item.ap.bed_idx = bed_idx_max + 1;
        apply_on_grid(model, item, plate_size, cols);
    }
    // rebuild_plates_after_arrangement (PartPlate.cpp 6803-6860; Orca 6005-6037): the objects in arrange order (stable here,
    // where the official's std::sort leaves equal orders in any order).
    model.objects.sort_by_key(|object| object.instances.first().map_or(0, |instance| instance.arrange_order));
}

/// cli_plate_plan.cpp:129-196 `record_project_plate_members`
fn record_project_plate_members(
    model: &mut Model, instances: &[(usize, usize)], plate_size: (f64, f64), mut locked: Vec<bool>, plate_box: &dyn Fn(usize, usize) -> BoundingBoxf3,
    need_arrange: bool,
) -> ProjectPlan {
    // reload_all_objects (PartPlate.cpp 5668-5710): each instance on the first plate its box meets, with its place on that
    // plate, which a plate keeps when the plates before it go (delete_plate moves a plate with its objects).
    let file_count = locked.len();
    let file_cols = plan_plate_cols(file_count);
    let boxes: Vec<BoundingBoxf3> = (0..file_count).map(|k| plate_box(k, file_count)).collect();
    let mut members: Vec<Vec<((usize, usize), Vec3d)>> = vec![Vec::new(); file_count];
    let mut off_plates = 0;
    for &(oi, ii) in instances {
        let bbox = model.objects[oi].instance_convex_hull_bounding_box(ii, false);
        let Some(k) = boxes.iter().position(|plate| plate.intersects(&bbox)) else {
            off_plates += 1;
            continue;
        };
        let origin = plan_plate_origin(plate_size, k, file_cols);
        let offset = model.objects[oi].instances[ii].get_offset();
        members[k].push(((oi, ii), Vec3d::new(offset.x - origin.0, offset.y - origin.1, offset.z)));
    }
    if need_arrange {
        // Recycle the empty plates (Bambu PartPlate.cpp 6837-6858: every empty plate after the first; Orca 6018-6037: from the
        // last plate back to the first that holds a printable object, past locked ones).
        for i in (1..members.len()).rev() {
            let printable = members[i].iter().any(|((oi, ii), _)| model.objects[*oi].instances[*ii].printable);
            if !printable {
                off_plates += members[i].len();
                members.remove(i);
                locked.remove(i);
            } else if !locked[i] && crate::engine::engine().front_end_keeps_empty_plates_between() {
                break;
            }
        }
    }
    let cols = plan_plate_cols(members.len());
    let origins: Vec<(f64, f64)> = (0..members.len()).map(|k| plan_plate_origin(plate_size, k, cols)).collect();
    for (plate, origin) in members.iter().zip(&origins) {
        for ((oi, ii), on_plate) in plate {
            model.objects[*oi].instances[*ii].set_offset(&Vec3d::new(on_plate.x + origin.0, on_plate.y + origin.1, on_plate.z));
            model.objects[*oi].invalidate_bounding_box();
        }
    }
    let members = members.into_iter().map(|plate| plate.into_iter().map(|(at, _)| at).collect()).collect();
    ProjectPlan { members, origins, off_plates, ..Default::default() }
}

/// cli_plate_plan.cpp:577-602 `emit_project_plan_event`: the plates the run slices and the objects on each. `model_files`: the
/// project has model files after it.
pub fn emit_project_plan_event(plan: &ProjectPlan, model: &Model, model_files: bool) {
    let count = plan.plate_count();
    let plates: Vec<serde_json::Value> = plan
        .members
        .iter()
        .enumerate()
        .map(|(k, members)| {
            let objects: Vec<&str> = members.iter().map(|&(oi, _)| model.objects[oi].name.as_str()).collect();
            serde_json::json!({"objects": objects, "plate_id": k + 1})
        })
        .collect();
    let mut message = if plan.arranged && !model_files {
        format!("The project's plates were arranged together over {count} plate(s), as the official command line arranges them for --slice 0 --arrange 1")
    } else if plan.arranged {
        format!("The project and the model files after it were arranged together over {count} plate(s), as the official command line arranges them")
    } else {
        format!("The model files after the project keep their places (--arrange 0) over {count} plate(s)")
    };
    if plan.off_plates > 0 {
        message += &format!("; {} object(s) are on no plate and are not printed", plan.off_plates);
    }
    emit_event(&serde_json::json!({
        "event": "arranged",
        "file_plate_count": plan.file_plate_count,
        "message": message,
        "off_plates": plan.off_plates,
        "plate_count": count,
        "plates": plates,
        "tag": if plan.arranged { "ProjectArrangedAcrossPlates" } else { "ProjectPlatesByPosition" },
    }));
}
