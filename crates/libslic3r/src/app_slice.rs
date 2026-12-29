//! Library entrypoint for slicing a model to G-code using a BambuStudio-format
//! `project_settings.config` JSON.
//!
//! This is the in-process equivalent of the `slicer-cli slice --settings <json>`
//! path: it loads an STL (or 3MF) model, materializes a BambuStudio settings JSON
//! into the Rust config structs, builds the [`Print`] pipeline, runs
//! `Print::process()`, and exports G-code.
//!
//! Used by the `helio-slicer-cli` crate for its `--engine rust` and `compare`
//! commands so the Rust engine runs as a library rather than a subprocess.

use anyhow::{Context, Result};
use log::info;
use std::fs;
use std::io::Read;
use std::path::Path;

use crate::geometry::Point3F;
use crate::model::FacetsAnnotation;
use crate::print::{Print, PrintObject};
use crate::print_config::config_def::DynamicPrintConfig;
use crate::print_config::{PrintConfig, PrintObjectConfig};
use crate::region_config::PrintRegionConfig;
use crate::stl::read_stl_file as load_stl;
use crate::triangle_mesh::{Triangle, TriangleMesh};

/// PrintApply.cpp:1339-1435. Only these global options can raise the flag
/// without an override in a model object, part or layer range. Not every engine has all of them.
fn profile_can_enable_scarf(config: &DynamicPrintConfig) -> bool {
    use crate::config::{ConfigOptionEnumsGeneric, ConfigOptionResolver};
    let on = |key: &str| config.option(key).and_then(|opt| opt.get_bool().ok()) == Some(true);
    (on("enable_circle_compensation") && on("apply_scarf_seam_on_circles"))
        || config.option("seam_slope_type").and_then(|opt| opt.get_int().ok()).is_some_and(|kind| kind != 0)
        || config.option("filament_scarf_seam_type")
            .and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionEnumsGeneric>())
            .is_some_and(|opt| opt.values.iter().any(|&kind| kind != 0))
}

/// PrintApply.cpp 1323-1325 normalizes against the previous print, which has
/// no objects or used filaments on a fresh CLI slice.
fn normalized_model_config(mut config: DynamicPrintConfig) -> Result<DynamicPrintConfig> {
    config.normalize_fdm_1()?;
    config.normalize_fdm_2(0, 0, None)?;
    Ok(config)
}

/// A model file as one object, for what reads the filaments of its part. STL.cpp:36-39, Model.cpp:605-621,3416-3466:
/// get_extruders uses the unpainted facets of the part to include the default extruder; no convex hull is needed.
fn model_of_part(mesh: &TriangleMesh) -> crate::model::Model {
    use crate::model::{Model, ModelMesh, ModelVolume, ModelVolumeType};
    let mut model = Model::new();
    let object = model.add_object_new();
    let mut part = ModelVolume::new_shared(ModelMesh::from_triangle_mesh(mesh).into(), ModelVolumeType::ModelPart);
    part.set_model_object(Some(object.id()));
    object.volumes.push(part);
    model
}

/// What `Print::apply()` changes in the settings for this model, before the config block and the typed processor config are made
/// of them.
fn apply_model_scarf_flag(
    settings: &mut serde_json::Value,
    config: &DynamicPrintConfig,
    model: &crate::model::Model,
) {
    let has_scarf = config.opt_bool("has_scarf_joint_seam") || crate::engine::engine().model_uses_scarf_seam(model, config);
    if has_scarf || settings.get("has_scarf_joint_seam").is_some() {
        settings["has_scarf_joint_seam"] = serde_json::Value::String(u8::from(has_scarf).to_string());
    }
    apply_belt_tilt(settings, config);
}

/// OrcaSlicer's PrintApply.cpp:1392-1402: the support tilt of a belt printer follows its slicing rotation.
fn apply_belt_tilt(settings: &mut serde_json::Value, config: &DynamicPrintConfig) {
    if let Some(belt) = crate::engine::engine().belt(config) {
        let (tilt_x, tilt_y) = belt.physical_tilt(config);
        for (key, tilt) in [("build_plate_tilt_x", tilt_x), ("build_plate_tilt_y", tilt_y)] {
            settings[key] = serde_json::Value::String(crate::config::ConfigOption::serialize(&crate::config::ConfigOptionFloat::with_value(tilt)).unwrap_or_default());
        }
    }
}

const FEATURE_FILAMENT_KEYS: [&str; 3] = ["wall_filament", "sparse_infill_filament", "solid_infill_filament"];

/// PrintApply.cpp 1045-1055,1091 builds a region per part. The merged 3MF
/// mesh can use their assignments when all parts resolve to the same
/// three physical feature slots. Mixed slots need per-layer component ordering.
fn common_model_feature_slots(model: &crate::model::Model, config: &DynamicPrintConfig) -> Option<[usize; 3]> {
    use crate::gcode::wipe_tower::cfg_floats;

    // PrintApply.cpp 1649. Embedded settings from an unmarked 3MF may have
    // been ignored by the native-format importer.
    let count = cfg_floats(config, "filament_diameter").len();
    if count <= 1 {
        return None;
    }
    let count = crate::engine::engine().num_total_filaments(count, config);
    let mut base = crate::print::faithful::static_config_defaults("PrintRegionConfig");
    for key in FEATURE_FILAMENT_KEYS {
        *base.opt_int_mut(key) = config.opt_int(key);
    }
    let mixed = crate::filament_mixer::filament_is_mixed(config);
    let mut selected = None;
    let mut variant = Vec::new();
    for object in &model.objects {
        if !object.printable
            || object.instances.is_empty()
            || object.instances.iter().any(|instance| !instance.printable)
            || !object.layer_config_ranges.is_empty()
        {
            return None;
        }
        for volume in &object.volumes {
            let painted = volume.is_mm_painted() && !crate::engine::engine().painted_objects_read_the_model();
            if !volume.is_model_part() || !volume.printable() || painted {
                return None;
            }
            // PrintObject.cpp 3742-3806 resolves the part over its object,
            // material and global feature settings, then clamps the result.
            let region = crate::print_apply::region_config_from_model_volume(
                &base, None, volume, object, Some(model), count, &mut variant,
            );
            let slots = FEATURE_FILAMENT_KEYS.map(|key| region.opt_int(key));
            if slots.iter().any(|&s| s <= 0 || s as usize > count || mixed.get(s as usize - 1) == Some(&true)) {
                return None;
            }
            let slots = slots.map(|s| s as usize);
            if selected.is_some_and(|prev| prev != slots) {
                return None;
            }
            selected = Some(slots);
        }
    }
    selected
}

/// PrintApply.cpp 1045-1091, PrintObject.cpp 3742-3806. A single live
/// region can represent the model's walls if every printing part agrees.
fn common_model_wall_loops(model: &crate::model::Model, config: &DynamicPrintConfig) -> Option<u32> {
    let mut base = crate::print::faithful::static_config_defaults("PrintRegionConfig");
    *base.opt_int_mut("wall_loops") = config.opt_int("wall_loops");
    let count = crate::engine::engine().num_total_filaments(crate::gcode::wipe_tower::cfg_floats(config, "filament_diameter").len(), config);
    let mut selected = None;
    let mut variant = Vec::new();
    let mut overridden = false;
    for object in &model.objects {
        if !object.printable || object.instances.is_empty()
            || object.instances.iter().any(|instance| !instance.printable)
            || !object.layer_config_ranges.is_empty()
        {
            return None;
        }
        for volume in &object.volumes {
            if !volume.is_model_part() || !volume.printable() {
                return None;
            }
            overridden |= object.config.has("wall_loops") || volume.config.has("wall_loops")
                || volume.material(model).is_some_and(|m| m.config.has("wall_loops"));
            let region = crate::print_apply::region_config_from_model_volume(
                &base, None, volume, object, Some(model), count, &mut variant,
            );
            let walls = u32::try_from(region.opt_int("wall_loops")).ok()?;
            if selected.is_some_and(|prev| prev != walls) {
                return None;
            }
            selected = Some(walls);
        }
    }
    selected.filter(|_| overridden)
}


mod cli_bed_fit;
mod cli_check_downward;
mod cli_filament_map;
pub use cli_filament_map::FilamentMapRules;
pub use cli_check_downward::{record_upward_machines, DownwardPrinters, DownwardTarget, LoadDownwardPrinters};
mod cli_load_slice_inputs;
pub use cli_load_slice_inputs::{PrinterShape, ProjectFile, ProjectMerge, ProjectSettingsSteps};
mod cli_model_load;
mod cli_nozzle_options;
pub mod cli_failure_reason;
mod cli_plate_arrange;
pub mod cli_plate_plan;
pub use cli_plate_arrange::{bambu_prime_tower_box, box_of_bed_and_objects, PrimeTowerBox, PrimeTowerMisfit, TowerBed};
mod cli_plate_scope;
mod cli_project_archive;
pub mod cli_run_steps;
mod plate_filament_map;
mod project;
pub mod project_load;
mod project_presets;
pub use project_presets::{
    file_value_printed_by_variant, list_changed_over_presets, preset_resolution_failed_event, record_changed_settings, same_value_repeated_options,
    settings_of_config, stage_system_presets, variant_index_lists,
};
mod project_slice;
mod replace_filament;
mod object_filaments;
mod cli_percent_widths;
pub use object_filaments::LoadFilamentIds;
pub use cli_model_load::{classify_3mf, other_app_project, ThreeMfKind};
pub use cli_project_archive::{count_3mf_plates, read_zip_member, zip_member_unpacks};
pub use project::{slice_mode_assemble_list_for_cli, slice_mode_project_for_cli, SliceModeFailure};
pub use project_load::ProjectRefusal;
pub mod engine_events;
pub mod plate_checks;
pub mod plate_report;
pub mod run_exports;
pub mod run_steps;
pub mod validation_refusal;
pub mod settings_file;
pub use settings_file::BaseSettings;
pub use cli_failure_reason::add_failure_reason;
pub use engine_events::{emit_config_substitutions, emit_event, record_named_presets, record_process_switch};
pub use plate_filament_map::arrange_plate_extruders as plate_filaments;

struct ImportedProject {
    model: crate::model::Model,
    config: DynamicPrintConfig,
    plates: crate::format::bbs_3mf::PlateDataPtrs,
    /// The presets saved inside the project.
    presets: Vec<crate::preset::Preset>,
    /// The version of the program that wrote the file.
    file_version: crate::semver::Semver,
    /// The file is a project of the engine's kind (`m_is_bbl_3mf`).
    is_bbl_3mf: bool,
    /// What the engine changed or left out while it read the file's settings (`archive.config_subst`); its
    /// `unrecogized_keys` are the settings the engine has no definition for (src/cli_load_project_archive.cpp:141-144).
    substitutions: crate::config::ConfigSubstitutionContext,
    /// The folder the loader put the pictures and the G-code of the plates in; it goes with its last holder. An assemble list has none.
    files: Option<std::sync::Arc<tempfile::TempDir>>,
    /// The settings an engine with steps of its own made of the file's.
    loaded: Option<project_load::LoadedSettings>,
    /// The places of the model each `--replace-filament` changed.
    replaced_places: std::cell::OnceCell<Vec<i32>>,
    /// The settings of the run over it, where the command line has files of its own for them.
    as_loaded: Option<project::AsLoaded>,
    /// The copy of the file with its line widths in millimetres, which is read in its place.
    converted: Option<cli_percent_widths::PercentRewrite>,
    /// The plates on the bed of the printer the run moved it to.
    placed: Option<Vec<cli_load_slice_inputs::PlacedPlate>>,
    /// What that move means for a later arrangement.
    moved: cli_plate_plan::MovedProject,
    /// The model with the objects of the model files after the project, where the run has any.
    with_model_files: std::cell::OnceCell<crate::model::Model>,
    /// The plates of `--load-assemble-list`, where the run is made of one.
    assembled: Vec<cli_plate_plan::AssembledPlate>,
    /// The model and the towers once the run's steps are done ([`run_steps::RunSteps::prepare`]), which a run does once.
    prepared: std::cell::OnceCell<project::PreparedProject>,
}

/// bbs_3mf.cpp:2263-2331. The importer decides whether to read embedded
/// settings and custom tool changes based on the project's generator.
/// cli_layer_ranges.cpp 14-42 `fill_range_layer_heights`, with main.cpp
/// 11678-11702: every height range that states no layer height takes the
/// object's own (its `layer_height`, else the project's), before the engine
/// reads one out of each range (Slicing.cpp:250-251 dereferences it without a
/// check). Each filled range is reported as slicer_cli reports it, as a
/// `config_normalized` event `RangeLayerHeightFilled`. The print keeps the
/// filled heights (slicer_cli clears them from its model only after
/// Print::apply copied it).
fn fill_range_layer_heights(model: &mut crate::model::Model, project: &DynamicPrintConfig) {
    // main.cpp 11693 `mm`: an ostringstream's default format (%g, six significant digits).
    let mm = |v: f64| -> String {
        if v == 0. || !v.is_finite() {
            return format!("{v}");
        }
        let exponent = v.abs().log10().floor() as i32;
        if !(-5..6).contains(&exponent) {
            return format!("{v:e}");
        }
        let text = format!("{:.*}", (5 - exponent).max(0) as usize, v);
        if text.contains('.') { text.trim_end_matches('0').trim_end_matches('.').to_owned() } else { text }
    };
    for object in model.objects.iter_mut() {
        if object.layer_config_ranges.is_empty() {
            continue;
        }
        // cli_layer_ranges.cpp 14-19 range_layer_height.
        let height: f64 = if object.config.has("layer_height") {
            *object.config.get().opt_float("layer_height")
        } else {
            *project.opt_float("layer_height")
        };
        if !(height > 0.) {
            continue;
        }
        let name = object.name.clone();
        for (range, config) in object.layer_config_ranges.iter_mut() {
            if config.has("layer_height") {
                continue;
            }
            config.set_key_value("layer_height", Box::new(crate::config::ConfigOptionFloat::with_value(height)));
            let (min_z, max_z) = (range.0 .0, range.1 .0);
            let mut m = serde_json::Map::new();
            m.insert("event".into(), "config_normalized".into());
            m.insert("layer_height".into(), height.into());
            m.insert("max_z".into(), max_z.into());
            m.insert(
                "message".into(),
                format!(
                    "The height range {}-{} mm of '{}' states no layer height; it keeps the object's {} mm.",
                    mm(min_z), mm(max_z), name, mm(height)
                )
                .into(),
            );
            m.insert("min_z".into(), min_z.into());
            m.insert("object".into(), name.clone().into());
            m.insert("tag".into(), "RangeLayerHeightFilled".into());
            engine_events::write_record(&format!("[[SLICER_EVENT]] {}\n", serde_json::Value::Object(m)));
        }
    }
}

/// R1022 (gate LIVE_OBJECT_LAYER_HEIGHTS) — the layers of an object with its
/// own layer height, height ranges or variable layer height profile, as
/// PrintObject::slice() lays them (PrintObjectSlice.cpp:1099-1109:
/// update_layer_height_profile, PrintObject.cpp:3925-3967, then
/// generate_object_layers, Slicing.cpp:723-779) on the slicing parameters of
/// the object's config (PrintObject.cpp:3847-3859 compute_slicing_parameters;
/// the object config is the global one with the model object's settings over
/// it, PrintApply.cpp object_config_from_model_object). Returns the object's
/// layer height and the (lo, hi) pairs. The live 3MF mesh is one merged
/// object, so only a model of one object is laid this way, and a raft (whose
/// layers the live path lays itself) keeps the constant height; None keeps
/// the constant layer height.
fn object_layers_as_the_pin_lays(model: &crate::model::Model, config: &DynamicPrintConfig, object_height: f64) -> Option<(f64, Vec<f64>)> {
    use crate::config::ConfigBase;
    use crate::gcode::wipe_tower::cfg_float;
    use crate::print::faithful::PrintObject as FaithfulPrintObject;
    use crate::print_object::faithful::slicing_parameters_for_object_height;
    let [object] = model.objects.as_slice() else { return None };
    if !object.config.has("layer_height") && !object.has_custom_layering() {
        return None;
    }
    // A range fill_range_layer_heights could not fill (no positive height):
    // the pin would dereference a missing option (Slicing.cpp:250-251).
    if object.layer_config_ranges.values().any(|config| !config.has("layer_height")) {
        return None;
    }
    // An object that makes up for the filaments' shrinkage gets its layers from [`ShrinkageCompensation`].
    let uncompensated = crate::geometry::geometry::Vec3d::new(1., 1., 1.);
    let params = slicing_parameters_for_object_height(config, object, Some(model), object_height, Vec::new(), &uncompensated);
    if params.has_raft() {
        return None;
    }
    // PrintObject.cpp:3866-3873: the object's config over the global one.
    let mut object_config = crate::print::faithful::static_config_defaults("PrintObjectConfig");
    let keys = object_config.keys();
    let _ = object_config.apply_only(config, &keys, true);
    let filaments = crate::engine::engine().num_total_filaments(crate::gcode::wipe_tower::cfg_floats(config, "filament_diameter").len(), config);
    let object_config = crate::print_apply::object_config_from_model_object(&object_config, object, filaments, &mut Vec::new());
    let mut profile = Vec::new();
    let mut nozzle_range_reset = false;
    FaithfulPrintObject::update_layer_height_profile(object, &params, &mut profile, &mut nozzle_range_reset, None);
    if nozzle_range_reset {
        // PrintObjectSlice.cpp:1102-1105 (a warning of the step).
        log::warn!("The variable layer height profile has been reset because some layer heights exceed the allowed range of the current nozzle.");
    }
    let layers = crate::slicing::generate_object_layers(&params, &profile, object_config.opt_bool("precise_z_height"));
    if layers.len() < 2 {
        return None;
    }
    Some((cfg_float(&object_config, "layer_height"), layers))
}

/// What the compensation of the filaments' shrinkage changes in the objects of a print, for an engine that has it
/// (`Print::shrinkage_compensation()`), and the layers of objects whose filaments ask for other heights
/// (`Engine::filaments_may_change_layer_heights()`) or whose last layers end at the object's height (`precise_z_height`).
struct ShrinkageCompensation {
    /// The scale of the objects along each axis.
    scale: crate::geometry::geometry::Vec3d,
    /// The layers of the model's objects (`PrintObject::slice()`: `update_layer_height_profile()`, `generate_object_layers()`);
    /// none for an object on a raft, whose layers `Print::process()` lays.
    object_layers: Vec<Option<Vec<f64>>>,
}

impl ShrinkageCompensation {
    /// None where the objects keep their size and their layers.
    fn of_print(model: Option<&crate::model::Model>, settings: Option<&serde_json::Value>) -> Option<Self> {
        let (model, settings) = (model?, settings?);
        let full_config = crate::print::full_print_config_from_settings(settings);
        // PrintObjectSlice.cpp `generate_object_layers(m_slicing_params, layer_height_profile, m_config.precise_z_height.value)`:
        // the last layers are stretched to the object's height, so they are not those of a constant layer height.
        let precise_z_height = full_config.opt_bool("precise_z_height");
        let other_layers = precise_z_height || crate::engine::engine().filaments_may_change_layer_heights(&full_config);
        if !other_layers && !crate::engine::engine().filaments_compensate_shrinkage(&full_config) {
            return None;
        }
        let print = crate::support::tree_support_3d::assemble_faithful_print(model, &full_config);
        let scale = crate::engine::engine().print_shrinkage_compensation(&print);
        if !other_layers && scale == crate::geometry::geometry::Vec3d::new(1., 1., 1.) {
            return None;
        }
        let layers_of = |model_object: usize| {
            use crate::config::ConfigBase;
            let object = print.objects().iter().find(|object| object.m_model_object == model_object)?;
            let params = object.slicing_parameters();
            if params.has_raft() {
                return None;
            }
            let mut profile = Vec::new();
            crate::print::faithful::PrintObject::update_layer_height_profile(object.model_object(&print), params, &mut profile, &mut false, Some((&print, object)));
            Some(crate::slicing::generate_object_layers(params, &profile, object.config().opt_bool("precise_z_height")))
        };
        Some(Self { scale, object_layers: (0..model.objects.len()).map(layers_of).collect() })
    }

    /// `Transformation::get_matrix_with_applied_shrinkage_compensation()` of an instance's matrix without its place on the
    /// bed, as rows of the linear part and the translation.
    fn apply(&self, trafo: &mut [f64; 12]) {
        for (k, value) in trafo[..9].iter_mut().enumerate() {
            *value *= self.scale[k / 3];
        }
        trafo[11] *= self.scale.z;
    }

    fn object_layers(&self, model_object: usize) -> Option<Vec<f64>> {
        self.object_layers.get(model_object).cloned().flatten()
    }
}

/// Whether the engine's importer reads a 3MF's project settings (`ProjectReader`): whatever program wrote it, or only where
/// `3D/3dmodel.model` names one of the engine's applications as `<metadata name="Application">BambuStudio-<version>` with a
/// version that parses (`m_bambuslicer_generator_version`, bbs_3mf.cpp 4576-4581 and 2261-2271 of Bambu Studio); any other
/// file is another vendor's, and `dont_load_config` is set.
pub fn threemf_settings_are_read(path: &Path) -> Result<bool> {
    let reader = crate::engine::engine().project_reader();
    if reader.settings_of_every_file {
        return Ok(true);
    }
    use quick_xml::{events::Event, Reader};
    use zip::ZipArchive;
    let file = fs::File::open(path).with_context(|| format!("Failed to open 3MF file: {:?}", path))?;
    let mut archive = ZipArchive::new(file).with_context(|| format!("Failed to read 3MF ZIP: {:?}", path))?;
    let mut xml = String::new();
    match archive.by_name("3D/3dmodel.model") {
        Ok(mut entry) => {
            entry.read_to_string(&mut xml).ok();
        }
        Err(_) => return Ok(false),
    }
    let mut events = Reader::from_str(&xml);
    let mut in_application = false;
    let mut version = None;
    loop {
        match events.read_event() {
            Ok(Event::Start(tag)) if tag.name().as_ref() == b"metadata" => {
                in_application = tag
                    .try_get_attribute("name")
                    .ok()
                    .flatten()
                    .and_then(|a| a.unescape_value().ok().map(|v| v == "Application"))
                    .unwrap_or(false);
            }
            Ok(Event::Text(text)) if in_application => {
                let text = text.unescape().map(|t| t.into_owned()).unwrap_or_default();
                // bbs_3mf.cpp 4578-4580: `starts_with(m_curr_characters, "BambuStudio-")`, the version parsed.
                for application in reader.applications {
                    if let Some(rest) = text.strip_prefix(application) {
                        version = crate::semver::Semver::parse(rest);
                    }
                }
            }
            Ok(Event::End(tag)) if tag.name().as_ref() == b"metadata" => in_application = false,
            Ok(Event::Eof) | Err(_) => break,
            _ => {}
        }
    }
    Ok(version.is_some())
}

/// A project 3MF (it carries `Metadata/project_settings.config`, main.cpp classify_3mf) that
/// another program wrote ([`threemf_settings_are_read`] false): its settings are not read.
pub fn threemf_is_foreign_project(path: &Path) -> bool {
    let has_settings = fs::File::open(path)
        .ok()
        .and_then(|f| zip::ZipArchive::new(f).ok())
        .is_some_and(|mut a| a.by_name("Metadata/project_settings.config").is_ok());
    has_settings && matches!(threemf_settings_are_read(path), Ok(false))
}

/// The full print config's defaults as a project settings file (`DynamicPrintConfig::
/// full_print_config()`, written as ConfigBase::save_to_json writes a project's): the config a
/// 3MF from another vendor is sliced with (bbs_3mf.cpp 2322-2325 leaves the loaded config empty).
fn full_print_config_defaults_json() -> Result<String> {
    use crate::config::{ConfigBase, ConfigOptionResolver, ConfigOptionType};
    let config = DynamicPrintConfig::full_print_config();
    let mut map = serde_json::Map::new();
    for key in config.keys() {
        let Some(opt) = config.option(&key) else { continue };
        // Config.cpp save_to_json: a scalar as its serialization, a vector as the list of its
        // values. A vector of enums whose option definition carries no key map here cannot be
        // written; it is left out, which reads back as the same default.
        if opt.r#type() == ConfigOptionType::CoEnums {
            continue;
        }
        if opt.is_scalar() {
            if let Ok(text) = opt.serialize() {
                map.insert(key, text.into());
            }
        } else if let Some(values) = opt.as_vector_base().and_then(|v| v.vserialize().ok()) {
            map.insert(key, serde_json::Value::Array(values.into_iter().map(serde_json::Value::String).collect()));
        }
    }
    if crate::faithful_gate("CLI_SET_DEFAULT_CONFIG_KEYS") {
        set_default_config_keys(&config, &mut map);
    }
    Ok(serde_json::Value::Object(map).to_string())
}

/// main.cpp 1111-1376 `set_default_config` (Bambu build), the base every run's settings are laid
/// over: the keys it adds beside `FullPrintConfig::defaults()` (the preset ids, the printer
/// technology and the filament options it initialises when they are missing). A float, int or
/// percent option is created from its definition (`ConfigBase::option<T>(key, true)` checks the
/// type tag only, so a nullable definition's default is kept) and takes the initial value only when
/// that default is empty; a bool option is looked up without creating it and takes the initial value
/// when it is missing or empty (main.cpp 1253-1275): `FullPrintConfig::defaults()` holds it, so that
/// `filament_enable_overhang_speed` is on (`CLI_SET_DEFAULT_CONFIG_BOOLS`).
fn set_default_config_keys(config: &DynamicPrintConfig, map: &mut serde_json::Map<String, serde_json::Value>) {
    use crate::config::{ConfigBase, ConfigOptionResolver};
    const FILAMENT_KEYS: [(&str, &str); 36] = [
        ("filament_flow_ratio", "1"), ("filament_max_volumetric_speed", "0"), ("filament_ramming_volumetric_speed", "0"),
        ("filament_pre_cooling_temperature", "0"), ("filament_ramming_travel_time", "0"),
        ("filament_ramming_volumetric_speed_nc", "0"), ("filament_pre_cooling_temperature_nc", "0"),
        ("filament_ramming_travel_time_nc", "0"), ("filament_retraction_length", "0.8"), ("filament_retract_length_nc", "0"),
        ("filament_z_hop", "0"), ("filament_retract_restart_extra", "0"), ("filament_retraction_speed", "20"),
        ("filament_deretraction_speed", "20"), ("filament_retraction_minimum_travel", "0"),
        ("filament_retract_when_changing_layer", "0"), ("filament_wipe", "0"), ("filament_wipe_distance", "0"),
        ("filament_retract_before_wipe", "0%"), ("filament_long_retractions_when_cut", "0"),
        ("filament_retraction_distances_when_cut", "0"), ("long_retractions_when_ec", "0"),
        ("retraction_distances_when_ec", "0"), ("filament_flush_volumetric_speed", "0"),
        ("override_process_overhang_speed", "0"), ("filament_enable_overhang_speed", "0"),
        ("filament_adaptive_volumetric_speed", "0"), ("filament_bridge_speed", "0"), ("filament_overhang_1_4_speed", "0"),
        ("filament_overhang_2_4_speed", "0"), ("filament_overhang_3_4_speed", "0"), ("filament_overhang_4_4_speed", "0"),
        ("filament_overhang_totally_speed", "0"), ("nozzle_temperature", "200"), ("nozzle_temperature_initial_layer", "200"),
        ("bed_temperature", "60"),
    ];
    // main.cpp 1123-1125 and 1343.
    map.entry("print_settings_id").or_insert_with(|| "".into());
    map.entry("filament_settings_id").or_insert_with(|| serde_json::json!([""]));
    map.entry("printer_settings_id").or_insert_with(|| "".into());
    map.entry("printer_technology").or_insert_with(|| "FFF".into());
    let def = config.def();
    for (key, initial) in FILAMENT_KEYS.into_iter().chain([("bed_temperature_initial_layer", "60")]) {
        if map.contains_key(key) {
            continue;
        }
        let Some(option_def) = def.and_then(|d| d.get(key)) else { continue };
        let is_bool = matches!(option_def.r#type, crate::config::ConfigOptionType::CoBools);
        let defaults = if is_bool && crate::faithful_gate("CLI_SET_DEFAULT_CONFIG_BOOLS") {
            // cli_filament_config.cpp:177-184: the option is in the config already, since set_default_config starts
            // from FullPrintConfig::defaults() (:295), and a value it has is kept.
            config.option(key).and_then(|o| o.as_vector_base()).and_then(|v| v.vserialize().ok())
        } else if is_bool {
            None
        } else {
            option_def.default_value.as_ref().and_then(|o| o.as_vector_base()).and_then(|v| v.vserialize().ok())
        };
        let values = defaults.filter(|v| !v.is_empty()).unwrap_or_else(|| vec![initial.to_owned()]);
        map.insert(key.to_owned(), serde_json::Value::Array(values.into_iter().map(serde_json::Value::String).collect()));
    }
}

/// cli_load_slice_inputs.cpp:1320-1330: the settings a run's presets and files are laid over, the engine's defaults, on Bambu Studio's
/// build with those of `set_default_config` (cli_filament_config.cpp:293-345).
pub fn set_default_config() -> crate::config::CfgResult<DynamicPrintConfig> {
    use crate::config::{ConfigBase, ConfigOptionInts, ConfigOptionResolver, ConfigOptionStrings};
    let mut config = DynamicPrintConfig::full_print_config();
    // The static defaults hold the lists of choices without the names of their values.
    for (key, def) in crate::print_config::config_def::print_config_def().options.iter() {
        if def.r#type == crate::config::ConfigOptionType::CoEnums && config.has(key) {
            config.set_key_value(key, def.create_default_option()?);
        }
    }
    if crate::engine::engine().front_end_sets_filament_defaults() {
        let mut added = serde_json::Map::new();
        set_default_config_keys(&config, &mut added);
        let mut settings = serde_json::Value::Object(added);
        settings[crate::print::SETTINGS_OF_CONFIG] = true.into();
        config.apply(&crate::print::full_print_config_from_settings(&settings), true)?;
        config.set_deserialize_strict("print_settings_id", "", false)?;
        config.set_key_value("filament_settings_id", Box::new(ConfigOptionStrings::from_values(vec![String::new()])));
        config.set_deserialize_strict("printer_settings_id", "", false)?;
        config.set_key_value("filament_map", Box::new(ConfigOptionInts::from_values(vec![1])));
        config.set_key_value("filament_volume_map", Box::new(ConfigOptionInts::from_values(vec![0])));
    }
    Ok(config)
}

/// main.cpp 10535-10583 (Bambu build): the front end turns the prime tower off when there is no
/// actual multi-material printing: a project that declares one filament or none (the roster of
/// filament_colour / filament_settings_id / filament_ids / filament_type / filament_diameter,
/// main.cpp project_filament_count), or several of one colour all mapped to one extruder
/// (filament_colour all equal and filament_map all equal); the CONFIG_BLOCK then says 0.
fn disable_prime_tower_without_multi_material(settings: &mut serde_json::Value, flags: Option<&SliceOverrides<'_>>) {
    // The flags are laid over the plate's settings once more behind this step.
    if flags.is_some_and(|flags| flags.values.contains_key("enable_prime_tower")) {
        return;
    }
    let values = |key: &str| -> Vec<String> {
        match settings.get(key) {
            Some(serde_json::Value::Array(a)) => a.iter().map(|v| v.as_str().map(str::to_owned).unwrap_or_else(|| v.to_string())).collect(),
            Some(serde_json::Value::String(s)) if !s.is_empty() => s.split(',').map(str::to_owned).collect(),
            _ => Vec::new(),
        }
    };
    let enabled = match settings.get("enable_prime_tower") {
        Some(serde_json::Value::String(s)) => s == "1" || s == "true",
        Some(serde_json::Value::Bool(b)) => *b,
        _ => false,
    };
    if !enabled {
        return;
    }
    let project_filaments = ["filament_colour", "filament_settings_id", "filament_ids", "filament_type", "filament_diameter"]
        .iter()
        .map(|key| values(key).len())
        .max()
        .unwrap_or(0);
    let mut disable = project_filaments <= 1;
    if !disable {
        let colours = values("filament_colour");
        let map = values("filament_map");
        let all_same = |v: &[String]| !v.is_empty() && v.iter().all(|x| *x == v[0]);
        disable = all_same(&colours) && all_same(&map);
    }
    if disable {
        settings["enable_prime_tower"] = "0".into();
    }
}

/// Print.cpp 3241-3262 `update_filament_maps_to_config`: the slice writes the nozzle each filament
/// was grouped to back into `filament_nozzle_map`, which the CONFIG_BLOCK shows. On a printer of one
/// extruder carrying one nozzle every filament prints with nozzle 0 (FilamentGroup's single-nozzle
/// result), whatever the project saved; with more nozzles the map comes from the grouping (not here).
fn publish_single_nozzle_map(settings: &mut serde_json::Value) {
    let count = |key: &str| -> usize {
        match settings.get(key) {
            Some(serde_json::Value::Array(a)) => a.len(),
            Some(serde_json::Value::String(s)) if !s.is_empty() => s.split(',').count(),
            _ => 0,
        }
    };
    let max_nozzles = match settings.get("extruder_max_nozzle_count") {
        Some(serde_json::Value::Array(a)) => a.iter().filter_map(|v| v.as_str()?.parse::<i64>().ok()).max().unwrap_or(1),
        Some(serde_json::Value::String(s)) => s.split(',').filter_map(|v| v.trim().parse::<i64>().ok()).max().unwrap_or(1),
        _ => 1,
    };
    let n = count("filament_nozzle_map");
    if count("nozzle_diameter") != 1 || max_nozzles > 1 || n == 0 {
        return;
    }
    settings["filament_nozzle_map"] = serde_json::Value::Array(vec![serde_json::Value::String("0".into()); n]);
}

/// The settings ask for a tree support type with something to support or a raft, the condition
/// the STL path hands its Model over on (`support_type` tree, and `enable_support`, a raft or
/// enforced layers; PrintObject.cpp 5920-5934 picks TreeSupport for a tree type).
fn settings_ask_tree_support(settings: &serde_json::Value) -> bool {
    let text = |key: &str| -> String {
        match settings.get(key) {
            Some(serde_json::Value::String(s)) => s.clone(),
            Some(serde_json::Value::Array(a)) => a.first().and_then(|v| v.as_str()).unwrap_or_default().to_owned(),
            _ => String::new(),
        }
    };
    let number = |key: &str| text(key).parse::<i64>().unwrap_or(0);
    text("support_type").starts_with("tree")
        && (text("enable_support") == "1" || number("raft_layers") > 0 || number("enforce_support_layers") > 0)
}

/// Config.cpp 1088-1137 (ConfigBase::load_from_json, which reads a settings file and a project's
/// settings): an old file's `close_fan_the_first_x_layers` is copied to
/// `close_additional_fan_first_x_layers`, and the optional auxiliary fan's four keys fall back to the
/// standard fan's (Config.cpp 43-48 `s_aux_fan_standard_to_optional_keys`) when the file sets the
/// standard key and not the optional one. The new keys load_from_json adds to
/// `different_settings_to_system` do not reach slicer_cli's CONFIG_BLOCK (the value printed is the
/// file's), so they are not added here.
fn apply_load_from_json_fan_fallbacks(settings: &mut serde_json::Value) {
    const AUX_FAN: [(&str, &str); 4] = [
        ("additional_cooling_fan_speed", "optional_cooling_fan_speed"),
        ("close_additional_fan_first_x_layers", "close_optional_fan_first_x_layers"),
        ("first_x_layer_fan_speed", "first_x_layer_optional_fan_speed"),
        ("additional_fan_full_speed_layer", "optional_fan_full_speed_layer"),
    ];
    let Some(map) = settings.as_object_mut() else { return };
    // Config.cpp 1088-1106
    if map.contains_key("close_fan_the_first_x_layers") && !map.contains_key("close_additional_fan_first_x_layers") {
        let value = map["close_fan_the_first_x_layers"].clone();
        map.insert("close_additional_fan_first_x_layers".to_owned(), value);
    }
    // Config.cpp 1111-1131
    for (standard, optional) in AUX_FAN {
        if !map.contains_key(standard) || map.contains_key(optional) {
            continue;
        }
        let value = map[standard].clone();
        map.insert(optional.to_owned(), value);
    }
}

fn load_bbs_model_and_config(path: &Path) -> Result<ImportedProject> {
    read_bbs_project(path, crate::format::bbs_3mf::LoadStrategy::LoadModel | crate::format::bbs_3mf::LoadStrategy::LoadConfig)
}

/// The project with the objects of plate `plate_id` only (bbs_3mf.cpp 2479-2499, 2809-2821), every plate's when
/// it is 0. The plates' own data is read for all of them. The project's settings go over the engine's defaults, as
/// src/cli_load_slice_inputs.cpp:1325 (`set_default_config`) has them before the archive is read: what
/// `load_from_json` makes of a setting the file does not have, such as the optional fan's (Config.cpp 1091-1125 at
/// 7aff212), it makes only where there is no value yet.
fn load_bbs_plate_and_config(path: &Path, plate_id: i32) -> Result<ImportedProject> {
    use crate::config::ConfigBase;
    use crate::format::bbs_3mf::LoadStrategy;
    let mut config = DynamicPrintConfig::new();
    if crate::faithful_gate("PROJECT_OVER_DEFAULTS") {
        config.apply(&DynamicPrintConfig::full_print_config(), true)?;
    }
    read_bbs_project_plate(path, LoadStrategy::LoadModel | LoadStrategy::LoadConfig, plate_id, config)
}

fn read_bbs_project(path: &Path, strategy: crate::format::bbs_3mf::LoadStrategy) -> Result<ImportedProject> {
    read_bbs_project_plate(path, strategy, 0, DynamicPrintConfig::new())
}

fn read_bbs_project_plate(path: &Path, strategy: crate::format::bbs_3mf::LoadStrategy, plate_id: i32, mut config: DynamicPrintConfig) -> Result<ImportedProject> {
    use crate::config::{ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    use crate::format::bbs_3mf::load_bbs_3mf;

    // src/cli_run_cleanup.cpp:173
    let backup = tempfile::Builder::new().prefix("slicer_cli_load-").rand_bytes(8).tempdir().context("Creating the 3MF model backup directory")?;
    let mut model = crate::model::Model::new();
    model.set_backup_path(backup.path().to_str().context("3MF backup path is not UTF-8")?);
    let mut substitutions = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    let mut plates = Vec::new();
    let mut presets = Vec::new();
    let mut file_version = crate::semver::Semver::new();
    let mut is_bbl_3mf = false;
    let loaded = load_bbs_3mf(
        path.to_str().context("3MF model path is not UTF-8")?, &mut config, &mut substitutions,
        &mut model, &mut plates, &mut presets, Some(&mut is_bbl_3mf), &mut file_version, None,
        strategy, None, plate_id, None, None, None, None,
    )?;
    anyhow::ensure!(loaded, "Failed to load the model settings from {}", path.display());
    model.set_backup_path("detach");
    // src/cli_load_project_archive.cpp:153-167: a loader that reads the settings of every 3MF does not flag another fork's project,
    // which its app opens as a project all the same.
    let names_printer = || crate::config::ConfigOptionResolver::option(&config, "printer_settings_id").and_then(|id| id.serialize().ok()).is_some_and(|id| !id.is_empty());
    is_bbl_3mf |= crate::engine::engine().load_project_settings().is_some() && names_printer();
    // src/cli_load_project_archive.cpp:141-144: a project line without a key is not a setting.
    substitutions.unrecogized_keys.retain(|key| !key.is_empty());
    Ok(ImportedProject {
        model, config, plates, presets, file_version, is_bbl_3mf, substitutions, files: Some(backup.into()), loaded: None, replaced_places: Default::default(),
        as_loaded: None, converted: None, placed: None, moved: Default::default(), with_model_files: Default::default(), prepared: Default::default(), assembled: Vec::new(),
    })
}

/// Slice a model file to G-code using a BambuStudio `project_settings.config` JSON.
///
/// * `input` — path to the model. Currently only STL is supported (3MF returns an
///   error; the `slicer-cli` binary handles 3MF separately via its own loader).
/// * `settings_json` — path to a BambuStudio-format settings JSON (the same JSON the
///   C++ `slicer_cli` binary accepts via `--config`).
/// * `output` — path to write the generated G-code to.
pub fn slice_to_gcode(input: &Path, settings_json: &Path, output: &Path) -> Result<()> {
    slice_to_gcode_with_legacy_gcode(input, settings_json, output, LegacyGcode::Normalize)
}

/// Settings from the root command line, applied after selecting the job profile
/// (main.cpp 10614-10681). The legacy fill_density key is a separate dynamic
/// option in the exported config alongside sparse_infill_density.
///
/// `values` holds `--temp` under [`TEMP_FLAG`], apart from the engine's own `--nozzle-temperature`: the first sets every
/// filament's temperature, the second is the list as it was given.
pub struct SliceOverrides<'a> {
    pub values: &'a std::collections::BTreeMap<String, String>,
    pub fill_density: Option<i32>,
    pub report_rejections: &'a dyn Fn(),
}

/// `--temp` in [`SliceOverrides::values`].
pub const TEMP_FLAG: &str = "temp";

// main.cpp 9696–9790. The root CLI resolves a printer variant against the
// preset catalogue. The engine owns the config at this point in the slice.
pub struct NozzleOverride<'a> {
    pub given: &'a str,
    pub inherited: Option<&'a DynamicPrintConfig>,
    pub check_variant: &'a dyn Fn(&DynamicPrintConfig, &str) -> Option<NozzleVariantRefusal>,
    pub rejected: &'a dyn Fn(),
}

#[derive(Debug)]
pub struct NozzleVariantRefusal {
    pub given: String,
    pub printer_variant: String,
    pub printer_preset: String,
    pub message: String,
}

impl std::fmt::Display for NozzleVariantRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result { f.write_str(&self.message) }
}

impl std::error::Error for NozzleVariantRefusal {}

// main.cpp 7244–7257. std::stof checks the prefix, but the option reads
// the original string into doubles. A scalar leaves the extruder count intact.
fn apply_command_line_nozzle(config: &mut DynamicPrintConfig, raw: &str) -> bool {
    use crate::config::{ConfigBase, ConfigOptionResolver};
    if !crate::config::valid_float_prefix(raw) { return false; }
    let count = config.option("nozzle_diameter").and_then(|v| v.vector_values_any()?.downcast_ref::<Vec<f64>>())
        .map_or(1, |rows| rows.len().max(1));
    let text = if count > 1 && !raw.contains(',') {
        vec![raw; count].join(",")
    } else { raw.into() };
    config.set_deserialize_strict("nozzle_diameter", &text, false).is_ok()
}

// main.cpp 7267-7327. The Bambu nozzle option is nullable: the native
// strict setter stores one value before Print::apply expands it. The two
// active plate options keep their own vector lengths.
fn apply_cli_temperature(config: &mut DynamicPrintConfig, key: &str, value: &str) -> Result<Vec<String>> {
    use crate::config::{ConfigBase, ConfigEnum, ConfigOptionInts, ConfigOptionResolver};
    use crate::print_config::config_def::bed_temp_key_of_engine;

    let temperature: i32 = value.parse()?;
    let fill_rows = |config: &mut DynamicPrintConfig, name: &str| -> Result<bool> {
        if let Some(rows) = config.option_mut(name, true)?
            .and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionInts>())
        {
            *rows = ConfigOptionInts::with_size(rows.values.len().max(1), temperature);
            Ok(true)
        } else {
            Ok(false)
        }
    };

    if key == TEMP_FLAG {
        let key = "nozzle_temperature";
        if !fill_rows(config, key)? {
            config.set_deserialize_strict(key, value, false)?;
        }
        return Ok(vec![key.to_owned()]);
    }
    config.set_key_value(key, Box::new(ConfigOptionInts::from_values(vec![temperature])));
    let mut keys = vec![key.to_owned()];
    if let Some(bed) = config.option("curr_bed_type") {
        let plate = bed.get_int()?;
        for name in [bed_temp_key_of_engine(plate, false), bed_temp_key_of_engine(plate, true)] {
            if !name.is_empty() && fill_rows(config, &name)? {
                keys.push(name);
            }
        }
    }
    Ok(keys)
}

// main.cpp 735–756, 770–850, 883. An external bundle first applies the
// settings-file conversion, then accepts additional JSON types per key.
// printer_variant is metadata in the second pass and keeps its first-pass value.
const PRINTER_PROFILE_KEYS: [&str; 4] = ["nozzle_diameter", "printer_model", "printer_variant", "printer_settings_id"];

// main.cpp 808–850. These scalar strings, booleans and float vectors use
// a comma separator and std::to_string(double) for numeric array elements.
fn external_profile_token(value: &serde_json::Value) -> Option<String> {
    use serde_json::Value;
    match value {
        Value::String(s) => Some(s.clone()),
        Value::Bool(b) => Some(u8::from(*b).to_string()),
        Value::Number(n) if n.is_f64() => Some(format!("{:.6}", n.as_f64()?)),
        Value::Number(n) => n.as_i64().map(|v| v as i32).or_else(|| n.as_u64().map(|v| v as i32))
            .map(|v| v.to_string()),
        Value::Array(items) => Some(items.iter().filter_map(|item| match item {
            Value::String(s) => Some(s.clone()),
            Value::Number(n) => Some(format!("{:.6}", n.as_f64()?)),
            _ => None,
        }).collect::<Vec<_>>().join(",")),
        _ => None,
    }
}

fn external_printer_config(path: &Path, settings: &serde_json::Value) -> Result<DynamicPrintConfig> {
    use crate::config::{ConfigBase, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};

    let mut config = DynamicPrintConfig::new();
    let mut context = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut reason = String::new();
    config.load_from_json_with_context(path.to_str().context("Profile path is not UTF-8")?,
        &mut context, false, &mut Default::default(), &mut reason);
    if !reason.is_empty() {
        config = DynamicPrintConfig::new();
    }
    for key in ["nozzle_diameter", "printer_model", "printer_settings_id"] {
        let Some(token) = external_profile_token(&settings[key]) else { continue };
        if !token.is_empty() && token != "nil" {
            let _ = config.set_deserialize(key, &token, &mut context, false);
        }
    }
    Ok(config)
}

// main.cpp 9550–9596 overlays each file's actual settings on the project.
// The BBS reader decides whether the project is allowed to supply them.
fn resolve_project_printer(input: &Path, path: Option<&Path>, saved: Option<&str>, settings: &mut serde_json::Value,
    imported: Option<&DynamicPrintConfig>) -> Result<()> {
    use crate::config::ConfigOptionResolver;
    let file = match path { Some(path) => external_printer_config(path, settings)?, None => DynamicPrintConfig::new() };
    let needs_saved = PRINTER_PROFILE_KEYS.iter().any(|key| !file.has(key)) &&
        saved.and_then(|s| serde_json::from_str::<serde_json::Value>(s).ok()).is_some_and(|project|
            PRINTER_PROFILE_KEYS.iter().any(|key| !file.has(key) && project.get(key).is_some()));
    // Reuse an existing import. A profile lookup alone does not need the
    // meshes or instances (bbs_3mf.hpp 169–181, LoadStrategy::LoadConfig).
    let saved_config;
    let project = if !needs_saved {
        None
    } else if let Some(config) = imported {
        Some(config)
    } else {
        saved_config = read_bbs_project(input, crate::format::bbs_3mf::LoadStrategy::LoadConfig)?.config;
        Some(&saved_config)
    };
    for key in PRINTER_PROFILE_KEYS {
        let option = file.option(key).or_else(|| project?.option(key));
        if let Some(option) = option {
            if key == "nozzle_diameter" {
                let rows = option.vector_values_any().and_then(|a| a.downcast_ref::<Vec<f64>>())
                    .context("Expected a nozzle diameter vector")?;
                let values: Vec<_> = rows.iter().map(|v| if v.is_nan() { "nil".into() } else { v.to_string() }).collect();
                settings[key] = values.into();
            } else {
                settings[key] = option.serialize()?.into();
            }
        } else if let Some(obj) = settings.as_object_mut() {
            obj.remove(key);
        }
    }
    Ok(())
}

const EXTRUSION_MODE: &str = "use_relative_e_distances";

/// main.cpp 735–756, 808–850, 883: external profiles get a second per-key
/// pass. Numeric array elements and floating scalars use std::to_string(double).
fn external_extrusion_mode(path: &Path, value: &serde_json::Value) -> Option<bool> {
    use crate::config::{config_helpers::enum_looks_like_true_value, ConfigBase, ConfigOptionResolver,
        ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    let token = external_profile_token(value)?;
    if !token.is_empty() && token != "nil" {
        // Config.hpp 1866–1878, Config.cpp 692–706 (substitutions enabled).
        return Some(token == "1" || enum_looks_like_true_value(&token));
    }
    // The second pass skips this token. The first file load may still have
    // applied a string or a nested string array (Config.cpp 900–942, 1074–1084).
    let mut file = DynamicPrintConfig::new();
    let mut ctx = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    let mut reason = String::new();
    file.load_from_json_with_context(path.to_str()?, &mut ctx, false, &mut Default::default(), &mut reason);
    if reason.is_empty() { file.option(EXTRUSION_MODE)?.get_bool().ok() } else { None }
}

/// A BBS file consumes strings and string arrays only. The importer also
/// checks the model's generator before accepting its config (bbs_3mf.cpp
/// 2263–2331). A project that could request absolute E needs the imported value.
fn project_can_select_absolute(value: Option<&serde_json::Value>) -> bool {
    match value {
        Some(serde_json::Value::String(s)) => s != "1" && !crate::config::config_helpers::enum_looks_like_true_value(s),
        Some(serde_json::Value::Array(_)) => true,
        _ => false,
    }
}

/// A setting of numbers in the form of a settings file, each number in full: the text of a setting (`ConfigOption::serialize()`)
/// keeps six digits, and the C++ hands the numbers themselves on. None for a setting of another type.
fn numbers_in_full(option: &dyn crate::config::ConfigOption) -> Result<Option<serde_json::Value>> {
    use crate::config::{ConfigOptionType as Kind, ConfigOptionFloatOrPercent, ConfigOptionPoint, ConfigOptionPoint3, ConfigOptionPoints, ConfigOptionPointsGroups, FloatOrPercent};
    let point = |p: &crate::geometry::Vec2d| format!("{}x{}", p.x, p.y);
    let number = |value: f64, percent| if value.is_nan() { "nil".into() } else if percent { format!("{value}%") } else { value.to_string() };
    Ok(Some(match option.r#type() {
        Kind::CoFloat | Kind::CoPercent => number(option.get_float()?, option.r#type() == Kind::CoPercent).into(),
        Kind::CoFloatOrPercent => {
            let v = option.as_any().downcast_ref::<ConfigOptionFloatOrPercent>().context("Expected a float or percentage")?;
            number(v.value, v.percent).into()
        }
        Kind::CoFloats | Kind::CoPercents => {
            let rows = option.vector_values_any().and_then(|v| v.downcast_ref::<Vec<f64>>()).context("Expected float rows")?;
            rows.iter().map(|v| number(*v, option.r#type() == Kind::CoPercents)).collect::<Vec<_>>().into()
        }
        Kind::CoFloatsOrPercents => {
            let rows = option.vector_values_any().and_then(|v| v.downcast_ref::<Vec<FloatOrPercent>>()).context("Expected float or percentage rows")?;
            rows.iter().map(|v| number(v.value, v.percent)).collect::<Vec<_>>().into()
        }
        // Config.hpp:1503-1510 writes a comma: "0x1" would be read as a hexadecimal number
        Kind::CoPoint => {
            let p = &option.as_any().downcast_ref::<ConfigOptionPoint>().context("Expected a point")?.value;
            format!("{},{}", p.x, p.y).into()
        }
        Kind::CoPoint3 => {
            let p = &option.as_any().downcast_ref::<ConfigOptionPoint3>().context("Expected a 3D point")?.value;
            format!("{},{},{}", p.x, p.y, p.z).into()
        }
        Kind::CoPoints => option.as_any().downcast_ref::<ConfigOptionPoints>().context("Expected points")?.values.iter().map(point).collect::<Vec<_>>().into(),
        Kind::CoPointsGroups => option.as_any().downcast_ref::<ConfigOptionPointsGroups>().context("Expected point groups")?.values.iter()
            .map(|group| group.iter().map(point).collect::<Vec<_>>().join(",")).collect::<Vec<_>>().into(),
        _ => return Ok(None),
    }))
}

// main.cpp 5493–5517 applies the resolved parent and the file's own typed
// options over the job. Keep doubles at full precision in the JSON bridge.
fn apply_inherited_profile(settings: &mut serde_json::Value, inherited: &DynamicPrintConfig) -> Result<()> {
    use crate::config::{ConfigBase, ConfigOptionResolver, ConfigOptionType as Kind};
    for key in inherited.keys() {
        let option = inherited.option(&key).context("Missing inherited option")?;
        let value: serde_json::Value = match numbers_in_full(option)? {
            Some(value) => value,
            None if option.r#type() == Kind::CoString => option.single_value_any().and_then(|value| value.downcast_ref::<String>()).context("Expected a string")?.clone().into(),
            None => match option.as_vector_base() {
                Some(v) => v.vserialize()?.into(),
                None => option.serialize()?.into(),
            },
        };
        settings[&key] = value;
    }
    Ok(())
}

/// Root CLI settings for one slice. Only explicit settings files are eligible
/// for the bundled parent lookup (main.cpp 5459–5517, 9554–9568).
#[derive(Clone, Copy, Default)]
pub struct CliJobSettings<'a> {
    pub overrides: Option<&'a SliceOverrides<'a>>,
    pub nozzle: Option<&'a NozzleOverride<'a>>,
    pub load_parent: Option<&'a dyn Fn(&Path, &serde_json::Value) -> Option<DynamicPrintConfig>>,
    /// main.cpp 9701-9736, 9806-9821: the plate type the printer preset of a
    /// settings-file run selects, from its printer_model, printer_variant and
    /// printer_settings_id; the root CLI reports it and returns the
    /// curr_bed_type value.
    pub printer_plate: Option<&'a dyn Fn(&str, &str, &str) -> Option<String>>,
    /// R1047 CLI_NO_CHECK_FLAG: `--no-check` when given (main.cpp 11888-11894: `print.set_no_check_flag(value)` only
    /// when the flag is given; cli_run_steps.cpp 334).
    pub no_check: Option<bool>,
    /// `--allow-rotations`: the arrangement may turn the objects.
    pub allow_rotations: bool,
    /// `--project-settings-as-saved`: a project slices with the values saved in the file, not over the presets this engine
    /// ships (cli_load_project_archive.cpp `load_desktop_project_presets`).
    pub project_settings_as_saved: bool,
    /// `--skip-modified-gcodes`: the G-code the maker put between layers is left out (cli_load_settings.cpp:3392-3399).
    pub skip_modified_gcodes: bool,
    /// The refusal of a project saved for a printer this engine does not have, from its `printer_model`
    /// (cli_load_project_archive.cpp:636-698 `check_project_version`, cli_printer_catalog.cpp).
    pub printer_not_in_engine: Option<&'a dyn Fn(&str) -> Option<String>>,
    /// The settings of a model file's job as the command line puts them together from named presets and settings files
    /// (cli_load_slice_inputs.cpp `load_named_and_file_profiles`, `merge_slice_settings`), asked for once the model files
    /// are loaded. With it no settings file is read here.
    pub base_settings: Option<&'a dyn Fn(&crate::model::Model) -> Result<BaseSettings>>,
    /// The same for a project 3MF, over the project's own settings. With it no settings file is read here.
    pub project_settings: Option<ProjectSettingsSteps<'a>>,
    pub allows: Allows,
    /// `--downward-check`: the printers every plate of the project is checked for.
    pub downward_printers: Option<LoadDownwardPrinters<'a>>,
    /// `--replace-filament`, each filament and the one in its place.
    pub replace_filaments: &'a [(i32, i32)],
    /// `--load-filament-ids`
    pub load_filament_ids: LoadFilamentIds<'a>,
    /// `--estimate-mode`
    pub estimate_mode: bool,
    /// `--slice 0`: the run slices every plate.
    pub every_plate: bool,
    /// The printer preset the run moves a project to, by name (`preset_switch`, `printer_preset`).
    pub switched_to: Option<&'a str>,
    /// What the run writes beside its G-code and result.json (`--export-3mf` and the like).
    pub exports: Option<&'a dyn run_exports::RunExports>,
    /// What the run does with its models and plates before it slices, from its flags.
    pub run_steps: Option<&'a dyn run_steps::RunSteps>,
    /// `--slice N`, 0 without it.
    pub slice_plate: i32,
    /// `--plate N`, 0 without it.
    pub plate_id: i32,
}

/// A plate of a project that moves to another printer by its preset's name ([`crate::engine::Engine::front_end_trims_filaments_for_switch`]).
pub struct TrimForSwitch<'a> {
    pub plate: &'a mut crate::model::Model,
    /// Every object of the run, at the first plate of a load.
    pub run_model: Option<&'a crate::model::Model>,
    pub printer: &'a str,
    pub plate_id: i32,
}

/// The refusals a flag of the command line lifts.
#[derive(Clone, Copy, Default)]
pub struct Allows {
    /// `--allow-newer-file`: a project a newer version of the engine saved.
    pub newer_file: bool,
    /// `--allow-substitution`: a word of a project that this engine has no meaning for.
    pub substitution: bool,
    /// `--allow-mix-temp`: filaments of high and low temperature on one plate.
    pub mix_temp: bool,
}

impl CliJobSettings<'_> {
    fn apply_file_parent(&self, path: Option<&Path>, settings: &mut serde_json::Value) -> Result<Option<String>> {
        let resolved = self.load_parent.zip(path).and_then(|(load, file)| load(file, settings));
        let Some(parent) = resolved.as_ref().or_else(|| self.nozzle.and_then(|n| n.inherited)) else {
            return Ok(None);
        };
        apply_inherited_profile(settings, parent)?;
        // main.cpp 5508 puts the parent name back into the typed config.
        Ok(crate::faithful_gate("CLI_FILE_INHERITS")
            .then(|| settings.get("inherits")?.as_str().map(str::to_owned))
            .flatten())
    }
}

// Record the file's accepted value before applying its parent. A project or
// parent can supply settings but cannot mark the overlay as explicit.
fn read_external_nozzle_map(settings: &mut serde_json::Value) -> bool {
    let Some(rows) = settings.get("filament_nozzle_map").and_then(plate_filament_map::external_nozzle_map) else {
        return false;
    };
    settings["filament_nozzle_map"] = rows.iter().map(i32::to_string).collect::<Vec<_>>().into();
    true
}

/// main.cpp 9714-9821: a run whose printer comes from a settings file that
/// states no plate type, and no --curr-bed-type, slices on the plate the desktop
/// selects for that printer preset (desktop_plate_type_for_printer, main.cpp
/// 6231-6253), not on curr_bed_type's ConfigDef default (btPC, PrintConfig.cpp
/// 1861). The values are read after the file's bundled parent and the flags
/// have landed (main.cpp 9686-9701). A nozzle the printer preset is not built
/// for is refused first (9746-9790), and then no plate is chosen. Gate
/// CLI_PRINTER_DEFAULT_PLATE (faithful; =0 keeps the ConfigDef default).
fn apply_printer_default_plate(job: &CliJobSettings<'_>, file_states_plate: bool, settings: &mut serde_json::Value) {
    let Some(pick) = job.printer_plate else { return; };
    let flags = job.overrides.map(|o| o.values);
    if file_states_plate || flags.is_some_and(|v| v.contains_key("curr_bed_type"))
        || !crate::faithful_gate("CLI_PRINTER_DEFAULT_PLATE")
    {
        return;
    }
    if let Some(nozzle) = job.nozzle {
        let config = crate::print::full_print_config_from_settings(settings);
        if (nozzle.check_variant)(&config, nozzle.given).is_some() {
            return;
        }
    }
    let text = |key: &str| flags.and_then(|v| v.get(key).cloned())
        .or_else(|| settings.get(key).and_then(|v| v.as_str()).map(str::to_owned))
        .unwrap_or_default();
    if let Some(bed) = pick(&text("printer_model"), &text("printer_variant"), &text("printer_settings_id")) {
        settings["curr_bed_type"] = bed.into();
    }
}

/// src/cli_plate_settings.cpp:524-530 (the front end for 7aff212, gate PIN_7AFF212_CLI): in multi-diameter mode an
/// extruder whose installed nozzles share one diameter takes it on nozzle_diameter, as full_fff_config does
/// (BambuStudio.cpp 7892-7900). `--nozzle` is laid over it, so a run with that flag keeps the flag's values.
fn apply_installed_nozzle_diameters(config: &mut DynamicPrintConfig, settings: &mut serde_json::Value) -> Result<()> {
    if !crate::faithful_gate("PIN_7AFF212_CLI")
        || !crate::engine::engine().front_end_maps_filaments_to_nozzles()
        || !crate::print_config::config_def::multi_nozzle_diameter_mode_enabled(&*config)
    {
        return Ok(());
    }
    use crate::config::ConfigBase;
    let before = config.opt_serialize("nozzle_diameter")?;
    crate::preset_bundle::apply_installed_extruder_nozzle_diameters(config).map_err(|e| anyhow::anyhow!("{e}"))?;
    let after = config.opt_serialize("nozzle_diameter")?;
    if after != before {
        settings["nozzle_diameter"] = after.split(',').collect::<Vec<_>>().into();
    }
    Ok(())
}

/// main.cpp 10069-10187 (BambuStudio.cpp 3804-3825, 4496-4559, 7088,
/// 7170-7191): extruder_nozzle_stats, how many nozzles of each flow type each
/// extruder holds, which automatic grouping reads. Stats the input carries are
/// read as they are (extruder_nozzle_stats_new first); an input without them
/// gets the printer's extruder_max_nozzle_count nozzles of the
/// nozzle_volume_type flow per extruder, a Hybrid slot taking the preset's
/// per-slot defaults. On a printer with several extruders or nozzles each
/// extruder then takes its flow type, the per-slot nozzle keys are derived
/// from the counts when the input's are not consistent, and the stats are
/// written back. The rack the command line describes wins over the input's
/// (cli_nozzle_options.cpp 85-201). Gate CLI_SETTINGS_NOZZLE_STATS (faithful).
/// `project` is true for a project sliced with its own settings, whose
/// project_facts.current_nozzle_volume_type (cli_load_settings.cpp 552-555) is
/// the config's own nozzle_volume_type; an STL has no project facts.
fn settle_extruder_nozzle_stats(
    config: &mut DynamicPrintConfig, settings: &mut serde_json::Value, project: bool, overrides: Option<&SliceOverrides<'_>>,
) -> Result<()> {
    let flags = overrides.map(|given| given.values);
    settle_extruder_nozzle_stats_of_move(config, settings, project, cli_load_slice_inputs::NozzlesOfMove { flags, ..Default::default() })
}

/// [`settle_extruder_nozzle_stats`] for a run that may have moved a project to another printer
/// (src/cli_load_slice_inputs.cpp:1005-1125).
fn settle_extruder_nozzle_stats_of_move(
    config: &mut DynamicPrintConfig, settings: &mut serde_json::Value, project: bool, moved: cli_load_slice_inputs::NozzlesOfMove<'_>,
) -> Result<()> {
    // `initialize_extruder_nozzle_stats` (cli_load_slice_inputs.cpp:917-1078) is Bambu Studio's alone.
    if !crate::engine::engine().front_end_maps_filaments_to_nozzles() {
        return Ok(());
    }
    use crate::config::{ConfigOptionResolver, ConfigOptionStrings};
    use crate::preset_bundle::{
        build_extruder_full_stat_from_nozzle_stat, count_default_nozzle_volume_types,
        per_slot_nozzle_options_consistent, sync_per_slot_nozzle_options_from_full_stat, ExtruderNozzleStat,
    };
    use crate::print_config::enums::NozzleVolumeType;
    let strings = |config: &DynamicPrintConfig, key: &str| config.option(key)
        .and_then(|o| o.vector_values_any()?.downcast_ref::<Vec<String>>().cloned())
        .filter(|values| values.iter().any(|s| !s.is_empty()));
    let ints = |config: &DynamicPrintConfig, key: &str| config.option(key)
        .and_then(|o| o.vector_values_any()?.downcast_ref::<Vec<i32>>().cloned());
    let carried = strings(config, "extruder_nozzle_stats_new")
        .or_else(|| strings(config, "extruder_nozzle_stats"))
        .filter(|_| !moved.machine_switch && !moved.printer_changed);
    let rack = cli_nozzle_options::CommandLineRack::of_run(moved.flags, config, moved.estimate_mode);
    let state = |settings: &mut serde_json::Value, config: &DynamicPrintConfig, keys: &[&str]| {
        for &key in keys {
            if let Some(elems) = config.option(key).and_then(|o| o.as_vector_base()).and_then(|v| v.vserialize().ok()) {
                settings[key] = elems.into();
            }
        }
    };
    const PER_SLOT: [&str; 4] = ["extruder_nozzle_count", "extruder_nozzle_volume_type", "extruder_nozzle_diameter", "extruder_nozzle_slot"];
    let printer_variant = |config: &DynamicPrintConfig| {
        config.option("printer_variant").and_then(|o| o.single_value_any()?.downcast_ref::<String>().cloned()).unwrap_or_default()
    };
    let Some(max_nozzle_count) = ints(config, "extruder_max_nozzle_count").filter(|v| !v.is_empty()) else { return Ok(()); };
    let Some(new_extruder_count) = config.option("nozzle_diameter").and_then(|o| o.as_vector_base()).map(|v| v.size()) else {
        return Ok(());
    };
    let slot_count = max_nozzle_count.len();
    let opt_nvt = ints(config, "nozzle_volume_type").unwrap_or_default();
    let mut stats = ExtruderNozzleStat::default();
    if let Some(carried) = carried {
        // BambuStudio.cpp 4555-4559.
        stats.set_raw_stat(&crate::print_config::config_def::get_extruder_nozzle_stats(&carried));
    } else {
        // BambuStudio.cpp 4536-4553.
        let mut curr_volume_map_value = vec![NozzleVolumeType::NvtStandard as i32; slot_count];
        if !opt_nvt.is_empty() {
            for (idx, value) in curr_volume_map_value.iter_mut().enumerate() {
                *value = opt_nvt.get(idx).copied().unwrap_or(*opt_nvt.last().unwrap());
            }
        }
        stats.on_printer_model_change_cli(&curr_volume_map_value, &max_nozzle_count);
        for eid in 0..slot_count {
            if curr_volume_map_value[eid] != NozzleVolumeType::NvtHybrid as i32 {
                continue;
            }
            let mut first = true;
            for (vt, cnt) in count_default_nozzle_volume_types(config, eid as i32, max_nozzle_count[eid]) {
                stats.set_extruder_nozzle_count(eid as i32, vt, cnt, first);
                first = false;
            }
        }
        // BambuStudio.cpp 5001-5012 at 7aff212: after a printer change none of the old printer's layout is left.
        let per_slot_given = |key: &str| moved.flags.is_some_and(|flags| flags.contains_key(key));
        let per_slot_given = per_slot_given("extruder_nozzle_count") && per_slot_given("extruder_nozzle_volume_type");
        if moved.machine_switch && !per_slot_given && !crate::print_config::config_def::multi_nozzle_diameter_mode_enabled(&*config) {
            let full_stat = build_extruder_full_stat_from_nozzle_stat(&stats, &max_nozzle_count, &printer_variant(config));
            sync_per_slot_nozzle_options_from_full_stat(config, &full_stat)?;
            let saved = crate::print_config::config_def::save_extruder_nozzle_stats_to_string(&stats.get_raw_stat());
            for key in ["extruder_nozzle_stats", "extruder_nozzle_stats_new"] {
                config.set_key_value(key, Box::new(ConfigOptionStrings::from_values(saved.clone())));
                settings[key] = saved.clone().into();
            }
            state(settings, config, &PER_SLOT);
        }
    }
    // BambuStudio.cpp 3804-3825: the flow type per extruder (main.cpp 10128-10137).
    let mut new_nozzle_volume_type: Vec<NozzleVolumeType> = Vec::new();
    if opt_nvt.len() >= new_extruder_count {
        new_nozzle_volume_type.extend(opt_nvt[..new_extruder_count].iter().map(|&v| NozzleVolumeType::from_i32(v)));
    } else {
        if project && !moved.machine_switch && !moved.printer_changed {
            new_nozzle_volume_type.extend(opt_nvt.iter().map(|&v| NozzleVolumeType::from_i32(v)));
        }
        new_nozzle_volume_type.resize(new_extruder_count, NozzleVolumeType::NvtStandard);
    }
    let support_multi_nozzle = max_nozzle_count.iter().any(|&v| v > 1);
    let several = new_extruder_count > 1 || support_multi_nozzle;
    // src/cli_load_slice_inputs.cpp:1081-1096, 1115-1122.
    let from_flags = several && rack.is_some();
    if let Some(rack) = rack.filter(|_| several) {
        stats.set_raw_stat(&rack.stats(new_extruder_count));
        rack.lay(config, settings)?;
    }
    if several {
        cli_nozzle_options::sync_ams_count_with_command_line(moved.flags, config, settings, moved.estimate_mode);
    }
    let fitted = !from_flags && moved.renamed && cli_nozzle_options::fit_project_nozzles_to_printer(config, moved.project_printer_model)?;
    if fitted {
        state(settings, config, &PER_SLOT);
        emit_event(&serde_json::json!({"event": "config_normalized", "tag": "ProjectNozzlesFitToPrinter", "message": if several {
            "The project's nozzles do not suit the new printer (another model, or another diameter); those extruders take the printer's default \
             nozzles, as the app does"
        } else {
            "The project's nozzles do not suit the new printer (another model, or another diameter); it takes the printer's default nozzle, as \
             the app does"
        }}));
    }
    if !several {
        if fitted {
            let saved = crate::print_config::config_def::save_extruder_nozzle_stats_to_string(&stats.get_raw_stat());
            config.set_key_value("extruder_nozzle_stats", Box::new(ConfigOptionStrings::from_values(saved.clone())));
            settings["extruder_nozzle_stats"] = saved.into();
        }
        return Ok(());
    }
    let derived = !from_flags && !per_slot_nozzle_options_consistent(config);
    if derived {
        let single_ext_multi_nozzle = crate::print_config::config_def::is_single_ext_multi_nozzle(config);
        for (eid, &nvt) in new_nozzle_volume_type.iter().enumerate() {
            if single_ext_multi_nozzle {
                stats.on_volume_type_switch(eid as i32, nvt);
            } else if nvt != NozzleVolumeType::NvtHybrid {
                let count = stats.get_extruder_nozzle_count(eid as i32, None);
                stats.set_extruder_nozzle_count(eid as i32, nvt, count, true);
            }
        }
        let full_stat = build_extruder_full_stat_from_nozzle_stat(&stats, &max_nozzle_count, &printer_variant(config));
        sync_per_slot_nozzle_options_from_full_stat(config, &full_stat)?;
    }
    // BambuStudio.cpp 7191: re-serialised every time.
    let saved = crate::print_config::config_def::save_extruder_nozzle_stats_to_string(&stats.get_raw_stat());
    config.set_key_value("extruder_nozzle_stats", Box::new(ConfigOptionStrings::from_values(saved.clone())));
    settings["extruder_nozzle_stats"] = saved.into();
    if derived {
        state(settings, config, &PER_SLOT);
    }
    Ok(())
}

/// A setting given as a flag, in the form of a settings file: one entry for each value of a list.
fn setting_of_flag(key: &str, text: &str) -> serde_json::Value {
    use crate::config::ConfigOptionType::{CoIntsGroups, CoPointsGroups, CoStrings, CoVectorType};
    let kind = crate::print_config::config_def::print_config_def().get(key).map(|def| def.r#type);
    match kind {
        Some(CoStrings) => {
            let mut rows = Vec::new();
            crate::config::unescape_strings_cstyle(text, &mut rows);
            rows.into()
        }
        Some(kind) if kind as i32 & CoVectorType as i32 != 0 && !matches!(kind, CoPointsGroups | CoIntsGroups) => text.split(',').collect::<Vec<_>>().into(),
        _ => text.into(),
    }
}

fn checked_job_config(settings: &mut serde_json::Value, overrides: Option<&SliceOverrides<'_>>, nozzle: Option<&NozzleOverride<'_>>) -> Result<DynamicPrintConfig> {
    checked_job_config_of_plate(settings, overrides, nozzle, Some((&[], 0)))
}

/// [`checked_job_config`] for a plate of a project. `check` has the words of the file the engine does not know and the plate,
/// 0 without a chosen one; `None` for settings that were checked before.
fn checked_job_config_of_plate(
    settings: &mut serde_json::Value, overrides: Option<&SliceOverrides<'_>>, nozzle: Option<&NozzleOverride<'_>>,
    check: Option<(&[project_load::UnknownValue], i32)>,
) -> Result<DynamicPrintConfig> {
    use crate::config::ConfigOptionResolver;
    if nozzle.is_some() {
        // main.cpp 1125 initializes this ID even for an unnamed printer.
        if settings.get("printer_settings_id").is_none() { settings["printer_settings_id"] = "".into(); }
    }
    // src/cli_load_slice_inputs.cpp:524-533 (Bambu Studio and OrcaSlicer, whose options these are): the filament switcher
    // and the smart filament assignment are off unless a flag states them, whatever the settings say.
    if crate::faithful_gate("CLI_FILAMENT_SWITCHER_OFF") {
        for key in ["enable_filament_dynamic_map", "has_filament_switcher"] {
            let given = overrides.is_some_and(|o| o.values.contains_key(key));
            if !given && crate::print_config::config_def::print_config_def().get(key).is_some() {
                settings[key] = "0".into();
            }
        }
    }
    let file = crate::print::full_print_config_from_settings(settings);
    if overrides.is_none() && nozzle.is_none() {
        if let Some((unknown, plate_id)) = check {
            check_config_values(&file, &file, false, unknown, plate_id)?;
        }
        return Ok(file);
    }
    let empty = std::collections::BTreeMap::new();
    let defaults = SliceOverrides { values: &empty, fill_density: None, report_rejections: &|| {} };
    let overrides = overrides.unwrap_or(&defaults);
    let mut flags = overrides.values.clone();
    crate::engine::engine().front_end_settles_flags(&file, &mut flags)?;
    if let Some(map) = settings.as_object_mut().filter(|_| crate::faithful_gate("SETTINGS_FORMER_NAMES_DROPPED")) {
        // The file's value under a former name is the setting's in the C++, which the flag then replaces.
        map.retain(|name, former| !flags.keys().any(|key| is_former_name_of(name, former, key)));
    }
    for (key, value) in &flags {
        if key == "nozzle_diameter" && crate::faithful_gate("CLI_NOZZLE_DIAMETER") {
            // main.cpp 9687, 10614–10681: the official extra_config supplies
            // the complete vector to the same consumers as a profile array.
            settings[key] = value.split(',').collect::<Vec<_>>().into();
        } else if !matches!(key.as_str(), "bed_temperature" | TEMP_FLAG) {
            settings[key] = setting_of_flag(key, value);
        }
    }
    if !flags.is_empty() {
        settings[crate::print::GIVEN_AS_FLAGS] = flags.keys().map(String::as_str).collect::<Vec<_>>().into();
    }
    if let Some(density) = overrides.fill_density {
        settings["fill_density"] = format!("{density}%").into();
    }
    let mut config = crate::print::full_print_config_from_settings(settings);
    for (key, value) in overrides.values {
        if matches!(key.as_str(), "bed_temperature" | TEMP_FLAG) {
            use crate::config::ConfigBase;
            for changed in apply_cli_temperature(&mut config, key, value)? {
                let serialized = config.opt_serialize(&changed)?;
                settings[&changed] = serialized.split(',').collect::<Vec<_>>().into();
            }
        }
    }
    if let Some(nozzle) = nozzle {
        if let Some(refusal) = (nozzle.check_variant)(&config, nozzle.given) { return Err(refusal.into()); }
        if !apply_command_line_nozzle(&mut config, nozzle.given) { (nozzle.rejected)(); }
        if let Some(value) = config.option("nozzle_diameter") {
            let rows = value.vector_values_any().and_then(|a| a.downcast_ref::<Vec<f64>>())
                .context("Expected a nozzle diameter vector")?;
            settings["nozzle_diameter"] = rows.iter().map(|v| if v.is_nan() { "nil".into() } else { v.to_string() }).collect::<Vec<_>>().into();
        }
    }
    if let Some((unknown, plate_id)) = check {
        check_config_values(&config, &file, nozzle.is_some(), unknown, plate_id)?;
    }
    (overrides.report_rejections)();
    Ok(config)
}

/// Slice an STL with the caller's per-job G-code template policy.
pub fn slice_to_gcode_with_legacy_gcode(
    input: &Path, settings_json: &Path, output: &Path, legacy_gcode: LegacyGcode<'_>,
) -> Result<()> {
    slice_to_gcode_with_overrides(input, settings_json, output, legacy_gcode, None)
}

pub fn slice_to_gcode_with_overrides(
    input: &Path, settings_json: &Path, output: &Path, legacy_gcode: LegacyGcode<'_>, overrides: Option<&SliceOverrides<'_>>,
) -> Result<()> {
    slice_to_gcode_with_cli_overrides(input, settings_json, output, legacy_gcode, overrides, None)
}

pub fn slice_to_gcode_with_cli_overrides(
    input: &Path, settings_json: &Path, output: &Path, legacy_gcode: LegacyGcode<'_>, overrides: Option<&SliceOverrides<'_>>,
    nozzle: Option<&NozzleOverride<'_>>,
) -> Result<()> {
    slice_to_gcode_with_job_settings(input, settings_json, output, legacy_gcode,
        CliJobSettings { overrides, nozzle, ..Default::default() })
}

pub fn slice_to_gcode_with_job_settings(
    input: &Path, settings_json: &Path, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>,
) -> Result<()> {
    slice_to_gcode_for_cli(input, settings_json, output, legacy_gcode, job, false)
}

pub fn slice_to_gcode_for_cli(
    input: &Path, settings_json: &Path, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool,
) -> Result<()> {
    slice_files_to_gcode_for_cli(&[input.to_path_buf()], false, settings_json, output, legacy_gcode, job, verbose)
}

/// The run of model files whose actions are the whole of it (src/cli_run_steps.cpp:430-432 `model_actions_only`): they are
/// loaded and arranged as `--slice` arranges them, and the exports of `job` end the run.
pub fn run_model_file_actions(inputs: &[std::path::PathBuf], settings_json: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool) -> Result<()> {
    slice_stl_print_files(inputs, true, settings_json, legacy_gcode, job, verbose).map(|_| ())
}

/// R1050 CLI_SEVERAL_MODEL_FILES_OUTPUT (faithful): several model files sliced together to `output` (`-o`, no
/// `--slice`): placed as the desktop places them on load, not arranged (main.cpp 11028-11036, 11180).
pub fn slice_model_files_to_gcode_for_cli(
    inputs: &[std::path::PathBuf], settings_json: &Path, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>,
    verbose: bool,
) -> Result<()> {
    slice_files_to_gcode_for_cli(inputs, false, settings_json, output, legacy_gcode, job, verbose)
}

/// R1034: main.cpp 3103-3160 `cli_error_sentence` (Bambu build): the official sentence of a `CLI_*` code, "Failed
/// slicing the model." for a code it does not list.
pub fn cli_error_sentence(code: i32) -> &'static str {
    match code {
        0 => "Success.", // CLI_SUCCESS
        -1 => "Failed setting up server environment.", // CLI_ENVIRONMENT_ERROR
        -2 => "Invalid parameters to the slicer.", // CLI_INVALID_PARAMS
        -3 => "The input files to the slicer are not found.", // CLI_FILE_NOTFOUND
        -5 => "The input preset file is invalid and can not be parsed.", // CLI_CONFIG_FILE_ERROR
        -6 => "The input model file to the slicer can not be parsed.", // CLI_DATA_FILE_ERROR
        -8 => "Unsupported CLI instruction.", // CLI_UNSUPPORTED_OPERATION
        -25 => "Failed exporting the G-code statistics.",                 // CLI_EXPORT_STATISTICS_ERROR
        -13 => "Failed exporting 3mf files.", // CLI_EXPORT_3MF_ERROR
        -14 => "Out of memory during slicing. Give the model fewer triangles (--simplify), or slice fewer objects on the plate.", // CLI_OUT_OF_MEMORY
        -15 => "The selected printer is not supported.", // CLI_3MF_NOT_SUPPORT_MACHINE_CHANGE
        -16 => "The selected printer is not compatible with the 3mf.", // CLI_3MF_NEW_MACHINE_NOT_SUPPORTED
        -17 => "The selected printer is not compatible with the process preset.", // CLI_PROCESS_NOT_COMPATIBLE
        -18 => "Invalid setting value(s).", // CLI_INVALID_VALUES_IN_3MF
        -21 => "An error occurred when auto-arranging object(s).", // CLI_OBJECT_ARRANGE_FAILED
        -24 => "Unsupported 3MF version: the file was saved by a newer or a beta app version. --allow-newer-file slices it anyway.", // CLI_FILE_VERSION_NOT_SUPPORTED
        -50 => "The plate has nothing to slice: it is empty, or no object on it is both printable and fully inside the print volume.", // CLI_NO_SUITABLE_OBJECTS
        -51 => "Invalid slicing settings:", // CLI_VALIDATE_ERROR
        -52 => "Some objects are located over the boundary of the heated bed.", // CLI_OBJECTS_PARTLY_INSIDE
        -61 => "Filaments are not compatible with the plate type (curr_bed_type).", // CLI_FILAMENT_NOT_MATCH_BED_TYPE
        -62 => "The temperature difference of the filaments used is too large to print them on one plate.", // CLI_FILAMENTS_DIFFERENT_TEMP
        -63 => "Object conflicts were detected when using print-by-object mode (print_sequence = by object).", // CLI_OBJECT_COLLISION_IN_SEQ_PRINT
        -64 => "Object conflicts were detected.", // CLI_OBJECT_COLLISION_IN_LAYER_PRINT
        -100 => "Failed slicing the model.", // CLI_SLICING_ERROR
        -101 => "G-code conflicts detected after slicing.", // CLI_GCODE_PATH_CONFLICTS
        -102 => "Found G-code in unprintable area of multi-extruder printers after slicing.", // CLI_GCODE_PATH_IN_UNPRINTABLE_AREA
        -103 => "Found some filament unprintable at first layer on the plate type (curr_bed_type).", // CLI_FILAMENT_UNPRINTABLE_ON_FIRST_LAYER
        -104 => "Found G-code outside of the printable area. The issue may be caused by support, wipe tower, brim, or skirt.", // CLI_GCODE_PATH_OUTSIDE
        -105 => "Found G-code in the wrapping detect area.", // CLI_GCODE_IN_WRAPPING_DETECT_AREA
        -4 => "File list order to the slicer is invalid: give the 3MF first.", // CLI_FILELIST_INVALID_ORDER
        -7 => "Unsupported printer technology (not FDM).", // CLI_INVALID_PRINTER_TECH
        -9 => "Failed copying objects.", // CLI_COPY_OBJECTS_ERROR
        -10 => "Failed scaling an object to fit the plate.", // CLI_SCALE_TO_FIT_ERROR
        -11 => "Failed exporting STL files.", // CLI_EXPORT_STL_ERROR
        -12 => "Failed exporting OBJ files.", // CLI_EXPORT_OBJ_ERROR
        -19 => "post_process is not supported under CLI.", // CLI_POSTPROCESS_NOT_SUPPORTED
        -20 => "The selected printer's bed size is smaller than the bed size used in the print profile.", // CLI_PRINTABLE_SIZE_REDUCED
        -22 => "An error occurred when auto-orienting object(s).", // CLI_OBJECT_ORIENT_FAILED
        -23 => "The printer settings printable_area, printable_height and bed_exclude_area were changed from the printer preset, which they must not be.", // CLI_MODIFIED_PARAMS_TO_PRINTER
        -25 => "Unsupported features were found in this 3MF file: features this engine does not slice yet.", // CLI_3MF_FEATURE_NOT_SUPPORTED
        -53 => "Failed creating directory when exporting cache data.", // CLI_EXPORT_CACHE_DIRECTORY_CREATE_FAILED
        -54 => "Failed exporting cache data.", // CLI_EXPORT_CACHE_WRITE_FAILED
        -55 => "Cache data not found.", // CLI_IMPORT_CACHE_NOT_FOUND
        -56 => "Cache data can not be parsed.", // CLI_IMPORT_CACHE_DATA_CAN_NOT_USE
        -57 => "Failed importing cache data.", // CLI_IMPORT_CACHE_LOAD_FAILED
        -58 => "Slicing time of a certain plate exceeds the limit (--mstpp). Raise the limit, simplify the model (--simplify) or use a larger layer_height.", // CLI_SLICING_TIME_EXCEEDS_LIMIT
        -59 => "Triangle count of single plate exceeds the limit (--mtcpp).", // CLI_TRIANGLE_COUNT_EXCEEDS_LIMIT
        -60 => "No printable objects to slice after skipping.", // CLI_NO_SUITABLE_OBJECTS_AFTER_SKIP
        -65 => "Some slicing parameters cannot work with Spiral Vase mode (spiral_mode).", // CLI_SPIRAL_MODE_INVALID_PARAMS
        -66 => "Some filaments cannot be mapped to correct extruders for multi-extruder Printer.", // CLI_FILAMENT_CAN_NOT_MAP
        -67 => "Not support printing 2 or more TPU filaments.", // CLI_ONLY_ONE_TPU_SUPPORTED
        -68 => "Some filaments cannot be printed on the extruder mapped to.", // CLI_FILAMENTS_NOT_SUPPORTED_BY_EXTRUDER
        -108 => "Multi-nozzle diameter mode is enabled, but one or more plates use only a single nozzle diameter. Please turn off multi-diameter mode, or use more than one nozzle diameter on every plate, in Bambu Studio before uploading.", // CLI_MULTI_NOZZLE_DIAMETER_INVALID
        _ => "Failed slicing the model.",
    }
}

pub use nlohmann_to_chars::{dump as json_dump, dump_indented as json_dump_indented};

/// R1034: nlohmann json's `detail::to_chars` for a double (nlohmann/detail/conversions/to_chars.hpp of the pin's
/// vendored nlohmann, `dtoa_impl::grisu2` and `format_buffer`), how slicer_cli's result.json prints a number:
/// Grisu2's digits (not always the shortest, e.g. 183.10916137695313 where the shortest is ...312), fixed
/// notation for exponents in [-4, 15), else `d.ddde+NN`, and ".0" after an integral value.
pub mod nlohmann_to_chars {
    #[derive(Clone, Copy)]
    struct DiyFp {
        f: u64,
        e: i32,
    }

    impl DiyFp {
        fn sub(x: DiyFp, y: DiyFp) -> DiyFp {
            DiyFp { f: x.f - y.f, e: x.e }
        }

        fn mul(x: DiyFp, y: DiyFp) -> DiyFp {
            let u_lo = x.f & 0xFFFF_FFFF;
            let u_hi = x.f >> 32;
            let v_lo = y.f & 0xFFFF_FFFF;
            let v_hi = y.f >> 32;
            let p0 = u_lo * v_lo;
            let p1 = u_lo * v_hi;
            let p2 = u_hi * v_lo;
            let p3 = u_hi * v_hi;
            let p0_hi = p0 >> 32;
            let p1_lo = p1 & 0xFFFF_FFFF;
            let p1_hi = p1 >> 32;
            let p2_lo = p2 & 0xFFFF_FFFF;
            let p2_hi = p2 >> 32;
            let mut q = p0_hi + p1_lo + p2_lo;
            q += 1u64 << (64 - 32 - 1); // round, ties up
            let h = p3 + p2_hi + p1_hi + (q >> 32);
            DiyFp { f: h, e: x.e + y.e + 64 }
        }

        fn normalize(mut x: DiyFp) -> DiyFp {
            while (x.f >> 63) == 0 {
                x.f <<= 1;
                x.e -= 1;
            }
            x
        }

        fn normalize_to(x: DiyFp, target_exponent: i32) -> DiyFp {
            let delta = x.e - target_exponent;
            DiyFp { f: x.f << delta, e: target_exponent }
        }
    }

    /// `compute_boundaries<double>`: the normalized value and its boundaries m- and m+.
    fn compute_boundaries(value: f64) -> (DiyFp, DiyFp, DiyFp) {
        const K_PRECISION: i32 = 53;
        const K_BIAS: i32 = 1024 - 1 + (K_PRECISION - 1);
        const K_MIN_EXP: i32 = 1 - K_BIAS;
        const K_HIDDEN_BIT: u64 = 1u64 << (K_PRECISION - 1);
        let bits = value.to_bits();
        let e_bits = bits >> (K_PRECISION - 1);
        let f_bits = bits & (K_HIDDEN_BIT - 1);
        let is_denormal = e_bits == 0;
        let v = if is_denormal { DiyFp { f: f_bits, e: K_MIN_EXP } } else { DiyFp { f: f_bits + K_HIDDEN_BIT, e: e_bits as i32 - K_BIAS } };
        let lower_boundary_is_closer = f_bits == 0 && e_bits > 1;
        let m_plus = DiyFp { f: 2 * v.f + 1, e: v.e - 1 };
        let m_minus = if lower_boundary_is_closer { DiyFp { f: 4 * v.f - 1, e: v.e - 2 } } else { DiyFp { f: 2 * v.f - 1, e: v.e - 1 } };
        let w_plus = DiyFp::normalize(m_plus);
        let w_minus = DiyFp::normalize_to(m_minus, w_plus.e);
        (DiyFp::normalize(v), w_minus, w_plus)
    }

    const K_ALPHA: i32 = -60;

    struct CachedPower {
        f: u64,
        e: i32,
        k: i32,
    }

    #[rustfmt::skip]
    const K_CACHED_POWERS: [CachedPower; 79] = [
    CachedPower { f: 0xAB70FE17C79AC6CA, e: -1060, k: -300 },
    CachedPower { f: 0xFF77B1FCBEBCDC4F, e: -1034, k: -292 },
    CachedPower { f: 0xBE5691EF416BD60C, e: -1007, k: -284 },
    CachedPower { f: 0x8DD01FAD907FFC3C, e: -980, k: -276 },
    CachedPower { f: 0xD3515C2831559A83, e: -954, k: -268 },
    CachedPower { f: 0x9D71AC8FADA6C9B5, e: -927, k: -260 },
    CachedPower { f: 0xEA9C227723EE8BCB, e: -901, k: -252 },
    CachedPower { f: 0xAECC49914078536D, e: -874, k: -244 },
    CachedPower { f: 0x823C12795DB6CE57, e: -847, k: -236 },
    CachedPower { f: 0xC21094364DFB5637, e: -821, k: -228 },
    CachedPower { f: 0x9096EA6F3848984F, e: -794, k: -220 },
    CachedPower { f: 0xD77485CB25823AC7, e: -768, k: -212 },
    CachedPower { f: 0xA086CFCD97BF97F4, e: -741, k: -204 },
    CachedPower { f: 0xEF340A98172AACE5, e: -715, k: -196 },
    CachedPower { f: 0xB23867FB2A35B28E, e: -688, k: -188 },
    CachedPower { f: 0x84C8D4DFD2C63F3B, e: -661, k: -180 },
    CachedPower { f: 0xC5DD44271AD3CDBA, e: -635, k: -172 },
    CachedPower { f: 0x936B9FCEBB25C996, e: -608, k: -164 },
    CachedPower { f: 0xDBAC6C247D62A584, e: -582, k: -156 },
    CachedPower { f: 0xA3AB66580D5FDAF6, e: -555, k: -148 },
    CachedPower { f: 0xF3E2F893DEC3F126, e: -529, k: -140 },
    CachedPower { f: 0xB5B5ADA8AAFF80B8, e: -502, k: -132 },
    CachedPower { f: 0x87625F056C7C4A8B, e: -475, k: -124 },
    CachedPower { f: 0xC9BCFF6034C13053, e: -449, k: -116 },
    CachedPower { f: 0x964E858C91BA2655, e: -422, k: -108 },
    CachedPower { f: 0xDFF9772470297EBD, e: -396, k: -100 },
    CachedPower { f: 0xA6DFBD9FB8E5B88F, e: -369, k: -92 },
    CachedPower { f: 0xF8A95FCF88747D94, e: -343, k: -84 },
    CachedPower { f: 0xB94470938FA89BCF, e: -316, k: -76 },
    CachedPower { f: 0x8A08F0F8BF0F156B, e: -289, k: -68 },
    CachedPower { f: 0xCDB02555653131B6, e: -263, k: -60 },
    CachedPower { f: 0x993FE2C6D07B7FAC, e: -236, k: -52 },
    CachedPower { f: 0xE45C10C42A2B3B06, e: -210, k: -44 },
    CachedPower { f: 0xAA242499697392D3, e: -183, k: -36 },
    CachedPower { f: 0xFD87B5F28300CA0E, e: -157, k: -28 },
    CachedPower { f: 0xBCE5086492111AEB, e: -130, k: -20 },
    CachedPower { f: 0x8CBCCC096F5088CC, e: -103, k: -12 },
    CachedPower { f: 0xD1B71758E219652C, e: -77, k: -4 },
    CachedPower { f: 0x9C40000000000000, e: -50, k: 4 },
    CachedPower { f: 0xE8D4A51000000000, e: -24, k: 12 },
    CachedPower { f: 0xAD78EBC5AC620000, e: 3, k: 20 },
    CachedPower { f: 0x813F3978F8940984, e: 30, k: 28 },
    CachedPower { f: 0xC097CE7BC90715B3, e: 56, k: 36 },
    CachedPower { f: 0x8F7E32CE7BEA5C70, e: 83, k: 44 },
    CachedPower { f: 0xD5D238A4ABE98068, e: 109, k: 52 },
    CachedPower { f: 0x9F4F2726179A2245, e: 136, k: 60 },
    CachedPower { f: 0xED63A231D4C4FB27, e: 162, k: 68 },
    CachedPower { f: 0xB0DE65388CC8ADA8, e: 189, k: 76 },
    CachedPower { f: 0x83C7088E1AAB65DB, e: 216, k: 84 },
    CachedPower { f: 0xC45D1DF942711D9A, e: 242, k: 92 },
    CachedPower { f: 0x924D692CA61BE758, e: 269, k: 100 },
    CachedPower { f: 0xDA01EE641A708DEA, e: 295, k: 108 },
    CachedPower { f: 0xA26DA3999AEF774A, e: 322, k: 116 },
    CachedPower { f: 0xF209787BB47D6B85, e: 348, k: 124 },
    CachedPower { f: 0xB454E4A179DD1877, e: 375, k: 132 },
    CachedPower { f: 0x865B86925B9BC5C2, e: 402, k: 140 },
    CachedPower { f: 0xC83553C5C8965D3D, e: 428, k: 148 },
    CachedPower { f: 0x952AB45CFA97A0B3, e: 455, k: 156 },
    CachedPower { f: 0xDE469FBD99A05FE3, e: 481, k: 164 },
    CachedPower { f: 0xA59BC234DB398C25, e: 508, k: 172 },
    CachedPower { f: 0xF6C69A72A3989F5C, e: 534, k: 180 },
    CachedPower { f: 0xB7DCBF5354E9BECE, e: 561, k: 188 },
    CachedPower { f: 0x88FCF317F22241E2, e: 588, k: 196 },
    CachedPower { f: 0xCC20CE9BD35C78A5, e: 614, k: 204 },
    CachedPower { f: 0x98165AF37B2153DF, e: 641, k: 212 },
    CachedPower { f: 0xE2A0B5DC971F303A, e: 667, k: 220 },
    CachedPower { f: 0xA8D9D1535CE3B396, e: 694, k: 228 },
    CachedPower { f: 0xFB9B7CD9A4A7443C, e: 720, k: 236 },
    CachedPower { f: 0xBB764C4CA7A44410, e: 747, k: 244 },
    CachedPower { f: 0x8BAB8EEFB6409C1A, e: 774, k: 252 },
    CachedPower { f: 0xD01FEF10A657842C, e: 800, k: 260 },
    CachedPower { f: 0x9B10A4E5E9913129, e: 827, k: 268 },
    CachedPower { f: 0xE7109BFBA19C0C9D, e: 853, k: 276 },
    CachedPower { f: 0xAC2820D9623BF429, e: 880, k: 284 },
    CachedPower { f: 0x80444B5E7AA7CF85, e: 907, k: 292 },
    CachedPower { f: 0xBF21E44003ACDD2D, e: 933, k: 300 },
    CachedPower { f: 0x8E679C2F5E44FF8F, e: 960, k: 308 },
    CachedPower { f: 0xD433179D9C8CB841, e: 986, k: 316 },
    CachedPower { f: 0x9E19DB92B4E31BA9, e: 1013, k: 324 },
    ];

    fn get_cached_power_for_binary_exponent(e: i32) -> &'static CachedPower {
        const K_CACHED_POWERS_MIN_DEC_EXP: i32 = -300;
        const K_CACHED_POWERS_DEC_STEP: i32 = 8;
        let f = K_ALPHA - e - 1;
        let k = (f * 78913) / (1 << 18) + i32::from(f > 0);
        let index = (-K_CACHED_POWERS_MIN_DEC_EXP + k + (K_CACHED_POWERS_DEC_STEP - 1)) / K_CACHED_POWERS_DEC_STEP;
        &K_CACHED_POWERS[index as usize]
    }

    fn find_largest_pow10(n: u32, pow10: &mut u32) -> i32 {
        for (k, p) in [(10, 1_000_000_000u32), (9, 100_000_000), (8, 10_000_000), (7, 1_000_000), (6, 100_000), (5, 10_000), (4, 1000), (3, 100), (2, 10)] {
            if n >= p {
                *pow10 = p;
                return k;
            }
        }
        *pow10 = 1;
        1
    }

    fn grisu2_round(buf: &mut [u8], len: usize, dist: u64, delta: u64, mut rest: u64, ten_k: u64) {
        while rest < dist && delta - rest >= ten_k && (rest + ten_k < dist || dist - rest > rest + ten_k - dist) {
            buf[len - 1] -= 1;
            rest += ten_k;
        }
    }

    fn grisu2_digit_gen(buffer: &mut [u8], length: &mut usize, decimal_exponent: &mut i32, m_minus: DiyFp, w: DiyFp, m_plus: DiyFp) {
        let mut delta = DiyFp::sub(m_plus, m_minus).f;
        let mut dist = DiyFp::sub(m_plus, w).f;
        let one = DiyFp { f: 1u64 << -m_plus.e, e: m_plus.e };
        let mut p1 = (m_plus.f >> -one.e) as u32;
        let mut p2 = m_plus.f & (one.f - 1);
        let mut pow10 = 0u32;
        let k = find_largest_pow10(p1, &mut pow10);
        let mut n = k;
        while n > 0 {
            let d = p1 / pow10;
            let r = p1 % pow10;
            buffer[*length] = b'0' + d as u8;
            *length += 1;
            p1 = r;
            n -= 1;
            let rest = ((p1 as u64) << -one.e) + p2;
            if rest <= delta {
                *decimal_exponent += n;
                let ten_n = (pow10 as u64) << -one.e;
                grisu2_round(buffer, *length, dist, delta, rest, ten_n);
                return;
            }
            pow10 /= 10;
        }
        let mut m = 0;
        loop {
            p2 *= 10;
            let d = p2 >> -one.e;
            let r = p2 & (one.f - 1);
            buffer[*length] = b'0' + d as u8;
            *length += 1;
            p2 = r;
            m += 1;
            delta *= 10;
            dist *= 10;
            if p2 <= delta {
                break;
            }
        }
        *decimal_exponent -= m;
        let ten_m = one.f;
        grisu2_round(buffer, *length, dist, delta, p2, ten_m);
    }

    fn grisu2(buf: &mut [u8], len: &mut usize, decimal_exponent: &mut i32, value: f64) {
        let (v, m_minus, m_plus) = compute_boundaries(value);
        let cached = get_cached_power_for_binary_exponent(m_plus.e);
        let c_minus_k = DiyFp { f: cached.f, e: cached.e };
        let w = DiyFp::mul(v, c_minus_k);
        let w_minus = DiyFp::mul(m_minus, c_minus_k);
        let w_plus = DiyFp::mul(m_plus, c_minus_k);
        let big_m_minus = DiyFp { f: w_minus.f + 1, e: w_minus.e };
        let big_m_plus = DiyFp { f: w_plus.f - 1, e: w_plus.e };
        *decimal_exponent = -cached.k;
        grisu2_digit_gen(buf, len, decimal_exponent, big_m_minus, w, big_m_plus);
    }

    fn append_exponent(out: &mut String, mut e: i32) {
        if e < 0 {
            e = -e;
            out.push('-');
        } else {
            out.push('+');
        }
        let k = e as u32;
        if k < 10 {
            out.push('0');
            out.push((b'0' + k as u8) as char);
        } else if k < 100 {
            out.push((b'0' + (k / 10) as u8) as char);
            out.push((b'0' + (k % 10) as u8) as char);
        } else {
            out.push((b'0' + (k / 100) as u8) as char);
            out.push((b'0' + ((k % 100) / 10) as u8) as char);
            out.push((b'0' + (k % 10) as u8) as char);
        }
    }

    fn format_buffer(digits: &[u8], decimal_exponent: i32, min_exp: i32, max_exp: i32, out: &mut String) {
        let k = digits.len() as i32;
        let n = k + decimal_exponent;
        let d = |s: &[u8]| std::str::from_utf8(s).unwrap().to_owned();
        if k <= n && n <= max_exp {
            out.push_str(&d(digits));
            out.push_str(&"0".repeat((n - k) as usize));
            out.push_str(".0");
        } else if 0 < n && n <= max_exp {
            out.push_str(&d(&digits[..n as usize]));
            out.push('.');
            out.push_str(&d(&digits[n as usize..]));
        } else if min_exp < n && n <= 0 {
            out.push_str("0.");
            out.push_str(&"0".repeat((-n) as usize));
            out.push_str(&d(digits));
        } else {
            out.push(digits[0] as char);
            if k > 1 {
                out.push('.');
                out.push_str(&d(&digits[1..]));
            }
            out.push('e');
            append_exponent(out, n - 1);
        }
    }

    /// `to_chars(first, last, double value)` for a finite value.
    pub fn to_chars(mut value: f64) -> String {
        let mut out = String::new();
        if value.is_sign_negative() {
            value = -value;
            out.push('-');
        }
        if value == 0.0 {
            out.push_str("0.0");
            return out;
        }
        let mut buf = [0u8; 32];
        let (mut len, mut decimal_exponent) = (0usize, 0i32);
        grisu2(&mut buf, &mut len, &mut decimal_exponent, value);
        // kMinExp = -4, kMaxExp = std::numeric_limits<double>::digits10 = 15
        format_buffer(&buf[..len], decimal_exponent, -4, 15, &mut out);
        out
    }

    /// nlohmann's `dump()`: the value on one line, the keys in order.
    pub fn dump(value: &serde_json::Value) -> String {
        let mut text = Vec::new();
        let mut ser = serde_json::Serializer::with_formatter(&mut text, NlohmannFormatter { inner: serde_json::ser::CompactFormatter });
        match serde::Serialize::serialize(value, &mut ser) {
            Ok(()) => String::from_utf8_lossy(&text).into_owned(),
            Err(_) => value.to_string(),
        }
    }

    /// nlohmann's `dump(indent, ' ', false, error_handler_t::replace)`.
    pub fn dump_indented(value: &serde_json::Value, indent: usize) -> String {
        let spaces = " ".repeat(indent);
        let mut text = Vec::new();
        let formatter = NlohmannFormatter { inner: serde_json::ser::PrettyFormatter::with_indent(spaces.as_bytes()) };
        let mut ser = serde_json::Serializer::with_formatter(&mut text, formatter);
        match serde::Serialize::serialize(value, &mut ser) {
            Ok(()) => String::from_utf8_lossy(&text).into_owned(),
            Err(_) => value.to_string(),
        }
    }

    /// A formatter of serde_json (with the pretty one of four spaces, nlohmann's `dump(4)` layout) with nlohmann's numbers: a
    /// double through `to_chars`, a non-finite one as `null` (nlohmann's serializer, dump_float).
    pub struct NlohmannFormatter<F> {
        pub inner: F,
    }

    impl<F: serde_json::ser::Formatter> serde_json::ser::Formatter for NlohmannFormatter<F> {
        fn write_f64<W: ?Sized + std::io::Write>(&mut self, writer: &mut W, value: f64) -> std::io::Result<()> {
            if value.is_finite() {
                writer.write_all(to_chars(value).as_bytes())
            } else {
                writer.write_all(b"null")
            }
        }
        fn write_f32<W: ?Sized + std::io::Write>(&mut self, writer: &mut W, value: f32) -> std::io::Result<()> {
            self.write_f64(writer, value as f64)
        }
        fn begin_array<W: ?Sized + std::io::Write>(&mut self, writer: &mut W) -> std::io::Result<()> {
            self.inner.begin_array(writer)
        }
        fn end_array<W: ?Sized + std::io::Write>(&mut self, writer: &mut W) -> std::io::Result<()> {
            self.inner.end_array(writer)
        }
        fn begin_array_value<W: ?Sized + std::io::Write>(&mut self, writer: &mut W, first: bool) -> std::io::Result<()> {
            self.inner.begin_array_value(writer, first)
        }
        fn end_array_value<W: ?Sized + std::io::Write>(&mut self, writer: &mut W) -> std::io::Result<()> {
            self.inner.end_array_value(writer)
        }
        fn begin_object<W: ?Sized + std::io::Write>(&mut self, writer: &mut W) -> std::io::Result<()> {
            self.inner.begin_object(writer)
        }
        fn end_object<W: ?Sized + std::io::Write>(&mut self, writer: &mut W) -> std::io::Result<()> {
            self.inner.end_object(writer)
        }
        fn begin_object_key<W: ?Sized + std::io::Write>(&mut self, writer: &mut W, first: bool) -> std::io::Result<()> {
            self.inner.begin_object_key(writer, first)
        }
        fn begin_object_value<W: ?Sized + std::io::Write>(&mut self, writer: &mut W) -> std::io::Result<()> {
            self.inner.begin_object_value(writer)
        }
        fn end_object_value<W: ?Sized + std::io::Write>(&mut self, writer: &mut W) -> std::io::Result<()> {
            self.inner.end_object_value(writer)
        }
    }

    #[cfg(test)]
    mod tests {
        use super::to_chars;

        /// The numbers of the one-worker slicer_cli's result.json for two Cube_25.6 (nlohmann's text).
        #[test]
        fn prints_as_nlohmann_does() {
            for (value, text) in [
                (183.10916137695312f64, "183.10916137695313"),
                (0.20000000298023224, "0.20000000298023224"),
                (15.0, "15.0"),
                (29.0, "29.0"),
                (13.55639540172641, "13.55639540172641"),
                (115.19999980926514, "115.19999980926514"),
                (0.0, "0.0"),
                (-1.5, "-1.5"),
                (1e-5, "1e-05"),
                (1e16, "1e+16"),
                (123456789012345.0, "123456789012345.0"),
                (0.0001, "0.0001"),
            ] {
                assert_eq!(to_chars(value), text, "{value:e}");
            }
        }
    }
}

/// R1034: one plate of the slice mode as result.json reports it (main.cpp 2995-3030 `PlateOutcome`, the fields
/// a plate of model files fills: `record_plate_statistics` 5097-5190 and the slice loop 13310-13330).
#[derive(Debug, Clone, Default)]
pub struct SliceModePlate {
    pub plate_id: i32,
    pub sliced_time_ms: i64,
    pub triangle_count: usize,
    pub total_predication: f32,
    pub main_predication: f32,
    pub prepare_predication: f32,
    pub warning_message: String,
    pub warnings: Vec<serde_json::Value>,
    pub filament_change_times: i32,
    pub feature_type_times: Vec<(String, f32)>,
    pub objects: Vec<serde_json::Value>,
    pub filaments: Vec<serde_json::Value>,
    pub gcode_path: String,
    pub layer_height: f32,
    pub wall_loops: i32,
    pub sparse_infill_density: f32,
    /// `filament_maps`, `filament_nozzle_map` and `filament_map_mode` of a printer with several nozzles
    /// (src/cli_plate_report.cpp:152-183); empty where the printer has one.
    pub filament_maps: Vec<i32>,
    pub filament_nozzle_map: Vec<i32>,
    pub filament_map_mode: String,
    /// Settings the file states that the engine does not define (src/cli_load_project_archive.cpp:144).
    pub unknown_settings: Vec<String>,
    /// Settings of the project file that the presets replaced (src/cli_load_project_archive.cpp:362).
    pub settings_replaced_by_presets: Vec<String>,
    /// Each one's value in the file and the value it printed with.
    pub replaced_values: ReplacedValues,
    /// The slice used a TPU285 nozzle (src/cli_plate_print.cpp:1271-1278, the front end for 7aff212).
    pub uses_tpu285: bool,
}

/// R1034: main.cpp 3301-3497 `write_result_json` for the slice mode of model files: `<outputdir>/result.json`,
/// nlohmann's `dump(4)` (keys in order, four spaces) and a newline. The keys a run of model files with
/// `--config` leaves empty are written empty (`unknown_settings`, `settings_replaced_by_presets`: only a
/// project's load fills them, 8499); the preset names are not written (only catalogue selections are,
/// 3380-3388). False when the file cannot be written, or is one the run reads.
pub fn write_result_json(
    outputdir: &Path,
    code: i32,
    plate_id: i32,
    error_string: &str,
    plates: &[SliceModePlate],
    prepare_time_ms: i64,
    export_time_ms: i64,
) -> bool {
    write_result_json_of_run(outputdir, code, plate_id, error_string, &FailedPlate::default(), plates, prepare_time_ms, export_time_ms)
}

/// src/cli_result_json.hpp:71-72 `PlateOutcome::replaced_file_values`, `replaced_used_values`: the values of the settings the
/// presets replaced.
#[derive(Debug, Default, Clone)]
pub struct ReplacedValues {
    /// The value the file states: as the engine reads it, and its text in the file.
    pub file: std::collections::BTreeMap<String, Vec<String>>,
    /// The value the plate printed with. A plate that failed before its settings were final has none.
    pub used: std::collections::BTreeMap<String, String>,
}

impl ReplacedValues {
    /// src/cli_result_json.cpp:197-210 `replaced_values`: the key, the file's value and the printed one.
    fn of<'a>(&'a self, keys: &'a [String]) -> impl Iterator<Item = (&'a str, Option<&'a str>, Option<&'a str>)> {
        keys.iter().map(move |key| (key.as_str(), self.file.get(key).and_then(|values| values.first()).map(String::as_str), self.used.get(key).map(String::as_str)))
    }

    fn json((key, file_value, used_value): (&str, Option<&str>, Option<&str>)) -> serde_json::Value {
        serde_json::json!({"key": key, "file_value": file_value, "used_value": used_value})
    }
}

/// What result.json says of the plate that failed, beyond the sentence.
#[derive(Debug, Default, Clone)]
pub struct FailedPlate {
    /// The engine's own reason (src/cli_failure_reason.cpp).
    pub error_reason: String,
    pub unknown_settings: Vec<String>,
    pub settings_replaced_by_presets: Vec<String>,
    pub replaced_values: ReplacedValues,
    /// `layer_height`, `wall_loops` and `sparse_infill_density` of a plate that was sliced before a check refused it.
    pub summary: Option<(f32, i32, f32)>,
    /// Of a run that exported its project.
    pub pictures: Option<run_exports::PlatePictures>,
    /// The plate whose G-code is done and which failed all the same: one that took longer than `--mstpp` allows, or whose slicing
    /// data could not be written. result.json lists it (src/cli_plate_print.cpp:1305-1312, 1351-1378).
    pub over_time: Option<Box<SliceModePlate>>,
    /// "Prepare slicing" is still to be said, behind the record of the failure ([`emit_prepare_progress`]).
    pub progress_behind: bool,
}

impl FailedPlate {
    /// The figures of the plate were taken (src/cli_plate_print.cpp 1270-1306) before the checks after the slice refused it.
    fn sliced(&mut self, plate: &SliceModePlate) {
        self.summary = Some((plate.layer_height, plate.wall_loops, plate.sparse_infill_density));
    }
}

/// A file the run reads, and what the refusal to write result.json over it says of it.
pub struct ReadByRun {
    pub path: String,
    pub why: String,
}

/// The files the run reads (`named_input_files`, src/cli_result_json.cpp:155-182), which the command line notes.
/// They are asked for only where a result.json is there: finding them opens the models.
pub static READ_BY_RUN: std::sync::Mutex<Option<Box<dyn Fn() -> Vec<ReadByRun> + Send>>> = std::sync::Mutex::new(None);

/// src/cli_result_json.cpp:213-275: result.json never replaces a file the run reads. Gate RESULT_JSON_KEEPS_INPUTS (`=0`: it is
/// written over it, as before).
fn is_read_by_run(target: &Path) -> bool {
    if !target.exists() || !crate::faithful_gate("RESULT_JSON_KEEPS_INPUTS") {
        return false;
    }
    let read = READ_BY_RUN.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    let read = read.as_ref().map(|files| files()).unwrap_or_default();
    let Some(file) = read.iter().find(|file| same_file::is_same_file(target, &file.path).unwrap_or(false)) else { return false };
    let shown = target.display();
    let message = format!("{shown}{}; result.json is not written over it", file.why);
    eprintln!("Error: {message}");
    emit_event(&serde_json::json!({"event": "output_error", "tag": "ResultIsInput", "path": shown.to_string(), "message": message}));
    true
}

/// [`write_result_json`] of a run that may have failed at a plate.
#[allow(clippy::too_many_arguments)]
pub fn write_result_json_of_run(
    outputdir: &Path, code: i32, plate_id: i32, error_string: &str, failed: &FailedPlate, plates: &[SliceModePlate], prepare_time_ms: i64,
    export_time_ms: i64,
) -> bool {
    use serde_json::{json, Map, Value};
    if is_read_by_run(&outputdir.join("result.json")) {
        return false;
    }
    let mut j = Map::new();
    j.insert("plate_index".into(), plate_id.into());
    j.insert("return_code".into(), code.into());
    j.insert("error_string".into(), error_string.into());
    let error_reason = if failed.error_reason.is_empty() && code != 0 { cli_failure_reason::load_reasons() } else { failed.error_reason.clone() };
    if !error_reason.is_empty() {
        j.insert("error_reason".into(), error_reason.into());
    }
    j.insert("prepare_time".into(), prepare_time_ms.into());
    j.insert("export_time".into(), export_time_ms.into());
    j.insert("engine".into(), crate::engine::engine().front_end_names().engine.into());
    if crate::engine::engine().front_end_lists_classed_warnings() {
        // src/cli_result_json.cpp:278-306.
        // The plate that failed is the last one run. Gate RESULT_WARNINGS_OF_FAILED_PLATE (`=0`: its warnings are left out).
        let of_failed = if code != 0 && crate::faithful_gate("RESULT_WARNINGS_OF_FAILED_PLATE") { plate_report::told_of_plate().clone() } else { Vec::new() };
        let of_plates = plates.iter().flat_map(|p| p.warnings.iter().map(|warning| (p.plate_id, warning)));
        let of_plates = of_plates.chain(of_failed.iter().map(|warning| (plate_id, warning))).filter(|(_, warning)| warning["level"] == "non_critical");
        let of_plates = of_plates.map(|(plate_id, warning)| {
            json!({"class": "slicing_warning_non_critical", "plate_id": plate_id, "text": warning["message"].as_str().unwrap_or_default()})
        });
        let classes: Vec<Value> = engine_events::recorded_config_substitutions().iter().cloned().chain(of_plates).collect();
        j.insert("strict_mode".into(), cli_run_steps::switches().strict.into());
        j.insert("warnings".into(), classes.into());
    }
    // The first plate's (src/cli_result_json.cpp:308-311).
    let summary = plates.first().map(|p| (p.layer_height, p.wall_loops, p.sparse_infill_density)).or(failed.summary);
    let (layer_height, wall_loops, sparse_infill_density) = summary.unwrap_or_default();
    j.insert("layer_height".into(), json!(layer_height as f64));
    j.insert("wall_loops".into(), json!(wall_loops));
    j.insert("sparse_infill_density".into(), json!(sparse_infill_density as f64));
    if let Some(switch) = engine_events::PROCESS_SWITCH.lock().unwrap_or_else(|poisoned| poisoned.into_inner()).clone() {
        j.insert("process_switch".into(), switch);
    }
    // src/cli_result_json.cpp:346-355
    let (printer_preset, process_preset, filament_presets) = engine_events::NAMED_PRESETS.lock().unwrap_or_else(|poisoned| poisoned.into_inner()).clone();
    for (key, name) in [("printer_preset", printer_preset), ("process_preset", process_preset)] {
        if !name.is_empty() {
            j.insert(key.into(), name.into());
        }
    }
    if filament_presets.iter().any(|name| !name.is_empty()) {
        j.insert("filament_presets".into(), filament_presets.into());
    }
    // src/cli_result_json.cpp:322-335: what any plate names, each once, in order.
    let of_plates = |keys: fn(&SliceModePlate) -> &Vec<String>, of_failed: &Vec<String>| -> Vec<String> {
        plates.iter().flat_map(keys).chain(of_failed).cloned().collect::<std::collections::BTreeSet<_>>().into_iter().collect()
    };
    j.insert("unknown_settings".into(), json!(of_plates(|p| &p.unknown_settings, &failed.unknown_settings)));
    j.insert("settings_replaced_by_presets".into(), json!(of_plates(|p| &p.settings_replaced_by_presets, &failed.settings_replaced_by_presets)));
    // src/cli_result_json.cpp:370-377: plates can print a setting with different values: one entry for each, by key as the list
    // above.
    let says_values = crate::faithful_gate("RESULT_REPLACED_VALUES");
    if says_values {
        let of_failed = failed.replaced_values.of(&failed.settings_replaced_by_presets);
        let values: std::collections::BTreeSet<_> =
            plates.iter().flat_map(|p| p.replaced_values.of(&p.settings_replaced_by_presets)).chain(of_failed).collect();
        j.insert("settings_replaced_values".into(), values.into_iter().map(ReplacedValues::json).collect());
    }
    // src/cli_result_json.cpp:378-383.
    if let Some(pictures) = &failed.pictures {
        j.insert("plates_without_pictures".into(), json!(pictures.plates_without_pictures));
        j.insert("plates_with_drawn_pictures".into(), json!(pictures.plates_with_drawn_pictures));
    }
    cli_check_downward::state_compatible_machines(&mut j, plates.iter().any(|p| p.uses_tpu285) && crate::faithful_gate("PIN_7AFF212_CLI"));
    let mut sliced = Vec::new();
    for p in plates {
        let mut plate = Map::new();
        plate.insert("id".into(), p.plate_id.into());
        plate.insert("sliced_time".into(), p.sliced_time_ms.into());
        plate.insert("sliced_time_with_cache".into(), 0.into());
        plate.insert("triangle_count".into(), p.triangle_count.into());
        plate.insert("warning_message".into(), p.warning_message.clone().into());
        plate.insert("total_predication".into(), json!(p.total_predication as f64));
        plate.insert("main_predication".into(), json!(p.main_predication as f64));
        plate.insert("prepare_predication".into(), json!(p.prepare_predication as f64));
        plate.insert("filament_change_times".into(), p.filament_change_times.into());
        if !p.feature_type_times.is_empty() {
            let mut times = Map::new();
            for (name, time) in &p.feature_type_times {
                times.insert(name.clone(), json!(*time as f64));
            }
            plate.insert("feature_type_times".into(), Value::Object(times));
        }
        if !p.objects.is_empty() {
            plate.insert("objects".into(), Value::Array(p.objects.clone()));
        }
        if !p.filaments.is_empty() {
            plate.insert("filaments".into(), Value::Array(p.filaments.clone()));
        }
        // src/cli_result_json.cpp:402-404: the nozzle of each filament, on a printer with several.
        if !p.filament_maps.is_empty() {
            plate.insert("filament_maps".into(), json!(p.filament_maps));
        }
        if !p.filament_nozzle_map.is_empty() {
            plate.insert("filament_nozzle_map".into(), json!(p.filament_nozzle_map));
        }
        if !p.filament_map_mode.is_empty() {
            plate.insert("filament_map_mode".into(), p.filament_map_mode.clone().into());
        }
        // The settings check comes before the slice.
        let warnings = engine_events::noted_warning_of_plate(p.plate_id).into_iter().chain(p.warnings.iter().cloned());
        plate.insert("warnings".into(), Value::Array(warnings.collect()));
        plate.insert("gcode_file".into(), p.gcode_path.clone().into());
        plate.insert("unknown_settings".into(), json!(p.unknown_settings));
        plate.insert("settings_replaced_by_presets".into(), json!(p.settings_replaced_by_presets));
        if says_values {
            let values = p.replaced_values.of(&p.settings_replaced_by_presets).map(ReplacedValues::json).collect();
            plate.insert("settings_replaced_values".into(), values);
        }
        sliced.push(Value::Object(plate));
    }
    j.insert("sliced_plates".into(), Value::Array(sliced));
    let mut text = Vec::new();
    // nlohmann's dump(4): the layout of serde_json's pretty printer with four spaces, its numbers (R1034).
    let formatter = nlohmann_to_chars::NlohmannFormatter { inner: serde_json::ser::PrettyFormatter::with_indent(b"    ") };
    let mut ser = serde_json::Serializer::with_formatter(&mut text, formatter);
    if serde::Serialize::serialize(&Value::Object(j), &mut ser).is_err() {
        return false;
    }
    text.push(b'\n');
    let path = outputdir.join("result.json");
    if fs::write(&path, &text).is_ok() {
        return true;
    }
    // main.cpp 3488-3496: say so; the caller fails the run.
    let shown = path.to_string_lossy().into_owned();
    eprintln!("Error: cannot write {shown}");
    let mut m = Map::new();
    m.insert("event".into(), "output_error".into());
    m.insert("message".into(), format!("Could not write {shown}").into());
    m.insert("path".into(), shown.into());
    m.insert("tag".into(), "ResultNotWritten".into());
    engine_events::write_record(&format!("\n[[SLICER_EVENT]] {}\n", Value::Object(m)));
    false
}

/// src/cli_plate_report.cpp:73-151, 205-210 `record_plate_statistics`: the plate's figures of the export's
/// processor result, and the run's summary from the settings.
fn record_plate_statistics(print: &Print, plate: &mut SliceModePlate) {
    // The run keeps every warning of the print and names the last one (cli_plate_print.cpp:565-601).
    plate.warnings = print.support_needs.iter().map(plate_report::support_need_warning).collect();
    if plate_report::says_step_warnings() {
        plate.warnings.extend(print.step_warnings.all().iter().filter(|warning| plate_report::is_kept(warning)).map(plate_report::step_warning));
    }
    plate.warning_message = plate.warnings.last().and_then(|warning| warning["message"].as_str()).unwrap_or_default().to_owned();
    if let Some((before, message)) = &print.support_coverage_note {
        let note = serde_json::json!({"message": message, "level": "warning", "tag": "SupportCoverageNotChecked"});
        plate.warnings.insert((*before).min(plate.warnings.len()), note);
    }
    // cli_plate_print.cpp:797-802: said before the print, and not the plate's `warning_message`.
    plate.warnings.splice(0..0, plate_report::told_of_plate().iter().filter(|warning| warning["tag"] == "ToolheadMapNeeded").cloned());
    // src/cli_plate_print.cpp:1271-1278 `sliced_plates_use_tpu285` (BambuStudio.cpp 1568-1584 at 7aff212): the nozzles the
    // slice used, as the filament's own figures hide TPU285 as Hybrid.
    plate.uses_tpu285 = print.get_layered_nozzle_group_result().is_some_and(|group| {
        group.get_used_nozzles_in_extruder_layer(-1, -1).iter().any(|nozzle| nozzle.volume_type == crate::extruder::NozzleVolumeType::NvtTPU285)
    });
    // main.cpp 5098-5130: the processor's normal-mode figures.
    if let Some((stat, densities)) = print.export_statistics() {
        let mode = &stat.modes[crate::gcode::g_code_processor::ETimeMode::Normal as usize];
        plate.total_predication = mode.time;
        plate.prepare_predication = mode.prepare_time;
        let times = print.export_plate_times();
        plate.main_predication = times.main_predication;
        plate.filament_change_times = times.filament_change_times;
        plate.feature_type_times = times.feature_type_times;
        // main.cpp 5131-5141: grams per filament, `filament_ids` naming each.
        let filament_ids: Vec<String> = print
            .raw_settings
            .as_ref()
            .and_then(|s| s.get("filament_ids"))
            .and_then(|v| v.as_array())
            .map(|a| a.iter().map(|v| v.as_str().unwrap_or("").to_owned()).collect())
            .unwrap_or_default();
        for (&extruder, &volume) in &stat.total_volumes_per_extruder {
            let density = densities.get(extruder).map_or(1.0, |d| *d as f64);
            let main_volume = stat.model_volumes_per_extruder.get(&extruder).copied().unwrap_or(0.0)
                + stat.support_volumes_per_extruder.get(&extruder).copied().unwrap_or(0.0);
            plate.filaments.push(serde_json::json!({
                "id": extruder + 1,
                "filament_id": filament_ids.get(extruder).cloned().unwrap_or_else(|| "unknown".to_owned()),
                "total_used_g": 0.001 * volume * density,
                "main_used_g": 0.001 * main_volume * density,
            }));
        }
        plate_report::warn_purge_waste(plate);
    }
    // main.cpp 5187-5191: the summary from the project's settings.
    if let Some(settings) = print.raw_settings.as_ref() {
        use crate::config::ConfigOptionResolver;
        let config = crate::g_code::full_print_config_from_settings(settings);
        if let Some(v) = config.option("layer_height").and_then(|o| o.get_float().ok()) {
            plate.layer_height = v as f32;
        }
        if let Some(v) = config.option("wall_loops").and_then(|o| o.get_int().ok()) {
            plate.wall_loops = v;
        }
        if let Some(v) = config.option("sparse_infill_density").and_then(|o| o.get_float().ok()) {
            plate.sparse_infill_density = v as f32;
        }
    }
    if let Some(summary) = print.settings_summary {
        (plate.layer_height, plate.wall_loops, plate.sparse_infill_density) = summary;
    }
}

/// R1034: the slice mode of model files (main.cpp 13040-13420 with one plate): `<outputdir>/plate_1.gcode` (an
/// earlier one removed first, 13318-13326), then result.json with the plate's figures
/// (`record_plate_statistics`, 5097-5190) and the run's times (13398-13408: `prepare_time` is the run less the
/// slicing and the export, `export_time` 0 without a 3MF export). `slice_plate` is the `--slice` value (0 or 1)
/// result.json reports. Returns the code of the run (CLI_ENVIRONMENT_ERROR without a result.json, 13414-13415).
#[allow(clippy::too_many_arguments)]
pub fn slice_mode_files_for_cli(
    inputs: &[std::path::PathBuf], settings_json: &Path, outputdir: &Path, slice_plate: i32, legacy_gcode: LegacyGcode<'_>,
    job: CliJobSettings<'_>, verbose: bool, failed: &mut FailedPlate,
) -> Result<i32> {
    let run_started = std::time::Instant::now();
    // main.cpp 13195-13198: before the plates (a default PlateOutcome: plate 0).
    cli_emit_progress(ProgressPlate::NONE, None, 0, "Prepare slicing");
    let gcode_path = outputdir.join("plate_1.gcode");
    let _ = fs::remove_file(&gcode_path);
    let slice_started = std::time::Instant::now();
    let run_steps = job.run_steps;
    let timelapse_requested = run_steps.is_some_and(|steps| steps.switches().enable_timelapse);
    let (mut print, _, objects, mut applied) = slice_stl_print_files(inputs, true, settings_json, legacy_gcode, job, verbose)?;
    print.timelapse_requested = timelapse_requested;
    // R1047 CLI_GCODE_PATH_CONFLICT_REFUSAL (faithful): main.cpp 12177-12187, a toolpath conflict stops the plate
    // before any G-code is written (the engine's result: print.rs GCODE_PATH_CONFLICT_CHECK).
    if crate::faithful_gate("CLI_GCODE_PATH_CONFLICT_REFUSAL") {
        let conflict = print.get_conflict_string();
        if !conflict.is_empty() {
            let objects_arranged = run_steps.map_or(inputs.len() > 1, |steps| steps.objects_arranged());
            return Err(anyhow::Error::new(GcodePathConflictRefusal::new(&conflict, objects_arranged, &print.tower_misfit)));
        }
    }
    let exports = job.exports.filter(|exports| (exports.keeps_plates() || exports.wants_statistics()));
    print.keeps_exported_plate = exports.map(|exports| run_exports::KeepPlate { statistics: exports.wants_statistics() });
    if let Some(applied) = &applied {
        run_exports::draw_gcode_thumbnails(job.exports, &mut print, applied);
    }
    match applied.as_mut() {
        // MODEL_FILES_GCODE_CLASS: the class `GCode` writes the plate.
        Some(applied) if crate::engine::engine().finishes_applied_print() => print.export_applied(applied, &gcode_path),
        _ => print.export_gcode(&gcode_path),
    }
    .with_context(|| format!("Failed to export G-code to {:?}", gcode_path))?;
    crate::g_code::correct_filament_volume_line(&gcode_path)?;
    cli_emit_filament_map_limited(&print);
    let mut plate = SliceModePlate::default();
    record_plate_statistics(&print, &mut plate);
    if let Some(refusal) = cli_run_steps::slicing_time_refusal(&mut plate, 1, slice_started.elapsed().as_millis() as i64) {
        plate.plate_id = 1;
        plate.gcode_path = gcode_path.to_string_lossy().into_owned();
        plate.triangle_count = objects.iter().map(|o| o["triangle_count"].as_u64().unwrap_or(0) as usize).sum();
        plate.objects = objects;
        failed.sliced(&plate);
        failed.over_time = Some(Box::new(plate));
        return Err(anyhow::Error::new(refusal));
    }
    // R1047 CLI_POST_SLICE_CHECKS (faithful): main.cpp 12232, the checks after the export end the plate (the G-code
    // stays written; the plate is not reported as sliced).
    if crate::faithful_gate("CLI_POST_SLICE_CHECKS") {
        if let Some(refusal) = post_slice_checks(&print, &mut plate, 1) {
            failed.sliced(&plate);
            return Err(anyhow::Error::new(refusal));
        }
    }
    if let (Some(exports), Some(applied)) = (exports, &applied) {
        // src/cli_plate_print.cpp 1333-1336: `record_plate_for_export`.
        let config = print.full_print_config_from_raw_settings().context("the settings of the model files")?.clone();
        run_exports::hand_over_plate(exports, &print, applied, &config, slice_plate, &gcode_path, print.plate_maps.clone()).inspect_err(|_| failed.sliced(&plate))?;
    }
    // main.cpp 12238-12239: the plate is done.
    cli_emit_progress(ProgressPlate::ONE, None, 100, "Slicing finished");
    cli_run_steps::pipe(cli_run_steps::PipeSay::Step(100, "Slicing finished"));
    let exported = applied.as_mut().map_or(Ok(()), |applied| run_exports::SliceData::export_plate(job.exports, 1, &mut print, applied, verbose));
    let sliced_time_ms = slice_started.elapsed().as_millis() as i64;
    plate.plate_id = 1;
    plate.sliced_time_ms = sliced_time_ms;
    plate.gcode_path = gcode_path.to_string_lossy().into_owned();
    // src/cli_plate_report.cpp:152-183: a plate of model files names the nozzle of each filament as a project's does.
    // Gate CLI_MODEL_FILES_NOZZLE_MAPS (`=0`: without it, as before).
    if crate::engine::engine().plate_report_names_nozzles() && crate::faithful_gate("CLI_MODEL_FILES_NOZZLE_MAPS") {
        let exported_maps = print.export_filament_maps();
        if let Some(config) = print.full_print_config_from_raw_settings() {
            use crate::gcode::wipe_tower::cfg_ints;
            let (maps, nozzle_maps) = (exported_maps.unwrap_or_else(|| cfg_ints(config, "filament_map")), cfg_ints(config, "filament_nozzle_map"));
            project::record_plate_nozzle_maps(config, maps, nozzle_maps, &mut plate);
        }
    }
    // main.cpp 5174-5186: every object on the plate.
    plate.triangle_count = objects.iter().map(|o| o["triangle_count"].as_u64().unwrap_or(0) as usize).sum();
    plate.objects = objects;
    if let Err(error) = exported {
        failed.sliced(&plate);
        failed.over_time = Some(Box::new(plate));
        return Err(error);
    }
    Ok(run_exports::finish_slice_mode(job.exports, Some(ProgressPlate::ONE), outputdir, slice_plate, &[plate], run_started))
}

/// R1032 (gate CLI_SEVERAL_MODEL_FILES, faithful from R1033; several model files, #35, stage 3): `slicer_cli --slice N
/// a.stl b.stl ...` (main.cpp 11181: model files are arranged only with `--slice`): the files loaded as the
/// command line loads them, arranged (`cli_arrange_model_files`, main.cpp 4471-4783), one live PrintObject per
/// file at its placement, and one G-code for them all. FIDELITY-NOTE: the export's single-object sites
/// (COMMON_DIFF, R1032) are not generalised yet; the arranged prime-tower position is not handed to
/// the slice; no `arranged` event is printed.
pub fn slice_stl_files_to_gcode_for_cli(
    inputs: &[std::path::PathBuf], settings_json: &Path, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool,
) -> Result<()> {
    slice_files_to_gcode_for_cli(inputs, true, settings_json, output, legacy_gcode, job, verbose)
}

#[allow(clippy::too_many_arguments)]
fn slice_files_to_gcode_for_cli(
    inputs: &[std::path::PathBuf], arrange: bool, settings_json: &Path, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool,
) -> Result<()> {
    let timelapse_requested = job.run_steps.is_some_and(|steps| steps.switches().enable_timelapse);
    let (mut print, __proc_s, _, mut applied) = slice_stl_print_files(inputs, arrange, settings_json, legacy_gcode, job, verbose)?;
    print.timelapse_requested = timelapse_requested;
    let __timing = crate::probe_enabled("SLICE_PHASE_TIMING");

    // Export G-code using Print::export_gcode().
    info!("Exporting G-code...");
    if let Some(parent) = output.parent() {
        fs::create_dir_all(parent)
            .with_context(|| format!("Failed to create output directory {:?}", parent))?;
    }
    let __t_exp = std::time::Instant::now();
    if let Some(applied) = &applied {
        run_exports::draw_gcode_thumbnails(job.exports, &mut print, applied);
    }
    match applied.as_mut() {
        // MODEL_FILES_GCODE_CLASS: the class `GCode` writes the plate.
        Some(applied) if crate::engine::engine().finishes_applied_print() => print.export_applied(applied, output),
        _ => print.export_gcode(output),
    }
    .with_context(|| format!("Failed to export G-code to {:?}", output))?;
    crate::g_code::correct_filament_volume_line(output)?;
    cli_emit_filament_map_limited(&print);
    check_strict_output(&print)?;
    if let Some(applied) = applied.as_mut() {
        run_exports::SliceData::export_plate(job.exports, 1, &mut print, applied, verbose)?;
    }
    if __timing {
        let __exp_s = __t_exp.elapsed().as_secs_f64();
        eprintln!(
            "--- top-level (s): process {:.3} + export_gcode {:.3} = {:.3} ---",
            __proc_s,
            __exp_s,
            __proc_s + __exp_s
        );
    }

    info!("Output written to: {:?}", output);
    info!(
        "Layers: {}",
        print.objects().first().map(|o| o.layers().len()).unwrap_or(0)
    );

    Ok(())
}

/// The part of [`slice_to_gcode`] before the G-code export: load and place the STL, build the Print and run
/// `Print::process()`. Returns the processed Print (for tests that read its objects' layers and support layers).
pub fn slice_stl_to_print(input: &Path, settings_json: &Path) -> Result<Print> {
    slice_stl_print(input, settings_json, LegacyGcode::Normalize, CliJobSettings::default(), false).map(|(print, _)| print)
}

fn slice_stl_print(input: &Path, settings_json: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool) -> Result<(Print, f64)> {
    slice_stl_print_files(&[input.to_path_buf()], false, settings_json, legacy_gcode, job, verbose).map(|(print, s, _, _)| (print, s))
}

/// R1035: the model files loaded into the run's Model as cli_model_load.cpp loads them (110-280; gate
/// CLI_MODEL_LOAD_PIN, faithful), so the port's ObjectBase counter (object_id.rs) advances as the pin's does and the
/// objects' and instances' ids are the pin's: the run's Model (main.cpp's, made before the load), then per file a
/// `Model loaded;` (Model.cpp default constructor: the Model and its wipe tower), `Model::read_from_file` (its own
/// Model, the object and its volume, LoadStrategy::LoadModel: no instance) moved into it (Model.hpp 1807, a default
/// wipe tower id), `ensure_on_bed` on its objects and each object cloned into the run's Model
/// (`Model::add_object(const ModelObject&)`, Model.cpp 623: `ModelObject::new_clone`, new ids), then the
/// `model_loaded` event; `cli_model_files_place_on_bed` gives the instances. `=0`: the earlier direct load.
fn cli_model_files_model(inputs: &[std::path::PathBuf], filaments: LoadFilamentIds<'_>) -> Result<crate::model::Model> {
    cli_model_files_model_announced(inputs, filaments, true)
}

/// [`cli_model_files_model`], with or without the `model_loaded` events. slicer_cli loads a run's model files once
/// (src/cli_load_slice_inputs.cpp 99-114, cli_model_load.cpp 269-271), so each file is announced once; a second
/// Model built from the same files, as [`put_tower_of_model_files_inside_plate`] builds one, says nothing.
fn cli_model_files_model_announced(inputs: &[std::path::PathBuf], filaments: LoadFilamentIds<'_>, announce: bool) -> Result<crate::model::Model> {
    // cli_load_slice_inputs.cpp 99-114: what is said of a file that cannot be loaded.
    let refuse = |code: i32, message: String| {
        anyhow::Error::new(ModelLoadRefusal {
            path: inputs[0].to_string_lossy().into_owned(),
            detail: (inputs.len() > 1).then_some(message),
            code: if inputs.len() > 1 { code } else { crate::utils::CLI_DATA_FILE_ERROR },
        })
    };
    let pin_sequence = crate::faithful_gate("CLI_MODEL_LOAD_PIN");
    let mut model = crate::model::Model::new();
    for (file_index, path) in inputs.iter().enumerate() {
        let name = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let before = model.objects.len();
        // cli_model_load.cpp 169-175
        if !path.exists() {
            return Err(refuse(crate::utils::CLI_FILE_NOTFOUND, format!("No such file: {}", path.display())));
        }
        if pin_sequence {
            // cli_model_load.cpp 147-171
            #[allow(unused_assignments)]
            let mut loaded = crate::model::Model::new();
            let mut file_config = DynamicPrintConfig::new();
            let mut subst = crate::config::ConfigSubstitutionContext::new(crate::config::ForwardCompatibilitySubstitutionRule::Enable);
            let mut plates = crate::format::bbs_3mf::PlateDataPtrs::new();
            let mut presets: Vec<crate::preset::Preset> = Vec::new();
            let mut is_bbl_3mf = false;
            let path_text = path.to_string_lossy().into_owned();
            let read = crate::model::Model::read_from_file(
                &path_text,
                Some(&mut file_config),
                Some(&mut subst),
                crate::format::bbs_3mf::LoadStrategy::LoadModel,
                Some(&mut plates),
                Some(&mut presets),
                Some(&mut is_bbl_3mf),
                None,
                None,
                None,
                None,
                -1,
                None,
            )
            .map_err(|e| refuse(crate::utils::CLI_DATA_FILE_ERROR, format!("{name}: {e}")))?;
            loaded = crate::model::Model::move_construct(read);
            // cli_model_load.cpp:455-485 (no --clone-objects)
            let filament = filaments.of_file(file_index).map_err(|message| ModelLoadRefusal {
                path: inputs[0].to_string_lossy().into_owned(),
                detail: Some(message),
                code: crate::utils::CLI_INVALID_PARAMS,
            })?;
            for object in loaded.objects.iter_mut() {
                if let Some(filament) = filament {
                    object.config.set("extruder", filament);
                }
                object.ensure_on_bed(false);
            }
            for object in &loaded.objects {
                let added = model.add_object_clone(object);
                added.input_file = path_text.clone();
            }
        } else {
            // stl.rs DEFAULT_CUSTOM_HEADER_LENGTH = LABEL_SIZE = 80
            if !crate::stl::load_stl(path, &mut model, Some(&name), None, 80) {
                anyhow::bail!("Failed to load STL: {:?}", path);
            }
        }
        let loaded = model.objects.len() - before;
        let file = path.to_string_lossy().into_owned();
        if crate::faithful_gate("CLI_JSON_CONFIG_PIN") {
            for object in &model.objects[before..] {
                settings_file::note_mesh_state(object, &file, &name);
            }
        }
        // R1034: cli_model_load.cpp 269-271, the `model_loaded` event of each model file (the path as given).
        if announce {
            let event = serde_json::json!({"event": "model_loaded", "message": format!("Loaded {loaded} object(s) from {name}"),
                "objects": loaded, "path": file, "tag": "ModelFileLoaded"});
            engine_events::write_record(&format!("\n[[SLICER_EVENT]] {event}\n"));
        }
    }
    cli_model_files_place_on_bed(&mut model);
    Ok(model)
}

/// The run's model files: as they were loaded before the settings file (CLI_JSON_CONFIG_PIN), or loaded now, with the
/// records of the settings file after them.
fn cli_model_files_loaded(inputs: &[std::path::PathBuf], settings_json: &Path, loaded: Option<crate::model::Model>) -> Result<crate::model::Model> {
    if let Some(model) = loaded {
        return Ok(model);
    }
    let model = cli_model_files_model(inputs, Default::default())?;
    // R1034: main.cpp 9594-9596 loads the --config file after the models (load_json_config, 714-905), which reports its
    // unknown keys.
    cli_emit_config_unknown_keys(settings_json);
    Ok(model)
}

/// cli_model_load.cpp `desktop_place_on_bed` for each loaded model file: centred on its origin and set on the
/// bed, then centred again with one instance.
fn cli_model_files_place_on_bed(model: &mut crate::model::Model) {
    for object in model.objects.iter_mut() {
        object.center_around_origin(false);
        object.ensure_on_bed(false);
        if object.instances.is_empty() {
            object.center_around_origin(true);
            object.add_instance();
        }
        object.ensure_on_bed(false);
    }
}

/// R1050 CLI_SEVERAL_MODEL_FILES_OUTPUT (faithful): several model files sliced to `-o` (no `--slice`): main.cpp does
/// not arrange them (11180: only the slice mode or a run of model actions arranges) and places them as the desktop
/// does on load (11028-11036: `--arrange` automatic, `desktop_place_on_bed`). Returns each file's instance offset
/// and label id, as [`cli_model_files_arranged_offsets`] does for the slice mode.
fn cli_model_files_desktop_offsets(
    inputs: &[std::path::PathBuf], settings: &serde_json::Value, settings_json: &Path, loaded: Option<crate::model::Model>,
) -> Result<(Vec<(f64, f64)>, Vec<usize>)> {
    let mut model = cli_model_files_loaded(inputs, settings_json, loaded)?;
    cli_model_files_desktop_cells(&mut model, settings);
    let offsets = model
        .objects
        .iter()
        .map(|o| {
            let offset = o.instances[0].get_offset();
            (offset.x, offset.y)
        })
        .collect();
    let file_count = model.objects.len();
    let label_ids = model.objects.iter().enumerate().map(|(k, o)| cli_model_files_label_of(o, file_count, k)).collect();
    Ok((offsets, label_ids))
}

/// cli_model_load.cpp 280-378 `desktop_place_on_bed`, its placement on load (Plater.cpp 9600-9625): the first object
/// at the bed centre, each later one at the nearest 10 mm cell outside every object already placed
/// (GLCanvas3D::get_empty_cells / get_nearest_empty_cell, GLCanvas3D.cpp 6738-6800). The centring, the instance and
/// the lift (282-300, 326) are [`cli_model_files_place_on_bed`]'s, done before for every object: an object's place
/// reads only the objects before it, so the order of the two loops gives the same offsets. FIDELITY-NOTE: the
/// scale-down of an object 10000 times the bed (304-325) is not ported (as in `cli_model_files_place_on_bed`).
fn cli_model_files_desktop_cells(model: &mut crate::model::Model, settings: &serde_json::Value) {
    let sf = crate::libslic3r::scaling_factor();
    // 282-283: bed_box(config) (65-73) and its centre.
    let ((bed_min_x, bed_min_y), (bed_max_x, bed_max_y)) = bed_box(settings);
    let centre = bed_box_center(settings);
    let mut placed: Vec<crate::Polygon> = Vec::new();
    for object in model.objects.iter_mut() {
        // 348-372: the cell (a model file's object always gets a new instance, 293-298).
        let mut at = centre;
        if !placed.is_empty() {
            let step = 10.0;
            let min_x = centre.0 - step * ((centre.0 - bed_min_x) / step) as i32 as f64;
            let min_y = centre.1 - step * ((centre.1 - bed_min_y) / step) as i32 as f64;
            let mut cells: Vec<(f64, f64)> = Vec::new();
            let mut x = min_x;
            while x < bed_max_x - step / 2.0 {
                let mut y = min_y;
                while y < bed_max_y - step / 2.0 {
                    // 355: Point(scale_(x), scale_(y)), Point.hpp 179 (lrint).
                    let p = crate::Point::new((x / sf).round_ties_even() as i64, (y / sf).round_ties_even() as i64);
                    if !placed.iter().any(|hull| hull.contains(&p)) {
                        cells.push((x, y));
                    }
                    y += step;
                }
                x += step;
            }
            // 362-364: std::stable_sort by the distance to the centre ((a - centre).norm()).
            let norm = |c: &(f64, f64)| {
                let (dx, dy) = (c.0 - centre.0, c.1 - centre.1);
                (dx * dx + dy * dy).sqrt()
            };
            cells.sort_by(|a, b| norm(a).partial_cmp(&norm(b)).unwrap_or(std::cmp::Ordering::Equal));
            if let Some(first) = cells.first() {
                at = *first;
            } else {
                // 368-369
                let offset = 0.05 * (bed_max_x - bed_min_x).max(bed_max_y - bed_min_y);
                at = (centre.0 + offset, centre.1 + offset);
            }
        }
        // 373-376
        if let Some(instance) = object.instances.last_mut() {
            let z = instance.get_offset().z;
            instance.set_offset(&crate::geometry::geometry::Vec3d::new(at.0, at.1, z));
        }
        object.invalidate_bounding_box();
        for i in 0..object.instances.len() {
            let trafo = object.instances[i].get_matrix(false, false, false, false);
            placed.push(object.convex_hull_2d(&trafo));
        }
    }
}

/// Whether the port's counter gives the ids of the engine's program: the load makes the objects that its load makes.
fn counts_ids_of_model_files() -> bool {
    crate::faithful_gate("CLI_MODEL_LOAD_PIN")
}

/// The label id of the instance of model file `k` of `n`, whose object is `object`.
fn cli_model_files_label_of(object: &crate::model::ModelObject, n: usize, k: usize) -> usize {
    if counts_ids_of_model_files() {
        object.instances[0].get_labeled_id()
    } else {
        cli_model_files_label_id(n, k)
    }
}

/// Where the arrangement put the instance of a model file.
struct ArrangedPlace {
    offset: (f64, f64),
    /// The whole transformation of an instance that the arrangement turned.
    turned: Option<crate::geometry::geometry::Transformation>,
    /// Where the instance is on the bed. The print leaves one out that is wholly outside.
    print_volume_state: crate::model::ModelInstanceEPrintVolumeState,
}

impl ArrangedPlace {
    fn place(&self, mesh: &TriangleMesh) -> DesktopPlacement {
        DesktopPlacement { turned: self.turned, print_volume_state: self.print_volume_state, ..desktop_place_stl_at(mesh, self.offset) }
    }
}

/// R1033: the label id `slicer_cli` gives the instance of model file `k` of `n` (`ModelInstance::get_labeled_id`,
/// Model.hpp: `loaded_id`, 0 for a model file, else the ObjectBase id). The pin's load of a one-volume STL
/// (cli_model_load.cpp, Model::read_from_file and the copies into the plate's Model) allocates 25 ObjectBase ids
/// per file before the instances, which come last and in file order, after 3 others: `25 n + 3 + k`. Measured
/// on the one-worker slicer_cli's `; model label id` for 1, 2, 4, 6 and 8 Cube_25.6 (28; 53,54; 103-106;
/// 153-158; 203-210); the single file's 28 is STL_OBJECT_ID_28's.
///
/// FIDELITY-NOTE (open item): a formula, with the assumptions of [`cli_model_files_object_id`] (one object of one
/// volume per STL, 25 ids per file) and one more: the instances are the next ids after the last file's 3 further
/// ones (cli_model_load.cpp `desktop_place_on_bed`'s `add_instance` in file order), with no other ObjectBase made
/// between the loads and the placement. Wrong in the same cases, and for `--repetitions` / clones (more
/// instances). The port's own counter gives the instances 10 n + 3 + k (33, 34, 35 for three files).
///
/// An engine whose parts carry more objects with an id takes more ids per file (`Engine::ids_of_a_model_file`).
fn cli_model_files_label_id(n: usize, k: usize) -> usize {
    crate::engine::engine().ids_of_a_model_file().1 * n + 3 + k
}

/// R1034: main.cpp 714-905 `load_json_config`'s per-key loop for the `--config` file and 214-238
/// `emit_config_substitutions`: every key of the file but the profile's metadata, its value as a string (a list
/// `;`-joined escaped for a strings option, else `,`-joined; numbers as `std::to_string`), handed to
/// `set_deserialize` with a substitution context; the keys the engine does not know are reported in one
/// `config_unknown_keys` event, source `profile:bundle:<path as given>`, after a `config_substituted` event for
/// each substituted value (R1035).
fn cli_emit_config_unknown_keys(settings_json: &Path) {
    use crate::config::{ConfigBase, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
    let Ok(text) = fs::read_to_string(settings_json) else { return };
    let Ok(serde_json::Value::Object(map)) = serde_json::from_str::<serde_json::Value>(&text) else { return };
    const SKIPPED: [&str; 18] = [
        "type", "name", "inherits", "from", "setting_id", "instantiation", "description", "compatible_printers",
        "compatible_prints", "include", "upward_compatible_machine", "printer_variant", "default_filament_profile",
        "default_print_profile", "filament_id", "version", "url", "is_custom_defined",
    ];
    let def = crate::print_config::config_def::print_config_def();
    let mut scratch = DynamicPrintConfig::new();
    let mut ctx = ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::Enable);
    // nlohmann's object iterates its keys in order, as serde_json's map does.
    for (key, value) in &map {
        if SKIPPED.contains(&key.as_str()) {
            continue;
        }
        let number = |n: &serde_json::Number| format!("{:.6}", n.as_f64().unwrap_or(0.0));
        let value_str = match value {
            serde_json::Value::Array(items) => {
                let parts: Vec<String> = items
                    .iter()
                    .filter_map(|v| match v {
                        serde_json::Value::String(s) => Some(s.clone()),
                        serde_json::Value::Number(n) => Some(number(n)),
                        _ => None,
                    })
                    .collect();
                match def.get(key) {
                    Some(d) if d.r#type == crate::config::ConfigOptionType::CoStrings => crate::config::escape_strings_cstyle(&parts),
                    Some(d) if d.r#type == crate::config::ConfigOptionType::CoPointsGroups => parts.join("#"),
                    _ => parts.join(","),
                }
            }
            serde_json::Value::String(s) => s.clone(),
            serde_json::Value::Number(n) if n.is_f64() => number(n),
            serde_json::Value::Number(n) => n.as_i64().map(|i| (i as i32).to_string()).unwrap_or_default(),
            serde_json::Value::Bool(b) => (if *b { "1" } else { "0" }).to_owned(),
            _ => String::new(),
        };
        if !value_str.is_empty() && value_str != "nil" {
            let _ = scratch.set_deserialize(key, &value_str, &mut ctx, false);
        }
    }
    engine_events::emit_config_substitutions(&ctx, &format!("profile:bundle:{}", settings_json.to_string_lossy()));
}

/// `emit_event` (src/cli_events.hpp)
fn emit_slicer_event(event: &serde_json::Value) {
    engine_events::emit_event(event);
}

/// The plate a progress record is of, and its place among the plates of the run (`PlateOutcome`).
#[derive(Clone, Copy)]
struct ProgressPlate {
    plate_id: i32,
    index: i32,
    count: i32,
}

impl ProgressPlate {
    /// The one plate of model files.
    const ONE: Self = Self { plate_id: 1, index: 1, count: 1 };
    /// Before the plates (a default PlateOutcome).
    const NONE: Self = Self { plate_id: 0, index: 1, count: 1 };
}

/// src/cli_result_json.cpp:458-491 `emit_progress_event` / `emit_progress` / `emit_run_progress`: the overall percent, 3 and
/// 90 points shared by the plates of the run, or a run step's own.
/// The progress of a run that starts (src/cli_slice_run.cpp:446-449).
pub fn emit_prepare_progress() {
    cli_emit_progress(ProgressPlate::NONE, None, 0, "Prepare slicing");
}

fn cli_emit_progress(plate: ProgressPlate, total: Option<i32>, plate_percent: i32, message: &str) {
    let ProgressPlate { plate_id, index, count } = plate;
    let count_f = f64::from(count);
    let total = total.unwrap_or_else(|| 3 + (f64::from(index - 1) * 90.0 / count_f + (f64::from(plate_percent) * 0.9) / count_f) as i32);
    emit_slicer_event(&serde_json::json!({"event": "progress", "message": message, "percent": total.clamp(0, 100),
        "plate_count": count, "plate_id": plate_id, "plate_index": index, "plate_percent": plate_percent.clamp(0, 100),
        "tag": "SliceProgress"}));
}

/// src/cli_plate_print.cpp:577-608: a status of a call without `--slice`, to the pipe and as an event with `--progress`.
fn cli_say_progress_of_output(percent: usize, message: &str) {
    cli_run_steps::pipe(cli_run_steps::PipeSay::Step(percent as i32, message));
    if cli_run_steps::switches().progress {
        cli_emit_progress(ProgressPlate::NONE, None, percent as i32, message);
    }
}

/// src/cli_slice_run.cpp:500-503: the last record of a call without `--slice`, once its G-code is written.
pub fn emit_all_done() {
    if cli_run_steps::switches().progress {
        cli_emit_progress(ProgressPlate::NONE, Some(100), 100, "All done, Success");
    }
}

/// src/cli_plate_print.cpp:1340-1351: `--strict` on the call without `--slice`, once its G-code is written.
pub(super) fn check_strict_output(print: &Print) -> Result<()> {
    cli_run_steps::strict_refusal(print.no_check).map_or(Ok(()), |refusal| {
        Err(anyhow::Error::new(plate_checks::PlateRefusal { code: refusal.code, ..plate_checks::PlateRefusal::error(refusal.error_string()) }))
    })
}

/// main.cpp 3227-3235 `mm_text`: one decimal, a trailing ".0" dropped.
fn cli_mm_text(v: f64) -> String {
    let t = format!("{:.1}", v);
    match t.strip_suffix(".0") {
        Some(s) if t.len() > 2 => s.to_owned(),
        _ => t,
    }
}

/// main.cpp 3531-3540 `bed_size_text`: the printable area's size and the printable height, "W x D x H mm".
fn cli_bed_size_text(config: &DynamicPrintConfig) -> String {
    use crate::config::ConfigOptionResolver;
    let area = cli_arrange_points(config, "printable_area");
    if area.is_empty() {
        return "unknown".to_owned();
    }
    let mut bed = crate::bounding_box::BoundingBoxf::new();
    for pt in &area {
        bed.merge_point(*pt);
    }
    let size = bed.size();
    let mut text = format!("{} x {}", cli_mm_text(size.x), cli_mm_text(size.y));
    if let Some(height) = config.option("printable_height").and_then(|o| o.get_float().ok()) {
        text += &format!(" x {}", cli_mm_text(height));
    }
    text + " mm"
}

/// R1037 (faithful TIMELAPSE_WARNING_EVENT): main.cpp 364-369, the `TimelapseWarning` event of
/// GCodeProcessorResult::timelapse_warning_code, which GCode::_do_export sets from the print's configuration
/// (GCode.cpp 2089-2099): an i3 printer in spiral vase mode (+1), an i3 printer printing by object (+2), a smooth
/// timelapse without a prime tower (+4). The print's own configuration is the one Print::apply normalized (a
/// one-filament job's tower is off, CLI_PRIME_TOWER_WITHOUT_MULTI_MATERIAL), as GCode's m_config is.
fn cli_emit_timelapse_warning(print: &Print) {
    let config = print.config();
    let i3 = print.raw_settings.as_ref().and_then(|s| s.get("printer_structure")).and_then(|v| v.as_str()) == Some("i3");
    let mut code = 0i32;
    // GCode.cpp 2090-2092: m_spiral_vase exists when spiral_mode is on.
    if i3 && config.spiral_vase {
        code += 1;
    }
    if i3 && config.print_sequence == crate::print_config::PrintSequence::ByObject {
        code += 1 << 1;
    }
    // TimelapseType::tlSmooth = 1 (PrintConfig.hpp 245-248).
    if config.timelapse_type == 1 && !config.enable_prime_tower {
        code += 1 << 2;
    }
    let code = print.export_timelapse_warning_code().unwrap_or(code);
    if code == 0 {
        return;
    }
    let mut m = serde_json::Map::new();
    m.insert("code".into(), code.into());
    m.insert("event".into(), "timelapse_warning".into());
    m.insert("message".into(), "Timelapse configuration produced a warning".into());
    m.insert("tag".into(), "TimelapseWarning".into());
    engine_events::write_record(&format!("\n[[SLICER_EVENT]] {}\n", serde_json::Value::Object(m)));
}

/// R1037 (gate FILAMENT_MAP_LIMITED_PIN): main.cpp 270-310 `emit_gcode_check_result`: the GCodeCheckResult of the
/// export's check, when its error_code is not 0, with the flag names of its bits (GCodeProcessor.hpp 141-143) and the
/// filament / object pairs per extruder (std::map keys, printed as strings).
fn cli_emit_gcode_check(check: &crate::gcode::g_code_processor::GCodeCheckResult) {
    use std::collections::BTreeMap;
    let code = check.error_code;
    if code == 0 {
        return;
    }
    const BITS: [(i32, &str); 7] = [
        (1 << 0, "multi_extruder_printable_area"),
        (1 << 1, "multi_extruder_printable_height"),
        (1 << 2, "plate_printable_area"),
        (1 << 3, "plate_printable_height"),
        (1 << 4, "wrapping_detection_area"),
        (1 << 10, "filament_map"),
        (1 << 11, "printing_mass_over_limit"),
    ];
    let flags: Vec<serde_json::Value> = BITS.iter().filter(|(bit, _)| code & bit != 0).map(|(_, name)| (*name).into()).collect();
    let infos = |m: &BTreeMap<i32, Vec<(i32, i32)>>| -> serde_json::Map<String, serde_json::Value> {
        // json object keys sort as strings (nlohmann's std::map<std::string, ...>).
        let mut by_key: BTreeMap<String, serde_json::Value> = BTreeMap::new();
        for (extruder, entries) in m {
            let list = entries
                .iter()
                .map(|&(filament_id, object_label_id)| serde_json::json!({"filament_id": filament_id, "object_label_id": object_label_id}))
                .collect();
            by_key.insert(extruder.to_string(), serde_json::Value::Array(list));
        }
        by_key.into_iter().collect()
    };
    let mut m = serde_json::Map::new();
    m.insert("error_code".into(), code.into());
    m.insert("event".into(), "gcode_check".into());
    m.insert("flags".into(), serde_json::Value::Array(flags));
    m.insert("message".into(), format!("Post-slice G-code check reported error_code {code}").into());
    let areas = infos(&check.print_area_error_infos);
    if !areas.is_empty() {
        m.insert("print_area_errors".into(), serde_json::Value::Object(areas));
    }
    let heights = infos(&check.print_height_error_infos);
    if !heights.is_empty() {
        m.insert("print_height_errors".into(), serde_json::Value::Object(heights));
    }
    m.insert("tag".into(), "GCodeCheckResult".into());
    engine_events::write_record(&format!("\n[[SLICER_EVENT]] {}\n", serde_json::Value::Object(m)));
}

/// R1037 (gate FILAMENT_MAP_LIMITED_PIN, in print.rs): main.cpp 371-379, the `LimitFilamentMaps` event slicer_cli
/// prints when the export's GCodeProcessorResult carries `limit_filament_maps` (GCode.cpp 2135-2139 runs the check
/// whenever the print has a nozzle grouping), right after the export (before the slice mode's "Slicing finished").
fn cli_emit_filament_map_limited(print: &Print) {
    // R1038 SLICE_WARNINGS_PIN: first of the result diagnostics.
    engine_events::emit_slice_warnings(print);
    // R1047 CLI_TOOLPATH_CONFLICT_EVENT (faithful): main.cpp 324-338, the export's conflict result (GCode.cpp copies
    // Print's into the GCodeProcessorResult) as a `toolpath_conflict` event, after the slice warnings.
    if crate::faithful_gate("CLI_TOOLPATH_CONFLICT_EVENT") {
        if let Some(c) = print.conflict_result.as_ref() {
            let (a, b) = (c.obj_name1.clone(), c.obj_name2.clone());
            let mut m = serde_json::Map::new();
            m.insert("event".into(), "toolpath_conflict".into());
            // nlohmann stores the float as a double.
            m.insert("height".into(), serde_json::Value::from(c.height as f64));
            // A null `_obj1` / `_obj2` is the prime tower (Print.cpp 2814-2818 names it "WipeTower").
            m.insert("involves_wipe_tower".into(), (a == "WipeTower" || b == "WipeTower").into());
            m.insert("layer".into(), c.layer.into());
            // std::to_string(float): "%f" of the promoted double.
            m.insert(
                "message".into(),
                format!("Toolpaths of '{}' and '{}' conflict at height {:.6}", a, b, c.height as f64).into(),
            );
            m.insert("object_a".into(), a.into());
            m.insert("object_b".into(), b.into());
            m.insert("tag".into(), "ToolpathConflict".into());
            engine_events::write_record(&format!("\n[[SLICER_EVENT]] {}\n", serde_json::Value::Object(m)));
        }
    }
    // main.cpp 270-310 `emit_gcode_check_result`, which main.cpp 340 runs before the filament_map_limited event.
    if let Some(check) = print.export_gcode_check() {
        cli_emit_gcode_check(&check);
    }
    // main.cpp 345-357, after the G-code check.
    if let Some((conflict, plate_name)) = print.export_filament_printable() {
        if !conflict.is_empty() {
            let mut m = serde_json::Map::new();
            m.insert("conflict_filament".into(), serde_json::Value::Array(conflict.into_iter().map(serde_json::Value::from).collect()));
            m.insert("event".into(), "filament_unprintable".into());
            m.insert("message".into(), "One or more filaments cannot be printed on their assigned extruder".into());
            m.insert("plate_name".into(), plate_name.into());
            m.insert("tag".into(), "FilamentPrintableResult".into());
            engine_events::write_record(&format!("\n[[SLICER_EVENT]] {}\n", serde_json::Value::Object(m)));
        }
    }
    // main.cpp 364-369, after the G-code check (main.cpp 313-380 `emit_gcode_result_diagnostics`).
    if crate::faithful_gate("TIMELAPSE_WARNING_EVENT") {
        cli_emit_timelapse_warning(print);
    }
    let Some(maps) = print.export_limit_filament_maps() else { return };
    if maps.is_empty() {
        return;
    }
    let mut m = serde_json::Map::new();
    m.insert("event".into(), "filament_map_limited".into());
    m.insert("limit_filament_maps".into(), serde_json::Value::Array(maps.into_iter().map(serde_json::Value::from).collect()));
    m.insert("message".into(), "The engine constrained the filament-to-extruder map".into());
    m.insert("tag".into(), "LimitFilamentMaps".into());
    engine_events::write_record(&format!("\n[[SLICER_EVENT]] {}\n", serde_json::Value::Object(m)));
}

/// main.cpp 4764-4776 (and main.cpp 191-209 `emit_event`): the `ObjectsArranged` event, one JSON object with
/// its keys in order, on its own line of stdout.
fn cli_emit_arranged_event(placed: &[(String, f64, f64)], config: &DynamicPrintConfig) {
    let objects: Vec<serde_json::Value> = placed
        .iter()
        .map(|(name, x, y)| serde_json::json!({"center_x_mm": x, "center_y_mm": y, "object": name}))
        .collect();
    let mut m = serde_json::Map::new();
    m.insert("event".into(), "arranged".into());
    m.insert("message".into(), format!("Placed {} object(s) on the {} bed", placed.len(), cli_bed_size_text(config)).into());
    m.insert("objects".into(), serde_json::Value::Array(objects));
    m.insert("tag".into(), "ObjectsArranged".into());
    engine_events::write_record(&format!("\n[[SLICER_EVENT]] {}\n", serde_json::Value::Object(m)));
}

/// main.cpp 7944-7977, `PlateScope`'s constructor for a plate that holds every instance of the model (the
/// plate of model files): each instance's offset in the scene and on the plate (`local = scene - origin`), and
/// the instance moved to its place on the plate when the origin is not zero. Per object, per instance:
/// `(scene, local)`.
fn cli_plate_scope_enter(
    model: &mut crate::model::Model, origin: (f64, f64),
) -> Vec<Vec<(crate::geometry::geometry::Vec3d, crate::geometry::geometry::Vec3d)>> {
    let mut saved = Vec::with_capacity(model.objects.len());
    for object in model.objects.iter_mut() {
        let mut of_object = Vec::with_capacity(object.instances.len());
        for inst in object.instances.iter_mut() {
            // 7970-7971
            let scene = inst.get_offset();
            let local = crate::geometry::geometry::Vec3d::new(scene.x - origin.0, scene.y - origin.1, scene.z - 0.0);
            // 7975-7976
            if origin.0 != 0.0 || origin.1 != 0.0 {
                inst.set_offset(&local);
            }
            of_object.push((scene, local));
        }
        saved.push(of_object);
    }
    saved
}

/// main.cpp 7979-7994, `~PlateScope`: an instance the scope did not move gets its scene offset back; one that
/// moved inside the scope (the arrangement) gets `scene + (offset - local)`, a sum of doubles that is not
/// always the arranged offset itself (128 + (46.99909 - 128) is one ulp below 46.99909, and
/// `Point::new_scale` then truncates the instance's shift to one scaled unit less, Point.hpp 185,
/// PrintApply.cpp 150); an instance added inside the scope gets the origin added.
fn cli_plate_scope_leave(
    model: &mut crate::model::Model, origin: (f64, f64),
    saved: &[Vec<(crate::geometry::geometry::Vec3d, crate::geometry::geometry::Vec3d)>],
) {
    for (k, object) in model.objects.iter_mut().enumerate() {
        for (i, inst) in object.instances.iter_mut().enumerate() {
            let offset = inst.get_offset();
            match saved.get(k).and_then(|of_object| of_object.get(i)) {
                // 7984-7985: added in the scope
                None => inst.set_offset(&crate::geometry::geometry::Vec3d::new(offset.x + origin.0, offset.y + origin.1, offset.z + 0.0)),
                Some((scene, local)) => {
                    // 7986-7989
                    if offset.x != local.x || offset.y != local.y || offset.z != local.z {
                        inst.set_offset(&crate::geometry::geometry::Vec3d::new(
                            scene.x + (offset.x - local.x),
                            scene.y + (offset.y - local.y),
                            scene.z + (offset.z - local.z),
                        ));
                    } else {
                        inst.set_offset(scene);
                    }
                }
            }
        }
        // 7991
        object.invalidate_bounding_box();
    }
}

/// Where the arrangement puts each model file's instance (xy), in the order of the files (R1032), and each
/// object's entry of the slice mode's result.json (R1034, main.cpp 5174-5186 with 3542-3547
/// `object_world_bbox`).
fn cli_model_files_arranged_offsets(
    inputs: &[std::path::PathBuf], settings: &serde_json::Value, settings_json: &Path, loaded: Option<crate::model::Model>, allow_rotations: bool,
    exports: Option<&dyn run_exports::RunExports>,
) -> Result<(Vec<ArrangedPlace>, Vec<serde_json::Value>, Vec<usize>, CliArrangedTower)> {
    let mut model = cli_model_files_loaded(inputs, settings_json, loaded)?;
    let mut config = crate::g_code::full_print_config_from_settings(settings);
    let tower_as_loaded = CliArrangedTower::of(&config);
    // R1055 (gate CLI_ONE_MODEL_FILE_NOT_ARRANGED, faithful): main.cpp 11205-11209 and 11339, the slice mode
    // arranges model files only when more than one printable instance was loaded
    // (`auto_arrange_model_files`). One keeps the desktop's placement on load (11028-11036, the bed centre): no
    // PlateScope, no arrangement, no `arranged` event. With `=0` one file is arranged as several are.
    let model_file_instances = model.objects.iter().flat_map(|o| o.instances.iter()).filter(|i| i.printable).count();
    let auto_arrange_model_files =
        model_file_instances > 1 || !crate::faithful_gate("CLI_ONE_MODEL_FILE_NOT_ARRANGED");
    if auto_arrange_model_files {
        // R1053 (gate PLATE_SCOPE_ARRANGED_OFFSETS): main.cpp 11339-11345 arranges inside a `PlateScope` of the
        // plate (origin (0, 0) for the plate of model files).
        // The scope's scene offsets are where `desktop_place_on_bed` put the files on load (main.cpp 11028-11036,
        // cli_model_load.cpp 348-373: the first at the bed centre, the others at free cells).
        let plate_scope = crate::faithful_gate("PLATE_SCOPE_ARRANGED_OFFSETS").then(|| {
            cli_model_files_desktop_cells(&mut model, settings);
            cli_plate_scope_enter(&mut model, (0.0, 0.0))
        });
        let placed = match cli_arrange_model_files(&mut model, &mut config, &BedArrangement { allow_rotations, ..Default::default() }) {
            Ok(placed) => placed,
            // R1054 (gate CLI_ARRANGE_FAILED_REFUSAL): main.cpp 4743-4759 and 11339-11343, the plate refused with
            // CLI_OBJECT_ARRANGE_FAILED, the `plate_error` event and the objects that did not land on the bed.
            // R1055 (gate CLI_OBJECT_LARGER_THAN_BED_REFUSAL): main.cpp 4501-4509, an object larger than the bed.
            Err(refusal) if refusal.larger_than_bed.is_some() || crate::faithful_gate("CLI_ARRANGE_FAILED_REFUSAL") => {
                return Err(anyhow::Error::new(refusal));
            }
            Err(_) => anyhow::bail!("Arranging failed: not all objects fit on the plate"),
        };
        // R1033: main.cpp 4764-4776, the `arranged` event with each object's centre (emitted inside the scope).
        cli_emit_arranged_event(&placed, &config);
        if let Some(scope) = plate_scope {
            cli_plate_scope_leave(&mut model, (0.0, 0.0), &scope);
        }
    } else {
        cli_model_files_desktop_cells(&mut model, settings);
    }
    if let Some(exports) = exports {
        let tower = CliArrangedTower::of(&config);
        exports.model_arranged(&model, (tower != tower_as_loaded).then_some((&tower.x[..], &tower.y[..])))?;
    }
    // src/cli_slice_plate.cpp:638-650 `check_slice_plate_objects`: the parts against the edge of the bed, which the arrangement
    // does not keep on a round one. Gate MODEL_FILES_BED_CHECK (`=0`: they are not checked).
    if crate::faithful_gate("MODEL_FILES_BED_CHECK") {
        let run = BedArrangement { rotate_flag_ok: cli_bed_fit::rotate_flag_eligible(&model, false), ..Default::default() };
        cli_plate_arrange::check_objects_inside_bed(&mut model, &config, &run)?;
    }
    cli_run_steps::check_triangle_limit(&model, 1)?;
    let offsets = model
        .objects
        .iter()
        .map(|o| {
            let instance = &o.instances[0];
            let offset = instance.get_offset();
            let turned = instance.get_rotation() != crate::geometry::geometry::Vec3d::zeros();
            ArrangedPlace { offset: (offset.x, offset.y), turned: turned.then(|| *instance.get_transformation()), print_volume_state: instance.print_volume_state }
        })
        .collect();
    let file_count = model.objects.len();
    // R1035 (gate CLI_MODEL_LOAD_PIN): the ids the port's counter gave, as the pin's (cli_model_files_model);
    // `=0`, the formulas fitted to the pin.
    let pin_ids = counts_ids_of_model_files();
    let label_ids: Vec<usize> = model
        .objects
        .iter()
        .enumerate()
        .map(|(k, o)| cli_model_files_label_of(o, file_count, k))
        .collect();
    let objects = model_files_result_objects(&model, pin_ids);
    // main.cpp 4630-4636: the tower position the arrangement clamped is the plate's from here on (the slice reads
    // it from the same config).
    // The doubles themselves (cli_arrange_floats reads them back through their 6-digit text).
    // A tower it left alone stays where the settings have it, which the engine's own default may have replaced.
    let tower = CliArrangedTower::of(&config);
    let tower = if tower == tower_as_loaded { CliArrangedTower::default() } else { tower };
    Ok((offsets, objects, label_ids, tower))
}

/// main.cpp 5174-5186 with 3542-3547 `object_world_bbox`: result.json's entry of every object of model files.
fn model_files_result_objects(model: &crate::model::Model, pin_ids: bool) -> Vec<serde_json::Value> {
    let file_count = model.objects.len();
    model
        .objects
        .iter()
        .enumerate()
        .map(|(k, object)| {
            let mut bb = crate::bounding_box::BoundingBoxf3::default();
            for i in 0..object.instances.len() {
                bb.merge_bb(&object.instance_bounding_box(i, false));
            }
            let size = bb.size();
            serde_json::json!({
                "id": if pin_ids { object.id().id } else { cli_model_files_object_id(file_count, k) },
                "name": object.name,
                "triangle_count": object.facets_count(),
                "bbox": {"x": bb.min.x, "y": bb.min.y, "z": bb.min.z, "width": size.x, "depth": size.y, "height": size.z},
            })
        })
        .collect()
}

/// R1040: `wipe_tower_x` / `wipe_tower_y` (one value per plate) as `cli_arrange_model_files` leaves them in its
/// config: clamped into the plate when the tower would reach past it (main.cpp 4621-4636).
#[derive(Default, Clone, Debug, PartialEq)]
struct CliArrangedTower {
    x: Vec<f64>,
    y: Vec<f64>,
}

impl CliArrangedTower {
    fn of(config: &DynamicPrintConfig) -> Self {
        use crate::config::ConfigOptionResolver;
        let floats_of = |key: &str| -> Vec<f64> {
            let floats = config.option(key).and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionFloats>());
            floats.map(|o| o.values.clone()).unwrap_or_default()
        };
        Self { x: floats_of("wipe_tower_x"), y: floats_of("wipe_tower_y") }
    }

    /// R1040 gate CLI_ARRANGE_TOWER_POSITION (faithful): main.cpp slices with the config the arrangement wrote the
    /// clamped tower position into (4630-4636, then the plate's Print::apply), so the live PrintConfig, the
    /// settings the export prints in its config block and the raw settings take it; `=0`, the settings file's
    /// position. It needs CLI_ARRANGE_FRONT_END_CONFIG: with the widened settings the tower item clamps plates
    /// slicer_cli counts as one filament (two cubes with sparse_infill_filament 2 and one filament_diameter).
    fn apply(&self, print_config: &mut PrintConfig, raw_settings: &mut Option<serde_json::Value>, config_block: &mut Option<serde_json::Value>) {
        if !crate::faithful_gate("CLI_ARRANGE_TOWER_POSITION") {
            return;
        }
        use crate::config::ConfigOptionVectorBase;
        if let Some(&x) = self.x.first() {
            print_config.wipe_tower_x = x;
        }
        if let Some(&y) = self.y.first() {
            print_config.wipe_tower_y = y;
        }
        // The raw settings stand for the config the slice reads (Print::full_print_config_from_raw_settings): the
        // doubles in full; the config block prints them as ConfigOptionFloats::serialize does.
        for (target, full) in [(raw_settings, true), (config_block, false)] {
            let Some(serde_json::Value::Object(map)) = target.as_mut() else { continue };
            for (key, values) in [("wipe_tower_x", &self.x), ("wipe_tower_y", &self.y)] {
                if values.is_empty() || !map.contains_key(key) {
                    continue;
                }
                let items: Vec<String> = if full {
                    values.iter().map(|v| format!("{v}")).collect()
                } else {
                    let mut opt = crate::config::ConfigOptionFloats::new();
                    opt.values = values.clone();
                    opt.vserialize().unwrap_or_default()
                };
                let value = match map.get(key) {
                    Some(serde_json::Value::String(_)) => serde_json::Value::String(items.join(",")),
                    _ => serde_json::Value::Array(items.into_iter().map(serde_json::Value::String).collect()),
                };
                map.insert(key.to_owned(), value);
            }
        }
    }
}

/// R1034: the ObjectBase id of model file `k`'s ModelObject (`ModelObject::id()`, result.json's object id).
///
/// FIDELITY-NOTE (open item): a formula fitted to the pin, not the pin's counter. slicer_cli's ids come from
/// `ObjectBase::s_last_id` (ObjectID.cpp 5, `++s_last_id` in every Model / ModelObject / ModelVolume /
/// ModelInstance / ModelConfig / facet-set constructor and copy), in the order its run creates them: its own
/// objects before the load, then per file cli_model_load.cpp's `Model::read_from_file` into a temporary Model and
/// the copy of each object into the run's Model (`Model::add_object(const ModelObject&)`). The port has the same
/// counter (object_id.rs `generate_new_id`), but its load (stl.rs `load_stl` straight into the Model) gives 10 ids
/// per file where the pin's gives 25 (a fresh process: objects 3, 13, 23 against the pin's 18, 43, 68), and the
/// port's process creates other ObjectBase objects before it. The formula assumes: every model file is an STL that
/// loads as ONE object with ONE volume, the pin allocates exactly 25 ids per such file, the first file's object is
/// the run's 18th id, and nothing else is created between the files. It is wrong for an OBJ / 3MF / STEP model
/// file, an STL the loader splits into several objects or volumes, and any flag that creates objects before or
/// between the loads (an assemble list, `--load-settings` with a model of its own); measured right on 1, 2, 3, 4,
/// 6 and 8 Cube_25.6 (18; 18, 43; 18, 43, 68; ...).
fn cli_model_files_object_id(_n: usize, k: usize) -> usize {
    let (first, per_file) = crate::engine::engine().ids_of_a_model_file();
    first + per_file * k
}

/// Whether the run maps its filaments to nozzles as slicer_cli does (gate EXPLICIT_NOZZLE_MAPPING).
fn maps_nozzles_explicitly() -> bool {
    crate::engine::engine().front_end_maps_filaments_to_nozzles() && crate::faithful_gate("EXPLICIT_NOZZLE_MAPPING")
}

/// What the exports of a run of model files read ([`project::loaded_run`] is that of a project): one plate that holds every
/// instance, with the settings before a plate's own steps. The project keeps the custom G-code as the settings file has it
/// (src/cli_slice_export.cpp:189-194).
fn loaded_run_of_model_files<'a>(model: &'a crate::model::Model, settings: &serde_json::Value) -> Result<run_exports::LoadedRun<'a>> {
    Ok(run_exports::LoadedRun {
        model,
        plates: &[],
        presets: &[],
        project: project::exported_settings(settings, true),
        members: vec![None],
        planned: false,
        origins: vec![(0., 0.)],
        files: None,
        printer_changed: false,
        loaded_like_desktop: false,
        objects_arranged: false,
        to_be_arranged: true,
    })
}

/// The settings of a run without a project, as its settings file and the front end's own defaults make them.
struct SettingsWithoutProject {
    value: serde_json::Value,
    /// The file states a nozzle for each filament.
    nozzle_map: bool,
    /// The parent the file names, where the run laid the file over its values.
    parent: Option<String>,
    /// The flags, where putting the settings files together changed them.
    merged_flags: Option<std::collections::BTreeMap<String, String>>,
    /// Those that changed ([`BaseSettings::flags_changed`]).
    flags_changed: std::collections::BTreeMap<String, Option<String>>,
}

/// The settings of a run of model files or of `--load-assemble-list` before its flags: those of the command line's presets and
/// files, or of `settings_json` alone. `report`: what the reading found is said; `model` holds the run's objects, in which
/// `--replace-filament` changed `replaced` places; `of_printer` chooses the printer's settings by its nozzle.
fn settings_without_project(
    settings_json: &Path, job: &CliJobSettings<'_>, report: bool, model: Option<&crate::model::Model>, replaced: &[i32],
    of_printer: impl FnOnce(&mut serde_json::Value) -> Result<()>,
) -> Result<SettingsWithoutProject> {
    let json_config_pin = crate::faithful_gate("CLI_JSON_CONFIG_PIN");
    let of_model = |settings: &dyn Fn(&crate::model::Model) -> Result<BaseSettings>| match model {
        Some(model) => settings(model),
        None => settings(&crate::object_id::with_ids_given_back(crate::model::Model::new)),
    };
    let base = job.base_settings.map(|settings| of_model(settings)).transpose()?;
    // The flags as the merge of the settings files left them.
    let merged_flags = base.as_ref().and_then(|base| cli_load_slice_inputs::merged_flags(job.overrides, &base.flags_changed));
    // Load BambuStudio project_settings.config JSON.
    info!("Loading BambuStudio settings from {:?}", settings_json);
    // CLI_JSON_CONFIG_PIN (faithful): the file as cli_json_config.cpp reads it, and the records of the model files and
    // of the settings file in every run, not in the slice mode alone. `=0`: the file's values as they stand.
    let mut settings_value: serde_json::Value = if let Some(base) = &base {
        base.settings()?
    } else if json_config_pin {
        match settings_file::read_json_config(settings_json, report) {
            Some(file) => settings_file::load_json_config(settings_json, file, report),
            None => serde_json::Value::Object(Default::default()),
        }
    } else {
        let settings_str = fs::read_to_string(settings_json)
            .with_context(|| format!("Failed to read settings: {:?}", settings_json))?;
        serde_json::from_str(&settings_str)
            .with_context(|| format!("Failed to parse settings JSON: {:?}", settings_json))?
    };
    // R1036 CONFIG_STRINGS_LIST_SPLIT (faithful): the strings lists as slicer_cli's load_json_config reads them.
    if base.is_none() && crate::faithful_gate("CONFIG_STRINGS_LIST_SPLIT") {
        split_strings_lists_as_load_json_config(&mut settings_value);
    }
    if base.is_none() && crate::engine::engine().config_base_converts_fan_settings() && crate::faithful_gate("CONFIG_LOAD_FROM_JSON_FAN_FALLBACK") {
        apply_load_from_json_fan_fallbacks(&mut settings_value);
    }
    // R1027 (gate CLI_SET_DEFAULT_CONFIG_KEYS): slicer_cli lays the settings file over
    // set_default_config (main.cpp 8307, 1111-1376), so the keys it adds stand where the file
    // has none.
    if crate::engine::engine().front_end_sets_filament_defaults() && crate::faithful_gate("CLI_SET_DEFAULT_CONFIG_KEYS") {
        if let Some(map) = settings_value.as_object_mut() {
            set_default_config_keys(&DynamicPrintConfig::full_print_config(), map);
        }
    }
    if crate::faithful_gate("EXPORT_EXTRUSION_MODE") {
        if let Some(value) = settings_value.get(EXTRUSION_MODE).filter(|_| base.is_none()) {
            let relative = external_extrusion_mode(settings_json, value).unwrap_or(true);
            settings_value[EXTRUSION_MODE] = u8::from(relative).to_string().into();
        }
    }
    of_printer(&mut settings_value)?;
    let (nozzle_map, file_states_plate) = match &base {
        Some(base) => (maps_nozzles_explicitly() && base.nozzle_map_supplied, base.plate_chosen),
        None => (maps_nozzles_explicitly() && read_external_nozzle_map(&mut settings_value), settings_value.get("curr_bed_type").is_some()),
    };
    let parent = job.apply_file_parent(Some(settings_json).filter(|_| base.is_none()), &mut settings_value)?;
    if json_config_pin && parent.is_none() && base.is_none() {
        // cli_named_presets.cpp:104-107: the name comes into the settings with the parent's values, and not without them.
        if let Some(map) = settings_value.as_object_mut() {
            map.remove("inherits");
        }
    }
    if !replaced.is_empty() {
        replace_filament::replace_in_settings(job.replace_filaments, replaced, &mut settings_value, true)?;
    }
    apply_printer_default_plate(job, file_states_plate, &mut settings_value);
    let flags_changed = base.map(|base| base.flags_changed).unwrap_or_default();
    Ok(SettingsWithoutProject { value: settings_value, nozzle_map, parent, merged_flags, flags_changed })
}

/// [`slice_stl_print`] for one or (with `arrange`, R1032, gate CLI_SEVERAL_MODEL_FILES, faithful from R1033) several model files.
fn slice_stl_print_files(
    inputs: &[std::path::PathBuf], arrange: bool, settings_json: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool,
) -> Result<(Print, f64, Vec<serde_json::Value>, Option<crate::print::faithful::Print>)> {
    let input: &Path = inputs.first().context("no model file")?;
    let CliJobSettings { overrides, nozzle, no_check, .. } = job;
    // cli_slice_run.cpp:223, 278 and 494: model files are loaded for the whole run, so that the plate of their steps is 0
    // with `--slice`; without it that of `--plate`.
    let plate_id = if arrange { 0 } else { job.plate_id };
    info!("Slicing (in-process): {:?}", input);

    // Load mesh — only STL is wired for the library entrypoint.
    let is_3mf = input
        .extension()
        .map_or(false, |e| e.eq_ignore_ascii_case("3mf"));
    if is_3mf && job.run_steps.is_none() {
        anyhow::bail!(
            "3MF input is not supported by the in-process Rust engine entrypoint \
             (use the slicer-cli binary's 3mf path); got {:?}",
            input
        );
    }

    let json_config_pin = crate::faithful_gate("CLI_JSON_CONFIG_PIN");
    // The files as the command line loads them, with what it says about them.
    // With the run's steps the Model is the run's one, and the steps place its objects.
    let mut run_model = job.run_steps.map(|steps| steps.load_geometry_files(inputs)).transpose()?;
    let mut loaded_model = if json_config_pin && run_model.is_none() { Some(cli_model_files_model(inputs, job.load_filament_ids)?) } else { None };
    // src/cli_load_slice_inputs.cpp:1364-1379: the model's filaments are replaced before those it uses are counted.
    let replaced_places: Vec<i32> = match run_model.as_mut().or(loaded_model.as_mut()) {
        Some(model) => job.replace_filaments.iter().map(|&(from, to)| replace_filament::replace_filament_on_model(model, from, to)).collect(),
        None => Vec::new(),
    };
    let object_filaments = object_filaments::ObjectFilaments::of(loaded_model.as_ref());
    cli_run_steps::pipe_before_plates(false);

    info!("Loading STL...");
    let mut mesh = TriangleMesh::new();
    let mut more_meshes = Vec::new();
    if run_model.is_none() {
        mesh = load_stl(input).with_context(|| format!("Failed to load STL: {:?}", input))?;
        for other in &inputs[1..] {
            more_meshes.push(load_stl(other).with_context(|| format!("Failed to load STL: {:?}", other))?);
        }
    }
    info!("Loaded {} triangles", mesh.triangle_count());

    // main.cpp:9438-9593: the check of the settings' values before anything slices (FRONT_END_CONFIG_VALIDATE_PIN).
    let map_gate = maps_nozzles_explicitly();
    let SettingsWithoutProject { value: mut settings_value, nozzle_map: supplied, parent, merged_flags, .. } =
        settings_without_project(settings_json, &job, true, run_model.as_ref().or(loaded_model.as_ref()), &replaced_places, |value| {
            nozzle.map_or(Ok(()), |_| resolve_project_printer(input, Some(settings_json), None, value, None).map(|_| ()))
        })?;
    let merged_overrides = merged_flags
        .as_ref()
        .zip(overrides)
        .map(|(values, given)| SliceOverrides { values, fill_density: given.fill_density, report_rejections: given.report_rejections });
    let overrides = merged_overrides.as_ref().or(overrides);
    let mut config = checked_job_config(&mut settings_value, overrides, nozzle)?;
    // src/cli_load_slice_inputs.cpp:1449-1462 reads the setting before the tower of one filament is switched off.
    let tower_stated = crate::config::ConfigOptionResolver::option(&config, "enable_prime_tower").and_then(|o| o.get_bool().ok()).unwrap_or(false);
    let arrange_forced = job.run_steps.is_some_and(|steps| steps.switches().arrange_forced);
    if !arrange_forced && !overrides.is_some_and(|o| o.values.contains_key("wipe_tower_x") || o.values.contains_key("wipe_tower_y")) {
        crate::object_id::with_ids_given_back(|| put_tower_of_model_files_inside_plate(&mut settings_value, &mesh, inputs, tower_stated, run_model.as_ref()))?;
    }
    if crate::faithful_gate("CLI_SETTINGS_NOZZLE_STATS") {
        settle_extruder_nozzle_stats(&mut config, &mut settings_value, false, overrides)?;
        cli_nozzle_options::lay_slot_flags_again(overrides, &mut config, &mut settings_value)?;
    }
    if nozzle.is_none() {
        apply_installed_nozzle_diameters(&mut config, &mut settings_value)?;
    }
    if job.downward_printers.is_some() {
        return Err(cli_check_downward::no_plates());
    }
    // `run_settings.base` (src/cli_load_slice_inputs.cpp:1476), for the exports.
    let mut settings_of_run = job.exports.map(|_| settings_value.clone());
    let cli_filament_map::FilamentMapFlagStep { flag: map_flag, maps: mut plate_maps, .. } =
        cli_filament_map::apply_filament_map_flag(overrides, &mut config, &mut settings_value, !job.every_plate, plate_id)?;
    if let Some(settings) = &mut settings_of_run {
        plate_maps.state_in_value(settings);
    }
    if map_gate {
        let given = map_flag != cli_filament_map::FilamentMapFlag::NotGiven;
        if map_flag == cli_filament_map::FilamentMapFlag::Applied {
            plate_filament_map::mirror_filament_map(&mut config);
        }
        if supplied || given {
            let count = crate::g_code::front_end_project_filament_count(&config);
            crate::g_code::front_end_align_per_filament_maps(&mut config, count);
        }
        let settled = map_flag == cli_filament_map::FilamentMapFlag::Applied || given && !plate_filament_map::is_manual(&config);
        let derived = plate_filament_map::finish_nozzle_mapping(&mut config, supplied, settled, verbose)?;
        if derived {
            use crate::config::ConfigBase;
            plate_maps.filament_map = crate::gcode::wipe_tower::cfg_ints(&config, "filament_map");
            plate_maps.mode = config.opt_serialize("filament_map_mode")?;
        }
        if derived || given {
            plate_filament_map::publish_maps(&config, &mut settings_value)?;
        }
    }
    // The run's model, or the model file as one part, for what reads the filaments of the objects.
    let one_part = (run_model.is_none() && loaded_model.is_none()).then(|| crate::object_id::with_ids_given_back(|| model_of_part(&mesh)));
    if map_flag != cli_filament_map::FilamentMapFlag::NotGiven {
        let model = run_model.as_ref().or(loaded_model.as_ref()).or(one_part.as_ref()).expect("one of the three");
        plate_filament_map::check_plate_extruders(&config, model, 0)?;
    }
    apply_belt_tilt(&mut settings_value, &config);
    if crate::faithful_gate("PRINT_APPLY_SCARF_SEAM") && profile_can_enable_scarf(&config) {
        let config = normalized_model_config(config)?;
        match &run_model {
            Some(model) => apply_model_scarf_flag(&mut settings_value, &config, model),
            None => apply_model_scarf_flag(&mut settings_value, &config, &crate::object_id::with_ids_given_back(|| model_of_part(&mesh))),
        }
    }
    if crate::engine::engine().front_end_disables_unused_prime_tower() && crate::faithful_gate("CLI_PRIME_TOWER_WITHOUT_MULTI_MATERIAL") {
        disable_prime_tower_without_multi_material(&mut settings_value, overrides);
    }
    if crate::faithful_gate("SINGLE_NOZZLE_PUBLISHED_NOZZLE_MAP") {
        publish_single_nozzle_map(&mut settings_value);
    }
    // R1036 (faithful PRINT_APPLY_SINGLE_DIAMETER_MAP_CLEAR): Print::apply's normalize_fdm_1 on its copy of the config.
    let map_before_print_apply = if crate::faithful_gate("PRINT_APPLY_SINGLE_DIAMETER_MAP_CLEAR") {
        clear_single_diameter_map_as_print_apply(&mut settings_value)
    } else {
        None
    };
    // src/cli_plate_print.cpp:1468: the plate's own step, after the run's settings are loaded and the model files arranged. After
    // the run's steps, when it has any.
    let mut aliased = None;
    if job.run_steps.is_none() {
        aliased = legacy_gcode.rewrite(&mut settings_value);
        if !arrange {
            legacy_gcode.report(aliased.take());
        }
    }
    if let (Some(exports), Some(model), Some(of_run)) = (job.exports, &loaded_model, &settings_of_run) {
        let run = loaded_run_of_model_files(model, of_run)?;
        exports.run_loaded(run_exports::LoadedRun { to_be_arranged: arrange, ..run })?;
    }
    // src/cli_slice_plate.cpp:783-821: the run's steps, and the plate's objects against the bed.
    let mut run_tower = None;
    let mut settings_summary = None;
    if let (Some(steps), Some(model)) = (job.run_steps, run_model.as_mut()) {
        let plate = run_steps::RunPlate {
            geometry_input: true,
            geometry_only_3mf: is_3mf,
            slice_mode: arrange && !job.exports.is_some_and(|exports| exports.actions_only()),
            slice_plate: job.slice_plate,
            plate_id: if arrange { 1 } else { job.plate_id },
            plate_count: 1,
            ..Default::default()
        };
        let prepared = run_steps::prepare(steps, job.exports, model, &mut settings_value, &plate, None)?;
        if let (Some(exports), Some(of_run)) = (job.exports, &mut settings_of_run) {
            // src/cli_slice_plate.cpp:584-592
            prepared.write_project_settings(of_run);
            exports.run_loaded(run_exports::LoadedRun { objects_arranged: steps.objects_arranged(), to_be_arranged: false, ..loaded_run_of_model_files(model, of_run)? })?;
        }
        run_tower = prepared.tower;
        run_steps::finish_model_files(steps, job.exports, model, &settings_value, &plate, job.allow_rotations)?;
        cli_run_steps::pipe_before_plates(true);
        cli_run_steps::check_triangle_limit(model, plate.plate_id.max(1))?;
        legacy_gcode.apply(&mut settings_value);
        if run_steps::calibration_makes_geometry(job.run_steps) {
            settings_summary = Some(run_steps::apply_calibration_geometry(steps, job.exports, model, &mut settings_value, (0., 0.))?);
        }
    }
    // `--plate N` of model files is a place in the lists that have one entry per plate.
    let plate_index = if arrange || job.run_steps.is_none() { 0 } else { usize::try_from(job.plate_id - 1).unwrap_or(0) };
    let config_block_settings_json = config_block_settings_before_patch(&settings_value);
    // R1040 CLI_ARRANGE_FRONT_END_CONFIG (faithful): main.cpp arranges the model files (arrange_on_bed, 11341) with
    // the front end's config before align_per_filament_config_vectors (11596) and Print::apply widen the
    // per-filament vectors, so GlobalFeatureFilaments::from_full_config (Model.cpp 3399-3413) counts the
    // filaments the settings file's filament_diameter lists; `=0` arranges with the widened settings.
    let arrange_settings = crate::faithful_gate("CLI_ARRANGE_FRONT_END_CONFIG").then(|| settings_value.clone());
    // Only for an engine whose own steps read it, and a run that may print a tower.
    let tower_on = settings_value.get("enable_prime_tower").and_then(|v| v.as_str()) != Some("0");
    let placed_model = (run_model.is_none() && inputs.len() == 1 && tower_on && crate::engine::engine().config_before_print_apply().is_some()).then(|| {
        crate::object_id::with_ids_given_back(|| object_filaments.given(live_model_from_desktop_placement(&desktop_place_stl(&mesh, &settings_value), &settings_value, "")))
    });
    // The filaments of the plate are those its objects print with (gate MODEL_FILES_OBJECT_FILAMENTS; `=0`: one plain object's).
    let plate_model = loaded_model.as_ref().filter(|_| crate::engine::engine().config_before_print_apply().is_some() && crate::faithful_gate("MODEL_FILES_OBJECT_FILAMENTS"));
    let (print_variant_index, ori_full_print_config, machine_rows, fitted_tower) = settings_before_print_apply(
        &mut settings_value,
        &crate::engine::FrontEndJob {
            model: run_model.as_ref().or(plate_model),
            placed_model: run_model.as_ref().filter(|_| tower_on).or(placed_model.as_ref()),
            plate_prints_by_object: None,
            objects: run_model.as_ref().map_or(inputs.len(), |model| model.objects.len()),
            // src/cli_plate_print.cpp:296: a `.3mf` that holds only geometry is not a model file here. TOWER_OF_GEOMETRY_3MF (faithful).
            model_file: !(is_3mf && crate::faithful_gate("TOWER_OF_GEOMETRY_3MF")),
            tower_given: overrides.is_some_and(|o| o.values.contains_key("wipe_tower_x") || o.values.contains_key("wipe_tower_y")),
            arranged: job.run_steps.is_some_and(|steps| steps.switches().arrange_given),
            // src/cli_plate_print.cpp:298-301: `--plate N` of a model file is a place in the lists of the towers.
            plate_index,
            plate_id: 0,
            filament_volume_type_given: overrides.is_some_and(|o| o.values.contains_key("filament_volume_type")),
        },
    )?;
    let mut tower_moved = fitted_tower.and_then(|tower| tower.moved);
    if let Some(moved) = tower_moved.take_if(|_| !arrange || run_model.is_some()) {
        engine_events::emit_event(&moved);
    }
    let mut raw_settings_json = Some(settings_value.clone());
    let mut config_block_settings_json = config_block_settings_json;
    let (mut print_config, object_config, region_config) = load_bambustudio_settings(&settings_value)?;
    // R1023 (gate LIVE_BRIM_PIN, wired with the desktop placement only): the pin keeps an
    // auto_brim's width (`apply_brim_logic` zeroes it for the live brim): the object has a brim
    // (PrintObject::has_brim, Print.cpp 752-755) whose width Brim.cpp works out.
    if crate::faithful_gate("LIVE_BRIM_PIN") && crate::faithful_gate("STL_DESKTOP_PLACE")
        && settings_value.get("brim_type").and_then(|v| v.as_str()).unwrap_or("auto_brim") == "auto_brim"
    {
        if let Some(width) = settings_value.get("brim_width").and_then(|v| v.as_str()).and_then(|w| w.parse::<f64>().ok()) {
            print_config.brim_width = width;
        }
    }

    // R809 STL_DESKTOP_PLACE (faithful ON; `=0` restores the as-is frame of the
    // pre-R809 driver): `slicer_cli` places a model file on the plate the way
    // the desktop does on load (cli_model_load.cpp `desktop_place_on_bed`).
    let frame_origin_legacy = (0.0, 0.0);
    let file_name_of = |path: &Path| path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    // R1032 (several model files): each file at the arrangement's placement.
    let mut more_places: Vec<(DesktopPlacement, String)> = Vec::new();
    let mut result_objects: Vec<serde_json::Value> = Vec::new();
    let mut label_ids: Vec<usize> = Vec::new();
    let mut desktop_place = if let Some(model) = &run_model {
        if let Some(tower) = run_tower {
            tower.apply(&mut print_config, &mut raw_settings_json, &mut config_block_settings_json);
        }
        if arrange {
            result_objects = model_files_result_objects(model, counts_ids_of_model_files());
        }
        cli_run_steps::check_strict(no_check)?;
        None
    } else if crate::faithful_gate("STL_DESKTOP_PLACE") {
        if let Some(model) = loaded_model.as_ref().filter(|_| !arrange) {
            cli_run_steps::check_triangle_limit(model, 1)?;
            cli_run_steps::check_strict(no_check)?;
            if let Some(exports) = job.exports.filter(|exports| exports.keeps_model()) {
                crate::object_id::with_ids_given_back(|| {
                    let mut placed = model.clone_with_backup_ids();
                    cli_model_files_desktop_cells(&mut placed, &settings_value);
                    exports.model_placed(&placed);
                });
            }
        }
        if arrange {
            let (offsets, objects, labels, tower) =
                cli_model_files_arranged_offsets(inputs, arrange_settings.as_ref().unwrap_or(&settings_value), settings_json, loaded_model, job.allow_rotations, job.exports)?;
            cli_run_steps::check_strict(no_check)?;
            tower.apply(&mut print_config, &mut raw_settings_json, &mut config_block_settings_json);
            legacy_gcode.report(aliased.take());
            if let Some(moved) = tower_moved.take() {
                engine_events::emit_event(&moved);
            }
            result_objects = objects;
            label_ids = labels;
            for (k, other) in more_meshes.iter().enumerate() {
                more_places.push((offsets[k + 1].place(other), file_name_of(&inputs[k + 1])));
            }
            Some(offsets[0].place(&mesh))
        } else if inputs.len() > 1 && crate::faithful_gate("CLI_SEVERAL_MODEL_FILES_OUTPUT") {
            // R1050 CLI_SEVERAL_MODEL_FILES_OUTPUT: several model files to `-o`, placed as on load, not arranged.
            let (offsets, labels) = cli_model_files_desktop_offsets(inputs, &settings_value, settings_json, loaded_model)?;
            label_ids = labels;
            for (k, other) in more_meshes.iter().enumerate() {
                more_places.push((desktop_place_stl_at(other, offsets[k + 1]), file_name_of(&inputs[k + 1])));
            }
            Some(desktop_place_stl_at(&mesh, offsets[0]))
        } else {
            Some(desktop_place_stl(&mesh, &settings_value))
        }
    } else {
        if arrange {
            anyhow::bail!("several model files need STL_DESKTOP_PLACE");
        }
        None
    };
    let ids_of_load = crate::object_id::last_id();
    if let Some(place) = &desktop_place {
        info!(
            "Placed on the plate: instance shift ({}, {}) scaled, z {:.6}",
            place.shift.0, place.shift.1, place.trafo16[11]
        );
        mesh = place.placed_mesh.clone();
    } else if run_model.is_none() {
    // Match the C++ `slicer_cli` (the parity reference): it slices a bare STL
    // AS-IS in XY — it does NOT bed-center it (that's a GUI-only behavior). The
    // earlier XY auto-centering shifted every body coordinate by ~bed_center,
    // which is invisible to material/move-count metrics but breaks byte-parity
    // of the G-code coordinates. So apply NO XY translate; only drop the model
    // onto the bed surface (Z=0), which the CLI also does (no-op when the STL
    // already sits at Z>=0).
    {
        let bbox = mesh.bounding_box();
        let dz = -bbox.min.z;
        if dz != 0.0 {
            mesh.translate(Point3F { x: 0.0, y: 0.0, z: dz });
            info!("Placed model on bed surface: dz={:.3} (no XY centering, matching C++ slicer_cli)", dz);
        }
    }

    // C++ BambuStudio slices the mesh AFTER a center-store-then-instance-place round trip:
    // the ModelVolume mesh is stored centered on its bounding box (PrintObject volume), and the
    // instance/object trafo translates it back at slice time (PrintObjectSlice.cpp:60,
    // `params2.trafo = params2.trafo * volume.get_matrix()`, applied per-vertex). In exact math
    // that round trip is identity, but in f32 it QUANTIZES: f32 is coarser away from the origin,
    // so a vertex at f32(0.3) becomes f32(f32(0.3 - center_z) + center_z) = 0.299999237 once
    // center_z is large (Benchy center_z = 24 -> ~21 ULPs lost). rust slices the mesh in its raw
    // STL frame and SKIPS this round trip, so geometry that sits at exactly f32(layer-midpoint)
    // stays bit-coincident with the slice plane. The Benchy cabin floor is a flat plate at exactly
    // f32(0.3) == slice_z(li=1); coincident slicing hits the degenerate on-plane facet case and
    // emits ~8 spurious interior hole-loops -> the bottom-bridge/internal-solid cascade (R63-R65).
    // Replicate C++'s round trip so the floor lands 7.75e-7 below the plane exactly as C++
    // slices it. Must be done in f32 (our mesh is f64; an f64 round trip is a no-op).
    // R87 FRAME_UNIFY: the Z+24 round-trip is reproduced by C++'s params2.trafo
    // applied in the unified slice transform (the shim), so the separate mesh-bake
    // must be SKIPPED to avoid double-counting. R65 floor survives via the trafo.
    if !crate::faithful_gate("FRAME_UNIFY") {
        mesh.quantize_f32_center_roundtrip();
    }

    // FRAME_PAIR: subtract the slice center_offset from the mesh so verts bit-match
    // C++'s centered slice frame (verified exact in f32). The centered slice frame
    // IS C++'s gcode frame (slicer_cli single-instance) — export origin stays 0.
    if std::env::var("FRAME_PAIR").is_ok() {
        let co = mesh.slice_center_xy();
        info!("FRAME_PAIR slice-centered by ({:.4},{:.4})", co.0, co.1);
    }

    }
    let frame_origin = if desktop_place.is_some() || run_model.is_some() { (0.0, 0.0) } else { frame_origin_legacy };

    // Gate TREE_SUPPORT_ORGANIC_PIN (opt-in from R933, faithful from R1024): the Model of the placed object for the
    // support step's faithful Print (print.rs, `assemble_faithful_print`). Off: no Model is built and the live
    // Print's stays empty.
    let tree_pin_model = match &desktop_place {
        _ if run_model.is_some() => None,
        // Only where print.rs's gated support block will run (a tree support type with supports or a raft): with
        // the gate on, Benchy (no supports) ran away in R933 (>10 min, 11 GB) with the Model built; not localized.
        Some(place)
            if crate::faithful_gate("TREE_SUPPORT_ORGANIC_PIN")
                && object_config.support_type == crate::print_config::SupportType::Tree
                && (object_config.enable_support || object_config.enforce_support_layers > 0 || object_config.raft_layers > 0) =>
        {
            let name = input.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
            if more_places.is_empty() {
                Some(object_filaments.given(live_model_from_desktop_placement(place, &settings_value, &name)))
            } else {
                let mut all = vec![(place, name)];
                all.extend(more_places.iter().map(|(p, n)| (p, n.clone())));
                Some(object_filaments.given(live_model_from_desktop_placements(&all, true)))
            }
        }
        _ => None,
    };
    // R1023 (gate LIVE_BRIM_PIN): the Model the pin's brim reads (its volumes, instances, brim ears).
    let live_brim_model = match &desktop_place {
        _ if run_model.is_some() => run_model.clone(),
        Some(place) if crate::faithful_gate("LIVE_BRIM_PIN") => {
            let name = input.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
            if more_places.is_empty() {
                Some(object_filaments.given(live_model_from_desktop_placement_hull(place, &settings_value, &name, false)))
            } else {
                let mut all = vec![(place, name)];
                all.extend(more_places.iter().map(|(p, n)| (p, n.clone())));
                // R1052 SEVERAL_FILES_CLEARANCE_HULLS (faithful): several model files printed by object. The pin's
                // volumes carry their convex hull from the load (Model.hpp:1257-1272, Model.cpp:3531-3535) and
                // `Print::sequential_print_clearance_valid` (Print.cpp 777-1122, called at 1435) reads it through
                // `ModelObject::convex_hull_2d`; without the hulls every instance's hull is empty there and three
                // files placed side by side (`-o`, no arrangement) were sliced where slicer_cli refuses them
                // ("<name> is too close to others, and collisions may be caused."). `=0`: no hulls, as before.
                let by_object = settings_value.get("print_sequence").and_then(|v| v.as_str()) == Some("by object");
                let clearance_hulls = by_object && crate::faithful_gate("SEVERAL_FILES_CLEARANCE_HULLS");
                Some(object_filaments.given(live_model_from_desktop_placements(&all, clearance_hulls)))
            }
        }
        _ => None,
    };
    // MODEL_FILES_GCODE_CLASS: the model files as one plate of a Model, which goes the way a project's plate
    // goes: `Print::apply` on the Model, the slice of its print objects, and after `Print::process` the class `GCode`
    // (project.rs `slice_loaded_plate`). Off: the live objects made of the placed meshes and the export of
    // `Print::export_gcode`. A belt printer slices the turned Model, which the live objects are not made for.
    let on_belt = || crate::engine::engine().belt(&crate::print::full_print_config_from_settings(&settings_value)).is_some();
    let run_instances = run_model.as_ref().map_or(0, |model| model.objects.iter().map(|object| object.instances.len()).sum::<usize>());
    let class_plate = match &desktop_place {
        _ if run_model.is_some() => run_model.take(),
        Some(place) if crate::engine::engine().slices_project_from_model() && (crate::faithful_gate("MODEL_FILES_GCODE_CLASS") || on_belt()) => {
            let mut all = vec![(place, file_name_of(input))];
            all.extend(more_places.iter().map(|(p, n)| (p, n.clone())));
            Some(object_filaments.given(live_model_from_desktop_placements(&all, true)))
        }
        _ => None,
    };
    // Probe TREE_PIN_MODEL_PROBE (diagnostics only, R934): builds the same Model for any placed STL, times it and
    // drops it, to localize the R933 runaway; the Print never sees it, so the output does not change.
    if crate::probe_enabled("TREE_PIN_MODEL_PROBE") {
        if let Some(place) = &desktop_place {
            let t0 = std::time::Instant::now();
            {
                // TriangleMesh.cpp:47-59 (fill_initial_stats) step by step, timed.
                use crate::normal_utils::{indexed_triangle_set, Vec3crd, Vec3f};
                let mut its = indexed_triangle_set::default();
                its.vertices = place.local_mesh.vertices().iter().map(|p| Vec3f::new(p.x as f32, p.y as f32, p.z as f32)).collect();
                its.indices = (0..place.local_mesh.triangle_count())
                    .map(|i| {
                        let t = place.local_mesh.triangle_indices(i);
                        Vec3crd::new(t[0] as i32, t[1] as i32, t[2] as i32)
                    })
                    .collect();
                eprintln!("TREE_PIN_MODEL_PROBE: its {} vertices {} faces at {:.3} s", its.vertices.len(), its.indices.len(), t0.elapsed().as_secs_f64());
                let v = crate::triangle_mesh::its_volume(&its);
                eprintln!("TREE_PIN_MODEL_PROBE: its_volume {} at {:.3} s", v, t0.elapsed().as_secs_f64());
                let its_diag = crate::triangle_set_sampling::indexed_triangle_set { vertices: its.vertices.clone(), indices: its.indices.clone() };
                let mut nb = Vec::new();
                let st = crate::mesh_diagnostics::its_quick_diagnostics(&its_diag, Some(&mut nb));
                eprintln!("TREE_PIN_MODEL_PROBE: its_quick_diagnostics open_edges {} at {:.3} s", st.open_edges, t0.elapsed().as_secs_f64());
            }
            let model = live_model_from_desktop_placement(place, &settings_value, "probe");
            eprintln!("TREE_PIN_MODEL_PROBE: Model of {} triangles built in {:.3} s", place.local_mesh.triangle_count(), t0.elapsed().as_secs_f64());
            drop(model);
        }
    }

    let shrinkage = ShrinkageCompensation::of_print(live_brim_model.as_ref(), raw_settings_json.as_ref());
    if let Some(shrinkage) = &shrinkage {
        desktop_place.iter_mut().chain(more_places.iter_mut().map(|(place, _)| place)).for_each(|place| place.compensate_shrinkage(shrinkage));
    }

    // Create PrintObject — slicing happens internally during Print::process().
    info!("Creating PrintObject...");
    let more_object_config = object_config.clone();
    let class_region_config = class_plate.is_some().then(|| region_config.clone());
    let mut print_object = PrintObject::with_config(mesh, object_config);
    if let Some(place) = desktop_place {
        // The volume-local mesh goes through the exact composed f32 slicing
        // transform (SLICE_VOLUME_TRAFO, R805), as the 3MF path's volumes do.
        place.place_object(&mut print_object);
    }
    if let Some(shrinkage) = &shrinkage {
        print_object.object_layers = shrinkage.object_layers(0);
    }

    // R1030 (gate PLATE_SINGLE_NOZZLE_DIAMETER_REFUSAL): main.cpp 11941-11970, before the plate is validated.
    // The refusal reads slicer_cli's own config, which Print::apply's normalization does not change.
    match &map_before_print_apply {
        Some(map) => {
            let mut front_end = settings_value.clone();
            front_end["filament_diameter_map"] = map.clone();
            check_plate_single_nozzle_diameter(live_brim_model.as_ref(), &front_end)?;
        }
        None => check_plate_single_nozzle_diameter(live_brim_model.as_ref(), &settings_value)?,
    }
    if let Some(check_applied_plate) = crate::engine::engine().check_applied_plate() {
        check_applied_plate(&plate_checks::AppliedPlate {
            loaded: &crate::print::full_print_config_from_settings(arrange_settings.as_ref().unwrap_or(&settings_value)),
            config: &crate::print::full_print_config_from_settings(&settings_value),
            model: live_brim_model.as_ref(),
            plate_id,
            allow_mix_temp: job.allows.mix_temp,
        })?;
    }
    // R1052 SEVERAL_FILES_CLEARANCE_HULLS: several model files printed by object also get slicer_cli's
    // `clearance_violation` event (main.cpp 11997-12033; CLI_CLEARANCE_VIOLATION_EVENT), on the Model whose volumes
    // carry their hulls (above). Without the hulls, and for one file, there is none.
    let several_files = (!more_places.is_empty() || run_instances > 1) && crate::faithful_gate("SEVERAL_FILES_CLEARANCE_HULLS");
    let clearance_event = clearance_violation_event(live_brim_model.as_ref(), raw_settings_json.as_ref(), several_files);
    // Create Print and add object.
    info!("Creating Print...");
    let mut print = Print::new();
    // main.cpp:1456 — print.apply(model, config). Applies the resolved config +
    // default region config; objects are added separately below.
    print.apply(print_config, region_config);
    print.settings_summary = settings_summary;
    print.plate_maps = plate_maps;
    print.set_raw_settings(raw_settings_json);
    print.config_block_settings = config_block_settings_json;
    if let Some(shrinkage) = &shrinkage {
        print.object_shrinkage_compensation = shrinkage.scale;
    }
    print.cli_profile_parent = parent;
    print.cli_fill_density = overrides.and_then(|o| o.fill_density);
    print.cli_bed_temperature = overrides.and_then(|o| o.values.get("bed_temperature")?.parse().ok());
    if let Some(model) = tree_pin_model {
        // After `apply`, which clears the live Print's model (print.rs).
        print.set_model(model);
    }
    // R1023 (gate LIVE_BRIM_PIN): the job's Model for the pin's brim (Print.cpp 2749-2760).
    if let Some(model) = live_brim_model {
        // R1027 (gate LIVE_PRINT_EXTRUDERS): the same Model for the live Print::extruders()
        // (Print.cpp 481-576).
        if crate::faithful_gate("LIVE_PRINT_EXTRUDERS") {
            print.set_extruders_model(model.clone());
        }
        print.set_live_brim_model(model);
    }
    // FRAME_PAIR export origin (= the slice center applied above).
    print.gcode_origin = frame_origin;
    cli_run_steps::pipe_plate(1, 1);
    if arrange && crate::faithful_gate("STATUS_LINES_PIN") {
        // R1035 (gate STATUS_LINES_PIN): the slice mode reports the engine's status lines (main.cpp 11842-11865: `emit_progress(outcome,
        // status.percent, status.text)` for a percent >= 0; the one plate of model files).
        print.set_status_callback(|percent, message| {
            cli_run_steps::pipe(cli_run_steps::PipeSay::Step(percent as i32, message));
            cli_emit_progress(ProgressPlate::ONE, None, percent as i32, message);
        });
    } else if !arrange && (cli_run_steps::switches().progress || cli_run_steps::is_piped()) {
        print.set_status_callback(cli_say_progress_of_output);
    } else {
        print.set_status_callback(|percent, message| {
            info!("Progress: {}% - {}", percent, message);
        });
    }
    print.support_need_callback = Some(plate_report::emit_support_need);
    print.step_warnings.callback = plate_report::says_step_warnings().then_some(plate_report::emit_step_warning);
    // R1033 (several model files): the instances' label ids (`ModelInstance::get_labeled_id`, the ObjectBase id).
    let file_count = 1 + more_places.len();
    if let (Some(mut plate), Some(region_config)) = (class_plate, class_region_config) {
        // src/cli_plate_print.cpp:197, 1458: the plate the engine's classes ask for.
        plate.curr_plate_index = plate_index as i32;
        let labelled = arrange || (file_count > 1 && !label_ids.is_empty());
        for (k, object) in plate.objects.iter_mut().enumerate() {
            for instance in object.instances.iter_mut().filter(|_| job.run_steps.is_none()) {
                // The id the instance has in slicer_cli's run (`ModelInstance::get_labeled_id`).
                instance.loaded_id = label_ids.get(k).copied().filter(|_| labelled).unwrap_or_else(|| cli_model_files_label_id(file_count, k));
                instance.use_loaded_id_for_label = true;
            }
        }
        let settings = print.raw_settings.clone().context("the settings of the model files")?;
        let filaments = print.config().num_filaments();
        // The settings of model files lie over the command line's own defaults (src/cli_load_slice_inputs.cpp:1247
        // `set_default_config`), which state the two bed temperatures (src/cli_filament_config.cpp:281-290); they
        // take the plate's (src/cli_plate_print.cpp:355-376).
        let with_bed_temperatures = |mut config: DynamicPrintConfig| {
            crate::g_code::front_end_set_default_temps(&mut config.base);
            crate::g_code::front_end_state_plate_bed_temperatures(&mut config.base);
            config
        };
        let full = with_bed_temperatures(machine_rows.full_print_config(&settings));
        // The C++ slices the model it loaded: the ones made here of its placed objects take no ids from the print's.
        crate::object_id::give_ids_back_to(ids_of_load);
        // src/cli_plate_print.cpp:1588-1621: what Print::apply throws is reported as the slicing step's.
        let mut applied = process_catching_exception(|| {
            anyhow::Ok(crate::support::tree_support_3d::assemble_faithful_print_with_variants(&plate, &full, &print_variant_index))
        })?;
        if plate_index > 0 {
            applied.base.base.set_plate_index(plate_index as i32);
            print.plate_index = plate_index as i32;
            project::tower_place_of_plate(&applied, &full, plate_index, print.config_mut())?;
        }
        print.ori_full_print_config.clone_from(&ori_full_print_config);
        if let Some(ori) = ori_full_print_config {
            use crate::config::ConfigBase;
            let mut ori = with_bed_temperatures(ori);
            project::state_cli_dynamic_options(&mut ori, print.cli_profile_parent.as_deref(), overrides);
            // What Print::apply settled of the configuration before it kept it (PrintApply.cpp:1305-1453).
            let settled = applied.base.base.m_ori_full_print_config.diff(&full)?;
            ori.apply_only(&applied.base.base.m_ori_full_print_config, &settled, true)?;
            // main.cpp 4630-4636: the arrangement wrote the tower's place into the config that Print::apply then takes.
            ori.apply_only(&full, &["wipe_tower_x".to_owned(), "wipe_tower_y".to_owned()], true)?;
            applied.base.base.m_ori_full_print_config = ori;
        }
        if applied.m_objects.is_empty() {
            // GCode.cpp 2812-2814, 2828-2830.
            return Err(anyhow::Error::new(ExportSlicingError {
                kind: "N6Slic3r12SlicingErrorE",
                message: "No object can be printed. Maybe too small".to_owned(),
            }));
        }
        print.print_variant_index = print_variant_index;
        print.set_live_brim_model(plate.clone());
        print.set_model(plate.clone());
        print.tower_misfit = cli_plate_arrange::prime_tower_misfit(&plate, &full, plate_index, job.run_steps.is_some_and(|steps| steps.switches().enable_timelapse));
        print.set_extruders_model(plate);
        applied.set_BBL_Printer(print.is_bbl_printer());
        run_steps::apply_print_calibration(job.run_steps, &mut applied, &mut print);
        if applied.is_sequential_print() {
            // Print.cpp:1441, in Print::validate: the order of the instances, which is kept on them.
            crate::g_code::gcode_class::number_instances_by_object(&mut applied);
        }
        let told = project::ToldSlicing::default();
        let slice_data = run_exports::SliceData::of_plate(job.exports, 1, &applied);
        let (sliced, thrown) = process_catching_exception(|| {
            project::sliced_objects(&mut applied, print.config(), &more_object_config, &region_config, filaments, &told, slice_data.loaded())
        })?;
        let slicing_lines = told.take();
        print.set_sliced_objects(sliced, if thrown.is_none() { slicing_lines.clone() } else { Vec::new() });
        if let Some(event) = clearance_event.as_deref() {
            engine_events::write_record(event);
        }
        let validation = no_check_layer_height_warning(validate_and_emit_warnings(&print), no_check);
        if !validation.string.is_empty() && !validation.is_warning {
            return Err(validation_refusal(&print, validation));
        }
        if let Some(no_check) = no_check {
            print.no_check = no_check;
        }
        if let Some(error) = thrown {
            print.tell_failed_slicing(slicing_lines);
            return Err(error);
        }
        info!("Running Print::process() pipeline...");
        let started = std::time::Instant::now();
        slice_data.say_loaded();
        process_catching_exception(|| print.process_applied(&mut applied, slice_data.is_loaded())).context("Failed to process print")?;
        plate_report::note_support_coverage_not_checked(&mut print, i32::from(arrange));
        return Ok((print, started.elapsed().as_secs_f64(), result_objects, Some(applied)));
    }
    // R1050 CLI_SEVERAL_MODEL_FILES_OUTPUT: several model files to `-o` take theirs too.
    if arrange || (file_count > 1 && !label_ids.is_empty()) {
        print_object.label_id = label_ids.first().copied().unwrap_or_else(|| cli_model_files_label_id(file_count, 0));
    }
    print.add_object(print_object);
    // R1032 (several model files): one live PrintObject per further file, in the order of the files.
    for (k, (place, _name)) in more_places.into_iter().enumerate() {
        let mut other = PrintObject::with_config(place.placed_mesh.clone(), more_object_config.clone());
        // The object's index in the live Model (the brim and support steps find it by it).
        other.model_object_id = k + 1;
        other.label_id = label_ids.get(k + 1).copied().unwrap_or_else(|| cli_model_files_label_id(file_count, k + 1));
        place.place_object(&mut other);
        if let Some(shrinkage) = &shrinkage {
            other.object_layers = shrinkage.object_layers(k + 1);
        }
        print.add_object(other);
    }

    // Run Print::process() pipeline.
    // main.cpp:1486 — Print::validate() before slicing; abort on a hard error
    // (empty `.string` means valid). Warnings (is_warning) are non-fatal.
    // main.cpp 12003-12033: the clearance event comes out of validate before its warnings and its error.
    if let Some(event) = clearance_event.as_deref() {
        engine_events::write_record(event);
    }
    let validation = no_check_layer_height_warning(validate_and_emit_warnings(&print), no_check);
    if !validation.string.is_empty() && !validation.is_warning {
        return Err(validation_refusal(&print, validation));
    }
    // main.cpp 11893-11894: Print::set_no_check_flag when `--no-check` is given (Print.cpp 2810, PrintObject.cpp
    // 1335 and 1367 read it).
    if let Some(no_check) = no_check {
        print.no_check = no_check;
    }

    info!("Running Print::process() pipeline...");
    let __t_proc = std::time::Instant::now();
    process_catching_exception(|| print.process(None, false)).with_context(|| "Failed to process print")?;
    let __proc_s = __t_proc.elapsed().as_secs_f64();
    plate_report::note_support_coverage_not_checked(&mut print, i32::from(arrange));
    if crate::probe_enabled("LIVE_PRINT_EXTRUDERS_PROBE") {
        // diagnostic only: what the live Print::extruders() hands the header
        eprintln!("LIVE_PRINT_EXTRUDERS {:?} {:?}", print.extruders(true), print.extruders(false));
    }
    Ok((print, __proc_s, result_objects, None))
}

/// A hard error of `Print::validate()`, carried to the front end so that it refuses the job the way
/// `slicer_cli` does (main.cpp:11539-11636): `Validation error: <message>` and the tip on stderr, and the
/// return code the official CLI maps the exception type to (BambuStudio.cpp 7094-7111 at 5873b5f).
#[derive(Debug, Clone)]
pub struct ValidationRefusal {
    pub exception: crate::print_base::StringObjectException,
    /// What result.json says: the exception's sentence with the front end's advice.
    pub sentence: String,
}

impl std::fmt::Display for ValidationRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "validation error: {}", self.exception.string)
    }
}

impl std::error::Error for ValidationRefusal {}

impl ValidationRefusal {
    /// main.cpp:11541-11545 (stderr): the engine's sentence, then the tip.
    pub fn stderr_text(&self) -> String {
        format!(
            "Validation error: {}\n\nTip: You may need to specify proper config files:\n  --machine, --filament, and --process options",
            self.exception.string
        )
    }

    /// main.cpp:166-185 `string_exception_tag`.
    pub fn tag(&self) -> &'static str {
        use crate::print_base::StringExceptionType as T;
        match self.exception.r#type {
            T::StringExceptNotDefined => "STRING_EXCEPT_NOT_DEFINED",
            T::StringExceptFilamentNotMatchBedType => "STRING_EXCEPT_FILAMENT_NOT_MATCH_BED_TYPE",
            T::StringExceptFilamentsDifferentTemp => "STRING_EXCEPT_FILAMENTS_DIFFERENT_TEMP",
            T::StringExceptObjectCollisionInSeqPrint => "STRING_EXCEPT_OBJECT_COLLISION_IN_SEQ_PRINT",
            T::StringExceptObjectCollisionInLayerPrint => "STRING_EXCEPT_OBJECT_COLLISION_IN_LAYER_PRINT",
            T::StringExceptLayerHeightExceedsLimit => "STRING_EXCEPT_LAYER_HEIGHT_EXCEEDS_LIMIT",
            T::StringExceptCount => "STRING_EXCEPT_COUNT",
        }
    }

    /// main.cpp:465-484 `emit_validation_event` (Bambu engine): the event's JSON, keys in nlohmann's
    /// (sorted) order: event, hypertext (if any), message, opt_key (if any), params (if any), tag.
    pub fn event_payload(&self) -> String {
        let e = &self.exception;
        let mut m = serde_json::Map::new();
        m.insert("event".into(), (if e.is_warning { "validation_warning" } else { "validation_error" }).into());
        if !e.hypetext.is_empty() {
            m.insert("hypertext".into(), e.hypetext.clone().into());
        }
        m.insert("message".into(), e.string.clone().into());
        if !e.opt_key.is_empty() {
            m.insert("opt_key".into(), e.opt_key.clone().into());
        }
        if !e.params.is_empty() {
            m.insert("params".into(), e.params.clone().into());
        }
        m.insert("tag".into(), self.tag().into());
        // serde_json's Map without `preserve_order` is a BTreeMap: the keys come out sorted, as
        // nlohmann::json's std::map does.
        serde_json::Value::Object(m).to_string()
    }

    /// diagnostic_output.hpp:14-18 `write_event_now`: the record written to stdout.
    pub fn event_record(&self) -> String {
        format!("\n[[SLICER_EVENT]] {}\n", self.event_payload())
    }

    /// main.cpp:11635-11636 (`set_outcome_failure(outcome, validate_error, message); return 1;`): the process
    /// exits with 1; the CLI_* code goes into result.json.
    pub fn exit_code(&self) -> i32 {
        1
    }

    /// main.cpp:11546-11560: `CLI_VALIDATE_ERROR` (-51), or the code of the exception type
    /// (Utils.hpp:52, 62-65): what slicer_cli writes as result.json's return code.
    pub fn return_code(&self) -> i32 {
        use crate::print_base::StringExceptionType as T;
        match self.exception.r#type {
            T::StringExceptFilamentNotMatchBedType => -61,
            T::StringExceptFilamentsDifferentTemp => -62,
            T::StringExceptObjectCollisionInSeqPrint => -63,
            T::StringExceptObjectCollisionInLayerPrint => -64,
            _ => -51,
        }
    }
}

/// main.cpp:11483-11494, 11528-11531 (Bambu engine): `Print::validate` with the warnings out-parameter; every
/// warning is joined with a newline into the first (BambuStudio.cpp 7531-7536), which is emitted as the
/// validation event on stdout (main.cpp:465-484, `validation_warning` or `validation_error` by its
/// `is_warning`) and followed by `Validation warning: <text>`. Gate FRONT_END_VALIDATE_WARNINGS_PIN
/// (faithful, R948); off, `Print::validate` without warnings.
fn validate_and_emit_warnings(print: &Print) -> crate::print_base::StringObjectException {
    if !crate::faithful_gate("FRONT_END_VALIDATE_WARNINGS_PIN") {
        return print.validate();
    }
    let mut validation_warnings: Vec<crate::print_base::StringObjectException> = Vec::new();
    let validation_result = print.validate_with_warnings(Some(&mut validation_warnings));
    let mut validation_warning = crate::print_base::StringObjectException::default();
    for item in &validation_warnings {
        if validation_warning.string.is_empty() {
            validation_warning = item.clone();
        } else {
            if !validation_warning.string.ends_with('\n') {
                validation_warning.string.push('\n');
            }
            validation_warning.string += &item.string;
        }
    }
    if !validation_warning.string.is_empty() {
        use std::io::Write;
        let text = validation_warning.string.clone();
        let record = ValidationRefusal { exception: validation_warning, sentence: String::new() }.event_record();
        engine_events::write_record(&record);
        engine_events::write_line(&format!("Validation warning: {text}\n"));
    }
    validation_result
}

/// The error a hard validation error becomes. Gate FRONT_END_VALIDATE_REFUSAL_PIN (faithful, R947): a
/// [`ValidationRefusal`] the front end prints and maps as `slicer_cli` does; off, the earlier plain
/// `validation error: <message>` (a slicing error, -100).
/// R1048 CLI_CLEARANCE_VIOLATION_EVENT (faithful): main.cpp 11997-12033, the `clearance_violation` event slicer_cli
/// writes when Print::validate hands back the sequential print's collision hulls (Print.cpp 1435-1440
/// `sequential_print_clearance_valid(*this, collison_polygons, height_polygons)`, 777-1122): each hull's points in mm
/// less the plate's origin (the live job's plate is the first, at the origin), the height hulls with their height,
/// keys in nlohmann's order. Computed on the same faithful Print the live validation checks (print.rs
/// SEQUENTIAL_CLEARANCE_LIVE: the job's Model, the full configuration of its settings). FIDELITY-NOTE: taken
/// whenever the print is by object with several objects; the pin computes it only when validate reaches the
/// check (no earlier error of the job).
fn clearance_violation_event(
    model: Option<&crate::model::Model>, settings: Option<&serde_json::Value>, several_objects: bool,
) -> Option<String> {
    if !crate::faithful_gate("CLI_CLEARANCE_VIOLATION_EVENT") || !crate::faithful_gate("SEQUENTIAL_CLEARANCE_LIVE") {
        return None;
    }
    let (model, settings) = (model?, settings?);
    let full = crate::print::full_print_config_from_settings(settings);
    {
        use crate::config::ConfigOptionResolver;
        let by_object = full.option("print_sequence").and_then(|o| o.serialize().ok()).is_some_and(|v| v == "by object");
        if !by_object && !crate::engine::engine().layered_print_has_collisions() {
            return None;
        }
    }
    let (polygons, height_polygons) = crate::engine::engine().print_by_object_collisions(model, &full, several_objects);
    if polygons.is_empty() && height_polygons.is_empty() {
        return None;
    }
    let sf = crate::libslic3r::scaling_factor();
    let points = |poly: &crate::Polygon| -> serde_json::Value {
        serde_json::Value::Array(
            poly.points
                .iter()
                .map(|p| serde_json::json!({"x_mm": p.x as f64 * sf - 0.0, "y_mm": p.y as f64 * sf - 0.0}))
                .collect(),
        )
    };
    let mut m = serde_json::Map::new();
    m.insert("collision_hull_count".into(), polygons.len().into());
    if !polygons.is_empty() {
        m.insert("collision_hulls".into(), serde_json::Value::Array(polygons.iter().map(points).collect()));
    }
    m.insert("event".into(), "clearance_violation".into());
    m.insert("height_hull_count".into(), height_polygons.len().into());
    if !height_polygons.is_empty() {
        m.insert(
            "height_hulls".into(),
            serde_json::Value::Array(
                height_polygons
                    .iter()
                    .map(|(poly, height)| {
                        serde_json::json!({"height_mm": *height as f64, "point_count": poly.points.len(), "points": points(poly)})
                    })
                    .collect(),
            ),
        );
    }
    m.insert("message".into(), "Object clearance hulls overlap; the GUI would paint these regions red on the plate".into());
    m.insert("tag".into(), "SequentialPrintClearance".into());
    Some(format!("\n[[SLICER_EVENT]] {}\n", nlohmann_to_chars::dump(&serde_json::Value::Object(m))))
}

/// R1047 CLI_NO_CHECK_FLAG: main.cpp 12038-12045, with `--no-check` a layer height over the printer's limit
/// (STRING_EXCEPT_LAYER_HEIGHT_EXCEEDS_LIMIT) is reported as a validation warning (the event and "Validation warning:"
/// on stdout) and the print goes on.
fn no_check_layer_height_warning(
    validation: crate::print_base::StringObjectException, no_check: Option<bool>,
) -> crate::print_base::StringObjectException {
    use crate::print_base::StringExceptionType as T;
    if no_check == Some(true)
        && !validation.string.is_empty()
        && validation.r#type == T::StringExceptLayerHeightExceedsLimit
    {
        use std::io::Write;
        let text = validation.string.clone();
        let record = ValidationRefusal { exception: validation, sentence: String::new() }.event_record();
        let mut out = std::io::stdout();
        let _ = out.write_all(record.as_bytes());
        engine_events::write_line(&format!("Validation warning: {text}\n"));
        return crate::print_base::StringObjectException::default();
    }
    validation
}

fn validation_refusal(print: &Print, validation: crate::print_base::StringObjectException) -> anyhow::Error {
    if crate::faithful_gate("FRONT_END_VALIDATE_REFUSAL_PIN") {
        let sentence = validation_refusal::refusal_sentence(print, &validation);
        return ValidationRefusal { exception: validation, sentence }.into();
    }
    anyhow::anyhow!("validation error: {}", validation.string)
}

/// `--flag-name` of a setting, as main.cpp:9524-9526 / 9574-9577 write it (`--` and the key with `_` as `-`).
fn setting_flag(key: &str) -> String {
    format!("--{}", key.replace('_', "-"))
}

/// R1030 (several model files, #35), first stage, not called on the live path: the arrangement settings
/// of main.cpp `arrange_on_bed` (Bambu arm), Step 2 (main.cpp 4659-4710; BambuStudio.cpp 5886-5909): the
/// official CLI's option values (rotations off, several materials on one plate allowed, the extrusion
/// calibration region not avoided), the clearances and the printable height from the printer, no minimal
/// object distance, the bed shrunk by BED_SHRINK_SEQ_PRINT (0, Arrange.hpp 8) when printing by object,
/// align_to_y_axis on an I3 printer; then update_arrange_params, update_selected_items_inflation,
/// update_unselected_items_inflation and get_shrink_bedpts (arrange.rs). Returns the parameters and the bed.
/// Not yet: `arrange_add_exclude_areas` (main.cpp 4708), the items from `get_instance_arrange_poly` and the
/// prime tower's fixed item (4512-4651), the call of `arrangement::arrange` and applying its result
/// (4713-4783): COMMON_DIFF "R1030".
#[allow(dead_code)]
pub(crate) fn cli_model_files_arrange_params(
    config: &DynamicPrintConfig,
    allow_rotations: bool,
    switches: &run_steps::ArrangeSwitches,
    selected: &mut crate::arrange::ArrangePolygons,
    unselected: &mut crate::arrange::ArrangePolygons,
) -> (crate::arrange::ArrangeParams, crate::geometry::Points) {
    use crate::config::ConfigOptionResolver;
    let float_of = |key: &str| config.option(key).and_then(|o| o.get_float().ok()).unwrap_or(0.0);
    let int_of = |key: &str| config.option(key).and_then(|o| o.get_int().ok()).unwrap_or(0);
    let mut params = crate::arrange::ArrangeParams::default();
    // main.cpp 4506-4508: progressind quiet; is_seq_print from print_sequence (ByObject = 1)
    params.progressind = None;
    params.is_seq_print = int_of("print_sequence") == crate::print_config::PrintSequence::ByObject as i32;
    // main.cpp 4676-4688
    params.allow_rotations = allow_rotations;
    params.allow_multi_materials_on_same_plate = switches.allow_multicolor_oneplate;
    params.avoid_extrusion_cali_region = switches.avoid_extrusion_cali_region;
    params.clearance_height_to_rod = float_of("extruder_clearance_height_to_rod") as f32;
    params.clearance_height_to_lid = float_of("extruder_clearance_height_to_lid") as f32;
    params.cleareance_radius = float_of(crate::engine::engine().extruder_clearance_radius_key()) as f32;
    params.printable_height = float_of("printable_height") as f32;
    params.min_obj_distance = 0;
    params.bed_shrink_x = crate::engine::engine().arrange_bed_shrink(params.is_seq_print);
    params.bed_shrink_y = params.bed_shrink_x;
    // main.cpp 4695-4696
    if let Some(align) = switches.align_to_y_axis {
        params.align_to_y_axis = align;
    } else if config.option("printer_structure").is_some() {
        params.align_to_y_axis = int_of("printer_structure") == crate::print_config::enums::PrinterStructure::PsI3 as i32;
    }
    // main.cpp 4703-4706
    let beds = crate::engine::engine().arrange_update_params_and_items(config, selected, unselected, &mut params);
    (params, beds)
}

/// main.cpp 12311-12330 `try { print->process(); } ... catch (const std::exception &e)` of the front end: an exception
/// the process step throws through code the port keeps infallible travels as a panic that carries it
/// (`print_config::config_def::throw_configuration_error`), and leaves here as the error the front end reports, the
/// slicing_error of phase process with the exception's `what()`. A thrown exception prints nothing by itself, so the
/// panic hook passes these by. Any other panic goes on. Pin 7aff212 is the first to throw one on this way (the
/// multi-diameter rule sets, PrintConfig.cpp 247-281), so the catch stands behind its gate.
///
/// The port slices a project's objects (`project::sliced_objects`, the posSlice step of `Print::process`) before it
/// validates the plate, so an exception thrown there is taken here too and leaves before the validation's warnings,
/// which the C++ prints first.
pub(crate) fn process_catching_exception<T, E: ProcessError>(
    process: impl FnOnce() -> std::result::Result<T, E>,
) -> std::result::Result<T, E> {
    let flow_errors = crate::flow::throws_flow_errors();
    let catches_flow_errors = |result: std::result::Result<T, E>| if flow_errors { result.map_err(ProcessError::thrown) } else { result };
    if !crate::pin_7aff212!("CONFIG") && !flow_errors {
        return process();
    }
    static HOOK: std::sync::Once = std::sync::Once::new();
    HOOK.call_once(|| {
        let previous = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            if info.payload().is::<crate::config::ConfigurationError>() || info.payload().is::<crate::flow::FlowError>()
                || info.payload().is::<crate::clipper::ClipperException>()
            {
                return;
            }
            previous(info);
        }));
    });
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(process)) {
        Ok(result) => catches_flow_errors(result),
        Err(payload) => match payload.downcast::<crate::config::ConfigurationError>() {
            Ok(error) => Err(crate::Error::ProcessRuntime(crate::exception::RuntimeError::new(error.message.clone())).into()),
            Err(payload) => match payload.downcast::<crate::flow::FlowError>() {
                Ok(error) => catches_flow_errors(Err(crate::Error::Flow(*error).into())),
                Err(payload) => match payload.downcast::<crate::clipper::ClipperException>() {
                    Ok(error) => Err(crate::Error::Process(ExportSlicingError {
                        kind: crate::clipper::ClipperException::TYPE_NAME,
                        message: error.0.to_owned(),
                    })
                    .into()),
                    Err(payload) => std::panic::resume_unwind(payload),
                },
            },
        },
    }
}

/// An error of the process step, which a [`crate::flow::FlowError`] leaves as the exception the C++ throws.
pub(crate) trait ProcessError: From<crate::Error> {
    fn thrown(self) -> Self;
}

impl ProcessError for crate::Error {
    fn thrown(self) -> Self {
        match self {
            crate::Error::Flow(error) => error.thrown_by_process(),
            other => other,
        }
    }
}

impl ProcessError for anyhow::Error {
    fn thrown(self) -> Self {
        match self.downcast::<crate::Error>() {
            Ok(error) => error.thrown().into(),
            Err(other) => other,
        }
    }
}

/// Whether the C++ throws `error` out of `Print::process()`.
fn is_thrown_by_process(error: &anyhow::Error) -> bool {
    matches!(error.downcast_ref(), Some(crate::Error::Process(_) | crate::Error::ProcessRuntime(_)))
}

/// R1030 (gate PLATE_SINGLE_NOZZLE_DIAMETER_REFUSAL): the front end's mixed-nozzle-diameter check (Bambu
/// build, main.cpp 11941-11970, BambuStudio.cpp 5066-5086 at v02.09.01.70): with multi_nozzle_diameter_mode on,
/// a plate whose filaments all print with one nozzle diameter is refused: the `config_refused` event (tag
/// `PlateSingleNozzleDiameter`) on stdout, `Error: <sentence> <detail>` on stderr, exit 1.
#[derive(Debug, Clone)]
pub struct PlateNozzleDiameterRefusal {
    pub plate: i32,
    pub nozzle_diameter: String,
}

impl PlateNozzleDiameterRefusal {
    /// main.cpp 3178 `cli_error_sentence(CLI_MULTI_NOZZLE_DIAMETER_INVALID)` (Bambu build).
    pub const SENTENCE: &'static str = "Multi-nozzle diameter mode is enabled, but one or more plates use only a single nozzle \
diameter. Please turn off multi-diameter mode, or use more than one nozzle diameter on every plate, in Bambu Studio \
before uploading.";
    fn detail(&self) -> String {
        format!("Plate {} uses only nozzle diameter {} with multi_nozzle_diameter_mode on.", self.plate, self.nozzle_diameter)
    }
    /// main.cpp 11960-11965 `emit_event(...)`.
    pub fn event_record(&self) -> String {
        let event = serde_json::json!({"event": "config_refused", "tag": "PlateSingleNozzleDiameter", "plate": self.plate,
            "nozzle_diameter": self.nozzle_diameter, "message": format!("{} {}", Self::SENTENCE, self.detail())});
        format!("\n[[SLICER_EVENT]] {event}\n")
    }
    /// main.cpp 11966
    pub fn stderr_text(&self) -> String {
        format!("Error: {} {}", Self::SENTENCE, self.detail())
    }
}

impl std::fmt::Display for PlateNozzleDiameterRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} {}", Self::SENTENCE, self.detail())
    }
}

impl std::error::Error for PlateNozzleDiameterRefusal {}

/// src/cli_arrange_geometry.cpp:363-396 `arrange_plate_extruders` with `collect_plate_tool_changes` (317-340): the
/// filaments of the plate's objects and of its tool changes.
fn arrange_plate_extruders_of_plate(model: &crate::model::Model, full_config: &DynamicPrintConfig, plate_index: usize) -> Vec<i32> {
    use crate::config::ConfigOptionResolver;
    let mut plate_extruders = arrange_plate_extruders(model, full_config);
    let colours = full_config.option("filament_colour").and_then(|o| o.as_vector_base()).map_or(0, |v| v.size() as i32);
    // src/cli_arrange_geometry.cpp 342-347 (the front end for 7aff212): tool changes do nothing in multi-diameter mode
    // (PartPlate.cpp 1386, CustomGCode::tool_changes_active).
    let tool_changes_active = !crate::faithful_gate("PIN_7AFF212_CLI") || crate::custom_g_code::tool_changes_active(full_config);
    if let Some(info) = model.plates_custom_gcodes.get(&(plate_index as i32)).filter(|_| tool_changes_active) {
        plate_extruders.extend(
            info.gcodes.iter().filter(|item| item.gcode_type == crate::custom_g_code::Type::ToolChange && item.extruder <= colours).map(|item| item.extruder),
        );
    }
    plate_extruders.sort_unstable();
    plate_extruders.dedup();
    plate_extruders
}

/// main.cpp 3767-3880 `arrange_plate_extruders` (Bambu arm): the 1-based filaments of the plate's printable
/// instances: each volume's extruders (ModelVolume::get_extruders with the global feature filaments), the height
/// ranges' filaments, and the support filaments of an object with support or a raft.
fn arrange_plate_extruders(model: &crate::model::Model, full_config: &DynamicPrintConfig) -> Vec<i32> {
    use crate::config::ConfigOptionResolver;
    let int_of = |key: &str| full_config.option(key).and_then(|o| o.get_int().ok()).unwrap_or(0);
    let bool_of = |key: &str| full_config.option(key).and_then(|o| o.get_bool().ok()).unwrap_or(false);
    let mut plate_extruders = Vec::new();
    let glb_support_intf_extr = int_of("support_interface_filament");
    let glb_support_extr = int_of("support_filament");
    let global_features = crate::model::GlobalFeatureFilaments::from_full_config(full_config);
    const RANGE_KEYS: [&str; 4] = ["extruder", "wall_filament", "sparse_infill_filament", "solid_infill_filament"];
    let glb_enable_support = bool_of("enable_support");
    let glb_raft_layers = int_of("raft_layers");
    for object in &model.objects {
        for instance in &object.instances {
            if !instance.printable {
                continue;
            }
            for mv in &object.volumes {
                plate_extruders.extend(mv.get_extruders(object, &global_features));
            }
            for layer_range in object.layer_config_ranges.values() {
                for key in RANGE_KEYS {
                    if layer_range.has(key) {
                        let id = layer_range.option(key).and_then(|o| o.get_int().ok()).unwrap_or(0);
                        if id > 0 {
                            plate_extruders.push(id);
                        }
                    }
                }
            }
            let obj_enable_support =
                object.config.option("enable_support").and_then(|o| o.get_bool().ok()).unwrap_or(glb_enable_support);
            let obj_raft_layers = object.config.option("raft_layers").and_then(|o| o.get_int().ok()).unwrap_or(glb_raft_layers);
            if obj_enable_support || obj_raft_layers > 0 {
                let obj_support_intf_extr = object.config.option("support_interface_filament").and_then(|o| o.get_int().ok()).unwrap_or(0);
                if obj_support_intf_extr != 0 {
                    plate_extruders.push(obj_support_intf_extr);
                } else if glb_support_intf_extr != 0 {
                    plate_extruders.push(glb_support_intf_extr);
                }
                let obj_support_extr = object.config.option("support_filament").and_then(|o| o.get_int().ok()).unwrap_or(0);
                if obj_support_extr != 0 {
                    plate_extruders.push(obj_support_extr);
                } else if glb_support_extr != 0 {
                    plate_extruders.push(glb_support_extr);
                }
            }
        }
    }
    plate_extruders.sort_unstable();
    plate_extruders.dedup();
    plate_extruders
}

/// cli_nozzle_diameter.cpp 93-113 `collect_selected_filament_diameters` and 155-161
/// `plate_single_nozzle_diameter`: the one diameter `filament_diameter_map` selects for every filament of the
/// plate, or empty when there are none or several (a semicolon list does not count).
fn plate_single_nozzle_diameter(settings: &serde_json::Value, plate_filaments: &[i32]) -> String {
    if plate_filaments.is_empty() {
        return String::new();
    }
    let dia_map: Vec<String> = match settings.get("filament_diameter_map") {
        Some(serde_json::Value::Array(a)) => a.iter().map(|v| v.as_str().map(str::to_owned).unwrap_or_else(|| v.to_string())).collect(),
        Some(serde_json::Value::String(s)) => s.split(',').map(str::to_owned).collect(),
        _ => return String::new(),
    };
    let mut diameters = std::collections::BTreeSet::new();
    for &filament_id in plate_filaments {
        if filament_id <= 0 {
            continue;
        }
        let Some(raw) = dia_map.get((filament_id - 1) as usize) else { continue };
        if raw.is_empty() || raw.contains(';') {
            continue;
        }
        // std::atof: the leading number in the classic locale, 0 when there is none
        let diameter = crate::locales_utils::string_to_double_decimal_point(raw).0;
        if diameter > 0.0 {
            diameters.insert(crate::utils::format_diameter_to_str_default(diameter));
        }
    }
    if diameters.len() == 1 { diameters.into_iter().next().unwrap() } else { String::new() }
}

/// main.cpp 11941-11970: the check for the job's one plate (a model file's plate is number 1).
fn check_plate_single_nozzle_diameter(model: Option<&crate::model::Model>, settings: &serde_json::Value) -> Result<()> {
    if !crate::faithful_gate("PLATE_SINGLE_NOZZLE_DIAMETER_REFUSAL") {
        return Ok(());
    }
    // cli_plate_print.cpp 848-850 (the front end for 7aff212): a plate printing with one diameter in multi-diameter
    // mode is no longer refused; upstream dropped the check (BambuStudio.cpp 5066-5086 of 56a57d0 has none at 7aff212).
    if crate::faithful_gate("PIN_7AFF212_CLI") {
        return Ok(());
    }
    let Some(model) = model else { return Ok(()) };
    let full = crate::g_code::full_print_config_from_settings(settings);
    if !crate::print_config::config_def::multi_nozzle_diameter_mode_enabled(&full) {
        return Ok(());
    }
    let plate_filaments = arrange_plate_extruders(model, &full);
    let single = plate_single_nozzle_diameter(settings, &plate_filaments);
    if single.is_empty() {
        return Ok(());
    }
    Err(PlateNozzleDiameterRefusal { plate: 1, nozzle_diameter: single }.into())
}

/// A refusal of the configuration check (main.cpp:9549-9593): the settings `DynamicPrintConfig::validate(true)`
/// (PrintConfig.cpp:8969-9007) finds invalid that the desktop's own check (`validate(false)`) does not find the
/// same way: the `config_refused` event on stdout, `Param values in 3mf/config error: <sentence>` on stderr, exit
/// 1 and CLI_INVALID_VALUES_IN_3MF (Utils.hpp) as the return code.
#[derive(Debug, Clone)]
pub struct ConfigRefusal {
    /// The refused settings and why, in key order (`std::map`).
    pub settings: std::collections::BTreeMap<String, String>,
    /// main.cpp:9554-9582: the sentence.
    pub sentence: String,
    /// The words of the file the engine does not know, as the record has them.
    pub unknown_values: Vec<serde_json::Value>,
}

impl std::fmt::Display for ConfigRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "config refused: {}", self.sentence)
    }
}

impl std::error::Error for ConfigRefusal {}

impl ConfigRefusal {
    /// main.cpp:9554-9582 (Bambu engine; no unknown enum values here): the engine's sentence, each refused
    /// setting as `key: why`, then the flags that override them.
    pub fn new(settings: std::collections::BTreeMap<String, String>) -> Self {
        Self::with_unknown_values(settings, &[])
    }

    /// The words of the file the engine does not know come first.
    pub fn with_unknown_values(settings: std::collections::BTreeMap<String, String>, unknown: &[project_load::UnknownValue]) -> Self {
        let mut sentence = format!("{} cannot print this file as it is: ", crate::engine::engine().front_end_names().app);
        sentence += &unknown.iter().map(|value| value.said.as_str()).collect::<Vec<_>>().join("; ");
        let mut first = unknown.is_empty();
        for (key, why) in &settings {
            sentence += &format!("{}{}: {}", if first { "" } else { "; " }, key, why);
            first = false;
        }
        sentence += ".";
        if !settings.is_empty() {
            let flags: Vec<String> = settings.keys().map(|k| setting_flag(k)).collect();
            sentence += &format!(" Give {} a value in range to override it.", flags.join(", "));
        }
        sentence += " --allow-substitution lets the engine use its own default for a value it does not know instead.";
        ConfigRefusal { settings, sentence, unknown_values: unknown.iter().map(|value| value.item.clone()).collect() }
    }

    /// main.cpp:9583-9587: the event's JSON, keys in nlohmann's (sorted) order.
    pub fn event_payload(&self) -> String {
        let mut items = serde_json::Map::new();
        for (key, why) in &self.settings {
            items.insert(key.clone(), why.clone().into());
        }
        let mut m = serde_json::Map::new();
        m.insert("event".into(), "config_refused".into());
        m.insert("message".into(), self.sentence.clone().into());
        m.insert("settings".into(), serde_json::Value::Object(items));
        m.insert("tag".into(), if self.unknown_values.is_empty() { "InvalidValues" } else { "InvalidOrUnknownValues" }.into());
        m.insert("unknown_values".into(), self.unknown_values.clone().into());
        serde_json::Value::Object(m).to_string()
    }

    /// diagnostic_output.hpp:14-18 `write_event_now`: the record written to stdout.
    pub fn event_record(&self) -> String {
        format!("\n[[SLICER_EVENT]] {}\n", self.event_payload())
    }

    /// main.cpp:9588: the line on stderr.
    pub fn stderr_text(&self) -> String {
        format!("Param values in 3mf/config error: {}", self.sentence)
    }

    /// main.cpp:9589-9590 (`set_outcome_failure(outcome, CLI_INVALID_VALUES_IN_3MF, sentence); return 1;`).
    pub fn exit_code(&self) -> i32 {
        1
    }

    /// main.cpp:9589: the code result.json carries.
    pub fn return_code(&self) -> i32 {
        crate::utils::CLI_INVALID_VALUES_IN_3MF
    }
}

/// The front end's check of the settings' values (main.cpp:9438-9593): `DynamicPrintConfig::validate(true)`
/// (PrintConfig.cpp:8969-9007, `validate(const FullPrintConfig&, true)` :10641-10916) over the settings as the
/// file states them; a finding the desktop's check (`validate(false)`) makes the same way is the file's own and
/// only noted (the `InvalidValuesNoted` warning, main.cpp:9512-9547: stdout event, `Warning: <sentence>` on
/// stderr, main.cpp:7894-7897); any other (the spiral-vase checks) refuses the job ([`ConfigRefusal`]). The checked config includes CLI overrides.
/// The desktop baseline is the file before those overrides (main.cpp 9858-9899). Gate FRONT_END_CONFIG_VALIDATE_PIN
/// (faithful, R949); off, no check.
fn check_config_values(
    config: &DynamicPrintConfig, file: &DynamicPrintConfig, nozzle_given: bool, unknown: &[project_load::UnknownValue], plate_id: i32,
) -> Result<()> {
    if !crate::faithful_gate("FRONT_END_CONFIG_VALIDATE_PIN") {
        return Ok(());
    }
    let found = config.validate(true).map_err(|e| anyhow::anyhow!("{}", e))?;
    let mut validity: std::collections::BTreeMap<String, String> = std::collections::BTreeMap::new();
    let mut noted: std::collections::BTreeMap<String, String> = std::collections::BTreeMap::new();
    if !found.is_empty() {
        let desktop = file.validate(false).map_err(|e| anyhow::anyhow!("{}", e))?;
        for (key, why) in found {
            if !(nozzle_given && key == "nozzle_diameter") && desktop.get(&key) == Some(&why) {
                noted.insert(key, why);
            } else {
                validity.insert(key, why);
            }
        }
    }
    if !noted.is_empty() && validity.is_empty() && unknown.is_empty() {
        // main.cpp:9512-9547: the plate is 1 for a call without one (`checked > 0 ? checked : 1`).
        let mut sentence = String::from("Invalid values found in the 3MF/config: ");
        let mut items = serde_json::Map::new();
        let mut flags = String::new();
        for (key, why) in &noted {
            sentence += &format!("{}{}: {}", if items.is_empty() { "" } else { "; " }, key, why);
            items.insert(key.clone(), why.clone().into());
            flags += &format!("{}{}", if flags.is_empty() { "" } else { ", " }, setting_flag(key));
        }
        sentence += &format!(
            ". The run slices with them as they are, and the slice's own check of each object against its nozzle and \
             plate still applies. Give {} a value in range to change it.",
            flags
        );
        let mut m = serde_json::Map::new();
        m.insert("event".into(), "warning".into());
        m.insert("message".into(), sentence.into());
        m.insert("plate_id".into(), plate_id.max(1).into());
        m.insert("settings".into(), serde_json::Value::Object(items));
        m.insert("tag".into(), "InvalidValuesNoted".into());
        engine_events::announce_noted_warning(&serde_json::Value::Object(m));
    }
    if !validity.is_empty() || !unknown.is_empty() {
        return Err(ConfigRefusal::with_unknown_values(validity, unknown).into());
    }
    Ok(())
}

/// Treatment of the legacy placeholder for a single slice (main.cpp 540–610,
/// 11558–11559). Library entry points use the silent normalization mode.
#[derive(Clone, Copy)]
pub enum LegacyGcode<'a> {
    Preserve,
    Normalize,
    NormalizeAndReport(&'a dyn Fn(&[&str], usize)),
}

pub const LEGACY_FILAMENT_TOKEN: &str = "initial_no_support_filament_id";
pub const BOUND_EXTRUDER_TOKEN: &str = "initial_no_support_extruder";

impl LegacyGcode<'_> {
    /// Rewrite whole identifiers in native key order and return their total count.
    pub fn apply(self, settings: &mut serde_json::Value) -> usize {
        let done = self.rewrite(settings);
        let count = done.as_ref().map_or(0, |(count, _)| *count);
        self.report(done);
        count
    }

    /// The rewrite alone: what `report` says of it.
    fn rewrite(self, settings: &mut serde_json::Value) -> Option<(usize, Vec<&'static str>)> {
        if matches!(self, Self::Preserve) || !crate::faithful_gate("GCODE_TOKEN_ALIAS") {
            return None;
        }
        Some(normalize_legacy_gcode_tokens(settings)).filter(|(count, _)| *count > 0)
    }

    fn report(self, done: Option<(usize, Vec<&'static str>)>) {
        if let (Self::NormalizeAndReport(report), Some((count, keys))) = (self, done) {
            report(&keys, count);
        }
    }
}

/// src/cli_legacy_gcode.cpp:39-58 kGcodeStringKeys and kGcodeStringsKeys, those of every engine.
const GCODE_KEYS: &[&str] = &[
    "machine_start_gcode", "machine_end_gcode", "before_layer_change_gcode",
    "layer_change_gcode", "change_filament_gcode", "time_lapse_gcode",
    "machine_pause_gcode", "printing_by_object_gcode", "template_custom_gcode",
    "wrapping_detection_gcode", "file_start_gcode", "change_extrusion_role_gcode", "process_change_extrusion_role_gcode",
    "filament_start_gcode", "filament_end_gcode", "filament_change_extrusion_role_gcode",
];

/// src/cli_plate_settings.cpp:541-582 with src/cli_legacy_gcode.cpp:136-179 `bambu_only_gcode_placeholder`: a placeholder of
/// Bambu Studio the engine has no value for would stop the export after the whole slice, so it is refused before.
fn check_gcode_placeholders(settings: &serde_json::Value) -> Result<()> {
    let placeholders = crate::engine::engine().front_end_unbound_gcode_placeholders();
    for key in GCODE_KEYS.iter().filter(|_| !placeholders.is_empty()) {
        let texts = match settings.get(*key) {
            Some(serde_json::Value::Array(values)) => values.iter().filter_map(|value| value.as_str()).collect(),
            Some(serde_json::Value::String(text)) => vec![text.as_str()],
            _ => continue,
        };
        let Some((placeholder, instead)) = placeholders.iter().find(|(name, _)| texts.iter().any(|text| text.contains(name))) else { continue };
        let app = crate::engine::engine().front_end_names().app;
        let sentence = format!(
            "The project's {key} uses {{{placeholder}}}, which this engine has no value for; use {instead} instead ({app} binds the initial \
             extruder as {{initial_extruder}} and the nozzle diameters as {{nozzle_diameter}})."
        );
        emit_slicer_event(&serde_json::json!({"event": "config_refused", "tag": "BambuOnlyGcodePlaceholder", "opt_key": key, "placeholder": placeholder,
            "replace_with": instead, "message": sentence}));
        return Err(ProjectRefusal::new(crate::utils::CLI_INVALID_VALUES_IN_3MF, &sentence).into());
    }
    Ok(())
}

fn is_identifier(c: u8) -> bool {
    c.is_ascii_alphanumeric() || c == b'_'
}

/// The placeholder of older versions by the name the engine binds, and how often.
fn rewrite_legacy_tokens(text: &mut String) -> usize {
    if !text.contains(LEGACY_FILAMENT_TOKEN) {
        return 0;
    }
    let v = text.as_str();
    let mut count = 0;
    let bytes = v.as_bytes();
    let mut out = String::with_capacity(v.len());
    let mut pos = 0;
    while pos < v.len() {
        let Some(found) = v[pos..].find(LEGACY_FILAMENT_TOKEN).map(|i| i + pos) else {
            out.push_str(&v[pos..]);
            break;
        };
        let after = found + LEGACY_FILAMENT_TOKEN.len();
        let left_ok = found == 0 || !is_identifier(bytes[found - 1]);
        let right_ok = after >= v.len() || !is_identifier(bytes[after]);
        if left_ok && right_ok {
            out.push_str(&v[pos..found]);
            out.push_str(BOUND_EXTRUDER_TOKEN);
            count += 1;
            pos = after;
        } else {
            out.push_str(&v[pos..found + 1]);
            pos = found + 1;
        }
    }
    *text = out;
    count
}

/// src/cli_slice_export.cpp:189-194: the project that is written states the templates its slice ran, which has reported them.
pub fn normalize_legacy_gcode_of_project(config: &mut DynamicPrintConfig) {
    use crate::config::{ConfigBase, ConfigOptionString, ConfigOptionStrings};
    if !crate::faithful_gate("GCODE_TOKEN_ALIAS") {
        return;
    }
    for key in GCODE_KEYS {
        let Some(option) = config.option_mut(key, false).ok().flatten() else { continue };
        let option = option.as_any_mut();
        if let Some(text) = option.downcast_mut::<ConfigOptionString>() {
            rewrite_legacy_tokens(&mut text.value);
        } else if let Some(texts) = option.downcast_mut::<ConfigOptionStrings>() {
            texts.values.iter_mut().for_each(|text| {
                rewrite_legacy_tokens(text);
            });
        }
    }
}

fn normalize_legacy_gcode_tokens(settings: &mut serde_json::Value) -> (usize, Vec<&'static str>) {
    let mut count = 0;
    let mut keys = Vec::new();
    if let Some(map) = settings.as_object_mut() {
        for &key in GCODE_KEYS {
            let rewrites = match map.get_mut(key) {
                Some(serde_json::Value::String(text)) => rewrite_legacy_tokens(text),
                Some(serde_json::Value::Array(items)) => items.iter_mut().map(|item| match item {
                    serde_json::Value::String(text) => rewrite_legacy_tokens(text),
                    _ => 0,
                }).sum(),
                _ => 0,
            };
            if rewrites > 0 {
                keys.push(key);
                count += rewrites;
            }
        }
    }
    (count, keys)
}

/// What `desktop_place_stl` works out for one model file.
struct DesktopPlacement {
    /// The volume's own mesh: the file's vertices minus the bounding-box centre,
    /// in f32 (ModelVolume::center_geometry_after_creation, Model.cpp:3513).
    local_mesh: TriangleMesh,
    /// `trafo_centered() * volume.get_matrix()` (PrintObjectSlice.cpp), row-major.
    trafo16: [f64; 16],
    /// The print instance's shift, scaled (PrintApply.cpp + PrintObject.cpp:114).
    shift: (i64, i64),
    /// `unscale(shift)`: what the G-code export adds to every slice coordinate.
    center_mm: (f64, f64),
    /// The mesh in plate coordinates, for everything that is not the slicer.
    placed_mesh: TriangleMesh,
    /// The volume matrix's translation, then `trafo_centered()`'s.
    volume_offset: [f64; 3],
    object_translation: [f64; 3],
    /// The instance's xy offset: the bed centre, or (several model files, R1032) where the arrangement put it.
    instance_xy: (f64, f64),
    /// `trafo_centered()` of an object that makes up for the filaments' shrinkage, which is no translation.
    compensated_trafo: Option<[f64; 12]>,
    /// The instance's transformation without that scale (`PrintObject::instance_trafo`).
    instance_trafo: Option<[f64; 12]>,
    /// The instance's transformation where the arrangement turned it. Only the plate made of a Model reads it.
    turned: Option<crate::geometry::geometry::Transformation>,
    /// What the check against the bed made of the instance.
    print_volume_state: crate::model::ModelInstanceEPrintVolumeState,
}

impl DesktopPlacement {
    fn compensate_shrinkage(&mut self, shrinkage: &ShrinkageCompensation) {
        if shrinkage.scale == crate::geometry::geometry::Vec3d::new(1., 1., 1.) {
            return;
        }
        let object = self.object_translation;
        let mut trafo_centered = [1., 0., 0., 0., 1., 0., 0., 0., 1., object[0], object[1], object[2]];
        self.instance_trafo = Some(trafo_centered);
        shrinkage.apply(&mut trafo_centered);
        let t = compose12_rows(&self.volume_matrix(), &trafo_centered);
        self.trafo16 = [t[0], t[1], t[2], t[9], t[3], t[4], t[5], t[10], t[6], t[7], t[8], t[11], 0., 0., 0., 1.];
        self.compensated_trafo = Some(trafo_centered);
    }

    fn volume_matrix(&self) -> [f64; 12] {
        let volume = self.volume_offset;
        [1., 0., 0., 0., 1., 0., 0., 0., 1., volume[0], volume[1], volume[2]]
    }

    /// The frame of the object's slices and of the seam placer's mesh.
    fn place_object(self, print_object: &mut PrintObject) {
        print_object.paint_tb_trafo = Some(self.trafo16);
        print_object.slice_center_override = Some(self.center_mm);
        print_object.instance_trafo = self.instance_trafo;
        match self.compensated_trafo {
            Some(trafo) => print_object.occlusion_volumes = Some((vec![(self.local_mesh.clone(), self.volume_matrix(), false)], trafo)),
            None => print_object.occlusion_place = Some((self.volume_offset, self.object_translation)),
        }
        print_object.raw_local_mesh = Some(self.local_mesh);
    }
}

/// The Model `slicer_cli` holds for one placed model file (gate `TREE_SUPPORT_ORGANIC_PIN`, R933): what the pin's
/// loader and `desktop_place_on_bed` leave in it (cli_model_load.cpp 280-378 on main; Model.cpp:605-621
/// `Model::add_object(name, path, mesh)`): one ModelObject named after the file, one model-part ModelVolume whose
/// mesh is stored minus its bounding-box centre (ModelVolume::center_geometry_after_creation, Model.cpp:3513, the
/// f32 vertices `desktop_place_stl` computed) with the volume offset the two `center_around_origin` calls leave
/// (Model.cpp:1870), and one ModelInstance at the bed centre lifted by `ensure_on_bed` (Model.cpp:1883). The
/// object's config is empty, as an STL carries no per-object settings. `print_objects_from_model_object`
/// (PrintApply.cpp) and the PrintObject constructor (PrintObject.cpp:82-114) then reach the same instance shift and
/// `m_center_offset` as `desktop_place_stl`, so the faithful object's layers are in the live layers' frame.
fn live_model_from_desktop_placement(place: &DesktopPlacement, settings: &serde_json::Value, name: &str) -> crate::model::Model {
    live_model_from_desktop_placement_hull(place, settings, name, true)
}

/// [`live_model_from_desktop_placement`]; with `convex_hull` false the volume is made with the
/// shared-mesh constructor (Model.hpp:1273-1286), which leaves the convex hull alone. The pin's
/// load computes it in the volume's constructor (Model.hpp:1257-1272, Model.cpp:3531-3535); its
/// readers are the clearance checks of `Print::validate` and the arrangement
/// (`ModelVolume::get_convex_hull_2d`, print.rs sequential/layered clearance and
/// `print_instance_hull`), none of which the live brim runs (brim.rs reads the volumes' meshes and
/// bounding boxes): R1024, the live brim's Model of a large mesh (Benchy: the hull ran for minutes).
fn live_model_from_desktop_placement_hull(place: &DesktopPlacement, _settings: &serde_json::Value, name: &str, convex_hull: bool) -> crate::model::Model {
    let mut model = crate::model::Model::new();
    add_live_object_from_desktop_placement(&mut model, place, name, convex_hull);
    model
}

/// The Model of several placed model files (R1032, gate CLI_SEVERAL_MODEL_FILES): one object per file, in the
/// order of the files, as `slicer_cli` loads them (cli_model_load.cpp).
fn live_model_from_desktop_placements(places: &[(&DesktopPlacement, String)], convex_hull: bool) -> crate::model::Model {
    let mut model = crate::model::Model::new();
    for (place, name) in places {
        add_live_object_from_desktop_placement(&mut model, place, name, convex_hull);
    }
    model
}

/// One placed model file's object, added to `model` (see [`live_model_from_desktop_placement_hull`]).
fn add_live_object_from_desktop_placement(model: &mut crate::model::Model, place: &DesktopPlacement, name: &str, convex_hull: bool) {
    use crate::geometry::geometry::Vec3d;
    use crate::model::{ModelMesh, ModelVolumeType};
    use crate::normal_utils::{indexed_triangle_set, Vec3crd, Vec3f};
    let mut its = indexed_triangle_set::default();
    its.vertices = place.local_mesh.vertices().iter().map(|p| Vec3f::new(p.x as f32, p.y as f32, p.z as f32)).collect();
    its.indices = (0..place.local_mesh.triangle_count())
        .map(|i| {
            let t = place.local_mesh.triangle_indices(i);
            Vec3crd::new(t[0] as i32, t[1] as i32, t[2] as i32)
        })
        .collect();
    let (bed_x, bed_y) = place.instance_xy;
    let o = model.add_object_new();
    o.name = name.to_string();
    {
        // Model.cpp:1450-1461: already centred (center_geometry_after_creation ran in desktop_place_stl).
        let v = if convex_hull {
            o.add_volume_mesh(ModelMesh::from_its(its), ModelVolumeType::ModelPart, false)
        } else {
            let object_id = o.id();
            let mut volume = crate::model::ModelVolume::new_shared(std::sync::Arc::new(ModelMesh::from_its(its)), ModelVolumeType::ModelPart);
            volume.set_model_object(Some(object_id));
            o.volumes.push(volume);
            o.volumes.last_mut().expect("the volume just added")
        };
        v.name = name.to_string();
        v.set_offset(&Vec3d::new(place.volume_offset[0], place.volume_offset[1], place.volume_offset[2]));
    }
    let instance = o.add_instance();
    match &place.turned {
        Some(transformation) => instance.set_transformation(transformation),
        None => instance.set_offset(&Vec3d::new(bed_x, bed_y, place.object_translation[2])),
    }
    instance.print_volume_state = place.print_volume_state;
    o.invalidate_bounding_box();
}

/// The bounding box of the `printable_area` points (cli_model_load.cpp `bed_box`;
/// 200 x 200 when the setting is absent).
fn bed_box_center(settings: &serde_json::Value) -> (f64, f64) {
    let ((xl, yl), (xh, yh)) = bed_box(settings);
    // BoundingBoxBase::center: (min + max) / 2.
    ((xl + xh) / 2.0, (yl + yh) / 2.0)
}

/// cli_model_load.cpp 65-73 `bed_box`: the box of `printable_area`, else (0, 0) to (200, 200).
fn bed_box(settings: &serde_json::Value) -> ((f64, f64), (f64, f64)) {
    let (mut xl, mut yl, mut xh, mut yh) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    let mut defined = false;
    let mut take = |text: &str| {
        for point in text.split(',') {
            if let Some((x, y)) = point.trim().split_once('x') {
                if let (Ok(x), Ok(y)) = (x.trim().parse::<f64>(), y.trim().parse::<f64>()) {
                    xl = xl.min(x);
                    xh = xh.max(x);
                    yl = yl.min(y);
                    yh = yh.max(y);
                    defined = true;
                }
            }
        }
    };
    match settings.get("printable_area") {
        Some(serde_json::Value::Array(points)) => {
            for point in points {
                if let Some(text) = point.as_str() {
                    take(text);
                }
            }
        }
        Some(serde_json::Value::String(text)) => take(text),
        _ => {}
    }
    if !defined {
        return ((0.0, 0.0), (200.0, 200.0));
    }
    ((xl, yl), (xh, yh))
}

/// Place one model file on the plate as `slicer_cli` does.
///
/// Port of the single-object, single-volume path of `desktop_place_on_bed`
/// (cli_model_load.cpp 280-378 on main) with the libslic3r calls it makes
/// (Model.cpp at 56a57d0), every step in the arithmetic the C++ uses, because
/// the residues decide slice-plane rounding:
///
/// 1. `ModelVolume::center_geometry_after_creation` (3513): the mesh is stored
///    minus its bounding-box centre, subtracted in f32; the volume offset takes
///    the centre in f64.
/// 2. `center_around_origin(false)` then `center_around_origin()` (1870): each
///    moves the volume offset by minus the centre of the f64 bounding box of the
///    transformed mesh (`transformed_bounding_box`, 1760).
/// 3. `ensure_on_bed()` (1883) with the new instance: the instance's z offset is
///    minus `get_instance_min_z` (3021).
/// 4. The instance's xy offset is the bed centre.
/// 5. `print_objects_from_model_object` (PrintApply.cpp): the instance shift is
///    `Point::new_scale` of that offset, which truncates (Point.hpp:185).
/// 6. `PrintObject` (PrintObject.cpp:82-114): `m_center_offset` is `new_scale` of
///    the raw bounding box's centre and is added to the shift;
///    `trafo_centered()` (Print.hpp) takes it off again in mm.
fn desktop_place_stl(mesh: &TriangleMesh, settings: &serde_json::Value) -> DesktopPlacement {
    desktop_place_stl_at(mesh, bed_box_center(settings))
}

/// [`desktop_place_stl`] with the instance's xy offset given: the bed centre for one model file, the
/// arrangement's placement for several (R1032, gate CLI_SEVERAL_MODEL_FILES).
fn desktop_place_stl_at(mesh: &TriangleMesh, instance_xy: (f64, f64)) -> DesktopPlacement {
    let sf = crate::libslic3r::scaling_factor();
    let verts = mesh.vertices();

    // 1. f32 bounding box of the file's vertices; its centre in f64.
    let mut lo = [f32::MAX; 3];
    let mut hi = [f32::MIN; 3];
    for v in verts {
        let p = [v.x as f32, v.y as f32, v.z as f32];
        for a in 0..3 {
            lo[a] = lo[a].min(p[a]);
            hi[a] = hi[a].max(p[a]);
        }
    }
    let mut vo = [0.0f64; 3];
    for a in 0..3 {
        vo[a] = (lo[a] as f64 + hi[a] as f64) / 2.0;
    }
    let c32 = [vo[0] as f32, vo[1] as f32, vo[2] as f32];
    // translate(-(float)shift): v + (-c) in f32.
    let local: Vec<[f32; 3]> = verts
        .iter()
        .map(|v| {
            [
                v.x as f32 + (-c32[0]),
                v.y as f32 + (-c32[1]),
                v.z as f32 + (-c32[2]),
            ]
        })
        .collect();

    // f64 bounding box of `translation * v.cast<double>()`.
    let bbox = |t: &[f64; 3]| -> ([f64; 3], [f64; 3]) {
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        for p in &local {
            for a in 0..3 {
                let x = p[a] as f64 + t[a];
                lo[a] = lo[a].min(x);
                hi[a] = hi[a].max(x);
            }
        }
        (lo, hi)
    };

    // 2. center_around_origin(false), center_around_origin().
    for _ in 0..2 {
        let (lo, hi) = bbox(&vo);
        for a in 0..3 {
            let shift = -((lo[a] + hi[a]) / 2.0);
            vo[a] += shift;
        }
    }

    // 3. ensure_on_bed: z_offset = -get_min_z(); the instance offset was zero.
    let (lo, hi) = bbox(&vo);
    let min_z = lo[2] + 0.0;
    let z_offset = -min_z;
    let inst_z = if z_offset != 0.0 { 0.0 + z_offset } else { 0.0 };

    // 4./5. The instance at the bed centre; its shift truncates.
    let (bed_x, bed_y) = instance_xy;
    let mut shift = ((bed_x / sf) as i64, (bed_y / sf) as i64);

    // 6. m_center_offset from raw_bounding_box (instance matrix without its
    //    translation, so the box above), added to the shift.
    let co = (
        (((lo[0] + hi[0]) / 2.0) / sf) as i64,
        (((lo[1] + hi[1]) / 2.0) / sf) as i64,
    );
    shift.0 += co.0;
    shift.1 += co.1;

    // trafo_centered() * volume.get_matrix(): pure translations.
    let tx = vo[0] + (-(co.0 as f64 * sf));
    let ty = vo[1] + (-(co.1 as f64 * sf));
    let tz = vo[2] + inst_z;
    let trafo16 = [
        1.0, 0.0, 0.0, tx,
        0.0, 1.0, 0.0, ty,
        0.0, 0.0, 1.0, tz,
        0.0, 0.0, 0.0, 1.0,
    ];
    let center_mm = (shift.0 as f64 * sf, shift.1 as f64 * sf);

    let tris: Vec<crate::triangle_mesh::Triangle> = (0..mesh.triangle_count())
        .map(|i| {
            let idx = mesh.triangle_indices(i);
            crate::triangle_mesh::Triangle::new(idx[0], idx[1], idx[2])
        })
        .collect();
    let local_mesh = TriangleMesh::from_parts(
        local
            .iter()
            .map(|p| Point3F { x: p[0] as f64, y: p[1] as f64, z: p[2] as f64 })
            .collect(),
        tris.clone(),
    );
    let placed_mesh = TriangleMesh::from_parts(
        local
            .iter()
            .map(|p| Point3F {
                x: p[0] as f64 + tx + center_mm.0,
                y: p[1] as f64 + ty + center_mm.1,
                z: p[2] as f64 + tz,
            })
            .collect(),
        tris,
    );

    DesktopPlacement {
        local_mesh,
        trafo16,
        shift,
        center_mm,
        placed_mesh,
        volume_offset: vo,
        object_translation: [-(co.0 as f64 * sf), -(co.1 as f64 * sf), inst_z],
        instance_xy,
        compensated_trafo: None,
        instance_trafo: None,
        turned: None,
        print_volume_state: crate::model::ModelInstanceEPrintVolumeState::ModelInstancePvsInside,
    }
}

/// Slice a 3MF model file to G-code using the Rust engine.
///
/// Unlike [`slice_to_gcode`] (STL, which needs an explicit BambuStudio settings
/// JSON), a BambuStudio 3MF carries its own `Metadata/project_settings.config`.
/// This entrypoint reads that embedded config (or an explicit `settings_override`
/// when one is supplied) and slices the merged mesh.
///
/// This mirrors the internal `slicer-cli` binary's proven 3MF slice path so the
/// in-process host (`helio-slicer-cli --engine rust`) and the standalone binary
/// produce identical G-code.
///
/// The geometry loader merges objects. The shared region can carry the
/// wall, sparse and solid filament assignments common to every part.
/// Distinct assignments between parts require separate slicing regions.
///
////// * `input` — path to a `.3mf` file.
/// * `settings_override` — optional BambuStudio settings JSON that takes
///   precedence over the 3MF's embedded config.
/// * `output` — path to write the generated G-code to.
pub fn slice_3mf_to_gcode(
    input: &Path,
    settings_override: Option<&Path>,
    output: &Path,
) -> Result<()> {
    slice_3mf_to_gcode_with_legacy_gcode(input, settings_override, output, LegacyGcode::Normalize)
}

/// Slice a 3MF with the caller's per-job G-code template policy.
pub fn slice_3mf_to_gcode_with_legacy_gcode(
    input: &Path, settings_override: Option<&Path>, output: &Path, legacy_gcode: LegacyGcode<'_>,
) -> Result<()> {
    slice_3mf_to_gcode_with_overrides(input, settings_override, output, legacy_gcode, None)
}

pub fn slice_3mf_to_gcode_with_overrides(
    input: &Path, settings_override: Option<&Path>, output: &Path, legacy_gcode: LegacyGcode<'_>, overrides: Option<&SliceOverrides<'_>>,
) -> Result<()> {
    slice_3mf_to_gcode_with_cli_overrides(input, settings_override, output, legacy_gcode, overrides, None)
}

pub fn slice_3mf_to_gcode_with_cli_overrides(
    input: &Path, settings_override: Option<&Path>, output: &Path, legacy_gcode: LegacyGcode<'_>, overrides: Option<&SliceOverrides<'_>>,
    nozzle: Option<&NozzleOverride<'_>>,
) -> Result<()> {
    slice_3mf_to_gcode_with_job_settings(input, settings_override, output, legacy_gcode,
        CliJobSettings { overrides, nozzle, ..Default::default() })
}

pub fn slice_3mf_to_gcode_with_job_settings(
    input: &Path, settings_override: Option<&Path>, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>,
) -> Result<()> {
    slice_3mf_to_gcode_for_cli(input, settings_override, output, legacy_gcode, job, false)
}

pub fn slice_3mf_to_gcode_for_cli(
    input: &Path, settings_override: Option<&Path>, output: &Path, legacy_gcode: LegacyGcode<'_>, job: CliJobSettings<'_>, verbose: bool,
) -> Result<()> {
    let CliJobSettings { overrides, nozzle, no_check, .. } = job;
    info!("Slicing 3MF (in-process): {:?}", input);
    // Gate PROJECT_WITHOUT_PRINTABLE_ITEMS (faithful): a project whose items are all unprintable is loaded like every other one, and
    // the load says what it says. `=0`: it is refused before.
    let project = project::takes(input, settings_override, &job)?;
    // R1045 THREEMF_UNPRINTABLE_ITEMS: a build of unprintable items only gives the pin a Print without objects, whose
    // export fails (GCode.cpp 2812-2814, 2828-2830). FIDELITY-NOTE: reported here, before the settings are read; the pin reports
    // it after them, so a file whose settings the pin refuses first is not told apart.
    if !(project && crate::faithful_gate("PROJECT_WITHOUT_PRINTABLE_ITEMS"))
        && crate::faithful_gate("THREEMF_UNPRINTABLE_ITEMS")
        && threemf_every_item_unprintable(input)
    {
        return Err(anyhow::Error::new(ExportSlicingError {
            kind: "N6Slic3r12SlicingErrorE",
            message: "No object can be printed. Maybe too small".to_owned(),
        }));
    }
    if project {
        return project::slice_project(input, settings_override, output, legacy_gcode, job, verbose);
    }

    // Load the merged mesh + embedded settings + per-instance identify_ids.
    info!("Loading 3MF...");
    // R1041 THREEMF_SEVERAL_OBJECTS (faithful): a project of several plain objects that the merged load refuses
    // (model parts, several build items) is sliced as the pin slices it, one PrintObject per build item
    // (bbs_3mf.cpp `_load_model_from_file`, one ModelObject each): the first item through the path below, the
    // others through `threemf_extra_print_object`.
    let (mut extra_items, own_settings, object_parts) = threemf_several_plain_items(input);
    let own_settings_any = own_settings.iter().any(|keys| !keys.is_empty()) || object_parts.contains(&true);
    // R1044 THREEMF_OBJECT_PARTS: each further item's bed drop, for its own plan's frame (the first item's is the
    // merged path's `-mesh.bounding_box().min.z`).
    let extra_bed_shifts: Vec<f64> = extra_items.iter_mut().map(|item| -item.mesh.bounding_box().min.z).collect();
    let mut extra_plans: Vec<Option<crate::print_object_slice::ModelGeometryRegions>> = Vec::new();
    let several_objects = !extra_items.is_empty();
    let (loaded, scoped) = load_3mf_model_items(input, true, several_objects)
        .with_context(|| format!("Failed to load 3MF: {:?}", input))?;
    let Loaded3mf {
        mut mesh,
        settings_json: embedded_settings,
        identify_ids,
        mmu_facets,
        seam_facets,
        fuzzy_skin_facets,
        negative_mesh,
        paint_segments,
        paint_raw_vertices,
        paint_instance_matrix,
        negative_segments,
    } = loaded;
    // R1024 (gate THREEMF_FOREIGN_VENDOR_DEFAULTS): a 3MF another program wrote is read without its
    // project settings (bbs_3mf.cpp 2261-2271, 2322-2325), so the slice runs on the full print
    // config's defaults, the flat config slicer_cli falls back to (main.cpp 9411-9431). The root CLI
    // reports FlatThreeMfConfigFallback (src/engine_cli.rs).
    let embedded_settings = if settings_override.is_none()
        && embedded_settings.is_some()
        && crate::faithful_gate("THREEMF_FOREIGN_VENDOR_DEFAULTS")
        && !threemf_settings_are_read(input)?
    {
        Some(full_print_config_defaults_json()?)
    } else {
        embedded_settings
    };
    info!("Loaded {} triangles", mesh.triangle_count());
    // R703 — negative volumes are loaded but NOT yet subtracted; the per-layer
    // `diff_ex` that mirrors C++ `slices_to_regions` (:403-421) is the next step.
    // Reported here so the load side is verifiable on its own.
    if negative_mesh.triangle_count() > 0 {
        info!(
            "Loaded {} negative-volume triangles (not yet subtracted)",
            negative_mesh.triangle_count()
        );
    }
    // Painted multi-material: decode the annotation over the merged mesh to
    // learn which extruder slots are painted (campaign B layer 3). The painted
    // regions are declared on the Print below; splitting the layer surfaces
    // into them (apply_mm_segmentation, layer 4) is not wired yet, so the
    // toolpaths are still single-material.
    // Painted-MMU decode happens AFTER bed-centering below so the extracted
    // sub-meshes share the sliced mesh's frame (layer zs / XY).

    // Settings source: an explicit override wins, else the 3MF's embedded config.
    let external_settings;
    let settings_str = if let Some(path) = settings_override {
        info!("Loading BambuStudio settings from {:?}", path);
        external_settings = fs::read_to_string(path).with_context(|| format!("Failed to read settings: {:?}", path))?;
        external_settings.as_str()
    } else if let Some(embedded) = embedded_settings.as_deref() {
        info!("Using settings embedded in the 3MF");
        embedded
    } else {
        anyhow::bail!(
            "3MF {:?} has no embedded Metadata/project_settings.config and no \
             settings override was provided",
            input
        );
    };

    let mut settings_value: serde_json::Value =
        serde_json::from_str(settings_str).with_context(|| "Failed to parse 3MF settings JSON")?;
    // A settings file over the project is read with load_from_json (its fallbacks); the project's
    // own settings, as slicer_cli prints them, keep the optional fan's keys as saved.
    if settings_override.is_some() && crate::faithful_gate("CONFIG_LOAD_FROM_JSON_FAN_FALLBACK") {
        apply_load_from_json_fan_fallbacks(&mut settings_value);
    }
    let mut imported = None;
    if crate::faithful_gate("EXPORT_EXTRUSION_MODE") {
        let requested = settings_value.get(EXTRUSION_MODE);
        let external = settings_override.and_then(|path| external_extrusion_mode(path, requested?));
        // main.cpp 9550–9581 overlays the settings file on the project's config.
        // Inspect the saved option only if the file didn't set it.
        let needs_project = external.is_none() && if settings_override.is_some() {
            #[derive(serde::Deserialize)]
            struct SavedMode { use_relative_e_distances: Option<serde_json::Value> }
            embedded_settings.as_deref().and_then(|s| serde_json::from_str::<SavedMode>(s).ok())
                .is_some_and(|saved| project_can_select_absolute(saved.use_relative_e_distances.as_ref()))
        } else {
            project_can_select_absolute(requested)
        };
        let relative = if needs_project {
            use crate::config::ConfigOptionResolver;
            let loaded = load_bbs_model_and_config(input)?;
            let mode = loaded.config.option(EXTRUSION_MODE).map(|o| o.get_bool()).transpose()?.unwrap_or(true);
            imported = Some(loaded);
            mode
        } else {
            external.unwrap_or(true)
        };
        if requested.is_some() || !relative {
            settings_value[EXTRUSION_MODE] = u8::from(relative).to_string().into();
        }
    }
    // main.cpp:9438-9593: the check of the settings' values before anything slices (FRONT_END_CONFIG_VALIDATE_PIN).
    if nozzle.is_some() || (crate::faithful_gate("PROJECT_PRINTER_PROFILE") && settings_override.is_some()) {
        resolve_project_printer(input, settings_override, embedded_settings.as_deref(), &mut settings_value, imported.as_ref().map(|loaded| &loaded.config))?;
    }
    let map_gate = crate::engine::engine().front_end_maps_filaments_to_nozzles() && crate::faithful_gate("EXPLICIT_NOZZLE_MAPPING") && crate::faithful_gate("PLATE_FILAMENT_ROUTING");
    let supplied = map_gate && settings_override.is_some() && read_external_nozzle_map(&mut settings_value);
    let file_states_plate = settings_value.get("curr_bed_type").is_some();
    let parent = job.apply_file_parent(settings_override, &mut settings_value)?;
    // main.cpp 9716-9717: a geometry-only 3MF (no project settings) takes its
    // plate as an STL does.
    if embedded_settings.is_none() {
        apply_printer_default_plate(&job, file_states_plate, &mut settings_value);
    }
    let mut config = checked_job_config(&mut settings_value, overrides, nozzle)?;
    // main.cpp 10069-10187 for a project, over the settings as merged. A
    // settings file names another printer only as a machine file
    // (cli_load_settings.cpp 686-691); that printer change (machine_switch,
    // fit_project_nozzles_to_printer, cli_load_settings.cpp 1158-1180) is not
    // wired, so such a run is left as it was.
    let printer_change = settings_override.is_some() && {
        let doc: Option<serde_json::Value> = serde_json::from_str(settings_str).ok();
        let text = |doc: Option<&serde_json::Value>, key: &str| doc.and_then(|d| d.get(key)?.as_str()).unwrap_or_default().to_owned();
        let saved: Option<serde_json::Value> = embedded_settings.as_deref().and_then(|s| serde_json::from_str(s).ok());
        text(doc.as_ref(), "type") == "machine" && !text(doc.as_ref(), "name").is_empty()
            && text(doc.as_ref(), "name") != text(saved.as_ref(), "printer_settings_id")
    };
    if !printer_change && crate::faithful_gate("CLI_SETTINGS_NOZZLE_STATS") {
        // A geometry-only 3MF has no project facts, as an STL.
        settle_extruder_nozzle_stats(&mut config, &mut settings_value, embedded_settings.is_some(), overrides)?;
    }
    if nozzle.is_none() {
        apply_installed_nozzle_diameters(&mut config, &mut settings_value)?;
    }
    // main.cpp 10430-10518. Until slicing selects individual plates, only a
    // single imported plate gives the merged model a unique physical map.
    let multi_extruder = crate::gcode::wipe_tower::cfg_floats(&config, "nozzle_diameter").len() > 1;
    if crate::engine::engine().front_end_maps_filaments_to_nozzles() && crate::faithful_gate("PLATE_FILAMENT_ROUTING") && multi_extruder {
        if imported.is_none() {
            imported = Some(load_bbs_model_and_config(input)?);
        }
        if let Some(ImportedProject { model, plates, .. }) = imported.as_ref() {
            if let [plate] = plates.as_slice() {
                let manual = plate_filament_map::apply_plate_filament_map(plate, &mut config, false)?;
                let count = crate::g_code::front_end_project_filament_count(&config);
                crate::g_code::front_end_align_per_filament_maps(&mut config, count);
                if map_gate {
                    plate_filament_map::finish_nozzle_mapping(&mut config, supplied, manual, verbose)?;
                }
                plate_filament_map::publish_maps(&config, &mut settings_value)?;
                plate_filament_map::check_plate_extruders(&config, model, plate.plate_index)?;
            }
        }
    } else if map_gate && verbose {
        // One physical extruder cannot yield a cross-nozzle derivation.
        plate_filament_map::finish_nozzle_mapping(&mut config, supplied, false, verbose)?;
    }
    legacy_gcode.apply(&mut settings_value);
    // PrintApply.cpp 1017 and 1649: `is_mm_painted = num_extruders > 1 && any volume is_mm_painted()`,
    // with `num_extruders = m_config.filament_diameter.size()`. A print of one filament does not read
    // the multi-material paint: a painted 3MF from another program, sliced on the defaults
    // (THREEMF_FOREIGN_VENDOR_DEFAULTS), comes out in one colour.
    // R1024 gate MM_PAINT_NEEDS_TWO_FILAMENTS (faithful; `=0` keeps the paint whatever the count).
    let mmu_facets = if crate::faithful_gate("MM_PAINT_NEEDS_TWO_FILAMENTS")
        && !mmu_facets.is_empty()
        && settings_value["filament_diameter"].as_array().map_or(1, |values| values.len()) <= 1
    {
        FacetsAnnotation::default()
    } else {
        mmu_facets
    };
    let needs_scarf = crate::faithful_gate("PRINT_APPLY_SCARF_SEAM")
        && (scoped.scarf || profile_can_enable_scarf(&config) || config.opt_bool("has_scarf_joint_seam"));
    // Validate global role assignments against the actual imported model as
    // well: a range, plate tool change or part may select a different tool.
    let route_features = crate::faithful_gate("FEATURE_FILAMENT_ORDER")
        && crate::faithful_gate("SCOPED_MODEL_FILAMENT")
        && crate::faithful_gate("REGION_CONFIG_WALL_FILAMENT")
        && crate::faithful_gate("REGION_CONFIG_INFILL_FILAMENTS")
        && crate::faithful_gate("REGION_CONFIG_FILAMENT_CLAMP");
    let global_slots = FEATURE_FILAMENT_KEYS.map(|key| config.opt_int(key).max(1));
    let separate_roles = global_slots.iter().any(|&slot| slot != global_slots[0]);
    let own_painted_regions = !crate::engine::engine().painted_regions_of_every_filament();
    let reads_model = mmu_facets.is_empty() || crate::engine::engine().painted_objects_read_the_model();
    let needs_filament = (scoped.filament || (route_features && separate_roles)) && reads_model
        && ["filament_diameter", "filament_colour"].iter().any(|key|
            settings_value[*key].as_array().is_some_and(|values| values.len() > 1));
    // R1022 (gate LIVE_OBJECT_LAYER_HEIGHTS): an object's own layer height,
    // height ranges and variable layer height profile (PrintObjectSlice.cpp
    // 1099-1109).
    let mut object_layering = None;
    if scoped.layering {
        if imported.is_none() {
            imported = Some(load_bbs_model_and_config(input)?);
        }
        if let Some(ImportedProject { model, .. }) = imported.as_mut() {
            fill_range_layer_heights(model, &config);
            let bbox = mesh.bounding_box();
            object_layering = object_layers_as_the_pin_lays(model, &config, bbox.max.z - bbox.min.z);
        }
    }
    // R1024 (gate LIVE_BRIM_PIN): the project's Model for the pin's brim (Print.cpp 2749-2760), as on
    // the STL path. The live 3MF path slices one merged object, so only a model of one object.
    let live_brim_model = if crate::faithful_gate("LIVE_BRIM_PIN") && reads_model {
        if imported.is_none() {
            imported = Some(load_bbs_model_and_config(input)?);
        }
        imported.as_ref().map(|project| threemf_model_for_print(&project.model))
            .filter(|model| model.objects.len() == 1 || several_objects)
    } else {
        None
    };
    // R1025 (gate TREE_SUPPORT_ORGANIC_PIN): the project's Model for the support step (the tree support
    // types run on a faithful Print made from it, print.rs), as the STL path hands over its own.
    let support_model = if crate::faithful_gate("TREE_SUPPORT_ORGANIC_PIN") && reads_model && settings_ask_tree_support(&settings_value) {
        if imported.is_none() {
            imported = Some(load_bbs_model_and_config(input)?);
        }
        imported.as_ref().map(|project| threemf_model_for_print(&project.model))
            .filter(|model| model.objects.len() == 1 || several_objects)
    } else {
        None
    };
    // R1027 (gate LIVE_PRINT_EXTRUDERS): the project's Model, paint included, for the live
    // Print::extruders() (Print.cpp 481-576), which the header reads for one temperature line per
    // extruder (GCode.cpp; START_TEMPERATURES_PIN).
    let extruders_model = if crate::faithful_gate("LIVE_PRINT_EXTRUDERS") {
        if imported.is_none() {
            imported = Some(load_bbs_model_and_config(input)?);
        }
        imported.as_ref().map(|project| threemf_model_for_print(&project.model))
    } else {
        None
    };
    let mut model_slots = None;
    let mut model_walls = None;
    let mut geometry_regions = None;
    apply_belt_tilt(&mut settings_value, &config);
    if needs_scarf || needs_filament || scoped.region_geometry {
        let ImportedProject { model, config: embedded, .. } = match imported { Some(loaded) => loaded, None => load_bbs_model_and_config(input)? };
        let full = normalized_model_config(if settings_override.is_some() {
            config
        } else {
            let mut base = crate::print_config::config_def::full_print_config_of(&embedded)?;
            if let Some(overrides) = overrides {
                use crate::config::ConfigBase;
                for (key, value) in overrides.values {
                    if matches!(key.as_str(), "bed_temperature" | TEMP_FLAG) {
                        apply_cli_temperature(&mut base, key, value)?;
                    } else {
                        base.set_deserialize_strict(key, value, false)?;
                    }
                }
            }
            if let Some(nozzle) = nozzle { apply_command_line_nozzle(&mut base, nozzle.given); }
            base
        })?;
        if needs_scarf {
            apply_model_scarf_flag(&mut settings_value, &full, &model);
        }
        if scoped.region_geometry {
            model_walls = common_model_wall_loops(&model, &full);
        }
        if needs_filament {
            model_slots = common_model_feature_slots(&model, &full);
            if model_slots.is_some_and(|[wall, sparse, solid]| wall != sparse || wall != solid)
                && (crate::filament_mixer::filament_is_mixed(&full).contains(&true)
                    || model.plates_custom_gcodes.values().any(|plate| {
                        plate.gcodes.iter().any(|item| item.gcode_type == crate::custom_g_code::Type::ToolChange)
                    }))
            {
                model_slots = None;
            }
        }
        // R1043: with several objects of their own settings each object's regions come from its own keys
        // (threemf_object_configs), not from one plan over the merged model.
        if scoped.region_geometry && crate::faithful_gate("MODEL_GEOMETRY_REGIONS") && mmu_facets.is_empty() && !own_settings_any {
            geometry_regions = crate::print_object_slice::ModelGeometryRegions::new(model, full, -mesh.bounding_box().min.z);
        } else if object_parts.contains(&true)
            && crate::faithful_gate("MODEL_GEOMETRY_REGIONS")
            && model.objects.len() == 1 + extra_items.len()
        {
            // R1044 THREEMF_OBJECT_PARTS: one plan per object with parts, over a Model of that object alone, in the
            // frame of its own live PrintObject (the build's order is the Model's).
            let plan_of = |k: usize, bed_shift: f64| {
                if !object_parts.get(k).copied().unwrap_or(false) {
                    return None;
                }
                let mut alone = model.clone();
                alone.objects = vec![model.objects[k].clone()];
                crate::print_object_slice::ModelGeometryRegions::new(alone, full.clone(), bed_shift)
            };
            let first = plan_of(0, -mesh.bounding_box().min.z);
            extra_plans = (1..model.objects.len()).map(|k| plan_of(k, extra_bed_shifts[k - 1])).collect();
            geometry_regions = first;
        }
    }
    if crate::engine::engine().front_end_disables_unused_prime_tower() && crate::faithful_gate("CLI_PRIME_TOWER_WITHOUT_MULTI_MATERIAL") {
        disable_prime_tower_without_multi_material(&mut settings_value, overrides);
    }
    if crate::faithful_gate("SINGLE_NOZZLE_PUBLISHED_NOZZLE_MAP") {
        publish_single_nozzle_map(&mut settings_value);
    }
    // R1036 (faithful PRINT_APPLY_SINGLE_DIAMETER_MAP_CLEAR): Print::apply's normalize_fdm_1 on its copy of the config.
    let map_before_print_apply = if crate::faithful_gate("PRINT_APPLY_SINGLE_DIAMETER_MAP_CLEAR") {
        clear_single_diameter_map_as_print_apply(&mut settings_value)
    } else {
        None
    };
    // R1042 THREEMF_CONFIG_OVER_PROJECT (faithful): main.cpp loads `--config` with load_json_config into the config the
    // project already filled (9548-9582: `load_profile(...)` over `config`), so a key the settings file does not state
    // keeps the project's value (the project's `extruder_nozzle_stats_new`, say). Added after the steps that read what
    // the file itself states (the nozzle map's provenance, the plate, the printer), as load_json_config learns those
    // from the file while it loads it; `=0`, the settings file alone.
    if settings_override.is_some() && crate::faithful_gate("THREEMF_CONFIG_OVER_PROJECT") {
        if let (Some(serde_json::Value::Object(project)), Some(map)) = (
            embedded_settings.as_deref().and_then(|s| serde_json::from_str::<serde_json::Value>(s).ok()),
            settings_value.as_object_mut(),
        ) {
            for (key, value) in project {
                map.entry(key).or_insert(value);
            }
        }
    }
    let config_block_settings_json = config_block_settings_before_patch(&settings_value);
    let project_model = live_brim_model.as_ref().or(extruders_model.as_ref());
    settings_before_print_apply(
        &mut settings_value,
        &crate::engine::FrontEndJob {
            model: project_model,
            placed_model: None,
            plate_prints_by_object: None,
            objects: project_model.map_or(1, |model| model.objects.len()),
            model_file: false,
            tower_given: overrides.is_some_and(|o| o.values.contains_key("wipe_tower_x") || o.values.contains_key("wipe_tower_y")),
            arranged: false,
            plate_index: 0,
            plate_id: 0,
            filament_volume_type_given: overrides.is_some_and(|o| o.values.contains_key("filament_volume_type")),
        },
    )?;
    let raw_settings_json = Some(settings_value.clone());
    let shrinkage = ShrinkageCompensation::of_print(live_brim_model.as_ref().or(extruders_model.as_ref()), raw_settings_json.as_ref());
    let (mut print_config, mut object_config, mut region_config) = load_bambustudio_settings(&settings_value)?;
    // R1024 (gate LIVE_BRIM_PIN, with the project's Model): an auto_brim keeps its width, as on the
    // STL path (PrintObject::has_brim, Print.cpp 752-755; Brim.cpp works the width out).
    if live_brim_model.is_some()
        && settings_value.get("brim_type").and_then(|v| v.as_str()).unwrap_or("auto_brim") == "auto_brim"
    {
        if let Some(width) = settings_value.get("brim_width").and_then(|v| v.as_str()).and_then(|w| w.parse::<f64>().ok()) {
            print_config.brim_width = width;
        }
    }
    // PrintApply.cpp object_config_from_model_object: the object's own layer height.
    if let Some((layer_height, _)) = object_layering.as_ref() {
        object_config.layer_height = *layer_height;
    }
    if let Some(walls) = model_walls {
        region_config.perimeters = walls;
        region_config.engine_options.set_deserialize("wall_loops", &walls.to_string());
    }
    let route_features = route_features && !print_config.flush_into_objects
        && !object_config.enable_support && object_config.enforce_support_layers == 0
        && object_config.raft_layers == 0;
    let num_total_filaments = print_config.engine_options.num_total_filaments(print_config.num_filaments());
    let model_slots = model_slots.filter(|slots| slots.iter().all(|&slot| slot <= num_total_filaments));
    if let Some([wall, sparse, solid]) = model_slots {
        if route_features || (wall == sparse && wall == solid) {
            region_config.wall_filament = wall;
            region_config.sparse_infill_filament = sparse;
            region_config.solid_infill_filament = solid;
            for (key, slot) in [("wall_filament", wall), ("sparse_infill_filament", sparse), ("solid_infill_filament", solid)] {
                region_config.engine_options.set_deserialize(key, &slot.to_string());
            }
        }
    }

    // Drop the model onto the bed surface (Z=0), and XY-center it on the bed.
    //
    // R430/R447 — the XY centering was WRONG for parity and is now GONE. C++ `slicer_cli` honours the placement baked into
    // the 3MF's build-item / component transforms and the plate origin; it does
    // not re-center (auto-centering is GUI behavior — the same trap the bare-STL
    // path above documents). Measured on Majora: with centering the rust
    // toolpaths sit (+4.20, -15.14) mm off C++ while the object size matches to
    // 0.04% (a pure translation), which collapses the per-layer silhouette IoU;
    // with `THREEMF_NO_CENTER=1` the extrusion bbox matches C++ EXACTLY
    // (center delta 0.000/0.001) and wall-line IoU jumps 6.97% -> 95.42%.
    //
    // This was gated until R447: dropping the centering used to break painted
    // segmentation (painted_cube fell from 50 tool changes to 0). That turned out
    // to be an unrelated EdgeGrid bug — our `create_from_contours` reset the bbox
    // instead of merging into the pre-set one (C++ EdgeGrid.cpp:145-151), so a
    // painted line on the object's own silhouette fell outside the grid and was
    // clipped away. With that fixed, no-centering is unconditional.
    {
        let bbox = mesh.bounding_box();
        let dz = -bbox.min.z;
        mesh.translate(Point3F { x: 0.0, y: 0.0, z: dz });
        info!(
            "Placed model on bed surface: dz={:.3} (no XY centering, matching C++ slicer_cli)",
            dz
        );
    }

    // Decode the painted-MMU annotation over the (now bed-centered) mesh:
    // which extruder slots are painted + one sub-mesh per painted slot
    // (C++: ModelVolume::mmu_segmentation_facets → get_facets, MMS.cpp:2226).
    let mut painting_extruders: Vec<u8> = Vec::new();
    let mut painted_submeshes: Vec<(u8, crate::normal_utils::indexed_triangle_set)> = Vec::new();
    let mut painted_submeshes_strict: Vec<(u8, crate::normal_utils::indexed_triangle_set)> =
        Vec::new();
    // R786/R787 (gate MMS_PAINT_FRAME) — rebuild the mesh vertices the way
    // NATIVE's painted-facet projection sees them (MMS.cpp:2303):
    //   tr = Transform3f(print_object.trafo() * volume.get_matrix())
    //   facet[p] = tr * volume_local_vertex
    // where trafo() = instance matrix with the XY translation ZEROED
    // (PrintApply.cpp:148-152; Z translation kept) and the placement rides
    // center_offset = Point::new_scale(raw_bounding_box().center().xy)
    // (PrintObject.cpp:88, Model.cpp:1559-73: bbox over MODEL parts under the
    // fully-untranslated instance matrix ∘ volume matrix), subtracted from the
    // scaled painted-line ints (MMS.cpp:2373). The eigen shim applies the exact
    // f32 affine (rotation matmul = the R85 wall); paint_frame_offset carries
    // the integer center_offset to the projection.
    let mut paint_frame_offset: Option<(i64, i64)> = None;
    let mut instance_shift: Option<(i64, i64)> = None;
    let mut paint_tb_trafo: Option<[f64; 16]> = None;
    let mut paint_tc: Option<[f64; 12]> = None;
    let mut paint_trafo_z: Option<f64> = None;
    let mut instance_trafo: Option<[f64; 12]> = None;
    // R1025 (gate THREEMF_OBJECT_FRAME): the object's frame as the pin's importer leaves it, for the
    // painted and the unpainted path alike. bbs_3mf.cpp 5752-5753 adds each volume with
    // `modify_to_center_geometry`: ModelVolume::center_geometry_after_creation (Model.cpp 3513-3529)
    // moves the mesh by minus the centre of its bounding box (in float) and the volume by plus it,
    // unless the centre is exactly zero (`isApprox(Zero)`); bbs_3mf.cpp 2637-2657 then moves a single
    // volume's offset into the instances. The slice runs in that frame (PrintApply.cpp 148-152) and
    // the G-code adds `shift = new_scale(offset) + center_offset` (PrintApply.cpp 150, PrintObject.cpp
    // 94, 114), which the frame block below computes from these inputs.
    let object_frame = crate::faithful_gate("THREEMF_OBJECT_FRAME")
        && paint_segments.len() == 1
        && paint_segments[0].0 == 0
        && paint_raw_vertices.len() == mesh.vertices().len();
    let (paint_raw_vertices, paint_segments, paint_instance_matrix) = if object_frame {
        let mut vertices = paint_raw_vertices;
        let mut segments = paint_segments;
        let mut instance = paint_instance_matrix;
        // TriangleMesh::bounding_box over the float vertices, BoundingBoxf3::center.
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for v in &vertices {
            for (k, c) in [v.x as f32 as f64, v.y as f32 as f64, v.z as f32 as f64].into_iter().enumerate() {
                lo[k] = lo[k].min(c);
                hi[k] = hi[k].max(c);
            }
        }
        let shift = [(lo[0] + hi[0]) / 2., (lo[1] + hi[1]) / 2., (lo[2] + hi[2]) / 2.];
        if shift != [0., 0., 0.] {
            let d = [-(shift[0] as f32), -(shift[1] as f32), -(shift[2] as f32)];
            for v in vertices.iter_mut() {
                v.x = (v.x as f32 + d[0]) as f64;
                v.y = (v.y as f32 + d[1]) as f64;
                v.z = (v.z as f32 + d[2]) as f64;
            }
            for k in 0..3 {
                segments[0].2[9 + k] += shift[k];
            }
        }
        // bbs_3mf.cpp 2641-2657 (one volume): the instance takes the world offset of the volume.
        let vol = segments[0].2;
        let world = [
            instance[0] * vol[9] + instance[1] * vol[10] + instance[2] * vol[11] + instance[9],
            instance[3] * vol[9] + instance[4] * vol[10] + instance[5] * vol[11] + instance[10],
            instance[6] * vol[9] + instance[7] * vol[10] + instance[8] * vol[11] + instance[11],
        ];
        let inst = [instance[9], instance[10], instance[11]];
        let norm = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let diff = [world[0] - inst[0], world[1] - inst[1], world[2] - inst[2]];
        // Only for an object of one volume: negative volumes count (`o->volumes.size() == 1`), and so do modifiers
        // (R1046 THREEMF_FRAME_ALL_VOLUMES).
        let one_volume = !crate::faithful_gate("THREEMF_FRAME_ALL_VOLUMES")
            || threemf_build_item_volume_counts(input).first().copied().flatten().map_or(true, |n| n == 1);
        if negative_segments.is_empty() && one_volume && norm(diff) > 1e-12 * norm(world).min(norm(inst)) {
            instance[9] = world[0];
            instance[10] = world[1];
            instance[11] = world[2];
            segments[0].2[9] = 0.;
            segments[0].2[10] = 0.;
            segments[0].2[11] = 0.;
        }
        (vertices, segments, instance)
    } else {
        (paint_raw_vertices, paint_segments, paint_instance_matrix)
    };
    let paint_pair: Option<([f64; 16], [f64; 16])> = if crate::faithful_gate("MMS_PAINT_FRAME")
        && (!mmu_facets.is_empty() || object_frame)
        && paint_segments.len() == 1
        && paint_segments[0].0 == 0
        && paint_raw_vertices.len() == mesh.vertices().len()
    {
        // b∘a with translation at [9..12] (a applied first).
        fn compose12(a: &[f64; 12], b: &[f64; 12]) -> [f64; 12] {
            [
                b[0] * a[0] + b[1] * a[3] + b[2] * a[6],
                b[0] * a[1] + b[1] * a[4] + b[2] * a[7],
                b[0] * a[2] + b[1] * a[5] + b[2] * a[8],
                b[3] * a[0] + b[4] * a[3] + b[5] * a[6],
                b[3] * a[1] + b[4] * a[4] + b[5] * a[7],
                b[3] * a[2] + b[4] * a[5] + b[5] * a[8],
                b[6] * a[0] + b[7] * a[3] + b[8] * a[6],
                b[6] * a[1] + b[7] * a[4] + b[8] * a[7],
                b[6] * a[2] + b[7] * a[5] + b[8] * a[8],
                b[0] * a[9] + b[1] * a[10] + b[2] * a[11] + b[9],
                b[3] * a[9] + b[4] * a[10] + b[5] * a[11] + b[10],
                b[6] * a[9] + b[7] * a[10] + b[8] * a[11] + b[11],
            ]
        }
        let b = &paint_instance_matrix;
        // trafo(): XY translation zeroed, Z kept (PrintApply.cpp:151-152).
        let mut b0 = *b;
        b0[9] = 0.0;
        b0[10] = 0.0;
        // raw_bounding_box: instance matrix with NO translation at all
        // (get_matrix(true)) ∘ volume matrix, f64 over the f32-stored verts.
        let mut bnt = b0;
        bnt[11] = 0.0;
        let (mut bxl, mut byl, mut bxh, mut byh) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        // Bed-drop the loader applied to the PLACED mesh (translate to z=0):
        // native keeps trafo()'s Z, so the paint mesh needs the same drop for
        // its layer-z assignment. Derived from the placed (b ∘ vol) min z.
        let mut placed_minz = f64::MAX;
        for &(off, n, ref cvol) in &paint_segments {
            let m = compose12(cvol, &bnt);
            let pm = compose12(cvol, b);
            for v in &paint_raw_vertices[off..off + n] {
                let (x, y, z) = (v.x as f32 as f64, v.y as f32 as f64, v.z as f32 as f64);
                let tx = m[0] * x + m[1] * y + m[2] * z + m[9];
                let ty = m[3] * x + m[4] * y + m[5] * z + m[10];
                bxl = bxl.min(tx);
                bxh = bxh.max(tx);
                byl = byl.min(ty);
                byh = byh.max(ty);
                let pz = pm[6] * x + pm[7] * y + pm[8] * z + pm[11];
                placed_minz = placed_minz.min(pz);
            }
        }
        let mut dz = if placed_minz.is_finite() { -placed_minz } else { 0.0 };
        if let Some(shrinkage) = &shrinkage {
            instance_trafo = Some(b0);
            shrinkage.apply(&mut b0);
            dz *= shrinkage.scale.z;
        }
        let (cx, cy) = ((bxl + bxh) * 0.5, (byl + byh) * 0.5);
        // Point::new_scale = coord_t(val / SCALING_FACTOR): TRUNCATION.
        let ox = (cx / crate::libslic3r::scaling_factor()) as i64;
        let oy = (cy / crate::libslic3r::scaling_factor()) as i64;
        paint_frame_offset = Some((ox, oy));
        // PrintApply.cpp:150 `shift = Point::new_scale(trafo[12], trafo[13])`,
        // then PrintObject.cpp:114 `shift += m_center_offset`.
        instance_shift = Some((
            (b[9] / crate::libslic3r::scaling_factor()) as i64 + ox,
            (b[10] / crate::libslic3r::scaling_factor()) as i64 + oy,
        ));
        if crate::probe_enabled("PFDBG") {
            eprintln!("PFDBG center_offset=({},{}) center=({:.6},{:.6}) dz={:.6}", ox, oy, cx, cy, dz);
        }
        // Native composes the pair IN F32: trafo().cast<float>() * get_matrix()
        // .cast<float>() (MMS.cpp:2303). The bed drop rides trafo()'s Z (native
        // has none; dz reconciles our z=0 frame). Only the pair is exported —
        // the selector runs on the VOLUME-LOCAL mesh (splits happen in local
        // f32, THEN the split verts are transformed, exactly like native).
        let a16: [f64; 16] = [
            b0[0], b0[1], b0[2], b0[9],
            b0[3], b0[4], b0[5], b0[10],
            b0[6], b0[7], b0[8], b0[11] + dz,
            0.0, 0.0, 0.0, 1.0,
        ];
        let c = &paint_segments[0].2;
        let b16: [f64; 16] = [
            c[0], c[1], c[2], c[9],
            c[3], c[4], c[5], c[10],
            c[6], c[7], c[8], c[11],
            0.0, 0.0, 0.0, 1.0,
        ];
        // R788 — topbot volume_trafo = trafo_centered() * get_matrix()
        // (MMS.cpp:1345): trafo_centered = Translate(-unscale(center_offset)) ∘
        // trafo() (Print.hpp:376), composed in f64 like native's Transform3d
        // product; the slab shim then applies prescale ∘ trafo cast to f32
        // (make_trafo_for_slicing) over the LOCAL strict verts with voff 0.
        let mut tc = b0;
        tc[9] -= ox as f64 * crate::libslic3r::scaling_factor();
        tc[10] -= oy as f64 * crate::libslic3r::scaling_factor();
        paint_trafo_z = Some(tc[11]);
        tc[11] += dz;
        if crate::probe_enabled("OCCDBG") {
            eprintln!("OCCDBG-R tc b0z={:e} dz={:e} tc={:?} vol={:?}", b0[11], dz, tc, c);
        }
        let vt = compose12(c, &tc);
        paint_tc = Some(tc);
        paint_tb_trafo = Some([
            vt[0], vt[1], vt[2], vt[9],
            vt[3], vt[4], vt[5], vt[10],
            vt[6], vt[7], vt[8], vt[11],
            0.0, 0.0, 0.0, 1.0,
        ]);
        Some((a16, b16))
    } else {
        None
    };
    // R805 — raw volume-local mesh for exact-frame slicing (SLICE_VOLUME_TRAFO).
    let raw_local_mesh: Option<TriangleMesh> = if paint_pair.is_some() {
        let raw32: Vec<Point3F> = paint_raw_vertices
            .iter()
            .map(|v| Point3F { x: v.x as f32 as f64, y: v.y as f32 as f64, z: v.z as f32 as f64 })
            .collect();
        let tris: Vec<crate::triangle_mesh::Triangle> = (0..mesh.triangle_count())
            .map(|i| {
                let idx = mesh.triangle_indices(i);
                crate::triangle_mesh::Triangle::new(idx[0], idx[1], idx[2])
            })
            .collect();
        Some(TriangleMesh::from_parts(raw32, tris))
    } else {
        None
    };
    if !mmu_facets.is_empty() {
        // R787 — with the paint frame active, the selector operates on the
        // VOLUME-LOCAL mesh (f32 file verts): facet splits are computed in
        // local f32 exactly like native TriangleSelector, and the resulting
        // (possibly split) verts are then pushed through the f32 pair
        // transform — native's split-then-transform order.
        let sel_mesh = if paint_pair.is_some() {
            let raw32: Vec<Point3F> = paint_raw_vertices
                .iter()
                .map(|v| Point3F {
                    x: v.x as f32 as f64,
                    y: v.y as f32 as f64,
                    z: v.z as f32 as f64,
                })
                .collect();
            let tris: Vec<crate::triangle_mesh::Triangle> = (0..mesh.triangle_count())
                .map(|i| {
                    let idx = mesh.triangle_indices(i);
                    crate::triangle_mesh::Triangle::new(idx[0], idx[1], idx[2])
                })
                .collect();
            TriangleMesh::from_parts(raw32, tris)
        } else {
            mesh.clone()
        };
        let paint_transform_its = |its: &mut crate::triangle_mesh::indexed_triangle_set| {
            if let Some((a16, b16)) = &paint_pair {
                let mut flat: Vec<f32> = Vec::with_capacity(its.vertices.len() * 3);
                for v in &its.vertices {
                    flat.push(v.x);
                    flat.push(v.y);
                    flat.push(v.z);
                }
                let out = crate::triangle_mesh_slicer::transform_verts_affine_f32_pair(a16, b16, &flat);
                for (v, ch) in its.vertices.iter_mut().zip(out.chunks_exact(3)) {
                    v.x = ch[0];
                    v.y = ch[1];
                    v.z = ch[2];
                }
            }
        };
        let mut selector = crate::triangle_selector::TriangleSelector::new(sel_mesh, 0.0);
        selector.deserialize(
            &mmu_facets.data,
            false,
            crate::triangle_selector::EnforcerBlockerType::EXTRUDER_MAX,
            crate::triangle_selector::EnforcerBlockerType::NONE,
            crate::triangle_selector::EnforcerBlockerType::NONE,
        );
        for state in selector.used_states() {
            let mut its = selector.get_facets(state);
            if !its.indices.is_empty() {
                paint_transform_its(&mut its);
                painted_submeshes.push((state.0 as u8, its));
            }
        }
        // Ascending-extruder pairing drives the painted region order.
        painting_extruders = painted_submeshes.iter().map(|(e, _)| *e).collect();
        // R768 — strict per-state sub-meshes for top/bottom painted propagation
        // (C++ get_facets_strict over states 0..num_extruders incl. state 0 =
        // the unpainted rest, MMS.cpp:1354-1356).
        for state_i in 0..=(num_total_filaments as u8) {
            let state = crate::triangle_selector::EnforcerBlockerType(state_i as i8);
            let its = selector.get_facets_strict(state);
            if !its.indices.is_empty() {
                // R788 — native keeps strict meshes LOCAL and hands
                // slice_mesh_slabs volume_trafo = trafo_centered() * get_matrix()
                // (MMS.cpp:1345-1355); the tb ctx carries that trafo instead.
                painted_submeshes_strict.push((state_i, its));
            }
        }
        info!(
            "3MF painted multi-material: {} painted facets, extruders {:?} — \
             segmenting per-layer painted regions (Tier-1)",
            mmu_facets.facet_count(),
            painting_extruders
        );
    }

    info!("Creating PrintObject...");
    // R1043 THREEMF_OBJECT_OWN_SETTINGS: the print's region and object configs as the base of every object's own, and
    // the first object's own keys over them (PrintApply.cpp 2214-2263).
    let (base_region_config, base_object_config) = (region_config.clone(), object_config.clone());
    let (region_config, object_config) = match own_settings.first() {
        Some(keys) if !keys.is_empty() => threemf_object_configs(keys, &region_config, &object_config)
            .context("an object's own settings")?,
        _ => (region_config, object_config),
    };
    let mut print_object = PrintObject::with_config(mesh, object_config);
    print_object.object_layers = match &shrinkage {
        Some(shrinkage) => shrinkage.object_layers(0),
        None => object_layering.map(|(_, layers)| layers),
    };
    // The first instance's identify_id drives the `; OBJECT_ID:` comments.
    if let Some(&id) = identify_ids.first() {
        print_object.label_id = id;
    }
    print_object.painted_submeshes = painted_submeshes;
    print_object.paint_frame_offset = paint_frame_offset;
    print_object.instance_shift = instance_shift;
    print_object.paint_tb_trafo = paint_tb_trafo;
    print_object.raw_local_mesh = raw_local_mesh;
    // R805 — negative volumes through the exact per-volume frame.
    print_object.negative_volumes_raw = if let Some(tc) = paint_tc {
        negative_segments
            .iter()
            .map(|(verts, tris, vol_tf)| {
                let raw32: Vec<Point3F> = verts
                    .iter()
                    .map(|v| Point3F { x: v.x as f32 as f64, y: v.y as f32 as f64, z: v.z as f32 as f64 })
                    .collect();
                let tri: Vec<crate::triangle_mesh::Triangle> =
                    tris.iter().map(|t| crate::triangle_mesh::Triangle::new(t[0], t[1], t[2])).collect();
                let vt = compose12_rows(vol_tf, &tc);
                let t16: [f64; 16] = [
                    vt[0], vt[1], vt[2], vt[9],
                    vt[3], vt[4], vt[5], vt[10],
                    vt[6], vt[7], vt[8], vt[11],
                    0.0, 0.0, 0.0, 1.0,
                ];
                (TriangleMesh::from_parts(raw32, tri), t16)
            })
            .collect()
    } else {
        Vec::new()
    };
    // The volumes one by one, for the seam placer's occlusion mesh
    // (SeamPlacer.cpp:577-606): the part with its matrix, the negative volumes
    // with theirs, and trafo_centered().
    if let (Some(tc), Some(local)) = (paint_tc, print_object.raw_local_mesh.as_ref()) {
        let mut volumes: Vec<(TriangleMesh, [f64; 12], bool)> =
            vec![(local.clone(), paint_segments[0].2, false)];
        for (verts, tris, vol_tf) in negative_segments.iter() {
            let raw32: Vec<Point3F> = verts
                .iter()
                .map(|v| Point3F { x: v.x as f32 as f64, y: v.y as f32 as f64, z: v.z as f32 as f64 })
                .collect();
            let tri: Vec<crate::triangle_mesh::Triangle> =
                tris.iter().map(|t| crate::triangle_mesh::Triangle::new(t[0], t[1], t[2])).collect();
            volumes.push((TriangleMesh::from_parts(raw32, tri), *vol_tf, true));
        }
        // `tc` carries the port's bed drop in Z on top of trafo()'s own; the
        // oracle's trafo_centered() has trafo()'s Z alone.
        let mut tc_occlusion = tc;
        tc_occlusion[11] = paint_trafo_z.unwrap_or(tc[11]);
        if !seam_facets.is_empty() {
            print_object.seam_facets = Some(painted_seam(local, &seam_facets, &paint_segments[0].2, &tc_occlusion));
        }
        print_object.occlusion_volumes = Some((volumes, tc_occlusion));
        print_object.instance_trafo = instance_trafo;
    }
    print_object.painted_submeshes_strict = painted_submeshes_strict;
    // Painted fuzzy skin, for an engine that splits the slices by it.
    let reads_fuzzy_paint = crate::engine::engine().apply_fuzzy_skin_segmentation().is_some();
    if reads_fuzzy_paint && !fuzzy_skin_facets.is_empty() {
        let (Some(pair), Some(local)) = (&paint_pair, print_object.raw_local_mesh.as_ref()) else {
            anyhow::bail!(SEVERAL_PAINTED_PARTS);
        };
        print_object.fuzzy_skin_submesh = Some(painted_fuzzy_skin(local, &fuzzy_skin_facets, pair));
    }
    if own_painted_regions && scoped.region_geometry && (!print_object.painted_submeshes.is_empty() || print_object.fuzzy_skin_submesh.is_some()) {
        anyhow::bail!(SEVERAL_PAINTED_PARTS);
    }
    print_object.num_total_filaments = num_total_filaments;
    // R704 — negative volumes travel with the object and are subtracted per
    // layer in PrintObject::slice (gate NEGATIVE_VOLUMES). They are NOT merged
    // into `mesh`: C++ keeps them as separate ModelVolumes and does the
    // subtraction in 2D per layer (slices_to_regions, PrintObjectSlice.cpp:403).
    print_object.set_negative_mesh(negative_mesh);

    // R1030 (gate PLATE_SINGLE_NOZZLE_DIAMETER_REFUSAL): main.cpp 11941-11970, before the plate is validated.
    // The refusal reads slicer_cli's own config, which Print::apply's normalization does not change.
    match &map_before_print_apply {
        Some(map) => {
            let mut front_end = settings_value.clone();
            front_end["filament_diameter_map"] = map.clone();
            check_plate_single_nozzle_diameter(extruders_model.as_ref(), &front_end)?;
        }
        None => check_plate_single_nozzle_diameter(extruders_model.as_ref(), &settings_value)?,
    }
    info!("Creating Print...");
    let mut print = Print::new();
    // main.cpp:1456 — print.apply(model, config). Applies the resolved config +
    // default region config; objects are added separately below.
    let mut live_regions = geometry_regions.as_ref().and_then(|plan| plan.live_configs(&region_config))
        .unwrap_or_default().into_iter();
    let first = live_regions.next().unwrap_or(region_config);
    let split_geometry = !live_regions.as_slice().is_empty();
    let job_filament_count = print_config.num_filaments();
    let filament_options = print_config.engine_options.clone();
    print.apply(print_config, first);
    print.add_geometry_regions(live_regions);
    print.region_filaments_resolved = route_features && model_slots.is_some();
    // Declare one region per painted extruder (PrintApply.cpp:1062-1078 shape)
    // BEFORE add_object so they share into PrintObjectRegions::all_regions.
    // R1028 (gate PAINTED_REGIONS_EVERY_FILAMENT): a painted object gets a painting region for every
    // filament of the job, painted or not (PrintApply.cpp 2132-2139: with more than one filament
    // and a volume carrying mmu_segmentation_facets, painting_extruders = 1..num_extruders), so no
    // layer misses the region of a colour MultiMaterialSegmentation asks about (its assert at
    // MultiMaterialSegmentation.cpp 1572); =0, the painted filaments only.
    // R1047 THREEMF_SEVERAL_PAINTED_OBJECTS: a further object's paint asks for the painting regions too.
    let extra_painted = crate::faithful_gate("THREEMF_SEVERAL_PAINTED_OBJECTS")
        && job_filament_count > 1
        && extra_items.iter().any(|item| !item.mmu_facets.is_empty());
    if (!painting_extruders.is_empty() || extra_painted)
        && job_filament_count > 1
        && crate::faithful_gate("PAINTED_REGIONS_EVERY_FILAMENT")
        && crate::engine::engine().painted_regions_of_every_filament()
    {
        painting_extruders = (1..=job_filament_count.min(u8::MAX as usize) as u8).collect();
    }
    // Every object has the regions of its own paint where they are not those of every filament.
    if own_painted_regions {
        painting_extruders = crate::print_apply::painting_extruders_of_states(&painting_extruders, job_filament_count, &filament_options);
    }
    let plain_region_config = print.get_print_region(0).config().clone();
    if !painting_extruders.is_empty() {
        print.install_painted_regions(&painting_extruders);
    }
    if print_object.fuzzy_skin_submesh.is_some() {
        print_object.fuzzy_skin_painted_regions = print.install_fuzzy_skin_painted_regions();
    }
    // R1048 CLI_CLEARANCE_VIOLATION_EVENT: on the Model the live validation checks (print.rs SEQUENTIAL_CLEARANCE_LIVE).
    // Only for a live print of several objects, the one the live validation checks.
    let clearance_event =
        clearance_violation_event(live_brim_model.as_ref().or(extruders_model.as_ref()), raw_settings_json.as_ref(), several_objects);
    print.set_raw_settings(raw_settings_json);
    print.config_block_settings = config_block_settings_json;
    if let Some(shrinkage) = &shrinkage {
        print.object_shrinkage_compensation = shrinkage.scale;
    }
    print.cli_profile_parent = parent;
    print.cli_fill_density = overrides.and_then(|o| o.fill_density);
    print.cli_bed_temperature = overrides.and_then(|o| o.values.get("bed_temperature")?.parse().ok());
    if let Some(model) = live_brim_model {
        print.set_live_brim_model(model);
    }
    if let Some(model) = support_model {
        // After `apply`, which clears the live Print's model (print.rs).
        print.set_model(model);
    }
    if let Some(model) = extruders_model {
        print.set_extruders_model(model);
    }
    print.support_need_callback = Some(plate_report::emit_support_need);
    print.step_warnings.callback = plate_report::says_step_warnings().then_some(plate_report::emit_step_warning);
    print.set_status_callback(|percent, message| {
        info!("Progress: {}% - {}", percent, message);
    });
    let extra_object_config = print_object.config.clone();
    let mut extra_split: Vec<(usize, usize)> = Vec::new();
    let item_ids = if extra_items.is_empty() { Vec::new() } else { threemf_build_item_identify_ids(input) };
    let item_volumes = if extra_items.is_empty() { Vec::new() } else { threemf_build_item_volume_counts(input) };
    if let Some(Some(id)) = item_ids.first() {
        print_object.label_id = *id;
    }
    print.add_object(print_object);
    // R1041 THREEMF_SEVERAL_OBJECTS: the project's further objects, in the build's order, each with the label id of its
    // instance (model_settings.config's identify_id, in the same order).
    for (k, item) in extra_items.into_iter().enumerate() {
        let label_id = item_ids.get(k + 1).copied().flatten().or_else(|| identify_ids.get(k + 1).copied());
        let fuzzy_painted = reads_fuzzy_paint && !item.fuzzy_skin_facets.is_empty();
        if fuzzy_painted && object_parts.contains(&true) {
            anyhow::bail!(SEVERAL_PAINTED_PARTS);
        }
        if own_painted_regions
            && (print.objects()[0].num_printing_regions() > 1 || !item.mmu_facets.is_empty() || fuzzy_painted)
            && !object_parts.contains(&true)
        {
            let keys = own_settings.get(k + 1).cloned().unwrap_or_default();
            let (region, object) = if own_settings_any {
                threemf_object_configs(&keys, &base_region_config, &base_object_config).context("an object's own settings")?
            } else {
                (plain_region_config.clone(), extra_object_config.clone())
            };
            let painting_extruders =
                crate::print_apply::painting_extruders_of_states(&painted_filaments(&item.mesh, &item.mmu_facets), job_filament_count, &filament_options);
            let object = threemf_extra_print_object(
                item, object, num_total_filaments, label_id, k + 1, item_volumes.get(k + 1).copied().flatten(), shrinkage.as_ref(),
            );
            print.add_painted_object(object, region, &painting_extruders);
            continue;
        }
        if own_settings_any {
            // R1043 THREEMF_OBJECT_OWN_SETTINGS: this object's region and object configs, its own keys over the print's
            // (an object without keys of its own takes the print's), its regions its own (Print::add_object_with_regions).
            let keys = own_settings.get(k + 1).cloned().unwrap_or_default();
            let (region, object) = threemf_object_configs(&keys, &base_region_config, &base_object_config)
                .context("an object's own settings")?;
            // R1044 THREEMF_OBJECT_PARTS: an object with parts takes its plan's regions (the object's and its volumes'
            // configs over the print's region config), and is sliced with the plan below.
            let plan = extra_plans.get(k).and_then(|p| p.as_ref());
            let regions = match plan {
                Some(plan) => plan.live_configs(&base_region_config).context("a part's settings")?,
                None if object_parts.get(k + 1).copied().unwrap_or(false) => anyhow::bail!("no regions for an object's parts"),
                None => vec![region],
            };
            let split = regions.len() > 1;
            print.add_object_with_regions(
                threemf_extra_print_object(item, object, num_total_filaments, label_id, k + 1, item_volumes.get(k + 1).copied().flatten(), shrinkage.as_ref()),
                regions,
            );
            if split {
                extra_split.push((print.objects().len() - 1, k));
            }
        } else {
            print.add_object(threemf_extra_print_object(
                item,
                extra_object_config.clone(),
                num_total_filaments,
                label_id,
                k + 1,
                item_volumes.get(k + 1).copied().flatten(),
                shrinkage.as_ref(),
            ));
        }
    }

    // main.cpp:1486 — Print::validate() before slicing; abort on a hard error
    // (empty `.string` means valid). Warnings (is_warning) are non-fatal.
    // main.cpp 12003-12033: the event comes out of validate before its warnings and its error.
    if let Some(event) = clearance_event.as_deref() {
        engine_events::write_record(event);
    }
    let validation = no_check_layer_height_warning(validate_and_emit_warnings(&print), no_check);
    if !validation.string.is_empty() && !validation.is_warning {
        return Err(validation_refusal(&print, validation));
    }
    // main.cpp 11893-11894: Print::set_no_check_flag when `--no-check` is given (Print.cpp 2810, PrintObject.cpp
    // 1335 and 1367 read it).
    if let Some(no_check) = no_check {
        print.no_check = no_check;
    }

    // This live CLI Print owns the object until export. Slice its regions
    // before process() advances to perimeters; the Slice step is idempotent.
    if let Some(plan) = geometry_regions.as_ref().filter(|_| split_geometry) {
        print.objects_mut()[0].slice_with_model_regions(Some(plan))?;
    }
    // R1044 THREEMF_OBJECT_PARTS: the further objects whose plans split them into regions.
    for (object_index, k) in extra_split {
        if let Some(plan) = extra_plans.get(k).and_then(|p| p.as_ref()) {
            print.objects_mut()[object_index].slice_with_model_regions(Some(plan))?;
        }
    }
    info!("Running Print::process() pipeline...");
    let __timing = crate::probe_enabled("SLICE_PHASE_TIMING");
    let __t_proc = std::time::Instant::now();
    process_catching_exception(|| print.process(None, false)).with_context(|| "Failed to process print")?;
    let __proc_s = __t_proc.elapsed().as_secs_f64();
    if crate::probe_enabled("LIVE_PRINT_EXTRUDERS_PROBE") {
        // diagnostic only: what the live Print::extruders() hands the header
        eprintln!("LIVE_PRINT_EXTRUDERS {:?} {:?}", print.extruders(true), print.extruders(false));
    }

    info!("Exporting G-code...");
    if let Some(parent) = output.parent() {
        fs::create_dir_all(parent)
            .with_context(|| format!("Failed to create output directory {:?}", parent))?;
    }
    let __t_exp = std::time::Instant::now();
    print
        .export_gcode(output)
        .with_context(|| format!("Failed to export G-code to {:?}", output))?;
    crate::g_code::correct_filament_volume_line(output)?;
    cli_emit_filament_map_limited(&print);
    if __timing {
        let __exp_s = __t_exp.elapsed().as_secs_f64();
        eprintln!(
            "--- top-level (s): process {:.3} + export_gcode {:.3} = {:.3} ---",
            __proc_s,
            __exp_s,
            __proc_s + __exp_s
        );
    }

    info!("Output written to: {:?}", output);
    info!(
        "Layers: {}",
        print.objects().first().map(|o| o.layers().len()).unwrap_or(0)
    );

    Ok(())
}

/// R1038 THREEMF_PRODUCTION_PARTS: the main model XML with the `<object>` elements of every model part a
/// `<component p:path=...>` names placed at the start of its `<resources>`. `None` (the XML is used as it is) when
/// there is no such component, the build has more than one item, a part cannot be read, or an object id of a part is
/// also used by another file: the 3MF production extension scopes ids per part, which one merged resource list cannot
/// hold.
fn splice_3mf_production_parts<R: std::io::Read + std::io::Seek>(model_xml: &str, archive: &mut zip::ZipArchive<R>) -> Option<String> {
    splice_3mf_production_parts_items(model_xml, archive, false)
}

/// [`splice_3mf_production_parts`], with `several_items` the parts of a build of more than one item too (the per-item
/// load, [`load_3mf_build_items`], which never merges the items).
fn splice_3mf_production_parts_items<R: std::io::Read + std::io::Seek>(
    model_xml: &str, archive: &mut zip::ZipArchive<R>, several_items: bool,
) -> Option<String> {
    use std::io::Read;
    let object_ids = |xml: &str| -> Vec<String> {
        let mut ids = Vec::new();
        let mut rest = xml;
        while let Some(at) = rest.find("<object ") {
            rest = &rest[at + 8..];
            let tag_end = rest.find('>').unwrap_or(rest.len());
            let tag = &rest[..tag_end];
            if let Some(i) = tag.find(" id=\"").map(|i| i + 5).or_else(|| tag.strip_prefix("id=\"").map(|_| 4)) {
                if let Some(j) = tag[i..].find('"') {
                    ids.push(tag[i..i + j].to_string());
                }
            }
        }
        ids
    };
    let mut paths: Vec<String> = Vec::new();
    let mut rest = model_xml;
    while let Some(at) = rest.find("p:path=\"") {
        rest = &rest[at + 8..];
        let end = rest.find('"')?;
        let path = rest[..end].trim_start_matches('/').to_string();
        if !paths.contains(&path) {
            paths.push(path);
        }
    }
    if paths.is_empty() {
        return None;
    }
    // One build item only: the live 3MF path slices a project as one merged PrintObject (#55), which is the
    // project only when it has one object; with several the refusal stays until each becomes its own PrintObject.
    if !several_items && model_xml.matches("<item ").count() != 1 {
        return None;
    }
    let mut seen: Vec<String> = object_ids(model_xml);
    let mut objects = String::new();
    for path in &paths {
        let mut part = String::new();
        archive.by_name(path).ok()?.read_to_string(&mut part).ok()?;
        for id in object_ids(&part) {
            if seen.contains(&id) {
                return None;
            }
            seen.push(id);
        }
        let start = part.find("<resources>")? + "<resources>".len();
        let end = part.rfind("</resources>")?;
        objects.push_str(&part[start..end]);
    }
    let at = model_xml.find("<resources>")? + "<resources>".len();
    Some(format!("{}{}{}", &model_xml[..at], objects, &model_xml[at..]))
}

/// Result of parsing a `3D/3dmodel.model` XML: the merged printable mesh plus
/// the painted-MMU per-triangle annotation (empty when the model is unpainted).
#[derive(Debug)]
pub struct Parsed3mfModel {
    pub mesh: TriangleMesh,
    /// R703 — see [`Loaded3mf::negative_mesh`].
    pub negative_mesh: TriangleMesh,
    /// Painted multi-material state per merged-mesh triangle — the pragmatic
    /// equivalent of C++ `ModelVolume::mmu_segmentation_facets` (Model.hpp:961).
    pub mmu_facets: FacetsAnnotation,
    /// Painted seam state per merged-mesh triangle (`ModelVolume::seam_facets`).
    pub seam_facets: FacetsAnnotation,
    /// Painted fuzzy skin per merged-mesh triangle (`ModelVolume::fuzzy_skin_facets`).
    pub fuzzy_skin_facets: FacetsAnnotation,
    /// R786 — per printable instantiation: (merged-vertex offset, vertex count,
    /// composed loader transform row-major 3x4). Together with the RAW vertices
    /// (below) this reconstructs native's paint frame: local = f32(raw) −
    /// f32(volume bbox center); tr = transform ∘ translate(center).
    pub paint_segments: Vec<(usize, usize, [f64; 12])>,
    /// R786 — RAW (untransformed) vertices aligned with the merged mesh's
    /// vertex indices (only printable segments are populated).
    pub paint_raw_vertices: Vec<Point3F>,
    /// R787 — the build-item (instance) matrix for the painted object; identity
    /// when absent. paint_segments transforms are the VOLUME chain only.
    pub paint_instance_matrix: [f64; 12],
    /// R805 — per negative volume: volume-local vertices, triangles, composed volume transform.
    pub negative_segments: Vec<(Vec<Point3F>, Vec<[u32; 3]>, [f64; 12])>,
}

/// Everything the Tier-1 loader extracts from a `.3mf` archive.
#[derive(Debug)]
pub struct Loaded3mf {
    /// Merged printable mesh (see [`parse_3mf_model_xml`]).
    pub mesh: TriangleMesh,
    /// `Metadata/project_settings.config` contents, when present.
    pub settings_json: Option<String>,
    /// Per-instance `identify_id`s (drive `; OBJECT_ID:` comments).
    pub identify_ids: Vec<usize>,
    /// Painted-MMU annotation, merged-mesh triangle order.
    pub mmu_facets: FacetsAnnotation,
    /// Painted-seam annotation, merged-mesh triangle order.
    pub seam_facets: FacetsAnnotation,
    /// Painted fuzzy skin, merged-mesh triangle order.
    pub fuzzy_skin_facets: FacetsAnnotation,
    /// R703 — merged NEGATIVE-volume mesh (`subtype="negative_part"` in
    /// `Metadata/model_settings.config`), transforms applied exactly as for the
    /// printable mesh. Empty when the model declares none.
    ///
    /// C++ slices these (`model_volume_needs_slicing`, `PrintObjectSlice.cpp:110`
    /// returns true for `NEGATIVE_VOLUME`) and subtracts them from every
    /// preceding non-negative region in `slices_to_regions` (`:403-421`,
    /// `diff_ex` gated on `overlap_in_xy`). Kept as a separate mesh here so the
    /// subtraction can happen per layer in 2D, which is what C++ does — a 3D
    /// mesh boolean would NOT be the faithful shape.
    pub negative_mesh: TriangleMesh,
    /// R786 — see [`Parsed3mfModel::paint_segments`].
    pub paint_segments: Vec<(usize, usize, [f64; 12])>,
    /// R786 — see [`Parsed3mfModel::paint_raw_vertices`].
    pub paint_raw_vertices: Vec<Point3F>,
    /// R787 — the build-item (instance) matrix for the painted object; identity
    /// when absent. paint_segments transforms are the VOLUME chain only.
    pub paint_instance_matrix: [f64; 12],
    /// R805 — per negative volume: volume-local vertices, triangles, composed volume transform.
    pub negative_segments: Vec<(Vec<Point3F>, Vec<[u32; 3]>, [f64; 12])>,
}

/// Load a [`TriangleMesh`] from a `.3mf` ZIP by parsing `3D/3dmodel.model`.
///
/// Also extracts `Metadata/project_settings.config` (returned as a JSON string
/// when present) and the per-instance `identify_id`s from
/// `Metadata/model_settings.config` (used for `; OBJECT_ID:` G-code comments).
///
/// All printable (`type="model"`) objects/instances are merged into one mesh
/// (build-item and component transforms are applied). Non-model objects
/// (`type="other"` — BambuStudio negative/modifier volumes) are skipped:
/// merging them as positive solids is wrong, and true boolean subtraction
/// is Tier-2 (needs ModelVolume).
/// R1041 THREEMF_SEVERAL_OBJECTS: the build items after the first of a project the merged load refuses (its meshes in
/// model parts, several build items), when every item is a plain object (one model volume, no paint, no painted seam,
/// no negative volume); empty otherwise (the project keeps today's path).
fn threemf_several_plain_items(input: &Path) -> (Vec<Parsed3mfModel>, Vec<Vec<(String, String)>>, Vec<bool>) {
    if !crate::faithful_gate("THREEMF_SEVERAL_OBJECTS") {
        return (Vec::new(), Vec::new(), Vec::new());
    }
    // R1047 THREEMF_SEVERAL_PAINTED_OBJECTS (faithful since R1048, the print side printing several painted objects as
    // the pin does; opt-in before): painted objects are taken too, each with its own paint (bbs_3mf.cpp
    // `_create_object_instance` makes one ModelObject per build item, 4696-4735, and `_generate_volumes_new` gives each
    // volume its own `mmu_segmentation_facets`, 5800-5823); a project whose items the merged load accepts (inline
    // meshes) is split when it has several items and one of them is painted (the merged load gave one PrintObject).
    let painted_gate = crate::faithful_gate("THREEMF_SEVERAL_PAINTED_OBJECTS");
    let merged_ok = load_3mf_model(input, false).is_ok();
    if merged_ok && !painted_gate {
        return (Vec::new(), Vec::new(), Vec::new());
    }
    let Ok(items) = load_3mf_build_items(input) else { return (Vec::new(), Vec::new(), Vec::new()) };
    // R1048 THREEMF_SEVERAL_INLINE_OBJECTS (faithful): a project of several items whose meshes are inline (the merged
    // load accepts it) is split too when nothing is painted: the pin makes one ModelObject per build item whatever the
    // file keeps its meshes in (bbs_3mf.cpp `_create_object_instance`, 4696-4735), so three cubes by object are three
    // objects there, and a sequential print (D's SEQUENTIAL_CLEARANCE_LIVE checks it); `=0`, merged unless painted.
    let split_inline = crate::faithful_gate("THREEMF_SEVERAL_INLINE_OBJECTS");
    if merged_ok && !(items.len() >= 2 && (split_inline || items.iter().any(|item| !item.mmu_facets.is_empty()))) {
        return (Vec::new(), Vec::new(), Vec::new());
    }
    // R1044 THREEMF_OBJECT_PARTS: negative parts are taken with the object's plan (checked below).
    let parts_gate = crate::faithful_gate("THREEMF_OBJECT_OWN_SETTINGS") && crate::faithful_gate("THREEMF_OBJECT_PARTS");
    let plain = |item: &Parsed3mfModel| {
        (painted_gate || item.mmu_facets.is_empty())
            && (item.seam_facets.is_empty() || crate::engine::engine().painted_objects_read_the_model())
            && (parts_gate || (item.negative_segments.is_empty() && item.negative_mesh.vertex_count() == 0))
            && item.paint_segments.len() == 1
            && item.paint_segments[0].0 == 0
            && item.paint_raw_vertices.len() == item.mesh.vertices().len()
    };
    if items.len() < 2 || !items.iter().all(plain) {
        return (Vec::new(), Vec::new(), Vec::new());
    }
    // R1043 THREEMF_OBJECT_OWN_SETTINGS (faithful): objects with settings of their own (object-level keys the live
    // region or object config takes) slice with their own region and object configs; `=0`, and for anything else
    // (a part's own settings, modifiers, another filament, a key neither config takes), the refusal stays.
    // R1044 THREEMF_OBJECT_PARTS (faithful): objects with modifier parts or parts with settings of their own slice with
    // a ModelGeometryRegions plan of their own (PrintApply.cpp 1045-1091, PrintObjectSlice.cpp 645-690); `=0`, refused.
    let (own, with_parts) = if crate::faithful_gate("THREEMF_OBJECT_OWN_SETTINGS") {
        match threemf_object_settings_and_parts(input, crate::faithful_gate("THREEMF_OBJECT_PARTS")) {
            Some((own, parts)) if own.len() == items.len() => (own, parts),
            _ => return (Vec::new(), Vec::new(), Vec::new()),
        }
    } else if threemf_objects_have_no_own_settings(input) {
        (vec![Vec::new(); items.len()], vec![false; items.len()])
    } else {
        return (Vec::new(), Vec::new(), Vec::new());
    };
    let (r0, o0) = (crate::region_config::PrintRegionConfig::default(), PrintObjectConfig::default());
    if own.iter().any(|keys| threemf_object_configs(keys, &r0, &o0).is_none()) {
        return (Vec::new(), Vec::new(), Vec::new());
    }
    (items.into_iter().skip(1).collect(), own, with_parts)
}

/// R1041 THREEMF_SEVERAL_OBJECTS: whether Metadata/model_settings.config gives no object or part a setting of its own
/// (an object's metadata only `name` and `extruder` 0 or 1, a part's only its name, matrix and source, every part a
/// `normal_part`): such objects all slice with the plate's settings, which `threemf_extra_print_object` gives them.
/// An object with settings, modifiers or another filament keeps the refusal (#55 step 3).
fn threemf_objects_have_no_own_settings(input: &Path) -> bool {
    use quick_xml::{events::Event, Reader};
    let Ok(file) = fs::File::open(input) else { return false };
    let Ok(mut archive) = zip::ZipArchive::new(file) else { return false };
    let mut xml = String::new();
    match archive.by_name("Metadata/model_settings.config") {
        Ok(mut entry) => {
            if entry.read_to_string(&mut xml).is_err() {
                return false;
            }
        }
        Err(_) => return true,
    }
    const PART_KEYS: [&str; 8] = [
        "name", "matrix", "source_file", "source_object_id", "source_volume_id", "source_offset_x", "source_offset_y",
        "source_offset_z",
    ];
    let mut reader = Reader::from_str(&xml);
    let (mut in_object, mut in_part) = (false, false);
    loop {
        match reader.read_event() {
            Ok(Event::Start(tag)) | Ok(Event::Empty(tag)) => {
                let attr = |name: &str| {
                    tag.try_get_attribute(name).ok().flatten().and_then(|a| a.unescape_value().ok().map(|v| v.into_owned()))
                };
                match tag.name().as_ref() {
                    b"object" => in_object = true,
                    b"part" => {
                        in_part = true;
                        if attr("subtype").is_some_and(|t| t != "normal_part") {
                            return false;
                        }
                    }
                    b"metadata" if in_part => {
                        if let Some(key) = attr("key") {
                            if !PART_KEYS.contains(&key.as_str()) {
                                return false;
                            }
                        }
                    }
                    b"metadata" if in_object => {
                        if let Some(key) = attr("key") {
                            match key.as_str() {
                                "name" => {}
                                "extruder" => {
                                    if !matches!(attr("value").and_then(|v| v.trim().parse::<i32>().ok()), Some(0 | 1)) {
                                        return false;
                                    }
                                }
                                _ => return false,
                            }
                        }
                    }
                    _ => {}
                }
            }
            Ok(Event::End(tag)) => match tag.name().as_ref() {
                b"object" => in_object = false,
                b"part" => in_part = false,
                _ => {}
            },
            Ok(Event::Eof) => return true,
            Err(_) => return false,
            _ => {}
        }
    }
}

/// R1043 THREEMF_OBJECT_OWN_SETTINGS: per build item (in the build's order), the settings model_settings.config gives
/// its object of its own (object-level `metadata` keys other than `name` and an `extruder` of 0 or 1), as
/// bbs_3mf.cpp `_load_model_from_file` puts them in `ModelObject::config`; `None` when a part has settings of its own,
/// a part is not a `normal_part` (modifiers, negative volumes) or an object names another filament (not covered:
/// the refusal stays).
fn threemf_object_own_settings(input: &Path) -> Option<Vec<Vec<(String, String)>>> {
    threemf_object_settings_and_parts(input, false).map(|(own, _)| own)
}

/// The settings of a project (the text of `Metadata/project_settings.config`) that tell how many filaments it has, for
/// `Engine::max_filament_id_of_project`.
fn project_filament_settings(text: Option<&str>) -> crate::print_config::config_def::DynamicPrintConfig {
    use crate::config::{ConfigOptionFloats, ConfigOptionString, ConfigOptionStrings};
    let mut config = crate::print_config::config_def::DynamicPrintConfig::default();
    let Some(serde_json::Value::Object(project)) = text.and_then(|text| serde_json::from_str(text).ok()) else { return config };
    for (key, value) in project {
        match (key.as_str(), value) {
            ("filament_settings_id" | "filament_colour" | "filament_ids" | "default_filament_colour", serde_json::Value::Array(values)) => {
                let values = values.iter().map(|value| value.as_str().unwrap_or_default().to_string()).collect();
                config.set_key_value(&key, Box::new(ConfigOptionStrings::from_values(values)));
            }
            ("nozzle_diameter", serde_json::Value::Array(values)) => {
                let values = values.iter().filter_map(|value| value.as_str()?.parse().ok()).collect();
                config.set_key_value(&key, Box::new(ConfigOptionFloats::from_values(values)));
            }
            ("mixed_filament_definitions", serde_json::Value::String(value)) => {
                config.set_key_value(&key, Box::new(ConfigOptionString::with_value(value)));
            }
            _ => {}
        }
    }
    config
}

/// [`threemf_object_own_settings`]; with `allow_parts` (R1044 THREEMF_OBJECT_PARTS) modifier parts and parts with
/// settings of their own are taken too, and the second list says per build item whether its object has them (its
/// regions then come from a ModelGeometryRegions plan of its own).
fn threemf_object_settings_and_parts(input: &Path, allow_parts: bool) -> Option<(Vec<Vec<(String, String)>>, Vec<bool>)> {
    use quick_xml::{events::Event, Reader};
    let file = fs::File::open(input).ok()?;
    let mut archive = zip::ZipArchive::new(file).ok()?;
    let read = |archive: &mut zip::ZipArchive<fs::File>, name: &str| -> Option<String> {
        let mut s = String::new();
        archive.by_name(name).ok()?.read_to_string(&mut s).ok()?;
        Some(s)
    };
    let (model_xml, _) = threemf_drop_unprintable_items(read(&mut archive, "3D/3dmodel.model")?);
    let settings = read(&mut archive, "Metadata/model_settings.config").unwrap_or_default();
    // bbs_3mf.cpp 2676-2685: an object's `extruder` of 0 or past the project's filaments (filament_settings_id's size)
    // is filament 1 on load.
    let project_text = read(&mut archive, "Metadata/project_settings.config");
    let max_filament_id = crate::engine::engine().max_filament_id_of_project(&project_filament_settings(project_text.as_deref()));
    const PART_KEYS: [&str; 8] = [
        "name", "matrix", "source_file", "source_object_id", "source_volume_id", "source_offset_x", "source_offset_y",
        "source_offset_z",
    ];
    let mut own: std::collections::BTreeMap<String, Vec<(String, String)>> = std::collections::BTreeMap::new();
    let mut parts: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    // R1045 THREEMF_PART_EXTRUDER_LOAD (faithful): bbs_3mf.cpp 2686-2700, a part's `extruder` on load: erased when its
    // object has one volume, else erased at 0 and filament 1 past the project's filaments (filament_settings_id's
    // size). The volumes of an object are counted here as its `part` entries in model_settings.config, one per
    // volume in the projects BambuStudio writes (bbs_3mf.cpp `_add_model_config_file_to_archive`, 8646-8740: one `part` per volume);
    // FIDELITY-NOTE: the pin counts the object's components in the model file.
    let part_extruder_load = crate::faithful_gate("THREEMF_PART_EXTRUDER_LOAD");
    let mut part_counts: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    if part_extruder_load {
        let mut reader = Reader::from_str(&settings);
        let mut object: Option<String> = None;
        loop {
            match reader.read_event() {
                Ok(Event::Start(tag)) | Ok(Event::Empty(tag)) => match tag.name().as_ref() {
                    b"object" => {
                        object = tag.try_get_attribute("id").ok().flatten()
                            .and_then(|a| a.unescape_value().ok().map(|v| v.into_owned()));
                    }
                    b"part" => {
                        if let Some(id) = &object {
                            *part_counts.entry(id.clone()).or_default() += 1;
                        }
                    }
                    _ => {}
                },
                Ok(Event::End(tag)) if tag.name().as_ref() == b"object" => object = None,
                Ok(Event::Eof) | Err(_) => break,
                _ => {}
            }
        }
    }
    let mut reader = Reader::from_str(&settings);
    let (mut object, mut in_part): (Option<String>, bool) = (None, false);
    loop {
        match reader.read_event() {
            Ok(Event::Start(tag)) | Ok(Event::Empty(tag)) => {
                let attr = |name: &str| {
                    tag.try_get_attribute(name).ok().flatten().and_then(|a| a.unescape_value().ok().map(|v| v.into_owned()))
                };
                match tag.name().as_ref() {
                    b"object" => {
                        object = attr("id");
                        if let Some(id) = &object {
                            own.entry(id.clone()).or_default();
                        }
                    }
                    b"part" => {
                        in_part = true;
                        match attr("subtype").as_deref() {
                            None | Some("normal_part") => {}
                            Some("modifier_part") | Some("negative_part") if allow_parts => {
                                if let Some(id) = &object {
                                    parts.insert(id.clone());
                                }
                            }
                            _ => return None,
                        }
                    }
                    b"metadata" if in_part => {
                        if let Some(key) = attr("key") {
                            let slot = attr("value").and_then(|v| v.trim().parse::<i32>().ok());
                            let default_slot = key == "extruder"
                                && (matches!(slot, Some(0 | 1))
                                    || (part_extruder_load
                                        && (object.as_ref().and_then(|id| part_counts.get(id)) == Some(&1)
                                            || slot.is_some_and(|n| n > max_filament_id))));
                            if !PART_KEYS.contains(&key.as_str()) && !default_slot {
                                if !allow_parts || key == "extruder" {
                                    return None;
                                }
                                if let Some(id) = &object {
                                    parts.insert(id.clone());
                                }
                            }
                        }
                    }
                    b"metadata" => {
                        if let (Some(id), Some(key)) = (object.as_ref(), attr("key")) {
                            let value = attr("value").unwrap_or_default();
                            match key.as_str() {
                                "name" => {}
                                "extruder" => match value.trim().parse::<i32>().ok() {
                                    Some(n) if n < 1 || (n == 1 && crate::engine::engine().front_end_takes_filament_one_as_default()) => {}
                                    // R1044 THREEMF_OBJECT_EXTRUDER_CLAMP (faithful): bbs_3mf.cpp 2676-2685, a slot past
                                    // the project's filaments is filament 1; `=0`, refused.
                                    Some(n) if n > max_filament_id && crate::faithful_gate("THREEMF_OBJECT_EXTRUDER_CLAMP") => {}
                                    // R1044 THREEMF_OBJECT_FILAMENT (faithful since R1045; opt-in in R1044): an object
                                    // on another filament of the project, its regions' filaments (PrintObject.cpp
                                    // 3644-3653, threemf_object_configs). With R1045's SEVERAL_OBJECTS_REGION_FILAMENTS
                                    // the tool loop bins each object by its own regions' filaments, and slicer_cli's
                                    // two-filament project is byte-identical; `=0`, refused.
                                    Some(n) if crate::faithful_gate("THREEMF_OBJECT_FILAMENT") => {
                                        own.entry(id.clone()).or_default().push((key, n.to_string()))
                                    }
                                    _ => return None,
                                },
                                _ => own.entry(id.clone()).or_default().push((key, value)),
                            }
                        }
                    }
                    _ => {}
                }
            }
            Ok(Event::End(tag)) => match tag.name().as_ref() {
                b"object" => object = None,
                b"part" => in_part = false,
                _ => {}
            },
            Ok(Event::Eof) => break,
            Err(_) => return None,
            _ => {}
        }
    }
    let mut out = Vec::new();
    let mut with_parts = Vec::new();
    let mut reader = Reader::from_str(&model_xml);
    loop {
        match reader.read_event() {
            Ok(Event::Start(tag)) | Ok(Event::Empty(tag)) if tag.name().as_ref() == b"item" => {
                let id = tag.try_get_attribute("objectid").ok().flatten().and_then(|a| a.unescape_value().ok().map(|v| v.into_owned()));
                with_parts.push(id.as_ref().is_some_and(|id| parts.contains(id)));
                out.push(id.and_then(|id| own.get(&id).cloned()).unwrap_or_default());
            }
            Ok(Event::Eof) | Err(_) => break,
            _ => {}
        }
    }
    Some((out, with_parts))
}

/// R1043 THREEMF_OBJECT_OWN_SETTINGS: an object's region and object configs with its own settings over the print's
/// (PrintApply.cpp `object_config_from_model_object` and `generate_print_object_regions`, 1045-1091: the object's
/// ModelConfig applied over the print's region and object configs); `None` when a key is neither a region nor an
/// object key of the live structs (the refusal stays).
fn threemf_object_configs(
    own: &[(String, String)], region: &crate::region_config::PrintRegionConfig, object: &PrintObjectConfig,
) -> Option<(crate::region_config::PrintRegionConfig, PrintObjectConfig)> {
    let (mut region, mut object) = (region.clone(), object.clone());
    for (key, value) in own {
        // PrintObject.cpp 3644-3653 `apply_to_print_region_config`: a non-default "extruder" becomes the region's wall,
        // sparse and solid infill filaments.
        if key == "extruder" {
            let n: i32 = value.trim().parse().ok()?;
            if n != 0 {
                for k in ["wall_filament", "sparse_infill_filament", "solid_infill_filament"] {
                    if !region.set_deserialize(k, &n.to_string()) {
                        return None;
                    }
                }
            }
            continue;
        }
        let r = region.set_deserialize(key, value);
        let o = object.set_deserialize(key, value);
        if !r && !o {
            return None;
        }
    }
    Some((region, object))
}

/// R1041 THREEMF_SEVERAL_OBJECTS: the label id of each build item's instance, in the build's order:
/// model_settings.config's `identify_id` of the `model_instance` whose `object_id` is the item's `objectid`
/// (bbs_3mf.cpp reads them per object and instance; the plate lists them in its own order).
fn threemf_build_item_identify_ids(input: &Path) -> Vec<Option<usize>> {
    use quick_xml::{events::Event, Reader};
    let Ok(file) = fs::File::open(input) else { return Vec::new() };
    let Ok(mut archive) = zip::ZipArchive::new(file) else { return Vec::new() };
    let read = |archive: &mut zip::ZipArchive<fs::File>, name: &str| -> String {
        let mut s = String::new();
        if let Ok(mut entry) = archive.by_name(name) {
            entry.read_to_string(&mut s).ok();
        }
        s
    };
    let (model_xml, _) = threemf_drop_unprintable_items(read(&mut archive, "3D/3dmodel.model"));
    let settings = read(&mut archive, "Metadata/model_settings.config");
    // object_id -> identify_id of its first instance
    let mut ids: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    let mut reader = Reader::from_str(&settings);
    let (mut in_instance, mut object_id, mut identify): (bool, Option<String>, Option<usize>) = (false, None, None);
    loop {
        match reader.read_event() {
            Ok(Event::Start(tag)) if tag.name().as_ref() == b"model_instance" => {
                in_instance = true;
                object_id = None;
                identify = None;
            }
            Ok(Event::Start(tag)) | Ok(Event::Empty(tag)) if in_instance && tag.name().as_ref() == b"metadata" => {
                let attr = |name: &str| {
                    tag.try_get_attribute(name).ok().flatten().and_then(|a| a.unescape_value().ok().map(|v| v.into_owned()))
                };
                match attr("key").as_deref() {
                    Some("object_id") => object_id = attr("value"),
                    Some("identify_id") => identify = attr("value").and_then(|v| v.trim().parse().ok()),
                    _ => {}
                }
            }
            Ok(Event::End(tag)) if tag.name().as_ref() == b"model_instance" => {
                in_instance = false;
                if let (Some(o), Some(i)) = (object_id.take(), identify.take()) {
                    ids.entry(o).or_insert(i);
                }
            }
            Ok(Event::Eof) | Err(_) => break,
            _ => {}
        }
    }
    let mut out = Vec::new();
    let mut reader = Reader::from_str(&model_xml);
    loop {
        match reader.read_event() {
            Ok(Event::Start(tag)) | Ok(Event::Empty(tag)) if tag.name().as_ref() == b"item" => {
                let object = tag
                    .try_get_attribute("objectid")
                    .ok()
                    .flatten()
                    .and_then(|a| a.unescape_value().ok().map(|v| v.into_owned()));
                out.push(object.and_then(|o| ids.get(&o).copied()));
            }
            Ok(Event::Eof) | Err(_) => break,
            _ => {}
        }
    }
    out
}

/// R1041 THREEMF_SEVERAL_OBJECTS: the PrintObject of one further plain build item, as `slice_3mf_to_gcode_for_cli` makes
/// the first one on the unpainted path: set on the bed, the object's frame (R1025 THREEMF_OBJECT_FRAME: the volume
/// centred in float, bbs_3mf.cpp 5752-5753 and 2637-2657), the frame pair of MMS_PAINT_FRAME (the centre offset and
/// the instance shift, PrintApply.cpp 148-152, PrintObject.cpp 88-114), the raw volume-local mesh and the occlusion
/// volume of the seam placer (SeamPlacer.cpp 577-606).
fn threemf_extra_print_object(
    item: Parsed3mfModel, object_config: PrintObjectConfig, num_filaments: usize, label_id: Option<usize>, model_object_id: usize,
    volume_count: Option<usize>, shrinkage: Option<&ShrinkageCompensation>,
) -> PrintObject {
    let Parsed3mfModel {
        mut mesh, paint_segments, paint_raw_vertices, paint_instance_matrix, mmu_facets, seam_facets, fuzzy_skin_facets, ..
    } = item;
    {
        let bbox = mesh.bounding_box();
        mesh.translate(Point3F { x: 0.0, y: 0.0, z: -bbox.min.z });
    }
    let object_frame = crate::faithful_gate("THREEMF_OBJECT_FRAME");
    let (paint_raw_vertices, paint_segments, paint_instance_matrix) = if object_frame {
        let mut vertices = paint_raw_vertices;
        let mut segments = paint_segments;
        let mut instance = paint_instance_matrix;
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for v in &vertices {
            for (k, c) in [v.x as f32 as f64, v.y as f32 as f64, v.z as f32 as f64].into_iter().enumerate() {
                lo[k] = lo[k].min(c);
                hi[k] = hi[k].max(c);
            }
        }
        let shift = [(lo[0] + hi[0]) / 2., (lo[1] + hi[1]) / 2., (lo[2] + hi[2]) / 2.];
        if shift != [0., 0., 0.] {
            let d = [-(shift[0] as f32), -(shift[1] as f32), -(shift[2] as f32)];
            for v in vertices.iter_mut() {
                v.x = (v.x as f32 + d[0]) as f64;
                v.y = (v.y as f32 + d[1]) as f64;
                v.z = (v.z as f32 + d[2]) as f64;
            }
            for k in 0..3 {
                segments[0].2[9 + k] += shift[k];
            }
        }
        let vol = segments[0].2;
        let world = [
            instance[0] * vol[9] + instance[1] * vol[10] + instance[2] * vol[11] + instance[9],
            instance[3] * vol[9] + instance[4] * vol[10] + instance[5] * vol[11] + instance[10],
            instance[6] * vol[9] + instance[7] * vol[10] + instance[8] * vol[11] + instance[11],
        ];
        let inst = [instance[9], instance[10], instance[11]];
        let norm = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let diff = [world[0] - inst[0], world[1] - inst[1], world[2] - inst[2]];
        // bbs_3mf.cpp 2642: only for an object of one volume (R1046 THREEMF_FRAME_ALL_VOLUMES: modifiers and negative
        // volumes count).
        let one_volume = !crate::faithful_gate("THREEMF_FRAME_ALL_VOLUMES") || volume_count.map_or(true, |n| n == 1);
        if one_volume && norm(diff) > 1e-12 * norm(world).min(norm(inst)) {
            instance[9] = world[0];
            instance[10] = world[1];
            instance[11] = world[2];
            segments[0].2[9] = 0.;
            segments[0].2[10] = 0.;
            segments[0].2[11] = 0.;
        }
        (vertices, segments, instance)
    } else {
        (paint_raw_vertices, paint_segments, paint_instance_matrix)
    };
    let tris: Vec<crate::triangle_mesh::Triangle> = (0..mesh.triangle_count())
        .map(|i| {
            let idx = mesh.triangle_indices(i);
            crate::triangle_mesh::Triangle::new(idx[0], idx[1], idx[2])
        })
        .collect();
    let mut print_object = PrintObject::with_config(mesh, object_config);
    // The object's index in the project's Model (the brim and support steps find it by it).
    print_object.model_object_id = model_object_id;
    if let Some(id) = label_id {
        print_object.label_id = id;
    }
    print_object.num_total_filaments = num_filaments;
    if !(crate::faithful_gate("MMS_PAINT_FRAME") && object_frame) {
        return print_object;
    }
    let b = &paint_instance_matrix;
    let mut b0 = *b;
    b0[9] = 0.0;
    b0[10] = 0.0;
    let mut bnt = b0;
    bnt[11] = 0.0;
    let (mut bxl, mut byl, mut bxh, mut byh) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    let mut placed_minz = f64::MAX;
    for &(off, n, ref cvol) in &paint_segments {
        let m = compose12_rows(cvol, &bnt);
        let pm = compose12_rows(cvol, b);
        for v in &paint_raw_vertices[off..off + n] {
            let (x, y, z) = (v.x as f32 as f64, v.y as f32 as f64, v.z as f32 as f64);
            let tx = m[0] * x + m[1] * y + m[2] * z + m[9];
            let ty = m[3] * x + m[4] * y + m[5] * z + m[10];
            bxl = bxl.min(tx);
            bxh = bxh.max(tx);
            byl = byl.min(ty);
            byh = byh.max(ty);
            let pz = pm[6] * x + pm[7] * y + pm[8] * z + pm[11];
            placed_minz = placed_minz.min(pz);
        }
    }
    let mut dz = if placed_minz.is_finite() { -placed_minz } else { 0.0 };
    if let Some(shrinkage) = shrinkage {
        print_object.instance_trafo = Some(b0);
        shrinkage.apply(&mut b0);
        dz *= shrinkage.scale.z;
        print_object.object_layers = shrinkage.object_layers(model_object_id);
    }
    let (cx, cy) = ((bxl + bxh) * 0.5, (byl + byh) * 0.5);
    let ox = (cx / crate::libslic3r::scaling_factor()) as i64;
    let oy = (cy / crate::libslic3r::scaling_factor()) as i64;
    print_object.paint_frame_offset = Some((ox, oy));
    print_object.instance_shift = Some((
        (b[9] / crate::libslic3r::scaling_factor()) as i64 + ox,
        (b[10] / crate::libslic3r::scaling_factor()) as i64 + oy,
    ));
    let c = &paint_segments[0].2;
    let mut tc = b0;
    tc[9] -= ox as f64 * crate::libslic3r::scaling_factor();
    tc[10] -= oy as f64 * crate::libslic3r::scaling_factor();
    let paint_trafo_z = tc[11];
    tc[11] += dz;
    let vt = compose12_rows(c, &tc);
    print_object.paint_tb_trafo = Some([
        vt[0], vt[1], vt[2], vt[9],
        vt[3], vt[4], vt[5], vt[10],
        vt[6], vt[7], vt[8], vt[11],
        0.0, 0.0, 0.0, 1.0,
    ]);
    let raw32: Vec<Point3F> = paint_raw_vertices
        .iter()
        .map(|v| Point3F { x: v.x as f32 as f64, y: v.y as f32 as f64, z: v.z as f32 as f64 })
        .collect();
    let local = TriangleMesh::from_parts(raw32, tris);
    let mut tc_occlusion = tc;
    tc_occlusion[11] = paint_trafo_z;
    if !seam_facets.is_empty() {
        print_object.seam_facets = Some(painted_seam(&local, &seam_facets, &paint_segments[0].2, &tc_occlusion));
    }
    print_object.occlusion_volumes = Some((vec![(local.clone(), paint_segments[0].2, false)], tc_occlusion));
    // R1047 THREEMF_SEVERAL_PAINTED_OBJECTS: this object's own paint, as the first object's is taken
    // (slice_3mf_to_gcode_for_cli, R787 / R768: the selector on the volume-local mesh, the facets then through the f32
    // pair trafo() * volume matrix; the strict meshes local). A print of one filament does not read the paint
    // (PrintApply.cpp 1017, 1649; MM_PAINT_NEEDS_TWO_FILAMENTS).
    let a16: [f64; 16] = [
        b0[0], b0[1], b0[2], b0[9],
        b0[3], b0[4], b0[5], b0[10],
        b0[6], b0[7], b0[8], b0[11] + dz,
        0.0, 0.0, 0.0, 1.0,
    ];
    let b16: [f64; 16] = [
        c[0], c[1], c[2], c[9],
        c[3], c[4], c[5], c[10],
        c[6], c[7], c[8], c[11],
        0.0, 0.0, 0.0, 1.0,
    ];
    if crate::engine::engine().apply_fuzzy_skin_segmentation().is_some() && !fuzzy_skin_facets.is_empty() {
        print_object.fuzzy_skin_submesh = Some(painted_fuzzy_skin(&local, &fuzzy_skin_facets, &(a16, b16)));
    }
    if crate::faithful_gate("THREEMF_SEVERAL_PAINTED_OBJECTS") && !mmu_facets.is_empty() && num_filaments > 1 {
        let mut selector = crate::triangle_selector::TriangleSelector::new(local.clone(), 0.0);
        selector.deserialize(
            &mmu_facets.data,
            false,
            crate::triangle_selector::EnforcerBlockerType::EXTRUDER_MAX,
            crate::triangle_selector::EnforcerBlockerType::NONE,
            crate::triangle_selector::EnforcerBlockerType::NONE,
        );
        let mut painted = Vec::new();
        for state in selector.used_states() {
            let mut its = selector.get_facets(state);
            if its.indices.is_empty() {
                continue;
            }
            let mut flat: Vec<f32> = Vec::with_capacity(its.vertices.len() * 3);
            for v in &its.vertices {
                flat.push(v.x);
                flat.push(v.y);
                flat.push(v.z);
            }
            let out = crate::triangle_mesh_slicer::transform_verts_affine_f32_pair(&a16, &b16, &flat);
            for (v, ch) in its.vertices.iter_mut().zip(out.chunks_exact(3)) {
                v.x = ch[0];
                v.y = ch[1];
                v.z = ch[2];
            }
            painted.push((state.0 as u8, its));
        }
        let mut strict = Vec::new();
        for state_i in 0..=(num_filaments.min(u8::MAX as usize) as u8) {
            let its = selector.get_facets_strict(crate::triangle_selector::EnforcerBlockerType(state_i as i8));
            if !its.indices.is_empty() {
                strict.push((state_i, its));
            }
        }
        print_object.painted_submeshes = painted;
        print_object.painted_submeshes_strict = strict;
    }
    print_object.raw_local_mesh = Some(local);
    print_object
}

/// An object of several parts, or with modifiers or height ranges, that is painted: the live path has the frame of one part only.
const SEVERAL_PAINTED_PARTS: &str =
    "an object with several parts, modifiers or height ranges that is painted with filaments or fuzzy skin is not in the Rust program yet; use the C++ program";

/// gather_enforcers_blockers (SeamPlacer.cpp:645-668): the painted seam facets of a volume (`local` is its mesh in its
/// own coordinates, `volume` its matrix), enforcers and blockers, through `trafo_centered() * get_matrix()` (the product
/// in double).
fn painted_seam(
    local: &TriangleMesh,
    facets: &FacetsAnnotation,
    volume: &[f64; 12],
    trafo_centered: &[f64; 12],
) -> (crate::triangle_mesh::indexed_triangle_set, crate::triangle_mesh::indexed_triangle_set) {
    let mut selector = crate::triangle_selector::TriangleSelector::new(local.clone(), 0.0);
    selector.deserialize(
        &facets.data,
        false,
        crate::triangle_selector::EnforcerBlockerType::EXTRUDER_MAX,
        crate::triangle_selector::EnforcerBlockerType::NONE,
        crate::triangle_selector::EnforcerBlockerType::NONE,
    );
    let m = compose12_rows(volume, trafo_centered);
    let through = |mut its: crate::triangle_mesh::indexed_triangle_set| {
        for v in its.vertices.iter_mut() {
            let (x, y, z) = (v.x as f64, v.y as f64, v.z as f64);
            v.x = (m[0] * x + m[1] * y + m[2] * z + m[9]) as f32;
            v.y = (m[3] * x + m[4] * y + m[5] * z + m[10]) as f32;
            v.z = (m[6] * x + m[7] * y + m[8] * z + m[11]) as f32;
        }
        its
    };
    let enforcers = through(selector.get_facets(crate::triangle_selector::EnforcerBlockerType::ENFORCER));
    let blockers = through(selector.get_facets(crate::triangle_selector::EnforcerBlockerType::BLOCKER));
    (enforcers, blockers)
}

/// The facets of the part `local` that are painted with fuzzy skin, through the two matrices `trafo() * get_matrix()` in
/// float, as `segmentation_by_painting()` (MultiMaterialSegmentation.cpp) reads `ModelVolume::fuzzy_skin_facets`.
fn painted_fuzzy_skin(local: &TriangleMesh, facets: &FacetsAnnotation, (trafo, volume): &([f64; 16], [f64; 16])) -> crate::normal_utils::indexed_triangle_set {
    use crate::triangle_selector::{EnforcerBlockerType, TriangleSelector};
    let mut selector = TriangleSelector::new(local.clone(), 0.0);
    selector.deserialize(&facets.data, false, EnforcerBlockerType::EXTRUDER_MAX, EnforcerBlockerType::NONE, EnforcerBlockerType::NONE);
    let mut its = selector.get_facets(EnforcerBlockerType::ENFORCER);
    let flat: Vec<f32> = its.vertices.iter().flat_map(|v| [v.x, v.y, v.z]).collect();
    let out = crate::triangle_mesh_slicer::transform_verts_affine_f32_pair(trafo, volume, &flat);
    for (v, moved) in its.vertices.iter_mut().zip(out.chunks_exact(3)) {
        (v.x, v.y, v.z) = (moved[0], moved[1], moved[2]);
    }
    its
}

/// The filaments (counted from 1) a painted mesh is painted with: the used states of its `mmu_segmentation_facets`.
fn painted_filaments(mesh: &TriangleMesh, mmu_facets: &FacetsAnnotation) -> Vec<u8> {
    if mmu_facets.is_empty() {
        return Vec::new();
    }
    use crate::triangle_selector::{EnforcerBlockerType, TriangleSelector};
    let mut selector = TriangleSelector::new(mesh.clone(), 0.0);
    selector.deserialize(&mmu_facets.data, false, EnforcerBlockerType::EXTRUDER_MAX, EnforcerBlockerType::NONE, EnforcerBlockerType::NONE);
    selector.used_states().into_iter().map(|state| state.0 as u8).collect()
}

pub fn load_3mf(path: &Path) -> Result<Loaded3mf> {
    Ok(load_3mf_model(path, false)?.0)
}

/// R1041 (#55 step 2, not wired yet): the model XML once per `<item>` of its `<build>`, each copy keeping only that
/// item, in the build's order. bbs_3mf.cpp `_load_model_from_file` makes one ModelObject per build item
/// (`_create_object_instance`, one instance each), where the Tier-1 parser merges every printable item into one
/// mesh; parsing these copies gives each item's own mesh, paint and negative volumes.
pub(crate) fn split_3mf_build_items(model_xml: &str) -> Vec<String> {
    let Some((build_start, build_end, items)) = build_item_ranges(model_xml) else { return Vec::new() };
    let build = &model_xml[build_start..build_end];
    items
        .iter()
        .map(|&(keep_start, keep_end)| {
            let mut out = String::with_capacity(model_xml.len());
            out.push_str(&model_xml[..build_start]);
            let mut cursor = 0;
            for &(s, e) in &items {
                if (s, e) == (keep_start, keep_end) {
                    continue;
                }
                out.push_str(&build[cursor..s]);
                cursor = e;
            }
            out.push_str(&build[cursor..]);
            out.push_str(&model_xml[build_end..]);
            out
        })
        .collect()
}

/// The `<build>` of a model XML (its start and the start of `</build>`) and each `<item .../>` (or
/// `<item ...>...</item>`) with its byte range inside the build; `None` without a build.
fn build_item_ranges(model_xml: &str) -> Option<(usize, usize, Vec<(usize, usize)>)> {
    let build_start = model_xml.find("<build")?;
    let build_end = model_xml[build_start..].find("</build>").map(|i| build_start + i)?;
    let build = &model_xml[build_start..build_end];
    let mut items: Vec<(usize, usize)> = Vec::new();
    let mut at = 0;
    while let Some(i) = build[at..].find("<item").map(|i| at + i) {
        let after = build[i + 5..].chars().next();
        if !matches!(after, Some(' ' | '\t' | '\n' | '\r' | '/' | '>')) {
            at = i + 5;
            continue;
        }
        let Some(tag_end) = build[i..].find('>').map(|j| i + j) else { break };
        let end = if build[..tag_end].ends_with('/') {
            tag_end + 1
        } else {
            match build[tag_end..].find("</item>") {
                Some(j) => tag_end + j + "</item>".len(),
                None => break,
            }
        };
        items.push((i, end));
        at = end;
    }
    Some((build_start, build_end, items))
}

/// R1045 THREEMF_UNPRINTABLE_ITEMS (faithful): the model XML without the build items whose `printable` attribute
/// reads as false, and whether any was dropped. bbs_3mf.cpp 4535-4537 reads the attribute with
/// `bbs_get_attribute_value_bool` (532-536: `(bool)::atoi(text)`, true when absent) into the instance's `printable`
/// (`_create_object_instance`, 4732), and PrintApply.cpp 147-148 (`print_objects_from_model_object`) gives a
/// PrintObject only the instances that are `is_printable()`: such an item never reaches the print. FIDELITY-NOTE:
/// a build whose every item is unprintable is kept (the pin's export then fails with "No object can be printed.
/// Maybe too small", which the port does not write).
fn threemf_drop_unprintable_items(model_xml: String) -> (String, bool) {
    if !crate::faithful_gate("THREEMF_UNPRINTABLE_ITEMS") {
        return (model_xml, false);
    }
    let Some((build_start, build_end, items)) = build_item_ranges(&model_xml) else { return (model_xml, false) };
    let build = &model_xml[build_start..build_end];
    let unprintable = threemf_unprintable_items(build, &items);
    if !unprintable.contains(&true) || !unprintable.contains(&false) {
        return (model_xml, false);
    }
    let mut out = String::with_capacity(model_xml.len());
    out.push_str(&model_xml[..build_start]);
    let mut cursor = 0;
    for (&(start, end), &drop) in items.iter().zip(&unprintable) {
        if drop {
            out.push_str(&build[cursor..start]);
            cursor = end;
        }
    }
    out.push_str(&build[cursor..]);
    out.push_str(&model_xml[build_end..]);
    (out, true)
}

/// R1045 THREEMF_UNPRINTABLE_ITEMS (faithful): the project's Model as the print sees it, for the steps that find the
/// live PrintObjects' model objects in it (the brim, the support, `Print::extruders()`): the instances that are not
/// printable left out, and the objects left with none (PrintApply.cpp 147-148, `print_objects_from_model_object`
/// takes only `is_printable()` instances; an object with none gives no PrintObject). Unchanged when no instance is
/// printable, as [`threemf_drop_unprintable_items`] keeps such a build.
fn threemf_model_for_print(model: &crate::model::Model) -> crate::model::Model {
    let mut model = model.clone();
    if crate::faithful_gate("THREEMF_UNPRINTABLE_ITEMS")
        && model.objects.iter().any(|object| object.instances.iter().any(|instance| instance.printable))
    {
        for object in model.objects.iter_mut() {
            object.instances.retain(|instance| instance.printable);
        }
        model.objects.retain(|object| !object.instances.is_empty());
    }
    model
}

/// R1045 THREEMF_UNPRINTABLE_ITEMS: per build item (byte ranges inside `build`), whether its `printable` attribute
/// reads as false: bbs_3mf.cpp 532-536 `(bool)::atoi(text)` (leading white space, a sign, then digits; non-zero is
/// printable), true when the attribute is absent.
fn threemf_unprintable_items(build: &str, items: &[(usize, usize)]) -> Vec<bool> {
    let c_atoi_nonzero = |text: &str| {
        let t = text.trim_start_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']);
        let t = t.strip_prefix(['+', '-']).unwrap_or(t);
        t.chars().take_while(char::is_ascii_digit).any(|c| c != '0')
    };
    items
        .iter()
        .map(|&(start, end)| {
            use quick_xml::{events::Event, Reader};
            let mut reader = Reader::from_str(&build[start..end]);
            match reader.read_event() {
                Ok(Event::Empty(tag) | Event::Start(tag)) => tag
                    .try_get_attribute("printable")
                    .ok()
                    .flatten()
                    .and_then(|a| a.unescape_value().ok().map(|v| !c_atoi_nonzero(&v)))
                    .unwrap_or(false),
                _ => false,
            }
        })
        .collect()
}

/// R1046 THREEMF_FRAME_ALL_VOLUMES: per build item (unprintable items left out, as THREEMF_UNPRINTABLE_ITEMS leaves
/// them), how many volumes its object has: the object's `part` entries in model_settings.config, one per volume of
/// every type (bbs_3mf.cpp `_add_model_config_file_to_archive`, 8646-8740). bbs_3mf.cpp 2639-2659 moves a volume's
/// offset into the instances only when `o->volumes.size() == 1`, so a model part with a modifier keeps its offset and
/// the PrintObject's centre (PrintObject.cpp 88, `raw_bounding_box()` of the model parts) is taken in the object's
/// frame. `None` for an item whose object model_settings.config does not list (the earlier one-volume reading stays).
fn threemf_build_item_volume_counts(input: &Path) -> Vec<Option<usize>> {
    use quick_xml::{events::Event, Reader};
    let Ok(file) = fs::File::open(input) else { return Vec::new() };
    let Ok(mut archive) = zip::ZipArchive::new(file) else { return Vec::new() };
    let read = |archive: &mut zip::ZipArchive<fs::File>, name: &str| -> String {
        let mut s = String::new();
        if let Ok(mut entry) = archive.by_name(name) {
            entry.read_to_string(&mut s).ok();
        }
        s
    };
    let (model_xml, _) = threemf_drop_unprintable_items(read(&mut archive, "3D/3dmodel.model"));
    let settings = read(&mut archive, "Metadata/model_settings.config");
    let mut counts: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    let mut reader = Reader::from_str(&settings);
    let mut object: Option<String> = None;
    loop {
        match reader.read_event() {
            Ok(Event::Start(tag)) | Ok(Event::Empty(tag)) => match tag.name().as_ref() {
                b"object" => {
                    object = tag.try_get_attribute("id").ok().flatten().and_then(|a| a.unescape_value().ok().map(|v| v.into_owned()));
                    if let Some(id) = &object {
                        counts.entry(id.clone()).or_default();
                    }
                }
                b"part" => {
                    if let Some(id) = &object {
                        *counts.entry(id.clone()).or_default() += 1;
                    }
                }
                _ => {}
            },
            Ok(Event::End(tag)) if tag.name().as_ref() == b"object" => object = None,
            Ok(Event::Eof) | Err(_) => break,
            _ => {}
        }
    }
    let mut out = Vec::new();
    let mut reader = Reader::from_str(&model_xml);
    let mut in_build = false;
    loop {
        match reader.read_event() {
            Ok(Event::Start(tag)) if tag.name().as_ref() == b"build" => in_build = true,
            Ok(Event::End(tag)) if tag.name().as_ref() == b"build" => in_build = false,
            Ok(Event::Start(tag)) | Ok(Event::Empty(tag)) if in_build && tag.name().as_ref() == b"item" => {
                let id = tag.try_get_attribute("objectid").ok().flatten().and_then(|a| a.unescape_value().ok().map(|v| v.into_owned()));
                out.push(id.and_then(|id| counts.get(&id).copied()).filter(|&n| n > 0));
            }
            Ok(Event::Eof) | Err(_) => break,
            _ => {}
        }
    }
    out
}

/// R1045 THREEMF_UNPRINTABLE_ITEMS: whether the project has build items and none of them is printable. The pin then
/// applies a Print without objects, and its export throws (GCode.cpp 2812-2814 and 2828-2830: "No object can be printed. Maybe too
/// small"), which main.cpp 12304-12309 reports as a slicing_error of phase export_gcode, exit 1.
fn threemf_every_item_unprintable(input: &Path) -> bool {
    let Ok(file) = fs::File::open(input) else { return false };
    let Ok(mut archive) = zip::ZipArchive::new(file) else { return false };
    let mut model_xml = String::new();
    match archive.by_name("3D/3dmodel.model") {
        Ok(mut entry) => {
            if entry.read_to_string(&mut model_xml).is_err() {
                return false;
            }
        }
        Err(_) => return false,
    }
    let Some((build_start, build_end, items)) = build_item_ranges(&model_xml) else { return false };
    let unprintable = threemf_unprintable_items(&model_xml[build_start..build_end], &items);
    !unprintable.is_empty() && unprintable.iter().all(|&u| u)
}

/// R1047 CLI_GCODE_PATH_CONFLICT_REFUSAL (faithful): the slice mode stops a plate whose toolpaths meet before any
/// G-code (main.cpp 12177-12187): `print.get_conflict_string()` (Print.hpp 1147-1155) after Print::process, the
/// `plate_error` event, the outcome CLI_GCODE_PATH_CONFLICTS with the conflict and a full stop, exit 155 (-101).
#[derive(Debug)]
pub struct GcodePathConflictRefusal {
    pub conflict: String,
}

impl std::fmt::Display for GcodePathConflictRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.conflict)
    }
}

impl std::error::Error for GcodePathConflictRefusal {}

impl GcodePathConflictRefusal {
    /// main.cpp 12184: the plate_error event, keys in nlohmann's (sorted) order (main.cpp 191-209 `emit_event`).
    pub fn event_record(&self) -> String {
        let event = serde_json::json!({"event": "plate_error", "message": self.conflict, "tag": "GcodePathConflicts"});
        format!("\n[[SLICER_EVENT]] {event}\n")
    }
    /// main.cpp 12183 `set_outcome_failure(outcome, CLI_GCODE_PATH_CONFLICTS, conflict + ".")`: the code's sentence, a
    /// space, the conflict and a full stop (stderr after "Error: ", and result.json's error_string).
    pub fn error_string(&self) -> String {
        cli_failure_reason::FailureOutcome::new(crate::utils::CLI_GCODE_PATH_CONFLICTS, &self.detail()).error_string
    }

    /// The conflict with its full stop.
    pub fn detail(&self) -> String {
        format!("{}.", self.conflict)
    }

    /// src/cli_plate_print.cpp:1163-1187: the engine's conflict and what moves the two apart. `objects_arranged`: the run has
    /// placed the plate's objects itself.
    pub fn new(conflict: &str, objects_arranged: bool, tower_misfit: &PrimeTowerMisfit) -> Self {
        let mut conflict = conflict.to_owned();
        if conflict.to_lowercase().contains("tower") && !tower_misfit.sentence.is_empty() {
            conflict += ". ";
            conflict += tower_misfit.sentence.trim_end_matches('.');
        } else if conflict.to_lowercase().contains("tower") {
            conflict += ". Here the tower is moved with --wipe-tower-x and --wipe-tower-y (mm from the plate's front left corner)";
            if !objects_arranged {
                conflict += ", and --arrange 1 places the plate's objects and the tower again";
            }
        } else if !objects_arranged {
            conflict += ". The prime tower is not part of it: these two objects' toolpaths cross (supports and brims count). Give --arrange 1 to space the plate's objects again";
        }
        Self { conflict }
    }
}

/// R1054 CLI_ARRANGE_FAILED_REFUSAL (faithful): the plate's arrangement left an object off the bed (main.cpp
/// 4731-4759 `arrange_on_bed`): CLI_OBJECT_ARRANGE_FAILED with the sentence of `detail`, the `plate_error` event
/// `ArrangeFailed` (4758), and the run ended at 11339-11343.
#[derive(Debug)]
pub struct ArrangeRefusal {
    pub detail: String,
    /// R1055 CLI_OBJECT_LARGER_THAN_BED_REFUSAL (faithful): the object larger than the bed (main.cpp 4493-4511),
    /// refused before the arrangement with CLI_NO_SUITABLE_OBJECTS and the event `ObjectLargerThanBed`; `None`
    /// for the arrangement's own refusal (4731-4759).
    pub larger_than_bed: Option<String>,
}

impl std::fmt::Display for ArrangeRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.error_string())
    }
}

impl std::error::Error for ArrangeRefusal {}

impl ArrangeRefusal {
    /// main.cpp 3189-3196 `set_outcome_failure`: the code's sentence, then " " and the detail.
    pub fn error_string(&self) -> String {
        format!("{} {}", cli_error_sentence(self.code()), self.detail)
    }

    /// main.cpp 4506 CLI_NO_SUITABLE_OBJECTS for an object larger than the bed, 4757 CLI_OBJECT_ARRANGE_FAILED.
    pub fn code(&self) -> i32 {
        if self.larger_than_bed.is_some() {
            crate::utils::CLI_NO_SUITABLE_OBJECTS
        } else {
            crate::utils::CLI_OBJECT_ARRANGE_FAILED
        }
    }

    /// main.cpp 4507-4508 and 4758 `emit_event`: the record on stdout, keys in nlohmann's (sorted) order.
    pub fn event_record(&self) -> String {
        let mut m = serde_json::Map::new();
        m.insert("event".into(), "plate_error".into());
        m.insert("message".into(), self.detail.clone().into());
        if let Some(object) = &self.larger_than_bed {
            m.insert("object".into(), object.clone().into());
        }
        m.insert("tag".into(), if self.larger_than_bed.is_some() { "ObjectLargerThanBed" } else { "ArrangeFailed" }.into());
        format!("\n[[SLICER_EVENT]] {}\n", serde_json::Value::Object(m))
    }
}

/// A model file that could not be loaded (cli_load_slice_inputs.cpp 99-114).
#[derive(Debug)]
pub struct ModelLoadRefusal {
    /// The run's first model file: the one the record names.
    pub path: String,
    /// What was wrong with which file; `None` for a run of one STL, which keeps its short refusal.
    pub detail: Option<String>,
    pub code: i32,
}

impl std::fmt::Display for ModelLoadRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match &self.detail {
            Some(detail) => write!(f, "Error: {detail}"),
            None => f.write_str("Failed to load STL file"),
        }
    }
}

impl std::error::Error for ModelLoadRefusal {}

impl ModelLoadRefusal {
    pub fn error_string(&self) -> String {
        match &self.detail {
            Some(detail) => format!("{} {detail}", cli_error_sentence(self.code)),
            None => cli_error_sentence(self.code).to_owned(),
        }
    }

    pub fn event_record(&self) -> Option<String> {
        let detail = self.detail.as_ref()?;
        Some(serde_json::json!({"event": "load_error", "message": detail, "path": self.path, "tag": "ModelLoadFailed"}).to_string())
    }
}

/// R1047 CLI_POST_SLICE_CHECKS (faithful): the slice mode's checks after the export (main.cpp 5361-5423
/// `post_slice_checks`, run at 12232), a failed one ending the plate with its code: the sentence, then the detail.
#[derive(Debug)]
pub struct PostSliceRefusal {
    pub code: i32,
    pub detail: String,
    /// The detail stands alone, without the sentence of its code.
    pub without_the_code: bool,
}

impl std::fmt::Display for PostSliceRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.error_string())
    }
}

impl std::error::Error for PostSliceRefusal {}

impl PostSliceRefusal {
    pub fn new(code: i32, detail: String) -> Self {
        Self { code, detail, without_the_code: false }
    }

    /// main.cpp 3189-3196 `set_outcome_failure`: the code's sentence, then " " and the detail when there is one.
    pub fn error_string(&self) -> String {
        if self.without_the_code {
            return self.detail.clone();
        }
        let mut out = cli_error_sentence(self.code).to_owned();
        if !self.detail.is_empty() {
            out += " ";
            out += &self.detail;
        }
        out
    }
}

/// src/cli_plate_report.cpp:536-552 `label_names`: the objects a G-code check names, "the prime tower, skirt or brim" for a
/// negative label, each name once, comma separated. `model` is the print's.
fn post_slice_label_names(model: Option<&crate::model::Model>, labels: &std::collections::BTreeSet<i32>) -> String {
    let mut out = String::new();
    for &label in labels {
        let name = if label < 0 {
            "the prime tower, skirt or brim".to_owned()
        } else {
            let mut name = String::new();
            for object in model.into_iter().flat_map(|model| &model.objects) {
                if object.instances.iter().any(|instance| instance.get_labeled_id() as i32 == label) {
                    name = format!("'{}'", object.name);
                }
            }
            if name.is_empty() {
                name = format!("object {}", label);
            }
            name
        };
        if out.contains(&name) {
            continue;
        }
        if !out.is_empty() {
            out += ", ";
        }
        out += &name;
    }
    out
}

/// main.cpp 5361-5423 `post_slice_checks`, after the conflict check the slice mode already made before the export
/// (12177-12187): the critical slicing warnings, the G-code check's bits (5385-5410) and the unprintable first-layer
/// filaments (5411-5419).
fn post_slice_checks(print: &Print, plate: &mut SliceModePlate, plate_id: i32) -> Option<PostSliceRefusal> {
    if let Some(refusal) = cli_run_steps::strict_refusal(print.no_check) {
        return Some(refusal);
    }
    if let Some(warning) = plate_report::critical_warning(print) {
        return Some(PostSliceRefusal::new(crate::utils::CLI_SLICING_ERROR, cli_failure_reason::engine_reason(&warning.message)));
    }
    plate_report::warn_oversized_tower(print, plate, plate_id);
    if let Some(check) = print.export_gcode_check() {
        let code = check.error_code;
        if code != 0 && code != (1 << 11) {
            let mut labels = std::collections::BTreeSet::new();
            for entries in check.print_area_error_infos.values().chain(check.print_height_error_infos.values()) {
                for &(_filament, label) in entries {
                    labels.insert(label);
                }
            }
            let where_ = post_slice_label_names(print.extruders_model(), &labels);
            let refusal = if code & 0b1100 != 0 {
                let mut detail = if where_.is_empty() {
                    "The objects themselves are inside the bed, so the cause is the prime tower, a skirt, a brim or support.".to_owned()
                } else {
                    format!("It comes from {}.", where_)
                };
                if labels.iter().next().is_some_and(|&l| l < 0) {
                    detail += " ";
                    detail += print.tower_misfit.advice_or("Move the prime tower with --wipe-tower-x and --wipe-tower-y, or turn it off with --enable-prime-tower=0.");
                }
                PostSliceRefusal::new(crate::utils::CLI_GCODE_PATH_OUTSIDE, detail)
            } else if code & 0b10000 != 0 {
                PostSliceRefusal::new(
                    crate::utils::CLI_GCODE_IN_WRAPPING_DETECT_AREA,
                    if where_.is_empty() { String::new() } else { format!("It comes from {}.", where_) },
                )
            } else {
                // On such a printer each nozzle reaches only a part of the bed.
                let from = if where_.is_empty() { String::new() } else { format!("It comes from {}. ", where_) };
                PostSliceRefusal::new(
                    crate::utils::CLI_GCODE_PATH_IN_UNPRINTABLE_AREA,
                    format!("{from}Each nozzle of this printer reaches only a part of the bed; --arrange 1 places the plate's objects again."),
                )
            };
            return Some(refusal);
        }
    }
    if let Some((conflict, plate_name)) = print.export_filament_printable() {
        if !conflict.is_empty() {
            let slots: Vec<String> = conflict.iter().map(|f| (f + 1).to_string()).collect();
            return Some(PostSliceRefusal::new(
                crate::utils::CLI_FILAMENT_UNPRINTABLE_ON_FIRST_LAYER,
                format!("Filament slot(s) {} cannot print on the {} plate.", slots.join(", "), plate_name),
            ));
        }
    }
    None
}

/// An exception the pin's G-code export throws, as main.cpp 12304-12309 reports it: the `slicing_error` event of phase
/// `export_gcode` with the exception's `typeid(e).name()` as its kind, and the sentence on stderr (src/engine_cli.rs).
#[derive(Debug)]
pub struct ExportSlicingError {
    /// `typeid(e).name()` under the pin's compiler (Itanium mangling), e.g. `N6Slic3r12SlicingErrorE`.
    pub kind: &'static str,
    pub message: String,
}

impl ExportSlicingError {
    /// `Slic3r::SlicingError`
    pub const SLICING_ERROR: &'static str = "N6Slic3r12SlicingErrorE";
    /// `Slic3r::InvalidArgument`
    pub const INVALID_ARGUMENT: &'static str = "N6Slic3r15InvalidArgumentE";
    /// `Slic3r::SlicingErrors`, one line for each object (src/cli_plate_print.cpp:1196-1209).
    pub const SLICING_ERRORS: &'static str = "SlicingErrors";
}

impl std::fmt::Display for ExportSlicingError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.message)
    }
}

impl std::error::Error for ExportSlicingError {}

/// R1041 (#55 step 2, not wired yet): one [`Parsed3mfModel`] per build item of the project, in the build's order, the
/// production extension's model parts read for every item (bbs_3mf.cpp `_load_model_from_file`, one ModelObject per
/// item). The live 3MF path still slices the merged model ([`load_3mf_model`]).
pub(crate) fn load_3mf_build_items(path: &Path) -> Result<Vec<Parsed3mfModel>> {
    use zip::ZipArchive;
    let file = fs::File::open(path).with_context(|| format!("Failed to open 3MF file: {:?}", path))?;
    let mut archive = ZipArchive::new(file).with_context(|| format!("Failed to read 3MF ZIP: {:?}", path))?;
    let mut model_settings = String::new();
    if let Ok(mut entry) = archive.by_name("Metadata/model_settings.config") {
        entry.read_to_string(&mut model_settings).ok();
    }
    let negative_ids = parse_negative_part_ids_from_model_settings(&model_settings);
    let model_xml = {
        let mut entry = archive.by_name("3D/3dmodel.model").with_context(|| "3MF file missing 3D/3dmodel.model")?;
        let mut buf = String::new();
        entry.read_to_string(&mut buf).with_context(|| "Failed to read 3D/3dmodel.model")?;
        buf
    };
    let (model_xml, _) = threemf_drop_unprintable_items(model_xml);
    let model_xml = splice_3mf_production_parts_items(&model_xml, &mut archive, true).unwrap_or(model_xml);
    split_3mf_build_items(&model_xml)
        .iter()
        .map(|xml| parse_3mf_model_xml_with_negatives(xml, &negative_ids))
        .collect()
}

struct ScopedModelSettings {
    region_geometry: bool,
    scarf: bool,
    filament: bool,
    /// R1022 — an object may carry its own layer height, height ranges or a
    /// variable layer height profile (bbs_3mf.cpp 175-176).
    layering: bool,
}

// bbs_3mf.cpp 2676-2701 supplies object slot one on import. An ordinary
// object with only that assignment can use the existing geometry pass.
fn has_scoped_filament_setting(xml: &str) -> bool {
    use quick_xml::{events::Event, Reader};
    let mut reader = Reader::from_str(xml);
    loop {
        match reader.read_event() {
            Ok(Event::Empty(tag) | Event::Start(tag)) if tag.name().as_ref() == b"metadata" => {
                let attr = |name: &str| tag.try_get_attribute(name).ok().flatten()
                    .and_then(|a| a.unescape_value().ok().map(|s| s.into_owned()));
                let Some(key) = attr("key") else { continue };
                if FEATURE_FILAMENT_KEYS.contains(&key.as_str()) {
                    return true;
                }
                if key == "extruder" {
                    let slot = attr("value").and_then(|value| value.trim().parse::<i32>().ok());
                    let is_default = match slot {
                        Some(1) => crate::engine::engine().front_end_takes_filament_one_as_default(),
                        _ => slot == Some(0),
                    };
                    if !is_default {
                        return true;
                    }
                }
            }
            Ok(Event::Eof) | Err(_) => return false,
            _ => {}
        }
    }
}

fn load_3mf_model(path: &Path, inspect_settings: bool) -> Result<(Loaded3mf, ScopedModelSettings)> {
    load_3mf_model_items(path, inspect_settings, false)
}

/// [`load_3mf_model`]; with `first_item_only` (R1041 THREEMF_SEVERAL_OBJECTS) the project's first build item alone, its
/// model parts read although the build has several items (the others become PrintObjects of their own).
fn load_3mf_model_items(path: &Path, inspect_settings: bool, first_item_only: bool) -> Result<(Loaded3mf, ScopedModelSettings)> {
    use zip::ZipArchive;

    let file =
        fs::File::open(path).with_context(|| format!("Failed to open 3MF file: {:?}", path))?;
    let mut archive =
        ZipArchive::new(file).with_context(|| format!("Failed to read 3MF ZIP: {:?}", path))?;

    // Try to extract settings
    let settings_json = if let Ok(mut entry) = archive.by_name("Metadata/project_settings.config") {
        let mut buf = String::new();
        entry.read_to_string(&mut buf).ok();
        Some(buf)
    } else {
        None
    };

    let mut model_settings = String::new();
    if let Ok(mut entry) = archive.by_name("Metadata/model_settings.config") {
        entry.read_to_string(&mut model_settings).ok();
    }
    let identify_ids = parse_identify_ids_from_model_settings(&model_settings);
    let negative_ids = parse_negative_part_ids_from_model_settings(&model_settings);

    // Ordinary 3MFs need only the existing geometry pass. Consult the full
    // importer for potential scarf or filament overrides. Account for XML
    // character references and the importer's case-insensitive entry names.
    let may_override = |xml: &str| {
        let decoded = quick_xml::escape::unescape(xml);
        decoded.map_or(true, |text| {
            ["enable_circle_compensation", "apply_scarf_seam_on_circles", "seam_slope_type"]
                .iter().any(|key| text.contains(key))
        })
    };
    let check_scarf = inspect_settings && crate::faithful_gate("PRINT_APPLY_SCARF_SEAM");
    let check_filament = inspect_settings
        && crate::faithful_gate("SCOPED_MODEL_FILAMENT")
        && crate::faithful_gate("REGION_CONFIG_WALL_FILAMENT")
        && crate::faithful_gate("REGION_CONFIG_INFILL_FILAMENTS")
        && crate::faithful_gate("REGION_CONFIG_FILAMENT_CLAMP");
    let check_region_geometry = inspect_settings && crate::faithful_gate("MODEL_REGION_WALL_LOOPS");
    let split_geometry = check_region_geometry && crate::faithful_gate("MODEL_GEOMETRY_REGIONS");
    let may_set_geometry = |xml: &str| quick_xml::escape::unescape(xml).map_or(true, |text|
        text.contains("wall_loops") || (split_geometry && text.contains("sparse_infill_density")));
    let mut scoped = ScopedModelSettings {
        region_geometry: check_region_geometry && may_set_geometry(&model_settings),
        scarf: check_scarf && may_override(&model_settings),
        filament: check_filament && has_scoped_filament_setting(&model_settings),
        layering: inspect_settings && crate::faithful_gate("LIVE_OBJECT_LAYER_HEIGHTS") && {
            use crate::format::bbs_3mf::{BBS_LAYER_HEIGHTS_PROFILE_FILE, LAYER_CONFIG_RANGES_FILE};
            quick_xml::escape::unescape(&model_settings).map_or(true, |text| text.contains("\"layer_height\""))
                || archive.file_names().any(|name| {
                    let normalized = name.replace('\\', "/");
                    normalized.eq_ignore_ascii_case(LAYER_CONFIG_RANGES_FILE) || normalized.eq_ignore_ascii_case(BBS_LAYER_HEIGHTS_PROFILE_FILE)
                })
        },
    };
    if (check_scarf && !scoped.scarf) || (check_filament && !scoped.filament) || (check_region_geometry && !scoped.region_geometry) {
        use crate::format::bbs_3mf::{BBS_MODEL_CONFIG_FILE, LAYER_CONFIG_RANGES_FILE};
        let config_entries: Vec<String> = archive.file_names().filter(|name| {
            let normalized = name.replace('\\', "/");
            (((check_scarf && !scoped.scarf) || split_geometry) && normalized.eq_ignore_ascii_case(LAYER_CONFIG_RANGES_FILE))
                || (*name != BBS_MODEL_CONFIG_FILE && normalized.eq_ignore_ascii_case(BBS_MODEL_CONFIG_FILE))
        }).map(str::to_owned).collect();
        for name in config_entries {
            let mut xml = String::new();
            archive.by_name(&name)?.read_to_string(&mut xml)?;
            scoped.region_geometry |= check_region_geometry && may_set_geometry(&xml);
            scoped.scarf |= check_scarf && may_override(&xml);
            if check_filament && !scoped.filament && name.replace('\\', "/").eq_ignore_ascii_case(BBS_MODEL_CONFIG_FILE) {
                scoped.filament = has_scoped_filament_setting(&xml);
            }
        }
    }

    // Read the 3D model XML
    let model_xml = {
        let mut entry = archive
            .by_name("3D/3dmodel.model")
            .with_context(|| "3MF file missing 3D/3dmodel.model")?;
        let mut buf = String::new();
        entry
            .read_to_string(&mut buf)
            .with_context(|| "Failed to read 3D/3dmodel.model")?;
        buf
    };
    // R1045 THREEMF_UNPRINTABLE_ITEMS: the items that never reach the print are left out; the label ids then follow
    // the items that are left (the plate's `model_instance` list names the dropped ones too). FIDELITY-NOTE: an
    // item's label id is that of its object's first instance (threemf_build_item_identify_ids).
    let (model_xml, dropped_items) = threemf_drop_unprintable_items(model_xml);
    let identify_ids = if dropped_items {
        threemf_build_item_identify_ids(path).into_iter().flatten().collect()
    } else {
        identify_ids
    };

    // R1038 THREEMF_PRODUCTION_PARTS (faithful): a project that keeps its meshes in model parts
    // (`<component p:path="/3D/Objects/object_N.model" objectid=...>`, the 3MF production extension Bambu Studio
    // writes, bbs_3mf.cpp _load_model_from_file / _extract_model_from_archive) has those parts' objects read too:
    // they go into the main model's resources, where the component's objectid finds them.
    let model_xml = if first_item_only {
        let spliced = splice_3mf_production_parts_items(&model_xml, &mut archive, true).unwrap_or(model_xml);
        split_3mf_build_items(&spliced).into_iter().next().unwrap_or(spliced)
    } else if crate::faithful_gate("THREEMF_PRODUCTION_PARTS") {
        splice_3mf_production_parts(&model_xml, &mut archive).unwrap_or(model_xml)
    } else {
        model_xml
    };

    // Parse vertices, triangles, and painted-MMU state from the XML
    let parsed = parse_3mf_model_xml_with_negatives(&model_xml, &negative_ids)?;
    Ok((Loaded3mf {
        mesh: parsed.mesh,
        settings_json,
        identify_ids,
        mmu_facets: parsed.mmu_facets,
        seam_facets: parsed.seam_facets,
        fuzzy_skin_facets: parsed.fuzzy_skin_facets,
        negative_mesh: parsed.negative_mesh,
        paint_segments: parsed.paint_segments,
        paint_raw_vertices: parsed.paint_raw_vertices,
        paint_instance_matrix: parsed.paint_instance_matrix,
        negative_segments: parsed.negative_segments,
    }, scoped))
}

/// R703 — the `<object id>`s that `Metadata/model_settings.config` marks
/// `subtype="negative_part"`.
///
/// BambuStudio writes one `<part id="N" subtype="...">` per volume, and that id
/// is the same one `3D/3dmodel.model` uses for `<object id="N">` — verified on
/// Majora, whose model declares 1 `normal_part` (object 1) and 6 `negative_part`
/// (objects 2-7), with object 8 the container referencing components 1..7.
///
/// Only `negative_part` is returned. `modifier_part` and anything unrecognised
/// stay excluded, matching the existing conservative behaviour: a modifier
/// merged as positive solid would be worse than omitting it, and modifiers need
/// the Tier-2 ModelVolume work.
pub fn parse_negative_part_ids_from_model_settings(xml: &str) -> std::collections::HashSet<u32> {
    use quick_xml::events::Event;
    use quick_xml::Reader;

    let mut out = std::collections::HashSet::new();
    let mut reader = Reader::from_str(xml);
    reader.trim_text(true);
    let mut buf = Vec::new();
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(ref e)) | Ok(Event::Empty(ref e)) => {
                if e.name().as_ref() == b"part" {
                    let mut id: Option<u32> = None;
                    let mut subtype = String::new();
                    for attr in e.attributes().flatten() {
                        match attr.key.as_ref() {
                            b"id" => {
                                id = String::from_utf8_lossy(&attr.value).parse::<u32>().ok();
                            }
                            b"subtype" => {
                                subtype = String::from_utf8_lossy(&attr.value).to_string();
                            }
                            _ => {}
                        }
                    }
                    if subtype == "negative_part" {
                        if let Some(i) = id {
                            out.insert(i);
                        }
                    }
                }
            }
            Ok(Event::Eof) => break,
            Err(_) => break,
            _ => {}
        }
        buf.clear();
    }
    out
}

/// Parse identify_ids from Metadata/model_settings.config XML.
/// Returns a list of identify_ids in the order they appear in the plate's
/// model_instance elements.
///
/// C++ reference: _BBS_3MF_Importer::_handle_end_model_instance() line 4666
/// sets obj_inst_map[object_id] = (instance_id, identify_id)
fn parse_identify_ids_from_model_settings(xml: &str) -> Vec<usize> {
    use quick_xml::events::Event;
    use quick_xml::Reader;

    let mut ids: Vec<usize> = Vec::new();
    let mut reader = Reader::from_str(xml);
    reader.trim_text(true);

    // Track current model_instance state
    let mut in_model_instance = false;
    let mut current_identify_id: Option<usize> = None;

    let mut buf = Vec::new();
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(ref e)) => {
                let name_bytes = e.name().as_ref().to_vec();
                let name = std::str::from_utf8(&name_bytes).unwrap_or("").to_string();
                if name == "model_instance" {
                    in_model_instance = true;
                    current_identify_id = None;
                }
                if in_model_instance && name == "metadata" {
                    let mut key = String::new();
                    let mut value = String::new();
                    for attr in e.attributes().flatten() {
                        let k = std::str::from_utf8(attr.key.as_ref())
                            .unwrap_or("")
                            .to_string();
                        let v = std::str::from_utf8(&attr.value).unwrap_or("").to_string();
                        match k.as_str() {
                            "key" => key = v,
                            "value" => value = v,
                            _ => {}
                        }
                    }
                    if key == "identify_id" {
                        if let Ok(id) = value.parse::<usize>() {
                            current_identify_id = Some(id);
                        }
                    }
                }
            }
            Ok(Event::Empty(ref e)) => {
                let name_bytes = e.name().as_ref().to_vec();
                let name = std::str::from_utf8(&name_bytes).unwrap_or("").to_string();
                if in_model_instance && name == "metadata" {
                    let mut key = String::new();
                    let mut value = String::new();
                    for attr in e.attributes().flatten() {
                        let k = std::str::from_utf8(attr.key.as_ref())
                            .unwrap_or("")
                            .to_string();
                        let v = std::str::from_utf8(&attr.value).unwrap_or("").to_string();
                        match k.as_str() {
                            "key" => key = v,
                            "value" => value = v,
                            _ => {}
                        }
                    }
                    if key == "identify_id" {
                        if let Ok(id) = value.parse::<usize>() {
                            current_identify_id = Some(id);
                        }
                    }
                }
            }
            Ok(Event::End(ref e)) => {
                let name_bytes = e.name().as_ref().to_vec();
                let name = std::str::from_utf8(&name_bytes).unwrap_or("").to_string();
                if name == "model_instance" {
                    if let Some(id) = current_identify_id.take() {
                        ids.push(id);
                    }
                    in_model_instance = false;
                }
            }
            Ok(Event::Eof) => break,
            Err(_) => break,
            _ => {}
        }
        buf.clear();
    }
    ids
}

/// Parse a 3MF 3dmodel.model XML string to extract vertices and triangles.
///
/// The XML format is:
///   <mesh>
///     <vertices>
///       <vertex x="..." y="..." z="..." />
///     </vertices>
///     <triangles>
///       <triangle v1="..." v2="..." v3="..." />
///     </triangles>
///   </mesh>
///
/// Tier-1 scope: only meshes stored inline in `3D/3dmodel.model` are read.
/// A 3MF that stores its mesh in external `/3D/Objects/*.model` parts (the 3MF
/// production extension, referenced via `<component p:path=...>`) yields no
/// inline mesh and returns a descriptive error.
///
/// Painted-MMU per-triangle attributes (`paint_color` /
/// `slic3rpe:mmu_segmentation`) are captured into
/// [`Parsed3mfModel::mmu_facets`], indexed by merged-mesh triangle order.
pub fn parse_3mf_model_xml(xml: &str) -> Result<Parsed3mfModel> {
    parse_3mf_model_xml_with_negatives(xml, &std::collections::HashSet::new())
}

/// R703 — as [`parse_3mf_model_xml`], but `negative_ids` names the `<object id>`s
/// that `Metadata/model_settings.config` marks `subtype="negative_part"`. Those
/// are instantiated into a SEPARATE mesh (same transforms) instead of being
/// dropped, so the slicer can subtract them per layer the way C++ does.
///
/// In BambuStudio 3MFs the model_settings `<part id="N">` and the 3dmodel
/// `<object id="N">` share the same id space (verified on Majora: object 1 =
/// `normal_part`, objects 2-7 = the six `negative_part`s, object 8 = the
/// container whose components are 1..7), so the set is used directly.
pub fn parse_3mf_model_xml_with_negatives(
    xml: &str,
    negative_ids: &std::collections::HashSet<u32>,
) -> Result<Parsed3mfModel> {
    use quick_xml::events::Event;
    use quick_xml::Reader;

    // 3MF structure: <resources> has <object> elements with meshes,
    // <build> has <item> elements with transforms referencing objects.
    // Objects can also have <components> that reference other objects.

    // Collect all objects (meshes) by ID
    struct MeshData {
        vertices: Vec<Point3F>,
        triangles: Vec<[u32; 3]>,
        /// Per-triangle painted-MMU string (`paint_color` in BambuStudio 3MFs,
        /// `slic3rpe:mmu_segmentation` in PrusaSlicer ones), parallel to
        /// `triangles`. `None` = unpainted (base filament).
        paints: Vec<Option<String>>,
        /// Per-triangle painted-seam string (`paint_seam`, bbs_3mf.cpp:296),
        /// parallel to `triangles`.
        seam_paints: Vec<Option<String>>,
        /// Per-triangle painted fuzzy skin (`paint_fuzzy_skin`, `paint_fuzzy` before), parallel to `triangles`.
        fuzzy_paints: Vec<Option<String>>,
        components: Vec<(u32, [f64; 12])>, // (objectid, transform)
        /// `<object type="...">` — defaults to "model" per the 3MF core spec.
        /// BambuStudio stores negative/modifier volumes as `type="other"`
        /// objects referenced via `<component>` (their real role lives in
        /// Metadata/model_settings.config `subtype`, e.g. `negative_part`).
        /// Tier-1 merges only printable `model` geometry and SKIPS the rest —
        /// unioning a negative part as positive solid is worse than omitting
        /// it, and true boolean subtraction needs the Tier-2 ModelVolume work.
        is_model: bool,
    }

    let mut objects: std::collections::HashMap<u32, MeshData> = std::collections::HashMap::new();
    // `has_external_components` is set when a <component> carries a `p:path`
    // attribute, i.e. the mesh lives in an external `/3D/Objects/*.model` part
    // (the 3MF production extension). The Tier-1 reader only parses the single
    // `3D/3dmodel.model`, so such a 3MF yields no inline mesh — we detect it to
    // emit a clear error instead of a cryptic "0 vertices".
    let mut has_external_components = false;
    let mut build_items: Vec<(u32, [f64; 12])> = Vec::new(); // (objectid, transform)

    let identity: [f64; 12] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];

    fn parse_transform(s: &str) -> [f64; 12] {
        let vals: Vec<f64> = s
            .split_whitespace()
            .filter_map(|v| v.parse::<f64>().ok())
            .collect();
        if vals.len() >= 12 {
            // 3MF stores the affine transform COLUMN-major: the 12 values are
            // 4 columns of 3 rows (3 basis-vector columns + a translation
            // column). See BambuStudio's get_transform_from_3mf_specs_string
            // (Format/3mf.cpp:224-231), which fills a 4x3 and transposes.
            // `apply_transform`/`compose_transforms` below use a row-major 3x3
            // plus translation, so transpose the rotation block here. (A pure
            // translation or identity is unchanged by this, which is why
            // STL-sourced / benchy 3MFs sliced correctly before this fix; a
            // real rotation like Majora's Mask did not.)
            [
                vals[0], vals[3], vals[6], // row 0
                vals[1], vals[4], vals[7], // row 1
                vals[2], vals[5], vals[8], // row 2
                vals[9], vals[10], vals[11], // translation
            ]
        } else {
            [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
        }
    }

    fn apply_transform(p: &Point3F, t: &[f64; 12]) -> Point3F {
        Point3F {
            x: t[0] * p.x + t[1] * p.y + t[2] * p.z + t[9],
            y: t[3] * p.x + t[4] * p.y + t[5] * p.z + t[10],
            z: t[6] * p.x + t[7] * p.y + t[8] * p.z + t[11],
        }
    }

    fn compose_transforms(a: &[f64; 12], b: &[f64; 12]) -> [f64; 12] {
        // a applied first, then b: result = b * a
        [
            b[0] * a[0] + b[1] * a[3] + b[2] * a[6],
            b[0] * a[1] + b[1] * a[4] + b[2] * a[7],
            b[0] * a[2] + b[1] * a[5] + b[2] * a[8],
            b[3] * a[0] + b[4] * a[3] + b[5] * a[6],
            b[3] * a[1] + b[4] * a[4] + b[5] * a[7],
            b[3] * a[2] + b[4] * a[5] + b[5] * a[8],
            b[6] * a[0] + b[7] * a[3] + b[8] * a[6],
            b[6] * a[1] + b[7] * a[4] + b[8] * a[7],
            b[6] * a[2] + b[7] * a[5] + b[8] * a[8],
            b[0] * a[9] + b[1] * a[10] + b[2] * a[11] + b[9],
            b[3] * a[9] + b[4] * a[10] + b[5] * a[11] + b[10],
            b[6] * a[9] + b[7] * a[10] + b[8] * a[11] + b[11],
        ]
    }

    let mut reader = Reader::from_str(xml);
    reader.trim_text(true);
    let mut buf = Vec::new();
    let mut current_object_id: Option<u32> = None;
    let mut in_mesh = false;

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(Event::Start(ref e)) | Ok(Event::Empty(ref e)) => {
                let local_name = e.local_name();
                match local_name.as_ref() {
                    b"object" => {
                        let mut id = 0u32;
                        // 3MF core spec: the `type` attribute defaults to "model".
                        let mut is_model = true;
                        for attr in e.attributes().flatten() {
                            match attr.key.local_name().as_ref() {
                                b"id" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        id = s.parse().unwrap_or(0);
                                    }
                                }
                                b"type" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        is_model = s == "model";
                                    }
                                }
                                _ => {}
                            }
                        }
                        current_object_id = Some(id);
                        let entry = objects.entry(id).or_insert_with(|| MeshData {
                            vertices: Vec::new(),
                            triangles: Vec::new(),
                            paints: Vec::new(),
                            seam_paints: Vec::new(),
                            fuzzy_paints: Vec::new(),
                            components: Vec::new(),
                            is_model,
                        });
                        entry.is_model = is_model;
                    }
                    b"mesh" => {
                        in_mesh = true;
                    }
                    b"vertex" if in_mesh => {
                        let mut x = 0.0f64;
                        let mut y = 0.0f64;
                        let mut z = 0.0f64;
                        for attr in e.attributes().flatten() {
                            match attr.key.local_name().as_ref() {
                                b"x" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        x = s.parse().unwrap_or(0.0);
                                    }
                                }
                                b"y" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        y = s.parse().unwrap_or(0.0);
                                    }
                                }
                                b"z" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        z = s.parse().unwrap_or(0.0);
                                    }
                                }
                                _ => {}
                            }
                        }
                        if let Some(id) = current_object_id {
                            objects
                                .entry(id)
                                .and_modify(|m| m.vertices.push(Point3F { x, y, z }));
                        }
                    }
                    b"triangle" if in_mesh => {
                        let mut v1 = 0u32;
                        let mut v2 = 0u32;
                        let mut v3 = 0u32;
                        let mut paint: Option<String> = None;
                        let mut seam_paint: Option<String> = None;
                        let mut fuzzy_paint: Option<String> = None;
                        for attr in e.attributes().flatten() {
                            match attr.key.local_name().as_ref() {
                                b"v1" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        v1 = s.parse().unwrap_or(0);
                                    }
                                }
                                b"v2" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        v2 = s.parse().unwrap_or(0);
                                    }
                                }
                                b"v3" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        v3 = s.parse().unwrap_or(0);
                                    }
                                }
                                // Painted-MMU per-triangle state: BambuStudio
                                // writes `paint_color` (bbs_3mf.cpp:297),
                                // PrusaSlicer `slic3rpe:mmu_segmentation`
                                // (local name `mmu_segmentation`). Same hex
                                // FacetsAnnotation encoding either way.
                                b"paint_seam" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        if !s.is_empty() {
                                            seam_paint = Some(s.to_owned());
                                        }
                                    }
                                }
                                b"paint_fuzzy_skin" | b"paint_fuzzy" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        if !s.is_empty() {
                                            fuzzy_paint = Some(s.to_owned());
                                        }
                                    }
                                }
                                b"paint_color" | b"mmu_segmentation" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        if !s.is_empty() {
                                            paint = Some(s.to_owned());
                                        }
                                    }
                                }
                                _ => {}
                            }
                        }
                        if let Some(id) = current_object_id {
                            objects.entry(id).and_modify(|m| {
                                m.triangles.push([v1, v2, v3]);
                                m.paints.push(paint);
                                m.seam_paints.push(seam_paint);
                                m.fuzzy_paints.push(fuzzy_paint);
                            });
                        }
                    }
                    b"component" => {
                        let mut obj_id = 0u32;
                        let mut transform = identity;
                        for attr in e.attributes().flatten() {
                            match attr.key.local_name().as_ref() {
                                b"objectid" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        obj_id = s.parse().unwrap_or(0);
                                    }
                                }
                                b"transform" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        transform = parse_transform(s);
                                    }
                                }
                                // `p:path` → the referenced object is in an external
                                // model part (production extension), not this XML.
                                b"path" => {
                                    has_external_components = true;
                                }
                                _ => {}
                            }
                        }
                        if let Some(parent_id) = current_object_id {
                            objects
                                .entry(parent_id)
                                .and_modify(|m| m.components.push((obj_id, transform)));
                        }
                    }
                    b"item" => {
                        let mut obj_id = 0u32;
                        let mut transform = identity;
                        for attr in e.attributes().flatten() {
                            match attr.key.local_name().as_ref() {
                                b"objectid" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        obj_id = s.parse().unwrap_or(0);
                                    }
                                }
                                b"transform" => {
                                    if let Ok(s) = std::str::from_utf8(&attr.value) {
                                        transform = parse_transform(s);
                                    }
                                }
                                _ => {}
                            }
                        }
                        build_items.push((obj_id, transform));
                    }
                    _ => {}
                }
            }
            Ok(Event::End(ref e)) => match e.local_name().as_ref() {
                b"mesh" => {
                    in_mesh = false;
                }
                b"object" => {
                    current_object_id = None;
                }
                _ => {}
            },
            Ok(Event::Eof) => break,
            Err(e) => return Err(anyhow::anyhow!("Error parsing 3MF XML: {}", e)),
            _ => {}
        }
        buf.clear();
    }

    // Resolve build items → instantiate objects with transforms
    let mut all_vertices: Vec<Point3F> = Vec::new();
    let mut all_triangles: Vec<Triangle> = Vec::new();
    // Painted-MMU strings parallel to `all_triangles` (merged-mesh order).
    let mut all_paints: Vec<Option<String>> = Vec::new();
    // Painted-seam strings, parallel to `all_triangles`. They ride in the same
    // order as `all_paints`, so they are collected next to it.
    let mut all_seam_paints: Vec<Option<String>> = Vec::new();
    let mut all_fuzzy_paints: Vec<Option<String>> = Vec::new();
    // R703 — negative-volume geometry, kept apart from the printable mesh.
    let mut neg_vertices: Vec<Point3F> = Vec::new();
    let mut neg_triangles: Vec<Triangle> = Vec::new();
    // R786 — paint-frame reconstruction data (see Parsed3mfModel fields).
    let mut paint_segments: Vec<(usize, usize, [f64; 12])> = Vec::new();
    let mut paint_raw_vertices: Vec<Point3F> = Vec::new();
    let mut paint_instance: Option<[f64; 12]> = None;
    let mut negative_segments: Vec<(Vec<Point3F>, Vec<[u32; 3]>, [f64; 12])> = Vec::new();

    #[allow(clippy::too_many_arguments)]
    fn instantiate_object(
        obj_id: u32,
        transform: &[f64; 12],
        objects: &std::collections::HashMap<u32, MeshData>,
        all_vertices: &mut Vec<Point3F>,
        all_triangles: &mut Vec<Triangle>,
        all_paints: &mut Vec<Option<String>>,
        all_seam_paints: &mut Vec<Option<String>>,
        all_fuzzy_paints: &mut Vec<Option<String>>,
        identity: &[f64; 12],
        negative_ids: &std::collections::HashSet<u32>,
        neg_vertices: &mut Vec<Point3F>,
        neg_triangles: &mut Vec<Triangle>,
        paint_segments: &mut Vec<(usize, usize, [f64; 12])>,
        paint_raw_vertices: &mut Vec<Point3F>,
        build_tf: &[f64; 12],
        vol_tf: &[f64; 12],
        paint_instance: &mut Option<[f64; 12]>,
        negative_segments: &mut Vec<(Vec<Point3F>, Vec<[u32; 3]>, [f64; 12])>,
    ) {
        if let Some(mesh_data) = objects.get(&obj_id) {
            // Non-printable objects (`type != "model"`, e.g. `type="other"`
            // negative/modifier volumes). See MeshData::is_model.
            //
            // R703 — one that model_settings marks `negative_part` is collected
            // into the negative mesh (same transform) rather than dropped; a
            // modifier (or anything unlabelled) is still skipped, since merging
            // it as positive solid would be wrong and modifiers need the Tier-2
            // ModelVolume work.
            if !mesh_data.is_model {
                if negative_ids.contains(&obj_id) && !mesh_data.vertices.is_empty() {
                    let v_offset = neg_vertices.len() as u32;
                    for v in &mesh_data.vertices {
                        neg_vertices.push(apply_transform(v, transform));
                    }
                    for tri in mesh_data.triangles.iter() {
                        neg_triangles.push(Triangle::new(
                            tri[0] + v_offset,
                            tri[1] + v_offset,
                            tri[2] + v_offset,
                        ));
                    }
                    // R805 — keep the volume-LOCAL vertices + composed volume
                    // transform so the negative can be sliced through the exact
                    // f32 frame (NEGVOL_EXACT_FRAME), like paint_segments.
                    negative_segments.push((mesh_data.vertices.clone(), mesh_data.triangles.clone(), *vol_tf));
                }
                return;
            }
            // If object has a mesh, instantiate it
            if !mesh_data.vertices.is_empty() {
                let v_offset = all_vertices.len() as u32;
                // R786/R787 — record the raw verts + the VOLUME-chain transform
                // (component matrices only; native's ModelVolume::get_matrix()),
                // and the build-item transform once (ModelInstance::get_matrix()).
                paint_segments.push((v_offset as usize, mesh_data.vertices.len(), *vol_tf));
                if paint_instance.is_none() {
                    *paint_instance = Some(*build_tf);
                }
                for v in &mesh_data.vertices {
                    all_vertices.push(apply_transform(v, transform));
                    paint_raw_vertices.push(*v);
                }
                for (i, tri) in mesh_data.triangles.iter().enumerate() {
                    all_triangles.push(Triangle::new(
                        tri[0] + v_offset,
                        tri[1] + v_offset,
                        tri[2] + v_offset,
                    ));
                    all_paints.push(mesh_data.paints.get(i).cloned().flatten());
                    all_seam_paints.push(mesh_data.seam_paints.get(i).cloned().flatten());
                    all_fuzzy_paints.push(mesh_data.fuzzy_paints.get(i).cloned().flatten());
                }
            }
            // If object has components, recurse with composed transforms
            for &(comp_id, ref comp_transform) in &mesh_data.components {
                let composed = compose_transforms(comp_transform, transform);
                let vol_composed = compose_transforms(comp_transform, vol_tf);
                instantiate_object(
                    comp_id,
                    &composed,
                    objects,
                    all_vertices,
                    all_triangles,
                    all_paints,
                    all_seam_paints,
                    all_fuzzy_paints,
                    identity,
                    negative_ids,
                    neg_vertices,
                    neg_triangles,
                    paint_segments,
                    paint_raw_vertices,
                    build_tf,
                    &vol_composed,
                    paint_instance,
                    negative_segments,
                );
            }
        }
    }

    if build_items.is_empty() {
        // Fallback: no <build> section, just collect all printable meshes
        for (_, mesh_data) in &objects {
            if mesh_data.is_model && !mesh_data.vertices.is_empty() {
                let v_offset = all_vertices.len() as u32;
                paint_segments.push((v_offset as usize, mesh_data.vertices.len(), identity));
                paint_raw_vertices.extend_from_slice(&mesh_data.vertices);
                all_vertices.extend_from_slice(&mesh_data.vertices);
                for (i, tri) in mesh_data.triangles.iter().enumerate() {
                    all_triangles.push(Triangle::new(
                        tri[0] + v_offset,
                        tri[1] + v_offset,
                        tri[2] + v_offset,
                    ));
                    all_paints.push(mesh_data.paints.get(i).cloned().flatten());
                    all_seam_paints.push(mesh_data.seam_paints.get(i).cloned().flatten());
                    all_fuzzy_paints.push(mesh_data.fuzzy_paints.get(i).cloned().flatten());
                }
            }
        }
    } else {
        for &(obj_id, ref transform) in &build_items {
            instantiate_object(
                obj_id,
                transform,
                &objects,
                &mut all_vertices,
                &mut all_triangles,
                &mut all_paints,
                &mut all_seam_paints,
                &mut all_fuzzy_paints,
                &identity,
                negative_ids,
                &mut neg_vertices,
                &mut neg_triangles,
                &mut paint_segments,
                &mut paint_raw_vertices,
                transform,
                &identity,
                &mut paint_instance,
                &mut negative_segments,
            );
        }
    }

    if all_vertices.is_empty() || all_triangles.is_empty() {
        if has_external_components {
            return Err(anyhow::anyhow!(
                "3MF uses the production extension (mesh stored in external \
                 /3D/Objects/*.model parts). The Tier-1 Rust 3MF reader only \
                 supports single-file 3MFs (mesh inline in 3D/3dmodel.model); \
                 slice this one with --engine native."
            ));
        }
        return Err(anyhow::anyhow!(
            "No mesh data found in 3MF XML ({} vertices, {} triangles)",
            all_vertices.len(),
            all_triangles.len()
        ));
    }

    // Fold the per-triangle paint strings (merged-mesh triangle order) into a
    // FacetsAnnotation — the same storage `ModelVolume::mmu_segmentation_facets`
    // uses in C++ (Model.hpp:961). Consumed by the Tier-2 multi-material
    // segmentation; carried here so the painting survives the pragmatic load.
    let mut mmu_facets = FacetsAnnotation::default();
    for (idx, paint) in all_paints.iter().enumerate() {
        if let Some(s) = paint {
            mmu_facets.set_triangle_from_string(idx as i32, s);
        }
    }

    // `ModelVolume::seam_facets` (Model.hpp), in the same storage.
    let mut seam_facets = FacetsAnnotation::default();
    for (idx, paint) in all_seam_paints.iter().enumerate() {
        if let Some(s) = paint {
            seam_facets.set_triangle_from_string(idx as i32, s);
        }
    }
    let mut fuzzy_skin_facets = FacetsAnnotation::default();
    for (idx, paint) in all_fuzzy_paints.iter().enumerate() {
        if let Some(s) = paint {
            fuzzy_skin_facets.set_triangle_from_string(idx as i32, s);
        }
    }

    info!(
        "Parsed 3MF: {} vertices, {} triangles ({} painted; from {} objects, {} build items)",
        all_vertices.len(),
        all_triangles.len(),
        mmu_facets.facet_count(),
        objects.len(),
        build_items.len()
    );
    if !neg_triangles.is_empty() {
        info!(
            "Parsed 3MF negative volumes: {} vertices, {} triangles ({} objects)",
            neg_vertices.len(),
            neg_triangles.len(),
            negative_ids.len(),
        );
    }
    let paint_instance_matrix = paint_instance.unwrap_or(identity);
    Ok(Parsed3mfModel {
        paint_segments,
        paint_raw_vertices,
        paint_instance_matrix,
        negative_segments,
        mesh: TriangleMesh::from_parts(all_vertices, all_triangles),
        negative_mesh: TriangleMesh::from_parts(neg_vertices, neg_triangles),
        mmu_facets,
        seam_facets,
        fuzzy_skin_facets,
    })
}

/// Load BambuStudio project_settings.config JSON and create config structs.
///
/// Uses `set_deserialize()` methods on config structs to iterate ALL keys
/// from the JSON, rather than cherry-picking specific keys. This ensures
/// every setting from the project is applied.
/// R1036: main.cpp 795-826 (load_json_config, the `--config` file): a list of a strings option becomes
/// `escape_strings_cstyle(parts)` (Config.cpp 95-130: an entry is quoted for a space, tab, backslash, quote or line
/// break, NOT for ';') and `set_deserialize` reads it back with `unescape_strings_cstyle`, which splits at every
/// unquoted ';': an entry "0.4;0.6" of `filament_diameter_map` becomes the two entries "0.4" and "0.6". The parts are
/// the list's strings and numbers (`std::to_string(double)`); a list holding neither is left as it is.
/// R1036 (gate PRINT_APPLY_SINGLE_DIAMETER_MAP_CLEAR): `DynamicPrintConfig::normalize_fdm_1` (PrintConfig.cpp
/// 8802-8808), which Print::apply runs on its own copy of the config (PrintApply.cpp 1323-1325): on a printer with
/// one configured nozzle diameter (`has_multiple_configured_nozzle_diameters`, 273-292: the mode off, or every
/// configured diameter equal) every `filament_diameter_map` entry is emptied, so the nozzle grouping, the filament
/// overrides and the config block see no per-filament selection. Returns the map as it was when it cleared it:
/// the front end's plate refusal (main.cpp 11941-11970) reads slicer_cli's own config, which Print::apply leaves as
/// it was.
fn clear_single_diameter_map_as_print_apply(settings: &mut serde_json::Value) -> Option<serde_json::Value> {
    let count = match settings.get("filament_diameter_map").and_then(|v| v.as_array()) {
        Some(entries) if !entries.is_empty() => entries.len(),
        _ => return None,
    };
    let config = crate::print::full_print_config_from_settings(settings);
    if crate::print_config::config_def::has_multiple_configured_nozzle_diameters(&config) {
        return None;
    }
    let before = settings["filament_diameter_map"].clone();
    settings["filament_diameter_map"] = serde_json::Value::Array(vec![serde_json::Value::String(String::new()); count]);
    Some(before)
}

fn split_strings_lists_as_load_json_config(settings: &mut serde_json::Value) {
    let Some(map) = settings.as_object_mut() else { return };
    let def = crate::print_config::config_def::print_config_def();
    for (key, value) in map.iter_mut() {
        let serde_json::Value::Array(items) = value else { continue };
        if def.get(key).map(|d| d.r#type) != Some(crate::config::ConfigOptionType::CoStrings) {
            continue;
        }
        let parts: Vec<String> = items
            .iter()
            .filter_map(|v| match v {
                serde_json::Value::String(s) => Some(s.clone()),
                serde_json::Value::Number(n) => Some(format!("{:.6}", n.as_f64().unwrap_or(0.0))),
                _ => None,
            })
            .collect();
        // main.cpp 845: an empty value is not set.
        let joined = crate::config::escape_strings_cstyle(&parts);
        if joined.is_empty() || joined == "nil" {
            continue;
        }
        let mut out = Vec::new();
        if crate::config::unescape_strings_cstyle(&joined, &mut out) && out.len() != items.len() {
            *items = out.into_iter().map(serde_json::Value::String).collect();
        }
    }
}

/// R1036: the string `load_bambustudio_settings` hands the config structs' `set_deserialize` for `key` when the
/// settings file holds the def table's default (a settings file writes a scalar as its serialization and a vector
/// as the list of its values: the loader joins the lists of the keys it reads whole, else takes the first value).
fn def_default_for_struct_loader(defaults: &DynamicPrintConfig, key: &str) -> Option<String> {
    use crate::config::{ConfigOptionResolver, ConfigOptionType};
    let opt = defaults.option(key)?;
    // An enum option's values by name, through its definition's keys map (the option itself carries none).
    let values: Vec<String> = if matches!(opt.r#type(), ConfigOptionType::CoEnum | ConfigOptionType::CoEnums) {
        let map = crate::print_config::config_def::print_config_def().get(key).and_then(|d| d.enum_keys_map)?;
        let ints: Vec<i32> = if opt.is_scalar() {
            vec![opt.get_int().ok()?]
        } else {
            let any = opt.as_any();
            any.downcast_ref::<crate::config::ConfigOptionEnumsGeneric>()
                .map(|o| o.values.clone())
                .or_else(|| any.downcast_ref::<crate::config::ConfigOptionEnumsGenericNullable>().map(|o| o.values.clone()))?
        };
        ints.iter().map(|v| map.iter().find(|(_, x)| **x == *v).map(|(k, _)| k.to_string()).unwrap_or_default()).collect()
    } else if opt.is_scalar() {
        return opt.serialize().ok();
    } else {
        opt.as_vector_base()?.vserialize().ok()?
    };
    if opt.is_scalar() {
        return values.into_iter().next();
    }
    let joined = crate::print_config::profile_machine_limit_rows_enabled(key)
        || crate::print_config::processor_filament_material_rows_enabled(key)
        || crate::print_config::processor_bed_area_enabled(key)
        || (matches!(key, "physical_extruder_map" | "filament_map") && crate::faithful_gate("PROCESSOR_TEMPERATURE_TARGETS"))
        || (matches!(key, "extruder_offset" | "filament_map") && crate::faithful_gate("PROCESSOR_FILAMENT_OFFSETS"));
    if joined {
        Some(values.join(","))
    } else {
        values.first().cloned()
    }
}

/// R1036 (gate CONFIG_STRUCT_DEFAULTS_PIN): the config structs with every field at the def table's default
/// (PrintConfig.cpp's `def->set_default_value`, `FullPrintConfig::defaults()`; the port's def table is checked against
/// the pin's in tests/print_config_defaults_native_parity.rs), as a settings file holding every default would leave
/// them; the struct `Default`s are the port's own and drift (`wipe_tower_x` / `wipe_tower_y` 0 where the pin's are
/// 15 / 220, PrintConfig.cpp 7054-7062).
/// R1041 gate REGION_SET_DESERIALIZE_ALL_KEYS (faithful): the region options PrintRegionConfig::set_deserialize has no
/// arm for though the struct holds them (PrintConfig.hpp 1055-1060, the fuzzy skin's noise), set as load_from_json +
/// PrintRegionConfig::apply set them (Config.cpp 885-1243): ConfigOptionBool / Int / Float::deserialize, the enums
/// through the def table's enum_keys_map. `fuzzy_skin_mode` is the field `fuzzy_skin_displacement_mode`. Returns
/// whether the key is one of them; `=0` none is.
pub(crate) fn region_set_deserialize_dropped(region: &mut PrintRegionConfig, key: &str, value: &str) -> bool {
    use crate::config::{ConfigOption, ConfigOptionBool, ConfigOptionFloat, ConfigOptionInt};
    use crate::region_config::{FuzzySkinDisplacementMode, NoiseType};
    if !crate::faithful_gate("REGION_SET_DESERIALIZE_ALL_KEYS") {
        return false;
    }
    let enum_value = |key: &str| -> Option<i32> {
        crate::print_config::config_def::print_config_def().get(key)?.enum_keys_map?.get(value.trim()).copied()
    };
    let float = || {
        let mut o = ConfigOptionFloat::new();
        matches!(o.deserialize(value, false), Ok(true)).then_some(o.value)
    };
    match key {
        "fuzzy_skin_first_layer" => {
            let mut o = ConfigOptionBool::with_value(region.fuzzy_skin_first_layer);
            if matches!(o.deserialize(value, false), Ok(true)) {
                region.fuzzy_skin_first_layer = o.value;
            }
        }
        "fuzzy_skin_octaves" => {
            let mut o = ConfigOptionInt::new();
            if matches!(o.deserialize(value, false), Ok(true)) {
                region.fuzzy_skin_octaves = o.value;
            }
        }
        "fuzzy_skin_persistence" => {
            if let Some(v) = float() {
                region.fuzzy_skin_persistence = v;
            }
        }
        "fuzzy_skin_scale" => {
            if let Some(v) = float() {
                region.fuzzy_skin_scale = v;
            }
        }
        "fuzzy_skin_noise_type" => {
            // PrintConfig.hpp 54-60
            region.fuzzy_skin_noise_type = match enum_value(key) {
                Some(0) => NoiseType::Classic,
                Some(1) => NoiseType::Perlin,
                Some(2) => NoiseType::Billow,
                Some(3) => NoiseType::RidgedMulti,
                Some(4) => NoiseType::Voronoi,
                _ => region.fuzzy_skin_noise_type,
            };
        }
        "fuzzy_skin_mode" => {
            // PrintConfig.hpp 62-66
            region.fuzzy_skin_displacement_mode = match enum_value(key) {
                Some(0) => FuzzySkinDisplacementMode::Displacement,
                Some(1) => FuzzySkinDisplacementMode::Extrusion,
                Some(2) => FuzzySkinDisplacementMode::Combined,
                _ => region.fuzzy_skin_displacement_mode,
            };
        }
        _ => return false,
    }
    true
}

pub(crate) fn config_structs_at_def_defaults() -> (PrintConfig, PrintObjectConfig, PrintRegionConfig) {
    use crate::config::ConfigBase;
    let defaults = DynamicPrintConfig::full_print_config();
    let mut print_config = PrintConfig::default();
    let mut object_config = PrintObjectConfig::default();
    let mut region_config = PrintRegionConfig::default();
    for key in defaults.keys() {
        if let Some(value) = def_default_for_struct_loader(&defaults, &key) {
            print_config.set_deserialize(&key, &value);
            object_config.set_deserialize(&key, &value);
            region_config.set_deserialize(&key, &value);
            region_set_deserialize_dropped(&mut region_config, &key, &value);
        }
    }
    (print_config, object_config, region_config)
}

#[cfg(test)]
mod multi_nozzle_retraction_tests {
    use super::*;

    /// R1036: the retraction_length a filament override leaves in multi_nozzle_diameter_mode, against the pin's
    /// compute_filament_override_value (PrintConfig.cpp 10601-10635 with apply_multi_nozzle_retraction_length
    /// 10552-10571): tests/data/multi_nozzle_retraction/gen.cpp linked against the pinned engine printed the
    /// overridden values for eight configurations (vectors.txt, the same at both pins); the port's apply_filament_overrides_in_json on the
    /// same keys gives the same numbers.
    #[test]
    fn retraction_length_rows_match_the_pin() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/multi_nozzle_retraction");
        let want: std::collections::BTreeMap<String, Vec<f64>> = std::fs::read_to_string(dir.join("vectors.txt"))
            .unwrap()
            .lines()
            .map(|l| {
                let (name, values) = l.split_once(' ').unwrap();
                (name.to_owned(), values.split(',').map(|v| v.parse().unwrap()).collect())
            })
            .collect();
        // (name, mode, machine, filament rows, self index, diameter map, filament map), as gen.cpp's run() calls.
        let cases: [(&str, bool, &[&str], &[&str], &[&str], &[&str], &[&str]); 8] = [
            ("off-nil", false, &["0.8"], &["nil", "nil"], &["1", "2"], &["0.4", "0.8"], &["1", "1"]),
            ("d04-d08", true, &["0.8"], &["nil", "nil"], &["1", "2"], &["0.4", "0.8"], &["1", "1"]),
            ("d02-d06", true, &["0.8"], &["nil", "nil"], &["1", "2"], &["0.2", "0.6"], &["1", "1"]),
            ("d10", true, &["0.8"], &["nil"], &["1"], &["1.0"], &["1"]),
            ("listed", true, &["0.8"], &["nil", "nil"], &["1", "2"], &["0.4;0.6", "0.6"], &["1", "1"]),
            ("empty", true, &["0.8"], &["nil", "nil"], &["1", "2"], &["", "0.8"], &["1", "1"]),
            ("set-row", true, &["0.8"], &["0.5", "nil"], &["1", "2"], &["0.8", "0.8"], &["1", "1"]),
            ("two-machines", true, &["0.8", "1.2"], &["nil", "nil"], &["1", "2"], &["0.4", "0.6"], &["1", "2"]),
        ];
        // The rule sets are read once per process: read them from the pin's resources, and leave the folder as it was.
        if crate::faithful_gate("PIN_7AFF212_VERSION") {
            let before = crate::utils::resources_dir();
            crate::utils::set_resources_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../references/BambuStudio/resources"));
            assert!(!crate::print_config::config_def::supports_multi_nozzle_diameter_mode(&DynamicPrintConfig::new()).unwrap());
            crate::utils::set_resources_dir(&before.to_string_lossy());
        }
        for (name, mode, machine, filament, self_index, dia_map, filament_map) in cases {
            let mut json = serde_json::json!({
                "multi_nozzle_diameter_mode": if mode { "1" } else { "0" },
                "retraction_length": machine,
                "filament_retraction_length": filament,
                "filament_self_index": self_index,
                "filament_diameter_map": dia_map,
                "filament_map": filament_map,
            });
            // The lengths of 7aff212 come from the rule set of the printer model, by the extruder type of the row's variant.
            if crate::faithful_gate("PIN_7AFF212_VERSION") {
                json["printer_model"] = "Bambu Lab H2D".into();
                json["filament_extruder_variant"] = vec!["Direct Drive Standard"; self_index.len()].into();
            }
            apply_filament_overrides_in_json(&mut json);
            let got: Vec<f64> = json["retraction_length"].as_array().unwrap().iter().map(|v| v.as_str().unwrap().parse().unwrap()).collect();
            assert_eq!(&got, &want[name], "{name}");
        }
    }
}

#[cfg(test)]
mod config_struct_defaults_tests {
    use super::*;

    /// The keys whose def-table default (as a settings file would hand it to the loader) changes the structs.
    fn keys_changing(p0: &PrintConfig, o0: &PrintObjectConfig, r0: &PrintRegionConfig) -> Vec<String> {
        use crate::config::ConfigBase;
        let defaults = DynamicPrintConfig::full_print_config();
        let mut diff = Vec::new();
        for key in defaults.keys() {
            let Some(value) = def_default_for_struct_loader(&defaults, &key) else { continue };
            let (mut p, mut o, mut r) = (p0.clone(), o0.clone(), r0.clone());
            let changed = (p.set_deserialize(&key, &value) && format!("{p:?}") != format!("{p0:?}"))
                || (o.set_deserialize(&key, &value) && format!("{o:?}") != format!("{o0:?}"))
                || (r.set_deserialize(&key, &value) && format!("{r:?}") != format!("{r0:?}"));
            if changed {
                diff.push(format!("{key}={value}"));
            }
        }
        diff
    }

    /// R1036: every field default of the config structs against the def table's (checked against the pin's in
    /// tests/print_config_defaults_native_parity.rs). The structs' own `Default`s differ on 102 keys (wipe_tower_x /
    /// wipe_tower_y among them); the structs the live loader starts from (CONFIG_STRUCT_DEFAULTS_PIN) differ on none.
    #[test]
    fn config_structs_start_at_the_pins_defaults() {
        let own = keys_changing(&PrintConfig::default(), &PrintObjectConfig::default(), &PrintRegionConfig::default());
        assert!(own.iter().any(|k| k.starts_with("wipe_tower_x=")), "{own:?}");
        let (p, o, r) = config_structs_at_def_defaults();
        let left = keys_changing(&p, &o, &r);
        assert!(left.is_empty(), "{} keys still differ: {}", left.len(), left.join(" | "));
        assert_eq!(p.wipe_tower_x, 15.0);
        assert_eq!(p.wipe_tower_y, 220.0);
    }
}

pub(crate) fn load_bambustudio_settings(
    json: &serde_json::Value,
) -> Result<(PrintConfig, PrintObjectConfig, PrintRegionConfig)> {
    // R1036 CONFIG_STRUCT_DEFAULTS_PIN (faithful): a key the settings file does not state keeps the def table's
    // default (FullPrintConfig::defaults(), as the pin's DynamicPrintConfig holds it); `=0`, the structs' own.
    let (mut print_config, mut object_config, mut region_config) = if crate::faithful_gate("CONFIG_STRUCT_DEFAULTS_PIN") {
        config_structs_at_def_defaults()
    } else {
        (PrintConfig::default(), PrintObjectConfig::default(), PrintRegionConfig::default())
    };
    // PrintConfig.cpp:4680-4687,6090-6100. An unset profile slot inherits
    // the model filament when Print::apply builds the effective region.
    if crate::faithful_gate("REGION_CONFIG_INFILL_FILAMENTS") {
        region_config.sparse_infill_filament = 0;
        region_config.solid_infill_filament = 0;
    }

    // Iterate all keys from the JSON and dispatch to config structs.
    let mut recognized = 0u32;
    let mut unrecognized = 0u32;
    if let Some(obj) = json.as_object() {
        for (key, value) in obj {
            let str_val = match value {
                serde_json::Value::String(s) => s.clone(),
                // Config.cpp:1030-1080 joins the profile's array before deserialization.
                serde_json::Value::Array(arr) if crate::print_config::profile_machine_limit_rows_enabled(key)
                    || crate::print_config::processor_filament_material_rows_enabled(key)
                    || crate::print_config::processor_bed_area_enabled(key)
                    || (matches!(key.as_str(), "physical_extruder_map" | "filament_map") && crate::faithful_gate("PROCESSOR_TEMPERATURE_TARGETS"))
                    || (matches!(key.as_str(), "extruder_offset" | "filament_map") && crate::faithful_gate("PROCESSOR_FILAMENT_OFFSETS")) => {
                    let Some(items) = arr.iter().map(|v| v.as_str()).collect::<Option<Vec<_>>>() else { continue };
                    items.join(",")
                }
                serde_json::Value::Array(arr) => match arr.first() {
                    Some(serde_json::Value::String(s)) => s.clone(),
                    _ => continue,
                },
                _ => continue,
            };

            // ConfigBase::set_deserialize_raw (Config.cpp:636-645): old names and old values become today's before the
            // option is looked up; a name that is no option any more is left out. Gate CONFIG_STRUCT_LEGACY_VALUES.
            let (mut key, mut str_val) = (key.clone(), str_val);
            if crate::faithful_gate("CONFIG_STRUCT_LEGACY_VALUES") {
                let (mut opt_key, mut value) = (key.clone(), str_val.clone());
                crate::print_config::config_def::PrintConfigDef::handle_legacy(&mut opt_key, &mut value);
                if !opt_key.is_empty() {
                    (key, str_val) = (opt_key, value);
                }
            }
            let key = &key;

            // Try each config struct — keys may apply to multiple structs.
            let mut found = false;
            if print_config.set_deserialize(key, &str_val) {
                found = true;
            }
            if object_config.set_deserialize(key, &str_val) {
                found = true;
            }
            if region_config.set_deserialize(key, &str_val) {
                found = true;
            }
            if region_set_deserialize_dropped(&mut region_config, key, &str_val) {
                found = true;
            }

            if found {
                recognized += 1;
            } else {
                unrecognized += 1;
                // Diagnostic only (PROJECT_SETTINGS_PROBE=1): an option of the three classes with a value of its own.
                if crate::probe_enabled("PROJECT_SETTINGS_PROBE") {
                    for class in ["PrintConfig", "PrintObjectConfig", "PrintRegionConfig"] {
                        let defaults = crate::print_config::config_def::static_print_config_defaults(class);
                        if let Some(default) = def_default_for_struct_loader(defaults, key).filter(|default| *default != str_val) {
                            eprintln!("PROJECT_SETTINGS {class} {key} = {str_val:.60} is not read (default {default:.60})");
                        }
                    }
                }
            }
        }
    }

    info!(
        "Config keys: {} recognized, {} unrecognized (gcode templates, UI settings, etc.)",
        recognized, unrecognized
    );

    // === Per-filament arrays (multi-material) ===
    // `set_deserialize` consumes only element 0 of array-valued keys (the
    // scalar config is filament 0); capture the FULL arrays here so the
    // multi-material chain knows the real filament count/colours.
    apply_filament_arrays(&mut print_config, json);

    // === Special handling: bed temperature from curr_bed_type ===
    apply_bed_temperature(&mut print_config, json);

    // === Special handling: bed dimensions from printable_area ===
    apply_bed_dimensions(&mut print_config, json);

    // === Special handling: brim_type → brim_width logic ===
    apply_brim_logic(&mut print_config, json);

    // === Filament overrides: filament_retraction_* takes precedence over machine retraction_* ===
    apply_filament_overrides(&mut print_config, json);

    // === Extruder offset: "extruder_offset": ["XxY"] e.g. "0x2" ===
    apply_extruder_offset(&mut print_config, json);

    // An engine whose options are not the structs' fields: the fields that stand for its options, then its classes.
    if crate::engine::engine().keeps_own_options() {
        let full = crate::print::full_print_config_from_settings(json);
        for (key, value) in crate::engine::engine().shared_settings(&full) {
            print_config.set_deserialize(key, &value);
            object_config.set_deserialize(key, &value);
            region_config.set_deserialize(key, &value);
        }
        print_config.engine_options = crate::engine_options::EngineOptions::new("PrintConfig", &full);
        object_config.engine_options = crate::engine_options::EngineOptions::new("PrintObjectConfig", &full);
        region_config.engine_options = crate::engine_options::EngineOptions::new("PrintRegionConfig", &full);
    }

    info!(
        "Settings loaded: layer_height={}, perimeters={}, infill={:.0}%, pattern={:?}",
        print_config.layer_height,
        object_config.perimeters,
        object_config.fill_density * 100.0,
        object_config.fill_pattern
    );
    info!(
        "Bed: {}x{}mm, nozzle={}mm, bed_temp={}C, nozzle_temp={}C",
        print_config.bed_size_x,
        print_config.bed_size_y,
        print_config.nozzle_diameter,
        print_config.bed_temperature,
        print_config.extruder_temperature
    );

    Ok((print_config, object_config, region_config))
}

/// Helper: get a string value from JSON (scalar or first element of array).
fn get_json_str(json: &serde_json::Value, key: &str) -> Option<String> {
    match json.get(key) {
        Some(serde_json::Value::String(s)) => Some(s.clone()),
        Some(serde_json::Value::Array(arr)) => {
            arr.first().and_then(|v| v.as_str()).map(|s| s.to_string())
        }
        _ => None,
    }
}

/// Helper: parse a float from JSON string (strip trailing %).
fn get_json_f64(json: &serde_json::Value, key: &str) -> Option<f64> {
    get_json_str(json, key).and_then(|s| s.trim_end_matches('%').parse::<f64>().ok())
}

/// Capture the full per-filament arrays (`filament_colour`,
/// `filament_diameter`, `filament_density`) from the raw settings JSON.
///
/// The scalar `filament_*` fields keep element 0 (set by `set_deserialize`);
/// these vectors carry all filaments so `PrintConfig::num_filaments()` and the
/// multi-material chain (painted regions → tool ordering) see the real count.
fn apply_filament_arrays(config: &mut PrintConfig, json: &serde_json::Value) {
    let get_str_array = |key: &str| -> Vec<String> {
        match json.get(key) {
            Some(serde_json::Value::Array(arr)) => arr
                .iter()
                .filter_map(|v| v.as_str().map(|s| s.to_owned()))
                .collect(),
            _ => Vec::new(),
        }
    };
    let get_f64_array = |key: &str| -> Vec<f64> {
        match json.get(key) {
            Some(serde_json::Value::Array(arr)) => arr
                .iter()
                .filter_map(|v| v.as_str().and_then(|s| s.parse::<f64>().ok()))
                .collect(),
            _ => Vec::new(),
        }
    };

    config.filament_colours = get_str_array("filament_colour");
    // R1038: filament_soluble / filament_is_support are coBools (one entry per filament); the scalars keep element 0.
    let get_bool_array = |key: &str| -> Vec<bool> {
        get_str_array(key).iter().map(|s| matches!(s.trim(), "1" | "true")).collect()
    };
    config.filament_soluble_values = get_bool_array("filament_soluble");
    config.filament_is_support_values = get_bool_array("filament_is_support");
    config.filament_diameters = get_f64_array("filament_diameter");
    config.filament_densities = get_f64_array("filament_density");
    // PrintConfig.cpp:2385 (coInts). Read as f64 then truncated, because the 3MF
    // stores every value as a JSON string ("100") and get_f64_array is the
    // existing reader for that shape. R617.
    config.filament_adhesiveness_categories = get_f64_array("filament_adhesiveness_category")
        .into_iter()
        .map(|v| v as i32)
        .collect();
    // Flattened NxN inter-filament flush volumes (row-major, matrix[old*N+new]),
    // consumed by the psWipeTower phase for per-tool-change purge volumes.
    config.flush_volumes_matrix = get_f64_array("flush_volumes_matrix");
    // Per-filament prime volumes — drive the wipe-tower reserved depth.
    config.filament_prime_volumes = get_f64_array("filament_prime_volume");
    config.filament_prime_volumes_nc = get_f64_array("filament_prime_volume_nc");
    // `filament_map` (coInts, 1-based) and `nozzle_volume` (per extruder), read by
    // the G-code processor (GCodeProcessor.cpp:1975-1977, 2074-2078).
    // Either a JSON array or one comma-separated string.
    let get_f64_list = |key: &str| -> Vec<f64> {
        match json.get(key) {
            Some(serde_json::Value::String(s)) => {
                s.split(',').filter_map(|v| v.trim().parse::<f64>().ok()).collect()
            }
            _ => get_f64_array(key),
        }
    };
    if !crate::faithful_gate("PROCESSOR_FILAMENT_OFFSETS") && !crate::faithful_gate("PROCESSOR_TEMPERATURE_TARGETS") {
        config.filament_map = get_f64_list("filament_map").into_iter().map(|v| v as i32).collect();
    }
    config.nozzle_volumes = get_f64_list("nozzle_volume");
    // PrintConfig.hpp:1747-1758: the twelve ConfigOptionFloats of the auto circle compensation take
    // the whole JSON array, joined with ',' and deserialized as ConfigBase::load_from_json does for an
    // array value (Config.cpp:1030-1080, parse_str_arr + set_deserialize); the loop above handed
    // `set_deserialize` only element 0.
    for key in crate::print_config::CIRCLE_COMPENSATION_FLOATS_KEYS {
        if let Some(serde_json::Value::Array(arr)) = json.get(key) {
            let items: Vec<&str> = arr.iter().filter_map(|v| v.as_str()).collect();
            if items.len() == arr.len() {
                config.set_deserialize(key, &items.join(","));
            }
        }
    }
    // PrintConfig.hpp:1745 `filament_velocity_adaptation_factor` (ConfigOptionFloats, one value per
    // filament; GCode.cpp:6779/6809): the whole JSON array, as the keys above (Config.cpp:1030-1080).
    if let Some(serde_json::Value::Array(arr)) = json.get("filament_velocity_adaptation_factor") {
        let items: Vec<&str> = arr.iter().filter_map(|v| v.as_str()).collect();
        if items.len() == arr.len() {
            config.set_deserialize("filament_velocity_adaptation_factor", &items.join(","));
        }
    }
    // PrintConfig.hpp:1536 `printer_extruder_id` (coInts) and 1519 `extruder_type` (coEnums): the
    // whole JSON array joined with ',' (Config.cpp:1030-1080); 1538 `printer_extruder_variant`
    // (coStrings): each item quoted with escape_string_cstyle and joined with ';' (Config.cpp:922-934,
    // 1061-1063). GCodeProcessor::apply_config copies all three into its result
    // (GCodeProcessor.cpp:2038-2040).
    for key in ["printer_extruder_id", "extruder_type"] {
        if let Some(serde_json::Value::Array(arr)) = json.get(key) {
            let items: Vec<&str> = arr.iter().filter_map(|v| v.as_str()).collect();
            if items.len() == arr.len() {
                config.set_deserialize(key, &items.join(","));
            }
        }
    }
    if let Some(serde_json::Value::Array(arr)) = json.get("printer_extruder_variant") {
        let items: Vec<String> = arr
            .iter()
            .filter_map(|v| v.as_str())
            .map(|s| format!("\"{}\"", crate::config::escape_string_cstyle(s)))
            .collect();
        if items.len() == arr.len() {
            config.set_deserialize("printer_extruder_variant", &items.join(";"));
        }
    }
}

/// Parse extruder_offset from JSON and set on config.
/// BambuStudio format: "extruder_offset": ["XxY"] e.g. "0x2" means X=0mm, Y=2mm.
fn apply_extruder_offset(config: &mut PrintConfig, json: &serde_json::Value) {
    if let Some(offset_str) = get_json_str(json, "extruder_offset") {
        let parts: Vec<&str> = offset_str.splitn(2, 'x').collect();
        if parts.len() == 2 {
            if let (Ok(ox), Ok(oy)) = (parts[0].parse::<f64>(), parts[1].parse::<f64>()) {
                config.extruder_offset_x = ox;
                config.extruder_offset_y = oy;
            }
        }
    }
}

/// Apply bed temperature based on curr_bed_type and plate-specific temp keys.
fn apply_bed_temperature(config: &mut PrintConfig, json: &serde_json::Value) {
    let bed_type = get_json_str(json, "curr_bed_type").unwrap_or_default();
    config.bed_temperature = match bed_type.as_str() {
        "Cool Plate" | "cool_plate" => get_json_f64(json, "cool_plate_temp").unwrap_or(35.0) as u32,
        "Engineering Plate" | "eng_plate" => {
            get_json_f64(json, "eng_plate_temp").unwrap_or(45.0) as u32
        }
        "Textured PEI Plate" | "textured_plate" => {
            get_json_f64(json, "textured_plate_temp").unwrap_or(55.0) as u32
        }
        "Hot Plate" | "hot_plate" | _ => {
            get_json_f64(json, "hot_plate_temp").unwrap_or(55.0) as u32
        }
    };
    config.first_layer_bed_temperature = match bed_type.as_str() {
        "Cool Plate" | "cool_plate" => {
            get_json_f64(json, "cool_plate_temp_initial_layer").unwrap_or(35.0) as u32
        }
        "Engineering Plate" | "eng_plate" => {
            get_json_f64(json, "eng_plate_temp_initial_layer").unwrap_or(45.0) as u32
        }
        "Textured PEI Plate" | "textured_plate" => {
            get_json_f64(json, "textured_plate_temp_initial_layer").unwrap_or(55.0) as u32
        }
        "Hot Plate" | "hot_plate" | _ => {
            get_json_f64(json, "hot_plate_temp_initial_layer").unwrap_or(55.0) as u32
        }
    };
}

/// Parse bed dimensions from printable_area array.
fn apply_bed_dimensions(config: &mut PrintConfig, json: &serde_json::Value) {
    let Some(points_json) = json.get("printable_area").and_then(|v| v.as_array()) else { return };
    let mut legacy_points = Vec::new();
    let points = if crate::faithful_gate("PROCESSOR_PRINTABLE_GEOMETRY") {
        // The profile loader already parsed this option as ConfigOptionPoints.
        &config.printable_area
    } else {
        for value in points_json {
            if let Some((x, y)) = value.as_str().and_then(|text| text.split_once('x')) {
                if let (Ok(x), Ok(y)) = (x.parse(), y.parse()) {
                    legacy_points.push((x, y));
                }
            }
        }
        &legacy_points
    };
    let (mut size_x, mut size_y) = (256.0_f64, 256.0_f64);
    for &(x, y) in points {
        size_x = size_x.max(x);
        size_y = size_y.max(y);
    }
    config.bed_size_x = size_x;
    config.bed_size_y = size_y;
    if legacy_points.len() >= 3 {
        config.printable_area = legacy_points;
    }
}

/// Apply brim logic: auto_brim/no_brim → 0, otherwise use brim_width from JSON.
///
/// When `brim_type` is absent from the config, fall back to BambuStudio's
/// default of `auto_brim` (PrintConfig.cpp:1480).
fn apply_brim_logic(config: &mut PrintConfig, json: &serde_json::Value) {
    let brim_type = match json.get("brim_type") {
        Some(serde_json::Value::String(s)) => s.clone(),
        _ => "auto_brim".to_string(),
    };
    if brim_type == "auto_brim" || brim_type == "no_brim" {
        config.brim_width = 0.0;
    } else if let Some(serde_json::Value::String(w)) = json.get("brim_width") {
        if let Ok(v) = w.parse::<f64>() {
            config.brim_width = v;
        }
    }
}

/// The settings the CONFIG_BLOCK writes: the pin's block is `print.full_print_config()`
/// (GCode.cpp:2686-2720), the job's settings as loaded, where the machine keys keep the machine's
/// values in its variant layout and the filament overrides stay in their `filament_*` keys. The port's
/// `patch_filament_overrides_in_json` rewrites `retraction_length`, `z_hop_types`, ... in the
/// settings the placeholder parser and the engine read; this keeps the unpatched copy for the
/// block. Gate CONFIG_BLOCK_UNPATCHED_SETTINGS (faithful; `=0` writes the patched settings).
fn config_block_settings_before_patch(settings: &serde_json::Value) -> Option<serde_json::Value> {
    if crate::faithful_gate("CONFIG_BLOCK_UNPATCHED_SETTINGS") {
        Some(settings.clone())
    } else {
        None
    }
}

/// The values the pin's engine reads: slicer_cli's front end pads, clamps and aligns its config
/// before `Print::apply` (main.cpp:9807-9935 pad, 9944-9950 clamp, 11128 align), and
/// `Print::apply` reduces the variant values to the printer's extruders before the print's
/// configs are set from them (PrintApply.cpp:1437-1453 printer/print options, 1455-1483 the
/// filament options). The same steps as `GCode::config_block_pin` (g_code.rs, the verified
/// helpers `front_end_*` / `print_apply_*`), applied to the settings the Rust engine reads; a key
/// whose value a step changed is written back in the settings' own form (an array of the
/// elements for a vector option, a string otherwise). One faithful gate per step:
/// ENGINE_FRONT_END_PAD_PIN, ENGINE_FRONT_END_CLAMP_PIN, ENGINE_FRONT_END_ALIGN_PIN,
/// ENGINE_PRINT_APPLY_EXTRUDERS_PIN, ENGINE_PRINT_APPLY_FILAMENTS_PIN (the last needs the one
/// before it, as PrintApply.cpp:1455 follows 1453).
///
/// FIDELITY-NOTE: `front_end_set_default_temps` (main.cpp:1355-1366) is not applied: it writes
/// removed options the pin's engine has no definition for. Runs before
/// `patch_filament_overrides_in_json`, whose overrides the pin applies on the reduced config.
fn engine_settings_as_the_pin_reads(settings: &mut serde_json::Value) -> (Vec<i32>, Option<DynamicPrintConfig>) {
    use crate::g_code::{
        front_end_align_per_filament_config_vectors, front_end_clamp_master_extruder_id,
        front_end_pad_vectors_to_extruder_count, front_end_project_filament_count,
        full_print_config_from_settings, print_apply_update_filament_values_to_printer_extruders,
        print_apply_update_values_to_printer_extruders,
    };
    let pad = crate::faithful_gate("ENGINE_FRONT_END_PAD_PIN");
    let clamp = crate::faithful_gate("ENGINE_FRONT_END_CLAMP_PIN");
    let align = crate::faithful_gate("ENGINE_FRONT_END_ALIGN_PIN");
    let extruders = crate::faithful_gate("ENGINE_PRINT_APPLY_EXTRUDERS_PIN");
    let filaments = extruders && crate::faithful_gate("ENGINE_PRINT_APPLY_FILAMENTS_PIN");
    let mut print_variant_index = vec![0];
    if !(pad || clamp || align || extruders) {
        return (print_variant_index, None);
    }
    let loaded = full_print_config_from_settings(settings);
    let mut cfg = loaded.clone();
    // main.cpp:9678: the roster, read before the padding.
    let project_filaments = front_end_project_filament_count(&cfg.base);
    if pad {
        front_end_pad_vectors_to_extruder_count(&mut cfg.base, settings);
    }
    if clamp {
        front_end_clamp_master_extruder_id(&mut cfg.base);
    }
    if align {
        front_end_align_per_filament_config_vectors(&mut cfg.base, project_filaments);
    }
    let mut ori_full_print_config = None;
    if extruders {
        print_variant_index = print_apply_update_values_to_printer_extruders(&mut cfg);
        // PrintApply.cpp:1453 `m_ori_full_print_config = new_full_config;`
        let ori = cfg.clone();
        if filaments {
            print_apply_update_filament_values_to_printer_extruders(&mut cfg, &ori);
        }
        ori_full_print_config = Some(ori);
    }
    write_changed_settings(settings, &loaded, &cfg);
    (print_variant_index, ori_full_print_config)
}

/// What `Print::apply` sets the engine's classes from: the steps of the command line and of `Print::apply` on the settings
/// as they were loaded. An engine with steps of its own runs them on the configuration. Returns `print_variant_index`
/// (PrintApply.cpp:1438-1451) and, where the filaments' values were reduced to the extruders', the configuration before
/// that (PrintApply.cpp:1453 `m_ori_full_print_config`).
fn settings_before_print_apply(
    settings: &mut serde_json::Value, job: &crate::engine::FrontEndJob<'_>,
) -> Result<(Vec<i32>, Option<DynamicPrintConfig>, MachineRows, Option<crate::engine::FittedTower>)> {
    use crate::config::ConfigOptionResolver;
    let Some(config_before_print_apply) = crate::engine::engine().config_before_print_apply() else {
        let (print_variant_index, ori_full_print_config) = engine_settings_as_the_pin_reads(settings);
        let machine_rows = MachineRows::of(settings);
        if crate::faithful_gate("FILAMENT_OVERRIDES_ALL_KEYS") {
            apply_filament_overrides_in_json(settings);
        } else {
            patch_filament_overrides_in_json(settings);
        }
        return Ok((print_variant_index, ori_full_print_config, machine_rows, None));
    };
    let loaded = crate::print::full_print_config_from_settings(settings);
    let mut config = loaded.clone();
    // Models made on the way take no ids: the C++ makes none here.
    let applied = crate::object_id::with_ids_given_back(|| config_before_print_apply(&mut config, job)).map_err(anyhow::Error::msg)?;
    write_changed_settings(settings, &loaded, &config);
    if let Some(map) = settings.as_object_mut() {
        map.retain(|key, _| config.optptr(key).is_some() || loaded.optptr(key).is_none());
    }
    Ok((applied.print_variant_index, applied.ori_full_print_config, MachineRows::default(), applied.fitted_tower))
}

/// The printer's own values of the retraction options. The settings the live engine reads have the filaments' overrides
/// in their place, one row per filament. `Print::apply` itself takes the printer's rows (PrintApply.cpp:1290): it
/// normalizes them (1316-1318, where spiral mode clears every row of `retract_when_changing_layer`), keeps them for the
/// settings block (1450, 1668) and lays the overrides over its own configuration only (1494, 1662). Gate
/// PRINT_APPLY_MACHINE_ROWS (`=0`: it takes the filaments' rows).
#[derive(Default)]
struct MachineRows(Vec<(&'static str, serde_json::Value)>);

impl MachineRows {
    fn of(settings: &serde_json::Value) -> Self {
        if !crate::faithful_gate("PRINT_APPLY_MACHINE_ROWS") {
            return Self::default();
        }
        Self(EXTRUDER_RETRACT_KEYS.into_iter().filter_map(|key| Some((key, settings.get(key)?.clone()))).collect())
    }

    /// The configuration `Print::apply` takes.
    fn full_print_config(&self, settings: &serde_json::Value) -> DynamicPrintConfig {
        let mut settings = settings.clone();
        for (key, rows) in &self.0 {
            settings[*key] = rows.clone();
        }
        crate::print::full_print_config_from_settings(&settings)
    }
}

/// The elements of a list as a settings file writes them; a number that six digits do not hold with all its digits, as the
/// C++ hands the number itself on and not its text.
fn exact_elements(opt: &dyn crate::config::ConfigOption) -> Option<Vec<String>> {
    let mut texts = opt.as_vector_base()?.vserialize().ok()?;
    if let Some(values) = opt.vector_values_any().and_then(|values| values.downcast_ref::<Vec<f64>>()) {
        for (text, value) in texts.iter_mut().zip(values) {
            if text.parse::<f64>().is_ok_and(|read| read != *value) && value.is_finite() {
                *text = value.to_string();
            }
        }
    }
    Some(texts)
}

/// Whether the file's `name` is an older name of the option `key` (PrintConfig.cpp 8306-8494 `handle_legacy`). The C++
/// has one configuration, where the old name is gone once the file is read; settings that kept it beside the option would
/// give the file's value again.
fn is_former_name_of(name: &str, value: &serde_json::Value, key: &str) -> bool {
    if name == key {
        return false;
    }
    let mut opt_key = name.to_owned();
    let mut text = value.as_str().unwrap_or_default().to_owned();
    crate::print_config::config_def::PrintConfigDef::handle_legacy(&mut opt_key, &mut text);
    opt_key == key
}

/// The options of `cfg` that are not those of `loaded` back into the settings, in the settings' own form.
pub(crate) fn write_changed_settings(settings: &mut serde_json::Value, loaded: &DynamicPrintConfig, cfg: &DynamicPrintConfig) {
    use crate::config::{ConfigBase, ConfigOptionResolver};
    let Some(map) = settings.as_object_mut() else {
        return;
    };
    for key in ConfigBase::keys(cfg) {
        let after = ConfigBase::opt_serialize(cfg, &key).ok();
        let Some(opt) = ConfigOptionResolver::optptr(cfg, &key) else {
            continue;
        };
        let elems = exact_elements(opt);
        let unchanged = after == ConfigBase::opt_serialize(loaded, &key).ok()
            && ConfigOptionResolver::optptr(loaded, &key).is_some_and(|before| exact_elements(before) == elems);
        if after.is_none() || unchanged {
            continue;
        }
        let was_string = matches!(map.get(&key), Some(serde_json::Value::String(_)));
        let value = match elems {
            Some(elems) if !was_string => {
                serde_json::Value::Array(elems.into_iter().map(serde_json::Value::String).collect())
            }
            _ => serde_json::Value::String(after.unwrap_or_default()),
        };
        // Diagnostic only (ENGINE_SETTINGS_PROBE=1): the keys the steps changed.
        if crate::probe_enabled("ENGINE_SETTINGS_PROBE") {
            eprintln!("ENGINE_SETTINGS key={} before={:?} after={}", key, map.get(&key), value);
        }
        if crate::faithful_gate("SETTINGS_FORMER_NAMES_DROPPED") {
            map.retain(|name, former| !is_former_name_of(name, former, &key));
        }
        map.insert(key, value);
    }
}

/// Patch raw settings JSON so filament overrides are reflected in the values
/// that the template processor reads. BambuStudio's PlaceholderParser applies
/// filament config on top of machine config.
fn patch_filament_overrides_in_json(json: &mut serde_json::Value) {
    let overrides: &[(&str, &str)] = &[
        ("filament_retraction_length", "retraction_length"),
        ("filament_retraction_speed", "retraction_speed"),
        ("filament_deretraction_speed", "deretraction_speed"),
        ("filament_z_hop", "z_hop"),
        ("filament_z_hop_types", "z_hop_types"),
    ];

    if let Some(obj) = json.as_object_mut() {
        for &(filament_key, machine_key) in overrides {
            if let Some(filament_val) = obj.get(filament_key).cloned() {
                if let Some(arr) = filament_val.as_array() {
                    if let Some(first) = arr.first().and_then(|v| v.as_str()) {
                        if first != "nil" {
                            let new_arr: Vec<serde_json::Value> = arr
                                .iter()
                                .map(|v| {
                                    if let Some(s) = v.as_str() {
                                        if s == "nil" {
                                            obj.get(machine_key)
                                                .and_then(|mv| mv.as_array())
                                                .and_then(|ma| ma.first())
                                                .cloned()
                                                .unwrap_or(v.clone())
                                        } else {
                                            v.clone()
                                        }
                                    } else {
                                        v.clone()
                                    }
                                })
                                .collect();
                            obj.insert(machine_key.to_string(), serde_json::Value::Array(new_arr));
                        }
                    }
                }
            }
        }
    }
}

/// The extruder retraction keys a filament overrides (PrintConfig.cpp 7604-7620
/// `m_extruder_retract_keys`, sorted).
const EXTRUDER_RETRACT_KEYS: [&str; 15] = [
    "deretraction_speed", "long_retractions_when_cut", "retract_before_wipe", "retract_lift_above",
    "retract_lift_below", "retract_restart_extra", "retract_when_changing_layer", "retraction_distances_when_cut",
    "retraction_length", "retraction_minimum_travel", "retraction_speed", "wipe", "wipe_distance", "z_hop", "z_hop_types",
];

/// R1028 (gate FILAMENT_OVERRIDES_ALL_KEYS): the filament overrides of every extruder retraction
/// key, as Print::apply hands them to the print's config (PrintApply.cpp 229-246
/// `print_config_diffs` -> PrintConfig.cpp 10601-10635 `compute_filament_override_value`, the same
/// at Print.cpp 3294-3315): the machine value cloned, `apply_override` (Config.hpp 773-813) with
/// the filament's values, one row per filament, a nil row taking the machine value of its default
/// index (PrintConfig.cpp 10573-10599 `filament_override_default_indices`). Below level 2
/// (EnableFilament) of enable_long_retraction_when_cut the filament's long_retractions_when_cut
/// rows count as nil, and its retraction_distances_when_cut override is empty, so the machine value
/// stays (PrintConfig.cpp 10608-10622, `cnt < 1` at Config.hpp 788-790).
/// FIDELITY-NOTE: the nil rows of retraction_length are not scaled to the selected nozzle diameter in
/// multi_nozzle_diameter_mode (apply_multi_nozzle_retraction_length, PrintConfig.cpp 10626-10628).
fn apply_filament_overrides_in_json(json: &mut serde_json::Value) {
    // filament_options_with_variant (PrintConfig.cpp) among the overrides
    const VARIANT_KEYS: [&str; 13] = [
        "retraction_length", "z_hop", "z_hop_types", "retract_restart_extra", "retraction_speed", "deretraction_speed",
        "retraction_minimum_travel", "retract_when_changing_layer", "wipe", "wipe_distance", "retract_before_wipe",
        "long_retractions_when_cut", "retraction_distances_when_cut",
    ];
    let Some(obj) = json.as_object_mut() else { return };
    let strings = |obj: &serde_json::Map<String, serde_json::Value>, key: &str| -> Option<Vec<String>> {
        match obj.get(key)? {
            serde_json::Value::Array(a) => Some(a.iter().map(|v| v.as_str().map(str::to_owned).unwrap_or_else(|| v.to_string())).collect()),
            serde_json::Value::String(s) => Some(s.split(',').map(str::to_owned).collect()),
            other => Some(vec![other.to_string()]),
        }
    };
    let ints = |obj: &serde_json::Map<String, serde_json::Value>, key: &str| -> Option<Vec<i32>> {
        strings(obj, key).map(|v| v.iter().map(|s| s.trim().parse().unwrap_or(0)).collect())
    };
    let filament_map_indices: Vec<i32> = ints(obj, "filament_map").unwrap_or_default().iter().map(|m| m - 1).collect();
    let self_index = ints(obj, "filament_self_index");
    let variants = strings(obj, "filament_extruder_variant");
    let machine_variants = strings(obj, "printer_extruder_variant");
    let long_level = ints(obj, "enable_long_retraction_when_cut").and_then(|v| v.first().copied()).unwrap_or(0);
    for key in EXTRUDER_RETRACT_KEYS {
        let (Some(mut filament), Some(machine)) = (strings(obj, &format!("filament_{key}")), strings(obj, key)) else { continue };
        if long_level != 2 {
            if key == "long_retractions_when_cut" {
                filament = vec!["nil".to_owned(); filament.len()];
            } else if key == "retraction_distances_when_cut" {
                continue;
            }
        }
        if machine.is_empty() || filament.is_empty() {
            continue;
        }
        // PrintConfig.cpp 10573-10599
        let rows = filament.len();
        let mut indices = filament_map_indices.clone();
        indices.resize(rows, 0);
        if let (true, Some(self_index), Some(variants)) = (VARIANT_KEYS.contains(&key), self_index.as_ref(), variants.as_ref()) {
            if self_index.len() == rows && variants.len() == rows {
                for row in 0..rows {
                    let f = self_index[row] - 1;
                    indices[row] = if f >= 0 && (f as usize) < filament_map_indices.len() { filament_map_indices[f as usize] } else { 0 };
                    if let Some(mv) = machine_variants.as_ref() {
                        if indices[row] >= 0 && (indices[row] as usize) < mv.len() && mv[indices[row] as usize] == variants[row] {
                            continue;
                        }
                    }
                    // find_printer_variant_index (PrintConfig.cpp 1010-1020)
                    if let Some(mv) = machine_variants.as_ref() {
                        if !variants[row].is_empty() {
                            if let Some(i) = mv.iter().position(|v| *v == variants[row]) {
                                indices[row] = i as i32;
                            }
                        }
                    }
                }
            }
        }
        // Config.hpp 788-813
        let mut values: Vec<String> = (0..rows)
            .map(|i| {
                if filament[i] != "nil" {
                    filament[i].clone()
                } else if indices[i] >= 0 && (indices[i] as usize) < machine.len() {
                    machine[indices[i] as usize].clone()
                } else {
                    machine[0].clone()
                }
            })
            .collect();
        // R1036 MULTI_NOZZLE_RETRACTION_LENGTH (faithful): PrintConfig.cpp 10552-10571 / 10626-10628, in
        // multi_nozzle_diameter_mode a nil filament row of retraction_length takes the machine value scaled to the
        // diameter filament_diameter_map selects for its filament (multi_nozzle_retraction_length, 163-166); an empty
        // or listed (';') diameter keeps it. R1037: the rows go through print_config.rs's verified
        // apply_multi_nozzle_retraction_length (R911). The pin throws a ConfigurationError there for a
        // filament_self_index that does not match the rows or names a filament past the map; slicer_cli's front end
        // repairs filament_self_index before Print::apply (main.cpp 1137-1160, 1772-1790: a short list grows to 1..N,
        // an id past the table becomes 1), so no command-line job reaches the throw (a short list and an id of 9 on the
        // H2D settings: exit 0, the repaired list in the config block); the port keeps the values for such rows.
        if key == "retraction_length" && crate::faithful_gate("MULTI_NOZZLE_RETRACTION_LENGTH") {
            let mode = matches!(obj.get("multi_nozzle_diameter_mode"), Some(serde_json::Value::String(s)) if s == "1" || s == "true")
                || matches!(obj.get("multi_nozzle_diameter_mode"), Some(serde_json::Value::Bool(true)));
            let selected = strings(obj, "filament_diameter_map").unwrap_or_default();
            if let (true, Some(self_index)) = (mode, self_index.as_ref()) {
                let reachable = self_index.len() == rows
                    && (0..rows).all(|row| filament[row] != "nil" || (self_index[row] >= 1 && self_index[row] as usize <= selected.len()));
                if reachable {
                    use crate::config::{ConfigOptionFloatsNullable, ConfigOptionInts, ConfigOptionStrings};
                    let parse = |s: &str| if s.trim() == "nil" { ConfigOptionFloatsNullable::nil_value() } else { s.trim().parse::<f64>().unwrap_or(0.0) };
                    let mut config = DynamicPrintConfig::new();
                    config.base.set_key_value("filament_self_index", Box::new(ConfigOptionInts::from_values(self_index.clone())));
                    config.base.set_key_value("filament_diameter_map", Box::new(ConfigOptionStrings::from_values(selected.clone())));
                    // PrintConfig.cpp 10996-11002, 11014-11015 (7aff212): the length comes from the rule set of the
                    // printer model, for the extruder type of the row's variant.
                    if let Some(variants) = variants.as_ref() {
                        config.base.set_key_value("filament_extruder_variant", Box::new(ConfigOptionStrings::from_values(variants.clone())));
                    }
                    if let Some(serde_json::Value::String(printer_model)) = obj.get("printer_model") {
                        config.base.set_key_value("printer_model", Box::new(crate::config::ConfigOptionString::with_value(printer_model.clone())));
                    }
                    let filament_rows = ConfigOptionFloatsNullable::from_values(filament.iter().map(|s| parse(s)).collect());
                    let mut retraction = ConfigOptionFloatsNullable::from_values(values.iter().map(|s| parse(s)).collect());
                    let before = retraction.values.clone();
                    if crate::print_config::config_def::apply_multi_nozzle_retraction_length(&config, &filament_rows, &mut retraction).is_ok() {
                        for row in 0..rows {
                            if retraction.values[row].to_bits() != before[row].to_bits() {
                                values[row] = format!("{}", retraction.values[row]);
                            }
                        }
                    }
                }
            }
        }
        obj.insert(key.to_owned(), serde_json::Value::Array(values.into_iter().map(serde_json::Value::String).collect()));
    }
}

/// Apply filament-level retraction/speed overrides.
fn apply_filament_overrides(config: &mut PrintConfig, json: &serde_json::Value) {
    let get_filament_val = |key: &str| -> Option<f64> {
        match json.get(key) {
            Some(serde_json::Value::Array(arr)) => arr
                .first()
                .and_then(|v| v.as_str())
                .filter(|s| *s != "nil")
                .and_then(|s| s.parse::<f64>().ok()),
            Some(serde_json::Value::String(s)) if s != "nil" => s.parse::<f64>().ok(),
            _ => None,
        }
    };

    if let Some(v) = get_filament_val("filament_retraction_length") {
        config.retract_length = v;
    }
    // R807: `filament_wipe_distance` overrides the machine `wipe_distance`
    // (PrintConfig.cpp filament override list; Benchy's filament sets 1 over
    // the machine's 2, Majora has none and uses 2).
    if let Some(v) = get_filament_val("filament_wipe_distance") {
        config.wipe_distance_profile = Some(v);
    }
    if let Some(v) = get_filament_val("filament_retraction_speed") {
        config.retract_speed = v;
    }
    if let Some(v) = get_filament_val("filament_deretraction_speed") {
        config.deretract_speed = v;
    }
    if let Some(v) = get_filament_val("filament_z_hop") {
        config.retract_lift = v;
    }

    // R632: `z_hop_type` had NEVER been read from the config at all — it sat at
    // its `ZHopType::Auto` default (print_config.rs:1041). Majora happens to BE
    // "Auto Lift", so it looked right; Benchy's machine profile says "Auto Lift"
    // too, but its FILAMENT overrides it to "Spiral Lift", and C++ reads the
    // filament-resolved value: `ZHopType(FILAMENT_CONFIG(z_hop_types))`, where
    // `FILAMENT_CONFIG(OPT)` is `m_config.OPT.get_at(filament index)`
    // (GCode.cpp:1272). So on Benchy C++ never consults `is_through_overhang` at
    // all — every travel is a plain SpiralLift, which is why its 2,029 `G17`
    // spread evenly across all 300 layers while our overhang area is
    // concentrated in a handful.
    let z_hop_str = |key: &str| -> Option<String> {
        match json.get(key) {
            Some(serde_json::Value::Array(arr)) => arr
                .first()
                .and_then(|v| v.as_str())
                .filter(|s| *s != "nil")
                .map(|s| s.to_string()),
            Some(serde_json::Value::String(s)) if s != "nil" => Some(s.clone()),
            _ => None,
        }
    };
    // Filament first, machine second — the filament preset overrides
    // (PrintConfig.cpp:64 registers `filament_z_hop_types` as the override key).
    if let Some(s) = z_hop_str("filament_z_hop_types").or_else(|| z_hop_str("z_hop_types")) {
        // PrintConfig.cpp:475-480 — the four config key strings.
        config.z_hop_type = match s.as_str() {
            "Normal Lift" => crate::print_config::ZHopType::Normal,
            "Slope Lift" => crate::print_config::ZHopType::Slope,
            "Spiral Lift" => crate::print_config::ZHopType::Spiral,
            "Auto Lift" => crate::print_config::ZHopType::Auto,
            // PrintConfig.cpp:4442 — the option's own C++ default is zhtSpiral.
            _ => crate::print_config::ZHopType::Spiral,
        };
    }
}

/// R805 — row-major 3x4 affine composition (same as the paint block's compose12).
fn compose12_rows(a: &[f64; 12], b: &[f64; 12]) -> [f64; 12] {
    [
        b[0] * a[0] + b[1] * a[3] + b[2] * a[6],
        b[0] * a[1] + b[1] * a[4] + b[2] * a[7],
        b[0] * a[2] + b[1] * a[5] + b[2] * a[8],
        b[3] * a[0] + b[4] * a[3] + b[5] * a[6],
        b[3] * a[1] + b[4] * a[4] + b[5] * a[7],
        b[3] * a[2] + b[4] * a[5] + b[5] * a[8],
        b[6] * a[0] + b[7] * a[3] + b[8] * a[6],
        b[6] * a[1] + b[7] * a[4] + b[8] * a[7],
        b[6] * a[2] + b[7] * a[5] + b[8] * a[8],
        b[0] * a[9] + b[1] * a[10] + b[2] * a[11] + b[9],
        b[3] * a[9] + b[4] * a[10] + b[5] * a[11] + b[10],
        b[6] * a[9] + b[7] * a[10] + b[8] * a[11] + b[11],
    ]
}

#[cfg(test)]
mod circle_compensation_settings_tests {
    use super::*;

    // PrintApply.cpp 1091 creates distinct regions when two parts' feature
    // settings differ. The flattened mesh may select a slot only by consensus.
    #[test]
    fn feature_filaments_must_agree_across_parts() {
        use crate::model::{Model, ModelMesh, ModelVolumeType};

        let full = crate::print::full_print_config_from_settings(&serde_json::json!({
            "filament_diameter": ["1.75", "1.75", "1.75"],
            "filament_is_mixed": ["0", "0", "1"],
        }));
        let mut model = Model::new();
        let obj = model.add_object_new();
        obj.add_instance();
        obj.config.set("extruder", 2);
        obj.add_volume_mesh(ModelMesh::new(), ModelVolumeType::ModelPart, false);
        obj.add_volume_mesh(ModelMesh::new(), ModelVolumeType::ModelPart, false);
        assert_eq!(common_model_feature_slots(&model, &full), Some([2; 3]));

        model.objects[0].volumes[1].config.set("extruder", 1);
        assert_eq!(common_model_feature_slots(&model, &full), None);
        model.objects[0].volumes[1].config.set("extruder", 2);
        model.objects[0].volumes[1].config.set("solid_infill_filament", 1);
        assert_eq!(common_model_feature_slots(&model, &full), None);

        let second = model.add_object_new();
        second.add_instance();
        second.config.set("extruder", 1);
        second.add_volume_mesh(ModelMesh::new(), ModelVolumeType::ModelPart, false);
        model.objects[0].volumes[1].config.set("solid_infill_filament", 2);
        assert_eq!(common_model_feature_slots(&model, &full), None);
        model.objects[1].config.set("extruder", 2);
        assert_eq!(common_model_feature_slots(&model, &full), Some([2; 3]));

        for object in &mut model.objects {
            for part in &mut object.volumes {
                part.config.set("solid_infill_filament", 1);
            }
        }
        assert_eq!(common_model_feature_slots(&model, &full), Some([2, 2, 1]));

        // A unanimous virtual slot still requires mixed-component ordering.
        for obj in &mut model.objects {
            obj.config.set("extruder", 3);
            for part in &mut obj.volumes {
                part.config.set("extruder", 3);
                part.config.set("solid_infill_filament", 3);
            }
        }
        assert_eq!(common_model_feature_slots(&model, &full), None);
    }

    /// GCodeProcessor.cpp:1577-1590, 2072, 2089-2091. Reuse each processor
    /// through the same profile changes and resets as the native generator.
    #[test]
    fn printable_geometry_matches_native() {
        use crate::gcode::g_code_processor::GCodeProcessor;

        let custom = serde_json::json!({
            "printable_height": "248.125123",
            "printable_area": ["-0.25x3", "200x-1.375", "189x199", "0x190.125"],
            "bed_exclude_area": ["1x1", "2x1", "1x2"],
            "wrapping_exclude_area": ["0.125x1", "2x1.3333333333", "1x2"],
        });
        let empty = serde_json::json!({
            "printable_height": "0",
            "printable_area": [], "bed_exclude_area": [], "wrapping_exclude_area": [],
        });
        let options = |profile: &serde_json::Value| {
            let (loaded, _, _) = load_bambustudio_settings(profile).unwrap();
            let mut direct = PrintConfig::default();
            let mut by_key = PrintConfig::default();
            for (key, value) in profile.as_object().unwrap() {
                let text = match value.as_array() {
                    Some(points) => points.iter().map(|p| p.as_str().unwrap()).collect::<Vec<_>>().join(","),
                    None => value.as_str().unwrap().to_owned(),
                };
                direct.set_deserialize(key, &text);
                by_key.apply_key_value(key, &text);
            }
            [loaded, direct, by_key]
        };
        let mut processors = [GCodeProcessor::new(), GCodeProcessor::new(), GCodeProcessor::new()];
        let rows = include_str!("../tests/data/g_code_processor/printable_geometry.txt");
        assert_eq!(rows.lines().count(), 6);
        for row in rows.lines() {
            let mut fields = row.split_whitespace();
            let state = fields.next().unwrap();
            let height = u32::from_str_radix(fields.next().unwrap(), 16).unwrap();
            match state {
                "reset" | "reset_again" => processors.iter_mut().for_each(|p| p.reset()),
                "default" | "default_again" => {
                    let config = PrintConfig::default();
                    for p in &mut processors { p.apply_config(&config); }
                }
                "profile" | "empty" => {
                    let configs = options(if state == "profile" { &custom } else { &empty });
                    for (p, config) in processors.iter_mut().zip(&configs) {
                        p.apply_config(config);
                    }
                }
                _ => panic!("unknown native state {state}"),
            }
            let mut read_area = || {
                let count = fields.next().unwrap().parse::<usize>().unwrap();
                (0..count).map(|_| {
                    let x = u64::from_str_radix(fields.next().unwrap(), 16).unwrap();
                    let y = u64::from_str_radix(fields.next().unwrap(), 16).unwrap();
                    (x, y)
                }).collect::<Vec<_>>()
            };
            let expected = [read_area(), read_area(), read_area()];
            assert!(fields.next().is_none(), "{state}");
            for p in &processors {
                let result = p.result();
                assert_eq!(result.printable_height.to_bits(), height, "{state}");
                let areas = [&result.printable_area, &result.bed_exclude_area, &result.wrapping_exclude_area];
                for (area, native) in areas.into_iter().zip(&expected) {
                    let bits: Vec<_> = area.iter().map(|(x, y)| (x.to_bits(), y.to_bits())).collect();
                    assert_eq!(&bits, native, "{state}");
                }
            }
        }
    }

    /// PrintConfig.cpp 4680-4687, 6090-6100 and PrintObject.cpp 3742-3806.
    /// Compare the profile slots and the applied region of an unpainted part.
    #[test]
    fn global_infill_filament_slots_match_native() {
        let rows = include_str!("../tests/data/print/region_infill_filaments.txt");
        assert_eq!(rows.lines().count(), 72);
        for row in rows.lines() {
            let fields: Vec<_> = row.split_whitespace().collect();
            let count: usize = fields[0].parse().unwrap();
            let mut profile = serde_json::json!({
                "filament_diameter": vec!["1.75"; count],
                "filament_colour": vec!["#FFFFFF"; count],
                "filament_map": vec!["1"; count],
            });
            let options = [("sparse_infill_filament", fields[1]), ("solid_infill_filament", fields[2])];
            for (key, value) in options {
                if value != "default" {
                    profile[key] = serde_json::Value::String(value.to_owned());
                }
            }
            let (config, _, region) = load_bambustudio_settings(&profile).unwrap();
            let mut slots = vec![region.sparse_infill_filament, region.solid_infill_filament];
            let mut print = Print::new();
            print.apply(config, region);
            let applied = print.get_print_region(0).config();
            slots.extend([applied.sparse_infill_filament, applied.solid_infill_filament]);
            let expected: Vec<usize> = fields[3..].iter().map(|n| n.parse().unwrap()).collect();
            assert_eq!(slots, expected, "profile {profile}");
        }
    }

    #[test]
    fn processor_temperature_maps_follow_profile_reapplication() {
        use crate::gcode::g_code_processor::GCodeProcessor;
        let mut processor = GCodeProcessor::new();
        processor.initialize("targets.gcode");
        // PrintConfig.cpp:3008-3012,3025-3029; GCodeProcessor.cpp:2004,
        // 2074-2077,5449-5480. Each typed profile replaces both maps.
        let mut old = serde_json::to_value(PrintConfig::default()).unwrap();
        assert!(old.get("physical_extruder_map").is_none());
        old["filament_map"] = serde_json::json!([]);
        let legacy: PrintConfig = serde_json::from_value(old).unwrap();
        let profiles = [
            (serde_json::json!({"physical_extruder_map": ["1","0"], "filament_map": ["1","2","1"]}), 1, true),
            (serde_json::json!({"physical_extruder_map": [], "filament_map": ["1"]}), 0, false),
            (serde_json::json!({"filament_map": []}), 0, false),
            (serde_json::json!({}), 0, true),
        ];
        for (i, (profile, physical, assigned)) in profiles.iter().enumerate() {
            let (config, _, _) = load_bambustudio_settings(profile).unwrap();
            let mut restored = PrintConfig::default();
            restored.apply_key_value_map(&config.to_key_value_map());
            for cfg in [&config, &restored] {
                processor.apply_config(cfg);
                processor.process_buffer("M104 S33 I0\n");
                processor.process_buffer(&format!("M104 S218 T{physical}\nG1 X{} F600\n", i*2+1));
                assert_eq!(processor.result().moves.last().unwrap().temperature, if *assigned { 218.0 } else { 33.0 });
                processor.process_buffer("G1 X0\n");
            }
        }
        processor.apply_config(&legacy);
        processor.process_buffer("M104 S33 I0\nM104 S218 T0\nG1 X10 F600\n");
        assert_eq!(processor.result().moves.last().unwrap().temperature, 33.0);
    }

    #[test]
    fn printable_geometry_keeps_older_profiles_and_explicit_empty_areas() {
        let mut old = serde_json::to_value(PrintConfig::default()).unwrap();
        assert!(old.get("bed_exclude_area").is_none());
        assert!(old.get("wrapping_exclude_area").is_none());
        old["printable_height"] = serde_json::json!(256.0);
        old["printable_area"] = serde_json::json!([[0, 0], [256, 0], [0, 256]]);
        let mut config: PrintConfig = serde_json::from_value(old).unwrap();
        assert_eq!(config.printable_height, 256.0);
        assert_eq!(config.printable_area, [(0.0, 0.0), (256.0, 0.0), (0.0, 256.0)]);
        assert_eq!(config.bed_exclude_area, [(0.0, 0.0)]);
        assert!(config.wrapping_exclude_area.is_empty());
        config.bed_exclude_area.clear();
        config.wrapping_exclude_area = vec![(1.25, -2.5)];
        let restored: PrintConfig = serde_json::from_value(serde_json::to_value(config).unwrap()).unwrap();
        assert!(restored.bed_exclude_area.is_empty());
        assert_eq!(restored.wrapping_exclude_area, [(1.25, -2.5)]);
    }

    /// GCodeProcessor.cpp:2081–2087. Reapplying a typed profile replaces
    /// the layer-detection flags before the first tagged layer is processed.
    #[test]
    fn layer_tag_profiles_match_native() {
        use crate::gcode::g_code_processor::GCodeProcessor;

        let program = "; CHANGE_LAYER\nG1 X1 Y2 Z0.2 F1200\nG1 X2 E1\n; CHANGE_LAYER\nG1 Z0.4\nG1 X3 E2\n";
        let profiles = (0..4).map(|flags| {
            let spiral = if flags & 1 != 0 { "1" } else { "0" };
            let scarf = if flags & 2 != 0 { "1" } else { "0" };
            let json = serde_json::json!({"spiral_mode": spiral, "has_scarf_joint_seam": scarf});
            let (loaded, _, _) = load_bambustudio_settings(&json).unwrap();
            let mut direct = PrintConfig::default();
            for (key, value) in [("spiral_mode", spiral), ("has_scarf_joint_seam", scarf)] {
                direct.apply_key_value(key, value);
            }
            [loaded, direct]
        }).collect::<Vec<_>>();
        let rows = include_str!("../tests/data/g_code_processor/layer_tag_profiles.txt");
        assert_eq!(rows.lines().count(), 16);
        for row in rows.lines() {
            let words = row.split_whitespace().collect::<Vec<_>>();
            let previous = words[0].parse::<usize>().unwrap();
            let current = words[1].parse::<usize>().unwrap();
            let layer_count = words[2].parse::<usize>().unwrap();
            assert_eq!(words.len(), 3 + 3 * layer_count);
            let expected = words[3..].chunks_exact(3).map(|data| {
                (u32::from_str_radix(data[0], 16).unwrap(),
                 (data[1].parse::<usize>().unwrap(), data[2].parse::<usize>().unwrap()))
            }).collect::<Vec<_>>();
            for (old, new) in profiles[previous].iter().zip(&profiles[current]) {
                let mut processor = GCodeProcessor::new();
                processor.reset();
                processor.apply_config(old);
                processor.apply_config(new);
                processor.process_buffer(program);
                let actual = processor.result().spiral_vase_layers.iter()
                    .map(|(height, ids)| (height.to_bits(), *ids)).collect::<Vec<_>>();
                assert_eq!(actual, expected, "{row}");
            }
        }
    }

    #[test]
    fn layer_tag_profiles_round_trip_settings() {
        let default = PrintConfig::default();
        let old = serde_json::to_value(&default).unwrap();
        assert!(old.get("has_scarf_joint_seam").is_none());
        let mut config: PrintConfig = serde_json::from_value(old).unwrap();
        assert!(!config.has_scarf_joint_seam);
        assert!(config.set_deserialize("has_scarf_joint_seam", "1"));
        let saved = serde_json::to_value(&config).unwrap();
        let mut restored: PrintConfig = serde_json::from_value(saved).unwrap();
        assert!(restored.has_scarf_joint_seam);
        restored.apply_key_value_map(&default.to_key_value_map());
        assert!(!restored.has_scarf_joint_seam);
    }

    /// PrintConfig.cpp:3000-3006, 3624-3628, 3682-3688 and GCodeProcessor.cpp:2008-2027.
    #[test]
    fn filament_material_info_matches_native() {
        use crate::gcode::g_code_processor::GCodeProcessor;

        let vectors = include_str!("../tests/data/g_code_processor/filament_material_info.txt");
        let keys = ["required_nozzle_HRC", "temperature_vitrification", "filament_cost"];
        let mut proc = GCodeProcessor::new();
        proc.reset();
        assert_eq!(vectors.lines().count(), 18);
        for line in vectors.lines() {
            let fields: Vec<_> = line.split_whitespace().collect();
            let count: usize = fields[0].parse().unwrap();
            let expected: Vec<(i32, i32, u32)> = fields[4..].chunks_exact(3).map(|row| (
                row[0].parse().unwrap(), row[1].parse().unwrap(), u32::from_str_radix(row[2], 16).unwrap(),
            )).collect();
            let mut profile = serde_json::json!({ "filament_diameter": vec!["1.75"; count] });
            let mut direct = PrintConfig::default();
            direct.filament_diameters = vec![1.75; count];
            let mut by_key = direct.clone();
            for (key, value) in keys.iter().zip(&fields[1..4]) {
                if *value != "-" {
                    profile[*key] = serde_json::json!(value.split(',').collect::<Vec<_>>());
                    assert!(direct.set_deserialize(key, value), "{key}");
                    assert!(by_key.apply_key_value(key, value), "{key}");
                }
            }
            let (loaded, _, _) = load_bambustudio_settings(&profile).unwrap();
            for config in [direct, by_key, loaded] {
                proc.apply_config(&config);
                let r = proc.result();
                assert_eq!(r.required_nozzle_hrc.len(), count, "{line}");
                assert_eq!(r.filament_vitrification_temperature.len(), count, "{line}");
                assert_eq!(r.filament_costs.len(), count, "{line}");
                for (i, row) in expected.iter().enumerate() {
                    assert_eq!((r.required_nozzle_hrc[i], r.filament_vitrification_temperature[i], r.filament_costs[i].to_bits()), *row, "{line}");
                }
            }
        }
    }

    #[test]
    fn filament_material_info_reads_older_scalar_config() {
        use crate::gcode::g_code_processor::GCodeProcessor;

        let mut config = PrintConfig::default();
        config.filament_diameters = vec![1.75; 2];
        config.filament_cost = 17.25;
        let serialized = serde_json::to_value(&config).unwrap();
        for name in ["filament_costs", "required_nozzle_hrc", "temperature_vitrification"] {
            assert!(serialized.get(name).is_none());
        }
        let config: PrintConfig = serde_json::from_value(serialized).unwrap();
        let mut proc = GCodeProcessor::new();
        proc.apply_config(&config);
        assert_eq!(proc.result().filament_costs, vec![17.25; 2]);
        assert_eq!(proc.result().required_nozzle_hrc, vec![0; 2]);
        assert_eq!(proc.result().filament_vitrification_temperature, vec![100; 2]);
    }

    /// GCodeProcessor.cpp:2016-2022, 6164-6200. Exercise the JSON settings
    /// loader and the stored travel vertices for both assignments of T0/T1.
    #[test]
    fn profile_extruder_offsets_reach_recorded_move_positions() {
        use crate::gcode::g_code_processor::{EMoveType, GCodeProcessor};
        let vectors = include_str!("../tests/data/g_code_processor/filament_offsets.txt");
        let mut cases = 0;
        for line in vectors.lines().filter(|line| line.starts_with("moves ")) {
            let fields: Vec<_> = line.split_whitespace().collect();
            let expected: Vec<_> = fields[4..].iter().map(|s| u32::from_str_radix(s, 16).unwrap()).collect();
            for offsets in [serde_json::json!(fields[1].split(',').collect::<Vec<_>>()), fields[1].into()] {
                let profile = serde_json::json!({
                    "filament_diameter": ["1.75", "1.75"],
                    "extruder_offset": offsets,
                    "filament_map": fields[2].split(',').collect::<Vec<_>>(),
                    "master_extruder_id": fields[3],
                });
                let (config, _, _) = load_bambustudio_settings(&profile).unwrap();
                let mut processor = GCodeProcessor::new();
                processor.reset();
                processor.apply_config(&config);
                processor.initialize("offset.gcode");
                processor.process_buffer("T0\nG1 X40 Y20 F600\nT1\nG1 X50 Y30 F600\n");
                processor.finalize(false);
                let positions: Vec<_> = processor.result().moves.iter()
                    .filter(|m| m.move_type == EMoveType::Travel)
                    .flat_map(|m| [m.position[0].to_bits(), m.position[1].to_bits()]).collect();
                assert_eq!(positions, expected, "{line}");
            }
            cases += 1;
        }
        assert_eq!(cases, 12);
    }

    /// PrintConfig.cpp:1085-1108 and GCodeProcessor.cpp:2042-2051.
    /// The last three vector fields are native load, unload and T0/T1/T0 print times.
    #[test]
    fn ams_profile_times_reach_the_processor() {
        use crate::gcode::g_code_processor::{ETimeMode, GCodeProcessor};
        let base = serde_json::json!({
            "gcode_flavor": "marlin2",
            "machine_max_speed_x": ["500", "500"],
            "machine_max_acceleration_x": ["9000", "9000"],
            "machine_max_acceleration_travel": ["9000", "9000"],
            "machine_max_jerk_x": ["9", "9"],
            "filament_diameter": ["1.75", "1.75"],
            "filament_map": ["1", "1"]
        });
        let vectors = if crate::faithful_gate("PIN_7AFF212_VERSION") {
            include_str!("../tests/data/g_code_processor/ams_times.txt")
        } else {
            include_str!("../tests/data/g_code_processor/ams_times_pin_56a57d0.txt")
        };
        let mut cases = 0;
        for line in vectors.lines() {
            let fields: Vec<_> = line.split_whitespace().collect();
            let mut settings = vec![
                ("default_ams_type", fields[1]),
                ("machine_load_filament_time", "5.5"),
                ("machine_unload_filament_time", "8.25"),
            ];
            if fields[0] != "0" {
                settings.extend([("ams_filament_load_time_ams", "31.5"), ("ams_filament_unload_time_ams_lite", "46.75")]);
            }
            if fields[0] == "2" {
                settings.extend([
                    ("ams_filament_unload_time_ams", "41.25"),
                    ("ams_filament_load_time_ams_lite", "32.125"),
                    ("ams_filament_load_time_n3f_s", "33.75"),
                    ("ams_filament_unload_time_n3f_s", "43.5"),
                ]);
            }
            let mut profile = base.clone();
            let (mut direct, _, _) = load_bambustudio_settings(&base).unwrap();
            for (key, value) in settings {
                profile[key] = value.into();
                direct.apply_key_value(key, value);
            }
            let (loaded, _, _) = load_bambustudio_settings(&profile).unwrap();
            let expected: Vec<_> = fields[2..].iter().map(|s| u32::from_str_radix(s, 16).unwrap()).collect();
            for config in [loaded, direct] {
                let mut p = GCodeProcessor::new();
                p.reset();
                p.apply_config(&config);
                p.initialize("ams.gcode");
                p.process_buffer("T0\nG1 X10 F600\nT1\nG1 X0 F600\nT0\nG1 X10 F600\n");
                p.finalize(false);
                let times = [
                    p.time_processor().filament_load_times,
                    p.time_processor().filament_unload_times,
                    p.get_time(ETimeMode::Normal),
                ];
                assert_eq!(times.map(f32::to_bits).as_slice(), expected, "{line}");
            }
            cases += 1;
        }
        assert_eq!(cases, 18);
    }

    /// GCodeProcessor.cpp:2030-2036, 2055-2066. Modern Marlin has separate
    /// travel accelerations in the two modes. Legacy Marlin uses extrusion's.
    #[test]
    fn profile_motion_limits_reach_the_time_estimator() {
        use crate::gcode::g_code_processor::{ETimeMode, GCodeProcessor};
        let vectors = include_str!("../tests/data/g_code_processor/motion_limits.txt");
        let mut cases = 0;
        for line in vectors.lines().filter(|line| line.starts_with("time ")) {
            let fields: Vec<_> = line.split_whitespace().collect();
            let json = serde_json::json!({
                "gcode_flavor": fields[1],
                "machine_max_speed_x": ["500", "500"],
                "machine_max_acceleration_x": ["9000", "9000"],
                "machine_max_acceleration_travel": fields[2].split(',').collect::<Vec<_>>(),
                "machine_max_acceleration_extruding": "9000,9000",
                "machine_max_jerk_x": ["9", "9"],
                "machine_min_travel_rate": ["0", "0"]
            });
            let (config, _, _) = load_bambustudio_settings(&json).unwrap();
            let mut processor = GCodeProcessor::new();
            processor.reset();
            processor.apply_config(&config);
            processor.enable_stealth_time_estimator(true);
            processor.initialize("motion.gcode");
            processor.process_buffer("G90\nG1 X1000 F30000\nG1 X0 F30000\n");
            processor.finalize(false);
            for (i, mode) in [ETimeMode::Normal, ETimeMode::Stealth].into_iter().enumerate() {
                assert_eq!(processor.get_time(mode).to_bits(), u32::from_str_radix(fields[3 + i], 16).unwrap(), "{line}");
            }
            cases += 1;
        }
        assert_eq!(cases, 6);
    }

    /// GCodeProcessor.cpp:2030-2036. A profile's second mode limits both X
    /// travels in the pin's end-to-end timing vectors (gen.cpp --axis-limits).
    #[test]
    fn legacy_nozzle_override_matches_native_row_count_and_bits() {
        use crate::config::{ConfigBase, ConfigOptionFloats, ConfigOptionResolver};
        use serde::Deserialize;
        #[derive(Deserialize)]
        struct Case { initial: String, argument: String, present: bool, bits: Vec<u64> }
        for line in include_str!("../tests/data/cli_nozzle/overrides.jsonl").lines() {
            let case: Case = serde_json::from_str(line).unwrap();
            let mut cfg = DynamicPrintConfig::new();
            match case.initial.as_str() {
                "absent" => {}
                "empty" => { cfg.set_key_value("nozzle_diameter", Box::new(ConfigOptionFloats::new())); }
                initial => cfg.set_deserialize_strict("nozzle_diameter", initial, false).unwrap(),
            }
            apply_command_line_nozzle(&mut cfg, &case.argument);
            let value = cfg.option("nozzle_diameter");
            assert_eq!(value.is_some(), case.present, "{line}");
            let values = value.and_then(|v| v.vector_values_any()?.downcast_ref::<Vec<f64>>());
            let bits: Vec<_> = values.into_iter().flatten().map(|v| v.to_bits()).collect();
            assert_eq!(bits, case.bits, "{line}");
        }
    }

    #[test]
    fn printer_profile_overlays_match_the_native_file_loader() {
        use crate::config::{ConfigBase, ConfigOptionFloatsNullable, ConfigOption};
        use serde_json::{json, Value};
        let saved = json!({"nozzle_diameter": ["0.6", "0.4"], "printer_model": "Bambu Lab X1 Carbon",
            "printer_variant": "0.6", "printer_settings_id": "Saved preset"});
        let mut seed = DynamicPrintConfig::new();
        for key in PRINTER_PROFILE_KEYS {
            let text = if key == "nozzle_diameter" { "0.6,0.4" } else { saved[key].as_str().unwrap() };
            seed.set_deserialize_strict(key, text, false).unwrap();
        }
        let folder = tempfile::tempdir().unwrap();
        let file = folder.path().join("profile.json");
        for line in include_str!("../tests/data/cli_printer_profile/file-overlays.jsonl").lines() {
            let case: Value = serde_json::from_str(line).unwrap();
            let mut settings = case["file"].clone();
            std::fs::write(&file, serde_json::to_vec(&settings).unwrap()).unwrap();
            let seeded = case["seeded"].as_bool().unwrap();
            let embedded = saved.to_string();
            resolve_project_printer(&file, Some(&file), seeded.then_some(embedded.as_str()), &mut settings,
                seeded.then_some(&seed)).unwrap();
            if let Some(rows) = settings.get("nozzle_diameter") {
                let raw = rows.as_array().unwrap().iter().map(|v| v.as_str().unwrap()).collect::<Vec<_>>().join(",");
                let mut typed = ConfigOptionFloatsNullable::new();
                assert!(typed.deserialize(&raw, false).unwrap());
                settings["nozzle_diameter"] = json!(typed.values.iter().map(|v| v.to_bits()).collect::<Vec<_>>());
            }
            assert_eq!(settings, case["effective"], "{line}");
        }
    }

    #[test]
    fn profile_axis_limits_reach_the_time_estimator() {
        use crate::gcode::g_code_processor::{ETimeMode, GCodeProcessor};
        let vectors = include_str!("../tests/data/g_code_processor/axis_limits.txt");
        let mut cases = 0;
        for line in vectors.lines().filter(|line| line.starts_with("time ")) {
            let fields: Vec<_> = line.split_whitespace().collect();
            let json = serde_json::json!({
                "gcode_flavor": "marlin",
                "machine_max_speed_x": fields[1].split(',').collect::<Vec<_>>(),
                "machine_max_acceleration_x": ["9000", "9000"],
                "machine_max_acceleration_travel": "9000",
                "machine_max_acceleration_extruding": "9000",
                "machine_max_jerk_x": ["9", "9"],
                "machine_min_travel_rate": ["0", "0"]
            });
            let (config, _, _) = load_bambustudio_settings(&json).unwrap();
            let mut processor = GCodeProcessor::new();
            processor.reset();
            processor.apply_config(&config);
            processor.enable_stealth_time_estimator(true);
            processor.initialize("axis.gcode");
            processor.process_buffer("G90\nG1 X1000 F30000\nG1 X0 F30000\n");
            processor.finalize(false);
            for (i, mode) in [ETimeMode::Normal, ETimeMode::Stealth].into_iter().enumerate() {
                assert_eq!(processor.get_time(mode).to_bits(), u32::from_str_radix(fields[2 + i], 16).unwrap(), "{line}");
            }
            cases += 1;
        }
        assert_eq!(cases, 3);
    }

    /// R950: the auto circle compensation options of a settings file reach the typed configs as the pin's
    /// `ConfigBase::load_from_json` gives them (Config.cpp:1030-1080: a JSON array is joined with ',' and
    /// deserialized as a ConfigOptionFloats; a string as it is).
    #[test]
    fn circle_compensation_options_are_read_whole() {
        let json = serde_json::json!({
            "enable_circle_compensation": "1",
            "circle_compensation_manual_offset": "0.05",
            "counter_coef_2": ["0.008", "0.009", "0.01"],
            "hole_limit_max": ["0.2"],
        });
        let (pc, oc, _rc) = load_bambustudio_settings(&json).unwrap();
        assert!(oc.enable_circle_compensation);
        assert_eq!(oc.circle_compensation_manual_offset, 0.05);
        assert_eq!(pc.counter_coef_2, vec![0.008, 0.009, 0.01]);
        assert_eq!(pc.hole_limit_max, vec![0.2]);
        // Not in the file: the pin's default (PrintConfig.cpp:6951-6954).
        assert_eq!(pc.counter_coef_1, vec![0.0]);
        assert_eq!(pc.circle_compensation_floats("counter_coef_2"), vec![0.008, 0.009, 0.01]);
    }

    /// R953: `filament_velocity_adaptation_factor` (PrintConfig.hpp:1745, ConfigOptionFloats, default
    /// {1.0}, PrintConfig.cpp:3294-3301) reaches the typed config whole, and `get_at` gives the first
    /// value past the end (Config.hpp:681-685), as FILAMENT_CONFIG reads it (GCode.cpp:1570, 6779, 6809).
    #[test]
    fn filament_velocity_adaptation_factor_is_read_whole() {
        let (pc, _oc, _rc) = load_bambustudio_settings(&serde_json::json!({})).unwrap();
        assert_eq!(pc.filament_velocity_adaptation_factor, vec![1.0]);
        assert_eq!(pc.filament_velocity_adaptation_factor_at(3), 1.0);
        let json = serde_json::json!({
            "filament_velocity_adaptation_factor": ["1", "0.8", "1.25"],
        });
        let (pc, _oc, _rc) = load_bambustudio_settings(&json).unwrap();
        assert_eq!(pc.filament_velocity_adaptation_factor, vec![1.0, 0.8, 1.25]);
        assert_eq!(pc.filament_velocity_adaptation_factor_at(1), 0.8);
        assert_eq!(pc.filament_velocity_adaptation_factor_at(7), 1.0);
        let mut pc2 = pc.clone();
        assert!(pc2.set_deserialize("filament_velocity_adaptation_factor", "0.5,2"));
        assert_eq!(pc2.filament_velocity_adaptation_factor, vec![0.5, 2.0]);
        // A nil item fails the (non-nullable) deserialize: the values stay.
        assert!(pc2.apply_key_value("filament_velocity_adaptation_factor", "nil"));
        assert_eq!(pc2.filament_velocity_adaptation_factor, vec![0.5, 2.0]);
    }

    /// R954: `printer_extruder_id`, `printer_extruder_variant` and `extruder_type` (PrintConfig.hpp:1536,
    /// 1538, 1519) of a settings file reach the typed config as the pin's ConfigBase::load_from_json
    /// reads them over FullPrintConfig's defaults (Config.cpp:885-1080), and `extruder_types()` is
    /// GCodeProcessor.cpp:2040's `cast<ExtruderType>`. Vectors: tests/data/machine_variant_fields
    /// (gen.cpp runs the pin's load_from_json on each document).
    #[test]
    fn machine_variant_fields_are_read_as_the_pin() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/machine_variant_fields/vectors.txt");
        let text = std::fs::read_to_string(path).expect("vectors");
        let mut want = String::new();
        let mut got = String::new();
        let mut cases = 0;
        for line in text.lines() {
            if let Some(doc) = line.strip_prefix("JSON ") {
                let json: serde_json::Value = serde_json::from_str(doc).expect("json");
                let (pc, _oc, _rc) = load_bambustudio_settings(&json).unwrap();
                let ids: Vec<String> = pc.printer_extruder_id.iter().map(|v| v.to_string()).collect();
                let ets: Vec<String> = pc.extruder_types().iter().map(|v| (*v as i32).to_string()).collect();
                got.push_str(&format!(
                    "ID {}\nVAR {}\nET {}\n",
                    ids.join(","),
                    crate::config::escape_strings_cstyle(&pc.printer_extruder_variant),
                    ets.join(",")
                ));
                cases += 1;
            } else if line.starts_with("ID ") || line.starts_with("VAR ") || line.starts_with("ET ") {
                want.push_str(line);
                want.push('\n');
            }
        }
        assert_eq!(cases, 14);
        assert_eq!(got, want);
    }
}

#[cfg(test)]
mod cli_temperature_tests {
    use super::*;
    use crate::config::ConfigBase;
    use crate::print_config::config_def::{get_bed_temp_key, get_bed_temp_1st_layer_key};
    use crate::print_config::enums::BedType;
    use std::collections::BTreeMap;

    #[derive(serde::Deserialize)]
    struct Case {
        plate: String,
        input: String,
        operation: String,
        values: BTreeMap<String, String>,
    }

    #[test]
    fn cli_temperature_overrides_match_typed_native_options() {
        for row in include_str!("../tests/data/cli_temperature/overrides.jsonl").lines() {
            let case: Case = serde_json::from_str(row).unwrap();
            let mut config = DynamicPrintConfig::new();
            config.set_deserialize_strict("curr_bed_type", &case.plate, false).unwrap();
            let plate = config.base.opt_enum::<BedType>("curr_bed_type").unwrap();
            let keys = [get_bed_temp_key(plate), get_bed_temp_1st_layer_key(plate)];
            use crate::config::{ConfigOptionInts, ConfigOptionIntsNullable};
            match case.input.as_str() {
                "empty" => {
                    config.set_key_value("nozzle_temperature", Box::new(ConfigOptionIntsNullable::new()));
                    for key in &keys {
                        if !key.is_empty() { config.set_key_value(key, Box::new(ConfigOptionInts::new())); }
                    }
                }
                "nullable" | "plain" => {
                    if case.input == "nullable" {
                        config.set_deserialize_strict("nozzle_temperature", "nil,202,nil", false).unwrap();
                    } else {
                        config.set_key_value("nozzle_temperature", Box::new(ConfigOptionInts::from_values(vec![190, 202, 210])));
                    }
                    config.set_deserialize_strict("nozzle_temperature_initial_layer", "221", false).unwrap();
                    for (key, values) in keys.iter().zip(["40,41,42", "55,59"]) {
                        if !key.is_empty() { config.set_deserialize_strict(key, values, false).unwrap(); }
                    }
                }
                "" => {}
                other => {
                    for key in ["nozzle_temperature", "nozzle_temperature_initial_layer", &keys[0], &keys[1]] {
                        if !key.is_empty() { config.set_deserialize_strict(key, other, false).unwrap(); }
                    }
                }
            }
            for (selected, key, value) in [("bed", "bed_temperature", "53"), ("nozzle", TEMP_FLAG, "222")] {
                if case.operation == selected || case.operation == "both" {
                    apply_cli_temperature(&mut config, key, value).unwrap();
                }
            }
            let values = config.keys().into_iter().map(|key| {
                let value = config.opt_serialize(&key).unwrap();
                (key, value)
            }).collect::<BTreeMap<_, _>>();
            assert_eq!(values, case.values, "{row}");
        }
    }
}

/// ModelArrange.cpp 117-182 `get_instance_arrange_poly` (R1041: the port lives in model_arrange.rs under its C++ name;
/// this name stays for the command line's callers).
fn cli_instance_arrange_poly(
    object: &crate::model::ModelObject,
    instance: &crate::model::ModelInstance,
    config: &DynamicPrintConfig,
) -> crate::arrange::ArrangePolygon {
    crate::engine::engine().get_instance_arrange_poly(object, instance, config)
}

/// main.cpp 3685-3699 `arrange_exclude_boxes` and 3709-3745 `arrange_add_exclude_areas` for `beds` beds: the
/// wrapping region when wrapping detection is on, then one fixed virtual item per four points of
/// `bed_exclude_area`, inflated by `inflation`.
pub fn cli_arrange_add_exclude_areas(out: &mut crate::arrange::ArrangePolygons, config: &DynamicPrintConfig, inflation: crate::Coord, beds: i32) {
    use crate::config::ConfigOptionResolver;
    let points_of = |key: &str| -> Vec<(f64, f64)> {
        let Some(opt) = config.option(key) else { return Vec::new() };
        let Some(v) = opt.as_vector_base().and_then(|v| v.vserialize().ok()) else { return Vec::new() };
        v.iter()
            .filter_map(|s| {
                let (x, y) = s.split_once('x')?;
                Some((x.trim().parse().ok()?, y.trim().parse().ok()?))
            })
            .collect()
    };
    let virt = |contour: crate::geometry::Polygon, name: String, bed: i32| {
        let mut ret = crate::arrange::ArrangePolygon::default();
        ret.poly.contour = contour;
        ret.translation = crate::Point::new(0, 0);
        ret.rotation = 0.0;
        ret.is_virt_object = true;
        ret.bed_idx = bed;
        ret.height = 1.0;
        ret.name = name;
        ret.inflation = inflation;
        ret
    };
    let wrapping = config.option("enable_wrapping_detection").and_then(|o| o.get_bool().ok()).unwrap_or(false);
    if wrapping {
        let area = points_of("wrapping_exclude_area");
        if !area.is_empty() {
            let contour = crate::geometry::Polygon::from_points(area.iter().map(|&(x, y)| crate::Point::new(crate::scale(x), crate::scale(y))).collect());
            out.extend((0..beds).map(|bed| virt(contour.clone(), "WrappingRegion".to_owned(), bed)));
        }
    }
    // arrange_exclude_boxes: a box per four points
    let area = points_of("bed_exclude_area");
    let mut boxes = Vec::new();
    let mut bb: Option<(f64, f64, f64, f64)> = None;
    for (index, &(x, y)) in area.iter().enumerate() {
        if index % 4 == 0 {
            bb = None;
        }
        bb = Some(match bb {
            None => (x, y, x, y),
            Some((a, b, c, d)) => (a.min(x), b.min(y), c.max(x), d.max(y)),
        });
        if index % 4 == 3 {
            boxes.push(bb.unwrap());
        }
    }
    // R1042 gate CLI_ARRANGE_EXCLUDE_SCALED_TRUNC (faithful): main.cpp 3739-3744 builds each box's corners with
    // `scaled(...)`, i.e. `coord_t(v / SCALING_FACTOR)`, truncated (18 mm is 1,799,999); `=0` rounds (1,800,000).
    // The by-object arrangement places the objects against the excluded region's inflated edge, so the unit moved
    // the second object (83.9996 against 83.99959 mm).
    let trunc = crate::faithful_gate("CLI_ARRANGE_EXCLUDE_SCALED_TRUNC");
    for (index, (x0, y0, x1, y1)) in boxes.into_iter().enumerate() {
        let s = |v: f64| -> crate::Coord {
            if trunc {
                (v / crate::libslic3r::scaling_factor()) as crate::Coord
            } else {
                crate::scale(v)
            }
        };
        let contour = crate::geometry::Polygon::from_points(vec![
            crate::Point::new(s(x0), s(y0)),
            crate::Point::new(s(x1), s(y0)),
            crate::Point::new(s(x1), s(y1)),
            crate::Point::new(s(x0), s(y1)),
        ]);
        out.extend((0..beds).map(|bed| virt(contour.clone(), format!("ExcludedRegion{index}"), bed)));
    }
}

/// main.cpp 3665-3678 `arrange_opt` (Bambu build): the config's option, else `FullPrintConfig::defaults()`'s.
fn cli_arrange_opt<'a>(config: &'a DynamicPrintConfig, key: &str) -> Option<&'a dyn crate::config::ConfigOption> {
    use crate::config::ConfigOptionResolver;
    config.option(key).or_else(|| crate::print_config::config_def::static_print_config_defaults("FullPrintConfig").option(key))
}

/// The values of a `ConfigOptionFloats` (`dynamic_cast<const ConfigOptionFloats*>(...)->values`), empty when the
/// option is absent.
///
/// R1041 gate CLI_ARRANGE_FLOATS_EXACT (faithful): main.cpp reads the doubles themselves (`->values`, `get_at`: 4556-4557
/// and 4208-4209 the tower position, 4563 and 4223 the prime volumes, 4092-4095 the defaults' change lengths and
/// diameters);
/// `=0` reads them back through their text, which keeps six significant digits (217.69670104980469 came back as
/// 217.697).
fn cli_arrange_floats(opt: Option<&dyn crate::config::ConfigOption>) -> Vec<f64> {
    if crate::faithful_gate("CLI_ARRANGE_FLOATS_EXACT") {
        if let Some(o) = opt.and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionFloats>()) {
            return o.values.clone();
        }
        if let Some(o) = opt.and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionFloatsNullable>()) {
            return o.values.clone();
        }
    }
    opt.and_then(|o| o.as_vector_base()).and_then(|v| v.vserialize().ok()).map(|v| v.iter().filter_map(|s| s.trim().parse::<f64>().ok()).collect()).unwrap_or_default()
}

/// Config.hpp `ConfigOptionVector::get_at`: the value at `i`, the first one past the end.
fn cli_arrange_get_at(values: &[f64], i: usize) -> f64 {
    if i < values.len() { values[i] } else { values.first().copied().unwrap_or(0.0) }
}

/// Config.hpp `ConfigOptionVector::set_at(rhs, i, 0)` of a `ConfigOptionFloat` into the floats `key`
/// (`config.option<ConfigOptionFloats>(key, true)`): a short list grows with copies of its first value.
fn cli_arrange_set_floats_at(config: &mut DynamicPrintConfig, key: &str, i: usize, value: f32) {
    use crate::config::ConfigOptionResolver;
    let mut values = cli_arrange_floats(config.option(key));
    if values.is_empty() {
        values = cli_arrange_floats(cli_arrange_opt(config, key));
    }
    if values.len() <= i {
        let v = values.first().copied().unwrap_or(0.0);
        values.resize(i + 1, v);
    }
    values[i] = value as f64;
    let mut opt = crate::config::ConfigOptionFloats::new();
    opt.values = values;
    config.set_key_value(key, Box::new(opt));
}

/// The points of a `ConfigOptionPoints` (`printable_area`, `bed_exclude_area`), empty when absent.
fn cli_arrange_points(config: &DynamicPrintConfig, key: &str) -> Vec<crate::geometry::Vec2d> {
    use crate::config::ConfigOptionResolver;
    let Some(opt) = config.option(key) else { return Vec::new() };
    let Some(v) = opt.as_vector_base().and_then(|v| v.vserialize().ok()) else { return Vec::new() };
    v.iter()
        .filter_map(|s| {
            let (x, y) = s.split_once('x')?;
            Some(crate::geometry::Vec2d::new(x.trim().parse().ok()?, y.trim().parse().ok()?))
        })
        .collect()
}

/// main.cpp 3685-3699 `arrange_exclude_boxes`: one box per four points of `bed_exclude_area`.
pub fn cli_arrange_exclude_boxes(config: &DynamicPrintConfig) -> Vec<crate::bounding_box::BoundingBoxf> {
    let area = cli_arrange_points(config, "bed_exclude_area");
    let mut boxes = Vec::new();
    let mut bx = crate::bounding_box::BoundingBoxf::new();
    for (index, pt) in area.iter().enumerate() {
        if index % 4 == 0 {
            bx = crate::bounding_box::BoundingBoxf::new();
        }
        bx.merge_point(*pt);
        if index % 4 == 3 {
            boxes.push(bx.clone());
        }
    }
    boxes
}

/// main.cpp 3985-4008 `arrange_instance_totally_inside` (PartPlate::contain_instance_totally(obj, 0) before
/// the arrange): the first instance's convex hull box inside the plate box and clear of every exclusion box.
pub fn cli_arrange_instance_totally_inside(
    object: &crate::model::ModelObject,
    plate_box_in: &crate::bounding_box::BoundingBoxf3,
    exclude_boxes: &[crate::bounding_box::BoundingBoxf],
) -> bool {
    if object.instances.is_empty() {
        return false;
    }
    let instance_box = object.instance_convex_hull_bounding_box(0, false);
    let mut plate_box = plate_box_in.clone();
    if instance_box.max.z > plate_box.min.z {
        plate_box.min.z += instance_box.min.z; // not considering outsize if sinking
    }
    if !plate_box.contains_bb(&instance_box) {
        return false;
    }
    for b in exclude_boxes {
        if b.min.x < instance_box.max.x && instance_box.min.x < b.max.x && b.min.y < instance_box.max.y && instance_box.min.y < b.max.y {
            return false;
        }
    }
    true
}

/// main.cpp 4021-4146 `arrange_estimate_wipe_tower_size` (PartPlate::estimate_wipe_tower_size, Bambu
/// PartPlate.cpp 2350-2440 at v02.09.01.70), the Bambu arm with `legacy_behavior` as the official
/// command line passes it (the desktop does not) and no global model: the tower's width, depth and height for `plate_extruder_size`
/// filaments over the objects that lie wholly on the plate, or over every object without a `plate_box`. The filament-change length, filament diameter
/// and extra rib length are `FullPrintConfig::defaults()`'s, as the plate's fresh Print holds them.
#[allow(clippy::too_many_arguments)]
fn cli_arrange_estimate_wipe_tower_size(
    model: &crate::model::Model,
    config: &DynamicPrintConfig,
    w: f64,
    wipe_volume: f64,
    extruder_count: i32,
    plate_extruder_size: i32,
    enable_wrapping_detection: bool,
    plate_box: Option<&crate::bounding_box::BoundingBoxf3>,
    exclude_boxes: &[crate::bounding_box::BoundingBoxf],
    legacy_behavior: bool,
    plate_filaments: &[i32],
) -> crate::geometry::Vec3d {
    use crate::config::ConfigOptionResolver;
    use crate::gcode::wipe_tower::WipeTower;
    let mut wipe_tower_size = crate::geometry::Vec3d::zero();
    let mut layer_height: f64 = 0.08f32 as f64; // hard code layer height
    let mut max_height: f64 = 0.0;
    if let Some(opt) = config.option("layer_height") {
        layer_height = opt.get_float().unwrap_or(layer_height);
    }
    if plate_extruder_size == 0 {
        return wipe_tower_size;
    }
    for mo in &model.objects {
        if plate_box.is_some_and(|plate_box| !cli_arrange_instance_totally_inside(mo, plate_box, exclude_boxes)) {
            continue;
        }
        for i in 0..mo.instances.len() {
            let bbox = mo.instance_bounding_box(i, false);
            max_height = max_height.max(bbox.max.z);
        }
    }
    wipe_tower_size.z = max_height;
    // TimelapseType::tlSmooth = 1 (PrintConfig.hpp)
    let timelapse_type = config.option("timelapse_type").and_then(|o| o.get_int().ok());
    let smooth_timelapse = timelapse_type == Some(1);
    let need_wipe_tower = smooth_timelapse | enable_wrapping_detection;
    let extra_spacing = cli_arrange_opt(config, "prime_tower_infill_gap").and_then(|o| o.get_float().ok()).unwrap_or(0.0) / 100.;
    let print_defaults = crate::print_config::config_def::static_print_config_defaults("FullPrintConfig");
    let use_rib_wall = config.option("prime_tower_rib_wall").and_then(|o| o.get_bool().ok()).unwrap_or(true);
    let mut rib_width = cli_arrange_opt(config, "prime_tower_rib_width").and_then(|o| o.get_float().ok()).unwrap_or(0.0);
    let extra_rib_length = print_defaults.option("prime_tower_extra_rib_length").and_then(|o| o.get_float().ok()).unwrap_or(0.0);
    let mut depth: f64;
    let filament_change_volume = {
        let filament_change_lengths = cli_arrange_floats(print_defaults.option("filament_change_length"));
        let length = if filament_change_lengths.is_empty() { 0.0 } else { crate::utils::get_max_element(&filament_change_lengths) };
        let diameters = cli_arrange_floats(print_defaults.option("filament_diameter"));
        let diameter = if diameters.is_empty() { 1.75 } else { crate::utils::get_max_element(&diameters) };
        length * std::f64::consts::PI * diameter * diameter / 4.
    };
    // Bambu PartPlate.cpp 2396-2409
    let mut filament_depth_count = if extruder_count == 2 { plate_extruder_size } else { plate_extruder_size - 1 };
    if !legacy_behavior && plate_extruder_size == 1 && smooth_timelapse {
        filament_depth_count = 1;
    }
    let mut volume = wipe_volume * filament_depth_count as f64;
    if extruder_count == 2 {
        volume += filament_change_volume * (plate_extruder_size / 2) as f64;
    }
    if config.option("handle_hotend_as_extruder").and_then(|o| o.get_bool().ok()).unwrap_or(false)
        && plate_extruder_size >= 2
        && filament_change_volume > 0.
    {
        volume += filament_change_volume * (plate_extruder_size - 1) as f64;
    }
    // src/cli_arrange_geometry.cpp 545-551 (the front end for 7aff212; PartPlate.cpp 2389-2393, 2428-2429): the
    // height the tower is sized for, shared with Print::wipe_tower_data(). In multi-diameter mode a plate whose
    // nozzles keep the finer layer grid sizes for that grid (wipe_tower_estimate_layer_height, PrintConfig.cpp 648).
    // `plate_filaments` are the plate's filaments; without them the layer height is used, as before.
    if crate::faithful_gate("PIN_7AFF212_CLI") {
        layer_height = crate::print_config::config_def::wipe_tower_estimate_layer_height(config, plate_filaments);
    }
    if use_rib_wall {
        depth = (volume / layer_height * extra_spacing).sqrt();
        if need_wipe_tower || plate_extruder_size > 1 {
            let min_wipe_tower_depth = WipeTower::get_limit_depth_by_height(max_height as f32);
            let volume_depth = depth;
            depth = (min_wipe_tower_depth as f64).max(depth);
            // Slicing forces a wrapping tower to this depth (Bambu PartPlate.cpp 2420-2422).
            if enable_wrapping_detection {
                depth = depth.max(crate::gcode::wipe_tower::WRAPPING_WIPE_TOWER_DEPTH as f64);
            }
            rib_width = rib_width.min(depth / 2.);
            depth = rib_width / 2f64.sqrt() + (depth + extra_rib_length).max(volume_depth);
            wipe_tower_size.x = depth;
            wipe_tower_size.y = depth;
        }
    } else {
        depth = volume / (layer_height * w) * extra_spacing;
        if need_wipe_tower || depth > crate::libslic3r::EPSILON {
            let min_wipe_tower_depth = WipeTower::get_limit_depth_by_height(max_height as f32);
            depth = (min_wipe_tower_depth as f64).max(depth);
            // Bambu PartPlate.cpp 2432-2434
            if enable_wrapping_detection {
                depth = depth.max(crate::gcode::wipe_tower::WRAPPING_WIPE_TOWER_DEPTH as f64);
            }
        }
        wipe_tower_size.x = w;
        wipe_tower_size.y = depth;
    }
    wipe_tower_size
}

/// main.cpp 4425-4446 `tower_reach_box`: the plate's bounding box narrowed by every extruder's own area
/// (`extruder_printable_area`), where every nozzle reaches.
pub fn cli_tower_reach_box(config: &DynamicPrintConfig, area: &[crate::geometry::Vec2d]) -> crate::bounding_box::BoundingBoxf {
    use crate::config::ConfigOptionResolver;
    let mut plate_bbox = crate::bounding_box::BoundingBoxf::new();
    for pt in area {
        plate_bbox.merge_point(*pt);
    }
    if let Some(extruder_areas) =
        config.option("extruder_printable_area").and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionPointsGroups>())
    {
        for points in &extruder_areas.values {
            let mut boxf = crate::bounding_box::BoundingBoxf::new();
            for pt in points {
                boxf.merge_point(*pt);
            }
            plate_bbox.min = crate::geometry::Vec2d::new(plate_bbox.min.x.max(boxf.min.x), plate_bbox.min.y.max(boxf.min.y));
            plate_bbox.max = crate::geometry::Vec2d::new(plate_bbox.max.x.min(boxf.max.x), plate_bbox.max.y.min(boxf.max.y));
        }
    }
    plate_bbox
}

/// main.cpp 4786-4800 `tower_default_corner` (Bambu build): the desktop's default prime-tower corner,
/// WIPE_TOWER_DEFAULT_X_POS / _Y_POS, the I3 one on a psI3 structure, and the A2L's ("N9") own y.
fn cli_tower_default_corner(config: &DynamicPrintConfig, printer_model_id: &str) -> (f64, f64) {
    use crate::config::ConfigOptionResolver;
    let mut corner = (165., 250.);
    let i3 = if crate::faithful_gate("TOWER_CORNER_I3") { crate::print_config::enums::PrinterStructure::PsI3 as i32 } else { 1 };
    if config.option("printer_structure").and_then(|o| o.get_int().ok()) == Some(i3) {
        corner = (0., 250.);
    }
    if printer_model_id == "N9" {
        corner.1 = 160.;
    }
    corner
}

/// main.cpp 4825-4853 `TowerWipeParams` / `tower_wipe_params` (Bambu build).
struct CliTowerWipeParams {
    width: f32,
    volume: f64,
    extruder_count: i32,
    wrapping: bool,
}

fn cli_tower_wipe_params(config: &DynamicPrintConfig) -> CliTowerWipeParams {
    use crate::config::ConfigOptionResolver;
    let width = cli_arrange_opt(config, "prime_tower_width").and_then(|o| o.get_float().ok()).unwrap_or(0.0) as f32;
    let mut volumes = cli_arrange_floats(cli_arrange_opt(config, "filament_prime_volume"));
    // PrimeVolumeMode::pvmSaving = 1 (PrintConfig.hpp 333-337)
    if config.option("prime_volume_mode").and_then(|o| o.get_int().ok()) == Some(1) {
        for val in volumes.iter_mut() {
            *val = 15.0f32 as f64;
        }
    }
    let volume = if volumes.is_empty() { 0. } else { crate::utils::get_max_element(&volumes) };
    let extruder_count = config.option("nozzle_diameter").and_then(|o| o.as_vector_base()).map(|v| v.size().max(1) as i32).unwrap_or(1);
    let wrapping = config.option("enable_wrapping_detection").and_then(|o| o.get_bool().ok()).unwrap_or(false);
    CliTowerWipeParams { width, volume, extruder_count, wrapping }
}

/// main.cpp 4862-4904 `assemble_tower_inside_plate` (Bambu build; PartPlateList::
/// set_default_wipe_tower_pos_for_plate, Bambu PartPlate.cpp 4615-4702): the plate's tower position (the
/// default corner, or with `keep_existing` the saved one) clamped WIPE_TOWER_MARGIN inside the area every
/// nozzle reaches, for a tower sized for two filaments; written back to `wipe_tower_x/y[plate_index]`.
fn cli_assemble_tower_inside_plate(
    config: &mut DynamicPrintConfig,
    model: &crate::model::Model,
    plate_index: usize,
    keep_existing: bool,
    printer_model_id: &str,
) {
    use crate::config::ConfigOptionResolver;
    let wipe_x = cli_arrange_floats(config.option("wipe_tower_x").or_else(|| cli_arrange_opt(config, "wipe_tower_x")));
    let wipe_y = cli_arrange_floats(config.option("wipe_tower_y").or_else(|| cli_arrange_opt(config, "wipe_tower_y")));
    let corner = cli_tower_default_corner(config, printer_model_id);
    let (mut x, mut y) = (corner.0 as f32, corner.1 as f32);
    if keep_existing && wipe_x.len() > plate_index && wipe_y.len() > plate_index {
        x = cli_arrange_get_at(&wipe_x, plate_index) as f32;
        y = cli_arrange_get_at(&wipe_y, plate_index) as f32;
    }
    let area = cli_arrange_points(config, "printable_area");
    if area.len() < 3 {
        return;
    }
    let plate_bbox = cli_tower_reach_box(config, &area);
    let height = config.option("printable_height").and_then(|o| o.get_float().ok()).unwrap_or(0.);
    let plate_box = crate::bounding_box::BoundingBoxf3::new_from_points(
        crate::geometry::Vec3d::new(plate_bbox.min.x, plate_bbox.min.y, 0.),
        crate::geometry::Vec3d::new(plate_bbox.max.x, plate_bbox.max.y, height),
    );
    let wipe = cli_tower_wipe_params(config);
    let tower = cli_arrange_estimate_wipe_tower_size(
        model,
        config,
        wipe.width as f64,
        wipe.volume,
        wipe.extruder_count,
        2,
        wipe.wrapping,
        Some(&plate_box),
        &cli_arrange_exclude_boxes(config),
        true,
        &[],
    );
    // libslic3r.h:77 WIPE_TOWER_MARGIN
    let margin = 15.0f64 as f32;
    if x + margin + tower.x as f32 > plate_bbox.max.x as f32 {
        x = plate_bbox.max.x as f32 - tower.x as f32 - margin;
    } else if x < margin + plate_bbox.min.x as f32 {
        x = margin + plate_bbox.min.x as f32;
    }
    if y + margin + tower.y as f32 > plate_bbox.max.y as f32 {
        y = plate_bbox.max.y as f32 - tower.y as f32 - margin;
    } else if y < margin {
        y = margin;
    }
    cli_arrange_set_floats_at(config, "wipe_tower_x", plate_index, x);
    cli_arrange_set_floats_at(config, "wipe_tower_y", plate_index, y);
}

/// src/cli_project_load.cpp:13-48 `project_load_tower_inside_plate` and `project_load_tower_positions_per_plate`, with
/// src/cli_load_slice_inputs.cpp:137-180 `put_project_towers_inside_plate` for the plate sliced: the tower of plate
/// `plate_index` of `plate_count` put back inside the area every nozzle reaches, as Bambu Studio does when it opens a
/// project. `model` holds the plate's objects, on the plate.
fn cli_put_tower_inside_plate(config: &mut DynamicPrintConfig, model: &crate::model::Model, plate_index: usize, plate_count: usize) {
    use crate::config::ConfigOptionResolver;
    let area = cli_arrange_points(config, "printable_area");
    if area.len() < 3 || plate_index >= plate_count {
        return;
    }
    let reach = cli_tower_reach_box(config, &area);
    let height = config.option("printable_height").and_then(|o| o.get_float().ok()).unwrap_or(0.);
    let plate_box = crate::bounding_box::BoundingBoxf3::new_from_points(
        crate::geometry::Vec3d::new(reach.min.x, reach.min.y, 0.),
        crate::geometry::Vec3d::new(reach.max.x, reach.max.y, height),
    );
    let wipe = cli_tower_wipe_params(config);
    let exclude = cli_arrange_exclude_boxes(config);

    let mut positions = Vec::new();
    for key in ["wipe_tower_x", "wipe_tower_y"] {
        if !config.has(key) {
            return;
        }
        let mut values = cli_arrange_floats(config.option(key));
        if let Some(&front) = values.first().filter(|_| values.len() < plate_count) {
            values.resize(plate_count, front);
            let mut option = crate::config::ConfigOptionFloats::new();
            option.values = values.clone();
            config.set_key_value(key, Box::new(option));
        }
        positions.push(values);
    }
    if positions.iter().any(|values| values.len() <= plate_index) {
        return;
    }
    // src/cli_load_slice_inputs.cpp 165-169 (the front end for 7aff212): the estimate also gets the plate's filaments.
    let plate_filaments = arrange_plate_extruders_of_plate(model, config, plate_index);
    let tower_size = |filaments: i32| {
        cli_arrange_estimate_wipe_tower_size(
            model,
            config,
            wipe.width as f64,
            wipe.volume,
            wipe.extruder_count,
            filaments,
            wipe.wrapping,
            Some(&plate_box),
            &exclude,
            false,
            &plate_filaments,
        )
    };
    let is_zero = |tower: &crate::geometry::Vec3d| {
        crate::libslic3r::is_approx(tower.x, 0.0, None) || crate::libslic3r::is_approx(tower.y, 0.0, None)
    };
    let mut tower = tower_size(arrange_plate_extruders_of_plate(model, config, plate_index).len() as i32);
    if is_zero(&tower) {
        tower = tower_size(2);
    }
    if is_zero(&tower) {
        return;
    }
    // libslic3r.h:77 WIPE_TOWER_MARGIN, BuildVolume::SceneEpsilon
    let (m, eps) = (15.0, crate::libslic3r::EPSILON);
    let (lo_x, lo_y) = (reach.min.x - eps + m, reach.min.y - eps + m);
    let hi_x = lo_x.max(reach.max.x + eps - tower.x - m);
    let hi_y = lo_y.max(reach.max.y + eps - tower.y - m);
    let clamp = |v: f64, lo: f64, hi: f64| (v as f32).clamp(lo as f32, hi as f32);
    cli_arrange_set_floats_at(config, "wipe_tower_x", plate_index, clamp(positions[0][plate_index], lo_x, hi_x));
    cli_arrange_set_floats_at(config, "wipe_tower_y", plate_index, clamp(positions[1][plate_index], lo_y, hi_y));
}

/// src/cli_load_slice_inputs.cpp:1411-1434: model files take the tower place of the printer's process, which is set for
/// one or two filaments; with the filaments the model uses the tower can be wider and must be inside the plate all the
/// same. Gate CLI_MODEL_FILES_TOWER_INSIDE_PLATE.
fn put_tower_of_model_files_inside_plate(
    settings: &mut serde_json::Value, mesh: &TriangleMesh, inputs: &[std::path::PathBuf], tower_on: bool, run_loaded: Option<&crate::model::Model>,
) -> Result<()> {
    if !crate::engine::engine().front_end_puts_towers_inside_plate() || !crate::faithful_gate("CLI_MODEL_FILES_TOWER_INSIDE_PLATE") {
        return Ok(());
    }
    // The objects of a `.3mf` that holds only geometry come with their instances: the scope holds them. TOWER_SIZE_OF_GEOMETRY_3MF
    // (faithful); `=0`: sized without them, as for the other files.
    let geometry_3mf = run_loaded
        .filter(|_| inputs.iter().any(|input| input.extension().is_some_and(|e| e.eq_ignore_ascii_case("3mf"))))
        .filter(|_| crate::faithful_gate("TOWER_SIZE_OF_GEOMETRY_3MF"));
    let mut model = if let Some(model) = geometry_3mf {
        model.clone()
    } else if run_loaded.is_some() {
        // The scope holds no object (below).
        crate::model::Model::new()
    } else if inputs.len() == 1 {
        live_model_from_desktop_placement(&desktop_place_stl(mesh, settings), settings, "")
    } else {
        // CLI_MODEL_FILES_ANNOUNCED_ONCE (faithful): the files were announced when the run loaded them; `=0`
        // prints each file's `model_loaded` event a second time here.
        let mut model = cli_model_files_model_announced(inputs, Default::default(), !crate::faithful_gate("CLI_MODEL_FILES_ANNOUNCED_ONCE"))?;
        cli_model_files_desktop_cells(&mut model, settings);
        model
    };
    let mut config = crate::print::full_print_config_from_settings(settings);
    let towers = |config: &DynamicPrintConfig| {
        use crate::config::ConfigOptionResolver;
        ["wipe_tower_x", "wipe_tower_y"].map(|key| cli_arrange_floats(config.option(key)))
    };
    let before = towers(&config);
    // src/cli_load_slice_inputs.cpp 146-170 with src/cli_plate_scope.cpp 7-30: the step runs inside the plate's scope
    // (PlateScope), and the instances of model files are not members of a plate yet when the run loads them, so the
    // scope holds no object. The tower is therefore sized without the model: no filament of the plate, so the two
    // that project_load_tower_inside_plate falls back to, and no height. A twin probe of
    // wipe_tower_estimate_layer_height and WipeTower::get_limit_depth_by_height showed both in slicer_cli.
    // CLI_MODEL_FILES_TOWER_EMPTY_SCOPE=0 sizes the tower for the model's objects and says nothing of the move, as
    // before.
    let empty_scope = crate::faithful_gate("CLI_MODEL_FILES_TOWER_EMPTY_SCOPE");
    if empty_scope && geometry_3mf.is_none() {
        model.objects.clear();
    }
    cli_put_tower_inside_plate(&mut config, &model, 0, 1);
    let after = towers(&config);
    for ((key, old), new) in ["wipe_tower_x", "wipe_tower_y"].into_iter().zip(&before).zip(&after) {
        if old != new {
            settings[key] = serde_json::Value::Array(new.iter().map(|v| serde_json::Value::String(v.to_string())).collect());
        }
    }
    // src/cli_load_slice_inputs.cpp 171-178 and 1403-1417: the plate whose tower moved, said only when the run prints a
    // tower. The record's keys are in nlohmann's order.
    if empty_scope {
        let position = |lists: &[Vec<f64>; 2]| match (lists[0].first(), lists[1].first()) {
            (Some(&x), Some(&y)) => (x, y),
            _ => (f64::NAN, f64::NAN),
        };
        let (before, after) = (position(&before), position(&after));
        if !before.0.is_nan()
            && !after.0.is_nan()
            && ((before.0 - after.0).abs() > 1e-3 || (before.1 - after.1).abs() > 1e-3)
            && tower_on
        {
            let list = format!("plate 1: ({:.2}, {:.2}) -> ({:.2}, {:.2})", before.0, before.1, after.0, after.1);
            engine_events::emit_event(&serde_json::json!({
                "event": "config_normalized",
                "message": format!("The prime tower was put inside the printer's plate: {list}"),
                "tag": "PrimeTowerMoved",
            }));
        }
    }
    Ok(())
}

/// main.cpp 4547-4651 (Bambu build): the prime tower as a fixed item of the arrangement (BambuStudio.cpp
/// 5770-5878), where the plate's `wipe_tower_x/y` put it, clamped inside the bed; the clamped position is
/// written back to the plate's entry. Nothing is added for a one-filament plate without smooth timelapse or
/// wrapping detection.
fn cli_arrange_add_wipe_tower_item(
    model: &crate::model::Model,
    config: &mut DynamicPrintConfig,
    unselected: &mut crate::arrange::ArrangePolygons,
    selected_count: usize,
    run: &BedArrangement,
) {
    use crate::config::ConfigOptionResolver;
    let plate_index = run.plate_index;
    let area = cli_arrange_points(config, "printable_area");
    if area.len() < 3 {
        return;
    }
    let mut bed = crate::bounding_box::BoundingBoxf::new();
    for pt in &area {
        bed.merge_point(*pt);
    }
    let bed_height = config.option("printable_height").and_then(|o| o.get_float().ok()).unwrap_or(0.);
    // PrintSequence::ByObject = 1 (PrintConfig.hpp)
    let is_seq_print = config.option("print_sequence").and_then(|o| o.get_int().ok()) == Some(1);
    let plate_box = crate::bounding_box::BoundingBoxf3::new_from_points(
        crate::geometry::Vec3d::new(bed.min.x, bed.min.y, 0.),
        crate::geometry::Vec3d::new(bed.max.x, bed.max.y, bed_height),
    );
    let exclude_boxes = cli_arrange_exclude_boxes(config);
    let enable_wrapping_detect = config.option("enable_wrapping_detection").and_then(|o| o.get_bool().ok()).unwrap_or(false);
    let wrapping_area_empty = cli_arrange_points(config, "wrapping_exclude_area").is_empty();
    // BambuStudio.cpp 4183-4187: --enable-timelapse with a smooth timelapse_type
    let is_smooth_timelapse = run.enable_timelapse && config.option("timelapse_type").and_then(|o| o.get_int().ok()) == Some(1);
    if !(config.has("wipe_tower_x") && (is_smooth_timelapse || !is_seq_print || selected_count <= 1)) {
        return;
    }
    // OrcaSlicer.cpp 4320-4322: a belt printer never gets the tower.
    if crate::engine::engine().belt(config).is_some() {
        return;
    }
    let mut x = cli_arrange_get_at(&cli_arrange_floats(config.option("wipe_tower_x")), plate_index) as f32;
    let mut y = cli_arrange_get_at(&cli_arrange_floats(cli_arrange_opt(config, "wipe_tower_y")), plate_index) as f32;
    let mut w = cli_arrange_opt(config, "prime_tower_width").and_then(|o| o.get_float().ok()).unwrap_or(0.0) as f32;
    let a = cli_arrange_opt(config, "wipe_tower_rotation_angle").and_then(|o| o.get_float().ok()).unwrap_or(0.0) as f32;
    // OrcaSlicer's and Snapmaker Orca's tower
    let of_engine = crate::engine::engine().front_end_arrange_tower(model, config, plate_index, run.sliced_filament_count, &plate_box, &exclude_boxes);
    let mut volumes = cli_arrange_floats(cli_arrange_opt(config, "filament_prime_volume"));
    if config.option("prime_volume_mode").and_then(|o| o.get_int().ok()).unwrap_or(0) == 1 {
        for val in volumes.iter_mut() {
            *val = 15.0f32 as f64;
        }
    }
    let v = if volumes.is_empty() { 0. } else { crate::utils::get_max_element(&volumes) };
    // The plate's filament count from its last slice (slice_info), else the filaments its objects use.
    let plate_filaments = arrange_plate_extruders_of_plate(model, config, plate_index);
    let filaments_cnt = match &of_engine {
        Some(tower) => tower.filaments,
        None if run.sliced_filament_count == 0 => plate_filaments.len(),
        None => run.sliced_filament_count,
    } as u32;
    if filaments_cnt <= 1 && !is_smooth_timelapse && (!enable_wrapping_detect || wrapping_area_empty) {
        // Not a multi-colour plate: no tower to keep clear of.
        return;
    }
    let extruder_count = config.option("nozzle_diameter").and_then(|o| o.as_vector_base()).map(|v| v.size().max(1) as i32).unwrap_or(1);
    let wipe_tower_size = match &of_engine {
        Some(tower) => tower.size,
        None => cli_arrange_estimate_wipe_tower_size(
            model,
            config,
            w as f64,
            v,
            extruder_count,
            filaments_cnt as i32,
            enable_wrapping_detect,
            Some(&plate_box),
            &exclude_boxes,
            true,
            // src/cli_plate_arrange.cpp 663-665 (the front end for 7aff212): the plate's filaments.
            &plate_filaments,
        ),
    };
    let plate_width = if area.len() >= 4 { (area[2].x - area[0].x) as i32 } else { bed.size().x as i32 };
    let plate_depth = if area.len() >= 4 { (area[2].y - area[0].y) as i32 } else { bed.size().y as i32 };
    let depth = wipe_tower_size.y as f32;
    let margin = 15.0f32;
    let mut wp_brim_width = 0.0f32;
    if let Some(opt) = config.option("prime_tower_brim_width") {
        wp_brim_width = opt.get_float().unwrap_or(0.0) as f32;
        if wp_brim_width < 0. {
            wp_brim_width = crate::gcode::wipe_tower::WipeTower::get_auto_brim_by_height(wipe_tower_size.z as f32);
        }
    }
    if let Some(tower) = &of_engine {
        wp_brim_width = tower.brim_width;
    }
    w = wipe_tower_size.x as f32;
    // Nozzles that each reach only part of the bed (H2D, H2C): a tower outside the shared area moves inside
    // it (Bambu PartPlate.cpp 5141-5154, Plater.cpp 12275 at v02.09.01.70).
    let reach = cli_tower_reach_box(config, &area);
    let several_areas = config
        .option("extruder_printable_area")
        .and_then(|o| o.as_any().downcast_ref::<crate::config::ConfigOptionPointsGroups>())
        .is_some_and(|o| o.values.len() > 1);
    if several_areas
        && ((x as f64) < reach.min.x || ((x + w) as f64) > reach.max.x || (y as f64) < reach.min.y || ((y + depth) as f64) > reach.max.y)
    {
        cli_assemble_tower_inside_plate(config, model, plate_index, true, run.printer_model_id);
        x = cli_arrange_get_at(&cli_arrange_floats(config.option("wipe_tower_x")), plate_index) as f32;
        y = cli_arrange_get_at(&cli_arrange_floats(config.option("wipe_tower_y")), plate_index) as f32;
    }
    if (y + depth + margin + wp_brim_width) > plate_depth as f32 {
        y = plate_depth as f32 - depth - margin - wp_brim_width;
    }
    if (x + w + margin + wp_brim_width) > plate_width as f32 {
        x = plate_width as f32 - w - margin - wp_brim_width;
    }
    if x < margin {
        x = margin;
    }
    if y < margin {
        y = margin;
    }
    // The clamped position is the plate's tower position from here on.
    cli_arrange_set_floats_at(config, "wipe_tower_x", plate_index, x);
    cli_arrange_set_floats_at(config, "wipe_tower_y", plate_index, y);

    // Point.hpp 536-541 `scaled<coord_t>(float)`: `coord_t(v / float(SCALING_FACTOR))`, in float.
    let scaled_f = |v: f32| -> crate::Coord { (v / crate::libslic3r::scaling_factor() as f32) as crate::Coord };
    let mut wipe_tower_ap = crate::arrange::ArrangePolygon::default();
    wipe_tower_ap.bed_idx = 0;
    wipe_tower_ap.poly.contour = crate::geometry::Polygon::from_points(vec![
        crate::Point::new(scaled_f(x - wp_brim_width), scaled_f(y - wp_brim_width)),
        crate::Point::new(scaled_f(x + w + wp_brim_width), scaled_f(y - wp_brim_width)),
        crate::Point::new(scaled_f(x + w + wp_brim_width), scaled_f(y + depth + wp_brim_width)),
        crate::Point::new(scaled_f(x - wp_brim_width), scaled_f(y + depth + wp_brim_width)),
    ]);
    wipe_tower_ap.translation = crate::Point::new(scaled_f(0.), scaled_f(0.));
    wipe_tower_ap.rotation = a as f64;
    wipe_tower_ap.name = "WipeTower".to_owned();
    wipe_tower_ap.is_virt_object = true;
    wipe_tower_ap.is_wipe_tower = true;
    wipe_tower_ap.priority += 1;
    unselected.push(wipe_tower_ap);
}

/// The prime tower that the arrangement keeps the parts clear of ([`crate::engine::Engine::front_end_arrange_tower`]).
pub struct ArrangeTower {
    /// How many filaments the plate prints with. One needs no tower.
    pub filaments: usize,
    pub size: crate::geometry::Vec3d,
    pub brim_width: f32,
}

/// What `arrange_on_bed` (src/cli_plate_arrange.cpp:833-901) reads of its run beside the plate and its settings.
#[derive(Clone, Default)]
pub struct BedArrangement<'a> {
    /// `--enable-timelapse`
    pub enable_timelapse: bool,
    /// The printer preset's model id (`g_preset_printer_model_id`).
    pub printer_model_id: &'a str,
    pub plate_index: usize,
    /// The plate's filament count from its last slice, 0 when it has none.
    pub sliced_filament_count: usize,
    /// `--allow-rotations`
    pub allow_rotations: bool,
    /// Whether `--rotate` may be offered alone for this run ([`cli_bed_fit::rotate_flag_eligible`]).
    pub rotate_flag_ok: bool,
    /// Inside a replay of the arrangement ([`cli_bed_fit::plate_arranges`]).
    pub replaying: bool,
    pub switches: run_steps::ArrangeSwitches,
    /// The run gave `--arrange 1`.
    pub arranged: bool,
    /// The plate is one of an assemble list.
    pub from_list: bool,
    /// The refusal of a plate without an object inside names `--allow-rotations`: OrcaSlicer's, after an arrangement
    /// without them.
    pub says_arranged_without_rotations: bool,
    /// For `--repetitions` (`landed_out`): takes how many printable items landed on the plate and whether all did, and the
    /// arrangement is applied even when some did not.
    pub landed: Option<&'a std::cell::Cell<Option<(i32, bool)>>>,
}

/// src/cli_plate_arrange.cpp:489-500 `refuse_oversized`: the refusal of an object larger than the bed, with its size
/// against the bed, the ways out, and `advice` for this case.
fn refuse_oversized(config: &DynamicPrintConfig, object: &crate::model::ModelObject, size: &crate::geometry::Vec3, advice: &str) -> ArrangeRefusal {
    let detail = format!(
        "Object '{}' is {} x {} x {} mm; the bed is {}. Scale the object down, split it across plates, or use a bigger printer.{advice}",
        object.name,
        cli_mm_text(size.x),
        cli_mm_text(size.y),
        cli_mm_text(size.z),
        cli_bed_size_text(config)
    );
    ArrangeRefusal { detail, larger_than_bed: Some(object.name.clone()) }
}

/// ModelArrange.cpp 29-41 `apply_arrange_polys`: where the arrangement put each instance.
fn apply_arrange_polys(model: &mut crate::model::Model, aps: &crate::arrange::ArrangePolygons, owners: &[(usize, usize)]) {
    for (ap, &(oi, ii)) in aps.iter().zip(owners) {
        if ap.is_arranged() {
            let t = crate::geometry::geometry::Vec2d::new(ap.translation.x as f64, ap.translation.y as f64);
            crate::engine::engine().apply_arrange_result(&mut model.objects[oi], ii, &t, ap.rotation);
        }
    }
}

/// main.cpp 4471-4783 `arrange_on_bed` for model files (Bambu arm), not called on the live path: the
/// instances' polygons, the exclusion areas, the arrangement settings, `arrangement::arrange`, the results
/// written back (`apply_arrange_result`, ModelArrange.cpp 98-107), `ensure_on_bed`, and each object's
/// centre as the `arranged` event reports it (main.cpp 3542-3547, 4764-4770). The prime tower's fixed item
/// (4547-4651; R1032, gate CLI_ARRANGE_PRIME_TOWER_ITEM, faithful); its clamped position is written back to
/// `config`. The refusal when the arrangement fails.
///
/// Gate CLI_BED_FIT_ADVICE (faithful): src/cli_plate_arrange.cpp:846-862 and 523-583. Before the arrangement only an
/// object taller than the bed is refused; a wide one gets its chance to be arranged, and the refusal names the turn that
/// fits it. `=0`: an object that fits in neither orientation is refused before the arrangement, without advice.
#[allow(dead_code)]
pub(crate) fn cli_arrange_model_files(
    model: &mut crate::model::Model,
    config: &mut DynamicPrintConfig,
    run: &BedArrangement,
) -> std::result::Result<Vec<(String, f64, f64)>, ArrangeRefusal> {
    let advice = crate::faithful_gate("CLI_BED_FIT_ADVICE");
    // R1055 (gate CLI_OBJECT_LARGER_THAN_BED_REFUSAL, faithful): main.cpp 4481-4511, each instance on its own
    // against the bed before anything is arranged. One that fits in neither orientation, or is taller than the
    // printable height, ends the plate with CLI_NO_SUITABLE_OBJECTS and the `plate_error` event
    // `ObjectLargerThanBed`. With `=0` the objects are only put on the bed, as before.
    if crate::faithful_gate("CLI_OBJECT_LARGER_THAN_BED_REFUSAL") {
        use crate::config::ConfigOptionResolver;
        // 4481-4483
        let mut bed = crate::bounding_box::BoundingBoxf::new();
        for pt in &cli_arrange_points(config, "printable_area") {
            bed.merge_point(*pt);
        }
        let bed_height = config.option("printable_height").and_then(|o| o.get_float().ok()).unwrap_or(0.0);
        let epsilon = crate::libslic3r::EPSILON;
        // 4493-4511
        for object in model.objects.iter_mut() {
            object.ensure_on_bed(false);
            for i in 0..object.instances.len() {
                let size = object.instance_bounding_box(i, false).size();
                let fits_as_is = size.x <= bed.size().x + epsilon && size.y <= bed.size().y + epsilon;
                let fits_turned = size.y <= bed.size().x + epsilon && size.x <= bed.size().y + epsilon;
                let too_wide = !advice && !fits_as_is && !fits_turned;
                let too_tall = bed_height > 0.0 && size.z > bed_height + epsilon;
                if too_wide || too_tall {
                    let what_to_do = if advice { " It is too tall for this bed. Try another way up to keep its size." } else { "" };
                    return Err(refuse_oversized(config, object, &size, what_to_do));
                }
            }
        }
    } else {
        for object in model.objects.iter_mut() {
            object.ensure_on_bed(false);
        }
    }
    let mut selected = crate::arrange::ArrangePolygons::new();
    let mut unprintable = crate::arrange::ArrangePolygons::new();
    let mut owners: Vec<(usize, usize)> = Vec::new();
    let mut unprintable_owners: Vec<(usize, usize)> = Vec::new();
    for (oi, object) in model.objects.iter().enumerate() {
        for (ii, instance) in object.instances.iter().enumerate() {
            let mut ap = cli_instance_arrange_poly(object, instance, config);
            if instance.printable {
                ap.itemid = selected.len() as i32;
                selected.push(ap);
                owners.push((oi, ii));
            } else {
                ap.itemid = unprintable.len() as i32;
                unprintable.push(ap);
                unprintable_owners.push((oi, ii));
            }
        }
    }
    let mut unselected = crate::arrange::ArrangePolygons::new();
    // main.cpp 4547-4651
    if crate::faithful_gate("CLI_ARRANGE_PRIME_TOWER_ITEM") {
        cli_arrange_add_wipe_tower_item(model, config, &mut unselected, selected.len(), run);
    }
    let config: &DynamicPrintConfig = config;
    // main.cpp 4657
    cli_arrange_add_exclude_areas(&mut unselected, config, 0, 1);
    let (mut params, beds) = cli_model_files_arrange_params(config, run.allow_rotations, &run.switches, &mut selected, &mut unselected);
    // main.cpp 4710
    cli_arrange_add_exclude_areas(&mut params.excluded_regions, config, crate::scale(1.0), 1);
    // main.cpp 4713-4714
    crate::arrange::arrange(&mut selected, &unselected, &beds, &params);
    crate::arrange::arrange(&mut unprintable, &crate::arrange::ArrangePolygons::new(), &beds, &params);
    if let Some(landed) = run.landed {
        // src/cli_plate_arrange.cpp:652-662
        let count = selected.iter().filter(|ap| ap.bed_idx == 0).count();
        landed.set(Some((count as i32, count == selected.len())));
        apply_arrange_polys(model, &selected, &owners);
        apply_arrange_polys(model, &unprintable, &unprintable_owners);
        model.objects.iter_mut().for_each(|object| object.ensure_on_bed(false));
        return Ok(Vec::new());
    }
    // main.cpp 4731-4759: every selected item must land on this plate; the ones that did not are named, and of
    // those the ones whose box does not fit the bed as it stands (4738-4741).
    let mut off_bed = String::new();
    let mut only_turned = String::new();
    let mut turn_advice = String::new();
    let mut plate_arranges_turned: Option<bool> = None;
    let mut bed = crate::bounding_box::BoundingBoxf::new();
    for pt in &cli_arrange_points(config, "printable_area") {
        bed.merge_point(*pt);
    }
    for (k, ap) in selected.iter().enumerate() {
        if ap.bed_idx == 0 {
            continue;
        }
        off_bed += if off_bed.is_empty() { "'" } else { ", '" };
        off_bed += &ap.name;
        off_bed += "'";
        let (oi, ii) = owners[k];
        let object = &model.objects[oi];
        let size = object.instance_bounding_box(ii, false).size();
        if advice {
            if let Some(turn) = cli_bed_fit::oversized_fitting_z_rotation(object, ii, config) {
                let turned_fits = |turned: &mut crate::model::Model| cli_bed_fit::plate_arranges(turned, config, run, false);
                // One replay for the whole plate.
                let arrange_fits =
                    || *plate_arranges_turned.get_or_insert_with(|| cli_bed_fit::plate_arranges(&mut model.clone(), config, run, true));
                let turn_text = cli_bed_fit::full_size_turn_advice(turn, object, ii, run, turned_fits, arrange_fits);
                if !turn_text.is_empty() {
                    turn_advice += &format!(" {}:{turn_text}", object.name);
                }
                continue;
            }
            let (width, depth) = (bed.size().x + crate::libslic3r::EPSILON, bed.size().y + crate::libslic3r::EPSILON);
            let fits_as_is = size.x <= width && size.y <= depth;
            let fits_turned = size.y <= width && size.x <= depth;
            if !fits_as_is && !fits_turned {
                return Err(refuse_oversized(config, object, &size, " Try another way up to keep its size."));
            }
            continue;
        }
        if !(size.x <= bed.size().x + crate::libslic3r::EPSILON && size.y <= bed.size().y + crate::libslic3r::EPSILON) {
            only_turned += if only_turned.is_empty() { "'" } else { ", '" };
            only_turned += &object.name;
            only_turned += "'";
        }
    }
    if !off_bed.is_empty() {
        // 4744-4756
        let mut detail = format!(
            "These objects do not fit on the {} bed together: {}. Move some objects to another plate in the file, or use a printer with a bigger bed.",
            cli_bed_size_text(config),
            off_bed
        );
        if !only_turned.is_empty() {
            detail += &format!(
                " {} fit{} the bed only turned 90 degrees, which this arrange does not do; turn it in the file.",
                only_turned,
                if only_turned.contains(',') { "" } else { "s" }
            );
        }
        detail += &turn_advice;
        let misfit = cli_plate_arrange::prime_tower_misfit(model, config, run.plate_index, run.enable_timelapse);
        if !misfit.sentence.is_empty() {
            detail = misfit.sentence;
        }
        return Err(ArrangeRefusal { detail, larger_than_bed: None });
    }
    apply_arrange_polys(model, &selected, &owners);
    apply_arrange_polys(model, &unprintable, &unprintable_owners);
    for object in model.objects.iter_mut() {
        object.ensure_on_bed(false);
    }
    Ok(
        model
            .objects
            .iter()
            .map(|object| {
                let mut bb = crate::bounding_box::BoundingBoxf3::default();
                for i in 0..object.instances.len() {
                    bb.merge_bb(&object.instance_bounding_box(i, false));
                }
                let c = bb.center();
                (object.name.clone(), c.x, c.y)
            })
            .collect(),
    )
}

#[cfg(test)]
mod cli_model_files_arrange_params_tests {
    use super::*;

    fn settings(print_sequence: &str, structure: &str) -> serde_json::Value {
        serde_json::json!({
            "print_sequence": print_sequence,
            "printer_structure": structure,
            "extruder_clearance_height_to_rod": "36",
            "extruder_clearance_height_to_lid": "90",
            "extruder_clearance_max_radius": "68",
            "printable_height": "250",
            "printable_area": ["0x0", "256x0", "256x256", "0x256"],
        })
    }

    /// main.cpp 4659-4710: the arrangement settings the front end takes from the printer.
    #[test]
    fn parameters_follow_main_cpp() {
        let config = crate::g_code::full_print_config_from_settings(&settings("by layer", "corexy"));
        let (mut selected, mut unselected) = (crate::arrange::ArrangePolygons::new(), crate::arrange::ArrangePolygons::new());
        let (params, beds) = cli_model_files_arrange_params(&config, false, &Default::default(), &mut selected, &mut unselected);
        assert!(!params.is_seq_print);
        assert!(!params.allow_rotations);
        assert!(params.allow_multi_materials_on_same_plate);
        assert!(!params.avoid_extrusion_cali_region);
        assert_eq!(params.clearance_height_to_rod, 36.0);
        assert_eq!(params.clearance_height_to_lid, 90.0);
        assert_eq!(params.cleareance_radius, 68.0);
        assert_eq!(params.printable_height, 250.0);
        assert_eq!(params.min_obj_distance, 0);
        assert!(!params.align_to_y_axis);
        // the printable area, scaled, shrunk the same on every side by get_shrink_bedpts
        let bb = crate::geometry::BoundingBox::from_points(&beds);
        assert_eq!(beds.len(), 4);
        assert!(bb.min.x > 0 && bb.min.x == bb.min.y);
        // (a unit of rounding apart on the far side)
        assert!((crate::scale(256.0) - bb.max.x - bb.min.x).abs() <= 1);
        assert!((crate::scale(256.0) - bb.max.y - bb.min.y).abs() <= 1);

        let config = crate::g_code::full_print_config_from_settings(&settings("by object", "i3"));
        let (params, _) = cli_model_files_arrange_params(&config, false, &Default::default(), &mut selected, &mut unselected);
        assert!(params.is_seq_print);
        assert!(params.align_to_y_axis);
    }
}

#[cfg(test)]
mod cli_arrange_model_files_tests {
    use super::*;

    fn calib_settings() -> serde_json::Value {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let file = std::fs::File::open(root.join("tests/fixtures/calib_base.3mf")).unwrap();
        let mut zip = zip::ZipArchive::new(file).unwrap();
        let mut text = String::new();
        std::io::Read::read_to_string(&mut zip.by_name("Metadata/project_settings.config").unwrap(), &mut text).unwrap();
        serde_json::from_str(&text).unwrap()
    }

    /// Model files loaded as the command line loads them (cli_model_load.cpp desktop_place_on_bed,
    /// Plater.cpp 9151-9166, 9550-9560): centred on their origin and set on the bed, then centred again with
    /// one instance.
    fn load_cubes(count: usize) -> crate::model::Model {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let stl = root.join("tests/rust-engine/fixtures/Cube_25.6.stl");
        let mut model = crate::model::Model::new();
        for name in ["a.stl", "b.stl", "c.stl", "d.stl", "e.stl", "f.stl", "g.stl", "h.stl"].into_iter().take(count) {
            // stl.rs DEFAULT_CUSTOM_HEADER_LENGTH = LABEL_SIZE = 80
            assert!(crate::stl::load_stl(&stl, &mut model, Some(name), None, 80));
        }
        cli_model_files_place_on_bed(&mut model);
        model
    }

    /// The `arranged` events of the one-worker slicer_cli for `--config <calib settings> --slice 1
    /// -o out.gcode a.stl b.stl [c.stl]` with copies of Cube_25.6.stl (main.cpp 4764-4776), as the event prints
    /// the centres.
    #[test]
    fn cubes_as_slicer_cli_places_them() {
        let config = crate::g_code::full_print_config_from_settings(&calib_settings());
        let cases: [(usize, &[(&str, f64, f64)]); 5] = [
            (2, &[("a.stl", 128.0, 141.79999), ("b.stl", 127.99999000000003, 114.20001)]),
            (3, &[("a.stl", 141.79999, 141.79999), ("b.stl", 141.79999, 114.20001), ("c.stl", 114.20001, 127.99999000000003)]),
            (4, &[("a.stl", 141.79999, 141.79999), ("b.stl", 141.79999, 114.20001), ("c.stl", 114.20001, 141.79999), ("d.stl", 114.20001, 114.20001)]),
            (6, &[("a.stl", 141.79999, 155.59998000000002), ("b.stl", 141.79999, 128.0), ("c.stl", 114.20001, 155.59998000000002),
                  ("d.stl", 114.20001, 128.0), ("e.stl", 141.79999, 100.40002000000001), ("f.stl", 114.20001, 100.40002000000001)]),
            (8, &[("a.stl", 155.59998000000002, 155.59998000000002), ("b.stl", 155.59998000000002, 128.0), ("c.stl", 128.0, 155.59998000000002),
                  ("d.stl", 128.0, 128.0), ("e.stl", 155.59998000000002, 100.40002000000001), ("f.stl", 128.0, 100.40002000000001),
                  ("g.stl", 100.40002000000001, 155.59998000000002), ("h.stl", 100.40002000000001, 127.99999000000003)]),
        ];
        for (count, expected) in cases {
            let mut model = load_cubes(count);
            let placed = cli_arrange_model_files(&mut model, &mut config.clone(), &BedArrangement::default()).expect("arranged");
            let expected: Vec<(String, f64, f64)> = expected.iter().map(|&(n, x, y)| (n.to_owned(), x, y)).collect();
            assert_eq!(placed, expected, "{count} cubes");
        }
    }

    /// R1032: the prime tower's fixed item (main.cpp 4547-4651) moves the placements. The `arranged` events
    /// of the one-worker slicer_cli for `--config <calib settings with timelapse_type 1> --enable-timelapse
    /// --slice 1 a.stl ...` (smooth timelapse: a tower on a one-filament plate); without the switch the same
    /// cubes land as in `cubes_as_slicer_cli_places_them`.
    #[test]
    fn cubes_around_the_prime_tower_as_slicer_cli_places_them() {
        let mut settings = calib_settings();
        settings["timelapse_type"] = serde_json::Value::String("1".to_owned());
        let config = crate::g_code::full_print_config_from_settings(&settings);
        let cases: [(usize, &[(&str, f64, f64)]); 2] = [
            (4, &[("a.stl", 141.79999, 141.79999), ("b.stl", 141.79999, 114.20001), ("c.stl", 114.20001, 141.79999), ("d.stl", 114.20001, 114.2)]),
            (8, &[("a.stl", 155.59998000000002, 169.39997000000002), ("b.stl", 155.59998000000002, 141.79999), ("c.stl", 128.0, 169.39997000000002),
                  ("d.stl", 128.0, 141.79999), ("e.stl", 155.59998000000002, 114.20001), ("f.stl", 128.0, 114.20001),
                  ("g.stl", 100.40002000000001, 114.20001), ("h.stl", 128.0, 86.60003)]),
        ];
        for (count, expected) in cases {
            let mut model = load_cubes(count);
            let mut run_config = config.clone();
            let placed = cli_arrange_model_files(&mut model, &mut run_config, &BedArrangement { enable_timelapse: true, ..Default::default() }).expect("arranged");
            let expected: Vec<(String, f64, f64)> = expected.iter().map(|&(n, x, y)| (n.to_owned(), x, y)).collect();
            assert_eq!(placed, expected, "{count} cubes around the tower");
        }
    }
}

#[cfg(test)]
mod set_deserialize_all_keys_tests {
    use super::*;

    fn data_dir() -> std::path::PathBuf {
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/set_deserialize_all_keys")
    }

    /// The settings file's values as the live loader hands them to the structs (load_bambustudio_settings).
    fn loader_values() -> Vec<(String, String)> {
        let json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(data_dir().join("settings.json")).unwrap()).unwrap();
        let mut out = Vec::new();
        for (key, value) in json.as_object().unwrap() {
            let v = match value {
                serde_json::Value::String(s) => s.clone(),
                serde_json::Value::Array(a) => match a.first() {
                    Some(serde_json::Value::String(s)) => s.clone(),
                    _ => continue,
                },
                _ => continue,
            };
            out.push((key.clone(), v));
        }
        out
    }

    /// The keys whose value `set_deserialize` leaves out of a struct while that struct's `apply_key_value` takes
    /// it: (key, "print" | "object").
    pub(super) fn dropped_keys() -> Vec<(String, &'static str)> {
        let (p0, o0, r0) = config_structs_at_def_defaults();
        let _ = r0;
        let mut out = Vec::new();
        for (key, value) in loader_values() {
            let (mut p, mut p2) = (p0.clone(), p0.clone());
            p.set_deserialize(&key, &value);
            p2.apply_key_value(&key, &value);
            if format!("{p:?}") == format!("{p0:?}") && format!("{p2:?}") != format!("{p0:?}") {
                out.push((key.clone(), "print"));
            }
            let (mut o, mut o2) = (o0.clone(), o0.clone());
            o.set_deserialize(&key, &value);
            o2.apply_key_value(&key, &value);
            if format!("{o:?}") == format!("{o0:?}") && format!("{o2:?}") != format!("{o0:?}") {
                out.push((key.clone(), "object"));
            }
        }
        out
    }

    /// R1041 REGION_SET_DESERIALIZE_ALL_KEYS: the region options PrintRegionConfig::set_deserialize had no arm for and
    /// the struct holds (the fuzzy skin's noise) reach it from the live loader with the pin's values (vectors.txt);
    /// fails with REGION_SET_DESERIALIZE_ALL_KEYS=0. The other dropped region keys either reach the print or object
    /// struct (the port's flattened fields) or have no field in any struct (`dropped_region_keys`).
    #[test]
    fn dropped_region_keys_reach_the_struct_as_the_pin_loads_them() {
        use crate::region_config::{FuzzySkinDisplacementMode, NoiseType};
        let json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(data_dir().join("settings.json")).unwrap()).unwrap();
        let (_p, _o, r) = load_bambustudio_settings(&json).unwrap();
        let pin = pin_values();
        assert_eq!(r.fuzzy_skin_first_layer, pin["fuzzy_skin_first_layer"] == "1");
        assert_eq!(r.fuzzy_skin_octaves, pin["fuzzy_skin_octaves"].parse::<i32>().unwrap());
        assert_eq!(r.fuzzy_skin_persistence, pin["fuzzy_skin_persistence"].parse::<f64>().unwrap());
        assert_eq!(r.fuzzy_skin_scale, pin["fuzzy_skin_scale"].parse::<f64>().unwrap());
        let noise = match pin["fuzzy_skin_noise_type"].as_str() {
            "classic" => NoiseType::Classic,
            "perlin" => NoiseType::Perlin,
            "billow" => NoiseType::Billow,
            "ridgedmulti" => NoiseType::RidgedMulti,
            "voronoi" => NoiseType::Voronoi,
            other => panic!("{other}"),
        };
        assert_eq!(r.fuzzy_skin_noise_type, noise);
        let mode = match pin["fuzzy_skin_mode"].as_str() {
            "displacement" => FuzzySkinDisplacementMode::Displacement,
            "extrusion" => FuzzySkinDisplacementMode::Extrusion,
            "combined" => FuzzySkinDisplacementMode::Combined,
            other => panic!("{other}"),
        };
        assert_eq!(r.fuzzy_skin_displacement_mode, mode);
        // Every dropped region key the struct holds is one of these six.
        let left: Vec<String> = dropped_region_keys().into_iter().filter(|(_, _, field)| field.is_some()).map(|(k, _, _)| k).collect();
        assert!(left.is_empty(), "{left:?}");
    }

    /// R1041: the region keys of the pin's PrintRegionConfig (vectors.txt) that `PrintRegionConfig::set_deserialize`
    /// and `region_set_deserialize_dropped` leave out of the struct, with the struct's field of that name when it has
    /// one.
    pub(super) fn dropped_region_keys() -> Vec<(String, String, Option<serde_json::Value>)> {
        let (_p0, _o0, r0) = config_structs_at_def_defaults();
        let r0j = serde_json::to_value(&r0).unwrap();
        let pin = pin_values();
        let values: std::collections::BTreeMap<String, String> = loader_values().into_iter().collect();
        let mut out = Vec::new();
        for line in std::fs::read_to_string(data_dir().join("vectors.txt")).unwrap().lines() {
            let mut it = line.splitn(3, '\t');
            let (key, which) = (it.next().unwrap(), it.next().unwrap());
            if which != "region" {
                continue;
            }
            let Some(value) = values.get(key) else { continue };
            let mut r = r0.clone();
            r.set_deserialize(key, value);
            region_set_deserialize_dropped(&mut r, key, value);
            if format!("{r:?}") == format!("{r0:?}") {
                out.push((key.to_owned(), pin.get(key).cloned().unwrap_or_default(), r0j.get(key).cloned()));
            }
        }
        out
    }

    #[test]
    #[ignore]
    fn print_dropped_region_keys() {
        let (p0, o0, _) = config_structs_at_def_defaults();
        let values: std::collections::BTreeMap<String, String> = loader_values().into_iter().collect();
        for (key, pin, field) in dropped_region_keys() {
            let (mut p, mut o) = (p0.clone(), o0.clone());
            p.set_deserialize(&key, &values[&key]);
            o.set_deserialize(&key, &values[&key]);
            let elsewhere = format!("{p:?}") != format!("{p0:?}") || format!("{o:?}") != format!("{o0:?}");
            println!("REGION {key} pin={pin} field={field:?} elsewhere={elsewhere}");
        }
    }

    /// The keys the structs' set_deserialize drops (run with SET_DESERIALIZE_ALL_KEYS=0 to list the ones the gate
    /// routes: the lists in print_config.rs).
    #[test]
    #[ignore]
    fn print_dropped_keys() {
        for (key, which) in dropped_keys() {
            println!("DROPPED {which} {key}");
        }
    }

    /// The pin's value of every option after load_from_json + PrintConfig / PrintObjectConfig / PrintRegionConfig
    /// ::apply (vectors.txt, gen.cpp beside it): key -> serialized value.
    fn pin_values() -> std::collections::BTreeMap<String, String> {
        let mut out = std::collections::BTreeMap::new();
        for line in std::fs::read_to_string(data_dir().join("vectors.txt")).unwrap().lines() {
            let mut it = line.splitn(3, '\t');
            let (key, _which, value) = (it.next().unwrap(), it.next().unwrap(), it.next().unwrap_or(""));
            out.insert(key.to_owned(), value.to_owned());
        }
        out
    }

    fn norm(s: &str) -> String {
        s.chars().filter(|c| c.is_ascii_alphanumeric()).collect::<String>().to_ascii_lowercase()
    }

    /// Whether the struct field (serde's JSON of it) holds the pin's serialized value.
    fn same(port: &serde_json::Value, pin: &str) -> bool {
        let first = pin.split(',').next().unwrap_or("");
        match port {
            serde_json::Value::Bool(b) => first == if *b { "1" } else { "0" },
            serde_json::Value::Number(n) => {
                let want = first.trim_end_matches('%').parse::<f64>();
                matches!((n.as_f64(), want), (Some(a), Ok(b)) if a == b)
            }
            serde_json::Value::String(s) => s == pin || s == first || norm(s) == norm(first),
            serde_json::Value::Array(a) => {
                let items: Vec<&str> = pin.split(',').collect();
                a.len() == items.len() && a.iter().zip(items).all(|(v, p)| same(v, p))
            }
            serde_json::Value::Null => first.is_empty() || first == "nil",
            serde_json::Value::Object(_) => false,
        }
    }

    /// An enum field whose variant is named otherwise than the pin's key text: the file's text and the pin's
    /// serialized text name the same value in the def table's enum_keys_map (checked against the pin's in
    /// print_config_defaults_native_parity), and the field holds what the struct's parser gives for the pin's text.
    fn same_enum(which: &str, key: &str, field: &serde_json::Value, pin: &str) -> bool {
        let Some(map) = crate::print_config::config_def::print_config_def().get(key).and_then(|d| d.enum_keys_map) else { return false };
        let file = loader_values().into_iter().find(|(k, _)| k == key).map(|(_, v)| v).unwrap_or_default();
        if map.get(pin).is_none() || map.get(pin) != map.get(file.as_str()) {
            return false;
        }
        let (p0, o0, _) = config_structs_at_def_defaults();
        let parsed = if which == "print" {
            let mut q = p0;
            q.apply_key_value(key, pin);
            serde_json::to_value(&q).unwrap().get(key).cloned()
        } else {
            let mut q = o0;
            q.apply_key_value(key, pin);
            serde_json::to_value(&q).unwrap().get(key).cloned()
        };
        parsed.as_ref() == Some(field)
    }

    /// R1040 SET_DESERIALIZE_ALL_KEYS: a settings file with a non-default value for every option of the pin's
    /// print, object and region configs (settings.json), loaded by the live loader (load_bambustudio_settings):
    /// every key the structs' set_deserialize used to drop now reaches the struct, and each such field whose name
    /// is the key holds what the pin's load_from_json (Config.cpp 885-1243) + StaticPrintConfig::apply leave in it
    /// (vectors.txt from gen.cpp, linked against the pinned libslic3r). Fails with SET_DESERIALIZE_ALL_KEYS=0.
    #[test]
    fn dropped_keys_reach_the_structs_as_the_pin_loads_them() {
        let json: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(data_dir().join("settings.json")).unwrap()).unwrap();
        let (p, o, _r) = load_bambustudio_settings(&json).unwrap();
        let (p0, o0, _r0) = config_structs_at_def_defaults();
        let pin = pin_values();
        let (pj, oj) = (serde_json::to_value(&p).unwrap(), serde_json::to_value(&o).unwrap());
        let (pj0, oj0) = (serde_json::to_value(&p0).unwrap(), serde_json::to_value(&o0).unwrap());
        let lists = [
            (crate::print_config::SET_DESERIALIZE_ALL_KEYS_PRINT, &pj, &pj0, "print"),
            (crate::print_config::SET_DESERIALIZE_ALL_KEYS_OBJECT, &oj, &oj0, "object"),
        ];
        let (mut compared, mut differ, mut unnamed) = (0, Vec::new(), Vec::new());
        for (keys, got, base, which) in lists {
            for &key in keys {
                let want = pin.get(key).unwrap_or_else(|| panic!("{key} not in vectors.txt"));
                match (got.get(key), base.get(key)) {
                    (Some(field), Some(field0)) => {
                        compared += 1;
                        if field == field0 {
                            // The parser writes another field of that name's meaning (a mirror); the struct's
                            // change is checked below.
                            unnamed.push(format!("{which}.{key}"));
                        } else if !same(field, want) && !same_enum(which, key, field, want) {
                            differ.push(format!("{which}.{key}: port {field}, pin {want}"));
                        }
                    }
                    _ => unnamed.push(format!("{which}.{key}")),
                }
            }
        }
        eprintln!("compared {compared}; fields named otherwise or mirrored (checked by the change of the struct only): {}", unnamed.join(" "));
        assert!(differ.is_empty(), "{} fields differ from the pin: {}", differ.len(), differ.join(" | "));
        // A field named otherwise still has to change.
        for (keys, which) in [(crate::print_config::SET_DESERIALIZE_ALL_KEYS_PRINT, "print"), (crate::print_config::SET_DESERIALIZE_ALL_KEYS_OBJECT, "object")] {
            for &key in keys {
                let value = loader_values().into_iter().find(|(k, _)| k == key).map(|(_, v)| v).unwrap();
                let changed = if which == "print" {
                    let mut q = p0.clone();
                    q.set_deserialize(key, &value);
                    format!("{q:?}") != format!("{p0:?}")
                } else {
                    let mut q = o0.clone();
                    q.set_deserialize(key, &value);
                    format!("{q:?}") != format!("{o0:?}")
                };
                assert!(changed, "{which}.{key} does not reach the struct");
            }
        }
    }
}

#[cfg(test)]
mod threemf_build_items_tests {
    use super::*;

    /// R1041 (#55 step 2): each build item of slicer_cli's own two-object projects parsed on its own
    /// ([`load_3mf_build_items`]) is the ModelObject the pin's load makes of it (tests/data/threemf_build_items:
    /// gen.cpp's Model::read_from_file, one object per item): the vertex and facet counts and the bounding box of the
    /// first instance's model parts in the world frame, bit for bit.
    #[test]
    fn build_items_are_the_pins_objects() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/threemf_build_items");
        let vectors = std::fs::read_to_string(dir.join("vectors.txt")).unwrap();
        let mut lines = vectors.lines().peekable();
        let mut files = 0;
        while let Some(line) = lines.next() {
            let mut f = line.split(' ');
            assert_eq!(f.next(), Some("file"));
            let name = f.next().unwrap();
            let count: usize = f.next().unwrap().parse().unwrap();
            let items = load_3mf_build_items(&dir.join(name)).unwrap();
            assert_eq!(items.len(), count, "{name}: build items");
            for (k, item) in items.iter().enumerate() {
                let want: Vec<&str> = lines.next().unwrap().split(' ').collect();
                assert_eq!(want[0], "obj");
                let parse_hex = |s: &str| -> f32 { hexf32(s) };
                let mut mn = [f32::INFINITY; 3];
                let mut mx = [f32::NEG_INFINITY; 3];
                for v in item.mesh.vertices() {
                    for (i, c) in [v.x as f32, v.y as f32, v.z as f32].into_iter().enumerate() {
                        mn[i] = mn[i].min(c);
                        mx[i] = mx[i].max(c);
                    }
                }
                let got = (item.mesh.vertex_count(), item.mesh.triangle_count());
                let want_counts: (usize, usize) = (want[2].parse().unwrap(), want[3].parse().unwrap());
                assert_eq!(got, want_counts, "{name} item {k}: vertices, facets");
                let want_box: Vec<f32> = want[4..10].iter().map(|s| parse_hex(s)).collect();
                // The bottom: the pin's `instance * volume` Transform3d product leaves the cubes' lowest vertices at
                // 9.265136e-9 where the Tier-1 parser's composed transform gives 0 (the live path sets the object on
                // the bed afterwards); every other coordinate is the pin's bit for bit.
                assert!((mn[2] - want_box[2]).abs() < 1e-7, "{name} item {k}: bottom {} against {}", mn[2], want_box[2]);
                assert_eq!([mn[0], mn[1], mx[0], mx[1], mx[2]].to_vec(), [want_box[0], want_box[1], want_box[3], want_box[4], want_box[5]].to_vec(),
                    "{name} item {k}: bounding box");
            }
            files += 1;
        }
        assert_eq!(files, 2);
    }

    /// `%a` of a float as printf writes it (`0x1.ccccccp+6`, `0x0p+0`).
    fn hexf32(s: &str) -> f32 {
        let (neg, s) = s.strip_prefix('-').map_or((false, s), |r| (true, r));
        let s = s.strip_prefix("0x").unwrap();
        let (mant, exp) = s.split_once('p').unwrap();
        let exp: i32 = exp.parse().unwrap();
        let (int, frac) = mant.split_once('.').unwrap_or((mant, ""));
        let mut v = u64::from_str_radix(int, 16).unwrap() as f64;
        let mut scale = 1.0 / 16.0;
        for c in frac.chars() {
            v += c.to_digit(16).unwrap() as f64 * scale;
            scale /= 16.0;
        }
        let v = (v * 2f64.powi(exp)) as f32;
        if neg { -v } else { v }
    }
}

#[cfg(test)]
mod cli_arrange_floats_tests {
    use super::*;

    /// R1041 CLI_ARRANGE_FLOATS_EXACT: the arrangement reads a ConfigOptionFloats' doubles as main.cpp does
    /// (`->values`), not their six-digit text: the tower position the arrangement clamped (217.69670104980469, a
    /// float widened) and a settings file's longer value come back whole. Fails with CLI_ARRANGE_FLOATS_EXACT=0.
    #[test]
    fn arrangement_reads_the_doubles() {
        use crate::config::ConfigOptionResolver;
        let mut config = DynamicPrintConfig::full_print_config();
        cli_arrange_set_floats_at(&mut config, "wipe_tower_y", 0, 217.6967f32);
        assert_eq!(cli_arrange_floats(config.option("wipe_tower_y")), vec![217.6967f32 as f64]);
        let settings = serde_json::json!({"wipe_tower_x": ["165.1234567"], "filament_prime_volume": ["30.0000001", "45"]});
        let config = crate::g_code::full_print_config_from_settings(&settings);
        assert_eq!(cli_arrange_floats(config.option("wipe_tower_x")), vec![165.1234567]);
        assert_eq!(cli_arrange_floats(config.option("filament_prime_volume")), vec![30.0000001, 45.0]);
    }

    /// cli_plate_report.cpp:536-552: a label is the number the project gives an instance, not the object's own.
    #[test]
    fn a_gcode_check_names_objects_by_the_labels_of_their_instances() {
        let mut model = crate::model::Model::default();
        for (name, label) in [("shaft", 168), ("holder", 198), ("shaft", 208)] {
            let object = model.add_object_new();
            object.name = name.to_owned();
            let instance = object.add_instance();
            instance.loaded_id = label;
            instance.use_loaded_id_for_label = true;
        }
        let names = |labels: &[i32]| post_slice_label_names(Some(&model), &labels.iter().copied().collect());
        assert_eq!(names(&[208, 198, 168]), "'shaft', 'holder'");
        assert_eq!(names(&[-1, 7]), "the prime tower, skirt or brim, object 7");
    }
}

#[cfg(test)]
mod cli_plate_scope_tests {
    use super::*;
    use crate::geometry::geometry::Vec3d;

    /// R1053 PLATE_SCOPE_ARRANGED_OFFSETS: main.cpp 7979-7994 `~PlateScope` gives an instance the arrangement
    /// moved `scene + (offset - local)`. The values are those of three model files sliced with `--slice 1` on a
    /// 256 mm bed by the one-worker slicer_cli: the first file stood at the bed centre (128, 128) and the
    /// arrangement wrote 17200039 and 4699909 scaled units; slicer_cli's result.json then has the 30 mm object's
    /// box at x 157.00039 and y 31.999089999999995, so its offset's y is one ulp below 46.99909.
    #[test]
    fn plate_scope_gives_scene_plus_the_move() {
        let sf = crate::libslic3r::scaling_factor();
        let mut model = crate::model::Model::new();
        model.add_object_new().add_instance().set_offset(&Vec3d::new(128.0, 128.0, 2.5));
        model.add_object_new().add_instance().set_offset(&Vec3d::new(98.0, 128.0, 10.0));
        let scope = cli_plate_scope_enter(&mut model, (0.0, 0.0));
        // The origin is zero: the instances stay where they are (7975-7976).
        assert_eq!(model.objects[0].instances[0].get_offset(), Vec3d::new(128.0, 128.0, 2.5));
        // The arrangement moves the first (Model.cpp 4590-4597, apply_arrange_result) and adds an object.
        model.objects[0].instances[0].set_offset(&Vec3d::new(17200039.0 * sf, 4699909.0 * sf, 2.5));
        model.add_object_new().add_instance().set_offset(&Vec3d::new(5.0, 6.0, 7.0));
        assert_eq!(model.objects[0].instances[0].get_offset().y, 46.99909);
        cli_plate_scope_leave(&mut model, (0.0, 0.0), &scope);
        let moved = model.objects[0].instances[0].get_offset();
        assert_eq!(moved.x, 172.00039);
        assert_eq!(moved.y.to_bits(), 46.99909f64.to_bits() - 1);
        assert_eq!(moved.x - 15.0, 157.00039);
        assert_eq!(moved.y - 15.0, 31.999089999999995);
        assert_eq!(moved.z, 2.5);
        // Point::new_scale truncates (Point.hpp 185): the shift is one scaled unit below the arranged one.
        assert_eq!((moved.y / sf) as i64, 4699908);
        assert_eq!((moved.x / sf) as i64, 17200039);
        // Not moved: the scene offset itself (7988-7989). Added in the scope: the origin added (7984-7985).
        assert_eq!(model.objects[1].instances[0].get_offset(), Vec3d::new(98.0, 128.0, 10.0));
        assert_eq!(model.objects[2].instances[0].get_offset(), Vec3d::new(5.0, 6.0, 7.0));
    }

    /// A plate with an origin: the instances stand on the plate inside the scope (7970-7976) and get the scene
    /// offset, or the scene offset and the move, back (7986-7989); an instance added inside gets the origin.
    #[test]
    fn plate_scope_with_an_origin() {
        let mut model = crate::model::Model::new();
        model.add_object_new().add_instance().set_offset(&Vec3d::new(400.0, 50.0, 1.0));
        model.add_object_new().add_instance().set_offset(&Vec3d::new(450.0, 60.0, 2.0));
        let origin = (307.2, 0.0);
        let scope = cli_plate_scope_enter(&mut model, origin);
        assert_eq!(model.objects[0].instances[0].get_offset(), Vec3d::new(400.0 - 307.2, 50.0, 1.0));
        let local = model.objects[1].instances[0].get_offset();
        model.objects[1].instances[0].set_offset(&Vec3d::new(46.99909, 100.0, 2.0));
        model.add_object_new().add_instance().set_offset(&Vec3d::new(10.0, 20.0, 3.0));
        cli_plate_scope_leave(&mut model, origin, &scope);
        assert_eq!(model.objects[0].instances[0].get_offset(), Vec3d::new(400.0, 50.0, 1.0));
        assert_eq!(
            model.objects[1].instances[0].get_offset(),
            Vec3d::new(450.0 + (46.99909 - local.x), 60.0 + (100.0 - 60.0), 2.0 + (2.0 - 2.0))
        );
        assert_eq!(model.objects[2].instances[0].get_offset(), Vec3d::new(10.0 + 307.2, 20.0, 3.0));
    }
}

#[cfg(test)]
mod write_changed_settings_tests {
    use super::*;
    use crate::config::{ConfigBase, ConfigOptionFloats};

    fn tower_at(x: f64) -> DynamicPrintConfig {
        let mut config = DynamicPrintConfig::new();
        let mut opt = ConfigOptionFloats::new();
        opt.values = vec![x];
        config.set_key_value("wipe_tower_x", Box::new(opt));
        config
    }

    /// The C++ hands `Print::apply` the number a step made, not its six digits.
    #[test]
    fn a_number_a_step_made_keeps_its_digits() {
        let mut settings = serde_json::json!({"wipe_tower_x": ["4"]});
        write_changed_settings(&mut settings, &tower_at(4.), &tower_at(4.199558258056640625));
        assert_eq!(settings, serde_json::json!({"wipe_tower_x": ["4.199558258056641"]}));
        write_changed_settings(&mut settings, &tower_at(4.), &tower_at(15.));
        assert_eq!(settings, serde_json::json!({"wipe_tower_x": ["15"]}));
    }
}
