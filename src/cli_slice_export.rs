//! src/cli_slice_export.cpp: the project file of `--export-3mf`, and the check that no two outputs of a run are one file.

mod run_outputs;

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use anyhow::Result;
use libslic3r::app_slice::run_exports::{ExportOutcome, LoadedRun, PlatePictures, RunExports, RunStopped, SliceDataFolders, WrittenPlate};
use libslic3r::app_slice::{classify_3mf, cli_error_sentence, emit_event, PostSliceRefusal, ThreeMfKind};
use libslic3r::config::{ConfigBase, ConfigOptionFloats, ConfigOptionInts, ConfigOptionResolver, ConfigOptionType};
use libslic3r::format::bbs_3mf::{store_bbs_3mf, PlateData, PlateDataPtrs, SaveStrategy, StoreParams};
use libslic3r::gcode::thumbnail_data::{PlateBBoxData, ThumbnailData, Vec2ds};
use libslic3r::model::Model;
use libslic3r::preset::Preset;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::CLI_INVALID_PARAMS;
use serde_json::json;

use crate::cli_command_line::SliceRequest;
use crate::cli_run_steps::check_slicedata_flags;
use crate::cli_run_steps::model_actions::ModelAction;
use crate::cli_options::CliOptions;
use crate::cli_plate_pictures::{draw_export_pictures, ExportPictures, ExportedPlates, GcodeThumbnails};
use crate::cli_load_settings::{AutoProcess, MergedForExport};
use crate::cli_plate_report::{record_plate_for_export, PlateRecord};
use crate::plate_pictures::Renderer;

/// `CLI_EXPORT_3MF_ERROR` (Utils.hpp).
const CLI_EXPORT_3MF_ERROR: i32 = -13;
/// `CLI_EXPORT_STATISTICS_ERROR` (Utils.hpp of OrcaSlicer).
const CLI_EXPORT_STATISTICS_ERROR: i32 = -25;

/// `Slic3r::resources_dir()` as the front end points it (src/cli_preset_staging.cpp `configure_engine_resources`).
pub(crate) fn resources_dir() -> PathBuf {
    let exe = std::env::current_exe().and_then(|exe| exe.canonicalize()).ok();
    exe.and_then(|exe| libslic3r::model_arrange::engine_resources_root(exe.parent()?)).unwrap_or_default()
}

/// What the command line asks the run to write beside its G-code and result.json, and what goes into it.
#[derive(Debug, Default, PartialEq, Eq)]
pub struct PartDOptions {
    /// `--export-3mf NAME`: the sliced project, written into `--outputdir`. An empty name is no name (cli_slice_run.cpp:302).
    pub export_3mf: Option<String>,
    /// `--no-plate-pictures`
    pub no_plate_pictures: bool,
    /// `--skip-useless-pick`, of the Bambu Studio engine only.
    pub skip_useless_pick: bool,
    /// `--makerlab-name`
    pub makerlab_name: Option<String>,
    /// `--makerlab-version`
    pub makerlab_version: Option<String>,
    /// `--metadata-name`
    pub metadata_names: Vec<String>,
    /// `--metadata-value`
    pub metadata_values: Vec<String>,
    /// `--info`, `--export-stl` and `--export-stls`, in the order given.
    pub model_actions: Vec<ModelAction>,
    /// `--load-slicedata`
    pub load_slicedata: Option<String>,
    /// `--export-slicedata`
    pub export_slicedata: Option<String>,
    /// `--export-statistics`, of the OrcaSlicer engine only.
    pub export_statistics: bool,
    /// `--skip-modified-gcodes`. What it leaves of a preset's own G-code goes with `--uptodate` and `--switch-process`.
    pub skip_modified_gcodes: bool,
    /// `--min-save`: the exported project without its model parts.
    pub min_save: bool,
    /// What the run reads, which no output may replace.
    pub inputs: crate::cli_result_json::RunInputs,
}

impl PartDOptions {
    pub(crate) fn of(o: &CliOptions) -> Self {
        let text = |key: &str| o.given_flag(key).then(|| o.cli.opt_string(key).clone());
        Self {
            export_3mf: Some(o.export_3mf.clone()).filter(|name| !name.is_empty()),
            no_plate_pictures: o.no_plate_pictures,
            skip_useless_pick: o.flag("skip_useless_pick", false),
            makerlab_name: text("makerlab_name"),
            makerlab_version: text("makerlab_version"),
            metadata_names: o.cli.strings("metadata_name").to_vec(),
            metadata_values: o.cli.strings("metadata_value").to_vec(),
            model_actions: (0..o.actions.len()).filter_map(|at| ModelAction::of(o, at)).collect(),
            // A list of strings whose default is one string: the value given is that string (cli_run_steps.cpp:650-661).
            load_slicedata: o.given_flag("load_slicedata").then(|| {
                let one = o.cli.option("load_slicedata").filter(|option| option.r#type() == ConfigOptionType::CoString);
                one.map_or_else(|| o.cli.strings("load_slicedata").first().cloned().unwrap_or_default(), |_| o.cli.opt_string("load_slicedata").clone())
            }),
            export_slicedata: text("export_slicedata"),
            export_statistics: o.flag("export_statistics", false),
            skip_modified_gcodes: o.flag("skip_modified_gcodes", false),
            min_save: o.flag("min_save", false),
            inputs: crate::cli_result_json::RunInputs::of(o),
        }
    }
}

/// The run as it was loaded, kept for the export after its last plate.
struct KeptRun {
    model: Model,
    plates: PlateDataPtrs,
    presets: Vec<Preset>,
    project: DynamicPrintConfig,
    origins: Vec<(f64, f64)>,
    /// Kept for the pictures the project came with.
    files: Option<Arc<tempfile::TempDir>>,
    printer_changed: bool,
    members: Vec<Option<Vec<(usize, usize)>>>,
    loaded_like_desktop: bool,
    objects_arranged: bool,
}

/// What this run writes beside its G-code and result.json.
pub(crate) struct Exports<'a> {
    request: &'a SliceRequest,
    options: &'a PartDOptions,
    /// `o.outputdir`, "." without one.
    outdir: PathBuf,
    /// The plates `--slice` slices.
    plates: Vec<i32>,
    /// The settings the command line gave: the official setting flags and what this command line's own short flags change.
    given_settings: BTreeSet<String>,
    kept: RefCell<Option<KeptRun>>,
    written: RefCell<Vec<PlateRecord>>,
    thumbnails: RefCell<GcodeThumbnails>,
    checked: Cell<bool>,
    /// The files of the actions before `--slice`, which stay taken when a calibration makes its own model.
    reserved: RefCell<Vec<run_outputs::RunOutput>>,
    /// `PlateOutcome::skipped_objects`, by plate.
    skipped: RefCell<BTreeMap<i32, Vec<i32>>>,
    printer: PrinterOfRun<'a>,
}

/// What the run knows of its printer beside the settings.
pub(crate) struct PrinterOfRun<'a> {
    /// The model id of the printer preset the run names (`CliRunContext::g_preset_printer_model_id`).
    pub preset_model_id: &'a str,
    /// What the merge of its settings files made (`SettingsMerge`).
    pub merged: &'a RefCell<MergedForExport>,
    /// `switch_trims_filaments` (cli_snapmaker.hpp:63-65)
    pub trims_filaments: bool,
}

impl<'a> Exports<'a> {
    /// The exports of `request`.
    pub(crate) fn of(request: &'a SliceRequest, plate_count: i32, given_settings: BTreeSet<String>, printer: PrinterOfRun<'a>) -> Self {
        let options = &request.part_d;
        let plates = match request.slice_plate {
            Some(0) => (1..=plate_count.max(1)).collect(),
            Some(plate) => vec![plate],
            None => Vec::new(),
        };
        let outdir = request.outputdir.clone().filter(|dir| !dir.as_os_str().is_empty()).unwrap_or_else(|| PathBuf::from("."));
        Self { request, options, outdir, plates, given_settings, kept: RefCell::default(), written: RefCell::default(), thumbnails: RefCell::default(), checked: Cell::new(false), reserved: RefCell::default(), skipped: RefCell::default(), printer }
    }

    /// Model files, or a 3MF of geometry alone (cli_slice_export.cpp:123-124).
    fn geometry_input(&self) -> bool {
        !self.request.input.extension().is_some_and(|e| e.eq_ignore_ascii_case("3mf")) || classify_3mf(&self.request.input) == ThreeMfKind::GeometryOnly
    }

    fn assembled(&self) -> bool {
        !self.request.part_c.load_assemble_list.is_empty()
    }

    /// cli_slice_export.cpp:243-269: what the run did shows on no picture the project came with. `--arrange`, a transform whose
    /// value leaves the model as it is, and the settings change nothing by themselves.
    fn changes_pictures(&self, run: &KeptRun) -> bool {
        let options = &self.request.part_c;
        let changes_model = |key: &String| match key.as_str() {
            "arrange" => false,
            "scale" => options.scale != 1.,
            "rotate" => options.rotate % 360. != 0.,
            "rotate_x" => options.rotate_x % 360. != 0.,
            "rotate_y" => options.rotate_y % 360. != 0.,
            "orient" => options.orient != 0,
            _ => true,
        };
        let simplify = &options.simplify;
        options.transforms.iter().any(changes_model)
            || !simplify.level.is_empty()
            || simplify.ratio > 0.
            || simplify.triangles > 0
            || run.objects_arranged
            || run.printer_changed
            || self.printer.merged.borrow().changes_pictures
    }

    /// cli_slice_plate.cpp:605-632: the check of every output, then the actions given before `--slice`. Without `--slice` they
    /// are the whole run.
    ///
    /// `planned`: how many plates the run made of the project's.
    fn start_actions(&self, model: &Model, settings: &DynamicPrintConfig, planned: Option<usize>) -> Result<()> {
        // Twice in a `--slice` run: `PreparedPlate::outputs_ok` (cli_slice_plate.cpp:585) for every plate the run could write,
        // and `run_slice_mode` (cli_slice_run.cpp:463) for those it slices. A calibration that makes its own model has the
        // first check at its plate, behind the second.
        let sliced = self.request.slice_plate.is_some();
        if sliced && self.makes_geometry() {
            self.check_run_outputs(model)?;
        }
        let most = self.plates.len().max(planned.unwrap_or(0)) as i32;
        let known: Vec<i32> = if self.request.slice_plate == Some(0) { (1..=most).collect() } else { self.plates.clone() };
        let (outputs, before_slice) = self.collect_run_outputs(model, &known, false);
        *self.reserved.borrow_mut() = outputs[before_slice].to_vec();
        if let Err(sentence) = self.check_outputs(&outputs, &known) {
            if sliced {
                self.check_run_outputs(model)?;
            }
            return Err(self.stopped(CLI_INVALID_PARAMS, 0, &sentence).into());
        }
        self.run_model_actions(model, settings, false).map_err(|(code, sentence)| {
            eprintln!("Error: {sentence}");
            self.stopped(code, 0, &sentence)
        })?;
        if self.actions_only() {
            return Err(RunStopped { code: 0, result: None }.into());
        }
        Ok(())
    }

    /// `gcode_thumbnail_callback` (src/cli_plate_pictures.cpp:117), but for the printer.
    fn draws_gcode_thumbnails(&self) -> bool {
        !self.options.no_plate_pictures && Renderer::current().draws_gcode_thumbnails()
    }

    /// cli_run_steps.cpp:434-480 `run_model_actions` of the actions before or after `--slice`. The error is its code and sentence.
    fn run_model_actions(&self, model: &Model, settings: &DynamicPrintConfig, after_slice: bool) -> Result<(), (i32, String)> {
        let mut actions = self.options.model_actions.iter().filter(|action| action.after_slice() == after_slice).peekable();
        if actions.peek().is_none() {
            return Ok(());
        }
        let mut model = libslic3r::object_id::with_ids_given_back(|| model.clone_with_backup_ids());
        actions.try_for_each(|action| action.run(&mut model, settings, &self.outputdir()))
    }

    /// `outdir / name` of boost::filesystem: a name that is a whole path itself stands behind the folder too.
    fn in_outdir(&self, name: &str) -> PathBuf {
        if Path::new(name).is_absolute() {
            let mut joined = self.outdir.clone().into_os_string();
            joined.push(name);
            return joined.into();
        }
        self.outdir.join(name)
    }

    /// `o.outputdir` as the command line has it.
    fn outputdir(&self) -> String {
        self.request.outputdir.as_ref().map(|dir| dir.to_string_lossy().into_owned()).unwrap_or_default()
    }

    /// cli_slice_run.cpp:356-383: a step before the slice failed and has said `sentence`; no plate is sliced.
    fn stopped(&self, code: i32, plate: i32, sentence: &str) -> RunStopped {
        let result = self.request.slice_plate.map(|_| (plate, format!("{} {sentence}", cli_error_sentence(code))));
        RunStopped { code, result }
    }

    /// calib_args.cpp:39-42 `calib_mode_generates_geometry`
    fn makes_geometry(&self) -> bool {
        let params = crate::calib_args::build_calib_params(&self.request.part_c.calib);
        params.is_ok_and(|params| params.mode == libslic3r::calib::CalibMode::PAPattern)
    }

    /// The check of the slice data flags of a run without steps, which have it behind the simplification
    /// (cli_slice_plate.cpp:197-203).
    fn check_slicedata_flags(&self, model: &Model) -> Result<()> {
        let options = self.options;
        let Some(sentence) = check_slicedata_flags(options.load_slicedata.is_some(), options.export_slicedata.is_some(), 0) else { return Ok(()) };
        eprintln!("Error: {sentence}");
        if self.request.slice_plate.is_some() {
            // The preparation of the plates failed; `run_slice_mode` checks the outputs all the same.
            self.check_run_outputs(model)?;
        }
        Err(self.stopped(CLI_INVALID_PARAMS, self.plates.first().copied().unwrap_or(1), sentence).into())
    }

    /// cli_run_steps.cpp:650-663 `slicedata_dir`: the folder of a plate below the one the flag names.
    fn slicedata_dir(given: &Option<String>, plate: i32) -> Option<String> {
        given.as_ref().filter(|dir| !dir.is_empty()).map(|dir| format!("{dir}/{plate}"))
    }

    /// cli_slice_run.cpp:313-343, and cli_slice_export.cpp:90-418 `export_sliced_3mf`. The error is the sentence behind the
    /// code's own.
    fn export_sliced_3mf(&self, name: &str, pictures: &mut Option<PlatePictures>) -> Result<(), String> {
        let path = self.in_outdir(name).to_string_lossy().into_owned();
        let Some(run) = self.kept.borrow_mut().take() else { return Err("Nothing was sliced to export.".to_owned()) };
        let outcomes = self.written.take();
        if outcomes.is_empty() {
            return Err("Nothing was sliced to export.".to_owned());
        }
        let engine = crate::engine_choice::current().name;
        let geometry_input = self.geometry_input();
        let changed = self.changes_pictures(&run);
        let KeptRun { mut model, plates: file_plates, mut presets, project: mut config, mut origins, files: _files, members, loaded_like_desktop, .. } = run;

        // The export stages the project's files in a folder of its own.
        let backup = tempfile::Builder::new().prefix("slicer_cli_export-").tempdir().map_err(|e| e.to_string())?;
        model.set_backup_path("detach");
        model.set_backup_path(&backup.path().to_string_lossy());

        // The plates (PartPlateList::store_to_3mf_structure, BambuStudio.cpp 7483-7484): the file's, or one plate for model
        // files.
        let count = members.len().max(file_plates.len()).max(1);
        let mut file_plates = file_plates.into_iter();
        let mut plates: PlateDataPtrs = (0..count).map(|_| file_plates.next().unwrap_or_default()).collect();
        for (k, plate) in plates.iter_mut().enumerate() {
            plate.plate_index = k as i32;
            plate.objects_and_instances.clear();
        }
        // Each plate's instances (PartPlate::obj_to_instance_set).
        for (oi, object) in model.objects.iter().enumerate() {
            for ii in 0..object.instances.len() {
                let on = members.iter().position(|members| members.as_ref().is_none_or(|members| members.contains(&(oi, ii))));
                if let Some(k) = on {
                    plates[k].objects_and_instances.push((oi as i32, ii as i32));
                }
            }
        }
        // `RunPlatePlan::plate` (cli_slice_state.hpp:88-94): the first plate stands for one the run does not have.
        origins.resize(count, origins.first().copied().unwrap_or_default());
        let one_plate = geometry_input && !self.assembled();
        let place_of = |plate_id: i32| if one_plate { Some(0) } else { usize::try_from(plate_id - 1).ok().filter(|&at| at < count) };
        for of in &outcomes {
            if let Some(at) = place_of(of.plate_id) {
                copy_sliced_plate_results(engine, of, &mut plates[at]);
            }
        }

        if !geometry_input && !self.assembled() && self.request.normalize_legacy_gcode {
            libslic3r::app_slice::normalize_legacy_gcode_of_project(&mut config);
        }
        // printer_model_id per plate after a printer change (BambuStudio.cpp 7524-7525).
        let merged = self.printer.merged.borrow();
        if !merged.printer_model_id.is_empty() {
            plates.iter_mut().for_each(|plate| plate.printer_model_id.clone_from(&merged.printer_model_id));
        }
        if let Some(process) = &merged.auto_process {
            presets.push(auto_process(process, &presets));
        }
        // The settings this run changed, listed as the desktop lists them when it saves (desktop_presets.hpp).
        let own = &self.request.part_b;
        let settings_files = crate::engine_cli::settings_files(self.request).iter().any(|(_, path)| path.is_some())
            || !own.merge.load_settings.is_empty()
            || !own.merge.load_filaments.is_empty();
        let presets_only = !settings_files && (loaded_like_desktop || geometry_input);
        let given = presets_only.then_some(&self.given_settings);
        let writer = libslic3r::engine::engine().project_writer();
        if let Err(unavailable) = (writer.record_changed_settings)(&path, &mut config, &presets, given) {
            emit_event(&json!({"event": "export_note", "tag": "ChangedSettingsNotListed", "path": path, "reason": unavailable,
                "message": format!("The project does not list the settings this run changed: {unavailable}")}));
        }

        // Each sliced plate's Metadata/plate_N.json; an empty box for the others (BambuStudio.cpp 7976-7988).
        let bbox_of = |at: usize| outcomes.iter().rev().find(|of| place_of(of.plate_id) == Some(at)).map(|of| of.plate_bbox.clone());
        let id_bboxes: Vec<PlateBBoxData> = (0..count).map(|at| bbox_of(at).unwrap_or_default()).collect();

        let (mut pictures_dropped, mut pictures_kept) = (false, false);
        for (k, plate) in plates.iter_mut().enumerate() {
            let files = [&plate.thumbnail_file, &plate.no_light_thumbnail_file, &plate.top_file, &plate.pick_file];
            if files.iter().all(|file| file.is_empty()) {
                continue;
            }
            // A picture that no longer shows the plate is left out: the objects are not as they were, the plates stand on another
            // printer's bed, or this file does not hold the plate's objects.
            let slice_plate = self.request.slice_plate.unwrap_or(0);
            if changed || (slice_plate > 0 && k as i32 != slice_plate - 1) {
                plate.thumbnail_file.clear();
                plate.no_light_thumbnail_file.clear();
                plate.top_file.clear();
                plate.pick_file.clear();
                pictures_dropped = true;
            } else if keeps_main_picture(plate) {
                pictures_kept = true;
            }
        }
        self.apply_model_metadata(&mut model);

        if engine == "bambu" {
            // Two keys this command line adds for itself, which the engine has no settings for.
            config.erase("bed_temperature");
            config.erase("bed_temperature_initial_layer");
        }
        for preset in &mut presets {
            preset.is_project_embedded = true;
        }
        let mut store = StoreParams::new();
        store.path.clone_from(&path);
        store.model = Some(model);
        store.plate_data_list = plates;
        store.project_presets = presets;
        store.config = Some(config);
        store.id_bboxes = id_bboxes;
        store.strategy = SaveStrategy::Silence | SaveStrategy::WithGcode | SaveStrategy::SplitModel | SaveStrategy::UseLoadedId | SaveStrategy::ShareMesh;
        if self.options.min_save {
            // The project without its model parts (BambuStudio.cpp 8493-8494).
            store.strategy = store.strategy | SaveStrategy::SkipModel;
        }
        store.export_plate_idx = self.request.slice_plate.unwrap_or(0) - 1;
        let drawn = if self.options.no_plate_pictures { ExportPictures::default() } else { self.draw_pictures(&mut store, &origins, &outcomes, place_of) };
        let without = store.plate_data_list.iter().filter(|plate| !keeps_main_picture(plate));
        let plates_without_pictures: Vec<i32> = without.map(|plate| plate.plate_index + 1).collect();
        let stored = store_bbs_3mf(&mut store);
        if let Some(model) = store.model.as_mut() {
            model.set_backup_path("detach");
        }
        if !stored.map_err(|e| e.0)? {
            return Err(format!("Writing {path} failed."));
        }
        *pictures = Some(PlatePictures { plates_without_pictures: plates_without_pictures.clone(), plates_with_drawn_pictures: drawn.drawn.clone() });
        emit_event(&json!({"event": "exported_3mf", "tag": "SlicedProjectWritten", "path": path, "message": format!("Wrote the sliced project {path}")}));
        say_drawn_pictures(&path, &drawn, &plates_without_pictures);
        self.say_pictures(&path, pictures_dropped, pictures_kept, &drawn, &plates_without_pictures);
        Ok(())
    }

    /// cli_slice_export.cpp:322-347: the pictures a plate this run sliced still lacks. Its objects are the printable instances
    /// listed on it (`PartPlate::printable_instance_size`, BambuStudio.cpp 8052-8056).
    fn draw_pictures(&self, store: &mut StoreParams, origins: &[(f64, f64)], outcomes: &[PlateRecord], place_of: impl Fn(i32) -> Option<usize>) -> ExportPictures {
        let count = store.plate_data_list.len();
        let mut sliced = vec![false; count];
        for at in outcomes.iter().filter_map(|of| place_of(of.plate_id)) {
            sliced[at] = true;
        }
        let printable = |&&(object, instance): &&(i32, i32)| {
            let object = store.model.as_ref().and_then(|model| model.objects.get(usize::try_from(object).ok()?));
            object.zip(usize::try_from(instance).ok()).and_then(|(object, instance)| object.instances.get(instance)).is_some_and(|instance| instance.printable)
        };
        let object_counts: Vec<usize> = store.plate_data_list.iter().map(|plate| plate.objects_and_instances.iter().filter(printable).count()).collect();
        let of = ExportedPlates { origins, sliced: &sliced, object_counts: &object_counts, skip_useless_pick: self.options.skip_useless_pick };
        draw_export_pictures(store, &of)
    }

    /// cli_slice_export.cpp:380-418: which pictures the project kept, and why a plate has none.
    fn say_pictures(&self, path: &str, dropped: bool, kept: bool, drawn: &ExportPictures, without: &[i32]) {
        let why_none = match () {
            () if without.is_empty() => "",
            () if self.options.no_plate_pictures => ": --no-plate-pictures turned the drawing off",
            () if !drawn.not_drawn.is_empty() => ": OpenGL could not start (see PlatePicturesNotDrawn)",
            () => ": a picture is drawn only for a plate this run slices",
        };
        let add_own = if without.is_empty() {
            ""
        } else {
            ". To add one, put a PNG at Metadata/plate_N.png in the 3MF and add <metadata key=\"thumbnail_file\" \
             value=\"Metadata/plate_N.png\"/> to that plate in Metadata/model_settings.config"
        };
        let none_list = match without {
            [] => String::new(),
            [one] => format!("plate {one} has none"),
            many => format!("plates {} have none", numbers(many)),
        };
        if kept {
            let of_unchanged = if dropped { " for the plates this run did not change" } else { "" };
            let list = if none_list.is_empty() { String::new() } else { format!("; {none_list}{why_none}{add_own}") };
            emit_event(&json!({"event": "export_note", "tag": "PlatePicturesKept", "path": path, "pictures_dropped": dropped,
                "plates_without_pictures": without, "message": format!("The project keeps the plate pictures it came with{of_unchanged}{list}")}));
        } else if !without.is_empty() {
            let start = if dropped { format!("The pictures the project came with no longer show its plates, and {none_list}") } else { format!("The project's {none_list}") };
            emit_event(&json!({"event": "export_note", "tag": "NoPlatePictures", "path": path, "pictures_dropped": dropped,
                "plates_without_pictures": without, "message": format!("{start}{why_none}{add_own}")}));
        }
    }

    /// cli_run_steps.cpp:685-698 `apply_model_metadata`: `--makerlab-*` and `--metadata-*` (BambuStudio.cpp 8137-8154).
    fn apply_model_metadata(&self, model: &mut Model) {
        if let Some(name) = self.options.makerlab_name.as_ref().filter(|name| !name.is_empty()) {
            model.mk_name.clone_from(name);
            model.mk_version = self.options.makerlab_version.clone().unwrap_or_default();
        }
        if !self.options.metadata_names.is_empty() {
            model.md_name.clone_from(&self.options.metadata_names);
            model.md_value.clone_from(&self.options.metadata_values);
        }
    }
}

/// cli_slice_export.cpp:365-379: the pictures drawn, or why none could be.
fn say_drawn_pictures(path: &str, pictures: &ExportPictures, without: &[i32]) {
    if !pictures.not_drawn.is_empty() {
        emit_event(&json!({"event": "export_note", "tag": "PlatePicturesNotDrawn", "path": path, "reason": pictures.not_drawn,
            "plates_without_pictures": without, "message": format!("The project's plate pictures could not be drawn: {}", pictures.not_drawn)}));
    }
    let of_plates = match pictures.drawn[..] {
        [] => return,
        [_] => " of plate ",
        _ => "s of plates ",
    };
    emit_event(&json!({"event": "export_note", "tag": "PlatePicturesDrawn", "path": path, "plates": pictures.drawn, "renderer": pictures.renderer,
        "seconds": pictures.seconds, "plates_without_pictures": without,
        "message": format!("Drew the picture{of_plates}{}, as the official command line draws them", numbers(&pictures.drawn))}));
}

/// "1, 2 and 3"
fn numbers(plates: &[i32]) -> String {
    let mut text = String::new();
    for (i, plate) in plates.iter().enumerate() {
        text.push_str(if i == 0 { "" } else if i + 1 == plates.len() { " and " } else { ", " });
        text.push_str(&plate.to_string());
    }
    text
}

/// A plate "has a picture" when the writer keeps its main one, the picture the apps show: pixels in memory, or a thumbnail_file
/// that exists.
fn keeps_main_picture(plate: &PlateData) -> bool {
    plate.plate_thumbnail.is_valid() || (!plate.thumbnail_file.is_empty() && Path::new(&plate.thumbnail_file).exists())
}

/// The "(auto)" process of a printer change (cli_load_settings.cpp:1575-1601): the project's own preset of that name, or one of its
/// settings.
fn auto_process(of: &AutoProcess, embedded: &[Preset]) -> Preset {
    use libslic3r::config::ConfigOptionStrings;
    let mut preset = match embedded.iter().find(|preset| preset.name == of.of) {
        Some(own) => {
            let mut preset = own.clone();
            let suited = preset.config.option("compatible_printers").and_then(|opt| opt.as_any().downcast_ref::<ConfigOptionStrings>());
            let mut suited = suited.map(|printers| printers.values.clone()).unwrap_or_default();
            if !suited.contains(&of.printer) {
                suited.push(of.printer.clone());
                preset.config.set_key_value("compatible_printers", Box::new(ConfigOptionStrings::from_values(suited)));
            }
            preset
        }
        None => Preset { config: of.config.clone(), ..Preset::new(Preset::TYPE_PRINT, &of.of, false) },
    };
    preset.name += "(auto)";
    let _ = preset.config.set_deserialize_strict("print_settings_id", &preset.name.clone(), false);
    preset
}

/// cli_slice_export.cpp:28-88 `copy_sliced_plate_results`, of one plate (BambuStudio.cpp 7483-7532).
fn copy_sliced_plate_results(engine: &str, of: &PlateRecord, pd: &mut PlateData) {
    let sliced = of.plate_data.clone();
    pd.gcode_file = sliced.gcode_file;
    pd.is_sliced_valid = true;
    pd.gcode_prediction = sliced.gcode_prediction;
    pd.gcode_weight = sliced.gcode_weight;
    if engine == "orca" {
        pd.statistics = sliced.statistics;
        pd.first_layer_time = sliced.first_layer_time;
        pd.mixed_filaments_info = sliced.mixed_filaments_info;
    }
    pd.toolpath_outside = sliced.toolpath_outside;
    pd.timelapse_warning_code = sliced.timelapse_warning_code;
    pd.is_label_object_enabled = sliced.is_label_object_enabled;
    if engine != "snapmaker" {
        pd.limit_filament_maps = sliced.limit_filament_maps;
        pd.layer_filaments = sliced.layer_filaments;
        pd.filament_change_sequence = sliced.filament_change_sequence;
        pd.nozzle_change_sequence = sliced.nozzle_change_sequence;
        pd.optimal_assignment = sliced.optimal_assignment;
        pd.filament_maps = sliced.filament_maps;
    }
    pd.is_support_used = sliced.is_support_used;
    pd.slice_filaments_info = sliced.slice_filaments_info;
    pd.slice_filaments_extra = sliced.slice_filaments_extra;
    pd.skipped_objects = sliced.skipped_objects;
    pd.printer_model_id = sliced.printer_model_id;
    pd.nozzle_diameters = sliced.nozzle_diameters;
    if engine != "snapmaker" {
        // The routing the slice derived from a supplied nozzle map, or the command line's --filament-map, on this plate only.
        let maps = &of.maps;
        if maps.replaces_file_maps {
            // Those of the file went with the printer they were made for (cli_plate_settings.cpp:262-286).
            ["filament_map", "filament_nozzle_map", "filament_volume_map"].iter().for_each(|key| {
                pd.config.erase(key);
            });
        }
        if !maps.filament_map.is_empty() {
            pd.config.set_key_value("filament_map", Box::new(ConfigOptionInts::from_values(maps.filament_map.clone())));
        }
        if !maps.mode.is_empty() {
            let _ = pd.config.set_deserialize_strict("filament_map_mode", &maps.mode, false);
        }
        for (key, map) in &maps.of_flags {
            pd.config.set_key_value(key, Box::new(ConfigOptionInts::from_values(map.clone())));
        }
    }
}

impl RunExports for Exports<'_> {
    fn run_loaded(&self, mut run: LoadedRun<'_>) -> Result<()> {
        if self.checked.replace(true) {
            return Ok(());
        }
        if self.printer.trims_filaments {
            // cli_slice_run.cpp:334-341 and cli_plate_print.cpp:81-86: the filaments the plates of a switch are sliced with.
            libslic3r_snapmaker::front_end::trim_filaments_for_switch::trim_project_roster_for_switch(&mut run.project)?;
        }
        if self.keeps_plates() && run.model.states_texture_displacement {
            anyhow::bail!(
                "--export-3mf: a part of this project has a painted surface texture, which slicer_cli-rust does not write back into a \
                 project file; export the project with {}, or slice it without --export-3mf",
                crate::engine_choice::current().cpp_program
            );
        }
        let planned = run.members.len();
        let exports_settings = self.options.model_actions.iter().any(|action| matches!(action, ModelAction::Settings { .. }));
        let project = run.project.clone();
        if self.keeps_plates() || self.draws_gcode_thumbnails() || exports_settings || self.options.model_actions.iter().any(ModelAction::after_slice) {
            *self.kept.borrow_mut() = Some(KeptRun {
                // The C++ exports the run's own model.
                model: libslic3r::object_id::with_ids_given_back(|| run.model.clone_with_backup_ids()),
                plates: run.plates.to_vec(),
                presets: run.presets.to_vec(),
                project: run.project,
                origins: run.origins,
                files: run.files,
                printer_changed: run.printer_changed,
                members: run.members,
                loaded_like_desktop: run.loaded_like_desktop,
                objects_arranged: run.objects_arranged,
            });
        }
        self.check_slicedata_flags(run.model)?;
        if run.to_be_arranged {
            return Ok(());
        }
        self.start_actions(run.model, &project, run.planned.then_some(planned))
    }

    fn preparation_failed(&self, model: &Model, failure: &anyhow::Error) -> Result<()> {
        if self.request.slice_plate.is_none() {
            return Ok(());
        }
        let outputs = self.collect_run_outputs(model, &self.plates, false).0;
        if self.first_clash(&outputs, &self.plates).is_some() {
            eprintln!("{failure}");
            self.check_run_outputs(model)?;
        }
        Ok(())
    }

    fn objects_skipped(&self, plate_id: i32, skipped: &[i32]) {
        self.skipped.borrow_mut().insert(plate_id, skipped.to_vec());
        let mut kept = self.kept.borrow_mut();
        let Some(run) = kept.as_mut().filter(|_| !skipped.is_empty()) else { return };
        let at = usize::try_from(plate_id - 1).unwrap_or(0).min(run.members.len().saturating_sub(1));
        let members = run.members.get(at).and_then(Option::as_ref);
        for (oi, object) in run.model.objects.iter_mut().enumerate() {
            for (ii, instance) in object.instances.iter_mut().enumerate() {
                if skipped.contains(&(instance.loaded_id as i32)) && members.is_none_or(|members| members.contains(&(oi, ii))) {
                    instance.printable = false;
                }
            }
        }
    }

    fn model_replaced(&self, model: &Model) -> Result<()> {
        self.model_placed(model);
        let (mut outputs, _) = self.collect_run_outputs(model, &self.plates, true);
        outputs.splice(0..0, self.reserved.borrow().iter().cloned());
        self.check_outputs(&outputs, &self.plates).map_err(|sentence| self.stopped(CLI_INVALID_PARAMS, 0, &sentence).into())
    }

    fn model_arranged(&self, model: &Model, tower: Option<(&[f64], &[f64])>) -> Result<()> {
        self.model_placed(model);
        if let (Some(kept), Some((x, y))) = (self.kept.borrow_mut().as_mut(), tower) {
            for (key, places) in [("wipe_tower_x", x), ("wipe_tower_y", y)] {
                kept.project.set_key_value(key, Box::new(ConfigOptionFloats::from_values(places.to_vec())));
            }
        }
        let settings = self.kept.borrow().as_ref().map(|kept| kept.project.clone()).unwrap_or_default();
        self.start_actions(model, &settings, None)
    }

    fn keeps_model(&self) -> bool {
        self.kept.borrow().is_some()
    }

    fn model_placed(&self, model: &Model) {
        if let Some(kept) = self.kept.borrow_mut().as_mut() {
            kept.model = libslic3r::object_id::with_ids_given_back(|| model.clone_with_backup_ids());
        }
    }

    fn actions_only(&self) -> bool {
        self.request.slice_plate.is_none() && !self.options.model_actions.is_empty()
    }

    fn slice_data_folders(&self, plate_id: i32) -> SliceDataFolders {
        SliceDataFolders {
            load: Self::slicedata_dir(&self.options.load_slicedata, plate_id),
            export: Self::slicedata_dir(&self.options.export_slicedata, plate_id),
        }
    }

    fn gcode_thumbnails(&self, sizes: &Vec2ds, plate_index: usize) -> Vec<ThumbnailData> {
        let kept = self.kept.borrow();
        let Some(run) = kept.as_ref().filter(|_| self.draws_gcode_thumbnails()) else { return Vec::new() };
        // The places of the plates in the scene, up to this one.
        let origins = &run.origins[..run.origins.len().min(plate_index + 1)];
        self.thumbnails.borrow_mut().draw(&run.model, &run.project, origins, sizes, plate_index).unwrap_or_else(|why| {
            emit_event(&json!({"event": "export_note", "tag": "GcodeThumbnailNotDrawn", "reason": why,
                "message": format!("The G-code has no thumbnail: {why}")}));
            Vec::new()
        })
    }

    fn wants_statistics(&self) -> bool {
        self.options.export_statistics && self.request.slice_plate.is_some()
    }

    fn keeps_plates(&self) -> bool {
        self.options.export_3mf.is_some()
    }

    fn plate_written(&self, plate: WrittenPlate<'_>) -> Result<()> {
        // cli_plate_print.cpp:1311-1332: next to the G-code.
        if let (true, Some(statistics)) = (self.wants_statistics(), &plate.exported.statistics) {
            let path = plate.gcode_path.with_extension("statistics.json");
            if std::fs::write(&path, statistics).is_err() {
                let sentence = format!("Failed to write the G-code statistics to {}.", path.display());
                return Err(PostSliceRefusal::new(CLI_EXPORT_STATISTICS_ERROR, sentence).into());
            }
        }
        if !self.keeps_plates() {
            return Ok(());
        }
        let skipped = self.skipped.borrow().get(&plate.plate_id).cloned().unwrap_or_default();
        let mut record = record_plate_for_export(plate, &skipped, self.options.skip_useless_pick);
        // cli_plate_report.cpp:432-435
        let merged = &self.printer.merged.borrow().printer_model_id;
        record.plate_data.printer_model_id = if merged.is_empty() { self.printer.preset_model_id.to_owned() } else { merged.clone() };
        self.written.borrow_mut().push(record);
        Ok(())
    }

    fn actions_after_slice(&self) -> Option<ExportOutcome> {
        let (code, sentence) = self.kept.borrow().as_ref().and_then(|kept| self.run_model_actions(&kept.model, &kept.project, true).err())?;
        eprintln!("Error: {sentence}");
        let error_string = format!("{} {sentence}", cli_error_sentence(code));
        Some(ExportOutcome { code, error_string, ..Default::default() })
    }

    fn run_sliced(&self) -> ExportOutcome {
        let Some(name) = &self.options.export_3mf else { return ExportOutcome::default() };
        let started = std::time::Instant::now();
        let mut pictures = None;
        let exported = self.export_sliced_3mf(name, &mut pictures);
        let export_ms = started.elapsed().as_millis() as i64;
        match exported {
            Ok(()) => ExportOutcome { export_ms, pictures, ..Default::default() },
            Err(why) => {
                let error_string = format!("{} {why}", cli_error_sentence(CLI_EXPORT_3MF_ERROR));
                ExportOutcome { code: CLI_EXPORT_3MF_ERROR, error_string, export_ms, pictures }
            }
        }
    }
}
