//! What one run was asked to do (cli_options.hpp), and the modes that slice nothing (`ModeArgs`, cli_command_line.hpp 28-38).
//!
//! The parser that fills these is `cli_command_line.rs`.

use libslic3r::cli_config_def::DynamicPrintAndCliConfig;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::config::{ConfigBase, ConfigOptionResolver};
use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;

/// One run's options (cli_options.hpp 19-106).
#[derive(Clone)]
pub struct CliOptions {
    /// The program as it was called.
    pub argv0: String,
    /// The first model file.
    pub input_file: String,
    /// Every model file, in the order of the command line.
    pub input_files: Vec<String>,
    /// `-o`
    pub output_file: String,
    /// `--machine`
    pub machine_config: String,
    /// `--filament`
    pub filament_config: String,
    /// `--process`
    pub process_config: String,
    /// `--config`
    pub bundle_config: String,
    /// `-v`, or `--debug 4` and above
    pub verbose: bool,
    /// `--plate`: 0 is every plate.
    pub plate_id: i32,
    /// Off with `--no-normalize-legacy-gcode`.
    pub normalize_legacy_gcode: bool,
    /// `--project-settings-as-saved`
    pub project_settings_as_saved: bool,
    /// `--no-plate-pictures`
    pub no_plate_pictures: bool,
    /// slicer-cli's own short setting flags (`--infill`, `--perimeters`, `--nozzle`, `--temp`, `--bed-temp`), by the names
    /// they were first applied with.
    pub overrides: BTreeMap<String, String>,
    /// Every print setting given as an official flag, normalized together: the official `m_extra_config`.
    pub extra_config: DynamicPrintConfig,
    /// The official flags as the official command line holds them: every one present, the given ones with their value.
    pub cli: DynamicPrintAndCliConfig,
    /// The official flags given that are actions, in the order of the command line.
    pub actions: Vec<String>,
    /// The official flags given that are transforms, in the order of the command line.
    pub transforms: Vec<String>,
    /// Every official key on the command line.
    pub given: BTreeSet<String>,
    /// Not in C++: every flag of the command line by its name without dashes, in order, the official and slicer-cli's own.
    /// `cli_flag_support::not_carried_out` is asked with these.
    pub flags: Vec<String>,
    /// Not in C++: the run file `--config` names, as it is written there.
    pub run_file: Option<String>,
    /// Not in C++: where the run file gives a flag, by the flag's name with underscores: `run.json: /options/slice`.
    pub places: BTreeMap<String, String>,

    /// `--slice` with a number.
    pub slice_mode: bool,
    /// `--slice` is on the command line, whatever its value: a refusal of the value still writes result.json.
    pub slice_given: bool,
    /// The plate of `--slice`, 0 is every plate.
    pub slice_plate: i32,
    /// `--outputdir`
    pub outputdir: String,
    /// Progress events: on with `--slice`, or asked for with `--progress`.
    pub progress: bool,
    /// `--allow-newer-file`
    pub allow_newer_file: bool,
    /// `--allow-mix-temp` of the Snapmaker Orca engine, which has no setting of that name.
    pub allow_mix_temp: bool,
    /// `--allow-substitution`
    pub allow_substitution: bool,
    /// `--arrange`: 0 off, 1 forced, any other value automatic; -1 when it is not given.
    pub arrange: i32,
    /// `--printer-preset`
    pub printer_preset: String,
    /// `--process-preset`
    pub process_preset: String,
    /// `--filament-preset`, once for each filament
    pub filament_presets: Vec<String>,
    /// `--user-presets`: preset files, export archives, folders.
    pub user_presets: Vec<String>,
    /// `--printer-preset` on a project: the named presets are staged as settings files.
    pub preset_switch: bool,
    /// `--export-3mf`: the sliced project, written into `--outputdir`.
    pub export_3mf: String,
    /// The simplify flags.
    pub simplify: Simplify,
    /// `--replace-filament FROM:TO`, in the order given, numbers from 1.
    pub replace_filaments: Vec<(i32, i32)>,
}

/// cli_options.hpp 88-96 `CliOptions::Simplify`.
#[derive(Clone, Debug, PartialEq)]
pub struct Simplify {
    /// extra-high, high, medium, low, extra-low
    pub level: String,
    /// The percent of each part's triangles to remove, inside (0, 100); -1 when it is not given.
    pub ratio: f64,
    /// The wanted triangle count of a part; -1 when it is not given.
    pub triangles: i64,
    /// `--simplify-objects`: the project's object ids; empty is every object.
    pub objects: Vec<i32>,
    /// `--simplify-objects` is given.
    pub objects_given: bool,
    /// `--simplify-keep-paint`
    pub keep_paint: bool,
}

impl Default for Simplify {
    fn default() -> Self {
        Self { level: String::new(), ratio: -1., triangles: -1, objects: Vec::new(), objects_given: false, keep_paint: false }
    }
}

impl Default for CliOptions {
    fn default() -> Self {
        Self {
            argv0: String::new(),
            input_file: String::new(),
            input_files: Vec::new(),
            output_file: "output.gcode".into(),
            machine_config: String::new(),
            filament_config: String::new(),
            process_config: String::new(),
            bundle_config: String::new(),
            verbose: false,
            plate_id: 0,
            normalize_legacy_gcode: true,
            project_settings_as_saved: false,
            no_plate_pictures: false,
            overrides: BTreeMap::new(),
            extra_config: DynamicPrintConfig::new(),
            cli: DynamicPrintAndCliConfig::new(),
            actions: Vec::new(),
            transforms: Vec::new(),
            given: BTreeSet::new(),
            flags: Vec::new(),
            run_file: None,
            places: BTreeMap::new(),
            slice_mode: false,
            slice_given: false,
            slice_plate: 0,
            outputdir: String::new(),
            progress: false,
            allow_newer_file: false,
            allow_mix_temp: false,
            allow_substitution: false,
            arrange: -1,
            printer_preset: String::new(),
            process_preset: String::new(),
            filament_presets: Vec::new(),
            user_presets: Vec::new(),
            preset_switch: false,
            export_3mf: String::new(),
            simplify: Simplify::default(),
            replace_filaments: Vec::new(),
        }
    }
}

impl CliOptions {
    /// Whether the official flag of this key is on the command line.
    pub fn given_flag(&self, key: &str) -> bool {
        self.given.contains(key)
    }

    /// A yes-or-no official flag: `fallback` when it is not given.
    pub fn flag(&self, key: &str, fallback: bool) -> bool {
        if self.given_flag(key) {
            self.cli.opt_bool(key)
        } else {
            fallback
        }
    }

    /// A refusal's sentence, with where the run file gives the flags it is about.
    pub fn with_places(&self, sentence: String, keys: &[&str]) -> String {
        let places: Vec<&str> = keys.iter().filter_map(|key| self.places.get(*key)).map(String::as_str).collect();
        if places.is_empty() {
            sentence
        } else {
            format!("{sentence} ({})", places.join(", "))
        }
    }

    /// `--arrange 1`
    pub fn arrange_forced(&self) -> bool {
        self.arrange == 1
    }

    /// `--arrange` with any value but 0 and 1, or not given: each input's own need decides.
    pub fn arrange_auto(&self) -> bool {
        self.arrange != 0 && self.arrange != 1
    }

    /// A preset is named.
    pub fn uses_presets(&self) -> bool {
        !self.printer_preset.is_empty() || !self.process_preset.is_empty() || !self.filament_presets.is_empty()
    }
}

/// calib_args.hpp 27-37: the calibration flags as given, before they are checked.
#[derive(Clone, Debug, PartialEq)]
pub struct CalibOptions {
    /// `--calib-mode`; empty is no calibration.
    pub mode: String,
    /// `--calib-start`
    pub start: f64,
    /// `--calib-end`
    pub end: f64,
    /// `--calib-step`
    pub step: f64,
    /// `--calib-extruder-id`
    pub extruder_id: i32,
    /// Off with `--calib-no-numbers`.
    pub print_numbers: bool,
    /// `--calib-start` is given.
    pub has_start: bool,
    /// `--calib-end` is given.
    pub has_end: bool,
    /// `--calib-step` is given.
    pub has_step: bool,
}

impl Default for CalibOptions {
    fn default() -> Self {
        Self { mode: String::new(), start: 0., end: 0., step: 0., extruder_id: 0, print_numbers: true, has_start: false, has_end: false, has_step: false }
    }
}

/// The flags that pick a mode that does not slice (cli_command_line.hpp 28-38).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ModeArgs {
    /// `--layout`
    pub layout_json_file: String,
    /// `--layout-plan`
    pub layout_plan_mode: bool,
    /// `--engine-info`
    pub engine_info_file: String,
    /// `--list-presets`
    pub list_presets: bool,
    /// `--list-settings`
    pub list_settings: bool,
    /// `--list-flags`
    pub list_flags: bool,
    /// `--printer`, with `--list-presets`
    pub list_printer: String,
    /// `--help`
    pub help: bool,
    /// Not in C++: `--config-schema`
    pub config_schema: bool,
    /// The calibration flags.
    pub calib: CalibOptions,
}

/// part B: where the settings of a run come from, of [`CliOptions`].
#[derive(Default, Debug, Clone, PartialEq, Eq)]
pub struct PartBOptions {
    /// `--printer-preset`, `--process-preset`, `--filament-preset`
    pub(crate) presets: crate::cli_named_presets::NamedPresets,
    /// `--machine`, `--process`, `--filament`: settings files of one kind
    pub(crate) machine_config: Option<PathBuf>,
    pub(crate) process_config: Option<PathBuf>,
    pub(crate) filament_config: Option<PathBuf>,
    /// `--user-presets`, one for each time it is given
    pub(crate) user_presets: Vec<String>,
    /// `--load-settings`, `--load-filaments`, `--load-defaultfila`, `--uptodate` and its files, `--switch-process`
    pub(crate) merge: crate::cli_load_settings::MergeFlags,
    /// `--allow-newer-file` and `--allow-mix-temp`, the switch given, and `--allow-substitution`
    pub(crate) allow_newer_file: bool,
    pub(crate) allow_mix_temp: Option<bool>,
    pub(crate) allow_substitution: bool,
    /// `--replace-filament`, each filament and the one in its place
    pub(crate) replace_filaments: Vec<(i32, i32)>,
    /// `--load-filament-ids`, one filament for each model file
    pub(crate) load_filament_ids: Vec<i32>,
    /// `--downward-check` and `--downward-settings`
    pub(crate) downward_check: bool,
    pub(crate) downward_settings: Vec<String>,
}

impl PartBOptions {
    pub(crate) fn of(o: &CliOptions) -> Self {
        let switch = |key: &str| o.given_flag(key).then(|| o.cli.opt_bool(key));
        let values = |key: &str| o.given_flag(key).then(|| o.cli.option(key)?.vector_values_any()).flatten();
        let files = |key: &str| values(key).and_then(|files| files.downcast_ref::<Vec<String>>()).cloned().unwrap_or_default();
        let numbers = |key: &str| values(key).and_then(|numbers| numbers.downcast_ref::<Vec<i32>>()).cloned().unwrap_or_default();
        let file = |path: &String| (!path.is_empty()).then(|| PathBuf::from(path));
        let engine = crate::engine_choice::current();
        Self {
            presets: crate::cli_named_presets::NamedPresets {
                printer: o.printer_preset.clone(),
                process: o.process_preset.clone(),
                filaments: o.filament_presets.clone(),
            },
            machine_config: file(&o.machine_config),
            process_config: file(&o.process_config),
            filament_config: file(&o.filament_config),
            user_presets: o.user_presets.clone(),
            merge: crate::cli_load_settings::MergeFlags {
                load_settings: files("load_settings"),
                load_filaments: files("load_filaments"),
                uptodate_settings: files("uptodate_settings"),
                uptodate_filaments: files("uptodate_filaments"),
                uptodate: switch("uptodate"),
                load_defaultfila: switch("load_defaultfila"),
                switch_process: switch("switch_process"),
                skip_modified_gcodes: switch("skip_modified_gcodes"),
                enable_timelapse: switch("enable_timelapse"),
                old_to_new_filament_map: numbers("old_to_new_filament_map"),
                given_lists: ["load_settings", "load_filaments", "uptodate_settings", "uptodate_filaments"].iter().any(|key| o.given_flag(key)),
                preset_switch: o.preset_switch,
                estimate_mode: engine.is_bambu() && o.flag("estimate_mode", false),
            },
            allow_newer_file: o.allow_newer_file,
            allow_mix_temp: if engine.is_snapmaker() { o.allow_mix_temp.then_some(true) } else { switch("allow_mix_temp") },
            allow_substitution: o.allow_substitution,
            replace_filaments: o.replace_filaments.clone(),
            load_filament_ids: numbers("load_filament_ids"),
            downward_check: o.flag("downward_check", false),
            downward_settings: files("downward_settings"),
        }
    }

    /// cli_command_line.cpp:820-830 and cli_run_steps.cpp:486-489, with what the engines are told of `--allow-mix-temp`
    /// (cli_slice_run.cpp:481-490, cli_plate_print.cpp:627-639).
    pub(crate) fn allows(&self) -> libslic3r::app_slice::Allows {
        if let Some(allow) = self.allow_mix_temp {
            match crate::engine_choice::current().name {
                "bambu" => libslic3r::app_slice::emit_event(&serde_json::json!({"event": "warning", "tag": "AllowMixTempIgnored",
                    "message": "--allow-mix-temp has no effect: Bambu Studio 2.9.1 has no plate-level temperature-mix check to lift"})),
                "orca" => libslic3r_orca::print::set_check_multi_filaments_compatibility(!allow),
                _ => {}
            }
        }
        libslic3r::app_slice::Allows { newer_file: self.allow_newer_file, substitution: self.allow_substitution, mix_temp: self.allow_mix_temp == Some(true) }
    }
}
