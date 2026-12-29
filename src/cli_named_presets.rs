//! Presets by name (cli_named_presets.cpp): `--printer-preset`, `--process-preset`, `--filament-preset` and
//! `--list-presets`.
//!
//! The desktop app loads every vendor's system presets, each over its parents, and slices with
//! `PresetBundle::full_config()`: the defaults, then the process, printer and filament presets. Here it is the same, with
//! each engine's own bundle.

use crate::cli_options::PartBOptions;
use crate::cli_json_config::{json_file_has_key, load_json_config};
use crate::cli_user_presets::{import_user_presets, user_preset_canonical_names, user_presets_given, UserPresetReport};
use crate::desktop_presets::Inherited;
use crate::engine_choice;
use libslic3r::app_slice::{emit_event, BaseSettings};
use libslic3r::config::{CfgResult, ConfigBase, ConfigOptionResolver, ConfigurationError, ForwardCompatibilitySubstitutionRule};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::{CLI_CONFIG_FILE_ERROR, CLI_ENVIRONMENT_ERROR, CLI_INVALID_PARAMS, CLI_PROCESS_NOT_COMPATIBLE};
use libslic3r_snapmaker::preset::Type;
use libslic3r_snapmaker::preset_list::ListedPreset;
use serde_json::{json, Value};
use std::path::Path;

pub(crate) use crate::engine_cli::printer::profiles_dir as this_engine_profiles_dir;

/// A refusal: the sentence and its `CLI_*` code.
pub(crate) type Refused = (String, i32);

/// The three kinds of preset, as the command line names them.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Kind {
    Printer,
    Process,
    Filament,
}

impl Kind {
    fn word(self) -> &'static str {
        match self {
            Self::Printer => "printer",
            Self::Process => "process",
            Self::Filament => "filament",
        }
    }

    fn of_engine(self) -> Type {
        match self {
            Self::Printer => Type::Printer,
            Self::Process => Type::Print,
            Self::Filament => Type::Filament,
        }
    }
}

/// `CliOptions::printer_preset`, `process_preset`, `filament_presets`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct NamedPresets {
    pub printer: String,
    pub process: String,
    pub filaments: Vec<String>,
}

impl NamedPresets {
    /// `CliOptions::uses_presets`
    pub fn any(&self) -> bool {
        !self.printer.is_empty() || !self.process.is_empty() || !self.filaments.is_empty()
    }
}

/// A preset whole: `Slic3r::Preset`, what the front end reads of it.
pub(crate) struct WholePreset {
    pub name: String,
    pub config: DynamicPrintConfig,
    pub filament_id: String,
    pub is_system: bool,
    pub version: String,
}

/// The engine's `PresetBundle` with its system presets loaded.
pub(crate) enum Bundle {
    Bambu { bundle: Box<libslic3r::preset_bundle::PresetBundle>, _staging: tempfile::TempDir },
    Orca(Box<libslic3r_orca::preset_bundle::PresetBundle>),
    Snapmaker(Box<libslic3r_snapmaker::preset_bundle::PresetBundle>),
}

/// The same expression on whichever collection of the bundle `$kind` names.
macro_rules! collection {
    ($bundle:expr, $kind:expr) => {
        match $kind {
            Kind::Printer => &mut $bundle.printers,
            Kind::Process => &mut $bundle.prints,
            Kind::Filament => &mut $bundle.filaments,
        }
    };
}

impl Bundle {
    /// cli_named_presets.cpp:226-278 `load_system_presets`, with the presets of `--user-presets` over them, or why there are
    /// none. Its warnings go to stderr where stdout is one JSON document.
    pub fn load(document_mode: bool) -> Result<(Self, UserPresetReport), Refused> {
        let mut bundle = Self::load_shipped(document_mode).map_err(|e| (e, CLI_ENVIRONMENT_ERROR))?;
        if !user_presets_given() {
            return Ok((bundle, UserPresetReport::default()));
        }
        // The bundles that keep no staged tree still need the folder of the run.
        let folder = if let Self::Bambu { .. } = bundle { None } else { Some(own_temp_dir()?) };
        let data_dir = match (&bundle, &folder) {
            (Self::Bambu { _staging: staging, .. }, _) => staging.path().to_owned(),
            (_, folder) => folder.as_ref().expect("made above").path().to_owned(),
        };
        let report = import_user_presets(&mut bundle, &data_dir)?;
        Ok((bundle, report))
    }

    fn load_shipped(document_mode: bool) -> Result<Self, String> {
        let Some(profiles) = this_engine_profiles_dir() else {
            return Err("No profiles tree was found beside this binary.".to_owned());
        };
        let failed = |e: String| format!("Loading the system presets failed: {e}");
        match engine_choice::current().name {
            "orca" => Ok(Self::Orca(Box::new(libslic3r_orca::preset_bundle::PresetBundle::new(&profiles).map_err(|e| failed(e.to_string()))?))),
            "snapmaker" => {
                Ok(Self::Snapmaker(Box::new(libslic3r_snapmaker::preset_bundle::PresetBundle::new(&profiles).map_err(|e| failed(e.to_string()))?)))
            }
            _ => {
                let staging = libslic3r::app_slice::stage_system_presets("slicer_cli_named-").map_err(|e| failed(e.to_string()))?;
                let staging = staging.ok_or("No profiles tree was found beside this binary.")?;
                libslic3r::log_sink::set_data_dir(&staging.path().to_string_lossy());
                let mut bundle = Box::new(libslic3r::preset_bundle::PresetBundle::new());
                let mut app_config = libslic3r::app_config::AppConfig::new();
                let rule = ForwardCompatibilitySubstitutionRule::EnableSilent;
                let loaded = bundle.load_presets(&mut app_config, rule, &libslic3r::preset_bundle::PresetPreferences::default());
                libslic3r::log_sink::set_data_dir("");
                let (_, errors) = loaded.map_err(|e| failed(e.to_string()))?;
                if !errors.is_empty() {
                    if document_mode {
                        eprintln!("Warning: {errors}");
                    } else {
                        emit_event(&json!({"event": "preset_warning", "tag": "SystemPresetLoadErrors", "message": errors}));
                    }
                }
                Ok(Self::Bambu { bundle, _staging: staging })
            }
        }
    }

    /// The presets of a kind a person can pick, in the order of the collection (`is_listed_preset`), each with its
    /// compatibility as last updated.
    pub fn listed(&mut self, kind: Kind) -> CfgResult<Vec<ListedPreset>> {
        match self {
            Self::Bambu { bundle, .. } => {
                let listed = collection!(bundle, kind).iter().filter(|preset| !preset.is_default && (preset.is_system || preset.is_user()));
                Ok(listed
                    .map(|preset| ListedPreset {
                        is_compatible: preset.is_compatible,
                        ..ListedPreset::of_config(&preset.name, preset.is_system, &preset.config)
                    })
                    .collect())
            }
            Self::Orca(bundle) => Ok(collection!(bundle, kind).list()?.clone()),
            Self::Snapmaker(bundle) => Ok(collection!(bundle, kind).list()?.clone()),
        }
    }

    /// The preset of exactly this name, also the default one.
    pub fn whole(&mut self, kind: Kind, name: &str) -> CfgResult<Option<WholePreset>> {
        let of_engine = |preset: &libslic3r_snapmaker::preset::Preset| WholePreset {
            name: preset.name.clone(),
            config: preset.config.clone(),
            filament_id: preset.filament_id.clone(),
            is_system: preset.is_system,
            version: String::new(),
        };
        Ok(match self {
            Self::Bambu { bundle, .. } => collection!(bundle, kind).find_preset(name, false).filter(|preset| preset.name == name).map(|preset| WholePreset {
                name: preset.name.clone(),
                config: preset.config.clone(),
                filament_id: preset.filament_id.clone(),
                is_system: preset.is_system,
                version: preset.version.to_string(),
            }),
            Self::Orca(bundle) => collection!(bundle, kind).find_preset(name, false)?.filter(|preset| preset.name == name).map(|preset| WholePreset {
                name: preset.name,
                config: preset.config,
                filament_id: preset.filament_id,
                is_system: preset.is_system,
                version: String::new(),
            }),
            Self::Snapmaker(bundle) => collection!(bundle, kind).find_preset(name, false)?.map(of_engine),
        })
    }

    /// The name a former name's preset has now (`PresetCollection::get_preset_name_renamed`); OrcaSlicer and Snapmaker Orca.
    fn renamed(&mut self, kind: Kind, name: &str) -> Option<String> {
        match self {
            Self::Bambu { .. } => None,
            Self::Orca(bundle) => collection!(bundle, kind).get_preset_name_renamed(name),
            Self::Snapmaker(bundle) => collection!(bundle, kind).get_preset_name_renamed(name),
        }
    }

    /// cli_user_presets.cpp:74-80 `engine_parent`: the preset the engine's import takes for a parent's name.
    pub fn engine_parent(&mut self, kind: Kind, name: &str) -> CfgResult<Option<WholePreset>> {
        if let Self::Orca(bundle) = self {
            let found = collection!(bundle, kind).find_preset2(name, true)?.map(|preset| preset.name);
            return found.map_or(Ok(None), |name| self.whole(kind, &name));
        }
        self.whole(kind, name)
    }

    /// Whether `find_preset(name, false)` is a preset of the engine: its name is not free for a person's own.
    pub fn shipped(&mut self, kind: Kind, name: &str) -> CfgResult<bool> {
        Ok(match self {
            Self::Bambu { bundle, .. } => collection!(bundle, kind).find_preset(name, false).is_some_and(|p| p.is_system || p.is_default),
            Self::Orca(bundle) => collection!(bundle, kind).find_preset(name, false)?.is_some_and(|p| p.is_system || p.is_default),
            Self::Snapmaker(bundle) => collection!(bundle, kind).find_preset(name, false)?.is_some_and(|p| p.is_system || p.is_default),
        })
    }

    /// cli_user_presets.cpp:82-91 `loaded_user_preset`: the present name of a person's preset: the name itself, or on
    /// OrcaSlicer a bundle's `_local/<bundle id>/<name>`.
    pub fn loaded_user_preset(&mut self, kind: Kind, name: &str) -> Option<String> {
        let in_bundle = format!("/{name}");
        let is_it = |own: &str| (own == name || own.ends_with(&in_bundle)).then(|| own.to_owned());
        match self {
            Self::Bambu { bundle, .. } => collection!(bundle, kind).iter().filter(|p| !p.is_system && !p.is_default).find_map(|p| is_it(&p.name)),
            Self::Orca(bundle) => collection!(bundle, kind).own_presets().find_map(|p| is_it(&p.name)),
            Self::Snapmaker(bundle) => collection!(bundle, kind).own_presets().find_map(|p| is_it(&p.name)),
        }
    }

    /// The engine's own import (`PresetBundle::import_presets`); a name already loaded is declined.
    pub fn import_presets(&mut self, files: &[String], data_dir: &Path) {
        let rule = ForwardCompatibilitySubstitutionRule::EnableSilent;
        match self {
            Self::Bambu { bundle, .. } => {
                libslic3r::log_sink::set_data_dir(&data_dir.to_string_lossy());
                bundle.import_presets(&mut files.to_vec(), &mut |_| 0, rule);
                libslic3r::log_sink::set_data_dir("");
            }
            Self::Orca(bundle) => bundle.import_presets(files, rule, data_dir),
            Self::Snapmaker(bundle) => bundle.import_presets(files, rule, data_dir),
        }
    }

    /// `preset->is_visible = true; collection.select_preset_by_name(name, true)`: whether it is the one edited then.
    pub fn select(&mut self, kind: Kind, name: &str) -> CfgResult<bool> {
        Ok(match self {
            Self::Bambu { bundle, .. } => {
                let collection = collection!(bundle, kind);
                if let Some(preset) = collection.find_preset_mut(name, false, false) {
                    preset.is_visible = true;
                }
                collection.select_preset_by_name(name, true, false);
                collection.get_edited_preset().name == name
            }
            Self::Orca(bundle) => collection!(bundle, kind).select_preset_by_name(name)?,
            Self::Snapmaker(bundle) => collection!(bundle, kind).select_preset_by_name(name)?,
        })
    }

    pub fn edited_config(&self, kind: Kind) -> &DynamicPrintConfig {
        macro_rules! edited {
            ($bundle:expr) => {
                match kind {
                    Kind::Printer => &$bundle.printers.get_edited_preset().config,
                    Kind::Process => &$bundle.prints.get_edited_preset().config,
                    Kind::Filament => &$bundle.filaments.get_edited_preset().config,
                }
            };
        }
        match self {
            Self::Bambu { bundle, .. } => edited!(bundle),
            Self::Orca(bundle) => edited!(bundle),
            Self::Snapmaker(bundle) => edited!(bundle),
        }
    }

    /// `bundle.update_compatible(PresetSelectCompatibleType::Never)`
    pub fn update_compatible(&mut self) -> CfgResult<()> {
        match self {
            Self::Bambu { bundle, .. } => bundle.update_compatible(libslic3r::preset::PresetSelectCompatibleType::Never),
            Self::Orca(bundle) => bundle.update_compatible(),
            Self::Snapmaker(bundle) => bundle.update_compatible(),
        }
    }

    /// The name of the built-in process (`prints.default_preset()`).
    fn default_process_name(&self) -> String {
        match self {
            Self::Bambu { bundle, .. } => bundle.prints.default_preset(0).name.clone(),
            Self::Orca(bundle) => bundle.prints.default_preset().name.clone(),
            Self::Snapmaker(bundle) => bundle.prints.default_preset().name.clone(),
        }
    }

    fn set_num_filaments(&mut self, n: usize) -> CfgResult<()> {
        match self {
            Self::Bambu { bundle, .. } => bundle.set_num_filaments(n as u32, ""),
            Self::Orca(bundle) => bundle.set_num_filaments(n, ""),
            Self::Snapmaker(bundle) => bundle.set_num_filaments(n, ""),
        }
    }

    fn filament_presets(&mut self) -> &mut Vec<String> {
        match self {
            Self::Bambu { bundle, .. } => &mut bundle.filament_presets,
            Self::Orca(bundle) => &mut bundle.filament_presets,
            Self::Snapmaker(bundle) => &mut bundle.filament_presets,
        }
    }

    fn project_config(&mut self) -> &mut DynamicPrintConfig {
        match self {
            Self::Bambu { bundle, .. } => &mut bundle.project_config,
            Self::Orca(bundle) => bundle.project_config_mut(),
            Self::Snapmaker(bundle) => bundle.project_config_mut(),
        }
    }

    fn update_multi_material_filament_presets(&mut self) -> CfgResult<()> {
        match self {
            Self::Bambu { bundle, .. } => bundle.update_multi_material_filament_presets(usize::MAX),
            Self::Orca(bundle) => bundle.update_multi_material_filament_presets(),
            Self::Snapmaker(bundle) => bundle.update_multi_material_filament_presets(),
        }
    }

    /// `full_config()`; OrcaSlicer's is `full_config(false)` (cli_named_presets.cpp:813-847).
    fn full_config(&mut self) -> CfgResult<DynamicPrintConfig> {
        match self {
            Self::Bambu { bundle, .. } => bundle.full_config(true, None, None),
            Self::Orca(bundle) => bundle.full_config(),
            Self::Snapmaker(bundle) => bundle.full_config(),
        }
    }
}

/// cli_preset_staging.cpp `make_owned_temp_dir`
fn own_temp_dir() -> Result<tempfile::TempDir, Refused> {
    let folder = tempfile::Builder::new().prefix("slicer_cli_named-").tempdir();
    folder.map_err(|e| (format!("Loading the system presets failed: {e}"), CLI_ENVIRONMENT_ERROR))
}

/// The app's name in the sentences: Snapmaker Orca is an OrcaSlicer build here (cli_named_presets.cpp:507-512).
fn app_name() -> &'static str {
    if is_bambu() { "BambuStudio" } else { "OrcaSlicer" }
}

/// cli_user_presets.cpp:32-38 `kApp`: the desktop app's own name.
pub(crate) fn app_title() -> &'static str {
    if is_snapmaker() { "Snapmaker Orca" } else { app_name() }
}

pub(crate) fn is_bambu() -> bool {
    engine_choice::current().name == "bambu"
}

/// OrcaSlicer's own program: `ENGINE_ORCA` without `ENGINE_SNAPMAKER`.
pub(crate) fn is_orca() -> bool {
    engine_choice::current().name == "orca"
}

pub(crate) fn is_snapmaker() -> bool {
    engine_choice::current().name == "snapmaker"
}

fn internal(e: ConfigurationError) -> Refused {
    (format!("Loading the system presets failed: {e}"), CLI_ENVIRONMENT_ERROR)
}

pub(crate) fn text(config: &DynamicPrintConfig, key: &str) -> String {
    config.option(key).and_then(|opt| opt.single_value_any()?.downcast_ref::<String>().cloned()).unwrap_or_default()
}

pub(crate) fn strings(config: &DynamicPrintConfig, key: &str) -> Vec<String> {
    config.option(key).and_then(|opt| opt.vector_values_any()?.downcast_ref::<Vec<String>>().cloned()).unwrap_or_default()
}

/// cli_named_presets.cpp:296-315 `near_preset_names`: names similar to the wanted one (same words), for a refusal that
/// points on.
fn near_preset_names(listed: &[ListedPreset], wanted: &str) -> String {
    let words: Vec<String> = wanted.split([' ', '@']).filter(|word| !word.is_empty()).map(str::to_lowercase).collect();
    let mut scored: Vec<(i32, &str)> = listed
        .iter()
        .map(|preset| (-(words.iter().filter(|word| preset.name.to_lowercase().contains(word.as_str())).count() as i32), preset.name.as_str()))
        .filter(|(score, _)| *score < 0)
        .collect();
    scored.sort_unstable();
    scored.iter().take(5).map(|(_, name)| *name).collect::<Vec<_>>().join("; ")
}

/// cli_named_presets.cpp:329-340 `first_compatible_name`: of equal quality the earlier in the order of the collection.
fn first_compatible_name(listed: &[ListedPreset], quality: impl Fn(&ListedPreset) -> i32) -> String {
    let mut best = String::new();
    let mut best_quality = -1;
    for preset in listed.iter().filter(|preset| preset.is_compatible) {
        let q = quality(preset);
        if q > best_quality {
            best_quality = q;
            best.clone_from(&preset.name);
        }
    }
    best
}

/// desktop_presets.cpp `declared_with_mm_unit`: Snapmaker's printers name their default process without the "mm" of its name.
fn declared_with_mm_unit(declared: &str) -> String {
    match declared.split_once(' ') {
        Some((head, rest)) if !head.is_empty() && head.bytes().all(|c| c.is_ascii_digit() || c == b'.') => format!("{head}mm {rest}"),
        _ => declared.to_owned(),
    }
}

/// cli_named_presets.cpp:356-368 `desktop_default_process`: the process the desktop selects for a printer picked with none
/// selected yet: the printer's default, else the first compatible one, else the built-in.
fn desktop_default_process(bundle: &mut Bundle, declared: &str) -> CfgResult<String> {
    let prints = bundle.listed(Kind::Process)?;
    if is_snapmaker() && !declared.is_empty() {
        // desktop_presets.cpp `snapmaker_stated_default_process`
        let wanted = declared_with_mm_unit(declared);
        if let Some(stated) = prints.iter().find(|p| p.is_compatible && (p.name == declared || p.name == wanted)) {
            return Ok(stated.name.clone());
        }
    }
    let picked = first_compatible_name(&prints, |p| i32::from(p.name == declared) + 2);
    Ok(if picked.is_empty() { bundle.default_process_name() } else { picked })
}

/// cli_named_presets.cpp:383-399 `desktop_default_filament`: the printer's first default filament when it can be used, else
/// the engine's own pick.
fn desktop_default_filament(bundle: &mut Bundle, declared: &[String]) -> CfgResult<String> {
    let filaments = bundle.listed(Kind::Filament)?;
    if let Some(first) = declared.first() {
        if filaments.iter().any(|p| p.name == *first && p.is_compatible) {
            return Ok(first.clone());
        }
    }
    if is_snapmaker() {
        let material = snapmaker_default_material(&filaments, declared);
        if !material.is_empty() {
            return Ok(material);
        }
        let picked = snapmaker_guide_default_filament(bundle, &filaments, declared)?;
        if !picked.is_empty() {
            return Ok(picked);
        }
    }
    Ok(first_compatible_name(&filaments, |_| 0))
}

/// desktop_presets.cpp `snapmaker_default_material`: the first filament of the default's own vendor and material that suits
/// the printer.
fn snapmaker_default_material(filaments: &[ListedPreset], declared: &[String]) -> String {
    let Some(wanted) = declared.first().and_then(|name| filaments.iter().find(|p| p.name == *name)) else { return String::new() };
    if wanted.filament_type.is_empty() {
        return String::new();
    }
    let same = |p: &&ListedPreset| p.is_compatible && (wanted.vendor.is_empty() || p.vendor == wanted.vendor) && p.filament_type == wanted.filament_type;
    filaments.iter().find(same).map(|p| p.name.clone()).unwrap_or_default()
}

/// cli_snapmaker.cpp:1347-1385 `snapmaker_guide_default_filament`: of the filaments the app's setup guide offers for the
/// printer, a PLA first.
fn snapmaker_guide_default_filament(bundle: &mut Bundle, filaments: &[ListedPreset], declared: &[String]) -> CfgResult<String> {
    let printers: std::collections::HashMap<String, String> =
        bundle.listed(Kind::Printer)?.into_iter().map(|p| (p.name, format!("{}++{}", p.printer_model, p.nozzle_diameter))).collect();
    let edited = ListedPreset::of_config("", true, bundle.edited_config(Kind::Printer));
    let wanted = format!("{}++{}", edited.printer_model, edited.nozzle_diameter);
    let offered = |p: &ListedPreset| p.compatible_printers.iter().filter_map(|name| printers.get(name)).any(|model| model.contains(&wanted));
    Ok(first_compatible_name(&filaments.iter().filter(|p| offered(p)).cloned().collect::<Vec<_>>(), |p| {
        (i32::from(declared.contains(&p.name)) + 1) * if p.filament_type == "PLA" { 10 } else { 1 }
    }))
}

/// cli_named_presets.cpp:403-419 `default_replaced_note`: why the desktop's pick is not the printer's first stated default,
/// or empty when it is.
fn default_replaced_note(kind: Kind, picked: &str, declared: &str) -> String {
    if picked.is_empty() || picked == declared || (is_snapmaker() && picked == declared_with_mm_unit(declared)) {
        return String::new();
    }
    let why = if declared.is_empty() {
        "the printer names no default".to_owned()
    } else {
        format!("the printer's default '{declared}' is not available")
    };
    format!("{} '{picked}' ({why})", kind.word())
}

/// desktop_presets.cpp `rename_to_current`: the name's preset is asked for by its present name. Returns the old one, or
/// nothing when the name is current or unknown.
fn rename_to_current(bundle: &mut Bundle, kind: Kind, name: &mut String, announce: bool) -> CfgResult<Option<String>> {
    if name.is_empty() || bundle.whole(kind, name)?.is_some() {
        return Ok(None);
    }
    let Some(current) = bundle.renamed(kind, name).filter(|current| current != name) else { return Ok(None) };
    if announce {
        let word = kind.word();
        emit_event(&json!({"event": "warning", "tag": "PresetRenamed", "kind": word, "old_name": name, "name": current,
            "message": format!("{word} preset '{name}' is now called '{current}'; it was used under its current name. \
                                Pass the current name next time.")}));
    }
    Ok(Some(std::mem::replace(name, current)))
}

/// desktop_presets.cpp `apply_preset_renames`
fn apply_preset_renames(bundle: &mut Bundle, named: &mut NamedPresets) -> CfgResult<()> {
    rename_to_current(bundle, Kind::Printer, &mut named.printer, true)?;
    rename_to_current(bundle, Kind::Process, &mut named.process, true)?;
    for name in &mut named.filaments {
        rename_to_current(bundle, Kind::Filament, name, true)?;
    }
    Ok(())
}

/// cli_named_presets.cpp:430-446 `find_named_preset`: only the presets `--list-presets` offers are taken by name.
fn find_named_preset(bundle: &mut Bundle, kind: Kind, name: &str, allow_default: bool) -> Result<(), Refused> {
    let listed = bundle.listed(kind).map_err(internal)?;
    if !name.is_empty() && (listed.iter().any(|preset| preset.name == name) || (allow_default && name == bundle.default_process_name())) {
        return Ok(());
    }
    let similar = near_preset_names(&listed, name);
    let similar = if similar.is_empty() { similar } else { format!(" Close names: {similar}.") };
    Err((
        format!(
            "{} has no {} preset named '{name}'.{similar} See --list-presets; a preset of your own is given with --user-presets.",
            app_name(),
            kind.word()
        ),
        CLI_CONFIG_FILE_ERROR,
    ))
}

/// The binary of the package whose engine ships the printer, for a name this engine does not know
/// (cli_named_presets.cpp:885-907).
fn printer_of_another_binary(name: &str) -> Option<String> {
    let exe = std::env::current_exe().ok()?.canonicalize().ok()?;
    let exe_dir = exe.parent()?;
    use libslic3r::engine::Engine as _;
    let (dir, app, binary) = match engine_choice::current().name {
        "orca" => (libslic3r_bambu::ENGINE.engine_profiles_dir(exe_dir)?, "BambuStudio", "slicer_cli"),
        _ => (crate::cli_printer_catalog::orca_profiles_dir(exe_dir)?, "OrcaSlicer", "slicer_cli-orcaslicer"),
    };
    let model = crate::cli_printer_catalog::preset_printer_model(Some(&dir), name);
    (!model.is_empty()).then(|| format!(" This printer is in {binary} ({app}); use that binary."))
}

/// What `resolve_named_presets` leaves for the run.
#[derive(Clone)]
pub(crate) struct ResolvedPresets {
    /// `g_preset_config`: the desktop's `full_config()` of the presets.
    pub config: DynamicPrintConfig,
}

/// cli_named_presets.cpp:870-1010 `resolve_named_presets`: selects the named presets, the printer first, then its process
/// and filaments; one that is left out is the printer's own default, as when a printer is picked in the desktop app.
pub(crate) fn resolve_named_presets(named: &mut NamedPresets) -> Result<ResolvedPresets, Refused> {
    let (mut bundle, _) = Bundle::load(false).map_err(|(error, _)| (error, CLI_ENVIRONMENT_ERROR))?;
    let bundle = &mut bundle;
    if !is_bambu() {
        apply_preset_renames(bundle, named).map_err(internal)?;
        user_preset_canonical_names(bundle, named).map_err(internal)?;
    }
    if named.printer.is_empty() {
        return Err(("--process-preset and --filament-preset need --printer-preset.".to_owned(), CLI_INVALID_PARAMS));
    }
    let printer = named.printer.clone();
    find_named_preset(bundle, Kind::Printer, &printer, false).map_err(|(sentence, code)| {
        let other = printer_of_another_binary(&printer).unwrap_or_default();
        (sentence + &other, code)
    })?;
    let not_selected = |kind: &str, name: &str| (format!("{kind} preset '{name}' could not be selected."), CLI_CONFIG_FILE_ERROR);
    if !bundle.select(Kind::Printer, &printer).map_err(internal)? {
        return Err(not_selected("Printer", &printer));
    }
    // Compatibility flags against this printer, keeping the selections.
    bundle.update_compatible().map_err(internal)?;

    let mut substituted_defaults = Vec::new();
    let mut process = named.process.clone();
    if process.is_empty() {
        let declared = text(bundle.edited_config(Kind::Printer), "default_print_profile");
        process = desktop_default_process(bundle, &declared).map_err(internal)?;
        substituted_defaults.push(default_replaced_note(Kind::Process, &process, &declared));
    }
    if process.is_empty() {
        return Err((format!("Printer preset '{printer}' has no compatible process; give --process-preset."), CLI_INVALID_PARAMS));
    }
    // The built-in default process is taken only as the desktop's own fallback, never by name on the command line.
    find_named_preset(bundle, Kind::Process, &process, named.process.is_empty())?;
    let not_for = |kind: &str, name: &str| {
        (
            format!("{kind} preset '{name}' is not for printer '{printer}'. See --list-presets --printer \"{printer}\"."),
            CLI_PROCESS_NOT_COMPATIBLE,
        )
    };
    let compatible = |listed: &[ListedPreset], name: &str| listed.iter().find(|preset| preset.name == name).is_none_or(|preset| preset.is_compatible);
    if !compatible(&bundle.listed(Kind::Process).map_err(internal)?, &process) {
        return Err(not_for("Process", &process));
    }
    if !bundle.select(Kind::Process, &process).map_err(internal)? {
        return Err(not_selected("Process", &process));
    }

    let mut filaments = named.filaments.clone();
    if filaments.is_empty() {
        let declared = strings(bundle.edited_config(Kind::Printer), "default_filament_profile");
        let wanted = desktop_default_filament(bundle, &declared).map_err(internal)?;
        substituted_defaults.push(default_replaced_note(Kind::Filament, &wanted, declared.first().map_or("", String::as_str)));
        filaments.extend((!wanted.is_empty()).then_some(wanted));
    }
    if filaments.is_empty() {
        return Err((format!("Printer preset '{printer}' has no compatible filament; give --filament-preset."), CLI_INVALID_PARAMS));
    }
    let listed = bundle.listed(Kind::Filament).map_err(internal)?;
    for name in &filaments {
        find_named_preset(bundle, Kind::Filament, name, false)?;
        if !compatible(&listed, name) {
            return Err(not_for("Filament", name));
        }
    }
    if !bundle.select(Kind::Filament, &filaments[0]).map_err(internal)? {
        return Err(not_selected("Filament", &filaments[0]));
    }
    substituted_defaults.retain(|note| !note.is_empty());
    let config = apply_named_preset_selection(bundle, &printer, &process, filaments, &substituted_defaults).map_err(internal)?;
    Ok(ResolvedPresets { config })
}

/// cli_named_presets.cpp:745-868 `apply_named_preset_selection`
fn apply_named_preset_selection(
    bundle: &mut Bundle, printer: &str, process: &str, filaments: Vec<String>, substituted_defaults: &[String],
) -> CfgResult<DynamicPrintConfig> {
    // The slots as the desktop adds them, then the filaments in them.
    bundle.set_num_filaments(filaments.len())?;
    *bundle.filament_presets() = filaments;
    bundle.update_multi_material_filament_presets()?;
    if !is_bambu() {
        // A printer that runs with more filaments than were named has the rest as copies of the last one, and the new slots
        // the colour a load gives them (772-801).
        let count = bundle.filament_presets().len();
        let old_count = strings(bundle.project_config(), "filament_colour").len();
        if old_count != count {
            bundle.set_num_filaments(count)?;
            for (key, value) in [("filament_colour", "#26A69A"), ("filament_multi_colour", "#26A69A"), ("filament_colour_type", "1")] {
                let config = bundle.project_config();
                let mut slots = strings(config, key);
                if !config.has(key) {
                    continue;
                }
                slots.iter_mut().skip(old_count).for_each(|slot| *slot = value.to_owned());
                config.set_key_value(key, Box::new(libslic3r::config::ConfigOptionStrings::from_values(slots)));
            }
        }
    }
    let filaments = bundle.filament_presets().clone();
    // What the desktop app sets in the project when the printer is picked: the plate type and, on the Bambu Studio engine,
    // the nozzle statistics.
    let (bed, why) = desktop_bed_type(bundle, printer);
    bundle.project_config().set_deserialize_strict("curr_bed_type", &bed, false)?;
    if let Bundle::Bambu { bundle, .. } = bundle {
        // desktop_presets.cpp `apply_printer_pick`
        let printer = bundle.printers.get_selected_preset();
        if printer.config.option("extruder_max_nozzle_count").and_then(|opt| opt.as_vector_base()).is_some_and(|counts| counts.size() > 0) {
            bundle.nozzle_select_printer()?;
        }
    }
    if let Bundle::Snapmaker(bundle) = bundle {
        // A printer that is no Snapmaker U1 trims the filaments to its extruders (cli_snapmaker.cpp:906-918).
        if !printer.contains("Snapmaker U1") {
            trim_named_filaments_for_switch(bundle)?;
        }
    }
    let mut out = bundle.full_config()?;
    if let Bundle::Snapmaker(bundle) = bundle {
        apply_named_preset_rules(&mut out, &bundle.prints.get_edited_preset().config)?;
    }
    let used = if substituted_defaults.is_empty() { String::new() } else { format!("; used {}", substituted_defaults.join(", ")) };
    emit_event(&json!({"event": "presets_resolved", "tag": "NamedPresetsResolved", "printer": printer, "process": process,
        "filaments": filaments, "curr_bed_type": bed, "curr_bed_type_reason": why, "defaults_replaced": substituted_defaults,
        "message": format!("Settings built from {} system presets with every parent applied{used}", app_name())}));
    Ok(out)
}

/// desktop_presets.cpp `desktop_bed_type` of the printer selected: the plate's name and the reason of the choice.
fn desktop_bed_type(bundle: &mut Bundle, printer: &str) -> (String, String) {
    use crate::engine_cli::printer::{desktop_plate_type_for_own_printer, desktop_plate_type_for_printer};
    let Some(profiles) = this_engine_profiles_dir() else { return Default::default() };
    if bundle.loaded_user_preset(Kind::Printer, printer).as_deref() == Some(printer) {
        let [model, parent, bed] = ["printer_model", "inherits", "default_bed_type"].map(|key| text(bundle.edited_config(Kind::Printer), key));
        return desktop_plate_type_for_own_printer(&profiles, &model, &parent, &bed);
    }
    desktop_plate_type_for_printer(&profiles, printer).unwrap_or_default()
}

/// cli_snapmaker.cpp:906-918 `trim_named_filaments_for_switch`
fn trim_named_filaments_for_switch(bundle: &mut libslic3r_snapmaker::preset_bundle::PresetBundle) -> CfgResult<bool> {
    let printer = &bundle.printers.get_edited_preset().config;
    let extruders = printer.option("nozzle_diameter").and_then(|opt| opt.as_vector_base()).map_or(0, |nozzles| nozzles.size());
    let single_extruder_multi_material = printer.option("single_extruder_multi_material").and_then(|opt| opt.get_bool().ok()).unwrap_or(false);
    if single_extruder_multi_material || extruders == 0 || extruders == bundle.filament_presets.len() {
        return Ok(false);
    }
    bundle.set_num_filaments(extruders, "")?;
    Ok(true)
}

/// cli_snapmaker.cpp:920-964 `apply_named_preset_rules`: the floor of the filaments' volumetric speed, and the process's
/// mixed and dithering settings over the project's.
fn apply_named_preset_rules(out: &mut DynamicPrintConfig, process: &DynamicPrintConfig) -> CfgResult<()> {
    use libslic3r::config::ConfigOptionFloats;
    let speeds = out.option_mut("filament_max_volumetric_speed", false)?.and_then(|opt| opt.as_any_mut().downcast_mut::<ConfigOptionFloats>());
    let mut lifted = false;
    for speed in speeds.into_iter().flat_map(|speeds| &mut speeds.values).filter(|speed| **speed < 0.5) {
        *speed = 0.5;
        lifted = true;
    }
    if lifted {
        emit_event(&json!({"event": "warning", "tag": "MaxVolumetricSpeedCorrected",
            "message": "Too small max volumetric speed. Reset to 0.5."}));
    }
    const MIXED_KEYS: [&str; 18] = [
        "mixed_filament_gradient_mode", "mixed_filament_height_lower_bound", "mixed_filament_height_upper_bound",
        "mixed_filament_advanced_dithering", "mixed_filament_component_bias_enabled", "mixed_filament_surface_indentation",
        "mixed_filament_region_collapse", "mixed_color_layer_height_a", "mixed_color_layer_height_b", "dithering_z_step_size",
        "dithering_local_z_mode", "dithering_local_z_whole_objects", "dithering_local_z_infill", "dithering_local_z_direct_multicolor",
        "dithering_step_painted_zones_only", "mixed_filament_pointillism_pixel_size", "mixed_filament_pointillism_line_gap",
        "mixed_filament_definitions",
    ];
    out.apply_only(process, &MIXED_KEYS.map(str::to_owned), true)
}

/// cli_startup.cpp:417-445: the presets named on the command line for a run whose input is no project, or the refusal as
/// the run reports it.
pub(crate) fn resolve_for_run(options: &PartBOptions) -> Result<Option<ResolvedPresets>, Refused> {
    let mut named = options.presets.clone();
    if !named.any() {
        return Ok(None);
    }
    resolve_named_presets(&mut named).map(Some).inspect_err(|(error, _)| {
        emit_event(&json!({"event": "preset_error", "tag": "NamedPresetRefused", "message": error}));
    })
}

/// The highest filament number the model prints with (cli_named_presets.cpp:1022-1041).
fn highest_filament_used(model: &libslic3r::model::Model) -> i32 {
    let mut highest = 0;
    for object in &model.objects {
        let own = |config: &libslic3r::model::ModelConfig| if config.has("extruder") { config.extruder() } else { 0 };
        highest = highest.max(own(&object.config));
        for volume in &object.volumes {
            let printed = if is_bambu() {
                volume.get_extruders(object, &Default::default())
            } else {
                libslic3r_orca::front_end::volume_extruders(volume, object)
            };
            highest = printed.into_iter().fold(highest.max(own(&volume.config)), i32::max);
        }
        // A height range may print in a filament of its own.
        highest = object.layer_config_ranges.values().map(own).fold(highest, i32::max);
    }
    highest
}

/// `get_next_color_for_filament` of the desktop apps: the colours of filaments that are added (cli_named_presets.cpp:1112-1123).
const APP_COLOURS: [[&str; 16]; 2] = [
    [
        "#FFFF00", "#FF0000", "#0000FF", "#00FFFF", "#C0C0C0", "#FFFFFF", "#000000", "#007FFF", "#8B00FF", "#66FF00", "#FFD700", "#002364",
        "#FF00FF", "#082567", "#7FFFD4", "#FFBF00",
    ],
    [
        "#00C1AE", "#F4E2C1", "#ED1C24", "#00FF7F", "#F26722", "#FFEB31", "#7841CE", "#115877", "#ED1E79", "#2EBDEF", "#345B2F", "#800080",
        "#FA8173", "#800000", "#F7B763", "#A4C41E",
    ],
];

/// cli_named_presets.cpp:1017-1166 `add_filaments_the_model_uses`: a model with more filaments than the presets named gets copies
/// of the last one, each with its own colour, as the desktop apps add them when they load a model. `None`: the presets stay.
/// PARTIAL: the colours and mixes a 3MF of another app states are not read; such a file is no model file here yet.
pub(crate) fn add_filaments_the_model_uses(
    options: &PartBOptions, presets: &ResolvedPresets, model: &libslic3r::model::Model,
) -> Result<Option<ResolvedPresets>, Refused> {
    use libslic3r::config::ConfigOptionStrings;
    let named = strings(&presets.config, "filament_settings_id");
    let (have, highest) = (named.len(), highest_filament_used(model));
    // set_num_filaments stops at the engine's filament limit.
    let wanted = highest.min(libslic3r::engine::engine().last_filament()) as usize;
    let Some(added) = named.last().cloned().filter(|_| wanted > have) else { return Ok(None) };
    let mut more = NamedPresets { filaments: named, ..options.presets.clone() };
    more.filaments.resize(wanted, added.clone());
    let mut resolved = resolve_named_presets(&mut more)?;
    let config = &mut resolved.config;
    let mut colours = strings(config, "filament_colour");
    let now = colours.len();
    if now <= have {
        // The printer does not take that many filaments (a switch that trims them): the run keeps what the printer takes.
        return Ok(Some(resolved));
    }
    let mut multi = strings(config, "filament_multi_colour");
    for (slot, colour) in (have..now).zip(APP_COLOURS[usize::from(!is_bambu())].iter().cycle()) {
        colours[slot] = (*colour).to_owned();
        if let Some(multi) = multi.get_mut(slot) {
            multi.clone_from(&colours[slot]);
        }
    }
    config.set_key_value("filament_colour", Box::new(ConfigOptionStrings::from_values(colours)));
    if config.has("filament_multi_colour") {
        config.set_key_value("filament_multi_colour", Box::new(ConfigOptionStrings::from_values(multi)));
    }
    if is_bambu() {
        (have..now).try_for_each(|slot| crate::cli_load_settings::auto_calc_flushing_volumes(config, slot)).map_err(internal)?;
    }
    emit_event(&json!({"event": "presets_resolved", "tag": "FilamentsAddedForModel", "filaments_named": have, "filaments": now,
        "highest_filament_used": highest, "filament_added": added,
        "message": format!("The model uses filament {highest} and the run named {have}{}{} more of '{added}' were added, each with its own colour, as \
                            the desktop app adds them when it loads a model. Name every filament with --filament-preset to choose them.",
                           if have == 1 { " filament: " } else { " filaments: " }, now - have)}));
    Ok(Some(resolved))
}

/// cli_named_presets.cpp:444-471 `write_named_preset_file`: a named preset as a settings file the merge reads: its settings with
/// every parent applied, and the keys that make it a preset of its kind.
fn write_named_preset_file(dir: &Path, preset: &WholePreset, kind: Kind, stem: &str) -> Result<String, Refused> {
    let path = dir.join(format!("{stem}.json")).to_string_lossy().into_owned();
    let written = || -> anyhow::Result<()> {
        // A user preset is written as one ("User"), its parents already applied.
        preset.config.save_to_json(&path, &preset.name, if preset.is_system { "system" } else { "User" }, &preset.version)?;
        let mut doc: Value = serde_json::from_slice(&std::fs::read(&path)?)?;
        doc["type"] = match kind {
            Kind::Printer => "machine",
            _ => kind.word(),
        }
        .into();
        doc["instantiation"] = "true".into();
        if let Kind::Filament = kind {
            doc["filament_id"] = preset.filament_id.clone().into();
        }
        std::fs::write(&path, format!("{doc:#}\n"))?;
        Ok(())
    };
    written().map_err(|e| (format!("Writing the settings file for preset '{}' failed: {e}", preset.name), CLI_ENVIRONMENT_ERROR))?;
    Ok(path)
}

/// cli_named_presets.cpp:473-545 `stage_named_presets_for_project`: `--printer-preset`, with `--process-preset` and
/// `--filament-preset`, on a project 3MF: the desktop app's printer switch. The presets named are written out in full into `dir`
/// and given to the merge that `--load-settings` runs.
fn stage_named_presets_for_project(named: &mut NamedPresets, dir: &Path, merge: &mut crate::cli_load_settings::MergeFlags) -> Result<(), Refused> {
    if named.printer.is_empty() {
        return Err(("--process-preset and --filament-preset need --printer-preset.".to_owned(), CLI_INVALID_PARAMS));
    }
    let (mut bundle, _) = Bundle::load(false)?;
    let bundle = &mut bundle;
    if !is_bambu() {
        apply_preset_renames(bundle, named).map_err(internal)?;
        user_preset_canonical_names(bundle, named).map_err(internal)?;
    }
    let mut stage = |kind: Kind, name: &str, stem: &str| {
        find_named_preset(bundle, kind, name, false)?;
        let preset = bundle.whole(kind, name).map_err(internal)?;
        let preset = preset.ok_or_else(|| (format!("{} preset '{name}' could not be read", kind.word()), CLI_CONFIG_FILE_ERROR))?;
        write_named_preset_file(dir, &preset, kind, stem)
    };
    merge.load_settings.push(stage(Kind::Printer, &named.printer, "machine")?);
    // The process is named only when it is given: with none the merge takes the one the desktop selects for the new printer, or
    // keeps the project's while that printer is one it suits.
    if !named.process.is_empty() {
        merge.load_settings.push(stage(Kind::Process, &named.process, "process")?);
    }
    for (i, name) in named.filaments.iter().enumerate() {
        merge.load_filaments.push(stage(Kind::Filament, name, &format!("filament{}", i + 1))?);
    }
    merge.preset_switch = true;
    emit_event(&json!({"event": "presets_resolved", "tag": "ProjectPrinterSwitch", "printer": named.printer, "process": named.process,
        "filaments": named.filaments,
        "message": format!("The project moves to printer '{}' by name, as the desktop app's printer list does; its presets are read from this \
                            engine's own profiles, every parent applied", named.printer)}));
    Ok(())
}

/// cli_startup.cpp:417-445: the presets named on the command line for a project, staged as settings files for the merge. The
/// folder holds them for the run.
pub(crate) fn stage_for_project(options: &PartBOptions, merge: &mut crate::cli_load_settings::MergeFlags) -> Result<Option<tempfile::TempDir>, Refused> {
    let mut named = options.presets.clone();
    if !named.any() {
        return Ok(None);
    }
    let staged = tempfile::Builder::new().prefix("slicer_cli_preset-").tempdir().map_err(|e| (e.to_string(), CLI_ENVIRONMENT_ERROR)).and_then(|dir| {
        stage_named_presets_for_project(&mut named, dir.path(), merge)?;
        Ok(dir)
    });
    staged.map(Some).inspect_err(|(error, _)| {
        emit_event(&json!({"event": "preset_error", "tag": "NamedPresetRefused", "message": error}));
    })
}

/// cli_named_presets.cpp:1166-1274 `run_list_presets`: `--list-presets [--printer NAME]`, one JSON document on stdout.
/// Returns the exit code.
pub(crate) fn run_list_presets(printer_name: &str) -> i32 {
    let mut out = json!({"engine": match engine_choice::current().name {
        "snapmaker" => "snapmaker",
        "orca" => "orcaslicer",
        _ => "bambustudio",
    }});
    let code = match list_presets(printer_name, &mut out) {
        Ok(code) => code,
        Err((error, code)) => {
            out["error"] = error.into();
            code
        }
    };
    println!("{out:#}");
    code
}

fn list_presets(printer_name: &str, out: &mut Value) -> Result<i32, Refused> {
    let (mut bundle, report) = Bundle::load(true)?;
    let bundle = &mut bundle;
    let failed = internal;
    // `--user-presets`: what the import loaded, and the names a system preset kept.
    if user_presets_given() {
        out["user_presets"] = report.loaded.into();
        for (key, presets) in [("user_preset_clashes", report.clashes), ("user_preset_duplicates", report.duplicates)] {
            if !presets.is_empty() {
                out[key] = presets.into();
            }
        }
    }
    if printer_name.is_empty() {
        let printers = bundle.listed(Kind::Printer).map_err(failed)?.into_iter().map(|p| {
            let mut entry = json!({"name": p.name, "printer_model": p.printer_model});
            if !p.is_system {
                entry["user"] = true.into();
            }
            entry
        });
        out["printers"] = printers.collect();
        return Ok(0);
    }
    let mut printer_name = printer_name.to_owned();
    if !is_bambu() {
        if let Some(old) = rename_to_current(bundle, Kind::Printer, &mut printer_name, false).map_err(failed)? {
            out["renamed_from"] = old.into();
        }
    }
    let mut named = NamedPresets { printer: printer_name, ..Default::default() };
    user_preset_canonical_names(bundle, &mut named).map_err(failed)?;
    let printer_name = named.printer;
    let printers = bundle.listed(Kind::Printer).map_err(failed)?;
    if !printers.iter().any(|p| p.name == printer_name) {
        out["error"] = format!("No printer preset named '{printer_name}'.").into();
        let similar = near_preset_names(&printers, &printer_name);
        if !similar.is_empty() {
            out["close_names"] = similar.into();
        }
        return Ok(CLI_CONFIG_FILE_ERROR);
    }
    bundle.select(Kind::Printer, &printer_name).map_err(failed)?;
    bundle.update_compatible().map_err(failed)?;
    // The process and filament a slice with only --printer-preset takes.
    let declared_process = text(bundle.edited_config(Kind::Printer), "default_print_profile");
    let declared_filaments = strings(bundle.edited_config(Kind::Printer), "default_filament_profile");
    let process = desktop_default_process(bundle, &declared_process).map_err(failed)?;
    let filament = desktop_default_filament(bundle, &declared_filaments).map_err(failed)?;
    let notes = [
        default_replaced_note(Kind::Process, &process, &declared_process),
        default_replaced_note(Kind::Filament, &filament, declared_filaments.first().map_or("", String::as_str)),
    ];
    let mut names = |kind| -> Result<Vec<String>, Refused> {
        Ok(bundle.listed(kind).map_err(failed)?.into_iter().filter(|p| p.is_compatible).map(|p| p.name).collect())
    };
    out["processes"] = names(Kind::Process)?.into();
    out["filaments"] = names(Kind::Filament)?.into();
    out["default_bed_type"] = desktop_bed_type(bundle, &printer_name).0.into();
    out["printer"] = printer_name.into();
    out["default_process"] = process.into();
    out["default_filaments"] = if filament.is_empty() { json!([]) } else { json!([filament]) };
    out["defaults_replaced"] = notes.into_iter().filter(|note| !note.is_empty()).collect();
    Ok(0)
}

/// The settings files of `--config`, `--machine`, `--process` and `--filament`, in the order they are laid.
pub(crate) type ProfileFiles<'a> = [(&'static str, Option<&'a Path>); 4];

/// cli_load_slice_inputs.cpp:272-332 `load_named_and_file_profiles`: the settings of the named presets, and those of the
/// settings files over them.
///
/// `merges`: the settings files of `--load-settings` come over them, so that the engine's defaults are under them, as they
/// are in the C++ for every run.
pub(crate) fn load_named_and_file_profiles(
    presets: Option<&ResolvedPresets>, files: &ProfileFiles, merges: bool, verbose: bool,
) -> anyhow::Result<BaseSettings> {
    let config = if merges { libslic3r::app_slice::set_default_config()? } else { DynamicPrintConfig::new() };
    let mut base = BaseSettings { config, plate_chosen: presets.is_some(), nozzle_map_supplied: false, flags_changed: Default::default() };
    if let Some(presets) = presets {
        base.config.apply(&presets.config, true)?;
        // Before a settings file can replace the ids: it is no proof that they were picked from this engine's presets.
        libslic3r::app_slice::record_named_presets(
            text(&presets.config, "printer_settings_id"), text(&presets.config, "print_settings_id"),
            strings(&presets.config, "filament_settings_id"),
        );
    }
    load_profile_files(files, &mut base, verbose)?;
    if libslic3r::probe_enabled("DUMP_BASE_SETTINGS") {
        eprintln!("{}", serde_json::to_string_pretty(&base.settings()?).unwrap_or_default());
    }
    Ok(base)
}

/// The files `--config`, `--machine`, `--process` and `--filament` over the settings loaded so far, each with the presets it
/// inherits.
pub(crate) fn load_profile_files(files: &ProfileFiles, base: &mut BaseSettings, verbose: bool) -> anyhow::Result<()> {
    for &(kind, path) in files {
        let Some(path) = path else { continue };
        base.plate_chosen |= json_file_has_key(Some(path), "curr_bed_type");
        // load_profile (285-311)
        let source = format!("profile:{kind}:{}", path.display());
        if load_json_config(path, &mut base.config, verbose, &source, &mut base.nozzle_map_supplied) {
            apply_file_inherits(path, kind, &mut base.config, verbose)?;
            continue;
        }
        emit_event(&json!({"event": "config_load_failed", "tag": "ProfileLoadFailed", "kind": kind, "path": path.to_string_lossy(),
            "message": format!("Failed to load {kind} config; slicing continues with the previously resolved settings")}));
        eprintln!("Warning: Failed to load {kind} config");
        libslic3r::app_slice::add_failure_reason(format!("The {kind} file {} could not be read, so its settings were not used.", path.display()));
    }
    Ok(())
}

/// cli_named_presets.cpp:89-150 `apply_file_inherits`
pub(crate) fn apply_file_inherits(path: &Path, kind: &str, config: &mut DynamicPrintConfig, verbose: bool) -> CfgResult<()> {
    let doc = std::fs::read(path).ok().and_then(|text| serde_json::from_slice::<Value>(&text).ok());
    match doc.and_then(|doc| inherited_settings_of_file(path, kind, &doc, verbose)) {
        Some(with_parents) => config.apply(&with_parents, true),
        None => Ok(()),
    }
}

/// The presets of this engine a settings file inherits from, with the file's own settings over them.
pub(crate) fn inherited_settings_of_file(path: &Path, kind: &str, doc: &Value, verbose: bool) -> Option<DynamicPrintConfig> {
    let name = doc.get("inherits")?.as_str().filter(|name| !name.is_empty())?;
    let file_inherits = libslic3r::faithful_gate("CLI_FILE_INHERITS");
    if file_inherits && doc.get("from").is_some_and(|v| !v.is_string()) {
        return None;
    }
    match crate::desktop_presets::apply_inherited_settings(this_engine_profiles_dir().as_deref(), path, kind) {
        Inherited::None => None,
        Inherited::Resolved(settings) => {
            if file_inherits && verbose {
                println!("Applied {name}, the preset {} inherits", path.display());
            }
            Some(settings)
        }
        // A system preset under a former name, or one that --user-presets gave.
        Inherited::NotBundled { parent, kind, own } => {
            let mut full = crate::cli_user_presets::preset_full_config(kind, &parent)?;
            full.apply(&own, true).ok()?;
            full.set_deserialize_strict("inherits", &parent, false).ok()?;
            if verbose {
                println!("Applied user preset {parent}, the preset {} inherits", path.display());
            }
            Some(full)
        }
    }
}
