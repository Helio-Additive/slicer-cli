//! The presets of a person (cli_user_presets.cpp): `--user-presets`, imported by the engine's own rules over its system
//! presets, and the parents a settings file names.

use crate::cli_named_presets::{app_title, is_orca, is_snapmaker, Bundle, Kind, NamedPresets, Refused, WholePreset};
use libslic3r::app_slice::emit_event;
use libslic3r::config::nlohmann_json;
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r::utils::{CLI_CONFIG_FILE_ERROR, CLI_ENVIRONMENT_ERROR, CLI_FILE_NOTFOUND};
use serde_json::{json, Value};
use std::collections::{HashMap, HashSet};
use std::io::Read;
use std::path::{Path, PathBuf};

/// `collection_of`: the kind of preset a file's type names.
fn kind_of(r#type: &str) -> Option<Kind> {
    match r#type {
        "machine" => Some(Kind::Printer),
        "process" => Some(Kind::Process),
        "filament" => Some(Kind::Filament),
        _ => None,
    }
}

static INPUTS: std::sync::OnceLock<Vec<String>> = std::sync::OnceLock::new();

/// cli_user_presets.cpp:243-251 `set_user_preset_inputs`, once for the run.
pub(crate) fn set_user_preset_inputs(paths: &[String]) {
    let absolute = |path: &String| {
        // boost's `absolute` puts the working folder before the path and changes nothing in it; an empty path is that folder.
        std::env::current_dir().map_or_else(
            |_| path.clone(),
            |folder| if path.is_empty() { folder } else { folder.join(path) }.to_string_lossy().into_owned(),
        )
    };
    let _ = INPUTS.set(paths.iter().map(absolute).collect());
}

fn inputs() -> &'static [String] {
    INPUTS.get().map_or(&[], Vec::as_slice)
}

pub(crate) fn user_presets_given() -> bool {
    !inputs().is_empty()
}

/// cli_user_presets.cpp:43-52 `archive_kinds`: the archives this engine's import opens.
fn archive_kinds() -> &'static [&'static str] {
    if is_snapmaker() {
        &[".orca_printer", ".orca_filament", ".zip"]
    } else if is_orca() {
        &[".orca_printer", ".orca_bundle", ".orca_filament", ".zip"]
    } else {
        &[".bbscfg", ".bbsflmt", ".zip"]
    }
}

fn is_archive(path: &str) -> bool {
    let path = path.to_lowercase();
    archive_kinds().iter().any(|kind| path.ends_with(kind))
}

fn is_json(path: &str) -> bool {
    path.to_lowercase().ends_with(".json")
}

fn kinds_text() -> String {
    std::iter::once(".json").chain(archive_kinds().iter().copied()).collect::<Vec<_>>().join(", ")
}

/// One preset an input holds: a .json file, or a .json member of an archive.
#[derive(Clone)]
struct Entry {
    /// The file given, or found in a folder.
    input: String,
    /// The file, or `archive!member`.
    source: String,
    name: String,
    inherits: String,
    r#type: &'static str,
}

impl Entry {
    fn key(&self) -> (&'static str, String) {
        (self.r#type, self.name.clone())
    }

    fn parent_key(&self) -> (&'static str, String) {
        (self.r#type, self.inherits.clone())
    }

    fn kind(&self) -> Kind {
        kind_of(self.r#type).expect("a kind of preset")
    }
}

/// cli_user_presets.cpp:103-160 `read_entry`: one preset document. The engine skips a document that lacks any of these
/// without a word; here it is a refusal naming what to add.
fn read_entry(text: &[u8], input: &str, source: String) -> Result<Entry, String> {
    let app = app_title();
    let doc = nlohmann_json::parse_strict(text).map_err(|(nlohmann_json::Error::Parse(e) | nlohmann_json::Error::Other(e))| {
        format!("{source} is not a preset file {app} reads: its JSON does not parse ({e}). Give a preset file the desktop app saved or exported.")
    })?;
    if !doc.is_object() {
        return Err(format!("{source} is not a preset file: it holds no JSON object."));
    }
    let text_of = |key: &str| doc.get(key).and_then(Value::as_str).unwrap_or_default().to_owned();
    let (name, inherits, version) = (text_of("name"), text_of("inherits"), text_of("version"));
    if name.is_empty() {
        return Err(format!("{source} has no \"name\": a user preset is picked by its name. Add \"name\" to the file."));
    }
    // The desktop app's save dialog refuses these characters (SavePresetDialog.cpp `unusable_symbols`).
    if let Some(bad) = name.chars().find(|c| "<>[]:/\\|?*\"".contains(*c)) {
        return Err(format!(
            "{source}: preset name '{name}' holds '{bad}', which the desktop app does not allow in a preset name (none of <>[]:/\\|?*\" may \
             appear). Rename the preset."
        ));
    }
    if libslic3r::semver::Semver::parse(&version).is_none() {
        let stated = if version.is_empty() { String::new() } else { format!(" ('{version}')") };
        return Err(format!(
            "{source} (preset '{name}') has no \"version\" {app} reads{stated}: the import skips such a preset. Add \"version\", for example \
             \"2.0.0.0\"."
        ));
    }
    let kinds = [("printer_settings_id", "machine"), ("print_settings_id", "process"), ("filament_settings_id", "filament")];
    let Some((_, r#type)) = kinds.into_iter().find(|(key, _)| doc.get(key).is_some()) else {
        return Err(format!(
            "{source} (preset '{name}') names none of printer_settings_id, print_settings_id, filament_settings_id, the key the import reads to \
             tell a printer, process or filament preset. Add the one for its kind, set to the preset's name, as the desktop app saves it."
        ));
    };
    Ok(Entry { input: input.to_owned(), source, name, inherits, r#type })
}

/// cli_user_presets.cpp:162-198 `read_archive`: every .json member, as the import extracts them.
fn read_archive(path: &str, out: &mut Vec<Entry>) -> Result<(), String> {
    let Some(mut zip) = std::fs::File::open(path).ok().and_then(|file| zip::ZipArchive::new(file).ok()) else {
        return Err(format!(
            "{path} is not an archive {} imports (it does not open as a zip). Give the file the desktop app's export wrote.",
            app_title()
        ));
    };
    for i in 0..zip.len() {
        let unreadable = |member: &str| format!("{path}: member {member} cannot be read.");
        // A member stored in a way that cannot be opened still has its name.
        let member = zip.by_index_raw(i).map(|member| member.name().to_owned()).map_err(|_| unreadable(&i.to_string()))?;
        let base = member.rsplit(['/', '\\']).next().unwrap_or_default();
        if member.ends_with('/') || !is_json(base) || base == "bundle_structure.json" {
            continue;
        }
        let mut text = Vec::new();
        if !zip.by_index(i).is_ok_and(|mut file| file.read_to_end(&mut text).is_ok()) {
            return Err(unreadable(&member));
        }
        out.push(read_entry(&text, path, format!("{path}!{member}"))?);
    }
    Ok(())
}

/// The files of a folder and of those in it that the import takes, sorted by path.
fn preset_files_in(folder: &str) -> Vec<String> {
    let files = walkdir::WalkDir::new(folder).into_iter().filter_map(Result::ok).filter(|entry| entry.path().is_file());
    let mut files: Vec<String> = files.map(|entry| entry.path().to_string_lossy().into_owned()).filter(|path| is_json(path) || is_archive(path)).collect();
    files.sort_unstable();
    files
}

/// cli_user_presets.cpp:249-263 `user_preset_files`: the inputs and the preset files in those that are folders.
pub(crate) fn user_preset_files(inputs: &[String]) -> Vec<String> {
    let mut files = Vec::new();
    for input in inputs {
        files.push(input.clone());
        if Path::new(input).is_dir() {
            let in_folder = walkdir::WalkDir::new(input).into_iter().filter_map(Result::ok).filter(|entry| entry.path().is_file());
            files.extend(in_folder.map(|entry| entry.path().to_string_lossy().into_owned()).filter(|path| is_json(path) || is_archive(path)));
        }
    }
    files
}

/// The same of the inputs of the run (line 265).
pub(crate) fn user_preset_files_of_run() -> Vec<String> {
    user_preset_files(inputs())
}

/// cli_user_presets.cpp:200-239 `collect_files`: the files of the inputs, in the order given.
fn collect_files() -> Result<Vec<String>, Refused> {
    let mut files = Vec::new();
    for input in inputs() {
        let path = Path::new(input);
        if !path.exists() {
            return Err((
                format!("--user-presets: nothing at '{input}'. Give a preset file, a desktop export archive or a folder of them."),
                CLI_FILE_NOTFOUND,
            ));
        }
        if path.is_dir() {
            let found = preset_files_in(input);
            if found.is_empty() {
                return Err((
                    format!("--user-presets: the folder '{input}' holds no preset file {} imports ({}).", app_title(), kinds_text()),
                    CLI_FILE_NOTFOUND,
                ));
            }
            files.extend(found);
        } else if is_json(input) || is_archive(input) {
            files.push(input.clone());
        } else {
            return Err((
                format!("--user-presets: '{input}' is not a file kind {} imports; it takes {}, or a folder of them.", app_title(), kinds_text()),
                CLI_CONFIG_FILE_ERROR,
            ));
        }
    }
    Ok(files)
}

/// `UserPresetReport`: what the import did.
#[derive(Clone, Default)]
pub(crate) struct UserPresetReport {
    pub loaded: Vec<Value>,
    pub clashes: Vec<Value>,
    pub duplicates: Vec<Value>,
}

/// cli_user_presets.cpp:341-383: a copy of an archive without the presets the rules dropped; the engine imports an archive
/// whole.
fn copy_without(archive: &str, copy: &Path, dropped: &HashSet<String>) -> Option<()> {
    std::fs::create_dir_all(copy.parent()?).ok()?;
    let mut zip = zip::ZipArchive::new(std::fs::File::open(archive).ok()?).ok()?;
    let mut out = zip::ZipWriter::new(std::fs::File::create(copy).ok()?);
    for i in 0..zip.len() {
        let member = zip.by_index_raw(i).ok()?;
        if !dropped.contains(&format!("{archive}!{}", member.name())) {
            out.raw_copy_file(member).ok()?;
        }
    }
    out.finish().ok().map(drop)
}

/// cli_user_presets.cpp:275-463 `import_user_presets`: the presets of the inputs over the system presets of `bundle`.
/// `data_dir`: the folder of the run.
pub(crate) fn import_user_presets(bundle: &mut Bundle, data_dir: &Path) -> Result<UserPresetReport, Refused> {
    let mut report = UserPresetReport::default();
    let mut files = collect_files()?;
    let failed = |e: libslic3r::config::ConfigurationError| (format!("--user-presets: the import failed: {e}"), CLI_CONFIG_FILE_ERROR);

    // What each input holds, read before the import so that a preset the engine would skip in silence is named.
    let mut entries = Vec::new();
    for file in &files {
        if is_archive(file) {
            read_archive(file, &mut entries).map_err(|error| (error, CLI_CONFIG_FILE_ERROR))?;
            continue;
        }
        let text = std::fs::read(file).map_err(|e| (format!("--user-presets: {file} cannot be read ({e})."), CLI_FILE_NOTFOUND))?;
        entries.push(read_entry(&text, file, file.clone()).map_err(|error| (error, CLI_CONFIG_FILE_ERROR))?);
    }

    // The engine's rules before the import: a user preset of a system preset's name is not loaded, the system preset stays;
    // a name an earlier input gave is not loaded again.
    let mut wanted: Vec<Entry> = Vec::new();
    let mut by_name: HashMap<(&str, String), usize> = HashMap::new();
    let mut dropped = HashSet::new();
    for entry in entries {
        if bundle.shipped(entry.kind(), &entry.name).map_err(failed)? {
            report.clashes.push(json!({"name": entry.name, "type": entry.r#type, "source": entry.source}));
            dropped.insert(entry.source);
        } else if let Some(&kept) = by_name.get(&entry.key()) {
            report.duplicates.push(json!({"name": entry.name, "type": entry.r#type, "source": entry.source, "kept": wanted[kept].source}));
            dropped.insert(entry.source);
        } else {
            by_name.insert(entry.key(), wanted.len());
            wanted.push(entry);
        }
    }
    // Every parent must be known: a system preset of this engine or another user preset given here.
    for entry in wanted.iter().filter(|entry| !entry.inherits.is_empty()) {
        if !by_name.contains_key(&entry.parent_key()) && bundle.engine_parent(entry.kind(), &entry.inherits).map_err(failed)?.is_none() {
            return Err((missing_parent_sentence(&entry.source, &entry.name, &entry.inherits), CLI_CONFIG_FILE_ERROR));
        }
    }

    for (index, file) in files.iter_mut().enumerate().filter(|(_, file)| is_archive(file)) {
        let prefix = format!("{file}!");
        if !dropped.iter().any(|source| source.starts_with(&prefix)) {
            continue;
        }
        let name = Path::new(&*file).file_name().unwrap_or_default();
        let copy: PathBuf = data_dir.join("user_preset_archives").join(index.to_string()).join(name);
        let copied = copy_without(file, &copy, &dropped);
        let copy = copy.to_string_lossy().into_owned();
        if copied.is_none() {
            return Err((
                format!(
                    "--user-presets: a copy of {file} without its skipped presets could not be written to {copy}. Check the free space of the \
                     temp folder, or give the presets without the duplicates."
                ),
                CLI_ENVIRONMENT_ERROR,
            ));
        }
        wanted.iter_mut().filter(|entry| entry.input == *file).for_each(|entry| entry.input.clone_from(&copy));
        *file = copy;
    }

    // The import: a preset at a time over the presets loaded so far, so a parent has to be in before its child. Loose files go
    // parents first; an archive is imported again while it still holds a preset whose parent came in after it.
    let mut order = Vec::new();
    let mut done = HashSet::new();
    for index in 0..wanted.len() {
        visit(index, 0, &wanted, &by_name, &mut done, &mut order);
    }
    order.extend(files.iter().filter(|file| is_archive(file)).cloned());
    let mut loaded = vec![false; wanted.len()];
    for _pass in 0..=wanted.len() {
        if order.is_empty() {
            break;
        }
        let before = loaded.iter().filter(|loaded| **loaded).count();
        bundle.import_presets(&order, data_dir);
        for (entry, loaded) in wanted.iter().zip(&mut loaded) {
            *loaded = bundle.loaded_user_preset(entry.kind(), &entry.name).is_some();
        }
        // Files whose presets are all in leave the next pass.
        order.retain(|file| wanted.iter().zip(&loaded).any(|(entry, loaded)| entry.input == *file && !loaded));
        if loaded.iter().filter(|loaded| **loaded).count() == before {
            break;
        }
    }
    for entry in &wanted {
        let Some(name) = bundle.loaded_user_preset(entry.kind(), &entry.name) else {
            let parent = if !entry.inherits.is_empty() && by_name.contains_key(&entry.parent_key()) {
                format!(" (its parent '{}' did not load either: check that the presets do not inherit each other in a loop)", entry.inherits)
            } else {
                String::new()
            };
            return Err((
                format!(
                    "{}: {} did not load user preset '{}'{parent}. Check the file against one the desktop app exports.",
                    entry.source, app_title(), entry.name
                ),
                CLI_CONFIG_FILE_ERROR,
            ));
        };
        report.loaded.push(json!({"name": name, "type": entry.r#type, "inherits": entry.inherits, "source": entry.source}));
    }
    bundle.update_compatible().map_err(failed)?;
    Ok(report)
}

/// The order of the loose files: each after the one that holds its parent.
fn visit(
    index: usize, depth: usize, wanted: &[Entry], by_name: &HashMap<(&str, String), usize>, done: &mut HashSet<usize>, order: &mut Vec<String>,
) {
    if depth > wanted.len() || done.contains(&index) {
        return;
    }
    let entry = &wanted[index];
    if let Some(&parent) = by_name.get(&entry.parent_key()).filter(|_| !entry.inherits.is_empty()) {
        visit(parent, depth + 1, wanted, by_name, done, order);
    }
    if done.insert(index) && !is_archive(&entry.input) {
        order.push(entry.input.clone());
    }
}

/// cli_user_presets.cpp:465-503 `check_user_presets`, with cli_startup.cpp:352-359: every input imported once before anything
/// reads them; what cannot be used refuses the run.
pub(crate) fn check_user_presets() -> Result<(), Refused> {
    if !user_presets_given() {
        return Ok(());
    }
    let bundle = Bundle::load(false).inspect_err(|(error, _)| {
        emit_event(&json!({"event": "preset_error", "tag": "UserPresetRefused", "message": error}));
    })?;
    let report = bundle.1;
    let app = app_title();
    let word = |value: &Value, key: &str| value[key].as_str().unwrap_or_default().to_owned();
    for clash in &report.clashes {
        let (name, source) = (word(clash, "name"), word(clash, "source"));
        emit_event(&json!({"event": "preset_warning", "tag": "UserPresetNameClash", "name": name, "type": clash["type"], "source": source,
            "message": format!("User preset '{name}' ({source}) has the name of a {app} system preset; the system preset '{name}' is used, as the \
                                desktop app's import keeps it. Give the user preset another \"name\" to use it.")}));
    }
    for double in &report.duplicates {
        let (name, source, kept) = (word(double, "name"), word(double, "source"), word(double, "kept"));
        emit_event(&json!({"event": "preset_warning", "tag": "UserPresetDuplicate", "name": name, "type": double["type"], "source": source,
            "kept": kept, "message": format!("User preset '{name}' is given twice; the one in {kept} is used and the one in {source} is not.")}));
    }
    let names: Vec<String> = report.loaded.iter().map(|preset| word(preset, "name")).collect();
    let plural = if names.len() == 1 { "" } else { "s" };
    emit_event(&json!({"event": "presets_resolved", "tag": "UserPresetsLoaded", "presets": report.loaded,
        "message": format!("{} user preset{plural} loaded with {app}'s import: {}. Pick them by name with --printer-preset, --process-preset, \
                            --filament-preset.", names.len(), names.join(", "))}));
    // The settings files look their parents up in the same presets.
    PRESETS.with(|presets| *presets.borrow_mut() = Some(Some(bundle.0)));
    Ok(())
}

/// cli_user_presets.cpp:533-545 `user_preset_canonical_names`: a preset of an OrcaSlicer bundle by its own name.
pub(crate) fn user_preset_canonical_names(bundle: &mut Bundle, named: &mut NamedPresets) -> libslic3r::config::CfgResult<()> {
    let printer = std::iter::once((Kind::Printer, &mut named.printer));
    let filaments = named.filaments.iter_mut().map(|name| (Kind::Filament, name));
    for (kind, name) in printer.chain(std::iter::once((Kind::Process, &mut named.process))).chain(filaments) {
        if name.is_empty() || bundle.whole(kind, name)?.is_some() {
            continue;
        }
        if let Some(loaded) = bundle.loaded_user_preset(kind, name) {
            *name = loaded;
        }
    }
    Ok(())
}

/// cli_user_presets.cpp:269-273 `missing_parent_sentence`
pub(crate) fn missing_parent_sentence(file: &str, preset: &str, parent: &str) -> String {
    format!(
        "{file}: preset '{preset}' inherits '{parent}', which is neither a {} system preset nor a preset given with --user-presets, so its \
         parent's settings are unknown. Give the parent's preset file with --user-presets, or set \"inherits\" to a preset --list-presets shows.",
        app_title()
    )
}

std::thread_local! {
    /// The presets of the run, loaded on the first lookup and kept.
    static PRESETS: std::cell::RefCell<Option<Option<Bundle>>> = const { std::cell::RefCell::new(None) };
}

/// cli_user_presets.cpp:499-531 `preset_full_config`: the settings of a preset as the engine loads it, also by a former name
/// and one that --user-presets gave.
pub(crate) fn preset_full_config(r#type: &str, name: &str) -> Option<DynamicPrintConfig> {
    let kind = kind_of(r#type)?;
    PRESETS.with(|presets| {
        let mut presets = presets.borrow_mut();
        let bundle = presets.get_or_insert_with(|| Bundle::load(false).ok().map(|(bundle, _)| bundle)).as_mut()?;
        let preset: Option<WholePreset> = bundle.engine_parent(kind, name).ok().flatten().or_else(|| {
            // An OrcaSlicer bundle's preset by its own name.
            let loaded = bundle.loaded_user_preset(kind, name)?;
            bundle.whole(kind, &loaded).ok().flatten()
        });
        Some(preset?.config)
    })
}

/// cli_named_presets.cpp:152-179 `refuse_unknown_parent`, for each settings file of a run in the order of
/// cli_startup.cpp:360-371: a parent known nowhere refuses the run before anything loads.
pub(crate) fn refuse_unknown_parents(files: &crate::cli_named_presets::ProfileFiles) -> Result<(), Refused> {
    let profiles = crate::cli_named_presets::this_engine_profiles_dir();
    let [bundle, machine, process, filament] = files;
    for (kind, file) in [machine, process, filament, bundle] {
        let Some(why) = file.and_then(|file| refuse_unknown_parent(profiles.as_deref(), file, kind)) else { continue };
        emit_event(&json!({"event": "preset_error", "tag": "PresetParentUnknown", "message": why}));
        return Err((why, CLI_CONFIG_FILE_ERROR));
    }
    Ok(())
}

fn refuse_unknown_parent(profiles: Option<&Path>, file: &Path, kind: &str) -> Option<String> {
    // The loader reports a file that cannot be read.
    let doc = nlohmann_json::parse(&std::fs::read(file).ok()?).ok()?;
    let text = |key: &str| match doc.get(key) {
        None => Some(String::new()),
        Some(Value::String(text)) => Some(text.clone()),
        Some(_) => None,
    };
    let (name, parent) = (text("name")?, text("inherits")?);
    let r#type = crate::desktop_presets::settings_file_kind(&doc, kind)?;
    if parent.is_empty()
        || profiles.is_some_and(|profiles| crate::desktop_presets::load_bundled_system_preset(profiles, r#type, &parent, None).is_some())
        || preset_full_config(r#type, &parent).is_some()
    {
        return None;
    }
    Some(missing_parent_sentence(&file.to_string_lossy(), &name, &parent))
}
