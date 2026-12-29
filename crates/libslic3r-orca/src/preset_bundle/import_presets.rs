//! PresetBundle.cpp `import_presets`, `import_json_presets`: presets of a person's own, from files the desktop app saved or
//! exported, beside the engine's.

use crate::preset::{extend_default_config_length, normalize, remove_invalid_keys, Preset, PresetCollection};
use super::PresetBundle;
use libslic3r::config::{CfgResult, ConfigBase, ConfigOptionResolver, ForwardCompatibilitySubstitutionRule};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use libslic3r_snapmaker::config_access::ConfigAccess;
use libslic3r_snapmaker::preset::{string_mut, text, Type};
use libslic3r_snapmaker::preset_bundle::import_presets::{extract_presets, read_preset_file, PresetFile, BUNDLE_STRUCTURE};
use serde_json::Value;
use std::collections::BTreeMap;
use std::io::Read;
use std::path::{Path, PathBuf};

/// The two bed files a printer bundle can carry (2310-2318): the setting, and the name of the file in the archive.
const BED_ASSET_SLOTS: [(&str, &str); 2] = [("bed_custom_texture", "texture"), ("bed_custom_model", "model")];

/// `PRESET_LOCAL_DIR`
const PRESET_LOCAL_DIR: &str = "_local";

/// An archive with a `bundle_structure.json`: its presets are named after it.
struct Bundle {
    /// `<data_dir>/user/default/_local/<id>`
    dir: PathBuf,
    /// Validated names of bed files (2417-2451): the members that are no presets, and the setting with its value by the
    /// member of the printer.
    bed_members: Vec<String>,
    bed_paths: BTreeMap<String, BTreeMap<&'static str, String>>,
}

fn zip_slashes(name: &str) -> String {
    name.replace('\\', "/")
}

/// utils.cpp:1292-1320 `is_path_within_root` of a folder this run made: no link in it can lead out.
fn is_path_within_root(rel_path: &str) -> bool {
    let is_separator = |c: char| c == '/' || c == '\\';
    !rel_path.is_empty()
        && !rel_path.starts_with(is_separator)
        && rel_path.as_bytes().get(1) != Some(&b':')
        && !rel_path.contains('\0')
        && !rel_path.split(is_separator).any(|part| part == "..")
}

/// PresetBundle.cpp:2378-2403 `accepted_bed_zip_name`: `bed/<digits>/<stem><ext>` with an extension the bed dialog takes. Its
/// name, folder and file name.
fn accepted_bed_zip_name(raw: &str, option: &str, stem: &str) -> Option<(String, String, String)> {
    let name = zip_slashes(raw);
    let (folder, file_name) = name.strip_prefix("bed/")?.split_once('/')?;
    let extension = file_name.strip_prefix(stem)?.strip_prefix('.')?.to_lowercase();
    let allowed: &[&str] = if option == "bed_custom_texture" { &["png", "svg"] } else { &["stl"] };
    let accepted = !name.contains("..") && !folder.is_empty() && folder.bytes().all(|c| c.is_ascii_digit()) && allowed.contains(&extension.as_str());
    accepted.then(|| (name.clone(), folder.to_owned(), file_name.to_owned()))
}

/// PresetBundle.cpp:9465-9505 `BundleMetadata::load_from_json`: the bundle's id, nothing where a value is of another kind.
fn bundle_id(manifest: &Value) -> Option<String> {
    let of_kind = |key: &str, kind: &dyn Fn(&Value) -> bool| manifest.get(key).is_none_or(kind);
    let names = |value: &Value| value.as_array().is_some_and(|names| names.iter().all(Value::is_string));
    let instead = |key: &str, former: &str| of_kind(if manifest.get(key).is_some() { key } else { former }, &Value::is_string);
    let well_formed = of_kind("id", &Value::is_string)
        && instead("name", "bundle_id")
        && of_kind("version", &Value::is_string)
        && instead("description", "bundle_type")
        && of_kind("author", &Value::is_string)
        && ["imported_time", "updated_time"].iter().all(|key| of_kind(key, &|value| value.is_number() || value.is_boolean()))
        && ["print_presets", "filament_presets", "printer_presets"].iter().all(|key| of_kind(key, &names));
    well_formed.then(|| manifest.get("id").and_then(Value::as_str).unwrap_or_default().to_owned())
}

/// `boost::uuids::random_generator()()` in words.
fn random_uuid() -> String {
    use std::hash::{BuildHasher, Hasher};
    let word = || std::collections::hash_map::RandomState::new().build_hasher().finish();
    let (high, low) = (word(), word());
    format!(
        "{:08x}-{:04x}-4{:03x}-{:04x}-{:012x}",
        high >> 32, (high >> 16) & 0xffff, high & 0xfff, (low >> 48) & 0x3fff | 0x8000, low & 0xffff_ffff_ffff
    )
}

/// PresetBundle.cpp:2617-2680: what an archive's `bundle_structure.json` says of it. `None`: it has none. `Err`: its id leads
/// out of the folder of the bundles, and the archive is not imported.
fn read_bundle(archive: &Path, data_dir: &Path) -> Result<Option<Bundle>, ()> {
    let Some(mut zip) = std::fs::File::open(archive).ok().and_then(|file| zip::ZipArchive::new(file).ok()) else { return Err(()) };
    let mut text = Vec::new();
    if !zip.by_name(BUNDLE_STRUCTURE).is_ok_and(|mut member| member.read_to_end(&mut text).is_ok()) {
        return Ok(None);
    }
    let Ok(manifest) = serde_json::from_slice::<Value>(&text) else { return Ok(None) };
    let Some(mut id) = bundle_id(&manifest) else { return Ok(None) };
    if id.is_empty() {
        id = random_uuid();
    }
    if !is_path_within_root(&id) {
        return Err(());
    }
    let mut bundle = Bundle { dir: data_dir.join("user").join("default").join(PRESET_LOCAL_DIR).join(&id), bed_members: Vec::new(), bed_paths: BTreeMap::new() };
    let members: Vec<String> = zip.file_names().map(zip_slashes).collect();
    for (printer, assets) in manifest.get("printer_asset").and_then(Value::as_object).into_iter().flatten() {
        if !members.contains(printer) {
            continue;
        }
        for (option, stem) in BED_ASSET_SLOTS {
            let raw = assets.get(option).and_then(Value::as_str);
            let Some((member, folder, file_name)) = raw.and_then(|raw| accepted_bed_zip_name(raw, option, stem)) else { continue };
            // `stage_bed_asset` (2454-2481): a file the archive lacks is left out.
            if zip.by_name(&member).is_ok_and(|mut file| std::io::copy(&mut file, &mut std::io::sink()).is_ok()) {
                let path = bundle.dir.join("bed").join(folder).join(file_name);
                bundle.bed_paths.entry(printer.clone()).or_default().insert(option, path.to_string_lossy().into_owned());
            }
            bundle.bed_members.push(member);
        }
    }
    Ok(Some(bundle))
}

impl PresetBundle {
    fn collection_mut(&mut self, r#type: Type) -> &mut PresetCollection {
        match r#type {
            Type::Print => &mut self.prints,
            Type::Filament => &mut self.filaments,
            Type::Printer => &mut self.printers,
        }
    }

    /// PresetBundle.cpp:2553-2758 `import_presets(files, override_confirm, rule, config)` where the person keeps the presets
    /// that are there already. `data_dir`: the folder of the run; what the app saves in it for its next start is not
    /// written.
    pub fn import_presets(&mut self, files: &[String], rule: ForwardCompatibilitySubstitutionRule, data_dir: &Path) {
        for file in files {
            let lower = file.to_lowercase();
            let path = Path::new(file);
            if lower.ends_with(".json") {
                // A preset that cannot be loaded is only logged.
                let _ = self.import_json_presets(path, rule, "", &BTreeMap::new());
            }
            if ![".orca_printer", ".orca_bundle", ".orca_filament", ".zip"].iter().any(|kind| lower.ends_with(kind)) {
                continue;
            }
            let Ok(bundle) = read_bundle(path, data_dir) else { continue };
            let (bed_members, bed_paths) = bundle.as_ref().map_or((&[][..], None), |bundle| (&bundle.bed_members[..], Some(&bundle.bed_paths)));
            // `detect_origin_from_path` (Preset.cpp:178-200): the folder after the one of the local bundles.
            let id = bundle.as_ref().and_then(|bundle| {
                let folders = bundle.dir.strip_prefix(data_dir.join("user").join("default").join(PRESET_LOCAL_DIR)).ok()?;
                Some(folders.iter().next()?.to_string_lossy().into_owned())
            });
            let prefix = id.map_or(String::new(), |id| format!("{PRESET_LOCAL_DIR}/{id}/"));
            let skipped = |member: &str| bed_members.contains(&zip_slashes(member));
            extract_presets(path, data_dir, &skipped, &mut |member, path| {
                let none = BTreeMap::new();
                let bed_paths = bed_paths.and_then(|paths| paths.get(&zip_slashes(member))).unwrap_or(&none);
                let _ = self.import_json_presets(path, rule, &prefix, bed_paths);
            });
        }
    }

    /// PresetBundle.cpp:2763-2898 `import_json_presets`: whether the preset was loaded. `prefix`: what the canonical name of a
    /// bundle's preset has before the preset's own (Preset.cpp:134-145 `get_preset_canonical_name`).
    fn import_json_presets(
        &mut self, path: &Path, rule: ForwardCompatibilitySubstitutionRule, prefix: &str, bed_paths: &BTreeMap<&'static str, String>,
    ) -> CfgResult<bool> {
        let Some(PresetFile { mut config, name, filament_id, r#type }) = read_preset_file(path, rule) else { return Ok(false) };
        if !is_path_within_root(&name) {
            return Ok(false);
        }
        let name = format!("{prefix}{name}");
        let collection = self.collection_mut(r#type);
        if collection.find_preset(&name, false)?.is_some() {
            return Ok(false);
        }
        let inherits = text(&config, "inherits");
        let parent = if config.has("inherits") { collection.find_preset2(&inherits, true)? } else { None };
        if let Some(parent) = &parent {
            // Preset.hpp:366-373 `Preset::normalize_inherits`
            string_mut(&mut config, "inherits")?.clone_from(&parent.name);
        }
        if r#type == Type::Printer {
            for (option, path) in bed_paths {
                string_mut(&mut config, option)?.clone_from(path);
            }
        }
        let default_config = collection.default_preset().config.clone();
        let mut new_config: DynamicPrintConfig;
        match parent {
            Some(parent) => {
                new_config = parent.config;
                new_config.apply(&config, false)?;
            }
            // Without its parent the preset is passed over; a preset of no parent stands on the default.
            None if !inherits.is_empty() => return Ok(false),
            None => {
                new_config = default_config.clone();
                new_config.apply(&config, false)?;
                extend_default_config_length(&mut new_config, true, &default_config)?;
            }
        }
        normalize(&mut new_config)?;
        // Configuration fields, which are misplaced into a wrong group.
        let stated = new_config.clone();
        remove_invalid_keys(&mut new_config, &default_config, &stated);
        collection.load_preset(Preset {
            name,
            config: new_config,
            filament_id: filament_id.unwrap_or_default(),
            is_default: false,
            is_system: false,
            is_external: true,
            is_project_embedded: false,
        });
        Ok(true)
    }
}
