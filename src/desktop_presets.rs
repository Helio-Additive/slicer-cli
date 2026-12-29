//! The Bambu root CLI's file inheritance path (desktop_presets.cpp 75–152,
//! 197–319, 356–424 and main.cpp 5459–5517).
use libslic3r::config::{ConfigBase, ConfigSubstitutionContext, ForwardCompatibilitySubstitutionRule};
use libslic3r::print_config::config_def::DynamicPrintConfig;
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};

type Metadata = BTreeMap<String, String>;

fn read_preset(file: &Path) -> Option<(DynamicPrintConfig, Metadata)> {
    let mut config = DynamicPrintConfig::new();
    let mut metadata = Metadata::new();
    let mut reason = String::new();
    let mut substitutions =
        ConfigSubstitutionContext::new(ForwardCompatibilitySubstitutionRule::EnableSilent);
    if config.load_from_json_with_context(
        file.to_str()?,
        &mut substitutions,
        false,
        &mut metadata,
        &mut reason,
    ) != 0
        || !reason.is_empty()
    {
        return None;
    }
    Some((config, metadata))
}

struct Vendor {
    directory: PathBuf,
    kind: String,
    entries: Vec<serde_json::Value>,
}

impl Vendor {
    fn open(root: &Path, name: &str, kind: &str) -> Self {
        let bundle = fs::File::open(root.join(format!("{name}.json")))
            .ok()
            .and_then(|file| {
                serde_json::from_reader::<_, serde_json::Value>(std::io::BufReader::new(file)).ok()
            });
        let key = format!("{kind}_list");
        let entries = bundle
            .and_then(|doc| doc.get(&key)?.as_array().cloned())
            .unwrap_or_default();
        Self {
            directory: root.join(name),
            kind: kind.into(),
            entries,
        }
    }
    fn preset(&self, name: &str) -> Option<PathBuf> {
        if name.is_empty() {
            return None;
        }
        if let Some(entry) = self
            .entries
            .iter()
            .find(|entry| entry["name"].as_str() == Some(name))
        {
            if let Some(sub_path) = entry["sub_path"].as_str() {
                let file = self.directory.join(sub_path);
                if file.is_file() {
                    return Some(file);
                }
            }
        }
        let file = self.directory.join(&self.kind).join(format!("{name}.json"));
        file.is_file().then_some(file)
    }
}

fn included_names(metadata: &Metadata) -> Vec<String> {
    let Some(text) = metadata.get("include") else {
        return Vec::new();
    };
    if let Some(name) = text.strip_prefix('"').and_then(|s| s.strip_suffix('"')) {
        return vec![name.into()];
    }
    match serde_json::from_str::<serde_json::Value>(text) {
        Ok(serde_json::Value::Array(items)) => items
            .into_iter()
            .filter_map(|v| v.as_str().map(str::to_owned))
            .collect(),
        _ => Vec::new(),
    }
}

fn flatten(file: &Path, vendor: Option<&Vendor>, depth: u32) -> Option<DynamicPrintConfig> {
    if depth > 16 {
        return None;
    }
    let (own, metadata) = read_preset(file)?;
    let folder = file.parent()?;
    let mut base = DynamicPrintConfig::new();
    if let Some(parent) = metadata.get("inherits").filter(|p| !p.is_empty()) {
        let parent = match vendor {
            Some(vendor) => vendor.preset(parent)?,
            None => folder.join(format!("{parent}.json")),
        };
        base = flatten(&parent, vendor, depth + 1)?;
    }
    for name in included_names(&metadata) {
        let Some(included) = flatten(&folder.join(format!("{name}.json")), None, depth + 1) else {
            continue;
        };
        let keys = included
            .diff(&DynamicPrintConfig::full_print_config())
            .ok()?;
        base.apply_only(&included, &keys, true).ok()?;
    }
    base.apply(&own, true).ok()?;
    Some(base)
}

/// cli_named_presets.cpp:69-87 `settings_file_kind`: the file's own "type", else the kind of the flag it came with, else for
/// `--config` the kind of the one preset id it holds.
pub(crate) fn settings_file_kind(file: &serde_json::Value, kind: &str) -> Option<&'static str> {
    let known = |kind: &str| ["machine", "process", "filament"].into_iter().find(|known| *known == kind);
    if let Some(stated) = file.get("type").and_then(|value| value.as_str()).and_then(known) {
        return Some(stated);
    }
    if kind != "bundle" {
        return known(kind);
    }
    let ids = [("printer_settings_id", "machine"), ("print_settings_id", "process"), ("filament_settings_id", "filament")];
    let mut found = ids.into_iter().filter(|(key, _)| file.get(key).is_some());
    let first = found.next()?.1;
    found.next().is_none().then_some(first)
}

/// desktop_presets.cpp:356-370 `load_bundled_system_preset`: a preset of this engine with every parent applied, from
/// `vendor`'s bundle when it names one, then from each.
pub(crate) fn load_bundled_system_preset(root: &Path, kind: &str, name: &str, vendor: Option<&str>) -> Option<DynamicPrintConfig> {
    let vendors = vendor_names(root);
    vendor.into_iter().chain(vendors.iter().map(String::as_str)).find_map(|vendor| {
        let vendor = Vendor::open(root, vendor, kind);
        flatten(&vendor.preset(name)?, Some(&vendor), 0)
    })
}

/// desktop_presets.cpp:372-389 `vendor_of_settings_file`: the bundle a settings file belongs to, when it sits in one.
fn vendor_of_settings_file<'a>(root: &Path, kind: &str, file: &'a Path) -> Option<&'a str> {
    let folder = file.parent()?;
    let vendor = folder.parent()?.file_name()?.to_str()?;
    (folder.file_name().is_some_and(|name| name == kind) && root.join(vendor).exists()).then_some(vendor)
}

/// desktop_presets.cpp:391-440 `apply_inherited_settings`, for a file that is read: the settings of the parent's whole chain
/// with the file's own over them. `false` when this engine does not ship the parent.
pub(crate) fn own_over_parents(
    root: &Path, kind: &str, parent: &str, file: &Path, config: &mut DynamicPrintConfig,
) -> libslic3r::config::CfgResult<bool> {
    let Some(mut full) = load_bundled_system_preset(root, kind, parent, vendor_of_settings_file(root, kind, file)) else { return Ok(false) };
    full.apply(config, true)?;
    *config = full;
    Ok(true)
}

/// The vendor bundles of a profiles tree, in name order, as the desktop loads them.
fn vendor_names(root: &Path) -> Vec<String> {
    let files = fs::read_dir(root).into_iter().flatten().flatten().map(|entry| entry.path());
    let mut names: Vec<String> = files.filter(|file| file.extension().is_some_and(|e| e == "json")).filter_map(|file| Some(file.file_stem()?.to_str()?.to_owned())).collect();
    names.sort();
    names
}

/// desktop_presets.cpp:529-568 `desktop_printer_vendor`: the vendor whose machine list names the printer's preset.
pub(crate) fn desktop_printer_vendor(root: &Path, printer_preset_name: &str) -> Option<String> {
    let lists_it = |vendor: &String| Vendor::open(root, vendor, "machine").entries.iter().any(|entry| entry["name"].as_str() == Some(printer_preset_name));
    vendor_names(root).into_iter().filter(|_| !printer_preset_name.is_empty()).find(lists_it)
}

/// desktop_presets.cpp:339-352 `preset_alias_of`: the name up to the first "@", right-trimmed.
fn preset_alias_of(name: &str) -> &str {
    name.split_once('@').map_or(name, |(alias, _)| alias.trim_end())
}

/// desktop_presets.cpp:177-207 `vendor_process_files`: the vendor's process presets, by name.
fn vendor_process_files(root: &Path, vendor: &str) -> Vec<PathBuf> {
    let folder = root.join(vendor);
    let entries = Vendor::open(root, vendor, "process").entries;
    let mut files: Vec<PathBuf> = entries.iter().map(|entry| Some(folder.join(entry["sub_path"].as_str()?))).collect::<Option<_>>().unwrap_or_default();
    if files.is_empty() {
        let mut folders = vec![folder.join("process")];
        while let Some(folder) = folders.pop() {
            for path in fs::read_dir(folder).into_iter().flatten().flatten().map(|entry| entry.path()) {
                if path.is_dir() {
                    folders.push(path);
                } else if path.extension().is_some_and(|e| e == "json") {
                    files.push(path);
                }
            }
        }
    }
    files.sort_by(|a, b| a.file_stem().cmp(&b.file_stem()));
    files
}

fn compatible_printers_of(config: &DynamicPrintConfig) -> Vec<String> {
    crate::cli_named_presets::strings(config, "compatible_printers")
}

/// desktop_presets.cpp:571-678 `desktop_printer_switch_process`: the process the desktop selects when the printer changes to
/// one the current process does not suit, with its settings; `None` when it keeps the current one.
pub(crate) fn desktop_printer_switch_process(
    root: &Path, vendor: &str, printer_preset_name: &str, declared_default: &str, current_process: &DynamicPrintConfig,
    current_compatible_printers: &[String], current_preset_name: &str,
) -> Option<(String, DynamicPrintConfig)> {
    use libslic3r::config::ConfigOptionResolver;
    let mut suits = current_compatible_printers.to_vec();
    if suits.is_empty() {
        suits = load_bundled_system_preset(root, "process", current_preset_name, None).map(|parent| compatible_printers_of(&parent)).unwrap_or_default();
    }
    if printer_preset_name.is_empty() || suits.is_empty() || suits.iter().any(|name| name == printer_preset_name) {
        return None;
    }
    // A preset of the current one's alias wins outright; else the printer's default name counts one, and the current layer
    // height ten times. Ties keep the earlier name.
    let layer_height = |config: &DynamicPrintConfig| config.option("layer_height")?.get_float().ok();
    let current_alias = preset_alias_of(current_preset_name);
    let current_layer_height = layer_height(current_process).unwrap_or(0.);
    let mut best = None;
    let mut best_quality = -1;
    for file in vendor_process_files(root, vendor) {
        let Some((_, meta)) = read_preset(&file) else { continue };
        let stated = |key: &str| meta.get(key).map_or("", String::as_str);
        let name = stated("name");
        if name.is_empty() || stated("type") != "process" || stated("from") != "system" || stated("instantiation") == "false" {
            continue;
        }
        let Some(config) = flatten(&file, None, 0) else { continue };
        if !compatible_printers_of(&config).iter().any(|printer| printer == printer_preset_name) {
            continue;
        }
        if !current_alias.is_empty() && preset_alias_of(name) == current_alias {
            return Some((name.to_owned(), config));
        }
        let mut quality = i32::from(name == declared_default) + 2;
        if current_layer_height > 0. && layer_height(&config).is_some_and(|height| (height - current_layer_height).abs() < 0.0005) {
            quality *= 10;
        }
        if quality > best_quality {
            best_quality = quality;
            best = Some((name.to_owned(), config));
        }
    }
    best
}

/// What the parents of a settings file give it (desktop_presets.hpp `InheritsResolution`).
pub(crate) enum Inherited {
    /// The file names no parent, or is of no kind that has one.
    None,
    /// This engine does not ship the parent: its name and the kind, with the file's own settings.
    NotBundled { parent: String, kind: &'static str, own: DynamicPrintConfig },
    /// The parents' settings with the file's own over them.
    Resolved(DynamicPrintConfig),
}

/// desktop_presets.cpp:391-440 `apply_inherited_settings`. `kind`: the flag's word for the file (bundle, machine, process,
/// filament).
pub(crate) fn apply_inherited_settings(root: Option<&Path>, file: &Path, kind: &str) -> Inherited {
    let resolved = || {
        let (own, meta) = read_preset(file)?;
        let doc = serde_json::from_slice(&fs::read(file).ok()?).ok()?;
        let kind = settings_file_kind(&doc, kind)?;
        let parent = meta.get("inherits").filter(|name| !name.is_empty())?.clone();
        let vendor = root.and_then(|root| vendor_of_settings_file(root, kind, file));
        let Some(mut config) = root.and_then(|root| load_bundled_system_preset(root, kind, &parent, vendor)) else {
            return Some(Inherited::NotBundled { parent, kind, own });
        };
        config.apply(&own, true).ok()?;
        config.set_deserialize_strict("inherits", &parent, false).ok()?;
        Some(Inherited::Resolved(config))
    };
    resolved().unwrap_or(Inherited::None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use libslic3r::config::ConfigOptionResolver;

    #[test]
    fn external_files_resolve_the_native_machine_process_and_filament_parents() {
        crate::engine_choice::install_default();
        let profiles = Path::new(env!("CARGO_MANIFEST_DIR")).join("references/BambuStudio/resources/profiles");
        let work = tempfile::tempdir().unwrap();
        let file = work.path().join("settings.json");
        for row in include_str!("../tests/rust-engine/data/desktop_presets/inherited.jsonl").lines() {
            let case: serde_json::Value = serde_json::from_str(row).unwrap();
            fs::write(&file, serde_json::to_vec(&case["file"]).unwrap()).unwrap();
            let config = match apply_inherited_settings(Some(&profiles), &file, "bundle") {
                Inherited::Resolved(config) => Some(config),
                _ => None,
            };
            assert_eq!(config.is_some(), case["resolved"].as_bool().unwrap(), "{}", case["file"]);
            let Some(config) = config else { continue; };
            for key in ["inherits", "nozzle_diameter", "printer_model", "printer_variant",
                "wall_loops", "top_shell_layers", "layer_height", "sparse_infill_density",
                "filament_type", "filament_diameter", "filament_density", "nozzle_temperature",
                "printable_area", "use_relative_e_distances", "machine_start_gcode"] {
                let expected = case["selected"].get(key);
                let Some(option) = config.option(key) else {
                    assert!(expected.is_none(), "missing {key} for {}", case["file"]);
                    continue;
                };
                let value = option.serialize().unwrap();
                let actual = if key == "machine_start_gcode" {
                    let hash = value.bytes().fold(14695981039346656037u64,
                        |hash, byte| (hash ^ u64::from(byte)).wrapping_mul(1099511628211));
                    serde_json::json!([value.len(), hash])
                } else { value.into() };
                assert_eq!(Some(&actual), expected, "{key} for {}", case["file"]);
            }
        }
    }
}
